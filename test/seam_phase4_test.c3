<*
 Phase 4 tests for SoftSeam: lazy baked Tex-Pipe seam channels (`seam_dist`, `seam_dot`,
 `ground_dist`, `sky_exposure`), `std/seams.kiln` presets & modifiers, `seam_join` rock
 outcrop welding, rigid-reuse opt-out, and `lang::get_spec("seams")` token budget.
*>
module kiln::seam_phase4_test @test;

import std::collections::list;
import std::collections::map;
import std::io::file;
import std::math;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;

macro sz p4_count_words(String s)
{
	sz count = 0;
	bool in_word = false;
	foreach (c : s)
	{
		bool ws = (c == ' ' || c == '\t' || c == '\n' || c == '\r');
		if (!ws && !in_word)
		{
			count++;
			in_word = true;
		}
		else if (ws)
		{
			in_word = false;
		}
	}
	return count;
}

macro double p4_sample_luma(BakedPbrTextures* tex, BakedMaps* maps, float y_lo, float y_hi, bool front_only)
{
	sz count = (sz)maps.width * (sz)maps.height;
	double sum = 0.0;
	sz hits = 0;
	for (sz i = 0; i < count; i++)
	{
		if (!maps.valid[i]) continue;
		Vec3f p = maps.position[i];
		Vec3f n = maps.normal[i];
		if (p.y < y_lo || p.y > y_hi) continue;
		if (front_only && n.z < 0.7f) continue;
		sz o = i * 4;
		float r = (float)tex.albedo_rgba[o] / 255.0f;
		float g = (float)tex.albedo_rgba[o + 1] / 255.0f;
		float b = (float)tex.albedo_rgba[o + 2] / 255.0f;
		sum += (double)(0.2126f * r + 0.7152f * g + 0.0722f * b);
		hits++;
	}
	return hits > 0 ? sum / (double)hits : -1.0;
}

macro void p4_assert_watertight(PolyMesh* m, String label) => @pool()
{
	HashMap {ulong, int} edge_counts;
	edge_counts.tinit(m.faces.len() * 2 + 16);
	foreach (f : m.faces)
	{
		for (sz k = 0; k < f.count; k++)
		{
			uint a = m.face_verts[f.start + k];
			uint b = m.face_verts[f.start + (k + 1) % f.count];
			ulong key = a < b ? (((ulong)a << 32) | (ulong)b) : (((ulong)b << 32) | (ulong)a);
			edge_counts[key] = (edge_counts[key] ?? 0) + 1;
		}
	}
	edge_counts.@each_entry(; entry)
	{
		assert(entry.value == 2, "%s must be watertight 2-manifold (edge count=%d)", label, entry.value);
	};
}

fn void test_seam_bake_lazy_zero_overhead_when_unused()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"material plain = pbr(color=\"#888888\", rough=0.6)\n"
		"box_part = box(1, 1, 1) | move(0, 0.5, 0) | mat(plain)\n";
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "eval failed: %s", res.error);

	MatId mid = ev.scene.find_material("plain")!!;
	TexProgram* prog = ev.tex_programs.get_ref(mid)!!;
	test::eq(prog.uses_seams, false);

	ScenePart* part = ev.scene.find_part("box_part")!!;
	TriMesh tri = part.mesh.triangulate(mem);
	defer tri.free();
	BakedMaps maps = tex::bake_geometry_maps(&part.mesh, &tri, &ev.scene, { .res = 32, .disable_ao = true }, mem)!!;
	defer maps.free();

	test::eq(maps.has_seams, false);
	test::eq(maps.seam_dist.len, (sz)0);
	test::eq(maps.seam_dot.len, (sz)0);
	test::eq(maps.ground_dist.len, (sz)0);
	test::eq(maps.sky_exposure.len, (sz)0);
}

fn void test_seam_bake_channels_contact_ground_sky()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	PolyMesh floor = mesh::prim_box(6.0, 0.2, 6.0, mem)!!;
	mesh::op_move(&floor, 0.0, -0.1, 0.0);
	floor.set_region_tag("ground");
	scene.set_part("floor", floor);

	PolyMesh wall = mesh::prim_box(2.0, 2.0, 0.4, mem)!!;
	mesh::op_move(&wall, 0.0, 1.0, 0.0);
	wall.set_region_tag("wall");
	(void)mesh::op_uv_unwrap(&wall, 45.0, 0.02);
	scene.set_part("wall", wall);

	// High shelf/overhang sitting directly above the +Z face of the wall.
	PolyMesh roof = mesh::prim_box(3.0, 0.2, 3.0, mem)!!;
	mesh::op_move(&roof, 0.0, 2.2, 0.8);
	roof.set_region_tag("roof");
	(void)mesh::op_uv_unwrap(&roof, 45.0, 0.02);
	scene.set_part("roof", roof);

	ScenePart* wall_part = scene.find_part("wall")!!;
	TriMesh wall_tri = wall_part.mesh.triangulate(mem);
	defer wall_tri.free();

	ulong h_off = tex::compute_mesh_bake_hash(&wall_part.mesh, { .res = 64, .disable_ao = true, .bake_seams = false });
	ulong h_on = tex::compute_mesh_bake_hash(&wall_part.mesh, { .res = 64, .disable_ao = true, .bake_seams = true });
	test::ne(h_off, h_on);

	BakedMaps wmaps = tex::bake_geometry_maps(
		&wall_part.mesh,
		&wall_tri,
		&scene,
		{ .res = 64, .disable_ao = true, .bake_seams = true, .seam_radius = 2.0 },
		mem)!!;
	defer wmaps.free();

	test::eq(wmaps.has_seams, true);
	sz count = (sz)wmaps.width * (sz)wmaps.height;
	test::eq(wmaps.seam_dist.len, count);
	test::eq(wmaps.ground_dist.len, count);

	double base_seam_sum = 0.0;
	double base_ground_sum = 0.0;
	double base_dot_sum = 0.0;
	sz base_hits = 0;
	double mid_seam_sum = 0.0;
	double mid_ground_sum = 0.0;
	sz mid_hits = 0;
	for (sz i = 0; i < count; i++)
	{
		if (!wmaps.valid[i]) continue;
		Vec3f p = wmaps.position[i];
		Vec3f n = wmaps.normal[i];
		if (n.z < 0.7f) continue;
		if (p.y >= 0.01f && p.y <= 0.12f)
		{
			base_seam_sum += (double)wmaps.seam_dist[i];
			base_ground_sum += (double)wmaps.ground_dist[i];
			base_dot_sum += (double)math::abs(wmaps.seam_dot[i]);
			base_hits++;
		}
		else if (p.y >= 0.85f && p.y <= 1.25f)
		{
			mid_seam_sum += (double)wmaps.seam_dist[i];
			mid_ground_sum += (double)wmaps.ground_dist[i];
			mid_hits++;
		}
	}
	assert(base_hits > 0 && mid_hits > 0, "expected wall base and mid texels");
	test::lt(base_seam_sum / (double)base_hits, 0.15);
	test::lt(base_ground_sum / (double)base_hits, 0.15);
	test::lt(base_dot_sum / (double)base_hits, 0.25);
	test::gt(mid_seam_sum / (double)mid_hits, 0.50);
	test::gt(mid_ground_sum / (double)mid_hits, 0.50);

	// Sheltered underside of roof vs open top of roof.
	ScenePart* roof_part = scene.find_part("roof")!!;
	TriMesh roof_tri = roof_part.mesh.triangulate(mem);
	defer roof_tri.free();
	BakedMaps rmaps = tex::bake_geometry_maps(
		&roof_part.mesh,
		&roof_tri,
		&scene,
		{ .res = 64, .disable_ao = true, .bake_seams = true, .seam_radius = 2.0 },
		mem)!!;
	defer rmaps.free();

	double top_sky_sum = 0.0;
	sz top_hits = 0;
	double bot_sky_sum = 0.0;
	sz bot_hits = 0;
	for (sz i = 0; i < count; i++)
	{
		if (!rmaps.valid[i]) continue;
		Vec3f n = rmaps.normal[i];
		if (n.y > 0.8f)
		{
			top_sky_sum += (double)rmaps.sky_exposure[i];
			top_hits++;
		}
		else if (n.y < -0.8f)
		{
			bot_sky_sum += (double)rmaps.sky_exposure[i];
			bot_hits++;
		}
	}
	assert(top_hits > 0 && bot_hits > 0, "expected roof top and bottom texels");
	double top_sky = top_sky_sum / (double)top_hits;
	double bot_sky = bot_sky_sum / (double)bot_hits;
	test::gt(top_sky, 0.75);
	test::lt(bot_sky, top_sky - 0.5);
}

fn void test_seam_tex_pipe_modifiers_std_seams()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"import \"std/seams.kiln\"\n"
		"material stone_base = pbr(color=\"#383840\", rough=0.75)\n"
		"  | seam_sand(reach=0.40, wind=(0.8, 0.0, 0.0), color=\"#e2c68f\", blend=\"height\")\n"
		"  | seam_moss(amount=0.50, shelter=0.70)\n"
		"  | seam_contact_ao(reach=0.18, strength=0.40)\n"
		"material ground_mat = pbr(color=\"#555046\", rough=0.90)\n"
		"floor = box(8.0, 0.2, 8.0) | move(0, -0.1, 0) | tag(\"ground\") | mat(ground_mat)\n"
		"pillar_touch = box(0.8, 2.0, 0.8) | move(-1.5, 1.0, 0.0) | tag(\"stone\") | mat(stone_base)\n"
		"pillar_float = box(0.8, 2.0, 0.8) | move(1.5, 3.5, 0.0) | tag(\"stone\") | mat(stone_base)\n";
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "eval failed: %s", res.error);

	MatId smid = ev.scene.find_material("stone_base")!!;
	TexProgram* prog = ev.tex_programs.get_ref(smid)!!;
	test::eq(prog.uses_seams, true);

	SceneBakeOptions bopts = {
		.bake = { .res = 64, .disable_ao = true },
	};
	BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, bopts, null, mem)!!;
	defer baked.free();

	sz touch_idx = baked.part_map["pillar_touch"]!!;
	sz float_idx = baked.part_map["pillar_float"]!!;
	BakedPart* touch_bp = baked.parts.get_ref(touch_idx);
	BakedPart* float_bp = baked.parts.get_ref(float_idx);
	// Identical boxes with `uses_seams` must NOT alias via rigid-reuse texture sharing.
	test::eq(touch_bp.shared_tex_refs.len(), (sz)0);
	test::eq(float_bp.shared_tex_refs.len(), (sz)0);
	test::gt(touch_bp.textures.len(), (sz)0);
	test::gt(float_bp.textures.len(), (sz)0);

	// Compare base band vs upper shaft on the grounded pillar: sand lifts base albedo luminance.
	ScenePart* sp = ev.scene.find_part("pillar_touch")!!;
	(void)mesh::op_uv_unwrap(&sp.mesh, 45.0, 0.02);
	TriMesh ptri = sp.mesh.triangulate(mem);
	defer ptri.free();
	BakedMaps pmaps = tex::bake_geometry_maps(
		&sp.mesh, &ptri, &ev.scene, { .res = 64, .disable_ao = true, .bake_seams = true }, mem)!!;
	defer pmaps.free();

	BakedPbrTextures synth_tex = tex::synthesize_pbr(&pmaps, prog, {}, mem);
	defer synth_tex.free();
	double base_luma = p4_sample_luma(&synth_tex, &pmaps, 0.01f, 0.16f, true);
	double mid_luma = p4_sample_luma(&synth_tex, &pmaps, 0.90f, 1.30f, true);
	test::gt(base_luma, 0.0);
	test::gt(mid_luma, 0.0);
	test::gt(math::abs(base_luma - mid_luma), 0.08);
}

fn void test_seam_std_zone_presets()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"import \"std/seams.kiln\"\n"
		"material m_sand = pbr(color=\"#d2b483\", rough=0.92)\n"
		"material m_moss = pbr(color=\"#3b5323\", rough=0.88)\n"
		"pebble = icosphere(0.05, subdiv=1) | ground() | tag(\"pebble\")\n"
		"floor = box(6, 0.2, 6) | move(0, -0.1, 0) | tag(\"ground\")\n"
		"block = box(1.2, 1.2, 1.2) | move(0, 0.6, 0) | tag(\"stone\")\n"
		"apply_seams(\n"
		"  area = all,\n"
		"  wind = (1.0, 0.0, 0.0),\n"
		"  rules = [\n"
		"    seams_sand_edges(between=(\"stone\", \"ground\"), reach=0.32, height=0.10, material=m_sand),\n"
		"    seams_moss_top(on=\"stone\", thick=0.03, mat=m_moss),\n"
		"    seams_contact_dirt(between=(\"stone\", \"ground\"), reach=0.25, channel=\"r\", edge_len=0.15),\n"
		"    seams_litter(between=(\"stone\", \"ground\"), items=[pebble], reach=0.35, density=10.0, min_dist=0.10, seed=7),\n"
		"  ]\n"
		")\n";
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "eval failed: %s", res.error);

	// At least 2 deposit parts (drift + cap) and 1 litter instance set should exist.
	sz deposit_count = 0;
	foreach (&p : ev.scene.parts)
	{
		if (p.mesh.is_seam_deposit) deposit_count++;
	}
	test::ge(deposit_count, (sz)2);
	test::gt(ev.scene.instances.len(), (sz)0);
	test::gt(ev.scene.instances[0].inst.transforms.len(), (sz)0);

	ScenePart* bp = ev.scene.find_part("block")!!;
	test::eq(bp.mesh.has_vcolors(), true);
	test::eq(bp.mesh.vcolor_mode, mesh::VColorMode.MASK);
}

fn void test_seam_join_rock_outcrop()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"import \"std/seams.kiln\"\n"
		"rock_a = icosphere(0.5, subdiv=2) | move(-0.35, 0.4, 0.0) | tag(\"rock\")\n"
		"rock_b = icosphere(0.5, subdiv=2) | move(0.35, 0.4, 0.0) | tag(\"rock\")\n"
		"rock_far = icosphere(0.4, subdiv=2) | move(4.0, 0.4, 0.0) | tag(\"rock\")\n"
		"apply_seams(area=all, rules=[seams_rock_join(on=\"rock\", k=0.14, res=24, smooth_iters=1, tag=\"rock\")])\n";
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "eval failed: %s", res.error);

	ScenePart* ra = ev.scene.find_part("rock_a")!!;
	ScenePart* rb = ev.scene.find_part("rock_b")!!;
	ScenePart* rf = ev.scene.find_part("rock_far")!!;
	test::eq(ra.hidden, true);
	test::eq(rb.hidden, true);
	test::eq(rf.hidden, false);

	ScenePart* joined = ev.scene.find_part("seam_join_0")!!;
	test::eq(joined.hidden, false);
	test::gt(joined.mesh.faces.len(), (sz)0);
	test::eq(joined.mesh.uvs.len(), joined.mesh.face_verts.len());
	test::eq(joined.mesh.is_seam_deposit, false);
	p4_assert_watertight(&joined.mesh, "seam_join_0");

	SceneLintReport lint = mesh::lint_scene(&ev.scene, {}, mem);
	defer lint.free();
	foreach (&iss : lint.issues)
	{
		if (iss.part == "seam_join_0")
		{
			test::ne(iss.code, "non_watertight");
		}
	}

	// Verify `seam_join` also works inside a piped `group(...) | apply_seams(...)`.
	Evaluator ev2;
	ev2.init(mem);
	defer ev2.free();
	String script2 =
		"import \"std/seams.kiln\"\n"
		"outcrop = group(\n"
		"  r1 = icosphere(0.45, subdiv=2) | move(-0.3, 0.4, 0) | tag(\"rock\"),\n"
		"  r2 = icosphere(0.45, subdiv=2) | move(0.3, 0.4, 0) | tag(\"rock\")\n"
		") | apply_seams(rules=[seam_join(on=\"rock\", k=0.12, res=24, name=\"welded_rock\")])\n";
	EvalResult res2 = ev2.eval(script2);
	defer res2.free();
	assert(res2.ok, "piped join eval failed: %s", res2.error);
	SceneNamedGroup* ng = ev2.scene.find_group("outcrop")!!;
	test::eq(ng.group.children.len(), (sz)1);
	test::eq(ng.group.children[0].name, "welded_rock");
	test::gt(ng.group.children[0].mesh.faces.len(), (sz)0);
	p4_assert_watertight(&ng.group.children[0].mesh, "welded_rock");
}

fn void test_seam_spec_topic()
{
	String s1 = lang::get_spec("seams");
	String s2 = lang::get_spec("softseam");
	String fallback = lang::get_spec("__nonexistent_topic__");
	test::eq(s1, s2);
	test::ne(s1, fallback);
	test::lt(s1.len, (sz)3500);
	sz words = p4_count_words(s1);
	test::gt(words, (sz)50);
	test::lt(words, (sz)450);
}

fn void test_seam_bake_cloned_and_subdivided_mesh_self_id()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	PolyMesh floor = mesh::prim_box(6.0, 0.2, 6.0, mem)!!;
	mesh::op_move(&floor, 0.0, -0.1, 0.0);
	floor.set_region_tag("ground");
	scene.set_part("floor", floor);

	PolyMesh wall = mesh::prim_box(2.0, 2.0, 0.4, mem)!!;
	mesh::op_move(&wall, 0.0, 1.0, 0.0);
	wall.set_region_tag("wall");
	(void)mesh::op_uv_unwrap(&wall, 45.0, 0.02);
	scene.set_part("wall", wall);

	PolyMesh box_a = mesh::prim_box(0.6, 0.6, 0.6, mem)!!;
	mesh::op_move(&box_a, -2.0, 0.3, 1.5);
	scene.set_part("box_a", box_a);

	PolyMesh box_b = mesh::prim_box(0.6, 0.6, 0.6, mem)!!;
	mesh::op_move(&box_b, 2.0, 0.3, 1.5);
	scene.set_part("box_b", box_b);

	// 1. Cloned mesh (different PolyMesh* pointer) still excludes self via exact geometry hash.
	ScenePart* wall_part = scene.find_part("wall")!!;
	PolyMesh wall_clone = wall_part.mesh.clone(mem);
	defer wall_clone.free();
	(void)mesh::op_uv_unwrap(&wall_clone, 45.0, 0.02);
	TriMesh clone_tri = wall_clone.triangulate(mem);
	defer clone_tri.free();

	BakedMaps cmaps = tex::bake_geometry_maps(
		&wall_clone,
		&clone_tri,
		&scene,
		{ .res = 64, .disable_ao = true, .bake_seams = true, .seam_radius = 2.0 },
		mem)!!;
	defer cmaps.free();

	sz count = (sz)cmaps.width * (sz)cmaps.height;
	double base_sum = 0.0;
	sz base_hits = 0;
	double mid_seam_sum = 0.0;
	double mid_ground_sum = 0.0;
	sz mid_hits = 0;
	for (sz i = 0; i < count; i++)
	{
		if (!cmaps.valid[i] || cmaps.normal[i].z < 0.7f) continue;
		float py = cmaps.position[i].y;
		if (py >= 0.01f && py <= 0.12f)
		{
			base_sum += (double)cmaps.seam_dist[i];
			base_hits++;
		}
		else if (py >= 0.85f && py <= 1.25f)
		{
			mid_seam_sum += (double)cmaps.seam_dist[i];
			mid_ground_sum += (double)cmaps.ground_dist[i];
			mid_hits++;
		}
	}
	assert(base_hits > 0 && mid_hits > 0, "expected cloned wall base and mid texels");
	test::lt(base_sum / (double)base_hits, 0.15);
	test::gt(mid_seam_sum / (double)mid_hits, 0.50);
	test::gt(mid_ground_sum / (double)mid_hits, 0.50);

	// 2. Subdivided clone falls through hash check to Layer 3 BVH surface coincidence.
	PolyMesh wall_sub = wall_part.mesh.clone(mem);
	defer wall_sub.free();
	SeamArea all_area = { .kind = ALL };
	sz added = mesh::op_seam_subdivide(&wall_sub, kmath::mat4d_identity(), null, -1, "", "", all_area, 1.0, 0.45);
	test::gt(added, (sz)0);
	(void)mesh::op_uv_unwrap(&wall_sub, 45.0, 0.02);
	TriMesh sub_tri = wall_sub.triangulate(mem);
	defer sub_tri.free();

	BakedMaps smaps = tex::bake_geometry_maps(
		&wall_sub,
		&sub_tri,
		&scene,
		{ .res = 64, .disable_ao = true, .bake_seams = true, .seam_radius = 2.0 },
		mem)!!;
	defer smaps.free();

	double sub_mid_sum = 0.0;
	sz sub_mid_hits = 0;
	for (sz i = 0; i < count; i++)
	{
		if (!smaps.valid[i] || smaps.normal[i].z < 0.7f) continue;
		float py = smaps.position[i].y;
		if (py >= 0.85f && py <= 1.25f)
		{
			sub_mid_sum += (double)smaps.seam_dist[i];
			sub_mid_hits++;
		}
	}
	assert(sub_mid_hits > 0, "expected subdivided wall mid texels");
	test::gt(sub_mid_sum / (double)sub_mid_hits, 0.50);

	// 3. External mesh NOT in scene gets seam_self_id = -1 (hits both floor and wall).
	SceneContactField field;
	field.init(mem);
	defer field.free();
	HashMap {usz, int} ids;
	ids.init(mem);
	defer ids.free();
	field.add_scene(&scene, {}, 0.0, &ids);
	field.build();

	PolyMesh ext = mesh::prim_box(0.5, 0.5, 0.5, mem)!!;
	defer ext.free();
	mesh::op_move(&ext, 0.0, 0.25, 0.45); // flush on floor y=0 and wall z=0.2
	test::eq(field.find_matching_mesh_id(&ext), -1);

	(void)mesh::op_uv_unwrap(&ext, 45.0, 0.02);
	TriMesh ext_tri = ext.triangulate(mem);
	defer ext_tri.free();
	BakedMaps emaps = tex::bake_geometry_maps(
		&ext,
		&ext_tri,
		&scene,
		{ .res = 64, .disable_ao = true, .bake_seams = true, .seam_radius = 2.0 },
		mem)!!;
	defer emaps.free();

	double near_wall_sum = 0.0;
	sz near_wall_hits = 0;
	double near_floor_sum = 0.0;
	sz near_floor_hits = 0;
	for (sz i = 0; i < count; i++)
	{
		if (!emaps.valid[i]) continue;
		Vec3f p = emaps.position[i];
		Vec3f n = emaps.normal[i];
		if (n.y > 0.7f && p.z < 0.25f)
		{
			near_wall_sum += (double)emaps.seam_dist[i];
			near_wall_hits++;
		}
		if (n.z > 0.7f && p.y < 0.05f)
		{
			near_floor_sum += (double)emaps.ground_dist[i];
			near_floor_hits++;
		}
	}
	assert(near_wall_hits > 0 && near_floor_hits > 0, "expected external box contact texels");
	test::lt(near_wall_sum / (double)near_wall_hits, 0.12);
	test::lt(near_floor_sum / (double)near_floor_hits, 0.12);

	// 4. Two identical boxes at different positions resolve to their own distinct mesh_ids.
	ScenePart* pa = scene.find_part("box_a")!!;
	ScenePart* pb = scene.find_part("box_b")!!;
	PolyMesh clone_a = pa.mesh.clone(mem);
	defer clone_a.free();
	PolyMesh clone_b = pb.mesh.clone(mem);
	defer clone_b.free();
	int mid_a = field.find_matching_mesh_id(&clone_a);
	int mid_b = field.find_matching_mesh_id(&clone_b);
	test::eq(mid_a, ids[(usz)&pa.mesh]!!);
	test::eq(mid_b, ids[(usz)&pb.mesh]!!);
	test::ne(mid_a, mid_b);
}

fn void test_seam_join_preserves_materials_and_blends_seam()
{
	// 1. Distinct materials preserved across smooth-union seam; explicit material overrides all.
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"import \"std/seams.kiln\"\n"
		"material m_granite = pbr(color=\"#807c76\", rough=0.85)\n"
		"material m_slate = pbr(color=\"#3e4652\", rough=0.70)\n"
		"rock_a = icosphere(0.5, subdiv=2) | move(-0.35, 0.4, 0.0) | tag(\"rock\") | mat(m_granite)\n"
		"rock_b = icosphere(0.5, subdiv=2) | move(0.35, 0.4, 0.0) | tag(\"rock\") | mat(m_slate)\n"
		"apply_seams(area=all, rules=[seams_rock_join(on=\"rock\", k=0.14, res=24, smooth_iters=1, tag=\"rock\")])\n";
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "eval failed: %s", res.error);

	MatId granite_id = ev.scene.find_material("m_granite")!!;
	MatId slate_id = ev.scene.find_material("m_slate")!!;
	ScenePart* joined = ev.scene.find_part("seam_join_0")!!;
	p4_assert_watertight(&joined.mesh, "seam_join_mats");

	sz left_granite = 0;
	sz right_slate = 0;
	foreach (fi, f : joined.mesh.faces)
	{
		Vec3d c = { 0, 0, 0 };
		for (sz k = 0; k < f.count; k++) c += joined.mesh.verts[(sz)joined.mesh.face_verts[f.start + k]];
		c /= (double)f.count;
		if (c.x < -0.15 && f.material == granite_id) left_granite++;
		if (c.x > 0.15 && f.material == slate_id) right_slate++;
	}
	test::gt(left_granite, (sz)0);
	test::gt(right_slate, (sz)0);

	SceneLintReport lint = mesh::lint_scene(&ev.scene, {}, mem);
	defer lint.free();
	foreach (&iss : lint.issues)
	{
		if (iss.part == "seam_join_0") test::ne(iss.code, "non_watertight");
	}

	// Explicit material override forces every face to m_override.
	Evaluator ev_ov;
	ev_ov.init(mem);
	defer ev_ov.free();
	String script_ov =
		"import \"std/seams.kiln\"\n"
		"material m_granite = pbr(color=\"#807c76\", rough=0.85)\n"
		"material m_slate = pbr(color=\"#3e4652\", rough=0.70)\n"
		"material m_override = pbr(color=\"#aa5533\", rough=0.90)\n"
		"rock_a = icosphere(0.5, subdiv=2) | move(-0.35, 0.4, 0.0) | tag(\"rock\") | mat(m_granite)\n"
		"rock_b = icosphere(0.5, subdiv=2) | move(0.35, 0.4, 0.0) | tag(\"rock\") | mat(m_slate)\n"
		"apply_seams(area=all, rules=[seams_rock_join(on=\"rock\", k=0.14, res=24, smooth_iters=1, material=m_override, tag=\"rock\")])\n";
	EvalResult res_ov = ev_ov.eval(script_ov);
	defer res_ov.free();
	assert(res_ov.ok, "override eval failed: %s", res_ov.error);
	MatId ov_id = ev_ov.scene.find_material("m_override")!!;
	ScenePart* joined_ov = ev_ov.scene.find_part("seam_join_0")!!;
	foreach (f : joined_ov.mesh.faces) test::eq(f.material, ov_id);

	// 2. Tinted rocks blend COLOR_0 smoothly and paint COLOR_1 join-collar mask.
	Evaluator ev_tint;
	ev_tint.init(mem);
	defer ev_tint.free();
	String script_tint =
		"import \"std/seams.kiln\"\n"
		"rock_a = icosphere(0.5, subdiv=2) | move(-0.35, 0.4, 0.0) | tag(\"rock\") | tint(\"#cc3333\")\n"
		"rock_b = icosphere(0.5, subdiv=2) | move(0.35, 0.4, 0.0) | tag(\"rock\") | tint(\"#3333cc\")\n"
		"apply_seams(area=all, rules=[seam_join(on=\"rock\", k=0.14, res=24, smooth_iters=1, channel=\"r\", attr=\"auto\", tag=\"rock\")])\n";
	EvalResult res_tint = ev_tint.eval(script_tint);
	defer res_tint.free();
	assert(res_tint.ok, "tint join eval failed: %s", res_tint.error);
	ScenePart* jt = ev_tint.scene.find_part("seam_join_0")!!;
	test::eq(jt.mesh.has_vcolors(), true);
	test::eq(jt.mesh.vcolor_mode, mesh::VColorMode.TINT);
	test::eq(jt.mesh.has_vmasks(), true);
	p4_assert_watertight(&jt.mesh, "seam_join_tint");

	double left_r = 0.0;
	double left_b = 0.0;
	double left_m = 0.0;
	sz left_cnt = 0;
	double mid_r = 0.0;
	double mid_b = 0.0;
	double mid_m_max = 0.0;
	sz mid_cnt = 0;
	double right_r = 0.0;
	double right_b = 0.0;
	double right_m = 0.0;
	sz right_cnt = 0;
	for (sz vi = 0; vi < jt.mesh.verts.len(); vi++)
	{
		double x = jt.mesh.verts[vi].x;
		Vec4f vc = jt.mesh.vcolors[vi];
		float mk = jt.mesh.vmasks[vi].x;
		if (x < -0.55)
		{
			left_r += (double)vc.x;
			left_b += (double)vc.z;
			left_m += (double)mk;
			left_cnt++;
		}
		else if (x > 0.55)
		{
			right_r += (double)vc.x;
			right_b += (double)vc.z;
			right_m += (double)mk;
			right_cnt++;
		}
		else if (math::abs(x) < 0.06)
		{
			mid_r += (double)vc.x;
			mid_b += (double)vc.z;
			if ((double)mk > mid_m_max) mid_m_max = (double)mk;
			mid_cnt++;
		}
	}
	assert(left_cnt > 0 && mid_cnt > 0 && right_cnt > 0, "expected left, midline, and right verts");
	test::gt(left_r / (double)left_cnt, left_b / (double)left_cnt + 0.3);
	test::gt(right_b / (double)right_cnt, right_r / (double)right_cnt + 0.3);
	test::lt(math::abs(mid_r / (double)mid_cnt - mid_b / (double)mid_cnt), 0.25);
	test::gt(mid_m_max, 0.70);
	test::lt(left_m / (double)left_cnt, 0.15);
	test::lt(right_m / (double)right_cnt, 0.15);

	// 3. Single merged mesh with two overlapping multi-material tinted rocks + one distant rock.
	Evaluator ev_m;
	ev_m.init(mem);
	defer ev_m.free();
	String script_m =
		"import \"std/seams.kiln\"\n"
		"material m_granite = pbr(color=\"#807c76\", rough=0.85)\n"
		"material m_slate = pbr(color=\"#3e4652\", rough=0.70)\n"
		"r1 = icosphere(0.5, subdiv=2) | move(-0.35, 0.4, 0.0) | tag(\"rock\") | mat(m_granite) | tint(\"#cc3333\")\n"
		"r2 = icosphere(0.5, subdiv=2) | move(0.35, 0.4, 0.0) | tag(\"rock\") | mat(m_slate) | tint(\"#3333cc\")\n"
		"r3 = icosphere(0.4, subdiv=2) | move(4.0, 0.4, 0.0) | tag(\"rock\") | mat(m_granite) | tint(\"#33cc33\")\n"
		"outcrop = merge(r1, r2, r3) | apply_seams(rules=[seam_join(on=\"rock\", k=0.14, res=24, smooth_iters=1, tag=\"rock\")])\n";
	EvalResult res_m = ev_m.eval(script_m);
	defer res_m.free();
	assert(res_m.ok, "merged join eval failed: %s", res_m.error);
	MatId gm = ev_m.scene.find_material("m_granite")!!;
	MatId sm = ev_m.scene.find_material("m_slate")!!;
	ScenePart* om = ev_m.scene.find_part("outcrop")!!;
	test::eq(om.mesh.has_vcolors(), true);
	test::eq(om.mesh.vcolor_mode, mesh::VColorMode.TINT);
	bool has_gm = false;
	bool has_sm = false;
	bool far_kept = false;
	bool far_green = false;
	foreach (f : om.mesh.faces)
	{
		Vec3d c = { 0, 0, 0 };
		for (sz k = 0; k < f.count; k++) c += om.mesh.verts[(sz)om.mesh.face_verts[f.start + k]];
		c /= (double)f.count;
		if (c.x < -0.15 && f.material == gm) has_gm = true;
		if (c.x > 0.15 && c.x < 1.5 && f.material == sm) has_sm = true;
		if (c.x > 3.5)
		{
			far_kept = true;
			Vec4f vc = om.mesh.vcolors[(sz)om.mesh.face_verts[f.start]];
			if (vc.y > vc.x + 0.2f && vc.y > vc.z + 0.2f) far_green = true;
		}
	}
	test::eq(has_gm, true);
	test::eq(has_sm, true);
	test::eq(far_kept, true);
	test::eq(far_green, true);
}

fn void test_softseam_shrine_example()
{
	char[] raw = file::load(mem, "examples/softseam_shrine.kiln")!!;
	defer alloc::free(mem, raw);

	Evaluator ev;
	ev.init(mem);
	defer ev.free();
	ev.set_base_dir("examples");

	EvalResult res = ev.eval((String)raw);
	defer res.free();
	assert(res.ok, "examples/softseam_shrine.kiln failed: %s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	foreach (&part : ev.scene.parts)
	{
		if (part.hidden || part.mesh.is_seam_deposit) continue;
		MeshInvariants inv = mesh::check_invariants(&part.mesh);
		assert(inv.ok, "part '%s' failed mesh invariants", part.name);
		test::eq(inv.watertight, true);
		test::gt(inv.volume, 0.0);
		test::eq(inv.degenerate_faces, (sz)0);
	}

	ScenePart* drift = ev.scene.find_part("seam_drift_0")!!;
	test::eq(drift.mesh.is_seam_deposit, true);
	MeshInvariants dinv = mesh::check_invariants(&drift.mesh);
	assert(dinv.ok, "seam_drift_0 failed mesh invariants");
	test::eq(dinv.watertight, true);
	test::eq(dinv.non_manifold_edges, (sz)0);
	test::eq(dinv.degenerate_faces, (sz)0);

	ScenePart* cap = ev.scene.find_part("seam_cap_0")!!;
	test::eq(cap.mesh.is_seam_deposit, true);
	test::gt(cap.mesh.faces.len(), (sz)0);
	MeshInvariants cinv = mesh::check_invariants(&cap.mesh);
	test::eq(cinv.nan_verts, (sz)0);
	test::eq(cinv.degenerate_faces, (sz)0);

	ScenePart* welded = ev.scene.find_part("outcrop_welded")!!;
	test::eq(welded.hidden, false);
	MeshInvariants winv = mesh::check_invariants(&welded.mesh);
	test::eq(winv.watertight, true);
	test::eq(welded.mesh.has_vmasks(), true);
	HashMap {MatId, bool} welded_mats;
	welded_mats.tinit(4);
	foreach (f : welded.mesh.faces) welded_mats[f.material] = true;
	test::ge(welded_mats.len(), (sz)2);

	ScenePart* ground = ev.scene.find_part("courtyard_ground")!!;
	test::eq(ground.mesh.has_vcolors(), true);
	test::eq(ground.mesh.vcolor_mode, mesh::VColorMode.TINT);
	test::eq(ground.mesh.has_vmasks(), true);
	sz rim_hits = 0;
	for (sz vi = 0; vi < ground.mesh.verts.len(); vi++)
	{
		Vec3d v = ground.mesh.verts[vi];
		if ((math::abs(v.x) > 4.05 || math::abs(v.z) > 3.25) && v.y > -0.05)
		{
			rim_hits++;
			test::lt(ground.mesh.vmasks[vi].x, 0.001f);
		}
	}
	assert(rim_hits >= 4, "expected top slab perimeter vertices on courtyard_ground (got %d)", rim_hits);

	test::gt(ev.scene.instances.len(), (sz)0);

	MatId stone_mid = ev.scene.find_material("m_ruin_stone")!!;
	TexProgram* stone_prog = ev.tex_programs.get_ref(stone_mid)!!;
	test::eq(stone_prog.uses_seams, true);

	SceneLintReport lint = mesh::lint_scene(&ev.scene, {}, mem);
	defer lint.free();
	foreach (&iss : lint.issues)
	{
		assert(
			iss.severity != "error" && iss.severity != "warning",
			"unexpected lint %s '%s' on '%s' / '%s': %s",
			iss.severity,
			iss.code,
			iss.part,
			iss.other_part,
			iss.message
		);
	}
}
