<*
 Phase 4 tests for SoftSeam: lazy baked Tex-Pipe seam channels (`seam_dist`, `seam_dot`,
 `ground_dist`, `sky_exposure`), `std/seams.kiln` presets & modifiers, `seam_join` rock
 outcrop welding, rigid-reuse opt-out, and `lang::get_spec("seams")` token budget.
*>
module kiln::seam_phase4_test @test;

import std::collections::list;
import std::collections::map;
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
		"    seams_sand_edges(between=(\"stone\", \"ground\"), reach=0.32, height=0.10, mat=m_sand),\n"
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
