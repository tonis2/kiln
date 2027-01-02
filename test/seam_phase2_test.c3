module kiln::seam_phase2_test @test;

import std::collections::list;
import std::collections::map;
import std::math;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;

fn void test_seam_drift_box_on_ground_watertight_and_lee_asymmetry() => @pool()
{
	PolyMesh ground = mesh::prim_box(8.0, 0.4, 8.0, mem)!!;
	defer ground.free();
	mesh::op_move(&ground, 0.0, -0.2, 0.0);
	ground.set_region_tag("ground");

	PolyMesh pillar = mesh::prim_box(1.0, 2.0, 1.0, mem)!!;
	defer pillar.free();
	mesh::op_move(&pillar, 0.0, 0.9, 0.0); // slight embed gives clean intersection contour at y = 0
	pillar.set_region_tag("stone");

	SceneContactField field;
	field.init(mem);
	defer field.free();
	(void)field.add_polymesh(&ground, kmath::mat4d_identity());
	(void)field.add_polymesh(&pillar, kmath::mat4d_identity());
	field.build();

	SeamRule rule = mesh::default_seam_drift_rule();
	rule.target_tag = "stone";
	rule.other_tag = "ground";
	rule.reach = 0.35;
	rule.height = 0.14;
	rule.lee = 1.8;
	rule.windward = 0.4;
	rule.noise_amp = 0.0;
	rule.edge_len = 0.12;
	SeamApplyOpts opts = {
		.area = { .kind = ALL },
		.wind = { 1.0, 0.0, 0.0 },
		.rules = (&rule)[0:1],
	};

	PolyMesh drift = mesh::build_seam_drift_mesh(&field, opts, rule, mem);
	defer drift.free();

	assert(!drift.is_empty(), "drift mesh should be generated around pillar base");
	assert(drift.is_seam_deposit, "drift mesh must be marked is_seam_deposit");
	assert(drift.has_uvs(), "drift mesh must have world-scale UVs");

	Aabb3d bb = drift.aabb();
	double lee_ext = bb.max.x - 0.5;
	double wind_ext = -0.5 - bb.min.x;
	assert(lee_ext > wind_ext * 2.0, "lee (+X) drift must extend much farther than windward (-X)");

	HashMap {ulong, int} edge_counts;
	edge_counts.tinit(drift.faces.len() * 2 + 16);
	foreach (f : drift.faces)
	{
		for (sz k = 0; k < f.count; k++)
		{
			uint a = drift.face_verts[f.start + k];
			uint b = drift.face_verts[f.start + (k + 1) % f.count];
			ulong key = a < b ? (((ulong)a << 32) | (ulong)b) : (((ulong)b << 32) | (ulong)a);
			edge_counts[key] = (edge_counts[key] ?? 0) + 1;
		}
	}
	edge_counts.@each_entry(; entry)
	{
		assert(entry.value == 2, "drift mesh must be watertight 2-manifold");
	};
}

fn void test_seam_cap_ledge_and_overhang_shelter()
{
	PolyMesh block = mesh::prim_box(2.0, 1.0, 2.0, mem)!!;
	defer block.free();
	mesh::op_move(&block, 0.0, 0.5, 0.0);
	block.set_region_tag("stone");

	PolyMesh overhang = mesh::prim_box(1.5, 0.2, 2.5, mem)!!;
	defer overhang.free();
	mesh::op_move(&overhang, -0.8, 1.35, 0.0); // shadows left half (-X) closely
	overhang.set_region_tag("roof");

	SceneContactField field;
	field.init(mem);
	defer field.free();
	(void)field.add_polymesh(&block, kmath::mat4d_identity());
	(void)field.add_polymesh(&overhang, kmath::mat4d_identity());
	field.build();

	SeamRule rule = mesh::default_seam_cap_rule();
	rule.target_tag = "stone";
	rule.min_up = 0.55;
	rule.shelter = 0.0;
	rule.foot = 0.0;
	rule.thick = 0.04;
	rule.clump = 0.20;
	rule.fray = 0.15;
	rule.threshold = 0.45;
	rule.tuck = 0.004;
	SeamApplyOpts opts = {
		.area = { .kind = ALL },
		.rules = (&rule)[0:1],
	};

	PolyMesh cap = mesh::build_seam_cap_mesh(&field, opts, rule, mem);
	defer cap.free();

	assert(!cap.is_empty(), "exposed stone ledge should generate a cap mesh");
	assert(cap.is_seam_deposit, "cap mesh must be marked is_seam_deposit");
	assert(cap.has_uvs(), "cap mesh must have world-scale UVs");

	Aabb3d bb = cap.aabb();
	assert(bb.max.y > 1.01, "cap interior must dome above the stone top y=1.0");
	assert(bb.min.y < 1.0 && bb.min.y > 0.98, "cap outer rim must tuck slightly below y=1.0");
}

fn void test_seam_conform_ground_pullup_scour_and_tail()
{
	PolyMesh ground = mesh::prim_box(6.0, 0.4, 6.0, mem)!!;
	defer ground.free();
	mesh::op_move(&ground, 0.0, -0.2, 0.0);
	ground.set_region_tag("ground");

	PolyMesh pillar = mesh::prim_box(1.0, 2.0, 1.0, mem)!!;
	defer pillar.free();
	mesh::op_move(&pillar, 0.0, 1.0, 0.0);
	pillar.set_region_tag("stone");

	SceneContactField field;
	field.init(mem);
	defer field.free();
	int gid = field.add_polymesh(&ground, kmath::mat4d_identity());
	(void)field.add_polymesh(&pillar, kmath::mat4d_identity());
	field.build();

	SeamRule rule = mesh::default_seam_conform_rule();
	rule.target_tag = "ground";
	rule.other_tag = "stone";
	rule.reach = 0.6;
	rule.height = 0.10;
	rule.scour = 0.8;
	rule.tail = 1.6;
	rule.noise_amp = 0.0;
	rule.edge_len = 0.25;
	rule.blur = 0;
	SeamApplyOpts opts = {
		.area = { .kind = ALL },
		.wind = { 1.0, 0.0, 0.0 },
		.rules = (&rule)[0:1],
	};

	SeamApplyStats stats;
	mesh::op_seam_conform_mesh(&ground, kmath::mat4d_identity(), &field, gid, opts, rule, &stats);
	assert(stats.verts_conformed > 0, "ground vertices near pillar must conform");

	double max_lee_y = -1.0;
	double max_wind_y = -1.0;
	double min_bot_y = 0.0;
	foreach (v : ground.verts)
	{
		if (v.y < -0.35) min_bot_y = math::min(min_bot_y, v.y);
		if (v.y < -0.2) continue;
		if (v.x > 0.65 && v.x < 1.25 && math::abs(v.z) < 0.4)
		{
			if (v.y > max_lee_y) max_lee_y = v.y;
		}
		if (v.x < -0.65 && v.x > -1.25 && math::abs(v.z) < 0.4)
		{
			if (v.y > max_wind_y) max_wind_y = v.y;
		}
	}
	assert(max_lee_y > max_wind_y + 0.01, "lee tail (+X) should rise higher than windward scour (-X)");
	test::eq_approx(min_bot_y, -0.4, delta: 1e-6);
}

fn void test_seam_dsl_drift_cap_conform_and_instances()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`
material sand = pbr("#d4b483", rough=0.92)
material moss = pbr("#4d6b2b", rough=0.95)

ground = box(8, 0.4, 8) | move(0, -0.2, 0) | tag("ground")
_pillar_proto = box(0.8, 1.6, 0.8) | move(0, 0.72, 0) | tag("stone")
pillars = instances(_pillar_proto, [(-1.5, 0, 0), (1.5, 0, 0)])

apply_seams(
  area = all,
  wind = (1, 0, 0),
  rules = [
    seam_conform(between=("ground", "stone"), reach=0.5, height=0.06, scour=0.3, edge_len=0.35),
    seam_drift(between=("stone", "ground"), reach=0.30, height=0.10, edge_len=0.15, material=sand, name="sand_drifts"),
    seam_cap(on="stone", min_up=0.6, thick=0.03, clump=0.2, threshold=0.35, material=moss, name="moss_caps"),
  ]
)

blk_g = box(3, 0.2, 3) | move(0, -0.1, 0) | tag("ground")
blk_w = box(0.8, 1.2, 0.8) | move(0, 0.5, 0) | tag("brick")
dressed_grp = group(g=blk_g, w=blk_w)
  | apply_seams(
      area = all,
      rules = [seam_drift(between=("brick", "ground"), reach=0.25, height=0.09, edge_len=0.15, material=sand, name="grp_drift")]
    )
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "eval failed: %s", res.error);

	ScenePart* drifts = ev.scene.find_part("sand_drifts")!!;
	assert(!drifts.mesh.is_empty() && drifts.mesh.is_seam_deposit, "scene sand_drifts part must exist");
	MatId sand_id = ev.scene.find_material("sand")!!;
	assert(drifts.mesh.faces[0].material == sand_id, "sand_drifts must use sand material");

	ScenePart* caps = ev.scene.find_part("moss_caps")!!;
	assert(!caps.mesh.is_empty() && caps.mesh.is_seam_deposit, "scene moss_caps part must exist");
	MatId moss_id = ev.scene.find_material("moss")!!;
	assert(caps.mesh.faces[0].material == moss_id, "moss_caps must use moss material");

	SceneNamedGroup* ng = ev.scene.find_group("dressed_grp")!!;
	bool found_grp_drift = false;
	foreach (&c : ng.group.children)
	{
		if (c.name == "grp_drift" && c.kind == MESH && !c.mesh.is_empty() && c.mesh.is_seam_deposit)
		{
			found_grp_drift = true;
		}
	}
	assert(found_grp_drift, "piped group must contain generated grp_drift child");
}

fn void test_seam_deposit_lint_no_false_zfight_or_intersect()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`
material sand = pbr("#d4b483", rough=0.92)
material moss = pbr("#4d6b2b", rough=0.95)

ground = box(6, 0.4, 6) | move(0, -0.2, 0) | tag("ground")
wall = box(2.0, 1.5, 0.6) | move(0, 0.75, 0) | tag("stone")

apply_seams(
  area = all,
  rules = [
    seam_drift(between=("stone", "ground"), reach=0.30, height=0.10, edge_len=0.15, material=sand, name="wall_drift"),
    seam_cap(on="stone", min_up=0.6, thick=0.03, clump=0.2, threshold=0.3, material=moss, name="wall_cap"),
  ]
)
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "eval failed: %s", res.error);

	SceneLintReport rep = mesh::lint_scene(&ev.scene, {}, mem);
	defer rep.free();

	foreach (&iss : rep.issues)
	{
		bool touches_deposit = iss.part == "wall_drift" || iss.other_part == "wall_drift"
			|| iss.part == "wall_cap" || iss.other_part == "wall_cap";
		if (!touches_deposit) continue;
		assert(iss.code != "z_fighting", "deposit must not trigger z_fighting lint");
		assert(iss.code != "intersecting", "deposit must not trigger intersecting lint");
		assert(iss.code != "floating", "deposit must not trigger floating lint");
		assert(iss.code != "non_watertight", "deposit must not trigger non_watertight lint");
	}
}

fn void test_seam_drift_open_loop_and_boulder_watertight()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`
import "std/organic.kiln"
material sand = pbr("#d4b483", rough=0.92)
ground = box(4.0, 0.4, 4.0) | move(0, -0.2, 0) | tag("ground")
edge_wall = box(2.4, 1.4, 0.5) | move(1.7, 0.65, 0.0) | tag("stone")
boulder = rock_boulder(r=0.55, seed=11, amp=0.10, freq=2.3, res=22, target_tris=200) | move(-0.7, -0.02, 0.2) | tag("stone")
apply_seams(
  area = all,
  wind = (0.9, 0.0, 0.4),
  rules = [seam_drift(between=("stone", "ground"), reach=0.35, height=0.12, edge_len=0.14, material=sand, name="mixed_drift")]
)
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "eval failed: %s", res.error);

	ScenePart* drift = ev.scene.find_part("mixed_drift")!!;
	assert(!drift.mesh.is_empty() && drift.mesh.is_seam_deposit, "expected deposit mesh");
	MeshInvariants inv = mesh::check_invariants(&drift.mesh);
	test::eq(inv.watertight, true);
	test::eq(inv.non_manifold_edges, (sz)0);
	test::eq(inv.degenerate_faces, (sz)0);
}

fn void test_seam_blend_blur_does_not_bleed_to_far_corners()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`
ground = box(8.0, 0.4, 8.0) | move(0, -0.2, 0) | tag("ground") | tint("#dfd2be")
pillar = box(1.0, 2.0, 1.0) | move(0, 0.98, 0) | tag("stone")
apply_seams(
  area = all,
  rules = [seam_blend(between=("ground", "stone"), channel="r", reach=0.4, edge_len=0.2, blur=2)]
)
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "eval failed: %s", res.error);

	ScenePart* gp = ev.scene.find_part("ground")!!;
	assert(gp.mesh.has_vmasks(), "expected COLOR_1 vmasks on tinted ground");
	sz corner_hits = 0;
	for (sz vi = 0; vi < gp.mesh.verts.len(); vi++)
	{
		Vec3d v = gp.mesh.verts[vi];
		if (math::abs(v.x) > 3.9 && math::abs(v.z) > 3.9 && v.y > -0.05)
		{
			corner_hits++;
			test::lt(gp.mesh.vmasks[vi].x, 0.001f);
		}
	}
	assert(corner_hits == 4, "expected 4 top slab corners (got %d)", corner_hits);
}

fn void test_seam_conform_lint_allows_shallow_mound_and_catches_deep_embed()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`
ground = box(8.0, 0.4, 8.0) | move(0, -0.2, 0) | tag("ground")
shallow_rock = box(0.8, 0.8, 0.8) | move(-1.5, 0.4, 0.0) | tag("rock")
deep_box = box(0.8, 1.0, 0.8) | move(2.0, 0.2, 0.0) | tag("brick")
apply_seams(
  area = all,
  rules = [seam_conform(between=("ground", "rock"), reach=0.5, height=0.06, scour=0.2, edge_len=0.25)]
)
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "eval failed: %s", res.error);

	ScenePart* gp = ev.scene.find_part("ground")!!;
	test::eq(gp.mesh.is_seam_conformed, true);

	SceneLintReport rep = mesh::lint_scene(&ev.scene, {}, mem);
	defer rep.free();

	bool saw_deep_intersect = false;
	foreach (&iss : rep.issues)
	{
		bool touches_shallow = (iss.part == "ground" && iss.other_part == "shallow_rock")
			|| (iss.part == "shallow_rock" && iss.other_part == "ground");
		if (touches_shallow)
		{
			test::ne(iss.code, "intersecting");
		}
		bool touches_deep = (iss.part == "ground" && iss.other_part == "deep_box")
			|| (iss.part == "deep_box" && iss.other_part == "ground");
		if (touches_deep && iss.code == "intersecting")
		{
			saw_deep_intersect = true;
		}
	}
	test::eq(saw_deep_intersect, true);
}

fn void test_seam_subdivide_catches_prop_and_piercing_pole_inside_large_ground_quad()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`
ground = box(12.0, 0.4, 12.0) | move(0, -0.2, 0) | tag("ground") | tint("#e0d6c2")
quad_rock = box(0.6, 0.6, 0.6) | move(-2.5, 0.3, 1.5) | tag("rock")
pole = box(0.16, 4.0, 0.16) | move(2.7, 0.0, -1.8) | tag("wood")
apply_seams(
  area = all,
  rules = [
    seam_conform(between=("ground", "rock"), reach=0.45, height=0.06, edge_len=0.25),
    seam_blend(between=("ground", "rock|wood"), channel="r", reach=0.4, edge_len=0.22, blur=1),
  ]
)
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "eval failed: %s", res.error);

	ScenePart* gp = ev.scene.find_part("ground")!!;
	test::eq(gp.mesh.is_seam_conformed, true);
	test::eq(gp.mesh.has_vmasks(), true);

	double rock_max_y = -1.0;
	float rock_max_m = 0.0f;
	float pole_max_m = 0.0f;
	sz rim_hits = 0;
	for (sz vi = 0; vi < gp.mesh.verts.len(); vi++)
	{
		Vec3d v = gp.mesh.verts[vi];
		float mk = gp.mesh.vmasks[vi].x;
		if ((math::abs(v.x) > 5.95 || math::abs(v.z) > 5.95) && v.y > -0.05)
		{
			rim_hits++;
			test::lt(mk, 0.001f);
			test::lt(math::abs(v.y), 1e-4);
		}
		if (v.y > -0.05)
		{
			double dr = math::sqrt((v.x + 2.5) * (v.x + 2.5) + (v.z - 1.5) * (v.z - 1.5));
			if (dr < 0.85)
			{
				if (v.y > rock_max_y) rock_max_y = v.y;
				if (mk > rock_max_m) rock_max_m = mk;
			}
			double dp = math::sqrt((v.x - 2.7) * (v.x - 2.7) + (v.z + 1.8) * (v.z + 1.8));
			if (dp < 0.6)
			{
				if (mk > pole_max_m) pole_max_m = mk;
			}
		}
	}
	assert(rim_hits >= 4, "expected ground slab perimeter verts (got %d)", rim_hits);
	test::gt(rock_max_y, 0.015);
	test::gt(rock_max_m, 0.35f);
	test::gt(pole_max_m, 0.35f);
}
