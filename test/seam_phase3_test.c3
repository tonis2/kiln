module kiln::seam_phase3_test @test;

import std::collections::list;
import std::math;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;

fn void test_seam_litter_contact_clustering_poisson_and_lee() => @pool()
{
	PolyMesh ground = mesh::prim_box(8.0, 0.4, 8.0, mem)!!;
	defer ground.free();
	mesh::op_move(&ground, 0.0, -0.2, 0.0);
	ground.set_region_tag("ground");

	PolyMesh pillar = mesh::prim_box(1.0, 2.0, 1.0, mem)!!;
	defer pillar.free();
	mesh::op_move(&pillar, 0.0, 0.9, 0.0);
	pillar.set_region_tag("stone");

	SceneContactField field;
	field.init(mem);
	defer field.free();
	(void)field.add_polymesh(&ground, kmath::mat4d_identity());
	(void)field.add_polymesh(&pillar, kmath::mat4d_identity());
	field.build();

	mesh::ProtoId[1] protos = { 0 };
	SeamRule rule = mesh::default_seam_litter_rule();
	rule.target_tag = "stone";
	rule.other_tag = "ground";
	rule.litter_protos = protos[..];
	rule.reach = 0.45;
	rule.density = 40.0;
	rule.min_dist = 0.09;
	rule.lee_bias = 0.85;
	rule.patch = 0.0;
	rule.seed = 42;
	SeamApplyOpts opts = {
		.area = { .kind = ALL },
		.wind = { 1.0, 0.0, 0.0 },
		.rules = (&rule)[0:1],
	};

	List {SeamLitterPlacementSet} sets = mesh::build_seam_litter_sets(&field, opts, rule, mem);
	defer {
		foreach (&ps : sets) ps.free();
		sets.free();
	}
	assert(sets.len() == 1, "expected one populated litter placement set");
	sz n = sets[0].transforms.len();
	assert(n >= 10, "expected plenty of litter placements around pillar");

	double sum_d = 0.0;
	sz lee_cnt = 0;
	sz wind_cnt = 0;
	for (sz i = 0; i < n; i++)
	{
		Vec3d pi = sets[0].transforms[i].translation;
		if (pi.x > 0.5) lee_cnt++;
		if (pi.x < -0.5) wind_cnt++;
		double dx = math::max(math::abs(pi.x) - 0.5, 0.0);
		double dz = math::max(math::abs(pi.z) - 0.5, 0.0);
		sum_d += math::sqrt(dx * dx + dz * dz);
		for (sz j = i + 1; j < n; j++)
		{
			Vec3d d = sets[0].transforms[j].translation - pi;
			assert(math::sqrt(d.dot(d)) >= 0.09 - 1e-6, "Poisson min_dist violated");
		}
	}
	assert((sum_d / (double)n) < 0.25, "placements should cluster near the pillar base");
	assert(lee_cnt > wind_cnt, "lee side (+X) should hold more litter than windward (-X)");

	// Area filter restricts placements to -X/+Z quadrant.
	Aabb3d box;
	box.expand({ -2.0, -0.5, 0.0 });
	box.expand({ 0.0, 1.0, 2.0 });
	SeamApplyOpts sub_opts = {
		.area = { .kind = BOX, .box = box },
		.wind = { 1.0, 0.0, 0.0 },
		.rules = (&rule)[0:1],
	};
	List {SeamLitterPlacementSet} sub_sets = mesh::build_seam_litter_sets(&field, sub_opts, rule, mem);
	defer {
		foreach (&ps : sub_sets) ps.free();
		sub_sets.free();
	}
	foreach (&ps : sub_sets)
	{
		foreach (&tr : ps.transforms)
		{
			assert(sub_opts.area.contains(tr.translation, 0.02), "litter must remain inside BOX area");
		}
	}
}

fn void test_seam_litter_wall_lean_and_determinism()
{
	PolyMesh ground = mesh::prim_box(6.0, 0.4, 6.0, mem)!!;
	defer ground.free();
	mesh::op_move(&ground, 0.0, -0.2, 0.0);
	ground.set_region_tag("ground");

	PolyMesh pillar = mesh::prim_box(1.0, 2.0, 1.0, mem)!!;
	defer pillar.free();
	mesh::op_move(&pillar, 0.0, 0.9, 0.0);
	pillar.set_region_tag("stone");

	SceneContactField field;
	field.init(mem);
	defer field.free();
	(void)field.add_polymesh(&ground, kmath::mat4d_identity());
	(void)field.add_polymesh(&pillar, kmath::mat4d_identity());
	field.build();

	mesh::ProtoId[1] protos = { 0 };
	SeamRule rule = mesh::default_seam_litter_rule();
	rule.target_tag = "stone";
	rule.other_tag = "ground";
	rule.litter_protos = protos[..];
	rule.reach = 0.14;
	rule.density = 30.0;
	rule.min_dist = 0.06;
	rule.lean = 0.85;
	rule.patch = 0.0;
	rule.seed = 7;
	SeamApplyOpts opts = { .area = { .kind = ALL }, .rules = (&rule)[0:1] };

	List {SeamLitterPlacementSet} a = mesh::build_seam_litter_sets(&field, opts, rule, mem);
	defer { foreach (&ps : a) ps.free(); a.free(); }
	List {SeamLitterPlacementSet} b = mesh::build_seam_litter_sets(&field, opts, rule, mem);
	defer { foreach (&ps : b) ps.free(); b.free(); }
	assert(a.len() == 1 && b.len() == 1 && a[0].transforms.len() == b[0].transforms.len(), "deterministic count");
	assert(a[0].transforms[0].translation == b[0].transforms[0].translation, "deterministic first position");

	bool saw_lean = false;
	foreach (&tr : a[0].transforms)
	{
		Vec3d up = kmath::quat_rotate_vec3d(tr.rotation, { 0.0, 1.0, 0.0 });
		Vec3d p = tr.translation;
		Vec3d out_xz = kmath::vec3d_safe_norm({ p.x, 0.0, p.z });
		if (up.dot(out_xz) > 0.05) saw_lean = true;
	}
	assert(saw_lean, "close litter items must lean outward away from the wall");

	rule.seed = 999;
	List {SeamLitterPlacementSet} c = mesh::build_seam_litter_sets(&field, opts, rule, mem);
	defer { foreach (&ps : c) ps.free(); c.free(); }
	assert(c.len() == 1 && c[0].transforms.len() > 0, "second seed produces placements");
	assert(c[0].transforms[0].translation != a[0].transforms[0].translation, "different seed changes layout");
}

fn void test_seam_dsl_litter_scene_and_group_instancing()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`
pebble_a = box(0.08, 0.05, 0.07) | ground()
pebble_b = box(0.06, 0.04, 0.06) | ground()

floor = box(6, 0.4, 6) | move(0, -0.2, 0) | tag("ground")
pillar = box(1.0, 2.0, 1.0) | move(0, 0.9, 0) | tag("stone")

apply_seams(
  area = all,
  wind = (1, 0, 0),
  rules = [
    seam_litter(
      between = ("stone", "ground"),
      items = [pebble_a, pebble_b],
      reach = 0.4,
      density = 22.0,
      min_dist = 0.08,
      scale = (0.7, 1.3),
      seed = 123,
      name = "cobble_litter"
    )
  ]
)

grp_g = box(3, 0.2, 3) | move(0, -0.1, 0) | tag("ground")
grp_w = box(0.8, 1.2, 0.8) | move(0, 0.5, 0) | tag("brick")
dressed = group(g=grp_g, w=grp_w)
  | apply_seams(
      area = all,
      rules = [
        seam_litter(
          between = ("brick", "ground"),
          items = [pebble_a],
          reach = 0.35,
          density = 18.0,
          name = "grp_litter"
        )
      ]
    )
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "eval failed: %s", res.error);

	sz total_scene_insts = 0;
	foreach (&ni : ev.scene.instances)
	{
		if (ni.name.starts_with("cobble_litter"))
		{
			total_scene_insts += ni.inst.transforms.len();
			foreach (&tr : ni.inst.transforms)
			{
				assert(tr.scale.x >= 0.69 && tr.scale.x <= 1.31, "scale within requested range");
			}
		}
	}
	assert(total_scene_insts > 0, "scene-level seam_litter must emit SceneInstanceSet(s)");

	SceneNamedGroup* ng = ev.scene.find_group("dressed")!!;
	sz grp_insts = 0;
	foreach (&c : ng.group.children)
	{
		if (c.kind == INSTANCES && c.name.starts_with("grp_litter") && c.inst != null)
		{
			grp_insts += c.inst.transforms.len();
		}
	}
	assert(grp_insts > 0, "piped group seam_litter must attach INSTANCES child");

	SceneLintReport rep = mesh::lint_scene(&ev.scene, {}, mem);
	defer rep.free();
	foreach (&iss : rep.issues)
	{
		assert(iss.code != "nan_verts", "no NaN verts in litter prototypes");
	}
}

fn void test_seam_litter_empty_when_no_contact()
{
	PolyMesh ground = mesh::prim_box(4.0, 0.2, 4.0, mem)!!;
	defer ground.free();
	mesh::op_move(&ground, 0.0, -0.1, 0.0);
	ground.set_region_tag("ground");

	PolyMesh floating = mesh::prim_box(1.0, 1.0, 1.0, mem)!!;
	defer floating.free();
	mesh::op_move(&floating, 0.0, 5.0, 0.0);
	floating.set_region_tag("stone");

	SceneContactField field;
	field.init(mem);
	defer field.free();
	(void)field.add_polymesh(&ground, kmath::mat4d_identity());
	(void)field.add_polymesh(&floating, kmath::mat4d_identity());
	field.build();

	mesh::ProtoId[1] protos = { 0 };
	SeamRule rule = mesh::default_seam_litter_rule();
	rule.target_tag = "stone";
	rule.other_tag = "ground";
	rule.litter_protos = protos[..];
	rule.reach = 0.3;
	SeamApplyOpts opts = { .area = { .kind = ALL }, .rules = (&rule)[0:1] };

	List {SeamLitterPlacementSet} sets = mesh::build_seam_litter_sets(&field, opts, rule, mem);
	defer { foreach (&ps : sets) ps.free(); sets.free(); }
	test::eq(sets.len(), (sz)0);
}
