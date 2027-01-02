module kiln::seam_phase1_test @test;

import std::collections::list;
import std::collections::map;
import std::math;
import image;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::preview;

fn void test_seam_area_box_sphere_cylinder()
{
	Aabb3d box;
	box.expand({ -1.0, 0.0, -1.0 });
	box.expand({ 1.0, 2.0, 1.0 });
	SeamArea a_box = { .kind = BOX, .box = box };
	assert(a_box.contains({ 0.0, 1.0, 0.0 }), "box center should be inside");
	assert(!a_box.contains({ 1.5, 1.0, 0.0 }), "outside box without pad");
	assert(a_box.contains({ 1.4, 1.0, 0.0 }, 0.5), "inside box with pad");

	Aabb3d other;
	other.expand({ 1.3, 0.5, -0.5 });
	other.expand({ 2.0, 1.5, 0.5 });
	assert(!a_box.overlaps_aabb(other), "disjoint box");
	assert(a_box.overlaps_aabb(other, 0.4), "padded box overlap");

	SeamArea a_sph = { .kind = SPHERE, .center = { 0.0, 0.0, 0.0 }, .radius = 2.0 };
	assert(a_sph.contains({ 1.0, 1.0, 1.0 }), "inside sphere");
	assert(!a_sph.contains({ 2.5, 0.0, 0.0 }), "outside sphere");
	assert(a_sph.overlaps_aabb(other), "sphere overlaps other box");

	SeamArea a_cyl = {
		.kind = CYLINDER,
		.center = { 0.0, 0.0, 0.0 },
		.radius = 1.0,
		.min_y = 0.0,
		.max_y = 2.0,
	};
	assert(a_cyl.contains({ 0.5, 1.5, 0.5 }), "inside cylinder");
	assert(!a_cyl.contains({ 0.5, 2.5, 0.5 }), "above cylinder");
	assert(a_cyl.contains({ 0.5, 2.5, 0.5 }, 0.6), "above cylinder with pad");
	assert(!a_cyl.overlaps_aabb(other, 0.1), "cylinder misses box");
	assert(a_cyl.overlaps_aabb(other, 0.4), "cylinder overlaps padded box");
}

fn void test_seam_contact_field_nearest_and_tags()
{
	PolyMesh ground = mesh::prim_box(6.0, 0.4, 6.0, mem)!!;
	defer ground.free();
	mesh::op_move(&ground, 0.0, -0.2, 0.0);
	ground.set_region_tag("ground");

	PolyMesh wall = mesh::prim_box(2.0, 4.0, 0.5, mem)!!;
	defer wall.free();
	mesh::op_move(&wall, 0.0, 2.0, 0.0);
	wall.set_region_tag("wall");

	SceneContactField field;
	field.init(mem);
	defer field.free();

	int gid = field.add_polymesh(&ground, kmath::mat4d_identity());
	int wid = field.add_polymesh(&wall, kmath::mat4d_identity());
	field.build();
	assert(gid != wid, "distinct mesh ids");

	SeamContactHit base_hit = field.nearest_other({ 0.0, 0.0, 0.25 }, wid, "ground", 1.0);
	assert(base_hit.hit, "wall base touches ground");
	test::eq_approx(base_hit.dist, 0.0, delta: 1e-6);
	test::eq(base_hit.mesh_id, gid);

	SeamContactHit multi_hit = field.nearest_other({ 0.0, 0.0, 0.25 }, wid, "stone|ground", 1.0);
	assert(multi_hit.hit, "multi-tag filter matches ground");

	SeamContactHit miss_tag = field.nearest_other({ 0.0, 0.0, 0.25 }, wid, "wood", 1.0);
	assert(!miss_tag.hit, "unmatched tag returns miss");

	SeamContactHit top_hit = field.nearest_other({ 0.0, 4.0, 0.25 }, wid, "ground", 1.0);
	assert(!top_hit.hit, "wall top is beyond 1m search distance");

	SeamContactHit far_hit = field.nearest_other({ 0.0, 4.0, 0.25 }, wid, "ground", 10.0);
	assert(far_hit.hit, "wall top sees ground with 10m distance");
	test::eq_approx(far_hit.dist, 4.0, delta: 1e-6);
}

fn void test_seam_sky_exposure_under_overhang()
{
	PolyMesh floor = mesh::prim_box(10.0, 0.2, 10.0, mem)!!;
	defer floor.free();
	mesh::op_move(&floor, 0.0, -0.1, 0.0);

	PolyMesh roof = mesh::prim_box(4.0, 0.2, 4.0, mem)!!;
	defer roof.free();
	mesh::op_move(&roof, 0.0, 1.0, 0.0);

	SceneContactField field;
	field.init(mem);
	defer field.free();
	(void)field.add_polymesh(&floor, kmath::mat4d_identity());
	(void)field.add_polymesh(&roof, kmath::mat4d_identity());
	field.build();

	double open_sky = field.sky_exposure({ 4.0, 0.0, 4.0 }, { 0.0, 1.0, 0.0 }, -1, 24, 10.0);
	double covered_sky = field.sky_exposure({ 0.0, 0.0, 0.0 }, { 0.0, 1.0, 0.0 }, -1, 24, 10.0);
	assert(open_sky > 0.75, "open floor point sees most of the sky");
	assert(covered_sky < 0.35, "point beneath roof overhang is heavily occluded");
}

fn void test_seam_effective_width_angle_wind_overhang()
{
	Vec3d wind = { 1.0, 0.0, 0.0 };
	double w_lee = mesh::seam_effective_width(0.2, { 1.0, 0.0, 0.0 }, { 0.0, 1.0, 0.0 }, wind, 1.8, 0.5, 0.3);
	double w_wind = mesh::seam_effective_width(0.2, { -1.0, 0.0, 0.0 }, { 0.0, 1.0, 0.0 }, wind, 1.8, 0.5, 0.3);
	assert(w_lee > w_wind * 2.5, "lee side must be substantially wider than windward");

	double w_perp = mesh::seam_effective_width(0.2, { 1.0, 0.0, 0.0 }, { 0.0, 1.0, 0.0 }, { 0.0, 0.0, 0.0 }, 1.0, 1.0, 1.0, 1.5);
	double w_graz = mesh::seam_effective_width(0.2, { 0.0, 1.0, 0.0 }, { 0.0, 1.0, 0.0 }, { 0.0, 0.0, 0.0 }, 1.0, 1.0, 1.0, 1.5);
	assert(w_graz > w_perp * 2.0, "parallel/grazing contact widens seam");

	double w_over = mesh::seam_effective_width(0.2, { 0.0, -1.0, 0.0 }, { 0.0, 1.0, 0.0 }, { 0.0, 0.0, 0.0 }, 1.0, 1.0, 0.3, 1.5);
	assert(w_over < 0.2 * 0.5, "downward overhang suppresses seam width");
}

fn void test_seam_extract_contours_box_on_ground() => @pool()
{
	PolyMesh ground = mesh::prim_box(6.0, 0.4, 6.0, mem)!!;
	defer ground.free();
	mesh::op_move(&ground, 0.0, -0.2, 0.0);
	ground.set_region_tag("ground");

	PolyMesh pillar = mesh::prim_box(1.0, 2.0, 1.0, mem)!!;
	defer pillar.free();
	mesh::op_move(&pillar, 0.0, 0.9, 0.0); // penetrates 0.1m into ground for intersection test
	pillar.set_region_tag("stone");

	SceneContactField field;
	field.init(mem);
	defer field.free();
	(void)field.add_polymesh(&ground, kmath::mat4d_identity());
	(void)field.add_polymesh(&pillar, kmath::mat4d_identity());
	field.build();

	SeamArea all_area = { .kind = ALL };
	List {SeamContourLoop} loops = field.extract_seam_contours("stone", "ground", 0.01, all_area, mem);
	defer {
		foreach (&l : loops) l.free();
		loops.free();
	}
	assert(loops.len() >= 1, "expected at least one contour loop");
	double total_len = 0.0;
	foreach (&l : loops)
	{
		sz n = l.pts.len();
		for (sz i = 0; i + 1 < n; i++)
		{
			test::eq_approx(l.pts[i].y, 0.0, delta: 1e-3);
			Vec3d d = l.pts[i + 1] - l.pts[i];
			total_len += math::sqrt(d.dot(d));
		}
		if (l.closed && n >= 2)
		{
			Vec3d d = l.pts[0] - l.pts[n - 1];
			total_len += math::sqrt(d.dot(d));
		}
	}
	test::eq_approx(total_len, 4.0, delta: 0.05);
}

fn void test_seam_subdivide_local_and_conformal() => @pool()
{
	PolyMesh ground = mesh::prim_box(6.0, 0.4, 6.0, mem)!!;
	defer ground.free();
	mesh::op_move(&ground, 0.0, -0.2, 0.0);
	ground.set_region_tag("ground");

	PolyMesh wall = mesh::prim_box(2.0, 4.0, 0.4, mem)!!;
	defer wall.free();
	mesh::op_move(&wall, 0.0, 2.0, 0.0);
	wall.set_region_tag("wall");

	SceneContactField field;
	field.init(mem);
	defer field.free();
	(void)field.add_polymesh(&ground, kmath::mat4d_identity());
	int wid = field.add_polymesh(&wall, kmath::mat4d_identity());
	field.build();

	sz before_faces = wall.faces.len();
	SeamArea all_area = { .kind = ALL };
	sz added = mesh::op_seam_subdivide(&wall, kmath::mat4d_identity(), &field, wid, "ground", "", all_area, 0.35, 0.15, 4000);
	assert(added > 0, "wall near ground should subdivide");
	assert(wall.faces.len() > before_faces, "face count must grow");
	assert(wall.faces.len() <= 4000, "max_tris cap respected");
	assert(wall.has_uvs(), "UVs must be preserved after seam subdivision");

	// Verify conformal topology: every undirected edge is shared by at most 2 faces, and no NaNs.
	foreach (v : wall.verts) assert(kmath::is_finite_vec3d(v), "no non-finite vertices");
	HashMap {ulong, int} edge_counts;
	edge_counts.tinit(wall.faces.len() * 2 + 16);
	foreach (fi, f : wall.faces)
	{
		for (sz k = 0; k < f.count; k++)
		{
			uint a = wall.face_verts[f.start + k];
			uint b = wall.face_verts[f.start + (k + 1) % f.count];
			ulong key = a < b ? (((ulong)a << 32) | (ulong)b) : (((ulong)b << 32) | (ulong)a);
			int prev = edge_counts[key] ?? 0;
			edge_counts[key] = prev + 1;
		}
	}
	edge_counts.@each_entry(; entry)
	{
		assert(entry.value == 2, "refined box must remain watertight 2-manifold without T-junctions");
	};

	// Check bottom region has finer faces than top.
	sz low_faces = 0;
	sz high_faces = 0;
	foreach (fi, f : wall.faces)
	{
		Vec3d c = mesh::face_centroid(&wall, fi);
		if (c.y < 0.5) low_faces++;
		if (c.y > 3.5) high_faces++;
	}
	assert(low_faces > high_faces * 2, "refinement should concentrate near the ground seam");
}

fn void test_dsl_apply_seams_pipe_and_scene_blend_shade()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`
ground = box(8, 0.4, 8) | move(0, -0.2, 0) | tag("ground")
wall_a = box(1.5, 4.0, 0.4) | move(-2.0, 2.0, 0.0) | tag("wall")
wall_b = box(1.5, 4.0, 0.4) | move(2.0, 2.0, 0.0) | tag("wall")

alley = group(ground=ground, wall_a=wall_a, wall_b=wall_b)
  | apply_seams(
      area = by_box((-4.0, -0.5, -2.0), (0.0, 1.0, 2.0)),
      wind = (1, 0, 0),
      rules = [
        seam_blend(
          between = ("wall", "ground"),
          reach = 0.45,
          climb = 0.3,
          noise = 0.0,
          blur = 0,
          channel = "r",
          edge_len = 0.25
        )
      ]
    )

shade_box = box(1.0, 3.0, 1.0) | move(0.0, 1.5, 0.0) | tag("stone")
floor_s = box(4.0, 0.2, 4.0) | move(0.0, -0.1, 0.0) | tag("ground")
apply_seams(
  area = all,
  rules = [
    seam_shade(
      between = ("stone", "ground"),
      reach = 0.5,
      shade = 0.6,
      noise = 0.0,
      blur = 0,
      edge_len = 0.25
    )
  ]
)
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "eval failed: %s", res.error);

	SceneNamedGroup* ng = ev.scene.find_group("alley")!!;
	PolyMesh* wa = null;
	PolyMesh* wb = null;
	foreach (&c : ng.group.children)
	{
		if (c.name == "wall_a") wa = &c.mesh;
		if (c.name == "wall_b") wb = &c.mesh;
	}
	assert(wa != null && wb != null, "alley must contain wall_a and wall_b");
	assert(wa.has_vcolors() && wa.vcolor_mode == MASK, "wall_a should receive MASK vcolors");

	float max_low_a = 0.0f;
	float max_high_a = 0.0f;
	foreach (i, v : wa.verts)
	{
		if (v.y < 0.05) max_low_a = math::max(max_low_a, wa.vcolors[i].x);
		if (v.y > 3.5) max_high_a = math::max(max_high_a, wa.vcolors[i].x);
	}
	assert(max_low_a > 0.5f, "wall_a base inside area must be strongly painted");
	assert(max_high_a < 0.05f, "wall_a top must stay unpainted");

	if (wb.has_vcolors())
	{
		float max_b = 0.0f;
		foreach (c : wb.vcolors) max_b = math::max(max_b, c.x);
		assert(max_b < 0.05f, "wall_b outside area must stay unpainted");
	}

	ScenePart* sp = ev.scene.find_part("shade_box")!!;
	assert(sp.mesh.has_vcolors() && sp.mesh.vcolor_mode == TINT, "shade_box should carry TINT vcolors");
	float min_low_lum = 1.0f;
	float min_high_lum = 1.0f;
	foreach (i, v : sp.mesh.verts)
	{
		float lum = sp.mesh.vcolors[i].x;
		if (v.y < 0.05) min_low_lum = math::min(min_low_lum, lum);
		if (v.y > 2.5) min_high_lum = math::min(min_high_lum, lum);
	}
	assert(min_low_lum < 0.6f, "shade_box base must be darkened");
	assert(min_high_lum > 0.95f, "shade_box top must remain unshaded");
}

fn void test_dsl_paint_vcolor_contact_and_sky()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`
floor = box(6, 0.2, 6) | move(0, -0.1, 0) | tag("ground")
roof = box(2.0, 0.2, 2.0) | move(0, 1.0, 0) | tag("roof")
pillar = box(0.6, 2.0, 0.6) | move(2.0, 1.0, 0.0)
  | paint_vcolor(channel="r", by="contact", target=floor, reach=0.45)
sky_pad = box(6, 0.1, 6) | subdivide(2) | move(0, 0.05, 0)
  | paint_vcolor(channel="g", by="sky", target=roof, sky_rays=16)
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "eval failed: %s", res.error);

	ScenePart* pil = ev.scene.find_part("pillar")!!;
	assert(pil.mesh.has_vcolors(), "pillar must have vcolors");
	float low_r = 0.0f;
	float high_r = 0.0f;
	foreach (i, v : pil.mesh.verts)
	{
		if (v.y < 0.05) low_r = math::max(low_r, pil.mesh.vcolors[i].x);
		if (v.y > 1.9) high_r = math::max(high_r, pil.mesh.vcolors[i].x);
	}
	assert(low_r > 0.8f && high_r < 0.05f, "contact paint_vcolor must fade with distance from floor");

	ScenePart* pad = ev.scene.find_part("sky_pad")!!;
	assert(pad.mesh.has_vcolors(), "sky_pad must have vcolors");
	float min_center_g = 1.0f;
	float max_edge_g = 0.0f;
	foreach (i, v : pad.mesh.verts)
	{
		if (v.y > 0.08 && math::abs(v.x) < 0.3 && math::abs(v.z) < 0.3)
		{
			min_center_g = math::min(min_center_g, pad.mesh.vcolors[i].y);
		}
		if (v.y > 0.08 && (math::abs(v.x) > 2.5 || math::abs(v.z) > 2.5))
		{
			max_edge_g = math::max(max_edge_g, pad.mesh.vcolors[i].y);
		}
	}
	assert(max_edge_g > min_center_g + 0.3f, "sky exposure must be lower beneath roof than at open edge");
}

fn void test_preview_channel_vcolor_renders()
{
	test::eq(preview::parse_channel("vcolor")!!, PreviewChannel.VCOLOR);
	test::eq(preview::parse_channel("mask")!!, PreviewChannel.VCOLOR);

	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`
floor = box(6, 0.2, 6) | move(0, -0.1, 0) | tag("ground")
wall = box(2.0, 2.0, 0.4) | move(0, 1.0, 0) | tag("wall")
apply_seams(
  area = all,
  rules = [seam_blend(between=("wall", "ground"), reach=0.6, noise=0.0, blur=0, channel="r", edge_len=0.25)]
)
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "eval failed: %s", res.error);

	PreviewOptions opts = {
		.view = FRONT,
		.width = 96,
		.height = 96,
		.channel = VCOLOR,
	};
	image::Image img = preview::render_scene_image(&ev.scene, opts, mem)!!;
	defer img.free();

	sz px_count = (sz)img.width * (sz)img.height;
	bool saw_red_seam = false;
	bool saw_dark_unpainted = false;
	for (sz i = 0; i < px_count; i++)
	{
		char r = img.pixels[i * 3 + 0];
		char g = img.pixels[i * 3 + 1];
		char b = img.pixels[i * 3 + 2];
		if ((int)r > (int)g + 60 && (int)r > (int)b + 60) saw_red_seam = true;
		if (r < 50 && g < 50 && b < 60 && r > 5) saw_dark_unpainted = true;
	}
	assert(saw_red_seam, "vcolor preview should show red painted seam band");
	assert(saw_dark_unpainted, "vcolor preview should show dark slate on unpainted faces");
}
