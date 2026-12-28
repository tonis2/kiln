module kiln_geo_pipe_test @test;

import std::core::test;
import std::core::mem::allocators;
import std::io::file;
import std::math;
import kiln::kmath;
import kiln::mesh;
import kiln::lang;
import kiln::glb;

fn void test_quat_basis_euler_and_slerp()
{
	// Orthonormal basis -> quat -> basis round-trip.
	Vec3d up = kmath::vec3d_safe_norm({ 0.25, 0.9, -0.3 });
	Vec3d fwd_raw = { 0.8, 0.1, 0.6 };
	Vec3d fwd = kmath::vec3d_safe_norm(fwd_raw - up * up.dot(fwd_raw));
	Vec3d right = kmath::vec3d_safe_norm(up.cross(fwd));

	Vec4d q = kmath::quat_from_basis(right, up, fwd);
	Vec3d rx = kmath::quat_rotate_vec3d(q, { 1.0, 0.0, 0.0 });
	Vec3d ry = kmath::quat_rotate_vec3d(q, { 0.0, 1.0, 0.0 });
	Vec3d rz = kmath::quat_rotate_vec3d(q, { 0.0, 0.0, 1.0 });
	test::eq_approx(rx.dot(right), 1.0, delta: 1e-6);
	test::eq_approx(ry.dot(up), 1.0, delta: 1e-6);
	test::eq_approx(rz.dot(fwd), 1.0, delta: 1e-6);

	// Euler <-> quat round-trip including near-gimbal pitch.
	Vec3d[3] eulers = {
		{ 18.0, -42.0, 27.0 },
		{ -35.0, 120.0, -15.0 },
		{ 0.0, 90.0, 33.0 },
	};
	foreach (deg : eulers)
	{
		Vec4d qe = kmath::quat_from_euler_deg(deg);
		Vec3d back = kmath::quat_to_euler_deg(qe);
		Vec4d qback = kmath::quat_from_euler_deg(back);
		test::gt(math::abs(qe.dot(qback)), 0.999999);
	}

	// Slerp midpoint between identity and 90 deg around +Y should be 45 deg around +Y.
	Vec4d q0 = kmath::quat_identity();
	Vec4d q90 = kmath::quat_from_euler_deg({ 0.0, 90.0, 0.0 });
	Vec4d q45 = kmath::quat_slerp(q0, q90, 0.5);
	Vec3d v = kmath::quat_rotate_vec3d(q45, { 0.0, 0.0, 1.0 });
	double inv_sqrt2 = 1.0 / math::sqrt(2.0);
	test::eq_approx(v.x, inv_sqrt2, delta: 1e-6);
	test::eq_approx(v.y, 0.0, delta: 1e-6);
	test::eq_approx(v.z, inv_sqrt2, delta: 1e-6);
}

fn void test_uv_project_offset_param()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`a = box(1.0, 1.0, 1.0) | uv_project("box", scale=0.5, flip_v=true)
b = box(1.0, 1.0, 1.0) | uv_project("box", scale=0.5, flip_v=true, offset=(1.25, -0.5))
c = box(1.0, 1.0, 1.0) | uv_project("planar", scale=1.0, axis=z, offset=0.75)
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	test::eq(res.ok, true);

	PolyMesh* ma = &ev.scene.find_part("a")!!.mesh;
	PolyMesh* mb = &ev.scene.find_part("b")!!.mesh;
	PolyMesh* mc = &ev.scene.find_part("c")!!.mesh;
	test::eq(ma.uvs.len(), mb.uvs.len());
	test::gt(ma.uvs.len(), (sz)0);
	for (sz i = 0; i < ma.uvs.len(); i++)
	{
		test::eq_approx((double)mb.uvs[i].x, (double)ma.uvs[i].x + 1.25, delta: 1e-5);
		test::eq_approx((double)mb.uvs[i].y, (double)ma.uvs[i].y - 0.5, delta: 1e-5);
	}
	test::gt(mc.uvs.len(), (sz)0);
}

fn void test_curve_generators_and_modifiers()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`_wall = box(4.0, 3.0, 0.4) | ground()
_l = curve_line((0, 0, 0), (4, 0, 0), segs=8)
_a = curve_arc(r=3.0, start=0, end=90, segs=12)
_c = curve_circle(r=2.0, segs=16)
_sp = curve_spiral(r0=0.5, r1=0.2, h=2.0, turns=2, segs=32)

_res = _l | curve_resample(spacing=0.5)
_tr = _l | curve_trim(start=0.25, end=0.75)
_off = _l | curve_offset(1.0)
_noisy = curve_line((-1.5, 0.2, 0.25), (1.5, 2.6, 0.25), segs=24)
  | project_curve(_wall, offset=0.015, segs=24)
  | curve_noise(amp=0.06, freq=2.0, target=_wall, offset=0.015, pin_ends=true, seed=7)

vine_stem = _noisy | curve_tube(r0=0.025, r1=0.008, segs=6)
ring_tube = _c | curve_tube(r=0.05, segs=6, closed=true)
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	test::eq(res.ok, true);

	Value* l = ev.vars.get_ref("_l")!!;
	test::eq(l.elems.len(), (sz)9);

	Value* a = ev.vars.get_ref("_a")!!;
	test::eq(a.elems.len(), (sz)13);

	Value* c = ev.vars.get_ref("_c")!!;
	test::eq(c.elems.len(), (sz)16);

	Value* sp = ev.vars.get_ref("_sp")!!;
	test::eq(sp.elems.len(), (sz)33);

	Value* tr = ev.vars.get_ref("_tr")!!;
	test::ge(tr.elems.len(), (sz)2);
	test::eq_approx(tr.elems.get_ref(0).elems.get_ref(0).num, 1.0, delta: 1e-6);
	test::eq_approx(tr.elems.get_ref(tr.elems.len() - 1).elems.get_ref(0).num, 3.0, delta: 1e-6);

	// curve_offset along +X with up=+Y shifts along (T x up) = (1,0,0) x (0,1,0) = (0,0,1).
	Value* off = ev.vars.get_ref("_off")!!;
	test::eq_approx(off.elems.get_ref(0).elems.get_ref(2).num, 1.0, delta: 1e-6);

	// Surface-snapped noisy vine stations must sit outside wall front face (z = 0.20 + 0.015).
	Value* noisy = ev.vars.get_ref("_noisy")!!;
	test::eq(noisy.elems.len(), (sz)25);
	foreach (&pt : *noisy.elems)
	{
		double z = pt.elems.get_ref(2).num;
		test::ge(z, 0.214);
	}

	PolyMesh* stem = &ev.scene.find_part("vine_stem")!!.mesh;
	test::eq(mesh::check_invariants(stem).watertight, true);
	test::gt(stem.tri_count(), (sz)40);

	PolyMesh* ring = &ev.scene.find_part("ring_tube")!!.mesh;
	test::eq(mesh::check_invariants(ring).watertight, true);
}

fn void test_sample_curve_rows_and_instances_interop()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`_road = curve_line((0, 0, 0), (4, 0, 0), segs=8)
_pts = _road | sample_curve(spacing=0.5, rows=3, row_spacing=0.4, stagger=0.5, align="up")
_stone = box(0.4, 0.08, 0.3) | ground()
cobbles = instances(_stone, _pts)
single = instance(_stone, _pts[0])
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	test::eq(res.ok, true);

	SceneInstanceSet* cobbles = &ev.scene.find_instance_set("cobbles")!!.inst;
	// Row 0 & 2 have 9 stones each (s = 0..4 step 0.5); staggered row 1 has 8 stones (0.25..3.75).
	test::eq(cobbles.transforms.len(), (sz)26);

	SceneInstanceSet* single = &ev.scene.find_instance_set("single")!!.inst;
	test::eq(single.transforms.len(), (sz)1);
}

fn void test_scatter_surface_poisson_and_selector()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`_slab = box(4.0, 0.5, 4.0) | ground()
_pts = _slab | scatter_surface(count=40, faces=top, min_dist=0.35, align="surface", offset=0.01, seed=11)
_tuft = icosphere(0.05, subdiv=0) | ground()
moss = _pts | place(_tuft)
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	test::eq(res.ok, true);

	SceneInstanceSet* moss = &ev.scene.find_instance_set("moss")!!.inst;
	test::ge(moss.transforms.len(), (sz)20);
	test::le(moss.transforms.len(), (sz)40);

	// Verify every point sits on top face (y = 0.5 + 0.01) and respects Poisson min_dist.
	for (sz i = 0; i < moss.transforms.len(); i++)
	{
		Vec3d pi = moss.transforms[i].translation;
		test::eq_approx(pi.y, 0.51, delta: 1e-4);
		for (sz j = i + 1; j < moss.transforms.len(); j++)
		{
			Vec3d pj = moss.transforms[j].translation;
			test::ge((pi - pj).length(), 0.35 - 1e-5);
		}
	}
}

fn void test_jitter_filter_and_snap_points()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`_terrain = box(6.0, 0.4, 6.0) | move(0, 0.2, 0)
_blocker = box(1.0, 2.0, 1.0) | move(0, 1.0, 0)
_raw = curve_line((-2.5, 2.0, 0), (2.5, 2.0, 0), segs=20)
  | sample_curve(count=21, align="up")
  | snap_points(_terrain, mode="drop", dir=(0, -1, 0), lift=0.5, offset=0.02)
  | filter_points(avoid=_blocker, min_dist=0.25, max_slope=30)
  | jitter_points(pos=(0.02, 0, 0.02), rot=(5, 45, 5), scale=(0.8, 1.2), color=("#224422", "#66aa44"), seed=5)
_rock = icosphere(0.08, subdiv=0) | ground()
rocks = _raw | place(_rock)
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	test::eq(res.ok, true);

	SceneInstanceSet* rocks = &ev.scene.find_instance_set("rocks")!!.inst;
	// Blocker spans [-0.5, 0.5] plus 0.25 clearance => points inside [-0.75, 0.75] must be removed.
	test::gt(rocks.transforms.len(), (sz)8);
	test::lt(rocks.transforms.len(), (sz)17);
	foreach (tr : rocks.transforms)
	{
		test::eq_approx(tr.translation.y, 0.42, delta: 1e-3);
		test::ge(math::abs(tr.translation.x), 0.70);
		test::eq(tr.has_color, true);
		test::ge(tr.scale.x, 0.799);
		test::le(tr.scale.x, 1.201);
	}
}

fn void test_curve_branch_and_place_variants()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`_wall = box(3.0, 3.0, 0.3) | ground()
_spine = curve_line((-1.0, 0.1, 0.2), (1.0, 2.8, 0.2), segs=18)
  | project_curve(_wall, offset=0.015, segs=18)
_tendrils = _spine | curve_branch(count=5, len=(0.25, 0.45), angle=(30, 50), segs=6, target=_wall, offset=0.015, seed=3)
stems = ([_spine] + _tendrils) | curve_tube(r0=0.02, r1=0.006, segs=5)
_pts = ([_spine] + _tendrils) | sample_curve(spacing=0.14, target=_wall)
_la = box(0.06, 0.01, 0.09)
_lb = box(0.08, 0.01, 0.08)
leaves_inst = _pts | place([_la, _lb], weights=[2, 1], seed=9)
leaves_merged = [_la, _lb] | place(_pts, mode="merged", seed=9)
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	test::eq(res.ok, true);

	PolyMesh* stems = &ev.scene.find_part("stems")!!.mesh;
	test::eq(mesh::check_invariants(stems).watertight, true);
	test::gt(stems.tri_count(), (sz)150);

	SceneGroup* leaves_inst = &ev.scene.find_group("leaves_inst")!!.group;
	test::eq(leaves_inst.children.len(), (sz)2);

	PolyMesh* leaves_merged = &ev.scene.find_part("leaves_merged")!!.mesh;
	test::eq(mesh::check_invariants(leaves_merged).watertight, true);
	test::gt(leaves_merged.tri_count(), (sz)100);
}

fn void test_stdlib_curved_arch_and_organic_geo_pipe()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
`import "std/arch.kiln"
import "std/organic.kiln"

material m_stone = pbr("#9a9387", rough=0.82)
material m_tile = pbr("#b65336", rough=0.68)
material m_vine = pbr("#3b5c28", rough=0.72)

wall = arc_wall(r=6.0, span_deg=36, h=3.2, thick=0.35, segs=12, arc_r=6.0) | mat(m_stone)
roof = arc_roof(r_inner=5.8, r_outer=7.8, span_deg=36, rise=1.4, thick=0.14, segs=10, arc_r=6.0, uv_scale=0.5)
  | move(0, 3.2, 0)
  | mat(m_tile)

_win = box(0.8, 0.9, 0.5) | move(0, 1.7, 0)
_lamp_proto = cyl(0.06, 2.2, segs=8) | ground() | mat(m_stone)
lamps = instances(_lamp_proto, [place_on_arc(5.4, a, 0, arc_r=6.0) for a in [-14, 0, 14]])

_road_curve = curve_arc(r=4.2, start=-110, end=-70, segs=14, center=(0, 0, 6.0))
road = cobble_path(_road_curve, width=1.6, rows=4, spacing=0.36, seed=2)
fence = fence_along(curve_arc(r=5.2, start=-106, end=-74, segs=10, center=(0, 0, 6.0)), post_spacing=0.9)

vine = ivy_vine(wall, [(-1.2, 0.1, 0.3), (-0.8, 1.5, 0.2), (-0.4, 2.9, 0.25)], avoid=_win, seed=4)
vines_multi = climbing_vines(wall, [[(0.9, 0.1, 0.3), (1.1, 2.7, 0.3)]], seed=8)
moss = moss_scatter(wall, faces=top, density=12.0, min_dist=0.22, seed=6)
`;
		EvalResult res = ev.eval(script);
		defer res.free();
		test::eq(res.ok, true);

		PolyMesh* wall = &ev.scene.find_part("wall")!!.mesh;
		test::eq(mesh::check_invariants(wall).watertight, true);

		PolyMesh* roof = &ev.scene.find_part("roof")!!.mesh;
		test::eq(mesh::check_invariants(roof).watertight, true);
		test::gt(roof.uvs.len(), (sz)0);

		PolyMesh* fence = &ev.scene.find_part("fence")!!.mesh;
		test::eq(mesh::check_invariants(fence).watertight, true);

		SceneInstanceSet* lamps = &ev.scene.find_instance_set("lamps")!!.inst;
		test::eq(lamps.transforms.len(), (sz)3);

		SceneInstanceSet* road = &ev.scene.find_instance_set("road")!!.inst;
		test::gt(road.transforms.len(), (sz)15);

		SceneGroup* vine = &ev.scene.find_group("vine")!!.group;
		test::eq(vine.children.len(), (sz)2);

		SceneGroup* vines_multi = &ev.scene.find_group("vines_multi")!!.group;
		test::eq(vines_multi.children.len(), (sz)2);

		String out_path = "/tmp/kiln_geo_pipe_test.glb";
		defer (void)file::delete(out_path);
		GlbExportStats stats = glb::export_glb(&ev.scene, out_path)!!;
		test::gt(stats.triangles, (sz)200);
		test::gt(stats.instances, (sz)50);
		test::gt(stats.bytes, (sz)1024);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_geo_spec_topic_and_aliases()
{
	String geo = lang::get_spec("geo");
	test::eq(geo, lang::get_spec("scatter"));
	test::eq(geo, lang::get_spec("points"));
	test::eq(geo, lang::get_spec("geo_pipe"));
	test::lt(geo.len, (sz)3500);
	test::eq(geo.contains("sample_curve("), true);
	test::eq(geo.contains("scatter_surface("), true);
	test::eq(geo.contains("curve_branch("), true);
	test::eq(geo.contains("place("), true);
	test::eq(lang::get_spec("uv").contains("offset=(0,0)"), true);
	test::eq(lang::get_spec("modeling").contains("arc_{wall,roof}"), true);
}

fn void test_surface_hit_and_surface_point()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
`shell = sphere(1.0, segs=32, rings=20)
h_out = surface_hit(shell, (0, 0, 3), dir=(0, 0, -1))
h_in  = shell | surface_hit((0, 0, 0), dir=(0, 0, 1), offset=0.05)
h_miss = surface_hit(shell, (5, 0, 3), dir=(0, 0, -1))
h_short = surface_hit(shell, (0, 0, 3), dir=(0, 0, -1), max_dist=1.0)
h_near = surface_point(shell, (0, 0, 2.5))
h_path = surface_hit("shell", (0, 2.2, 0), dir=(0, -1, 0))
grp = group(ball=sphere(1.0, segs=24, rings=16) | move(4, 0, 0))
h_grp = surface_hit(grp, (4, 0, 3), dir=(0, 0, -1))

assert_hit_out = box(0.1) | move(h_out.pos[0], h_out.pos[1], h_out.pos[2])
ok_out = h_out.hit ? 1.0 : 0.0
ok_in  = h_in.hit ? 1.0 : 0.0
ok_miss = h_miss.hit ? 1.0 : 0.0
ok_short = h_short.hit ? 1.0 : 0.0
ok_near = h_near.hit ? 1.0 : 0.0
ok_path = h_path.hit ? 1.0 : 0.0
ok_grp = h_grp.hit ? 1.0 : 0.0

marker_in = box(0.1) | move(h_in.pos[0], h_in.pos[1], h_in.pos[2])
marker_in_n = box(0.1) | move(h_in.normal[0], h_in.normal[1], h_in.normal[2])
marker_near = box(0.1) | move(h_near.pos[0], h_near.pos[1], h_near.pos[2])
marker_grp = box(0.1) | move(h_grp.pos[0], h_grp.pos[1], h_grp.pos[2])
marker_path = box(0.1) | move(h_path.pos[0], h_path.pos[1], h_path.pos[2])
marker_miss = box(0.1) | move(ok_out, ok_in, ok_miss + ok_short * 2.0 + ok_near * 4.0 + ok_path * 8.0 + ok_grp * 16.0)
`;
		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "surface_hit eval failed: %s", res.error);
		res.free();

		Vec3d c_out = ev.scene.find_part("assert_hit_out")!!.mesh.aabb().center();
		Vec3d c_in = ev.scene.find_part("marker_in")!!.mesh.aabb().center();
		Vec3d c_in_n = ev.scene.find_part("marker_in_n")!!.mesh.aabb().center();
		Vec3d c_near = ev.scene.find_part("marker_near")!!.mesh.aabb().center();
		Vec3d c_grp = ev.scene.find_part("marker_grp")!!.mesh.aabb().center();
		Vec3d c_path = ev.scene.find_part("marker_path")!!.mesh.aabb().center();
		Vec3d c_flags = ev.scene.find_part("marker_miss")!!.mesh.aabb().center();

		test::eq_approx(c_flags.x, 1.0, delta: 1e-6);   // h_out.hit == true
		test::eq_approx(c_flags.y, 1.0, delta: 1e-6);   // h_in.hit == true
		test::eq_approx(c_flags.z, 28.0, delta: 1e-6);  // miss=0, short=0, near=4, path=8, grp=16

		test::eq_approx(c_out.z, 1.0, delta: 0.03);
		test::eq_approx(c_in.z, 1.05, delta: 0.03);     // 1.0 + offset 0.05 along outward +Z normal
		test::eq_approx(c_in_n.z, 1.0, delta: 0.03);    // outward normal preserved from inside
		test::eq_approx(c_near.z, 1.0, delta: 0.03);
		test::eq_approx(c_path.y, 1.0, delta: 0.03);
		test::eq_approx(c_grp.x, 4.0, delta: 0.03);
		test::eq_approx(c_grp.z, 1.0, delta: 0.03);

		// Invalid zero ray dir errors cleanly.
		lang::EvalResult bad = ev.eval(`b = surface_hit(shell, (0, 0, 2), dir=(0, 0, 0))`);
		test::eq(bad.ok, false);
		bad.free();
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}
