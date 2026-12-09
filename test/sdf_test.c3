module kiln::sdf_test @test;

import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

macro MeshInvariants @check_watertight(#m, int expected_genus = 0)
{
	MeshInvariants inv = mesh::check_invariants(#m);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.boundary_edges, (sz)0);
	test::eq(inv.non_manifold_edges, (sz)0);
	test::eq(inv.degenerate_faces, (sz)0);
	test::eq(inv.nan_verts, (sz)0);
	test::eq(inv.genus, expected_genus);
	test::gt(inv.volume, 0.0);
	return inv;
}

fn void test_eval_gradient_bounds_and_clone()
{
	SdfGraph g;
	g.init(mem);
	defer g.free();

	SdfNodeId s = g.add_sphere(0.75);
	test::eq_approx(g.eval(s, { 0.0, 0.0, 0.0 }), -0.75, delta: 1e-12);
	test::eq_approx(g.eval(s, { 0.75, 0.0, 0.0 }), 0.0, delta: 1e-12);
	test::eq_approx(g.eval(s, { 1.25, 0.0, 0.0 }), 0.5, delta: 1e-12);

	Vec3d gs = g.gradient(s, { 0.75, 0.0, 0.0 });
	test::eq_approx(gs.x, 1.0, delta: 1e-6);
	test::eq_approx(gs.y, 0.0, delta: 1e-6);
	test::eq_approx(gs.z, 0.0, delta: 1e-6);

	Aabb3d sb = g.bounds(s);
	test::eq(sb.valid, true);
	test::eq_approx(sb.min.x, -0.75, delta: 1e-12);
	test::eq_approx(sb.max.y,  0.75, delta: 1e-12);

	// Ellipsoid exact zero surface and singularity-safe origin evaluation.
	SdfNodeId e = g.add_ellipsoid({ 0.8, 0.4, 0.6 });
	double e_orig = g.eval(e, { 0.0, 0.0, 0.0 });
	test::eq(math::is_finite(e_orig), true);
	test::eq_approx(e_orig, -0.4, delta: 1e-12);
	test::eq_approx(g.eval(e, { 0.8, 0.0, 0.0 }), 0.0, delta: 1e-12);
	Vec3d ge = g.gradient(e, { 0.0, 0.4, 0.0 });
	test::eq_approx(ge.y, 1.0, delta: 1e-4);

	// Unbounded plane has invalid finite AABB; intersecting with sphere tightens to hemisphere.
	SdfNodeId pl = g.add_plane({ 0.0, -1.0, 0.0 }, 0.0);
	test::eq(g.bounds(pl).valid, false);
	SdfNodeId hemi = g.add_intersect(s, pl);
	Aabb3d hb = g.bounds(hemi);
	test::eq(hb.valid, true);
	test::eq_approx(hb.min.y, 0.0, delta: 1e-12);
	test::eq_approx(hb.max.y, 0.75, delta: 1e-12);

	// Deep clone is independent of the source graph.
	SdfGraph cloned = g.clone(mem);
	defer cloned.free();
	g.clear();
	test::eq(g.valid_node(s), false);
	test::eq(cloned.valid_node(s), true);
	test::eq_approx(cloned.eval(s, { 0.0, 0.0, 0.0 }), -0.75, delta: 1e-12);
}

fn void test_primitives_sphere_box_round_box()
{
	SdfGraph g;
	g.init(mem);
	defer g.free();

	SdfExtractOptions opts = mesh::DEFAULT_SDF_EXTRACT_OPTIONS;
	opts.resolution = 40;
	opts.material = 3;
	opts.smooth_angle_deg = 55.0f;

	// Sphere
	double r = 0.7;
	SdfNodeId sp = g.add_sphere(r);
	PolyMesh m_sp = mesh::sdf_extract_mesh(&g, sp, opts, mem)!!;
	defer m_sp.free();
	MeshInvariants inv_sp = @check_watertight(&m_sp, 0);
	double vol_sp = (4.0 / 3.0) * math::PI * r * r * r;
	test::eq_approx(inv_sp.volume, vol_sp, delta: vol_sp * 0.03);
	test::eq(m_sp.smooth_shading, true);
	test::eq_approx(m_sp.smooth_angle_deg, 55.0f, delta: 1e-5);
	test::eq(m_sp.faces[0].material, (MatId)3);

	// Box
	Vec3d h = { 0.6, 0.4, 0.5 };
	SdfNodeId bx = g.add_box(h);
	PolyMesh m_bx = mesh::sdf_extract_mesh(&g, bx, opts, mem)!!;
	defer m_bx.free();
	MeshInvariants inv_bx = @check_watertight(&m_bx, 0);
	double vol_bx = 8.0 * h.x * h.y * h.z;
	test::eq_approx(inv_bx.volume, vol_bx, delta: vol_bx * 0.03);

	// Round box
	double rr = 0.1;
	SdfNodeId rbx = g.add_round_box(h, rr);
	PolyMesh m_rbx = mesh::sdf_extract_mesh(&g, rbx, opts, mem)!!;
	defer m_rbx.free();
	MeshInvariants inv_rbx = @check_watertight(&m_rbx, 0);
	double ia = h.x - rr;
	double ib = h.y - rr;
	double ic = h.z - rr;
	double vol_rbx = 8.0 * ia * ib * ic
		+ 8.0 * rr * (ia * ib + ib * ic + ic * ia)
		+ 2.0 * math::PI * rr * rr * (ia + ib + ic)
		+ (4.0 / 3.0) * math::PI * rr * rr * rr;
	test::eq_approx(inv_rbx.volume, vol_rbx, delta: vol_rbx * 0.03);
	test::lt(inv_rbx.volume, inv_bx.volume);
}

fn void test_primitives_capsule_torus_ellipsoid()
{
	SdfGraph g;
	g.init(mem);
	defer g.free();

	SdfExtractOptions opts = mesh::DEFAULT_SDF_EXTRACT_OPTIONS;
	opts.resolution = 44;

	// Vertical Y-up capsule
	double cr = 0.25;
	double ch = 0.8;
	SdfNodeId cap_y = g.add_capsule_y(cr, ch);
	PolyMesh m_capy = mesh::sdf_extract_mesh(&g, cap_y, opts, mem)!!;
	defer m_capy.free();
	MeshInvariants inv_capy = @check_watertight(&m_capy, 0);
	double vol_cap = math::PI * cr * cr * ch + (4.0 / 3.0) * math::PI * cr * cr * cr;
	test::eq_approx(inv_capy.volume, vol_cap, delta: vol_cap * 0.03);

	// Arbitrary tilted segment capsule
	Vec3d ca = { -0.35, -0.25, 0.1 };
	Vec3d cb = {  0.35,  0.30, -0.15 };
	Vec3d diff = cb - ca;
	double seg_len = math::sqrt(diff.dot(diff));
	SdfNodeId cap_ab = g.add_capsule(ca, cb, 0.2);
	PolyMesh m_capab = mesh::sdf_extract_mesh(&g, cap_ab, opts, mem)!!;
	defer m_capab.free();
	MeshInvariants inv_capab = @check_watertight(&m_capab, 0);
	double vol_capab = math::PI * 0.04 * seg_len + (4.0 / 3.0) * math::PI * 0.008;
	test::eq_approx(inv_capab.volume, vol_capab, delta: vol_capab * 0.04);

	// Torus (must be genus 1, ring in XZ plane, hole along +Y)
	double maj = 0.6;
	double min_r = 0.2;
	SdfNodeId tor = g.add_torus(maj, min_r);
	PolyMesh m_tor = mesh::sdf_extract_mesh(&g, tor, opts, mem)!!;
	defer m_tor.free();
	MeshInvariants inv_tor = @check_watertight(&m_tor, 1);
	double vol_tor = 2.0 * math::PI * math::PI * maj * min_r * min_r;
	test::eq_approx(inv_tor.volume, vol_tor, delta: vol_tor * 0.04);
	test::eq_approx(inv_tor.bounds.max.y, min_r, delta: 0.02);
	test::eq_approx(inv_tor.bounds.max.x, maj + min_r, delta: 0.03);

	// Ellipsoid
	Vec3d er = { 0.7, 0.4, 0.5 };
	SdfNodeId ell = g.add_ellipsoid(er);
	PolyMesh m_ell = mesh::sdf_extract_mesh(&g, ell, opts, mem)!!;
	defer m_ell.free();
	MeshInvariants inv_ell = @check_watertight(&m_ell, 0);
	double vol_ell = (4.0 / 3.0) * math::PI * er.x * er.y * er.z;
	test::eq_approx(inv_ell.volume, vol_ell, delta: vol_ell * 0.03);
}

fn void test_primitives_cone_cyl_and_plane_hemisphere()
{
	SdfGraph g;
	g.init(mem);
	defer g.free();

	SdfExtractOptions opts = mesh::DEFAULT_SDF_EXTRACT_OPTIONS;
	opts.resolution = 44;

	// Pointed cone
	double cb = 0.5;
	double ch = 1.0;
	SdfNodeId cone = g.add_cone(cb, 0.0, ch);
	PolyMesh m_cone = mesh::sdf_extract_mesh(&g, cone, opts, mem)!!;
	defer m_cone.free();
	MeshInvariants inv_cone = @check_watertight(&m_cone, 0);
	double vol_cone = (1.0 / 3.0) * math::PI * cb * cb * ch;
	test::eq_approx(inv_cone.volume, vol_cone, delta: vol_cone * 0.04);

	// Frustum cone
	double fb = 0.5;
	double ft = 0.25;
	double fh = 0.9;
	SdfNodeId frus = g.add_cone(fb, ft, fh);
	PolyMesh m_frus = mesh::sdf_extract_mesh(&g, frus, opts, mem)!!;
	defer m_frus.free();
	MeshInvariants inv_frus = @check_watertight(&m_frus, 0);
	double vol_frus = (1.0 / 3.0) * math::PI * fh * (fb * fb + fb * ft + ft * ft);
	test::eq_approx(inv_frus.volume, vol_frus, delta: vol_frus * 0.04);

	// Cylinder
	double cyr = 0.4;
	double cyh = 1.0;
	SdfNodeId cyl = g.add_cyl(cyr, cyh);
	PolyMesh m_cyl = mesh::sdf_extract_mesh(&g, cyl, opts, mem)!!;
	defer m_cyl.free();
	MeshInvariants inv_cyl = @check_watertight(&m_cyl, 0);
	double vol_cyl = math::PI * cyr * cyr * cyh;
	test::eq_approx(inv_cyl.volume, vol_cyl, delta: vol_cyl * 0.04);

	// Plane slice: upper hemisphere (`y >= 0`) via `intersect(sphere, plane({0, -1, 0}, 0))`
	double hr = 0.8;
	SdfNodeId sp = g.add_sphere(hr);
	SdfNodeId ground = g.add_plane({ 0.0, -1.0, 0.0 }, 0.0);
	SdfNodeId hemi = g.add_intersect(sp, ground);
	PolyMesh m_hemi = mesh::sdf_extract_mesh(&g, hemi, opts, mem)!!;
	defer m_hemi.free();
	MeshInvariants inv_hemi = @check_watertight(&m_hemi, 0);
	double vol_hemi = (2.0 / 3.0) * math::PI * hr * hr * hr;
	test::eq_approx(inv_hemi.volume, vol_hemi, delta: vol_hemi * 0.04);
	test::eq_approx(inv_hemi.bounds.min.y, 0.0, delta: 0.02);
	test::eq_approx(inv_hemi.bounds.max.y, hr, delta: 0.02);
}

fn void test_csg_sharp_and_smooth_operations()
{
	SdfGraph g;
	g.init(mem);
	defer g.free();

	SdfExtractOptions opts = mesh::DEFAULT_SDF_EXTRACT_OPTIONS;
	opts.resolution = 40;

	SdfNodeId sp = g.add_sphere(0.5);
	SdfNodeId s_left = g.add_transform(sp, kmath::mat4d_translate({ -0.35, 0.0, 0.0 }));
	SdfNodeId s_right = g.add_transform(sp, kmath::mat4d_translate({ 0.35, 0.0, 0.0 }));

	// Sharp vs smooth union: smooth fillet adds volume monotonically with `k`.
	SdfNodeId u_sharp = g.add_union(s_left, s_right, 0.0);
	SdfNodeId u_smooth = g.add_union(s_left, s_right, 0.25);
	SdfNodeId u_wider = g.add_union(s_left, s_right, 0.40);

	PolyMesh m_us = mesh::sdf_extract_mesh(&g, u_sharp, opts, mem)!!;
	defer m_us.free();
	MeshInvariants inv_us = @check_watertight(&m_us, 0);

	PolyMesh m_uk = mesh::sdf_extract_mesh(&g, u_smooth, opts, mem)!!;
	defer m_uk.free();
	MeshInvariants inv_uk = @check_watertight(&m_uk, 0);

	PolyMesh m_uw = mesh::sdf_extract_mesh(&g, u_wider, opts, mem)!!;
	defer m_uw.free();
	MeshInvariants inv_uw = @check_watertight(&m_uw, 0);

	test::gt(inv_uk.volume, inv_us.volume * 1.02);
	test::gt(inv_uw.volume, inv_uk.volume * 1.02);

	// Smooth vs sharp subtract: carves a clean dimple out of the sphere.
	SdfNodeId base = g.add_sphere(0.7);
	SdfNodeId cutter = g.add_transform(g.add_sphere(0.45), kmath::mat4d_translate({ 0.55, 0.0, 0.0 }));
	SdfNodeId sub_sharp = g.add_subtract(base, cutter, 0.0);
	SdfNodeId sub_smooth = g.add_subtract(base, cutter, 0.15);

	PolyMesh m_ss = mesh::sdf_extract_mesh(&g, sub_sharp, opts, mem)!!;
	defer m_ss.free();
	MeshInvariants inv_ss = @check_watertight(&m_ss, 0);

	PolyMesh m_sk = mesh::sdf_extract_mesh(&g, sub_smooth, opts, mem)!!;
	defer m_sk.free();
	MeshInvariants inv_sk = @check_watertight(&m_sk, 0);

	double base_vol = (4.0 / 3.0) * math::PI * 0.7 * 0.7 * 0.7;
	test::lt(inv_ss.volume, base_vol * 0.92);
	test::lt(inv_sk.volume, inv_ss.volume);
	test::gt(g.eval(sub_smooth, { 0.55, 0.0, 0.0 }), 0.1);

	// Sharp vs smooth intersect: smooth fillet shaves sharp creases inward.
	SdfNodeId bx = g.add_box({ 0.55, 0.55, 0.55 });
	SdfNodeId sp2 = g.add_sphere(0.7);
	SdfNodeId i_sharp = g.add_intersect(bx, sp2, 0.0);
	SdfNodeId i_smooth = g.add_intersect(bx, sp2, 0.12);

	PolyMesh m_is = mesh::sdf_extract_mesh(&g, i_sharp, opts, mem)!!;
	defer m_is.free();
	MeshInvariants inv_is = @check_watertight(&m_is, 0);

	PolyMesh m_ik = mesh::sdf_extract_mesh(&g, i_smooth, opts, mem)!!;
	defer m_ik.free();
	MeshInvariants inv_ik = @check_watertight(&m_ik, 0);

	test::lt(inv_ik.volume, inv_is.volume);
}

fn void test_modifiers_transform_displace_shell_round_mirror()
{
	SdfGraph g;
	g.init(mem);
	defer g.free();

	SdfExtractOptions opts = mesh::DEFAULT_SDF_EXTRACT_OPTIONS;
	opts.resolution = 40;

	// TRANSFORM: translation + rotation + non-uniform scale
	SdfNodeId base_box = g.add_box({ 0.5, 0.5, 0.5 });
	Mat4d tr = kmath::mat4d_translate({ 1.4, -0.6, 0.3 })
		.mul(kmath::mat4d_rotate_euler_deg({ 20.0, 35.0, 10.0 }))
		.mul(kmath::mat4d_scale({ 1.2, 0.7, 0.9 }));
	SdfNodeId xform = g.add_transform(base_box, tr);
	PolyMesh m_xf = mesh::sdf_extract_mesh(&g, xform, opts, mem)!!;
	defer m_xf.free();
	MeshInvariants inv_xf = @check_watertight(&m_xf, 0);
	double exp_xf_vol = 1.0 * 1.2 * 0.7 * 0.9;
	test::eq_approx(inv_xf.volume, exp_xf_vol, delta: exp_xf_vol * 0.05);
	Vec3d xf_center = inv_xf.bounds.center();
	test::eq_approx(xf_center.x,  1.4, delta: 0.04);
	test::eq_approx(xf_center.y, -0.6, delta: 0.04);
	test::eq_approx(xf_center.z,  0.3, delta: 0.04);

	// Reflection transform (det < 0) must still yield positive outward winding.
	SdfNodeId refl = g.add_transform(
		g.add_cone(0.5, 0.1, 0.9),
		kmath::mat4d_scale({ -1.0, 1.0, 1.0 }));
	PolyMesh m_refl = mesh::sdf_extract_mesh(&g, refl, opts, mem)!!;
	defer m_refl.free();
	@check_watertight(&m_refl, 0);

	// DISPLACE: organic FBM boulder
	SdfNodeId boulder = g.add_displace(g.add_sphere(0.8), 0.14, 2.2, octaves: 4, seed: 42, ridged: false);
	PolyMesh m_boulder = mesh::sdf_extract_mesh(&g, boulder, opts, mem)!!;
	defer m_boulder.free();
	@check_watertight(&m_boulder, 0);
	double min_r = 1e9;
	double max_r = 0.0;
	foreach (v : m_boulder.verts)
	{
		double d = math::sqrt(v.dot(v));
		if (d < min_r) min_r = d;
		if (d > max_r) max_r = d;
	}
	test::gt(max_r - min_r, 0.06);

	// DISPLACE: ridged rock (gentle genus-0 ridge + aggressive overhang ridge)
	SdfNodeId rock = g.add_displace(g.add_ellipsoid({ 0.9, 0.6, 0.7 }), 0.08, 1.6, octaves: 3, seed: 7, ridged: true);
	PolyMesh m_rock = mesh::sdf_extract_mesh(&g, rock, opts, mem)!!;
	defer m_rock.free();
	@check_watertight(&m_rock, 0);

	// Aggressive ridged overhangs can carve real handles; mesh must remain watertight & manifold.
	SdfNodeId craggy = g.add_displace(g.add_ellipsoid({ 0.9, 0.6, 0.7 }), 0.10, 2.5, octaves: 3, seed: 7, ridged: true);
	PolyMesh m_craggy = mesh::sdf_extract_mesh(&g, craggy, opts, mem)!!;
	defer m_craggy.free();
	MeshInvariants inv_craggy = mesh::check_invariants(&m_craggy);
	test::eq(inv_craggy.ok, true);
	test::eq(inv_craggy.watertight, true);
	test::eq(inv_craggy.consistent_winding, true);
	test::eq(inv_craggy.degenerate_faces, (sz)0);
	test::eq(inv_craggy.nan_verts, (sz)0);
	test::gt(inv_craggy.volume, 0.0);

	// SHELL: hollow sphere (2 disjoint sphere walls -> Euler genus 0, volume = V_out - V_in)
	SdfNodeId hollow = g.add_shell(g.add_sphere(0.8), 0.25);
	PolyMesh m_shell = mesh::sdf_extract_mesh(&g, hollow, opts, mem)!!;
	defer m_shell.free();
	MeshInvariants inv_shell = @check_watertight(&m_shell, 0);
	double r_out = 0.8 + 0.125;
	double r_in = 0.8 - 0.125;
	double vol_shell = (4.0 / 3.0) * math::PI * (r_out * r_out * r_out - r_in * r_in * r_in);
	test::eq_approx(inv_shell.volume, vol_shell, delta: vol_shell * 0.06);

	// ROUND: inflate inner box by radius 0.15
	SdfNodeId rnd = g.add_round(g.add_box({ 0.4, 0.4, 0.4 }), 0.15);
	PolyMesh m_rnd = mesh::sdf_extract_mesh(&g, rnd, opts, mem)!!;
	defer m_rnd.free();
	MeshInvariants inv_rnd = @check_watertight(&m_rnd, 0);
	test::eq_approx(inv_rnd.bounds.max.x, 0.55, delta: 0.03);
	test::eq_approx(inv_rnd.bounds.min.y, -0.55, delta: 0.03);

	// MIRROR: symmetric organic creature torso + mirrored arms & legs
	SdfNodeId torso = g.add_capsule_y(0.28, 0.55);
	SdfNodeId arm = g.add_capsule({ 0.22, 0.22, 0.0 }, { 0.68, -0.05, 0.06 }, 0.11);
	SdfNodeId leg = g.add_capsule({ 0.15, -0.28, 0.0 }, { 0.24, -0.82, 0.04 }, 0.12);
	SdfNodeId limbs_r = g.add_union(arm, leg, 0.08);
	SdfNodeId limbs = g.add_mirror(limbs_r, X);
	SdfNodeId creature = g.add_union(torso, limbs, 0.12);

	test::eq_approx(
		g.eval(creature, {  0.5, 0.1, 0.05 }),
		g.eval(creature, { -0.5, 0.1, 0.05 }),
		delta: 1e-12);

	PolyMesh m_cr = mesh::sdf_extract_mesh(&g, creature, opts, mem)!!;
	defer m_cr.free();
	MeshInvariants inv_cr = @check_watertight(&m_cr, 0);
	test::eq_approx(inv_cr.bounds.min.x + inv_cr.bounds.max.x, 0.0, delta: 0.02);
}

fn void test_extract_options_voxel_size_iso_and_projection()
{
	SdfGraph g;
	g.init(mem);
	defer g.free();

	SdfNodeId sp = g.add_sphere(0.5);

	// Projection improves surface accuracy over raw MT (`project_iters = 0`).
	SdfExtractOptions raw_opts = mesh::DEFAULT_SDF_EXTRACT_OPTIONS;
	raw_opts.resolution = 24;
	raw_opts.project_iters = 0;

	SdfExtractOptions proj_opts = raw_opts;
	proj_opts.project_iters = 2;

	PolyMesh m_raw = mesh::sdf_extract_mesh(&g, sp, raw_opts, mem)!!;
	defer m_raw.free();
	@check_watertight(&m_raw, 0);

	PolyMesh m_proj = mesh::sdf_extract_mesh(&g, sp, proj_opts, mem)!!;
	defer m_proj.free();
	@check_watertight(&m_proj, 0);

	double err_raw = 0.0;
	foreach (v : m_raw.verts) err_raw += math::abs(g.eval(sp, v));
	err_raw /= (double)m_raw.verts.len();

	double err_proj = 0.0;
	foreach (v : m_proj.verts) err_proj += math::abs(g.eval(sp, v));
	err_proj /= (double)m_proj.verts.len();

	test::lt(err_proj, err_raw * 0.25);
	test::lt(err_proj, 1e-4);

	// Explicit voxel_size overrides resolution (even when resolution is 0).
	SdfExtractOptions vs_opts = {
		.voxel_size = 0.05,
		.project_iters = 2,
		.smooth_angle_deg = 60.0f,
	};
	PolyMesh m_vs = mesh::sdf_extract_mesh(&g, sp, vs_opts, mem)!!;
	defer m_vs.free();
	@check_watertight(&m_vs, 0);

	// Positive and negative iso_level expand and shrink the extracted sphere.
	SdfExtractOptions iso_pos = mesh::DEFAULT_SDF_EXTRACT_OPTIONS;
	iso_pos.resolution = 32;
	iso_pos.iso_level = 0.1;
	PolyMesh m_pos = mesh::sdf_extract_mesh(&g, sp, iso_pos, mem)!!;
	defer m_pos.free();
	MeshInvariants inv_pos = @check_watertight(&m_pos, 0);
	double vol_pos = (4.0 / 3.0) * math::PI * 0.6 * 0.6 * 0.6;
	test::eq_approx(inv_pos.volume, vol_pos, delta: vol_pos * 0.04);

	SdfExtractOptions iso_neg = iso_pos;
	iso_neg.iso_level = -0.1;
	PolyMesh m_neg = mesh::sdf_extract_mesh(&g, sp, iso_neg, mem)!!;
	defer m_neg.free();
	MeshInvariants inv_neg = @check_watertight(&m_neg, 0);
	double vol_neg = (4.0 / 3.0) * math::PI * 0.4 * 0.4 * 0.4;
	test::eq_approx(inv_neg.volume, vol_neg, delta: vol_neg * 0.05);

	// Custom bounds override works cleanly.
	SdfExtractOptions cb_opts = mesh::DEFAULT_SDF_EXTRACT_OPTIONS;
	cb_opts.resolution = 28;
	cb_opts.use_custom_bounds = true;
	cb_opts.custom_bounds = { .min = { -0.7, -0.7, -0.7 }, .max = { 0.7, 0.7, 0.7 }, .valid = true };
	PolyMesh m_cb = mesh::sdf_extract_mesh(&g, sp, cb_opts, mem)!!;
	defer m_cb.free();
	@check_watertight(&m_cb, 0);
}

fn void test_error_handling()
{
	SdfGraph g;
	g.init(mem);
	defer g.free();

	SdfNodeId sp = g.add_sphere(0.5);

	// Out-of-range resolutions and bad arguments.
	test::@error(mesh::sdf_extract_mesh(&g, sp, { .resolution = 0 }, mem), mesh::INVALID_SDF_ARGS);
	test::@error(mesh::sdf_extract_mesh(&g, sp, { .resolution = 7 }, mem), mesh::INVALID_SDF_ARGS);
	test::@error(mesh::sdf_extract_mesh(&g, sp, { .resolution = 161 }, mem), mesh::INVALID_SDF_ARGS);
	test::@error(mesh::sdf_extract_mesh(&g, sp, { .resolution = 32, .voxel_size = -0.1 }, mem), mesh::INVALID_SDF_ARGS);
	test::@error(mesh::sdf_extract_mesh(&g, sp, { .resolution = 32, .project_iters = -1 }, mem), mesh::INVALID_SDF_ARGS);
	test::@error(mesh::sdf_extract_mesh(&g, mesh::NO_SDF_NODE, mesh::DEFAULT_SDF_EXTRACT_OPTIONS, mem), mesh::INVALID_SDF_ARGS);
	test::@error(mesh::sdf_extract_mesh(&g, (SdfNodeId)99, mesh::DEFAULT_SDF_EXTRACT_OPTIONS, mem), mesh::INVALID_SDF_ARGS);
	test::@error(mesh::sdf_extract_mesh(&g, sp, { .resolution = 24, .use_custom_bounds = true }, mem), mesh::INVALID_SDF_ARGS);

	// Empty surfaces.
	SdfNodeId far = g.add_transform(sp, kmath::mat4d_translate({ 5.0, 0.0, 0.0 }));
	SdfNodeId disj = g.add_intersect(sp, far);
	test::@error(mesh::sdf_extract_mesh(&g, disj, { .resolution = 24 }, mem), mesh::SDF_EMPTY_SURFACE);

	SdfNodeId wiped = g.add_subtract(sp, g.add_sphere(1.0));
	test::@error(mesh::sdf_extract_mesh(&g, wiped, { .resolution = 24 }, mem), mesh::SDF_EMPTY_SURFACE);

	test::@error(mesh::sdf_extract_mesh(&g, sp, { .resolution = 24, .iso_level = -1.0 }, mem), mesh::SDF_EMPTY_SURFACE);

	// Unbounded plane without custom bounds exceeds finite extraction domain.
	SdfNodeId pl = g.add_plane({ 0.0, 1.0, 0.0 }, 0.0);
	test::@error(mesh::sdf_extract_mesh(&g, pl, { .resolution = 24 }, mem), mesh::SDF_LIMIT_EXCEEDED);

	// Expression tree exceeding MAX_SDF_DEPTH.
	SdfNodeId cur = sp;
	for (int i = 0; i < mesh::MAX_SDF_DEPTH + 2; i++)
	{
		cur = g.add_round(cur, 0.0);
	}
	test::@error(mesh::sdf_extract_mesh(&g, cur, { .resolution = 16 }, mem), mesh::SDF_LIMIT_EXCEEDED);
}

fn void test_tracking_allocator_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		SdfGraph g;
		g.init(&tracker);
		defer g.free();

		SdfNodeId body = g.add_ellipsoid({ 0.5, 0.7, 0.4 });
		SdfNodeId arm = g.add_capsule({ 0.3, 0.2, 0.0 }, { 0.8, 0.0, 0.1 }, 0.12);
		SdfNodeId arms = g.add_mirror(arm, X);
		SdfNodeId merged = g.add_union(body, arms, 0.12);
		SdfNodeId sculpted = g.add_displace(merged, 0.05, 3.0, octaves: 3, seed: 9, ridged: false);
		SdfNodeId ground = g.add_plane({ 0.0, -1.0, 0.0 }, 0.45);
		SdfNodeId grounded = g.add_intersect(sculpted, ground);

		SdfGraph copy = g.clone(&tracker);
		defer copy.free();

		SdfExtractOptions opts = mesh::DEFAULT_SDF_EXTRACT_OPTIONS;
		opts.resolution = 28;
		PolyMesh m = mesh::sdf_extract_mesh(&copy, grounded, opts, &tracker)!!;
		defer m.free();
		@check_watertight(&m, 0);

		// Error paths must also leak zero bytes.
		test::@error(mesh::sdf_extract_mesh(&copy, grounded, { .resolution = 2 }, &tracker), mesh::INVALID_SDF_ARGS);
		test::@error(mesh::sdf_extract_mesh(&copy, grounded, { .resolution = 20, .iso_level = -5.0 }, &tracker), mesh::SDF_EMPTY_SURFACE);
		test::@error(mesh::sdf_extract_mesh(&copy, ground, { .resolution = 20 }, &tracker), mesh::SDF_LIMIT_EXCEEDED);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_edge_cases_tilted_plane_thin_ellipsoid_mirror_axes_and_triangulate()
{
	SdfGraph g;
	g.init(mem);
	defer g.free();

	SdfExtractOptions opts = mesh::DEFAULT_SDF_EXTRACT_OPTIONS;
	opts.resolution = 32;

	// Tilted 45-degree plane slicing a sphere via INTERSECT = exact tilted hemisphere.
	double r = 0.7;
	SdfNodeId sp = g.add_sphere(r);
	SdfNodeId tilted = g.add_plane({ 1.0, 1.0, 0.0 }, 0.0);
	SdfNodeId tilted_hemi = g.add_intersect(sp, tilted);
	PolyMesh m_th = mesh::sdf_extract_mesh(&g, tilted_hemi, opts, mem)!!;
	defer m_th.free();
	MeshInvariants inv_th = @check_watertight(&m_th, 0);
	double vol_hemi = (2.0 / 3.0) * math::PI * r * r * r;
	test::eq_approx(inv_th.volume, vol_hemi, delta: vol_hemi * 0.04);

	// Ground-slice an organic displaced boulder flat using SUBTRACT + PLANE (`y >= -0.25`).
	SdfNodeId boulder = g.add_displace(g.add_sphere(0.6), 0.07, 2.0, octaves: 3, seed: 11, ridged: false);
	SdfNodeId below_ground = g.add_plane({ 0.0, 1.0, 0.0 }, -0.25);
	SdfNodeId flat_rock = g.add_subtract(boulder, below_ground, 0.03);
	PolyMesh m_fr = mesh::sdf_extract_mesh(&g, flat_rock, opts, mem)!!;
	defer m_fr.free();
	MeshInvariants inv_fr = @check_watertight(&m_fr, 0);
	test::ge(inv_fr.bounds.min.y, -0.27);

	// High-aspect-ratio ellipsoid (5:1) verifies safe Lipschitz block culling.
	Vec3d thin_r = { 1.0, 0.2, 0.2 };
	SdfNodeId thin_ell = g.add_ellipsoid(thin_r);
	PolyMesh m_te = mesh::sdf_extract_mesh(&g, thin_ell, { .resolution = 48, .project_iters = 2, .smooth_angle_deg = 60.0f }, mem)!!;
	defer m_te.free();
	MeshInvariants inv_te = @check_watertight(&m_te, 0);
	double vol_te = (4.0 / 3.0) * math::PI * thin_r.x * thin_r.y * thin_r.z;
	test::eq_approx(inv_te.volume, vol_te, delta: vol_te * 0.08);

	// Mirror along Y and Z axes as well as X.
	SdfNodeId off_yz = g.add_transform(g.add_sphere(0.25), kmath::mat4d_translate({ 0.0, 0.15, 0.15 }));
	SdfNodeId mir_y = g.add_mirror(off_yz, Y);
	SdfNodeId mir_yz = g.add_mirror(mir_y, Z);
	PolyMesh m_myz = mesh::sdf_extract_mesh(&g, mir_yz, opts, mem)!!;
	defer m_myz.free();
	MeshInvariants inv_myz = @check_watertight(&m_myz, 0);
	test::eq_approx(inv_myz.bounds.min.y + inv_myz.bounds.max.y, 0.0, delta: 0.02);
	test::eq_approx(inv_myz.bounds.min.z + inv_myz.bounds.max.z, 0.0, delta: 0.02);

	// Tiny voxel_size must clamp cleanly to <= 160^3 cells without overflow.
	SdfNodeId small_sp = g.add_sphere(0.3);
	PolyMesh m_clamped = mesh::sdf_extract_mesh(&g, small_sp, { .voxel_size = 1e-6, .project_iters = 0, .smooth_angle_deg = 60.0f }, mem)!!;
	defer m_clamped.free();
	@check_watertight(&m_clamped, 0);

	// Default options & default allocator call + smooth TriMesh triangulation produce valid finite normals.
	PolyMesh m_def = mesh::sdf_extract_mesh(&g, sp)!!;
	defer m_def.free();
	@check_watertight(&m_def, 0);
	TriMesh tri = m_def.triangulate(mem);
	defer tri.free();
	test::eq(tri.indices.len(), m_def.faces.len() * 3);
	foreach (n : tri.normals)
	{
		float len_sq = n.dot(n);
		test::eq_approx(len_sq, 1.0, delta: 1e-3);
	}
}
