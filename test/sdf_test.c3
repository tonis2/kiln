module kiln::sdf_test @test;

import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::lang;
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
	test::@error(mesh::sdf_extract_mesh(&g, sp, { .resolution = mesh::MAX_SDF_RESOLUTION + 1 }, mem), mesh::INVALID_SDF_ARGS);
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
		Vec3d[3] tail_pts = { { 0.0, -0.2, -0.35 }, { 0.0, -0.3, -0.65 }, { 0.0, -0.2, -0.90 } };
		double[3] tail_r = { 0.11, 0.07, 0.03 };
		SdfNodeId tail = g.add_chain(tail_pts[..], tail_r[..], 0.03);
		SdfNodeId full_body = g.add_union(grounded, tail, 0.06);
		SdfNodeId vest_mask = g.add_box({ 0.7, 0.35, 0.7 });
		SdfNodeId vest = g.add_garment(full_body, 0.02, 0.02, vest_mask, 0.12, 0.008);

		SdfGraph copy = g.clone(&tracker);
		defer copy.free();

		SdfExtractOptions opts = mesh::DEFAULT_SDF_EXTRACT_OPTIONS;
		opts.resolution = 28;
		PolyMesh m = mesh::sdf_extract_mesh(&copy, full_body, opts, &tracker)!!;
		defer m.free();
		@check_watertight(&m, 0);

		PolyMesh m_vest = mesh::sdf_extract_mesh(&copy, vest, opts, &tracker)!!;
		defer m_vest.free();
		MeshInvariants inv_vest = mesh::check_invariants(&m_vest);
		test::eq(inv_vest.ok, true);
		test::eq(inv_vest.watertight, true);
		test::eq(inv_vest.consistent_winding, true);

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

	// Tiny voxel_size must clamp cleanly without overflow.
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

fn void test_taper_capsule_analytic_degenerates_and_mesh()
{
	SdfGraph g;
	g.init(mem);
	defer g.free();

	// Vertical round cone along Y from (0, 0, 0) r0=0.30 to (0, 0.80, 0) r1=0.10.
	Vec3d a = { 0.0, 0.0, 0.0 };
	Vec3d b = { 0.0, 0.8, 0.0 };
	double r0 = 0.30;
	double r1 = 0.10;
	SdfNodeId tc = g.add_taper_capsule(a, b, r0, r1);

	// Analytic spherical endcaps and interior distances.
	test::eq_approx(g.eval(tc, { 0.0, -0.30, 0.0 }), 0.0, delta: 1e-12);
	test::eq_approx(g.eval(tc, { 0.0, -0.50, 0.0 }), 0.20, delta: 1e-12);
	test::eq_approx(g.eval(tc, { 0.0,  0.90, 0.0 }), 0.0, delta: 1e-12);
	test::eq_approx(g.eval(tc, { 0.0,  1.15, 0.0 }), 0.25, delta: 1e-12);

	// Analytic lateral wall point and outward unit normal.
	double l = 0.8;
	double sin_a = (r0 - r1) / l;
	double cos_a = math::sqrt(1.0 - sin_a * sin_a);
	// Midpoint along lateral tangent segment (s = 0.5 * l * cos_a).
	double mid_u = 0.5 * (r0 * sin_a + (l + r1 * sin_a));
	double mid_rho = 0.5 * (r0 + r1) * cos_a;
	Vec3d wall_pt = { mid_rho, mid_u, 0.0 };
	test::eq_approx(g.eval(tc, wall_pt), 0.0, delta: 1e-12);
	Vec3d wall_out = wall_pt + (Vec3d){ cos_a, sin_a, 0.0 } * 0.15;
	test::eq_approx(g.eval(tc, wall_out), 0.15, delta: 1e-12);
	Vec3d wall_in = wall_pt - (Vec3d){ cos_a, sin_a, 0.0 } * 0.08;
	test::eq_approx(g.eval(tc, wall_in), -0.08, delta: 1e-12);

	Vec3d grad_wall = g.gradient(tc, wall_pt);
	test::eq_approx(grad_wall.x, cos_a, delta: 1e-5);
	test::eq_approx(grad_wall.y, sin_a, delta: 1e-5);
	test::eq_approx(grad_wall.z, 0.0, delta: 1e-5);

	Vec3d grad_cap = g.gradient(tc, { 0.0, -0.30, 0.0 });
	test::eq_approx(grad_cap.y, -1.0, delta: 1e-5);

	// Exact tight AABB bounds.
	Aabb3d bb = g.bounds(tc);
	test::eq(bb.valid, true);
	test::eq_approx(bb.min.x, -0.30, delta: 1e-12);
	test::eq_approx(bb.max.x,  0.30, delta: 1e-12);
	test::eq_approx(bb.min.y, -0.30, delta: 1e-12);
	test::eq_approx(bb.max.y,  0.90, delta: 1e-12);

	// Extracted mesh watertightness and exact round-cone volume.
	SdfExtractOptions opts = mesh::DEFAULT_SDF_EXTRACT_OPTIONS;
	opts.resolution = 44;
	PolyMesh m_tc = mesh::sdf_extract_mesh(&g, tc, opts, mem)!!;
	defer m_tc.free();
	MeshInvariants inv_tc = @check_watertight(&m_tc, 0);
	double h_frus = l * cos_a * cos_a;
	double rr0 = r0 * cos_a;
	double rr1 = r1 * cos_a;
	double h0 = r0 * (1.0 + sin_a);
	double h1 = r1 * (1.0 - sin_a);
	double vol_tc = (math::PI / 3.0) * (
		h_frus * (rr0 * rr0 + rr0 * rr1 + rr1 * rr1)
		+ h0 * h0 * (3.0 * r0 - h0)
		+ h1 * h1 * (3.0 * r1 - h1));
	test::eq_approx(inv_tc.volume, vol_tc, delta: vol_tc * 0.03);

	// Rotated arbitrary 3D segment taper capsule has smooth spherical endcaps and same volume.
	Vec3d dir = kmath::vec3d_safe_norm({ 0.6, 0.5, -0.4 });
	Vec3d ra = { -0.2, 0.1, 0.15 };
	Vec3d rb = ra + dir * l;
	SdfNodeId tc_rot = g.add_taper_capsule(ra, rb, r0, r1);
	PolyMesh m_rot = mesh::sdf_extract_mesh(&g, tc_rot, opts, mem)!!;
	defer m_rot.free();
	MeshInvariants inv_rot = @check_watertight(&m_rot, 0);
	test::eq_approx(inv_rot.volume, vol_tc, delta: vol_tc * 0.03);

	// Degenerate 1: zero-length segment collapses cleanly to sphere of max(r0, r1).
	SdfNodeId deg_zero = g.add_taper_capsule({ 0.2, 0.3, -0.1 }, { 0.2, 0.3, -0.1 }, 0.12, 0.25);
	double d_zero = g.eval(deg_zero, { 0.2, 0.3, -0.1 });
	test::eq(math::is_finite(d_zero), true);
	test::eq_approx(d_zero, -0.25, delta: 1e-12);
	test::eq_approx(g.eval(deg_zero, { 0.45, 0.3, -0.1 }), 0.0, delta: 1e-12);

	// Degenerate 2: steep taper |r0 - r1| >= |b - a| (both r0 > r1 and r1 > r0) never produces NaN.
	SdfNodeId deg_steep0 = g.add_taper_capsule({ 0.0, 0.0, 0.0 }, { 0.0, 0.1, 0.0 }, 0.40, 0.15);
	double d_s0 = g.eval(deg_steep0, { 0.0, 0.1, 0.0 });
	test::eq(math::is_finite(d_s0), true);
	test::eq_approx(d_s0, -0.30, delta: 1e-12);
	PolyMesh m_s0 = mesh::sdf_extract_mesh(&g, deg_steep0, { .resolution = 28, .project_iters = 2, .smooth_angle_deg = 60.0f }, mem)!!;
	defer m_s0.free();
	MeshInvariants inv_s0 = @check_watertight(&m_s0, 0);
	double vol_s0 = (4.0 / 3.0) * math::PI * 0.40 * 0.40 * 0.40;
	test::eq_approx(inv_s0.volume, vol_s0, delta: vol_s0 * 0.04);

	SdfNodeId deg_steep1 = g.add_taper_capsule({ 0.0, 0.0, 0.0 }, { 0.0, 0.1, 0.0 }, 0.10, 0.35);
	double d_s1 = g.eval(deg_steep1, { 0.0, 0.1, 0.0 });
	test::eq(math::is_finite(d_s1), true);
	test::eq_approx(d_s1, -0.35, delta: 1e-12);

	// Near-tangent boundary |r0 - r1| == |b - a| - 1e-10 and pointed tip r1 == 0.
	SdfNodeId deg_near = g.add_taper_capsule({ 0.0, 0.0, 0.0 }, { 0.0, 0.2, 0.0 }, 0.30, 0.10 + 1e-10);
	test::eq(math::is_finite(g.eval(deg_near, { 0.1, 0.1, 0.0 })), true);

	SdfNodeId pointed = g.add_taper_capsule_y(0.25, 0.0, 0.6);
	test::eq_approx(g.eval(pointed, { 0.0, 0.3, 0.0 }), 0.0, delta: 1e-12);
	PolyMesh m_pt = mesh::sdf_extract_mesh(&g, pointed, { .resolution = 36, .project_iters = 2, .smooth_angle_deg = 60.0f }, mem)!!;
	defer m_pt.free();
	@check_watertight(&m_pt, 0);
}

fn void test_sdf_chain_multi_joint_and_deep_balance()
{
	SdfGraph g;
	g.init(mem);
	defer g.free();

	// Curved tapered organic tail with 5 joints: sharp (k=0) vs smooth (k=0.05).
	Vec3d[5] pts = {
		{ 0.00, 0.00,  0.00 },
		{ 0.05, 0.12, -0.25 },
		{ 0.14, 0.28, -0.48 },
		{ 0.18, 0.45, -0.62 },
		{ 0.12, 0.60, -0.70 },
	};
	double[5] rads = { 0.16, 0.12, 0.09, 0.06, 0.03 };

	SdfNodeId ch_sharp = g.add_chain(pts[..], rads[..], 0.0);
	SdfNodeId ch_smooth = g.add_chain(pts[..], rads[..], 0.05);

	Aabb3d cb = g.bounds(ch_sharp);
	test::eq(cb.valid, true);
	test::eq_approx(cb.min.y, -0.16, delta: 1e-12);
	test::eq_approx(cb.max.y,  0.63, delta: 1e-12);
	test::eq_approx(cb.min.z, -0.73, delta: 1e-12);

	SdfExtractOptions opts = mesh::DEFAULT_SDF_EXTRACT_OPTIONS;
	opts.resolution = 40;
	PolyMesh m_sharp = mesh::sdf_extract_mesh(&g, ch_sharp, opts, mem)!!;
	defer m_sharp.free();
	MeshInvariants inv_sharp = @check_watertight(&m_sharp, 0);

	PolyMesh m_smooth = mesh::sdf_extract_mesh(&g, ch_smooth, opts, mem)!!;
	defer m_smooth.free();
	MeshInvariants inv_smooth = @check_watertight(&m_smooth, 0);
	test::gt(inv_smooth.volume, inv_sharp.volume);

	// Single-node chain produces a sphere at the joint point.
	Vec3d[1] one_pt = { { 0.25, 0.40, -0.15 } };
	double[1] one_r = { 0.18 };
	SdfNodeId ch_one = g.add_chain(one_pt[..], one_r[..], 0.0);
	test::eq_approx(g.eval(ch_one, one_pt[0]), -0.18, delta: 1e-12);
	PolyMesh m_one = mesh::sdf_extract_mesh(&g, ch_one, { .resolution = 24, .project_iters = 2, .smooth_angle_deg = 60.0f }, mem)!!;
	defer m_one.free();
	@check_watertight(&m_one, 0);

	// Long 160-node chain stays well below MAX_SDF_DEPTH thanks to balanced tree reduction.
	Vec3d[160] long_pts;
	double[160] long_rads;
	for (int i = 0; i < 160; i++)
	{
		double t = (double)i / 159.0;
		long_pts[i] = { 0.12 * math::sin(t * 4.0), t * 1.4, 0.0 };
		long_rads[i] = 0.07 - 0.04 * t;
	}
	SdfNodeId ch_long = g.add_chain(long_pts[..], long_rads[..], 0.01);
	PolyMesh m_long = mesh::sdf_extract_mesh(&g, ch_long, { .resolution = 32, .project_iters = 1, .smooth_angle_deg = 60.0f }, mem)!!;
	defer m_long.free();
	@check_watertight(&m_long, 0);
}

fn void test_sdf_garment_shell_mask_flare_and_no_poke_through()
{
	SdfGraph g;
	g.init(mem);
	defer g.free();

	// Vertical torso/thigh body capsule from y = 0.0 to y = 1.2 (r = 0.18..0.22).
	SdfNodeId body = g.add_taper_capsule({ 0.0, 0.20, 0.0 }, { 0.0, 1.00, 0.0 }, 0.18, 0.22);

	// Use fine voxel_size (~0.01m) so 25mm thin garment walls span >= 2.5 voxels without aliasing.
	SdfExtractOptions opts = {
		.voxel_size = 0.010,
		.project_iters = 2,
		.smooth_angle_deg = 60.0f,
	};

	// 1. Unmasked garment shell wraps entire body with clearance >= offset.
	double off = 0.020;
	double thick = 0.025;
	SdfNodeId wrap = g.add_garment(body, off, thick);
	PolyMesh m_wrap = mesh::sdf_extract_mesh(&g, wrap, opts, mem)!!;
	defer m_wrap.free();
	@check_watertight(&m_wrap, 0);
	foreach (v : m_wrap.verts)
	{
		test::ge(g.eval(body, v), off - 2e-3);
	}

	// 2. Masked tunic (box clipping neck & hem -> genus 1 open-ended tube shell).
	SdfNodeId tunic_mask = g.add_transform(
		g.add_box({ 0.50, 0.30, 0.50 }),
		kmath::mat4d_translate({ 0.0, 0.60, 0.0 }));
	SdfNodeId tunic = g.add_garment(body, off, thick, tunic_mask, 0.0, 0.008);
	Aabb3d tb = g.bounds(tunic);
	test::eq(tb.valid, true);
	test::eq_approx(tb.min.y, 0.30, delta: 1e-9);
	test::eq_approx(tb.max.y, 0.90, delta: 1e-9);

	PolyMesh m_tunic = mesh::sdf_extract_mesh(&g, tunic, opts, mem)!!;
	defer m_tunic.free();
	MeshInvariants inv_tunic = @check_watertight(&m_tunic, 1);
	test::ge(inv_tunic.bounds.min.y, 0.29);
	test::le(inv_tunic.bounds.max.y, 0.91);
	foreach (v : m_tunic.verts)
	{
		test::ge(g.eval(body, v), off - 2e-3);
	}

	// 3. Flared skirt (flare = 0.25 with mask): flares smoothly outward toward lower hem, zero poke-through.
	SdfNodeId skirt = g.add_garment(body, off, thick, tunic_mask, 0.25, 0.008);
	PolyMesh m_skirt = mesh::sdf_extract_mesh(&g, skirt, opts, mem)!!;
	defer m_skirt.free();
	@check_watertight(&m_skirt, 1);

	double top_max_r = 0.0;
	double bot_max_r = 0.0;
	foreach (v : m_skirt.verts)
	{
		test::ge(g.eval(body, v), off - 2e-3);
		double rr = math::sqrt(v.x * v.x + v.z * v.z);
		if (v.y > 0.80 && rr > top_max_r) top_max_r = rr;
		if (v.y < 0.40 && rr > bot_max_r) bot_max_r = rr;
	}
	// Skirt hem flares noticeably wider than the waist despite the body tapering narrower below.
	test::gt(bot_max_r, top_max_r + 0.05);

	// 4. Unmasked flared garment keeps finite tight bounds and zero poke-through.
	SdfNodeId cloak = g.add_garment(body, off, thick, mesh::NO_SDF_NODE, 0.18, 0.0);
	Aabb3d cb = g.bounds(cloak);
	test::eq(cb.valid, true);
	PolyMesh m_cloak = mesh::sdf_extract_mesh(&g, cloak, { .voxel_size = 0.011, .project_iters = 2, .smooth_angle_deg = 60.0f }, mem)!!;
	defer m_cloak.free();
	@check_watertight(&m_cloak, 0);
	foreach (v : m_cloak.verts)
	{
		test::ge(g.eval(body, v), off - 3e-3);
	}
}

fn void test_narrow_band_sparse_tpose_humanoid_and_cull_safety()
{
	SdfGraph g;
	g.init(mem);
	defer g.free();

	// Build a 1.8 m T-pose humanoid SDF (total height ~1.80 m, arm span ~1.64 m, thin depth ~0.34 m).
	SdfNodeId torso = g.add_taper_capsule({ 0.0, 0.92, 0.0 }, { 0.0, 1.38, 0.0 }, 0.13, 0.17);
	SdfNodeId pelvis = g.add_taper_capsule({ 0.0, 0.82, 0.0 }, { 0.0, 0.94, 0.0 }, 0.14, 0.13);
	SdfNodeId neck = g.add_taper_capsule({ 0.0, 1.44, 0.0 }, { 0.0, 1.56, 0.0 }, 0.065, 0.055);
	SdfNodeId head = g.add_transform(
		g.add_ellipsoid({ 0.105, 0.135, 0.115 }),
		kmath::mat4d_translate({ 0.0, 1.665, 0.01 }));

	Vec3d[4] arm_pts = {
		{ 0.18, 1.38, 0.00 },
		{ 0.44, 1.37, -0.01 },
		{ 0.68, 1.36, 0.02 },
		{ 0.80, 1.36, 0.03 },
	};
	double[4] arm_rads = { 0.068, 0.052, 0.038, 0.028 };
	SdfNodeId arm_r = g.add_chain(arm_pts[..], arm_rads[..], 0.02);

	Vec3d[4] leg_pts = {
		{ 0.10, 0.84, 0.00 },
		{ 0.11, 0.46, 0.01 },
		{ 0.10, 0.10, -0.01 },
		{ 0.10, 0.045, 0.09 },
	};
	double[4] leg_rads = { 0.088, 0.062, 0.045, 0.045 };
	SdfNodeId leg_r = g.add_chain(leg_pts[..], leg_rads[..], 0.02);

	SdfNodeId limbs = g.add_mirror(g.add_union(arm_r, leg_r, 0.02), X);
	SdfNodeId core = g.add_union(g.add_union(torso, pelvis, 0.05), g.add_union(neck, head, 0.025), 0.03);
	SdfNodeId humanoid = g.add_union(core, limbs, 0.045);

	Aabb3d hb = g.bounds(humanoid);
	test::eq(hb.valid, true);
	// Conservative AABB includes smooth-union blend padding; actual mesh height is ~1.80 m.
	test::ge(hb.max.y - hb.min.y, 1.80);
	test::le(hb.max.y - hb.min.y, 2.20);

	// Extract at voxel_size = 0.006 (~300 cells tall, ~275 cells wide) using block-sparse narrow band.
	SdfExtractOptions hi_opts = {
		.voxel_size = 0.006,
		.project_iters = 1,
		.smooth_angle_deg = 60.0f,
	};
	PolyMesh m_hi = mesh::sdf_extract_mesh(&g, humanoid, hi_opts, mem)!!;
	defer m_hi.free();
	MeshInvariants inv_hi = @check_watertight(&m_hi, 0);
	test::eq_approx(inv_hi.bounds.max.y - inv_hi.bounds.min.y, 1.80, delta: 0.04);
	test::eq_approx(inv_hi.bounds.max.x - inv_hi.bounds.min.x, 1.65, delta: 0.04);
	test::gt(m_hi.faces.len(), (sz)40_000);

	// Determinism check: identical inputs produce bit-exact vertex/face counts.
	SdfExtractOptions det_opts = { .resolution = 48, .project_iters = 1, .smooth_angle_deg = 60.0f };
	PolyMesh m_d1 = mesh::sdf_extract_mesh(&g, humanoid, det_opts, mem)!!;
	defer m_d1.free();
	PolyMesh m_d2 = mesh::sdf_extract_mesh(&g, humanoid, det_opts, mem)!!;
	defer m_d2.free();
	test::eq(m_d1.verts.len(), m_d2.verts.len());
	test::eq(m_d1.faces.len(), m_d2.faces.len());
	test::eq(m_d1.verts[0].x, m_d2.verts[0].x);
	test::eq(m_d1.verts[0].y, m_d2.verts[0].y);
	test::eq(m_d1.verts[0].z, m_d2.verts[0].z);

	// Zero false culling on distant small satellite + displace + non-uniform scale + thin ellipsoid.
	SdfNodeId main_rock = g.add_displace(
		g.add_transform(g.add_sphere(0.30), kmath::mat4d_translate({ -0.75, -0.60, 0.0 })),
		0.08, 3.0, octaves: 3, seed: 5, ridged: true);
	SdfNodeId sat = g.add_transform(g.add_sphere(0.06), kmath::mat4d_translate({ 0.78, 0.65, 0.12 }));
	SdfNodeId pair = g.add_union(main_rock, sat, 0.0);
	PolyMesh m_pair = mesh::sdf_extract_mesh(&g, pair, { .resolution = 64, .project_iters = 1, .smooth_angle_deg = 60.0f }, mem)!!;
	defer m_pair.free();
	MeshInvariants inv_pair = @check_watertight(&m_pair, 0);
	// Satellite at (+0.78, +0.65, +0.12) with r=0.06 must not be culled by coarse blocks.
	test::eq_approx(inv_pair.bounds.max.x, 0.84, delta: 0.03);
	test::eq_approx(inv_pair.bounds.max.y, 0.71, delta: 0.03);

	// Extreme non-uniform scale (6:1) and thin ellipsoid (7:1) must cull conservatively with exact volume.
	SdfNodeId stretched = g.add_transform(
		g.add_sphere(0.25),
		kmath::mat4d_scale({ 3.0, 0.5, 0.6 }));
	PolyMesh m_str = mesh::sdf_extract_mesh(&g, stretched, { .resolution = 64, .project_iters = 2, .smooth_angle_deg = 60.0f }, mem)!!;
	defer m_str.free();
	MeshInvariants inv_str = @check_watertight(&m_str, 0);
	double vol_str = (4.0 / 3.0) * math::PI * (0.75 * 0.125 * 0.15);
	test::eq_approx(inv_str.volume, vol_str, delta: vol_str * 0.05);
	test::eq_approx(inv_str.bounds.max.x, 0.75, delta: 0.02);

	SdfNodeId needle = g.add_ellipsoid({ 0.98, 0.14, 0.14 });
	PolyMesh m_ndl = mesh::sdf_extract_mesh(&g, needle, { .resolution = 64, .project_iters = 2, .smooth_angle_deg = 60.0f }, mem)!!;
	defer m_ndl.free();
	MeshInvariants inv_ndl = @check_watertight(&m_ndl, 0);
	double vol_ndl = (4.0 / 3.0) * math::PI * 0.98 * 0.14 * 0.14;
	test::eq_approx(inv_ndl.volume, vol_ndl, delta: vol_ndl * 0.06);
	test::eq_approx(inv_ndl.bounds.max.x, 0.98, delta: 0.03);

	// Flared tunic directly over the 1.8 m T-pose humanoid at 6mm voxel_size: watertight & zero poke-through.
	SdfNodeId tunic_box = g.add_transform(
		g.add_box({ 0.45, 0.40, 0.35 }),
		kmath::mat4d_translate({ 0.0, 1.05, 0.0 }));
	SdfNodeId h_tunic = g.add_garment(humanoid, 0.015, 0.018, tunic_box, 0.18, 0.008);
	PolyMesh m_ht = mesh::sdf_extract_mesh(&g, h_tunic, hi_opts, mem)!!;
	defer m_ht.free();
	MeshInvariants inv_ht = mesh::check_invariants(&m_ht);
	test::eq(inv_ht.ok, true);
	test::eq(inv_ht.watertight, true);
	test::eq(inv_ht.consistent_winding, true);
	test::eq(inv_ht.boundary_edges, (sz)0);
	test::eq(inv_ht.non_manifold_edges, (sz)0);
	test::eq(inv_ht.degenerate_faces, (sz)0);
	test::gt(inv_ht.volume, 0.0);
	foreach (v : m_ht.verts)
	{
		test::ge(g.eval(humanoid, v), 0.015 - 2e-3);
	}
}

fn void test_kiln_eval_taper_capsule_chain_and_garment()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`# Positional, named, and vertical shorthand sdf_taper_capsule
tc_pos = sdf_taper_capsule((0, 0, 0), (0, 0.6, 0.2), 0.18, 0.07) | sdf_mesh(res=32)
tc_kw  = sdf_taper_capsule(a=(0, 0, 0), b=(0.3, 0.5, 0), r_bot=0.16, r_top=0.06) | sdf_mesh(res=32)
tc_y   = sdf_taper_capsule(0.18, 0.08, 0.6) | sdf_mesh(res=32)

# Multi-joint chains: (pt, r) tuples, 4-tuples, and 1-node sphere
tail_s = sdf_chain([((0, 0, 0), 0.14), ((0.12, 0.25, -0.15), 0.09), ((0.20, 0.50, -0.25), 0.04)], k=0.03)
  | sdf_mesh(res=32)
limb_4 = sdf_chain([(0, 0, 0, 0.15), (0, 0.35, 0, 0.10), (0.05, 0.70, 0.05, 0.05)], k=0.0)
  | sdf_mesh(res=32)
orb_1  = sdf_chain([((0.1, 0.2, 0), 0.15)]) | sdf_mesh(res=24)

# Pipeable and direct sdf_garment with mask & flare
_body  = sdf_taper_capsule((0, 0.2, 0), (0, 1.0, 0), 0.18, 0.22)
_tmask = sdf_box(1.0, 0.6, 1.0) | move(0, 0.6, 0)
tunic  = _body | sdf_garment(offset=0.02, thickness=0.025, mask=_tmask, flare=0.20, k=0.008) | sdf_mesh(voxel_size=0.010)
hood   = sdf_garment(_body, offset=0.02, thickness=0.025) | sdf_mesh(voxel_size=0.011)`;

	EvalResult res = ev.eval(script);
	defer res.free();
	test::eq(res.ok, true);

	String[8] parts = { "tc_pos", "tc_kw", "tc_y", "tail_s", "limb_4", "orb_1", "tunic", "hood" };
	int[8] genera   = { 0,        0,       0,      0,        0,        0,       1,       0 };
	for (sz i = 0; i < parts.len; i++)
	{
		ScenePart* part = ev.scene.find_part(parts[i])!!;
		@check_watertight(&part.mesh, genera[i]);
	}

	// Verify tunic clears the body with zero skin poke-through.
	SdfGraph g_ref;
	g_ref.init(mem);
	defer g_ref.free();
	SdfNodeId body_ref = g_ref.add_taper_capsule({ 0.0, 0.2, 0.0 }, { 0.0, 1.0, 0.0 }, 0.18, 0.22);
	ScenePart* tunic_part = ev.scene.find_part("tunic")!!;
	foreach (v : tunic_part.mesh.verts)
	{
		test::ge(g_ref.eval(body_ref, v), 0.02 - 2e-3);
	}

	// Verify error handling on invalid arguments.
	String[6] bad_scripts = {
		`bad1 = sdf_chain([])`,
		`bad2 = sdf_chain([((0, 0, 0), -0.1)])`,
		`bad3 = sdf_chain([((0, 0, 0), 0.0)])`,
		`bad4 = sdf_taper_capsule((0, 0, 0), (0, 1, 0), -0.1, 0.2)`,
		`bad5 = sdf_sphere(0.4) | sdf_garment(thickness=0.0)`,
		`bad6 = sdf_sphere(0.4) | sdf_garment(mask=123)`,
	};
	foreach (bad : bad_scripts)
	{
		EvalResult br = ev.eval(bad);
		defer br.free();
		test::eq(br.ok, false);
	}

	// Verify SPEC_SCULPT documents all three new builtins.
	String sculpt_spec = lang::get_spec("sculpt");
	test::eq(sculpt_spec.contains("sdf_taper_capsule"), true);
	test::eq(sculpt_spec.contains("sdf_chain"), true);
	test::eq(sculpt_spec.contains("sdf_garment"), true);
}
