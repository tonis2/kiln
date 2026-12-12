module kiln::decimate_test;

import std::collections::list;
import std::collections::map;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;

// Build a watertight `w x h x d` box with `n x n` quads per face and optional per-side materials.
fn PolyMesh make_subdivided_box(double w, double h, double d, int n, bool multi_mat, Allocator allocator) @local
{
	PolyMesh out;
	out.init(allocator);

	double hx = w * 0.5;
	double hy = h * 0.5;
	double hz = d * 0.5;

	// 6 faces defined by origin corner, u-axis step, v-axis step, and material id (CCW outward).
	Vec3d[6] origins = {
		{ -hx, -hy,  hz }, // +Z front
		{  hx, -hy, -hz }, // -Z back
		{  hx, -hy,  hz }, // +X right
		{ -hx, -hy, -hz }, // -X left
		{ -hx,  hy,  hz }, // +Y top
		{ -hx, -hy, -hz }, // -Y bottom
	};
	Vec3d[6] u_dirs = {
		{  w, 0,  0 },
		{ -w, 0,  0 },
		{  0, 0, -d },
		{  0, 0,  d },
		{  w, 0,  0 },
		{  w, 0,  0 },
	};
	Vec3d[6] v_dirs = {
		{ 0, h,  0 },
		{ 0, h,  0 },
		{ 0, h,  0 },
		{ 0, h,  0 },
		{ 0, 0, -d },
		{ 0, 0,  d },
	};
	MatId[6] mats = multi_mat
		? (MatId[6]){ 0, 0, 0, 0, 1, 2 }
		: (MatId[6]){ 0, 0, 0, 0, 0, 0 };

	double inv_n = 1.0 / (double)n;
	for (sz f = 0; f < 6; f++)
	{
		uint base = (uint)out.verts.len();
		for (int iv = 0; iv <= n; iv++)
		{
			double tv = (double)iv * inv_n;
			for (int iu = 0; iu <= n; iu++)
			{
				double tu = (double)iu * inv_n;
				Vec3d p = origins[f] + u_dirs[f] * tu + v_dirs[f] * tv;
				out.add_vert(p);
			}
		}

		uint stride = (uint)(n + 1);
		for (int iv = 0; iv < n; iv++)
		{
			for (int iu = 0; iu < n; iu++)
			{
				uint a = base + (uint)iv * stride + (uint)iu;
				uint b = a + 1;
				uint c = a + stride + 1;
				uint dd = a + stride;
				out.add_face({ a, b, c, dd }, mats[f]);
			}
		}
	}

	out.weld_vertices(1e-7);
	return out;
}

fn double max_uv_edge_len(PolyMesh* m) @local
{
	double max_len = 0.0;
	foreach (f : m.faces)
	{
		for (sz k = 0; k < f.count; k++)
		{
			Vec2f a = m.uvs[f.start + k];
			Vec2f b = m.uvs[f.start + (k + 1) % f.count];
			double dx = (double)(b.x - a.x);
			double dy = (double)(b.y - a.y);
			double len = math::sqrt(dx * dx + dy * dy);
			if (len > max_len) max_len = len;
		}
	}
	return max_len;
}

fn void assert_uvs_valid(PolyMesh* m) @local
{
	test::eq(m.uvs.len(), m.face_verts.len());
	test::gt(m.uvs.len(), 0);
	foreach (uv : m.uvs)
	{
		test::eq(math::is_finite(uv.x), true);
		test::eq(math::is_finite(uv.y), true);
		test::ge(uv.x, -1e-5f);
		test::le(uv.x, 1.0f + 1e-5f);
		test::ge(uv.y, -1e-5f);
		test::le(uv.y, 1.0f + 1e-5f);
	}
}

fn void test_decimate_sphere_ratio_and_target() @test
{
	PolyMesh sphere = mesh::prim_sphere(1.0, segs: 32, rings: 24, allocator: mem)!!;
	defer sphere.free();

	MeshInvariants inv_in = mesh::check_invariants(&sphere);
	test::eq(inv_in.ok, true);
	test::eq(inv_in.genus, 0);
	test::eq(inv_in.tris, 1472);

	// 1. Ratio 0.5 decimation.
	DecimateOptions opts_half = mesh::default_decimate_options();
	opts_half.ratio = 0.5;
	PolyMesh half = mesh::op_decimate(&sphere, opts_half, mem)!!;
	defer half.free();

	MeshInvariants inv_half = mesh::check_invariants(&half);
	test::eq(inv_half.ok, true);
	test::eq(inv_half.watertight, true);
	test::eq(inv_half.consistent_winding, true);
	test::eq(inv_half.degenerate_faces, 0);
	test::eq(inv_half.genus, 0);
	test::le(inv_half.tris, 740);
	test::ge(inv_half.tris, 700);
	test::eq_approx(inv_half.volume, inv_in.volume, delta: inv_in.volume * 0.02);

	// 2. Explicit target_tris = 200 decimation.
	DecimateOptions opts_200 = mesh::default_decimate_options();
	opts_200.target_tris = 200;
	PolyMesh low = mesh::op_decimate(&sphere, opts_200, mem)!!;
	defer low.free();

	MeshInvariants inv_low = mesh::check_invariants(&low);
	test::eq(inv_low.ok, true);
	test::eq(inv_low.watertight, true);
	test::eq(inv_low.consistent_winding, true);
	test::eq(inv_low.degenerate_faces, 0);
	test::eq(inv_low.genus, 0);
	test::le(inv_low.tris, 210);
	test::ge(inv_low.tris, 180);
	test::eq_approx(inv_low.volume, inv_in.volume, delta: inv_in.volume * 0.05);

	// 3. Far-from-origin translated sphere preserves conditioning and volume.
	PolyMesh shifted = sphere.clone(mem);
	defer shifted.free();
	shifted.transform(kmath::mat4d_translate({ 1200.0, -850.0, 400.0 }));
	PolyMesh shifted_low = mesh::op_decimate(&shifted, opts_200, mem)!!;
	defer shifted_low.free();

	MeshInvariants inv_shifted = mesh::check_invariants(&shifted_low);
	test::eq(inv_shifted.ok, true);
	test::eq(inv_shifted.genus, 0);
	test::le(inv_shifted.tris, 210);
	test::eq_approx(inv_shifted.volume, inv_in.volume, delta: inv_in.volume * 0.05);
}

fn void test_decimate_torus_preserves_genus() @test
{
	PolyMesh torus = mesh::prim_torus(1.0, 0.35, major_segs: 32, minor_segs: 16, allocator: mem)!!;
	defer torus.free();

	MeshInvariants inv_in = mesh::check_invariants(&torus);
	test::eq(inv_in.ok, true);
	test::eq(inv_in.genus, 1);
	test::eq(inv_in.tris, 1024);

	DecimateOptions opts = mesh::default_decimate_options();
	opts.ratio = 0.35;
	PolyMesh dec = mesh::op_decimate(&torus, opts, mem)!!;
	defer dec.free();

	MeshInvariants inv = mesh::check_invariants(&dec);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.degenerate_faces, 0);
	test::eq(inv.genus, 1);
	test::le(inv.tris, 370);
	test::ge(inv.tris, 320);
	test::eq_approx(inv.volume, inv_in.volume, delta: inv_in.volume * 0.05);

	// Aggressive decimation still preserves the torus hole and genus == 1.
	DecimateOptions aggressive = mesh::default_decimate_options();
	aggressive.target_tris = 96;
	PolyMesh coarse = mesh::op_decimate(&torus, aggressive, mem)!!;
	defer coarse.free();

	MeshInvariants inv_coarse = mesh::check_invariants(&coarse);
	test::eq(inv_coarse.ok, true);
	test::eq(inv_coarse.genus, 1);
	test::le(inv_coarse.tris, 110);
}

fn void test_decimate_preserves_uvs() @test
{
	// UV-unwrapped sphere decimated to 50%.
	PolyMesh sphere = mesh::prim_sphere(1.0, segs: 24, rings: 16, allocator: mem)!!;
	defer sphere.free();
	mesh::op_uv_unwrap(&sphere, angle_deg: 45.0, margin: 0.01)!!;
	assert_uvs_valid(&sphere);

	DecimateOptions opts = mesh::default_decimate_options();
	opts.ratio = 0.5;
	opts.preserve_uv = true;

	PolyMesh out_s = mesh::op_decimate(&sphere, opts, mem)!!;
	defer out_s.free();

	MeshInvariants inv_s = mesh::check_invariants(&out_s);
	test::eq(inv_s.ok, true);
	test::eq(inv_s.watertight, true);
	test::eq(inv_s.consistent_winding, true);
	test::eq(inv_s.degenerate_faces, 0);
	test::eq(inv_s.genus, 0);
	test::lt(inv_s.tris, sphere.tri_count());
	test::le(inv_s.tris, (sz)(sphere.tri_count() * 6 / 10));
	assert_uvs_valid(&out_s);
	// No triangle should span across distinct UV charts after seam-preserving decimation.
	double in_max_uv = max_uv_edge_len(&sphere);
	double out_max_uv = max_uv_edge_len(&out_s);
	test::le(out_max_uv, in_max_uv * 2.5 + 0.05);

	// UV-unwrapped cylinder decimated to 50%.
	PolyMesh cyl = mesh::prim_cyl(0.5, 1.5, segs: 32, allocator: mem)!!;
	defer cyl.free();
	mesh::op_uv_unwrap(&cyl, angle_deg: 45.0, margin: 0.01)!!;
	assert_uvs_valid(&cyl);

	PolyMesh out_c = mesh::op_decimate(&cyl, opts, mem)!!;
	defer out_c.free();

	MeshInvariants inv_c = mesh::check_invariants(&out_c);
	test::eq(inv_c.ok, true);
	test::eq(inv_c.degenerate_faces, 0);
	test::eq(inv_c.genus, 0);
	test::lt(inv_c.tris, cyl.tri_count());
	assert_uvs_valid(&out_c);
	test::le(max_uv_edge_len(&out_c), max_uv_edge_len(&cyl) * 1.5 + 0.05);

	// Non-preserving UV mode still emits valid finite UVs in [0, 1].
	DecimateOptions no_uv = opts;
	no_uv.preserve_uv = false;
	PolyMesh out_nouv = mesh::op_decimate(&sphere, no_uv, mem)!!;
	defer out_nouv.free();
	test::eq(mesh::check_invariants(&out_nouv).ok, true);
	assert_uvs_valid(&out_nouv);
}

fn void test_decimate_preserves_materials() @test
{
	// Cylinder with sides = Mat 0, top cap = Mat 1, bottom cap = Mat 2.
	PolyMesh cyl = mesh::prim_cyl(0.6, 1.5, segs: 32, allocator: mem)!!;
	defer cyl.free();

	sz face_count = cyl.faces.len();
	test::eq(face_count, 34); // 32 side quads + top cap + bottom cap
	cyl.faces[face_count - 2].material = 1;
	cyl.faces[face_count - 1].material = 2;

	MeshInvariants inv_cyl_in = mesh::check_invariants(&cyl);

	DecimateOptions opts = mesh::default_decimate_options();
	opts.ratio = 0.5;
	opts.preserve_materials = true;
	PolyMesh out_cyl = mesh::op_decimate(&cyl, opts, mem)!!;
	defer out_cyl.free();

	MeshInvariants inv_cyl = mesh::check_invariants(&out_cyl);
	test::eq(inv_cyl.ok, true);
	test::eq(inv_cyl.genus, 0);
	test::lt(inv_cyl.tris, cyl.tri_count());
	test::eq_approx(inv_cyl.volume, inv_cyl_in.volume, delta: inv_cyl_in.volume * 0.05);

	sz[3] mat_tris = { 0, 0, 0 };
	foreach (f : out_cyl.faces)
	{
		test::lt((uint)f.material, 3u);
		mat_tris[(uint)f.material]++;
	}
	test::gt(mat_tris[0], 0);
	test::gt(mat_tris[1], 0);
	test::gt(mat_tris[2], 0);

	// Subdivided multi-material box collapses down to exact 12 tris keeping all 3 materials & volume.
	PolyMesh mbox = make_subdivided_box(2.0, 1.0, 1.0, 4, true, mem);
	defer mbox.free();

	DecimateOptions box_opts = mesh::default_decimate_options();
	box_opts.target_tris = 12;
	box_opts.preserve_materials = true;
	PolyMesh out_box = mesh::op_decimate(&mbox, box_opts, mem)!!;
	defer out_box.free();

	MeshInvariants inv_box = mesh::check_invariants(&out_box);
	test::eq(inv_box.ok, true);
	test::eq(inv_box.genus, 0);
	test::eq(inv_box.tris, 12);
	test::eq_approx(inv_box.volume, 2.0, delta: 1e-6);

	sz[3] bmat = { 0, 0, 0 };
	foreach (f : out_box.faces)
	{
		test::lt((uint)f.material, 3u);
		bmat[(uint)f.material]++;
	}
	test::gt(bmat[0], 0);
	test::gt(bmat[1], 0);
	test::gt(bmat[2], 0);
}

fn void test_decimate_sharp_box_and_open_boundary() @test
{
	// 1. Subdivided 2x1x1 box (192 tris) collapses cleanly down to exact 12-tri sharp box.
	PolyMesh sub_box = make_subdivided_box(2.0, 1.0, 1.0, 4, false, mem);
	defer sub_box.free();
	test::eq(sub_box.tri_count(), 192);

	DecimateOptions opts = mesh::default_decimate_options();
	opts.target_tris = 12;
	opts.sharp_angle_deg = 35.0;
	PolyMesh out_sub = mesh::op_decimate(&sub_box, opts, mem)!!;
	defer out_sub.free();

	MeshInvariants inv_sub = mesh::check_invariants(&out_sub);
	test::eq(inv_sub.ok, true);
	test::eq(inv_sub.genus, 0);
	test::eq(inv_sub.tris, 12);
	test::eq_approx(inv_sub.volume, 2.0, delta: 1e-6);
	test::eq_approx(inv_sub.surface_area, 10.0, delta: 1e-6);
	test::eq_approx(inv_sub.bounds.min.x, -1.0, delta: 1e-6);
	test::eq_approx(inv_sub.bounds.max.x,  1.0, delta: 1e-6);
	test::eq_approx(inv_sub.bounds.min.y, -0.5, delta: 1e-6);
	test::eq_approx(inv_sub.bounds.max.y,  0.5, delta: 1e-6);
	test::eq_approx(inv_sub.bounds.min.z, -0.5, delta: 1e-6);
	test::eq_approx(inv_sub.bounds.max.z,  0.5, delta: 1e-6);

	// 2. Direct prim_box (12 tris) keeps its sharp corners, silhouette, and exact volume.
	PolyMesh raw_box = mesh::prim_box(2.0, 1.0, 1.0, mem)!!;
	defer raw_box.free();

	DecimateOptions half = mesh::default_decimate_options();
	half.ratio = 0.5;
	PolyMesh out_raw = mesh::op_decimate(&raw_box, half, mem)!!;
	defer out_raw.free();

	MeshInvariants inv_raw = mesh::check_invariants(&out_raw);
	test::eq(inv_raw.ok, true);
	test::eq(inv_raw.genus, 0);
	test::eq_approx(inv_raw.volume, 2.0, delta: 1e-6);
	test::eq_approx(inv_raw.bounds.size().x, 2.0, delta: 1e-6);
	test::eq_approx(inv_raw.bounds.size().y, 1.0, delta: 1e-6);
	test::eq_approx(inv_raw.bounds.size().z, 1.0, delta: 1e-6);

	// 3. Open grid preserves its exact outer boundary silhouette and area.
	PolyMesh grid = mesh::prim_plane(2.0, 2.0, segs_x: 8, segs_z: 8, allocator: mem)!!;
	defer grid.free();

	DecimateOptions bdy_opts = mesh::default_decimate_options();
	bdy_opts.target_tris = 16;
	bdy_opts.preserve_boundary = true;
	PolyMesh out_grid = mesh::op_decimate(&grid, bdy_opts, mem)!!;
	defer out_grid.free();

	MeshInvariants inv_grid = mesh::check_invariants(&out_grid);
	test::eq(inv_grid.non_manifold_edges, 0);
	test::eq(inv_grid.consistent_winding, true);
	test::eq(inv_grid.degenerate_faces, 0);
	test::gt(inv_grid.boundary_edges, 0);
	test::le(inv_grid.tris, 20);
	test::eq_approx(inv_grid.surface_area, 4.0, delta: 1e-6);
	test::eq_approx(inv_grid.bounds.min.x, -1.0, delta: 1e-6);
	test::eq_approx(inv_grid.bounds.max.x,  1.0, delta: 1e-6);
	test::eq_approx(inv_grid.bounds.min.z, -1.0, delta: 1e-6);
	test::eq_approx(inv_grid.bounds.max.z,  1.0, delta: 1e-6);
}

fn void test_decimate_max_error_clone_and_invalid_args() @test
{
	PolyMesh sphere = mesh::prim_sphere(1.0, segs: 24, rings: 16, allocator: mem)!!;
	defer sphere.free();
	sphere.smooth_shading = false;
	sphere.smooth_angle_deg = 42.0f;
	sphere.pivot = { 0.1, 0.2, 0.3 };

	sz in_tris = sphere.tri_count();

	// Tight max_error stops early before reaching target_tris.
	DecimateOptions err_opts = mesh::default_decimate_options();
	err_opts.target_tris = 50;
	err_opts.max_error = 1e-6;
	PolyMesh limited = mesh::op_decimate(&sphere, err_opts, mem)!!;
	defer limited.free();

	MeshInvariants inv_lim = mesh::check_invariants(&limited);
	test::eq(inv_lim.ok, true);
	test::lt(inv_lim.tris, in_tris);
	test::gt(inv_lim.tris, 50);
	test::eq(limited.smooth_shading, false);
	test::eq_approx(limited.smooth_angle_deg, 42.0f, delta: 1e-5f);
	test::eq_approx(limited.pivot.y, 0.2, delta: 1e-9);

	// Zero-error limit (unlimited) reaches much closer to target than tight max_error.
	DecimateOptions unlim_opts = err_opts;
	unlim_opts.max_error = 0.0;
	PolyMesh unlimited = mesh::op_decimate(&sphere, unlim_opts, mem)!!;
	defer unlimited.free();
	test::lt(unlimited.tri_count(), limited.tri_count());

	// ratio == 1.0 returns lossless clone.
	DecimateOptions keep_all = mesh::default_decimate_options();
	keep_all.ratio = 1.0;
	PolyMesh cloned = mesh::op_decimate(&sphere, keep_all, mem)!!;
	defer cloned.free();
	test::eq(cloned.faces.len(), sphere.faces.len());
	test::eq(cloned.verts.len(), sphere.verts.len());

	// Invalid arguments return INVALID_DECIMATE_ARGS.
	DecimateOptions bad = mesh::default_decimate_options();
	bad.target_tris = -1;
	test::@error(mesh::op_decimate(&sphere, bad, mem), mesh::INVALID_DECIMATE_ARGS);

	bad = mesh::default_decimate_options();
	bad.ratio = 0.0;
	test::@error(mesh::op_decimate(&sphere, bad, mem), mesh::INVALID_DECIMATE_ARGS);

	bad = mesh::default_decimate_options();
	bad.ratio = -0.25;
	test::@error(mesh::op_decimate(&sphere, bad, mem), mesh::INVALID_DECIMATE_ARGS);

	bad = mesh::default_decimate_options();
	bad.ratio = 1.5;
	test::@error(mesh::op_decimate(&sphere, bad, mem), mesh::INVALID_DECIMATE_ARGS);

	bad = mesh::default_decimate_options();
	bad.ratio = double::nan;
	test::@error(mesh::op_decimate(&sphere, bad, mem), mesh::INVALID_DECIMATE_ARGS);

	bad = mesh::default_decimate_options();
	bad.max_error = -1e-4;
	test::@error(mesh::op_decimate(&sphere, bad, mem), mesh::INVALID_DECIMATE_ARGS);

	bad = mesh::default_decimate_options();
	bad.max_error = double::inf;
	test::@error(mesh::op_decimate(&sphere, bad, mem), mesh::INVALID_DECIMATE_ARGS);

	bad = mesh::default_decimate_options();
	bad.sharp_angle_deg = -5.0;
	test::@error(mesh::op_decimate(&sphere, bad, mem), mesh::INVALID_DECIMATE_ARGS);

	bad = mesh::default_decimate_options();
	bad.sharp_angle_deg = 185.0;
	test::@error(mesh::op_decimate(&sphere, bad, mem), mesh::INVALID_DECIMATE_ARGS);
}

fn void test_decimate_no_leaks() @test
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	// Empty mesh.
	PolyMesh empty;
	empty.init(&tracker);
	DecimateOptions opts = mesh::default_decimate_options();
	PolyMesh empty_out = mesh::op_decimate(&empty, opts, &tracker)!!;
	test::eq(empty_out.faces.len(), 0);
	empty_out.free();
	empty.free();

	// Sphere + UV unwrap + decimation + invalid args path.
	PolyMesh sphere = mesh::prim_sphere(1.0, segs: 20, rings: 12, allocator: &tracker)!!;
	mesh::op_uv_unwrap(&sphere, angle_deg: 45.0, margin: 0.01)!!;

	DecimateOptions bad = opts;
	bad.ratio = 0.0;
	test::@error(mesh::op_decimate(&sphere, bad, &tracker), mesh::INVALID_DECIMATE_ARGS);

	PolyMesh dec_sphere = mesh::op_decimate(&sphere, opts, &tracker)!!;
	test::eq(mesh::check_invariants(&dec_sphere).ok, true);
	dec_sphere.free();
	sphere.free();

	// Torus + multi-material subdivided box.
	PolyMesh torus = mesh::prim_torus(1.0, 0.3, major_segs: 24, minor_segs: 12, allocator: &tracker)!!;
	PolyMesh dec_torus = mesh::op_decimate(&torus, opts, &tracker)!!;
	test::eq(mesh::check_invariants(&dec_torus).genus, 1);
	dec_torus.free();
	torus.free();

	PolyMesh mbox = make_subdivided_box(2.0, 1.0, 1.0, 3, true, &tracker);
	DecimateOptions box_opts = mesh::default_decimate_options();
	box_opts.target_tris = 24;
	PolyMesh dec_box = mesh::op_decimate(&mbox, box_opts, &tracker)!!;
	test::eq(mesh::check_invariants(&dec_box).ok, true);
	dec_box.free();
	mbox.free();

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_decimate_extreme_shell_minimum_and_multishell() @test
{
	// Extreme target on a closed icosphere must never collapse below 4 tris or break manifoldness.
	PolyMesh ico = mesh::prim_icosphere(1.0, subdiv: 2, allocator: mem)!!;
	defer ico.free();

	DecimateOptions extreme = { .target_tris = 1 };
	PolyMesh tiny = mesh::op_decimate(&ico, extreme, mem)!!;
	defer tiny.free();

	MeshInvariants inv_tiny = mesh::check_invariants(&tiny);
	test::eq(inv_tiny.ok, true);
	test::eq(inv_tiny.watertight, true);
	test::eq(inv_tiny.consistent_winding, true);
	test::eq(inv_tiny.degenerate_faces, 0);
	test::eq(inv_tiny.genus, 0);
	test::ge(inv_tiny.tris, 4);
	test::le(inv_tiny.tris, 20);

	// Disjoint two-shell mesh stays watertight, manifold, and genus 0.
	PolyMesh s1 = mesh::prim_icosphere(0.8, subdiv: 2, allocator: mem)!!;
	defer s1.free();
	PolyMesh s2 = mesh::prim_icosphere(0.8, subdiv: 2, allocator: mem)!!;
	defer s2.free();
	s2.transform(kmath::mat4d_translate({ 3.0, 0.0, 0.0 }));
	s1.append(&s2);

	DecimateOptions opts = mesh::default_decimate_options();
	opts.ratio = 0.25;
	PolyMesh pair = mesh::op_decimate(&s1, opts, mem)!!;
	defer pair.free();

	MeshInvariants inv_pair = mesh::check_invariants(&pair);
	test::eq(inv_pair.ok, true);
	test::eq(inv_pair.genus, 0);
	test::le(inv_pair.tris, (sz)(s1.tri_count() * 3 / 10));
	test::ge(inv_pair.tris, 8);

	// Single open triangle does not crash or delete itself.
	PolyMesh one_tri;
	one_tri.init(mem);
	defer one_tri.free();
	one_tri.add_vert({ 0, 0, 0 });
	one_tri.add_vert({ 1, 0, 0 });
	one_tri.add_vert({ 0, 1, 0 });
	one_tri.add_face({ 0, 1, 2 });
	PolyMesh one_out = mesh::op_decimate(&one_tri, opts, mem)!!;
	defer one_out.free();
	test::eq(one_out.tri_count(), 1);
}

fn void test_decimate_bounds_never_overshoot_curved_lathe() @test
{
	// Stepped curved lathe ring grounded at y = 0 must never spike below floor or outside AABB on coarse LODs.
	Vec2d[9] prof = {
		{ 0.0, 0.004 },
		{ 0.078, 0.004 },
		{ 0.081, 0.000 },
		{ 0.092, 0.000 },
		{ 0.096, 0.004 },
		{ 0.096, 0.014 },
		{ 0.091, 0.020 },
		{ 0.086, 0.022 },
		{ 0.0, 0.022 },
	};
	PolyMesh ring = mesh::build_lathe(prof[..], segs: 36, allocator: mem)!!;
	defer ring.free();

	Aabb3d in_box = ring.aabb();
	DecimateOptions opts = mesh::default_decimate_options();
	opts.ratio = 0.25;
	PolyMesh coarse = mesh::op_decimate(&ring, opts, mem)!!;
	defer coarse.free();

	MeshInvariants inv = mesh::check_invariants(&coarse);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::lt(inv.tris, ring.tri_count() / 2);

	Aabb3d out_box = coarse.aabb();
	test::ge(out_box.min.x, in_box.min.x - 1e-6);
	test::ge(out_box.min.y, in_box.min.y - 1e-6);
	test::ge(out_box.min.z, in_box.min.z - 1e-6);
	test::le(out_box.max.x, in_box.max.x + 1e-6);
	test::le(out_box.max.y, in_box.max.y + 1e-6);
	test::le(out_box.max.z, in_box.max.z + 1e-6);
}

struct UvChartBox @local
{
	float min_u;
	float min_v;
	float max_u;
	float max_v;
}

fn ulong quant_uv_key(Vec2f uv) @local @inline
{
	uint qx = (uint)math::clamp(math::round((double)uv.x * 10000.0), 0.0, 100000.0);
	uint qy = (uint)math::clamp(math::round((double)uv.y * 10000.0), 0.0, 100000.0);
	return ((ulong)qx << 32) | (ulong)qy;
}

fn sz uf_find(List {sz}* parent, sz x) @local
{
	sz cur = x;
	while ((*parent)[cur] != cur)
	{
		(*parent)[cur] = (*parent)[(*parent)[cur]];
		cur = (*parent)[cur];
	}
	return cur;
}

// Count faces in `dec` whose corners do not all lie inside any single connected UV chart AABB of `src`.
fn sz count_cross_chart_faces(PolyMesh* src, PolyMesh* dec, sz* out_src_charts = null) @local => @pool()
{
	HashMap {ulong, sz} key_to_id;
	key_to_id.tinit(src.uvs.len() + 16);
	List {sz} parent;
	parent.tinit(src.uvs.len() + 16);

	foreach (f : src.faces)
	{
		if (f.count < 3) continue;
		sz first_id = -1;
		for (sz k = 0; k < f.count; k++)
		{
			ulong key = quant_uv_key(src.uvs[f.start + k]);
			sz id;
			if (try existing = key_to_id[key])
			{
				id = existing;
			}
			else
			{
				id = parent.len();
				parent.push(id);
				key_to_id[key] = id;
			}
			if (first_id < 0)
			{
				first_id = id;
			}
			else
			{
				sz ra = uf_find(&parent, first_id);
				sz rb = uf_find(&parent, id);
				if (ra != rb) parent[rb] = ra;
			}
		}
	}

	HashMap {sz, sz} root_to_chart;
	root_to_chart.tinit(64);
	List {UvChartBox} charts;
	charts.tinit(64);

	foreach (f : src.faces)
	{
		if (f.count < 3) continue;
		sz root = uf_find(&parent, key_to_id[quant_uv_key(src.uvs[f.start])]!!);
		sz ci;
		if (try existing = root_to_chart[root])
		{
			ci = existing;
		}
		else
		{
			ci = charts.len();
			root_to_chart[root] = ci;
			Vec2f u0 = src.uvs[f.start];
			charts.push({ .min_u = u0.x, .min_v = u0.y, .max_u = u0.x, .max_v = u0.y });
		}
		UvChartBox* b = charts.get_ref(ci);
		for (sz k = 0; k < f.count; k++)
		{
			Vec2f uv = src.uvs[f.start + k];
			if (uv.x < b.min_u) b.min_u = uv.x;
			if (uv.y < b.min_v) b.min_v = uv.y;
			if (uv.x > b.max_u) b.max_u = uv.x;
			if (uv.y > b.max_v) b.max_v = uv.y;
		}
	}
	if (out_src_charts != null) *out_src_charts = charts.len();

	const float EPS = 1e-3f;
	sz bad = 0;
	foreach (f : dec.faces)
	{
		if (f.count < 3) continue;
		bool matched = false;
		foreach (&b : charts)
		{
			bool ok = true;
			for (sz k = 0; k < f.count; k++)
			{
				Vec2f uv = dec.uvs[f.start + k];
				if (uv.x < b.min_u - EPS || uv.x > b.max_u + EPS
					|| uv.y < b.min_v - EPS || uv.y > b.max_v + EPS)
				{
					ok = false;
					break;
				}
			}
			if (ok)
			{
				matched = true;
				break;
			}
		}
		if (!matched) bad++;
	}
	return bad;
}

fn void count_left_right_tris(PolyMesh* m, sz* out_left, sz* out_right) @local
{
	sz left = 0;
	sz right = 0;
	foreach (f : m.faces)
	{
		if (f.count < 3) continue;
		double cx = 0.0;
		for (sz k = 0; k < f.count; k++) cx += m.verts[m.face_verts[f.start + k]].x;
		cx /= (double)f.count;
		if (cx < 0.0)
		{
			left++;
		}
		else
		{
			right++;
		}
	}
	*out_left = left;
	*out_right = right;
}

fn void test_decimate_focus_weighted_and_invalid_args() @test
{
	// Two equal-detail spheres side by side at x = -1.0 and x = +1.0.
	PolyMesh pair = mesh::prim_sphere(0.5, segs: 28, rings: 20, allocator: mem)!!;
	defer pair.free();
	pair.transform(kmath::mat4d_translate({ -1.0, 0.0, 0.0 }));

	PolyMesh right_s = mesh::prim_sphere(0.5, segs: 28, rings: 20, allocator: mem)!!;
	defer right_s.free();
	right_s.transform(kmath::mat4d_translate({ 1.0, 0.0, 0.0 }));
	pair.append(&right_s);

	// Focus sphere on the left sphere (weight = 8.0) -> left retains significantly more triangles.
	DecimateFocus[1] left_focus = { { .center = { -1.0, 0.0, 0.0 }, .radius = 0.65, .weight = 8.0 } };
	DecimateOptions opts = mesh::default_decimate_options();
	opts.target_tris = 400;
	opts.focus = left_focus[..];

	PolyMesh focused = mesh::op_decimate(&pair, opts, mem)!!;
	defer focused.free();

	MeshInvariants inv = mesh::check_invariants(&focused);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.genus, 0);
	test::le(inv.tris, 410);

	sz left_tris = 0;
	sz right_tris = 0;
	count_left_right_tris(&focused, &left_tris, &right_tris);
	test::gt(left_tris, right_tris * 3 / 2);

	// Overlapping focus spheres take the maximum weight (right gets 12.0 > 2.0 on left).
	DecimateFocus[2] overlap_focus = {
		{ .center = { -1.0, 0.0, 0.0 }, .radius = 0.65, .weight = 2.0 },
		{ .center = {  1.0, 0.0, 0.0 }, .radius = 0.65, .weight = 12.0 },
	};
	opts.focus = overlap_focus[..];
	PolyMesh focused_r = mesh::op_decimate(&pair, opts, mem)!!;
	defer focused_r.free();
	sz ov_left = 0;
	sz ov_right = 0;
	count_left_right_tris(&focused_r, &ov_left, &ov_right);
	test::gt(ov_right, ov_left * 3 / 2);

	// Invalid focus args return INVALID_DECIMATE_ARGS.
	DecimateFocus[1] bad_r0 = { { .center = { 0, 0, 0 }, .radius = 0.0, .weight = 4.0 } };
	opts.focus = bad_r0[..];
	test::@error(mesh::op_decimate(&pair, opts, mem), mesh::INVALID_DECIMATE_ARGS);

	DecimateFocus[1] bad_rneg = { { .center = { 0, 0, 0 }, .radius = -0.2, .weight = 4.0 } };
	opts.focus = bad_rneg[..];
	test::@error(mesh::op_decimate(&pair, opts, mem), mesh::INVALID_DECIMATE_ARGS);

	DecimateFocus[1] bad_w0 = { { .center = { 0, 0, 0 }, .radius = 0.5, .weight = 0.0 } };
	opts.focus = bad_w0[..];
	test::@error(mesh::op_decimate(&pair, opts, mem), mesh::INVALID_DECIMATE_ARGS);

	DecimateFocus[1] bad_wneg = { { .center = { 0, 0, 0 }, .radius = 0.5, .weight = -3.0 } };
	opts.focus = bad_wneg[..];
	test::@error(mesh::op_decimate(&pair, opts, mem), mesh::INVALID_DECIMATE_ARGS);

	DecimateFocus[1] bad_nan = { { .center = { double::nan, 0, 0 }, .radius = 0.5, .weight = 4.0 } };
	opts.focus = bad_nan[..];
	test::@error(mesh::op_decimate(&pair, opts, mem), mesh::INVALID_DECIMATE_ARGS);
}

fn void test_decimate_high_reduction_dome_with_cavities() @test
{
	// High-res skull-like smooth sphere dome with noisy/sharp eye, nose, and mouth cavities.
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult r = ev.eval(
`_cav = sdf_sphere(0.035) | move(0.042, 0.00, 0.095) | mirror(x)
  | smin(sdf_box(0.022, 0.042, 0.06) | move(0, -0.03, 0.10), k=0.002)
  | smin(sdf_box(0.09, 0.03, 0.08) | move(0, -0.09, 0.08), k=0.002)
  | sdf_displace(amp=0.006, freq=26.0, octaves=3, seed=5, ridged=true)
raw_skull = sdf_sphere(0.12)
  | ssub(_cav, k=0.002)
  | sdf_mesh(res=40)
`);
	assert(r.ok, "Skull SDF eval failed: %s", r.error);
	r.free();

	PolyMesh* raw = &ev.scene.find_part("raw_skull")!!.mesh;
	sz raw_tris = raw.tri_count();
	test::gt(raw_tris, 15000);
	Aabb3d raw_box = raw.aabb();

	// Heavy >= 30x reduction with default angle=35 must reach target and preserve top dome height.
	sz target = raw_tris / 40;
	if (target < 400) target = 400;
	DecimateOptions opts = mesh::default_decimate_options();
	opts.target_tris = target;

	PolyMesh dec = mesh::op_decimate(raw, opts, mem)!!;
	defer dec.free();

	MeshInvariants inv = mesh::check_invariants(&dec);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.degenerate_faces, 0);
	test::le(inv.tris, target + 10);

	// Top cranium dome must NOT be truncated (preserve >= 94% of dome height above origin).
	Aabb3d dec_box = dec.aabb();
	test::ge(dec_box.max.y, raw_box.max.y * 0.94);
	test::le(dec_box.min.y, raw_box.min.y * 0.90);
}

fn void test_decimate_relaxed_uv_seams_multi_chart_and_boundaries() @test
{
	// Multi-chart organic mesh with both many same-material UV seams AND a material boundary.
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult r = ev.eval(
`material bone = color("#d8ccb4")
material accent = color("#884433")
_ribs = [sdf_torus(0.14, 0.018) | move(0, 1.05 + i * 0.06, 0) for i in range(3)]
hero = sdf_capsule((0, 0.85, -0.05), (0, 1.42, -0.04), 0.032)
  | smin(sdf_sphere(0.12) | move(0, 1.56, 0.01), k=0.02)
  | smin(sdf_box(0.24, 0.10, 0.14) | move(0, 0.82, 0), k=0.03)
  | smin(sdf_capsule((0.18, 1.32, 0), (0.42, 0.95, 0.05), 0.025) | mirror(x), k=0.02)
  | smin(_ribs[0], k=0.015) | smin(_ribs[1], k=0.015) | smin(_ribs[2], k=0.015)
  | sdf_mesh(res=44)
  | decimate(target_tris=2000)
  | mat(bone)
  | mat(accent, faces=by_box((-1, 1.44, -1), (1, 2.0, 1)))
  | unwrap(angle=45, margin=0.008)
`);
	assert(r.ok, "Multi-chart hero eval failed: %s", r.error);
	r.free();

	PolyMesh* hero = &ev.scene.find_part("hero")!!.mesh;
	sz in_tris = hero.tri_count();
	test::ge(in_tris, 1800);
	assert_uvs_valid(hero);

	// Relaxed same-material UV seam mode reaches aggressive 22% target cleanly.
	DecimateOptions rel_opts = mesh::default_decimate_options();
	rel_opts.ratio = 0.22;
	rel_opts.preserve_boundary = true;
	rel_opts.preserve_uv = true;
	rel_opts.preserve_materials = true;
	rel_opts.relax_uv_seams = true;

	PolyMesh dec = mesh::op_decimate(hero, rel_opts, mem)!!;
	defer dec.free();

	MeshInvariants inv = mesh::check_invariants(&dec);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.degenerate_faces, 0);
	// Must reach far below the old ~55-60% stall (<= 26% of input tris).
	test::le(inv.tris, (sz)(in_tris * 26 / 100));
	test::gt(inv.tris, (sz)0);
	assert_uvs_valid(&dec);

	// Both materials must still be present (material boundary strictly protected).
	sz mat_bone = 0;
	sz mat_accent = 0;
	foreach (f : dec.faces)
	{
		if ((uint)f.material == 1) mat_bone++;
		if ((uint)f.material == 2) mat_accent++;
	}
	test::gt(mat_bone, (sz)0);
	test::gt(mat_accent, (sz)0);

	// ZERO triangles may span across disjoint UV charts!
	sz src_charts = 0;
	sz cross_chart = count_cross_chart_faces(hero, &dec, &src_charts);
	test::gt(src_charts, (sz)10);
	test::eq(cross_chart, (sz)0);

	// Open-boundary multi-chart mesh preserves exact outer boundary bounds and area under relax_uv_seams.
	PolyMesh grid = mesh::prim_plane(2.0, 2.0, segs_x: 8, segs_z: 8, allocator: mem)!!;
	defer grid.free();
	mesh::op_uv_unwrap(&grid, angle_deg: 45.0, margin: 0.01)!!;

	DecimateOptions open_opts = rel_opts;
	open_opts.target_tris = 16;
	PolyMesh dec_grid = mesh::op_decimate(&grid, open_opts, mem)!!;
	defer dec_grid.free();

	MeshInvariants inv_g = mesh::check_invariants(&dec_grid);
	test::eq(inv_g.non_manifold_edges, 0);
	test::eq(inv_g.consistent_winding, true);
	test::eq(inv_g.degenerate_faces, 0);
	test::gt(inv_g.boundary_edges, 0);
	test::le(inv_g.tris, 20);
	test::eq_approx(inv_g.surface_area, 4.0, delta: 1e-6);
	test::eq_approx(inv_g.bounds.min.x, -1.0, delta: 1e-6);
	test::eq_approx(inv_g.bounds.max.x,  1.0, delta: 1e-6);
	test::eq_approx(inv_g.bounds.min.z, -1.0, delta: 1e-6);
	test::eq_approx(inv_g.bounds.max.z,  1.0, delta: 1e-6);
}

fn void test_decimate_dsl_focus_and_validation() @test
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		EvalResult r = ev.eval(
`_pair = merge(sphere(0.5, segs=24, rings=16) | move(-1.0, 0, 0), sphere(0.5, segs=24, rings=16) | move(1.0, 0, 0))
focused_list   = _pair | decimate(target_tris=320, focus=[((-1.0, 0, 0), 0.65, 8.0)])
focused_single = _pair | decimate(target_tris=320, focus=((-1.0, 0, 0), 0.65, 8.0))
focused_empty  = _pair | decimate(target_tris=320, focus=[])
`);
		assert(r.ok, "decimate(focus=...) eval failed: %s", r.error);
		r.free();

		PolyMesh* fl = &ev.scene.find_part("focused_list")!!.mesh;
		PolyMesh* fs = &ev.scene.find_part("focused_single")!!.mesh;
		PolyMesh* fe = &ev.scene.find_part("focused_empty")!!.mesh;

		test::eq(mesh::check_invariants(fl).ok, true);
		test::eq(mesh::check_invariants(fs).ok, true);
		test::eq(mesh::check_invariants(fe).ok, true);

		sz ll = 0;
		sz lr = 0;
		count_left_right_tris(fl, &ll, &lr);
		test::gt(ll, lr * 3 / 2);

		sz sl = 0;
		sz sr = 0;
		count_left_right_tris(fs, &sl, &sr);
		test::eq(sl, ll);
		test::eq(sr, lr);

		// Bad focus arguments fail cleanly with rollback.
		EvalResult bad_r = ev.eval(`bad1 = sphere(0.5) | decimate(target_tris=100, focus=[((0, 0, 0), 0.0, 4.0)])`);
		test::eq(bad_r.ok, false);
		bad_r.free();

		EvalResult bad_w = ev.eval(`bad2 = sphere(0.5) | decimate(target_tris=100, focus=[((0, 0, 0), 0.5, -1.0)])`);
		test::eq(bad_w.ok, false);
		bad_w.free();

		EvalResult bad_shape = ev.eval(`bad3 = sphere(0.5) | decimate(target_tris=100, focus=[(0, 0)])`);
		test::eq(bad_shape.ok, false);
		bad_shape.free();
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void assert_exact_x_symmetry(PolyMesh* m, double eps = 1e-5) @local
{
	test::gt(m.verts.len(), (sz)0);
	test::gt(m.faces.len(), (sz)0);

	foreach (p : m.verts)
	{
		if (math::abs(p.x) <= eps) continue;
		Vec3d target = { -p.x, p.y, p.z };
		bool matched = false;
		foreach (q : m.verts)
		{
			Vec3d d = q - target;
			if (math::abs(d.x) <= eps && math::abs(d.y) <= eps && math::abs(d.z) <= eps)
			{
				matched = true;
				break;
			}
		}
		assert(matched, "Vertex (%f, %f, %f) has no X-mirror partner within %g", p.x, p.y, p.z, eps);
	}

	sz left_tris = 0;
	sz right_tris = 0;
	count_left_right_tris(m, &left_tris, &right_tris);
	test::eq(left_tris, right_tris);
}

fn void test_decimate_symmetric_connected_and_multicomponent() @test
{
	// 1. Connected symmetric sculpted head (sphere + protruding nose + hair cap material + UVs + uv_weight).
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult r = ev.eval(
`material skin = color("#dda985")
material hair = color("#4a3222")
head = sdf_ellipsoid(0.11, 0.14, 0.12)
  | smin(sdf_box(0.032, 0.055, 0.045) | move(0, -0.005, 0.125), k=0.014)
  | smin(sdf_ellipsoid(0.055, 0.025, 0.04) | move(0, 0.05, 0.095), k=0.012)
  | sdf_mesh(res=36)
  | mat(skin)
  | mat(hair, faces=by_box((-1, 0.05, -1), (1, 1, 1)))
  | uv_weight(3.5, faces=front)
  | unwrap(angle=45, margin=0.01)
`);
	assert(r.ok, "Symmetric head eval failed: %s", r.error);
	r.free();

	PolyMesh* raw_head = &ev.scene.find_part("head")!!.mesh;
	MeshInvariants inv_in = mesh::check_invariants(raw_head);
	test::eq(inv_in.ok, true);
	test::gt(inv_in.tris, (sz)1500);

	DecimateFocus[1] nose_focus = { { .center = { 0.0, 0.0, 0.12 }, .radius = 0.06, .weight = 6.0 } };
	DecimateOptions opts = mesh::default_decimate_options();
	opts.target_tris = 400;
	opts.symmetric = true;
	opts.relax_uv_seams = true;
	opts.focus = nose_focus[..];

	PolyMesh sym_head = mesh::op_decimate(raw_head, opts, mem)!!;
	defer sym_head.free();

	MeshInvariants inv_head = mesh::check_invariants(&sym_head);
	test::eq(inv_head.ok, true);
	test::eq(inv_head.watertight, true);
	test::eq(inv_head.consistent_winding, true);
	test::eq(inv_head.boundary_edges, (sz)0);
	test::eq(inv_head.non_manifold_edges, (sz)0);
	test::eq(inv_head.degenerate_faces, (sz)0);
	test::eq(inv_head.genus, (sz)0);
	test::le(inv_head.tris, (sz)420);
	test::ge(inv_head.tris, (sz)320);
	test::eq_approx(inv_head.volume, inv_in.volume, delta: inv_in.volume * 0.06);
	assert_exact_x_symmetry(&sym_head, 1e-5);
	assert_uvs_valid(&sym_head);

	// Both materials and elevated face `uv_weight` must survive symmetric decimation.
	sz mat_skin = 0;
	sz mat_hair = 0;
	sz high_w = 0;
	for (sz fi = 0; fi < sym_head.faces.len(); fi++)
	{
		if ((uint)sym_head.faces[fi].material == 1) mat_skin++;
		if ((uint)sym_head.faces[fi].material == 2) mat_hair++;
		if (sym_head.face_uv_weight(fi) > 3.0f) high_w++;
	}
	test::gt(mat_skin, (sz)0);
	test::gt(mat_hair, (sz)0);
	test::gt(high_w, (sz)0);

	// 2. Multi-component symmetric character: connected torso + head crossing X=0 PLUS disjoint L/R arms & boots.
	PolyMesh torso = mesh::prim_capsule(0.22, 0.55, segs: 20, rings: 8, allocator: mem)!!;
	defer torso.free();
	mesh::op_move(&torso, 0.0, 0.85, 0.0);

	PolyMesh head_ball = mesh::prim_sphere(0.14, segs: 24, rings: 16, allocator: mem)!!;
	defer head_ball.free();
	mesh::op_move(&head_ball, 0.0, 1.48, 0.0);

	PolyMesh arm_r = mesh::prim_capsule(0.06, 0.42, segs: 16, rings: 6, allocator: mem)!!;
	defer arm_r.free();
	mesh::op_move(&arm_r, 0.36, 0.95, 0.0);
	PolyMesh arms = mesh::op_mirror(&arm_r, X, keep_original: true, weld: false, allocator: mem);
	defer arms.free();

	PolyMesh boot_r = mesh::prim_sphere(0.10, segs: 16, rings: 12, allocator: mem)!!;
	defer boot_r.free();
	mesh::op_move(&boot_r, 0.14, 0.10, 0.02);
	PolyMesh boots = mesh::op_mirror(&boot_r, X, keep_original: true, weld: false, allocator: mem);
	defer boots.free();

	PolyMesh[4] parts = { torso, head_ball, arms, boots };
	PolyMesh character = mesh::op_merge(parts[..], mem);
	defer character.free();

	DecimateFocus[1] head_focus = { { .center = { 0.0, 1.48, 0.0 }, .radius = 0.20, .weight = 8.0 } };
	DecimateOptions char_opts = mesh::default_decimate_options();
	char_opts.target_tris = 600;
	char_opts.symmetric = true;
	char_opts.focus = head_focus[..];

	PolyMesh sym_char = mesh::op_decimate(&character, char_opts, mem)!!;
	defer sym_char.free();

	MeshInvariants inv_char = mesh::check_invariants(&sym_char);
	test::eq(inv_char.ok, true);
	test::eq(inv_char.watertight, true);
	test::eq(inv_char.consistent_winding, true);
	test::eq(inv_char.boundary_edges, (sz)0);
	test::eq(inv_char.non_manifold_edges, (sz)0);
	test::eq(inv_char.degenerate_faces, (sz)0);
	test::le(inv_char.tris, (sz)620);
	test::ge(inv_char.tris, (sz)500);
	assert_exact_x_symmetry(&sym_char, 1e-5);

	// 3. Edge case: mesh lying strictly on x < 0 falls back cleanly without crashing.
	PolyMesh neg_sphere = mesh::prim_sphere(0.3, segs: 20, rings: 12, allocator: mem)!!;
	defer neg_sphere.free();
	mesh::op_move(&neg_sphere, -1.5, 0.0, 0.0);

	DecimateOptions fallback_opts = mesh::default_decimate_options();
	fallback_opts.ratio = 0.5;
	fallback_opts.symmetric = true;
	PolyMesh neg_out = mesh::op_decimate(&neg_sphere, fallback_opts, mem)!!;
	defer neg_out.free();

	MeshInvariants inv_neg = mesh::check_invariants(&neg_out);
	test::eq(inv_neg.ok, true);
	test::eq(inv_neg.watertight, true);
	test::lt(inv_neg.tris, neg_sphere.tri_count());

	// 4. Open symmetric surface crossing X = 0 preserves symmetry, bounds, and area.
	PolyMesh plane = mesh::prim_plane(2.0, 2.0, segs_x: 8, segs_z: 8, allocator: mem)!!;
	defer plane.free();
	DecimateOptions open_opts = mesh::default_decimate_options();
	open_opts.target_tris = 24;
	open_opts.symmetric = true;
	PolyMesh sym_plane = mesh::op_decimate(&plane, open_opts, mem)!!;
	defer sym_plane.free();

	MeshInvariants inv_p = mesh::check_invariants(&sym_plane);
	test::eq(inv_p.non_manifold_edges, (sz)0);
	test::eq(inv_p.consistent_winding, true);
	test::eq(inv_p.degenerate_faces, (sz)0);
	test::eq_approx(inv_p.surface_area, 4.0, delta: 1e-6);
	assert_exact_x_symmetry(&sym_plane, 1e-5);

	// 5. Genus-1 torus crossing X = 0 preserves genus == 1 and exact X-symmetry.
	PolyMesh torus = mesh::prim_torus(1.0, 0.35, major_segs: 32, minor_segs: 16, allocator: mem)!!;
	defer torus.free();
	DecimateOptions torus_opts = mesh::default_decimate_options();
	torus_opts.target_tris = 240;
	torus_opts.symmetric = true;
	PolyMesh sym_torus = mesh::op_decimate(&torus, torus_opts, mem)!!;
	defer sym_torus.free();
	MeshInvariants inv_t = mesh::check_invariants(&sym_torus);
	test::eq(inv_t.ok, true);
	test::eq(inv_t.watertight, true);
	test::eq(inv_t.genus, (sz)1);
	test::le(inv_t.tris, (sz)260);
	assert_exact_x_symmetry(&sym_torus, 1e-5);

	// 6. Sharp subdivided box crossing X = 0 preserves exact volume, bounds, and X-symmetry.
	PolyMesh sbox = make_subdivided_box(2.0, 1.0, 1.0, 4, false, mem);
	defer sbox.free();
	DecimateOptions box_opts = mesh::default_decimate_options();
	box_opts.target_tris = 20;
	box_opts.symmetric = true;
	PolyMesh sym_box = mesh::op_decimate(&sbox, box_opts, mem)!!;
	defer sym_box.free();
	MeshInvariants inv_b = mesh::check_invariants(&sym_box);
	test::eq(inv_b.ok, true);
	test::eq(inv_b.watertight, true);
	test::eq(inv_b.genus, (sz)0);
	test::eq_approx(inv_b.volume, 2.0, delta: 1e-6);
	assert_exact_x_symmetry(&sym_box, 1e-5);

	// 7. Extreme target_tris = 4 on icosphere stops safely at a watertight symmetric solid.
	PolyMesh ico = mesh::prim_icosphere(1.0, subdiv: 2, allocator: mem)!!;
	defer ico.free();
	DecimateOptions extreme_sym = { .target_tris = 4, .symmetric = true };
	PolyMesh sym_tiny = mesh::op_decimate(&ico, extreme_sym, mem)!!;
	defer sym_tiny.free();
	MeshInvariants inv_tiny = mesh::check_invariants(&sym_tiny);
	test::eq(inv_tiny.ok, true);
	test::eq(inv_tiny.watertight, true);
	test::eq(inv_tiny.consistent_winding, true);
	test::eq(inv_tiny.genus, (sz)0);
	test::ge(inv_tiny.tris, (sz)6);
	assert_exact_x_symmetry(&sym_tiny, 1e-5);
}

fn void test_decimate_dsl_symmetric_and_no_leaks() @test
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		EvalResult r = ev.eval(
`_torso = capsule(0.20, 0.50, segs=20, rings=8) | move(0, 0.75, 0)
_head = sphere(0.14, segs=24, rings=16) | move(0, 1.35, 0) | uv_weight(3.5)
_boots = sphere(0.09, segs=16, rings=10) | move(0.15, 0.09, 0) | mirror(x, weld=false)
hero_lod = merge(_torso, _head, _boots)
  | decimate(target_tris=420, symmetric=true, focus=[((0, 1.35, 0), 0.20, 6.0)])
`);
		assert(r.ok, "decimate(symmetric=true) eval failed: %s", r.error);
		r.free();

		PolyMesh* lod = &ev.scene.find_part("hero_lod")!!.mesh;
		MeshInvariants inv = mesh::check_invariants(lod);
		test::eq(inv.ok, true);
		test::eq(inv.watertight, true);
		test::eq(inv.consistent_winding, true);
		test::eq(inv.boundary_edges, (sz)0);
		test::eq(inv.non_manifold_edges, (sz)0);
		test::le(inv.tris, (sz)440);
		assert_exact_x_symmetry(lod, 1e-5);

		// Invalid `symmetric` type fails cleanly.
		EvalResult bad = ev.eval(`bad_sym = sphere(0.5) | decimate(target_tris=100, symmetric="yes")`);
		test::eq(bad.ok, false);
		bad.free();
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
