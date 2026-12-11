module kiln::decimate_test;

import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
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
