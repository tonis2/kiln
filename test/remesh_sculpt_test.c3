module kiln_remesh_sculpt_helpers;

import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

fn sz find_closest_vertex(PolyMesh* m, Vec3d target)
{
	sz best = 0;
	double best_d2 = double::max;
	foreach (i, v : m.verts)
	{
		Vec3d d = v - target;
		double d2 = d.dot(d);
		if (d2 < best_d2)
		{
			best_d2 = d2;
			best = i;
		}
	}
	return best;
}

fn bool all_faces_quads(PolyMesh* m)
{
	foreach (f : m.faces)
	{
		if (f.count != 4) return false;
	}
	return true;
}

fn double max_mirror_error(PolyMesh* m)
{
	double worst = 0.0;
	foreach (v : m.verts)
	{
		Vec3d mirrored = { -v.x, v.y, v.z };
		double best = double::max;
		foreach (w : m.verts)
		{
			Vec3d d = w - mirrored;
			double d2 = d.dot(d);
			if (d2 < best) best = d2;
		}
		double err = math::sqrt(best);
		if (err > worst) worst = err;
	}
	return worst;
}

fn double point_to_mesh_dist(Vec3d p, PolyMesh* m)
{
	double best_d2 = double::max;
	foreach (v : m.verts)
	{
		Vec3d d = v - p;
		double d2 = d.dot(d);
		if (d2 < best_d2) best_d2 = d2;
	}
	return math::sqrt(best_d2);
}

fn double edge_length_cv(PolyMesh* m)
{
	double sum = 0.0;
	double sum_sq = 0.0;
	sz cnt = 0;
	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		uint[] loop = m.face_indices(fi);
		for (sz k = 0; k < loop.len; k++)
		{
			double len = (m.verts[loop[(k + 1) % loop.len]] - m.verts[loop[k]]).length();
			sum += len;
			sum_sq += len * len;
			cnt++;
		}
	}
	if (cnt == 0 || sum <= 1e-15) return 0.0;
	double mean = sum / (double)cnt;
	double variance = math::max(sum_sq / (double)cnt - mean * mean, 0.0);
	return math::sqrt(variance) / mean;
}

fn PolyMesh make_dense_box(int subdiv, Allocator allocator = mem)
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0, allocator)!!;
	defer box.free();
	return mesh::op_subdivide_linear(&box, subdiv, allocator)!!;
}

fn PolyMesh make_quad_plate(double w, double h, int nx, int ny, Allocator allocator = mem)
{
	PolyMesh out;
	out.init(allocator);
	for (int iy = 0; iy <= ny; iy++)
	{
		double y = -0.5 * h + h * (double)iy / (double)ny;
		for (int ix = 0; ix <= nx; ix++)
		{
			double x = -0.5 * w + w * (double)ix / (double)nx;
			out.add_vert({ x, y, 0.0 });
		}
	}
	int cols = nx + 1;
	for (int iy = 0; iy < ny; iy++)
	{
		for (int ix = 0; ix < nx; ix++)
		{
			uint v00 = (uint)(iy * cols + ix);
			uint v10 = (uint)(iy * cols + ix + 1);
			uint v11 = (uint)((iy + 1) * cols + ix + 1);
			uint v01 = (uint)((iy + 1) * cols + ix);
			out.add_face({ v00, v10, v11, v01 });
		}
	}
	return out;
}

module kiln_remesh_sculpt_test @test;

import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;
import kiln_remesh_sculpt_helpers;

fn void test_remesh_voxel_remesh_fuses_overlapping_spheres_and_capsules()
{
	// 1. Overlapping spheres: exact analytical union volume & zero interior wall at x=0.
	double r = 0.35;
	double offset_x = 0.22;
	PolyMesh s1 = mesh::prim_icosphere(r, subdiv: 3)!!;
	defer s1.free();
	mesh::op_move(&s1, -offset_x, 0.0, 0.0);

	PolyMesh s2 = mesh::prim_icosphere(r, subdiv: 3)!!;
	defer s2.free();
	mesh::op_move(&s2, offset_x, 0.0, 0.0);

	PolyMesh merged = mesh::op_merge({ s1, s2 });
	defer merged.free();
	merged.set_material(4);
	merged.pivot = { 0.0, -0.35, 0.0 };
	merged.collider = ColliderMode.CONVEX;
	merged.extras.set("role", `"muscle_union"`);

	VoxelRemeshOptions opts = mesh::default_voxel_remesh_options();
	opts.resolution = 56;
	opts.smooth_iters = 2;
	opts.project_iters = 2;

	PolyMesh remeshed = mesh::op_voxel_remesh(&merged, opts)!!;
	defer remeshed.free();

	MeshInvariants inv = mesh::check_invariants(&remeshed);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.boundary_edges, (sz)0);
	test::eq(inv.non_manifold_edges, (sz)0);
	test::eq(inv.degenerate_faces, (sz)0);
	test::eq(inv.genus, 0);

	// Inherited dominant material, pivot, collider, and extras.
	test::eq(remeshed.faces[0].material, (MatId)4);
	test::eq_approx(remeshed.pivot.y, -0.35, delta: 1e-12);
	test::eq(remeshed.collider, ColliderMode.CONVEX);
	test::eq(remeshed.extras.entries.len(), (sz)1);

	// Analytical volume of union of two equal spheres of radius `r` at separation `2 * offset_x`.
	double cap_h = r - offset_x;
	double cap_vol = (math::PI * cap_h * cap_h / 3.0) * (3.0 * r - cap_h);
	double exact_vol = 2.0 * ((4.0 / 3.0) * math::PI * r * r * r) - 2.0 * cap_vol;
	test::eq_approx(inv.volume, exact_vol, delta: exact_vol * 0.05);

	// Zero interior walls: every vertex lies near the outer union boundary (away from center (0,0,0)).
	double neck_r = math::sqrt(r * r - offset_x * offset_x);
	double max_sdf_err = 0.0;
	foreach (v : remeshed.verts)
	{
		double d1 = math::sqrt((v.x + offset_x) * (v.x + offset_x) + v.y * v.y + v.z * v.z) - r;
		double d2 = math::sqrt((v.x - offset_x) * (v.x - offset_x) + v.y * v.y + v.z * v.z) - r;
		double d_union = math::min(d1, d2);
		double ad = math::abs(d_union);
		if (ad > max_sdf_err) max_sdf_err = ad;

		double dist_origin = v.length();
		test::gt(dist_origin, neck_r * 0.85);
	}
	test::lt(max_sdf_err, 0.018);

	// 2. Overlapping capsules (torso + tilted shoulder/arm blockout) with mirror_x = true.
	PolyMesh torso = mesh::prim_capsule(0.22, 0.50, segs: 24, rings: 8)!!;
	defer torso.free();
	PolyMesh arm = mesh::prim_capsule(0.11, 0.40, segs: 20, rings: 6, axis: X)!!;
	defer arm.free();
	mesh::op_move(&arm, 0.36, 0.16, 0.0);

	PolyMesh arm_union = mesh::op_merge({ torso, arm });
	defer arm_union.free();

	VoxelRemeshOptions sym_opts = mesh::default_voxel_remesh_options();
	sym_opts.resolution = 48;
	sym_opts.mirror_x = true;
	sym_opts.material = 7;

	PolyMesh sym = mesh::op_voxel_remesh(&arm_union, sym_opts)!!;
	defer sym.free();

	MeshInvariants inv_sym = mesh::check_invariants(&sym);
	test::eq(inv_sym.ok, true);
	test::eq(inv_sym.watertight, true);
	test::eq(inv_sym.genus, 0);
	test::eq(sym.faces[0].material, (MatId)7);
	// +X arm is mirrored onto -X cleanly.
	test::lt(inv_sym.bounds.min.x, -0.58);
	test::gt(inv_sym.bounds.max.x, 0.58);
	test::lt(math::abs(inv_sym.bounds.min.x + inv_sym.bounds.max.x), 0.02);
	sz sym_stride = sym.verts.len() > 512 ? sym.verts.len() / 512 : 1;
	for (sz i = 0; i < sym.verts.len(); i += sym_stride)
	{
		Vec3d v = sym.verts[i];
		Vec3d mir = { -v.x, v.y, v.z };
		test::lt(kiln_remesh_sculpt_helpers::point_to_mesh_dist(mir, &sym), 0.045);
	}
}

fn void test_remesh_voxel_remesh_iso_offset_clamping_and_errors()
{
	PolyMesh box = mesh::prim_box(0.8, 0.8, 0.8)!!;
	defer box.free();
	MeshInvariants base_inv = mesh::check_invariants(&box);

	VoxelRemeshOptions dil_opts = mesh::default_voxel_remesh_options();
	dil_opts.resolution = 32;
	dil_opts.iso_offset = 0.05;
	PolyMesh dilated = mesh::op_voxel_remesh(&box, dil_opts)!!;
	defer dilated.free();
	MeshInvariants inv_dil = mesh::check_invariants(&dilated);
	test::eq(inv_dil.ok, true);
	test::gt(inv_dil.volume, base_inv.volume * 1.25);

	VoxelRemeshOptions ero_opts = mesh::default_voxel_remesh_options();
	ero_opts.resolution = 32;
	ero_opts.iso_offset = -0.05;
	PolyMesh eroded = mesh::op_voxel_remesh(&box, ero_opts)!!;
	defer eroded.free();
	MeshInvariants inv_ero = mesh::check_invariants(&eroded);
	test::eq(inv_ero.ok, true);
	test::lt(inv_ero.volume, base_inv.volume * 0.80);

	// Tiny voxel_size clamps safely against grid budget without OOM.
	PolyMesh tiny = mesh::prim_icosphere(0.2, subdiv: 1)!!;
	defer tiny.free();
	VoxelRemeshOptions tiny_opts = {
		.voxel_size = 1e-6,
		.smooth_iters = 0,
		.project_iters = 0,
		.smooth_angle_deg = 60.0f,
	};
	PolyMesh clamped = mesh::op_voxel_remesh(&tiny, tiny_opts)!!;
	defer clamped.free();
	test::eq(mesh::check_invariants(&clamped).ok, true);

	// Validation & empty-surface errors.
	PolyMesh empty;
	empty.init(mem);
	defer empty.free();
	test::@error(mesh::op_voxel_remesh(&empty), mesh::REMESH_EMPTY_SURFACE);
	test::@error(mesh::op_voxel_remesh(&box, { .resolution = 4 }), mesh::INVALID_REMESH_ARGS);
	test::@error(mesh::op_voxel_remesh(&box, { .resolution = 300 }), mesh::INVALID_REMESH_ARGS);
	test::@error(mesh::op_voxel_remesh(&box, { .resolution = 32, .smooth_iters = -1 }), mesh::INVALID_REMESH_ARGS);
	test::@error(mesh::op_voxel_remesh(&box, { .resolution = 32, .smooth_iters = 40 }), mesh::INVALID_REMESH_ARGS);
	test::@error(mesh::op_voxel_remesh(&box, { .resolution = 32, .project_iters = 20 }), mesh::INVALID_REMESH_ARGS);
	test::@error(mesh::op_voxel_remesh(&box, { .resolution = 32, .iso_offset = double::nan }), mesh::INVALID_REMESH_ARGS);
	test::@error(mesh::op_voxel_remesh(&box, { .resolution = 32, .iso_offset = -2.0 }), mesh::REMESH_EMPTY_SURFACE);
}

fn void test_sculpt_stroke_continuous_kinds_taper_mirror_and_mask()
{
	// 1. DRAW stroke on subdivided box front face: continuous smooth ridge + smooth taper to 0 at endpoints.
	PolyMesh box = kiln_remesh_sculpt_helpers::make_dense_box(4); // 16x16 grid on +Z face (step 0.0625m)
	defer box.free();

	Vec3d[4] curve_pts = {
		{ -0.35, -0.10, 0.50 },
		{ -0.10,  0.08, 0.50 },
		{  0.10,  0.08, 0.50 },
		{  0.35, -0.10, 0.50 },
	};

	PolyMesh drawn = box.clone(mem);
	defer drawn.free();
	SculptStrokeParams draw_p = {
		.kind = DRAW,
		.amount = 0.03,
		.radius = 0.14,
		.taper = 0.25,
		.falloff = SMOOTH,
		.smooth_curve = true,
	};
	mesh::op_sculpt_stroke(&drawn, curve_pts[..], draw_p)!!;

	MeshInvariants inv_d = mesh::check_invariants(&drawn);
	test::eq(inv_d.ok, true);
	test::eq(kiln_remesh_sculpt_helpers::all_faces_quads(&drawn), true);

	// Endpoints taper smoothly to 0 displacement, while mid-stroke vertices rise cleanly by ~amount.
	sz start_vi = kiln_remesh_sculpt_helpers::find_closest_vertex(&box, curve_pts[0]);
	sz end_vi = kiln_remesh_sculpt_helpers::find_closest_vertex(&box, curve_pts[3]);
	test::lt(math::abs(drawn.verts[start_vi].z - 0.50), 0.008);
	test::lt(math::abs(drawn.verts[end_vi].z - 0.50), 0.008);

	// Mid-stroke samples along x in [-0.125, +0.125] should have smooth uniform height (no bumpy spikes).
	double min_mid_dz = double::max;
	double max_mid_dz = -double::max;
	for (int ix = -2; ix <= 2; ix++)
	{
		double x = (double)ix * 0.0625;
		sz vi = kiln_remesh_sculpt_helpers::find_closest_vertex(&box, { x, 0.08, 0.50 });
		double dz = drawn.verts[vi].z - box.verts[vi].z;
		if (dz < min_mid_dz) min_mid_dz = dz;
		if (dz > max_mid_dz) max_mid_dz = dz;
		test::gt(dz, 0.022);
	}
	test::lt(max_mid_dz - min_mid_dz, 0.006);

	// Negative amount carves a smooth groove.
	PolyMesh groove = box.clone(mem);
	defer groove.free();
	mesh::op_sculpt_stroke(&groove, curve_pts[..], { ...draw_p, .amount = -0.025 })!!;
	test::eq(mesh::check_invariants(&groove).ok, true);
	sz mid_vi = kiln_remesh_sculpt_helpers::find_closest_vertex(&box, { 0.0, 0.08, 0.50 });
	test::lt(groove.verts[mid_vi].z - box.verts[mid_vi].z, -0.018);

	// 2. CLAY, FLATTEN, SCRAPE, PINCH, CREASE along straight centerline stroke.
	Vec3d[2] line_pts = { { -0.30, 0.0, 0.50 }, { 0.30, 0.0, 0.50 } };

	PolyMesh clay = box.clone(mem);
	defer clay.free();
	mesh::op_sculpt_stroke(&clay, line_pts[..], {
		.kind = CLAY,
		.amount = 0.025,
		.radius = 0.14,
		.taper = 0.0,
		.falloff = SMOOTH,
	})!!;
	test::eq(mesh::check_invariants(&clay).ok, true);
	sz c0 = kiln_remesh_sculpt_helpers::find_closest_vertex(&box, { 0.0, 0.0, 0.50 });
	sz c1 = kiln_remesh_sculpt_helpers::find_closest_vertex(&box, { 0.125, 0.0, 0.50 });
	test::eq_approx(clay.verts[c0].z - 0.50, 0.025, delta: 1e-6);
	test::eq_approx(clay.verts[c1].z - 0.50, 0.025, delta: 1e-6);

	// Bump along line for FLATTEN & SCRAPE.
	PolyMesh bumped = box.clone(mem);
	defer bumped.free();
	sz bump_hi = kiln_remesh_sculpt_helpers::find_closest_vertex(&bumped, { 0.0, 0.0, 0.50 });
	sz bump_lo = kiln_remesh_sculpt_helpers::find_closest_vertex(&bumped, { 0.0, 0.0625, 0.50 });
	bumped.verts[bump_hi].z = 0.56;
	bumped.verts[bump_lo].z = 0.47;

	PolyMesh flattened = bumped.clone(mem);
	defer flattened.free();
	mesh::op_sculpt_stroke(&flattened, line_pts[..], {
		.kind = FLATTEN,
		.amount = 0.08,
		.radius = 0.14,
		.taper = 0.0,
		.falloff = SMOOTH,
	})!!;
	test::eq(mesh::check_invariants(&flattened).ok, true);
	test::lt(flattened.verts[bump_hi].z, 0.53);
	test::gt(flattened.verts[bump_lo].z, 0.485);

	PolyMesh scraped = bumped.clone(mem);
	defer scraped.free();
	mesh::op_sculpt_stroke(&scraped, line_pts[..], {
		.kind = SCRAPE,
		.amount = 0.04,
		.radius = 0.14,
		.taper = 0.0,
		.falloff = SMOOTH,
	})!!;
	test::eq(mesh::check_invariants(&scraped).ok, true);
	test::lt(scraped.verts[bump_hi].z, 0.54);
	// Low vertex below local plane is untouched by SCRAPE.
	test::eq_approx(scraped.verts[bump_lo].z, 0.47, delta: 1e-9);

	// PINCH pulls side vertices tangentially toward y = 0 without changing Z.
	PolyMesh pinched = box.clone(mem);
	defer pinched.free();
	mesh::op_sculpt_stroke(&pinched, line_pts[..], {
		.kind = PINCH,
		.amount = 0.03,
		.radius = 0.15,
		.taper = 0.0,
		.falloff = SMOOTH,
	})!!;
	test::eq(mesh::check_invariants(&pinched).ok, true);
	sz side_vi = kiln_remesh_sculpt_helpers::find_closest_vertex(&box, { 0.0, 0.0625, 0.50 });
	test::lt(pinched.verts[side_vi].y, box.verts[side_vi].y - 0.008);
	test::eq_approx(pinched.verts[side_vi].z, 0.50, delta: 1e-12);

	// CREASE depresses centerline AND pinches shoulders inward.
	PolyMesh creased = box.clone(mem);
	defer creased.free();
	mesh::op_sculpt_stroke(&creased, line_pts[..], {
		.kind = CREASE,
		.amount = 0.025,
		.radius = 0.15,
		.taper = 0.2,
		.falloff = SMOOTH,
		.smooth_post = 1,
	})!!;
	test::eq(mesh::check_invariants(&creased).ok, true);
	test::lt(creased.verts[c0].z, 0.485);
	test::lt(creased.verts[side_vi].y, box.verts[side_vi].y);

	// 3. Mirror X + FaceSelector masking.
	PolyMesh masked = box.clone(mem);
	defer masked.free();
	mesh::op_set_faces_tag(&masked, { .kind = FRONT }, "front");
	Vec3d[3] right_stroke = {
		{ 0.25, -0.25, 0.50 },
		{ 0.28,  0.00, 0.50 },
		{ 0.25,  0.25, 0.50 },
	};
	mesh::op_sculpt_stroke(&masked, right_stroke[..], {
		.kind = DRAW,
		.amount = 0.03,
		.radius = 0.14,
		.taper = 0.2,
		.falloff = SMOOTH,
		.mirror_x = true,
		.smooth_curve = true,
		.faces = mesh::make_tag_selector("front")!!,
	})!!;
	test::eq(mesh::check_invariants(&masked).ok, true);
	test::lt(kiln_remesh_sculpt_helpers::max_mirror_error(&masked), 1e-10);
	sz r_chk = kiln_remesh_sculpt_helpers::find_closest_vertex(&box, {  0.28, 0.0, 0.50 });
	sz l_chk = kiln_remesh_sculpt_helpers::find_closest_vertex(&box, { -0.28, 0.0, 0.50 });
	test::gt(masked.verts[r_chk].z, 0.52);
	test::eq_approx(masked.verts[l_chk].z, masked.verts[r_chk].z, delta: 1e-9);
	// Back faces remain completely unchanged.
	foreach (i, orig : box.verts)
	{
		if (orig.z < 0.0)
		{
			Vec3d d = masked.verts[i] - orig;
			test::eq_approx(d.dot(d), 0.0, delta: 1e-24);
		}
	}

	// Smooth Catmull-Rom curve bends smoothly away from chord midpoint, while linear stays on chord.
	Vec3d[3] bent_pts = { { -0.30, -0.15, 0.50 }, { 0.0, 0.15, 0.50 }, { 0.30, -0.15, 0.50 } };
	PolyMesh bent_smooth = box.clone(mem);
	defer bent_smooth.free();
	mesh::op_sculpt_stroke(&bent_smooth, bent_pts[..], {
		.kind = DRAW,
		.amount = 0.025,
		.radius = 0.10,
		.taper = 0.1,
		.smooth_curve = true,
	})!!;
	PolyMesh bent_linear = box.clone(mem);
	defer bent_linear.free();
	mesh::op_sculpt_stroke(&bent_linear, bent_pts[..], {
		.kind = DRAW,
		.amount = 0.025,
		.radius = 0.10,
		.taper = 0.1,
		.smooth_curve = false,
	})!!;
	sz apex_chk = kiln_remesh_sculpt_helpers::find_closest_vertex(&box, { 0.0, 0.15, 0.50 });
	test::gt(bent_smooth.verts[apex_chk].z, 0.518);
	test::gt(bent_linear.verts[apex_chk].z, 0.518);
	sz below_apex = kiln_remesh_sculpt_helpers::find_closest_vertex(&box, { -0.125, 0.0, 0.50 });
	test::ne(bent_smooth.verts[below_apex].z, bent_linear.verts[below_apex].z);

	// Invalid stroke arguments.
	Vec3d[2] zero_pts = { { 0.0, 0.0, 0.5 }, { 0.0, 0.0, 0.5 } };
	test::@error(mesh::op_sculpt_stroke(&masked, line_pts[:1], draw_p), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_sculpt_stroke(&masked, zero_pts[..], draw_p), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_sculpt_stroke(&masked, line_pts[..], { ...draw_p, .radius = 0.0 }), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_sculpt_stroke(&masked, line_pts[..], { ...draw_p, .taper = 0.6 }), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_sculpt_stroke(&masked, line_pts[..], { ...draw_p, .smooth_post = 9 }), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_sculpt_stroke(&masked, line_pts[..], { .kind = FLATTEN, .amount = -0.01, .radius = 0.1 }), mesh::INVALID_SCULPT_ARGS);
}

fn void test_mesh_filter_all_five_kinds_feathered_and_mirror()
{
	// 1. SMOOTH with feathered TOP mask on noisy sphere: top smooths while bottom stays stationary.
	PolyMesh ico = mesh::prim_icosphere(0.5, subdiv: 3)!!;
	defer ico.free();
	PolyMesh noisy = ico.clone(mem);
	defer noisy.free();
	for (sz i = 0; i < noisy.verts.len(); i++)
	{
		double jitter = (kmath::det_rand((long)i, 42) - 0.5) * 0.06;
		noisy.verts[i] = kmath::vec3d_safe_norm(noisy.verts[i]) * (0.5 + jitter);
	}
	mesh::op_set_faces_tag(&noisy, { .kind = TOP }, "cap");
	FaceSelector cap_sel = mesh::make_tag_selector("cap")!!;

	PolyMesh sm = noisy.clone(mem);
	defer sm.free();
	mesh::op_mesh_filter(&sm, {
		.kind = SMOOTH,
		.strength = 0.9,
		.iters = 12,
		.faces = cap_sel,
		.feather = 0.08,
	})!!;
	test::eq(mesh::check_invariants(&sm).ok, true);

	double noisy_top_sq = 0.0;
	double sm_top_sq = 0.0;
	sz top_cnt = 0;
	foreach (i, orig : noisy.verts)
	{
		if (orig.y > 0.43)
		{
			double d0 = orig.length() - 0.5;
			double d1 = sm.verts[i].length() - 0.5;
			noisy_top_sq += d0 * d0;
			sm_top_sq += d1 * d1;
			top_cnt++;
		}
		if (orig.y < -0.1)
		{
			Vec3d d = sm.verts[i] - orig;
			test::eq_approx(d.dot(d), 0.0, delta: 1e-24);
		}
	}
	test::gt(top_cnt, (sz)10);
	test::lt(math::sqrt(sm_top_sq / (double)top_cnt), math::sqrt(noisy_top_sq / (double)top_cnt) * 0.55);

	// 2. RELAX: evens bunched quad spacing tangentially on a subdivided box front face without shifting Z.
	PolyMesh box = kiln_remesh_sculpt_helpers::make_dense_box(3);
	defer box.free();
	PolyMesh bunched = box.clone(mem);
	defer bunched.free();
	for (sz vi = 0; vi < bunched.verts.len(); vi++)
	{
		Vec3d p = bunched.verts[vi];
		if (p.z > 0.49 && math::abs(p.x) < 0.45 && math::abs(p.y) < 0.45)
		{
			// Pinch interior verts tangentially toward center to create uneven spacing.
			bunched.verts[vi].x *= 0.55;
			bunched.verts[vi].y *= 0.55;
		}
	}
	double cv_before = kiln_remesh_sculpt_helpers::edge_length_cv(&bunched);
	PolyMesh relaxed = bunched.clone(mem);
	defer relaxed.free();
	mesh::op_mesh_filter(&relaxed, {
		.kind = RELAX,
		.strength = 0.9,
		.iters = 10,
		.faces = { .kind = FRONT },
		.feather = 0.0,
	})!!;
	test::eq(mesh::check_invariants(&relaxed).ok, true);
	test::lt(kiln_remesh_sculpt_helpers::edge_length_cv(&relaxed), cv_before * 0.85);
	foreach (i, orig : bunched.verts)
	{
		if (orig.z > 0.49 && math::abs(orig.x) < 0.45 && math::abs(orig.y) < 0.45)
		{
			test::eq_approx(relaxed.verts[i].z, 0.5, delta: 5e-3);
		}
		if (orig.z < -0.49)
		{
			Vec3d d = relaxed.verts[i] - orig;
			test::eq_approx(d.dot(d), 0.0, delta: 1e-24);
		}
	}

	// On a curved sphere, RELAX preserves radius/volume while equalizing edge spacing.
	PolyMesh sph_bunch = ico.clone(mem);
	defer sph_bunch.free();
	foreach (&v : sph_bunch.verts)
	{
		if (v.y > 0.1 && v.y < 0.45)
		{
			// Shift rings tangentially toward equator, then re-project onto radius 0.5.
			v.y *= 0.80;
			*v = kmath::vec3d_safe_norm(*v) * 0.5;
		}
	}
	double sph_cv_before = kiln_remesh_sculpt_helpers::edge_length_cv(&sph_bunch);
	double sph_vol_before = mesh::check_invariants(&sph_bunch).volume;
	mesh::op_mesh_filter(&sph_bunch, {
		.kind = RELAX,
		.strength = 0.8,
		.iters = 8,
		.faces = { .kind = ALL },
	})!!;
	MeshInvariants sph_inv_after = mesh::check_invariants(&sph_bunch);
	test::eq(sph_inv_after.ok, true);
	test::lt(kiln_remesh_sculpt_helpers::edge_length_cv(&sph_bunch), sph_cv_before * 0.90);
	test::eq_approx(sph_inv_after.volume, sph_vol_before, delta: sph_vol_before * 0.02);

	// 3. INFLATE: positive expands masked TOP; negative deflates; bottom stays stationary.
	PolyMesh inf = ico.clone(mem);
	defer inf.free();
	mesh::op_set_faces_tag(&inf, { .kind = TOP }, "cap");
	mesh::op_mesh_filter(&inf, {
		.kind = INFLATE,
		.strength = 0.05,
		.iters = 3,
		.faces = cap_sel,
		.feather = 0.06,
	})!!;
	MeshInvariants inv_ico = mesh::check_invariants(&ico);
	MeshInvariants inv_inf = mesh::check_invariants(&inf);
	test::eq(inv_inf.ok, true);
	test::gt(inv_inf.volume, inv_ico.volume);
	sz apex_vi = kiln_remesh_sculpt_helpers::find_closest_vertex(&ico, { 0.0, 0.5, 0.0 });
	sz nadir_vi = kiln_remesh_sculpt_helpers::find_closest_vertex(&ico, { 0.0, -0.5, 0.0 });
	test::eq_approx(inf.verts[apex_vi].y - ico.verts[apex_vi].y, 0.05, delta: 0.005);
	test::eq_approx((inf.verts[nadir_vi] - ico.verts[nadir_vi]).length(), 0.0, delta: 1e-12);

	// 4. SHARPEN & FLATTEN on a sculpted ridge.
	PolyMesh ridged = box.clone(mem);
	defer ridged.free();
	Vec3d[2] ridge_line = { { -0.35, 0.0, 0.5 }, { 0.35, 0.0, 0.5 } };
	mesh::op_sculpt_stroke(&ridged, ridge_line[..], {
		.kind = DRAW,
		.amount = 0.04,
		.radius = 0.22,
		.taper = 0.15,
		.falloff = SMOOTH,
	})!!;
	sz peak_vi = kiln_remesh_sculpt_helpers::find_closest_vertex(&ridged, { 0.0, 0.0, 0.54 });
	double peak_before = ridged.verts[peak_vi].z;

	PolyMesh sharpened = ridged.clone(mem);
	defer sharpened.free();
	mesh::op_mesh_filter(&sharpened, {
		.kind = SHARPEN,
		.strength = 0.8,
		.iters = 3,
		.faces = { .kind = FRONT },
		.feather = 0.02,
	})!!;
	test::eq(mesh::check_invariants(&sharpened).ok, true);
	test::gt(sharpened.verts[peak_vi].z, peak_before + 0.002);

	PolyMesh flattened = ridged.clone(mem);
	defer flattened.free();
	mesh::op_mesh_filter(&flattened, {
		.kind = FLATTEN,
		.strength = 0.8,
		.iters = 6,
		.faces = { .kind = FRONT },
		.feather = 0.02,
	})!!;
	test::eq(mesh::check_invariants(&flattened).ok, true);
	test::lt(flattened.verts[peak_vi].z, peak_before - 0.01);

	// 5. Mirror X on unilateral RIGHT mask copies effect to LEFT symmetrically.
	PolyMesh mir = box.clone(mem);
	defer mir.free();
	mesh::op_mesh_filter(&mir, {
		.kind = INFLATE,
		.strength = 0.04,
		.iters = 2,
		.faces = { .kind = RIGHT },
		.feather = 0.02,
		.mirror_x = true,
	})!!;
	test::eq(mesh::check_invariants(&mir).ok, true);
	test::lt(kiln_remesh_sculpt_helpers::max_mirror_error(&mir), 1e-10);
	sz r_face = kiln_remesh_sculpt_helpers::find_closest_vertex(&box, {  0.5, 0.0, 0.0 });
	sz l_face = kiln_remesh_sculpt_helpers::find_closest_vertex(&box, { -0.5, 0.0, 0.0 });
	test::gt(mir.verts[r_face].x, 0.53);
	test::lt(mir.verts[l_face].x, -0.53);

	// Invalid filter args.
	test::@error(mesh::op_mesh_filter(&mir, { .kind = SMOOTH, .strength = 0.5, .iters = 0 }), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_mesh_filter(&mir, { .kind = SMOOTH, .strength = 0.5, .iters = 65 }), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_mesh_filter(&mir, { .kind = SMOOTH, .strength = -0.1, .iters = 2 }), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_mesh_filter(&mir, { .kind = RELAX, .strength = 1.5, .iters = 2 }), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_mesh_filter(&mir, { .kind = INFLATE, .strength = 0.02, .iters = 2, .feather = -0.01 }), mesh::INVALID_SCULPT_ARGS);
}

fn void test_shrinkwrap_ex_remesh_workflow_and_guards()
{
	// 1. Agent Sculpt Workflow:
	//    Overlapping muscle spheres -> voxel_remesh -> shrinkwrap_ex clean all-quad tagged cage.
	PolyMesh core = mesh::prim_icosphere(0.32, subdiv: 3)!!;
	defer core.free();
	mesh::op_scale(&core, 1.0, 1.35, 0.85)!!;

	PolyMesh pec = mesh::prim_icosphere(0.18, subdiv: 2)!!;
	defer pec.free();
	mesh::op_move(&pec, 0.16, 0.14, 0.20);

	PolyMesh blob_src = mesh::op_merge({ core, pec });
	defer blob_src.free();

	VoxelRemeshOptions r_opts = mesh::default_voxel_remesh_options();
	r_opts.resolution = 48;
	r_opts.mirror_x = true;
	PolyMesh target_blob = mesh::op_voxel_remesh(&blob_src, r_opts)!!;
	defer target_blob.free();

	// Clean all-quad tagged cage around the target volume.
	PolyMesh base_box = kiln_remesh_sculpt_helpers::make_dense_box(3);
	defer base_box.free();
	mesh::op_scale(&base_box, 0.80, 1.05, 0.72)!!;
	mesh::op_uv_project(&base_box, BOX)!!;
	base_box.set_material(3);
	base_box.pivot = { 0.0, -0.5, 0.0 };
	base_box.collider = ColliderMode.CAPSULE;
	mesh::op_set_faces_tag(&base_box, { .kind = FRONT }, "torso_front");
	mesh::op_set_faces_tag(&base_box, { .kind = TOP }, "shoulders");
	mesh::op_crease_edges(&base_box, { .kind = ALL }, { .kind = TOP }, 0.6);

	ShrinkwrapParams sw_relaxed = {
		.offset = 0.002,
		.mode = NEAREST_SURFACE,
		.strength = 1.0,
		.faces = { .kind = ALL },
		.feather = 0.0,
		.max_dist = 0.0,
		.max_angle_deg = 75.0,
		.relax_iters = 3,
	};
	PolyMesh wrapped = mesh::op_shrinkwrap_ex(&base_box, &target_blob, sw_relaxed)!!;
	defer wrapped.free();

	ShrinkwrapParams sw_raw = { ...sw_relaxed, .relax_iters = 0 };
	PolyMesh wrapped_raw = mesh::op_shrinkwrap_ex(&base_box, &target_blob, sw_raw)!!;
	defer wrapped_raw.free();

	// Preserves watertight all-quad topology, UVs, tags, material, pivot, collider, and X symmetry.
	MeshInvariants inv_w = mesh::check_invariants(&wrapped);
	test::eq(inv_w.ok, true);
	test::eq(inv_w.watertight, true);
	test::eq(inv_w.genus, 0);
	test::eq(kiln_remesh_sculpt_helpers::all_faces_quads(&wrapped), true);
	test::eq(wrapped.faces.len(), base_box.faces.len());
	test::eq(wrapped.uvs.len(), base_box.uvs.len());
	test::eq(wrapped.faces[0].material, (MatId)3);
	test::eq(wrapped.collider, ColliderMode.CAPSULE);
	test::eq_approx(wrapped.pivot.y, -0.5, delta: 1e-12);
	test::ne(wrapped.find_region("torso_front"), (RegionId)0);
	test::ne(wrapped.find_region("shoulders"), (RegionId)0);
	test::eq(wrapped.edge_crease_count(), base_box.edge_crease_count());
	test::lt(kiln_remesh_sculpt_helpers::max_mirror_error(&wrapped), 1e-10);

	// Tight conformance onto the fused muscle blob (forward pec bulge captured on both +/-X).
	sz r_pec = kiln_remesh_sculpt_helpers::find_closest_vertex(&wrapped, {  0.16, 0.14, 0.38 });
	sz l_pec = kiln_remesh_sculpt_helpers::find_closest_vertex(&wrapped, { -0.16, 0.14, 0.38 });
	test::gt(wrapped.verts[r_pec].z, 0.31);
	test::gt(wrapped.verts[l_pec].z, 0.31);

	// Relaxation reduces quad edge bunching compared to unrelaxed projection.
	test::le(kiln_remesh_sculpt_helpers::edge_length_cv(&wrapped), kiln_remesh_sculpt_helpers::edge_length_cv(&wrapped_raw));

	// 2. max_angle_deg guard: prevents snapping across opposite-normal gap (armpit/groin guard).
	PolyMesh tgt_a = kiln_remesh_sculpt_helpers::make_quad_plate(1.0, 1.0, 4, 4); // z = 0, normal +Z
	defer tgt_a.free();
	PolyMesh tgt_b = kiln_remesh_sculpt_helpers::make_quad_plate(1.0, 1.0, 4, 4);
	defer tgt_b.free();
	tgt_b.flip_winding(); // normal -Z (opposite!)
	mesh::op_move(&tgt_b, 0.0, 0.0, 0.05);
	PolyMesh two_walls = mesh::op_merge({ tgt_a, tgt_b });
	defer two_walls.free();

	PolyMesh src_plate = kiln_remesh_sculpt_helpers::make_quad_plate(0.6, 0.6, 4, 4); // normal +Z
	defer src_plate.free();
	mesh::op_move(&src_plate, 0.0, 0.0, 0.04); // closer to tgt_b (0.01) than tgt_a (0.04)

	PolyMesh unguarded = mesh::op_shrinkwrap_ex(&src_plate, &two_walls, {
		.mode = NEAREST_SURFACE,
		.strength = 1.0,
		.faces = { .kind = ALL },
	})!!;
	defer unguarded.free();
	test::eq_approx(unguarded.verts[0].z, 0.05, delta: 1e-6);

	PolyMesh guarded = mesh::op_shrinkwrap_ex(&src_plate, &two_walls, {
		.mode = NEAREST_SURFACE,
		.strength = 1.0,
		.faces = { .kind = ALL },
		.max_angle_deg = 75.0,
	})!!;
	defer guarded.free();
	test::eq_approx(guarded.verts[0].z, 0.0, delta: 1e-6);

	PolyMesh guarded_proj = mesh::op_shrinkwrap_ex(&src_plate, &two_walls, {
		.mode = PROJECT_NORMAL,
		.strength = 1.0,
		.faces = { .kind = ALL },
		.max_angle_deg = 75.0,
	})!!;
	defer guarded_proj.free();
	test::eq_approx(guarded_proj.verts[0].z, 0.0, delta: 1e-6);

	// 3. max_dist guard: skips hits farther than max_dist.
	PolyMesh tilted_src = kiln_remesh_sculpt_helpers::make_quad_plate(1.0, 1.0, 4, 4);
	defer tilted_src.free();
	foreach (&v : tilted_src.verts)
	{
		v.z = v.x > 0.0 ? 0.25 : 0.03;
	}
	PolyMesh maxd_out = mesh::op_shrinkwrap_ex(&tilted_src, &tgt_a, {
		.mode = NEAREST_SURFACE,
		.strength = 1.0,
		.faces = { .kind = ALL },
		.max_dist = 0.08,
	})!!;
	defer maxd_out.free();
	foreach (i, orig : tilted_src.verts)
	{
		if (orig.x > 0.0)
		{
			test::eq_approx(maxd_out.verts[i].z, 0.25, delta: 1e-12);
		}
		else
		{
			test::eq_approx(maxd_out.verts[i].z, 0.0, delta: 1e-9);
		}
	}

	// 4. Feathered partial selection leaves distant unselected faces untouched.
	PolyMesh partial = mesh::op_shrinkwrap_ex(&base_box, &target_blob, {
		.mode = NEAREST_SURFACE,
		.strength = 1.0,
		.faces = { .kind = TOP },
		.feather = 0.15,
	})!!;
	defer partial.free();
	foreach (i, orig : base_box.verts)
	{
		if (orig.y < -0.3)
		{
			Vec3d d = partial.verts[i] - orig;
			test::eq_approx(d.dot(d), 0.0, delta: 1e-24);
		}
	}

	// Validation errors.
	test::@error(mesh::op_shrinkwrap_ex(&base_box, &target_blob, { .strength = 1.5, .faces = { .kind = ALL } }), mesh::INVALID_GARMENT_ARGS);
	test::@error(mesh::op_shrinkwrap_ex(&base_box, &target_blob, { .strength = 1.0, .feather = -0.1, .faces = { .kind = ALL } }), mesh::INVALID_GARMENT_ARGS);
	test::@error(mesh::op_shrinkwrap_ex(&base_box, &target_blob, { .strength = 1.0, .max_angle_deg = 200.0, .faces = { .kind = ALL } }), mesh::INVALID_GARMENT_ARGS);
	test::@error(mesh::op_shrinkwrap_ex(&base_box, &target_blob, { .strength = 1.0, .relax_iters = 17, .faces = { .kind = ALL } }), mesh::INVALID_GARMENT_ARGS);
}

fn void test_remesh_sculpt_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		PolyMesh s1 = mesh::prim_icosphere(0.25, subdiv: 2, allocator: &tracker)!!;
		defer s1.free();
		mesh::op_move(&s1, 0.15, 0.0, 0.0);

		PolyMesh rem = mesh::op_voxel_remesh(&s1, {
			.resolution = 24,
			.smooth_iters = 1,
			.project_iters = 1,
			.mirror_x = true,
		}, &tracker)!!;
		defer rem.free();

		PolyMesh box = kiln_remesh_sculpt_helpers::make_dense_box(2, &tracker);
		defer box.free();
		mesh::op_set_faces_tag(&box, { .kind = FRONT }, "front");

		Vec3d[3] path = { { 0.1, -0.2, 0.5 }, { 0.15, 0.0, 0.5 }, { 0.1, 0.2, 0.5 } };
		mesh::op_sculpt_stroke(&box, path[..], {
			.kind = DRAW,
			.amount = 0.02,
			.radius = 0.12,
			.taper = 0.2,
			.mirror_x = true,
			.smooth_curve = true,
			.smooth_post = 1,
			.faces = mesh::make_tag_selector("front")!!,
		})!!;

		mesh::op_mesh_filter(&box, {
			.kind = SMOOTH,
			.strength = 0.4,
			.iters = 2,
			.faces = mesh::make_tag_selector("front")!!,
			.feather = 0.05,
			.mirror_x = true,
		})!!;

		PolyMesh wrapped = mesh::op_shrinkwrap_ex(&box, &rem, {
			.offset = 0.002,
			.mode = NEAREST_SURFACE,
			.strength = 1.0,
			.faces = { .kind = ALL },
			.max_angle_deg = 75.0,
			.relax_iters = 1,
		}, &tracker)!!;
		defer wrapped.free();

		test::@error(mesh::op_voxel_remesh(&s1, { .resolution = 2 }, &tracker), mesh::INVALID_REMESH_ARGS);
		test::@error(mesh::op_sculpt_stroke(&box, path[:1], mesh::default_sculpt_stroke_params()), mesh::INVALID_SCULPT_ARGS);
		test::@error(mesh::op_mesh_filter(&box, { .iters = 0 }), mesh::INVALID_SCULPT_ARGS);
		test::@error(mesh::op_shrinkwrap_ex(&box, &rem, { .strength = 2.0 }, &tracker), mesh::INVALID_GARMENT_ARGS);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}
