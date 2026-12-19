module kiln_terrain_vcolor_uv_test @test;

import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

fn void test_uv_project_slope()
{
	PolyMesh ramp;
	ramp.init(mem);
	defer ramp.free();

	// Sloped quad rising toward -Z (facing +Y/+Z).
	uint v0 = ramp.add_vert({ -1.0, 0.0, 1.0 });
	uint v1 = ramp.add_vert({  1.0, 0.0, 1.0 });
	uint v2 = ramp.add_vert({  1.0, 1.0, 0.0 });
	uint v3 = ramp.add_vert({ -1.0, 1.0, 0.0 });
	uint[4] q = { v0, v1, v2, v3 };
	ramp.add_face(q[..]);

	// Flat horizontal quad for the |n.y| >= 0.999 branch.
	uint f0 = ramp.add_vert({ -1.0, 2.0, -1.0 });
	uint f1 = ramp.add_vert({ -1.0, 2.0,  0.0 });
	uint f2 = ramp.add_vert({  1.0, 2.0,  0.0 });
	uint f3 = ramp.add_vert({  1.0, 2.0, -1.0 });
	uint[4] qf = { f0, f1, f2, f3 };
	ramp.add_face(qf[..]);

	test::eq(mesh::parse_uv_projection("slope")!!, UvProjection.SLOPE);
	mesh::op_uv_project(&ramp, SLOPE, 1.0)!!;
	test::eq(ramp.has_uvs(), true);

	// Downhill corners (y=0, z=1) must have strictly larger V than uphill corners (y=1, z=0).
	Vec2f uv_low = ramp.uvs[0];
	Vec2f uv_high = ramp.uvs[3];
	test::gt(uv_low.y, uv_high.y);
	test::eq_approx((double)(ramp.uvs[1].x - ramp.uvs[0].x), 2.0, delta: 1e-4);
	test::eq_approx((double)(uv_low.y - uv_high.y), math::sqrt(2.0), delta: 1e-4);

	// Flat quad uses XZ basis: u = x, v = z.
	test::eq_approx((double)ramp.uvs[4].x, -1.0, delta: 1e-4);
	test::eq_approx((double)ramp.uvs[4].y, -1.0, delta: 1e-4);
	test::eq_approx((double)ramp.uvs[6].x,  1.0, delta: 1e-4);
	test::eq_approx((double)ramp.uvs[6].y,  0.0, delta: 1e-4);

	// flip_v and offset apply consistently after SLOPE projection.
	mesh::op_uv_project(&ramp, SLOPE, 2.0, Y, true, { 0.5, -1.0 })!!;
	test::eq_approx((double)ramp.uvs[4].x, -1.5, delta: 1e-4);
	test::eq_approx((double)ramp.uvs[4].y,  1.0, delta: 1e-4);
}

fn void test_op_against_all_sides_and_options()
{
	Vec3d tmin = { -1.0, 0.0, -2.0 };
	Vec3d tmax = {  3.0, 4.0,  2.0 };
	Vec3d tc = (tmin + tmax) * 0.5; // { 1, 2, 0 }

	Side[6] sides = { FRONT, BACK, RIGHT, LEFT, TOP, BOTTOM };
	foreach (s : sides)
	{
		PolyMesh b = mesh::prim_box(1.0, 1.0, 1.0)!!;
		defer b.free();
		PolyMesh proxy = mesh::prim_box(0.5, 0.5, 0.5)!!;
		defer proxy.free();
		b.set_collider_proxy(&proxy);
		mesh::op_move(&b, 5.0, -3.0, 7.0);

		mesh::op_against(&b, tmin, tmax, s, gap: 0.25, embed: 0.1, has_at: true, at: { 0.5, -0.25 });
		Aabb3d box = b.aabb();
		Aabb3d pbox = b.collider_proxy.aabb();
		Vec3d bc = box.center();
		Vec3d pc = pbox.center();
		test::eq_approx(bc.x, pc.x, delta: 1e-9);
		test::eq_approx(bc.y, pc.y, delta: 1e-9);
		test::eq_approx(bc.z, pc.z, delta: 1e-9);

		double off = 0.25 - 0.1;
		switch (s)
		{
			case FRONT:
				test::eq_approx(box.min.z, tmax.z + off, delta: 1e-9);
				test::eq_approx(bc.x, tc.x + 0.5, delta: 1e-9);
				test::eq_approx(bc.y, tc.y - 0.25, delta: 1e-9);
			case BACK:
				test::eq_approx(box.max.z, tmin.z - off, delta: 1e-9);
				test::eq_approx(bc.x, tc.x + 0.5, delta: 1e-9);
				test::eq_approx(bc.y, tc.y - 0.25, delta: 1e-9);
			case RIGHT:
				test::eq_approx(box.min.x, tmax.x + off, delta: 1e-9);
				test::eq_approx(bc.z, tc.z + 0.5, delta: 1e-9);
				test::eq_approx(bc.y, tc.y - 0.25, delta: 1e-9);
			case LEFT:
				test::eq_approx(box.max.x, tmin.x - off, delta: 1e-9);
				test::eq_approx(bc.z, tc.z + 0.5, delta: 1e-9);
				test::eq_approx(bc.y, tc.y - 0.25, delta: 1e-9);
			case TOP:
				test::eq_approx(box.min.y, tmax.y + off, delta: 1e-9);
				test::eq_approx(bc.x, tc.x + 0.5, delta: 1e-9);
				test::eq_approx(bc.z, tc.z - 0.25, delta: 1e-9);
			case BOTTOM:
				test::eq_approx(box.max.y, tmin.y - off, delta: 1e-9);
				test::eq_approx(bc.x, tc.x + 0.5, delta: 1e-9);
				test::eq_approx(bc.z, tc.z - 0.25, delta: 1e-9);
		}
	}

	// Without has_at, tangential axes remain untouched.
	PolyMesh b = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer b.free();
	mesh::op_move(&b, 4.0, 9.0, -5.0);
	mesh::op_against(&b, tmin, tmax, FRONT, gap: 0.0, embed: 0.2, has_at: false);
	Vec3d bc = b.aabb().center();
	test::eq_approx(b.aabb().min.z, tmax.z - 0.2, delta: 1e-9);
	test::eq_approx(bc.x, 4.0, delta: 1e-9);
	test::eq_approx(bc.y, 9.0, delta: 1e-9);
}

fn void test_prim_heightfield_solid_open_and_image()
{
	PolyMesh solid_hf = mesh::prim_heightfield(
		mem, 8.0, 6.0, 8, 6, 2.0, 0.4, 4, 42, false, {}, 0, 0, 1.5, true)!!;
	defer solid_hf.free();

	MeshInvariants inv = mesh::check_invariants(&solid_hf);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.boundary_edges, 0);
	test::eq(inv.non_manifold_edges, 0);
	test::eq(inv.genus, 0);
	test::eq(solid_hf.has_uvs(), true);
	test::eq_approx(inv.bounds.max.x - inv.bounds.min.x, 8.0, delta: 1e-9);
	test::eq_approx(inv.bounds.max.z - inv.bounds.min.z, 6.0, delta: 1e-9);

	// Ridged open sheet has boundary edges and no bottom cap.
	PolyMesh open_hf = mesh::prim_heightfield(
		mem, 4.0, 4.0, 4, 4, 1.0, 0.5, 3, 7, true, {}, 0, 0, 1.0, false)!!;
	defer open_hf.free();
	MeshInvariants oinv = mesh::check_invariants(&open_hf);
	test::eq(oinv.watertight, false);
	test::eq(oinv.boundary_edges, 16);
	test::eq(open_hf.verts.len(), 25);
	test::eq(open_hf.faces.len(), 16);
	test::eq(open_hf.has_uvs(), true);

	// Image-driven heightfield samples bilinearly across [0, 1] * amp.
	float[4] img = { 0.0f, 1.0f, 0.0f, 1.0f };
	PolyMesh img_hf = mesh::prim_heightfield(
		mem, 2.0, 2.0, 2, 2, 3.0, 0.0, 1, 0, false, img[..], 2, 2, 1.0, true)!!;
	defer img_hf.free();
	test::eq(mesh::check_invariants(&img_hf).ok, true);
	test::eq_approx(img_hf.verts[0].y, 0.0, delta: 1e-9);
	test::eq_approx(img_hf.verts[1].y, 1.5, delta: 1e-9);
	test::eq_approx(img_hf.verts[2].y, 3.0, delta: 1e-9);
	test::eq_approx(img_hf.verts[4].y, 1.5, delta: 1e-9);
	// Metric UVs span [0, w] x [0, d] on top vertices.
	test::eq_approx((double)img_hf.uvs[0].x, 0.0, delta: 1e-5);
	test::eq_approx((double)img_hf.uvs[0].y, 0.0, delta: 1e-5);

	test::@error(mesh::prim_heightfield(mem, 0.0, 2.0, 2, 2, 1.0, 0.5, 2, 0, false, {}, 0, 0, 1.0, true), mesh::INVALID_TERRAIN_ARGS);
	test::@error(mesh::prim_heightfield(mem, 2.0, 2.0, 0, 2, 1.0, 0.5, 2, 0, false, {}, 0, 0, 1.0, true), mesh::INVALID_TERRAIN_ARGS);
	test::@error(mesh::prim_heightfield(mem, 2.0, 2.0, 2, 2, 1.0, 0.5, 2, 0, false, {}, 0, 0, 0.0, true), mesh::INVALID_TERRAIN_ARGS);
	test::@error(mesh::prim_heightfield(mem, 2.0, 2.0, 2, 2, 1.0, 0.5, 2, 0, false, img[..], 3, 2, 1.0, false), mesh::INVALID_TERRAIN_ARGS);
}

fn void test_op_carve_curve_preserves_solid_bottom()
{
	PolyMesh hf = mesh::prim_heightfield(
		mem, 10.0, 10.0, 20, 20, 0.0, 0.5, 1, 0, false, {}, 0, 0, 2.0, true)!!;
	defer hf.free();
	double orig_min_y = hf.aabb().min.y;

	Vec3d[2] path = { { -5.0, 0.0, 0.0 }, { 5.0, 0.0, 0.0 } };
	mesh::op_carve_curve(&hf, path[..], 1.5, 0.8, 1.0, false, false, 0.0, 0.0);

	// Bottom plane stays fixed and slab stays watertight.
	test::eq_approx(hf.aabb().min.y, orig_min_y, delta: 1e-9);
	test::eq(mesh::check_invariants(&hf).ok, true);

	// Centerline top vertices are carved down by depth = 0.8, far edge stays near 0.
	bool saw_center_dip = false;
	bool saw_edge_flat = false;
	foreach (v : hf.verts)
	{
		if (v.y <= orig_min_y + 1e-4) continue;
		if (math::abs(v.z) < 0.01 && math::abs(v.y - (-0.8)) < 1e-6) saw_center_dip = true;
		if (math::abs(v.z - 5.0) < 0.01 && math::abs(v.y) < 1e-6) saw_edge_flat = true;
	}
	test::eq(saw_center_dip, true);
	test::eq(saw_edge_flat, true);

	// Flatten mode with explicit target_y and cross-slope bank.
	mesh::op_carve_curve(&hf, path[..], 2.0, 0.2, 0.5, true, true, 1.0, 0.4);
	bool saw_bank_low = false;
	bool saw_bank_high = false;
	foreach (v : hf.verts)
	{
		if (v.y <= orig_min_y + 1e-4) continue;
		if (math::abs(v.x) < 0.01 && v.z < -0.4 && v.z > -0.6)
		{
			if (v.y < 0.79) saw_bank_low = true;
		}
		if (math::abs(v.x) < 0.01 && v.z > 0.4 && v.z < 0.6)
		{
			if (v.y > 0.81) saw_bank_high = true;
		}
	}
	test::eq(saw_bank_low, true);
	test::eq(saw_bank_high, true);
}

fn void test_op_paint_vcolor_sources_blur_and_blends()
{
	PolyMesh hf = mesh::prim_heightfield(
		mem, 8.0, 8.0, 16, 16, 0.0, 0.5, 1, 0, false, {}, 0, 0, 1.0, false)!!;
	defer hf.free();

	Vec3d[2] path = { { -4.0, 0.0, 0.0 }, { 4.0, 0.0, 0.0 } };
	mesh::op_carve_curve(&hf, path[..], 1.2, 1.0, 1.2, false, false, 0.0, 0.0);

	// SLOPE -> R
	mesh::op_paint_vcolor(&hf, {
		.channel = R,
		.source = SLOPE,
		.blend = REPLACE,
		.strength = 1.0,
		.min_deg = 5.0,
		.max_deg = 45.0,
	});
	test::eq(hf.has_vcolors(), true);
	float max_r = 0.0f;
	float min_r = 1.0f;
	foreach (c : hf.vcolors)
	{
		if (c.x > max_r) max_r = c.x;
		if (c.x < min_r) min_r = c.x;
	}
	test::lt(min_r, 0.05f);
	test::gt(max_r, 0.5f);

	// HEIGHT -> G
	mesh::op_paint_vcolor(&hf, {
		.channel = G,
		.source = HEIGHT,
		.blend = REPLACE,
		.strength = 1.0,
		.min_y = -1.0,
		.max_y = 0.0,
	});
	float min_g = 1.0f;
	float max_g = 0.0f;
	foreach (c : hf.vcolors)
	{
		if (c.y < min_g) min_g = c.y;
		if (c.y > max_g) max_g = c.y;
	}
	test::lt(min_g, 0.05f);
	test::gt(max_g, 0.95f);

	// CURVE -> B with invert
	mesh::op_paint_vcolor(&hf, {
		.channel = B,
		.source = CURVE,
		.blend = REPLACE,
		.strength = 1.0,
		.invert = true,
		.path = path[..],
		.width = 1.0,
		.falloff = 1.0,
	});
	foreach (vi, v : hf.verts)
	{
		if (math::abs(v.z) < 0.01) test::lt(hf.vcolors[vi].z, 0.05f);
		if (math::abs(v.z) > 3.5) test::gt(hf.vcolors[vi].z, 0.95f);
	}

	// AO -> A (trench floor more occluded than flat border)
	mesh::op_paint_vcolor(&hf, {
		.channel = A,
		.source = AO,
		.blend = REPLACE,
		.strength = 1.0,
		.radius = 2.0,
	});
	float trench_ao = 0.0f;
	float border_ao = 1.0f;
	foreach (vi, v : hf.verts)
	{
		if (math::abs(v.x) < 0.01 && math::abs(v.z) < 0.01) trench_ao = hf.vcolors[vi].w;
		if (math::abs(v.x) < 0.01 && math::abs(v.z - 4.0) < 0.01) border_ao = hf.vcolors[vi].w;
	}
	test::gt(trench_ao, border_ao);

	// NOISE -> R with MAX blend keeps or raises existing values in [0, 1].
	float prev_r0 = hf.vcolors[0].x;
	mesh::op_paint_vcolor(&hf, {
		.channel = R,
		.source = NOISE,
		.blend = MAX,
		.strength = 1.0,
		.freq = 0.6,
		.octaves = 3,
		.seed = 99,
		.lo = 0.2,
		.hi = 0.8,
	});
	test::ge(hf.vcolors[0].x, prev_r0);

	// TAG + blur + ADD + MUL + CONSTANT RGBA
	RegionId rid = hf.intern_region("road");
	hf.faces[0].region_id = rid;
	mesh::op_paint_vcolor(&hf, {
		.channel = R,
		.source = TAG,
		.blend = REPLACE,
		.strength = 1.0,
		.blur = 2,
		.tag_region_id = rid,
	});
	test::gt(hf.vcolors[hf.face_verts[0]].x, 0.0f);

	// Face mask restricts CONSTANT RGBA painting.
	bool[] mask = alloc::new_array(mem, bool, hf.faces.len());
	defer alloc::free(mem, mask);
	mask[0] = true;
	mesh::op_paint_vcolor(&hf, {
		.channel = RGBA,
		.source = CONSTANT,
		.blend = REPLACE,
		.strength = 1.0,
		.color = { 0.2f, 0.4f, 0.6f, 0.8f },
	}, mask);
	test::eq_approx((double)hf.vcolors[hf.face_verts[0]].x, 0.2, delta: 1e-5);
	test::eq_approx((double)hf.vcolors[hf.face_verts[0]].w, 0.8, delta: 1e-5);

	mesh::op_paint_vcolor(&hf, {
		.channel = RGBA,
		.source = CONSTANT,
		.blend = ADD,
		.strength = 1.0,
		.color = { 0.3f, 0.1f, 0.1f, 0.1f },
	}, mask);
	test::eq_approx((double)hf.vcolors[hf.face_verts[0]].x, 0.5, delta: 1e-5);

	mesh::op_paint_vcolor(&hf, {
		.channel = R,
		.source = CONSTANT,
		.blend = MUL,
		.strength = 1.0,
		.value = 0.5f,
	}, mask);
	test::eq_approx((double)hf.vcolors[hf.face_verts[0]].x, 0.25, delta: 1e-5);
}

fn void test_vcolors_and_collider_proxy_lifecycle()
{
	PolyMesh a = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer a.free();
	PolyMesh b = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer b.free();
	PolyMesh proxy = mesh::prim_box(2.0, 2.0, 2.0)!!;
	defer proxy.free();

	a.collider_is_trigger = true;
	a.collider_only = true;
	a.set_collider_proxy(&proxy);
	// Self-assignment of current proxy pointer must be a safe no-op.
	a.set_collider_proxy(a.collider_proxy);

	// Paint `a` only; `b` stays without vcolors.
	mesh::op_paint_vcolor(&a, {
		.channel = RGBA,
		.source = CONSTANT,
		.blend = REPLACE,
		.strength = 1.0,
		.color = { 1.0f, 0.5f, 0.25f, 1.0f },
	});

	// Transforms propagate to collider_proxy.
	mesh::op_move(&a, 2.0, 0.0, 0.0);
	mesh::op_scale(&a, 2.0, 1.0, 1.0)!!;
	mesh::op_rot(&a, 0.0, 90.0, 0.0);
	Aabb3d ab = a.aabb();
	Aabb3d pb = a.collider_proxy.aabb();
	test::eq_approx(ab.center().x, pb.center().x, delta: 1e-9);
	test::eq_approx(ab.center().z, pb.center().z, delta: 1e-9);

	// Clone deep-copies vcolors and collider metadata independently.
	PolyMesh cloned = a.clone(mem);
	defer cloned.free();
	test::eq(cloned.collider_is_trigger, true);
	test::eq(cloned.collider_only, true);
	test::eq(cloned.collider_proxy != null, true);
	test::eq(cloned.collider_proxy != a.collider_proxy, true);
	test::eq(cloned.has_vcolors(), true);
	test::eq_approx((double)cloned.vcolors[0].x, 1.0, delta: 1e-5);

	// Clear proxy works cleanly.
	cloned.clear_collider_proxy();
	test::eq(cloned.collider_proxy == null, true);
	test::eq(a.collider_proxy != null, true);

	// Merging `[b (no vcolor), a (vcolor)]` backfills `b` with `{ 0, 0, 0, 1 }`.
	PolyMesh[2] pair = { b, a };
	PolyMesh merged = mesh::op_merge(pair[..], mem);
	defer merged.free();
	test::eq(merged.vcolors.len(), merged.verts.len());
	test::eq_approx((double)merged.vcolors[0].x, 0.0, delta: 1e-5);
	test::eq_approx((double)merged.vcolors[0].w, 1.0, delta: 1e-5);
	test::eq_approx((double)merged.vcolors[b.verts.len()].x, 1.0, delta: 1e-5);
	test::eq_approx((double)merged.vcolors[b.verts.len()].y, 0.5, delta: 1e-5);

	// Triangulation carries colors in lockstep with positions; TriMesh.clone copies them.
	TriMesh tri = merged.triangulate(mem);
	defer tri.free();
	test::eq(tri.colors.len(), tri.positions.len());
	mesh::compute_tangents(&tri);
	test::eq(tri.colors.len(), tri.positions.len());

	TriMesh tri_copy = tri.clone(mem);
	defer tri_copy.free();
	test::eq(tri_copy.colors.len(), tri.colors.len());
	test::eq_approx((double)tri_copy.colors[0].w, 1.0, delta: 1e-5);
}
