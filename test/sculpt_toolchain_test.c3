module kiln_sculpt_toolchain_helpers;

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

fn PolyMesh make_dense_box(int subdiv, Allocator allocator = mem)
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0, allocator)!!;
	defer box.free();
	return mesh::op_subdivide_linear(&box, subdiv, allocator)!!;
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
	foreach (i, v : m.verts)
	{
		Vec3d mirrored = { -v.x, v.y, v.z };
		double best = double::max;
		foreach (j, w : m.verts)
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

fn void assert_outside_radius_unchanged(PolyMesh* before, PolyMesh* after, Vec3d at, double radius)
{
	foreach (i, orig : before.verts)
	{
		Vec3d rel = orig - at;
		if (rel.dot(rel) < radius * radius) continue;
		Vec3d delta = after.verts[i] - orig;
		assert(delta.dot(delta) <= 1e-28, "vertex outside brush radius moved");
	}
}

fn SculptBrushParams make_brush(
	SculptBrushKind kind,
	Vec3d at,
	double radius,
	double amount,
	SculptFalloff falloff = SMOOTH,
	Vec3d dir = { 0.0, 0.0, 0.0 },
	bool mirror_x = false,
	int subdivs = 0,
	FaceSelector faces = { .kind = ALL })
{
	return {
		.kind = kind,
		.at = at,
		.dir = dir,
		.radius = radius,
		.amount = amount,
		.falloff = falloff,
		.faces = faces,
		.mirror_x = mirror_x,
		.subdivs = subdivs,
	};
}

// Safe mode traps on out-of-range enum casts, so forge an invalid ordinal through raw storage.
fn SculptFalloff forged_falloff(char ordinal)
{
	char raw = ordinal;
	return *(SculptFalloff*)&raw;
}

fn SculptBrushKind forged_brush_kind(char ordinal)
{
	char raw = ordinal;
	return *(SculptBrushKind*)&raw;
}

module kiln_sculpt_toolchain_test @test;

import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;
import kiln_sculpt_toolchain_helpers;

fn void test_sculpt_toolchain_falloff_shapes()
{
	SculptFalloff[4] shapes = { SMOOTH, LINEAR, SHARP, SPHERICAL };
	foreach (f : shapes)
	{
		double radius = 0.4;
		test::eq_approx(mesh::sculpt_falloff_value(f, 0.0, radius), 1.0, delta: 1e-12);
		test::eq_approx(mesh::sculpt_falloff_value(f, radius, radius), 0.0, delta: 1e-12);
		test::eq_approx(mesh::sculpt_falloff_value(f, radius * 1.5, radius), 0.0, delta: 1e-12);

		double prev = 1.0;
		for (int i = 1; i <= 64; i++)
		{
			double dist = radius * (double)i / 64.0;
			double w = mesh::sculpt_falloff_value(f, dist, radius);
			test::ge(w, 0.0);
			test::le(w, 1.0);
			test::lt(w, prev);
			prev = w;
		}
	}

	double s = mesh::sculpt_falloff_value(SPHERICAL, 0.2, 0.4);
	double sm = mesh::sculpt_falloff_value(SMOOTH, 0.2, 0.4);
	double ln = mesh::sculpt_falloff_value(LINEAR, 0.2, 0.4);
	double sh = mesh::sculpt_falloff_value(SHARP, 0.2, 0.4);
	test::gt(s, sm);
	test::gt(sm, ln);
	test::gt(ln, sh);
	test::eq_approx(s, math::sqrt(0.75), delta: 1e-12);
	test::eq_approx(sm, 0.5625, delta: 1e-12);
	test::eq_approx(ln, 0.5, delta: 1e-12);
	test::eq_approx(sh, 0.25, delta: 1e-12);
}

fn void test_sculpt_toolchain_falloff_drives_draw()
{
	PolyMesh box = kiln_sculpt_toolchain_helpers::make_dense_box(3);
	defer box.free();

	SculptFalloff[4] shapes = { SMOOTH, LINEAR, SHARP, SPHERICAL };
	double[4] weights = { 0.5625, 0.5, 0.25, math::sqrt(0.75) };
	Vec3d at = { 0.0, 0.0, 0.5 };
	double radius = 0.25;
	double amount = 0.04;
	sz mid_vi = kiln_sculpt_toolchain_helpers::find_closest_vertex(&box, { 0.125, 0.0, 0.5 });

	foreach (i, f : shapes)
	{
		SculptBrushParams p = kiln_sculpt_toolchain_helpers::make_brush(DRAW, at, radius, amount, f);
		PolyMesh out = mesh::op_sculpt_brush(&box, p)!!;
		defer out.free();

		Vec3d delta = out.verts[mid_vi] - box.verts[mid_vi];
		test::eq_approx(delta.z, amount * weights[i], delta: 1e-9);
		test::eq_approx(delta.x, 0.0, delta: 1e-12);
		test::eq_approx(delta.y, 0.0, delta: 1e-12);
	}
}

fn void test_sculpt_toolchain_clay_buildup()
{
	PolyMesh box = kiln_sculpt_toolchain_helpers::make_dense_box(3);
	defer box.free();
	Vec3d at = { 0.0, 0.0, 0.5 };
	double radius = 0.25;
	double amount = 0.03;

	SculptBrushParams p = kiln_sculpt_toolchain_helpers::make_brush(CLAY, at, radius, amount);
	PolyMesh out = mesh::op_sculpt_brush(&box, p)!!;
	defer out.free();

	MeshInvariants inv = mesh::check_invariants(&out);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.genus, 0);
	test::eq(out.verts.len(), box.verts.len());
	test::eq(out.faces.len(), box.faces.len());
	test::eq(kiln_sculpt_toolchain_helpers::all_faces_quads(&out), true);

	// The center starts on the local plane and is lifted to the clay-strip offset.
	sz center_vi = kiln_sculpt_toolchain_helpers::find_closest_vertex(&box, at);
	test::eq_approx(out.verts[center_vi].z - box.verts[center_vi].z, amount, delta: 1e-9);
	test::eq_approx(out.verts[center_vi].x, box.verts[center_vi].x, delta: 1e-12);
	test::eq_approx(out.verts[center_vi].y, box.verts[center_vi].y, delta: 1e-12);

	// A mid-radius vertex follows the smooth falloff weight.
	sz mid_vi = kiln_sculpt_toolchain_helpers::find_closest_vertex(&box, { 0.125, 0.0, 0.5 });
	double w_mid = mesh::sculpt_falloff_value(SMOOTH, 0.125, radius);
	test::eq_approx(out.verts[mid_vi].z - box.verts[mid_vi].z, amount * w_mid, delta: 1e-9);

	kiln_sculpt_toolchain_helpers::assert_outside_radius_unchanged(&box, &out, at, radius);

	sz moved = 0;
	foreach (i, orig : box.verts)
	{
		Vec3d rel = orig - at;
		if (rel.dot(rel) >= radius * radius) continue;
		Vec3d delta = out.verts[i] - orig;
		if (math::abs(delta.z) <= 1e-12) continue;
		moved++;
		test::gt(delta.z, 0.0);
		test::eq_approx(delta.x, 0.0, delta: 1e-12);
		test::eq_approx(delta.y, 0.0, delta: 1e-12);
	}
	test::gt(moved, (sz)4);

	// Reversing `dir` turns the outward clay-strip offset into an inward carve.
	SculptBrushParams carve_p = kiln_sculpt_toolchain_helpers::make_brush(
		CLAY, at, radius, amount, SMOOTH, dir: { 0.0, 0.0, -1.0 });
	PolyMesh carved = mesh::op_sculpt_brush(&box, carve_p)!!;
	defer carved.free();
	test::eq(mesh::check_invariants(&carved).ok, true);
	test::eq_approx(carved.verts[center_vi].z - box.verts[center_vi].z, -amount, delta: 1e-9);
}

fn void test_sculpt_toolchain_flatten_reduces_bumps()
{
	PolyMesh box = kiln_sculpt_toolchain_helpers::make_dense_box(3);
	defer box.free();
	Vec3d at = { 0.0, 0.0, 0.5 };
	double radius = 0.25;
	sz center_vi = kiln_sculpt_toolchain_helpers::find_closest_vertex(&box, at);
	box.verts[center_vi].z = 0.56;

	double before_sq = 0.0;
	sz inside_count = 0;
	foreach (orig : box.verts)
	{
		Vec3d rel = orig - at;
		if (rel.dot(rel) >= radius * radius) continue;
		double dz = orig.z - 0.5;
		before_sq += dz * dz;
		inside_count++;
	}
	double before_rms = math::sqrt(before_sq / (double)inside_count);

	SculptBrushParams p = kiln_sculpt_toolchain_helpers::make_brush(FLATTEN, at, radius, 0.1);
	PolyMesh out = mesh::op_sculpt_brush(&box, p)!!;
	defer out.free();

	MeshInvariants inv = mesh::check_invariants(&out);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.genus, 0);

	double after_sq = 0.0;
	foreach (orig : out.verts)
	{
		Vec3d rel = orig - at;
		if (rel.dot(rel) >= radius * radius) continue;
		double dz = orig.z - 0.5;
		after_sq += dz * dz;
	}
	double after_rms = math::sqrt(after_sq / (double)inside_count);
	test::gt(before_rms, 0.01);
	test::lt(after_rms, before_rms * 0.7);

	// The bump moves down substantially toward the fitted plane.
	double drop = box.verts[center_vi].z - out.verts[center_vi].z;
	test::gt(drop, 0.03);
	test::gt(out.verts[center_vi].z, 0.5);

	kiln_sculpt_toolchain_helpers::assert_outside_radius_unchanged(&box, &out, at, radius);

	// `amount` caps the per-stroke normal correction.
	SculptBrushParams capped_p = kiln_sculpt_toolchain_helpers::make_brush(FLATTEN, at, radius, 0.01);
	PolyMesh capped = mesh::op_sculpt_brush(&box, capped_p)!!;
	defer capped.free();
	double capped_drop = box.verts[center_vi].z - capped.verts[center_vi].z;
	test::le(capped_drop, 0.01 + 1e-9);
	test::gt(capped_drop, 0.005);
}

fn void test_sculpt_toolchain_pinch_sharpens_radial_spread()
{
	PolyMesh box = kiln_sculpt_toolchain_helpers::make_dense_box(3);
	defer box.free();
	Vec3d at = { 0.0, 0.0, 0.5 };
	double radius = 0.25;
	double amount = 0.03;

	SculptBrushParams p = kiln_sculpt_toolchain_helpers::make_brush(PINCH, at, radius, amount);
	PolyMesh out = mesh::op_sculpt_brush(&box, p)!!;
	defer out.free();

	MeshInvariants inv = mesh::check_invariants(&out);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.genus, 0);

	double spread_before = 0.0;
	double spread_after = 0.0;
	sz moved = 0;
	foreach (i, orig : box.verts)
	{
		Vec3d rel = orig - at;
		if (rel.dot(rel) >= radius * radius) continue;
		double r_before = math::sqrt(rel.x * rel.x + rel.y * rel.y);
		Vec3d nrel = out.verts[i] - at;
		double r_after = math::sqrt(nrel.x * nrel.x + nrel.y * nrel.y);
		if (r_before <= 1e-6)
		{
			test::eq_approx(r_after, 0.0, delta: 1e-12);
			continue;
		}
		spread_before += r_before;
		spread_after += r_after;
		if (r_after < r_before - 1e-12) moved++;
		test::le(r_after, r_before + 1e-12);
		test::eq_approx(out.verts[i].z, orig.z, delta: 1e-12);
	}
	test::gt(moved, (sz)4);
	test::lt(spread_after, spread_before * 0.95);

	// Axial vertex at half-radius follows min(0.75 * r, amount) * falloff.
	sz mid_vi = kiln_sculpt_toolchain_helpers::find_closest_vertex(&box, { 0.125, 0.0, 0.5 });
	double w_mid = mesh::sculpt_falloff_value(SMOOTH, 0.125, radius);
	test::eq_approx(out.verts[mid_vi].x, 0.125 - amount * w_mid, delta: 1e-9);

	kiln_sculpt_toolchain_helpers::assert_outside_radius_unchanged(&box, &out, at, radius);

	// `dir` overrides the pinch axis: pinching toward a vertical Y axis leaves Y-offset vertices on the axis fixed.
	SculptBrushParams axis_p = kiln_sculpt_toolchain_helpers::make_brush(
		PINCH, at, radius, amount, SMOOTH, dir: { 0.0, 1.0, 0.0 });
	PolyMesh axis_out = mesh::op_sculpt_brush(&box, axis_p)!!;
	defer axis_out.free();
	test::eq(mesh::check_invariants(&axis_out).ok, true);
	sz y_vi = kiln_sculpt_toolchain_helpers::find_closest_vertex(&box, { 0.0, 0.125, 0.5 });
	test::eq_approx(axis_out.verts[y_vi].y, box.verts[y_vi].y, delta: 1e-12);
	test::eq_approx(axis_out.verts[y_vi].x, box.verts[y_vi].x, delta: 1e-12);
	test::eq_approx(axis_out.verts[mid_vi].x, 0.125 - amount * w_mid, delta: 1e-9);
}

fn void test_sculpt_toolchain_draw_normal_buildup_and_recess()
{
	PolyMesh box = kiln_sculpt_toolchain_helpers::make_dense_box(3);
	defer box.free();
	Vec3d at = { 0.0, 0.0, 0.5 };
	double radius = 0.25;
	double amount = 0.04;
	sz center_vi = kiln_sculpt_toolchain_helpers::find_closest_vertex(&box, at);
	sz mid_vi = kiln_sculpt_toolchain_helpers::find_closest_vertex(&box, { 0.125, 0.0, 0.5 });

	SculptBrushParams p = kiln_sculpt_toolchain_helpers::make_brush(DRAW, at, radius, amount);
	PolyMesh out = mesh::op_sculpt_brush(&box, p)!!;
	defer out.free();

	test::eq(mesh::check_invariants(&out).ok, true);
	Vec3d delta = out.verts[center_vi] - box.verts[center_vi];
	test::eq_approx(delta.z, amount, delta: 1e-9);
	test::eq_approx(delta.x, 0.0, delta: 1e-12);
	test::eq_approx(delta.y, 0.0, delta: 1e-12);
	double w_mid = mesh::sculpt_falloff_value(SMOOTH, 0.125, radius);
	test::eq_approx(out.verts[mid_vi].z - box.verts[mid_vi].z, amount * w_mid, delta: 1e-9);
	kiln_sculpt_toolchain_helpers::assert_outside_radius_unchanged(&box, &out, at, radius);

	// Reversing `dir` carves inward along the same vertex normals.
	SculptBrushParams recess_p = kiln_sculpt_toolchain_helpers::make_brush(
		DRAW, at, radius, amount, SMOOTH, dir: { 0.0, 0.0, -1.0 });
	PolyMesh recessed = mesh::op_sculpt_brush(&box, recess_p)!!;
	defer recessed.free();
	test::eq(mesh::check_invariants(&recessed).ok, true);
	Vec3d rdelta = recessed.verts[center_vi] - box.verts[center_vi];
	test::eq_approx(rdelta.z, -amount, delta: 1e-9);
	test::eq_approx(rdelta.x, 0.0, delta: 1e-12);
	test::eq_approx(rdelta.y, 0.0, delta: 1e-12);
	test::eq_approx(recessed.verts[mid_vi].z - box.verts[mid_vi].z, -(out.verts[mid_vi].z - box.verts[mid_vi].z), delta: 1e-9);
	kiln_sculpt_toolchain_helpers::assert_outside_radius_unchanged(&box, &recessed, at, radius);
}

fn void test_sculpt_toolchain_scrape_only_lowers_high_points()
{
	PolyMesh box = kiln_sculpt_toolchain_helpers::make_dense_box(3);
	defer box.free();
	Vec3d at = { 0.0, 0.0, 0.5 };
	double radius = 0.25;
	double amount = 0.02;
	sz center_vi = kiln_sculpt_toolchain_helpers::find_closest_vertex(&box, at);
	sz low_vi = kiln_sculpt_toolchain_helpers::find_closest_vertex(&box, { 0.125, 0.0, 0.5 });
	box.verts[center_vi].z = 0.56;

	SculptBrushParams p = kiln_sculpt_toolchain_helpers::make_brush(SCRAPE, at, radius, amount);
	PolyMesh out = mesh::op_sculpt_brush(&box, p)!!;
	defer out.free();

	MeshInvariants inv = mesh::check_invariants(&out);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.genus, 0);

	double drop = box.verts[center_vi].z - out.verts[center_vi].z;
	test::gt(drop, 0.01);
	test::le(drop, amount + 1e-9);

	// Vertices below the fitted average plane (including the low rim) are untouched.
	test::eq_approx(out.verts[low_vi].z, box.verts[low_vi].z, delta: 1e-12);
	test::eq_approx(out.verts[low_vi].x, box.verts[low_vi].x, delta: 1e-12);
	test::eq_approx(out.verts[low_vi].y, box.verts[low_vi].y, delta: 1e-12);

	foreach (i, orig : box.verts)
	{
		Vec3d delta = out.verts[i] - orig;
		test::le(delta.z, 1e-12);
		test::eq_approx(delta.x, 0.0, delta: 1e-9);
		test::eq_approx(delta.y, 0.0, delta: 1e-9);
	}
	kiln_sculpt_toolchain_helpers::assert_outside_radius_unchanged(&box, &out, at, radius);
}

fn void test_sculpt_toolchain_mirror_x_symmetry()
{
	SculptBrushKind[5] kinds = { CLAY, FLATTEN, PINCH, DRAW, SCRAPE };
	Vec3d at = { 0.25, 0.0, 0.5 };
	double radius = 0.30;
	double amount = 0.025;

	foreach (k : kinds)
	{
		PolyMesh box = kiln_sculpt_toolchain_helpers::make_dense_box(3);
		defer box.free();
		sz right_vi = kiln_sculpt_toolchain_helpers::find_closest_vertex(&box, { 0.25, 0.0, 0.5 });
		sz left_vi = kiln_sculpt_toolchain_helpers::find_closest_vertex(&box, { -0.25, 0.0, 0.5 });
		box.verts[right_vi].z = 0.55;
		box.verts[left_vi].z = 0.55;

		SculptBrushParams p = kiln_sculpt_toolchain_helpers::make_brush(
			k, at, radius, amount, mirror_x: true);
		PolyMesh out = mesh::op_sculpt_brush(&box, p)!!;
		defer out.free();

		MeshInvariants inv = mesh::check_invariants(&out);
		test::eq(inv.ok, true);
		test::eq(inv.watertight, true);
		test::lt(kiln_sculpt_toolchain_helpers::max_mirror_error(&out), 1e-10);
		foreach (i, orig : box.verts)
		{
			if (math::abs(orig.x) <= 1e-12) test::eq(out.verts[i].x, 0.0);
		}
	}

	// Recessed DRAW mirrors and stays watertight.
	PolyMesh box2 = kiln_sculpt_toolchain_helpers::make_dense_box(3);
	defer box2.free();
	SculptBrushParams rec_p = kiln_sculpt_toolchain_helpers::make_brush(
		DRAW, at, radius, amount, SMOOTH, dir: { 0.0, 0.0, -1.0 }, mirror_x: true);
	PolyMesh rec = mesh::op_sculpt_brush(&box2, rec_p)!!;
	defer rec.free();
	test::eq(mesh::check_invariants(&rec).ok, true);
	test::lt(kiln_sculpt_toolchain_helpers::max_mirror_error(&rec), 1e-10);
	sz br = kiln_sculpt_toolchain_helpers::find_closest_vertex(&box2, { 0.25, 0.0, 0.5 });
	sz bl = kiln_sculpt_toolchain_helpers::find_closest_vertex(&box2, { -0.25, 0.0, 0.5 });
	test::lt(rec.verts[br].z - box2.verts[br].z, -0.01);
	test::lt(rec.verts[bl].z - box2.verts[bl].z, -0.01);
	test::eq_approx(rec.verts[bl].z, rec.verts[br].z, delta: 1e-9);

	// Centerline brush (at.x == 0) stays symmetric and pins seam vertices.
	PolyMesh box3 = kiln_sculpt_toolchain_helpers::make_dense_box(2);
	defer box3.free();
	SculptBrushParams center_p = kiln_sculpt_toolchain_helpers::make_brush(
		PINCH, { 0.0, 0.0, 0.5 }, 0.35, 0.02, mirror_x: true);
	PolyMesh centered = mesh::op_sculpt_brush(&box3, center_p)!!;
	defer centered.free();
	test::eq(mesh::check_invariants(&centered).ok, true);
	test::lt(kiln_sculpt_toolchain_helpers::max_mirror_error(&centered), 1e-10);
	foreach (i, orig : box3.verts)
	{
		if (math::abs(orig.x) <= 1e-12) test::eq(centered.verts[i].x, 0.0);
	}
}

fn void test_sculpt_toolchain_face_selector_filter()
{
	SculptBrushKind[5] kinds = { CLAY, FLATTEN, PINCH, DRAW, SCRAPE };
	foreach (k : kinds)
	{
		PolyMesh box = kiln_sculpt_toolchain_helpers::make_dense_box(2);
		defer box.free();
		mesh::op_set_faces_tag(&box, { .kind = FRONT }, "front");
		FaceSelector sel = mesh::make_tag_selector("front")!!;
		sz bump_vi = kiln_sculpt_toolchain_helpers::find_closest_vertex(&box, { 0.0, 0.0, 0.5 });
		box.verts[bump_vi].z = 0.55;

		SculptBrushParams p = kiln_sculpt_toolchain_helpers::make_brush(
			k, { 0.0, 0.0, 0.5 }, 1.1, 0.02, faces: sel);
		PolyMesh out = mesh::op_sculpt_brush(&box, p)!!;
		defer out.free();
		test::eq(mesh::check_invariants(&out).ok, true);

		foreach (i, orig : box.verts)
		{
			if (orig.z < 0.0 || (math::abs(orig.x) > 0.499999 && orig.z < 0.499999))
			{
				Vec3d delta = out.verts[i] - orig;
				test::eq_approx(delta.x, 0.0, delta: 1e-15);
				test::eq_approx(delta.y, 0.0, delta: 1e-15);
				test::eq_approx(delta.z, 0.0, delta: 1e-15);
			}
		}

		sz moved = 0;
		foreach (i, orig : box.verts)
		{
			if (orig.z < 0.49) continue;
			Vec3d delta = out.verts[i] - orig;
			if (delta.dot(delta) > 1e-12) moved++;
		}
		test::gt(moved, (sz)0);
	}

	// A selector that matches no faces returns the mesh unchanged.
	PolyMesh box2 = kiln_sculpt_toolchain_helpers::make_dense_box(1);
	defer box2.free();
	SculptBrushParams empty_sel_p = kiln_sculpt_toolchain_helpers::make_brush(
		CLAY, { 0.0, 0.0, 0.5 }, 0.75, 0.02, faces: mesh::make_tag_selector("missing")!!);
	PolyMesh unchanged = mesh::op_sculpt_brush(&box2, empty_sel_p)!!;
	defer unchanged.free();
	foreach (i, orig : box2.verts)
	{
		Vec3d delta = unchanged.verts[i] - orig;
		test::eq_approx(delta.x, 0.0, delta: 1e-15);
		test::eq_approx(delta.y, 0.0, delta: 1e-15);
		test::eq_approx(delta.z, 0.0, delta: 1e-15);
	}
}

fn void test_sculpt_toolchain_preserves_attributes()
{
	SculptBrushKind[5] kinds = { CLAY, FLATTEN, PINCH, DRAW, SCRAPE };
	foreach (k : kinds)
	{
		PolyMesh box = kiln_sculpt_toolchain_helpers::make_dense_box(2);
		defer box.free();
		mesh::op_uv_project(&box, BOX)!!;
		box.smooth_shading = true;
		box.smooth_angle_deg = 47.5f;
		box.pivot = { 0.1, -0.2, 0.3 };
		box.collider = ColliderMode.SPHERE;
		box.extras.set("role", `"head"`);
		box.set_material(3);
		mesh::op_set_faces_tag(&box, { .kind = FRONT }, "front");
		sz bump_vi = kiln_sculpt_toolchain_helpers::find_closest_vertex(&box, { 0.0, 0.0, 0.5 });
		box.verts[bump_vi].z = 0.54;

		sz nv = box.verts.len();
		sz nf = box.faces.len();
		sz nfv = box.face_verts.len();
		sz nuv = box.uvs.len();
		test::gt(nuv, (sz)0);

		SculptBrushParams p = kiln_sculpt_toolchain_helpers::make_brush(
			k, { 0.0, 0.0, 0.5 }, 0.35, 0.02, mirror_x: true);
		PolyMesh out = mesh::op_sculpt_brush(&box, p)!!;
		defer out.free();

		test::eq(out.verts.len(), nv);
		test::eq(out.faces.len(), nf);
		test::eq(out.face_verts.len(), nfv);
		test::eq(out.uvs.len(), nuv);
		test::eq(kiln_sculpt_toolchain_helpers::all_faces_quads(&out), true);

		MeshInvariants inv = mesh::check_invariants(&out);
		test::eq(inv.ok, true);
		test::eq(inv.watertight, true);
		test::eq(inv.consistent_winding, true);
		test::eq(inv.genus, 0);

		foreach (f : out.faces)
		{
			test::eq(f.material, (MatId)3);
			test::eq(f.count, 4);
		}
		foreach (i, uv : box.uvs)
		{
			test::eq_approx((double)out.uvs[i].x, (double)uv.x, delta: 1e-12);
			test::eq_approx((double)out.uvs[i].y, (double)uv.y, delta: 1e-12);
		}

		test::eq(out.smooth_shading, true);
		test::eq_approx((double)out.smooth_angle_deg, 47.5, delta: 1e-4);
		test::eq_approx(out.pivot.x, 0.1, delta: 1e-12);
		test::eq_approx(out.pivot.y, -0.2, delta: 1e-12);
		test::eq_approx(out.pivot.z, 0.3, delta: 1e-12);
		test::eq(out.collider, ColliderMode.SPHERE);
		test::ne(out.find_region("front"), (RegionId)0);
		test::eq(out.extras.entries.len(), (sz)1);
		test::eq(out.extras.entries[0].key, "role");
		test::eq(out.extras.entries[0].json_val, `"head"`);
	}
}

fn void test_sculpt_toolchain_subdivs_path()
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();
	mesh::op_uv_project(&box, BOX)!!;
	box.set_material(2);
	box.collider = ColliderMode.BOX;
	box.pivot = { 0.0, 0.1, 0.0 };
	mesh::op_set_faces_tag(&box, { .kind = FRONT }, "front");

	for (int s = 0; s <= 3; s++)
	{
		SculptBrushParams p = kiln_sculpt_toolchain_helpers::make_brush(
			CLAY, { 0.0, 0.0, 0.5 }, 0.25, 0.02, subdivs: s);
		PolyMesh out = mesh::op_sculpt_brush(&box, p)!!;
		defer out.free();

		sz expected_faces = 6 * ((sz)1 << (2 * s));
		test::eq(out.faces.len(), expected_faces);
		test::eq(kiln_sculpt_toolchain_helpers::all_faces_quads(&out), true);
		test::eq(out.uvs.len(), out.face_verts.len());
		test::eq(out.faces[0].material, (MatId)2);
		test::eq(out.collider, ColliderMode.BOX);
		test::ne(out.find_region("front"), (RegionId)0);

		MeshInvariants inv = mesh::check_invariants(&out);
		test::eq(inv.ok, true);
		test::eq(inv.watertight, true);
		test::eq(inv.genus, 0);

		if (s > 0)
		{
			sz center_vi = kiln_sculpt_toolchain_helpers::find_closest_vertex(&out, { 0.0, 0.0, 0.5 });
			test::gt(out.verts[center_vi].z, 0.505);
		}
	}

	SculptBrushParams too_many = kiln_sculpt_toolchain_helpers::make_brush(
		CLAY, { 0.0, 0.0, 0.5 }, 0.25, 0.02, subdivs: 4);
	test::@error(mesh::op_sculpt_brush(&box, too_many), mesh::INVALID_SCULPT_ARGS);
}

fn void test_sculpt_toolchain_invalid_args()
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();

	// Default parameters are valid and preserve the mesh.
	PolyMesh defaults = mesh::op_sculpt_brush(&box, mesh::default_sculpt_brush_params())!!;
	defer defaults.free();
	test::eq(mesh::check_invariants(&defaults).ok, true);
	test::eq(defaults.verts.len(), box.verts.len());

	SculptBrushParams base = mesh::default_sculpt_brush_params();
	base.at = { 0.0, 0.0, 0.5 };
	base.radius = 0.3;
	base.amount = 0.02;

	test::@error(mesh::op_sculpt_brush(&box, { ...base, .radius = 0.0 }), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_sculpt_brush(&box, { ...base, .radius = -0.1 }), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_sculpt_brush(&box, { ...base, .radius = double::nan }), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_sculpt_brush(&box, { ...base, .radius = double::inf }), mesh::INVALID_SCULPT_ARGS);

	test::@error(mesh::op_sculpt_brush(&box, { ...base, .amount = 0.0 }), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_sculpt_brush(&box, { ...base, .amount = -0.01 }), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_sculpt_brush(&box, { ...base, .amount = double::nan }), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_sculpt_brush(&box, { ...base, .amount = double::inf }), mesh::INVALID_SCULPT_ARGS);

	test::@error(mesh::op_sculpt_brush(&box, { ...base, .at = { double::nan, 0.0, 0.0 } }), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_sculpt_brush(&box, { ...base, .at = { 0.0, double::inf, 0.0 } }), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_sculpt_brush(&box, { ...base, .dir = { 0.0, 0.0, double::nan } }), mesh::INVALID_SCULPT_ARGS);

	test::@error(mesh::op_sculpt_brush(&box, { ...base, .subdivs = -1 }), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_sculpt_brush(&box, { ...base, .subdivs = 4 }), mesh::INVALID_SCULPT_ARGS);
	test::@error(
		mesh::op_sculpt_brush(&box, { ...base, .falloff = kiln_sculpt_toolchain_helpers::forged_falloff(7) }),
		mesh::INVALID_SCULPT_ARGS);
	test::@error(
		mesh::op_sculpt_brush(&box, { ...base, .kind = kiln_sculpt_toolchain_helpers::forged_brush_kind(7) }),
		mesh::INVALID_SCULPT_ARGS);
}

fn void test_sculpt_toolchain_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		PolyMesh box = kiln_sculpt_toolchain_helpers::make_dense_box(2, &tracker);
		defer box.free();
		box.set_material(1);
		mesh::op_uv_project(&box, BOX)!!;
		mesh::op_set_faces_tag(&box, { .kind = FRONT }, "front");
		FaceSelector sel = mesh::make_tag_selector("front")!!;

		SculptBrushKind[5] kinds = { CLAY, FLATTEN, PINCH, DRAW, SCRAPE };
		foreach (k : kinds)
		{
			{
				SculptBrushParams p = kiln_sculpt_toolchain_helpers::make_brush(
					k, { 0.15, 0.0, 0.5 }, 0.3, 0.02, mirror_x: true, faces: sel);
				PolyMesh out = mesh::op_sculpt_brush(&box, p, &tracker)!!;
				defer out.free();

				SculptBrushParams fine_p = { ...p, .subdivs = 1 };
				PolyMesh fine = mesh::op_sculpt_brush(&box, fine_p, &tracker)!!;
				defer fine.free();

				SculptBrushParams bad_p = { ...p, .radius = 0.0 };
				test::@error(mesh::op_sculpt_brush(&box, bad_p, &tracker), mesh::INVALID_SCULPT_ARGS);
			}
		}
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}
