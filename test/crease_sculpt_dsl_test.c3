<*
 Test helpers for `.kiln` `crease()` and `sculpt_brush()` DSL integration tests.
*>
module kiln_crease_sculpt_dsl_helpers;

import std::collections::set;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

<*
 Find the vertex index closest to `target`.

 @param [&in] m : "Mesh to search"
 @param target : "Target point in Y-up meters"

 @return "Closest vertex index"
*>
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

<*
 Assert that `m` stores exactly `expected_count` nonzero crease entries all equal to
 `expected_weight`, and that each stored entry lies on an edge of `m`.

 @param [&in] m : "Mesh to inspect"
 @param expected_weight : "Expected weight for every stored entry"
 @param expected_count : "Expected number of stored entries"
*>
fn void assert_mesh_edge_creases(PolyMesh* m, double expected_weight, sz expected_count) => @pool()
{
	test::eq(m.edge_crease_count(), expected_count);
	HashSet {ulong} seen;
	seen.tinit(expected_count * 2 + 4);
	sz marked = 0;
	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		uint[] loop = m.face_indices(fi);
		for (sz k = 0; k < loop.len; k++)
		{
			uint a = loop[k];
			uint b = loop[(k + 1) % loop.len];
			uint lo = a < b ? a : b;
			uint hi = a < b ? b : a;
			ulong key = ((ulong)lo << 32) | (ulong)hi;
			if (!seen.add(key)) continue;
			double w = m.edge_crease(a, b);
			if (w <= 0.0) continue;
			test::eq_approx(w, expected_weight, delta: 1e-12);
			marked++;
		}
	}
	test::eq(marked, expected_count);
}

<*
 Assert every edge of the face whose outward normal best matches `facing_dir` has crease weight
 `expected_weight`.

 @param [&in] m : "Mesh to inspect"
 @param facing_dir : "Approximate outward normal direction of the target face"
 @param expected_weight : "Expected crease weight"
*>
fn void assert_face_loop_crease(PolyMesh* m, Vec3d facing_dir, double expected_weight)
{
	sz face_idx = -1;
	double best_dot = 0.9;
	for (sz i = 0; i < m.faces.len(); i++)
	{
		double d = m.face_normal(i).dot(facing_dir);
		if (d > best_dot)
		{
			best_dot = d;
			face_idx = i;
		}
	}
	test::ge(face_idx, (sz)0);
	if (face_idx < 0) return;
	uint[] loop = m.face_indices(face_idx);
	for (sz k = 0; k < loop.len; k++)
	{
		uint a = loop[k];
		uint b = loop[(k + 1) % loop.len];
		test::eq_approx(m.edge_crease(a, b), expected_weight, delta: 1e-12);
	}
}

<*
 Return the maximum distance between any vertex and the nearest vertex of its X-mirrored point.

 @param [&in] m : "Mesh to inspect"

 @return "Worst mirror mismatch in meters"
*>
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

<*
 Assert closed genus-0 all-quad topology with `expected_faces` faces.

 @param [&in] m : "Mesh to inspect"
 @param expected_faces : "Expected face count"
*>
fn void assert_watertight_quads(PolyMesh* m, sz expected_faces)
{
	MeshInvariants inv = mesh::check_invariants(m);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.genus, 0);
	test::eq(inv.faces, expected_faces);
	test::eq(inv.non_manifold_edges, (sz)0);
	foreach (f : m.faces) test::eq(f.count, (sz)4);
}

<*
 End-to-end tests for the `.kiln` `crease()` and `sculpt_brush()` operators.
*>
module kiln_crease_sculpt_dsl_test @test;

import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln_crease_sculpt_dsl_helpers;

fn void test_crease_sculpt_crease_operator_and_subsurf()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`creased = box(1) | crease(sharp, 0.75)
top_creased = box(1) | crease(sharp, 0.5, faces=top)
front_region = box(1) | tag("front_face", faces=front) | crease(edge=all, w=0.4, tag="front_face")
vertical_only = box(1) | crease(edges=vertical, weight=0.6)
cleared = box(1) | crease(sharp, 0.75) | crease(sharp, 0)
aliased = box(1) | crease(edges=sharp, weight=0.25, sel=top)
direct = crease(box(1), sharp(deg=45), 0.5)
defaulted = box(1) | crease()

smoothed = box(1) | subsurf(2, false)
sub_partial = box(1) | crease(sharp, 0.75) | subsurf(2, false)
sub_full = box(1) | crease(sharp, 1.0) | subsurf(2, false)
sub_cleared = box(1) | crease(sharp, 0.75) | crease(sharp, 0) | subsurf(2, false)
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "crease script failed: %s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	ScenePart* creased = ev.scene.find_part("creased")!!;
	test::eq(creased.mesh.edge_crease_count(), (sz)12);
	kiln_crease_sculpt_dsl_helpers::assert_mesh_edge_creases(&creased.mesh, 0.75, 12);

	ScenePart* top_creased = ev.scene.find_part("top_creased")!!;
	test::eq(top_creased.mesh.edge_crease_count(), (sz)4);
	kiln_crease_sculpt_dsl_helpers::assert_face_loop_crease(&top_creased.mesh, { 0.0, 1.0, 0.0 }, 0.5);
	kiln_crease_sculpt_dsl_helpers::assert_face_loop_crease(&top_creased.mesh, { 0.0, -1.0, 0.0 }, 0.0);

	ScenePart* front_region = ev.scene.find_part("front_region")!!;
	test::eq(front_region.mesh.edge_crease_count(), (sz)4);
	kiln_crease_sculpt_dsl_helpers::assert_face_loop_crease(&front_region.mesh, { 0.0, 0.0, 1.0 }, 0.4);
	kiln_crease_sculpt_dsl_helpers::assert_face_loop_crease(&front_region.mesh, { 0.0, 0.0, -1.0 }, 0.0);

	ScenePart* vertical_only = ev.scene.find_part("vertical_only")!!;
	test::eq(vertical_only.mesh.edge_crease_count(), (sz)4);
	kiln_crease_sculpt_dsl_helpers::assert_mesh_edge_creases(&vertical_only.mesh, 0.6, 4);

	ScenePart* cleared = ev.scene.find_part("cleared")!!;
	test::eq(cleared.mesh.edge_crease_count(), (sz)0);

	ScenePart* aliased = ev.scene.find_part("aliased")!!;
	test::eq(aliased.mesh.edge_crease_count(), (sz)4);
	kiln_crease_sculpt_dsl_helpers::assert_face_loop_crease(&aliased.mesh, { 0.0, 1.0, 0.0 }, 0.25);
	kiln_crease_sculpt_dsl_helpers::assert_face_loop_crease(&aliased.mesh, { 0.0, -1.0, 0.0 }, 0.0);

	ScenePart* direct = ev.scene.find_part("direct")!!;
	test::eq(direct.mesh.edge_crease_count(), (sz)12);
	kiln_crease_sculpt_dsl_helpers::assert_mesh_edge_creases(&direct.mesh, 0.5, 12);

	ScenePart* defaulted = ev.scene.find_part("defaulted")!!;
	test::eq(defaulted.mesh.edge_crease_count(), (sz)12);
	kiln_crease_sculpt_dsl_helpers::assert_mesh_edge_creases(&defaulted.mesh, 1.0, 12);

	ScenePart* smoothed = ev.scene.find_part("smoothed")!!;
	ScenePart* sub_partial = ev.scene.find_part("sub_partial")!!;
	ScenePart* sub_full = ev.scene.find_part("sub_full")!!;
	ScenePart* sub_cleared = ev.scene.find_part("sub_cleared")!!;
	MeshInvariants inv_smooth = mesh::check_invariants(&smoothed.mesh);
	MeshInvariants inv_partial = mesh::check_invariants(&sub_partial.mesh);
	MeshInvariants inv_full = mesh::check_invariants(&sub_full.mesh);
	test::eq(inv_smooth.ok, true);
	test::eq(inv_partial.ok, true);
	test::eq(inv_full.ok, true);

	// Crisper crease weights keep more of the cube's full extent and volume.
	test::gt(inv_partial.bounds.size().x, inv_smooth.bounds.size().x + 0.01);
	test::gt(inv_full.bounds.size().x, inv_partial.bounds.size().x + 0.01);
	test::gt(inv_full.volume, inv_partial.volume);
	test::gt(inv_partial.volume, inv_smooth.volume);
	test::eq_approx(inv_full.volume, 1.0, delta: 1e-9);

	// Weight 0 clears existing creases and matches smooth Catmull-Clark.
	test::lt(sub_cleared.mesh.edge_crease_count(), (sz)1);
	test::eq_approx(sub_cleared.mesh.aabb().size().x, smoothed.mesh.aabb().size().x, delta: 1e-12);
	test::eq_approx(mesh::check_invariants(&sub_cleared.mesh).volume, inv_smooth.volume, delta: 1e-12);

	// Explicit weights propagate onto child edges through Catmull-Clark passes.
	test::eq(smoothed.mesh.edge_crease_count(), (sz)0);
	test::eq(sub_cleared.mesh.edge_crease_count(), (sz)0);
	kiln_crease_sculpt_dsl_helpers::assert_mesh_edge_creases(&sub_partial.mesh, 0.75, 48);
	kiln_crease_sculpt_dsl_helpers::assert_mesh_edge_creases(&sub_full.mesh, 1.0, 48);

	String modeling_spec = lang::get_spec("modeling");
	String deform_spec = lang::get_spec("deform");
	test::eq(modeling_spec.contains("crease("), true);
	test::eq(deform_spec.contains("sculpt_brush("), true);
}

fn void test_crease_sculpt_crease_library_helper()
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();
	EdgeSelector sharp = mesh::parse_edge_selector("sharp")!!;

	sz applied = mesh::op_crease_edges(&box, sharp, { .kind = ALL }, 0.5);
	test::eq(applied, (sz)12);
	test::eq(box.edge_crease_count(), (sz)12);
	kiln_crease_sculpt_dsl_helpers::assert_mesh_edge_creases(&box, 0.5, 12);

	sz top_applied = mesh::op_crease_edges(&box, sharp, { .kind = TOP }, 0.25);
	test::eq(top_applied, (sz)4);
	test::eq(box.edge_crease_count(), (sz)12);
	kiln_crease_sculpt_dsl_helpers::assert_face_loop_crease(&box, { 0.0, 1.0, 0.0 }, 0.25);
	kiln_crease_sculpt_dsl_helpers::assert_face_loop_crease(&box, { 0.0, -1.0, 0.0 }, 0.5);

	sz cleared = mesh::op_crease_edges(&box, sharp, { .kind = TOP }, 0.0);
	test::eq(cleared, (sz)4);
	test::eq(box.edge_crease_count(), (sz)8);
	kiln_crease_sculpt_dsl_helpers::assert_face_loop_crease(&box, { 0.0, 1.0, 0.0 }, 0.0);
	kiln_crease_sculpt_dsl_helpers::assert_face_loop_crease(&box, { 0.0, -1.0, 0.0 }, 0.5);

	sz none = mesh::op_crease_edges(&box, { .kind = ALL }, mesh::make_tag_selector("missing")!!, 0.75);
	test::eq(none, (sz)0);
	test::eq(box.edge_crease_count(), (sz)8);

	sz all_cleared = mesh::op_crease_edges(&box, sharp, { .kind = ALL }, 0.0);
	test::eq(all_cleared, (sz)12);
	test::eq(box.edge_crease_count(), (sz)0);
}

fn void test_crease_sculpt_brush_kinds_falloff_dir_and_mirror()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`flat = box(1) | subdivide(2)
clay_part = box(1) | subdivide(2) | sculpt_brush("clay", at=(0,0,0.5), amount=0.03, radius=0.5)
clay_ident = box(1) | subdivide(2) | sculpt_brush(clay, at=(0,0,0.5), amount=0.03, radius=0.5)
clay_carve = box(1) | subdivide(2) | sculpt_brush(brush="clay", pos=(0,0,0.5), amp=0.03, r=0.5, axis=(0,0,-1))
draw_part = box(1) | subdivide(2) | sculpt_brush(draw, at=(0,0,0.5), amount=0.04, radius=0.5)
draw_recess = box(1) | subdivide(2) | sculpt_brush(mode=draw, at=(0,0,0.5), strength=0.04, radius=0.5, direction=(0,0,-1))
pinch_part = box(1) | subdivide(2) | sculpt_brush(pinch, at=(0,0,0.5), amount=0.04, radius=0.5)
bump = box(1) | subdivide(2) | sculpt_brush(draw, at=(0,0,0.5), amount=0.06, radius=0.5)
flatten_part = box(1) | subdivide(2)
  | sculpt_brush(draw, at=(0,0,0.5), amount=0.06, radius=0.5)
  | sculpt_brush(flatten, at=(0,0,0.5), amount=0.10, radius=0.5)
scrape_part = box(1) | subdivide(2)
  | sculpt_brush(draw, at=(0,0,0.5), amount=0.06, radius=0.5)
  | sculpt_brush(scrape, at=(0,0,0.5), amount=0.03, radius=0.5)

fall_smooth = box(1) | subdivide(2) | sculpt_brush(draw, at=(0,0,0.5), amount=0.04, radius=0.5, falloff="smooth")
fall_linear = box(1) | subdivide(2) | sculpt_brush(draw, at=(0,0,0.5), amount=0.04, radius=0.5, falloff="linear")
fall_sharp = box(1) | subdivide(2) | sculpt_brush(draw, at=(0,0,0.5), amount=0.04, radius=0.5, falloff="SHARP")
fall_spherical = box(1) | subdivide(2) | sculpt_brush(draw, at=(0,0,0.5), amount=0.04, radius=0.5, falloff="SPHERICAL")
pos_form = box(1) | subdivide(2) | sculpt_brush(draw, (0,0,0.5), 0.04, 0.25, (0,0,-1), linear, false, 0, front)

mirrored = box(1) | subdivide(2) | sculpt_brush(draw, at=(0.25,0,0.5), amount=0.03, radius=0.5, mirror_x=true)
unmirrored = box(1) | subdivide(2) | sculpt_brush(draw, at=(0.25,0,0.5), amount=0.03, radius=0.5)
alias_form = box(1) | subdivide(2) | sculpt_brush(clay, pos=(0,0,0.5), amp=0.03, r=0.5, mirror=false, subdivisions=0)
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "sculpt_brush script failed: %s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	ScenePart* flat = ev.scene.find_part("flat")!!;
	sz center_vi = kiln_crease_sculpt_dsl_helpers::find_closest_vertex(&flat.mesh, { 0.0, 0.0, 0.5 });
	sz mid_vi = kiln_crease_sculpt_dsl_helpers::find_closest_vertex(&flat.mesh, { 0.25, 0.0, 0.5 });
	double base_center_z = flat.mesh.verts[center_vi].z;
	test::eq_approx(base_center_z, 0.5, delta: 1e-12);

	ScenePart* clay = ev.scene.find_part("clay_part")!!;
	ScenePart* clay_ident = ev.scene.find_part("clay_ident")!!;
	ScenePart* clay_carve = ev.scene.find_part("clay_carve")!!;
	ScenePart* draw = ev.scene.find_part("draw_part")!!;
	ScenePart* draw_recess = ev.scene.find_part("draw_recess")!!;
	ScenePart* pinch = ev.scene.find_part("pinch_part")!!;
	ScenePart* bump = ev.scene.find_part("bump")!!;
	ScenePart* flatten = ev.scene.find_part("flatten_part")!!;
	ScenePart* scrape = ev.scene.find_part("scrape_part")!!;

	kiln_crease_sculpt_dsl_helpers::assert_watertight_quads(&flat.mesh, 96);
	kiln_crease_sculpt_dsl_helpers::assert_watertight_quads(&clay.mesh, 96);
	kiln_crease_sculpt_dsl_helpers::assert_watertight_quads(&clay_ident.mesh, 96);
	kiln_crease_sculpt_dsl_helpers::assert_watertight_quads(&clay_carve.mesh, 96);
	kiln_crease_sculpt_dsl_helpers::assert_watertight_quads(&draw.mesh, 96);
	kiln_crease_sculpt_dsl_helpers::assert_watertight_quads(&draw_recess.mesh, 96);
	kiln_crease_sculpt_dsl_helpers::assert_watertight_quads(&pinch.mesh, 96);
	kiln_crease_sculpt_dsl_helpers::assert_watertight_quads(&bump.mesh, 96);
	kiln_crease_sculpt_dsl_helpers::assert_watertight_quads(&flatten.mesh, 96);
	kiln_crease_sculpt_dsl_helpers::assert_watertight_quads(&scrape.mesh, 96);
	test::eq(clay.mesh.verts.len(), flat.mesh.verts.len());
	test::eq(draw.mesh.verts.len(), flat.mesh.verts.len());

	test::eq_approx(clay.mesh.verts[center_vi].z - base_center_z, 0.03, delta: 1e-9);
	test::eq_approx(clay.mesh.verts[center_vi].x, flat.mesh.verts[center_vi].x, delta: 1e-12);
	test::eq_approx(clay_ident.mesh.verts[center_vi].z - base_center_z, 0.03, delta: 1e-9);
	test::eq_approx(clay_carve.mesh.verts[center_vi].z - base_center_z, -0.03, delta: 1e-9);
	test::eq_approx(draw.mesh.verts[center_vi].z - base_center_z, 0.04, delta: 1e-9);
	test::eq_approx(draw_recess.mesh.verts[center_vi].z - base_center_z, -0.04, delta: 1e-9);

	// Pinch pulls the half-radius vertex tangentially toward the axis without changing Z.
	double pinch_mid_x = pinch.mesh.verts[mid_vi].x;
	test::eq_approx(pinch_mid_x, flat.mesh.verts[mid_vi].x - 0.04 * 0.5625, delta: 1e-9);
	test::eq_approx(pinch.mesh.verts[mid_vi].z, flat.mesh.verts[mid_vi].z, delta: 1e-12);

	// Flatten and scrape both lower the draw bump; scrape only removes high points.
	double bump_z = bump.mesh.verts[center_vi].z;
	test::eq_approx(bump_z, 0.56, delta: 1e-9);
	test::lt(flatten.mesh.verts[center_vi].z, bump_z - 0.01);
	test::gt(flatten.mesh.verts[center_vi].z, 0.5);
	test::lt(scrape.mesh.verts[center_vi].z, bump_z - 0.01);
	test::gt(scrape.mesh.verts[center_vi].z, 0.5);

	// Falloff strings shape the mid-radius displacement (t = 0.5).
	ScenePart* fall_smooth = ev.scene.find_part("fall_smooth")!!;
	ScenePart* fall_linear = ev.scene.find_part("fall_linear")!!;
	ScenePart* fall_sharp = ev.scene.find_part("fall_sharp")!!;
	ScenePart* fall_spherical = ev.scene.find_part("fall_spherical")!!;
	double dz_smooth = fall_smooth.mesh.verts[mid_vi].z - flat.mesh.verts[mid_vi].z;
	double dz_linear = fall_linear.mesh.verts[mid_vi].z - flat.mesh.verts[mid_vi].z;
	double dz_sharp = fall_sharp.mesh.verts[mid_vi].z - flat.mesh.verts[mid_vi].z;
	double dz_spherical = fall_spherical.mesh.verts[mid_vi].z - flat.mesh.verts[mid_vi].z;
	test::eq_approx(dz_smooth, 0.04 * 0.5625, delta: 1e-9);
	test::eq_approx(dz_linear, 0.04 * 0.5, delta: 1e-9);
	test::eq_approx(dz_sharp, 0.04 * 0.25, delta: 1e-9);
	test::eq_approx(dz_spherical, 0.04 * math::sqrt(0.75), delta: 1e-9);
	test::gt(dz_spherical, dz_smooth);
	test::gt(dz_smooth, dz_linear);
	test::gt(dz_linear, dz_sharp);

	// Fully positional call: (kind, at, amount, radius, dir, falloff, mirror_x, subdivs, faces).
	ScenePart* pos_form = ev.scene.find_part("pos_form")!!;
	test::eq_approx(pos_form.mesh.verts[center_vi].z - base_center_z, -0.04, delta: 1e-9);

	// Mirror symmetry and unmirrored locality.
	ScenePart* mirrored = ev.scene.find_part("mirrored")!!;
	ScenePart* unmirrored = ev.scene.find_part("unmirrored")!!;
	sz right_vi = kiln_crease_sculpt_dsl_helpers::find_closest_vertex(&flat.mesh, { 0.25, 0.0, 0.5 });
	sz left_vi = kiln_crease_sculpt_dsl_helpers::find_closest_vertex(&flat.mesh, { -0.25, 0.0, 0.5 });
	test::lt(kiln_crease_sculpt_dsl_helpers::max_mirror_error(&mirrored.mesh), 1e-9);
	foreach (i, orig : flat.mesh.verts)
	{
		if (math::abs(orig.x) <= 1e-7) test::eq(mirrored.mesh.verts[i].x, 0.0);
	}
	test::gt(mirrored.mesh.verts[right_vi].z - base_center_z, 0.02);
	test::gt(mirrored.mesh.verts[left_vi].z - base_center_z, 0.02);
	test::gt(unmirrored.mesh.verts[right_vi].z - base_center_z, 0.02);
	test::eq_approx(unmirrored.mesh.verts[left_vi].z, flat.mesh.verts[left_vi].z, delta: 1e-12);

	// Keyword aliases produce the same result as the canonical clay call.
	ScenePart* alias_form = ev.scene.find_part("alias_form")!!;
	test::eq_approx(alias_form.mesh.verts[center_vi].z, clay.mesh.verts[center_vi].z, delta: 1e-9);
}

fn void test_crease_sculpt_brush_filters_subdivs_and_metadata()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`material shell_mat = color("#8899aa")
flat2 = box(1) | subdivide(2)
filtered = box(1) | subdivide(2) | tag("front_panel", faces=front)
  | sculpt_brush(draw, at=(0,0,0), amount=0.02, radius=1.5, sel=by_tag("front_panel"))
tag_filtered = box(1) | subdivide(2) | tag("front_panel", faces=front)
  | sculpt_brush(draw, at=(0,0,0), amount=0.02, radius=1.5, tag="front_panel")
region_filtered = box(1) | subdivide(2) | tag("front_panel", faces=front)
  | sculpt_brush(draw, at=(0,0,0), amount=0.02, radius=1.5, region="front_panel")
subdivided = box(1) | sculpt_brush(draw, at=(0,0,0.5), amount=0.03, radius=0.25, subdivs=2)
meta = box(1)
  | subdivide(2)
  | tag("front_face", faces=front)
  | mat(shell_mat)
  | smooth(45)
  | extras(role="head", side=1)
  | collider(sphere)
  | sculpt_brush(clay, at=(0,0,0.5), amount=0.02, radius=0.25, mirror_x=true)
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "sculpt_brush filter/metadata script failed: %s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	ScenePart* flat2 = ev.scene.find_part("flat2")!!;
	ScenePart* filtered = ev.scene.find_part("filtered")!!;
	ScenePart* tag_filtered = ev.scene.find_part("tag_filtered")!!;
	ScenePart* region_filtered = ev.scene.find_part("region_filtered")!!;

	PolyMesh*[3] filtered_meshes = { &filtered.mesh, &tag_filtered.mesh, &region_filtered.mesh };
	foreach (m : filtered_meshes)
	{
		kiln_crease_sculpt_dsl_helpers::assert_watertight_quads(m, 96);
		sz moved_front = 0;
		foreach (i, orig : flat2.mesh.verts)
		{
			Vec3d delta = m.verts[i] - orig;
			if (orig.z < 0.49)
			{
				test::eq_approx(delta.x, 0.0, delta: 1e-12);
				test::eq_approx(delta.y, 0.0, delta: 1e-12);
				test::eq_approx(delta.z, 0.0, delta: 1e-12);
			}
			else if (delta.dot(delta) > 1e-12)
			{
				moved_front++;
			}
		}
		test::gt(moved_front, (sz)0);
	}
	for (sz i = 0; i < flat2.mesh.verts.len(); i++)
	{
		test::eq_approx(tag_filtered.mesh.verts[i].z, filtered.mesh.verts[i].z, delta: 1e-12);
		test::eq_approx(region_filtered.mesh.verts[i].z, filtered.mesh.verts[i].z, delta: 1e-12);
	}

	// Subdivision happens before sculpting and preserves watertight all-quad topology.
	ScenePart* subdivided = ev.scene.find_part("subdivided")!!;
	kiln_crease_sculpt_dsl_helpers::assert_watertight_quads(&subdivided.mesh, 96);
	sz sub_center = kiln_crease_sculpt_dsl_helpers::find_closest_vertex(&subdivided.mesh, { 0.0, 0.0, 0.5 });
	test::gt(subdivided.mesh.verts[sub_center].z, 0.51);

	// Material, region tags, shading, extras, and collider survive sculpting.
	ScenePart* meta = ev.scene.find_part("meta")!!;
	kiln_crease_sculpt_dsl_helpers::assert_watertight_quads(&meta.mesh, 96);
	MatId mat_id = ev.scene.find_material("shell_mat")!!;
	RegionId front_rid = meta.mesh.find_region("front_face");
	test::ne(front_rid, (RegionId)0);
	sz tagged_faces = 0;
	foreach (f : meta.mesh.faces)
	{
		test::eq(f.material, mat_id);
		if (f.region_id == front_rid) tagged_faces++;
	}
	test::gt(tagged_faces, (sz)0);
	test::eq(meta.mesh.smooth_shading, true);
	test::eq_approx((double)meta.mesh.smooth_angle_deg, 45.0, delta: 1e-4);
	test::eq(meta.mesh.collider, ColliderMode.SPHERE);
	bool saw_role = false;
	bool saw_side = false;
	foreach (e : meta.mesh.extras.entries)
	{
		if (e.key == "role")
		{
			saw_role = true;
			test::eq(e.json_val, "\"head\"");
		}
		if (e.key == "side")
		{
			saw_side = true;
			test::eq(e.json_val, "1");
		}
	}
	test::eq(saw_role, true);
	test::eq(saw_side, true);
}

fn void test_crease_sculpt_operator_errors_and_rollback()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult base = ev.eval(`body = box(1) | crease(sharp, 0.75)`);
	defer base.free();
	test::eq(base.ok, true);
	test::eq(ev.scene.parts.len(), (sz)1);

	// A failed transaction leaves existing scene parts untouched and adds nothing.
	EvalResult bad_tx = ev.eval(
`body = body | crease(sharp, 0.0) | crease(sharp, 2.0)
new_part = box(1) | sculpt_brush(draw, at=(0,0,0.5), radius=0)
`);
	defer bad_tx.free();
	test::eq(bad_tx.ok, false);
	test::gt(bad_tx.error.len, (sz)0);
	test::eq(ev.scene.parts.len(), (sz)1);
	test::@error(ev.scene.find_part("new_part"), mesh::PART_NOT_FOUND);
	ScenePart* body = ev.scene.find_part("body")!!;
	kiln_crease_sculpt_dsl_helpers::assert_mesh_edge_creases(&body.mesh, 0.75, 12);

	String[*] bad_cases = {
		`bad = box(1) | crease(sharp, 1.5)`,
		`bad = box(1) | crease(sharp, -0.1)`,
		`bad = box(1) | crease(sharp, weight="heavy")`,
		`bad = box(1) | crease(bogus_selector, 0.5)`,
		`bad = box(1) | crease(sharp, 0.5, bogus=1)`,
		`bad = box(1) | sculpt_brush(bogus, at=(0,0,0.5))`,
		`bad = box(1) | sculpt_brush(kind="cube", at=(0,0,0.5))`,
		`bad = box(1) | sculpt_brush(at=(0,0,0.5))`,
		`bad = box(1) | sculpt_brush(draw, amount=0.02)`,
		`bad = box(1) | sculpt_brush(draw, at=(0,0,0.5), falloff="gaussian")`,
		`bad = box(1) | sculpt_brush(draw, at=(0,0,0.5), radius=0)`,
		`bad = box(1) | sculpt_brush(draw, at=(0,0,0.5), radius=-0.1)`,
		`bad = box(1) | sculpt_brush(draw, at=(0,0,0.5), amount=0)`,
		`bad = box(1) | sculpt_brush(draw, at=(0,0,0.5), amount=-0.01)`,
		`bad = box(1) | sculpt_brush(draw, at=(0,0,0.5), subdivs=-1)`,
		`bad = box(1) | sculpt_brush(draw, at=(0,0,0.5), subdivs=4)`,
		`bad = box(1) | sculpt_brush(draw, at=(0,0,0.5), subdivs=1.5)`,
		`bad = box(1) | sculpt_brush(draw, at=(0,0,0.5), bogus=1)`,
	};
	foreach (bad : bad_cases)
	{
		EvalResult br = ev.eval(bad);
		test::eq(br.ok, false);
		test::gt(br.error.len, (sz)0);
		br.free();
	}
	test::eq(ev.scene.parts.len(), (sz)1);

	EvalResult r_weight = ev.eval(`bad = box(1) | crease(sharp, 1.5)`);
	test::eq(r_weight.ok, false);
	test::eq(r_weight.error.contains("weight in [0, 1]"), true);
	r_weight.free();

	EvalResult r_kind = ev.eval(`bad = box(1) | sculpt_brush(bogus, at=(0,0,0.5))`);
	test::eq(r_kind.ok, false);
	test::eq(r_kind.error.contains("clay, flatten, pinch, draw, scrape"), true);
	r_kind.free();

	EvalResult r_falloff = ev.eval(`bad = box(1) | sculpt_brush(draw, at=(0,0,0.5), falloff="gaussian")`);
	test::eq(r_falloff.ok, false);
	test::eq(r_falloff.error.contains("smooth, linear, sharp, spherical"), true);
	r_falloff.free();

	EvalResult r_subdivs = ev.eval(`bad = box(1) | sculpt_brush(draw, at=(0,0,0.5), subdivs=4)`);
	test::eq(r_subdivs.ok, false);
	test::eq(r_subdivs.error.contains("subdivs in 0..3"), true);
	r_subdivs.free();

	EvalResult r_radius = ev.eval(`bad = box(1) | sculpt_brush(draw, at=(0,0,0.5), radius=0)`);
	test::eq(r_radius.ok, false);
	test::eq(r_radius.error.contains("radius > 0"), true);
	r_radius.free();
}

fn void test_crease_sculpt_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
`material m = color("#8899aa")
creased = box(1) | crease(sharp, 0.5) | subsurf(1, false)
brushed = box(1) | subdivide(2) | tag("front_panel", faces=front)
  | sculpt_brush("clay", at=(0,0,0.5), amount=0.02, radius=0.3, mirror_x=true, faces=by_tag("front_panel"))
refined = box(1) | sculpt_brush(draw, at=(0,0,0.5), amount=0.02, radius=0.3, falloff="spherical", subdivs=1)
trimmed = box(1) | subdivide(2)
  | crease(edges=vertical, weight=0.25, faces=top)
  | mat(m)
  | extras(role="head")
  | sculpt_brush(scrape, at=(0,0,0.5), amount=0.02, radius=0.3)
`;
		EvalResult res = ev.eval(script);
		assert(res.ok, "crease/sculpt leak script failed: %s", res.error);
		test::eq(res.warnings.len(), (sz)0);
		res.free();

		String[*] bad_cases = {
			`bad = box(1) | crease(sharp, 1.5)`,
			`bad = box(1) | crease(sharp, -0.1)`,
			`bad = box(1) | sculpt_brush(bogus, at=(0,0,0.5))`,
			`bad = box(1) | sculpt_brush(draw, at=(0,0,0.5), falloff="gaussian")`,
			`bad = box(1) | sculpt_brush(draw, at=(0,0,0.5), radius=0)`,
			`bad = box(1) | sculpt_brush(draw, at=(0,0,0.5), amount=-0.01)`,
			`bad = box(1) | sculpt_brush(draw, at=(0,0,0.5), subdivs=4)`,
		};
		foreach (bad : bad_cases)
		{
			EvalResult br = ev.eval(bad);
			test::eq(br.ok, false);
			test::gt(br.error.len, (sz)0);
			br.free();
		}
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
