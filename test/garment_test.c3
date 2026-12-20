module kiln_garment_test_helpers;

import std::collections::list;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

fn sz count_faces_with_tag(PolyMesh* m, String pattern)
{
	@pool()
	{
		FaceSelector sel = mesh::make_tag_selector(pattern)!!;
		List {sz} hits = mesh::select_faces(m, sel, tmem);
		return hits.len();
	};
}

fn void assert_x_symmetric(PolyMesh* m, double tol = 1e-7)
{
	sz n = m.verts.len();
	for (sz i = 0; i < n; i++)
	{
		Vec3d p = m.verts[i];
		if (math::abs(p.x) < 1e-7)
		{
			test::eq_approx(p.x, 0.0, delta: 1e-12);
			continue;
		}
		Vec3d mirror_p = { -p.x, p.y, p.z };
		bool found = false;
		for (sz j = 0; j < n; j++)
		{
			Vec3d d = m.verts[j] - mirror_p;
			if (d.dot(d) <= tol * tol)
			{
				found = true;
				break;
			}
		}
		test::eq(found, true);
	}
}

fn double point_tri_dist_sq(Vec3d p, Vec3d a, Vec3d b, Vec3d c)
{
	Vec3d ab = b - a;
	Vec3d ac = c - a;
	Vec3d ap = p - a;
	double d1 = ab.dot(ap);
	double d2 = ac.dot(ap);
	if (d1 <= 0.0 && d2 <= 0.0) return (p - a).dot(p - a);

	Vec3d bp = p - b;
	double d3 = ab.dot(bp);
	double d4 = ac.dot(bp);
	if (d3 >= 0.0 && d4 <= d3) return (p - b).dot(p - b);

	double vc = d1 * d4 - d3 * d2;
	if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0)
	{
		Vec3d q = a + ab * (d1 / (d1 - d3));
		return (p - q).dot(p - q);
	}

	Vec3d cp = p - c;
	double d5 = ab.dot(cp);
	double d6 = ac.dot(cp);
	if (d6 >= 0.0 && d5 <= d6) return (p - c).dot(p - c);

	double vb = d5 * d2 - d1 * d6;
	if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0)
	{
		Vec3d q = a + ac * (d2 / (d2 - d6));
		return (p - q).dot(p - q);
	}

	double va = d3 * d6 - d5 * d4;
	if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0)
	{
		double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
		Vec3d q = b + (c - b) * w;
		return (p - q).dot(p - q);
	}

	double denom = 1.0 / (va + vb + vc);
	double v = vb * denom;
	double w = vc * denom;
	Vec3d q = a + ab * v + ac * w;
	return (p - q).dot(p - q);
}

fn double min_vert_dist_to_mesh(PolyMesh* query, PolyMesh* target)
{
	double min_d2 = double::max;
	foreach (p : query.verts)
	{
		for (sz fi = 0; fi < target.faces.len(); fi++)
		{
			uint[] loop = target.face_indices(fi);
			if (loop.len < 3) continue;
			Vec3d v0 = target.verts[loop[0]];
			for (sz k = 1; k + 1 < loop.len; k++)
			{
				double d2 = point_tri_dist_sq(p, v0, target.verts[loop[k]], target.verts[loop[k + 1]]);
				if (d2 < min_d2) min_d2 = d2;
			}
		}
	}
	return min_d2 < double::max ? math::sqrt(min_d2) : 0.0;
}

fn double boundary_edge_total_length(PolyMesh* open_patch)
{
	double total = 0.0;
	@pool()
	{
		List {UndirectedEdge} bnd = mesh::select_edges(open_patch, { .kind = BOUNDARY }, tmem);
		foreach (e : bnd)
		{
			Vec3d d = open_patch.verts[e.b] - open_patch.verts[e.a];
			total += math::sqrt(d.dot(d));
		}
	};
	return total;
}

module kiln_garment_test @test;

import std::collections::list;
import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;
import kiln_garment_test_helpers;

fn void test_region_tags_and_by_tag_selector()
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();

	test::eq(box.intern_region(""), (RegionId)0);
	RegionId chest = box.intern_region("chest");
	RegionId abdomen = box.intern_region("abdomen");
	RegionId eye_l = box.intern_region("eye_left");
	RegionId eye_r = box.intern_region("eye_right");

	test::eq(chest, (RegionId)1);
	test::eq(abdomen, (RegionId)2);
	test::eq(box.intern_region("chest"), chest);
	test::eq(box.find_region("abdomen"), abdomen);
	test::eq(box.find_region("missing"), (RegionId)0);
	test::eq(box.region_name(eye_l), "eye_left");
	test::eq(box.region_name(eye_r), "eye_right");

	mesh::op_set_faces_tag(&box, { .kind = TOP }, "chest");
	mesh::op_set_faces_tag(&box, { .kind = BOTTOM }, "abdomen");
	mesh::op_set_faces_tag(&box, { .kind = LEFT }, "eye_left");
	mesh::op_set_faces_tag(&box, { .kind = RIGHT }, "eye_right");

	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&box, "chest"), 1);
	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&box, "chest|abdomen"), 2);
	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&box, "eye*"), 2);
	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&box, "*"), 4);

	FaceSelector parsed = mesh::parse_face_selector("tag:chest|abdomen")!!;
	test::eq(parsed.kind, FaceSelectorKind.BY_TAG);
	List {sz} matched = mesh::select_faces(&box, parsed);
	defer matched.free();
	test::eq(matched.len(), 2);

	test::@error(mesh::make_tag_selector("   "), mesh::INVALID_SELECTOR);
}

fn void test_region_tag_survival_across_ops()
{
	// 1. Half-box mirrored across X=0 (`keep_original=true, weld=true`) preserves tags across weld_vertices.
	PolyMesh half = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer half.free();
	mesh::op_move(&half, 0.5, 0.0, 0.0);
	mesh::op_set_faces_tag(&half, { .kind = TOP }, "chest");
	mesh::op_set_faces_tag(&half, { .kind = BOTTOM }, "abdomen");

	PolyMesh mirrored = mesh::op_mirror(&half, X, keep_original: true, weld: true);
	defer mirrored.free();
	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&mirrored, "chest"), 2);
	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&mirrored, "abdomen"), 2);

	// 2. Merge two meshes with distinct region tables remaps IDs cleanly.
	PolyMesh b = mesh::prim_box(0.5, 0.5, 0.5)!!;
	defer b.free();
	mesh::op_move(&b, 3.0, 0.0, 0.0);
	mesh::op_set_faces_tag(&b, { .kind = ALL }, "belt");

	PolyMesh[2] parts = { mirrored, b };
	PolyMesh merged = mesh::op_merge(parts[..]);
	defer merged.free();
	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&merged, "chest"), 2);
	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&merged, "abdomen"), 2);
	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&merged, "belt"), 6);

	PolyMesh arrayed = mesh::op_array(&b, 3, { 0.0, 1.0, 0.0 })!!;
	defer arrayed.free();
	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&arrayed, "belt"), 18);

	PolyMesh radial = mesh::op_radial(&b, 4, radius: 1.0, axis: Y)!!;
	defer radial.free();
	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&radial, "belt"), 24);

	// 3. Subsurf (2 levels) propagates region_id to all child quads.
	PolyMesh sub = mesh::op_subsurf(&mirrored, levels: 2)!!;
	defer sub.free();
	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&sub, "chest"), 32);
	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&sub, "abdomen"), 32);

	// 4. Linear subdivide + twist deform preserves region tags.
	PolyMesh twisted = mesh::op_deform_twist(&mirrored, Y, 30.0, subdivs: 1)!!;
	defer twisted.free();
	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&twisted, "chest"), 8);
	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&twisted, "abdomen"), 8);

	// 5. Extrude, inset, shell, bisect preserve region tags.
	PolyMesh extr = mesh::op_extrude_faces(&mirrored, { .kind = TOP }, 0.2)!!;
	defer extr.free();
	test::gt(kiln_garment_test_helpers::count_faces_with_tag(&extr, "chest"), 2);
	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&extr, "abdomen"), 2);

	PolyMesh inset = mesh::op_inset_faces(&mirrored, { .kind = TOP }, 0.1, depth: -0.05)!!;
	defer inset.free();
	test::gt(kiln_garment_test_helpers::count_faces_with_tag(&inset, "chest"), 2);
	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&inset, "abdomen"), 2);

	PolyMesh shelled = mesh::op_shell(&mirrored, 0.05, open_faces: { .kind = TOP }, has_open_faces: true)!!;
	defer shelled.free();
	test::gt(kiln_garment_test_helpers::count_faces_with_tag(&shelled, "abdomen"), 2);

	PolyMesh bisected = mesh::op_bisect(&mirrored, { 0, 1, 0 }, 0.0, clear_inner: true, cap: true)!!;
	defer bisected.free();
	test::ge(kiln_garment_test_helpers::count_faces_with_tag(&bisected, "chest"), 2);

	// 6. Bevel (chamfer and 2-segment fillet) preserves region tags.
	PolyMesh bev1 = mesh::op_bevel_edges(&mirrored, { .kind = TOP_RIM }, 0.05, segs: 1)!!;
	defer bev1.free();
	test::ge(kiln_garment_test_helpers::count_faces_with_tag(&bev1, "chest"), 2);
	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&bev1, "abdomen"), 2);

	PolyMesh bev = mesh::op_bevel_edges(&mirrored, { .kind = TOP_RIM }, 0.05, segs: 2)!!;
	defer bev.free();
	test::ge(kiln_garment_test_helpers::count_faces_with_tag(&bev, "chest"), 2);
	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&bev, "abdomen"), 2);

	// 7. Boolean union/subtract/intersect (overlapping + disjoint) preserve tags from both meshes without merging distinct tags.
	PolyMesh a_csg = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer a_csg.free();
	mesh::op_set_faces_tag(&a_csg, { .kind = TOP }, "chest");
	mesh::op_set_faces_tag(&a_csg, { .kind = BOTTOM }, "abdomen");

	PolyMesh b_csg = mesh::prim_box(0.6, 0.6, 0.6)!!;
	defer b_csg.free();
	mesh::op_move(&b_csg, 0.4, 0.3, 0.0);
	mesh::op_set_faces_tag(&b_csg, { .kind = ALL }, "pauldron");

	PolyMesh csg_u = mesh::op_boolean(&a_csg, &b_csg, UNION)!!;
	defer csg_u.free();
	test::gt(kiln_garment_test_helpers::count_faces_with_tag(&csg_u, "chest"), 0);
	test::gt(kiln_garment_test_helpers::count_faces_with_tag(&csg_u, "abdomen"), 0);
	test::gt(kiln_garment_test_helpers::count_faces_with_tag(&csg_u, "pauldron"), 0);

	PolyMesh csg_sub = mesh::op_boolean(&a_csg, &b_csg, SUBTRACT)!!;
	defer csg_sub.free();
	test::gt(kiln_garment_test_helpers::count_faces_with_tag(&csg_sub, "chest"), 0);
	test::gt(kiln_garment_test_helpers::count_faces_with_tag(&csg_sub, "pauldron"), 0);

	PolyMesh csg_int = mesh::op_boolean(&a_csg, &b_csg, INTERSECT)!!;
	defer csg_int.free();
	test::gt(kiln_garment_test_helpers::count_faces_with_tag(&csg_int, "chest"), 0);
	test::gt(kiln_garment_test_helpers::count_faces_with_tag(&csg_int, "pauldron"), 0);

	// Coplanar merge on planar grid must keep different region tags separate even on the same plane.
	PolyMesh grid = mesh::prim_plane(2.0, 2.0, 2, 2)!!;
	defer grid.free();
	mesh::op_set_faces_tag(&grid, { .kind = BY_BOX, .box = { .min = { -2, -1, -2 }, .max = { 0, 1, 2 } } }, "left_panel");
	mesh::op_set_faces_tag(&grid, { .kind = BY_BOX, .box = { .min = { 0, -1, -2 }, .max = { 2, 1, 2 } } }, "right_panel");
	PolyMesh grid_merged = mesh::op_merge_coplanar(&grid);
	defer grid_merged.free();
	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&grid_merged, "left_panel"), 1);
	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&grid_merged, "right_panel"), 1);

	// 8. Decimate (both standard and symmetric) preserves region tags.
	PolyMesh dense_sphere = mesh::prim_sphere(0.5, 16, 12)!!;
	defer dense_sphere.free();
	mesh::op_set_faces_tag(&dense_sphere, { .kind = BY_BOX, .box = { .min = { -1, 0, -1 }, .max = { 1, 1, 1 } } }, "upper");
	mesh::op_set_faces_tag(&dense_sphere, { .kind = BY_BOX, .box = { .min = { -1, -1, -1 }, .max = { 1, 0, 1 } } }, "lower");

	DecimateOptions dec_opts = mesh::default_decimate_options();
	dec_opts.ratio = 0.5;
	PolyMesh dec = mesh::op_decimate(&dense_sphere, dec_opts)!!;
	defer dec.free();
	test::gt(kiln_garment_test_helpers::count_faces_with_tag(&dec, "upper"), 0);
	test::gt(kiln_garment_test_helpers::count_faces_with_tag(&dec, "lower"), 0);

	dec_opts.symmetric = true;
	PolyMesh dec_sym = mesh::op_decimate(&dense_sphere, dec_opts)!!;
	defer dec_sym.free();
	test::gt(kiln_garment_test_helpers::count_faces_with_tag(&dec_sym, "upper"), 0);
	test::gt(kiln_garment_test_helpers::count_faces_with_tag(&dec_sym, "lower"), 0);

	// 9. Hidden contact face culling preserves region tags on surviving faces.
	PolyMesh outer_box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer outer_box.free();
	mesh::op_set_faces_tag(&outer_box, { .kind = TOP }, "top_tag");
	mesh::op_set_faces_tag(&outer_box, { .kind = FRONT }, "front_tag");
	PolyMesh occ_box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer occ_box.free();
	mesh::op_move(&occ_box, 0.0, 0.0, 1.0); // covers FRONT face of outer_box
	PolyMesh*[1] occs = { &occ_box };
	CullStats cstats = mesh::cull_contact_faces(&outer_box, occs[..]);
	test::eq(cstats.faces_culled, 1);
	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&outer_box, "top_tag"), 1);
	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&outer_box, "front_tag"), 0);
}

fn void test_extract_tunic_sleeve_and_helmet_on_capsule_sphere()
{
	// Subdivided capsule torso: radius 0.25m, shaft height 0.70m, X-symmetric.
	PolyMesh torso = mesh::prim_capsule(0.25, 0.70, segs: 32, rings: 12)!!;
	defer torso.free();
	PolyMesh sub_torso = mesh::op_subdivide_linear(&torso, 1)!!;
	defer sub_torso.free();

	mesh::op_set_faces_tag(&sub_torso, {
		.kind = BY_BOX,
		.box = { .min = { -1.0, 0.0, -1.0 }, .max = { 1.0, 0.30, 1.0 } },
	}, "chest");
	mesh::op_set_faces_tag(&sub_torso, {
		.kind = BY_BOX,
		.box = { .min = { -1.0, -0.30, -1.0 }, .max = { 1.0, 0.0, 1.0 } },
	}, "abdomen");
	mesh::op_set_faces_tag(&sub_torso, {
		.kind = BY_BOX,
		.box = { .min = { -1.0, 0.30, -1.0 }, .max = { 1.0, 1.0, 1.0 } },
	}, "head");

	// 1. Tunic band (`chest|abdomen`) with border_smooth=3 and flare=0.01.
	ExtractParams tunic_p = {
		.faces = mesh::make_tag_selector("chest|abdomen")!!,
		.offset = 0.006,
		.thickness = 0.004,
		.border_smooth = 3,
		.flare = 0.01,
		.solid = true,
	};
	PolyMesh tunic = mesh::op_extract(&sub_torso, tunic_p)!!;
	defer tunic.free();

	MeshInvariants t_inv = mesh::check_invariants(&tunic);
	test::eq(t_inv.watertight, true);
	test::eq(t_inv.non_manifold_edges, 0);
	test::eq(t_inv.consistent_winding, true);
	test::eq(t_inv.ok, true);
	test::gt(t_inv.volume, 0.0);

	// Zero clipping against source body and exact X-symmetry.
	double min_d_tunic = kiln_garment_test_helpers::min_vert_dist_to_mesh(&tunic, &sub_torso);
	test::ge(min_d_tunic, tunic_p.offset - 5e-4);
	kiln_garment_test_helpers::assert_x_symmetric(&tunic);

	// Region tags survive onto extracted garment faces.
	test::gt(kiln_garment_test_helpers::count_faces_with_tag(&tunic, "chest"), 0);
	test::gt(kiln_garment_test_helpers::count_faces_with_tag(&tunic, "abdomen"), 0);

	// Verify flare pushes boundary vertices out further than interior vertices.
	Aabb3d t_box = tunic.aabb();
	test::ge(t_box.max.x, 0.25 + tunic_p.offset + tunic_p.thickness + tunic_p.flare - 1e-3);

	// 2. Open-ended sleeve along X axis on a capsule arm.
	PolyMesh arm = mesh::prim_capsule(0.08, 0.50, segs: 24, rings: 8, axis: X)!!;
	defer arm.free();
	ExtractParams sleeve_p = {
		.faces = { .kind = BY_BOX, .box = { .min = { -0.15, -1.0, -1.0 }, .max = { 0.15, 1.0, 1.0 } } },
		.offset = 0.005,
		.thickness = 0.003,
		.border_smooth = 2,
		.flare = 0.008,
		.solid = true,
	};
	PolyMesh sleeve = mesh::op_extract(&arm, sleeve_p)!!;
	defer sleeve.free();

	MeshInvariants s_inv = mesh::check_invariants(&sleeve);
	test::eq(s_inv.watertight, true);
	test::eq(s_inv.non_manifold_edges, 0);
	test::eq(s_inv.consistent_winding, true);
	test::eq(s_inv.ok, true);
	test::ge(kiln_garment_test_helpers::min_vert_dist_to_mesh(&sleeve, &arm), sleeve_p.offset - 5e-4);
	kiln_garment_test_helpers::assert_x_symmetric(&sleeve);

	// 3. Domed helmet cap on subdivided sphere (`y > 0.05`), single open boundary loop.
	PolyMesh sphere = mesh::prim_sphere(0.15, segs: 24, rings: 16)!!;
	defer sphere.free();
	ExtractParams helmet_p = {
		.faces = { .kind = BY_BOX, .box = { .min = { -1.0, 0.02, -1.0 }, .max = { 1.0, 1.0, 1.0 } } },
		.offset = 0.007,
		.thickness = 0.005,
		.border_smooth = 3,
		.flare = 0.004,
		.solid = true,
	};
	PolyMesh helmet = mesh::op_extract(&sphere, helmet_p)!!;
	defer helmet.free();

	MeshInvariants h_inv = mesh::check_invariants(&helmet);
	test::eq(h_inv.watertight, true);
	test::eq(h_inv.non_manifold_edges, 0);
	test::eq(h_inv.consistent_winding, true);
	test::eq(h_inv.ok, true);
	test::ge(kiln_garment_test_helpers::min_vert_dist_to_mesh(&helmet, &sphere), helmet_p.offset - 5e-4);
	kiln_garment_test_helpers::assert_x_symmetric(&helmet);

	// 4. Full-sphere solid extraction (0 boundary edges -> hollow concentric 2-shell solid).
	ExtractParams full_p = mesh::default_extract_params({ .kind = ALL });
	PolyMesh shell_all = mesh::op_extract(&sphere, full_p)!!;
	defer shell_all.free();
	MeshInvariants a_inv = mesh::check_invariants(&shell_all);
	test::eq(a_inv.watertight, true);
	test::eq(a_inv.non_manifold_edges, 0);
	test::eq(a_inv.consistent_winding, true);
	test::eq(a_inv.ok, true);
}

fn void test_extract_border_smoothing_open_surface_and_bowtie()
{
	// Stair-stepped jagged selection on a subdivided cylinder side grid (symmetric across X=0).
	PolyMesh cyl = mesh::prim_cyl(0.3, 1.0, segs: 16)!!;
	defer cyl.free();
	PolyMesh sub = mesh::op_subdivide_linear(&cyl, 2)!!;
	defer sub.free();

	// Tag a zig-zag collar boundary on +Z side (symmetric in X).
	for (sz fi = 0; fi < sub.faces.len(); fi++)
	{
		Vec3d c = mesh::face_centroid(&sub, fi);
		if (c.y < -0.45 || c.y > 0.45) continue;
		double zig = math::abs(c.x) > 0.12 ? 0.25 : 0.0;
		if (c.y >= -0.20 && c.y <= 0.05 + zig)
		{
			sub.faces[fi].region_id = sub.intern_region("jerkin");
		}
	}

	ExtractParams raw_p = {
		.faces = mesh::make_tag_selector("jerkin")!!,
		.offset = 0.005,
		.thickness = 0.0,
		.border_smooth = 0,
		.flare = 0.0,
		.solid = false,
	};
	ExtractParams smooth_p = {
		.faces = mesh::make_tag_selector("jerkin")!!,
		.offset = 0.005,
		.thickness = 0.0,
		.border_smooth = 4,
		.flare = 0.0,
		.solid = false,
	};

	PolyMesh patch_raw = mesh::op_extract(&sub, raw_p)!!;
	defer patch_raw.free();
	PolyMesh patch_smooth = mesh::op_extract(&sub, smooth_p)!!;
	defer patch_smooth.free();

	double len_raw = kiln_garment_test_helpers::boundary_edge_total_length(&patch_raw);
	double len_smooth = kiln_garment_test_helpers::boundary_edge_total_length(&patch_smooth);
	test::lt(len_smooth, len_raw);
	kiln_garment_test_helpers::assert_x_symmetric(&patch_smooth);

	// Checkerboard bowtie selection on 2x2 plane: solid extraction must split bowtie into manifold shells.
	PolyMesh plane = mesh::prim_plane(2.0, 2.0, 2, 2)!!;
	defer plane.free();
	plane.faces[0].region_id = plane.intern_region("diag");
	plane.faces[3].region_id = plane.intern_region("diag");

	ExtractParams bow_p = mesh::default_extract_params(mesh::make_tag_selector("diag")!!);
	PolyMesh bow = mesh::op_extract(&plane, bow_p)!!;
	defer bow.free();
	MeshInvariants b_inv = mesh::check_invariants(&bow);
	test::eq(b_inv.watertight, true);
	test::eq(b_inv.non_manifold_edges, 0);
	test::eq(b_inv.consistent_winding, true);
	test::eq(b_inv.ok, true);

	// Validation errors.
	ExtractParams bad_solid = { .faces = { .kind = ALL }, .offset = 0.005, .thickness = 0.0, .solid = true };
	test::@error(mesh::op_extract(&plane, bad_solid), mesh::INVALID_GARMENT_ARGS);

	ExtractParams bad_smooth = { .faces = { .kind = ALL }, .offset = 0.005, .thickness = 0.003, .border_smooth = 20, .solid = true };
	test::@error(mesh::op_extract(&plane, bad_smooth), mesh::INVALID_GARMENT_ARGS);

	ExtractParams empty_sel = mesh::default_extract_params(mesh::make_tag_selector("nonexistent")!!);
	test::@error(mesh::op_extract(&plane, empty_sel), mesh::GARMENT_EMPTY_SELECTION);
}

fn void test_shrinkwrap_belt_and_shoulder_plate_on_elliptical_torso()
{
	// Elliptical torso: sphere scaled to rx=0.24, ry=0.40, rz=0.14 (X-symmetric).
	PolyMesh torso = mesh::prim_sphere(1.0, segs: 32, rings: 24)!!;
	defer torso.free();
	mesh::op_scale(&torso, 0.24, 0.40, 0.14)!!;

	// 1. Circular belt ring (radius 0.20: inside torso on X since 0.20 < 0.24, outside on Z since 0.20 > 0.14).
	PolyMesh cyl = mesh::prim_cyl(0.20, 0.12, segs: 32)!!;
	defer cyl.free();
	PolyMesh sub_cyl = mesh::op_subdivide_linear(&cyl, 1)!!;
	defer sub_cyl.free();
	ExtractParams belt_strip_p = {
		.faces = { .kind = SIDES },
		.offset = 0.0,
		.thickness = 0.0,
		.border_smooth = 0,
		.flare = 0.0,
		.solid = false,
	};
	PolyMesh belt = mesh::op_extract(&sub_cyl, belt_strip_p)!!;
	defer belt.free();
	mesh::op_set_faces_tag(&belt, { .kind = ALL }, "belt");

	double offset = 0.005;
	PolyMesh belt_nearest = mesh::op_shrinkwrap(&belt, &torso, offset: offset, mode: NEAREST_SURFACE)!!;
	defer belt_nearest.free();

	test::eq(kiln_garment_test_helpers::count_faces_with_tag(&belt_nearest, "belt"), belt.faces.len());
	test::ge(kiln_garment_test_helpers::min_vert_dist_to_mesh(&belt_nearest, &torso), offset - 5e-4);
	kiln_garment_test_helpers::assert_x_symmetric(&belt_nearest);

	Aabb3d bn_box = belt_nearest.aabb();
	test::ge(bn_box.max.x, 0.24 + offset - 2e-3);
	test::le(bn_box.max.z, 0.14 + offset + 3e-3);

	PolyMesh belt_proj = mesh::op_shrinkwrap(&belt, &torso, offset: offset, mode: PROJECT_NORMAL)!!;
	defer belt_proj.free();
	test::ge(kiln_garment_test_helpers::min_vert_dist_to_mesh(&belt_proj, &torso), offset - 5e-4);
	kiln_garment_test_helpers::assert_x_symmetric(&belt_proj);

	Aabb3d bp_box = belt_proj.aabb();
	test::ge(bp_box.max.x, 0.24 + offset - 2e-3);
	test::le(bp_box.max.z, 0.14 + offset + 3e-3);

	// 2. Shoulder plate above elliptical torso: wide enough that outer corners miss normal ray and fall back cleanly.
	PolyMesh plate = mesh::prim_plane(0.60, 0.40, 8, 6)!!;
	defer plate.free();
	mesh::op_move(&plate, 0.0, 0.45, 0.0);

	PolyMesh wrapped_plate = mesh::op_shrinkwrap(&plate, &torso, offset: 0.004, mode: PROJECT_NORMAL)!!;
	defer wrapped_plate.free();
	test::ge(kiln_garment_test_helpers::min_vert_dist_to_mesh(&wrapped_plate, &torso), 0.004 - 5e-4);
	kiln_garment_test_helpers::assert_x_symmetric(&wrapped_plate);

	// 3. Dense 1,280-tri icosphere BVH shrinkwrap check.
	PolyMesh dense = mesh::prim_icosphere(0.25, subdiv: 3)!!;
	defer dense.free();
	PolyMesh dense_wrap = mesh::op_shrinkwrap(&plate, &dense, offset: 0.005, mode: NEAREST_SURFACE)!!;
	defer dense_wrap.free();
	test::ge(kiln_garment_test_helpers::min_vert_dist_to_mesh(&dense_wrap, &dense), 0.005 - 5e-4);

	// 3. Partial FaceSelector + blend=0.5 leaves unselected vertices untouched.
	PolyMesh box = mesh::prim_box(0.6, 0.6, 0.6)!!;
	defer box.free();
	PolyMesh half_wrap = mesh::op_shrinkwrap(&box, &torso, offset: 0.01, mode: NEAREST_SURFACE, faces: { .kind = TOP }, blend: 0.5)!!;
	defer half_wrap.free();
	foreach (v : half_wrap.verts)
	{
		if (v.y < 0.0)
		{
			// Bottom vertices untouched at y = -0.3.
			test::eq_approx(v.y, -0.3, delta: 1e-12);
		}
	}

	// Validation errors and zero-leak check with TrackingAllocator.
	PolyMesh empty;
	empty.init(mem);
	defer empty.free();
	test::@error(mesh::op_shrinkwrap(&empty, &torso), mesh::INVALID_GARMENT_ARGS);
	test::@error(mesh::op_shrinkwrap(&box, &empty), mesh::INVALID_GARMENT_ARGS);
	test::@error(mesh::op_shrinkwrap(&box, &torso, blend: 1.5), mesh::INVALID_GARMENT_ARGS);
}

fn void test_garment_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		PolyMesh body = mesh::prim_capsule(0.22, 0.60, segs: 20, rings: 8, allocator: &tracker)!!;
		defer body.free();
		mesh::op_set_faces_tag(&body, { .kind = SIDES }, "tunic");

		ExtractParams p = mesh::default_extract_params(mesh::make_tag_selector("tunic")!!);
		p.border_smooth = 2;
		p.flare = 0.008;

		PolyMesh g = mesh::op_extract(&body, p, &tracker)!!;
		defer g.free();

		PolyMesh s = mesh::op_shrinkwrap(&g, &body, offset: 0.004, mode: PROJECT_NORMAL, allocator: &tracker)!!;
		defer s.free();
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_extract_preserves_vcolors_tint_and_mask()
{
	VColorMode[2] modes = { VColorMode.TINT, VColorMode.MASK };
	bool[2] solids = { false, true };

	foreach (mode : modes)
	{
		foreach (solid : solids)
		{
			PolyMesh body = mesh::prim_box(1.0, 2.0, 1.0)!!;
			defer body.free();
			body.vcolor_mode = mode;
			body.vcolors.reserve(body.verts.len());
			foreach (v : body.verts)
			{
				float r = v.x > 0.0 ? 0.9f : 0.2f;
				float g = v.y > 0.0 ? 0.7f : 0.1f;
				float b = v.z > 0.0 ? 0.6f : 0.3f;
				body.vcolors.push({ r, g, b, 1.0f });
			}

			ExtractParams p = mesh::default_extract_params({ .kind = TOP });
			p.offset = 0.0;
			p.thickness = 0.05;
			p.border_smooth = 0;
			p.solid = solid;

			PolyMesh ext = mesh::op_extract(&body, p, mem)!!;
			defer ext.free();

			test::eq(ext.vcolor_mode, mode);
			test::eq(ext.vcolors.len(), ext.verts.len());
			test::gt(ext.vcolors.len(), (sz)0);
			foreach (vi, v : ext.verts)
			{
				// Every extracted vertex (both outer and inner shells) must match its source corner color.
				float want_r = v.x > 0.0 ? 0.9f : 0.2f;
				float want_g = v.y > 0.0 ? 0.7f : 0.1f;
				float want_b = v.z > 0.0 ? 0.6f : 0.3f;
				Vec4f c = ext.vcolors[vi];
				test::eq_approx((double)c.x, (double)want_r, delta: 1e-5);
				test::eq_approx((double)c.y, (double)want_g, delta: 1e-5);
				test::eq_approx((double)c.z, (double)want_b, delta: 1e-5);
				test::eq_approx((double)c.w, 1.0, delta: 1e-5);
			}
		}
	}
}
