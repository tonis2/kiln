<*
 Unit and end-to-end integration tests for hidden contact-face culling (`src/mesh/cull.c3`),
 the `cull_contacts()` DSL operator, `bake_scene` / `export_glb` `cull_hidden` plumbing,
 watertight collider preservation, MCP integration, and zero-leak verification.
*>
module kiln::cull_test @test;

import std::core::test;
import std::collections::object;
import std::encoding::json;
import std::io::file;
import std::math;
import gltf;
import mcp;
import kiln::glb;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::server;
import kiln::tex;

macro PolyMesh make_box_at(double w, double h, double d, double cx, double cy, double cz, Allocator a = mem)
{
	PolyMesh m = mesh::prim_box(w, h, d, a)!!;
	mesh::op_move(&m, cx, cy, cz);
	return m;
}

macro double compute_tri_uv_density(TriMesh* tri)
{
	if (tri.uvs.len() != tri.positions.len() || tri.indices.len() < 3) return 0.0;
	double area_3d = 0.0;
	double area_uv = 0.0;
	sz ntris = tri.indices.len() / 3;
	for (sz ti = 0; ti < ntris; ti++)
	{
		uint i0 = tri.indices[ti * 3 + 0];
		uint i1 = tri.indices[ti * 3 + 1];
		uint i2 = tri.indices[ti * 3 + 2];
		Vec3f p0 = tri.positions[i0];
		Vec3f p1 = tri.positions[i1];
		Vec3f p2 = tri.positions[i2];
		Vec3f c = (p1 - p0).cross(p2 - p0);
		area_3d += 0.5 * (double)math::sqrt(c.dot(c));

		Vec2f u0 = tri.uvs[i0];
		Vec2f u1 = tri.uvs[i1];
		Vec2f u2 = tri.uvs[i2];
		double du = (double)(u1.x - u0.x) * (double)(u2.y - u0.y)
			- (double)(u1.y - u0.y) * (double)(u2.x - u0.x);
		area_uv += 0.5 * math::abs(du);
	}
	return area_3d > 1e-12 ? (area_uv / area_3d) : 0.0;
}

macro void assert_vertices_compacted(PolyMesh* m)
{
	@pool()
	{
		bool[] used = alloc::new_array(tmem, bool, m.verts.len());
		foreach (vi : m.face_verts)
		{
			test::lt((sz)vi, m.verts.len());
			used[vi] = true;
		}
		foreach (u : used)
		{
			test::eq(u, true);
		}
	};
}

fn void test_two_flush_stacked_equal_boxes_and_compaction()
{
	// Two flush equal unit boxes merged into one mesh: both touching faces culled (12 -> 10).
	PolyMesh bot = make_box_at(1.0, 1.0, 1.0, 0.0, 0.5, 0.0);
	defer bot.free();
	PolyMesh top = make_box_at(1.0, 1.0, 1.0, 0.0, 1.5, 0.0);
	defer top.free();

	PolyMesh merged = bot.clone(mem);
	defer merged.free();
	merged.append(&top);
	mesh::op_uv_unwrap(&merged, 45.0, 0.01)!!;
	test::eq(merged.faces.len(), (sz)12);

	CullStats st = mesh::cull_contact_faces(&merged);
	test::eq(st.faces_before, (sz)12);
	test::eq(st.faces_after, (sz)10);
	test::eq(st.faces_culled, (sz)2);
	test::eq(st.tris_culled, (sz)4);
	test::eq(merged.faces.len(), (sz)10);
	test::eq(merged.uvs.len(), merged.face_verts.len());
	assert_vertices_compacted(&merged);

	// Subdivided touching face has an interior vertex that becomes unreferenced once culled -> strictly compacts vertex buffer.
	PolyMesh sub_bot = make_box_at(1.0, 1.0, 1.0, 0.0, 0.5, 0.0);
	defer sub_bot.free();
	PolyMesh sub_bot2 = mesh::op_subdivide_linear(&sub_bot, 1, mem)!!;
	defer sub_bot2.free();
	sz verts_before = sub_bot2.verts.len();
	sz faces_before = sub_bot2.faces.len(); // 24 quads (4 on the top face)

	PolyMesh cap = make_box_at(1.0, 1.0, 1.0, 0.0, 1.5, 0.0);
	defer cap.free();
	PolyMesh*[1] occs = { &cap };

	CullStats sub_st = mesh::cull_contact_faces(&sub_bot2, extra_occluders: occs[..], cull_internal_shells: false);
	test::eq(sub_st.faces_before, faces_before);
	test::eq(sub_st.faces_culled, (sz)4);
	test::eq(sub_st.faces_after, faces_before - 4);
	test::eq(sub_st.tris_culled, (sz)8);
	test::eq(sub_bot2.verts.len(), verts_before - 1); // center vertex of top face compacted out
	assert_vertices_compacted(&sub_bot2);
}

fn void test_small_box_on_large_box_keeps_partially_visible_face()
{
	PolyMesh large = make_box_at(2.0, 1.0, 2.0, 0.0, 0.5, 0.0);
	defer large.free();
	PolyMesh small = make_box_at(0.6, 0.6, 0.6, 0.0, 1.3, 0.0);
	defer small.free();

	// Culling small against large drops small's bottom face (6 -> 5).
	PolyMesh*[1] large_occ = { &large };
	CullStats st_small = mesh::cull_contact_faces(&small, extra_occluders: large_occ[..]);
	test::eq(st_small.faces_culled, (sz)1);
	test::eq(st_small.faces_after, (sz)5);
	test::eq(st_small.tris_culled, (sz)2);

	// Culling large against original full small MUST keep large's top face (partially visible!).
	PolyMesh small_full = make_box_at(0.6, 0.6, 0.6, 0.0, 1.3, 0.0);
	defer small_full.free();
	PolyMesh*[1] small_occ = { &small_full };
	CullStats st_large = mesh::cull_contact_faces(&large, extra_occluders: small_occ[..]);
	test::eq(st_large.faces_culled, (sz)0);
	test::eq(st_large.faces_after, (sz)6);
}

fn void test_large_face_covered_by_two_adjacent_boxes_at_seam()
{
	// Base top spans [-1, 1] x [-1, 1] at y = 1.
	// Two flush half-boxes span [-1, 0] and [0, 1] at y = [1, 2], meeting along x = 0.
	PolyMesh base = make_box_at(2.0, 1.0, 2.0, 0.0, 0.5, 0.0);
	defer base.free();
	PolyMesh left = make_box_at(1.0, 1.0, 2.0, -0.5, 1.5, 0.0);
	defer left.free();
	PolyMesh right = make_box_at(1.0, 1.0, 2.0, 0.5, 1.5, 0.0);
	defer right.free();

	PolyMesh*[2] both = { &left, &right };
	CullStats st = mesh::cull_contact_faces(&base, extra_occluders: both[..]);
	test::eq(st.faces_culled, (sz)1);
	test::eq(st.faces_after, (sz)5);

	// Introduce a 1 cm visible gap between left and right -> base top MUST be kept!
	PolyMesh base_gap = make_box_at(2.0, 1.0, 2.0, 0.0, 0.5, 0.0);
	defer base_gap.free();
	PolyMesh left_gap = make_box_at(0.99, 1.0, 2.0, -0.505, 1.5, 0.0);
	defer left_gap.free();
	PolyMesh right_gap = make_box_at(0.99, 1.0, 2.0, 0.505, 1.5, 0.0);
	defer right_gap.free();

	PolyMesh*[2] gapped = { &left_gap, &right_gap };
	CullStats st_gap = mesh::cull_contact_faces(&base_gap, extra_occluders: gapped[..]);
	test::eq(st_gap.faces_culled, (sz)0);
	test::eq(st_gap.faces_after, (sz)6);
}

fn void test_separated_noncoplanar_and_thin_self_shell_never_cull()
{
	// 1. Gap of 5 mm (> DEFAULT_CONTACT_EPS = 2 mm): 0 faces culled.
	PolyMesh bot = make_box_at(1.0, 1.0, 1.0, 0.0, 0.5, 0.0);
	defer bot.free();
	PolyMesh top_sep = make_box_at(1.0, 1.0, 1.0, 0.0, 1.505, 0.0);
	defer top_sep.free();
	PolyMesh*[1] occ_sep = { &top_sep };
	CullStats st_sep = mesh::cull_contact_faces(&bot, extra_occluders: occ_sep[..]);
	test::eq(st_sep.faces_culled, (sz)0);

	// 2. Non-coplanar tilted box touching along an edge (rotated 15 deg): 0 faces culled.
	PolyMesh tilted = make_box_at(1.0, 1.0, 1.0, 0.0, 0.5, 0.0);
	defer tilted.free();
	mesh::op_rot(&tilted, 0.0, 0.0, 15.0);
	mesh::op_align(&tilted, Y, MIN, 1.0);
	PolyMesh*[1] occ_tilt = { &tilted };
	CullStats st_tilt = mesh::cull_contact_faces(&bot, extra_occluders: occ_tilt[..]);
	test::eq(st_tilt.faces_culled, (sz)0);

	// 3. Thin single-shell plate (thickness 0.5 mm < DEFAULT_CONTACT_EPS): same shell never self-culls.
	PolyMesh thin = make_box_at(1.0, 0.0005, 1.0, 0.0, 0.0, 0.0);
	defer thin.free();
	CullStats st_thin = mesh::cull_contact_faces(&thin);
	test::eq(st_thin.faces_culled, (sz)0);
	test::eq(thin.faces.len(), (sz)6);
}

fn void test_transparent_and_transmissive_materials_do_not_occlude()
{
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();

	MaterialDef opaque_mat = mesh::default_material();
	opaque_mat.name = "opaque_wall";
	MatId m_opaque = scene.upsert_material(opaque_mat);

	MaterialDef alpha_mat = mesh::default_material();
	alpha_mat.name = "tinted_glass";
	alpha_mat.base_color = { 0.7f, 0.9f, 1.0f, 0.5f };
	MatId m_alpha = scene.upsert_material(alpha_mat);

	MaterialDef trans_mat = mesh::default_material();
	trans_mat.name = "crystal";
	trans_mat.transmission = 0.8f;
	MatId m_trans = scene.upsert_material(trans_mat);

	// Wall A flushed with transparent box B (alpha=0.5) on +Y, and transmissive box C (transmission=0.8) on -Y.
	PolyMesh wall = make_box_at(1.0, 1.0, 1.0, 0.0, 0.0, 0.0);
	wall.set_material(m_opaque);
	PolyMesh pane = make_box_at(1.0, 1.0, 1.0, 0.0, 1.0, 0.0);
	pane.set_material(m_alpha);
	PolyMesh gem = make_box_at(1.0, 1.0, 1.0, 0.0, -1.0, 0.0);
	gem.set_material(m_trans);

	scene.set_part("wall", wall);
	scene.set_part("pane", pane);
	scene.set_part("gem", gem);

	// Neither transparent nor transmissive peer may cull the wall's faces behind them.
	PolyMesh wall_work = scene.parts[0].mesh.clone(mem);
	defer wall_work.free();
	CullStats st_wall = mesh::cull_scene_part_contacts(&scene, 0, &wall_work);
	test::eq(st_wall.faces_culled, (sz)0);
	test::eq(wall_work.faces.len(), (sz)6);

	// Also verify inside a single merged mesh with scene material opacity mask.
	PolyMesh merged = scene.parts[0].mesh.clone(mem);
	defer merged.free();
	merged.append(&scene.parts[1].mesh);
	merged.append(&scene.parts[2].mesh);
	// Wall's 2 touching faces MUST remain; pane's and gem's faces touching the opaque wall get culled (18 -> 16).
	CullStats st_merged = mesh::cull_scene_part_contacts(&scene, -1, &merged);
	test::eq(st_merged.faces_culled, (sz)2);
	// All 6 faces of opaque_wall must still be present!
	sz wall_faces = 0;
	foreach (f : merged.faces)
	{
		if (f.material == m_opaque) wall_faces++;
	}
	test::eq(wall_faces, (sz)6);
}

fn void test_internal_shells_strap_rivet_and_concave_ngon()
{
	// Single merged mesh with strap + flush rivet on +Z face: rivet back culled, strap kept.
	PolyMesh strap = make_box_at(0.10, 0.50, 0.02, 0.0, 0.25, 0.01);
	defer strap.free();
	PolyMesh rivet = mesh::prim_cyl(0.012, 0.008, 8, Z, mem)!!;
	defer rivet.free();
	mesh::op_move(&rivet, 0.0, 0.25, 0.02 + 0.004);

	sz strap_faces = strap.faces.len();
	sz rivet_faces = rivet.faces.len();

	PolyMesh merged = strap.clone(mem);
	defer merged.free();
	merged.append(&rivet);

	CullStats st = mesh::cull_contact_faces(&merged);
	test::eq(st.faces_culled, (sz)1);
	test::eq(st.faces_after, strap_faces + rivet_faces - 1);

	// True single concave 6-gon face (exercises ear-clipping on target and occluder).
	// L-shape in XZ at y = 0.5 facing +Y: [0,1]x[0,0.4] U [0,0.4]x[0.4,1].
	// CCW viewed from +Y requires decreasing angle in (x, z) -> (0,0)->(0,1)->(0.4,1)->(0.4,0.4)->(1,0.4)->(1,0).
	PolyMesh l_face;
	l_face.init(mem);
	defer l_face.free();
	uint[6] l_v = {
		l_face.add_vert({ 0.0, 0.5, 0.0 }),
		l_face.add_vert({ 0.0, 0.5, 1.0 }),
		l_face.add_vert({ 0.4, 0.5, 1.0 }),
		l_face.add_vert({ 0.4, 0.5, 0.4 }),
		l_face.add_vert({ 1.0, 0.5, 0.4 }),
		l_face.add_vert({ 1.0, 0.5, 0.0 }),
	};
	l_face.add_face(l_v[..]);
	test::gt(l_face.face_normal(0).y, 0.999);

	PolyMesh cover_a = make_box_at(1.0, 0.5, 0.4, 0.5, 0.75, 0.2);
	defer cover_a.free();
	PolyMesh cover_b = make_box_at(0.4, 0.5, 0.6, 0.2, 0.75, 0.7);
	defer cover_b.free();

	// Only cover_a leaves the upper arm of the concave L-gon visible -> 0 culled.
	PolyMesh l_partial = l_face.clone(mem);
	defer l_partial.free();
	PolyMesh*[1] one_cov = { &cover_a };
	CullStats st_partial = mesh::cull_contact_faces(&l_partial, extra_occluders: one_cov[..]);
	test::eq(st_partial.faces_culled, (sz)0);

	// Both cover_a and cover_b together 100% cover the concave L-gon -> 1 face (4 tris) culled!
	PolyMesh l_full = l_face.clone(mem);
	defer l_full.free();
	PolyMesh*[2] two_cov = { &cover_a, &cover_b };
	CullStats st_full = mesh::cull_contact_faces(&l_full, extra_occluders: two_cov[..]);
	test::eq(st_full.faces_culled, (sz)1);
	test::eq(st_full.faces_after, (sz)0);
	test::eq(st_full.tris_culled, (sz)4);

	// Concave L-gon acting as occluder against a flush square sitting inside one arm vs overhanging the notch.
	PolyMesh l_occ = l_face.clone(mem);
	defer l_occ.free();
	l_occ.flip_winding(); // normal -Y, covers a +Y face at y = 0.5
	PolyMesh*[1] conc_occ = { &l_occ };

	PolyMesh inside_box = make_box_at(0.3, 0.5, 0.3, 0.2, 0.25, 0.2);
	defer inside_box.free();
	CullStats st_in = mesh::cull_contact_faces(&inside_box, extra_occluders: conc_occ[..]);
	test::eq(st_in.faces_culled, (sz)1);

	// Square overhanging the concave notch [0.4, 1] x [0.4, 1] MUST NOT be culled!
	PolyMesh notch_box = make_box_at(0.8, 0.5, 0.8, 0.4, 0.25, 0.4);
	defer notch_box.free();
	CullStats st_notch = mesh::cull_contact_faces(&notch_box, extra_occluders: conc_occ[..]);
	test::eq(st_notch.faces_culled, (sz)0);
}

fn void test_dsl_cull_contacts_operator()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"base = box(1.0, 1.0, 1.0) | ground()\n"
		"cap = box(0.4, 0.4, 0.4) | on(base) | cull_contacts(\"base\")\n"
		"stacked = merge(box(1.0) | ground(), box(1.0) | move(0, 1.5, 0)) | cull_contacts()\n"
		"explicit_mesh = box(0.5) | move(0, 1.25, 0) | cull_contacts(box(1.0) | ground(), eps=0.003)\n";

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "DSL cull_contacts failed: %s", res.error);

	test::eq(ev.scene.find_part("base")!!.mesh.faces.len(), (sz)6);
	test::eq(ev.scene.find_part("cap")!!.mesh.faces.len(), (sz)5);
	test::eq(ev.scene.find_part("stacked")!!.mesh.faces.len(), (sz)10);
	test::eq(ev.scene.find_part("explicit_mesh")!!.mesh.faces.len(), (sz)5);

	// Error cases must fail cleanly and roll back without corrupting scene.
	EvalResult bad_eps = ev.eval("bad1 = box(1) | cull_contacts(eps=0)");
	defer bad_eps.free();
	test::eq(bad_eps.ok, false);

	EvalResult bad_neg = ev.eval("bad2 = box(1) | cull_contacts(eps=-0.01)");
	defer bad_neg.free();
	test::eq(bad_neg.ok, false);

	EvalResult bad_part = ev.eval("bad3 = box(1) | cull_contacts(\"no_such_part\")");
	defer bad_part.free();
	test::eq(bad_part.ok, false);

	EvalResult bad_type = ev.eval("bad4 = box(1) | cull_contacts(42)");
	defer bad_type.free();
	test::eq(bad_type.ok, false);

	// Existing parts survive rollback intact.
	test::eq(ev.scene.find_part("stacked")!!.mesh.faces.len(), (sz)10);
}

fn void test_end_to_end_bake_glb_colliders_and_mcp()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	// Four stacked equal cubes: 6 internal contact faces (12 tris) out of 24 faces (48 tris) are hidden!
	String script =
		"material crate = pbr(\"#8b5a2b\", rough=0.6)\n"
		"b0 = box(1.0, 0.5, 1.0) | ground() | mat(crate) | collider(\"box\")\n"
		"b1 = box(1.0, 0.5, 1.0) | on(b0) | mat(crate) | collider(\"convex\")\n"
		"b2 = box(1.0, 0.5, 1.0) | on(b1) | mat(crate) | collider(\"mesh\")\n"
		"b3 = box(1.0, 0.5, 1.0) | on(b2) | mat(crate)\n";

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "Setup failed: %s", res.error);

	// 1. Compare merged bake_scene with cull_hidden=false vs cull_hidden=true.
	SceneBakeOptions unculled_opts = {
		.bake = { .res = 128, .ao_samples = 8 },
		.merge_all = true,
		.cull_hidden = false,
	};
	BakedScene baked_full = tex::bake_scene(&ev.scene, &ev.tex_programs, unculled_opts, null, mem)!!;
	defer baked_full.free();

	SceneBakeOptions culled_opts = unculled_opts;
	culled_opts.cull_hidden = true;
	BakedScene baked_culled = tex::bake_scene(&ev.scene, &ev.tex_programs, culled_opts, null, mem)!!;
	defer baked_culled.free();

	sz full_tris = baked_full.parts[0].tri.indices.len() / 3;
	sz culled_tris = baked_culled.parts[0].tri.indices.len() / 3;
	test::eq(full_tris, (sz)48);
	test::eq(culled_tris, (sz)36); // 6 flush contact faces = 12 tris removed!

	// UV texel density (UV area per 3D m^2) strictly improves once hidden faces stop consuming atlas space.
	double density_full = compute_tri_uv_density(&baked_full.parts[0].tri);
	double density_culled = compute_tri_uv_density(&baked_culled.parts[0].tri);
	test::gt(density_culled, density_full);

	// 2. Export culled baked merged GLB with per-part watertight colliders (BOX, CONVEX, MESH) and verify via gltf::open.
	String path_baked = "/tmp/kiln_cull_test_baked_merged.glb";
	defer (void)file::delete(path_baked);
	GlbExportStats st_baked = glb::export_glb(
		&ev.scene,
		path_baked,
		{ .merge_all = true, .baked = &baked_culled, .cull_hidden = true }
	)!!;
	test::eq(st_baked.triangles, (sz)36);
	test::eq(st_baked.colliders, (sz)3); // b0 BOX, b1 CONVEX, b2 MESH

	GltfStream gs_baked = gltf::open(path_baked)!!;
	defer gs_baked.close();
	gs_baked.load_all_buffers()!!;
	test::eq(gs_baked.gltf.colliders.len(), (sz)3);
	test::eq(gs_baked.gltf.shapes.len(), (sz)1);
	test::eq(gs_baked.gltf.shapes[0].type, gltf::ShapeType.BOX);

	// 3. Export unbaked multi-part GLB with MESH collider override + cull_hidden:
	//    visual mesh drops culled faces while collision-only trimesh preserves all original watertight faces!
	String path_unbaked = "/tmp/kiln_cull_test_unbaked_mesh_col.glb";
	defer (void)file::delete(path_unbaked);
	GlbExportStats st_unbaked = glb::export_glb(
		&ev.scene,
		path_unbaked,
		{ .collider_mode = MESH, .cull_hidden = true }
	)!!;
	test::eq(st_unbaked.triangles, (sz)36);
	test::eq(st_unbaked.colliders, (sz)4);
	// Every part had >= 1 face culled, so each gets a watertight collision-only trimesh!
	test::eq(st_unbaked.collider_meshes, (sz)4);

	GltfStream gs_unbaked = gltf::open(path_unbaked)!!;
	defer gs_unbaked.close();
	gs_unbaked.load_all_buffers()!!;
	test::eq(gs_unbaked.gltf.colliders.len(), (sz)4);
	test::eq(gs_unbaked.gltf.meshes.len(), (sz)8); // 4 visual + 4 watertight collision-only meshes

	// 4. Verify a completely enclosed part is skipped gracefully in multi-part bake & export without failing the scene.
	mesh::Scene enclosed;
	enclosed.init(mem);
	defer enclosed.free();
	enclosed.set_part("core", make_box_at(1.0, 1.0, 1.0, 0.0, 0.0, 0.0));
	enclosed.set_part("px", make_box_at(1.0, 1.0, 1.0, 1.0, 0.0, 0.0));
	enclosed.set_part("nx", make_box_at(1.0, 1.0, 1.0, -1.0, 0.0, 0.0));
	enclosed.set_part("py", make_box_at(1.0, 1.0, 1.0, 0.0, 1.0, 0.0));
	enclosed.set_part("ny", make_box_at(1.0, 1.0, 1.0, 0.0, -1.0, 0.0));
	enclosed.set_part("pz", make_box_at(1.0, 1.0, 1.0, 0.0, 0.0, 1.0));
	enclosed.set_part("nz", make_box_at(1.0, 1.0, 1.0, 0.0, 0.0, -1.0));

	BakedScene enc_baked = tex::bake_scene(
		&enclosed,
		null,
		{ .bake = { .res = 64, .disable_ao = true }, .cull_hidden = true },
		null,
		mem
	)!!;
	defer enc_baked.free();
	test::eq(enc_baked.parts.len(), (sz)6); // "core" 100% buried and cleanly skipped

	// 5. Verify MCP eval & export accept `cull_hidden: true`.
	server::ServerHost host = { .evaluator = &ev };
	mcp::Server srv = server::new_mcp_server(&host);
	String path_mcp = "/tmp/kiln_cull_test_mcp.glb";
	defer (void)file::delete(path_mcp);

	String req = string::tformat(
		`{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"export","arguments":{"path":"%s","merge":true,"cull_hidden":true}}}`,
		path_mcp
	);
	String resp_str = srv.handle_message(req);
	defer alloc::free(mem, resp_str);
	Object* resp = json::parse(mem, resp_str)!!;
	defer resp.free();
	String payload_str = resp.get("result")!!.get("content")!!.get_at(0).get_string("text")!!;
	Object* payload = json::parse(mem, payload_str)!!;
	defer payload.free();
	test::eq(payload.get_bool("ok")!!, true);
	test::eq(payload.get_int("triangles")!!, 36);
}

fn void test_cull_zero_memory_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	// 1. Direct cull_contact_faces + cull_scene_part_contacts + opaque mask.
	{
		mesh::Scene sc;
		sc.init(&tracker);
		defer sc.free();

		MaterialDef glass = mesh::default_material();
		glass.name = "glass";
		glass.transmission = 0.9f;
		MatId m_glass = sc.upsert_material(glass);

		PolyMesh a = make_box_at(1.0, 1.0, 1.0, 0.0, 0.5, 0.0, &tracker);
		PolyMesh b = make_box_at(1.0, 1.0, 1.0, 0.0, 1.5, 0.0, &tracker);
		PolyMesh c = make_box_at(1.0, 1.0, 1.0, 0.0, -0.5, 0.0, &tracker);
		c.set_material(m_glass);

		sc.set_part("a", a);
		sc.set_part("b", b);
		sc.set_part("c", c);

		PolyMesh work = sc.parts[0].mesh.clone(&tracker);
		CullStats st = mesh::cull_scene_part_contacts(&sc, 0, &work);
		test::eq(st.faces_culled, (sz)1); // b culls top; glass c does not cull bottom
		work.free();

		// Merged bake + multi-part bake with cull_hidden=true under TrackingAllocator.
		BakedScene b_merged = tex::bake_scene(
			&sc,
			null,
			{ .bake = { .res = 64, .ao_samples = 4 }, .merge_all = true, .cull_hidden = true },
			null,
			&tracker
		)!!;
		test::gt(b_merged.parts.len(), (sz)0);
		b_merged.free();

		BakedScene b_multi = tex::bake_scene(
			&sc,
			null,
			{ .bake = { .res = 64, .disable_ao = true }, .cull_hidden = true },
			null,
			&tracker
		)!!;
		test::eq(b_multi.parts.len(), (sz)3);
		b_multi.free();
	}

	// 2. DSL cull_contacts() (happy path + error rollback) under TrackingAllocator.
	{
		Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		EvalResult r1 = ev.eval(
			"base = box(1) | ground()\n"
			"top = box(1) | on(base) | cull_contacts(\"base\")\n"
			"pair = merge(box(1) | ground(), box(1) | move(0, 1.5, 0)) | cull_contacts(eps=0.002)\n"
		);
		test::eq(r1.ok, true);
		r1.free();

		EvalResult r2 = ev.eval("bad = box(1) | cull_contacts(eps=-1)");
		test::eq(r2.ok, false);
		r2.free();
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}
