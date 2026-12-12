module kiln_lod_test_helpers;

import std::collections::object;
import std::encoding::json;
import std::io::file;
import gltf;
import mcp;

struct LodPackedVec2
{
	float u;
	float v;
}

struct LodPackedU16Vec2
{
	ushort u;
	ushort v;
}

fn uint read_le32(char[] buf, sz off)
{
	return (uint)buf[off]
		| ((uint)buf[off + 1] << 8)
		| ((uint)buf[off + 2] << 16)
		| ((uint)buf[off + 3] << 24);
}

fn Object* parse_glb_json(String path, Allocator allocator)
{
	char[] raw = file::load(allocator, path)!!;
	defer alloc::free(allocator, raw);
	assert(raw.len >= 28, "GLB file too short");
	assert(raw[:4] == "glTF", "Bad GLB magic");
	uint json_len = read_le32(raw, 12);
	assert(raw[16:4] == "JSON", "Expected JSON chunk");
	assert((sz)20 + (sz)json_len <= raw.len, "Truncated GLB JSON chunk");
	return json::parse(allocator, (String)raw[20:(sz)json_len])!!;
}

fn bool json_array_has_string(Object* root, String key, String want)
{
	Object*? arr = root.get(key);
	if (catch arr) return false;
	for (sz i = 0; i < arr.get_len(); i++)
	{
		if (try s = arr.get_string_at(i))
		{
			if (s == want) return true;
		}
	}
	return false;
}

fn gltf::Node* find_node(gltf::Gltf* doc, String name)
{
	foreach (&n : doc.nodes)
	{
		if (n.name == name) return n;
	}
	return null;
}

fn sz mesh_tri_count(gltf::Gltf* doc, int mesh_idx)
{
	if (mesh_idx < 0 || (sz)mesh_idx >= doc.meshes.len()) return 0;
	sz total = 0;
	gltf::Mesh* m = doc.meshes.get_ref((sz)mesh_idx);
	foreach (&p : m.primitives)
	{
		if (try idx_acc = p.attributes["indices"])
		{
			total += (sz)doc.accessors[idx_acc].count / 3;
		}
		else if (try pos_acc = p.attributes["POSITION"])
		{
			total += (sz)doc.accessors[pos_acc].count / 3;
		}
	}
	return total;
}

fn sz node_subtree_tris(gltf::Gltf* doc, gltf::Node* node)
{
	if (node == null) return 0;
	sz total = mesh_tri_count(doc, node.mesh);
	foreach (child_idx : node.children)
	{
		if ((sz)child_idx < doc.nodes.len())
		{
			total += node_subtree_tris(doc, doc.nodes.get_ref((sz)child_idx));
		}
	}
	return total;
}

fn Object* rpc_call(mcp::Server* srv, String req_json)
{
	String resp = srv.handle_message(req_json);
	defer alloc::free(mem, resp);
	return json::parse(mem, resp)!!;
}

fn String get_rpc_text(Object* rpc_resp)
{
	Object* res = rpc_resp.get("result")!!;
	Object* content = res.get("content")!!;
	return content.get_at(0).get_string("text")!!;
}

module kiln::lod_test @test;

import std::collections::object;
import std::core::test;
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
import kiln_lod_test_helpers;

const String KHR_QUANT = "KHR_mesh_quantization";

// 1. Unbaked LOD chain (single high-poly sphere AND merged multi-part scene).
fn void test_unbaked_lod_chain_single_and_merged()
{
	// 1a. High-poly sphere (segs=24, rings=16 -> 768 tris) with lods=3.
	{
		String p_single = "/tmp/kiln_lod_sphere_single.glb";
		String p_lods = "/tmp/kiln_lod_sphere_lods3.glb";
		defer (void)file::delete(p_single);
		defer (void)file::delete(p_lods);

		lang::Evaluator ev;
		ev.init(mem);
		defer ev.free();

		EvalResult r = ev.eval(
`material brass = color("#c89b3c") | metallic(0.92) | roughness(0.25)
ball = sphere(0.6, segs=24, rings=16) | move(0, 0.6, 0) | mat(brass) | smooth(60)
`);
		assert(r.ok, "Eval failed: %s", r.error);
		r.free();

		GlbExportStats st0 = glb::export_glb(&ev.scene, p_single)!!;
		GlbExportStats st3 = glb::export_glb(&ev.scene, p_lods, { .lods = 3 })!!;

		test::eq(st0.nodes, (sz)1);
		test::eq(st3.nodes, (sz)3);
		test::eq(st3.meshes, (sz)3);
		test::eq(st3.materials, st0.materials);

		GltfStream s0 = gltf::open(p_single)!!;
		defer s0.close();
		GltfStream s3 = gltf::open(p_lods)!!;
		defer s3.close();

		test::eq(s3.gltf.materials.len(), s0.gltf.materials.len());
		test::eq(kiln_lod_test_helpers::find_node(&s3.gltf, "ball"), (gltf::Node*)null);

		gltf::Node* n0 = kiln_lod_test_helpers::find_node(&s3.gltf, "ball_LOD0");
		gltf::Node* n1 = kiln_lod_test_helpers::find_node(&s3.gltf, "ball_LOD1");
		gltf::Node* n2 = kiln_lod_test_helpers::find_node(&s3.gltf, "ball_LOD2");
		assert(n0 != null && n1 != null && n2 != null, "Expected ball_LOD0, ball_LOD1, ball_LOD2");

		sz t0 = kiln_lod_test_helpers::mesh_tri_count(&s3.gltf, n0.mesh);
		sz t1 = kiln_lod_test_helpers::mesh_tri_count(&s3.gltf, n1.mesh);
		sz t2 = kiln_lod_test_helpers::mesh_tri_count(&s3.gltf, n2.mesh);
		test::eq(t0, st0.triangles);
		test::eq(t0, (sz)720);
		test::gt(t0, t1);
		test::gt(t1, t2);
		test::gt(t2, (sz)0);
	}

	// 1b. Merged multi-part scene (`merge_all: true, lods: 3`).
	{
		String p_m0 = "/tmp/kiln_lod_merged_single.glb";
		String p_m3 = "/tmp/kiln_lod_merged_lods3.glb";
		defer (void)file::delete(p_m0);
		defer (void)file::delete(p_m3);

		lang::Evaluator ev;
		ev.init(mem);
		defer ev.free();

		EvalResult r = ev.eval(
`material steel = color("#88929b") | metallic(0.85) | roughness(0.32)
material copper = color("#b86b42") | metallic(0.95) | roughness(0.28)
orb = sphere(0.5, segs=24, rings=16) | ground() | mat(steel)
ring = torus(0.7, 0.14, major_segs=28, minor_segs=14) | move(0, 0.5, 0) | mat(copper)
`);
		assert(r.ok, "Eval failed: %s", r.error);
		r.free();

		GlbExportStats st0 = glb::export_glb(&ev.scene, p_m0, { .merge_all = true })!!;
		GlbExportStats st3 = glb::export_glb(&ev.scene, p_m3, { .merge_all = true, .lods = 3 })!!;
		test::eq(st3.nodes, (sz)3);
		test::eq(st3.meshes, (sz)3);
		test::eq(st3.materials, st0.materials);

		GltfStream s3 = gltf::open(p_m3)!!;
		defer s3.close();
		gltf::Node* n0 = kiln_lod_test_helpers::find_node(&s3.gltf, "scene_LOD0");
		gltf::Node* n1 = kiln_lod_test_helpers::find_node(&s3.gltf, "scene_LOD1");
		gltf::Node* n2 = kiln_lod_test_helpers::find_node(&s3.gltf, "scene_LOD2");
		assert(n0 != null && n1 != null && n2 != null, "Expected scene_LOD0..2");

		sz t0 = kiln_lod_test_helpers::mesh_tri_count(&s3.gltf, n0.mesh);
		sz t1 = kiln_lod_test_helpers::mesh_tri_count(&s3.gltf, n1.mesh);
		sz t2 = kiln_lod_test_helpers::mesh_tri_count(&s3.gltf, n2.mesh);
		test::gt(t0, t1);
		test::gt(t1, t2);
		test::gt(t2, (sz)0);
		test::eq(s3.gltf.materials.len(), (sz)2);
	}
}

// 2. Baked LOD chain (`lods: 3`) with zero texture/material duplication, UV bounds, and tangents.
fn void test_baked_lod_chain_shares_textures_uvs_and_tangents()
{
	String p_single = "/tmp/kiln_lod_baked_single.glb";
	String p_lods = "/tmp/kiln_lod_baked_lods3.glb";
	String p_merged = "/tmp/kiln_lod_baked_merged_lods3.glb";
	String p_export_merged = "/tmp/kiln_lod_baked_exp_merged_lods3.glb";
	defer (void)file::delete(p_single);
	defer (void)file::delete(p_lods);
	defer (void)file::delete(p_merged);
	defer (void)file::delete(p_export_merged);

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult r = ev.eval(
`material stone = pbr(color="#7a746c", rough=0.72, metal=0.05) | panel_lines(scale=3, depth=0.12)
material trim = pbr(color="#c29a42", rough=0.30, metal=0.90) | bump(0.05)
statue = sphere(0.55, segs=24, rings=16) | ground() | mat(stone) | mat(trim, faces=top)
plinth = cyl(0.45, 0.25, segs=20) | move(1.5, 0.125, 0) | mat(stone)
`);
	assert(r.ok, "Eval failed: %s", r.error);
	r.free();

	tex::BakedScene baked0 = tex::bake_scene(&ev.scene, &ev.tex_programs, {
		.bake = { .res = 32, .disable_ao = true },
		.lods = 0,
	}, null, mem)!!;
	defer baked0.free();

	tex::BakedScene baked3 = tex::bake_scene(&ev.scene, &ev.tex_programs, {
		.bake = { .res = 32, .disable_ao = true },
		.lods = 3,
	}, null, mem)!!;
	defer baked3.free();

	// Each baked part holds 2 extra LOD meshes (LOD1, LOD2) while `tri` stays LOD0.
	test::eq(baked0.parts[0].lods.len(), (sz)0);
	test::eq(baked3.parts[0].lods.len(), (sz)2);
	test::eq(baked3.parts[1].lods.len(), (sz)2);

	(void)glb::export_glb(&ev.scene, p_single, { .baked = &baked0 })!!;
	GlbExportStats st3 = glb::export_glb(&ev.scene, p_lods, { .baked = &baked3, .lods = 3 })!!;

	GltfStream s0 = gltf::open(p_single)!!;
	defer s0.close();
	s0.load_all_buffers()!!;

	GltfStream s3 = gltf::open(p_lods)!!;
	defer s3.close();
	s3.load_all_buffers()!!;

	// CRITICAL: exact same images, textures, and materials count (zero texture duplication!).
	test::eq(s3.gltf.images.len(), s0.gltf.images.len());
	test::eq(s3.gltf.textures.len(), s0.gltf.textures.len());
	test::eq(s3.gltf.materials.len(), s0.gltf.materials.len());
	test::eq(st3.materials, s0.gltf.materials.len());
	test::gt(s3.gltf.images.len(), (sz)0);

	// Verify statue_LOD0..2 exist with strictly decreasing triangle counts.
	gltf::Node* st_n0 = kiln_lod_test_helpers::find_node(&s3.gltf, "statue_LOD0");
	gltf::Node* st_n1 = kiln_lod_test_helpers::find_node(&s3.gltf, "statue_LOD1");
	gltf::Node* st_n2 = kiln_lod_test_helpers::find_node(&s3.gltf, "statue_LOD2");
	assert(st_n0 != null && st_n1 != null && st_n2 != null, "Expected statue_LOD0..2");

	sz t0 = kiln_lod_test_helpers::mesh_tri_count(&s3.gltf, st_n0.mesh);
	sz t1 = kiln_lod_test_helpers::mesh_tri_count(&s3.gltf, st_n1.mesh);
	sz t2 = kiln_lod_test_helpers::mesh_tri_count(&s3.gltf, st_n2.mesh);
	test::gt(t0, t1);
	test::gt(t1, t2);
	test::gt(t2, (sz)0);

	// Verify EVERY LOD primitive across every mesh has TEXCOORD_0 (in [0, 1]^2) and TANGENT.
	test::eq(s3.gltf.meshes.len(), (sz)6); // 2 parts * 3 LODs
	foreach (&m : s3.gltf.meshes)
	{
		test::gt(m.primitives.len(), (sz)0);
		foreach (&prim : m.primitives)
		{
			sz uv_idx = prim.attributes["TEXCOORD_0"]!!;
			sz tan_idx = prim.attributes["TANGENT"]!!;
			gltf::Accessor uv_acc = s3.gltf.accessors[uv_idx];
			gltf::Accessor tan_acc = s3.gltf.accessors[tan_idx];
			test::eq(uv_acc.type, gltf::AccessorType.VEC2);
			test::eq(tan_acc.type, gltf::AccessorType.VEC4);
			test::eq(tan_acc.count, uv_acc.count);

			for (sz vi = 0; vi < (sz)uv_acc.count; vi++)
			{
				LodPackedVec2 uv = s3.@cast_buffer(uv_acc, vi, LodPackedVec2);
				test::ge(uv.u, -1e-4f);
				test::le(uv.u, 1.0001f);
				test::ge(uv.v, -1e-4f);
				test::le(uv.v, 1.0001f);
			}
		}
	}

	// Verify `merge_all: true` on non-merged `BakedScene` (`!baked.merged`) shares textures across merged_LOD0..2.
	(void)glb::export_glb(&ev.scene, p_export_merged, { .baked = &baked3, .merge_all = true, .lods = 3 })!!;
	GltfStream sm_exp = gltf::open(p_export_merged)!!;
	defer sm_exp.close();
	test::eq(sm_exp.gltf.images.len(), s0.gltf.images.len());
	test::eq(sm_exp.gltf.materials.len(), s0.gltf.materials.len());
	gltf::Node* em0 = kiln_lod_test_helpers::find_node(&sm_exp.gltf, "merged_LOD0");
	gltf::Node* em1 = kiln_lod_test_helpers::find_node(&sm_exp.gltf, "merged_LOD1");
	gltf::Node* em2 = kiln_lod_test_helpers::find_node(&sm_exp.gltf, "merged_LOD2");
	assert(em0 != null && em1 != null && em2 != null, "Expected merged_LOD0..2");
	test::gt(kiln_lod_test_helpers::mesh_tri_count(&sm_exp.gltf, em0.mesh),
		kiln_lod_test_helpers::mesh_tri_count(&sm_exp.gltf, em1.mesh));
	test::gt(kiln_lod_test_helpers::mesh_tri_count(&sm_exp.gltf, em1.mesh),
		kiln_lod_test_helpers::mesh_tri_count(&sm_exp.gltf, em2.mesh));

	// Verify `baked.merged == true` path (`merged_LOD0..2`) shares textures with zero duplication.
	tex::BakedScene bm0 = tex::bake_scene(&ev.scene, &ev.tex_programs, {
		.bake = { .res = 32, .disable_ao = true },
		.merge_all = true,
	}, null, mem)!!;
	defer bm0.free();
	tex::BakedScene bm3 = tex::bake_scene(&ev.scene, &ev.tex_programs, {
		.bake = { .res = 32, .disable_ao = true },
		.merge_all = true,
		.lods = 3,
	}, null, mem)!!;
	defer bm3.free();

	String p_bm0 = "/tmp/kiln_lod_premerged_single.glb";
	defer (void)file::delete(p_bm0);
	(void)glb::export_glb(&ev.scene, p_bm0, { .baked = &bm0 })!!;
	(void)glb::export_glb(&ev.scene, p_merged, { .baked = &bm3, .lods = 3 })!!;

	GltfStream s_bm0 = gltf::open(p_bm0)!!;
	defer s_bm0.close();
	GltfStream s_bm3 = gltf::open(p_merged)!!;
	defer s_bm3.close();
	test::eq(s_bm3.gltf.images.len(), s_bm0.gltf.images.len());
	test::eq(s_bm3.gltf.materials.len(), s_bm0.gltf.materials.len());
	gltf::Node* bm_n0 = kiln_lod_test_helpers::find_node(&s_bm3.gltf, "merged_LOD0");
	gltf::Node* bm_n1 = kiln_lod_test_helpers::find_node(&s_bm3.gltf, "merged_LOD1");
	gltf::Node* bm_n2 = kiln_lod_test_helpers::find_node(&s_bm3.gltf, "merged_LOD2");
	assert(bm_n0 != null && bm_n1 != null && bm_n2 != null);
	test::gt(kiln_lod_test_helpers::mesh_tri_count(&s_bm3.gltf, bm_n0.mesh),
		kiln_lod_test_helpers::mesh_tri_count(&s_bm3.gltf, bm_n1.mesh));
	test::gt(kiln_lod_test_helpers::mesh_tri_count(&s_bm3.gltf, bm_n1.mesh),
		kiln_lod_test_helpers::mesh_tri_count(&s_bm3.gltf, bm_n2.mesh));
}

// 3. Composition: lods=3 + quantize + cull_hidden + BOX / CONVEX colliders + import_glb round-trip.
fn void test_lods_compose_with_quantize_cull_hidden_and_colliders()
{
	String p_box = "/tmp/kiln_lod_comp_box.glb";
	String p_cvx = "/tmp/kiln_lod_comp_convex.glb";
	defer (void)file::delete(p_box);
	defer (void)file::delete(p_cvx);

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	// Two flush touching solids: culling drops flush contact faces while collider stays watertight on LOD0 only.
	EvalResult r = ev.eval(
`material alloy = pbr(color="#5b6875", rough=0.38, metal=0.75)
base = cyl(0.55, 0.4, segs=24) | ground() | mat(alloy)
dome = sphere(0.55, segs=24, rings=16) | bisect((0, 1, 0), 0, clear_inner=true) | move(0, 0.4, 0) | mat(alloy)
`);
	assert(r.ok, "Eval failed: %s", r.error);
	r.free();

	tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
		.bake = { .res = 32, .disable_ao = true },
		.merge_all = true,
		.cull_hidden = true,
		.lods = 3,
	}, null, mem)!!;
	defer baked.free();

	GlbExportStats st_box = glb::export_glb(&ev.scene, p_box, {
		.baked = &baked,
		.merge_all = true,
		.cull_hidden = true,
		.quantize = true,
		.collider_mode = BOX,
		.lods = 3,
	})!!;
	GlbExportStats st_cvx = glb::export_glb(&ev.scene, p_cvx, {
		.baked = &baked,
		.merge_all = true,
		.cull_hidden = true,
		.quantize = true,
		.collider_mode = CONVEX,
		.lods = 3,
	})!!;

	// Collider MUST appear strictly once (attached to LOD0 only, never duplicated on LOD1/LOD2).
	test::eq(st_box.colliders, (sz)1);
	test::eq(st_box.meshes, (sz)3);
	test::eq(st_cvx.colliders, (sz)1);
	test::eq(st_cvx.collider_meshes, (sz)1);
	test::eq(st_cvx.meshes, (sz)3);

	// Verify KHR_mesh_quantization metadata and quantized accessors on all 3 LODs.
	Object* j_box = kiln_lod_test_helpers::parse_glb_json(p_box, mem);
	defer j_box.free();
	test::eq(kiln_lod_test_helpers::json_array_has_string(j_box, "extensionsUsed", KHR_QUANT), true);
	test::eq(kiln_lod_test_helpers::json_array_has_string(j_box, "extensionsRequired", KHR_QUANT), true);

	GltfStream s_box = gltf::open(p_box)!!;
	defer s_box.close();
	s_box.load_all_buffers()!!;
	test::eq(s_box.gltf.colliders.len(), (sz)1);
	test::eq(s_box.gltf.shapes.len(), (sz)1);
	test::eq(s_box.gltf.shapes[0].type, gltf::ShapeType.BOX);

	gltf::Node* l0 = kiln_lod_test_helpers::find_node(&s_box.gltf, "merged_LOD0");
	gltf::Node* l1 = kiln_lod_test_helpers::find_node(&s_box.gltf, "merged_LOD1");
	gltf::Node* l2 = kiln_lod_test_helpers::find_node(&s_box.gltf, "merged_LOD2");
	assert(l0 != null && l1 != null && l2 != null);
	// LOD1 and LOD2 must have no collider attached.
	test::eq(l1.has_collider(), false);
	test::eq(l2.has_collider(), false);
	test::eq(l1.children.len(), (sz)0);
	test::eq(l2.children.len(), (sz)0);

	// Every visual mesh uses SHORT normalized POSITION and USHORT normalized TEXCOORD_0.
	foreach (&m : s_box.gltf.meshes)
	{
		foreach (&prim : m.primitives)
		{
			gltf::Accessor pos_acc = s_box.gltf.accessors[prim.attributes["POSITION"]!!];
			gltf::Accessor nrm_acc = s_box.gltf.accessors[prim.attributes["NORMAL"]!!];
			gltf::Accessor uv_acc = s_box.gltf.accessors[prim.attributes["TEXCOORD_0"]!!];
			gltf::Accessor tan_acc = s_box.gltf.accessors[prim.attributes["TANGENT"]!!];
			test::eq(pos_acc.data_type, gltf::DataType.SHORT);
			test::eq(pos_acc.normalize, true);
			test::eq(nrm_acc.data_type, gltf::DataType.ICHAR);
			test::eq(nrm_acc.normalize, true);
			test::eq(uv_acc.data_type, gltf::DataType.USHORT);
			test::eq(uv_acc.normalize, true);
			test::eq(tan_acc.data_type, gltf::DataType.ICHAR);
			test::eq(tan_acc.normalize, true);
		}
	}

	// Verify CONVEX GLB has exactly 1 collider (convex hull) and 4 glTF meshes (3 visual LODs + 1 hull).
	GltfStream s_cvx = gltf::open(p_cvx)!!;
	defer s_cvx.close();
	test::eq(s_cvx.gltf.colliders.len(), (sz)1);
	test::eq(s_cvx.gltf.colliders[0].convex_hull, true);
	test::eq(s_cvx.gltf.meshes.len(), (sz)4);

	// Round-trip ALL 3 LODs via `glb::import_glb`: unfiltered imports LOD0 only; named imports load each LOD.
	PolyMesh imp_def = glb::import_glb(p_box, null, { .weld = false, .import_materials = false })!!;
	defer imp_def.free();
	PolyMesh imp0 = glb::import_glb(p_box, null, { .weld = false, .import_materials = false, .node_name = "merged_LOD0" })!!;
	defer imp0.free();
	PolyMesh imp1 = glb::import_glb(p_box, null, { .weld = false, .import_materials = false, .node_name = "merged_LOD1" })!!;
	defer imp1.free();
	PolyMesh imp2 = glb::import_glb(p_box, null, { .weld = false, .import_materials = false, .node_name = "merged_LOD2" })!!;
	defer imp2.free();

	test::eq(imp_def.faces.len(), imp0.faces.len());
	test::gt(imp0.faces.len(), imp1.faces.len());
	test::gt(imp1.faces.len(), imp2.faces.len());
	test::gt(imp2.faces.len(), (sz)0);

	// Dequantized world bounds match the original [0, 0.95] height across all 3 LODs.
	Aabb3d b0 = imp0.aabb();
	Aabb3d b1 = imp1.aabb();
	Aabb3d b2 = imp2.aabb();
	test::eq_approx(b0.min.y, 0.0, delta: 1e-2);
	test::eq_approx(b0.max.y, 0.95, delta: 2e-2);
	test::eq_approx(b1.min.y, 0.0, delta: 2e-2);
	test::eq_approx(b1.max.y, 0.95, delta: 4e-2);
	test::eq_approx(b2.min.y, 0.0, delta: 3e-2);
	test::eq_approx(b2.max.y, 0.95, delta: 6e-2);
}

// 4. Validation, edge cases (`lods: 1`, invalid `lods`/`lod_ratio`), MCP integration, and zero leaks.
fn void test_lods_validation_mcp_and_zero_leaks()
{
	// 4a. `lods: 1` produces standard `<name>` with no `_LOD0` suffix, and invalid args are rejected.
	{
		String p_unbaked1 = "/tmp/kiln_lod_one_unbaked.glb";
		String p_baked1 = "/tmp/kiln_lod_one_baked.glb";
		defer (void)file::delete(p_unbaked1);
		defer (void)file::delete(p_baked1);

		lang::Evaluator ev;
		ev.init(mem);
		defer ev.free();
		EvalResult r = ev.eval("orb = sphere(0.5, segs=16, rings=10) | ground()");
		assert(r.ok, "Eval failed: %s", r.error);
		r.free();

		(void)glb::export_glb(&ev.scene, p_unbaked1, { .lods = 1 })!!;
		GltfStream su1 = gltf::open(p_unbaked1)!!;
		defer su1.close();
		assert(kiln_lod_test_helpers::find_node(&su1.gltf, "orb") != null, "Expected bare node name 'orb'");
		test::eq(kiln_lod_test_helpers::find_node(&su1.gltf, "orb_LOD0"), (gltf::Node*)null);

		tex::BakedScene b1 = tex::bake_scene(&ev.scene, &ev.tex_programs, {
			.bake = { .res = 32, .disable_ao = true },
			.lods = 1,
		}, null, mem)!!;
		defer b1.free();
		test::eq(b1.parts[0].lods.len(), (sz)0);
		(void)glb::export_glb(&ev.scene, p_baked1, { .baked = &b1, .lods = 1 })!!;
		GltfStream sb1 = gltf::open(p_baked1)!!;
		defer sb1.close();
		assert(kiln_lod_test_helpers::find_node(&sb1.gltf, "orb") != null, "Expected bare baked node 'orb'");
		test::eq(kiln_lod_test_helpers::find_node(&sb1.gltf, "orb_LOD0"), (gltf::Node*)null);

		// Invalid `lods` and `lod_ratio` rejected cleanly in both `bake_scene` and `export_glb`.
		test::@error(
			tex::bake_scene(&ev.scene, &ev.tex_programs, { .bake = { .res = 32, .disable_ao = true }, .lods = 9 }, null, mem),
			tex::BAKE_INVALID_ARGS
		);
		test::@error(
			tex::bake_scene(&ev.scene, &ev.tex_programs, { .bake = { .res = 32, .disable_ao = true }, .lods = 3, .lod_ratio = 0.02 }, null, mem),
			tex::BAKE_INVALID_ARGS
		);
		test::@error(
			tex::bake_scene(&ev.scene, &ev.tex_programs, { .bake = { .res = 32, .disable_ao = true }, .lods = 3, .lod_ratio = 0.99 }, null, mem),
			tex::BAKE_INVALID_ARGS
		);
		test::@error(
			glb::export_glb(&ev.scene, p_unbaked1, { .lods = 9 }),
			glb::EXPORT_INVALID_ARGS
		);
		test::@error(
			glb::export_glb(&ev.scene, p_unbaked1, { .lods = 3, .lod_ratio = 0.99 }),
			glb::EXPORT_INVALID_ARGS
		);
	}

	// 4b. MCP `eval` and `export` with valid & invalid `lods`.
	{
		String p_mcp_exp = "/tmp/kiln_lod_mcp_export.glb";
		String p_mcp_eval = "/tmp/kiln_lod_mcp_eval.glb";
		defer (void)file::delete(p_mcp_exp);
		defer (void)file::delete(p_mcp_eval);

		lang::Evaluator ev;
		ev.init(mem);
		defer ev.free();

		server::ServerHost host = { .evaluator = &ev };
		mcp::Server srv = server::new_mcp_server(&host);

		// Valid MCP `eval` with `export_path` and `lods: 3` + `bake_res: 32`.
		Object* eval_resp = kiln_lod_test_helpers::rpc_call(
			&srv,
			`{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"eval","arguments":{`
			`"code":"material m = pbr(\"#6a7b8c\", rough=0.4)\nball = sphere(0.5, segs=20, rings=12) | ground() | mat(m)",`
			`"preview":false,"export_path":"/tmp/kiln_lod_mcp_eval.glb","bake_res":32,"ao_samples":0,"lods":3}}}`
		);
		defer eval_resp.free();
		Object* eval_data = json::parse(mem, kiln_lod_test_helpers::get_rpc_text(eval_resp))!!;
		defer eval_data.free();
		test::eq(eval_data.get_bool("ok")!!, true);
		test::eq(eval_data.get("exported")!!.get_int("nodes")!!, 3);
		test::eq(eval_data.get("exported")!!.get_int("meshes")!!, 3);
		test::eq(eval_data.get("exported")!!.get_int("materials")!!, 1);

		// Valid MCP `export` with `lods: 3`.
		Object* exp_resp = kiln_lod_test_helpers::rpc_call(
			&srv,
			`{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"export","arguments":{`
			`"path":"/tmp/kiln_lod_mcp_export.glb","lods":3,"collider":"box"}}}`
		);
		defer exp_resp.free();
		Object* exp_data = json::parse(mem, kiln_lod_test_helpers::get_rpc_text(exp_resp))!!;
		defer exp_data.free();
		test::eq(exp_data.get_bool("ok")!!, true);
		test::eq(exp_data.get_int("nodes")!!, 3);
		test::eq(exp_data.get_int("meshes")!!, 3);
		test::eq(exp_data.get_int("colliders")!!, 1);

		// Invalid MCP `lods: -1` and `lods: 9` rejected with JSON-RPC error.
		Object* bad_neg = kiln_lod_test_helpers::rpc_call(
			&srv,
			`{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"export","arguments":{`
			`"path":"/tmp/kiln_lod_mcp_export.glb","lods":-1}}}`
		);
		defer bad_neg.free();
		test::eq(bad_neg.has_key("error"), true);

		Object* bad_hi = kiln_lod_test_helpers::rpc_call(
			&srv,
			`{"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"export","arguments":{`
			`"path":"/tmp/kiln_lod_mcp_export.glb","lods":9}}}`
		);
		defer bad_hi.free();
		test::eq(bad_hi.has_key("error"), true);

		Object* bad_eval_hi = kiln_lod_test_helpers::rpc_call(
			&srv,
			`{"jsonrpc":"2.0","id":5,"method":"tools/call","params":{"name":"eval","arguments":{`
			`"code":"b = box(1)","preview":false,"lods":9}}}`
		);
		defer bad_eval_hi.free();
		test::eq(bad_eval_hi.has_key("error"), true);
	}

	// 4c. Zero memory leaks under TrackingAllocator across bake + export + import with `lods: 3`.
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	String p_leak_unbaked = "/tmp/kiln_lod_leak_unbaked.glb";
	String p_leak_baked = "/tmp/kiln_lod_leak_baked.glb";
	String p_leak_merged = "/tmp/kiln_lod_leak_merged.glb";
	defer (void)file::delete(p_leak_unbaked);
	defer (void)file::delete(p_leak_baked);
	defer (void)file::delete(p_leak_merged);

	mem::@scoped(&tracker)
	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		EvalResult r = ev.eval(
`material m = pbr(color="#556677", rough=0.45, metal=0.5)
a = sphere(0.5, segs=18, rings=12) | ground() | mat(m) | collider("sphere")
b = cyl(0.3, 0.5, segs=16) | move(1.2, 0.25, 0) | mat(m) | collider("box")
`);
		assert(r.ok, "Eval failed: %s", r.error);
		r.free();

		(void)glb::export_glb(&ev.scene, p_leak_unbaked, {
			.merge_all = true,
			.cull_hidden = true,
			.quantize = true,
			.lods = 3,
		})!!;

		tex::BakedScene baked_multi = tex::bake_scene(&ev.scene, &ev.tex_programs, {
			.bake = { .res = 32, .disable_ao = true },
			.cull_hidden = true,
			.lods = 3,
		}, null, &tracker)!!;
		defer baked_multi.free();

		(void)glb::export_glb(&ev.scene, p_leak_baked, {
			.baked = &baked_multi,
			.quantize = true,
			.lods = 3,
		})!!;

		(void)glb::export_glb(&ev.scene, p_leak_merged, {
			.baked = &baked_multi,
			.merge_all = true,
			.quantize = true,
			.collider_mode = CONVEX,
			.lods = 3,
		})!!;

		PolyMesh imp = glb::import_glb(p_leak_merged, null, { .node_name = "merged_LOD1" }, allocator: &tracker)!!;
		defer imp.free();
		test::gt(imp.faces.len(), (sz)0);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

// 5. Part-filtered LODs, authored compound colliders on merged LOD0 only, MESH collider, and 5-LOD import filtering.
fn void test_lods_part_filter_authored_colliders_and_high_lod_import()
{
	String p_part_baked = "/tmp/kiln_lod_part_baked.glb";
	String p_part_unbaked = "/tmp/kiln_lod_part_unbaked.glb";
	String p_authored = "/tmp/kiln_lod_authored_cols.glb";
	String p_five = "/tmp/kiln_lod_five.glb";
	defer (void)file::delete(p_part_baked);
	defer (void)file::delete(p_part_unbaked);
	defer (void)file::delete(p_authored);
	defer (void)file::delete(p_five);

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult r = ev.eval(
`material m = pbr(color="#7a8590", rough=0.42, metal=0.6)
orb = sphere(0.5, segs=24, rings=16) | ground() | mat(m) | collider("sphere")
ped = cyl(0.45, 0.3, segs=20) | move(1.5, 0.15, 0) | mat(m) | collider("box")
`);
	assert(r.ok, "Eval failed: %s", r.error);
	r.free();

	// 5a. Part-filtered unbaked + baked with MESH collider override & quantization.
	GlbExportStats st_pu = glb::export_glb(&ev.scene, p_part_unbaked, {
		.part_name = "orb",
		.lods = 3,
		.quantize = true,
		.collider_mode = MESH,
	})!!;
	test::eq(st_pu.nodes, (sz)3);
	test::eq(st_pu.meshes, (sz)3);
	test::eq(st_pu.colliders, (sz)1);
	test::eq(st_pu.collider_meshes, (sz)1);

	tex::BakedScene b_part = tex::bake_scene(&ev.scene, &ev.tex_programs, {
		.bake = { .res = 32, .disable_ao = true },
		.part_name = "orb",
		.lods = 3,
	}, null, mem)!!;
	defer b_part.free();
	GlbExportStats st_pb = glb::export_glb(&ev.scene, p_part_baked, {
		.baked = &b_part,
		.part_name = "orb",
		.lods = 3,
		.quantize = true,
		.collider_mode = MESH,
	})!!;
	test::eq(st_pb.nodes, (sz)3);
	test::eq(st_pb.meshes, (sz)3);
	test::eq(st_pb.colliders, (sz)1);
	test::eq(st_pb.collider_meshes, (sz)1);
	test::eq(st_pb.materials, (sz)1);

	// 5b. Baked pre-merged with authored per-part colliders (`sphere` + `box`) + quantize + lods=3.
	tex::BakedScene b_merged = tex::bake_scene(&ev.scene, &ev.tex_programs, {
		.bake = { .res = 32, .disable_ao = true },
		.merge_all = true,
		.lods = 3,
	}, null, mem)!!;
	defer b_merged.free();
	GlbExportStats st_auth = glb::export_glb(&ev.scene, p_authored, {
		.baked = &b_merged,
		.quantize = true,
		.lods = 3,
	})!!;
	// Exactly 2 authored colliders attached ONLY to merged_LOD0 (never duplicated to LOD1/LOD2).
	test::eq(st_auth.colliders, (sz)2);
	test::eq(st_auth.nodes, (sz)3);
	test::eq(st_auth.meshes, (sz)3);

	GltfStream s_auth = gltf::open(p_authored)!!;
	defer s_auth.close();
	gltf::Node* am0 = kiln_lod_test_helpers::find_node(&s_auth.gltf, "merged_LOD0");
	gltf::Node* am1 = kiln_lod_test_helpers::find_node(&s_auth.gltf, "merged_LOD1");
	gltf::Node* am2 = kiln_lod_test_helpers::find_node(&s_auth.gltf, "merged_LOD2");
	assert(am0 != null && am1 != null && am2 != null);
	test::eq(am0.children.len(), (sz)3); // merged_LOD0.mesh + orb.collider + ped.collider
	test::eq(am1.children.len(), (sz)0);
	test::eq(am2.children.len(), (sz)0);

	// 5c. 5-level LOD chain (`_LOD0.._LOD4`): default `import_glb` skips `_LOD1.._LOD4` and loads only `_LOD0`.
	GlbExportStats st5 = glb::export_glb(&ev.scene, p_five, { .part_name = "orb", .lods = 5 })!!;
	test::eq(st5.nodes, (sz)5);
	GltfStream s5 = gltf::open(p_five)!!;
	defer s5.close();
	assert(kiln_lod_test_helpers::find_node(&s5.gltf, "orb_LOD4") != null, "Expected orb_LOD4");

	PolyMesh imp_def = glb::import_glb(p_five, null, { .weld = false, .import_materials = false })!!;
	defer imp_def.free();
	PolyMesh imp_l4 = glb::import_glb(p_five, null, { .weld = false, .import_materials = false, .node_name = "orb_LOD4" })!!;
	defer imp_l4.free();
	test::eq(imp_def.faces.len(), (sz)720);
	test::lt(imp_l4.faces.len(), imp_def.faces.len());
	test::gt(imp_l4.faces.len(), (sz)0);
}

// 6. Multi-chart organic character with `lods: 3, lod_ratio: 0.40` reaches aggressive budget + MCP `lod_ratio`.
fn void test_lods_relaxed_uv_seams_aggressive_budget_and_mcp_lod_ratio()
{
	String p_baked = "/tmp/kiln_lod_multichart_baked_r40.glb";
	String p_unbaked = "/tmp/kiln_lod_multichart_unbaked_r40.glb";
	String p_mcp_exp = "/tmp/kiln_lod_mcp_ratio40_export.glb";
	String p_mcp_eval = "/tmp/kiln_lod_mcp_ratio40_eval.glb";
	defer (void)file::delete(p_baked);
	defer (void)file::delete(p_unbaked);
	defer (void)file::delete(p_mcp_exp);
	defer (void)file::delete(p_mcp_eval);

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	// Multi-chart organic flat-shaded character (~2400 tris) that previously stalled at ~55-60% on LOD2.
	EvalResult r = ev.eval(
`material bone = pbr("#d8ccb4", rough=0.72)
_ribs = [sdf_torus(0.14, 0.018) | move(0, 1.05 + i * 0.06, 0) for i in range(3)]
skeleton = sdf_capsule((0, 0.85, -0.05), (0, 1.42, -0.04), 0.032)
  | smin(sdf_sphere(0.12) | move(0, 1.56, 0.01), k=0.02)
  | smin(sdf_box(0.24, 0.10, 0.14) | move(0, 0.82, 0), k=0.03)
  | smin(sdf_capsule((0.18, 1.32, 0), (0.44, 0.95, 0.05), 0.025) | mirror(x), k=0.02)
  | smin(sdf_capsule((0.10, 0.78, 0), (0.12, 0.05, 0), 0.030) | mirror(x), k=0.02)
  | smin(_ribs[0], k=0.015) | smin(_ribs[1], k=0.015) | smin(_ribs[2], k=0.015)
  | sdf_mesh(res=46)
  | decimate(target_tris=2400)
  | flat()
  | mat(bone)
`);
	assert(r.ok, "Skeleton eval failed: %s", r.error);
	r.free();

	// 6a. Baked LODs with `lod_ratio: 0.40` -> LOD2 <= 25% of LOD0 (0.40^2 = 16%) with valid UVs & shared textures.
	tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
		.bake = { .res = 32, .disable_ao = true },
		.lods = 3,
		.lod_ratio = 0.40,
	}, null, mem)!!;
	defer baked.free();

	GlbExportStats st_b = glb::export_glb(&ev.scene, p_baked, {
		.baked = &baked,
		.lods = 3,
		.lod_ratio = 0.40,
	})!!;
	test::eq(st_b.nodes, (sz)3);
	test::eq(st_b.meshes, (sz)3);
	test::eq(st_b.materials, (sz)1);

	GltfStream sb = gltf::open(p_baked)!!;
	defer sb.close();
	sb.load_all_buffers()!!;

	gltf::Node* bn0 = kiln_lod_test_helpers::find_node(&sb.gltf, "skeleton_LOD0");
	gltf::Node* bn1 = kiln_lod_test_helpers::find_node(&sb.gltf, "skeleton_LOD1");
	gltf::Node* bn2 = kiln_lod_test_helpers::find_node(&sb.gltf, "skeleton_LOD2");
	assert(bn0 != null && bn1 != null && bn2 != null, "Expected skeleton_LOD0..2");

	sz bt0 = kiln_lod_test_helpers::mesh_tri_count(&sb.gltf, bn0.mesh);
	sz bt1 = kiln_lod_test_helpers::mesh_tri_count(&sb.gltf, bn1.mesh);
	sz bt2 = kiln_lod_test_helpers::mesh_tri_count(&sb.gltf, bn2.mesh);
	test::ge(bt0, (sz)2200);
	test::le(bt1, (sz)(bt0 * 45 / 100));
	test::le(bt2, (sz)(bt0 * 25 / 100));
	test::gt(bt2, (sz)0);

	// Verify all baked LOD UVs stay finite and inside [0, 1]^2 with valid TANGENT attributes.
	foreach (&m : sb.gltf.meshes)
	{
		foreach (&prim : m.primitives)
		{
			gltf::Accessor uv_acc = sb.gltf.accessors[prim.attributes["TEXCOORD_0"]!!];
			gltf::Accessor tan_acc = sb.gltf.accessors[prim.attributes["TANGENT"]!!];
			test::eq(tan_acc.count, uv_acc.count);
			for (sz vi = 0; vi < (sz)uv_acc.count; vi++)
			{
				LodPackedVec2 uv = sb.@cast_buffer(uv_acc, vi, LodPackedVec2);
				test::eq(math::is_finite(uv.u), true);
				test::eq(math::is_finite(uv.v), true);
				test::ge(uv.u, -1e-4f);
				test::le(uv.u, 1.0001f);
				test::ge(uv.v, -1e-4f);
				test::le(uv.v, 1.0001f);
			}
		}
	}

	// 6b. Unbaked LODs with `lod_ratio: 0.40` also hit aggressive reduction budget cleanly.
	(void)glb::export_glb(&ev.scene, p_unbaked, { .lods = 3, .lod_ratio = 0.40 })!!;
	GltfStream su = gltf::open(p_unbaked)!!;
	defer su.close();
	sz ut0 = kiln_lod_test_helpers::mesh_tri_count(&su.gltf, kiln_lod_test_helpers::find_node(&su.gltf, "skeleton_LOD0").mesh);
	sz ut1 = kiln_lod_test_helpers::mesh_tri_count(&su.gltf, kiln_lod_test_helpers::find_node(&su.gltf, "skeleton_LOD1").mesh);
	sz ut2 = kiln_lod_test_helpers::mesh_tri_count(&su.gltf, kiln_lod_test_helpers::find_node(&su.gltf, "skeleton_LOD2").mesh);
	test::eq(ut0, bt0);
	test::le(ut1, (sz)(ut0 * 45 / 100));
	test::le(ut2, (sz)(ut0 * 25 / 100));

	// 6c. Negative `lod_ratio` rejected cleanly in both `bake_scene` and `export_glb`.
	test::@error(
		tex::bake_scene(&ev.scene, &ev.tex_programs, { .bake = { .res = 32, .disable_ao = true }, .lods = 3, .lod_ratio = -0.5 }, null, mem),
		tex::BAKE_INVALID_ARGS
	);
	test::@error(
		glb::export_glb(&ev.scene, p_unbaked, { .lods = 3, .lod_ratio = -0.5 }),
		glb::EXPORT_INVALID_ARGS
	);

	// 6d. MCP `eval` and `export` with `lod_ratio: 0.40` + invalid `lod_ratio` validation.
	server::ServerHost host = { .evaluator = &ev };
	mcp::Server srv = server::new_mcp_server(&host);

	Object* exp_ok = kiln_lod_test_helpers::rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":10,"method":"tools/call","params":{"name":"export","arguments":{`
		`"path":"/tmp/kiln_lod_mcp_ratio40_export.glb","bake_res":32,"ao_samples":0,"lods":3,"lod_ratio":0.40}}}`
	);
	defer exp_ok.free();
	Object* exp_data = json::parse(mem, kiln_lod_test_helpers::get_rpc_text(exp_ok))!!;
	defer exp_data.free();
	test::eq(exp_data.get_bool("ok")!!, true);
	test::eq(exp_data.get_int("nodes")!!, 3);

	GltfStream sm_exp = gltf::open(p_mcp_exp)!!;
	defer sm_exp.close();
	sz mt0 = kiln_lod_test_helpers::mesh_tri_count(&sm_exp.gltf, kiln_lod_test_helpers::find_node(&sm_exp.gltf, "skeleton_LOD0").mesh);
	sz mt2 = kiln_lod_test_helpers::mesh_tri_count(&sm_exp.gltf, kiln_lod_test_helpers::find_node(&sm_exp.gltf, "skeleton_LOD2").mesh);
	test::le(mt2, (sz)(mt0 * 25 / 100));

	Object* eval_ok = kiln_lod_test_helpers::rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":11,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"orb = sphere(0.5, segs=24, rings=16) | ground()",`
		`"preview":false,"export_path":"/tmp/kiln_lod_mcp_ratio40_eval.glb","lods":3,"lod_ratio":0.40}}}`
	);
	defer eval_ok.free();
	Object* eval_data = json::parse(mem, kiln_lod_test_helpers::get_rpc_text(eval_ok))!!;
	defer eval_data.free();
	test::eq(eval_data.get_bool("ok")!!, true);

	GltfStream sm_eval = gltf::open(p_mcp_eval)!!;
	defer sm_eval.close();
	sz et0 = kiln_lod_test_helpers::mesh_tri_count(&sm_eval.gltf, kiln_lod_test_helpers::find_node(&sm_eval.gltf, "orb_LOD0").mesh);
	sz et2 = kiln_lod_test_helpers::mesh_tri_count(&sm_eval.gltf, kiln_lod_test_helpers::find_node(&sm_eval.gltf, "orb_LOD2").mesh);
	test::le(et2, (sz)(et0 * 25 / 100));

	// Invalid MCP `lod_ratio` (< 0.05 or > 0.95) rejected on both `export` and `eval`.
	Object* bad_lo = kiln_lod_test_helpers::rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":12,"method":"tools/call","params":{"name":"export","arguments":{`
		`"path":"/tmp/kiln_lod_mcp_ratio40_export.glb","lods":3,"lod_ratio":0.01}}}`
	);
	defer bad_lo.free();
	test::eq(bad_lo.has_key("error"), true);

	Object* bad_hi = kiln_lod_test_helpers::rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":13,"method":"tools/call","params":{"name":"export","arguments":{`
		`"path":"/tmp/kiln_lod_mcp_ratio40_export.glb","lods":3,"lod_ratio":0.99}}}`
	);
	defer bad_hi.free();
	test::eq(bad_hi.has_key("error"), true);

	Object* bad_eval_lo = kiln_lod_test_helpers::rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":14,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"b = box(1)","preview":false,"lods":3,"lod_ratio":0.02}}}`
	);
	defer bad_eval_lo.free();
	test::eq(bad_eval_lo.has_key("error"), true);

	Object* bad_eval_hi = kiln_lod_test_helpers::rpc_call(
		&srv,
		`{"jsonrpc":"2.0","id":15,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"b = box(1)","preview":false,"lods":3,"lod_ratio":0.98}}}`
	);
	defer bad_eval_hi.free();
	test::eq(bad_eval_hi.has_key("error"), true);
}

