module kiln_quantize_test_helpers;

import std::collections::object;
import std::core::test;
import std::encoding::json;
import std::io::file;
import std::math;
import std::math::vector;
import gltf;
import mcp;

struct QPackedI16Vec3
{
	short x;
	short y;
	short z;
}

struct QPackedI8Vec3
{
	ichar x;
	ichar y;
	ichar z;
}

struct QPackedI8Vec4
{
	ichar x;
	ichar y;
	ichar z;
	ichar w;
}

struct QPackedU16Vec2
{
	ushort u;
	ushort v;
}

struct QPackedVec3
{
	float x;
	float y;
	float z;
}

struct QPackedVec4
{
	float x;
	float y;
	float z;
	float w;
}

struct QPackedVec2
{
	float u;
	float v;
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

fn void write_raw_glb(String path, String json_text, char[] bin_data)
{
	sz json_pad = (4 - (json_text.len % 4)) % 4;
	sz bin_pad = (4 - (bin_data.len % 4)) % 4;
	sz json_chunk = json_text.len + json_pad;
	sz bin_chunk = bin_data.len + bin_pad;
	sz total = 12 + 8 + json_chunk + 8 + bin_chunk;

	char[] out = alloc::new_array(mem, char, total);
	defer alloc::free(mem, out);

	out[0] = 'g'; out[1] = 'l'; out[2] = 'T'; out[3] = 'F';
	uint ver = 2;
	uint tot = (uint)total;
	uint jlen = (uint)json_chunk;
	uint blen = (uint)bin_chunk;
	mem::copy(&out[4], &ver, 4);
	mem::copy(&out[8], &tot, 4);
	mem::copy(&out[12], &jlen, 4);
	out[16] = 'J'; out[17] = 'S'; out[18] = 'O'; out[19] = 'N';
	mem::copy(&out[20], json_text.ptr, json_text.len);
	for (sz i = 0; i < json_pad; i++) out[20 + json_text.len + i] = ' ';

	sz bin_off = 20 + json_chunk;
	mem::copy(&out[bin_off], &blen, 4);
	out[bin_off + 4] = 'B'; out[bin_off + 5] = 'I'; out[bin_off + 6] = 'N'; out[bin_off + 7] = 0;
	if (bin_data.len > 0) mem::copy(&out[bin_off + 8], bin_data.ptr, bin_data.len);
	for (sz i = 0; i < bin_pad; i++) out[bin_off + 8 + bin_data.len + i] = 0;

	file::save(path, out)!!;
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
	Object* first = content.get_at(0);
	return first.get_string("text")!!;
}

fn gltf::Node* find_node_by_name(gltf::Gltf* doc, String name)
{
	foreach (&n : doc.nodes)
	{
		if (n.name == name) return n;
	}
	return null;
}

module kiln::quantize_test @test;

import std::collections::object;
import std::core::test;
import std::encoding::json;
import std::io::file;
import std::math;
import std::math::vector;
import gltf;
import mcp;
import kiln::glb;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::server;
import kiln::tex;
import kiln_quantize_test_helpers;

const String KHR_QUANT = "KHR_mesh_quantization";

// 1. Unbaked multi-material smooth mesh: accessor types, byteStride, min/max, size savings, and round-trip accuracy.
fn void test_quantize_unbaked_multimat_smooth_and_roundtrip()
{
	String raw_path = "/tmp/kiln_q_unbaked_raw.glb";
	String q_path = "/tmp/kiln_q_unbaked_quant.glb";
	defer (void)file::delete(raw_path);
	defer (void)file::delete(q_path);

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult r = ev.eval(
`material brass = color("#c89b3c") | metallic(0.95) | roughness(0.28)
material steel = color("#8a95a0") | metallic(0.90) | roughness(0.35)
dome = sphere(0.75, segs=32, rings=20)
  | move(1.2, 0.9, -0.6)
  | mat(brass)
  | mat(steel, faces=top)
  | smooth(60)
  | pivot("base")
`);
	assert(r.ok, "Eval failed: %s", r.error);
	r.free();

	GlbExportStats st_raw = glb::export_glb(&ev.scene, raw_path)!!;
	GlbExportStats st_q = glb::export_glb(&ev.scene, q_path, { .quantize = true })!!;

	test::eq(st_q.nodes, st_raw.nodes);
	test::eq(st_q.meshes, st_raw.meshes);
	test::eq(st_q.primitives, st_raw.primitives);
	test::eq(st_q.vertices, st_raw.vertices);
	test::eq(st_q.triangles, st_raw.triangles);
	test::ge(st_q.primitives, (sz)2);
	// Quantized unbaked mesh uses 12 B/vert vs 24 B/vert -> significantly smaller GLB.
	test::lt(st_q.bytes, (st_raw.bytes * 75) / 100);

	// Verify extensionsUsed & extensionsRequired on quantized vs unquantized JSON chunks.
	Object* raw_json = kiln_quantize_test_helpers::parse_glb_json(raw_path, mem);
	defer raw_json.free();
	test::eq(kiln_quantize_test_helpers::json_array_has_string(raw_json, "extensionsUsed", KHR_QUANT), false);
	test::eq(kiln_quantize_test_helpers::json_array_has_string(raw_json, "extensionsRequired", KHR_QUANT), false);

	Object* q_json = kiln_quantize_test_helpers::parse_glb_json(q_path, mem);
	defer q_json.free();
	test::eq(kiln_quantize_test_helpers::json_array_has_string(q_json, "extensionsUsed", KHR_QUANT), true);
	test::eq(kiln_quantize_test_helpers::json_array_has_string(q_json, "extensionsRequired", KHR_QUANT), true);

	// Inspect parsed GLB accessors, bufferViews, integer bounds, and normal fidelity.
	GltfStream s_raw = gltf::open(raw_path)!!;
	defer s_raw.close();
	s_raw.load_all_buffers()!!;

	GltfStream s_q = gltf::open(q_path)!!;
	defer s_q.close();
	s_q.load_all_buffers()!!;

	// Single part with no collider -> 1 node carrying the quantization TRS directly.
	test::eq(s_q.gltf.nodes.len(), (sz)1);
	gltf::Node q_node = s_q.gltf.nodes[0];
	test::eq(q_node.name, "dome");
	test::gt(q_node.scale.x, 0.0f);
	test::gt(q_node.scale.y, 0.0f);
	test::gt(q_node.scale.z, 0.0f);

	gltf::Mesh raw_mesh = s_raw.gltf.meshes[0];
	gltf::Mesh q_mesh = s_q.gltf.meshes[0];
	test::eq(q_mesh.primitives.len(), raw_mesh.primitives.len());

	double max_norm_err = 0.0;
	foreach (pi, &prim : q_mesh.primitives)
	{
		sz pos_idx = prim.attributes["POSITION"]!!;
		sz nrm_idx = prim.attributes["NORMAL"]!!;
		gltf::Accessor pos_acc = s_q.gltf.accessors[pos_idx];
		gltf::Accessor nrm_acc = s_q.gltf.accessors[nrm_idx];
		gltf::BufferView pos_bv = s_q.gltf.bufferViews[pos_acc.view];
		gltf::BufferView nrm_bv = s_q.gltf.bufferViews[nrm_acc.view];

		test::eq(pos_acc.data_type, gltf::DataType.SHORT);
		test::eq(pos_acc.type, gltf::AccessorType.VEC3);
		test::eq(pos_acc.normalize, true);
		test::eq(pos_bv.byteStride, (uint)8);
		test::eq(pos_bv.byteLength, (sz)pos_acc.count * 8);

		test::eq(nrm_acc.data_type, gltf::DataType.ICHAR);
		test::eq(nrm_acc.type, gltf::AccessorType.VEC3);
		test::eq(nrm_acc.normalize, true);
		test::eq(nrm_bv.byteStride, (uint)4);
		test::eq(nrm_bv.byteLength, (sz)nrm_acc.count * 4);

		// Verify accessor min/max match the exact encoded int16 bounds.
		short[3] qmin = { 32767, 32767, 32767 };
		short[3] qmax = { -32767, -32767, -32767 };
		for (sz vi = 0; vi < (sz)pos_acc.count; vi++)
		{
			QPackedI16Vec3 qp = s_q.@cast_buffer(pos_acc, vi, QPackedI16Vec3);
			if (qp.x < qmin[0]) qmin[0] = qp.x;
			if (qp.y < qmin[1]) qmin[1] = qp.y;
			if (qp.z < qmin[2]) qmin[2] = qp.z;
			if (qp.x > qmax[0]) qmax[0] = qp.x;
			if (qp.y > qmax[1]) qmax[1] = qp.y;
			if (qp.z > qmax[2]) qmax[2] = qp.z;
		}
		test::eq(pos_acc.min.x, (float)qmin[0]);
		test::eq(pos_acc.min.y, (float)qmin[1]);
		test::eq(pos_acc.min.z, (float)qmin[2]);
		test::eq(pos_acc.max.x, (float)qmax[0]);
		test::eq(pos_acc.max.y, (float)qmax[1]);
		test::eq(pos_acc.max.z, (float)qmax[2]);

		// Verify JSON min/max are exact integer values.
		Object* j_acc = q_json.get("accessors")!!.get_at(pos_idx);
		Object* j_min = j_acc.get("min")!!;
		Object* j_max = j_acc.get("max")!!;
		test::eq(j_min.get_int_at(0)!!, (int)qmin[0]);
		test::eq(j_min.get_int_at(1)!!, (int)qmin[1]);
		test::eq(j_min.get_int_at(2)!!, (int)qmin[2]);
		test::eq(j_max.get_int_at(0)!!, (int)qmax[0]);
		test::eq(j_max.get_int_at(1)!!, (int)qmax[1]);
		test::eq(j_max.get_int_at(2)!!, (int)qmax[2]);

		// Compare decoded normals against unquantized normals.
		gltf::Accessor raw_nrm = s_raw.gltf.accessors[raw_mesh.primitives[pi].attributes["NORMAL"]!!];
		test::eq(nrm_acc.count, raw_nrm.count);
		for (sz vi = 0; vi < (sz)nrm_acc.count; vi++)
		{
			QPackedI8Vec3 qn = s_q.@cast_buffer(nrm_acc, vi, QPackedI8Vec3);
			QPackedVec3 rn = s_raw.@cast_buffer(raw_nrm, vi, QPackedVec3);
			Vec3 dq = {
				math::max((float)qn.x / 127.0f, -1.0f),
				math::max((float)qn.y / 127.0f, -1.0f),
				math::max((float)qn.z / 127.0f, -1.0f),
			};
			Vec3 diff = dq - (Vec3){ rn.x, rn.y, rn.z };
			double err = (double)diff.length();
			if (err > max_norm_err) max_norm_err = err;
		}
	}
	test::lt(max_norm_err, 0.015);

	// Round-trip both via `glb::import_glb` (unwelded vertex-for-vertex + welded manifold check).
	PolyMesh raw_imp = glb::import_glb(raw_path, null, { .weld = false, .import_materials = false })!!;
	defer raw_imp.free();
	PolyMesh q_imp = glb::import_glb(q_path, null, { .weld = false, .import_materials = false })!!;
	defer q_imp.free();

	test::eq(q_imp.verts.len(), raw_imp.verts.len());
	test::eq(q_imp.faces.len(), raw_imp.faces.len());

	Aabb3d bounds = raw_imp.aabb();
	Vec3d half = bounds.size() * 0.5;
	double max_half = math::max(half.x, math::max(half.y, half.z));
	double pos_tol = (max_half / 32767.0) * 1.1;

	double max_pos_err = 0.0;
	for (sz i = 0; i < raw_imp.verts.len(); i++)
	{
		Vec3d d = q_imp.verts[i] - raw_imp.verts[i];
		double err = math::max(math::abs(d.x), math::max(math::abs(d.y), math::abs(d.z)));
		if (err > max_pos_err) max_pos_err = err;
	}
	test::le(max_pos_err, pos_tol);

	// Shared mesh-wide quantization box preserves multi-material seam welding into a watertight manifold.
	PolyMesh q_welded = glb::import_glb(q_path, null, { .weld = true, .weld_eps = 1e-6, .import_materials = false })!!;
	defer q_welded.free();
	MeshInvariants inv = mesh::check_invariants(&q_welded);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
}

// 2. Baked mesh with UVs + MikkTSpace tangents (single part AND merged baked paths).
fn void test_quantize_baked_uv_and_tangents()
{
	String raw_path = "/tmp/kiln_q_baked_raw.glb";
	String q_path = "/tmp/kiln_q_baked_quant.glb";
	String m_path = "/tmp/kiln_q_baked_merged.glb";
	defer (void)file::delete(raw_path);
	defer (void)file::delete(q_path);
	defer (void)file::delete(m_path);

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult r = ev.eval(
`material crate_m = pbr(color="#556648", rough=0.5, metal=0.2) | panel_lines(scale=3, depth=0.15)
base = box(1.2, 0.8, 0.9) | bevel(all, 0.06, segs=2) | ground() | mat(crate_m)
cap = cyl(0.3, 0.4, segs=16) | on(base) | mat(crate_m)
`);
	assert(r.ok, "Eval failed: %s", r.error);
	r.free();

	tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
		.bake = { .res = 32, .disable_ao = true },
	}, null, mem)!!;
	defer baked.free();

	(void)glb::export_glb(&ev.scene, raw_path, { .baked = &baked })!!;
	(void)glb::export_glb(&ev.scene, q_path, { .baked = &baked, .quantize = true })!!;
	// Also test `merge_all: true` on a non-merged `BakedScene` (Sub-case 3b).
	(void)glb::export_glb(&ev.scene, m_path, { .baked = &baked, .merge_all = true, .quantize = true })!!;

	GltfStream s_raw = gltf::open(raw_path)!!;
	defer s_raw.close();
	s_raw.load_all_buffers()!!;

	GltfStream s_q = gltf::open(q_path)!!;
	defer s_q.close();
	s_q.load_all_buffers()!!;

	test::eq(s_q.gltf.meshes.len(), s_raw.gltf.meshes.len());
	double max_uv_err = 0.0;

	foreach (mi, &q_mesh : s_q.gltf.meshes)
	{
		gltf::Mesh* raw_mesh = s_raw.gltf.meshes.get_ref(mi);
		foreach (pi, &q_prim : q_mesh.primitives)
		{
			gltf::Primitive* raw_prim = raw_mesh.primitives.get_ref(pi);
			gltf::Accessor q_uv_acc = s_q.gltf.accessors[q_prim.attributes["TEXCOORD_0"]!!];
			gltf::Accessor raw_uv_acc = s_raw.gltf.accessors[raw_prim.attributes["TEXCOORD_0"]!!];
			gltf::Accessor q_tan_acc = s_q.gltf.accessors[q_prim.attributes["TANGENT"]!!];
			gltf::Accessor raw_tan_acc = s_raw.gltf.accessors[raw_prim.attributes["TANGENT"]!!];

			test::eq(q_uv_acc.data_type, gltf::DataType.USHORT);
			test::eq(q_uv_acc.type, gltf::AccessorType.VEC2);
			test::eq(q_uv_acc.normalize, true);
			test::eq(q_uv_acc.count, raw_uv_acc.count);

			test::eq(q_tan_acc.data_type, gltf::DataType.ICHAR);
			test::eq(q_tan_acc.type, gltf::AccessorType.VEC4);
			test::eq(q_tan_acc.normalize, true);
			test::eq(q_tan_acc.count, raw_tan_acc.count);

			for (sz vi = 0; vi < (sz)q_uv_acc.count; vi++)
			{
				QPackedU16Vec2 qu = s_q.@cast_buffer(q_uv_acc, vi, QPackedU16Vec2);
				QPackedVec2 ru = s_raw.@cast_buffer(raw_uv_acc, vi, QPackedVec2);
				double eu = math::abs((double)qu.u / 65535.0 - (double)ru.u);
				double ev_d = math::abs((double)qu.v / 65535.0 - (double)ru.v);
				if (eu > max_uv_err) max_uv_err = eu;
				if (ev_d > max_uv_err) max_uv_err = ev_d;
			}

			for (sz vi = 0; vi < (sz)q_tan_acc.count; vi++)
			{
				QPackedI8Vec4 qt = s_q.@cast_buffer(q_tan_acc, vi, QPackedI8Vec4);
				QPackedVec4 rt = s_raw.@cast_buffer(raw_tan_acc, vi, QPackedVec4);
				Vec3 txyz = {
					math::max((float)qt.x / 127.0f, -1.0f),
					math::max((float)qt.y / 127.0f, -1.0f),
					math::max((float)qt.z / 127.0f, -1.0f),
				};
				float tw = math::max((float)qt.w / 127.0f, -1.0f);
				test::eq_approx(txyz.length(), 1.0f, delta: 0.025);
				// Handedness sign (±1) must be preserved exactly.
				float expected_sign = rt.w < 0.0f ? -1.0f : 1.0f;
				test::eq_approx(tw, expected_sign, delta: 1e-5);
			}
		}
	}
	test::le(max_uv_err, 1e-4);

	// Round-trip baked merged quantized GLB and verify bounds + UVs.
	PolyMesh m_imp = glb::import_glb(m_path, null, { .weld = false, .import_materials = false })!!;
	defer m_imp.free();
	PolyMesh raw_imp = glb::import_glb(raw_path, null, { .weld = false, .import_materials = false })!!;
	defer raw_imp.free();
	test::eq(m_imp.faces.len(), raw_imp.faces.len());
	test::eq(m_imp.uvs.len(), raw_imp.uvs.len());
	Aabb3d mb = m_imp.aabb();
	Aabb3d rb = raw_imp.aabb();
	test::eq_approx(mb.min.x, rb.min.x, delta: 1e-3);
	test::eq_approx(mb.max.x, rb.max.x, delta: 1e-3);
	test::eq_approx(mb.min.y, rb.min.y, delta: 1e-3);
	test::eq_approx(mb.max.y, rb.max.y, delta: 1e-3);
	test::eq_approx(mb.min.z, rb.min.z, delta: 1e-3);
	test::eq_approx(mb.max.z, rb.max.z, delta: 1e-3);
	// Also test `baked.merged == true` with authored colliders + quantization (Sub-case 3c).
	{
		String bm_path = "/tmp/kiln_q_baked_premerged.glb";
		defer (void)file::delete(bm_path);

		lang::Evaluator ev_m;
		ev_m.init(mem);
		defer ev_m.free();

		EvalResult rm = ev_m.eval(
`material m = pbr(color="#667788", rough=0.45, metal=0.3)
p1 = box(1.0, 0.5, 1.0) | ground() | mat(m) | collider("box")
p2 = cyl(0.25, 0.5, segs=12) | on(p1) | mat(m) | collider("sphere")
`);
		assert(rm.ok, "Eval failed: %s", rm.error);
		rm.free();

		tex::BakedScene premerged = tex::bake_scene(&ev_m.scene, &ev_m.tex_programs, {
			.bake = { .res = 32, .disable_ao = true },
			.merge_all = true,
		}, null, mem)!!;
		defer premerged.free();
		test::eq(premerged.merged, true);

		GlbExportStats st_bm = glb::export_glb(&ev_m.scene, bm_path, { .baked = &premerged, .quantize = true })!!;
		test::eq(st_bm.colliders, (sz)2);

		GltfStream s_bm = gltf::open(bm_path)!!;
		defer s_bm.close();
		gltf::Node* root_bm = kiln_quantize_test_helpers::find_node_by_name(&s_bm.gltf, "merged");
		gltf::Node* mesh_bm = kiln_quantize_test_helpers::find_node_by_name(&s_bm.gltf, "merged.mesh");
		assert(root_bm != null && mesh_bm != null, "Expected unscaled root + .mesh child for baked.merged with colliders");
		test::eq(root_bm.mesh, -1);
		test::eq_approx(root_bm.scale.x, 1.0f, delta: 1e-6);
		test::eq_approx(root_bm.scale.y, 1.0f, delta: 1e-6);
		test::eq_approx(root_bm.scale.z, 1.0f, delta: 1e-6);
		test::ge(mesh_bm.mesh, 0);
	}
}

// 3. Tiled UVs outside [0, 1] fall back to FLOAT TEXCOORD_0 without clamping.
fn void test_quantize_tiled_uvs_stay_float()
{
	String path = "/tmp/kiln_q_tiled_uv.glb";
	defer (void)file::delete(path);

	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();

	PolyMesh m = mesh::prim_box(2.0, 2.0, 2.0, mem)!!;
	m.uvs.clear();
	m.uvs.reserve(m.face_verts.len());
	for (sz i = 0; i < m.face_verts.len(); i++)
	{
		float u = (float)(i % 4) * 1.25f - 0.5f; // spans [-0.5, 3.25]
		float v = (float)(i % 3) * 2.0f;         // spans [0.0, 4.0]
		m.uvs.push({ u, v });
	}
	scene.set_part("tiled", m);

	(void)glb::export_glb(&scene, path, { .quantize = true })!!;

	GltfStream s = gltf::open(path)!!;
	defer s.close();
	s.load_all_buffers()!!;

	gltf::Primitive prim = s.gltf.meshes[0].primitives[0];
	gltf::Accessor pos_acc = s.gltf.accessors[prim.attributes["POSITION"]!!];
	gltf::Accessor uv_acc = s.gltf.accessors[prim.attributes["TEXCOORD_0"]!!];
	test::eq(pos_acc.data_type, gltf::DataType.SHORT);
	test::eq(pos_acc.normalize, true);
	test::eq(uv_acc.data_type, gltf::DataType.FLOAT);
	test::eq(uv_acc.normalize, false);

	// Verify round-trip UVs retain full [-0.5, 4.0] range without clamping.
	PolyMesh imp = glb::import_glb(path, null, { .weld = false, .import_materials = false })!!;
	defer imp.free();
	test::gt(imp.uvs.len(), (sz)0);
	float min_u = 1e9f;
	float max_u = -1e9f;
	float max_v = -1e9f;
	foreach (uv : imp.uvs)
	{
		if (uv.x < min_u) min_u = uv.x;
		if (uv.x > max_u) max_u = uv.x;
		if (uv.y > max_v) max_v = uv.y;
	}
	test::eq_approx(min_u, -0.5f, delta: 1e-5);
	test::eq_approx(max_u, 3.25f, delta: 1e-5);
	test::eq_approx(max_v, 4.0f, delta: 1e-5);
}

// 4. Degenerate / flat plane (half_ext.y == 0) keeps positive invertible node scale and exact elevation.
fn void test_quantize_flat_plane_degenerate_axis()
{
	String path = "/tmp/kiln_q_flat_plane.glb";
	defer (void)file::delete(path);

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult r = ev.eval(
`sheet = plane(4.0, 2.0, segs_x=2, segs_z=2) | move(1.5, 2.75, -0.5)
`);
	assert(r.ok, "Eval failed: %s", r.error);
	r.free();

	(void)glb::export_glb(&ev.scene, path, { .quantize = true })!!;

	GltfStream s = gltf::open(path)!!;
	defer s.close();
	s.load_all_buffers()!!;

	test::eq(s.gltf.nodes.len(), (sz)1);
	gltf::Node node = s.gltf.nodes[0];
	// Degenerate Y axis must get scale.y == 1.0 (strictly positive & invertible).
	test::eq_approx(node.scale.x, 2.0f, delta: 1e-5);
	test::eq_approx(node.scale.y, 1.0f, delta: 1e-5);
	test::eq_approx(node.scale.z, 1.0f, delta: 1e-5);
	test::eq_approx(node.translation.x, 1.5f, delta: 1e-5);
	test::eq_approx(node.translation.y, 2.75f, delta: 1e-5);
	test::eq_approx(node.translation.z, -0.5f, delta: 1e-5);

	gltf::Accessor pos_acc = s.gltf.accessors[s.gltf.meshes[0].primitives[0].attributes["POSITION"]!!];
	test::eq(pos_acc.min.y, 0.0f);
	test::eq(pos_acc.max.y, 0.0f);

	PolyMesh imp = glb::import_glb(path, null, { .weld = true, .import_materials = false })!!;
	defer imp.free();
	Aabb3d b = imp.aabb();
	test::eq_approx(b.min.x, -0.5, delta: 1e-3);
	test::eq_approx(b.max.x, 3.5, delta: 1e-3);
	test::eq_approx(b.min.y, 2.75, delta: 1e-5);
	test::eq_approx(b.max.y, 2.75, delta: 1e-5);
	test::eq_approx(b.min.z, -1.5, delta: 1e-3);
	test::eq_approx(b.max.z, 0.5, delta: 1e-3);
}

// 5. Quantized export with BOX, CONVEX, MESH, and merged compound authored colliders keeps colliders unscaled.
fn void test_quantize_with_colliders_unscaled_and_exact()
{
	// 5a. Single part with BOX, CONVEX, and MESH colliders compared against unquantized export.
	{
		lang::Evaluator ev;
		ev.init(mem);
		defer ev.free();

		EvalResult r = ev.eval(
`pillar = box(1.4, 2.6, 0.8) | bevel(all, 0.08, segs=2) | move(2.0, 1.3, -1.0) | pivot("base")
`);
		assert(r.ok, "Eval failed: %s", r.error);
		r.free();

		String p_box_raw = "/tmp/kiln_q_col_box_raw.glb";
		String p_box_q = "/tmp/kiln_q_col_box_q.glb";
		String p_cvx_q = "/tmp/kiln_q_col_cvx_q.glb";
		String p_msh_q = "/tmp/kiln_q_col_msh_q.glb";
		defer (void)file::delete(p_box_raw);
		defer (void)file::delete(p_box_q);
		defer (void)file::delete(p_cvx_q);
		defer (void)file::delete(p_msh_q);

		(void)glb::export_glb(&ev.scene, p_box_raw, { .collider_mode = BOX })!!;
		GlbExportStats st_box = glb::export_glb(&ev.scene, p_box_q, { .collider_mode = BOX, .quantize = true })!!;
		GlbExportStats st_cvx = glb::export_glb(&ev.scene, p_cvx_q, { .collider_mode = CONVEX, .quantize = true })!!;
		GlbExportStats st_msh = glb::export_glb(&ev.scene, p_msh_q, { .collider_mode = MESH, .quantize = true })!!;

		test::eq(st_box.colliders, (sz)1);
		test::eq(st_cvx.colliders, (sz)1);
		test::eq(st_cvx.collider_meshes, (sz)1);
		// Quantized MESH collider MUST emit an unquantized collision-only trimesh rather than referencing quantized [-1,1] mesh.
		test::eq(st_msh.colliders, (sz)1);
		test::eq(st_msh.collider_meshes, (sz)1);

		// Verify BOX collider extents & unscaled root node match unquantized export.
		GltfStream s_raw = gltf::open(p_box_raw)!!;
		defer s_raw.close();
		GltfStream s_box = gltf::open(p_box_q)!!;
		defer s_box.close();

		gltf::Node* root_n = kiln_quantize_test_helpers::find_node_by_name(&s_box.gltf, "pillar");
		gltf::Node* mesh_n = kiln_quantize_test_helpers::find_node_by_name(&s_box.gltf, "pillar.mesh");
		assert(root_n != null && mesh_n != null, "Expected split root + .mesh child node");
		test::eq(root_n.mesh, -1);
		test::eq_approx(root_n.scale.x, 1.0f, delta: 1e-6);
		test::eq_approx(root_n.scale.y, 1.0f, delta: 1e-6);
		test::eq_approx(root_n.scale.z, 1.0f, delta: 1e-6);
		test::ge(mesh_n.mesh, 0);
		test::eq_approx(mesh_n.scale.x, 0.7f, delta: 1e-4);
		test::eq_approx(mesh_n.scale.y, 1.3f, delta: 1e-4);
		test::eq_approx(mesh_n.scale.z, 0.4f, delta: 1e-4);

		test::eq(s_box.gltf.shapes.len(), (sz)1);
		test::eq(s_raw.gltf.shapes.len(), (sz)1);
		test::eq_approx(s_box.gltf.shapes[0].size.x, s_raw.gltf.shapes[0].size.x, delta: 1e-5);
		test::eq_approx(s_box.gltf.shapes[0].size.y, s_raw.gltf.shapes[0].size.y, delta: 1e-5);
		test::eq_approx(s_box.gltf.shapes[0].size.z, s_raw.gltf.shapes[0].size.z, delta: 1e-5);

		// Verify MESH collider points to an unquantized FLOAT collision mesh in local meters.
		GltfStream s_msh = gltf::open(p_msh_q)!!;
		defer s_msh.close();
		s_msh.load_all_buffers()!!;
		gltf::Node* msh_root = kiln_quantize_test_helpers::find_node_by_name(&s_msh.gltf, "pillar");
		gltf::Node* msh_vis = kiln_quantize_test_helpers::find_node_by_name(&s_msh.gltf, "pillar.mesh");
		assert(msh_root != null && msh_vis != null);
		test::eq(msh_root.has_collider(), true);
		gltf::Collider col = s_msh.gltf.colliders[(uint)msh_root.collider];
		test::eq(col.has_mesh(), true);
		test::ne(col.mesh, msh_vis.mesh);
		gltf::Mesh col_mesh = s_msh.gltf.meshes[(uint)col.mesh];
		gltf::Accessor col_pos = s_msh.gltf.accessors[col_mesh.primitives[0].attributes["POSITION"]!!];
		test::eq(col_pos.data_type, gltf::DataType.FLOAT);
		test::eq_approx((double)(col_pos.max.y - col_pos.min.y), 2.6, delta: 1e-4);

		// Visual round-trip through parent+child hierarchy recovers exact world bounds.
		PolyMesh imp = glb::import_glb(p_box_q, null, { .weld = true, .import_materials = false })!!;
		defer imp.free();
		Aabb3d ib = imp.aabb();
		test::eq_approx(ib.min.x, 1.3, delta: 1e-3);
		test::eq_approx(ib.max.x, 2.7, delta: 1e-3);
		test::eq_approx(ib.min.y, 0.0, delta: 1e-3);
		test::eq_approx(ib.max.y, 2.6, delta: 1e-3);
		test::eq_approx(ib.min.z, -1.4, delta: 1e-3);
		test::eq_approx(ib.max.z, -0.6, delta: 1e-3);
	}

	// 5b. Merged compound authored colliders (`--merge --quantize`): root stays unscaled, child colliders match exact sizes.
	{
		lang::Evaluator ev;
		ev.init(mem);
		defer ev.free();

		EvalResult r = ev.eval(
`base = box(2.0, 0.4, 2.0) | ground() | collider("box")
tower = cyl(0.35, 1.6, segs=16) | on(base) | collider("capsule")
`);
		assert(r.ok, "Eval failed: %s", r.error);
		r.free();

		String p_raw = "/tmp/kiln_q_compound_raw.glb";
		String p_q = "/tmp/kiln_q_compound_q.glb";
		defer (void)file::delete(p_raw);
		defer (void)file::delete(p_q);

		(void)glb::export_glb(&ev.scene, p_raw, { .merge_all = true })!!;
		GlbExportStats st_q = glb::export_glb(&ev.scene, p_q, { .merge_all = true, .quantize = true })!!;
		test::eq(st_q.colliders, (sz)2);

		GltfStream s_raw = gltf::open(p_raw)!!;
		defer s_raw.close();
		GltfStream s_q = gltf::open(p_q)!!;
		defer s_q.close();

		gltf::Node* root_n = kiln_quantize_test_helpers::find_node_by_name(&s_q.gltf, "scene");
		gltf::Node* mesh_n = kiln_quantize_test_helpers::find_node_by_name(&s_q.gltf, "scene.mesh");
		gltf::Node* base_col = kiln_quantize_test_helpers::find_node_by_name(&s_q.gltf, "base.collider");
		gltf::Node* tower_col = kiln_quantize_test_helpers::find_node_by_name(&s_q.gltf, "tower.collider");
		assert(root_n != null && mesh_n != null && base_col != null && tower_col != null);

		// Root node carrying compound colliders must stay unscaled & unshifted.
		test::eq(root_n.mesh, -1);
		test::eq_approx(root_n.scale.x, 1.0f, delta: 1e-6);
		test::eq_approx(root_n.scale.y, 1.0f, delta: 1e-6);
		test::eq_approx(root_n.scale.z, 1.0f, delta: 1e-6);
		test::eq_approx(root_n.translation.y, 0.0f, delta: 1e-6);

		// Child collider translations & implicit shape dimensions match unquantized export identically.
		gltf::Node* raw_base_col = kiln_quantize_test_helpers::find_node_by_name(&s_raw.gltf, "base.collider");
		gltf::Node* raw_tower_col = kiln_quantize_test_helpers::find_node_by_name(&s_raw.gltf, "tower.collider");
		assert(raw_base_col != null && raw_tower_col != null);
		test::eq_approx(base_col.translation.y, raw_base_col.translation.y, delta: 1e-5);
		test::eq_approx(tower_col.translation.y, raw_tower_col.translation.y, delta: 1e-5);
		test::eq(s_q.gltf.shapes.len(), s_raw.gltf.shapes.len());
		test::eq_approx(s_q.gltf.shapes[0].size.x, s_raw.gltf.shapes[0].size.x, delta: 1e-5);
		test::eq_approx(s_q.gltf.shapes[0].size.y, s_raw.gltf.shapes[0].size.y, delta: 1e-5);
		test::eq_approx(s_q.gltf.shapes[1].height, s_raw.gltf.shapes[1].height, delta: 1e-5);
	}
}

// 6. Quantized + --cull-hidden combined export preserves watertight colliders and culls flush faces.
fn void test_quantize_combined_with_cull_hidden()
{
	String p_nocull = "/tmp/kiln_q_nocull.glb";
	String p_cull = "/tmp/kiln_q_cull.glb";
	defer (void)file::delete(p_nocull);
	defer (void)file::delete(p_cull);

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult r = ev.eval(
`bottom = box(1.0, 1.0, 1.0) | ground()
top = box(1.0, 1.0, 1.0) | on(bottom)
`);
	assert(r.ok, "Eval failed: %s", r.error);
	r.free();

	GlbExportStats st_full = glb::export_glb(&ev.scene, p_nocull, {
		.merge_all = true,
		.quantize = true,
		.collider_mode = MESH,
	})!!;
	GlbExportStats st_culled = glb::export_glb(&ev.scene, p_cull, {
		.merge_all = true,
		.cull_hidden = true,
		.quantize = true,
		.collider_mode = MESH,
	})!!;

	// Two flush 1x1x1 cubes: 24 tris full, 20 tris with the 2 flush contact quads culled.
	test::eq(st_full.triangles, (sz)24);
	test::eq(st_culled.triangles, (sz)20);
	test::eq(st_culled.colliders, (sz)1);
	test::eq(st_culled.collider_meshes, (sz)1);

	GltfStream s = gltf::open(p_cull)!!;
	defer s.close();
	s.load_all_buffers()!!;

	// Collision-only mesh keeps all 24 unculled triangles in float32 meters.
	gltf::Node* root_n = kiln_quantize_test_helpers::find_node_by_name(&s.gltf, "scene");
	assert(root_n != null && root_n.has_collider());
	gltf::Collider col = s.gltf.colliders[(uint)root_n.collider];
	gltf::Mesh col_mesh = s.gltf.meshes[(uint)col.mesh];
	gltf::Accessor col_idx = s.gltf.accessors[col_mesh.primitives[0].attributes["indices"]!!];
	test::eq(col_idx.count, (uint)(24 * 3));

	// Visual round-trip yields the 20 visible triangles with exact [0, 2] height.
	PolyMesh vis = glb::import_glb(p_cull, null, { .weld = false, .import_materials = false })!!;
	defer vis.free();
	test::eq(vis.faces.len(), (sz)20);
	Aabb3d vb = vis.aabb();
	test::eq_approx(vb.min.y, 0.0, delta: 1e-3);
	test::eq_approx(vb.max.y, 2.0, delta: 1e-3);
}

// 7. Import decodes all KHR_mesh_quantization POSITION & TEXCOORD_0 integer formats (normalized & unnormalized).
fn void test_import_all_quantized_accessor_formats()
{
	// 7a. USHORT normalized POSITION (stride 8) + SHORT normalized TEXCOORD_0 (stride 4).
	{
		String path = "/tmp/kiln_q_imp_u16.glb";
		defer (void)file::delete(path);

		// 3 vertices: (0,0,0), (1,0,0), (0,1,0) encoded as USHORT normalized with 2-byte pad (stride 8).
		// UVs: (0, 0), (1, 0), (0, -1) encoded as SHORT normalized (0, 32767, -32767).
		char[36] bin;
		ushort[12] pos = {
			0, 0, 0, 0,
			65535, 0, 0, 0,
			0, 65535, 0, 0,
		};
		short[6] uv = {
			0, 0,
			32767, 0,
			0, -32767,
		};
		mem::copy(&bin[0], &pos[0], 24);
		mem::copy(&bin[24], &uv[0], 12);

		String js =
			`{"asset":{"version":"2.0"},`
			`"extensionsUsed":["KHR_mesh_quantization"],`
			`"extensionsRequired":["KHR_mesh_quantization"],`
			`"scene":0,"scenes":[{"nodes":[0]}],`
			`"nodes":[{"name":"tri","mesh":0,"scale":[2,3,1],"translation":[1,2,3]}],`
			`"meshes":[{"primitives":[{"attributes":{"POSITION":0,"TEXCOORD_0":1}}]}],`
			`"buffers":[{"byteLength":36}],`
			`"bufferViews":[`
				`{"buffer":0,"byteOffset":0,"byteLength":24,"byteStride":8,"target":34962},`
				`{"buffer":0,"byteOffset":24,"byteLength":12,"target":34962}`
			`],`
			`"accessors":[`
				`{"bufferView":0,"componentType":5123,"count":3,"type":"VEC3","normalized":true},`
				`{"bufferView":1,"componentType":5122,"count":3,"type":"VEC2","normalized":true}`
			`]}`;
		kiln_quantize_test_helpers::write_raw_glb(path, js, bin[..]);

		PolyMesh m = glb::import_glb(path, null, { .weld = false, .import_materials = false })!!;
		defer m.free();
		test::eq(m.faces.len(), (sz)1);
		test::eq(m.verts.len(), (sz)3);
		test::eq_approx(m.verts[0].x, 1.0, delta: 1e-4);
		test::eq_approx(m.verts[0].y, 2.0, delta: 1e-4);
		test::eq_approx(m.verts[0].z, 3.0, delta: 1e-4);
		test::eq_approx(m.verts[1].x, 3.0, delta: 1e-4);
		test::eq_approx(m.verts[2].y, 5.0, delta: 1e-4);
		test::eq(m.uvs.len(), (sz)3);
		test::eq_approx(m.uvs[1].x, 1.0f, delta: 1e-4);
		test::eq_approx(m.uvs[2].y, -1.0f, delta: 1e-4);
	}

	// 7b. ICHAR normalized (including -128 -> -1.0 clamp) and non-normalized SHORT POSITION.
	{
		String path_i8 = "/tmp/kiln_q_imp_i8.glb";
		String path_s16_raw = "/tmp/kiln_q_imp_s16_raw.glb";
		defer (void)file::delete(path_i8);
		defer (void)file::delete(path_s16_raw);

		ichar[12] pos_i8 = {
			-128, 0, 0, 0,
			127, 0, 0, 0,
			0, 127, 0, 0,
		};
		String js_i8 =
			`{"asset":{"version":"2.0"},`
			`"scene":0,"scenes":[{"nodes":[0]}],`
			`"nodes":[{"name":"i8","mesh":0}],`
			`"meshes":[{"primitives":[{"attributes":{"POSITION":0}}]}],`
			`"buffers":[{"byteLength":12}],`
			`"bufferViews":[{"buffer":0,"byteOffset":0,"byteLength":12,"byteStride":4,"target":34962}],`
			`"accessors":[{"bufferView":0,"componentType":5120,"count":3,"type":"VEC3","normalized":true}]}`;
		kiln_quantize_test_helpers::write_raw_glb(path_i8, js_i8, ((char*)&pos_i8[0])[:12]);

		PolyMesh mi8 = glb::import_glb(path_i8, null, { .weld = false, .import_materials = false })!!;
		defer mi8.free();
		test::eq_approx(mi8.verts[0].x, -1.0, delta: 1e-5);
		test::eq_approx(mi8.verts[1].x, 1.0, delta: 1e-5);
		test::eq_approx(mi8.verts[2].y, 1.0, delta: 1e-5);

		short[12] pos_s16 = {
			-5, 0, 0, 0,
			10, 0, 0, 0,
			0, 7, 0, 0,
		};
		String js_s16 =
			`{"asset":{"version":"2.0"},`
			`"scene":0,"scenes":[{"nodes":[0]}],`
			`"nodes":[{"name":"s16","mesh":0}],`
			`"meshes":[{"primitives":[{"attributes":{"POSITION":0}}]}],`
			`"buffers":[{"byteLength":24}],`
			`"bufferViews":[{"buffer":0,"byteOffset":0,"byteLength":24,"byteStride":8,"target":34962}],`
			`"accessors":[{"bufferView":0,"componentType":5122,"count":3,"type":"VEC3"}]}`;
		kiln_quantize_test_helpers::write_raw_glb(path_s16_raw, js_s16, ((char*)&pos_s16[0])[:24]);

		PolyMesh ms16 = glb::import_glb(path_s16_raw, null, { .weld = false, .import_materials = false })!!;
		defer ms16.free();
		test::eq_approx(ms16.verts[0].x, -5.0, delta: 1e-5);
		test::eq_approx(ms16.verts[1].x, 10.0, delta: 1e-5);
		test::eq_approx(ms16.verts[2].y, 7.0, delta: 1e-5);

		// CHAR (UNSIGNED_BYTE) normalized POSITION + non-normalized USHORT TEXCOORD_0.
		String path_u8 = "/tmp/kiln_q_imp_u8.glb";
		defer (void)file::delete(path_u8);
		char[24] bin_u8;
		char[12] pos_u8 = {
			0, 0, 0, 0,
			255, 0, 0, 0,
			0, 255, 0, 0,
		};
		ushort[6] uv_raw = {
			0, 0,
			3, 0,
			0, 4,
		};
		mem::copy(&bin_u8[0], &pos_u8[0], 12);
		mem::copy(&bin_u8[12], &uv_raw[0], 12);
		String js_u8 =
			`{"asset":{"version":"2.0"},`
			`"scene":0,"scenes":[{"nodes":[0]}],`
			`"nodes":[{"name":"u8","mesh":0}],`
			`"meshes":[{"primitives":[{"attributes":{"POSITION":0,"TEXCOORD_0":1}}]}],`
			`"buffers":[{"byteLength":24}],`
			`"bufferViews":[`
				`{"buffer":0,"byteOffset":0,"byteLength":12,"byteStride":4,"target":34962},`
				`{"buffer":0,"byteOffset":12,"byteLength":12,"target":34962}`
			`],`
			`"accessors":[`
				`{"bufferView":0,"componentType":5121,"count":3,"type":"VEC3","normalized":true},`
				`{"bufferView":1,"componentType":5123,"count":3,"type":"VEC2"}`
			`]}`;
		kiln_quantize_test_helpers::write_raw_glb(path_u8, js_u8, bin_u8[..]);

		PolyMesh mu8 = glb::import_glb(path_u8, null, { .weld = false, .import_materials = false })!!;
		defer mu8.free();
		test::eq_approx(mu8.verts[1].x, 1.0, delta: 1e-5);
		test::eq_approx(mu8.verts[2].y, 1.0, delta: 1e-5);
		test::eq_approx(mu8.uvs[1].x, 3.0f, delta: 1e-5);
		test::eq_approx(mu8.uvs[2].y, 4.0f, delta: 1e-5);
	}
}

// 8. MCP `eval` and `export` with `quantize: true` + zero-leak verification under TrackingAllocator.
fn void test_quantize_mcp_and_zero_leaks()
{
	String p_eval = "/tmp/kiln_q_mcp_eval.glb";
	String p_exp = "/tmp/kiln_q_mcp_export.glb";
	defer (void)file::delete(p_eval);
	defer (void)file::delete(p_exp);

	{
		lang::Evaluator ev;
		ev.init(mem);
		defer ev.free();

		server::ServerHost host = { .evaluator = &ev };
		mcp::Server srv = server::new_mcp_server(&host);

		Object* eval_resp = kiln_quantize_test_helpers::rpc_call(
			&srv,
			`{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"eval","arguments":{`
			`"code":"body = box(1.0, 0.8, 1.0) | bevel(all, 0.05, segs=2) | ground()","preview":false,`
			`"export_path":"/tmp/kiln_q_mcp_eval.glb","quantize":true}}}`
		);
		defer eval_resp.free();
		Object* eval_data = json::parse(mem, kiln_quantize_test_helpers::get_rpc_text(eval_resp))!!;
		defer eval_data.free();
		test::eq(eval_data.get_bool("ok")!!, true);
		test::gt(eval_data.get("exported")!!.get_int("bytes")!!, 0);

		Object* exp_resp = kiln_quantize_test_helpers::rpc_call(
			&srv,
			`{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"export","arguments":{`
			`"path":"/tmp/kiln_q_mcp_export.glb","quantize":true,"collider":"box"}}}`
		);
		defer exp_resp.free();
		Object* exp_data = json::parse(mem, kiln_quantize_test_helpers::get_rpc_text(exp_resp))!!;
		defer exp_data.free();
		test::eq(exp_data.get_bool("ok")!!, true);
		test::eq(exp_data.get_int("colliders")!!, 1);

		Object* j1 = kiln_quantize_test_helpers::parse_glb_json(p_eval, mem);
		defer j1.free();
		test::eq(kiln_quantize_test_helpers::json_array_has_string(j1, "extensionsUsed", KHR_QUANT), true);
		test::eq(kiln_quantize_test_helpers::json_array_has_string(j1, "extensionsRequired", KHR_QUANT), true);

		Object* j2 = kiln_quantize_test_helpers::parse_glb_json(p_exp, mem);
		defer j2.free();
		test::eq(kiln_quantize_test_helpers::json_array_has_string(j2, "extensionsUsed", KHR_QUANT), true);
		test::eq(kiln_quantize_test_helpers::json_array_has_string(j2, "extensionsRequired", KHR_QUANT), true);
	}

	// Zero-leak verification under TrackingAllocator across quantized baked/unbaked export & import.
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	String p_leak1 = "/tmp/kiln_q_leak1.glb";
	String p_leak2 = "/tmp/kiln_q_leak2.glb";
	defer (void)file::delete(p_leak1);
	defer (void)file::delete(p_leak2);

	mem::@scoped(&tracker)
	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		EvalResult r = ev.eval(
`material m = pbr(color="#4a5a6a", rough=0.4, metal=0.6)
a = box(1.0, 0.5, 1.0) | ground() | mat(m) | collider("box")
b = cyl(0.3, 0.6, segs=12) | on(a) | mat(m) | collider("convex")
`);
		assert(r.ok, "Eval failed: %s", r.error);
		r.free();

		(void)glb::export_glb(&ev.scene, p_leak1, { .merge_all = true, .cull_hidden = true, .quantize = true })!!;

		tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
			.bake = { .res = 32, .disable_ao = true },
		}, null, &tracker)!!;
		defer baked.free();

		(void)glb::export_glb(&ev.scene, p_leak2, {
			.baked = &baked,
			.merge_all = true,
			.quantize = true,
			.collider_mode = MESH,
		})!!;

		mesh::Scene imp_scene;
		imp_scene.init(&tracker);
		defer imp_scene.free();

		PolyMesh imp1 = glb::import_glb(p_leak1, &imp_scene, allocator: &tracker)!!;
		defer imp1.free();
		PolyMesh imp2 = glb::import_glb(p_leak2, &imp_scene, allocator: &tracker)!!;
		defer imp2.free();
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
