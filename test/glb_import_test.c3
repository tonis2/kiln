module kiln_glb_import_test @test;

import std::collections::list;
import std::core::mem::allocators;
import std::core::test;
import std::io;
import std::io::file;
import std::math;
import std::math::vector;
import gltf;
import kiln::glb;
import kiln::kmath;
import kiln::mesh;

macro PolyMesh make_uv_box(double w, double h, double d, Vec3d center, MatId mat_primary, MatId mat_top)
{
	PolyMesh box = mesh::prim_box(w, h, d, mem)!!;
	box.transform(kmath::mat4d_translate(center));
	box.pivot = center;
	box.set_material(mat_primary);
	// Assign distinct material to +Y top face (index 4 in `prim_box`).
	box.faces[4].material = mat_top;

	box.uvs.clear();
	box.uvs_auto = false;
	for (sz fi = 0; fi < 6; fi++)
	{
		box.uvs.push({ 0.0f, 0.0f });
		box.uvs.push({ 1.0f, 0.0f });
		box.uvs.push({ 1.0f, 1.0f });
		box.uvs.push({ 0.0f, 1.0f });
	}

	return box;
}

macro void write_glb_from_json_and_bin(String path, String json_text, char[] bin_data)
{
	sz json_pad = (4 - (json_text.len % 4)) % 4;
	sz json_chunk_len = json_text.len + json_pad;
	sz bin_pad = (4 - (bin_data.len % 4)) % 4;
	sz bin_chunk_len = bin_data.len + bin_pad;
	uint total_len = (uint)(12 + 8 + json_chunk_len + 8 + bin_chunk_len);

	char[] buf = alloc::new_array(mem, char, total_len);
	defer alloc::free(mem, buf);

	sz pos = 0;
	// GLB header: magic "glTF", version 2, total byte length.
	buf[pos++] = 'g'; buf[pos++] = 'l'; buf[pos++] = 'T'; buf[pos++] = 'F';
	uint ver = 2;
	mem::copy(&buf[pos], &ver, 4); pos += 4;
	mem::copy(&buf[pos], &total_len, 4); pos += 4;

	// JSON chunk header + body + space padding.
	uint jlen = (uint)json_chunk_len;
	mem::copy(&buf[pos], &jlen, 4); pos += 4;
	buf[pos++] = 'J'; buf[pos++] = 'S'; buf[pos++] = 'O'; buf[pos++] = 'N';
	mem::copy(&buf[pos], json_text.ptr, json_text.len); pos += json_text.len;
	for (sz i = 0; i < json_pad; i++) buf[pos++] = ' ';

	// BIN chunk header + body + zero padding.
	uint blen = (uint)bin_chunk_len;
	mem::copy(&buf[pos], &blen, 4); pos += 4;
	buf[pos++] = 'B'; buf[pos++] = 'I'; buf[pos++] = 'N'; buf[pos++] = '\0';
	mem::copy(&buf[pos], bin_data.ptr, bin_data.len); pos += bin_data.len;
	for (sz i = 0; i < bin_pad; i++) buf[pos++] = 0;

	File handle = file::open(path, "wb")!!;
	defer handle.close()!!;
	io::write_all(&handle, buf)!!;
}

fn void test_roundtrip_multi_part_materials_and_uvs()
{
	String path = "/tmp/kiln_import_rt.glb";
	defer (void)file::delete(path);

	mesh::Scene src_scene;
	src_scene.init(mem);
	defer src_scene.free();

	MatId oak = src_scene.upsert_material({
		.name = "oak",
		.base_color = { 0.62f, 0.38f, 0.18f, 1.0f },
		.metallic = 0.05f,
		.roughness = 0.72f,
		.emissive = { 0.0f, 0.0f, 0.0f },
		.emissive_strength = 1.0f,
		.double_sided = false,
	});
	MatId brass = src_scene.upsert_material({
		.name = "brass",
		.base_color = { 0.85f, 0.68f, 0.25f, 0.80f },
		.metallic = 0.92f,
		.roughness = 0.22f,
		.emissive = { 0.30f, 0.15f, 0.05f },
		.emissive_strength = 1.0f,
		.double_sided = true,
	});
	MatId slate = src_scene.upsert_material({
		.name = "slate",
		.base_color = { 0.20f, 0.25f, 0.32f, 1.0f },
		.metallic = 0.10f,
		.roughness = 0.60f,
		.double_sided = false,
	});

	// Two disjoint closed boxes so both weld into watertight genus-0 shells.
	// body: 2.0 x 1.0 x 1.5 centered at (0, 0.5, 0) -> vol = 3.0; 5 oak faces (10 tris) + 1 brass face (2 tris)
	src_scene.set_part("body", make_uv_box(2.0, 1.0, 1.5, { 0.0, 0.5, 0.0 }, oak, brass));
	// lid:  2.0 x 0.25 x 1.5 centered at (0, 1.5, 0) -> vol = 0.75; 5 slate faces (10 tris) + 1 brass face (2 tris)
	src_scene.set_part("lid", make_uv_box(2.0, 0.25, 1.5, { 0.0, 1.5, 0.0 }, slate, brass));

	GlbExportStats stats = glb::export_glb(&src_scene, path)!!;
	test::eq(stats.nodes, 2);
	test::eq(stats.triangles, 24);

	mesh::Scene dst_scene;
	dst_scene.init(mem);
	defer dst_scene.free();

	PolyMesh imported = glb::import_glb(path, &dst_scene)!!;
	defer imported.free();

	// Verify watertightness, exact bounds, and exact volume.
	MeshInvariants inv = mesh::check_invariants(&imported);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.boundary_edges, 0);
	test::eq(inv.non_manifold_edges, 0);
	test::eq(inv.nan_verts, 0);
	test::eq(inv.degenerate_faces, 0);
	test::eq(inv.genus, 0);
	test::eq(inv.verts, 16);
	test::eq(inv.faces, 24);
	test::eq_approx(inv.volume, 3.75, delta: 1e-4);

	test::eq_approx(inv.bounds.min.x, -1.0, delta: 1e-5);
	test::eq_approx(inv.bounds.max.x,  1.0, delta: 1e-5);
	test::eq_approx(inv.bounds.min.y,  0.0, delta: 1e-5);
	test::eq_approx(inv.bounds.max.y,  1.625, delta: 1e-5);
	test::eq_approx(inv.bounds.min.z, -0.75, delta: 1e-5);
	test::eq_approx(inv.bounds.max.z,  0.75, delta: 1e-5);

	// Verify per-corner UVs survived export + import + vertex welding.
	test::eq(imported.uvs.len(), imported.face_verts.len());
	foreach (uv : imported.uvs)
	{
		test::ge(uv.x, -1e-5f);
		test::le(uv.x, 1.0001f);
		test::ge(uv.y, -1e-5f);
		test::le(uv.y, 1.0001f);
	}

	// Verify material sRGB round-trip accuracy.
	MatId dst_oak = dst_scene.find_material("oak")!!;
	MatId dst_brass = dst_scene.find_material("brass")!!;
	MatId dst_slate = dst_scene.find_material("slate")!!;

	MaterialDef m_oak = dst_scene.material_of(dst_oak);
	test::eq_approx(m_oak.base_color.x, 0.62f, delta: 1e-4);
	test::eq_approx(m_oak.base_color.y, 0.38f, delta: 1e-4);
	test::eq_approx(m_oak.base_color.z, 0.18f, delta: 1e-4);
	test::eq_approx(m_oak.base_color.w, 1.0f, delta: 1e-4);
	test::eq_approx(m_oak.metallic, 0.05f, delta: 1e-4);
	test::eq_approx(m_oak.roughness, 0.72f, delta: 1e-4);
	test::eq(m_oak.double_sided, false);

	MaterialDef m_brass = dst_scene.material_of(dst_brass);
	test::eq_approx(m_brass.base_color.x, 0.85f, delta: 1e-4);
	test::eq_approx(m_brass.base_color.y, 0.68f, delta: 1e-4);
	test::eq_approx(m_brass.base_color.z, 0.25f, delta: 1e-4);
	test::eq_approx(m_brass.base_color.w, 0.80f, delta: 1e-4);
	test::eq_approx(m_brass.metallic, 0.92f, delta: 1e-4);
	test::eq_approx(m_brass.roughness, 0.22f, delta: 1e-4);
	test::eq_approx(m_brass.emissive.x, 0.30f, delta: 1e-4);
	test::eq_approx(m_brass.emissive.y, 0.15f, delta: 1e-4);
	test::eq_approx(m_brass.emissive.z, 0.05f, delta: 1e-4);
	test::eq(m_brass.double_sided, true);

	MaterialDef m_slate = dst_scene.material_of(dst_slate);
	test::eq_approx(m_slate.base_color.x, 0.20f, delta: 1e-4);
	test::eq_approx(m_slate.base_color.y, 0.25f, delta: 1e-4);
	test::eq_approx(m_slate.base_color.z, 0.32f, delta: 1e-4);
	test::eq_approx(m_slate.metallic, 0.10f, delta: 1e-4);
	test::eq_approx(m_slate.roughness, 0.60f, delta: 1e-4);

	// Verify exact face material assignment counts.
	sz oak_tris = 0;
	sz brass_tris = 0;
	sz slate_tris = 0;
	foreach (f : imported.faces)
	{
		if (f.material == dst_oak) { oak_tris++; }
		else if (f.material == dst_brass) { brass_tris++; }
		else if (f.material == dst_slate) { slate_tris++; }
	}
	test::eq(oak_tris, 10);
	test::eq(brass_tris, 4);
	test::eq(slate_tris, 10);
}

fn void test_single_node_and_unwelded_import()
{
	String path = "/tmp/kiln_import_single.glb";
	defer (void)file::delete(path);

	mesh::Scene src_scene;
	src_scene.init(mem);
	defer src_scene.free();

	MatId mat_body = src_scene.upsert_material({ .name = "iron", .base_color = { 0.3f, 0.3f, 0.35f, 1.0f }, .metallic = 0.9f, .roughness = 0.4f });
	MatId mat_lid = src_scene.upsert_material({ .name = "copper", .base_color = { 0.8f, 0.45f, 0.25f, 1.0f }, .metallic = 1.0f, .roughness = 0.3f });

	src_scene.set_part("body", make_uv_box(2.0, 1.0, 2.0, { 0.0, 0.5, 0.0 }, mat_body, mat_body));
	src_scene.set_part("lid", make_uv_box(1.0, 0.5, 1.0, { 3.0, 2.0, -1.0 }, mat_lid, mat_lid));
	(void)glb::export_glb(&src_scene, path)!!;

	mesh::Scene dst_scene;
	dst_scene.init(mem);
	defer dst_scene.free();

	PolyMesh lid = glb::import_glb(
		path,
		&dst_scene,
		{ .weld = true, .weld_eps = 1e-6, .import_materials = true, .node_name = "lid" }
	)!!;
	defer lid.free();

	MeshInvariants inv = mesh::check_invariants(&lid);
	test::eq(inv.ok, true);
	test::eq(inv.verts, 8);
	test::eq(inv.faces, 12);
	test::eq_approx(inv.volume, 0.5, delta: 1e-5);
	test::eq_approx(inv.bounds.min.x, 2.5, delta: 1e-5);
	test::eq_approx(inv.bounds.max.x, 3.5, delta: 1e-5);
	test::eq_approx(inv.bounds.min.y, 1.75, delta: 1e-5);
	test::eq_approx(inv.bounds.max.y, 2.25, delta: 1e-5);
	test::eq_approx(inv.bounds.min.z, -1.5, delta: 1e-5);
	test::eq_approx(inv.bounds.max.z, -0.5, delta: 1e-5);

	// Only "copper" should be imported into dst_scene (not "iron").
	MatId copper_id = dst_scene.find_material("copper")!!;
	test::@error(dst_scene.find_material("iron"), mesh::MATERIAL_NOT_FOUND);
	foreach (f : lid.faces) test::eq(f.material, copper_id);

	// Unwelded import keeps flat-shaded split vertices (24 for a box).
	PolyMesh raw = glb::import_glb(
		path,
		null,
		{ .weld = false, .import_materials = false, .node_name = "lid" }
	)!!;
	defer raw.free();
	test::eq(raw.verts.len(), 24);
	test::eq(raw.faces.len(), 12);
	foreach (f : raw.faces) test::eq(f.material, (MatId)0);
}

fn void test_helper_nodes_skipped_and_partial_uvs_dropped()
{
	String path = "/tmp/kiln_import_helpers.glb";
	defer (void)file::delete(path);

	mesh::Scene src;
	src.init(mem);
	defer src.free();

	src.set_part("crate", make_uv_box(1.0, 1.0, 1.0, { 0.0, 0.5, 0.0 }, 0, 0));
	src.set_part("UCX_crate", mesh::prim_box(2.0, 2.0, 2.0, mem)!!);
	src.set_part("crate_LOD1", mesh::prim_box(3.0, 3.0, 3.0, mem)!!);
	src.set_part("crate_LOD2", mesh::prim_box(4.0, 4.0, 4.0, mem)!!);
	src.set_part("crate_LOD3", mesh::prim_box(5.0, 5.0, 5.0, mem)!!);
	(void)glb::export_glb(&src, path)!!;

	PolyMesh m = glb::import_glb(path)!!;
	defer m.free();
	MeshInvariants inv = mesh::check_invariants(&m);
	test::eq(inv.ok, true);
	test::eq(inv.faces, 12);
	test::eq_approx(inv.volume, 1.0, delta: 1e-5);
	test::eq(m.uvs.len(), m.face_verts.len());

	// Add a visual part without UVs -> partial UVs must result in empty `uvs`.
	PolyMesh plain = mesh::prim_box(1.0, 1.0, 1.0, mem)!!;
	plain.uvs.clear();
	plain.uvs_auto = false;
	plain.transform(kmath::mat4d_translate({ 5.0, 0.5, 0.0 }));
	src.set_part("plain", plain);
	(void)glb::export_glb(&src, path)!!;

	PolyMesh both = glb::import_glb(path)!!;
	defer both.free();
	test::eq(both.faces.len(), 24);
	test::eq(both.uvs.len(), 0);
}

fn void test_index_types_non_indexed_and_unnamed_material()
{
	String path = "/tmp/kiln_import_idx_types.glb";
	defer (void)file::delete(path);

	GltfBuilder builder = gltf::builder(mem);
	defer builder.free();

	Vec3[3] tri_pos = {
		{ 0.0f, 0.0f, 0.0f },
		{ 1.0f, 0.0f, 0.0f },
		{ 0.0f, 1.0f, 0.0f },
	};

	// Unnamed material -> deterministic fallback "glb_mat_0".
	uint unnamed_mat = builder.add_material("", base_color: { 0.5f, 0.25f, 0.125f, 1.0f }, metallic: 0.4f, roughness: 0.6f);

	// 1. UNSIGNED_BYTE (CHAR) indexed triangle at x = 0.
	uint pos0 = builder.add_positions(tri_pos[..]);
	char[3] u8_idx = { 0, 1, 2 };
	uint u8_view = builder.add_view(u8_idx[..], target: gltf::ELEMENT_ARRAY_BUFFER_TARGET);
	uint u8_acc = builder.add_accessor(u8_view, gltf::DataType.CHAR, gltf::AccessorType.SCALAR, 3);
	uint m0 = builder.add_mesh("u8_tri");
	WriteAttribute[1] attr0 = { { .name = "POSITION", .accessor = pos0 } };
	builder.add_primitive(m0, attr0[..], indices: (int)u8_acc, material: (int)unnamed_mat);
	builder.add_root(builder.add_node("u8_tri", mesh: (int)m0, translation: { 0.0f, 0.0f, 0.0f }));

	// 2. UNSIGNED_SHORT indexed triangle at x = 2.
	uint pos1 = builder.add_positions(tri_pos[..]);
	uint[3] u16_src = { 0, 1, 2 };
	uint u16_acc = builder.add_indices(u16_src[..]);
	uint m1 = builder.add_mesh("u16_tri");
	WriteAttribute[1] attr1 = { { .name = "POSITION", .accessor = pos1 } };
	builder.add_primitive(m1, attr1[..], indices: (int)u16_acc, material: (int)unnamed_mat);
	builder.add_root(builder.add_node("u16_tri", mesh: (int)m1, translation: { 2.0f, 0.0f, 0.0f }));

	// 3. UNSIGNED_INT indexed triangle at x = 4.
	uint pos2 = builder.add_positions(tri_pos[..]);
	sz u32_off = builder.begin_view();
	builder.append_u32(0);
	builder.append_u32(1);
	builder.append_u32(2);
	uint u32_view = builder.end_view(u32_off, target: gltf::ELEMENT_ARRAY_BUFFER_TARGET);
	uint u32_acc = builder.add_accessor(u32_view, gltf::DataType.UINT, gltf::AccessorType.SCALAR, 3);
	uint m2 = builder.add_mesh("u32_tri");
	WriteAttribute[1] attr2 = { { .name = "POSITION", .accessor = pos2 } };
	builder.add_primitive(m2, attr2[..], indices: (int)u32_acc, material: (int)unnamed_mat);
	builder.add_root(builder.add_node("u32_tri", mesh: (int)m2, translation: { 4.0f, 0.0f, 0.0f }));

	// 4. Non-indexed TRIANGLES primitive at x = 6.
	uint pos3 = builder.add_positions(tri_pos[..]);
	uint m3 = builder.add_mesh("raw_tri");
	WriteAttribute[1] attr3 = { { .name = "POSITION", .accessor = pos3 } };
	builder.add_primitive(m3, attr3[..], indices: -1, material: (int)unnamed_mat);
	builder.add_root(builder.add_node("raw_tri", mesh: (int)m3, translation: { 6.0f, 0.0f, 0.0f }));

	builder.save_glb(path)!!;

	mesh::Scene dst;
	dst.init(mem);
	defer dst.free();

	PolyMesh imported = glb::import_glb(path, &dst)!!;
	defer imported.free();

	test::eq(imported.faces.len(), 4);
	test::eq(imported.verts.len(), 12);
	Aabb3d box = imported.aabb();
	test::eq_approx(box.min.x, 0.0, delta: 1e-5);
	test::eq_approx(box.max.x, 7.0, delta: 1e-5);
	test::eq_approx(box.max.y, 1.0, delta: 1e-5);

	// Unnamed glTF material 0 must receive fallback name "glb_mat_0".
	MatId fallback_id = dst.find_material("glb_mat_0")!!;
	MaterialDef md = dst.material_of(fallback_id);
	test::eq_approx(md.base_color.x, kmath::linear_to_srgb(0.5f), delta: 1e-4);
	test::eq_approx(md.metallic, 0.4f, delta: 1e-4);
	test::eq_approx(md.roughness, 0.6f, delta: 1e-4);
	foreach (f : imported.faces) test::eq(f.material, fallback_id);
}

fn void test_mirrored_node_flips_winding()
{
	String path = "/tmp/kiln_import_mirror.glb";
	defer (void)file::delete(path);

	// Build a unit cube [0..1]x[0..1]x[0..1] in binary buffer, then place under a negative-det X-mirror matrix.
	float[24] positions = {
		0, 0, 0,  1, 0, 0,  1, 1, 0,  0, 1, 0,
		0, 0, 1,  1, 0, 1,  1, 1, 1,  0, 1, 1,
	};
	ushort[36] indices = {
		4, 5, 6,  4, 6, 7, // +Z
		1, 0, 3,  1, 3, 2, // -Z
		5, 1, 2,  5, 2, 6, // +X
		0, 4, 7,  0, 7, 3, // -X
		7, 6, 2,  7, 2, 3, // +Y
		0, 1, 5,  0, 5, 4, // -Y
	};

	char[96 + 72] bin;
	mem::copy(&bin[0], &positions[0], 96);
	mem::copy(&bin[96], &indices[0], 72);

	String json_text =
		"{\"asset\":{\"version\":\"2.0\"},"
		"\"scenes\":[{\"nodes\":[0]}],"
		"\"nodes\":[{\"name\":\"mirrored\",\"mesh\":0,\"matrix\":[-1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]}],"
		"\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"indices\":1}]}],"
		"\"buffers\":[{\"byteLength\":168}],"
		"\"bufferViews\":["
			"{\"buffer\":0,\"byteOffset\":0,\"byteLength\":96},"
			"{\"buffer\":0,\"byteOffset\":96,\"byteLength\":72}"
		"],"
		"\"accessors\":["
			"{\"bufferView\":0,\"componentType\":5126,\"count\":8,\"type\":\"VEC3\"},"
			"{\"bufferView\":1,\"componentType\":5123,\"count\":36,\"type\":\"SCALAR\"}"
		"]}";

	write_glb_from_json_and_bin(path, json_text, bin[..]);

	PolyMesh imported = glb::import_glb(path)!!;
	defer imported.free();

	MeshInvariants inv = mesh::check_invariants(&imported);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq_approx(inv.volume, 1.0, delta: 1e-5);
	// Cube [0..1] mirrored across X must occupy [-1..0].
	test::eq_approx(inv.bounds.min.x, -1.0, delta: 1e-5);
	test::eq_approx(inv.bounds.max.x,  0.0, delta: 1e-5);
	test::eq_approx(inv.bounds.min.y,  0.0, delta: 1e-5);
	test::eq_approx(inv.bounds.max.y,  1.0, delta: 1e-5);
}

fn void test_errors_budgets_and_zero_leaks()
{
	String valid_path = "/tmp/kiln_import_leak.glb";
	String budget_faces_path = "/tmp/kiln_import_budget_faces.glb";
	String budget_nodes_path = "/tmp/kiln_import_budget_nodes.glb";
	defer (void)file::delete(valid_path);
	defer (void)file::delete(budget_faces_path);
	defer (void)file::delete(budget_nodes_path);

	// 1. Export a small valid fixture.
	{
		mesh::Scene src;
		src.init(mem);
		defer src.free();
		MatId m = src.upsert_material({ .name = "stone", .base_color = { 0.5f, 0.5f, 0.5f, 1.0f }, .roughness = 0.8f });
		src.set_part("block", make_uv_box(1.0, 1.0, 1.0, { 0.0, 0.5, 0.0 }, m, m));
		(void)glb::export_glb(&src, valid_path)!!;
	}

	// 2. Build a face-budget-exceeding fixture (IMPORT_MAX_FACES + 1 triangles using 1-byte indices).
	{
		GltfBuilder builder = gltf::builder(mem);
		defer builder.free();

		Vec3[3] tri = { { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 } };
		uint pos_acc = builder.add_positions(tri[..]);

		sz idx_count = (glb::IMPORT_MAX_FACES + 1) * 3;
		char[] u8_idx = alloc::new_array(mem, char, idx_count);
		defer alloc::free(mem, u8_idx);
		for (sz i = 0; i < idx_count; i += 3)
		{
			u8_idx[i] = 0;
			u8_idx[i + 1] = 1;
			u8_idx[i + 2] = 2;
		}
		uint idx_view = builder.add_view(u8_idx, target: gltf::ELEMENT_ARRAY_BUFFER_TARGET);
		uint idx_acc = builder.add_accessor(idx_view, gltf::DataType.CHAR, gltf::AccessorType.SCALAR, (uint)idx_count);

		uint m = builder.add_mesh("huge");
		WriteAttribute[1] attrs = { { .name = "POSITION", .accessor = pos_acc } };
		builder.add_primitive(m, attrs[..], indices: (int)idx_acc);
		builder.add_root(builder.add_node("huge", mesh: (int)m));
		builder.save_glb(budget_faces_path)!!;
	}

	// 3. Build a node-budget-exceeding fixture (IMPORT_MAX_NODES + 1 nodes).
	{
		GltfBuilder builder = gltf::builder(mem);
		defer builder.free();

		Vec3[3] tri = { { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 } };
		uint pos_acc = builder.add_positions(tri[..]);
		uint m = builder.add_mesh("tiny");
		WriteAttribute[1] attrs = { { .name = "POSITION", .accessor = pos_acc } };
		builder.add_primitive(m, attrs[..]);
		for (sz i = 0; i <= glb::IMPORT_MAX_NODES; i++)
		{
			builder.add_root(builder.add_node("n", mesh: (int)m));
		}
		builder.save_glb(budget_nodes_path)!!;
	}

	// Verify all error paths + happy path leak zero bytes under TrackingAllocator.
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		mesh::Scene dst;
		dst.init(&tracker);
		defer dst.free();

		// Non-existent file -> IMPORT_OPEN_FAILED.
		test::@error(
			glb::import_glb("/tmp/kiln_definitely_missing_99999.glb", &dst, allocator: &tracker),
			glb::IMPORT_OPEN_FAILED
		);

		// Missing node_name -> IMPORT_EMPTY_MESH.
		test::@error(
			glb::import_glb(
				valid_path,
				&dst,
				{ .weld = true, .import_materials = true, .node_name = "does_not_exist" },
				allocator: &tracker
			),
			glb::IMPORT_EMPTY_MESH
		);

		// Budget exceeded (faces & nodes) -> IMPORT_BUDGET_EXCEEDED.
		test::@error(
			glb::import_glb(budget_faces_path, &dst, allocator: &tracker),
			glb::IMPORT_BUDGET_EXCEEDED
		);
		test::@error(
			glb::import_glb(budget_nodes_path, &dst, allocator: &tracker),
			glb::IMPORT_BUDGET_EXCEEDED
		);

		// Happy path allocates on tracker and frees cleanly.
		PolyMesh ok = glb::import_glb(valid_path, &dst, allocator: &tracker)!!;
		test::eq(ok.faces.len(), 12);
		ok.free();
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_hierarchy_no_scenes_and_strip_with_lines()
{
	String path_hier = "/tmp/kiln_import_hier.glb";
	String path_strip = "/tmp/kiln_import_strip.glb";
	defer (void)file::delete(path_hier);
	defer (void)file::delete(path_strip);

	// 1. GLB with NO "scenes" array and a parent->child transform hierarchy.
	// Parent rotates +90 deg around Y (x->-z, z->x) and translates by (1, 2, 3);
	// Child translates local (2, 0, 0) -> world (1, 2, 1).
	float[9] tri_pos = { 0, 0, 0,  1, 0, 0,  0, 1, 0 };
	char[36] hier_bin;
	mem::copy(&hier_bin[0], &tri_pos[0], 36);

	// Quaternion for +90 deg around Y: (0, sin(45), 0, cos(45)) = (0, 0.70710678, 0, 0.70710678).
	String hier_json =
		"{\"asset\":{\"version\":\"2.0\"},"
		"\"nodes\":["
			"{\"name\":\"parent\",\"translation\":[1,2,3],\"rotation\":[0,0.70710678,0,0.70710678],\"children\":[1]},"
			"{\"name\":\"child\",\"mesh\":0,\"translation\":[2,0,0]}"
		"],"
		"\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0}}]}],"
		"\"buffers\":[{\"byteLength\":36}],"
		"\"bufferViews\":[{\"buffer\":0,\"byteOffset\":0,\"byteLength\":36}],"
		"\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}]}";

	write_glb_from_json_and_bin(path_hier, hier_json, hier_bin[..]);

	PolyMesh hm = glb::import_glb(path_hier)!!;
	defer hm.free();
	test::eq(hm.faces.len(), 1);
	Aabb3d hb = hm.aabb();
	// Local (0,0,0) -> (1,2,1), (1,0,0) -> (1,2,0), (0,1,0) -> (1,3,1).
	test::eq_approx(hb.min.x, 1.0, delta: 1e-4);
	test::eq_approx(hb.max.x, 1.0, delta: 1e-4);
	test::eq_approx(hb.min.y, 2.0, delta: 1e-4);
	test::eq_approx(hb.max.y, 3.0, delta: 1e-4);
	test::eq_approx(hb.min.z, 0.0, delta: 1e-4);
	test::eq_approx(hb.max.z, 1.0, delta: 1e-4);

	// 2. TRIANGLE_STRIP quad with exact UVs + a sibling LINES primitive (skipped, does not drop UVs)
	//    + shared POSITION accessor with extra unused vertices (compacted when weld=false).
	GltfBuilder builder = gltf::builder(mem);
	defer builder.free();

	Vec3[6] shared_pos = {
		{ 0.0f, 0.0f, 0.0f },
		{ 1.0f, 0.0f, 0.0f },
		{ 0.0f, 1.0f, 0.0f },
		{ 1.0f, 1.0f, 0.0f },
		{ 9.0f, 9.0f, 9.0f }, // unused by strip, used only by LINES
		{ 8.0f, 8.0f, 8.0f }, // unused by strip, used only by LINES
	};
	Vec2[6] shared_uv = {
		{ 0.1f, 0.2f },
		{ 0.9f, 0.2f },
		{ 0.1f, 0.8f },
		{ 0.9f, 0.8f },
		{ 0.0f, 0.0f },
		{ 0.0f, 0.0f },
	};
	uint[4] strip_idx = { 0, 1, 2, 3 };
	uint[2] line_idx = { 4, 5 };

	uint pos_acc = builder.add_positions(shared_pos[..]);
	uint uv_acc = builder.add_vec2(shared_uv[..]);
	uint strip_acc = builder.add_indices(strip_idx[..]);
	uint line_acc = builder.add_indices(line_idx[..]);

	uint mesh_id = builder.add_mesh("strip_mesh");
	WriteAttribute[2] strip_attrs = {
		{ .name = "POSITION", .accessor = pos_acc },
		{ .name = "TEXCOORD_0", .accessor = uv_acc },
	};
	WriteAttribute[1] line_attrs = {
		{ .name = "POSITION", .accessor = pos_acc },
	};
	builder.add_primitive(mesh_id, strip_attrs[..], indices: (int)strip_acc, mode: gltf::Mode.TRIANGLE_STRIP);
	builder.add_primitive(mesh_id, line_attrs[..], indices: (int)line_acc, mode: gltf::Mode.LINES);
	builder.add_root(builder.add_node("strip_node", mesh: (int)mesh_id));
	builder.save_glb(path_strip)!!;

	PolyMesh sm = glb::import_glb(path_strip, null, { .weld = false, .import_materials = false })!!;
	defer sm.free();

	test::eq(sm.faces.len(), 2);
	// Only the 4 vertices referenced by the strip are kept (unused line vertices compacted away).
	test::eq(sm.verts.len(), 4);
	// Both triangles from the strip must face +Z consistently.
	Vec3d n0 = sm.face_normal(0);
	Vec3d n1 = sm.face_normal(1);
	test::eq_approx(n0.z, 1.0, delta: 1e-5);
	test::eq_approx(n1.z, 1.0, delta: 1e-5);
	// Exact UVs preserved despite the skipped UV-less LINES primitive.
	test::eq(sm.uvs.len(), 6);
	test::eq_approx(sm.uvs[0].x, 0.1f, delta: 1e-5);
	test::eq_approx(sm.uvs[0].y, 0.2f, delta: 1e-5);
	test::eq_approx(sm.uvs[1].x, 0.9f, delta: 1e-5);
	test::eq_approx(sm.uvs[2].y, 0.8f, delta: 1e-5);
}

fn void test_roundtrip_pbr_extensions()
{
	String path = "/tmp/kiln_import_pbr_ext.glb";
	defer (void)file::delete(path);

	mesh::Scene src;
	src.init(mem);
	defer src.free();

	MatId velvet = src.upsert_material({
		.name = "velvet",
		.base_color = { 0.30f, 0.10f, 0.16f, 1.0f },
		.roughness = 0.85f,
		.sheen_color = { 0.85f, 0.45f, 0.65f },
		.sheen_roughness = 0.42f,
	});
	MatId lacquer = src.upsert_material({
		.name = "lacquer",
		.base_color = { 0.12f, 0.18f, 0.28f, 1.0f },
		.roughness = 0.30f,
		.clearcoat = 0.90f,
		.clearcoat_roughness = 0.15f,
		.has_ior = true,
		.ior = 1.62f,
	});
	MatId water = src.upsert_material({
		.name = "water",
		.base_color = { 0.50f, 0.75f, 0.90f, 0.45f },
		.roughness = 0.05f,
		.has_ior = true,
		.ior = 1.33f,
	});
	MatId neon = src.upsert_material({
		.name = "neon",
		.base_color = { 0.20f, 0.20f, 0.20f, 1.0f },
		.roughness = 0.40f,
		.emissive = { 0.95f, 0.40f, 0.20f },
		.emissive_strength = 4.25f,
	});
	MatId billboard = src.upsert_material({
		.name = "billboard",
		.base_color = { 0.92f, 0.84f, 0.30f, 1.0f },
		.roughness = 0.50f,
		.sheen_color = { 0.70f, 0.70f, 0.70f },
		.sheen_roughness = 0.50f,
		.clearcoat = 0.80f,
		.clearcoat_roughness = 0.10f,
		.has_ior = true,
		.ior = 1.80f,
		.unlit = true,
	});
	MatId plain = src.upsert_material({
		.name = "plain",
		.base_color = { 0.50f, 0.52f, 0.54f, 1.0f },
		.roughness = 0.60f,
	});

	src.set_part("p_velvet", make_uv_box(0.6, 0.6, 0.6, { -2.5, 0.3, 0.0 }, velvet, velvet));
	src.set_part("p_lacquer", make_uv_box(0.6, 0.6, 0.6, { -1.5, 0.3, 0.0 }, lacquer, lacquer));
	src.set_part("p_water", make_uv_box(0.6, 0.6, 0.6, { -0.5, 0.3, 0.0 }, water, water));
	src.set_part("p_neon", make_uv_box(0.6, 0.6, 0.6, { 0.5, 0.3, 0.0 }, neon, neon));
	src.set_part("p_billboard", make_uv_box(0.6, 0.6, 0.6, { 1.5, 0.3, 0.0 }, billboard, billboard));
	src.set_part("p_plain", make_uv_box(0.6, 0.6, 0.6, { 2.5, 0.3, 0.0 }, plain, plain));

	(void)glb::export_glb(&src, path)!!;

	mesh::Scene dst;
	dst.init(mem);
	defer dst.free();

	PolyMesh imported = glb::import_glb(path, &dst)!!;
	defer imported.free();

	MaterialDef m_velvet = dst.material_of(dst.find_material("velvet")!!);
	test::eq_approx(m_velvet.sheen_color.x, 0.85f, delta: 1e-4);
	test::eq_approx(m_velvet.sheen_color.y, 0.45f, delta: 1e-4);
	test::eq_approx(m_velvet.sheen_color.z, 0.65f, delta: 1e-4);
	test::eq_approx(m_velvet.sheen_roughness, 0.42f, delta: 1e-4);
	test::eq_approx(m_velvet.clearcoat, 0.0f, delta: 1e-5);
	test::eq(m_velvet.has_ior, false);
	test::eq(m_velvet.unlit, false);

	MaterialDef m_lacquer = dst.material_of(dst.find_material("lacquer")!!);
	test::eq_approx(m_lacquer.clearcoat, 0.90f, delta: 1e-4);
	test::eq_approx(m_lacquer.clearcoat_roughness, 0.15f, delta: 1e-4);
	test::eq(m_lacquer.has_ior, true);
	test::eq_approx(m_lacquer.ior, 1.62f, delta: 1e-4);
	test::eq(m_lacquer.unlit, false);

	MaterialDef m_water = dst.material_of(dst.find_material("water")!!);
	test::eq(m_water.has_ior, true);
	test::eq_approx(m_water.ior, 1.33f, delta: 1e-4);
	test::eq_approx(m_water.base_color.w, 0.45f, delta: 1e-4);
	test::eq(m_water.unlit, false);

	MaterialDef m_neon = dst.material_of(dst.find_material("neon")!!);
	test::eq_approx(m_neon.emissive.x, 0.95f, delta: 1e-4);
	test::eq_approx(m_neon.emissive.y, 0.40f, delta: 1e-4);
	test::eq_approx(m_neon.emissive.z, 0.20f, delta: 1e-4);
	test::eq_approx(m_neon.emissive_strength, 4.25f, delta: 1e-4);
	test::eq(m_neon.unlit, false);

	// Unlit material drops lighting extensions on export and stays clean on import.
	MaterialDef m_billboard = dst.material_of(dst.find_material("billboard")!!);
	test::eq(m_billboard.unlit, true);
	test::eq(m_billboard.has_ior, false);
	test::eq_approx(m_billboard.ior, 1.5f, delta: 1e-5);
	test::eq_approx(m_billboard.sheen_color.x, 0.0f, delta: 1e-5);
	test::eq_approx(m_billboard.sheen_color.y, 0.0f, delta: 1e-5);
	test::eq_approx(m_billboard.sheen_color.z, 0.0f, delta: 1e-5);
	test::eq_approx(m_billboard.sheen_roughness, 0.0f, delta: 1e-5);
	test::eq_approx(m_billboard.clearcoat, 0.0f, delta: 1e-5);
	test::eq_approx(m_billboard.clearcoat_roughness, 0.0f, delta: 1e-5);
	test::eq_approx(m_billboard.base_color.x, 0.92f, delta: 1e-4);
	test::eq_approx(m_billboard.base_color.y, 0.84f, delta: 1e-4);
	test::eq_approx(m_billboard.base_color.z, 0.30f, delta: 1e-4);

	MaterialDef m_plain = dst.material_of(dst.find_material("plain")!!);
	test::eq(m_plain.unlit, false);
	test::eq(m_plain.has_ior, false);
	test::eq_approx(m_plain.ior, 1.5f, delta: 1e-5);
	test::eq_approx(m_plain.emissive_strength, 1.0f, delta: 1e-5);
	test::eq_approx(m_plain.sheen_color.x, 0.0f, delta: 1e-5);
	test::eq_approx(m_plain.clearcoat, 0.0f, delta: 1e-5);
}

fn void test_roundtrip_phase2_pbr_extensions()
{
	String path = "/tmp/kiln_import_phase2_pbr_ext.glb";
	defer (void)file::delete(path);

	mesh::Scene src;
	src.init(mem);
	defer src.free();

	MatId brushed = src.upsert_material({
		.name = "brushed",
		.base_color = { 0.78f, 0.80f, 0.84f, 1.0f },
		.metallic = 0.90f,
		.roughness = 0.28f,
		.anisotropy = 0.72f,
		.anisotropy_rotation = 0.65f,
	});
	MatId gem_spec = src.upsert_material({
		.name = "gem_spec",
		.base_color = { 0.18f, 0.24f, 0.36f, 1.0f },
		.roughness = 0.22f,
		.has_specular = true,
		.specular = 0.38f,
		.specular_color = { 0.88f, 0.62f, 0.94f },
	});
	MatId crystal = src.upsert_material({
		.name = "crystal",
		.base_color = { 0.96f, 0.98f, 0.99f, 1.0f },
		.roughness = 0.04f,
		.has_ior = true,
		.ior = 1.54f,
		.transmission = 0.94f,
		.has_volume = true,
		.thickness = 0.08f,
		.attenuation_distance = 0.75f,
		.attenuation_color = { 0.72f, 0.94f, 0.80f },
		.dispersion = 0.42f,
	});
	MatId unlit_p2 = src.upsert_material({
		.name = "unlit_p2",
		.base_color = { 0.92f, 0.84f, 0.30f, 1.0f },
		.roughness = 0.50f,
		.anisotropy = 0.80f,
		.anisotropy_rotation = 0.50f,
		.has_specular = true,
		.specular = 0.35f,
		.specular_color = { 0.50f, 0.70f, 0.90f },
		.transmission = 0.85f,
		.has_volume = true,
		.thickness = 0.15f,
		.attenuation_distance = 0.50f,
		.attenuation_color = { 0.60f, 0.85f, 0.70f },
		.dispersion = 0.35f,
		.unlit = true,
	});
	MatId plain = src.upsert_material({
		.name = "plain",
		.base_color = { 0.50f, 0.52f, 0.54f, 1.0f },
		.roughness = 0.60f,
	});

	src.set_part("p_brushed", make_uv_box(0.6, 0.6, 0.6, { -2.0, 0.3, 0.0 }, brushed, brushed));
	src.set_part("p_spec", make_uv_box(0.6, 0.6, 0.6, { -1.0, 0.3, 0.0 }, gem_spec, gem_spec));
	src.set_part("p_crystal", make_uv_box(0.6, 0.6, 0.6, { 0.0, 0.3, 0.0 }, crystal, crystal));
	src.set_part("p_unlit", make_uv_box(0.6, 0.6, 0.6, { 1.0, 0.3, 0.0 }, unlit_p2, unlit_p2));
	src.set_part("p_plain", make_uv_box(0.6, 0.6, 0.6, { 2.0, 0.3, 0.0 }, plain, plain));

	(void)glb::export_glb(&src, path)!!;

	mesh::Scene dst;
	dst.init(mem);
	defer dst.free();

	PolyMesh imported = glb::import_glb(path, &dst)!!;
	defer imported.free();

	MaterialDef m_brushed = dst.material_of(dst.find_material("brushed")!!);
	test::eq_approx(m_brushed.anisotropy, 0.72f, delta: 1e-4);
	test::eq_approx(m_brushed.anisotropy_rotation, 0.65f, delta: 1e-4);
	test::eq(m_brushed.has_specular, false);
	test::eq_approx(m_brushed.specular, 1.0f, delta: 1e-5);
	test::eq(m_brushed.has_volume, false);
	test::eq_approx(m_brushed.transmission, 0.0f, delta: 1e-5);
	test::eq_approx(m_brushed.dispersion, 0.0f, delta: 1e-5);

	MaterialDef m_spec = dst.material_of(dst.find_material("gem_spec")!!);
	test::eq(m_spec.has_specular, true);
	test::eq_approx(m_spec.specular, 0.38f, delta: 1e-4);
	test::eq_approx(m_spec.specular_color.x, 0.88f, delta: 1e-4);
	test::eq_approx(m_spec.specular_color.y, 0.62f, delta: 1e-4);
	test::eq_approx(m_spec.specular_color.z, 0.94f, delta: 1e-4);
	test::eq_approx(m_spec.anisotropy, 0.0f, delta: 1e-5);
	test::eq(m_spec.has_volume, false);

	MaterialDef m_crystal = dst.material_of(dst.find_material("crystal")!!);
	test::eq(m_crystal.has_ior, true);
	test::eq_approx(m_crystal.ior, 1.54f, delta: 1e-4);
	test::eq_approx(m_crystal.transmission, 0.94f, delta: 1e-4);
	test::eq(m_crystal.has_volume, true);
	test::eq_approx(m_crystal.thickness, 0.08f, delta: 1e-4);
	test::eq_approx(m_crystal.attenuation_distance, 0.75f, delta: 1e-4);
	test::eq_approx(m_crystal.attenuation_color.x, 0.72f, delta: 1e-4);
	test::eq_approx(m_crystal.attenuation_color.y, 0.94f, delta: 1e-4);
	test::eq_approx(m_crystal.attenuation_color.z, 0.80f, delta: 1e-4);
	test::eq_approx(m_crystal.dispersion, 0.42f, delta: 1e-4);

	MaterialDef m_unlit = dst.material_of(dst.find_material("unlit_p2")!!);
	test::eq(m_unlit.unlit, true);
	test::eq_approx(m_unlit.anisotropy, 0.0f, delta: 1e-5);
	test::eq_approx(m_unlit.anisotropy_rotation, 0.0f, delta: 1e-5);
	test::eq(m_unlit.has_specular, false);
	test::eq_approx(m_unlit.specular, 1.0f, delta: 1e-5);
	test::eq_approx(m_unlit.specular_color.x, 1.0f, delta: 1e-5);
	test::eq_approx(m_unlit.specular_color.y, 1.0f, delta: 1e-5);
	test::eq_approx(m_unlit.specular_color.z, 1.0f, delta: 1e-5);
	test::eq_approx(m_unlit.transmission, 0.0f, delta: 1e-5);
	test::eq(m_unlit.has_volume, false);
	test::eq_approx(m_unlit.thickness, 0.0f, delta: 1e-5);
	test::eq_approx(m_unlit.attenuation_distance, 0.0f, delta: 1e-5);
	test::eq_approx(m_unlit.attenuation_color.x, 1.0f, delta: 1e-5);
	test::eq_approx(m_unlit.attenuation_color.y, 1.0f, delta: 1e-5);
	test::eq_approx(m_unlit.attenuation_color.z, 1.0f, delta: 1e-5);
	test::eq_approx(m_unlit.dispersion, 0.0f, delta: 1e-5);

	MaterialDef m_plain = dst.material_of(dst.find_material("plain")!!);
	test::eq(m_plain.unlit, false);
	test::eq_approx(m_plain.anisotropy, 0.0f, delta: 1e-5);
	test::eq_approx(m_plain.anisotropy_rotation, 0.0f, delta: 1e-5);
	test::eq(m_plain.has_specular, false);
	test::eq_approx(m_plain.specular, 1.0f, delta: 1e-5);
	test::eq_approx(m_plain.specular_color.x, 1.0f, delta: 1e-5);
	test::eq_approx(m_plain.specular_color.y, 1.0f, delta: 1e-5);
	test::eq_approx(m_plain.specular_color.z, 1.0f, delta: 1e-5);
	test::eq_approx(m_plain.transmission, 0.0f, delta: 1e-5);
	test::eq(m_plain.has_volume, false);
	test::eq_approx(m_plain.thickness, 0.0f, delta: 1e-5);
	test::eq_approx(m_plain.attenuation_distance, 0.0f, delta: 1e-5);
	test::eq_approx(m_plain.attenuation_color.x, 1.0f, delta: 1e-5);
	test::eq_approx(m_plain.attenuation_color.y, 1.0f, delta: 1e-5);
	test::eq_approx(m_plain.attenuation_color.z, 1.0f, delta: 1e-5);
	test::eq_approx(m_plain.dispersion, 0.0f, delta: 1e-5);
}

fn void test_glb_import_mesh_groups_as_tags_scale_and_placement()
{
	String path = "/tmp/kiln_import_glb_tags.glb";
	defer (void)file::delete(path);

	mesh::Scene src_scene;
	src_scene.init(mem);
	defer src_scene.free();

	MatId mat_a = src_scene.upsert_material({ .name = "mat_a", .base_color = { 0.8f, 0.2f, 0.2f, 1.0f }, .roughness = 0.5f });
	MatId mat_b = src_scene.upsert_material({ .name = "mat_b", .base_color = { 0.2f, 0.4f, 0.8f, 1.0f }, .roughness = 0.4f });

	// Offset in +X/+Y/+Z so scale + center + ground all produce observable transforms.
	src_scene.set_part("torso", make_uv_box(2.0, 2.0, 2.0, { 4.0, 3.0, 2.0 }, mat_a, mat_a));
	src_scene.set_part("head", make_uv_box(1.0, 1.0, 1.0, { 4.0, 5.5, 2.0 }, mat_b, mat_b));
	glb::export_glb(&src_scene, path)!!;

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		mesh::Scene dst_scene;
		dst_scene.init(&tracker);
		defer dst_scene.free();

		glb::MeshImportOptions opts = glb::default_mesh_import_options();
		opts.scale = 0.5;
		opts.center = true;
		opts.ground = true;
		opts.groups_as_tags = true;

		PolyMesh m = glb::import_mesh(path, &dst_scene, opts, &tracker)!!;
		defer m.free();

		test::eq(m.faces.len(), (sz)24);
		MeshInvariants inv = mesh::check_invariants(&m);
		test::eq(inv.ok, true);

		// Scaled 0.5x: torso height 1.0 + gap 0.5 + head height 0.5 -> total height 2.0, centered XZ=0, grounded Y=0.
		Aabb3d box = m.aabb();
		test::eq_approx(box.min.y, 0.0, delta: 1e-5);
		test::eq_approx(box.max.y, 2.0, delta: 1e-5);
		test::eq_approx(0.5 * (box.min.x + box.max.x), 0.0, delta: 1e-5);
		test::eq_approx(0.5 * (box.min.z + box.max.z), 0.0, delta: 1e-5);

		// Node names mapped to RegionId tags (`torso` = 12 tris, `head` = 12 tris).
		List {sz} torso_faces = mesh::select_faces(&m, mesh::make_tag_selector("torso")!!, &tracker);
		defer torso_faces.free();
		List {sz} head_faces = mesh::select_faces(&m, mesh::make_tag_selector("head")!!, &tracker);
		defer head_faces.free();
		test::eq(torso_faces.len(), (sz)12);
		test::eq(head_faces.len(), (sz)12);

		// Disabling `groups_as_tags` leaves faces untagged.
		opts.groups_as_tags = false;
		PolyMesh untagged = glb::import_mesh(path, &dst_scene, opts, &tracker)!!;
		defer untagged.free();
		test::eq(untagged.region_names.len(), (sz)0);
	}

	test::eq(tracker.allocated(), (sz)0);
}
