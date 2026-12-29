module kiln_glb_test_helpers;

import std::collections::object;
import std::encoding::json;
import std::io::file;
import std::io::path;
import gltf;

fn Object* parse_glb_json(String path, Allocator allocator)
{
	char[] raw = file::load(allocator, path)!!;
	defer alloc::free(allocator, raw);
	assert(raw.len >= 28, "GLB file too short");
	assert(raw[:4] == "glTF", "Bad GLB magic");
	uint json_len = (uint)raw[12] | ((uint)raw[13] << 8) | ((uint)raw[14] << 16) | ((uint)raw[15] << 24);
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

fn gltf::Material* find_gltf_material(gltf::Gltf* doc, String name)
{
	foreach (&m : doc.materials)
	{
		if (m.name == name) return m;
	}
	return null;
}

fn gltf::Mesh* find_gltf_mesh(gltf::Gltf* doc, String name)
{
	foreach (&m : doc.meshes)
	{
		if (m.name == name) return m;
	}
	return null;
}

fn void remove_tree_quiet(String dir_path) => @pool()
{
	if (try p = path::new(tmem, dir_path))
	{
		if (path::exists(p)) (void)path::rmtree(p);
	}
}

module kiln_glb_test @test;

import std::core::test;
import std::io::file;
import std::collections::list;
import std::collections::object;
import std::math;
import std::math::vector;
import gltf;
import image;
import image::png;
import kiln::glb;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;
import kiln_glb_test_helpers;

macro PolyMesh make_box(Vec3d center, double half, MatId mat_a, MatId mat_b, bool add_uvs)
{
	PolyMesh box;
	box.init(mem);
	box.pivot = center;

	box.add_vert(center + { -half, -half, -half }); // 0
	box.add_vert(center + {  half, -half, -half }); // 1
	box.add_vert(center + {  half,  half, -half }); // 2
	box.add_vert(center + { -half,  half, -half }); // 3
	box.add_vert(center + { -half, -half,  half }); // 4
	box.add_vert(center + {  half, -half,  half }); // 5
	box.add_vert(center + {  half,  half,  half }); // 6
	box.add_vert(center + { -half,  half,  half }); // 7

	// Interleave face materials (mat_a, mat_b, mat_a, mat_b, mat_a, mat_a) to verify grouping.
	box.add_face({ 4, 5, 6, 7 }, mat_a);
	box.add_face({ 7, 6, 2, 3 }, mat_b);
	box.add_face({ 1, 0, 3, 2 }, mat_a);
	box.add_face({ 0, 1, 5, 4 }, mat_b);
	box.add_face({ 5, 1, 2, 6 }, mat_a);
	box.add_face({ 0, 4, 7, 3 }, mat_a);

	if (add_uvs)
	{
		for (sz fi = 0; fi < 6; fi++)
		{
			box.uvs.push({ 0.0f, 0.0f });
			box.uvs.push({ 1.0f, 0.0f });
			box.uvs.push({ 1.0f, 1.0f });
			box.uvs.push({ 0.0f, 1.0f });
		}
	}

	return box;
}

macro PolyMesh make_quad(Vec3d center, double half, MatId mat)
{
	PolyMesh q;
	q.init(mem);
	q.pivot = center;

	q.add_vert(center + { -half, -half, 0.0 });
	q.add_vert(center + {  half, -half, 0.0 });
	q.add_vert(center + {  half,  half, 0.0 });
	q.add_vert(center + { -half,  half, 0.0 });
	q.add_face({ 0, 1, 2, 3 }, mat);

	return q;
}

fn void test_export_multi_part_multi_material()
{
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId brick = scene.upsert_material({
		.name = "brick",
		.base_color = { 0.8f, 0.2f, 0.1f, 1.0f },
		.metallic = 0.05f,
		.roughness = 0.85f,
		.double_sided = false,
	});
	MatId glass = scene.upsert_material({
		.name = "glass",
		.base_color = { 0.4f, 0.7f, 0.9f, 0.35f },
		.metallic = 0.0f,
		.roughness = 0.1f,
		.double_sided = true,
	});
	MatId lamp = scene.upsert_material({
		.name = "lamp",
		.base_color = { 1.0f, 1.0f, 1.0f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.3f,
		.emissive = { 1.0f, 0.5f, 0.25f },
		.emissive_strength = 2.0f,
	});
	// Unused material should not be emitted into the GLB.
	(void)scene.upsert_material({
		.name = "unused_gold",
		.base_color = { 1.0f, 0.85f, 0.2f, 1.0f },
		.metallic = 1.0f,
		.roughness = 0.2f,
	});

	scene.set_part("a", make_box({ 2.0, 1.0, -3.0 }, 0.5, brick, glass, true));
	// Part "b" uses both "lamp" and shared "brick" to verify cross-part material deduplication.
	PolyMesh part_b = make_quad({ -1.0, 0.5, 4.0 }, 0.5, lamp);
	uint v4 = part_b.add_vert({ -1.5, 0.5, 4.5 });
	uint v5 = part_b.add_vert({ -0.5, 0.5, 4.5 });
	uint v6 = part_b.add_vert({ -1.0, 1.5, 4.5 });
	part_b.add_face({ v4, v5, v6 }, brick);
	scene.set_part("b", part_b);
	// Hidden part using default material must be skipped.
	scene.set_part("hidden_part", make_quad({ 0.0, 0.0, 0.0 }, 1.0, 0), hidden: true);

	String out_path = "/tmp/kiln_test_multi.glb";
	GlbExportStats stats = glb::export_glb(&scene, out_path)!!;
	test::eq(stats.nodes, 2);
	test::eq(stats.meshes, 2);
	test::eq(stats.primitives, 4);
	test::eq(stats.materials, 3);
	test::eq(stats.vertices, 31);
	test::eq(stats.triangles, 15);
	test::gt(stats.bytes, 0);
	test::eq((long)stats.bytes, file::get_size(out_path)!!);

	GltfStream stream = gltf::open(out_path)!!;
	defer stream.close();
	stream.load_all_buffers()!!;

	test::eq(stream.gltf.nodes.len(), 2);
	test::eq(stream.gltf.meshes.len(), 2);
	test::eq(stream.gltf.materials.len(), 3);

	// Verify node names and pivot translations.
	gltf::Node node_a = stream.gltf.nodes[0];
	test::eq(node_a.name, "a");
	test::eq(node_a.mesh, 0);
	test::eq_approx(node_a.translation.x, 2.0f, delta: 1e-5);
	test::eq_approx(node_a.translation.y, 1.0f, delta: 1e-5);
	test::eq_approx(node_a.translation.z, -3.0f, delta: 1e-5);

	gltf::Node node_b = stream.gltf.nodes[1];
	test::eq(node_b.name, "b");
	test::eq(node_b.mesh, 1);
	test::eq_approx(node_b.translation.x, -1.0f, delta: 1e-5);
	test::eq_approx(node_b.translation.y, 0.5f, delta: 1e-5);
	test::eq_approx(node_b.translation.z, 4.0f, delta: 1e-5);

	// Verify mesh "a" split into two compacted primitives with UVs.
	gltf::Mesh mesh_a = stream.gltf.meshes[0];
	test::eq(mesh_a.name, "a");
	test::eq(mesh_a.primitives.len(), 2);

	gltf::Primitive prim_a0 = mesh_a.primitives[0];
	gltf::Accessor pos_a0 = stream.gltf.accessors[prim_a0.attributes["POSITION"]!!];
	gltf::Accessor norm_a0 = stream.gltf.accessors[prim_a0.attributes["NORMAL"]!!];
	gltf::Accessor uv_a0 = stream.gltf.accessors[prim_a0.attributes["TEXCOORD_0"]!!];
	gltf::Accessor idx_a0 = stream.gltf.accessors[prim_a0.attributes["indices"]!!];
	test::eq(pos_a0.count, 16u);
	test::eq(norm_a0.count, 16u);
	test::eq(uv_a0.count, 16u);
	test::eq(idx_a0.count, 24u);
	// Local positions must be centered around 0 because pivot was factored into node translation.
	test::eq_approx(pos_a0.min.x, -0.5f, delta: 1e-5);
	test::eq_approx(pos_a0.max.x, 0.5f, delta: 1e-5);
	test::eq_approx(pos_a0.min.y, -0.5f, delta: 1e-5);
	test::eq_approx(pos_a0.max.y, 0.5f, delta: 1e-5);

	// Verify actual binary buffer contents for prim_a0 (compacted indices, unit normals, UVs).
	sz pos_seen = 0;
	stream.@each_position(prim_a0; Vec3 p, sz _i)
	{
		test::le(p.x, 0.5001f);
		test::ge(p.x, -0.5001f);
		pos_seen++;
	};
	test::eq(pos_seen, 16);

	sz uv_seen = 0;
	stream.@each_texcoord(prim_a0, 0; Vec2 uv, sz _i)
	{
		test::ge(uv.x, 0.0f);
		test::le(uv.x, 1.0f);
		test::ge(uv.y, 0.0f);
		test::le(uv.y, 1.0f);
		uv_seen++;
	};
	test::eq(uv_seen, 16);

	sz idx_seen = 0;
	stream.@each_index_as_ushort(prim_a0; ushort iv, sz _i)
	{
		test::lt((uint)iv, pos_a0.count);
		idx_seen++;
	};
	test::eq(idx_seen, 24);

	gltf::Primitive prim_a1 = mesh_a.primitives[1];
	gltf::Accessor pos_a1 = stream.gltf.accessors[prim_a1.attributes["POSITION"]!!];
	gltf::Accessor uv_a1 = stream.gltf.accessors[prim_a1.attributes["TEXCOORD_0"]!!];
	gltf::Accessor idx_a1 = stream.gltf.accessors[prim_a1.attributes["indices"]!!];
	test::eq(pos_a1.count, 8u);
	test::eq(uv_a1.count, 8u);
	test::eq(idx_a1.count, 12u);

	// Verify mesh "b" has 2 primitives without TEXCOORD_0 and reuses the deduplicated "brick" material.
	gltf::Mesh mesh_b = stream.gltf.meshes[1];
	test::eq(mesh_b.name, "b");
	test::eq(mesh_b.primitives.len(), 2);
	gltf::Primitive prim_b0 = mesh_b.primitives[0];
	gltf::Primitive prim_b1 = mesh_b.primitives[1];
	test::eq(stream.gltf.accessors[prim_b0.attributes["POSITION"]!!].count, 4u);
	test::eq(stream.gltf.accessors[prim_b0.attributes["indices"]!!].count, 6u);
	test::eq(@ok(prim_b0.attributes["TEXCOORD_0"]), false);
	test::eq(stream.gltf.accessors[prim_b1.attributes["POSITION"]!!].count, 3u);
	test::eq(stream.gltf.accessors[prim_b1.attributes["indices"]!!].count, 3u);
	test::eq(prim_b1.attributes["material"]!!, prim_a0.attributes["material"]!!);

	// Verify Y-up orientation (no axis swap) on prim_b0 (+Z facing XY quad).
	stream.@each_normal(prim_b0; Vec3 n, sz _i)
	{
		test::eq_approx(n.x, 0.0f, delta: 1e-5);
		test::eq_approx(n.y, 0.0f, delta: 1e-5);
		test::eq_approx(n.z, 1.0f, delta: 1e-5);
	};

	// Verify linear baseColorFactor, alphaMode, doubleSided, and emissiveFactor.
	gltf::Material mat_brick = stream.gltf.materials[prim_a0.attributes["material"]!!];
	test::eq(mat_brick.name, "brick");
	test::eq(mat_brick.alphaMode, gltf::AlphaMode.OPAQUE);
	test::eq(mat_brick.doubleSided, false);
	test::eq_approx(mat_brick.baseColorFactor.x, kmath::srgb_to_linear(0.8f), delta: 1e-5);
	test::eq_approx(mat_brick.baseColorFactor.y, kmath::srgb_to_linear(0.2f), delta: 1e-5);
	test::eq_approx(mat_brick.baseColorFactor.z, kmath::srgb_to_linear(0.1f), delta: 1e-5);
	test::eq_approx(mat_brick.baseColorFactor.w, 1.0f, delta: 1e-5);
	test::eq_approx(mat_brick.metallicFactor, 0.05f, delta: 1e-5);
	test::eq_approx(mat_brick.roughnessFactor, 0.85f, delta: 1e-5);
	test::eq_approx(mat_brick.emissiveStrength, 1.0f, delta: 1e-5);

	gltf::Material mat_glass = stream.gltf.materials[prim_a1.attributes["material"]!!];
	test::eq(mat_glass.name, "glass");
	test::eq(mat_glass.alphaMode, gltf::AlphaMode.BLEND);
	test::eq(mat_glass.doubleSided, true);
	test::eq_approx(mat_glass.baseColorFactor.x, kmath::srgb_to_linear(0.4f), delta: 1e-5);
	test::eq_approx(mat_glass.baseColorFactor.y, kmath::srgb_to_linear(0.7f), delta: 1e-5);
	test::eq_approx(mat_glass.baseColorFactor.z, kmath::srgb_to_linear(0.9f), delta: 1e-5);
	test::eq_approx(mat_glass.baseColorFactor.w, 0.35f, delta: 1e-5);

	gltf::Material mat_lamp = stream.gltf.materials[prim_b0.attributes["material"]!!];
	test::eq(mat_lamp.name, "lamp");
	test::eq(mat_lamp.alphaMode, gltf::AlphaMode.OPAQUE);
	test::eq_approx(mat_lamp.emissiveFactor.x, 1.0f, delta: 1e-5);
	test::eq_approx(mat_lamp.emissiveFactor.y, kmath::srgb_to_linear(0.5f), delta: 1e-5);
	test::eq_approx(mat_lamp.emissiveFactor.z, kmath::srgb_to_linear(0.25f), delta: 1e-5);
	test::eq_approx(mat_lamp.emissiveStrength, 2.0f, delta: 1e-5);
}

fn void test_export_smooth_part_shares_vertices_in_cache_order()
{
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();
	PolyMesh ball = mesh::prim_sphere(1.0, 32, 24)!!;
	ball.uvs.clear();
	ball.uvs_auto = false;
	scene.set_part("ball", ball);

	String out_path = "/tmp/kiln_test_smooth.glb";
	GlbExportStats stats = glb::export_glb(&scene, out_path)!!;
	// One vertex per position on a smooth closed surface: 32 * 23 rings + 2 poles.
	test::eq(stats.vertices, 32 * 23 + 2);
	test::eq(stats.triangles, 32 * 22 * 2 + 2 * 32);

	GltfStream stream = gltf::open(out_path)!!;
	defer stream.close();
	stream.load_all_buffers()!!;
	gltf::Primitive prim = stream.gltf.meshes[0].primitives[0];
	List {uint} idx;
	idx.init(mem);
	defer idx.free();
	stream.@each_index_as_ushort(prim; ushort iv, sz _i)
	{
		idx.push((uint)iv);
	};
	test::eq(idx.len(), stats.triangles * 3);
	test::lt(mesh::acmr(idx.array_view(), stats.vertices), 0.8f);
	// First-use vertex numbering: index i never jumps past the highest index seen so far + 1.
	uint high = 0;
	foreach (i, v : idx)
	{
		test::le(v, i == 0 ? 0u : high + 1);
		high = math::max(high, v);
	}
}

fn void test_export_single_part()
{
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId mat_a = scene.upsert_material({ .name = "mat_a", .base_color = { 0.9f, 0.1f, 0.1f, 1.0f }, .roughness = 0.4f });
	MatId mat_b = scene.upsert_material({ .name = "mat_b", .base_color = { 0.1f, 0.2f, 0.9f, 1.0f }, .roughness = 0.6f });

	scene.set_part("a", make_quad({ 1.0, 0.0, 0.0 }, 0.5, mat_a));
	scene.set_part("b", make_quad({ -2.0, 3.0, 1.0 }, 0.5, mat_b));

	String out_path = "/tmp/kiln_test_single.glb";
	GlbExportStats stats = glb::export_glb(&scene, out_path, { .part_name = "b" })!!;
	test::eq(stats.nodes, 1);
	test::eq(stats.meshes, 1);
	test::eq(stats.primitives, 1);
	test::eq(stats.materials, 1);
	test::eq(stats.vertices, 4);
	test::eq(stats.triangles, 2);

	GltfStream stream = gltf::open(out_path)!!;
	defer stream.close();
	test::eq(stream.gltf.nodes.len(), 1);
	test::eq(stream.gltf.nodes[0].name, "b");
	test::eq_approx(stream.gltf.nodes[0].translation.x, -2.0f, delta: 1e-5);
	test::eq_approx(stream.gltf.nodes[0].translation.y, 3.0f, delta: 1e-5);
	test::eq_approx(stream.gltf.nodes[0].translation.z, 1.0f, delta: 1e-5);
	test::eq(stream.gltf.materials.len(), 1);
	test::eq(stream.gltf.materials[0].name, "mat_b");

	test::@error(glb::export_glb(&scene, out_path, { .part_name = "missing" }), glb::EXPORT_PART_NOT_FOUND);
}

fn void test_export_merged_scene()
{
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId mat_a = scene.upsert_material({ .name = "copper", .base_color = { 0.8f, 0.4f, 0.2f, 1.0f }, .metallic = 1.0f, .roughness = 0.25f });
	MatId mat_b = scene.upsert_material({ .name = "slate", .base_color = { 0.2f, 0.25f, 0.3f, 1.0f }, .metallic = 0.0f, .roughness = 0.8f });

	scene.set_part("a", make_quad({ 1.0, 0.0, 0.0 }, 0.5, mat_a));
	scene.set_part("b", make_quad({ -2.0, 3.0, 0.0 }, 0.5, mat_b));
	scene.set_part("hidden", make_quad({ 10.0, 10.0, 10.0 }, 1.0, 0), hidden: true);

	String out_path = "/tmp/kiln_test_merged.glb";
	GlbExportStats stats = glb::export_glb(&scene, out_path, { .merge_all = true })!!;
	test::eq(stats.nodes, 1);
	test::eq(stats.meshes, 1);
	test::eq(stats.primitives, 2);
	test::eq(stats.materials, 2);
	test::eq(stats.vertices, 8);
	test::eq(stats.triangles, 4);

	GltfStream stream = gltf::open(out_path)!!;
	defer stream.close();
	stream.load_all_buffers()!!;

	test::eq(stream.gltf.nodes.len(), 1);
	test::eq(stream.gltf.meshes.len(), 1);
	test::eq(stream.gltf.materials.len(), 2);

	// Merged node is baked at world origin.
	gltf::Node root = stream.gltf.nodes[0];
	test::eq_approx(root.translation.x, 0.0f, delta: 1e-5);
	test::eq_approx(root.translation.y, 0.0f, delta: 1e-5);
	test::eq_approx(root.translation.z, 0.0f, delta: 1e-5);

	gltf::Mesh merged = stream.gltf.meshes[0];
	test::eq(merged.primitives.len(), 2);

	gltf::Accessor pos0 = stream.gltf.accessors[merged.primitives[0].attributes["POSITION"]!!];
	gltf::Accessor idx0 = stream.gltf.accessors[merged.primitives[0].attributes["indices"]!!];
	test::eq(pos0.count, 4u);
	test::eq(idx0.count, 6u);
	test::eq_approx(pos0.min.x, 0.5f, delta: 1e-5);
	test::eq_approx(pos0.max.x, 1.5f, delta: 1e-5);

	gltf::Accessor pos1 = stream.gltf.accessors[merged.primitives[1].attributes["POSITION"]!!];
	gltf::Accessor idx1 = stream.gltf.accessors[merged.primitives[1].attributes["indices"]!!];
	test::eq(pos1.count, 4u);
	test::eq(idx1.count, 6u);
	test::eq_approx(pos1.min.x, -2.5f, delta: 1e-5);
	test::eq_approx(pos1.max.x, -1.5f, delta: 1e-5);
	test::eq_approx(pos1.min.y, 2.5f, delta: 1e-5);
	test::eq_approx(pos1.max.y, 3.5f, delta: 1e-5);
}

fn void test_export_empty_and_write_errors()
{
	mesh::Scene empty;
	empty.init(mem);
	defer empty.free();

	test::@error(glb::export_glb(&empty, "/tmp/kiln_test_empty.glb"), glb::EXPORT_EMPTY_SCENE);
	test::@error(glb::export_glb(&empty, "/tmp/kiln_test_empty.glb", { .merge_all = true }), glb::EXPORT_EMPTY_SCENE);

	// Scene with only a hidden part is also empty for export.
	empty.set_part("h", make_quad({ 0.0, 0.0, 0.0 }, 0.5, 0), hidden: true);
	test::@error(glb::export_glb(&empty, "/tmp/kiln_test_empty.glb"), glb::EXPORT_EMPTY_SCENE);

	// Scene with a visible but empty (0-face) mesh returns EXPORT_EMPTY_SCENE.
	PolyMesh blank;
	blank.init(mem);
	empty.set_part("blank", blank);
	test::@error(glb::export_glb(&empty, "/tmp/kiln_test_empty.glb"), glb::EXPORT_EMPTY_SCENE);
	test::@error(glb::export_glb(&empty, "/tmp/kiln_test_empty.glb", { .part_name = "blank" }), glb::EXPORT_EMPTY_SCENE);

	// Missing parent directories are auto-created on export; unwritable parent paths still return EXPORT_WRITE_FAILED.
	empty.set_part("solid", make_quad({ 0.0, 0.0, 0.0 }, 0.5, 0));

	String nested_root = "/tmp/kiln_nonexistent_dir_xyz";
	String nested_out = "/tmp/kiln_nonexistent_dir_xyz/nested/out.glb";
	kiln_glb_test_helpers::remove_tree_quiet(nested_root);
	defer kiln_glb_test_helpers::remove_tree_quiet(nested_root);
	GlbExportStats nested_stats = glb::export_glb(&empty, nested_out)!!;
	test::gt(nested_stats.bytes, (sz)0);
	test::eq(file::is_file(nested_out), true);

	String blocker_file = "/tmp/kiln_not_a_dir_file";
	file::save(blocker_file, "not a directory")!!;
	defer (void)file::delete(blocker_file);
	test::@error(glb::export_glb(&empty, "/tmp/kiln_not_a_dir_file/out.glb"), glb::EXPORT_WRITE_FAILED);
}

fn void test_export_unbaked_pbr_extensions()
{
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId hdr_lamp = scene.upsert_material({
		.name = "hdr_lamp",
		.base_color = { 0.9f, 0.9f, 0.9f, 1.0f },
		.roughness = 0.4f,
		.emissive = { 0.8f, 0.4f, 0.2f },
		.emissive_strength = 3.5f,
	});
	MatId dim_lamp = scene.upsert_material({
		.name = "dim_lamp",
		.base_color = { 0.9f, 0.9f, 0.9f, 1.0f },
		.roughness = 0.4f,
		.emissive = { 0.8f, 0.4f, 0.2f },
		.emissive_strength = 0.5f,
	});
	MatId velvet = scene.upsert_material({
		.name = "velvet",
		.base_color = { 0.25f, 0.08f, 0.12f, 1.0f },
		.roughness = 0.85f,
		.sheen_color = { 0.9f, 0.7f, 0.8f },
		.sheen_roughness = 0.45f,
	});
	MatId lacquer = scene.upsert_material({
		.name = "lacquer",
		.base_color = { 0.1f, 0.15f, 0.25f, 1.0f },
		.roughness = 0.35f,
		.clearcoat = 0.85f,
		.clearcoat_roughness = 0.12f,
	});
	MatId water = scene.upsert_material({
		.name = "water",
		.base_color = { 0.6f, 0.8f, 0.9f, 0.4f },
		.roughness = 0.05f,
		.has_ior = true,
		.ior = 1.33f,
	});
	MatId default_ior = scene.upsert_material({
		.name = "default_ior",
		.base_color = { 0.5f, 0.5f, 0.5f, 1.0f },
		.roughness = 0.5f,
		.has_ior = true,
		.ior = 1.5f,
	});
	// Spec exclusivity: unlit must omit ior, sheen, and clearcoat even when authored.
	MatId shadeless = scene.upsert_material({
		.name = "shadeless",
		.base_color = { 0.9f, 0.8f, 0.2f, 1.0f },
		.roughness = 0.5f,
		.sheen_color = { 0.8f, 0.8f, 0.8f },
		.sheen_roughness = 0.4f,
		.clearcoat = 0.9f,
		.clearcoat_roughness = 0.1f,
		.has_ior = true,
		.ior = 1.8f,
		.unlit = true,
	});

	scene.set_part("p_hdr", make_quad({ -3.0, 0.0, 0.0 }, 0.4, hdr_lamp));
	scene.set_part("p_dim", make_quad({ -2.0, 0.0, 0.0 }, 0.4, dim_lamp));
	scene.set_part("p_velvet", make_quad({ -1.0, 0.0, 0.0 }, 0.4, velvet));
	scene.set_part("p_lacquer", make_quad({ 0.0, 0.0, 0.0 }, 0.4, lacquer));
	scene.set_part("p_water", make_quad({ 1.0, 0.0, 0.0 }, 0.4, water));
	scene.set_part("p_def_ior", make_quad({ 2.0, 0.0, 0.0 }, 0.4, default_ior));
	scene.set_part("p_unlit", make_quad({ 3.0, 0.0, 0.0 }, 0.4, shadeless));

	String out_path = "/tmp/kiln_test_unbaked_pbr_ext.glb";
	defer (void)file::delete(out_path);
	GlbExportStats stats = glb::export_glb(&scene, out_path)!!;
	test::eq(stats.materials, (sz)7);

	Object* doc_json = kiln_glb_test_helpers::parse_glb_json(out_path, mem);
	defer doc_json.free();
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::EMISSIVE_STRENGTH_EXTENSION),
		"extensionsUsed must include KHR_materials_emissive_strength");
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_SHEEN_EXTENSION),
		"extensionsUsed must include KHR_materials_sheen");
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_CLEARCOAT_EXTENSION),
		"extensionsUsed must include KHR_materials_clearcoat");
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_IOR_EXTENSION),
		"extensionsUsed must include KHR_materials_ior");
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_UNLIT_EXTENSION),
		"extensionsUsed must include KHR_materials_unlit");

	GltfStream stream = gltf::open(out_path)!!;
	defer stream.close();

	gltf::Material* m_hdr = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "hdr_lamp");
	assert(m_hdr != null, "Missing hdr_lamp");
	test::eq_approx(m_hdr.emissiveFactor.x, kmath::srgb_to_linear(0.8f), delta: 1e-5);
	test::eq_approx(m_hdr.emissiveFactor.y, kmath::srgb_to_linear(0.4f), delta: 1e-5);
	test::eq_approx(m_hdr.emissiveFactor.z, kmath::srgb_to_linear(0.2f), delta: 1e-5);
	test::eq_approx(m_hdr.emissiveStrength, 3.5f, delta: 1e-5);

	gltf::Material* m_dim = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "dim_lamp");
	assert(m_dim != null, "Missing dim_lamp");
	test::eq_approx(m_dim.emissiveFactor.x, (double)(kmath::srgb_to_linear(0.8f) * 0.5f), delta: 1e-5);
	test::eq_approx(m_dim.emissiveFactor.y, (double)(kmath::srgb_to_linear(0.4f) * 0.5f), delta: 1e-5);
	test::eq_approx(m_dim.emissiveFactor.z, (double)(kmath::srgb_to_linear(0.2f) * 0.5f), delta: 1e-5);
	test::eq_approx(m_dim.emissiveStrength, 1.0f, delta: 1e-5);

	gltf::Material* m_velvet = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "velvet");
	assert(m_velvet != null, "Missing velvet");
	test::eq(m_velvet.sheen.present, true);
	test::eq_approx(m_velvet.sheen.color_factor.x, kmath::srgb_to_linear(0.9f), delta: 1e-5);
	test::eq_approx(m_velvet.sheen.color_factor.y, kmath::srgb_to_linear(0.7f), delta: 1e-5);
	test::eq_approx(m_velvet.sheen.color_factor.z, kmath::srgb_to_linear(0.8f), delta: 1e-5);
	test::eq_approx(m_velvet.sheen.roughness_factor, 0.45f, delta: 1e-5);
	test::eq(m_velvet.sheen.color_texture.source, -1);
	test::eq(m_velvet.sheen.roughness_texture.source, -1);

	gltf::Material* m_lacq = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "lacquer");
	assert(m_lacq != null, "Missing lacquer");
	test::eq(m_lacq.clearcoat.present, true);
	test::eq_approx(m_lacq.clearcoat.factor, 0.85f, delta: 1e-5);
	test::eq_approx(m_lacq.clearcoat.roughness_factor, 0.12f, delta: 1e-5);
	test::eq(m_lacq.clearcoat.texture.source, -1);
	test::eq(m_lacq.clearcoat.roughness_texture.source, -1);
	test::eq(m_lacq.clearcoat.normal_texture.source, -1);

	gltf::Material* m_water = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "water");
	assert(m_water != null, "Missing water");
	test::eq(m_water.has_ior, true);
	test::eq_approx(m_water.ior, 1.33f, delta: 1e-5);

	gltf::Material* m_def_ior = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "default_ior");
	assert(m_def_ior != null, "Missing default_ior");
	test::eq(m_def_ior.has_ior, false);
	test::eq_approx(m_def_ior.ior, 1.5f, delta: 1e-5);

	gltf::Material* m_unlit = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "shadeless");
	assert(m_unlit != null, "Missing shadeless");
	test::eq(m_unlit.unlit, true);
	test::eq(m_unlit.has_ior, false);
	test::eq(m_unlit.sheen.present, false);
	test::eq(m_unlit.clearcoat.present, false);

	// Isolated unlit export must not declare lighting extensions in extensionsUsed.
	String unlit_path = "/tmp/kiln_test_unbaked_unlit_only.glb";
	defer (void)file::delete(unlit_path);
	(void)glb::export_glb(&scene, unlit_path, { .part_name = "p_unlit" })!!;
	Object* unlit_json = kiln_glb_test_helpers::parse_glb_json(unlit_path, mem);
	defer unlit_json.free();
	assert(kiln_glb_test_helpers::json_array_has_string(unlit_json, "extensionsUsed", gltf::MATERIALS_UNLIT_EXTENSION),
		"Unlit-only export must declare KHR_materials_unlit");
	test::eq(kiln_glb_test_helpers::json_array_has_string(unlit_json, "extensionsUsed", gltf::MATERIALS_IOR_EXTENSION), false);
	test::eq(kiln_glb_test_helpers::json_array_has_string(unlit_json, "extensionsUsed", gltf::MATERIALS_SHEEN_EXTENSION), false);
	test::eq(kiln_glb_test_helpers::json_array_has_string(unlit_json, "extensionsUsed", gltf::MATERIALS_CLEARCOAT_EXTENSION), false);
}

fn void test_export_baked_pbr_extensions()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult r = ev.eval(
`material hdr_mat = pbr(color="#202020", rough=0.5)
  | emissive(color="#00e5ff", strength=2.6, mask=step(0.5, by))

material sheen_scalar = pbr(color="#3a1220", rough=0.8)
  | sheen(color="#d88aa0", rough=0.45)

material sheen_tex = pbr(color="#3a1220", rough=0.8)
  | sheen(color="#e6b0c0", rough=mix(0.25, 0.75, u), mask=smoothstep(0.15, 0.85, v))
  | tile(scale=(2, 3), offset=(0.25, 0.5))

material cc_scalar = pbr(color="#1a2433", rough=0.35)
  | clearcoat(0.85, 0.12)
  | ior(1.33)

material cc_tex = pbr(color="#1a2433", rough=0.35)
  | clearcoat(factor=smoothstep(0.15, 0.85, u), rough=mix(0.05, 0.35, v), bump=0.3 * fbm(6, 3))
  | tile(scale=(2, 2))

material unlit_mat = pbr(color="#f0c030", rough=0.5, ior=1.75, unlit=true)
  | sheen(color="#ffffff", rough=mix(0.2, 0.8, u))
  | clearcoat(factor=smoothstep(0.1, 0.9, v), rough=0.1, bump=0.25 * fbm(6, 3))

p_hdr          = box(0.6) | move(-2.5, 0.3, 0) | mat(hdr_mat)
p_sheen_scalar = box(0.6) | move(-1.5, 0.3, 0) | mat(sheen_scalar)
p_sheen_tex    = box(0.6) | move(-0.5, 0.3, 0) | mat(sheen_tex)
p_cc_scalar    = box(0.6) | move( 0.5, 0.3, 0) | mat(cc_scalar)
p_cc_tex       = box(0.6) | move( 1.5, 0.3, 0) | mat(cc_tex)
p_unlit        = box(0.6) | move( 2.5, 0.3, 0) | mat(unlit_mat)
`);
	defer r.free();
	assert(r.ok, "Scene eval failed: %s", r.error);

	tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
		.bake = { .res = 32, .disable_ao = true },
		.merge_all = true,
	}, null, mem)!!;
	defer baked.free();

	String out_path = "/tmp/kiln_test_baked_pbr_ext.glb";
	defer (void)file::delete(out_path);
	GlbExportStats stats = glb::export_glb(&ev.scene, out_path, {
		.baked = &baked,
		.merge_all = true,
	})!!;
	test::eq(stats.materials, (sz)6);

	Object* doc_json = kiln_glb_test_helpers::parse_glb_json(out_path, mem);
	defer doc_json.free();
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::EMISSIVE_STRENGTH_EXTENSION),
		"extensionsUsed must include KHR_materials_emissive_strength");
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_SHEEN_EXTENSION),
		"extensionsUsed must include KHR_materials_sheen");
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_CLEARCOAT_EXTENSION),
		"extensionsUsed must include KHR_materials_clearcoat");
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_IOR_EXTENSION),
		"extensionsUsed must include KHR_materials_ior");
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_UNLIT_EXTENSION),
		"extensionsUsed must include KHR_materials_unlit");
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::TEXTURE_TRANSFORM_EXTENSION),
		"extensionsUsed must include KHR_texture_transform");

	GltfStream stream = gltf::open(out_path)!!;
	defer stream.close();
	stream.load_all_buffers()!!;
	stream.load_all_images()!!;

	// Without dedup: 4 (hdr) + 3 (sheen_scalar) + 4 (sheen_tex) + 3 (cc_scalar) + 5 (cc_tex) + 3 (unlit) = 22.
	// TextureDedupCache deduplicates the 6 identical flat normal maps (-5) and matching rough=0.5 ORM of hdr_mat/unlit_mat (-1) -> 16.
	test::eq(stream.gltf.images.len(), (sz)16);
	test::eq(stream.gltf.textures.len(), (sz)16);

	// 1. Baked HDR emissive strength.
	gltf::Material* m_hdr = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "hdr_mat");
	assert(m_hdr != null, "Missing hdr_mat");
	test::ge(m_hdr.emissiveTexture.source, 0);
	test::eq_approx(m_hdr.emissiveStrength, 2.6f, delta: 1e-4);

	// 2. Baked sheen scalar zero-texture fast path.
	gltf::Material* m_sheen_scalar = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "sheen_scalar");
	assert(m_sheen_scalar != null, "Missing sheen_scalar");
	test::eq(m_sheen_scalar.sheen.present, true);
	test::eq(m_sheen_scalar.sheen.color_texture.source, -1);
	test::eq(m_sheen_scalar.sheen.roughness_texture.source, -1);
	test::eq_approx(m_sheen_scalar.sheen.color_factor.x, kmath::srgb_to_linear(216.0f / 255.0f), delta: 1e-4);
	test::eq_approx(m_sheen_scalar.sheen.color_factor.y, kmath::srgb_to_linear(138.0f / 255.0f), delta: 1e-4);
	test::eq_approx(m_sheen_scalar.sheen.color_factor.z, kmath::srgb_to_linear(160.0f / 255.0f), delta: 1e-4);
	test::eq_approx(m_sheen_scalar.sheen.roughness_factor, 0.45f, delta: 1e-4);

	// 3. Baked spatially varying sheen: single shared RGBA PNG + KHR_texture_transform.
	gltf::Material* m_sheen_tex = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "sheen_tex");
	assert(m_sheen_tex != null, "Missing sheen_tex");
	test::eq(m_sheen_tex.sheen.present, true);
	test::ge(m_sheen_tex.sheen.color_texture.source, 0);
	test::eq(m_sheen_tex.sheen.roughness_texture.source, m_sheen_tex.sheen.color_texture.source);
	test::eq_approx(m_sheen_tex.sheen.color_factor.x, 1.0f, delta: 1e-5);
	test::eq_approx(m_sheen_tex.sheen.color_factor.y, 1.0f, delta: 1e-5);
	test::eq_approx(m_sheen_tex.sheen.color_factor.z, 1.0f, delta: 1e-5);
	test::eq_approx(m_sheen_tex.sheen.roughness_factor, 1.0f, delta: 1e-5);
	test::eq_approx(m_sheen_tex.sheen.color_texture.scale.x, 2.0f, delta: 1e-5);
	test::eq_approx(m_sheen_tex.sheen.color_texture.scale.y, 3.0f, delta: 1e-5);
	test::eq_approx(m_sheen_tex.sheen.color_texture.offset.x, 0.25f, delta: 1e-5);
	test::eq_approx(m_sheen_tex.sheen.color_texture.offset.y, 0.5f, delta: 1e-5);
	test::eq_approx(m_sheen_tex.sheen.roughness_texture.scale.x, 2.0f, delta: 1e-5);
	test::eq_approx(m_sheen_tex.sheen.roughness_texture.scale.y, 3.0f, delta: 1e-5);

	image::Image sheen_png = image::png::load_bytes(
		stream.get_image_data((uint)m_sheen_tex.sheen.color_texture.source)!!, mem)!!;
	defer sheen_png.free();
	test::eq(sheen_png.width, 32u);
	test::eq(sheen_png.height, 32u);
	test::eq(sheen_png.format, PixelFormat.RGBA);
	uint min_alpha = 255;
	uint max_alpha = 0;
	for (sz i = 3; i < sheen_png.pixels.len; i += 4)
	{
		uint a = (uint)sheen_png.pixels[i];
		if (a < min_alpha) min_alpha = a;
		if (a > max_alpha) max_alpha = a;
	}
	test::lt(min_alpha, 60u);
	test::gt(max_alpha, 150u);

	// 4. Baked clearcoat scalar fast path + KHR_materials_ior.
	gltf::Material* m_cc_scalar = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "cc_scalar");
	assert(m_cc_scalar != null, "Missing cc_scalar");
	test::eq(m_cc_scalar.clearcoat.present, true);
	test::eq_approx(m_cc_scalar.clearcoat.factor, 0.85f, delta: 1e-4);
	test::eq_approx(m_cc_scalar.clearcoat.roughness_factor, 0.12f, delta: 1e-4);
	test::eq(m_cc_scalar.clearcoat.texture.source, -1);
	test::eq(m_cc_scalar.clearcoat.roughness_texture.source, -1);
	test::eq(m_cc_scalar.clearcoat.normal_texture.source, -1);
	test::eq(m_cc_scalar.has_ior, true);
	test::eq_approx(m_cc_scalar.ior, 1.33f, delta: 1e-5);

	// 5. Baked spatially varying clearcoat: single shared RGB PNG + separate clearcoat normal PNG.
	gltf::Material* m_cc_tex = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "cc_tex");
	assert(m_cc_tex != null, "Missing cc_tex");
	test::eq(m_cc_tex.clearcoat.present, true);
	test::eq_approx(m_cc_tex.clearcoat.factor, 1.0f, delta: 1e-5);
	test::eq_approx(m_cc_tex.clearcoat.roughness_factor, 1.0f, delta: 1e-5);
	test::ge(m_cc_tex.clearcoat.texture.source, 0);
	test::eq(m_cc_tex.clearcoat.roughness_texture.source, m_cc_tex.clearcoat.texture.source);
	test::ge(m_cc_tex.clearcoat.normal_texture.source, 0);
	test::ne(m_cc_tex.clearcoat.normal_texture.source, m_cc_tex.clearcoat.texture.source);
	test::eq_approx(m_cc_tex.clearcoat.normal_scale, 1.0f, delta: 1e-5);
	test::eq_approx(m_cc_tex.clearcoat.texture.scale.x, 2.0f, delta: 1e-5);
	test::eq_approx(m_cc_tex.clearcoat.texture.scale.y, 2.0f, delta: 1e-5);
	test::eq_approx(m_cc_tex.clearcoat.normal_texture.scale.x, 2.0f, delta: 1e-5);
	test::eq_approx(m_cc_tex.clearcoat.normal_texture.scale.y, 2.0f, delta: 1e-5);

	image::Image cc_png = image::png::load_bytes(
		stream.get_image_data((uint)m_cc_tex.clearcoat.texture.source)!!, mem)!!;
	defer cc_png.free();
	test::eq(cc_png.format, PixelFormat.RGB);
	image::Image ccn_png = image::png::load_bytes(
		stream.get_image_data((uint)m_cc_tex.clearcoat.normal_texture.source)!!, mem)!!;
	defer ccn_png.free();
	test::eq(ccn_png.format, PixelFormat.RGB);

	// 6. Baked unlit exclusivity: skips ior, sheen, clearcoat, and their textures.
	gltf::Material* m_unlit = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "unlit_mat");
	assert(m_unlit != null, "Missing unlit_mat");
	test::eq(m_unlit.unlit, true);
	test::eq(m_unlit.has_ior, false);
	test::eq(m_unlit.sheen.present, false);
	test::eq(m_unlit.clearcoat.present, false);

	tex::BakedScene unlit_baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
		.bake = { .res = 32, .disable_ao = true },
		.part_name = "p_unlit",
	}, null, mem)!!;
	defer unlit_baked.free();

	String unlit_path = "/tmp/kiln_test_baked_unlit_only.glb";
	defer (void)file::delete(unlit_path);
	(void)glb::export_glb(&ev.scene, unlit_path, { .baked = &unlit_baked })!!;
	Object* unlit_json = kiln_glb_test_helpers::parse_glb_json(unlit_path, mem);
	defer unlit_json.free();
	assert(kiln_glb_test_helpers::json_array_has_string(unlit_json, "extensionsUsed", gltf::MATERIALS_UNLIT_EXTENSION),
		"Baked unlit-only export must declare KHR_materials_unlit");
	test::eq(kiln_glb_test_helpers::json_array_has_string(unlit_json, "extensionsUsed", gltf::MATERIALS_IOR_EXTENSION), false);
	test::eq(kiln_glb_test_helpers::json_array_has_string(unlit_json, "extensionsUsed", gltf::MATERIALS_SHEEN_EXTENSION), false);
	test::eq(kiln_glb_test_helpers::json_array_has_string(unlit_json, "extensionsUsed", gltf::MATERIALS_CLEARCOAT_EXTENSION), false);

	GltfStream ustream = gltf::open(unlit_path)!!;
	defer ustream.close();
	test::eq(ustream.gltf.images.len(), (sz)3);
}

fn void test_export_unbaked_phase2_pbr_extensions()
{
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId brushed = scene.upsert_material({
		.name = "brushed",
		.base_color = { 0.78f, 0.80f, 0.84f, 1.0f },
		.metallic = 0.92f,
		.roughness = 0.28f,
		.anisotropy = 0.75f,
		.anisotropy_rotation = 0.785398f,
	});
	MatId gem_spec = scene.upsert_material({
		.name = "gem_spec",
		.base_color = { 0.16f, 0.22f, 0.34f, 1.0f },
		.roughness = 0.22f,
		.has_specular = true,
		.specular = 0.45f,
		.specular_color = { 0.85f, 0.65f, 0.95f },
	});
	// Specular explicitly marked but at spec defaults (1.0, {1, 1, 1}) must omit the extension.
	MatId default_spec = scene.upsert_material({
		.name = "default_spec",
		.base_color = { 0.5f, 0.5f, 0.5f, 1.0f },
		.roughness = 0.5f,
		.has_specular = true,
		.specular = 1.0f,
		.specular_color = { 1.0f, 1.0f, 1.0f },
	});
	MatId tinted_glass = scene.upsert_material({
		.name = "tinted_glass",
		.base_color = { 0.96f, 0.99f, 0.97f, 1.0f },
		.roughness = 0.05f,
		.has_ior = true,
		.ior = 1.52f,
		.transmission = 0.92f,
		.has_volume = true,
		.thickness = 0.04f,
		.attenuation_distance = 0.8f,
		.attenuation_color = { 0.75f, 0.95f, 0.82f },
		.dispersion = 0.35f,
	});
	// Volume explicitly marked but at spec defaults (0, 0, {1, 1, 1}) must omit the extension.
	MatId default_vol = scene.upsert_material({
		.name = "default_vol",
		.base_color = { 0.6f, 0.6f, 0.6f, 1.0f },
		.roughness = 0.4f,
		.has_volume = true,
		.thickness = 0.0f,
		.attenuation_distance = 0.0f,
		.attenuation_color = { 1.0f, 1.0f, 1.0f },
	});
	// Spec exclusivity: unlit must omit all Phase 2 lighting extensions even when authored.
	MatId unlit_p2 = scene.upsert_material({
		.name = "unlit_p2",
		.base_color = { 0.92f, 0.84f, 0.25f, 1.0f },
		.roughness = 0.5f,
		.anisotropy = 0.8f,
		.anisotropy_rotation = 0.5f,
		.has_specular = true,
		.specular = 0.3f,
		.specular_color = { 0.5f, 0.7f, 0.9f },
		.transmission = 0.9f,
		.has_volume = true,
		.thickness = 0.2f,
		.attenuation_distance = 0.5f,
		.attenuation_color = { 0.5f, 0.8f, 0.6f },
		.dispersion = 0.4f,
		.unlit = true,
	});

	scene.set_part("p_brushed", make_quad({ -2.5, 0.0, 0.0 }, 0.4, brushed));
	scene.set_part("p_spec", make_quad({ -1.5, 0.0, 0.0 }, 0.4, gem_spec));
	scene.set_part("p_def_spec", make_quad({ -0.5, 0.0, 0.0 }, 0.4, default_spec));
	scene.set_part("p_glass", make_quad({ 0.5, 0.0, 0.0 }, 0.4, tinted_glass));
	scene.set_part("p_def_vol", make_quad({ 1.5, 0.0, 0.0 }, 0.4, default_vol));
	scene.set_part("p_unlit_p2", make_quad({ 2.5, 0.0, 0.0 }, 0.4, unlit_p2));

	String out_path = "/tmp/kiln_test_unbaked_phase2_ext.glb";
	defer (void)file::delete(out_path);
	GlbExportStats stats = glb::export_glb(&scene, out_path)!!;
	test::eq(stats.materials, (sz)6);

	Object* doc_json = kiln_glb_test_helpers::parse_glb_json(out_path, mem);
	defer doc_json.free();
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_ANISOTROPY_EXTENSION),
		"extensionsUsed must include KHR_materials_anisotropy");
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_SPECULAR_EXTENSION),
		"extensionsUsed must include KHR_materials_specular");
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_TRANSMISSION_EXTENSION),
		"extensionsUsed must include KHR_materials_transmission");
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_VOLUME_EXTENSION),
		"extensionsUsed must include KHR_materials_volume");
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_DISPERSION_EXTENSION),
		"extensionsUsed must include KHR_materials_dispersion");
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_UNLIT_EXTENSION),
		"extensionsUsed must include KHR_materials_unlit");

	GltfStream stream = gltf::open(out_path)!!;
	defer stream.close();

	gltf::Material* m_brushed = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "brushed");
	assert(m_brushed != null, "Missing brushed");
	test::eq(m_brushed.anisotropy.present, true);
	test::eq_approx(m_brushed.anisotropy.strength, 0.75f, delta: 1e-5);
	test::eq_approx(m_brushed.anisotropy.rotation, 0.785398f, delta: 1e-5);
	test::eq(m_brushed.anisotropy.texture.source, -1);

	gltf::Material* m_spec = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "gem_spec");
	assert(m_spec != null, "Missing gem_spec");
	test::eq(m_spec.specular.present, true);
	test::eq_approx(m_spec.specular.factor, 0.45f, delta: 1e-5);
	test::eq_approx(m_spec.specular.color_factor.x, kmath::srgb_to_linear(0.85f), delta: 1e-5);
	test::eq_approx(m_spec.specular.color_factor.y, kmath::srgb_to_linear(0.65f), delta: 1e-5);
	test::eq_approx(m_spec.specular.color_factor.z, kmath::srgb_to_linear(0.95f), delta: 1e-5);
	test::eq(m_spec.specular.texture.source, -1);
	test::eq(m_spec.specular.color_texture.source, -1);

	gltf::Material* m_def_spec = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "default_spec");
	assert(m_def_spec != null, "Missing default_spec");
	test::eq(m_def_spec.specular.present, false);

	gltf::Material* m_glass = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "tinted_glass");
	assert(m_glass != null, "Missing tinted_glass");
	test::eq(m_glass.has_ior, true);
	test::eq_approx(m_glass.ior, 1.52f, delta: 1e-5);
	test::eq(m_glass.transmission.present, true);
	test::eq_approx(m_glass.transmission.factor, 0.92f, delta: 1e-5);
	test::eq(m_glass.transmission.texture.source, -1);
	test::eq(m_glass.volume.present, true);
	test::eq_approx(m_glass.volume.thickness_factor, 0.04f, delta: 1e-5);
	test::eq_approx(m_glass.volume.attenuation_distance, 0.8f, delta: 1e-5);
	test::eq_approx(m_glass.volume.attenuation_color.x, kmath::srgb_to_linear(0.75f), delta: 1e-5);
	test::eq_approx(m_glass.volume.attenuation_color.y, kmath::srgb_to_linear(0.95f), delta: 1e-5);
	test::eq_approx(m_glass.volume.attenuation_color.z, kmath::srgb_to_linear(0.82f), delta: 1e-5);
	test::eq(m_glass.volume.thickness_texture.source, -1);
	test::eq(m_glass.has_dispersion, true);
	test::eq_approx(m_glass.dispersion, 0.35f, delta: 1e-5);

	gltf::Material* m_def_vol = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "default_vol");
	assert(m_def_vol != null, "Missing default_vol");
	test::eq(m_def_vol.volume.present, false);

	gltf::Material* m_unlit = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "unlit_p2");
	assert(m_unlit != null, "Missing unlit_p2");
	test::eq(m_unlit.unlit, true);
	test::eq(m_unlit.anisotropy.present, false);
	test::eq(m_unlit.specular.present, false);
	test::eq(m_unlit.transmission.present, false);
	test::eq(m_unlit.volume.present, false);
	test::eq(m_unlit.has_dispersion, false);

	// Isolated unlit export must not declare any Phase 2 lighting extension in extensionsUsed.
	String unlit_path = "/tmp/kiln_test_unbaked_phase2_unlit.glb";
	defer (void)file::delete(unlit_path);
	(void)glb::export_glb(&scene, unlit_path, { .part_name = "p_unlit_p2" })!!;
	Object* unlit_json = kiln_glb_test_helpers::parse_glb_json(unlit_path, mem);
	defer unlit_json.free();
	assert(kiln_glb_test_helpers::json_array_has_string(unlit_json, "extensionsUsed", gltf::MATERIALS_UNLIT_EXTENSION),
		"Unlit-only export must declare KHR_materials_unlit");
	test::eq(kiln_glb_test_helpers::json_array_has_string(unlit_json, "extensionsUsed", gltf::MATERIALS_ANISOTROPY_EXTENSION), false);
	test::eq(kiln_glb_test_helpers::json_array_has_string(unlit_json, "extensionsUsed", gltf::MATERIALS_SPECULAR_EXTENSION), false);
	test::eq(kiln_glb_test_helpers::json_array_has_string(unlit_json, "extensionsUsed", gltf::MATERIALS_TRANSMISSION_EXTENSION), false);
	test::eq(kiln_glb_test_helpers::json_array_has_string(unlit_json, "extensionsUsed", gltf::MATERIALS_VOLUME_EXTENSION), false);
	test::eq(kiln_glb_test_helpers::json_array_has_string(unlit_json, "extensionsUsed", gltf::MATERIALS_DISPERSION_EXTENSION), false);
}

fn void test_export_baked_phase2_pbr_extensions()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult r = ev.eval(
`material aniso_scalar = pbr(color="#c0c4cc", rough=0.25, metal=0.9)
  | anisotropy(0.75, 45)

material aniso_tex = pbr(color="#c0c4cc", rough=0.25, metal=0.9)
  | anisotropy(strength=smoothstep(0.1, 0.9, u), rot=mix(0, 90, v))
  | tile(scale=(2, 3), offset=(0.25, 0.5))

material spec_scalar = pbr(color="#2a3548", rough=0.3)
  | specular(0.45, "#d8a0f0")

material spec_tex = pbr(color="#2a3548", rough=0.3)
  | specular(factor=mix(0.2, 0.9, u), color=mix("#ff6644", "#44aaff", v))
  | tile(scale=(2, 2))

material glass_scalar = pbr(color="#ffffff", rough=0.05)
  | transmission(factor=0.9, ior=1.52, thickness=0.05, attenuation_color="#80e0a0", attenuation_dist=0.6, dispersion=0.25)

material glass_tex = pbr(color="#f0f8ff", rough=0.08)
  | transmission(factor=smoothstep(0.1, 0.9, u), ior=1.48)
  | volume(thickness=mix(0.02, 0.16, smoothstep(0.1, 0.9, v)), attenuation_color="#a0e8c0", attenuation_dist=0.5, dispersion=0.4)
  | tile(scale=(3, 2))

material unlit_p2 = pbr(color="#f0d040", rough=0.4, unlit=true)
  | anisotropy(strength=smoothstep(0.1, 0.9, u), rot=mix(0, 90, v))
  | specular(factor=mix(0.2, 0.8, u), color=mix("#ff6644", "#44aaff", v))
  | transmission(factor=smoothstep(0.1, 0.9, u), ior=1.6, dispersion=0.35)
  | volume(thickness=mix(0.02, 0.12, v), attenuation_color="#80c0a0", attenuation_dist=0.5)

p_aniso_scalar = box(0.6) | move(-3.0, 0.3, 0) | mat(aniso_scalar)
p_aniso_tex    = box(0.6) | move(-2.0, 0.3, 0) | mat(aniso_tex)
p_spec_scalar  = box(0.6) | move(-1.0, 0.3, 0) | mat(spec_scalar)
p_spec_tex     = box(0.6) | move( 0.0, 0.3, 0) | mat(spec_tex)
p_glass_scalar = box(0.6) | move( 1.0, 0.3, 0) | mat(glass_scalar)
p_glass_tex    = box(0.6) | move( 2.0, 0.3, 0) | mat(glass_tex)
p_unlit_p2     = box(0.6) | move( 3.0, 0.3, 0) | mat(unlit_p2)
`);
	defer r.free();
	assert(r.ok, "Scene eval failed: %s", r.error);

	tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
		.bake = { .res = 32, .disable_ao = true },
		.merge_all = true,
	}, null, mem)!!;
	defer baked.free();

	String out_path = "/tmp/kiln_test_baked_phase2_ext.glb";
	defer (void)file::delete(out_path);
	GlbExportStats stats = glb::export_glb(&ev.scene, out_path, {
		.baked = &baked,
		.merge_all = true,
	})!!;
	test::eq(stats.materials, (sz)7);

	Object* doc_json = kiln_glb_test_helpers::parse_glb_json(out_path, mem);
	defer doc_json.free();
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_ANISOTROPY_EXTENSION),
		"extensionsUsed must include KHR_materials_anisotropy");
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_SPECULAR_EXTENSION),
		"extensionsUsed must include KHR_materials_specular");
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_TRANSMISSION_EXTENSION),
		"extensionsUsed must include KHR_materials_transmission");
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_VOLUME_EXTENSION),
		"extensionsUsed must include KHR_materials_volume");
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_DISPERSION_EXTENSION),
		"extensionsUsed must include KHR_materials_dispersion");
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_IOR_EXTENSION),
		"extensionsUsed must include KHR_materials_ior");
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::MATERIALS_UNLIT_EXTENSION),
		"extensionsUsed must include KHR_materials_unlit");
	assert(kiln_glb_test_helpers::json_array_has_string(doc_json, "extensionsUsed", gltf::TEXTURE_TRANSFORM_EXTENSION),
		"extensionsUsed must include KHR_texture_transform");

	GltfStream stream = gltf::open(out_path)!!;
	defer stream.close();
	stream.load_all_buffers()!!;
	stream.load_all_images()!!;

	// Without dedup: 3 (aniso_scalar) + 4 (aniso_tex) + 3 (spec_scalar) + 4 (spec_tex) + 3 (glass_scalar) + 4 (glass_tex) + 3 (unlit_p2) = 24.
	// TextureDedupCache deduplicates all 7 identical flat normal maps to 1 shared image/texture (-6) -> 18.
	test::eq(stream.gltf.images.len(), (sz)18);
	test::eq(stream.gltf.textures.len(), (sz)18);

	// 1. Baked anisotropy scalar zero-texture fast path.
	gltf::Material* m_aniso_s = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "aniso_scalar");
	assert(m_aniso_s != null, "Missing aniso_scalar");
	test::eq(m_aniso_s.anisotropy.present, true);
	test::eq(m_aniso_s.anisotropy.texture.source, -1);
	test::eq_approx(m_aniso_s.anisotropy.strength, 0.75f, delta: 1e-4);
	test::eq_approx(m_aniso_s.anisotropy.rotation, kmath::deg_to_rad(45.0), delta: 1e-4);

	// 2. Baked spatially varying anisotropy: RG unit direction + B strength + KHR_texture_transform.
	gltf::Material* m_aniso_t = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "aniso_tex");
	assert(m_aniso_t != null, "Missing aniso_tex");
	test::eq(m_aniso_t.anisotropy.present, true);
	test::eq_approx(m_aniso_t.anisotropy.strength, 1.0f, delta: 1e-5);
	test::eq_approx(m_aniso_t.anisotropy.rotation, 0.0f, delta: 1e-5);
	test::ge(m_aniso_t.anisotropy.texture.source, 0);
	test::eq_approx(m_aniso_t.anisotropy.texture.scale.x, 2.0f, delta: 1e-5);
	test::eq_approx(m_aniso_t.anisotropy.texture.scale.y, 3.0f, delta: 1e-5);
	test::eq_approx(m_aniso_t.anisotropy.texture.offset.x, 0.25f, delta: 1e-5);
	test::eq_approx(m_aniso_t.anisotropy.texture.offset.y, 0.5f, delta: 1e-5);

	image::Image aniso_png = image::png::load_bytes(
		stream.get_image_data((uint)m_aniso_t.anisotropy.texture.source)!!, mem)!!;
	defer aniso_png.free();
	test::eq(aniso_png.width, 32u);
	test::eq(aniso_png.height, 32u);
	test::eq(aniso_png.format, PixelFormat.RGB);
	uint an_min_r = 255;
	uint an_max_r = 0;
	uint an_min_g = 255;
	uint an_max_g = 0;
	uint an_min_b = 255;
	uint an_max_b = 0;
	for (sz i = 0; i < aniso_png.pixels.len; i += 3)
	{
		uint cr = (uint)aniso_png.pixels[i + 0];
		uint cg = (uint)aniso_png.pixels[i + 1];
		uint cb = (uint)aniso_png.pixels[i + 2];
		if (cr < an_min_r) an_min_r = cr;
		if (cr > an_max_r) an_max_r = cr;
		if (cg < an_min_g) an_min_g = cg;
		if (cg > an_max_g) an_max_g = cg;
		if (cb < an_min_b) an_min_b = cb;
		if (cb > an_max_b) an_max_b = cb;
		float dx = (float)cr * (2.0f / 255.0f) - 1.0f;
		float dy = (float)cg * (2.0f / 255.0f) - 1.0f;
		double dir_len = (double)math::sqrt(dx * dx + dy * dy);
		test::eq_approx(dir_len, 1.0, delta: 0.03);
	}
	test::lt(an_min_r, 145u);
	test::gt(an_max_r, 240u);
	test::lt(an_min_g, 145u);
	test::gt(an_max_g, 240u);
	test::lt(an_min_b, 15u);
	test::gt(an_max_b, 240u);

	// 3. Baked specular scalar zero-texture fast path.
	gltf::Material* m_spec_s = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "spec_scalar");
	assert(m_spec_s != null, "Missing spec_scalar");
	test::eq(m_spec_s.specular.present, true);
	test::eq(m_spec_s.specular.texture.source, -1);
	test::eq(m_spec_s.specular.color_texture.source, -1);
	test::eq_approx(m_spec_s.specular.factor, 0.45f, delta: 1e-4);
	test::eq_approx(m_spec_s.specular.color_factor.x, kmath::srgb_to_linear(216.0f / 255.0f), delta: 1e-4);
	test::eq_approx(m_spec_s.specular.color_factor.y, kmath::srgb_to_linear(160.0f / 255.0f), delta: 1e-4);
	test::eq_approx(m_spec_s.specular.color_factor.z, kmath::srgb_to_linear(240.0f / 255.0f), delta: 1e-4);

	// 4. Baked spatially varying specular: single shared RGBA PNG + KHR_texture_transform.
	gltf::Material* m_spec_t = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "spec_tex");
	assert(m_spec_t != null, "Missing spec_tex");
	test::eq(m_spec_t.specular.present, true);
	test::ge(m_spec_t.specular.texture.source, 0);
	test::eq(m_spec_t.specular.color_texture.source, m_spec_t.specular.texture.source);
	test::eq_approx(m_spec_t.specular.factor, 1.0f, delta: 1e-5);
	test::eq_approx(m_spec_t.specular.color_factor.x, 1.0f, delta: 1e-5);
	test::eq_approx(m_spec_t.specular.color_factor.y, 1.0f, delta: 1e-5);
	test::eq_approx(m_spec_t.specular.color_factor.z, 1.0f, delta: 1e-5);
	test::eq_approx(m_spec_t.specular.texture.scale.x, 2.0f, delta: 1e-5);
	test::eq_approx(m_spec_t.specular.texture.scale.y, 2.0f, delta: 1e-5);
	test::eq_approx(m_spec_t.specular.color_texture.scale.x, 2.0f, delta: 1e-5);
	test::eq_approx(m_spec_t.specular.color_texture.scale.y, 2.0f, delta: 1e-5);

	image::Image spec_png = image::png::load_bytes(
		stream.get_image_data((uint)m_spec_t.specular.texture.source)!!, mem)!!;
	defer spec_png.free();
	test::eq(spec_png.width, 32u);
	test::eq(spec_png.height, 32u);
	test::eq(spec_png.format, PixelFormat.RGBA);
	uint sp_min_r = 255;
	uint sp_max_r = 0;
	uint sp_min_a = 255;
	uint sp_max_a = 0;
	for (sz i = 0; i < spec_png.pixels.len; i += 4)
	{
		uint cr = (uint)spec_png.pixels[i + 0];
		uint ca = (uint)spec_png.pixels[i + 3];
		if (cr < sp_min_r) sp_min_r = cr;
		if (cr > sp_max_r) sp_max_r = cr;
		if (ca < sp_min_a) sp_min_a = ca;
		if (ca > sp_max_a) sp_max_a = ca;
	}
	test::lt(sp_min_r, 85u);
	test::gt(sp_max_r, 240u);
	test::lt(sp_min_a, 70u);
	test::gt(sp_max_a, 215u);

	// 5. Baked transmission + volume + dispersion scalar zero-texture fast path.
	gltf::Material* m_glass_s = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "glass_scalar");
	assert(m_glass_s != null, "Missing glass_scalar");
	test::eq(m_glass_s.has_ior, true);
	test::eq_approx(m_glass_s.ior, 1.52f, delta: 1e-5);
	test::eq(m_glass_s.transmission.present, true);
	test::eq(m_glass_s.transmission.texture.source, -1);
	test::eq_approx(m_glass_s.transmission.factor, 0.9f, delta: 1e-4);
	test::eq(m_glass_s.volume.present, true);
	test::eq(m_glass_s.volume.thickness_texture.source, -1);
	test::eq_approx(m_glass_s.volume.thickness_factor, 0.05f, delta: 1e-4);
	test::eq_approx(m_glass_s.volume.attenuation_distance, 0.6f, delta: 1e-4);
	test::eq_approx(m_glass_s.volume.attenuation_color.x, kmath::srgb_to_linear(128.0f / 255.0f), delta: 1e-4);
	test::eq_approx(m_glass_s.volume.attenuation_color.y, kmath::srgb_to_linear(224.0f / 255.0f), delta: 1e-4);
	test::eq_approx(m_glass_s.volume.attenuation_color.z, kmath::srgb_to_linear(160.0f / 255.0f), delta: 1e-4);
	test::eq(m_glass_s.has_dispersion, true);
	test::eq_approx(m_glass_s.dispersion, 0.25f, delta: 1e-4);

	// 6. Baked spatially varying transmission + thickness sharing ONE RGB PNG + dispersion + transform.
	gltf::Material* m_glass_t = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "glass_tex");
	assert(m_glass_t != null, "Missing glass_tex");
	test::eq(m_glass_t.has_ior, true);
	test::eq_approx(m_glass_t.ior, 1.48f, delta: 1e-5);
	test::eq(m_glass_t.transmission.present, true);
	test::eq_approx(m_glass_t.transmission.factor, 1.0f, delta: 1e-5);
	test::ge(m_glass_t.transmission.texture.source, 0);
	test::eq(m_glass_t.volume.present, true);
	test::eq(m_glass_t.volume.thickness_texture.source, m_glass_t.transmission.texture.source);
	test::eq_approx(m_glass_t.volume.thickness_factor, 0.16f, delta: 1e-4);
	test::eq_approx(m_glass_t.volume.attenuation_distance, 0.5f, delta: 1e-4);
	test::eq_approx(m_glass_t.volume.attenuation_color.x, kmath::srgb_to_linear(160.0f / 255.0f), delta: 1e-4);
	test::eq_approx(m_glass_t.volume.attenuation_color.y, kmath::srgb_to_linear(232.0f / 255.0f), delta: 1e-4);
	test::eq_approx(m_glass_t.volume.attenuation_color.z, kmath::srgb_to_linear(192.0f / 255.0f), delta: 1e-4);
	test::eq(m_glass_t.has_dispersion, true);
	test::eq_approx(m_glass_t.dispersion, 0.4f, delta: 1e-4);
	test::eq_approx(m_glass_t.transmission.texture.scale.x, 3.0f, delta: 1e-5);
	test::eq_approx(m_glass_t.transmission.texture.scale.y, 2.0f, delta: 1e-5);
	test::eq_approx(m_glass_t.volume.thickness_texture.scale.x, 3.0f, delta: 1e-5);
	test::eq_approx(m_glass_t.volume.thickness_texture.scale.y, 2.0f, delta: 1e-5);

	image::Image tv_png = image::png::load_bytes(
		stream.get_image_data((uint)m_glass_t.transmission.texture.source)!!, mem)!!;
	defer tv_png.free();
	test::eq(tv_png.width, 32u);
	test::eq(tv_png.height, 32u);
	test::eq(tv_png.format, PixelFormat.RGB);
	uint tv_min_r = 255;
	uint tv_max_r = 0;
	uint tv_min_g = 255;
	uint tv_max_g = 0;
	uint tv_max_b = 0;
	for (sz i = 0; i < tv_png.pixels.len; i += 3)
	{
		uint cr = (uint)tv_png.pixels[i + 0];
		uint cg = (uint)tv_png.pixels[i + 1];
		uint cb = (uint)tv_png.pixels[i + 2];
		if (cr < tv_min_r) tv_min_r = cr;
		if (cr > tv_max_r) tv_max_r = cr;
		if (cg < tv_min_g) tv_min_g = cg;
		if (cg > tv_max_g) tv_max_g = cg;
		if (cb > tv_max_b) tv_max_b = cb;
	}
	test::lt(tv_min_r, 10u);
	test::gt(tv_max_r, 245u);
	test::lt(tv_min_g, 45u);
	test::gt(tv_max_g, 245u);
	test::eq(tv_max_b, 0u);

	// 7. Baked unlit exclusivity: skips all Phase 2 extensions and emits zero extra textures.
	gltf::Material* m_unlit = kiln_glb_test_helpers::find_gltf_material(&stream.gltf, "unlit_p2");
	assert(m_unlit != null, "Missing unlit_p2");
	test::eq(m_unlit.unlit, true);
	test::eq(m_unlit.has_ior, false);
	test::eq(m_unlit.anisotropy.present, false);
	test::eq(m_unlit.specular.present, false);
	test::eq(m_unlit.transmission.present, false);
	test::eq(m_unlit.volume.present, false);
	test::eq(m_unlit.has_dispersion, false);

	tex::BakedScene unlit_baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
		.bake = { .res = 32, .disable_ao = true },
		.part_name = "p_unlit_p2",
	}, null, mem)!!;
	defer unlit_baked.free();

	String unlit_path = "/tmp/kiln_test_baked_phase2_unlit.glb";
	defer (void)file::delete(unlit_path);
	(void)glb::export_glb(&ev.scene, unlit_path, { .baked = &unlit_baked })!!;
	Object* unlit_json = kiln_glb_test_helpers::parse_glb_json(unlit_path, mem);
	defer unlit_json.free();
	assert(kiln_glb_test_helpers::json_array_has_string(unlit_json, "extensionsUsed", gltf::MATERIALS_UNLIT_EXTENSION),
		"Baked unlit-only export must declare KHR_materials_unlit");
	test::eq(kiln_glb_test_helpers::json_array_has_string(unlit_json, "extensionsUsed", gltf::MATERIALS_ANISOTROPY_EXTENSION), false);
	test::eq(kiln_glb_test_helpers::json_array_has_string(unlit_json, "extensionsUsed", gltf::MATERIALS_SPECULAR_EXTENSION), false);
	test::eq(kiln_glb_test_helpers::json_array_has_string(unlit_json, "extensionsUsed", gltf::MATERIALS_TRANSMISSION_EXTENSION), false);
	test::eq(kiln_glb_test_helpers::json_array_has_string(unlit_json, "extensionsUsed", gltf::MATERIALS_VOLUME_EXTENSION), false);
	test::eq(kiln_glb_test_helpers::json_array_has_string(unlit_json, "extensionsUsed", gltf::MATERIALS_DISPERSION_EXTENSION), false);
	test::eq(kiln_glb_test_helpers::json_array_has_string(unlit_json, "extensionsUsed", gltf::MATERIALS_IOR_EXTENSION), false);

	GltfStream ustream = gltf::open(unlit_path)!!;
	defer ustream.close();
	test::eq(ustream.gltf.images.len(), (sz)3);
}

fn void test_batch_flat_merges_matte_dielectrics_and_preserves_pbr()
{
	String src = `
material wood    = pbr("#5a3e26", rough=0.90, metal=0.0)
material stone   = pbr("#b3a994", rough=0.88, metal=0.0)
material dark    = pbr("#202226", rough=0.92, metal=0.0)
material iron    = pbr("#3c3e42", rough=0.48, metal=0.80)
material glass   = pbr("#88c0e0", rough=0.15, metal=0.0)
material ember   = pbr("#ff8822", rough=0.70, metal=0.0, emissive="#ff6600", emissive_strength=2.0)
material leaf    = pbr("#4c5d24", rough=0.90, metal=0.0, double_sided=true)
material tint    = pbr("#336699", rough=0.80, metal=0.0, alpha=0.5)

mixed = merge(
	box(2, 2, 2) | move(0, 0, 0) | mat(wood),
	box(2, 2, 2) | move(3, 0, 0) | mat(stone),
	box(1, 1, 1) | move(6, 0, 0) | mat(dark),
	box(1, 1, 1) | move(9, 0, 0) | mat(iron),
	box(1, 1, 1) | move(12, 0, 0) | mat(glass),
	box(1, 1, 1) | move(15, 0, 0) | mat(ember),
	box(1, 1, 1) | move(18, 0, 0) | mat(leaf),
	box(1, 1, 1) | move(21, 0, 0) | mat(tint)
)

second = merge(
	box(1, 1, 1) | move(0, 4, 0) | mat(wood),
	box(1, 1, 1) | move(2, 4, 0) | mat(stone)
)

single_flat = box(1, 1, 1) | move(0, 8, 0) | mat(wood)
`;
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	EvalResult res = ev.eval(src);
	defer res.free();
	assert(res.ok, "Flat-batch test script must evaluate cleanly");

	// Also add a smooth-shaded mesh with adjacent faces sharing vertices across two matte materials.
	{
		PolyMesh seam;
		seam.init(mem);
		seam.smooth_shading = true;
		seam.smooth_angle_deg = 180.0;
		seam.add_vert({ 0.0, 0.0, 0.0 });
		seam.add_vert({ 1.0, 0.0, 0.0 });
		seam.add_vert({ 2.0, 0.0, 0.0 });
		seam.add_vert({ 0.0, 1.0, 0.0 });
		seam.add_vert({ 1.0, 1.0, 0.0 });
		seam.add_vert({ 2.0, 1.0, 0.0 });
		MatId wood_id = ev.scene.find_material("wood")!!;
		MatId stone_id = ev.scene.find_material("stone")!!;
		seam.add_face({ 0, 1, 4, 3 }, wood_id);
		seam.add_face({ 1, 2, 5, 4 }, stone_id);
		ev.scene.set_part("seam", seam);
	}

	// Default export (batch_flat = false): untouched, no COLOR_0 anywhere.
	String plain_path = "/tmp/kiln_test_batch_flat_off.glb";
	defer (void)file::delete(plain_path);
	GlbExportStats plain_stats = glb::export_glb(&ev.scene, plain_path)!!;
	test::eq(plain_stats.primitives, (sz)(8 + 2 + 1 + 2));

	GltfStream pstream = gltf::open(plain_path)!!;
	defer pstream.close();
	foreach (&gm : pstream.gltf.meshes)
	{
		foreach (&pr : gm.primitives)
		{
			test::eq(@ok(pr.attributes.get("COLOR_0")), false);
		}
	}

	// Batched export (batch_flat = true):
	// mixed: 3 batchable -> 1 + 5 non-batchable = 6 prims
	// second: 2 batchable -> 1 prim (reuses the SAME shared flat_batch material)
	// single_flat: 1 batchable -> stays 1 prim with original `wood` material, no COLOR_0
	// seam: 2 batchable -> 1 prim with split seam vertices and zero color bleed
	String batch_path = "/tmp/kiln_test_batch_flat_on.glb";
	defer (void)file::delete(batch_path);
	GlbExportStats batch_stats = glb::export_glb(&ev.scene, batch_path, { .batch_flat = true })!!;
	test::eq(batch_stats.primitives, (sz)(6 + 1 + 1 + 1));
	test::eq(batch_stats.triangles, plain_stats.triangles);

	GltfStream bstream = gltf::open(batch_path)!!;
	defer bstream.close();
	bstream.load_all_buffers()!!;

	gltf::Mesh* gm_mixed = kiln_glb_test_helpers::find_gltf_mesh(&bstream.gltf, "mixed");
	assert(gm_mixed != null, "Missing mixed mesh");
	test::eq(gm_mixed.primitives.len(), (sz)6);

	int batched_mat_idx = -1;
	bool saw_iron = false;
	bool saw_glass = false;
	bool saw_ember = false;
	bool saw_leaf = false;
	bool saw_tint = false;
	foreach (&pr : gm_mixed.primitives)
	{
		sz mat_idx = pr.attributes["material"]!!;
		gltf::Material mat = bstream.gltf.materials[mat_idx];
		if (@ok(pr.attributes.get("COLOR_0")))
		{
			batched_mat_idx = (int)mat_idx;
			test::eq_approx(mat.baseColorFactor[0], 1.0f, delta: 1e-5);
			test::eq_approx(mat.baseColorFactor[1], 1.0f, delta: 1e-5);
			test::eq_approx(mat.baseColorFactor[2], 1.0f, delta: 1e-5);
			test::eq_approx(mat.baseColorFactor[3], 1.0f, delta: 1e-5);
			test::eq_approx(mat.metallicFactor, 0.0f, delta: 1e-5);
			test::eq_approx(mat.roughnessFactor, 0.90f, delta: 1e-4);
			test::eq(mat.doubleSided, false);
			test::eq(mat.alphaMode, gltf::AlphaMode.OPAQUE);

			sz col_acc_idx = pr.attributes.get("COLOR_0")!!;
			gltf::Accessor col_acc = bstream.gltf.accessors[col_acc_idx];
			test::eq(col_acc.data_type, DataType.USHORT);
			test::eq(col_acc.type, AccessorType.VEC4);
			Object* bjson = kiln_glb_test_helpers::parse_glb_json(batch_path, mem);
			defer bjson.free();
			Object* json_acc = bjson.get("accessors")!!.get_at(col_acc_idx);
			test::eq(json_acc.get_bool("normalized")!!, true);

			// Verify every vertex matches one of the 3 linear source colors within 16-bit precision.
			Vec3 lin_wood = {
				kmath::srgb_to_linear(0x5a / 255.0f),
				kmath::srgb_to_linear(0x3e / 255.0f),
				kmath::srgb_to_linear(0x26 / 255.0f),
			};
			Vec3 lin_stone = {
				kmath::srgb_to_linear(0xb3 / 255.0f),
				kmath::srgb_to_linear(0xa9 / 255.0f),
				kmath::srgb_to_linear(0x94 / 255.0f),
			};
			Vec3 lin_dark = {
				kmath::srgb_to_linear(0x20 / 255.0f),
				kmath::srgb_to_linear(0x22 / 255.0f),
				kmath::srgb_to_linear(0x26 / 255.0f),
			};
			sz n_wood = 0;
			sz n_stone = 0;
			sz n_dark = 0;
			for (sz vi = 0; vi < col_acc.count; vi++)
			{
				ushort[<4>] raw = bstream.@cast_buffer(col_acc, vi, ushort[<4>]);
				float r = raw[0] / 65535.0f;
				float g = raw[1] / 65535.0f;
				float b = raw[2] / 65535.0f;
				float a = raw[3] / 65535.0f;
				test::eq_approx(a, 1.0f, delta: 1e-5);
				bool is_w = math::abs(r - lin_wood.x) < 1e-4f && math::abs(g - lin_wood.y) < 1e-4f && math::abs(b - lin_wood.z) < 1e-4f;
				bool is_s = math::abs(r - lin_stone.x) < 1e-4f && math::abs(g - lin_stone.y) < 1e-4f && math::abs(b - lin_stone.z) < 1e-4f;
				bool is_d = math::abs(r - lin_dark.x) < 1e-4f && math::abs(g - lin_dark.y) < 1e-4f && math::abs(b - lin_dark.z) < 1e-4f;
				assert(is_w || is_s || is_d, "Unexpected COLOR_0 vertex value");
				if (is_w) n_wood++;
				if (is_s) n_stone++;
				if (is_d) n_dark++;
			}
			test::gt(n_wood, (sz)0);
			test::gt(n_stone, (sz)0);
			test::gt(n_dark, (sz)0);
		}
		else if (mat.name == "iron") { saw_iron = true; test::eq_approx(mat.metallicFactor, 0.80f, delta: 1e-4); }
		else if (mat.name == "glass") { saw_glass = true; test::eq_approx(mat.roughnessFactor, 0.15f, delta: 1e-4); }
		else if (mat.name == "ember") { saw_ember = true; test::gt(mat.emissiveFactor[0], 0.5f); }
		else if (mat.name == "leaf") { saw_leaf = true; test::eq(mat.doubleSided, true); }
		else if (mat.name == "tint") { saw_tint = true; test::eq(mat.alphaMode, gltf::AlphaMode.BLEND); }
	}
	test::ge(batched_mat_idx, 0);
	test::eq(saw_iron, true);
	test::eq(saw_glass, true);
	test::eq(saw_ember, true);
	test::eq(saw_leaf, true);
	test::eq(saw_tint, true);

	// Shared white matte material is deduplicated across meshes.
	gltf::Mesh* gm_second = kiln_glb_test_helpers::find_gltf_mesh(&bstream.gltf, "second");
	assert(gm_second != null, "Missing second mesh");
	test::eq(gm_second.primitives.len(), (sz)1);
	test::eq((int)gm_second.primitives[0].attributes["material"]!!, batched_mat_idx);
	test::eq(@ok(gm_second.primitives[0].attributes.get("COLOR_0")), true);

	// Single batchable flat material stays unbatched with original material name and no COLOR_0.
	gltf::Mesh* gm_single = kiln_glb_test_helpers::find_gltf_mesh(&bstream.gltf, "single_flat");
	assert(gm_single != null, "Missing single_flat mesh");
	test::eq(gm_single.primitives.len(), (sz)1);
	test::eq(@ok(gm_single.primitives[0].attributes.get("COLOR_0")), false);
	test::eq(bstream.gltf.materials[gm_single.primitives[0].attributes["material"]!!].name, "wood");

	// Smooth seam mesh: 2 quads = 4 triangles, shared seam vertices must split so every triangle is uniform in COLOR_0.
	gltf::Mesh* gm_seam = kiln_glb_test_helpers::find_gltf_mesh(&bstream.gltf, "seam");
	assert(gm_seam != null, "Missing seam mesh");
	test::eq(gm_seam.primitives.len(), (sz)1);
	gltf::Primitive seam_prim = gm_seam.primitives[0];
	sz seam_col_idx = seam_prim.attributes.get("COLOR_0")!!;
	gltf::Accessor seam_col_acc = bstream.gltf.accessors[seam_col_idx];
	// 2 quads sharing 2 seam verts -> 4 + 4 = 8 unique vertices after material-seam split (not 6).
	test::eq(seam_col_acc.count, (sz)8);
	gltf::Accessor seam_idx_acc = bstream.gltf.accessors[seam_prim.attributes["indices"]!!];
	test::eq(seam_idx_acc.count, (sz)12);
	for (sz ti = 0; ti < 4; ti++)
	{
		uint[3] idx;
		for (sz k = 0; k < 3; k++)
		{
			switch (seam_idx_acc.data_type)
			{
				case CHAR:   idx[k] = (uint)bstream.@cast_buffer(seam_idx_acc, ti * 3 + k, char);
				case USHORT: idx[k] = (uint)bstream.@cast_buffer(seam_idx_acc, ti * 3 + k, ushort);
				default:     idx[k] = bstream.@cast_buffer(seam_idx_acc, ti * 3 + k, uint);
			}
		}
		ushort[<4>] c0 = bstream.@cast_buffer(seam_col_acc, (sz)idx[0], ushort[<4>]);
		ushort[<4>] c1 = bstream.@cast_buffer(seam_col_acc, (sz)idx[1], ushort[<4>]);
		ushort[<4>] c2 = bstream.@cast_buffer(seam_col_acc, (sz)idx[2], ushort[<4>]);
		test::eq(c0, c1);
		test::eq(c0, c2);
	}
}

fn void test_batch_flat_preserves_baked_textured_primitives()
{
	String tex_path = "/tmp/kiln_test_batch_flat_albedo.png";
	defer (void)file::delete(tex_path);
	{
		char[4 * 4 * 3] px;
		foreach (i, &b : px) *b = (char)(80 + (i % 120));
		image::Image img = { .width = 4, .height = 4, .bit_depth = 8, .format = RGB, .pixels = px[..] };
		char[] png_bytes = image::png::save_bytes(&img, mem)!!;
		defer alloc::free(mem, png_bytes);
		file::save(tex_path, png_bytes)!!;
	}

	String src = `
material mat_a = pbr("#976b31", rough=0.90, metal=0.0)
material mat_b = pbr("#d9cdb4", rough=0.88, metal=0.0)
material mat_tex = load_mat("/tmp/kiln_test_batch_flat_albedo.png", mode="uv", tileable=true)

house = merge(
	box(2, 2, 2) | move(0, 0, 0) | mat(mat_tex),
	box(1, 1, 1) | move(3, 0, 0) | mat(mat_a),
	box(1, 1, 1) | move(5, 0, 0) | mat(mat_b)
)
`;
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	EvalResult res = ev.eval(src);
	defer res.free();
	assert(res.ok, "Direct-texture flat-batch test script failed: %s", res.error);

	tex::BakedScene direct = tex::build_direct_scene(&ev.scene, &ev.tex_programs, {}, mem)!!;
	defer direct.free();

	String path = "/tmp/kiln_test_batch_flat_baked.glb";
	defer (void)file::delete(path);
	GlbExportStats stats = glb::export_glb(&ev.scene, path, { .baked = &direct, .batch_flat = true })!!;
	// 1 textured primitive + 1 batched flat primitive (merging mat_a and mat_b).
	test::eq(stats.primitives, (sz)2);

	GltfStream stream = gltf::open(path)!!;
	defer stream.close();
	stream.load_all_buffers()!!;
	gltf::Mesh* gm = kiln_glb_test_helpers::find_gltf_mesh(&stream.gltf, "house");
	assert(gm != null, "Missing house mesh");
	test::eq(gm.primitives.len(), (sz)2);

	sz textured_prims = 0;
	sz batched_prims = 0;
	foreach (&pr : gm.primitives)
	{
		gltf::Material mat = stream.gltf.materials[pr.attributes["material"]!!];
		if (@ok(pr.attributes.get("COLOR_0")))
		{
			batched_prims++;
			test::eq(mat.baseColorTexture.source, -1);
			test::eq(@ok(pr.attributes.get("TEXCOORD_0")), true);
		}
		else
		{
			textured_prims++;
			test::ge(mat.baseColorTexture.source, 0);
		}
	}
	test::eq(textured_prims, (sz)1);
	test::eq(batched_prims, (sz)1);
}

fn void test_batch_flat_with_vcolor_tint_and_mask()
{
	String tex_path = "/tmp/kiln_test_batch_vcol_albedo.png";
	defer (void)file::delete(tex_path);
	{
		char[4 * 4 * 3] px;
		foreach (i, &b : px) *b = (char)(90 + (i % 100));
		image::Image img = { .width = 4, .height = 4, .bit_depth = 8, .format = RGB, .pixels = px[..] };
		char[] png_bytes = image::png::save_bytes(&img, mem)!!;
		defer alloc::free(mem, png_bytes);
		file::save(tex_path, png_bytes)!!;
	}

	// Case A (TINT mode): textured box + untinted flat + tinted flat.
	{
		String src = `
material mat_a = pbr("#c08040", rough=0.90, metal=0.0)
material mat_b = pbr("#60a0e0", rough=0.88, metal=0.0)
material mat_tex = load_mat("/tmp/kiln_test_batch_vcol_albedo.png", mode="uv", tileable=true)

tinted = merge(
	box(1, 1, 1) | move(0, 0, 0) | mat(mat_tex) | tint("#808080"),
	box(1, 1, 1) | move(2, 0, 0) | mat(mat_a),
	box(1, 1, 1) | move(4, 0, 0) | mat(mat_b) | tint("#808080")
)
`;
		lang::Evaluator ev;
		ev.init(mem);
		defer ev.free();
		EvalResult res = ev.eval(src);
		defer res.free();
		assert(res.ok, "TINT batch-flat script failed: %s", res.error);

		tex::BakedScene direct = tex::build_direct_scene(&ev.scene, &ev.tex_programs, {}, mem)!!;
		defer direct.free();

		String path = "/tmp/kiln_test_batch_flat_tint.glb";
		defer (void)file::delete(path);
		GlbExportStats stats = glb::export_glb(&ev.scene, path, { .baked = &direct, .batch_flat = true })!!;
		test::eq(stats.primitives, (sz)2);

		GltfStream s = gltf::open(path)!!;
		defer s.close();
		s.load_all_buffers()!!;
		gltf::Mesh* gm = kiln_glb_test_helpers::find_gltf_mesh(&s.gltf, "tinted");
		assert(gm != null, "Missing tinted mesh");
		test::eq(gm.primitives.len(), (sz)2);

		float lin_gray = kmath::srgb_to_linear(0x80 / 255.0f);
		Vec3 expect_a = {
			kmath::srgb_to_linear(0xc0 / 255.0f),
			kmath::srgb_to_linear(0x80 / 255.0f),
			kmath::srgb_to_linear(0x40 / 255.0f),
		};
		Vec3 expect_b = {
			kmath::srgb_to_linear(0x60 / 255.0f) * lin_gray,
			kmath::srgb_to_linear(0xa0 / 255.0f) * lin_gray,
			kmath::srgb_to_linear(0xe0 / 255.0f) * lin_gray,
		};

		sz tex_count = 0;
		sz batch_count = 0;
		foreach (&pr : gm.primitives)
		{
			gltf::Material mat = s.gltf.materials[pr.attributes["material"]!!];
			gltf::Accessor col_acc = s.gltf.accessors[pr.attributes["COLOR_0"]!!];
			if (mat.baseColorTexture.source >= 0)
			{
				tex_count++;
				for (sz vi = 0; vi < col_acc.count; vi++)
				{
					ushort[<4>] c = s.@cast_buffer(col_acc, vi, ushort[<4>]);
					float r = c[0] / 65535.0f;
					float g = c[1] / 65535.0f;
					float b = c[2] / 65535.0f;
					test::eq_approx(r, lin_gray, delta: 5e-4);
					test::eq_approx(g, lin_gray, delta: 5e-4);
					test::eq_approx(b, lin_gray, delta: 5e-4);
				}
			}
			else
			{
				batch_count++;
				sz n_a = 0;
				sz n_b = 0;
				for (sz vi = 0; vi < col_acc.count; vi++)
				{
					ushort[<4>] raw = s.@cast_buffer(col_acc, vi, ushort[<4>]);
					float r = raw[0] / 65535.0f;
					float g = raw[1] / 65535.0f;
					float b = raw[2] / 65535.0f;
					bool is_a = math::abs(r - expect_a.x) < 5e-4f && math::abs(g - expect_a.y) < 5e-4f && math::abs(b - expect_a.z) < 5e-4f;
					bool is_b = math::abs(r - expect_b.x) < 5e-4f && math::abs(g - expect_b.y) < 5e-4f && math::abs(b - expect_b.z) < 5e-4f;
					assert(is_a || is_b, "Unexpected tinted COLOR_0 value (%f, %f, %f)", r, g, b);
					if (is_a) n_a++;
					if (is_b) n_b++;
				}
				test::gt(n_a, (sz)0);
				test::gt(n_b, (sz)0);
			}
		}
		test::eq(tex_count, (sz)1);
		test::eq(batch_count, (sz)1);
	}

	// Cases B (baked MASK) and C (unbaked MASK): overlay(..., mask="vcolor.r") + 2 flat materials.
	{
		String src = `
material mat_a = pbr("#c08040", rough=0.90, metal=0.0)
material mat_b = pbr("#60a0e0", rough=0.88, metal=0.0)
material mat_mask = load_mat("/tmp/kiln_test_batch_vcol_albedo.png", mode="uv", tileable=true)
  | overlay(name="damp", color="#302820", blend="multiply", opacity=0.5, mask="vcolor.r")

masked = merge(
	box(1, 1, 1) | move(0, 0, 0) | mat(mat_mask) | paint_vcolor(channel="r", by="constant", value=1.0),
	box(1, 1, 1) | move(2, 0, 0) | mat(mat_a),
	box(1, 1, 1) | move(4, 0, 0) | mat(mat_b)
)
`;
		lang::Evaluator ev;
		ev.init(mem);
		defer ev.free();
		EvalResult res = ev.eval(src);
		defer res.free();
		assert(res.ok, "MASK batch-flat script failed: %s", res.error);

		// Case B: baked MASK -> flat buckets batch cleanly with unmasked linear colors.
		tex::BakedScene baked = tex::bake_scene(
			&ev.scene,
			&ev.tex_programs,
			{ .bake = { .res = 16, .disable_ao = true, .gutter_px = 1 }, .skip_flat_materials = true },
			null,
			mem
		)!!;
		defer baked.free();

		String baked_path = "/tmp/kiln_test_batch_flat_mask_baked.glb";
		defer (void)file::delete(baked_path);
		GlbExportStats baked_stats = glb::export_glb(&ev.scene, baked_path, { .baked = &baked, .batch_flat = true })!!;
		test::eq(baked_stats.primitives, (sz)2);

		{
			GltfStream s = gltf::open(baked_path)!!;
			defer s.close();
			s.load_all_buffers()!!;
			gltf::Mesh* gm = kiln_glb_test_helpers::find_gltf_mesh(&s.gltf, "masked");
			assert(gm != null, "Missing masked mesh");
			test::eq(gm.primitives.len(), (sz)2);

			Vec3 expect_a = {
				kmath::srgb_to_linear(0xc0 / 255.0f),
				kmath::srgb_to_linear(0x80 / 255.0f),
				kmath::srgb_to_linear(0x40 / 255.0f),
			};
			Vec3 expect_b = {
				kmath::srgb_to_linear(0x60 / 255.0f),
				kmath::srgb_to_linear(0xa0 / 255.0f),
				kmath::srgb_to_linear(0xe0 / 255.0f),
			};

			sz batch_count = 0;
			foreach (&pr : gm.primitives)
			{
				gltf::Material mat = s.gltf.materials[pr.attributes["material"]!!];
				if (mat.baseColorTexture.source >= 0) continue;
				batch_count++;
				gltf::Accessor col_acc = s.gltf.accessors[pr.attributes["COLOR_0"]!!];
				sz n_a = 0;
				sz n_b = 0;
				for (sz vi = 0; vi < col_acc.count; vi++)
				{
					ushort[<4>] raw = s.@cast_buffer(col_acc, vi, ushort[<4>]);
					float r = raw[0] / 65535.0f;
					float g = raw[1] / 65535.0f;
					float b = raw[2] / 65535.0f;
					bool is_a = math::abs(r - expect_a.x) < 5e-4f && math::abs(g - expect_a.y) < 5e-4f && math::abs(b - expect_a.z) < 5e-4f;
					bool is_b = math::abs(r - expect_b.x) < 5e-4f && math::abs(g - expect_b.y) < 5e-4f && math::abs(b - expect_b.z) < 5e-4f;
					assert(is_a || is_b, "Masked flat batch got unexpected COLOR_0 (%f, %f, %f)", r, g, b);
					if (is_a) n_a++;
					if (is_b) n_b++;
				}
				test::gt(n_a, (sz)0);
				test::gt(n_b, (sz)0);
			}
			test::eq(batch_count, (sz)1);
		}

		// Case C: unbaked MASK -> flat buckets stay unbatched so raw COLOR_0 mask channels remain intact.
		String unbaked_path = "/tmp/kiln_test_batch_flat_mask_unbaked.glb";
		defer (void)file::delete(unbaked_path);
		GlbExportStats unbaked_stats = glb::export_glb(&ev.scene, unbaked_path, { .batch_flat = true })!!;
		test::eq(unbaked_stats.primitives, (sz)3);
	}
}
