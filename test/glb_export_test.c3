module kiln_glb_test_helpers;

import std::collections::object;
import std::encoding::json;
import std::io::file;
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
	scene.set_part("ball", mesh::prim_sphere(1.0, 32, 24)!!);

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

	// Unwritable directory returns EXPORT_WRITE_FAILED.
	empty.set_part("solid", make_quad({ 0.0, 0.0, 0.0 }, 0.5, 0));
	test::@error(glb::export_glb(&empty, "/tmp/kiln_nonexistent_dir_xyz/out.glb"), glb::EXPORT_WRITE_FAILED);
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

	// 4 (hdr) + 3 (sheen_scalar) + 4 (sheen_tex) + 3 (cc_scalar) + 5 (cc_tex) + 3 (unlit) = 22 images.
	test::eq(stream.gltf.images.len(), (sz)22);
	test::eq(stream.gltf.textures.len(), (sz)22);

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
