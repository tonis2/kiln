module kiln_glb_test @test;

import std::core::test;
import std::io::file;
import std::collections::list;
import std::math;
import std::math::vector;
import gltf;
import kiln::glb;
import kiln::kmath;
import kiln::mesh;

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
