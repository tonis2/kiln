module kiln_ext_ref_helpers;

import std::collections::object;
import std::core::mem;
import std::io::file;
import image;
import image::png;

fn String read_glb_json_chunk(String glb_path, Allocator allocator)
{
	char[] bytes = file::load(allocator, glb_path)!!;
	defer alloc::free(allocator, bytes);
	assert(bytes.len >= 20, "GLB too short");
	uint jlen = (uint)bytes[12]
		| ((uint)bytes[13] << 8)
		| ((uint)bytes[14] << 16)
		| ((uint)bytes[15] << 24);
	assert(bytes.len >= (sz)20 + (sz)jlen, "GLB JSON chunk truncated");
	return ((String)bytes[20 : jlen]).copy(allocator);
}

fn void write_u16_be_grayscale_png(String out_path, uint w, uint h, ushort[] samples)
{
	sz px_count = (sz)w * (sz)h;
	char[] buf = alloc::new_array(mem, char, px_count * 2);
	defer alloc::free(mem, buf);
	foreach (i, s : samples)
	{
		buf[i * 2 + 0] = (char)(s >> 8);
		buf[i * 2 + 1] = (char)(s & 0xFF);
	}
	image::Image img = {
		.width = w,
		.height = h,
		.bit_depth = 16,
		.format = GRAYSCALE,
		.pixels = buf,
	};
	image::png::save_file(&img, out_path)!!;
}

fn void write_rgba8_png(String out_path, uint w, uint h, char[] rgba)
{
	image::Image img = {
		.width = w,
		.height = h,
		.bit_depth = 8,
		.format = RGBA,
		.pixels = rgba,
	};
	image::png::save_file(&img, out_path)!!;
}

module kiln_external_ref_terrain_test @test;

import std::collections::object;
import std::core::mem;
import std::core::test;
import std::encoding::json;
import std::io::file;
import std::io::path;
import std::math;
import gltf;
import kiln::glb;
import kiln::lang;
import kiln::mesh;
import kiln::tex;
import kiln_image_ktx_import_helpers;
import kiln_ext_ref_helpers;

fn void external_ref_single_dedup_and_dotted_group_names()
{
	String dir = "/tmp/kiln_ext_ref_single_test";
	Path dir_p = path::new(mem, dir)!!;
	defer dir_p.free(mem);
	if (path::exists(dir_p)) (void)path::rmtree(dir_p);
	path::mkdir(dir_p, recursive: true)!!;
	defer (void)path::rmtree(dir_p);

	String src =
		"pines = group([\n"
		"  (\"pine_edge.001\", external_ref(\"../packs/nature.glb#pine_edge\", pos=(1, 2, 3), rot=(0, 90, 0), scale=1.5) | extras(kind=\"tree\")),\n"
		"  (\"pine_edge.002\", external_ref(\"../packs/nature.glb#pine_edge\", pos=(4, 0, 5))),\n"
		"])\n"
		"well = external_ref(\"../packs/props.glb#well\", pos=(10, 0, 20)) | extras(piece=\"well\")\n";

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	lang::EvalResult er = ev.eval(src);
	defer er.free();
	assert(er.ok, "Eval failed: %s", er.error);

	String glb_path = "/tmp/kiln_ext_ref_single_test/out.glb";
	GlbExportStats stats = kiln::glb::export_glb(&ev.scene, glb_path)!!;
	test::ge(stats.sockets, (sz)3);

	String jtxt = kiln_ext_ref_helpers::read_glb_json_chunk(glb_path, mem);
	defer alloc::free(mem, jtxt);
	Object* root = json::parse(mem, jtxt)!!;
	defer root.free();

	Object* files = root.get("files")!!;
	test::eq(files.get_len(), (sz)2);
	test::eq(files.get_at(0).get_string("uri")!!, "../packs/nature.glb#pine_edge");
	test::eq(files.get_at(0).get_string("name")!!, "pine_edge");
	test::eq(files.get_at(1).get_string("uri")!!, "../packs/props.glb#well");

	Object* nodes = root.get("nodes")!!;
	bool saw_p1 = false;
	bool saw_p2 = false;
	bool saw_well = false;
	for (sz i = 0; i < nodes.get_len(); i++)
	{
		Object* n = nodes.get_at(i);
		String name = n.get_string("name") ?? "";
		if (name == "pine_edge.001")
		{
			saw_p1 = true;
			test::eq(n.get_int("file")!!, 0);
			Object* ex = n.get("extras")!!;
			test::eq(ex.get_string("kind")!!, "tree");
		}
		else if (name == "pine_edge.002")
		{
			saw_p2 = true;
			test::eq(n.get_int("file")!!, 0);
		}
		else if (name == "well")
		{
			saw_well = true;
			test::eq(n.get_int("file")!!, 1);
			Object* ex = n.get("extras")!!;
			test::eq(ex.get_string("piece")!!, "well");
		}
	}
	assert(saw_p1 && saw_p2 && saw_well, "Missing expected external_ref nodes");
}

fn void external_ref_instanced_unbaked_and_direct_scene()
{
	String dir = "/tmp/kiln_ext_ref_inst_test";
	Path dir_p = path::new(mem, dir)!!;
	defer dir_p.free(mem);
	if (path::exists(dir_p)) (void)path::rmtree(dir_p);
	path::mkdir(dir_p, recursive: true)!!;
	defer (void)path::rmtree(dir_p);

	String ktx_path = "/tmp/kiln_ext_ref_inst_test/grass.ktx2";
	char[] ktx_bytes = kiln_image_ktx_import_helpers::make_two_layer_three_ktx2(
		mem, 8, 8, { 80, 140, 50, 255 }, { 128, 128, 255, 220 });
	defer alloc::free(mem, ktx_bytes);
	file::save(ktx_path, ktx_bytes)!!;

	String src =
		"material m_ground = pbr(color=\"#6b7a35\", rough=0.95, metal=0.0, double_sided=true)\n"
		"  | overlay(name=\"grass\", pack=\"grass.ktx2\", uv_scale=2.0)\n"
		"patch = plane(4, 4) | mat(m_ground)\n"
		"blades = external_ref(\"../packs/nature.glb#grass_blades\") | instances([\n"
		"  { pos: (1, 0, 2), rot: (0, 45, 0), scale: (1.1, 1.1, 1.1) },\n"
		"  { pos: (3, 0, 4), rot: (0, 90, 0), scale: (0.9, 0.9, 0.9) },\n"
		"])\n";

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	ev.set_base_dir(dir);
	lang::EvalResult er = ev.eval(src);
	defer er.free();
	assert(er.ok, "Eval failed: %s", er.error);

	// 1. Unbaked export
	String unbaked_glb = "/tmp/kiln_ext_ref_inst_test/unbaked.glb";
	GlbExportStats s1 = kiln::glb::export_glb(&ev.scene, unbaked_glb)!!;
	test::eq(s1.instances, (sz)2);
	String j1 = kiln_ext_ref_helpers::read_glb_json_chunk(unbaked_glb, mem);
	defer alloc::free(mem, j1);
	Object* r1 = json::parse(mem, j1)!!;
	defer r1.free();
	bool found_unbaked = false;
	Object* n1 = r1.get("nodes")!!;
	for (sz i = 0; i < n1.get_len(); i++)
	{
		Object* n = n1.get_at(i);
		if ((n.get_string("name") ?? "") == "blades")
		{
			found_unbaked = true;
			test::eq(n.get_int("file")!!, 0);
			Object* attrs = n.get("extensions")!!.get("EXT_mesh_gpu_instancing")!!.get("attributes")!!;
			assert(attrs.has_key("TRANSLATION") && attrs.has_key("ROTATION") && attrs.has_key("SCALE"));
		}
	}
	assert(found_unbaked, "Expected instanced external_ref in unbaked GLB");

	// 2. Direct scene export (triggers build_direct_scene because m_ground has overlay pack)
	assert(tex::scene_has_direct_textures(&ev.scene, &ev.tex_programs), "Expected direct export detection");
	tex::BakedScene direct = tex::build_direct_scene(&ev.scene, &ev.tex_programs, {}, mem)!!;
	defer direct.free();
	String direct_glb = "/tmp/kiln_ext_ref_inst_test/direct.glb";
	GlbExportStats s2 = kiln::glb::export_glb(&ev.scene, direct_glb, { .baked = &direct, .texture_format = KTX2_UASTC })!!;
	test::eq(s2.instances, (sz)2);
	String j2 = kiln_ext_ref_helpers::read_glb_json_chunk(direct_glb, mem);
	defer alloc::free(mem, j2);
	Object* r2 = json::parse(mem, j2)!!;
	defer r2.free();
	bool found_direct = false;
	Object* n2 = r2.get("nodes")!!;
	for (sz i = 0; i < n2.get_len(); i++)
	{
		Object* n = n2.get_at(i);
		if ((n.get_string("name") ?? "") == "blades")
		{
			found_direct = true;
			test::eq(n.get_int("file")!!, 0);
			Object* attrs = n.get("extensions")!!.get("EXT_mesh_gpu_instancing")!!.get("attributes")!!;
			assert(attrs.has_key("TRANSLATION") && attrs.has_key("ROTATION") && attrs.has_key("SCALE"));
		}
	}
	assert(found_direct, "Expected instanced external_ref in direct GLB");
}

fn void external_ref_inline_preview_mode()
{
	String dir = "/tmp/kiln_ext_ref_inline_test";
	Path dir_p = path::new(mem, dir)!!;
	defer dir_p.free(mem);
	if (path::exists(dir_p)) (void)path::rmtree(dir_p);
	path::mkdir(dir_p, recursive: true)!!;
	defer (void)path::rmtree(dir_p);

	String src =
		"_proxy = box(1, 2, 1)\n"
		"prop = external_ref(\"../packs/props.glb#crate\", pos=(2, 0, 0), preview=_proxy)\n"
		"row = external_ref(\"../packs/props.glb#crate\", preview=_proxy) | instances([(0,0,0), (3,0,0)])\n";

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	lang::EvalResult er = ev.eval(src);
	defer er.free();
	assert(er.ok, "Eval failed: %s", er.error);

	String glb_path = "/tmp/kiln_ext_ref_inline_test/inlined.glb";
	GlbExportStats st = kiln::glb::export_glb(&ev.scene, glb_path, { .inline_external_refs = true })!!;
	test::ge(st.meshes, (sz)2);

	String jtxt = kiln_ext_ref_helpers::read_glb_json_chunk(glb_path, mem);
	defer alloc::free(mem, jtxt);
	Object* root = json::parse(mem, jtxt)!!;
	defer root.free();
	assert(!root.has_key("files"), "Expected no glTF files table when inline_external_refs=true");
}

fn void heightfield_16bit_range_uv_unit_and_uv_rect()
{
	String dir = "/tmp/kiln_hf16_test";
	Path dir_p = path::new(mem, dir)!!;
	defer dir_p.free(mem);
	if (path::exists(dir_p)) (void)path::rmtree(dir_p);
	path::mkdir(dir_p, recursive: true)!!;
	defer (void)path::rmtree(dir_p);

	ushort[9] samples = {
		0,     16384, 32768,
		16384, 32768, 49152,
		32768, 49152, 65535,
	};
	String hpath = "/tmp/kiln_hf16_test/h16.png";
	kiln_ext_ref_helpers::write_u16_be_grayscale_png(hpath, 3, 3, samples[..]);

	// Sample the bottom-right quadrant (u: 0.5..1.0, v: 0.5..1.0) with min_y=-0.8, max_y=3.2 (span 4.0 m)
	String src =
		"chunk = heightfield(w=8, d=8, segs=1, image=\"h16.png\", min_y=-0.8, max_y=3.2, solid=false, uv_unit=true, uv_rect=(0.5, 0.5, 1.0, 1.0))\n";

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	ev.set_base_dir(dir);
	lang::EvalResult er = ev.eval(src);
	defer er.free();
	assert(er.ok, "Eval failed: %s", er.error);

	mesh::ScenePart* part = ev.scene.find_part("chunk")!!;
	// Quad corners: (0.5,0.5)=32768, (1,0.5)=49152, (0.5,1)=49152, (1,1)=65535
	double e_mid = -0.8 + (32768.0 / 65535.0) * 4.0;
	double e_3q  = -0.8 + (49152.0 / 65535.0) * 4.0;
	double e_hi  = -0.8 + (65535.0 / 65535.0) * 4.0;
	test::eq_approx(part.mesh.verts[0].y, e_mid, delta: 1e-4);
	test::eq_approx(part.mesh.verts[1].y, e_3q,  delta: 1e-4);
	test::eq_approx(part.mesh.verts[2].y, e_3q,  delta: 1e-4);
	test::eq_approx(part.mesh.verts[3].y, e_hi,  delta: 1e-4);

	// Normalized [0, 1] top UVs
	test::eq_approx((double)part.mesh.uvs[0].x, 0.0, delta: 1e-5);
	test::eq_approx((double)part.mesh.uvs[0].y, 0.0, delta: 1e-5);
	test::eq_approx((double)part.mesh.uvs[2].x, 1.0, delta: 1e-5);
	test::eq_approx((double)part.mesh.uvs[2].y, 1.0, delta: 1e-5);
}

fn void paint_vcolor_by_image_rgba_linear_subrect()
{
	String dir = "/tmp/kiln_paint_img_test";
	Path dir_p = path::new(mem, dir)!!;
	defer dir_p.free(mem);
	if (path::exists(dir_p)) (void)path::rmtree(dir_p);
	path::mkdir(dir_p, recursive: true)!!;
	defer (void)path::rmtree(dir_p);

	// 2x2 RGBA image: (0,0)=(255,0,0,0), (1,0)=(0,255,0,128), (0,1)=(0,0,255,255), (1,1)=(51,102,153,204)
	char[16] rgba = {
		255,   0,   0,   0,
		  0, 255,   0, 128,
		  0,   0, 255, 255,
		 51, 102, 153, 204,
	};
	kiln_ext_ref_helpers::write_rgba8_png("/tmp/kiln_paint_img_test/paint.png", 2, 2, rgba[..]);

	String src =
		"p = heightfield(w=4, d=4, segs=1, amp=0, solid=false)\n"
		"  | paint_vcolor(channel=\"rgba\", by=\"image\", image=\"paint.png\", uv_rect=(0, 0, 1, 1))\n";

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	ev.set_base_dir(dir);
	lang::EvalResult er = ev.eval(src);
	defer er.free();
	assert(er.ok, "Eval failed: %s", er.error);

	mesh::ScenePart* part = ev.scene.find_part("p")!!;
	assert(part.mesh.has_vcolors());
	// vert 0: (-2, -2) -> (0,0) = (1, 0, 0, 0)
	test::eq_approx((double)part.mesh.vcolors[0].x, 1.0, delta: 1e-4);
	test::eq_approx((double)part.mesh.vcolors[0].y, 0.0, delta: 1e-4);
	test::eq_approx((double)part.mesh.vcolors[0].w, 0.0, delta: 1e-4);
	// vert 1: (2, -2) -> (1,0) = (0, 1, 0, 128/255)
	test::eq_approx((double)part.mesh.vcolors[1].y, 1.0, delta: 1e-4);
	test::eq_approx((double)part.mesh.vcolors[1].w, 128.0 / 255.0, delta: 1e-4);
	// vert 3: (2, 2) -> (1,1) = linear (51,102,153,204)/255 (NO sRGB decode!)
	test::eq_approx((double)part.mesh.vcolors[3].x, 51.0 / 255.0, delta: 1e-4);
	test::eq_approx((double)part.mesh.vcolors[3].y, 102.0 / 255.0, delta: 1e-4);
	test::eq_approx((double)part.mesh.vcolors[3].z, 153.0 / 255.0, delta: 1e-4);
	test::eq_approx((double)part.mesh.vcolors[3].w, 204.0 / 255.0, delta: 1e-4);
}

fn void overlay_pack_direct_ktx2_without_bake()
{
	String dir = "/tmp/kiln_overlay_pack_test";
	Path dir_p = path::new(mem, dir)!!;
	defer dir_p.free(mem);
	if (path::exists(dir_p)) (void)path::rmtree(dir_p);
	path::mkdir(dir_p, recursive: true)!!;
	defer (void)path::rmtree(dir_p);

	char[] grass_ktx = kiln_image_ktx_import_helpers::make_two_layer_three_ktx2(
		mem, 8, 8, { 80, 140, 50, 255 }, { 128, 128, 255, 220 });
	defer alloc::free(mem, grass_ktx);
	file::save("/tmp/kiln_overlay_pack_test/ground_grass.ktx2", grass_ktx)!!;

	char[] path_ktx = kiln_image_ktx_import_helpers::make_two_layer_three_ktx2(
		mem, 8, 8, { 160, 120, 75, 255 }, { 128, 128, 255, 200 });
	defer alloc::free(mem, path_ktx);
	file::save("/tmp/kiln_overlay_pack_test/ground_path.ktx2", path_ktx)!!;

	String src =
		"material m_ground = pbr(color=\"#6b7a35\", rough=0.95, metal=0.0, double_sided=true)\n"
		"  | overlay(name=\"grass\", pack=\"ground_grass.ktx2\", uv_scale=2.0)\n"
		"  | overlay(name=\"path\",  pack=\"ground_path.ktx2\",  uv_scale=2.0, mask=\"vcolor.r\")\n"
		"chunk = heightfield(w=8, d=8, segs=4, amp=0, solid=false, uv_unit=true)\n"
		"  | paint_vcolor(channel=\"r\", by=\"constant\", value=0.5)\n"
		"  | mat(m_ground)\n";

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	ev.set_base_dir(dir);
	lang::EvalResult er = ev.eval(src);
	defer er.free();
	assert(er.ok, "Eval failed: %s", er.error);

	assert(tex::scene_has_direct_textures(&ev.scene, &ev.tex_programs), "Expected direct export for overlay(pack=...)");
	tex::BakedScene direct = tex::build_direct_scene(&ev.scene, &ev.tex_programs, {}, mem)!!;
	defer direct.free();

	String glb_path = "/tmp/kiln_overlay_pack_test/terrain.glb";
	(void)kiln::glb::export_glb(&ev.scene, glb_path, { .baked = &direct, .texture_format = KTX2_UASTC })!!;

	String jtxt = kiln_ext_ref_helpers::read_glb_json_chunk(glb_path, mem);
	defer alloc::free(mem, jtxt);
	Object* root = json::parse(mem, jtxt)!!;
	defer root.free();

	bool saw_basisu = false;
	bool saw_xform = false;
	Object* exts = root.get("extensionsUsed")!!;
	for (sz i = 0; i < exts.get_len(); i++)
	{
		String s = exts.get_at(i).s;
		if (s == "KHR_texture_basisu") saw_basisu = true;
		if (s == "KHR_texture_transform") saw_xform = true;
	}
	assert(saw_basisu && saw_xform, "Expected KHR_texture_basisu and KHR_texture_transform");

	gltf::GltfStream stream = gltf::open(glb_path)!!;
	defer stream.close();
	bool found = false;
	foreach (m : stream.gltf.materials)
	{
		if (!m.layers_ext.present) continue;
		found = true;
		// omit_albedo: base PBR material must NOT carry a baseColorTexture
		test::lt(m.baseColorTexture.source, 0);
		test::eq(m.doubleSided, true);
		test::eq(m.layers_ext.layers.len(), (sz)2);

		gltf::MaterialLayer l0 = m.layers_ext.layers[0];
		test::eq(l0.name, "grass");
		assert(l0.baseColorTexture.source >= 0 && l0.normalTexture.source >= 0);
		test::eq_approx(l0.baseColorTexture.scale.x, 2.0, delta: 1e-4);
		test::eq(l0.mask.source, gltf::LayerMaskSource.NONE);

		gltf::MaterialLayer l1 = m.layers_ext.layers[1];
		test::eq(l1.name, "path");
		assert(l1.baseColorTexture.source >= 0 && l1.normalTexture.source >= 0);
		test::eq(l1.mask.source, gltf::LayerMaskSource.VERTEX_COLOR);
		test::eq(l1.mask.channel, gltf::LayerMaskChannel.R);
	}
	assert(found, "Expected m_ground with CUSTOM_materials_layers and omit_albedo");
}

fn void heightfield_diagonal_preserves_fixed_split()
{
	String dir = "/tmp/kiln_hf_diag_test";
	Path dir_p = path::new(mem, dir)!!;
	defer dir_p.free(mem);
	if (path::exists(dir_p)) (void)path::rmtree(dir_p);
	path::mkdir(dir_p, recursive: true)!!;
	defer (void)path::rmtree(dir_p);

	// Saddle quad where Delaunay would prefer the +x-z diagonal:
	// (0,0)=0, (1,0)=1, (0,1)=1, (1,1)=0 (stored row-major 16-bit gray)
	ushort[4] samples = { 0, 65535, 65535, 0 };
	kiln_ext_ref_helpers::write_u16_be_grayscale_png("/tmp/kiln_hf_diag_test/saddle.png", 2, 2, samples[..]);

	String src =
		"m_main = heightfield(w=2, d=2, segs=1, image=\"saddle.png\", min_y=0, max_y=2, solid=false, diagonal=\"+x+z\")\n"
		"m_anti = heightfield(w=2, d=2, segs=1, image=\"saddle.png\", min_y=0, max_y=2, solid=false, diagonal=\"+x-z\")\n"
		"m_solid = heightfield(w=2, d=2, segs=2, image=\"saddle.png\", min_y=0, max_y=2, thickness=0.5, solid=true, diagonal=\"+x+z\")\n";

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	ev.set_base_dir(dir);
	lang::EvalResult er = ev.eval(src);
	defer er.free();
	assert(er.ok, "Eval failed: %s", er.error);

	mesh::ScenePart* p_main = ev.scene.find_part("m_main")!!;
	test::eq(p_main.mesh.faces.len(), (sz)2);
	mesh::TriMesh t_main = p_main.mesh.triangulate(mem);
	defer t_main.free();
	test::eq(t_main.indices.len(), (sz)6);
	// Fixed +x+z diagonal connects (-1,0,-1) to (+1,0,+1), both at y=0
	for (sz ti = 0; ti < 2; ti++)
	{
		int low_cnt = 0;
		for (sz k = 0; k < 3; k++)
		{
			if (t_main.positions[t_main.indices[ti * 3 + k]].y < 0.5f) low_cnt++;
		}
		test::eq(low_cnt, 2);
	}

	mesh::ScenePart* p_anti = ev.scene.find_part("m_anti")!!;
	test::eq(p_anti.mesh.faces.len(), (sz)2);
	mesh::TriMesh t_anti = p_anti.mesh.triangulate(mem);
	defer t_anti.free();
	test::eq(t_anti.indices.len(), (sz)6);
	// Fixed +x-z diagonal connects (-1,2,+1) to (+1,2,-1), both at y=2
	for (sz ti = 0; ti < 2; ti++)
	{
		int high_cnt = 0;
		for (sz k = 0; k < 3; k++)
		{
			if (t_anti.positions[t_anti.indices[ti * 3 + k]].y > 1.5f) high_cnt++;
		}
		test::eq(high_cnt, 2);
	}

	mesh::ScenePart* p_solid = ev.scene.find_part("m_solid")!!;
	// 2x2 cells * 2 tris on top + 4 bottom + 8 skirt = 20 faces
	test::eq(p_solid.mesh.faces.len(), (sz)20);
	mesh::MeshInvariants inv = mesh::check_invariants(&p_solid.mesh);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
}
