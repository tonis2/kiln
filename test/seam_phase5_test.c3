<*
 Phase 5 tests for SoftSeam: `COLOR_1` (`vmasks`) dual-stream vertex masks alongside
 `COLOR_0` (`TINT`), `seam_blend(attr=...)`, `op_seam_subdivide` interpolation,
 `overlay(mask="vcolor1.r", height_blend=, height_offset=, detail=, detail_strength=)`
 baking and `.glb` round-trip verification via `gltf::open`.
*>
module kiln::seam_phase5_test @test;

import std::io::file;
import std::math;
import gltf;
import kiln::glb;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;

macro float p5_srgb_ch_to_lin(float c)
{
	return c <= 0.04045f ? c / 12.92f : (float)math::pow((double)((c + 0.055f) / 1.055f), 2.4);
}

fn void test_seam_blend_auto_targets_color1_and_subdivide_preserves_both()
{
	String src =
		"ground = box(4, 0.4, 4) | move(0, -0.2, 0) | tag(\"ground\") | tint(\"#80a0c0\")\n"
		"wall = box(1, 2, 1) | move(0, 1.0, 0) | tag(\"wall\")\n"
		"apply_seams(rules=[seam_blend(between=(\"ground\", \"wall\"), channel=\"r\", reach=0.6, edge_len=0.25, blur=1)])\n";

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	lang::EvalResult er = ev.eval(src);
	defer er.free();
	assert(er.ok, "Eval failed: %s", er.error);

	PolyMesh* ground = null;
	foreach (&sp : ev.scene.parts)
	{
		if (sp.name == "ground") ground = &sp.mesh;
	}
	assert(ground != null, "Expected ground part");
	assert(ground.has_vcolors(), "Expected COLOR_0 vcolors preserved");
	assert(ground.vcolor_mode == TINT, "Expected COLOR_0 mode to remain TINT");
	assert(ground.has_vmasks(), "Expected seam_blend(attr='auto') to populate COLOR_1 vmasks");
	assert(ground.verts.len() > 8, "Expected local seam subdivision to split ground faces");

	Vec4f expected_tint = {
		p5_srgb_ch_to_lin(0.50196f),
		p5_srgb_ch_to_lin(0.62745f),
		p5_srgb_ch_to_lin(0.75294f),
		1.0f,
	};
	foreach (vc : ground.vcolors)
	{
		assert(math::abs(vc.x - expected_tint.x) < 0.03f, "COLOR_0 tint R clobbered: %f", vc.x);
		assert(math::abs(vc.y - expected_tint.y) < 0.03f, "COLOR_0 tint G clobbered: %f", vc.y);
		assert(math::abs(vc.z - expected_tint.z) < 0.03f, "COLOR_0 tint B clobbered: %f", vc.z);
	}

	float max_mask_r = 0.0f;
	foreach (vm : ground.vmasks)
	{
		if (vm.x > max_mask_r) max_mask_r = vm.x;
	}
	assert(max_mask_r > 0.25f, "Expected painted seam weight in COLOR_1 R (got %f)", max_mask_r);

	TriMesh tri = ground.triangulate(mem);
	defer tri.free();
	assert(tri.colors.len() == tri.positions.len(), "Expected COLOR_0 on triangulated mesh");
	assert(tri.masks.len() == tri.positions.len(), "Expected COLOR_1 on triangulated mesh");
}

fn void test_seam_blend_explicit_attr_modes()
{
	String src =
		"ground = box(4, 0.4, 4) | move(0, -0.2, 0) | tag(\"ground\")\n"
		"wall_a = box(0.8, 1.5, 0.8) | move(-1, 0.75, 0) | tag(\"wall_a\")\n"
		"wall_b = box(0.8, 1.5, 0.8) | move(1, 0.75, 0) | tag(\"wall_b\")\n"
		"apply_seams(rules=[\n"
		"  seam_blend(between=(\"ground\", \"wall_a\"), channel=\"g\", attr=\"COLOR_1\", reach=1.2, edge_len=0.25),\n"
		"  seam_blend(between=(\"ground\", \"wall_b\"), channel=\"b\", attr=\"COLOR_0\", reach=1.2, edge_len=0.25),\n"
		"])\n";

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	lang::EvalResult er = ev.eval(src);
	defer er.free();
	assert(er.ok, "Eval failed: %s", er.error);

	PolyMesh* ground = null;
	foreach (&sp : ev.scene.parts)
	{
		if (sp.name == "ground") ground = &sp.mesh;
	}
	assert(ground != null);
	assert(ground.has_vcolors() && ground.vcolor_mode == MASK, "Explicit COLOR_0 must populate MASK vcolors");
	assert(ground.has_vmasks(), "Explicit COLOR_1 must populate vmasks even without TINT");

	float max_g = 0.0f;
	float max_b = 0.0f;
	foreach (vm : ground.vmasks)
	{
		if (vm.y > max_g) max_g = vm.y;
	}
	foreach (vc : ground.vcolors)
	{
		if (vc.z > max_b) max_b = vc.z;
	}
	assert(max_g > 0.2f, "Expected COLOR_1 G mask > 0.2 (got %f)", max_g);
	assert(max_b > 0.2f, "Expected COLOR_0 B mask > 0.2 (got %f)", max_b);
}

fn void test_overlay_vcolor1_height_blend_and_detail_glb_roundtrip()
{
	String src =
		"material m_ground = pbr(color=\"#6a5f50\", rough=0.9, metal=0.0)\n"
		"  | overlay(\n"
		"      name=\"moss\",\n"
		"      color=\"#3f6d34\",\n"
		"      rough=0.85,\n"
		"      mask=\"vcolor1.r\",\n"
		"      height=fbm(8, 3),\n"
		"      height_blend=0.75,\n"
		"      height_offset=-0.05,\n"
		"      detail=fbm(6, 3),\n"
		"      detail_strength=0.6,\n"
		"      detail_uv_scale=0.25,\n"
		"      res=32\n"
		"    )\n"
		"ground = box(4, 0.4, 4) | move(0, -0.2, 0) | tag(\"ground\") | mat(m_ground)\n"
		"  | tint(\"#c0c0b8\")\n"
		"wall = box(1, 2, 1) | move(0, 1.0, 0) | tag(\"wall\")\n"
		"apply_seams(rules=[seam_blend(between=(\"ground\", \"wall\"), channel=\"r\", reach=0.6, edge_len=0.4)])\n";

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	lang::EvalResult er = ev.eval(src);
	defer er.free();
	assert(er.ok, "Eval failed: %s", er.error);

	tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, { .bake = { .res = 32, .disable_ao = true } }, null, mem)!!;
	defer baked.free();

	String out_glb = "/tmp/kiln_seam_phase5_test.glb";
	(void)glb::export_glb(&ev.scene, out_glb, { .baked = &baked })!!;
	defer (void)file::delete(out_glb);

	GltfStream stream = gltf::open(out_glb)!!;
	defer stream.close();

	bool found_ground = false;
	foreach (m : stream.gltf.meshes)
	{
		if (m.name != "ground") continue;
		found_ground = true;
		assert(m.primitives.len() >= 1);
		Primitive prim = m.primitives[0];
		assert(prim.attributes.has_key("COLOR_0"), "Expected COLOR_0 preserved on ground");
		assert(prim.attributes.has_key("COLOR_1"), "Expected COLOR_1 exported on ground");

		sz mat_idx = prim.attributes.get("material")!!;
		Material* mat = stream.gltf.materials.get_ref(mat_idx);
		assert(mat.has_layers(), "Expected CUSTOM_materials_layers on ground material");
		assert(mat.layers_ext.layers.len() == 1);

		MaterialLayer layer = mat.layers_ext.layers[0];
		assert(layer.name == "moss");
		assert(layer.mask.source == gltf::LayerMaskSource.VERTEX_COLOR);
		assert(layer.mask.channel == gltf::LayerMaskChannel.R);
		assert(layer.mask.attribute == "COLOR_1");
		assert(layer.heightTexture.source >= 0, "Expected heightTexture exported when height_blend > 0");
		assert(math::abs(layer.bump.distance) < 1e-5f, "Expected zero bump distance when bump_distance == 0");
		assert(math::abs(layer.height_blend - 0.75f) < 1e-4f);
		assert(math::abs(layer.height_offset - (-0.05f)) < 1e-4f);
		assert(layer.detailTexture.source >= 0, "Expected detailTexture exported");
		assert(math::abs(layer.detailTexture.scale.x - 0.25f) < 1e-4f);
		assert(math::abs(layer.detailTexture.scale.y - 0.25f) < 1e-4f);
		assert(math::abs(layer.detail_strength - 0.6f) < 1e-4f);
	}
	assert(found_ground, "Expected ground mesh in exported GLB");
}

fn void test_overlay_vcolor_shorthand_attributes()
{
	String src =
		"material m_test = pbr(color=\"#888888\", rough=0.8, metal=0.0)\n"
		"  | overlay(name=\"a\", color=\"#ffffff\", mask=\"vcolor.g\")\n"
		"  | overlay(name=\"b\", color=\"#ffffff\", mask=\"vcolor0.b\")\n"
		"  | overlay(name=\"c\", color=\"#ffffff\", mask=\"vcolor1.a\")\n"
		"p = plane(2, 2) | mat(m_test)\n";

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	lang::EvalResult er = ev.eval(src);
	defer er.free();
	assert(er.ok, "Eval failed: %s", er.error);

	mesh::MatId mid = ev.scene.parts[0].mesh.faces[0].material;
	tex::TexProgram* sh = ev.tex_programs.get_ref(mid)!!;
	assert(sh.export_layers.len() == 3);
	assert(sh.export_layers[0].mask_source == VERTEX_COLOR);
	assert(sh.export_layers[0].mask_channel == G);
	assert(sh.export_layers[0].mask_attribute == "");
	assert(sh.export_layers[1].mask_source == VERTEX_COLOR);
	assert(sh.export_layers[1].mask_channel == B);
	assert(sh.export_layers[1].mask_attribute == "COLOR_0");
	assert(sh.export_layers[2].mask_source == VERTEX_COLOR);
	assert(sh.export_layers[2].mask_channel == A);
	assert(sh.export_layers[2].mask_attribute == "COLOR_1");
}
