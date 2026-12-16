module kiln_vfx_export_preview_helpers;

import std::collections::object;
import std::encoding::json;
import std::math;
import gltf;
import image;
import kiln::lang;
import kiln::mesh;
import kiln::tex;

fn void add_baked_vfx_part(
	tex::BakedScene* baked,
	mesh::Scene* scene,
	String part_name,
	mesh::MatId mat_id,
	tex::BakedPbrTextures btex,
	Allocator alloc)
{
	mesh::ScenePart* sp = scene.find_part(part_name)!!;
	TriMesh tri = sp.mesh.triangulate(alloc);
	mesh::compute_tangents(&tri);

	tex::BakedPart bp = {
		.part_name = part_name.copy(alloc),
		.pivot = sp.mesh.pivot,
		.collider = sp.mesh.collider,
		.tri = tri,
	};
	bp.lods.init(alloc);
	bp.mat_ids.init(alloc);
	bp.textures.init(alloc);
	bp.mat_ids.push(mat_id);
	bp.textures.push(btex);

	sz slot = baked.parts.len();
	String key = bp.part_name;
	baked.parts.push(bp);
	baked.part_map[key] = slot;
}

fn ulong region_abs_diff(image::Image* img, uint x0, uint y0, uint x1, uint y1, uint panel_w, uint panel_h)
{
	sz bpp = img.bytes_per_pixel();
	ulong total = 0;
	for (uint dy = 2; dy + 2 < panel_h; dy++)
	{
		for (uint dx = 2; dx + 2 < panel_w; dx++)
		{
			sz oa = ((sz)(y0 + dy) * (sz)img.width + (sz)(x0 + dx)) * bpp;
			sz ob = ((sz)(y1 + dy) * (sz)img.width + (sz)(x1 + dx)) * bpp;
			for (sz c = 0; c < 3; c++)
			{
				int da = (int)img.pixels[oa + c];
				int db = (int)img.pixels[ob + c];
				total += (ulong)math::abs(da - db);
			}
		}
	}
	return total;
}

fn ulong image_abs_diff(image::Image* a, image::Image* b)
{
	sz n = math::min(a.pixels.len, b.pixels.len);
	ulong total = 0;
	for (sz i = 0; i < n; i++)
	{
		total += (ulong)math::abs((int)a.pixels[i] - (int)b.pixels[i]);
	}
	return total;
}

fn TexProgram compile_vfx_mat(String src, Allocator allocator)
{
	DString err;
	err.init(allocator);
	defer err.free();

	lang::Program ast = lang::parse_program(src, allocator, &err)!!;
	defer ast.free();
	lang::Stmt* stmt = ast.stmt(ast.top_stmts[0]);
	return tex::compile_tex_program(&ast, stmt.material.value, {}, allocator, &err)!!;
}

fn Object* parse_glb_bytes_json(char[] raw, Allocator allocator)
{
	assert(raw.len >= 28, "GLB bytes too short");
	assert(raw[:4] == "glTF", "Bad GLB magic");
	uint json_len = (uint)raw[12] | ((uint)raw[13] << 8) | ((uint)raw[14] << 16) | ((uint)raw[15] << 24);
	assert(raw[16:4] == "JSON", "Expected JSON chunk");
	assert((sz)20 + (sz)json_len <= raw.len, "Truncated GLB JSON chunk");
	return json::parse(allocator, (String)raw[20:(sz)json_len])!!;
}

fn bool json_arr_contains(Object* root, String key, String want)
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

fn gltf::Channel* find_pointer_channel(gltf::Animation* anim, String pointer)
{
	foreach (&ch : anim.channels)
	{
		if (ch.target.path == gltf::AnimationProperty.POINTER && ch.target.pointer == pointer)
		{
			return ch;
		}
	}
	return null;
}

fn gltf::Channel* find_node_channel(gltf::Animation* anim, uint node_idx, gltf::AnimationProperty path)
{
	foreach (&ch : anim.channels)
	{
		if (ch.target.path == path && ch.target.node == node_idx)
		{
			return ch;
		}
	}
	return null;
}

fn int find_material_index(gltf::Gltf* doc, String name)
{
	foreach (i, &m : doc.materials)
	{
		if (m.name == name) return (int)i;
	}
	return -1;
}

fn int find_node_index(gltf::Gltf* doc, String name)
{
	foreach (i, &n : doc.nodes)
	{
		if (n.name == name) return (int)i;
	}
	return -1;
}

module kiln_vfx_export_preview_test @test;

import std::collections::object;
import std::core::mem::allocators;
import std::core::test;
import std::encoding::json;
import std::io::file;
import std::math;
import std::math::quaternion;
import std::math::vector;
import gltf;
import image;
import kiln::glb;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::preview;
import kiln::server;
import kiln::tex;
import mcp;
import kiln_vfx_export_preview_helpers;

fn void test_vfx_glb_export_animations_pointers_and_extras()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		mesh::Scene scene;
		scene.init(&tracker);
		defer scene.free();

		MatId m_flame = scene.upsert_material({
			.name = "vfx_flame",
			.base_color = { 1.0f, 0.55f, 0.15f, 0.9f },
			.metallic = 0.0f,
			.roughness = 0.5f,
			.emissive = { 1.0f, 0.4f, 0.1f },
			.emissive_strength = 2.0f,
			.double_sided = true,
			.unlit = true,
		});
		MatId m_burst = scene.upsert_material({
			.name = "vfx_burst",
			.base_color = { 1.0f, 1.0f, 1.0f, 0.95f },
			.metallic = 0.0f,
			.roughness = 0.4f,
			.emissive = { 0.3f, 0.9f, 1.0f },
			.emissive_strength = 1.5f,
			.double_sided = true,
			.unlit = true,
		});

		PolyMesh cone = mesh::vfx_cone(r_bot: 0.25, r_top: 0.7, height: 1.6, twist_deg: 90.0, segs: 16, rings: 4, allocator: &tracker)!!;
		cone.set_material(m_flame);
		scene.set_part("flame_cone", cone);

		PolyMesh quad = mesh::vfx_billboard(1.0, 1.0, &tracker)!!;
		mesh::op_move(&quad, 0.0, 0.8, 0.6);
		quad.set_material(m_burst);
		scene.set_part("burst_quad", quad);

		TexProgram p_flame = kiln_vfx_export_preview_helpers::compile_vfx_mat(
			"material vfx_flame {\n"
			"    band = sin(v * 6.283185 + u * 6.283185) * 0.5 + 0.5\n"
			"    pbr(color=(1.0, 0.5, 0.15), alpha=0.25 + 0.75 * band, emissive=(1.0, 0.45, 0.1), emissive_strength=2.0 * band, double_sided=true, unlit=true)\n"
			"}\n",
			&tracker
		);
		defer p_flame.free();

		TexProgram p_burst = kiln_vfx_export_preview_helpers::compile_vfx_mat(
			"material vfx_burst {\n"
			"    r = sqrt((u - 0.5) * (u - 0.5) + (v - 0.5) * (v - 0.5))\n"
			"    rad = 0.15 + 0.25 * time\n"
			"    m = 1.0 - smoothstep(rad - 0.05, rad + 0.05, r)\n"
			"    pbr(color=(time, 0.8, 1.0 - time), alpha=m, emissive=(0.2, 0.8, 1.0), emissive_strength=1.5 * m, flipbook=(4, 4), double_sided=true, unlit=true)\n"
			"}\n",
			&tracker
		);
		defer p_burst.free();

		tex::BakedScene baked;
		baked.init(&tracker);
		defer baked.free();

		BakedPbrTextures b_flame = tex::synthesize_tileable_pbr(&p_flame, 32, { .threads = 1 }, &tracker);
		BakedPbrTextures b_burst = tex::synthesize_flipbook_pbr(&p_burst, 64, 4, 4, false, { .threads = 1 }, &tracker);
		kiln_vfx_export_preview_helpers::add_baked_vfx_part(&baked, &scene, "flame_cone", m_flame, b_flame, &tracker);
		kiln_vfx_export_preview_helpers::add_baked_vfx_part(&baked, &scene, "burst_quad", m_burst, b_burst, &tracker);

		AnimClip clip;
		clip.init(&tracker, "vfx_play", duration: 1.0f, loop: true);

		AnimChannel ch_rot;
		ch_rot.init(&tracker, NODE_ROTATION, "flame_cone", LINEAR);
		Vec4f q0 = mesh::euler_deg_to_quat({ 0.0f, 0.0f, 0.0f });
		Vec4f q1 = mesh::euler_deg_to_quat({ 0.0f, 90.0f, 0.0f });
		Vec4f q2 = mesh::euler_deg_to_quat({ 0.0f, 180.0f, 0.0f });
		ch_rot.add_key(0.0f, { q0.x, q0.y, q0.z, q0.w });
		ch_rot.add_key(0.5f, { q1.x, q1.y, q1.z, q1.w });
		ch_rot.add_key(1.0f, { q2.x, q2.y, q2.z, q2.w });
		clip.add_channel(ch_rot);

		AnimChannel ch_scale;
		ch_scale.init(&tracker, NODE_SCALE, "burst_quad", LINEAR);
		ch_scale.add_key(0.0f, { 0.5f, 0.5f, 0.5f, 0.0f });
		ch_scale.add_key(1.0f, { 1.4f, 1.4f, 1.4f, 0.0f });
		clip.add_channel(ch_scale);

		AnimChannel ch_uv_off;
		ch_uv_off.init(&tracker, MAT_UV_OFFSET, "vfx_flame", LINEAR);
		ch_uv_off.add_key(0.0f, { 0.0f, 0.0f, 0.0f, 0.0f });
		ch_uv_off.add_key(1.0f, { 0.0f, 1.5f, 0.0f, 0.0f });
		clip.add_channel(ch_uv_off);

		AnimChannel ch_uv_rot;
		ch_uv_rot.init(&tracker, MAT_UV_ROTATION, "vfx_flame", LINEAR);
		ch_uv_rot.add_key(0.0f, { 0.0f, 0.0f, 0.0f, 0.0f });
		ch_uv_rot.add_key(1.0f, { 0.75f, 0.0f, 0.0f, 0.0f });
		clip.add_channel(ch_uv_rot);

		AnimChannel ch_uv_scl;
		ch_uv_scl.init(&tracker, MAT_UV_SCALE, "vfx_flame", LINEAR);
		ch_uv_scl.add_key(0.0f, { 1.0f, 1.0f, 0.0f, 0.0f });
		ch_uv_scl.add_key(1.0f, { 2.0f, 0.5f, 0.0f, 0.0f });
		clip.add_channel(ch_uv_scl);

		AnimChannel ch_alpha;
		ch_alpha.init(&tracker, MAT_ALPHA, "vfx_flame", LINEAR);
		ch_alpha.add_key(0.0f, { 1.0f, 0.0f, 0.0f, 0.0f });
		ch_alpha.add_key(1.0f, { 0.25f, 0.0f, 0.0f, 0.0f });
		clip.add_channel(ch_alpha);

		AnimChannel ch_estr;
		ch_estr.init(&tracker, MAT_EMISSIVE_STRENGTH, "vfx_flame", LINEAR);
		ch_estr.add_key(0.0f, { 1.5f, 0.0f, 0.0f, 0.0f });
		ch_estr.add_key(1.0f, { 4.5f, 0.0f, 0.0f, 0.0f });
		clip.add_channel(ch_estr);

		AnimChannel ch_fb;
		ch_fb.init(&tracker, MAT_UV_OFFSET, "vfx_burst", STEP);
		ch_fb.add_key(0.0f, { 0.0f, 0.0f, 0.0f, 0.0f });
		ch_fb.add_key(0.5f, { 0.25f, 0.0f, 0.0f, 0.0f });
		clip.add_channel(ch_fb);

		scene.add_animation(clip);

		String out_path = "/tmp/kiln_test_vfx_anim.glb";
		defer (void)file::delete(out_path);

		GlbExportStats stats = glb::export_glb(&scene, out_path, {
			.baked = &baked,
		})!!;
		test::eq(stats.animations, (sz)1);

		char[] glb_bytes = file::load(&tracker, out_path)!!;
		defer alloc::free(&tracker, glb_bytes);

		Object* doc_json = kiln_vfx_export_preview_helpers::parse_glb_bytes_json(glb_bytes, &tracker);
		defer doc_json.free();

		assert(kiln_vfx_export_preview_helpers::json_arr_contains(doc_json, "extensionsUsed", gltf::ANIMATION_POINTER_EXTENSION),
			"extensionsUsed must include KHR_animation_pointer");
		assert(kiln_vfx_export_preview_helpers::json_arr_contains(doc_json, "extensionsUsed", gltf::TEXTURE_TRANSFORM_EXTENSION),
			"extensionsUsed must include KHR_texture_transform");
		assert(kiln_vfx_export_preview_helpers::json_arr_contains(doc_json, "extensionsUsed", gltf::EMISSIVE_STRENGTH_EXTENSION),
			"extensionsUsed must include KHR_materials_emissive_strength");

		GltfStream stream = gltf::open_bytes(glb_bytes, "vfx.glb", &tracker)!!;
		defer stream.close();
		stream.load_all_buffers()!!;

		int flame_mat_idx = kiln_vfx_export_preview_helpers::find_material_index(&stream.gltf, "flame_cone_vfx_flame");
		int burst_mat_idx = kiln_vfx_export_preview_helpers::find_material_index(&stream.gltf, "burst_quad_vfx_burst");
		int cone_node_idx = kiln_vfx_export_preview_helpers::find_node_index(&stream.gltf, "flame_cone");
		int quad_node_idx = kiln_vfx_export_preview_helpers::find_node_index(&stream.gltf, "burst_quad");
		test::ge(flame_mat_idx, 0);
		test::ge(burst_mat_idx, 0);
		test::ge(cone_node_idx, 0);
		test::ge(quad_node_idx, 0);

		test::eq(stream.gltf.materials[flame_mat_idx].alphaMode, gltf::AlphaMode.BLEND);
		test::eq(stream.gltf.materials[flame_mat_idx].emissiveStrength, 2.0f);

		test::eq(stream.gltf.animations.len(), (sz)1);
		gltf::Animation* anim = &stream.gltf.animations[0];
		test::eq(anim.name, "vfx_play");

		gltf::Channel* c_rot = kiln_vfx_export_preview_helpers::find_node_channel(anim, (uint)cone_node_idx, ROTATION);
		gltf::Channel* c_scl = kiln_vfx_export_preview_helpers::find_node_channel(anim, (uint)quad_node_idx, SCALE);
		assert(c_rot != null, "Missing flame_cone ROTATION channel");
		assert(c_scl != null, "Missing burst_quad SCALE channel");
		test::eq(anim.samplers[c_rot.sampler].interpolation, gltf::Interpolation.LINEAR);
		gltf::Accessor scl_out = stream.gltf.accessors[anim.samplers[c_scl.sampler].output];
		Vec3 s0 = stream.@cast_buffer(scl_out, 0, Vec3);
		Vec3 s1 = stream.@cast_buffer(scl_out, 1, Vec3);
		test::eq_approx(s0.x, 0.5f, delta: 1e-5f);
		test::eq_approx(s1.x, 1.4f, delta: 1e-5f);

		@pool()
		{
			String p_base_off = string::tformat("/materials/%d/pbrMetallicRoughness/baseColorTexture/extensions/KHR_texture_transform/offset", flame_mat_idx);
			String p_em_off = string::tformat("/materials/%d/emissiveTexture/extensions/KHR_texture_transform/offset", flame_mat_idx);
			String p_norm_off = string::tformat("/materials/%d/normalTexture/extensions/KHR_texture_transform/offset", flame_mat_idx);
			String p_orm_off = string::tformat("/materials/%d/pbrMetallicRoughness/metallicRoughnessTexture/extensions/KHR_texture_transform/offset", flame_mat_idx);
			String p_occ_off = string::tformat("/materials/%d/occlusionTexture/extensions/KHR_texture_transform/offset", flame_mat_idx);
			String p_base_rot = string::tformat("/materials/%d/pbrMetallicRoughness/baseColorTexture/extensions/KHR_texture_transform/rotation", flame_mat_idx);
			String p_base_scl = string::tformat("/materials/%d/pbrMetallicRoughness/baseColorTexture/extensions/KHR_texture_transform/scale", flame_mat_idx);
			String p_alpha = string::tformat("/materials/%d/pbrMetallicRoughness/baseColorFactor", flame_mat_idx);
			String p_estr = string::tformat("/materials/%d/extensions/KHR_materials_emissive_strength/emissiveStrength", flame_mat_idx);
			String p_fb_off = string::tformat("/materials/%d/pbrMetallicRoughness/baseColorTexture/extensions/KHR_texture_transform/offset", burst_mat_idx);

			gltf::Channel* cp_base = kiln_vfx_export_preview_helpers::find_pointer_channel(anim, p_base_off);
			gltf::Channel* cp_em = kiln_vfx_export_preview_helpers::find_pointer_channel(anim, p_em_off);
			gltf::Channel* cp_norm = kiln_vfx_export_preview_helpers::find_pointer_channel(anim, p_norm_off);
			gltf::Channel* cp_orm = kiln_vfx_export_preview_helpers::find_pointer_channel(anim, p_orm_off);
			gltf::Channel* cp_occ = kiln_vfx_export_preview_helpers::find_pointer_channel(anim, p_occ_off);
			assert(cp_base != null && cp_em != null && cp_norm != null && cp_orm != null && cp_occ != null,
				"All active texture slots must emit KHR_animation_pointer UV offset channels");
			// All slots of one channel reuse the exact same sampler index.
			test::eq(cp_em.sampler, cp_base.sampler);
			test::eq(cp_norm.sampler, cp_base.sampler);
			test::eq(cp_orm.sampler, cp_base.sampler);
			test::eq(cp_occ.sampler, cp_base.sampler);

			gltf::Accessor off_out = stream.gltf.accessors[anim.samplers[cp_base.sampler].output];
			Vec2 uv1 = stream.@cast_buffer(off_out, 1, Vec2);
			test::eq_approx(uv1.y, 1.5f, delta: 1e-5f);

			gltf::Channel* cp_rot = kiln_vfx_export_preview_helpers::find_pointer_channel(anim, p_base_rot);
			assert(cp_rot != null, "Missing UV rotation pointer channel");
			gltf::Accessor rot_out = stream.gltf.accessors[anim.samplers[cp_rot.sampler].output];
			test::eq_approx(stream.@cast_buffer(rot_out, 1, float), 0.75f, delta: 1e-5f);

			gltf::Channel* cp_uv_scl = kiln_vfx_export_preview_helpers::find_pointer_channel(anim, p_base_scl);
			assert(cp_uv_scl != null, "Missing UV scale pointer channel");
			gltf::Accessor uv_scl_out = stream.gltf.accessors[anim.samplers[cp_uv_scl.sampler].output];
			Vec2 us1 = stream.@cast_buffer(uv_scl_out, 1, Vec2);
			test::eq_approx(us1.x, 2.0f, delta: 1e-5f);
			test::eq_approx(us1.y, 0.5f, delta: 1e-5f);

			gltf::Channel* cp_a = kiln_vfx_export_preview_helpers::find_pointer_channel(anim, p_alpha);
			assert(cp_a != null, "Missing MAT_ALPHA baseColorFactor pointer channel");
			gltf::Accessor a_out = stream.gltf.accessors[anim.samplers[cp_a.sampler].output];
			Vec4 c0 = stream.@cast_buffer(a_out, 0, Vec4);
			Vec4 c1 = stream.@cast_buffer(a_out, 1, Vec4);
			test::eq_approx(c0.w, 1.0f, delta: 1e-5f);
			test::eq_approx(c1.w, 0.25f, delta: 1e-5f);

			gltf::Channel* cp_es = kiln_vfx_export_preview_helpers::find_pointer_channel(anim, p_estr);
			assert(cp_es != null, "Missing MAT_EMISSIVE_STRENGTH pointer channel");
			gltf::Accessor es_out = stream.gltf.accessors[anim.samplers[cp_es.sampler].output];
			test::eq_approx(stream.@cast_buffer(es_out, 0, float), 1.5f, delta: 1e-5f);
			test::eq_approx(stream.@cast_buffer(es_out, 1, float), 4.5f, delta: 1e-5f);

			gltf::Channel* cp_fb = kiln_vfx_export_preview_helpers::find_pointer_channel(anim, p_fb_off);
			assert(cp_fb != null, "Missing STEP flipbook UV offset pointer channel");
			test::eq(anim.samplers[cp_fb.sampler].interpolation, gltf::Interpolation.STEP);
			gltf::Accessor fb_out = stream.gltf.accessors[anim.samplers[cp_fb.sampler].output];
			test::eq_approx(stream.@cast_buffer(fb_out, 1, Vec2).x, 0.25f, delta: 1e-5f);

			// Verify every exported pointer resolves cleanly inside the glTF document.
			foreach (&ch : anim.channels)
			{
				if (ch.target.path == gltf::AnimationProperty.POINTER)
				{
					gltf::PointerTarget pt = stream.gltf.resolve_pointer(ch.target.pointer);
					defer pt.free();
					assert(pt.category == gltf::PointerCategory.MATERIAL || pt.category == gltf::PointerCategory.TEXTURE_TRANSFORM,
						"Pointer must resolve cleanly as MATERIAL or TEXTURE_TRANSFORM");
				}
			}
		};

		// Root `extras.kiln_vfx` metadata check.
		assert(stream.gltf.extras_json.len > 0, "Missing root extras_json");
		Object* extras_obj = json::parse(&tracker, stream.gltf.extras_json)!!;
		defer extras_obj.free();
		Object* vfx_obj = extras_obj.get("kiln_vfx")!!;

		Object* clips = vfx_obj.get("clips")!!;
		test::eq(clips.get_len(), (sz)1);
		Object* c0_obj = clips.get_at(0);
		test::eq(c0_obj.get_string("name")!!, "vfx_play");
		test::eq_approx(c0_obj.get_float("duration")!!, 1.0, delta: 1e-5);
		test::eq(c0_obj.get_bool("loop")!!, true);
		test::eq(c0_obj.get_int("channels")!!, 8);

		Object* fbs = vfx_obj.get("flipbooks")!!;
		test::eq(fbs.get_len(), (sz)1);
		Object* fb0 = fbs.get_at(0);
		test::eq(fb0.get_string("material")!!, "burst_quad_vfx_burst");
		test::eq(fb0.get_int("cols")!!, 4);
		test::eq(fb0.get_int("rows")!!, 4);
		test::eq(fb0.get_bool("loop")!!, false);
	};

	test::eq(tracker.allocated(), (sz)0);
}

fn void test_vfx_flat_anim_force_emissive_and_merge_skip()
{
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId glow = scene.upsert_material({
		.name = "pulse_mat",
		.base_color = { 0.8f, 0.2f, 0.1f, 1.0f },
		.roughness = 0.7f,
		.emissive = { 0.8f, 0.4f, 0.1f },
		.emissive_strength = 0.5f,
	});

	PolyMesh p_a = mesh::vfx_cone(0.2, 0.5, 1.0, 0.0, 12, 2, mem)!!;
	p_a.set_material(glow);
	scene.set_part("a", p_a);

	PolyMesh p_b = mesh::vfx_billboard(0.8, 0.8, mem)!!;
	mesh::op_move(&p_b, 1.5, 0.4, 0.0);
	p_b.set_material(glow);
	scene.set_part("b", p_b);

	AnimClip clip;
	clip.init(mem, "pulse", duration: 2.0f, loop: false);

	AnimChannel ch_pos;
	ch_pos.init(mem, NODE_TRANSLATION, "a", LINEAR);
	ch_pos.add_key(0.0f, { 0.0f, 0.0f, 0.0f, 0.0f });
	ch_pos.add_key(2.0f, { 0.0f, 1.0f, 0.0f, 0.0f });
	clip.add_channel(ch_pos);

	AnimChannel ch_estr;
	ch_estr.init(mem, MAT_EMISSIVE_STRENGTH, "pulse_mat", LINEAR);
	ch_estr.add_key(0.0f, { 0.5f, 0.0f, 0.0f, 0.0f });
	ch_estr.add_key(2.0f, { 3.0f, 0.0f, 0.0f, 0.0f });
	clip.add_channel(ch_estr);

	AnimChannel ch_alpha;
	ch_alpha.init(mem, MAT_ALPHA, "pulse_mat", LINEAR);
	ch_alpha.add_key(0.0f, { 1.0f, 0.0f, 0.0f, 0.0f });
	ch_alpha.add_key(2.0f, { 0.1f, 0.0f, 0.0f, 0.0f });
	clip.add_channel(ch_alpha);

	AnimChannel ch_em_col;
	ch_em_col.init(mem, MAT_EMISSIVE_COLOR, "pulse_mat", LINEAR);
	ch_em_col.add_key(0.0f, { 1.0f, 0.5f, 0.0f, 0.0f });
	ch_em_col.add_key(2.0f, { 0.0f, 0.5f, 1.0f, 0.0f });
	clip.add_channel(ch_em_col);

	scene.add_animation(clip);

	// 1. Even with base emissive_strength=0.5 <= 1.0, KHR_materials_emissive_strength must be emitted!
	String path_flat = "/tmp/kiln_test_vfx_flat.glb";
	defer (void)file::delete(path_flat);
	GlbExportStats st = glb::export_glb(&scene, path_flat, { .batch_flat = true })!!;
	test::eq(st.animations, (sz)1);

	char[] raw_flat = file::load(mem, path_flat)!!;
	defer alloc::free(mem, raw_flat);
	Object* json_flat = kiln_vfx_export_preview_helpers::parse_glb_bytes_json(raw_flat, mem);
	defer json_flat.free();
	assert(kiln_vfx_export_preview_helpers::json_arr_contains(json_flat, "extensionsUsed", gltf::EMISSIVE_STRENGTH_EXTENSION),
		"Force-emitted emissiveStrength must appear when emissive_strength <= 1.0");
	assert(kiln_vfx_export_preview_helpers::json_arr_contains(json_flat, "extensionsUsed", gltf::ANIMATION_POINTER_EXTENSION),
		"Flat animation must declare KHR_animation_pointer");

	GltfStream s_flat = gltf::open_bytes(raw_flat, "flat.glb", mem)!!;
	defer s_flat.close();
	s_flat.load_all_buffers()!!;
	test::eq(s_flat.gltf.materials[0].alphaMode, gltf::AlphaMode.BLEND);
	test::eq_approx(s_flat.gltf.materials[0].emissiveStrength, 0.5f, delta: 1e-4f);

	// Verify MAT_ALPHA keeps linear RGB matching baseColorFactor while varying alpha.
	gltf::Channel* ch_a = kiln_vfx_export_preview_helpers::find_pointer_channel(
		&s_flat.gltf.animations[0],
		"/materials/0/pbrMetallicRoughness/baseColorFactor"
	);
	assert(ch_a != null, "Expected /materials/0/pbrMetallicRoughness/baseColorFactor channel");
	gltf::Accessor a_acc = s_flat.gltf.accessors[s_flat.gltf.animations[0].samplers[ch_a.sampler].output];
	Vec4 k0 = s_flat.@cast_buffer(a_acc, 0, Vec4);
	Vec4 k1 = s_flat.@cast_buffer(a_acc, 1, Vec4);
	test::eq_approx(k0.x, kmath::srgb_to_linear(0.8f), delta: 1e-5f);
	test::eq_approx(k0.w, 1.0f, delta: 1e-5f);
	test::eq_approx(k1.w, 0.1f, delta: 1e-5f);

	// Verify MAT_EMISSIVE_COLOR converts display sRGB keys to linear RGB.
	gltf::Channel* ch_ec = kiln_vfx_export_preview_helpers::find_pointer_channel(
		&s_flat.gltf.animations[0],
		"/materials/0/emissiveFactor"
	);
	assert(ch_ec != null, "Expected /materials/0/emissiveFactor channel");
	gltf::Accessor ec_acc = s_flat.gltf.accessors[s_flat.gltf.animations[0].samplers[ch_ec.sampler].output];
	Vec3 e0 = s_flat.@cast_buffer(ec_acc, 0, Vec3);
	Vec3 e1 = s_flat.@cast_buffer(ec_acc, 1, Vec3);
	test::eq_approx(e0.y, kmath::srgb_to_linear(0.5f), delta: 1e-5f);
	test::eq_approx(e1.z, 1.0f, delta: 1e-5f);

	// 2. With merge_all = true, missing node channel ("a") skips cleanly while material channels still emit.
	String path_merge = "/tmp/kiln_test_vfx_merge.glb";
	defer (void)file::delete(path_merge);
	GlbExportStats st_m = glb::export_glb(&scene, path_merge, { .merge_all = true })!!;
	test::eq(st_m.animations, (sz)1);

	GltfStream s_merge = gltf::open(path_merge)!!;
	defer s_merge.close();
	test::eq(s_merge.gltf.nodes.len(), (sz)1);
	test::eq(s_merge.gltf.animations.len(), (sz)1);
	// Only the 3 material channels remain; the missing "a" node channel skipped safely.
	test::eq(s_merge.gltf.animations[0].channels.len(), (sz)3);
}

fn void test_vfx_preview_alpha_blend_time_scrub_and_strip()
{
	test::eq(preview::parse_view("strip")!!, PreviewView.STRIP);
	test::eq(preview::parse_view("STRIP")!!, PreviewView.STRIP);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		mesh::Scene scene;
		scene.init(&tracker);
		defer scene.free();

		MatId m_wall = scene.upsert_material({
			.name = "wall_blue",
			.base_color = { 0.12f, 0.30f, 0.92f, 1.0f },
			.unlit = true,
		});
		MatId m_veil = scene.upsert_material({
			.name = "veil_glow",
			.base_color = { 1.0f, 0.45f, 0.08f, 0.45f },
			.emissive = { 1.0f, 0.45f, 0.08f },
			.emissive_strength = 3.5f,
			.double_sided = true,
			.unlit = true,
		});

		// Opaque blue backdrop at z = 0, semi-transparent unlit+emissive veil in front at z = +0.5.
		PolyMesh wall = mesh::vfx_billboard(2.0, 2.0, &tracker)!!;
		wall.set_material(m_wall);
		scene.set_part("wall", wall);

		PolyMesh veil = mesh::vfx_billboard(1.0, 1.0, &tracker)!!;
		mesh::op_move(&veil, 0.0, 0.0, 0.5);
		veil.set_material(m_veil);
		scene.set_part("veil", veil);

		AnimClip clip;
		clip.init(&tracker, "veil_anim", duration: 1.0f, loop: false);

		AnimChannel ch_move;
		ch_move.init(&tracker, NODE_TRANSLATION, "veil", LINEAR);
		ch_move.add_key(0.0f, { -0.45f, 0.0f, 0.5f, 0.0f });
		ch_move.add_key(1.0f, {  0.45f, 0.0f, 0.5f, 0.0f });
		clip.add_channel(ch_move);

		AnimChannel ch_alpha;
		ch_alpha.init(&tracker, MAT_ALPHA, "veil_glow", LINEAR);
		ch_alpha.add_key(0.0f, { 0.85f, 0.0f, 0.0f, 0.0f });
		ch_alpha.add_key(1.0f, { 0.25f, 0.0f, 0.0f, 0.0f });
		clip.add_channel(ch_alpha);

		scene.add_animation(clip);

		// 1. Static FRONT render verifies alpha blending & unlit+emissive boost over blue backdrop.
		image::Image blended = preview::render_scene_image(&scene, {
			.view = FRONT,
			.width = 128,
			.height = 128,
		}, &tracker)!!;
		defer blended.free();

		sz bpp = blended.bytes_per_pixel();
		sz ctr = ((sz)64 * (sz)128 + (sz)64) * bpp;
		uint ctr_r = (uint)blended.pixels[ctr + 0];
		uint ctr_b = (uint)blended.pixels[ctr + 2];
		// Center sees bright orange/warm veil blended over blue background (both R and B non-trivial!).
		test::gt(ctr_r, 140u);
		test::gt(ctr_b, 80u);
		// Upper-left of wall outside the 1x1 veil shows pure opaque unlit blue (~31, ~76, ~235).
		sz corner = ((sz)34 * (sz)128 + (sz)34) * bpp;
		test::lt((uint)blended.pixels[corner + 0], 50u);
		test::gt((uint)blended.pixels[corner + 2], 200u);

		// 2. Time scrubbing (`--time 0.0` vs `--time 1.0`) shifts veil & fades alpha.
		image::Image img_t0 = preview::render_scene_image(&scene, {
			.view = FRONT,
			.width = 128,
			.height = 128,
			.has_anim_time = true,
			.anim_time = 0.0,
		}, &tracker)!!;
		defer img_t0.free();

		image::Image img_t1 = preview::render_scene_image(&scene, {
			.view = FRONT,
			.width = 128,
			.height = 128,
			.has_anim_time = true,
			.anim_time = 1.0,
		}, &tracker)!!;
		defer img_t1.free();
		test::gt(kiln_vfx_export_preview_helpers::image_abs_diff(&img_t0, &img_t1), (ulong)20000);

		// 3. Filmstrip (`--view strip --anim-frames 4`) builds 2x2 grid with differing panels & consistent framing.
		image::Image strip = preview::render_scene_image(&scene, {
			.view = STRIP,
			.width = 256,
			.height = 256,
			.anim_frames = 4,
		}, &tracker)!!;
		defer strip.free();
		test::eq(strip.width, 256u);
		test::eq(strip.height, 256u);

		// Panel 0 (top-left) vs Panel 1 (top-right) vs Panel 2 (bottom-left) vs Panel 3 (bottom-right).
		test::gt(kiln_vfx_export_preview_helpers::region_abs_diff(&strip, 0, 0, 128, 0, 127, 127), (ulong)15000);
		test::gt(kiln_vfx_export_preview_helpers::region_abs_diff(&strip, 0, 0, 0, 128, 127, 127), (ulong)30000);
		test::gt(kiln_vfx_export_preview_helpers::region_abs_diff(&strip, 0, 128, 128, 128, 127, 127), (ulong)15000);

		// 4. Baked VFX cone + billboard with ONLY `MAT_UV_OFFSET` scrolling + alpha blending differs across strip frames.
		TexProgram p_scroll = kiln_vfx_export_preview_helpers::compile_vfx_mat(
			"material scroll_vfx {\n"
			"    band = sin(u * 6.283185 + v * 6.283185) * 0.5 + 0.5\n"
			"    pbr(color=(band, 0.25, 1.0 - band), alpha=0.35 + 0.65 * band, emissive=(band, 0.4, 1.0 - band), emissive_strength=1.8, double_sided=true, unlit=true)\n"
			"}\n",
			&tracker
		);
		defer p_scroll.free();

		mesh::Scene uv_scene;
		uv_scene.init(&tracker);
		defer uv_scene.free();

		MatId m_scroll = uv_scene.upsert_material({
			.name = "scroll_vfx",
			.base_color = { 1, 1, 1, 1 },
			.double_sided = true,
			.unlit = true,
		});
		PolyMesh bwall = mesh::vfx_billboard(2.0, 2.0, &tracker)!!;
		bwall.set_material(uv_scene.upsert_material({ .name = "bg", .base_color = { 0.1f, 0.1f, 0.15f, 1.0f }, .unlit = true }));
		uv_scene.set_part("bg_wall", bwall);

		PolyMesh fcone = mesh::vfx_cone(0.3, 0.7, 1.4, 45.0, 16, 4, &tracker)!!;
		mesh::op_move(&fcone, 0.0, -0.7, 0.5);
		fcone.set_material(m_scroll);
		uv_scene.set_part("flame", fcone);

		tex::BakedScene uv_baked;
		uv_baked.init(&tracker);
		defer uv_baked.free();
		BakedPbrTextures b_scroll = tex::synthesize_tileable_pbr(&p_scroll, 32, { .threads = 1 }, &tracker);
		kiln_vfx_export_preview_helpers::add_baked_vfx_part(&uv_baked, &uv_scene, "flame", m_scroll, b_scroll, &tracker);

		AnimClip uv_clip;
		uv_clip.init(&tracker, "uv_scroll", duration: 1.0f, loop: true);
		AnimChannel ch_uv;
		ch_uv.init(&tracker, MAT_UV_OFFSET, "scroll_vfx", LINEAR);
		ch_uv.add_key(0.0f, { 0.0f, 0.0f, 0.0f, 0.0f });
		ch_uv.add_key(1.0f, { 0.5f, 0.5f, 0.0f, 0.0f });
		uv_clip.add_channel(ch_uv);
		uv_scene.add_animation(uv_clip);

		image::Image uv_strip = preview::render_scene_image(&uv_scene, {
			.view = STRIP,
			.width = 256,
			.height = 256,
			.baked = &uv_baked,
			.anim_frames = 4,
		}, &tracker)!!;
		defer uv_strip.free();
		test::gt(kiln_vfx_export_preview_helpers::region_abs_diff(&uv_strip, 0, 0, 128, 0, 127, 127), (ulong)5000);
		test::gt(kiln_vfx_export_preview_helpers::region_abs_diff(&uv_strip, 0, 0, 0, 128, 127, 127), (ulong)5000);
		test::gt(kiln_vfx_export_preview_helpers::region_abs_diff(&uv_strip, 0, 128, 128, 128, 127, 127), (ulong)5000);

		// 5. Odd `anim_frames = 5` (3x2 grid with empty bottom-right cell) and default `anim_frames = 0` (4x2).
		image::Image odd_strip = preview::render_scene_image(&uv_scene, {
			.view = STRIP,
			.width = 240,
			.height = 160,
			.baked = &uv_baked,
			.anim_frames = 5,
		}, &tracker)!!;
		defer odd_strip.free();
		test::eq(odd_strip.width, 240u);
		test::eq(odd_strip.height, 160u);

		image::Image def_strip = preview::render_scene_image(&uv_scene, {
			.view = STRIP,
			.width = 320,
			.height = 160,
			.baked = &uv_baked,
		}, &tracker)!!;
		defer def_strip.free();
		test::eq(def_strip.width, 320u);
		test::eq(def_strip.height, 160u);
	};

	test::eq(tracker.allocated(), (sz)0);
}

fn void test_mcp_inspect_animations_eval_and_export_strip()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	server::ServerHost host;
	host.init(&ev);
	mcp::Server srv = server::new_mcp_server(&host);

	String req_eval =
		`{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"material m = pbr(color=\"#ff661a\", unlit=true)\ncone = box(0.6, 1.2, 0.6) | ground() | mat(m)",`
		`"preview":false}}}`;
	String resp_eval_s = srv.handle_message(req_eval);
	defer alloc::free(mem, resp_eval_s);
	Object* eval_rpc = json::parse(mem, resp_eval_s)!!;
	defer eval_rpc.free();
	Object* eval_obj = json::parse(mem, eval_rpc.get("result")!!.get("content")!!.get_at(0).get_string("text")!!)!!;
	defer eval_obj.free();
	test::eq(eval_obj.get_bool("ok")!!, true);

	// Attach animation clip to verify `inspect` animations count and MCP `strip`/`anim_time` rendering.
	AnimClip clip;
	clip.init(mem, "mcp_spin", duration: 1.0f, loop: true);
	AnimChannel ch;
	ch.init(mem, NODE_ROTATION, "cone", LINEAR);
	Vec4f q0 = mesh::euler_deg_to_quat({ 0, 0, 0 });
	Vec4f q1 = mesh::euler_deg_to_quat({ 0, 90, 0 });
	ch.add_key(0.0f, { q0.x, q0.y, q0.z, q0.w });
	ch.add_key(1.0f, { q1.x, q1.y, q1.z, q1.w });
	clip.add_channel(ch);
	ev.scene.add_animation(clip);

	String req_insp = `{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"inspect","arguments":{}}}`;
	String resp_insp_s = srv.handle_message(req_insp);
	defer alloc::free(mem, resp_insp_s);
	Object* insp_rpc = json::parse(mem, resp_insp_s)!!;
	defer insp_rpc.free();
	String insp_txt = insp_rpc.get("result")!!.get("content")!!.get_at(0).get_string("text")!!;
	Object* insp_obj = json::parse(mem, insp_txt)!!;
	defer insp_obj.free();
	test::eq(insp_obj.get("summary")!!.get_int("animations")!!, 1);

	String req_strip =
		`{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"eval","arguments":{`
		`"code":"box_ok = true","view":"strip","anim_frames":4,"width":160,"height":160}}}`;
	String resp_strip_s = srv.handle_message(req_strip);
	defer alloc::free(mem, resp_strip_s);
	Object* strip_rpc = json::parse(mem, resp_strip_s)!!;
	defer strip_rpc.free();
	Object* content = strip_rpc.get("result")!!.get("content")!!;
	test::eq(content.get_len(), (sz)2);
	test::eq(content.get_at(1).get_string("mimeType")!!, "image/png");

	String out_glb = "/tmp/kiln_mcp_vfx_export.glb";
	String out_png = "/tmp/kiln_mcp_vfx_strip.png";
	defer (void)file::delete(out_glb);
	defer (void)file::delete(out_png);
	String req_exp = string::tformat(
		`{"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"export","arguments":{`
		`"path":"%s","preview_path":"%s","view":"strip","anim_frames":4}}}`,
		out_glb,
		out_png
	);
	String resp_exp_s = srv.handle_message(req_exp);
	defer alloc::free(mem, resp_exp_s);
	Object* exp_rpc = json::parse(mem, resp_exp_s)!!;
	defer exp_rpc.free();
	String exp_txt = exp_rpc.get("result")!!.get("content")!!.get_at(0).get_string("text")!!;
	Object* exp_obj = json::parse(mem, exp_txt)!!;
	defer exp_obj.free();
	test::eq(exp_obj.get_bool("ok")!!, true);
	test::eq(exp_obj.get_int("animations")!!, 1);
	assert(file::exists(out_glb), "Exported GLB missing");
	assert(file::exists(out_png), "Exported strip PNG missing");
}
