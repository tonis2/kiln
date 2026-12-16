module kiln_vfx_dsl_test_helpers;

import std::core::test;
import std::math;
import kiln::mesh;

fn void assert_valid_vfx_part(PolyMesh* m)
{
	test::gt(m.verts.len(), (sz)0);
	test::gt(m.faces.len(), (sz)0);
	test::eq(m.uvs.len(), m.face_verts.len());

	MeshInvariants inv = mesh::check_invariants(m);
	test::eq(inv.nan_verts, 0);
	test::eq(inv.degenerate_faces, 0);
	test::eq(inv.non_manifold_edges, 0);
	test::eq(inv.consistent_winding, true);

	float min_u = float::max;
	float max_u = -float::max;
	float min_v = float::max;
	float max_v = -float::max;
	foreach (uv : m.uvs)
	{
		test::eq(math::is_finite(uv.x) && math::is_finite(uv.y), true);
		test::ge(uv.x, -1e-6f);
		test::le(uv.x, 1.0f + 1e-6f);
		test::ge(uv.y, -1e-6f);
		test::le(uv.y, 1.0f + 1e-6f);
		if (uv.x < min_u) min_u = uv.x;
		if (uv.x > max_u) max_u = uv.x;
		if (uv.y < min_v) min_v = uv.y;
		if (uv.y > max_v) max_v = uv.y;
	}
	test::eq_approx(min_u, 0.0f, delta: 1e-5f);
	test::eq_approx(max_u, 1.0f, delta: 1e-5f);
	test::eq_approx(min_v, 0.0f, delta: 1e-5f);
	test::eq_approx(max_v, 1.0f, delta: 1e-5f);
}

module kiln_vfx_dsl_test @test;

import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;
import kiln_vfx_dsl_test_helpers;

fn void test_vfx_mesh_builtins_and_aliases()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"rib = vfx_ribbon([(0, 0, 0), (0.4, 0.3, 0.8), (0.0, 0.8, 1.6)], width=0.25, twist=90.0, taper=0.5, segs=12)\n"
			"sl  = vfx_slash(r=1.2, arc_deg=140.0, width=0.35, tilt_deg=25.0, taper=0.8, segs=20)\n"
			"cn  = vfx_cone(r_bot=0.2, r_top=0.8, height=1.6, twist_deg=180.0, segs=24, rings=6)\n"
			"rng = vfx_ring(r_inner=0.3, r_outer=1.1, dome_h=0.12, segs=24, radial_rings=3)\n"
			"dm  = vfx_dome(radius=0.9, height_frac=0.5, segs=20, rings=10)\n"
			"bb1 = vfx_billboard(2.0)\n"
			"bb2 = vfx_billboard(width=1.5, height=0.75)\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "%s", res.error);
		res.free();

		String[7] names = { "rib", "sl", "cn", "rng", "dm", "bb1", "bb2" };
		foreach (name : names)
		{
			mesh::ScenePart* part = ev.scene.find_part(name)!!;
			kiln_vfx_dsl_test_helpers::assert_valid_vfx_part(&part.mesh);
		}

		// Verify 1-arg square vfx_billboard(2.0) -> 2x2m quad, and 2-arg kwarg vfx_billboard -> 1.5x0.75m.
		Aabb3d b1 = ev.scene.find_part("bb1")!!.mesh.aabb();
		test::eq_approx(b1.size().x, 2.0, delta: 1e-6);
		test::eq_approx(b1.size().y, 2.0, delta: 1e-6);
		Aabb3d b2 = ev.scene.find_part("bb2")!!.mesh.aabb();
		test::eq_approx(b2.size().x, 1.5, delta: 1e-6);
		test::eq_approx(b2.size().y, 0.75, delta: 1e-6);

		// Invalid dimensions roll back atomically without breaking prior parts.
		lang::EvalResult bad = ev.eval("bad_rib = vfx_ribbon([(0, 0, 0)])\n");
		test::eq(bad.ok, false);
		bad.free();
		test::@error(ev.scene.find_part("bad_rib"), mesh::PART_NOT_FOUND);
		test::eq(ev.scene.parts.len(), (sz)7);
	}

	test::eq(tracker.has_leaks(), false);
}

fn void test_anim_dsl_node_material_and_360_spin()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"clip(\"cast\", duration=1.0, loop=true)\n"
			"anim vortex_spin = spin(axis=y, duration=1.0)\n"
			"anim lift_grp {\n"
			"  duration = 1.0\n"
			"  pos = [(0.0, (0, 0, 0)), (1.0, (0, 2, 0))]\n"
			"}\n"
			"anim fire_uv = combine(\n"
			"  scroll_uv(delta=(0.5, -1.0), duration=1.0),\n"
			"  keyframe(duration=1.0, uv_scale=[(0.0, 1.0), (1.0, (2.0, 4.0))], uv_rot=[(0.0, 0.0), (1.0, 180.0)])\n"
			")\n"
			"anim fire_alpha = fade(from=1.0, to=0.25, duration=1.0, loop=true)\n"
			"anim fire_tint = cycle_color([\"#ff0000\", (0.0, 1.0, 0.5, 0.5)], duration=1.0)\n"
			"anim fire_glow = keyframe(duration=1.0, emissive=[(0.0, 1.0), (1.0, 5.0)], emissive_color=[(0.0, \"#ff8800\"), (1.0, (0.2, 0.6, 1.0))])\n"
			"anim fire_all = fire_uv + fire_alpha + fire_tint + fire_glow\n"
			"material fire_mat = pbr(\"#ff6600\", rough=0.8, unlit=true, double_sided=true, tileable=true) | anim(fire_all)\n"
			"_vortex = vfx_cone(0.2, 0.9, 1.5, twist=120.0) | mat(fire_mat) | anim(vortex_spin)\n"
			"_ring_p = vfx_ring(0.2, 1.0) | anim(keyframe(duration=1.0, scale=[(0.0, 0.5), (1.0, (1.0, 2.0, 3.0))]))\n"
			"fx_grp = group(v=_vortex, r=_ring_p) | anim(lift_grp)\n"
			"clip(none)\n"
			"anim step_rot {\n"
			"  duration = 1.0\n"
			"  loop = false\n"
			"  interp = \"step\"\n"
			"  rot = [(0.0, (0, 0, 0)), (1.0, (0, 360, 0))]\n"
			"}\n"
			"step_cone = vfx_cone(0.2, 0.9, 1.5) | mat(fire_mat) | anim(step_rot)\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "%s", res.error);
		res.free();

		mesh::AnimClip* cast = ev.scene.find_animation("cast")!!;
		test::eq_approx(cast.duration, 1.0f, delta: 1e-6f);
		test::eq(cast.loop, true);
		test::eq(cast.channels.len(), (sz)10);

		// Verify 360-deg spin subdivided into 5 keys (0, 90, 180, 270, 360 deg) with hemisphere alignment.
		mesh::AnimChannel* rot_ch = null;
		foreach (&ch : cast.channels)
		{
			if (ch.kind == mesh::AnimTargetKind.NODE_ROTATION && ch.target_name == "fx_grp/v")
			{
				rot_ch = ch;
				break;
			}
		}
		assert(rot_ch != null, "Expected NODE_ROTATION channel on fx_grp/v");
		test::eq(rot_ch.keys.len(), (sz)5);
		for (sz i = 1; i < rot_ch.keys.len(); i++)
		{
			float[4] a = rot_ch.keys[i - 1].value;
			float[4] b = rot_ch.keys[i].value;
			float dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
			test::ge(dot, -1e-5f);
		}

		// Sampling 360-deg spin at 0.25, 0.50, 0.75 produces true 90, 180, 270 deg rotations!
		mesh::SampledNodeTrs s25 = cast.sample_node("fx_grp/v", 0.25f);
		mesh::SampledNodeTrs s50 = cast.sample_node("fx_grp/v", 0.50f);
		mesh::SampledNodeTrs s75 = cast.sample_node("fx_grp/v", 0.75f);
		Vec4f q90 = mesh::euler_deg_to_quat({ 0, 90, 0 });
		Vec4f q180 = mesh::euler_deg_to_quat({ 0, 180, 0 });
		Vec4f q270 = mesh::euler_deg_to_quat({ 0, 270, 0 });
		test::eq_approx(math::abs(s25.rotation.dot(q90)), 1.0f, delta: 1e-4f);
		test::eq_approx(math::abs(s50.rotation.dot(q180)), 1.0f, delta: 1e-4f);
		test::eq_approx(math::abs(s75.rotation.dot(q270)), 1.0f, delta: 1e-4f);

		// Verify STEP mode does not insert intermediate sub-keys, and clip name defaults to `step_rot`.
		mesh::AnimClip* step_clip = ev.scene.find_animation("step_rot")!!;
		test::eq(step_clip.loop, false);
		test::eq(step_clip.channels.len(), (sz)1);
		test::eq(step_clip.channels[0].target_name, "step_cone");
		test::eq(step_clip.channels[0].interp, mesh::AnimInterp.STEP);
		test::eq(step_clip.channels[0].keys.len(), (sz)2);

		// Verify node translation on group and scalar/vec3 scale sampling on nested child.
		mesh::SampledNodeTrs grp_s = cast.sample_node("fx_grp", 0.5f);
		test::eq(grp_s.has_translation, true);
		test::eq_approx(grp_s.translation.y, 1.0f, delta: 1e-5f);
		mesh::SampledNodeTrs rng_s = cast.sample_node("fx_grp/r", 0.5f);
		test::eq(rng_s.has_scale, true);
		test::eq_approx(rng_s.scale.x, 0.75f, delta: 1e-5f);
		test::eq_approx(rng_s.scale.y, 1.25f, delta: 1e-5f);
		test::eq_approx(rng_s.scale.z, 1.75f, delta: 1e-5f);

		// Verify all 7 material tracks at t = 0.5s.
		mesh::SampledMatAnim ms = cast.sample_material("fire_mat", 0.5f);
		test::eq(ms.has_uv_offset, true);
		test::eq_approx(ms.uv_offset.x, 0.25f, delta: 1e-5f);
		test::eq_approx(ms.uv_offset.y, -0.50f, delta: 1e-5f);
		test::eq(ms.has_uv_scale, true);
		test::eq_approx(ms.uv_scale.x, 1.5f, delta: 1e-5f);
		test::eq_approx(ms.uv_scale.y, 2.5f, delta: 1e-5f);
		test::eq(ms.has_uv_rot, true);
		test::eq_approx(ms.uv_rot, (float)kmath::deg_to_rad(90.0), delta: 1e-5f);
		test::eq(ms.has_alpha, true);
		test::eq_approx(ms.alpha, 0.625f, delta: 1e-5f);
		test::eq(ms.has_base_color, true);
		test::eq_approx(ms.base_color.x, 0.5f, delta: 1e-5f);
		test::eq_approx(ms.base_color.y, 0.5f, delta: 1e-5f);
		test::eq_approx(ms.base_color.w, 0.75f, delta: 1e-5f);
		test::eq(ms.has_emissive_strength, true);
		test::eq_approx(ms.emissive_strength, 3.0f, delta: 1e-5f);
		test::eq(ms.has_emissive_color, true);
		test::eq_approx(ms.emissive_color.x, 0.6f, delta: 1e-4f);
		test::eq_approx(ms.emissive_color.z, 0.5f, delta: 1e-4f);

		// Bad animation statements fail cleanly without corrupting existing clips.
		lang::EvalResult bad = ev.eval("material bad_m = pbr(\"#fff\") | anim(keyframe(emissive=[(0.0, -1.0)]))\n");
		test::eq(bad.ok, false);
		bad.free();
		lang::EvalResult bad_pe = ev.eval("material bad_m2 = pbr(\"#fff\") | anim(pulse_emissive(min=-0.5, max=2.0))\n");
		test::eq(bad_pe.ok, false);
		bad_pe.free();
		lang::EvalResult bad_mesh_mat = ev.eval("bad_b = box(1) | anim(scroll_uv())\n");
		test::eq(bad_mesh_mat.ok, false);
		bad_mesh_mat.free();
		lang::EvalResult bad_mat_node = ev.eval("material bad_m3 = pbr(\"#fff\") | anim(spin())\n");
		test::eq(bad_mat_node.ok, false);
		bad_mat_node.free();
		test::eq(ev.scene.animations.len(), (sz)2);
	}

	test::eq(tracker.has_leaks(), false);
}

fn void test_anim_flipbook_dsl()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"material fb4 { pbr(color=(time, 0, 0), alpha=1.0, unlit=true, flipbook=(4, 4)) }\n"
			"  | anim(flipbook(duration=1.6, loop=true), clip=\"loop_4x4\")\n"
			"material fb_rect { pbr(color=(time, 0, 0), unlit=true, flipbook=(4, 2)) }\n"
			"fb_rect | anim(flipbook(duration=0.8, cols=4, rows=2, loop=false) + fade(from=1.0, to=0.2, duration=0.8, hold=0.4), clip=\"oneshot_4x2\")\n"
			"card = vfx_billboard(1.0) | mat(fb4)\n"
			"  | anim(keyframe(duration=0.8, loop=false, scale=[(0.0, 0.5), (0.8, 1.5)]), clip=\"oneshot_4x2\")\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "%s", res.error);
		res.free();

		// 1. Looping 4x4 inferred from fb4: 16 STEP keys, exact cell offsets.
		mesh::AnimClip* c4 = ev.scene.find_animation("loop_4x4")!!;
		test::eq(c4.loop, true);
		test::eq_approx(c4.duration, 1.6f, delta: 1e-6f);
		test::eq(c4.channels.len(), (sz)1);
		mesh::AnimChannel* ch4 = c4.channels.get_ref(0);
		test::eq(ch4.kind, mesh::AnimTargetKind.MAT_UV_OFFSET);
		test::eq(ch4.interp, mesh::AnimInterp.STEP);
		test::eq(ch4.target_name, "fb4");
		test::eq(ch4.keys.len(), (sz)16);

		test::eq_approx(ch4.keys[0].time, 0.0f, delta: 1e-6f);
		test::eq_approx(ch4.keys[0].value[0], 0.0f, delta: 1e-6f);
		test::eq_approx(ch4.keys[0].value[1], 0.0f, delta: 1e-6f);
		// Frame 5 -> col 1, row 1 -> (0.25, 0.25) at t = 0.5s.
		test::eq_approx(ch4.keys[5].time, 0.5f, delta: 1e-6f);
		test::eq_approx(ch4.keys[5].value[0], 0.25f, delta: 1e-6f);
		test::eq_approx(ch4.keys[5].value[1], 0.25f, delta: 1e-6f);
		// Frame 15 -> col 3, row 3 -> (0.75, 0.75) at t = 1.5s.
		test::eq_approx(ch4.keys[15].time, 1.5f, delta: 1e-6f);
		test::eq_approx(ch4.keys[15].value[0], 0.75f, delta: 1e-6f);
		test::eq_approx(ch4.keys[15].value[1], 0.75f, delta: 1e-6f);

		// 2. Non-looping 4x2: 8 cells + 1 end-cap key at duration = 0.8s + composed fade + card scale channel.
		mesh::AnimClip* c2 = ev.scene.find_animation("oneshot_4x2")!!;
		test::eq(c2.loop, false);
		test::eq_approx(c2.duration, 0.8f, delta: 1e-6f);
		test::eq(c2.channels.len(), (sz)3);
		mesh::AnimChannel* ch2 = null;
		mesh::AnimChannel* ch_scale = null;
		mesh::AnimChannel* ch_alpha = null;
		foreach (&ch : c2.channels)
		{
			switch (ch.kind)
			{
				case MAT_UV_OFFSET: ch2 = ch;
				case NODE_SCALE:    ch_scale = ch;
				case MAT_ALPHA:     ch_alpha = ch;
				default:            break;
			}
		}
		assert(ch2 != null && ch_scale != null && ch_alpha != null, "Missing expected channels in oneshot_4x2");
		test::eq(ch2.keys.len(), (sz)9);
		test::eq_approx(ch2.keys[7].time, 0.7f, delta: 1e-6f);
		test::eq_approx(ch2.keys[7].value[0], 0.75f, delta: 1e-6f);
		test::eq_approx(ch2.keys[7].value[1], 0.50f, delta: 1e-6f);
		test::eq_approx(ch2.keys[8].time, 0.8f, delta: 1e-6f);
		test::eq_approx(ch2.keys[8].value[0], 0.75f, delta: 1e-6f);
		test::eq_approx(ch2.keys[8].value[1], 0.50f, delta: 1e-6f);
		test::eq_approx(c2.sample_material("fb_rect", 0.4f).alpha, 1.0f, delta: 1e-5f);
		test::eq_approx(c2.sample_material("fb_rect", 0.6f).alpha, 0.6f, delta: 1e-5f);

		// Duplicate MAT_UV_OFFSET composition (flipbook + scroll_uv) rejects cleanly.
		lang::EvalResult bad_dup = ev.eval("anim bad_fb = flipbook(duration=1.0) + scroll_uv()\n");
		test::eq(bad_dup.ok, false);
		bad_dup.free();
	}

	test::eq(tracker.has_leaks(), false);
}

fn void test_std_vfx_library_bake_and_spec()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"import \"std/vfx.kiln\"\n"
			"material m_fire   = vfx_fire_mat() | anim(scroll_uv(delta=(0, -1), duration=1.0), clip=\"vfx_cast\")\n"
			"material m_arcane = vfx_arcane_mat()\n"
			"material m_bolt   = vfx_lightning_mat()\n"
			"material m_slash  = vfx_slash_mat()\n"
			"material m_rune   = vfx_rune_ring_mat(rings=3, ticks=16)\n"
			"material m_blast  = vfx_explosion_flipbook_mat(cols=4, rows=4) | anim(flipbook(duration=0.8, loop=false), clip=\"vfx_boom\")\n"
			"p_vortex = vfx_spell_vortex() | mat(m_fire) | anim(spin(axis=y, duration=1.0), clip=\"vfx_cast\")\n"
			"p_arcane = vfx_dome(r=0.8, height_frac=0.6) | mat(m_arcane)\n"
			"p_bolt   = vfx_ribbon([(0, 0, 0), (0.3, 1.0, 0.1), (-0.2, 2.0, 0.0)], width=0.25, segs=10) | mat(m_bolt)\n"
			"p_slash  = vfx_spell_slash() | mat(m_slash)\n"
			"p_rune   = vfx_billboard(1.5) | rot(-90, 0, 0) | mat(m_rune)\n"
			"p_blast  = vfx_billboard(1.6) | mat(m_blast)\n"
			"p_wave   = vfx_spell_shockwave() | mat(m_arcane)\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "%s", res.error);
		res.free();

		String[7] parts = { "p_vortex", "p_arcane", "p_bolt", "p_slash", "p_rune", "p_blast", "p_wave" };
		foreach (name : parts)
		{
			kiln_vfx_dsl_test_helpers::assert_valid_vfx_part(&ev.scene.find_part(name)!!.mesh);
		}

		tex::BakeCache cache;
		cache.init(&tracker);
		defer cache.free();

		tex::BakedScene baked = tex::bake_scene(
			&ev.scene,
			&ev.tex_programs,
			{ .bake = { .res = 64, .disable_ao = true, .threads = 2 }, .synth = { .threads = 2 } },
			&cache,
			&tracker)!!;
		defer baked.free();

		// All VFX shaders are tileable or flipbooks, so zero BVH geometry raytracing misses occur.
		test::eq(cache.misses, (sz)0);

		String[6] mat_names = { "m_fire", "m_arcane", "m_bolt", "m_slash", "m_rune", "m_blast" };
		String[6] part_for_mat = { "p_vortex", "p_arcane", "p_bolt", "p_slash", "p_rune", "p_blast" };
		foreach (i, mname : mat_names)
		{
			mesh::MatId mid = ev.scene.find_material(mname)!!;
			tex::BakedPart* bp = baked.find_part(part_for_mat[i])!!;
			tex::BakedPbrTextures* btex = baked.find_texture_for(bp, mid);
			assert(btex != null, "Expected baked texture for VFX material");
			test::eq(btex.unlit, true);
			test::eq(btex.double_sided, true);
			test::eq(btex.tileable, true);
			test::eq(btex.has_alpha, true);
			test::eq(btex.has_emissive, true);
			test::gt(btex.emissive_strength, 1.0f);

			// Verify both transparent and opaque/emissive texels exist.
			sz count = (sz)btex.width * (sz)btex.height;
			uint a_min = 255;
			uint a_max = 0;
			for (sz p = 0; p < count; p++)
			{
				uint a = (uint)btex.albedo_rgba[p * 4 + 3];
				if (a < a_min) a_min = a;
				if (a > a_max) a_max = a;
			}
			test::lt(a_min, 100u);
			test::gt(a_max, 180u);
		}

		// Verify vfx_explosion_flipbook_mat synthesized a 4x4 sheet with bright ignition -> dissipated smoke.
		mesh::MatId blast_id = ev.scene.find_material("m_blast")!!;
		tex::BakedPart* blast_bp = baked.find_part("p_blast")!!;
		tex::BakedPbrTextures* blast_tex = baked.find_texture_for(blast_bp, blast_id);
		assert(blast_tex != null, "Expected baked texture for m_blast");
		test::eq(blast_tex.flipbook_cols, 4u);
		test::eq(blast_tex.flipbook_rows, 4u);
		test::eq_approx(blast_tex.uv_scale.x, 0.25, delta: 1e-5);
		test::eq_approx(blast_tex.uv_scale.y, 0.25, delta: 1e-5);

		// Frame 0 center `(8, 8)` is bright core; Frame 15 center `(56, 56)` has cooled/eroded emissive.
		sz f0_c = (sz)8 * 64 + 8;
		sz f15_c = (sz)56 * 64 + 56;
		test::gt((uint)blast_tex.albedo_rgba[f0_c * 4 + 3], 220u);
		test::gt((uint)blast_tex.emissive_rgb[f0_c * 3 + 0], 120u);
		test::lt((uint)blast_tex.emissive_rgb[f15_c * 3 + 0], (uint)blast_tex.emissive_rgb[f0_c * 3 + 0]);

		// Verify spec topics cover VFX & animations cleanly.
		String vfx_spec = lang::get_spec("vfx");
		test::eq(vfx_spec, lang::get_spec("anim"));
		test::eq(vfx_spec, lang::get_spec("animation"));
		test::eq(vfx_spec.contains("vfx_ribbon("), true);
		test::eq(vfx_spec.contains("flipbook("), true);
		test::eq(vfx_spec.contains("spin("), true);
		test::eq(lang::get_spec("core").contains("vfx"), true);
		test::eq(lang::get_spec("modeling").contains("vfx_"), true);
		test::eq(lang::get_spec("materials").contains("flipbook"), true);
		test::eq(lang::get_spec("uv").contains("strip"), true);
	}

	test::eq(tracker.has_leaks(), false);
}

fn void test_vfx_dsl_edge_cases_undo_and_inline_mats()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		// 1. Default zero-arg VFX builtins + inline std/vfx.kiln material + negative/multi-turn/unsorted rot + checkpoint/undo.
		String script =
			"import \"std/vfx.kiln\"\n"
			"s0 = vfx_slash() | mat(vfx_slash_mat(core=\"#ffffff\", mid=\"#ff4466\", edge=\"#440011\", strength=6.0))\n"
			"c0 = vfx_cone()\n"
			"r0 = vfx_ring()\n"
			"d0 = vfx_dome()\n"
			"b0 = vfx_billboard()\n"
			"rune_1 = vfx_billboard(1.0) | mat(vfx_rune_ring_mat(rings=1, ticks=8, seed=9))\n"
			"fb_2x2 = vfx_billboard(1.0) | mat(vfx_explosion_flipbook_mat(cols=2, rows=2, seed=12))\n"
			"checkpoint(\"pre_anim\")\n"
			"c0 = c0 | anim(keyframe(rot=[(1.0, (0, -360, 0)), (0.0, (0, 0, 0))]), clip=\"neg_spin\")\n"
			"r0 = r0 | anim(keyframe(pos=[(0, (0, 0, 0)), (1, (1, 0, 0))]), clip=\"neg_spin\")\n"
			"d0 = d0 | anim(keyframe(rot=[(0.0, (0, 0, 0)), (2.0, (0, 720, 0))]), clip=\"double_spin\")\n"
			"s0 = s0 | anim(spin(axis=y, deg=-360, duration=1.0), clip=\"spin_turns\")\n"
			"b0 = b0 | anim(spin(axis=y, deg=720, duration=2.0), clip=\"spin_turns\")\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "%s", res.error);
		res.free();

		String[7] pnames = { "s0", "c0", "r0", "d0", "b0", "rune_1", "fb_2x2" };
		foreach (pname : pnames)
		{
			kiln_vfx_dsl_test_helpers::assert_valid_vfx_part(&ev.scene.find_part(pname)!!.mesh);
		}

		// Negative 360 spin sorted & subdivided to 4 keys; at t=0.25s rotated -90 deg around Y.
		mesh::AnimClip* neg = ev.scene.find_animation("neg_spin")!!;
		test::eq(neg.channels.len(), (sz)2);
		test::eq(neg.channels[0].keys.len(), (sz)4);
		Vec4f q_neg90 = mesh::euler_deg_to_quat({ 0, -90, 0 });
		test::eq_approx(math::abs(neg.sample_node("c0", 0.25f).rotation.dot(q_neg90)), 1.0f, delta: 1e-4f);

		// 720-deg spin subdivided into 6 intervals -> 7 keys, at t=0.25s rotated +90 deg around Y.
		mesh::AnimClip* dbl = ev.scene.find_animation("double_spin")!!;
		test::eq(dbl.channels[0].keys.len(), (sz)7);
		Vec4f q_pos90 = mesh::euler_deg_to_quat({ 0, 90, 0 });
		test::eq_approx(math::abs(dbl.sample_node("d0", 0.25f).rotation.dot(q_pos90)), 1.0f, delta: 1e-4f);

		// Negative and 720-deg spin() preset verification.
		mesh::AnimClip* turns = ev.scene.find_animation("spin_turns")!!;
		test::eq(turns.channels.len(), (sz)2);
		test::eq_approx(math::abs(turns.sample_node("s0", 0.25f).rotation.dot(q_neg90)), 1.0f, delta: 1e-4f);
		test::eq_approx(math::abs(turns.sample_node("b0", 0.25f).rotation.dot(q_pos90)), 1.0f, delta: 1e-4f);

		// Rollback removes all animation clips cleanly; undo restores them.
		ev.rollback("pre_anim")!!;
		test::eq(ev.scene.animations.len(), (sz)0);
		ev.undo()!!;
		test::eq(ev.scene.animations.len(), (sz)3);

		// Verify piped VFX primitive is rejected cleanly.
		lang::EvalResult bad_pipe = ev.eval("x = box(1) | vfx_cone()\n");
		test::eq(bad_pipe.ok, false);
		bad_pipe.free();

		// Verify deleted part identifier is rejected cleanly and invalid anim options fail.
		lang::EvalResult del_res = ev.eval("del(\"c0\")\n");
		assert(del_res.ok, "%s", del_res.error);
		del_res.free();
		lang::EvalResult deleted_id = ev.eval("c1 = c0 | anim(spin())\n");
		test::eq(deleted_id.ok, false);
		deleted_id.free();
		lang::EvalResult bad_speed = ev.eval("x_spd = d0 | anim(spin(), speed=0.0)\n");
		test::eq(bad_speed.ok, false);
		bad_speed.free();
		lang::EvalResult bad_delay = ev.eval("x_dly = d0 | anim(spin(), delay=-0.1)\n");
		test::eq(bad_delay.ok, false);
		bad_delay.free();
		lang::EvalResult bad_clip = ev.eval("x_clp = d0 | anim(spin(), clip=\"\")\n");
		test::eq(bad_clip.ok, false);
		bad_clip.free();

		// Verify vfx_rune_ring_mat has crisp alpha=1 on outer SDF ring (0.94, 0.5) and 0 at corner (0.02, 0.02).
		mesh::MatId r1_mid = ev.scene.find_part("rune_1")!!.mesh.faces[0].material;
		tex::TexProgram* r1_prog = ev.tex_programs.get_ref(r1_mid)!!;
		tex::EvalCtx ctx_ring = { .pos = { 0.94f, 0.0f, 0.50f }, .u = 0.94f, .v = 0.50f, .normal = { 0, 1, 0 }, .ao = 1.0f };
		tex::EvalCtx ctx_corner = { .pos = { 0.02f, 0.0f, 0.02f }, .u = 0.02f, .v = 0.02f, .normal = { 0, 1, 0 }, .ao = 1.0f };
		tex::EvalCtx ctx_center = { .pos = { 0.50f, 0.0f, 0.50f }, .u = 0.50f, .v = 0.50f, .normal = { 0, 1, 0 }, .ao = 1.0f };
		tex::PbrSample sr = r1_prog.eval(&ctx_ring);
		tex::PbrSample sc = r1_prog.eval(&ctx_corner);
		tex::PbrSample szc = r1_prog.eval(&ctx_center);
		test::gt(sr.alpha, 0.85f);
		test::lt(sc.alpha, 0.05f);
		test::lt(szc.alpha, 0.05f);
		test::eq(math::is_finite(szc.albedo.x), true);
	}

	test::eq(tracker.has_leaks(), false);
}

