<*
 End-to-end tests for kiln's unified declarative animation system, covering hierarchical
 node paths, relative/absolute TRS composition, CUBICSPLINE presets, auto-tiling,
 multi-clip props, material/flipbook pointer exports, warnings, LODs, culling, and AO.
*>
module kiln_scene_anim_helpers;

import std::collections::object;
import std::encoding::json;
import std::math;
import gltf;
import image;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;

fn int find_node_idx(gltf::Gltf* doc, String name)
{
	foreach (i, &n : doc.nodes)
	{
		if (n.name == name) return (int)i;
	}
	return -1;
}

fn int find_child_node_idx(gltf::Gltf* doc, uint parent_idx, String child_name)
{
	if ((sz)parent_idx >= doc.nodes.len()) return -1;
	gltf::Node* parent = &doc.nodes[(sz)parent_idx];
	foreach (cidx : parent.children)
	{
		if ((sz)cidx < doc.nodes.len() && doc.nodes[(sz)cidx].name == child_name)
		{
			return (int)cidx;
		}
	}
	return -1;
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

fn Object* parse_glb_bytes_json(char[] raw, Allocator allocator)
{
	assert(raw.len >= 28, "GLB bytes too short");
	assert(raw[:4] == "glTF", "Bad GLB magic");
	uint json_len = (uint)raw[12] | ((uint)raw[13] << 8) | ((uint)raw[14] << 16) | ((uint)raw[15] << 24);
	assert(raw[16:4] == "JSON", "Expected JSON chunk");
	assert((sz)20 + (sz)json_len <= raw.len, "Truncated GLB JSON chunk");
	return json::parse(allocator, (String)raw[20:(sz)json_len])!!;
}

fn ulong strip_region_diff(image::Image* img, uint x0, uint y0, uint x1, uint y1, uint w, uint h)
{
	sz bpp = img.bytes_per_pixel();
	ulong total = 0;
	for (uint dy = 2; dy + 2 < h; dy++)
	{
		for (uint dx = 2; dx + 2 < w; dx++)
		{
			sz oa = ((sz)(y0 + dy) * (sz)img.width + (sz)(x0 + dx)) * bpp;
			sz ob = ((sz)(y1 + dy) * (sz)img.width + (sz)(x1 + dx)) * bpp;
			for (sz c = 0; c < 3; c++)
			{
				total += (ulong)math::abs((int)img.pixels[oa + c] - (int)img.pixels[ob + c]);
			}
		}
	}
	return total;
}

fn bool warnings_contain(String[] warnings, String needle)
{
	foreach (w : warnings)
	{
		if (w.contains(needle)) return true;
	}
	return false;
}

fn void bake_wall_ao_stats(
	bool animate_blade,
	double* out_avg_ao,
	uint* out_min_ao,
	Allocator allocator)
{
	lang::Evaluator ev;
	ev.init(allocator);
	defer ev.free();

	String blade_line = animate_blade
		? "blade = box(1.8, 1.8, 0.2) | move(0.0, 0.0, 0.22) | pivot(center) | anim(spin(axis=z, duration=2.0))\n"
		: "blade = box(1.8, 1.8, 0.2) | move(0.0, 0.0, 0.22) | pivot(center)\n";

	String script = string::tformat(
		"material wall_mat { pbr(color=(0.9, 0.9, 0.9), rough=0.8) }\n"
		"wall = box(2.0, 2.0, 0.2) | mat(wall_mat)\n"
		"%s",
		blade_line
	);
	lang::EvalResult res = ev.eval(script);
	assert(res.ok, "AO test eval failed: %s", res.error);
	res.free();

	tex::BakedScene baked = tex::bake_scene(
		&ev.scene,
		&ev.tex_programs,
		{
			.bake = { .res = 64, .ao_samples = 32, .ao_radius = 1.0, .disable_ao = false, .threads = 1 },
			.synth = { .threads = 1 },
			.skip_flat_materials = false,
		},
		null,
		allocator
	)!!;
	defer baked.free();

	mesh::MatId wall_mid = ev.scene.find_material("wall_mat")!!;
	tex::BakedPart* wall_bp = baked.find_part("wall")!!;
	tex::BakedPbrTextures* wall_tex = baked.find_texture_for(wall_bp, wall_mid);
	assert(wall_tex != null, "Expected baked texture for wall");

	sz texel_count = (sz)wall_tex.width * (sz)wall_tex.height;
	assert(wall_tex.orm_rgb.len >= texel_count * 3, "Missing ORM texture for AO check");
	ulong sum = 0;
	uint min_ao = 255;
	for (sz i = 0; i < texel_count; i++)
	{
		uint ao = (uint)wall_tex.orm_rgb[i * 3 + 0];
		sum += (ulong)ao;
		if (ao < min_ao) min_ao = ao;
	}
	*out_avg_ao = (double)sum / (double)texel_count;
	*out_min_ao = min_ao;
}

module kiln_scene_anim_test @test;

import std::collections::list;
import std::collections::object;
import std::core::mem;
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
import kiln::tex;
import kiln_scene_anim_helpers;

fn void test_windmill_village_hierarchical_glb_roundtrip()
{
	String out_unbaked = "/tmp/kiln_scene_anim_windmill_unbaked.glb";
	String out_baked = "/tmp/kiln_scene_anim_windmill_baked.glb";
	String out_strip = "/tmp/kiln_scene_anim_windmill_strip.png";
	defer (void)file::delete(out_unbaked);
	defer (void)file::delete(out_baked);
	defer (void)file::delete(out_strip);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"clip(\"idle\")\n"
			"material wood  = pbr(color=\"#8b5a2b\", roughness=0.75) | bump(0.02 * fbm(3, 2))\n"
			"material sail  = pbr(color=\"#e8dec8\", roughness=0.85) | bump(0.01 * fbm(3, 2))\n"
			"material stone = pbr(color=\"#7a7772\", roughness=0.90) | bump(0.03 * fbm(4, 2))\n"
			"anim windmill_spin = spin(axis=z, rpm=10)\n"
			"def windmill(phase=0.0, speed=1.0) {\n"
			"  _tower = cone(r_bot=1.8, r_top=1.1, h=6.0, segs=8) | mat(stone)\n"
			"  _hub   = cyl(r=0.35, h=0.6) | rot(90, 0, 0) | mat(wood)\n"
			"  _arm   = box(0.18, 3.8, 0.12) | move(0, 1.9, 0) | mat(wood)\n"
			"  _cloth = box(0.75, 2.8, 0.04) | move(0.42, 2.2, 0.05) | mat(sail)\n"
			"  _blade = merge(_arm, _cloth)\n"
			"  _rotor = merge(_hub, [_blade | rot(0, 0, i * 90) for i in range(4)])\n"
			"         | move(0, 5.1, 1.25)\n"
			"         | anim(windmill_spin, pivot=center, phase=phase, speed=speed)\n"
			"  group(tower=_tower, rotor=_rotor)\n"
			"}\n"
			"mill_west = windmill(phase=0.0)             | move(-8, 0, 0)\n"
			"mill_east = windmill(phase=0.37, speed=2.0) | move(8, 0, -4) | rot(0, -35, 0)\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "Windmill eval failed: %s", res.error);
		test::eq(res.warnings.len(), (sz)0);
		res.free();

		// Scene.animations must have 1 clip "idle" with 2 distinct hierarchical rotor channels.
		test::eq(ev.scene.animations.len(), (sz)1);
		mesh::AnimClip* idle = ev.scene.find_animation("idle")!!;
		test::eq(idle.loop, true);
		test::eq_approx(idle.effective_duration(), 6.0f, delta: 1e-4f);
		test::eq(idle.channels.len(), (sz)2);

		bool has_west = false;
		bool has_east = false;
		foreach (&ch : idle.channels)
		{
			test::eq(ch.kind, mesh::AnimTargetKind.NODE_ROTATION);
			if (ch.target_name == "mill_west/rotor") has_west = true;
			if (ch.target_name == "mill_east/rotor") has_east = true;
		}
		assert(has_west && has_east, "Expected channels targeting mill_west/rotor and mill_east/rotor");

		// Verify different phase rotations at t=0 and smooth 360-degree rotation.
		Vec4f w_t0 = idle.sample_node("mill_west/rotor", 0.0f).rotation;
		Vec4f w_t15 = idle.sample_node("mill_west/rotor", 1.5f).rotation;
		Vec4f w_t30 = idle.sample_node("mill_west/rotor", 3.0f).rotation;
		Vec4f w_t45 = idle.sample_node("mill_west/rotor", 4.5f).rotation;
		test::eq_approx(math::abs(w_t0.dot(mesh::euler_deg_to_quat({ 0, 0, 0 }))), 1.0f, delta: 1e-4f);
		test::eq_approx(math::abs(w_t15.dot(mesh::euler_deg_to_quat({ 0, 0, 90 }))), 1.0f, delta: 1e-4f);
		test::eq_approx(math::abs(w_t30.dot(mesh::euler_deg_to_quat({ 0, 0, 180 }))), 1.0f, delta: 1e-4f);
		test::eq_approx(math::abs(w_t45.dot(mesh::euler_deg_to_quat({ 0, 0, 270 }))), 1.0f, delta: 1e-4f);

		Vec4f e_t0 = idle.sample_node("mill_east/rotor", 0.0f).rotation;
		Vec4f q_phase = mesh::euler_deg_to_quat({ 0, 0, 0.37f * 360.0f });
		test::eq_approx(math::abs(e_t0.dot(q_phase)), 1.0f, delta: 1e-3f);
		test::lt(math::abs(w_t0.dot(e_t0)), 0.9f);
		Vec4f e_t075 = idle.sample_node("mill_east/rotor", 0.75f).rotation; // speed=2 -> 3s cycle -> +90 deg
		test::eq_approx(math::abs(e_t075.dot(mesh::euler_deg_to_quat({ 0, 0, 0.37f * 360.0f + 90.0f }))), 1.0f, delta: 1e-3f);

		// Export unbaked .glb and verify via gltf.c3l roundtrip.
		GlbExportStats st_u = glb::export_glb(&ev.scene, out_unbaked)!!;
		test::eq(st_u.animations, (sz)1);

		tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
			.bake = { .res = 32, .disable_ao = true, .threads = 1 },
			.synth = { .threads = 1 },
		}, null, &tracker)!!;
		defer baked.free();

		GlbExportStats st_b = glb::export_glb(&ev.scene, out_baked, { .baked = &baked })!!;
		test::eq(st_b.animations, (sz)1);

		String[2] glb_paths = { out_unbaked, out_baked };
		foreach (gpath : glb_paths)
		{
			GltfStream stream = gltf::open(gpath, &tracker)!!;
			defer stream.close();
			stream.load_all_buffers()!!;

			test::eq(stream.gltf.animations.len(), (sz)1);
			gltf::Animation* ga = &stream.gltf.animations[0];
			test::eq(ga.name, "idle");
			test::eq(ga.channels.len(), (sz)2);

			int west_grp = kiln_scene_anim_helpers::find_node_idx(&stream.gltf, "mill_west");
			int east_grp = kiln_scene_anim_helpers::find_node_idx(&stream.gltf, "mill_east");
			assert(west_grp >= 0 && east_grp >= 0, "Missing mill_west or mill_east group node");
			int west_rotor = kiln_scene_anim_helpers::find_child_node_idx(&stream.gltf, (uint)west_grp, "rotor");
			int east_rotor = kiln_scene_anim_helpers::find_child_node_idx(&stream.gltf, (uint)east_grp, "rotor");
			assert(west_rotor >= 0 && east_rotor >= 0, "Missing hierarchical rotor child nodes");
			test::ne(west_rotor, east_rotor);

			gltf::Channel* ch_w = kiln_scene_anim_helpers::find_node_channel(ga, (uint)west_rotor, ROTATION);
			gltf::Channel* ch_e = kiln_scene_anim_helpers::find_node_channel(ga, (uint)east_rotor, ROTATION);
			assert(ch_w != null && ch_e != null, "Expected distinct glTF ROTATION channels for both rotors");
			test::ne(ch_w.target.node, ch_e.target.node);

			gltf::Accessor acc_w = stream.gltf.accessors[ga.samplers[ch_w.sampler].output];
			gltf::Accessor acc_e = stream.gltf.accessors[ga.samplers[ch_e.sampler].output];
			for (sz ki = 0; ki < acc_w.count; ki++)
			{
				Quaternionf q = stream.@cast_buffer(acc_w, ki, Quaternionf);
				float qlen = math::sqrt(q.i * q.i + q.j * q.j + q.k * q.k + q.l * q.l);
				test::eq_approx(qlen, 1.0f, delta: 1e-4f);
			}
			for (sz ki = 0; ki < acc_e.count; ki++)
			{
				Quaternionf q = stream.@cast_buffer(acc_e, ki, Quaternionf);
				float qlen = math::sqrt(q.i * q.i + q.j * q.j + q.k * q.k + q.l * q.l);
				test::eq_approx(qlen, 1.0f, delta: 1e-4f);
			}
			Quaternionf qw0 = stream.@cast_buffer(acc_w, 0, Quaternionf);
			Quaternionf qe0 = stream.@cast_buffer(acc_e, 0, Quaternionf);
			float qdot = math::abs(qw0.i * qe0.i + qw0.j * qe0.j + qw0.k * qe0.k + qw0.l * qe0.l);
			test::lt(qdot, 0.9f);
		}

		// Render a hierarchical --view strip preview to file and inspect frame differences.
		preview::render_scene_to_file(&ev.scene, out_strip, {
			.view = STRIP,
			.width = 256,
			.height = 128,
			.anim_frames = 4,
			.baked = &baked,
		})!!;
		assert(file::is_file(out_strip), "Expected strip preview PNG file");

		image::Image strip_img = preview::render_scene_image(&ev.scene, {
			.view = STRIP,
			.width = 256,
			.height = 128,
			.anim_frames = 4,
		}, &tracker)!!;
		defer strip_img.free();
		test::gt(kiln_scene_anim_helpers::strip_region_diff(&strip_img, 0, 0, 64, 0, 62, 126), (ulong)5000);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_solar_system_hierarchy_tilt_and_autotile()
{
	String out_glb = "/tmp/kiln_scene_anim_solar.glb";
	defer (void)file::delete(out_glb);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"clip(\"orbit\")\n"
			"material sun_mat   = pbr(color=\"#ffaa22\", emissive=\"#ff8800\", emissive_strength=2.0, unlit=true)\n"
			"material earth_mat = pbr(color=\"#2266cc\", roughness=0.6)\n"
			"material moon_mat  = pbr(color=\"#aaaaaa\", roughness=0.8)\n"
			"anim sun_spin    = spin(axis=y, duration=16.0)\n"
			"anim earth_spin  = spin(axis=y, duration=4.0)\n"
			"anim earth_orbit = spin(axis=y, duration=16.0)\n"
			"anim moon_orbit  = spin(axis=y, duration=4.0)\n"
			"sun = sphere(1.5) | mat(sun_mat) | anim(sun_spin)\n"
			"_earth = sphere(0.55) | pivot(center) | mat(earth_mat) | anim(earth_spin)\n"
			"_earth_tilted = group(planet=_earth) | rot(0, 0, 23.5)\n"
			"_moon = sphere(0.16) | move(1.4, 0, 0) | pivot(center) | mat(moon_mat)\n"
			"_moon_rig = group(moon=_moon) | anim(moon_orbit)\n"
			"_earth_system = group(earth=_earth_tilted, moon_rig=_moon_rig) | move(6.0, 0, 0)\n"
			"earth_orbit_rig = group(earth_system=_earth_system) | anim(earth_orbit)\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "Solar system eval failed: %s", res.error);
		test::eq(res.warnings.len(), (sz)0);
		res.free();

		mesh::AnimClip* orbit = ev.scene.find_animation("orbit")!!;
		test::eq_approx(orbit.effective_duration(), 16.0f, delta: 1e-5f);
		test::eq(orbit.channels.len(), (sz)4);

		// Verify 4s tracks auto-tiled 4x cleanly across [0, 16.0] (5 keys/cycle -> 17 keys merged).
		String[2] tiled_paths = {
			"earth_orbit_rig/earth_system/earth/planet",
			"earth_orbit_rig/earth_system/moon_rig",
		};
		Vec4f q90 = mesh::euler_deg_to_quat({ 0, 90, 0 });
		foreach (path : tiled_paths)
		{
			mesh::AnimChannel* ch = null;
			foreach (&c : orbit.channels)
			{
				if (c.target_name == path) { ch = c; break; }
			}
			assert(ch != null, "Missing channel for %s", path);
			test::eq(ch.keys.len(), (sz)17);
			test::eq_approx(ch.keys[0].time, 0.0f, delta: 1e-5f);
			test::eq_approx(ch.keys[^1].time, 16.0f, delta: 1e-5f);
			// Each 4s cycle reaches +90 deg at +1s.
			for (int cyc = 0; cyc < 4; cyc++)
			{
				float t = (float)cyc * 4.0f + 1.0f;
				Vec4f q = orbit.sample_node(path, t).rotation;
				test::eq_approx(math::abs(q.dot(q90)), 1.0f, delta: 1e-4f);
			}
		}

		// Roundtrip .glb via gltf.c3l and verify clip duration & 3-level hierarchy.
		GlbExportStats st = glb::export_glb(&ev.scene, out_glb)!!;
		test::eq(st.animations, (sz)1);

		GltfStream stream = gltf::open(out_glb, &tracker)!!;
		defer stream.close();
		stream.load_all_buffers()!!;
		test::eq(stream.gltf.animations.len(), (sz)1);
		test::eq_approx(stream.gltf.animations[0].max_time, 16.0f, delta: 1e-4f);
		test::eq(stream.gltf.animations[0].channels.len(), (sz)4);

		int rig_idx = kiln_scene_anim_helpers::find_node_idx(&stream.gltf, "earth_orbit_rig");
		assert(rig_idx >= 0, "Missing earth_orbit_rig");
		int sys_idx = kiln_scene_anim_helpers::find_child_node_idx(&stream.gltf, (uint)rig_idx, "earth_system");
		assert(sys_idx >= 0, "Missing earth_system");
		int earth_idx = kiln_scene_anim_helpers::find_child_node_idx(&stream.gltf, (uint)sys_idx, "earth");
		int moon_rig_idx = kiln_scene_anim_helpers::find_child_node_idx(&stream.gltf, (uint)sys_idx, "moon_rig");
		assert(earth_idx >= 0 && moon_rig_idx >= 0, "Missing earth or moon_rig");
		int planet_idx = kiln_scene_anim_helpers::find_child_node_idx(&stream.gltf, (uint)earth_idx, "planet");
		int moon_idx = kiln_scene_anim_helpers::find_child_node_idx(&stream.gltf, (uint)moon_rig_idx, "moon");
		assert(planet_idx >= 0 && moon_idx >= 0, "Missing planet or moon leaf node");

		// Verify earth node retains its 23.5-deg Z axial tilt quaternion.
		Quaternionf er = stream.gltf.nodes[(sz)earth_idx].rotation;
		Vec4f q_tilt = mesh::euler_deg_to_quat({ 0.0f, 0.0f, 23.5f });
		test::eq_approx(math::abs(er.i * q_tilt.x + er.j * q_tilt.y + er.k * q_tilt.z + er.l * q_tilt.w), 1.0f, delta: 1e-4f);

		// Verify relative rotation composition preserves 23.5-deg tilt when animating a tilted node directly.
		ev.reset();
		lang::EvalResult tilt_res = ev.eval(
			"tilted_body = group(b=sphere(0.4)) | rot(0, 0, 23.5) | anim(spin(axis=y, duration=4.0), clip=\"tilted\")\n"
		);
		assert(tilt_res.ok, "Tilted spin eval failed: %s", tilt_res.error);
		test::eq(tilt_res.warnings.len(), (sz)0);
		tilt_res.free();

		mesh::AnimClip* tilted_clip = ev.scene.find_animation("tilted")!!;
		Vec4d q_tilt_d = kmath::quat_from_euler_deg({ 0.0, 0.0, 23.5 });
		Vec3d expected_up = kmath::quat_rotate_vec3d(q_tilt_d, { 0.0, 1.0, 0.0 });
		float[4] sample_times = { 0.0f, 1.0f, 2.0f, 3.0f };
		foreach (st_t : sample_times)
		{
			Vec4f qf = tilted_clip.sample_node("tilted_body", st_t).rotation;
			Vec3d up = kmath::quat_rotate_vec3d({ (double)qf.x, (double)qf.y, (double)qf.z, (double)qf.w }, { 0.0, 1.0, 0.0 });
			test::eq_approx(up.x, expected_up.x, delta: 1e-4);
			test::eq_approx(up.y, expected_up.y, delta: 1e-4);
			test::eq_approx(up.z, expected_up.z, delta: 1e-4);
		}

		// Verify non-integer loop ratio (3s track + 10s track in same clip) emits a loop-seam warning.
		ev.reset();
		lang::EvalResult seam_res = ev.eval(
			"clip(\"seam_check\")\n"
			"fast = box(0.5) | anim(spin(axis=y, duration=3.0))\n"
			"slow = box(0.5) | move(2, 0, 0) | pivot(center) | anim(spin(axis=y, duration=10.0))\n"
		);
		assert(seam_res.ok, "Seam eval failed: %s", seam_res.error);
		assert(kiln_scene_anim_helpers::warnings_contain(seam_res.warnings.array_view(), "does not evenly divide clip duration"),
			"Expected non-integer loop tiling warning for 3s/10s tracks");
		seam_res.free();
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_presets_cubicspline_and_composition()
{
	String out_glb = "/tmp/kiln_scene_anim_presets.glb";
	defer (void)file::delete(out_glb);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"clip(\"presets\")\n"
			"orb_circ = sphere(0.3) | anim(orbit(radius=3.0, duration=4.0))\n"
			"orb_ell  = box(0.4, 0.2, 0.6) | anim(orbit(rx=4.0, rz=2.0, duration=4.0, face_tangent=true))\n"
			"orb_tilt = sphere(0.2) | anim(orbit(radius=2.0, tilt=30.0, duration=4.0))\n"
			"bob_sym  = sphere(0.3) | move(5.0, 2.0, -3.0) | pivot(center) | anim(bob(amp=0.4, axis=y, duration=2.0))\n"
			"bob_asym = sphere(0.3) | move(-2.0, 1.0, 0.0) | pivot(center) | anim(bob(amp=0.6, axis=y, duration=2.0, symmetric=false))\n"
			"sway_p   = box(0.1, 1.0, 0.1) | anim(sway(angle=20.0, axis=z, duration=2.0))\n"
			"pulse_p  = sphere(0.3) | anim(pulse(min=0.8, max=1.4, duration=2.0))\n"
			"pulse_v  = box(0.2) | anim(pulse(min=(0.8, 1.0, 0.8), max=(1.2, 1.6, 1.2), duration=2.0))\n"
			"plus_p   = sphere(0.25) | anim(spin(axis=y, duration=2.0) + bob(amp=0.3, axis=y, duration=2.0))\n"
			"comb_p   = group(sub=box(0.4)) | move(1.0, 2.0, 3.0) | anim(combine(sway(angle=12.0, duration=2.0), pulse(min=0.9, max=1.2, duration=2.0)), delay=0.5, speed=2.0)\n"
			"abs_p    = sphere(0.25) | move(5.0, 2.0, -3.0) | pivot(center) | anim(bob(amp=0.4, axis=y, duration=2.0), space=\"absolute\")\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "Presets eval failed: %s", res.error);
		res.free();

		mesh::AnimClip* clip = ev.scene.find_animation("presets")!!;

		// Circular orbit: (3,0,0) -> (0,0,3) -> (-3,0,0).
		test::eq_approx(clip.sample_node("orb_circ", 0.0f).translation.x, 3.0f, delta: 1e-4f);
		test::eq_approx(clip.sample_node("orb_circ", 1.0f).translation.z, 3.0f, delta: 1e-4f);
		test::eq_approx(clip.sample_node("orb_circ", 2.0f).translation.x, -3.0f, delta: 1e-4f);

		// Elliptical orbit with face_tangent=true: forward (+Z) tracks tangent (-X at t=1.0).
		mesh::SampledNodeTrs ell_t1 = clip.sample_node("orb_ell", 1.0f);
		test::eq_approx(ell_t1.translation.x, 0.0f, delta: 1e-4f);
		test::eq_approx(ell_t1.translation.z, 2.0f, delta: 1e-4f);
		Vec3d fwd_t1 = kmath::quat_rotate_vec3d(
			{ (double)ell_t1.rotation.x, (double)ell_t1.rotation.y, (double)ell_t1.rotation.z, (double)ell_t1.rotation.w },
			{ 0.0, 0.0, 1.0 }
		);
		test::eq_approx(fwd_t1.x, -1.0, delta: 1e-4);
		test::eq_approx(fwd_t1.z, 0.0, delta: 1e-4);

		// Symmetric bob preserves rest position (5, 2, -3) via space="relative" and peaks at t = 0.25 * dur = 0.5s.
		Vec3f b_t0 = clip.sample_node("bob_sym", 0.0f).translation;
		Vec3f b_peak = clip.sample_node("bob_sym", 0.5f).translation;
		Vec3f b_trough = clip.sample_node("bob_sym", 1.5f).translation;
		test::eq_approx(b_t0.x, 5.0f, delta: 1e-4f);
		test::eq_approx(b_t0.y, 2.0f, delta: 1e-4f);
		test::eq_approx(b_t0.z, -3.0f, delta: 1e-4f);
		test::eq_approx(b_peak.y, 2.4f, delta: 1e-4f);
		test::eq_approx(b_trough.y, 1.6f, delta: 1e-4f);

		// space="absolute" overrides rest position to origin.
		Vec3f abs_t0 = clip.sample_node("abs_p", 0.0f).translation;
		Vec3f abs_peak = clip.sample_node("abs_p", 0.5f).translation;
		test::eq_approx(abs_t0.x, 0.0f, delta: 1e-4f);
		test::eq_approx(abs_t0.y, 0.0f, delta: 1e-4f);
		test::eq_approx(abs_peak.y, 0.4f, delta: 1e-4f);

		// Asymmetric bob peaks at 0.5 * dur = 1.0s and stays >= rest y.
		test::eq_approx(clip.sample_node("bob_asym", 1.0f).translation.y, 1.6f, delta: 1e-4f);
		test::ge(clip.sample_node("bob_asym", 1.5f).translation.y, 1.0f - 1e-4f);

		// Sway reaches +20 deg at t=0.5s and -20 deg at t=1.5s.
		test::eq_approx(math::abs(clip.sample_node("sway_p", 0.5f).rotation.dot(mesh::euler_deg_to_quat({ 0, 0, 20 }))), 1.0f, delta: 1e-4f);
		test::eq_approx(math::abs(clip.sample_node("sway_p", 1.5f).rotation.dot(mesh::euler_deg_to_quat({ 0, 0, -20 }))), 1.0f, delta: 1e-4f);

		// Pulse CUBICSPLINE: min=0.8 at t=0, max=1.4 at t=0.5*dur=1.0s, smooth S-curve in between, plus non-uniform tuple pulse & tilted orbit.
		test::eq_approx(clip.sample_node("orb_tilt", 1.0f).translation.y, -1.0f, delta: 1e-4f);
		test::eq_approx(clip.sample_node("orb_tilt", 3.0f).translation.y, 1.0f, delta: 1e-4f);
		test::eq_approx(clip.sample_node("pulse_p", 0.0f).scale.x, 0.8f, delta: 1e-4f);
		test::eq_approx(clip.sample_node("pulse_p", 1.0f).scale.x, 1.4f, delta: 1e-4f);
		test::eq_approx(clip.sample_node("pulse_p", 0.5f).scale.x, 1.1f, delta: 1e-4f);
		// Smoothstep at u=0.25 gives 0.15625 (distinct from linear 0.25 -> 0.95).
		test::eq_approx(clip.sample_node("pulse_p", 0.25f).scale.x, 0.8f + 0.6f * 0.15625f, delta: 1e-4f);
		Vec3f pv_mid = clip.sample_node("pulse_v", 1.0f).scale;
		test::eq_approx(pv_mid.x, 1.2f, delta: 1e-4f);
		test::eq_approx(pv_mid.y, 1.6f, delta: 1e-4f);
		test::eq_approx(pv_mid.z, 1.2f, delta: 1e-4f);

		// `+` composition drives both rotation and translation on plus_p.
		mesh::SampledNodeTrs plus_s = clip.sample_node("plus_p", 0.5f);
		test::eq(plus_s.has_rotation && plus_s.has_translation, true);
		test::eq_approx(plus_s.translation.y, 0.3f, delta: 1e-4f);
		test::eq_approx(math::abs(plus_s.rotation.dot(mesh::euler_deg_to_quat({ 0, 90, 0 }))), 1.0f, delta: 1e-4f);

		// `combine(...)` with delay=0.5, speed=2.0 compresses 2s -> 1s shifted to [0.5, 1.5].
		mesh::SampledNodeTrs comb_pre = clip.sample_node("comb_p", 0.25f);
		mesh::SampledNodeTrs comb_mid = clip.sample_node("comb_p", 1.0f);
		test::eq_approx(comb_pre.scale.x, 0.9f, delta: 1e-4f);
		test::eq_approx(comb_mid.scale.x, 1.2f, delta: 1e-4f);

		// Export .glb and verify CUBICSPLINE samplers have 3 * key_count output elements.
		GlbExportStats st = glb::export_glb(&ev.scene, out_glb)!!;
		test::eq(st.animations, (sz)1);

		GltfStream stream = gltf::open(out_glb, &tracker)!!;
		defer stream.close();
		stream.load_all_buffers()!!;
		test::eq(stream.gltf.animations.len(), (sz)1);

		gltf::Animation* ga = &stream.gltf.animations[0];
		int pulse_node = kiln_scene_anim_helpers::find_node_idx(&stream.gltf, "pulse_p");
		int bob_node = kiln_scene_anim_helpers::find_node_idx(&stream.gltf, "bob_sym");
		assert(pulse_node >= 0 && bob_node >= 0, "Missing pulse_p or bob_sym node");

		gltf::Channel* ch_pulse = kiln_scene_anim_helpers::find_node_channel(ga, (uint)pulse_node, SCALE);
		gltf::Channel* ch_bob = kiln_scene_anim_helpers::find_node_channel(ga, (uint)bob_node, TRANSLATION);
		assert(ch_pulse != null && ch_bob != null, "Missing CUBICSPLINE channels");

		gltf::AnimationSampler sp_pulse = ga.samplers[ch_pulse.sampler];
		gltf::AnimationSampler sp_bob = ga.samplers[ch_bob.sampler];
		test::eq(sp_pulse.interpolation, gltf::Interpolation.CUBICSPLINE);
		test::eq(sp_bob.interpolation, gltf::Interpolation.CUBICSPLINE);

		gltf::Accessor in_pulse = stream.gltf.accessors[sp_pulse.input];
		gltf::Accessor out_pulse = stream.gltf.accessors[sp_pulse.output];
		test::eq(out_pulse.count, in_pulse.count * 3);
		for (sz i = 0; i < out_pulse.count; i++)
		{
			Vec3 v = stream.@cast_buffer(out_pulse, i, Vec3);
			test::eq(math::is_finite(v.x) && math::is_finite(v.y) && math::is_finite(v.z), true);
		}
		// Middle key (t = 0.5*dur = 1.0s): value slot is at index 1*3 + 1 = 4 -> 1.4.
		Vec3 peak_val = stream.@cast_buffer(out_pulse, 4, Vec3);
		test::eq_approx(peak_val.x, 1.4f, delta: 1e-4f);

		gltf::Accessor in_bob = stream.gltf.accessors[sp_bob.input];
		gltf::Accessor out_bob = stream.gltf.accessors[sp_bob.output];
		test::eq(out_bob.count, in_bob.count * 3);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_multi_clip_prop_and_material_anim()
{
	String out_glb = "/tmp/kiln_scene_anim_prop_mat.glb";
	defer (void)file::delete(out_glb);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"anim open  { duration = 0.7; loop = false; ease = \"in_out\"; rot = [(0.0, (0, 0, 0)), (0.7, (0, 95, 0))] }\n"
			"anim close { duration = 0.5; loop = false; ease = \"in_out\"; rot = [(0.0, (0, 95, 0)), (0.5, (0, 0, 0))] }\n"
			"door_leaf = box(0.9, 2.1, 0.08) | move(0.45, 1.05, 0) | anim(open, pivot=(0, 0, 0)) | anim(close)\n"
			"material water {\n"
			"  pbr(color=(0.1, 0.4, 0.8), rough=0.15, tileable=true)\n"
			"} | anim(scroll_uv(speed=(0, -0.5), duration=2.0), clip=\"flow\")\n"
			"material sign_m {\n"
			"  pbr(color=(1, 1, 1), emissive=(1, 0.5, 0), unlit=true, tileable=true)\n"
			"} | anim(fade(from=1.0, to=0.2, duration=2.0, hold=0.5) + pulse_emissive(min=1.0, max=4.0, duration=2.0) + cycle_color([\"#ff0000\", \"#00ff00\", \"#0000ff\"], duration=2.0), clip=\"flow\")\n"
			"material fb_m {\n"
			"  pbr(color=(time, 0.5, 1.0 - time), unlit=true, flipbook=(4, 2))\n"
			"} | anim(flipbook(duration=2.0), clip=\"flow\")\n"
			"pond = box(2.0, 0.1, 2.0) | move(2.5, 0, 0) | mat(water)\n"
			"sign = vfx_billboard(1.0) | move(0, 1.5, 1.0) | mat(sign_m)\n"
			"card = vfx_billboard(1.0) | move(-2.0, 1.5, 0) | mat(fb_m)\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "Multi-clip prop eval failed: %s", res.error);
		res.free();

		// Door has 2 distinct clips "open" and "close" without any clip(...) directive, plus "flow".
		test::eq(ev.scene.animations.len(), (sz)3);
		mesh::AnimClip* c_open = ev.scene.find_animation("open")!!;
		mesh::AnimClip* c_close = ev.scene.find_animation("close")!!;
		mesh::AnimClip* c_flow = ev.scene.find_animation("flow")!!;
		test::eq(c_open.loop, false);
		test::eq_approx(c_open.duration, 0.7f, delta: 1e-5f);
		test::eq(c_close.loop, false);
		test::eq_approx(c_close.duration, 0.5f, delta: 1e-5f);
		test::eq(c_flow.loop, true);
		test::eq_approx(c_flow.effective_duration(), 2.0f, delta: 1e-5f);

		// Verify speed=(0, -0.5) * 2.0s => delta (0, -1.0) and auto-inferred 4x2 flipbook (8 STEP keys).
		mesh::SampledMatAnim w_end = c_flow.sample_material("water", 1.0f);
		test::eq(w_end.has_uv_offset, true);
		test::eq_approx(w_end.uv_offset.y, -0.5f, delta: 1e-5f);
		mesh::AnimChannel* fb_ch = null;
		foreach (&ch : c_flow.channels)
		{
			if (ch.target_name == "fb_m" && ch.kind == MAT_UV_OFFSET) { fb_ch = ch; break; }
		}
		assert(fb_ch != null, "Missing flipbook channel on fb_m");
		test::eq(fb_ch.interp, mesh::AnimInterp.STEP);
		test::eq(fb_ch.keys.len(), (sz)8);

		tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
			.bake = { .res = 32, .disable_ao = true, .threads = 1 },
			.synth = { .threads = 1 },
			.skip_flat_materials = true,
		}, null, &tracker)!!;
		defer baked.free();

		GlbExportStats st = glb::export_glb(&ev.scene, out_glb, { .baked = &baked })!!;
		test::eq(st.animations, (sz)3);

		char[] raw = file::load(&tracker, out_glb)!!;
		defer alloc::free(&tracker, raw);
		Object* doc_json = kiln_scene_anim_helpers::parse_glb_bytes_json(raw, &tracker);
		defer doc_json.free();
		assert(kiln_scene_anim_helpers::json_arr_contains(doc_json, "extensionsUsed", gltf::ANIMATION_POINTER_EXTENSION),
			"Expected KHR_animation_pointer in extensionsUsed");
		assert(kiln_scene_anim_helpers::json_arr_contains(doc_json, "extensionsUsed", gltf::TEXTURE_TRANSFORM_EXTENSION),
			"Expected KHR_texture_transform in extensionsUsed");
		assert(kiln_scene_anim_helpers::json_arr_contains(doc_json, "extensionsUsed", gltf::EMISSIVE_STRENGTH_EXTENSION),
			"Expected KHR_materials_emissive_strength in extensionsUsed");

		GltfStream stream = gltf::open_bytes(raw, "prop_mat.glb", &tracker)!!;
		defer stream.close();
		stream.load_all_buffers()!!;

		test::eq(stream.gltf.animations.len(), (sz)3);
		gltf::Animation g_open = stream.gltf.find_animation("open")!!;
		gltf::Animation g_close = stream.gltf.find_animation("close")!!;
		gltf::Animation g_flow = stream.gltf.find_animation("flow")!!;
		test::eq(g_open.channels.len(), (sz)1);
		test::eq(g_close.channels.len(), (sz)1);
		test::gt(g_flow.channels.len(), (sz)4);

		// All pointer channels inside "flow" resolve cleanly via KHR_animation_pointer.
		bool saw_pointer = false;
		foreach (&ch : g_flow.channels)
		{
			if (ch.target.path == gltf::AnimationProperty.POINTER)
			{
				saw_pointer = true;
				gltf::PointerTarget pt = stream.gltf.resolve_pointer(ch.target.pointer);
				defer pt.free();
				assert(pt.category == gltf::PointerCategory.MATERIAL || pt.category == gltf::PointerCategory.TEXTURE_TRANSFORM,
					"Pointer must resolve to MATERIAL or TEXTURE_TRANSFORM");
			}
		}
		assert(saw_pointer, "Expected KHR_animation_pointer channels in flow clip");
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_anim_warnings_lods_ao_and_cull_safeguards()
{
	String out_lods_glb = "/tmp/kiln_scene_anim_lods.glb";
	String out_cycle_glb = "/tmp/kiln_scene_anim_cycle.glb";
	defer (void)file::delete(out_lods_glb);
	defer (void)file::delete(out_cycle_glb);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		// 1. Unset origin pivot warning on off-origin mesh + boolean/merge drop warnings.
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			lang::EvalResult warn_res = ev.eval(
				"off_spin = extrude2d([(2, 0), (3, 0), (3, 1), (2, 1)], 1.0) | anim(spin(axis=y, duration=2.0))\n"
				"_blades = box(2.0, 0.2, 0.2) | anim(spin(axis=z, duration=2.0))\n"
				"_tower  = box(0.6, 2.0, 0.6)\n"
				"added   = add(_blades, _tower)\n"
				"merged  = merge(_blades, _tower) | move(3.0, 0.0, 0.0)\n"
			);
			assert(warn_res.ok, "Warning script eval failed: %s", warn_res.error);
			assert(kiln_scene_anim_helpers::warnings_contain(warn_res.warnings.array_view(), "origin (0,0,0) pivot"),
				"Expected unset origin pivot warning for off-origin rotating mesh");
			assert(kiln_scene_anim_helpers::warnings_contain(warn_res.warnings.array_view(), "dropped by boolean/merge op"),
				"Expected boolean/merge drop warning when combining animated mesh");
			warn_res.free();
		}

		// 2. Animated --lods 2 exports a single animated parent node wrapping LOD0 and LOD1 children (both unbaked & baked).
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			lang::EvalResult lod_res = ev.eval(
				"material lod_m = pbr(color=\"#8899aa\", rough=0.6) | bump(0.02 * fbm(3, 2))\n"
				"spinner = sphere(0.6, segs=24, rings=16) | pivot(center) | mat(lod_m) | anim(spin(axis=y, duration=2.0))\n"
			);
			assert(lod_res.ok, "LOD eval failed: %s", lod_res.error);
			lod_res.free();

			GlbExportStats st = glb::export_glb(&ev.scene, out_lods_glb, { .lods = 2 })!!;
			test::eq(st.animations, (sz)1);

			tex::BakedScene baked_lods = tex::bake_scene(&ev.scene, &ev.tex_programs, {
				.bake = { .res = 32, .disable_ao = true, .threads = 1 },
				.synth = { .threads = 1 },
				.lods = 2,
			}, null, &tracker)!!;
			defer baked_lods.free();
			String out_baked_lods = "/tmp/kiln_scene_anim_lods_baked.glb";
			defer (void)file::delete(out_baked_lods);
			GlbExportStats st_b = glb::export_glb(&ev.scene, out_baked_lods, { .baked = &baked_lods, .lods = 2 })!!;
			test::eq(st_b.animations, (sz)1);

			String[2] lod_glbs = { out_lods_glb, out_baked_lods };
			foreach (lg : lod_glbs)
			{
				GltfStream stream = gltf::open(lg, &tracker)!!;
				defer stream.close();
				stream.load_all_buffers()!!;

				int parent_idx = kiln_scene_anim_helpers::find_node_idx(&stream.gltf, "spinner");
				assert(parent_idx >= 0, "Expected animated LOD parent node 'spinner'");
				gltf::Node* parent = &stream.gltf.nodes[(sz)parent_idx];
				test::eq(parent.mesh, -1);
				test::eq(parent.children.len(), (sz)2);
				int lod0_idx = kiln_scene_anim_helpers::find_child_node_idx(&stream.gltf, (uint)parent_idx, "spinner_LOD0");
				int lod1_idx = kiln_scene_anim_helpers::find_child_node_idx(&stream.gltf, (uint)parent_idx, "spinner_LOD1");
				assert(lod0_idx >= 0 && lod1_idx >= 0, "Expected spinner_LOD0 and spinner_LOD1 children");
				test::ge(stream.gltf.nodes[(sz)lod0_idx].mesh, 0);
				test::ge(stream.gltf.nodes[(sz)lod1_idx].mesh, 0);

				test::eq(stream.gltf.animations.len(), (sz)1);
				test::eq(stream.gltf.animations[0].channels.len(), (sz)1);
				test::eq(stream.gltf.animations[0].channels[0].target.node, (uint)parent_idx);
			}
		}

		// 3. Contact culling skips animated parts and never lets animated parts cull static neighbors.
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			lang::EvalResult cull_res = ev.eval(
				"static_base = box(2, 1, 2)\n"
				"moving_lid  = box(1, 1, 1) | move(0, 1.0, 0) | pivot(center) | anim(bob(amp=0.5, axis=y, duration=2.0))\n"
				"static_lid  = box(1, 1, 1) | move(0, 1.0, 0)\n"
			);
			assert(cull_res.ok, "Cull eval failed: %s", cull_res.error);
			cull_res.free();

			mesh::PolyMesh w_anim_lid = ev.scene.parts[1].mesh.clone(&tracker);
			defer w_anim_lid.free();
			mesh::CullStats cs_anim_lid = mesh::cull_scene_part_contacts(&ev.scene, 1, &w_anim_lid);
			test::eq(cs_anim_lid.faces_after, cs_anim_lid.faces_before);

			mesh::PolyMesh w_stat_lid = ev.scene.parts[2].mesh.clone(&tracker);
			defer w_stat_lid.free();
			mesh::CullStats cs_stat_lid = mesh::cull_scene_part_contacts(&ev.scene, 2, &w_stat_lid);
			test::lt(cs_stat_lid.faces_after, cs_stat_lid.faces_before);

			// Verify static_base against ONLY animated moving_lid does not cull static_base.
			ev.reset();
			lang::EvalResult pair_res = ev.eval(
				"static_base = box(2, 1, 2)\n"
				"moving_lid  = box(2, 1, 2) | move(0, 1.0, 0) | pivot(center) | anim(bob(amp=0.5, axis=y, duration=2.0))\n"
			);
			assert(pair_res.ok, "%s", pair_res.error);
			pair_res.free();
			mesh::PolyMesh w_only_base = ev.scene.parts[0].mesh.clone(&tracker);
			defer w_only_base.free();
			mesh::CullStats cs_only_base = mesh::cull_scene_part_contacts(&ev.scene, 0, &w_only_base);
			test::eq(cs_only_base.faces_after, cs_only_base.faces_before);
		}

		// 4. Cross-part AO baking excludes animated blade from darkening static wall right behind it.
		{
			double avg_ao_anim = 0.0;
			uint min_ao_anim = 0;
			double avg_ao_static = 0.0;
			uint min_ao_static = 0;
			kiln_scene_anim_helpers::bake_wall_ao_stats(true, &avg_ao_anim, &min_ao_anim, &tracker);
			kiln_scene_anim_helpers::bake_wall_ao_stats(false, &avg_ao_static, &min_ao_static, &tracker);
			test::gt(min_ao_anim, min_ao_static + 40u);
			test::gt(avg_ao_anim, avg_ao_static + 10.0);
		}

		// 5. Full eval + bake + glb export cycle leaks 0 bytes.
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			lang::EvalResult res = ev.eval(
				"clip(\"cycle\")\n"
				"material glow = pbr(color=(0.9, 0.3, 0.1), emissive=(1.0, 0.4, 0.1), tileable=true)\n"
				"  | anim(scroll_uv(delta=(0, -1), duration=1.5) + pulse_emissive(min=1.0, max=3.5, duration=1.5))\n"
				"anim rig_motion = sway(angle=15, axis=z, duration=1.5)\n"
				"_core = sphere(0.4) | pivot(center) | mat(glow)\n"
				"rig = group(core=_core) | anim(rig_motion)\n"
			);
			assert(res.ok, "Cycle eval failed: %s", res.error);
			res.free();

			tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
				.bake = { .res = 32, .ao_samples = 8, .threads = 1 },
				.synth = { .threads = 1 },
			}, null, &tracker)!!;
			defer baked.free();

			GlbExportStats st = glb::export_glb(&ev.scene, out_cycle_glb, { .baked = &baked })!!;
			test::eq(st.animations, (sz)1);
		}
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_off_origin_anim_pivot_warnings()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		String[*] warn_scripts = {
			"g = box(0.2) | move(0, 3, 1) | anim(spin(axis=\"z\"))\n",
			"g = box(0.2) | anim(spin(axis=\"z\")) | move(0, 3, 1)\n",
			"g = group(gear = box(0.2) | move(0, 3, 1) | anim(spin(axis=\"z\")))\n",
			"g = instances(box(0.2) | move(0, 3, 1) | anim(spin(axis=\"z\")), [(0, 0, 0)])\n",
		};
		foreach (i, sc : warn_scripts)
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			lang::EvalResult res = ev.eval(sc);
			assert(res.ok, "Warn case %d eval failed: %s", i, res.error);
			assert(kiln_scene_anim_helpers::warnings_contain(res.warnings.array_view(), "origin (0,0,0) pivot"),
				"Expected origin (0,0,0) pivot warning for case %d", i);
			res.free();
		}

		String[*] quiet_scripts = {
			"g = box(0.2) | move(0, 3, 1) | anim(spin(axis=\"z\"), pivot=center)\n",
			"g = box(0.2) | move(0, 3, 1) | anim(spin(axis=\"z\")) | pivot(center)\n",
			"pivot(center)\ng = box(0.2) | move(0, 3, 1) | anim(spin(axis=\"z\"))\n",
			"g = box(0.2) | anim(spin(axis=\"z\"))\n",
		};
		foreach (i, sc : quiet_scripts)
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			lang::EvalResult res = ev.eval(sc);
			assert(res.ok, "Quiet case %d eval failed: %s", i, res.error);
			test::eq(res.warnings.len(), (sz)0);
			res.free();
		}
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_clip_adopts_imported_implicit_default_bindings()
{
	String kit_imp_path = "/tmp/kiln_town_square_kit_implicit.kiln";
	String kit_exp_path = "/tmp/kiln_town_square_kit_explicit.kiln";
	defer (void)file::delete(kit_imp_path);
	defer (void)file::delete(kit_exp_path);

	file::save(kit_imp_path, (char[])(
		"material water_fountain = pbr(\"#3388aa\", rough=0.15) | anim(scroll_uv(delta=(0, 0.25), duration=2.0))\n"
		"_kit_spinner = box(0.3) | anim(spin(axis=y, duration=2.0))\n"
	))!!;
	file::save(kit_exp_path, (char[])(
		"material water_fountain = pbr(\"#3388aa\", rough=0.15) | anim(scroll_uv(delta=(0, 0.25), duration=2.0), clip=\"default\")\n"
	))!!;

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		// 1. Imported implicit "default" material & helper bindings are adopted by clip("town_idle") with 0 warnings.
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();
			ev.set_base_dir("/tmp");

			lang::EvalResult res = ev.eval(
				"import \"kiln_town_square_kit_implicit.kiln\"\n"
				"clip(\"town_idle\")\n"
				"weather_vane = box(0.2) | anim(spin(axis=y, duration=2.0))\n"
				"fountain_pool = box(2.0, 0.2, 2.0) | mat(water_fountain)\n"
				"kit_prop = _kit_spinner | move(3, 0, 0) | pivot(center)\n"
			);
			assert(res.ok, "Kit adoption eval failed: %s", res.error);
			test::eq(res.warnings.len(), (sz)0);
			res.free();

			test::eq(ev.scene.animations.len(), (sz)1);
			test::eq(@ok(ev.scene.find_animation("default")), false);
			mesh::AnimClip* clip = ev.scene.find_animation("town_idle")!!;
			test::eq(clip.channels.len(), (sz)3);

			bool saw_mat = false;
			bool saw_vane = false;
			bool saw_prop = false;
			foreach (&ch : clip.channels)
			{
				if (ch.target_name == "water_fountain" && ch.kind == mesh::AnimTargetKind.MAT_UV_OFFSET) saw_mat = true;
				if (ch.target_name == "weather_vane" && ch.kind == mesh::AnimTargetKind.NODE_ROTATION) saw_vane = true;
				if (ch.target_name == "kit_prop" && ch.kind == mesh::AnimTargetKind.NODE_ROTATION) saw_prop = true;
			}
			assert(saw_mat && saw_vane && saw_prop, "Expected material UV track and both node tracks in town_idle");

			// A later clip("walk") must NOT steal bindings already adopted by "town_idle".
			lang::EvalResult res2 = ev.eval(
				"clip(\"walk\")\n"
				"walker = box(0.4) | move(-3, 0, 0) | pivot(center) | anim(bob(amp=0.2, duration=1.0))\n"
			);
			assert(res2.ok, "Second clip eval failed: %s", res2.error);
			test::eq(res2.warnings.len(), (sz)0);
			res2.free();

			test::eq(ev.scene.animations.len(), (sz)2);
			test::eq(ev.scene.find_animation("town_idle")!!.channels.len(), (sz)3);
			test::eq(ev.scene.find_animation("walk")!!.channels.len(), (sz)1);
		}

		// 2. Explicit clip="default" is NEVER overwritten by clip("town_idle").
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();
			ev.set_base_dir("/tmp");

			lang::EvalResult res = ev.eval(
				"import \"kiln_town_square_kit_explicit.kiln\"\n"
				"clip(\"town_idle\")\n"
				"weather_vane = box(0.2) | anim(spin(axis=y, duration=2.0))\n"
				"fountain_pool = box(2.0, 0.2, 2.0) | mat(water_fountain)\n"
			);
			assert(res.ok, "Explicit default eval failed: %s", res.error);
			test::eq(res.warnings.len(), (sz)0);
			res.free();

			test::eq(ev.scene.animations.len(), (sz)2);
			mesh::AnimClip* c_def = ev.scene.find_animation("default")!!;
			mesh::AnimClip* c_idle = ev.scene.find_animation("town_idle")!!;
			test::eq(c_def.channels.len(), (sz)1);
			test::eq(c_def.channels[0].target_name, "water_fountain");
			test::eq(c_idle.channels.len(), (sz)1);
			test::eq(c_idle.channels[0].target_name, "weather_vane");
		}

		// 3. adopt_default=false preserves earlier implicit "default" bindings; clearing rejects adopt_default.
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();
			ev.set_base_dir("/tmp");

			lang::EvalResult res = ev.eval(
				"import \"kiln_town_square_kit_implicit.kiln\"\n"
				"clip(\"town_idle\", adopt_default=false)\n"
				"weather_vane = box(0.2) | anim(spin(axis=y, duration=2.0))\n"
				"fountain_pool = box(2.0, 0.2, 2.0) | mat(water_fountain)\n"
			);
			assert(res.ok, "adopt_default=false eval failed: %s", res.error);
			res.free();

			test::eq(ev.scene.animations.len(), (sz)2);
			mesh::AnimClip* c_def = ev.scene.find_animation("default")!!;
			mesh::AnimClip* c_idle = ev.scene.find_animation("town_idle")!!;
			test::eq(c_def.channels.len(), (sz)1);
			test::eq(c_def.channels[0].target_name, "water_fountain");
			test::eq(c_idle.channels.len(), (sz)1);
			test::eq(c_idle.channels[0].target_name, "weather_vane");

			lang::EvalResult bad_clear = ev.eval("clip(none, adopt_default=false)\n");
			test::eq(bad_clear.ok, false);
			bad_clear.free();
		}

		// 4. Imported implicit "default" binding alongside explicit clip="..." without clip(...) warns.
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();
			ev.set_base_dir("/tmp");

			lang::EvalResult res = ev.eval(
				"import \"kiln_town_square_kit_implicit.kiln\"\n"
				"weather_vane = box(0.2) | anim(spin(axis=y, duration=2.0), clip=\"town_idle\")\n"
				"fountain_pool = box(2.0, 0.2, 2.0) | mat(water_fountain)\n"
			);
			assert(res.ok, "Stray default warning eval failed: %s", res.error);
			assert(kiln_scene_anim_helpers::warnings_contain(
				res.warnings.array_view(),
				"clip 'default' contains implicit animation binding(s)"
			), "Expected stray default clip warning");
			res.free();

			test::eq(ev.scene.animations.len(), (sz)2);
		}
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
