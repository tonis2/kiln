module kiln_debug_cam_helpers;

import std::math;
import image;
import kiln::kmath;
import kiln::mesh;
import kiln::preview;
import kiln::tex;

fn PolyMesh make_box_mesh(Vec3d center, Vec3d half_size, MatId mat = 0)
{
	PolyMesh box = mesh::prim_box(half_size.x * 2.0, half_size.y * 2.0, half_size.z * 2.0, mem)!!;
	box.transform(kmath::mat4d_translate(center));
	box.set_material(mat);
	return box;
}

fn PolyMesh make_tagged_figure(Allocator allocator = mem)
{
	PolyMesh head = mesh::prim_sphere(0.12, 16, 10, mem)!!;
	defer head.free();
	mesh::op_move(&head, 0.0, 1.66, 0.0);
	head.set_region_tag("head");

	PolyMesh chest = mesh::prim_box(0.36, 0.42, 0.22, mem)!!;
	defer chest.free();
	mesh::op_move(&chest, 0.0, 1.24, 0.0);
	chest.set_region_tag("chest");

	PolyMesh arm_l = mesh::prim_box(0.11, 0.48, 0.11, mem)!!;
	defer arm_l.free();
	mesh::op_move(&arm_l, -0.28, 1.18, 0.0);
	arm_l.set_region_tag("upper_arm");

	PolyMesh arm_r = mesh::prim_box(0.11, 0.48, 0.11, mem)!!;
	defer arm_r.free();
	mesh::op_move(&arm_r, 0.28, 1.18, 0.0);
	arm_r.set_region_tag("upper_arm");

	PolyMesh thigh_l = mesh::prim_box(0.14, 0.56, 0.14, mem)!!;
	defer thigh_l.free();
	mesh::op_move(&thigh_l, -0.11, 0.60, 0.0);
	thigh_l.set_region_tag("thigh");

	PolyMesh foot_l = mesh::prim_box(0.12, 0.10, 0.24, mem)!!;
	defer foot_l.free();
	mesh::op_move(&foot_l, -0.11, 0.05, 0.04);
	foot_l.set_region_tag("foot_l");

	PolyMesh foot_r = mesh::prim_box(0.12, 0.10, 0.24, mem)!!;
	defer foot_r.free();
	mesh::op_move(&foot_r, 0.11, 0.05, 0.04);
	foot_r.set_region_tag("foot_r");

	PolyMesh[7] parts = { head, chest, arm_l, arm_r, thigh_l, foot_l, foot_r };
	return mesh::op_merge(parts[..], allocator);
}

fn bool is_studio_bg(Image* img, uint x, uint y)
{
	sz off = ((sz)y * (sz)img.width + (sz)x) * img.bytes_per_pixel();
	int r = (int)img.pixels[off + 0];
	int g = (int)img.pixels[off + 1];
	int b = (int)img.pixels[off + 2];
	return r >= 34 && r <= 60 && g >= 38 && g <= 67 && b >= 46 && b <= 80 && (b > r);
}

fn int pixel_luma(Image* img, uint x, uint y)
{
	sz off = ((sz)y * (sz)img.width + (sz)x) * img.bytes_per_pixel();
	return (int)img.pixels[off + 0] * 21 + (int)img.pixels[off + 1] * 72 + (int)img.pixels[off + 2] * 7;
}

fn sz count_fg_rect(Image* img, uint x0, uint y0, uint w, uint h)
{
	sz count = 0;
	for (uint dy = 0; dy < h; dy++)
	{
		for (uint dx = 0; dx < w; dx++)
		{
			if (!is_studio_bg(img, x0 + dx, y0 + dy)) count++;
		}
	}
	return count;
}

fn sz count_diff_rect(Image* img, uint ax0, uint ay0, uint bx0, uint by0, uint w, uint h, int threshold)
{
	sz bpp = img.bytes_per_pixel();
	sz diff = 0;
	for (uint dy = 0; dy < h; dy++)
	{
		for (uint dx = 0; dx < w; dx++)
		{
			sz oa = ((sz)(ay0 + dy) * (sz)img.width + (sz)(ax0 + dx)) * bpp;
			sz ob = ((sz)(by0 + dy) * (sz)img.width + (sz)(bx0 + dx)) * bpp;
			int dr = math::abs((int)img.pixels[oa + 0] - (int)img.pixels[ob + 0]);
			int dg = math::abs((int)img.pixels[oa + 1] - (int)img.pixels[ob + 1]);
			int db = math::abs((int)img.pixels[oa + 2] - (int)img.pixels[ob + 2]);
			if (dr + dg + db >= threshold) diff++;
		}
	}
	return diff;
}

fn sz count_diff_images(Image* a, Image* b, int threshold)
{
	sz bpp = a.bytes_per_pixel();
	sz total = (sz)a.width * (sz)a.height;
	sz diff = 0;
	for (sz i = 0; i < total; i++)
	{
		sz o = i * bpp;
		int dr = math::abs((int)a.pixels[o + 0] - (int)b.pixels[o + 0]);
		int dg = math::abs((int)a.pixels[o + 1] - (int)b.pixels[o + 1]);
		int db = math::abs((int)a.pixels[o + 2] - (int)b.pixels[o + 2]);
		if (dr + dg + db >= threshold) diff++;
	}
	return diff;
}

fn tex::BakedScene make_normal_ao_baked_sphere(PolyMesh* src, String part_name, MatId mat_id, uint tex_res)
{
	PolyMesh work = src.clone(mem);
	work.set_material(mat_id);
	mesh::op_uv_unwrap(&work, 45.0, 0.01)!!;
	Vec3d pivot = work.pivot;
	TriMesh tri = work.triangulate(mem);
	work.free();
	mesh::compute_tangents(&tri);

	sz count = (sz)tex_res * (sz)tex_res;
	tex::BakedPbrTextures btex = {
		.allocator = mem,
		.width = tex_res,
		.height = tex_res,
		.albedo_rgba = alloc::new_array(mem, char, count * 4),
		.orm_rgb = alloc::new_array(mem, char, count * 3),
		.normal_rgb = alloc::new_array(mem, char, count * 3),
		.uv_scale = { 1.0f, 1.0f },
		.ior = 1.5f,
	};
	for (sz i = 0; i < count; i++)
	{
		// Bright green albedo to prove CLAY ignores baked albedo map.
		btex.albedo_rgba[i * 4 + 0] = 20;
		btex.albedo_rgba[i * 4 + 1] = 240;
		btex.albedo_rgba[i * 4 + 2] = 30;
		btex.albedo_rgba[i * 4 + 3] = 255;

		// Strong AO darkening (R = 80/255) and tilted normal map.
		btex.orm_rgb[i * 3 + 0] = 80;
		btex.orm_rgb[i * 3 + 1] = 200;
		btex.orm_rgb[i * 3 + 2] = 0;

		btex.normal_rgb[i * 3 + 0] = 210;
		btex.normal_rgb[i * 3 + 1] = 128;
		btex.normal_rgb[i * 3 + 2] = 215;
	}

	tex::BakedPart bpart = {
		.part_name = part_name.copy(mem),
		.pivot = pivot,
		.tri = tri,
	};
	bpart.mat_ids.init(mem);
	bpart.textures.init(mem);
	bpart.mat_ids.push(mat_id);
	bpart.textures.push(btex);

	tex::BakedScene bs;
	bs.init(mem);
	bs.parts.push(bpart);
	bs.part_map[bpart.part_name] = 0;
	return bs;
}

module kiln_debug_camera_import_test @test;

import std::collections::list;
import std::core::mem::allocators;
import std::core::test;
import std::io::file;
import std::math;
import image;
import kiln::glb;
import kiln::kmath;
import kiln::mesh;
import kiln::preview;
import kiln::tex;
import kiln_debug_cam_helpers;

fn void test_parse_ring_clay_and_camera_helpers()
{
	test::eq(preview::parse_view("ring")!!, PreviewView.RING);
	test::eq(preview::parse_view("RING")!!, PreviewView.RING);
	test::eq(preview::parse_view("turntable")!!, PreviewView.RING);
	test::eq(preview::parse_view("Turntable")!!, PreviewView.RING);

	test::eq(preview::parse_channel("clay")!!, PreviewChannel.CLAY);
	test::eq(preview::parse_channel("CLAY")!!, PreviewChannel.CLAY);
	test::eq(preview::parse_channel("matcap")!!, PreviewChannel.CLAY);
	test::eq(preview::parse_channel("MatCap")!!, PreviewChannel.CLAY);

	Vec3f v;
	test::eq(preview::parse_vec3f_csv("1.5, -2.0, 0.25", &v), true);
	test::eq_approx(v.x, 1.5f, delta: 1e-5);
	test::eq_approx(v.y, -2.0f, delta: 1e-5);
	test::eq_approx(v.z, 0.25f, delta: 1e-5);
	test::eq(preview::parse_vec3f_csv("", &v), false);
	test::eq(preview::parse_vec3f_csv("1,2", &v), false);
	test::eq(preview::parse_vec3f_csv("1,2,3,4", &v), false);
	test::eq(preview::parse_vec3f_csv("1,,3", &v), false);
	test::eq(preview::parse_vec3f_csv("1,foo,3", &v), false);

	Vec3f c;
	float r = -1.0f;
	test::eq(preview::parse_focus_sphere("0, 1.2, -0.5 : 0.35", &c, &r), true);
	test::eq_approx(c.x, 0.0f, delta: 1e-5);
	test::eq_approx(c.y, 1.2f, delta: 1e-5);
	test::eq_approx(c.z, -0.5f, delta: 1e-5);
	test::eq_approx(r, 0.35f, delta: 1e-5);

	test::eq(preview::parse_focus_sphere("0.5, 1.0, 2.0", &c, &r), true);
	test::eq_approx(c.x, 0.5f, delta: 1e-5);
	test::eq_approx(r, 0.0f, delta: 1e-5);

	test::eq(preview::parse_focus_sphere("0,1,2:0", &c, &r), false);
	test::eq(preview::parse_focus_sphere("0,1,2:-0.5", &c, &r), false);
	test::eq(preview::parse_focus_sphere("0,1,2:", &c, &r), false);
	test::eq(preview::parse_focus_sphere(":0.5", &c, &r), false);
	test::eq(preview::parse_focus_sphere("chest", &c, &r), false);
}

fn void test_clay_channel_ignores_albedo_and_shades_form()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId neon_green = scene.upsert_material({
		.name = "neon_green",
		.base_color = { 0.05f, 0.98f, 0.08f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.95f,
		.unlit = true,
	});
	PolyMesh sphere = mesh::prim_sphere(0.8, 32, 20, mem)!!;
	sphere.smooth_shading = true;
	sphere.set_material(neon_green);
	scene.set_part("sphere", sphere);

	Image albedo_img = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.channel = ALBEDO,
	}, mem)!!;
	defer albedo_img.free();

	Image clay_img = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.channel = CLAY,
	}, mem)!!;
	defer clay_img.free();

	// Center pixel in ALBEDO is bright green, while CLAY renders neutral warm clay with directional contrast.
	sz bpp = clay_img.bytes_per_pixel();
	sz ctr = ((sz)64 * (sz)clay_img.width + (sz)64) * bpp;
	test::gt((int)albedo_img.pixels[ctr + 1], (int)albedo_img.pixels[ctr + 0] + 150);

	int clay_r = (int)clay_img.pixels[ctr + 0];
	int clay_g = (int)clay_img.pixels[ctr + 1];
	int clay_b = (int)clay_img.pixels[ctr + 2];
	test::ge(clay_r, clay_g);
	test::ge(clay_g, clay_b);
	test::lt(clay_r - clay_b, 40);
	test::gt(clay_r, 90);

	int min_lum = 1000000;
	int max_lum = -1;
	for (uint y = 0; y < clay_img.height; y++)
	{
		for (uint x = 0; x < clay_img.width; x++)
		{
			if (kiln_debug_cam_helpers::is_studio_bg(&clay_img, x, y)) continue;
			int lum = kiln_debug_cam_helpers::pixel_luma(&clay_img, x, y);
			if (lum < min_lum) min_lum = lum;
			if (lum > max_lum) max_lum = lum;
		}
	}
	test::gt(max_lum - min_lum, 3000);

	// CLAY + wireframe overlay works cleanly.
	Image clay_wire = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.channel = CLAY,
		.wireframe = true,
	}, mem)!!;
	defer clay_wire.free();
	test::gt(kiln_debug_cam_helpers::count_diff_images(&clay_img, &clay_wire, 12), (sz)150);

	// CLAY honors baked normal map and AO while ignoring baked green albedo.
	PolyMesh sphere_src = mesh::prim_sphere(0.8, 32, 20, mem)!!;
	defer sphere_src.free();
	sphere_src.smooth_shading = true;
	tex::BakedScene baked = kiln_debug_cam_helpers::make_normal_ao_baked_sphere(&sphere_src, "sphere", neon_green, 8);
	defer baked.free();

	Image clay_baked = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
		.channel = CLAY,
	}, mem)!!;
	defer clay_baked.free();
	int baked_r = (int)clay_baked.pixels[ctr + 0];
	int baked_g = (int)clay_baked.pixels[ctr + 1];
	test::ge(baked_r, baked_g); // still warm clay, not green
	test::gt(kiln_debug_cam_helpers::count_diff_images(&clay_img, &clay_baked, 10), (sz)1000);
}

fn void test_orbit_camera_and_free_look_at()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId red = scene.upsert_material({ .name = "red", .base_color = { 0.85f, 0.2f, 0.2f, 1.0f }, .roughness = 0.5f });
	MatId blue = scene.upsert_material({ .name = "blue", .base_color = { 0.2f, 0.35f, 0.9f, 1.0f }, .roughness = 0.5f });

	scene.set_part("center_box", kiln_debug_cam_helpers::make_box_mesh({ 0.0, 0.5, 0.0 }, { 0.4, 0.5, 0.3 }, red));
	scene.set_part("side_arm", kiln_debug_cam_helpers::make_box_mesh({ 0.9, 0.8, 0.0 }, { 0.2, 0.2, 0.2 }, blue));

	// Ortho orbit at yaw=0 matches FRONT preset; yaw=90 matches RIGHT preset.
	Image front_preset = preview::render_scene_image(&scene, { .view = FRONT, .width = 128, .height = 128 }, mem)!!;
	defer front_preset.free();
	Image yaw_0 = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.has_cam_yaw = true,
		.cam_yaw_deg = 0.0f,
	}, mem)!!;
	defer yaw_0.free();
	test::eq(kiln_debug_cam_helpers::count_diff_images(&front_preset, &yaw_0, 1), (sz)0);

	Image right_preset = preview::render_scene_image(&scene, { .view = RIGHT, .width = 128, .height = 128 }, mem)!!;
	defer right_preset.free();
	Image yaw_90 = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.has_cam_yaw = true,
		.cam_yaw_deg = 90.0f,
	}, mem)!!;
	defer yaw_90.free();
	test::eq(kiln_debug_cam_helpers::count_diff_images(&right_preset, &yaw_90, 2), (sz)0);

	// Zoom=2.0 fills noticeably more pixels than zoom=1.0.
	Image iso_1x = preview::render_scene_image(&scene, {
		.view = ISO,
		.width = 128,
		.height = 128,
		.has_cam_yaw = true,
		.cam_yaw_deg = 30.0f,
		.has_cam_pitch = true,
		.cam_pitch_deg = 15.0f,
	}, mem)!!;
	defer iso_1x.free();
	Image iso_2x = preview::render_scene_image(&scene, {
		.view = ISO,
		.width = 128,
		.height = 128,
		.has_cam_yaw = true,
		.cam_yaw_deg = 30.0f,
		.has_cam_pitch = true,
		.cam_pitch_deg = 15.0f,
		.cam_zoom = 2.0f,
	}, mem)!!;
	defer iso_2x.free();
	test::gt(kiln_debug_cam_helpers::count_fg_rect(&iso_2x, 0, 0, 128, 128),
		kiln_debug_cam_helpers::count_fg_rect(&iso_1x, 0, 0, 128, 128) + 1500);

	// Explicit cam_dist & cam_fov_deg control framing scale.
	Image dist_close = preview::render_scene_image(&scene, {
		.view = ISO,
		.width = 128,
		.height = 128,
		.cam_dist = 2.0f,
		.cam_fov_deg = 35.0f,
	}, mem)!!;
	defer dist_close.free();
	Image dist_far = preview::render_scene_image(&scene, {
		.view = ISO,
		.width = 128,
		.height = 128,
		.cam_dist = 4.5f,
		.cam_fov_deg = 35.0f,
	}, mem)!!;
	defer dist_far.free();
	test::gt(kiln_debug_cam_helpers::count_fg_rect(&dist_close, 0, 0, 128, 128),
		kiln_debug_cam_helpers::count_fg_rect(&dist_far, 0, 0, 128, 128) + 1500);

	// Explicit cam_pos + cam_target aims at the side arm.
	Image free_look = preview::render_scene_image(&scene, {
		.view = ISO,
		.width = 128,
		.height = 128,
		.has_cam_pos = true,
		.cam_pos = { 0.9f, 0.8f, 1.2f },
		.has_cam_target = true,
		.cam_target = { 0.9f, 0.8f, 0.0f },
	}, mem)!!;
	defer free_look.free();
	test::eq(kiln_debug_cam_helpers::is_studio_bg(&free_look, 64, 64), false);
	// Center pixel hits the blue side_arm, not the red center_box.
	sz ctr = ((sz)64 * 128 + 64) * 3;
	test::gt((int)free_look.pixels[ctr + 2], (int)free_look.pixels[ctr + 0] + 40);

	// Projection override switches ISO to orthographic and FRONT to perspective.
	Image iso_ortho = preview::render_scene_image(&scene, {
		.view = ISO,
		.width = 128,
		.height = 128,
		.has_proj_override = true,
		.cam_perspective = false,
	}, mem)!!;
	defer iso_ortho.free();
	Image iso_persp = preview::render_scene_image(&scene, {
		.view = ISO,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer iso_persp.free();
	test::gt(kiln_debug_cam_helpers::count_diff_images(&iso_ortho, &iso_persp, 12), (sz)200);
}

fn void test_focus_tag_part_and_sphere()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	// 1. Tag focus on tagged figure ("head" and "chest|upper_arm").
	PolyMesh human = kiln_debug_cam_helpers::make_tagged_figure(mem);
	scene.set_part("human", human);

	Image full_front = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 160,
		.height = 160,
		.channel = CLAY,
	}, mem)!!;
	defer full_front.free();

	Image head_focus = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 160,
		.height = 160,
		.channel = CLAY,
		.focus = "head",
	}, mem)!!;
	defer head_focus.free();

	Image chest_arm_focus = preview::render_scene_image(&scene, {
		.view = ISO,
		.width = 160,
		.height = 160,
		.channel = CLAY,
		.focus = "chest|upper_arm",
	}, mem)!!;
	defer chest_arm_focus.free();

	// Focused "head" and "chest|upper_arm" fill significantly more pixels than full-body view.
	sz fg_full = kiln_debug_cam_helpers::count_fg_rect(&full_front, 0, 0, 160, 160);
	sz fg_head = kiln_debug_cam_helpers::count_fg_rect(&head_focus, 0, 0, 160, 160);
	sz fg_chest = kiln_debug_cam_helpers::count_fg_rect(&chest_arm_focus, 0, 0, 160, 160);
	test::gt(fg_head, fg_full * 2);
	test::gt(fg_chest, fg_full);

	// 2. QUAD and RING compose seamlessly with focus and pitch overrides.
	Image quad_focus = preview::render_scene_image(&scene, {
		.view = QUAD,
		.width = 160,
		.height = 160,
		.channel = CLAY,
		.focus = "head",
	}, mem)!!;
	defer quad_focus.free();
	test::gt(kiln_debug_cam_helpers::count_fg_rect(&quad_focus, 0, 0, 80, 80), (sz)800);
	test::gt(kiln_debug_cam_helpers::count_fg_rect(&quad_focus, 81, 0, 79, 80), (sz)800);

	Image ring_focus = preview::render_scene_image(&scene, {
		.view = RING,
		.width = 323,
		.height = 161,
		.channel = CLAY,
		.focus = "chest|upper_arm",
		.has_cam_pitch = true,
		.cam_pitch_deg = 20.0f,
	}, mem)!!;
	defer ring_focus.free();
	test::gt(kiln_debug_cam_helpers::count_fg_rect(&ring_focus, 0, 0, 80, 80), (sz)1000);

	// 3. Scene part-name focus and "x,y,z:r" sphere focus on a small offset prop.
	Scene prop_scene;
	prop_scene.init(mem);
	defer prop_scene.free();

	MatId stone = prop_scene.upsert_material({ .name = "stone", .base_color = { 0.5f, 0.5f, 0.55f, 1.0f }, .roughness = 0.7f });
	MatId gold = prop_scene.upsert_material({ .name = "gold", .base_color = { 0.9f, 0.7f, 0.2f, 1.0f }, .metallic = 0.9f, .roughness = 0.2f });
	prop_scene.set_part("pillar", kiln_debug_cam_helpers::make_box_mesh({ 0.0, 1.0, 0.0 }, { 0.3, 1.0, 0.3 }, stone));
	prop_scene.set_part("relic", kiln_debug_cam_helpers::make_box_mesh({ 1.2, 0.15, 0.0 }, { 0.1, 0.1, 0.1 }, gold));

	Image prop_full = preview::render_scene_image(&prop_scene, { .view = FRONT, .width = 160, .height = 160 }, mem)!!;
	defer prop_full.free();
	Image prop_part = preview::render_scene_image(&prop_scene, { .view = FRONT, .width = 160, .height = 160, .focus = "relic" }, mem)!!;
	defer prop_part.free();
	Image prop_sphere = preview::render_scene_image(&prop_scene, {
		.view = FRONT,
		.width = 160,
		.height = 160,
		.focus = "1.2,0.15,0.0:0.12",
	}, mem)!!;
	defer prop_sphere.free();

	// Center pixel of both part focus and sphere focus lands on the relic.
	test::eq(kiln_debug_cam_helpers::is_studio_bg(&prop_part, 80, 80), false);
	test::eq(kiln_debug_cam_helpers::is_studio_bg(&prop_sphere, 80, 80), false);
	sz fg_prop_full = kiln_debug_cam_helpers::count_fg_rect(&prop_full, 0, 0, 160, 160);
	sz fg_prop_part = kiln_debug_cam_helpers::count_fg_rect(&prop_part, 0, 0, 160, 160);
	test::gt(fg_prop_part, fg_prop_full * 2);

	// 4. Invalid focus string returns RENDER_INVALID_FOCUS.
	test::@error(preview::render_scene_image(&prop_scene, { .view = FRONT, .focus = "missing_focus_target" }), preview::RENDER_INVALID_FOCUS);
}

fn void test_ring_contact_sheet()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	scene.set_part("torso", kiln_debug_cam_helpers::make_box_mesh({ 0.0, 0.5, 0.0 }, { 0.35, 0.5, 0.2 }));
	scene.set_part("fin", kiln_debug_cam_helpers::make_box_mesh({ 0.65, 0.75, 0.35 }, { 0.18, 0.22, 0.15 }));

	uint w = 515;
	uint h = 257;
	Image ring = preview::render_scene_image(&scene, {
		.view = RING,
		.width = w,
		.height = h,
		.channel = CLAY,
	}, mem)!!;
	defer ring.free();

	test::eq(ring.width, w);
	test::eq(ring.height, h);

	// Verify 2x4 dividers (vertical dividers at 128, 257, 386 and horizontal at 128).
	sz bpp = ring.bytes_per_pixel();
	uint[3] div_xs = { 128, 257, 386 };
	foreach (dx : div_xs)
	{
		sz o = ((sz)10 * (sz)w + (sz)dx) * bpp;
		test::eq(ring.pixels[o], (char)104);
	}
	sz ho = ((sz)128 * (sz)w + 10) * bpp;
	test::eq(ring.pixels[ho], (char)104);

	// All 8 orbit panels must contain shaded foreground geometry.
	uint[4] col_x = { 0, 129, 258, 387 };
	uint[2] row_y = { 0, 129 };
	for (sz r = 0; r < 2; r++)
	{
		for (sz c = 0; c < 4; c++)
		{
			sz fg = kiln_debug_cam_helpers::count_fg_rect(&ring, col_x[c], row_y[r], 128, 128);
			test::gt(fg, (sz)1500);
		}
	}

	// Asymmetric scene produces distinct 0 deg vs 180 deg and 90 deg vs 270 deg views.
	test::gt(kiln_debug_cam_helpers::count_diff_rect(&ring, col_x[0], row_y[0], col_x[0], row_y[1], 128, 128, 12), (sz)400);
	test::gt(kiln_debug_cam_helpers::count_diff_rect(&ring, col_x[2], row_y[0], col_x[2], row_y[1], 128, 128, 12), (sz)400);
}

fn void test_obj_import_quads_groups_uvs_negative_indices_and_mtl()
{
	String mtl_path = "/tmp/kiln_test_obj_imp.mtl";
	String obj_path = "/tmp/kiln_test_obj_imp.obj";
	defer (void)file::delete(mtl_path);
	defer (void)file::delete(obj_path);

	String mtl_text =
		"newmtl chest_mat\n"
		"Kd 0.80 0.25 0.15\n"
		"Ns 48.0\n"
		"d 0.95\n";
	file::save(mtl_path, (char[])mtl_text)!!;

	String obj_text =
		"# Test quad + ngon OBJ with groups, UVs, negative indices, and materials\n"
		"mtllib kiln_test_obj_imp.mtl\n"
		"o hero_body\n"
		"v 0.0 1.0 0.0\n"
		"v 1.0 1.0 0.0\n"
		"v 1.0 2.0 0.0\n"
		"v 0.0 2.0 0.0\n"
		"vt 0.25 0.20\n"
		"vt 0.75 0.20\n"
		"vt 0.75 0.80\n"
		"vt 0.25 0.80\n"
		"vn 0.0 0.0 1.0\n"
		"g chest\n"
		"usemtl chest_mat\n"
		"f 1/1/1 2/2/1 3/3/1 4/4/1\n"
		"v 2.0 1.0 0.0\n"
		"v 3.0 1.0 0.0\n"
		"v 3.0 2.0 0.0\n"
		"v 2.0 2.0 0.0\n"
		"g arm\n"
		"usemtl arm_unlisted\n"
		"f -4/-4 -3/-3 -2/-2 -1/-1\n"
		"v 0.0 1.0 1.0\n"
		"v 0.5 1.0 1.0\n"
		"v 0.8 1.5 1.0\n"
		"v 0.5 2.0 1.0\n"
		"v 0.0 2.0 1.0\n"
		"s off\n"
		"f -5/-4 -4/-3 -3/-2 -2/-1 -1/-1\n";
	file::save(obj_path, (char[])obj_text)!!;

	Scene scene;
	scene.init(mem);
	defer scene.free();

	ObjImportOptions opts = glb::default_obj_import_options();
	opts.scale = 2.0;
	opts.center = true;
	opts.ground = true;

	PolyMesh m = glb::import_obj(obj_path, &scene, opts, mem)!!;
	defer m.free();

	// Preserves native quads and 5-gon (3 faces total, 13 verts, 13 face_verts).
	test::eq(m.faces.len(), (sz)3);
	test::eq(m.verts.len(), (sz)13);
	test::eq(m.faces[0].count, (sz)4);
	test::eq(m.faces[1].count, (sz)4);
	test::eq(m.faces[2].count, (sz)5);
	test::eq(m.faces[2].smooth_mode, FaceSmoothMode.FLAT);

	// Verify V-flip (1.0 - 0.20 = 0.80) and UV count.
	test::eq(m.uvs.len(), m.face_verts.len());
	test::eq_approx(m.uvs[0].x, 0.25f, delta: 1e-5);
	test::eq_approx(m.uvs[0].y, 0.80f, delta: 1e-5);
	test::eq_approx(m.uvs[2].y, 0.20f, delta: 1e-5);

	// Verify RegionId tags from `g chest` and `g arm`.
	List {sz} chest_faces = mesh::select_faces(&m, mesh::make_tag_selector("chest")!!, mem);
	defer chest_faces.free();
	List {sz} arm_faces = mesh::select_faces(&m, mesh::make_tag_selector("arm")!!, mem);
	defer arm_faces.free();
	test::eq(chest_faces.len(), (sz)1);
	test::eq(chest_faces[0], (sz)0);
	test::eq(arm_faces.len(), (sz)2);
	test::eq(arm_faces[0], (sz)1);
	test::eq(arm_faces[1], (sz)2);

	// Verify scale=2.0, center XZ=0, ground min.y=0.
	Aabb3d box = m.aabb();
	test::eq_approx(box.center().x, 0.0, delta: 1e-6);
	test::eq_approx(box.center().z, 0.0, delta: 1e-6);
	test::eq_approx(box.min.y, 0.0, delta: 1e-6);
	test::eq_approx(box.max.y, 2.0, delta: 1e-6);
	test::eq_approx(box.size().x, 6.0, delta: 1e-6);

	// Verify `.mtl` Kd/d and unlisted `usemtl` upsert.
	MatId chest_mid = scene.find_material("chest_mat")!!;
	MatId arm_mid = scene.find_material("arm_unlisted")!!;
	test::eq(m.faces[0].material, chest_mid);
	test::eq(m.faces[1].material, arm_mid);
	MaterialDef cm = scene.material_of(chest_mid);
	test::eq_approx(cm.base_color.x, 0.80f, delta: 1e-4);
	test::eq_approx(cm.base_color.y, 0.25f, delta: 1e-4);
	test::eq_approx(cm.base_color.w, 0.95f, delta: 1e-4);

	// Test unified `import_mesh` dispatcher on `.obj` and `.glb`, plus error cases.
	MeshImportOptions d_opts = glb::default_mesh_import_options();
	d_opts.center = true;
	PolyMesh via_dispatch = glb::import_mesh(obj_path, null, d_opts, mem)!!;
	defer via_dispatch.free();
	test::eq(via_dispatch.faces.len(), (sz)3);
	test::eq(via_dispatch.faces[0].count, (sz)4);

	String glb_path = "/tmp/kiln_test_dispatch.glb";
	defer (void)file::delete(glb_path);
	Scene glb_src;
	glb_src.init(mem);
	defer glb_src.free();
	glb_src.set_part("crate", kiln_debug_cam_helpers::make_box_mesh({ 2.0, 1.0, 2.0 }, { 0.5, 0.5, 0.5 }));
	(void)glb::export_glb(&glb_src, glb_path)!!;

	MeshImportOptions glb_opts = glb::default_mesh_import_options();
	glb_opts.scale = 2.0;
	glb_opts.center = true;
	glb_opts.ground = true;
	PolyMesh glb_loaded = glb::import_mesh(glb_path, null, glb_opts, mem)!!;
	defer glb_loaded.free();
	Aabb3d gbox = glb_loaded.aabb();
	test::eq_approx(gbox.center().x, 0.0, delta: 1e-5);
	test::eq_approx(gbox.center().z, 0.0, delta: 1e-5);
	test::eq_approx(gbox.min.y, 0.0, delta: 1e-5);
	test::eq_approx(gbox.max.y, 2.0, delta: 1e-5);

	// Verify groups_as_tags=false and import_materials=false leave tags and materials unset.
	ObjImportOptions raw_opts = glb::default_obj_import_options();
	raw_opts.groups_as_tags = false;
	raw_opts.import_materials = false;
	PolyMesh untagged = glb::import_obj(obj_path, &scene, raw_opts, mem)!!;
	defer untagged.free();
	foreach (f : untagged.faces)
	{
		test::eq(f.region_id, (RegionId)0);
		test::eq(f.material, (MatId)0);
	}

	String empty_obj = "/tmp/kiln_test_empty.obj";
	defer (void)file::delete(empty_obj);
	file::save(empty_obj, (char[])"v 0 0 0\n")!!;
	test::@error(glb::import_obj(empty_obj), glb::IMPORT_EMPTY_MESH);
	test::@error(glb::import_obj("/tmp/does_not_exist_kiln_12345.obj"), glb::IMPORT_OPEN_FAILED);
	test::@error(glb::import_mesh("/tmp/bad_ext_kiln_12345.fbx"), glb::IMPORT_OPEN_FAILED);
}

fn void test_op_transfer_tags_spatial_and_normalized()
{
	// 1. Subdivided + non-uniformly scaled/translated box transfers top/bottom/side tags accurately.
	PolyMesh src = mesh::prim_box(1.0, 1.0, 1.0, mem)!!;
	defer src.free();
	mesh::op_set_faces_tag(&src, { .kind = ALL }, "sides");
	mesh::op_set_faces_tag(&src, { .kind = TOP }, "top_cap");
	mesh::op_set_faces_tag(&src, { .kind = BOTTOM }, "bot_cap");

	PolyMesh target = mesh::op_subsurf(&src, 1, true, 45.0, mem)!!;
	defer target.free();
	target.set_region_tag("");
	mesh::op_scale(&target, 2.5, 4.0, 1.5)!!;
	mesh::op_move(&target, 10.0, -3.0, 5.0);

	sz tagged = mesh::op_transfer_tags(&target, &src)!!;
	test::eq(tagged, target.faces.len());

	List {sz} top_hit = mesh::select_faces(&target, mesh::make_tag_selector("top_cap")!!, mem);
	defer top_hit.free();
	List {sz} bot_hit = mesh::select_faces(&target, mesh::make_tag_selector("bot_cap")!!, mem);
	defer bot_hit.free();
	List {sz} side_hit = mesh::select_faces(&target, mesh::make_tag_selector("sides")!!, mem);
	defer side_hit.free();
	test::eq(top_hit.len(), (sz)4);
	test::eq(bot_hit.len(), (sz)4);
	test::eq(side_hit.len(), (sz)16);

	// 2. Multi-region figure tag transfer across scaled/offset/subdivided body.
	PolyMesh h_src = kiln_debug_cam_helpers::make_tagged_figure(mem);
	defer h_src.free();

	PolyMesh h_dst = mesh::op_subsurf(&h_src, 1, true, 45.0, mem)!!;
	defer h_dst.free();
	h_dst.set_region_tag("");
	mesh::op_scale(&h_dst, 1.15, 1.35, 1.10)!!;
	mesh::op_move(&h_dst, -3.0, 0.5, 2.0);

	sz h_tagged = mesh::op_transfer_tags(&h_dst, &h_src)!!;
	test::eq(h_tagged, h_dst.faces.len());
	Aabb3d dst_box = h_dst.aabb();
	Aabb3d head_box = mesh::region_aabb(&h_dst, mesh::make_tag_selector("head")!!);
	Aabb3d foot_box = mesh::region_aabb(&h_dst, mesh::make_tag_selector("foot*")!!);
	test::eq(head_box.valid, true);
	test::eq(foot_box.valid, true);
	test::gt(head_box.center().y, dst_box.center().y);
	test::lt(foot_box.center().y, dst_box.center().y);

	// 3. Unnormalized max_dist cutoff leaves distant faces untagged.
	PolyMesh ref_quad;
	ref_quad.init(mem);
	defer ref_quad.free();
	ref_quad.add_vert({ 0.0, 0.0, 0.0 });
	ref_quad.add_vert({ 1.0, 0.0, 0.0 });
	ref_quad.add_vert({ 1.0, 0.0, 1.0 });
	ref_quad.add_vert({ 0.0, 0.0, 1.0 });
	ref_quad.add_face({ 0, 1, 2, 3 });
	ref_quad.set_region_tag("floor");

	PolyMesh two_quads;
	two_quads.init(mem);
	defer two_quads.free();
	// Near quad at y=0.02 (within max_dist=0.05)
	two_quads.add_vert({ 0.2, 0.02, 0.2 });
	two_quads.add_vert({ 0.8, 0.02, 0.2 });
	two_quads.add_vert({ 0.8, 0.02, 0.8 });
	two_quads.add_vert({ 0.2, 0.02, 0.8 });
	two_quads.add_face({ 0, 1, 2, 3 });
	// Far quad at x=10..11 (outside max_dist=0.05)
	two_quads.add_vert({ 10.0, 0.0, 0.0 });
	two_quads.add_vert({ 11.0, 0.0, 0.0 });
	two_quads.add_vert({ 11.0, 0.0, 1.0 });
	two_quads.add_vert({ 10.0, 0.0, 1.0 });
	two_quads.add_face({ 4, 5, 6, 7 });

	sz near_only = mesh::op_transfer_tags(&two_quads, &ref_quad, 0.05, false)!!;
	test::eq(near_only, (sz)1);
	test::ne(two_quads.faces[0].region_id, (RegionId)0);
	test::eq(two_quads.region_name(two_quads.faces[0].region_id), "floor");
	test::eq(two_quads.faces[1].region_id, (RegionId)0);

	// 4. Empty mesh returns 0; negative max_dist returns INVALID_OP_ARGS.
	PolyMesh empty_m;
	empty_m.init(mem);
	defer empty_m.free();
	test::eq(mesh::op_transfer_tags(&empty_m, &ref_quad)!!, (sz)0);
	test::@error(mesh::op_transfer_tags(&two_quads, &ref_quad, -0.5), mesh::INVALID_OP_ARGS);
}

fn void test_zero_leaks_across_import_transfer_ring_clay()
{
	String obj_path = "/tmp/kiln_test_zero_leak.obj";
	defer (void)file::delete(obj_path);
	String obj_text =
		"g chest\n"
		"v -0.5 0.0 -0.5\n"
		"v 0.5 0.0 -0.5\n"
		"v 0.5 1.0 -0.5\n"
		"v -0.5 1.0 -0.5\n"
		"f 1 2 3 4\n"
		"f 4 3 2 1\n";
	file::save(obj_path, (char[])obj_text)!!;

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		Scene scene;
		scene.init(&tracker);
		defer scene.free();

		PolyMesh imported = glb::import_obj(obj_path, &scene, glb::default_obj_import_options(), &tracker)!!;
		PolyMesh tag_src = kiln_debug_cam_helpers::make_box_mesh({ 0, 0.5, 0 }, { 0.5, 0.5, 0.5 });
		defer tag_src.free();
		tag_src.set_region_tag("plate");
		(void)mesh::op_transfer_tags(&imported, &tag_src)!!;

		scene.set_part("plate_part", imported);

		Image ring = preview::render_scene_image(&scene, {
			.view = RING,
			.width = 256,
			.height = 128,
			.channel = CLAY,
			.wireframe = true,
			.focus = "plate",
		}, &tracker)!!;
		ring.free();
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
