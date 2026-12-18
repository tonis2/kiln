module kiln_preview_test @test;

import std::core::test;
import std::io::file;
import std::math;
import image;
import image::png;
import kiln::kmath;
import kiln::mesh;
import kiln::preview;
import kiln::tex;

macro PolyMesh @make_cube(Vec3d center, Vec3d half_size, MatId mat = 0, Vec3d pivot = { 0, 0, 0 })
{
	PolyMesh cube;
	cube.init(mem);
	cube.smooth_shading = false;
	cube.pivot = pivot;

	double x0 = center.x - half_size.x;
	double x1 = center.x + half_size.x;
	double y0 = center.y - half_size.y;
	double y1 = center.y + half_size.y;
	double z0 = center.z - half_size.z;
	double z1 = center.z + half_size.z;

	cube.add_vert({ x0, y0, z0 }); // 0
	cube.add_vert({ x1, y0, z0 }); // 1
	cube.add_vert({ x1, y1, z0 }); // 2
	cube.add_vert({ x0, y1, z0 }); // 3
	cube.add_vert({ x0, y0, z1 }); // 4
	cube.add_vert({ x1, y0, z1 }); // 5
	cube.add_vert({ x1, y1, z1 }); // 6
	cube.add_vert({ x0, y1, z1 }); // 7

	// CCW outward faces in right-handed Y-up.
	cube.add_face({ 4, 5, 6, 7 }, mat); // +Z front
	cube.add_face({ 1, 0, 3, 2 }, mat); // -Z back
	cube.add_face({ 5, 1, 2, 6 }, mat); // +X right
	cube.add_face({ 0, 4, 7, 3 }, mat); // -X left
	cube.add_face({ 7, 6, 2, 3 }, mat); // +Y top
	cube.add_face({ 0, 1, 5, 4 }, mat); // -Y bottom

	return cube;
}

macro int @pixel_luma(Image* img, uint x, uint y)
{
	sz bpp = img.bytes_per_pixel();
	sz off = ((sz)y * (sz)img.width + (sz)x) * bpp;
	return (int)img.pixels[off] * 21 + (int)img.pixels[off + 1] * 72 + (int)img.pixels[off + 2] * 7;
}

macro bool @is_studio_bg(Image* img, uint x, uint y)
{
	sz bpp = img.bytes_per_pixel();
	sz off = ((sz)y * (sz)img.width + (sz)x) * bpp;
	int r = (int)img.pixels[off];
	int g = (int)img.pixels[off + 1];
	int b = (int)img.pixels[off + 2];
	// Background gradient stays within #242830 (36,40,48) .. #3a414e (58,65,78).
	return r >= 34 && r <= 60 && g >= 38 && g <= 67 && b >= 46 && b <= 80 && (b > r);
}

macro void @fill_solid_rgba(char[] buf, char r, char g, char b, char a)
{
	for (sz i = 0; i + 3 < buf.len; i += 4)
	{
		buf[i + 0] = r;
		buf[i + 1] = g;
		buf[i + 2] = b;
		buf[i + 3] = a;
	}
}

macro void @fill_solid_rgb(char[] buf, char r, char g, char b)
{
	for (sz i = 0; i + 2 < buf.len; i += 3)
	{
		buf[i + 0] = r;
		buf[i + 1] = g;
		buf[i + 2] = b;
	}
}

macro void @disk_luma_stats(Image* img, int r_min, int r_max, long* out_sum, int* out_max, sz* out_count)
{
	long sum = 0;
	int peak = -1;
	sz count = 0;
	int cx = (int)(img.width / 2);
	int cy = (int)(img.height / 2);
	int r_min2 = r_min * r_min;
	int r_max2 = r_max * r_max;
	for (uint y = 0; y < img.height; y++)
	{
		int dy = (int)y - cy;
		for (uint x = 0; x < img.width; x++)
		{
			int dx = (int)x - cx;
			int d2 = dx * dx + dy * dy;
			if (d2 < r_min2 || d2 > r_max2) continue;
			int lum = @pixel_luma(img, x, y);
			sum += (long)lum;
			if (lum > peak) peak = lum;
			count++;
		}
	}
	*out_sum = sum;
	*out_max = peak;
	*out_count = count;
}

macro void @disk_rgb_stats(Image* img, int r_min, int r_max, long* out_r, long* out_g, long* out_b, sz* out_count)
{
	long sr = 0;
	long sg = 0;
	long sb = 0;
	sz count = 0;
	sz bpp = img.bytes_per_pixel();
	int cx = (int)(img.width / 2);
	int cy = (int)(img.height / 2);
	int r_min2 = r_min * r_min;
	int r_max2 = r_max * r_max;
	for (uint y = 0; y < img.height; y++)
	{
		int dy = (int)y - cy;
		for (uint x = 0; x < img.width; x++)
		{
			int dx = (int)x - cx;
			int d2 = dx * dx + dy * dy;
			if (d2 < r_min2 || d2 > r_max2) continue;
			sz off = ((sz)y * (sz)img.width + (sz)x) * bpp;
			sr += (long)img.pixels[off + 0];
			sg += (long)img.pixels[off + 1];
			sb += (long)img.pixels[off + 2];
			count++;
		}
	}
	*out_r = sr;
	*out_g = sg;
	*out_b = sb;
	*out_count = count;
}

macro sz @count_diff_pixels(Image* a, Image* b, int threshold)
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

macro tex::BakedScene @make_baked_scene_for_mesh(PolyMesh* src, String part_name, MatId mat_id, uint tex_res)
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
	@fill_solid_rgba(btex.albedo_rgba, 200, 200, 200, 255);
	@fill_solid_rgb(btex.orm_rgb, 255, 140, 0);
	@fill_solid_rgb(btex.normal_rgb, 128, 128, 255);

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

fn void test_parse_view()
{
	test::eq(preview::parse_view("quad")!!, PreviewView.QUAD);
	test::eq(preview::parse_view("QUAD")!!, PreviewView.QUAD);
	test::eq(preview::parse_view("iso")!!, PreviewView.ISO);
	test::eq(preview::parse_view("Iso")!!, PreviewView.ISO);
	test::eq(preview::parse_view("front")!!, PreviewView.FRONT);
	test::eq(preview::parse_view("BACK")!!, PreviewView.BACK);
	test::eq(preview::parse_view("Right")!!, PreviewView.RIGHT);
	test::eq(preview::parse_view("left")!!, PreviewView.LEFT);
	test::eq(preview::parse_view("TOP")!!, PreviewView.TOP);

	test::@error(preview::parse_view(""), preview::RENDER_INVALID_VIEW);
	test::@error(preview::parse_view("bottom"), preview::RENDER_INVALID_VIEW);
	test::@error(preview::parse_view("persp"), preview::RENDER_INVALID_VIEW);
}

fn void test_empty_scene_errors()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	test::@error(preview::render_scene_image(&scene), preview::RENDER_EMPTY_SCENE);
	test::@error(preview::render_scene_png(&scene), preview::RENDER_EMPTY_SCENE);

	// A scene whose only part is hidden is also empty for whole-scene rendering.
	scene.set_part("hidden_box", @make_cube({ 0, 0, 0 }, { 0.5, 0.5, 0.5 }), hidden: true);
	test::@error(preview::render_scene_image(&scene), preview::RENDER_EMPTY_SCENE);

	// Requesting a non-existent part name returns RENDER_EMPTY_SCENE.
	test::@error(preview::render_scene_image(&scene, { .part_name = "missing" }), preview::RENDER_EMPTY_SCENE);
}

fn void test_render_iso_and_quad_png()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId paint = scene.upsert_material({
		.name = "terracotta",
		.base_color = { 0.84f, 0.44f, 0.28f, 1.0f },
		.metallic = 0.05f,
		.roughness = 0.42f,
	});
	scene.set_part("cube", @make_cube({ 0, 0.5, 0 }, { 0.5, 0.5, 0.5 }, paint));

	// 1. Render ISO 256x256 PNG and round-trip decode.
	char[] iso_png = preview::render_scene_png(&scene, {
		.view = ISO,
		.width = 256,
		.height = 256,
	}, mem)!!;
	defer alloc::free(mem, iso_png);

	test::gt(iso_png.len, 32);
	test::eq(iso_png[0], (char)0x89);
	test::eq(iso_png[1], 'P');
	test::eq(iso_png[2], 'N');
	test::eq(iso_png[3], 'G');

	Image iso_img = image::png::load_bytes(iso_png, mem)!!;
	defer iso_img.free();
	test::eq(iso_img.width, (uint)256);
	test::eq(iso_img.height, (uint)256);
	test::eq(iso_img.bit_depth, (char)8);

	// Corners must remain clear studio background (proving zero clipping).
	test::eq(@is_studio_bg(&iso_img, 2, 2), true);
	test::eq(@is_studio_bg(&iso_img, 253, 253), true);
	test::gt(@pixel_luma(&iso_img, 2, 2), @pixel_luma(&iso_img, 2, 253));

	// Scan pixels for both studio background and shaded geometry with distinct luminance values.
	sz bg_pixels = 0;
	sz geo_pixels = 0;
	int min_geo_luma = 1000000;
	int max_geo_luma = -1;
	for (uint y = 0; y < iso_img.height; y++)
	{
		for (uint x = 0; x < iso_img.width; x++)
		{
			if (@is_studio_bg(&iso_img, x, y))
			{
				bg_pixels++;
			}
			else
			{
				geo_pixels++;
				int lum = @pixel_luma(&iso_img, x, y);
				if (lum < min_geo_luma) min_geo_luma = lum;
				if (lum > max_geo_luma) max_geo_luma = lum;
			}
		}
	}
	test::gt(bg_pixels, 10000);
	test::gt(geo_pixels, 10000);
	// Distinct faces (top, front, right) + silhouette shading create strong luminance spread.
	test::gt(max_geo_luma - min_geo_luma, 3000);

	// 2. Render QUAD 256x256 PNG and verify divider + all 4 quadrants.
	char[] quad_png = preview::render_scene_png(&scene, {
		.view = QUAD,
		.width = 256,
		.height = 256,
	}, mem)!!;
	defer alloc::free(mem, quad_png);

	test::eq(quad_png[0], (char)0x89);
	test::eq(quad_png[1], 'P');
	test::eq(quad_png[2], 'N');
	test::eq(quad_png[3], 'G');

	Image quad_img = image::png::load_bytes(quad_png, mem)!!;
	defer quad_img.free();
	test::eq(quad_img.width, (uint)256);
	test::eq(quad_img.height, (uint)256);

	// Check 1px divider line at x = 128 and y = 128.
	sz bpp = quad_img.bytes_per_pixel();
	sz div_v = ((sz)10 * (sz)quad_img.width + 128) * bpp;
	sz div_h = ((sz)128 * (sz)quad_img.width + 10) * bpp;
	test::eq(quad_img.pixels[div_v], (char)104);
	test::eq(quad_img.pixels[div_h], (char)104);

	// Every quadrant must contain both shaded cube pixels near its center and background at its corner.
	uint[4] qx = { 0, 129, 0, 129 };
	uint[4] qy = { 0, 0, 129, 129 };
	for (sz q = 0; q < 4; q++)
	{
		test::eq(@is_studio_bg(&quad_img, qx[q] + 2, qy[q] + 2), true);
		test::eq(@is_studio_bg(&quad_img, qx[q] + 63, qy[q] + 63), false);
	}
}

fn void test_wireframe_pivot_materials_and_file()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId chrome = scene.upsert_material({
		.name = "chrome",
		.base_color = { 0.85f, 0.88f, 0.92f, 1.0f },
		.metallic = 0.95f,
		.roughness = 0.2f,
	});
	MatId glow = scene.upsert_material({
		.name = "glow",
		.base_color = { 0.2f, 0.2f, 0.25f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.6f,
		.emissive = { 0.2f, 0.9f, 1.0f },
		.emissive_strength = 2.0f,
	});

	// Non-zero pivot verifies that render restores `part.mesh.pivot` back to world space.
	scene.set_part("body", @make_cube({ 10.0, 2.0, -5.0 }, { 0.6, 0.6, 0.6 }, chrome, { 10.0, 1.4, -5.0 }));
	scene.set_part("lamp", @make_cube({ 10.0, 3.0, -5.0 }, { 0.25, 0.25, 0.25 }, glow, { 10.0, 2.75, -5.0 }));

	Image solid = preview::render_scene_image(&scene, {
		.view = ISO,
		.width = 256,
		.height = 256,
		.wireframe = false,
	}, mem)!!;
	defer solid.free();

	Image wire = preview::render_scene_image(&scene, {
		.view = ISO,
		.width = 256,
		.height = 256,
		.wireframe = true,
	}, mem)!!;
	defer wire.free();

	sz diff_pixels = 0;
	for (sz i = 0; i < solid.pixels.len; i += 3)
	{
		if (solid.pixels[i] != wire.pixels[i]
			|| solid.pixels[i + 1] != wire.pixels[i + 1]
			|| solid.pixels[i + 2] != wire.pixels[i + 2])
		{
			diff_pixels++;
		}
	}
	test::gt(diff_pixels, 200);

	// Part isolation + dimension clamping (below MIN_DIMENSION clamps to 64).
	Image solo = preview::render_scene_image(&scene, {
		.view = TOP,
		.width = 16,
		.height = 32,
		.part_name = "lamp",
	}, mem)!!;
	defer solo.free();
	test::eq(solo.width, preview::MIN_DIMENSION);
	test::eq(solo.height, preview::MIN_DIMENSION);
	test::eq(@is_studio_bg(&solo, 32, 32), false);

	// Remaining views + file output round-trip.
	PreviewView[4] extra_views = { FRONT, BACK, RIGHT, LEFT };
	foreach (v : extra_views)
	{
		Image img = preview::render_scene_image(&scene, { .view = v, .width = 128, .height = 128 }, mem)!!;
		defer img.free();
		test::eq(@is_studio_bg(&img, 64, 64), false);
	}

	String out_path = "/tmp/kiln_test_preview_out.png";
	preview::render_scene_to_file(&scene, out_path, {
		.view = QUAD,
		.width = 256,
		.height = 256,
		.wireframe = true,
	})!!;
	defer (void)file::delete(out_path);

	Image loaded = image::png::load_file(out_path, mem)!!;
	defer loaded.free();
	test::eq(loaded.width, (uint)256);
	test::eq(loaded.height, (uint)256);
}

fn void test_unlit_exact_srgb()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId mat = scene.upsert_material({
		.name = "unlit_coral",
		.base_color = { 204.0f / 255.0f, 76.0f / 255.0f, 51.0f / 255.0f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.9f,
		.unlit = true,
	});
	scene.set_part("cube", @make_cube({ 0, 0, 0 }, { 0.5, 0.5, 0.5 }, mat));

	Image unlit_img = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer unlit_img.free();

	sz bpp = unlit_img.bytes_per_pixel();
	uint[3] sample_xy = { 48, 64, 80 };
	foreach (xy : sample_xy)
	{
		sz off = ((sz)xy * (sz)unlit_img.width + (sz)xy) * bpp;
		test::eq(unlit_img.pixels[off + 0], (char)204);
		test::eq(unlit_img.pixels[off + 1], (char)76);
		test::eq(unlit_img.pixels[off + 2], (char)51);
	}

	// Switching `unlit` off applies studio lighting + ACES tonemapping, creating shading variation across faces.
	(void)scene.upsert_material({
		.name = "unlit_coral",
		.base_color = { 204.0f / 255.0f, 76.0f / 255.0f, 51.0f / 255.0f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.9f,
		.unlit = false,
	});
	Image lit_iso = preview::render_scene_image(&scene, {
		.view = ISO,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer lit_iso.free();
	// Re-enable unlit on ISO (all 3 visible faces share exact sRGB color vs lit shading spread).
	(void)scene.upsert_material({
		.name = "unlit_coral",
		.base_color = { 204.0f / 255.0f, 76.0f / 255.0f, 51.0f / 255.0f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.9f,
		.unlit = true,
	});
	Image unlit_iso = preview::render_scene_image(&scene, {
		.view = ISO,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer unlit_iso.free();
	sz ctr = ((sz)64 * (sz)lit_iso.width + (sz)64) * bpp;
	int lit_min_r = 255;
	int lit_max_r = 0;
	for (uint y = 36; y < 92; y++)
	{
		for (uint x = 36; x < 92; x++)
		{
			sz o = ((sz)y * (sz)lit_iso.width + (sz)x) * bpp;
			// Only inspect pixels where the unlit cube rendered the exact coral face color.
			if (unlit_iso.pixels[o + 0] == (char)204
				&& unlit_iso.pixels[o + 1] == (char)76
				&& unlit_iso.pixels[o + 2] == (char)51)
			{
				int r = (int)lit_iso.pixels[o + 0];
				if (r < lit_min_r) lit_min_r = r;
				if (r > lit_max_r) lit_max_r = r;
			}
		}
	}
	test::gt(lit_max_r - lit_min_r, 20);

	// Baked `unlit = true` also bypasses lighting and ACES.
	PolyMesh cube_src = @make_cube({ 0, 0, 0 }, { 0.5, 0.5, 0.5 }, mat);
	defer cube_src.free();
	tex::BakedScene baked = @make_baked_scene_for_mesh(&cube_src, "cube", mat, 4);
	defer baked.free();
	tex::BakedPbrTextures* btex = baked.parts.get_ref(0).textures.get_ref(0);
	@fill_solid_rgba(btex.albedo_rgba, 204, 76, 51, 255);
	btex.unlit = true;

	Image baked_unlit = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
	}, mem)!!;
	defer baked_unlit.free();
	test::eq(baked_unlit.pixels[ctr + 0], (char)204);
	test::eq(baked_unlit.pixels[ctr + 1], (char)76);
	test::eq(baked_unlit.pixels[ctr + 2], (char)51);
}

fn void test_ior_specular_response()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId mat = scene.upsert_material({
		.name = "dielectric",
		.base_color = { 0.08f, 0.06f, 0.05f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.35f,
	});
	PolyMesh sphere = mesh::prim_sphere(0.8, 32, 20, mem)!!;
	sphere.smooth_shading = true;
	sphere.set_material(mat);
	scene.set_part("sphere", sphere);

	Image img_default = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer img_default.free();

	(void)scene.upsert_material({
		.name = "dielectric",
		.base_color = { 0.08f, 0.06f, 0.05f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.35f,
		.ior = 1.5f,
		.has_ior = true,
	});
	Image img_15 = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer img_15.free();
	test::eq(@count_diff_pixels(&img_default, &img_15, 1), (sz)0);

	(void)scene.upsert_material({
		.name = "dielectric",
		.base_color = { 0.08f, 0.06f, 0.05f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.35f,
		.ior = 2.4f,
		.has_ior = true,
	});
	Image img_24 = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer img_24.free();

	long sum_15;
	int max_15;
	sz cnt_15;
	long sum_24;
	int max_24;
	sz cnt_24;
	@disk_luma_stats(&img_default, 0, 45, &sum_15, &max_15, &cnt_15);
	@disk_luma_stats(&img_24, 0, 45, &sum_24, &max_24, &cnt_24);

	test::gt(cnt_15, (sz)5000);
	test::gt(sum_24, sum_15);
	test::gt(max_24, max_15 + 2000);

	// Baked IOR path produces the same brighter dielectric response at IOR 2.4.
	PolyMesh sphere_src = mesh::prim_sphere(0.8, 32, 20, mem)!!;
	defer sphere_src.free();
	sphere_src.smooth_shading = true;
	tex::BakedScene baked = @make_baked_scene_for_mesh(&sphere_src, "sphere", mat, 8);
	defer baked.free();
	tex::BakedPbrTextures* btex = baked.parts.get_ref(0).textures.get_ref(0);
	@fill_solid_rgba(btex.albedo_rgba, 20, 15, 13, 255);
	@fill_solid_rgb(btex.orm_rgb, 255, 89, 0);

	Image baked_15 = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
	}, mem)!!;
	defer baked_15.free();

	btex.has_ior = true;
	btex.ior = 2.4f;
	Image baked_24 = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
	}, mem)!!;
	defer baked_24.free();

	long bsum_15;
	int bmax_15;
	sz bcnt_15;
	long bsum_24;
	int bmax_24;
	sz bcnt_24;
	@disk_luma_stats(&baked_15, 0, 45, &bsum_15, &bmax_15, &bcnt_15);
	@disk_luma_stats(&baked_24, 0, 45, &bsum_24, &bmax_24, &bcnt_24);
	test::gt(bsum_24, bsum_15);
	test::gt(bmax_24, bmax_15 + 2000);
}

fn void test_sheen_grazing_brightness()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId mat = scene.upsert_material({
		.name = "velvet",
		.base_color = { 0.15f, 0.10f, 0.16f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.90f,
	});
	PolyMesh sphere = mesh::prim_sphere(0.8, 32, 20, mem)!!;
	sphere.smooth_shading = true;
	sphere.set_material(mat);
	scene.set_part("sphere", sphere);

	Image img_base = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer img_base.free();

	(void)scene.upsert_material({
		.name = "velvet",
		.base_color = { 0.15f, 0.10f, 0.16f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.90f,
		.sheen_color = { 0.95f, 0.85f, 1.0f },
		.sheen_roughness = 0.35f,
	});
	Image img_sheen = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer img_sheen.free();

	long base_graze_sum;
	int base_graze_max;
	sz graze_cnt;
	long sheen_graze_sum;
	int sheen_graze_max;
	sz graze_cnt2;
	long base_ctr_sum;
	int base_ctr_max;
	sz ctr_cnt;
	long sheen_ctr_sum;
	int sheen_ctr_max;
	sz ctr_cnt2;

	@disk_luma_stats(&img_base, 39, 45, &base_graze_sum, &base_graze_max, &graze_cnt);
	@disk_luma_stats(&img_sheen, 39, 45, &sheen_graze_sum, &sheen_graze_max, &graze_cnt2);
	@disk_luma_stats(&img_base, 0, 12, &base_ctr_sum, &base_ctr_max, &ctr_cnt);
	@disk_luma_stats(&img_sheen, 0, 12, &sheen_ctr_sum, &sheen_ctr_max, &ctr_cnt2);

	test::gt(graze_cnt, (sz)1000);
	test::gt(ctr_cnt, (sz)300);

	long base_graze_avg = base_graze_sum / (long)graze_cnt;
	long sheen_graze_avg = sheen_graze_sum / (long)graze_cnt2;
	long base_ctr_avg = base_ctr_sum / (long)ctr_cnt;
	long sheen_ctr_avg = sheen_ctr_sum / (long)ctr_cnt2;

	test::gt(sheen_graze_avg, base_graze_avg + 2000);
	test::gt(sheen_graze_avg - base_graze_avg, sheen_ctr_avg - base_ctr_avg);
}

fn void test_clearcoat_unbaked_and_baked()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId mat = scene.upsert_material({
		.name = "lacquer",
		.base_color = { 0.12f, 0.08f, 0.08f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.92f,
	});
	PolyMesh sphere = mesh::prim_sphere(0.8, 32, 20, mem)!!;
	sphere.smooth_shading = true;
	sphere.set_material(mat);
	scene.set_part("sphere", sphere);

	Image base_img = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer base_img.free();

	(void)scene.upsert_material({
		.name = "lacquer",
		.base_color = { 0.12f, 0.08f, 0.08f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.92f,
		.clearcoat = 1.0f,
		.clearcoat_roughness = 0.12f,
	});
	Image cc_img = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer cc_img.free();

	long base_sum;
	int base_max;
	sz cnt;
	long cc_sum;
	int cc_max;
	sz cnt2;
	@disk_luma_stats(&base_img, 0, 45, &base_sum, &base_max, &cnt);
	@disk_luma_stats(&cc_img, 0, 45, &cc_sum, &cc_max, &cnt2);
	test::gt(cc_sum, base_sum);
	test::gt(cc_max, base_max + 5000);

	// Baked clearcoat: scalar factor, textured map, and independent clearcoat normal map.
	PolyMesh sphere_src = mesh::prim_sphere(0.8, 32, 20, mem)!!;
	defer sphere_src.free();
	sphere_src.smooth_shading = true;
	tex::BakedScene baked = @make_baked_scene_for_mesh(&sphere_src, "sphere", mat, 8);
	defer baked.free();
	tex::BakedPbrTextures* btex = baked.parts.get_ref(0).textures.get_ref(0);
	@fill_solid_rgba(btex.albedo_rgba, 31, 20, 20, 255);
	@fill_solid_rgb(btex.orm_rgb, 255, 235, 0);

	Image baked_base = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
	}, mem)!!;
	defer baked_base.free();

	btex.has_clearcoat = true;
	btex.clearcoat_factor = 1.0f;
	btex.clearcoat_roughness_factor = 0.12f;
	Image baked_scalar = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
	}, mem)!!;
	defer baked_scalar.free();

	long bbase_sum;
	int bbase_max;
	long bscalar_sum;
	int bscalar_max;
	@disk_luma_stats(&baked_base, 0, 45, &bbase_sum, &bbase_max, &cnt);
	@disk_luma_stats(&baked_scalar, 0, 45, &bscalar_sum, &bscalar_max, &cnt2);
	test::gt(bscalar_sum, bbase_sum);
	test::gt(bscalar_max, bbase_max + 5000);

	btex.has_clearcoat_texture = true;
	btex.clearcoat_rgb = alloc::new_array(mem, char, 8 * 8 * 3);
	@fill_solid_rgb(btex.clearcoat_rgb, 255, 31, 0);
	Image baked_tex = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
	}, mem)!!;
	defer baked_tex.free();

	long btex_sum;
	int btex_max;
	@disk_luma_stats(&baked_tex, 0, 45, &btex_sum, &btex_max, &cnt);
	test::gt(btex_sum, bbase_sum);
	test::gt(btex_max, bbase_max + 5000);

	btex.has_clearcoat_normal = true;
	btex.clearcoat_normal_rgb = alloc::new_array(mem, char, 8 * 8 * 3);
	@fill_solid_rgb(btex.clearcoat_normal_rgb, 210, 128, 215);
	Image baked_cc_norm = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
	}, mem)!!;
	defer baked_cc_norm.free();
	test::gt(@count_diff_pixels(&baked_tex, &baked_cc_norm, 12), (sz)400);
}

fn void test_parse_and_render_sheen_clearcoat_channels()
{
	test::eq(preview::parse_channel("sheen")!!, PreviewChannel.SHEEN);
	test::eq(preview::parse_channel("SHEEN")!!, PreviewChannel.SHEEN);
	test::eq(preview::parse_channel("clearcoat")!!, PreviewChannel.CLEARCOAT);
	test::eq(preview::parse_channel("CLEARCOAT")!!, PreviewChannel.CLEARCOAT);
	test::eq(preview::parse_channel("coat")!!, PreviewChannel.CLEARCOAT);
	test::eq(preview::parse_channel("Coat")!!, PreviewChannel.CLEARCOAT);
	test::@error(preview::parse_channel("unknown_chan"), preview::RENDER_INVALID_CHANNEL);

	Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId mat = scene.upsert_material({
		.name = "coated_fabric",
		.base_color = { 0.3f, 0.3f, 0.35f, 1.0f },
		.roughness = 0.7f,
		.sheen_color = { 0.8f, 0.4f, 0.9f },
		.sheen_roughness = 0.4f,
		.clearcoat = 0.75f,
		.clearcoat_roughness = 0.15f,
	});
	scene.set_part("cube", @make_cube({ 0, 0, 0 }, { 0.5, 0.5, 0.5 }, mat));

	Image sheen_img = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.channel = SHEEN,
	}, mem)!!;
	defer sheen_img.free();
	test::eq(@is_studio_bg(&sheen_img, 2, 2), true);
	test::eq(@is_studio_bg(&sheen_img, 64, 64), false);
	sz bpp = sheen_img.bytes_per_pixel();
	sz ctr = ((sz)64 * (sz)sheen_img.width + (sz)64) * bpp;
	test::le(math::abs((int)sheen_img.pixels[ctr + 0] - 204), 2);
	test::le(math::abs((int)sheen_img.pixels[ctr + 1] - 102), 2);
	test::le(math::abs((int)sheen_img.pixels[ctr + 2] - 230), 2);

	Image coat_img = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.channel = CLEARCOAT,
	}, mem)!!;
	defer coat_img.free();
	test::eq(@is_studio_bg(&coat_img, 2, 2), true);
	test::eq(@is_studio_bg(&coat_img, 64, 64), false);
	test::eq(coat_img.pixels[ctr + 0], coat_img.pixels[ctr + 1]);
	test::eq(coat_img.pixels[ctr + 1], coat_img.pixels[ctr + 2]);
	test::le(math::abs((int)coat_img.pixels[ctr + 0] - 191), 2);

	// Baked debug channel sampling for scalar sheen, textured sheen, and textured clearcoat.
	PolyMesh cube_src = @make_cube({ 0, 0, 0 }, { 0.5, 0.5, 0.5 }, mat);
	defer cube_src.free();
	tex::BakedScene baked = @make_baked_scene_for_mesh(&cube_src, "cube", mat, 4);
	defer baked.free();
	tex::BakedPbrTextures* btex = baked.parts.get_ref(0).textures.get_ref(0);

	btex.has_sheen = true;
	btex.sheen_color_factor = { 0.2f, 0.8f, 0.6f };
	btex.sheen_roughness_factor = 0.5f;
	Image baked_sheen_scalar = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
		.channel = SHEEN,
	}, mem)!!;
	defer baked_sheen_scalar.free();
	test::le(math::abs((int)baked_sheen_scalar.pixels[ctr + 0] - 51), 2);
	test::le(math::abs((int)baked_sheen_scalar.pixels[ctr + 1] - 204), 2);
	test::le(math::abs((int)baked_sheen_scalar.pixels[ctr + 2] - 153), 2);

	btex.has_sheen_texture = true;
	btex.sheen_rgba = alloc::new_array(mem, char, 4 * 4 * 4);
	@fill_solid_rgba(btex.sheen_rgba, 220, 120, 40, 100);
	Image baked_sheen_tex = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
		.channel = SHEEN,
	}, mem)!!;
	defer baked_sheen_tex.free();
	test::eq(baked_sheen_tex.pixels[ctr + 0], (char)220);
	test::eq(baked_sheen_tex.pixels[ctr + 1], (char)120);
	test::eq(baked_sheen_tex.pixels[ctr + 2], (char)40);

	btex.has_clearcoat = true;
	btex.has_clearcoat_texture = true;
	btex.clearcoat_rgb = alloc::new_array(mem, char, 4 * 4 * 3);
	@fill_solid_rgb(btex.clearcoat_rgb, 180, 40, 0);
	Image baked_coat_tex = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
		.channel = CLEARCOAT,
	}, mem)!!;
	defer baked_coat_tex.free();
	test::eq(baked_coat_tex.pixels[ctr + 0], (char)180);
	test::eq(baked_coat_tex.pixels[ctr + 1], (char)180);
	test::eq(baked_coat_tex.pixels[ctr + 2], (char)180);
}

fn void test_specular_factor_and_color()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId mat = scene.upsert_material({
		.name = "dielectric",
		.base_color = { 0.08f, 0.08f, 0.08f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.25f,
	});
	PolyMesh sphere = mesh::prim_sphere(0.8, 32, 20, mem)!!;
	sphere.smooth_shading = true;
	sphere.set_material(mat);
	scene.set_part("sphere", sphere);

	Image img_def = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer img_def.free();

	// Explicit default specular matches unset specular bit-for-bit.
	(void)scene.upsert_material({
		.name = "dielectric",
		.base_color = { 0.08f, 0.08f, 0.08f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.25f,
		.specular = 1.0f,
		.specular_color = { 1.0f, 1.0f, 1.0f },
		.has_specular = true,
	});
	Image img_one = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer img_one.free();
	test::eq(@count_diff_pixels(&img_def, &img_one, 1), (sz)0);

	// `specular = 0` suppresses dielectric specular highlights.
	(void)scene.upsert_material({
		.name = "dielectric",
		.base_color = { 0.08f, 0.08f, 0.08f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.25f,
		.specular = 0.0f,
		.specular_color = { 1.0f, 1.0f, 1.0f },
		.has_specular = true,
	});
	Image img_zero = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer img_zero.free();

	long def_sum;
	int def_max;
	sz cnt;
	long zero_sum;
	int zero_max;
	sz cnt2;
	@disk_luma_stats(&img_def, 0, 45, &def_sum, &def_max, &cnt);
	@disk_luma_stats(&img_zero, 0, 45, &zero_sum, &zero_max, &cnt2);
	test::gt(cnt, (sz)5000);
	test::lt(zero_sum, def_sum);
	test::gt(def_max, zero_max + 4000);

	// `specular_color` tints dielectric highlights on a neutral dark sphere.
	(void)scene.upsert_material({
		.name = "dielectric",
		.base_color = { 0.08f, 0.08f, 0.08f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.25f,
		.ior = 2.0f,
		.has_ior = true,
		.specular = 1.0f,
		.specular_color = { 1.0f, 0.05f, 0.05f },
		.has_specular = true,
	});
	Image img_red = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer img_red.free();

	(void)scene.upsert_material({
		.name = "dielectric",
		.base_color = { 0.08f, 0.08f, 0.08f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.25f,
		.ior = 2.0f,
		.has_ior = true,
		.specular = 1.0f,
		.specular_color = { 0.05f, 0.05f, 1.0f },
		.has_specular = true,
	});
	Image img_blue = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer img_blue.free();

	long rr;
	long rg;
	long rb;
	sz rcnt;
	long br;
	long bg;
	long bb;
	sz bcnt;
	@disk_rgb_stats(&img_red, 0, 32, &rr, &rg, &rb, &rcnt);
	@disk_rgb_stats(&img_blue, 0, 32, &br, &bg, &bb, &bcnt);
	test::gt(rcnt, (sz)2500);
	test::gt(rr, rb + 15000);
	test::gt(bb, br + 15000);
	test::gt(rr, br + 15000);
	test::gt(bb, rb + 15000);

	// Baked `specular_rgba` with alpha=0 also suppresses dielectric specular reflection.
	PolyMesh sphere_src = mesh::prim_sphere(0.8, 32, 20, mem)!!;
	defer sphere_src.free();
	sphere_src.smooth_shading = true;
	tex::BakedScene baked = @make_baked_scene_for_mesh(&sphere_src, "sphere", mat, 8);
	defer baked.free();
	tex::BakedPbrTextures* btex = baked.parts.get_ref(0).textures.get_ref(0);
	@fill_solid_rgba(btex.albedo_rgba, 20, 20, 20, 255);
	@fill_solid_rgb(btex.orm_rgb, 255, 64, 0);

	Image baked_def = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
	}, mem)!!;
	defer baked_def.free();

	btex.has_specular = true;
	btex.has_specular_texture = true;
	btex.specular_rgba = alloc::new_array(mem, char, 8 * 8 * 4);
	@fill_solid_rgba(btex.specular_rgba, 255, 255, 255, 0);
	Image baked_zero = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
	}, mem)!!;
	defer baked_zero.free();

	long bdef_sum;
	int bdef_max;
	long bzero_sum;
	int bzero_max;
	@disk_luma_stats(&baked_def, 0, 45, &bdef_sum, &bdef_max, &cnt);
	@disk_luma_stats(&baked_zero, 0, 45, &bzero_sum, &bzero_max, &cnt2);
	test::lt(bzero_sum, bdef_sum);
	test::gt(bdef_max, bzero_max + 4000);
}

fn void test_anisotropy_unbaked_and_baked()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId mat = scene.upsert_material({
		.name = "brushed_metal",
		.base_color = { 0.85f, 0.85f, 0.88f, 1.0f },
		.metallic = 0.9f,
		.roughness = 0.25f,
	});
	PolyMesh sphere = mesh::prim_sphere(0.8, 32, 20, mem)!!;
	sphere.smooth_shading = true;
	sphere.set_material(mat);
	scene.set_part("sphere", sphere);

	Image img_iso = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer img_iso.free();

	(void)scene.upsert_material({
		.name = "brushed_metal",
		.base_color = { 0.85f, 0.85f, 0.88f, 1.0f },
		.metallic = 0.9f,
		.roughness = 0.25f,
		.anisotropy = 0.85f,
		.anisotropy_rotation = 0.0f,
	});
	Image img_aniso_0 = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer img_aniso_0.free();

	(void)scene.upsert_material({
		.name = "brushed_metal",
		.base_color = { 0.85f, 0.85f, 0.88f, 1.0f },
		.metallic = 0.9f,
		.roughness = 0.25f,
		.anisotropy = 0.85f,
		.anisotropy_rotation = (float)math::HALF_PI,
	});
	Image img_aniso_90 = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer img_aniso_90.free();

	test::gt(@count_diff_pixels(&img_iso, &img_aniso_0, 12), (sz)500);
	test::gt(@count_diff_pixels(&img_aniso_0, &img_aniso_90, 12), (sz)500);

	// Baked `anisotropy_rgb` alters specular lobe and respects tangent-plane direction.
	PolyMesh sphere_src = mesh::prim_sphere(0.8, 32, 20, mem)!!;
	defer sphere_src.free();
	sphere_src.smooth_shading = true;
	tex::BakedScene baked = @make_baked_scene_for_mesh(&sphere_src, "sphere", mat, 8);
	defer baked.free();
	tex::BakedPbrTextures* btex = baked.parts.get_ref(0).textures.get_ref(0);
	@fill_solid_rgba(btex.albedo_rgba, 217, 217, 224, 255);
	@fill_solid_rgb(btex.orm_rgb, 255, 64, 230);

	Image baked_iso = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
	}, mem)!!;
	defer baked_iso.free();

	btex.has_anisotropy = true;
	btex.has_anisotropy_texture = true;
	btex.anisotropy_rgb = alloc::new_array(mem, char, 8 * 8 * 3);
	@fill_solid_rgb(btex.anisotropy_rgb, 255, 128, 220);
	Image baked_aniso_0 = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
	}, mem)!!;
	defer baked_aniso_0.free();

	@fill_solid_rgb(btex.anisotropy_rgb, 128, 255, 220);
	Image baked_aniso_90 = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
	}, mem)!!;
	defer baked_aniso_90.free();

	test::gt(@count_diff_pixels(&baked_iso, &baked_aniso_0, 12), (sz)500);
	test::gt(@count_diff_pixels(&baked_aniso_0, &baked_aniso_90, 12), (sz)500);
}

fn void test_transmission_volume_and_dispersion()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId mat = scene.upsert_material({
		.name = "glass",
		.base_color = { 0.98f, 0.98f, 0.98f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.08f,
		.ior = 1.5f,
		.has_ior = true,
		.transmission = 1.0f,
		.thickness = 0.02f,
		.attenuation_distance = 0.5f,
		.attenuation_color = { 0.15f, 0.92f, 0.25f },
		.has_volume = true,
	});
	PolyMesh sphere = mesh::prim_sphere(0.8, 32, 20, mem)!!;
	sphere.smooth_shading = true;
	sphere.set_material(mat);
	scene.set_part("sphere", sphere);

	Image img_thin = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer img_thin.free();

	(void)scene.upsert_material({
		.name = "glass",
		.base_color = { 0.98f, 0.98f, 0.98f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.08f,
		.ior = 1.5f,
		.has_ior = true,
		.transmission = 1.0f,
		.thickness = 1.0f,
		.attenuation_distance = 0.5f,
		.attenuation_color = { 0.15f, 0.92f, 0.25f },
		.has_volume = true,
	});
	Image img_thick = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer img_thick.free();

	long thin_sum;
	int thin_max;
	sz cnt;
	long thick_sum;
	int thick_max;
	sz cnt2;
	@disk_luma_stats(&img_thin, 0, 42, &thin_sum, &thin_max, &cnt);
	@disk_luma_stats(&img_thick, 0, 42, &thick_sum, &thick_max, &cnt2);
	test::gt(cnt, (sz)4500);
	test::gt(thin_sum, thick_sum);

	long thin_r;
	long thin_g;
	long thin_b;
	long thick_r;
	long thick_g;
	long thick_b;
	@disk_rgb_stats(&img_thin, 0, 42, &thin_r, &thin_g, &thin_b, &cnt);
	@disk_rgb_stats(&img_thick, 0, 42, &thick_r, &thick_g, &thick_b, &cnt2);
	test::gt(thick_g, thick_r + 50000);
	test::gt(thick_g, thick_b + 50000);
	test::gt(thin_r, thick_r + 50000);

	// Dispersion shifts RGB refracted rays on high-IOR transmissive gems.
	(void)scene.upsert_material({
		.name = "glass",
		.base_color = { 0.98f, 0.98f, 0.98f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.06f,
		.ior = 2.4f,
		.has_ior = true,
		.transmission = 1.0f,
		.dispersion = 0.0f,
	});
	Image img_nodisp = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer img_nodisp.free();

	(void)scene.upsert_material({
		.name = "glass",
		.base_color = { 0.98f, 0.98f, 0.98f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.06f,
		.ior = 2.4f,
		.has_ior = true,
		.transmission = 1.0f,
		.dispersion = 3.0f,
	});
	Image img_disp = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer img_disp.free();
	test::gt(@count_diff_pixels(&img_nodisp, &img_disp, 3), (sz)50);

	// Extreme volume absorption + dispersion stays clean with no NaN corruption.
	(void)scene.upsert_material({
		.name = "glass",
		.base_color = { 0.98f, 0.98f, 0.98f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.06f,
		.ior = 2.4f,
		.has_ior = true,
		.transmission = 1.0f,
		.thickness = 100.0f,
		.attenuation_distance = 0.001f,
		.attenuation_color = { 0.0f, 0.0f, 0.0f },
		.has_volume = true,
		.dispersion = 10.0f,
	});
	Image img_extreme = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
	}, mem)!!;
	defer img_extreme.free();
	test::eq(@is_studio_bg(&img_extreme, 2, 2), true);
	long ext_sum;
	int ext_max;
	@disk_luma_stats(&img_extreme, 0, 42, &ext_sum, &ext_max, &cnt);
	test::gt(ext_max, 15000);
	test::lt(ext_sum, thick_sum);

	// Baked `transmission_volume_rgb` applies volume absorption tinting.
	PolyMesh sphere_src = mesh::prim_sphere(0.8, 32, 20, mem)!!;
	defer sphere_src.free();
	sphere_src.smooth_shading = true;
	tex::BakedScene baked = @make_baked_scene_for_mesh(&sphere_src, "sphere", mat, 8);
	defer baked.free();
	tex::BakedPbrTextures* btex = baked.parts.get_ref(0).textures.get_ref(0);
	@fill_solid_rgba(btex.albedo_rgba, 250, 250, 250, 255);
	@fill_solid_rgb(btex.orm_rgb, 255, 20, 0);
	btex.has_ior = true;
	btex.ior = 1.5f;
	btex.has_transmission = true;
	btex.has_transmission_texture = true;
	btex.has_volume = true;
	btex.has_thickness_texture = true;
	btex.thickness_factor = 1.0f;
	btex.attenuation_distance = 0.5f;
	btex.attenuation_color = { 0.15f, 0.92f, 0.25f };
	btex.dispersion = 1.5f;
	btex.transmission_volume_rgb = alloc::new_array(mem, char, 8 * 8 * 3);
	@fill_solid_rgb(btex.transmission_volume_rgb, 255, 255, 0);

	Image baked_glass = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
	}, mem)!!;
	defer baked_glass.free();

	long btr;
	long btg;
	long btb;
	@disk_rgb_stats(&baked_glass, 0, 42, &btr, &btg, &btb, &cnt);
	test::gt(btg, btr + 50000);
	test::gt(btg, btb + 50000);
}

fn void test_parse_and_render_phase2_channels()
{
	test::eq(preview::parse_channel("anisotropy")!!, PreviewChannel.ANISOTROPY);
	test::eq(preview::parse_channel("ANISOTROPY")!!, PreviewChannel.ANISOTROPY);
	test::eq(preview::parse_channel("aniso")!!, PreviewChannel.ANISOTROPY);
	test::eq(preview::parse_channel("Aniso")!!, PreviewChannel.ANISOTROPY);
	test::eq(preview::parse_channel("specular")!!, PreviewChannel.SPECULAR);
	test::eq(preview::parse_channel("SPECULAR")!!, PreviewChannel.SPECULAR);
	test::eq(preview::parse_channel("spec")!!, PreviewChannel.SPECULAR);
	test::eq(preview::parse_channel("Spec")!!, PreviewChannel.SPECULAR);
	test::eq(preview::parse_channel("transmission")!!, PreviewChannel.TRANSMISSION);
	test::eq(preview::parse_channel("TRANSMISSION")!!, PreviewChannel.TRANSMISSION);
	test::eq(preview::parse_channel("trans")!!, PreviewChannel.TRANSMISSION);
	test::eq(preview::parse_channel("Trans")!!, PreviewChannel.TRANSMISSION);
	test::eq(preview::parse_channel("thickness")!!, PreviewChannel.THICKNESS);
	test::eq(preview::parse_channel("THICKNESS")!!, PreviewChannel.THICKNESS);

	Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId mat = scene.upsert_material({
		.name = "phase2_mat",
		.base_color = { 0.8f, 0.8f, 0.8f, 1.0f },
		.roughness = 0.3f,
		.anisotropy = 0.8f,
		.anisotropy_rotation = (float)math::HALF_PI,
		.specular = 0.5f,
		.specular_color = { 0.8f, 0.4f, 0.2f },
		.has_specular = true,
		.transmission = 0.6f,
		.thickness = 0.4f,
		.has_volume = true,
	});
	scene.set_part("cube", @make_cube({ 0, 0, 0 }, { 0.5, 0.5, 0.5 }, mat));

	Image aniso_img = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.channel = ANISOTROPY,
	}, mem)!!;
	defer aniso_img.free();
	sz bpp = aniso_img.bytes_per_pixel();
	sz ctr = ((sz)64 * (sz)aniso_img.width + (sz)64) * bpp;
	test::eq(@is_studio_bg(&aniso_img, 2, 2), true);
	test::le(math::abs((int)aniso_img.pixels[ctr + 0] - 128), 2);
	test::le(math::abs((int)aniso_img.pixels[ctr + 1] - 255), 2);
	test::le(math::abs((int)aniso_img.pixels[ctr + 2] - 204), 2);

	Image spec_img = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.channel = SPECULAR,
	}, mem)!!;
	defer spec_img.free();
	test::eq(@is_studio_bg(&spec_img, 2, 2), true);
	test::le(math::abs((int)spec_img.pixels[ctr + 0] - 102), 2);
	test::le(math::abs((int)spec_img.pixels[ctr + 1] - 51), 2);
	test::le(math::abs((int)spec_img.pixels[ctr + 2] - 26), 2);

	Image trans_img = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.channel = TRANSMISSION,
	}, mem)!!;
	defer trans_img.free();
	test::eq(@is_studio_bg(&trans_img, 2, 2), true);
	test::eq(trans_img.pixels[ctr + 0], trans_img.pixels[ctr + 1]);
	test::eq(trans_img.pixels[ctr + 1], trans_img.pixels[ctr + 2]);
	test::le(math::abs((int)trans_img.pixels[ctr + 0] - 153), 2);

	Image thick_img = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.channel = THICKNESS,
	}, mem)!!;
	defer thick_img.free();
	test::eq(@is_studio_bg(&thick_img, 2, 2), true);
	test::eq(thick_img.pixels[ctr + 0], thick_img.pixels[ctr + 1]);
	test::eq(thick_img.pixels[ctr + 1], thick_img.pixels[ctr + 2]);
	test::le(math::abs((int)thick_img.pixels[ctr + 0] - 102), 2);

	// Baked debug channel sampling (defaults, scalar factors, and texture maps).
	PolyMesh cube_src = @make_cube({ 0, 0, 0 }, { 0.5, 0.5, 0.5 }, mat);
	defer cube_src.free();
	tex::BakedScene baked = @make_baked_scene_for_mesh(&cube_src, "cube", mat, 4);
	defer baked.free();
	tex::BakedPbrTextures* btex = baked.parts.get_ref(0).textures.get_ref(0);

	Image baked_spec_def = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
		.channel = SPECULAR,
	}, mem)!!;
	defer baked_spec_def.free();
	test::eq(baked_spec_def.pixels[ctr + 0], (char)255);
	test::eq(baked_spec_def.pixels[ctr + 1], (char)255);
	test::eq(baked_spec_def.pixels[ctr + 2], (char)255);

	btex.has_anisotropy = true;
	btex.anisotropy_strength = 0.5f;
	btex.anisotropy_rotation = 0.0f;
	Image baked_aniso_scalar = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
		.channel = ANISOTROPY,
	}, mem)!!;
	defer baked_aniso_scalar.free();
	test::eq(baked_aniso_scalar.pixels[ctr + 0], (char)255);
	test::le(math::abs((int)baked_aniso_scalar.pixels[ctr + 1] - 128), 2);
	test::le(math::abs((int)baked_aniso_scalar.pixels[ctr + 2] - 128), 2);

	btex.has_anisotropy_texture = true;
	btex.anisotropy_rgb = alloc::new_array(mem, char, 4 * 4 * 3);
	@fill_solid_rgb(btex.anisotropy_rgb, 64, 192, 180);
	Image baked_aniso_tex = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
		.channel = ANISOTROPY,
	}, mem)!!;
	defer baked_aniso_tex.free();
	test::eq(baked_aniso_tex.pixels[ctr + 0], (char)64);
	test::eq(baked_aniso_tex.pixels[ctr + 1], (char)192);
	test::eq(baked_aniso_tex.pixels[ctr + 2], (char)180);

	btex.has_specular = true;
	btex.specular_factor = 0.5f;
	btex.specular_color_factor = { 1.0f, 0.5f, 0.0f };
	Image baked_spec_scalar = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
		.channel = SPECULAR,
	}, mem)!!;
	defer baked_spec_scalar.free();
	test::le(math::abs((int)baked_spec_scalar.pixels[ctr + 0] - 128), 2);
	test::le(math::abs((int)baked_spec_scalar.pixels[ctr + 1] - 64), 2);
	test::eq(baked_spec_scalar.pixels[ctr + 2], (char)0);

	btex.has_specular_texture = true;
	btex.specular_rgba = alloc::new_array(mem, char, 4 * 4 * 4);
	@fill_solid_rgba(btex.specular_rgba, 200, 100, 50, 128);
	Image baked_spec_tex = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
		.channel = SPECULAR,
	}, mem)!!;
	defer baked_spec_tex.free();
	test::le(math::abs((int)baked_spec_tex.pixels[ctr + 0] - 100), 2);
	test::le(math::abs((int)baked_spec_tex.pixels[ctr + 1] - 50), 2);
	test::le(math::abs((int)baked_spec_tex.pixels[ctr + 2] - 25), 2);

	btex.has_transmission = true;
	btex.transmission_factor = 0.75f;
	btex.has_volume = true;
	btex.thickness_factor = 0.3f;
	Image baked_trans_scalar = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
		.channel = TRANSMISSION,
	}, mem)!!;
	defer baked_trans_scalar.free();
	test::le(math::abs((int)baked_trans_scalar.pixels[ctr + 0] - 191), 2);

	Image baked_thick_scalar = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
		.channel = THICKNESS,
	}, mem)!!;
	defer baked_thick_scalar.free();
	test::le(math::abs((int)baked_thick_scalar.pixels[ctr + 0] - 77), 2);

	btex.has_transmission_texture = true;
	btex.has_thickness_texture = true;
	btex.transmission_volume_rgb = alloc::new_array(mem, char, 4 * 4 * 3);
	@fill_solid_rgb(btex.transmission_volume_rgb, 210, 90, 0);
	Image baked_trans_tex = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
		.channel = TRANSMISSION,
	}, mem)!!;
	defer baked_trans_tex.free();
	test::eq(baked_trans_tex.pixels[ctr + 0], (char)210);
	test::eq(baked_trans_tex.pixels[ctr + 1], (char)210);
	test::eq(baked_trans_tex.pixels[ctr + 2], (char)210);

	Image baked_thick_tex = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 128,
		.height = 128,
		.baked = &baked,
		.channel = THICKNESS,
	}, mem)!!;
	defer baked_thick_tex.free();
	test::eq(baked_thick_tex.pixels[ctr + 0], (char)90);
	test::eq(baked_thick_tex.pixels[ctr + 1], (char)90);
	test::eq(baked_thick_tex.pixels[ctr + 2], (char)90);
}

fn void test_large_planar_slab_no_edge_pinholes_or_clay_stipples()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	// Build a 66 m x 24 m slab with a 32-segment curved notch so ear-clipping spans long diagonals.
	const sz ARC_SEGS = 32;
	Vec2d[ARC_SEGS + 5] pts;
	pts[0] = { -33.0, -12.0 };
	pts[1] = { 33.0, -12.0 };
	pts[2] = { 33.0, 12.0 };
	for (sz i = 0; i <= ARC_SEGS; i++)
	{
		double angle = (double)i * math::PI / (double)ARC_SEGS;
		pts[3 + i] = { 8.0 * math::cos(angle), 12.0 - 8.0 * math::sin(angle) };
	}
	pts[ARC_SEGS + 4] = { -33.0, 12.0 };

	PolyMesh slab = mesh::build_extrude2d(pts[..], 0.0, 0.35, allocator: mem)!!;
	scene.set_part("slab", slab);
	// Expand scene bounds past 110 m to exercise large-span clay cavity and depth precision.
	scene.set_part("far_marker", @make_cube({ 60.0, 3.0, -55.0 }, { 2.0, 3.0, 2.0 }));

	Image img = preview::render_scene_image(&scene, {
		.view = ISO,
		.width = 256,
		.height = 256,
		.channel = CLAY,
		.has_cam_pos = true,
		.cam_pos = { -20.0f, 8.0f, 18.0f },
		.has_cam_target = true,
		.cam_target = { 0.0f, 0.0f, 0.0f },
	}, mem)!!;
	defer img.free();

	sz bright_interior = 0;
	sz pinholes = 0;
	sz stipple_dips = 0;
	for (uint y = 3; y + 3 < img.height; y++)
	{
		for (uint x = 3; x + 3 < img.width; x++)
		{
			int min_ring = 1000000;
			long sum_ring = 0;
			int ring_cnt = 0;
			for (int dy = -2; dy <= 2; dy++)
			{
				for (int dx = -2; dx <= 2; dx++)
				{
					if (math::abs(dx) != 2 && math::abs(dy) != 2) continue;
					int rl = @pixel_luma(&img, (uint)((int)x + dx), (uint)((int)y + dy));
					if (rl < min_ring) min_ring = rl;
					sum_ring += (long)rl;
					ring_cnt++;
				}
			}
			// Only inspect pixels whose 2-ring lies entirely on the bright top face (excluding vertical rim walls).
			if (min_ring <= 18500) continue;
			bright_interior++;
			int lum = @pixel_luma(&img, x, y);
			int avg_ring = (int)(sum_ring / (long)ring_cnt);
			if (lum < 11000)
			{
				pinholes++;
			}
			else if (avg_ring - lum > 800)
			{
				stipple_dips++;
			}
		}
	}

	test::gt(bright_interior, (sz)20000);
	test::eq(pinholes, (sz)0);
	test::eq(stipple_dips, (sz)0);
}
