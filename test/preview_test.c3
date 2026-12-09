module kiln_preview_test @test;

import std::core::test;
import std::io::file;
import std::math;
import image;
import image::png;
import kiln::kmath;
import kiln::mesh;
import kiln::preview;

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
