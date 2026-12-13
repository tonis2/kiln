module kiln_preview_ref_test_helpers;

import std::math;
import image;
import kiln::mesh;
import kiln::preview;

fn char[] image_rgb_to_rgba(Image* img, Allocator allocator)
{
	sz count = (sz)img.width * (sz)img.height;
	char[] out = alloc::new_array(allocator, char, count * 4);
	for (sz i = 0; i < count; i++)
	{
		out[i * 4 + 0] = img.pixels[i * 3 + 0];
		out[i * 4 + 1] = img.pixels[i * 3 + 1];
		out[i * 4 + 2] = img.pixels[i * 3 + 2];
		out[i * 4 + 3] = 255;
	}
	return out;
}

// Build a synthetic solid-background RGBA reference silhouette with a centered vertical rectangle
// spanning `y in [y0..y1]` and `x in [x0..x1]`.
fn char[] make_rect_ref_rgba(
	uint w,
	uint h,
	int x0,
	int x1,
	int y0,
	int y1,
	bool transparent_bg,
	Allocator allocator)
{
	sz count = (sz)w * (sz)h;
	char[] out = alloc::new_array(allocator, char, count * 4);
	for (uint y = 0; y < h; y++)
	{
		for (uint x = 0; x < w; x++)
		{
			sz o = ((sz)y * (sz)w + (sz)x) * 4;
			bool inside = (int)x >= x0 && (int)x <= x1 && (int)y >= y0 && (int)y <= y1;
			if (inside)
			{
				out[o + 0] = 210;
				out[o + 1] = 210;
				out[o + 2] = 215;
				out[o + 3] = 255;
			}
			else if (transparent_bg)
			{
				out[o + 0] = 0;
				out[o + 1] = 0;
				out[o + 2] = 0;
				out[o + 3] = 0;
			}
			else
			{
				out[o + 0] = 24;
				out[o + 1] = 28;
				out[o + 2] = 34;
				out[o + 3] = 255;
			}
		}
	}
	return out;
}

fn sz count_coral_pixels(Image* img)
{
	sz count = (sz)img.width * (sz)img.height;
	sz hits = 0;
	for (sz i = 0; i < count; i++)
	{
		int r = (int)img.pixels[i * 3 + 0];
		int g = (int)img.pixels[i * 3 + 1];
		int b = (int)img.pixels[i * 3 + 2];
		// Coral excess tint boosts R strongly over G and B.
		if (r - b > 60 && r - g > 50) hits++;
	}
	return hits;
}

fn sz count_cyan_pixels(Image* img)
{
	sz count = (sz)img.width * (sz)img.height;
	sz hits = 0;
	for (sz i = 0; i < count; i++)
	{
		int r = (int)img.pixels[i * 3 + 0];
		int g = (int)img.pixels[i * 3 + 1];
		int b = (int)img.pixels[i * 3 + 2];
		// Cyan missing-silhouette tint lifts G and B well above studio background and above R.
		if (b - r > 45 && g - r > 30 && b > 105) hits++;
	}
	return hits;
}

module kiln::preview_ref_test @test;

import std::core::mem::allocators;
import std::core::test;
import std::math;
import image;
import kiln::mesh;
import kiln::preview;
import kiln_preview_ref_test_helpers;

fn void test_preview_ref_self_comparison_and_quad_front_target()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		Scene scene;
		scene.init(&tracker);
		defer scene.free();

		PolyMesh body = mesh::build_humanoid_base(mesh::default_humanoid_base_params(), &tracker)!!;
		scene.set_part("human", body);

		Image base_front = preview::render_scene_image(&scene, {
			.view = FRONT,
			.width = 256,
			.height = 256,
		}, &tracker)!!;
		defer base_front.free();

		char[] ref_rgba = kiln_preview_ref_test_helpers::image_rgb_to_rgba(&base_front, &tracker);
		defer alloc::free(&tracker, ref_rgba);

		// 1. Self-comparison in orthographic FRONT view yields IoU > 0.98 and ~0% band width errors.
		RefComparisonReport rep_front;
		Image cmp_front = preview::render_scene_image(&scene, {
			.view = FRONT,
			.width = 256,
			.height = 256,
			.ref_rgba = ref_rgba,
			.ref_width = base_front.width,
			.ref_height = base_front.height,
			.ref_report_out = &rep_front,
		}, &tracker)!!;
		defer cmp_front.free();

		test::eq(rep_front.valid, true);
		test::gt(rep_front.iou, 0.98f);
		test::gt(rep_front.precision, 0.98f);
		test::gt(rep_front.recall, 0.98f);

		String[preview::REF_BAND_COUNT] expected_labels = {
			"head", "shoulders", "chest", "waist", "hips", "thighs", "calves"
		};
		float[preview::REF_BAND_COUNT] expected_pcts = {
			88.0f, 78.0f, 68.0f, 56.0f, 46.0f, 32.0f, 16.0f
		};
		foreach (i, b : rep_front.bands)
		{
			test::eq(b.label, expected_labels[i]);
			test::eq_approx(b.height_pct, expected_pcts[i], delta: 0.01f);
			test::lt(math::abs(b.err_pct), 2.0f);
			test::gt(b.model_span_rel, 0.0f);
			test::gt(b.ref_span_rel, 0.0f);
		}

		String formatted = preview::format_ref_report(&rep_front, &tracker);
		defer alloc::free(&tracker, formatted);
		test::eq(formatted.contains("IoU="), true);
		test::eq(formatted.contains("shoulders="), true);

		// 2. QUAD layout targets the top-right FRONT quadrant and still aligns accurately.
		// Using 514x512 gives an exact 256x256 top-right FRONT quadrant (no 1px aspect quantization).
		RefComparisonReport rep_quad;
		Image cmp_quad = preview::render_scene_image(&scene, {
			.view = QUAD,
			.width = 514,
			.height = 512,
			.ref_rgba = ref_rgba,
			.ref_width = base_front.width,
			.ref_height = base_front.height,
			.ref_report_out = &rep_quad,
		}, &tracker)!!;
		defer cmp_quad.free();

		test::eq(rep_quad.valid, true);
		test::gt(rep_quad.iou, 0.98f);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_preview_ref_width_diff_and_coral_cyan_overlays()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	// Box aspect: width = 0.50m, height = 1.00m (span_rel = 0.50).
	PolyMesh box = mesh::prim_box(0.50, 1.00, 0.30)!!;
	scene.set_part("pillar", box);

	// 1. Narrower reference (width=40, height=200 => ref_span_rel = 0.20 < 0.50) with solid background -> positive err_pct + coral excess tint.
	char[] narrow_ref = kiln_preview_ref_test_helpers::make_rect_ref_rgba(256, 256, 108, 147, 28, 227, false, mem);
	defer alloc::free(mem, narrow_ref);

	RefComparisonReport rep_wider_model;
	Image img_coral = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 256,
		.height = 256,
		.ref_rgba = narrow_ref,
		.ref_width = 256,
		.ref_height = 256,
		.ref_report_out = &rep_wider_model,
	}, mem)!!;
	defer img_coral.free();

	test::eq(rep_wider_model.valid, true);
	test::lt(rep_wider_model.iou, 0.85f);
	foreach (b : rep_wider_model.bands)
	{
		test::gt(b.err_pct, 50.0f);
	}
	test::gt(kiln_preview_ref_test_helpers::count_coral_pixels(&img_coral), (sz)500);

	// 2. Wider reference (width=180, height=200 => ref_span_rel = 0.90 > 0.50) with alpha cutout -> negative err_pct + cyan missing tint.
	char[] wide_ref = kiln_preview_ref_test_helpers::make_rect_ref_rgba(256, 256, 38, 217, 28, 227, true, mem);
	defer alloc::free(mem, wide_ref);

	RefComparisonReport rep_narrower_model;
	Image img_cyan = preview::render_scene_image(&scene, {
		.view = FRONT,
		.width = 256,
		.height = 256,
		.ref_rgba = wide_ref,
		.ref_width = 256,
		.ref_height = 256,
		.ref_report_out = &rep_narrower_model,
	}, mem)!!;
	defer img_cyan.free();

	test::eq(rep_narrower_model.valid, true);
	test::lt(rep_narrower_model.iou, 0.85f);
	foreach (b : rep_narrower_model.bands)
	{
		test::lt(b.err_pct, -20.0f);
	}
	test::gt(kiln_preview_ref_test_helpers::count_cyan_pixels(&img_cyan), (sz)500);

	RefComparisonReport empty_rep;
	String invalid_str = preview::format_ref_report(&empty_rep, mem);
	defer alloc::free(mem, invalid_str);
	test::eq(invalid_str.contains("unavailable"), true);
}
