module kiln_trim_vcolor_helpers;

import std::collections::list;
import std::collections::object;
import std::encoding::json;
import std::io::file;
import std::math;
import std::math::vector;
import image;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;

fn PolyMesh make_open_hoop(double radius, double height, int segs)
{
	PolyMesh hoop;
	hoop.init(mem);
	double hy = height * 0.5;
	for (int i = 0; i < segs; i++)
	{
		double theta = 2.0 * math::PI * (double)i / (double)segs;
		double cx = math::cos(theta) * radius;
		double cz = math::sin(theta) * radius;
		hoop.add_vert({ cx, -hy, cz });
		hoop.add_vert({ cx,  hy, cz });
	}
	for (int i = 0; i < segs; i++)
	{
		int next = (i + 1) % segs;
		uint b0 = (uint)(i * 2);
		uint t0 = (uint)(i * 2 + 1);
		uint b1 = (uint)(next * 2);
		uint t1 = (uint)(next * 2 + 1);
		hoop.add_face({ b0, b1, t1, t0 });
	}
	return hoop;
}

// Extrude a closed manifold L-section prism along Z so it has 2 concave inner-corner edges.
fn PolyMesh make_concave_l_prism()
{
	PolyMesh m;
	m.init(mem);
	double[6] px = { 0.0, 2.0, 2.0, 1.0, 1.0, 0.0 };
	double[6] py = { 0.0, 0.0, 1.0, 1.0, 2.0, 2.0 };
	for (sz i = 0; i < 6; i++) m.add_vert({ px[i], py[i], 0.0 });
	for (sz i = 0; i < 6; i++) m.add_vert({ px[i], py[i], 2.0 });

	// Side walls around the perimeter.
	for (sz i = 0; i < 6; i++)
	{
		sz next = (i + 1) % 6;
		m.add_face({ (uint)i, (uint)next, (uint)(6 + next), (uint)(6 + i) });
	}
	// Front (+Z) and back (-Z) caps split cleanly into two convex quads each.
	m.add_face({ 6, 7, 8, 9 });
	m.add_face({ 6, 9, 10, 11 });
	m.add_face({ 3, 2, 1, 0 });
	m.add_face({ 5, 4, 3, 0 });
	return m;
}

fn PolyMesh make_vertical_stack_bar(int levels, double width, double height)
{
	PolyMesh m;
	m.init(mem);
	double hw = width * 0.5;
	for (int i = 0; i <= levels; i++)
	{
		double y = height * (double)i / (double)levels;
		m.add_vert({ -hw, y, -hw });
		m.add_vert({  hw, y, -hw });
		m.add_vert({  hw, y,  hw });
		m.add_vert({ -hw, y,  hw });
	}
	for (int i = 0; i < levels; i++)
	{
		uint b = (uint)(i * 4);
		uint t = (uint)((i + 1) * 4);
		m.add_face({ b + 0, b + 1, t + 1, t + 0 });
		m.add_face({ b + 1, b + 2, t + 2, t + 1 });
		m.add_face({ b + 2, b + 3, t + 3, t + 2 });
		m.add_face({ b + 3, b + 0, t + 0, t + 3 });
	}
	uint top = (uint)(levels * 4);
	m.add_face({ top + 3, top + 2, top + 1, top + 0 });
	m.add_face({ 0, 1, 2, 3 });
	return m;
}

fn PolyMesh make_quad_strip_islands(int count, double spacing)
{
	PolyMesh m;
	m.init(mem);
	for (int i = 0; i < count; i++)
	{
		double x0 = (double)i * spacing;
		uint v0 = m.add_vert({ x0, 0.0, 0.0 });
		uint v1 = m.add_vert({ x0 + 1.0, 0.0, 0.0 });
		uint v2 = m.add_vert({ x0 + 1.0, 0.0, -0.5 });
		uint v3 = m.add_vert({ x0, 0.0, -0.5 });
		m.add_face({ v0, v1, v2, v3 });
		m.uvs.push({ 0.0f, 0.25f });
		m.uvs.push({ 1.0f, 0.25f });
		m.uvs.push({ 1.0f, 0.50f });
		m.uvs.push({ 0.0f, 0.50f });
	}
	m.uvs_auto = false;
	return m;
}

fn Vec2f[] copy_uvs(PolyMesh* m, Allocator allocator)
{
	Vec2f[] out = alloc::new_array(allocator, Vec2f, m.uvs.len());
	for (sz i = 0; i < m.uvs.len(); i++) out[i] = m.uvs[i];
	return out;
}

fn int pixel_luma(Image* img, uint x, uint y)
{
	sz bpp = img.bytes_per_pixel();
	sz off = ((sz)y * (sz)img.width + (sz)x) * bpp;
	return (int)img.pixels[off] * 21 + (int)img.pixels[off + 1] * 72 + (int)img.pixels[off + 2] * 7;
}

fn Object* parse_glb_json(String path, Allocator allocator)
{
	char[] raw = file::load(allocator, path)!!;
	defer alloc::free(allocator, raw);
	assert(raw.len >= 28, "GLB file too short");
	assert(raw[:4] == "glTF", "Bad GLB magic");
	uint json_len = (uint)raw[12] | ((uint)raw[13] << 8) | ((uint)raw[14] << 16) | ((uint)raw[15] << 24);
	assert(raw[16:4] == "JSON", "Expected JSON chunk");
	assert((sz)20 + (sz)json_len <= raw.len, "Truncated GLB JSON chunk");
	return json::parse(allocator, (String)raw[20:(sz)json_len])!!;
}

fn Object*? find_json_named(Object* arr, String name)
{
	for (sz i = 0; i < arr.get_len(); i++)
	{
		Object* item = arr.get_at(i);
		if (try n = item.get_string("name"))
		{
			if (n == name) return item;
		}
	}
	return NOT_FOUND~;
}

fn double? record_num(lang::Value* v, String key)
{
	if (v == null || v.kind != RECORD || v.fields == null) return NOT_FOUND~;
	foreach (&f : *v.fields)
	{
		if (f.key == key && f.val.kind == NUMBER) return f.val.num;
	}
	return NOT_FOUND~;
}

fn String? record_str(lang::Value* v, String key)
{
	if (v == null || v.kind != RECORD || v.fields == null) return NOT_FOUND~;
	foreach (&f : *v.fields)
	{
		if (f.key == key && f.val.kind == STRING) return f.val.str;
	}
	return NOT_FOUND~;
}

fn bool vec4_near(Vec4f a, Vec4f b, float eps = 1e-4f)
{
	return math::abs(a.x - b.x) < eps
		&& math::abs(a.y - b.y) < eps
		&& math::abs(a.z - b.z) < eps
		&& math::abs(a.w - b.w) < eps;
}

fn sz count_distinct_vec4(Vec4f[] vals, float eps = 1e-4f)
{
	List {Vec4f} seen;
	seen.tinit(vals.len);
	foreach (v : vals)
	{
		bool found = false;
		foreach (s : seen)
		{
			if (vec4_near(v, s, eps))
			{
				found = true;
				break;
			}
		}
		if (!found) seen.push(v);
	}
	return seen.len();
}

module kiln_trim_vcolor_test @test;

import std::collections::list;
import std::collections::object;
import std::core::test;
import std::io::file;
import std::math;
import std::math::vector;
import image;
import image::png;
import kiln::glb;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::preview;
import kiln::tex;
import kiln_trim_vcolor_helpers;

fn void test_trim_strip_u_rotated_plank_and_slender_beam()
{
	TrimSheet sheet;
	sheet.init(mem);
	defer sheet.free();
	sheet.tex_w = 1024.0;
	sheet.tex_h = 1024.0;
	sheet.pad_px = 2.0;
	sheet.meters = 0.5;
	sheet.add_region({
		.name = "plank",
		.kind = STRIP_U,
		.u0 = 0.0, .v0 = 0.25, .u1 = 1.0, .v1 = 0.5,
		.pad_u = -1.0, .pad_v = -1.0, .meters = 0.5,
	});

	TrimRegion eff = sheet.effective_region(sheet.find_region("plank")!!);
	double pad_v = 2.0 / 1024.0;
	test::eq_approx(eff.u0, 0.0, delta: 1e-9);
	test::eq_approx(eff.u1, 1.0, delta: 1e-9);
	test::eq_approx(eff.v0, 0.25 + pad_v, delta: 1e-9);
	test::eq_approx(eff.v1, 0.5 - pad_v, delta: 1e-9);

	// Rotated rectangular plank: 2.0 x 0.1 x 0.3 rotated around Y by 35 deg.
	PolyMesh plank = mesh::prim_box(2.0, 0.1, 0.3)!!;
	defer plank.free();
	mesh::op_rot(&plank, 0.0, 35.0, 0.0);

	TrimMapOpts opts = mesh::default_trim_map_opts(eff);
	opts.proj = AUTO;
	opts.fit = AUTO;
	mesh::op_uv_trim(&plank, opts)!!;

	test::eq(plank.uvs.len(), plank.face_verts.len());
	bool saw_long_face = false;
	for (sz fi = 0; fi < plank.faces.len(); fi++)
	{
		Face f = plank.faces[fi];
		float min_u = float::max;
		float max_u = -float::max;
		float min_v = float::max;
		float max_v = -float::max;
		for (sz k = 0; k < f.count; k++)
		{
			Vec2f uv = plank.uvs[f.start + k];
			test::ge((double)uv.y, eff.v0 - 1e-6);
			test::le((double)uv.y, eff.v1 + 1e-6);
			if (uv.x < min_u) min_u = uv.x;
			if (uv.x > max_u) max_u = uv.x;
			if (uv.y < min_v) min_v = uv.y;
			if (uv.y > max_v) max_v = uv.y;
		}
		if (math::abs(plank.face_normal(fi).y) > 0.9)
		{
			saw_long_face = true;
			test::eq_approx((double)(max_u - min_u), 2.0 / 0.5, delta: 1e-3);
			test::eq_approx((double)min_u, 0.0, delta: 1e-5);
			test::eq_approx((double)min_v, eff.v0, delta: 1e-5);
			test::eq_approx((double)max_v, eff.v1, delta: 1e-5);
		}
	}
	test::eq(saw_long_face, true);

	// Slender beam (4.0 x 0.2 x 0.2): compare AUTO vs CYLINDRICAL(X) vs FACE.
	PolyMesh beam_auto = mesh::prim_box(4.0, 0.2, 0.2)!!;
	defer beam_auto.free();
	PolyMesh beam_cyl = beam_auto.clone(mem);
	defer beam_cyl.free();
	PolyMesh beam_face = beam_auto.clone(mem);
	defer beam_face.free();

	mesh::op_uv_trim(&beam_auto, opts)!!;

	TrimMapOpts cyl_opts = opts;
	cyl_opts.proj = CYLINDRICAL;
	cyl_opts.axis = X;
	mesh::op_uv_trim(&beam_cyl, cyl_opts)!!;

	TrimMapOpts face_opts = opts;
	face_opts.proj = FACE;
	mesh::op_uv_trim(&beam_face, face_opts)!!;

	float auto_max_u = 0.0f;
	float cyl_max_u = 0.0f;
	float face_max_u = 0.0f;
	for (sz i = 0; i < beam_auto.uvs.len(); i++)
	{
		test::ge((double)beam_auto.uvs[i].y, eff.v0 - 1e-6);
		test::le((double)beam_auto.uvs[i].y, eff.v1 + 1e-6);
		if (beam_auto.uvs[i].x > auto_max_u) auto_max_u = beam_auto.uvs[i].x;
		if (beam_cyl.uvs[i].x > cyl_max_u) cyl_max_u = beam_cyl.uvs[i].x;
		if (beam_face.uvs[i].x > face_max_u) face_max_u = beam_face.uvs[i].x;
	}
	// Slender 4-sided rectangular beam (4.0 x 0.2 x 0.2) stays flat per-face under AUTO
	// (fewer than 6 distinct radial side-face normals), matching FACE (8.0) instead of CYLINDRICAL.
	test::eq_approx((double)face_max_u, 4.0 / 0.5, delta: 1e-3);
	test::eq_approx((double)auto_max_u, (double)face_max_u, delta: 1e-3);
	test::lt((double)cyl_max_u, 2.5);
}

fn void test_trim_strip_u_cylinder_and_hoop()
{
	TrimRegion region = {
		.name = "iron",
		.kind = STRIP_U,
		.u0 = 0.0, .v0 = 0.6, .u1 = 1.0, .v1 = 0.75,
		.pad_u = 4.0 / 1024.0, .pad_v = 4.0 / 1024.0,
		.meters = 0.5,
	};
	double ev0 = 0.6 + 4.0 / 1024.0;
	double ev1 = 0.75 - 4.0 / 1024.0;
	double radius = 0.5;
	int segs = 24;
	double expected_circ_u = (2.0 * math::PI * radius) / region.meters;
	double expected_seg_u = expected_circ_u / (double)segs;

	TrimProj[2] projs = { AUTO, CYLINDRICAL };
	foreach (proj : projs)
	{
		PolyMesh cyl = mesh::prim_cyl(radius, 1.2, segs: segs)!!;
		defer cyl.free();
		TrimMapOpts opts = mesh::default_trim_map_opts(region);
		opts.proj = proj;
		opts.axis = Y;
		mesh::op_uv_trim(&cyl, opts)!!;

		float min_u = float::max;
		float max_u = -float::max;
		for (sz fi = 0; fi < cyl.faces.len(); fi++)
		{
			Face f = cyl.faces[fi];
			float fmin_u = float::max;
			float fmax_u = -float::max;
			for (sz k = 0; k < f.count; k++)
			{
				Vec2f uv = cyl.uvs[f.start + k];
				test::ge((double)uv.y, ev0 - 1e-6);
				test::le((double)uv.y, ev1 + 1e-6);
				if (uv.x < fmin_u) fmin_u = uv.x;
				if (uv.x > fmax_u) fmax_u = uv.x;
			}
			if (math::abs(cyl.face_normal(fi).y) < 0.2)
			{
				test::eq_approx((double)(fmax_u - fmin_u), expected_seg_u, delta: 0.02);
				test::lt((double)(fmax_u - fmin_u), 0.5);
				if (fmin_u < min_u) min_u = fmin_u;
				if (fmax_u > max_u) max_u = fmax_u;
			}
		}
		test::gt((double)(max_u - min_u), expected_circ_u * 0.90);
		test::lt((double)(max_u - min_u), expected_circ_u * 1.15);

		PolyMesh hoop = kiln_trim_vcolor_helpers::make_open_hoop(radius, 0.15, segs);
		defer hoop.free();
		mesh::op_uv_trim(&hoop, opts)!!;

		float hmin_u = float::max;
		float hmax_u = -float::max;
		for (sz fi = 0; fi < hoop.faces.len(); fi++)
		{
			Face f = hoop.faces[fi];
			float fmin_u = float::max;
			float fmax_u = -float::max;
			for (sz k = 0; k < f.count; k++)
			{
				Vec2f uv = hoop.uvs[f.start + k];
				test::ge((double)uv.y, ev0 - 1e-6);
				test::le((double)uv.y, ev1 + 1e-6);
				if (uv.x < fmin_u) fmin_u = uv.x;
				if (uv.x > fmax_u) fmax_u = uv.x;
			}
			test::eq_approx((double)(fmax_u - fmin_u), expected_seg_u, delta: 0.02);
			test::lt((double)(fmax_u - fmin_u), 0.5);
			if (fmin_u < hmin_u) hmin_u = fmin_u;
			if (fmax_u > hmax_u) hmax_u = fmax_u;
		}
		test::gt((double)(hmax_u - hmin_u), expected_circ_u * 0.90);
		test::lt((double)(hmax_u - hmin_u), expected_circ_u * 1.15);
	}
}

fn void test_trim_rect_fit_pad_rot_flip_and_full_span_strip()
{
	// 4:1 horizontal quad mapped into [0.2, 0.6] x [0.2, 0.8] with pad (0.02, 0.03) -> [0.22, 0.58] x [0.23, 0.77].
	TrimRegion rect = {
		.name = "panel",
		.kind = RECT,
		.u0 = 0.2, .v0 = 0.2, .u1 = 0.6, .v1 = 0.8,
		.pad_u = 0.02, .pad_v = 0.03,
		.meters = 1.0,
	};
	double eu0 = 0.22;
	double eu1 = 0.58;
	double ev0 = 0.23;
	double ev1 = 0.77;

	PolyMesh stretch = mesh::prim_plane(4.0, 1.0, 1, 1)!!;
	defer stretch.free();
	TrimMapOpts s_opts = mesh::default_trim_map_opts(rect);
	s_opts.proj = FACE;
	s_opts.fit = STRETCH;
	mesh::op_uv_trim(&stretch, s_opts)!!;

	float s_min_u = float::max;
	float s_max_u = -float::max;
	float s_min_v = float::max;
	float s_max_v = -float::max;
	foreach (uv : stretch.uvs)
	{
		if (uv.x < s_min_u) s_min_u = uv.x;
		if (uv.x > s_max_u) s_max_u = uv.x;
		if (uv.y < s_min_v) s_min_v = uv.y;
		if (uv.y > s_max_v) s_max_v = uv.y;
	}
	test::eq_approx((double)s_min_u, eu0, delta: 1e-5);
	test::eq_approx((double)s_max_u, eu1, delta: 1e-5);
	test::eq_approx((double)s_min_v, ev0, delta: 1e-5);
	test::eq_approx((double)s_max_v, ev1, delta: 1e-5);

	// CONTAIN preserves 4:1 metric aspect inside the 0.36 x 0.54 padded rect -> full U, letterboxed V.
	PolyMesh contain = mesh::prim_plane(4.0, 1.0, 1, 1)!!;
	defer contain.free();
	TrimMapOpts c_opts = s_opts;
	c_opts.fit = CONTAIN;
	mesh::op_uv_trim(&contain, c_opts)!!;

	float c_min_u = float::max;
	float c_max_u = -float::max;
	float c_min_v = float::max;
	float c_max_v = -float::max;
	foreach (uv : contain.uvs)
	{
		test::ge((double)uv.x, eu0 - 1e-6);
		test::le((double)uv.x, eu1 + 1e-6);
		test::ge((double)uv.y, ev0 - 1e-6);
		test::le((double)uv.y, ev1 + 1e-6);
		if (uv.x < c_min_u) c_min_u = uv.x;
		if (uv.x > c_max_u) c_max_u = uv.x;
		if (uv.y < c_min_v) c_min_v = uv.y;
		if (uv.y > c_max_v) c_max_v = uv.y;
	}
	test::eq_approx((double)c_min_u, eu0, delta: 1e-5);
	test::eq_approx((double)c_max_u, eu1, delta: 1e-5);
	test::gt((double)c_min_v, ev0 + 0.1);
	test::lt((double)c_max_v, ev1 - 0.1);
	test::eq_approx((double)(c_max_v - c_min_v), 0.36 / 4.0, delta: 1e-4);

	// rot=90, flip_u, flip_v, and extreme offset all remain strictly inside the padded rect.
	PolyMesh xform = mesh::prim_plane(4.0, 1.0, 1, 1)!!;
	defer xform.free();
	TrimMapOpts r_opts = s_opts;
	r_opts.rot_deg = 90.0;
	r_opts.flip_u = true;
	r_opts.flip_v = true;
	mesh::op_uv_trim(&xform, r_opts)!!;

	PolyMesh base_rot = mesh::prim_plane(4.0, 1.0, 1, 1)!!;
	defer base_rot.free();
	TrimMapOpts br_opts = s_opts;
	br_opts.rot_deg = 90.0;
	mesh::op_uv_trim(&base_rot, br_opts)!!;

	for (sz i = 0; i < xform.uvs.len(); i++)
	{
		Vec2f uv = xform.uvs[i];
		test::ge((double)uv.x, eu0 - 1e-6);
		test::le((double)uv.x, eu1 + 1e-6);
		test::ge((double)uv.y, ev0 - 1e-6);
		test::le((double)uv.y, ev1 + 1e-6);
		test::eq_approx((double)uv.x, eu0 + eu1 - (double)base_rot.uvs[i].x, delta: 1e-5);
		test::eq_approx((double)uv.y, ev0 + ev1 - (double)base_rot.uvs[i].y, delta: 1e-5);
	}

	TrimMapOpts clamped_opts = r_opts;
	clamped_opts.offset = { 5.0, -5.0 };
	mesh::op_uv_trim(&xform, clamped_opts)!!;
	foreach (uv : xform.uvs)
	{
		test::ge((double)uv.x, eu0 - 1e-6);
		test::le((double)uv.x, eu1 + 1e-6);
		test::ge((double)uv.y, ev0 - 1e-6);
		test::le((double)uv.y, ev1 + 1e-6);
	}

	// Full-span STRIP_U does not receive horizontal padding; full-span STRIP_V does not receive vertical padding.
	TrimRegion full_u = { .kind = STRIP_U, .u0 = 0.0, .v0 = 0.2, .u1 = 1.0, .v1 = 0.4, .pad_u = 0.05, .pad_v = 0.02, .meters = 1.0 };
	double fu0, fv0, fu1, fv1;
	mesh::compute_effective_trim_bounds(full_u, &fu0, &fv0, &fu1, &fv1);
	test::eq_approx(fu0, 0.0, delta: 1e-9);
	test::eq_approx(fu1, 1.0, delta: 1e-9);
	test::eq_approx(fv0, 0.22, delta: 1e-9);
	test::eq_approx(fv1, 0.38, delta: 1e-9);

	TrimRegion full_v = { .kind = STRIP_V, .u0 = 0.2, .v0 = 0.0, .u1 = 0.4, .v1 = 1.0, .pad_u = 0.02, .pad_v = 0.05, .meters = 1.0 };
	double vv_u0, vv_v0, vv_u1, vv_v1;
	mesh::compute_effective_trim_bounds(full_v, &vv_u0, &vv_v0, &vv_u1, &vv_v1);
	test::eq_approx(vv_u0, 0.22, delta: 1e-9);
	test::eq_approx(vv_u1, 0.38, delta: 1e-9);
	test::eq_approx(vv_v0, 0.0, delta: 1e-9);
	test::eq_approx(vv_v1, 1.0, delta: 1e-9);

	PolyMesh tile_q = mesh::prim_plane(1.0, 1.0, 1, 1)!!;
	defer tile_q.free();
	TrimMapOpts t_opts = mesh::default_trim_map_opts(full_u);
	t_opts.proj = FACE;
	t_opts.fit = METER;
	mesh::op_uv_trim(&tile_q, t_opts)!!;
	float tmin_u = float::max;
	float tmax_u = -float::max;
	foreach (uv : tile_q.uvs)
	{
		if (uv.x < tmin_u) tmin_u = uv.x;
		if (uv.x > tmax_u) tmax_u = uv.x;
	}
	test::eq_approx((double)tmin_u, 0.0, delta: 1e-5);
	test::eq_approx((double)tmax_u, 1.0, delta: 1e-5);
}

fn void test_trim_per_face_selection_preserves_unselected()
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();
	mesh::op_uv_project(&box, BOX, 1.0)!!;
	Vec2f[] orig_uvs = kiln_trim_vcolor_helpers::copy_uvs(&box, mem);
	defer alloc::free(mem, orig_uvs);

	FaceSelector top_sel = { .kind = TOP };
	TrimRegion r = {
		.kind = RECT,
		.u0 = 0.1, .v0 = 0.2, .u1 = 0.4, .v1 = 0.5,
		.pad_u = 0.01, .pad_v = 0.01, .meters = 1.0,
	};
	TrimMapOpts opts = mesh::default_trim_map_opts(r);
	opts.proj = FACE;
	opts.fit = STRETCH;
	mesh::op_uv_trim(&box, opts, &top_sel)!!;

	for (sz fi = 0; fi < box.faces.len(); fi++)
	{
		Face f = box.faces[fi];
		bool is_top = box.face_normal(fi).y > 0.9;
		for (sz k = 0; k < f.count; k++)
		{
			sz slot = f.start + k;
			Vec2f uv = box.uvs[slot];
			if (is_top)
			{
				test::ge((double)uv.x, 0.11 - 1e-6);
				test::le((double)uv.x, 0.39 + 1e-6);
				test::ge((double)uv.y, 0.21 - 1e-6);
				test::le((double)uv.y, 0.49 + 1e-6);
			}
			else
			{
				test::eq_approx((double)uv.x, (double)orig_uvs[slot].x, delta: 1e-6);
				test::eq_approx((double)uv.y, (double)orig_uvs[slot].y, delta: 1e-6);
			}
		}
	}
}

fn void test_uv_project_faces_nonuniform_rot_flip()
{
	PolyMesh box = mesh::prim_box(2.0, 2.0, 2.0)!!;
	defer box.free();
	mesh::op_uv_project(&box, BOX, 1.0)!!;
	Vec2f[] orig_uvs = kiln_trim_vcolor_helpers::copy_uvs(&box, mem);
	defer alloc::free(mem, orig_uvs);

	FaceSelector top_sel = { .kind = TOP };
	mesh::op_uv_project(
		&box, BOX,
		scale: 1.0, axis: Y, flip_v: false, offset: { 0.0, 0.0 },
		scale_uv: { 2.0, 0.5 }, rot_deg: 90.0, flip_u: true, sel: &top_sel
	)!!;

	for (sz fi = 0; fi < box.faces.len(); fi++)
	{
		Face f = box.faces[fi];
		bool is_top = box.face_normal(fi).y > 0.9;
		for (sz k = 0; k < f.count; k++)
		{
			sz slot = f.start + k;
			Vec2f uv = box.uvs[slot];
			if (is_top)
			{
				// Raw BOX top UV is (u0, v0); rot CCW 90 -> (-v0, u0); scale (2, 0.5) & flip_u -> (2*v0, 0.5*u0).
				Vec2f orig = orig_uvs[slot];
				test::eq_approx((double)uv.x, (double)(2.0f * orig.y), delta: 1e-5);
				test::eq_approx((double)uv.y, (double)(0.5f * orig.x), delta: 1e-5);
			}
			else
			{
				test::eq_approx((double)uv.x, (double)orig_uvs[slot].x, delta: 1e-6);
				test::eq_approx((double)uv.y, (double)orig_uvs[slot].y, delta: 1e-6);
			}
		}
	}
}

fn void test_uv_transform_and_uv_missing()
{
	PolyMesh no_uv = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer no_uv.free();
	no_uv.uvs.clear();
	test::@error(mesh::op_uv_transform(&no_uv), mesh::UV_MISSING);
	test::@error(mesh::op_uv_jitter(&no_uv), mesh::UV_MISSING);

	PolyMesh box = mesh::prim_box(2.0, 2.0, 2.0)!!;
	defer box.free();
	mesh::op_uv_project(&box, BOX, 1.0)!!;
	Vec2f[] orig_uvs = kiln_trim_vcolor_helpers::copy_uvs(&box, mem);
	defer alloc::free(mem, orig_uvs);

	FaceSelector top_sel = { .kind = TOP };
	// Shift top UVs off origin first so center_pivot exercises a non-zero mean pivot.
	mesh::op_uv_transform(&box, offset: { 2.0, 3.0 }, sel: &top_sel)!!;
	Vec2f[] shifted_uvs = kiln_trim_vcolor_helpers::copy_uvs(&box, mem);
	defer alloc::free(mem, shifted_uvs);

	// Top UV mean is (2.0, 3.0). Transform: (p - pivot) * (-2.0, 0.5) -> rot 90 CCW -> + pivot + (1.0, -0.5).
	mesh::op_uv_transform(
		&box,
		scale: { 2.0, 0.5 }, offset: { 1.0, -0.5 }, rot_deg: 90.0,
		flip_u: true, flip_v: false, pivot: { 99.0, 99.0 }, center_pivot: true, sel: &top_sel
	)!!;

	for (sz fi = 0; fi < box.faces.len(); fi++)
	{
		Face f = box.faces[fi];
		bool is_top = box.face_normal(fi).y > 0.9;
		for (sz k = 0; k < f.count; k++)
		{
			sz slot = f.start + k;
			Vec2f uv = box.uvs[slot];
			if (is_top)
			{
				double dx = (double)shifted_uvs[slot].x - 2.0;
				double dy = (double)shifted_uvs[slot].y - 3.0;
				double sx = dx * -2.0;
				double sy = dy * 0.5;
				double want_u = -sy + 2.0 + 1.0;
				double want_v = sx + 3.0 - 0.5;
				test::eq_approx((double)uv.x, want_u, delta: 1e-5);
				test::eq_approx((double)uv.y, want_v, delta: 1e-5);
			}
			else
			{
				test::eq_approx((double)uv.x, (double)orig_uvs[slot].x, delta: 1e-6);
				test::eq_approx((double)uv.y, (double)orig_uvs[slot].y, delta: 1e-6);
			}
		}
	}
}

fn void test_uv_jitter_strip_safe()
{
	PolyMesh m = kiln_trim_vcolor_helpers::make_quad_strip_islands(4, 2.0);
	defer m.free();
	Vec2f[] orig_uvs = kiln_trim_vcolor_helpers::copy_uvs(&m, mem);
	defer alloc::free(mem, orig_uvs);

	PolyMesh m_same = m.clone(mem);
	defer m_same.free();
	PolyMesh m_diff = m.clone(mem);
	defer m_diff.free();

	mesh::op_uv_jitter(&m, offset: 1.0, seed: 42, flip_u: true, offset_v: 0.0)!!;
	mesh::op_uv_jitter(&m_same, offset: 1.0, seed: 42, flip_u: true, offset_v: 0.0)!!;
	mesh::op_uv_jitter(&m_diff, offset: 1.0, seed: 1337, flip_u: true, offset_v: 0.0)!!;

	bool any_seed_diff = false;
	List {float} island_u0;
	island_u0.tinit(4);
	for (sz i = 0; i < m.uvs.len(); i++)
	{
		// Strip-safe jitter must leave every single V coordinate 100% unchanged.
		test::eq(m.uvs[i].y, orig_uvs[i].y);
		test::eq(m.uvs[i].x, m_same.uvs[i].x);
		test::eq(m.uvs[i].y, m_same.uvs[i].y);
		if (math::abs(m.uvs[i].x - m_diff.uvs[i].x) > 1e-4f) any_seed_diff = true;
	}
	test::eq(any_seed_diff, true);

	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		float u0 = m.uvs[m.faces[fi].start].x;
		bool dup = false;
		foreach (seen : island_u0)
		{
			if (math::abs(seen - u0) < 1e-4f) dup = true;
		}
		if (!dup) island_u0.push(u0);
	}
	test::ge(island_u0.len(), (sz)3);
}

fn void test_tint_srgb_to_linear_and_mode()
{
	float mid = 128.0f / 255.0f;
	float expected_lin = kmath::srgb_to_linear(mid);
	test::eq_approx((double)expected_lin, 0.21586, delta: 1e-4);

	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();
	mesh::op_tint(&box, { mid, mid, mid, 1.0f })!!;

	test::eq(box.vcolor_mode, VColorMode.TINT);
	test::eq(box.vcolors.len(), box.verts.len());
	foreach (c : box.vcolors)
	{
		test::eq_approx((double)c.x, (double)expected_lin, delta: 1e-5);
		test::eq_approx((double)c.y, (double)expected_lin, delta: 1e-5);
		test::eq_approx((double)c.z, (double)expected_lin, delta: 1e-5);
		test::eq_approx((double)c.w, 1.0, delta: 1e-6);
		test::lt((double)c.x, 0.25);
	}

	// Verify DSL tint("#808080") matches sRGB-to-linear conversion.
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	EvalResult r = ev.eval(`p = box(1) | tint("#808080")`);
	defer r.free();
	assert(r.ok, "tint DSL failed: %s", r.error);
	ScenePart* part = ev.scene.find_part("p")!!;
	test::eq(part.mesh.vcolor_mode, VColorMode.TINT);
	test::eq_approx((double)part.mesh.vcolors[0].x, (double)expected_lin, delta: 1e-5);
}

fn void test_vcolor_merge_backfill_tint_white_vs_mask_black()
{
	PolyMesh plain = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer plain.free();
	PolyMesh tinted = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer tinted.free();
	mesh::op_tint(&tinted, { 0.5f, 0.25f, 0.1f, 1.0f })!!;
	Vec4f tint_col = tinted.vcolors[0];

	// dst.append: untinted + tinted -> white backfill.
	PolyMesh a1 = plain.clone(mem);
	defer a1.free();
	a1.append(&tinted);
	test::eq(a1.vcolor_mode, VColorMode.TINT);
	test::eq(kiln_trim_vcolor_helpers::vec4_near(a1.vcolors[0], { 1.0f, 1.0f, 1.0f, 1.0f }), true);
	test::eq(kiln_trim_vcolor_helpers::vec4_near(a1.vcolors[plain.verts.len()], tint_col), true);

	// dst.append: tinted + untinted -> white backfill.
	PolyMesh a2 = tinted.clone(mem);
	defer a2.free();
	a2.append(&plain);
	test::eq(a2.vcolor_mode, VColorMode.TINT);
	test::eq(kiln_trim_vcolor_helpers::vec4_near(a2.vcolors[0], tint_col), true);
	test::eq(kiln_trim_vcolor_helpers::vec4_near(a2.vcolors[tinted.verts.len()], { 1.0f, 1.0f, 1.0f, 1.0f }), true);

	// op_merge: both orderings backfill white in TINT mode.
	PolyMesh[2] pair_pt = { plain, tinted };
	PolyMesh m1 = mesh::op_merge(pair_pt[..], mem);
	defer m1.free();
	test::eq(m1.vcolor_mode, VColorMode.TINT);
	test::eq(kiln_trim_vcolor_helpers::vec4_near(m1.vcolors[0], { 1.0f, 1.0f, 1.0f, 1.0f }), true);
	test::eq(kiln_trim_vcolor_helpers::vec4_near(m1.vcolors[plain.verts.len()], tint_col), true);

	PolyMesh[2] pair_tp = { tinted, plain };
	PolyMesh m2 = mesh::op_merge(pair_tp[..], mem);
	defer m2.free();
	test::eq(m2.vcolor_mode, VColorMode.TINT);
	test::eq(kiln_trim_vcolor_helpers::vec4_near(m2.vcolors[0], tint_col), true);
	test::eq(kiln_trim_vcolor_helpers::vec4_near(m2.vcolors[tinted.verts.len()], { 1.0f, 1.0f, 1.0f, 1.0f }), true);

	// MASK mode (op_paint_vcolor) remains backwards-compatible: fills { 0, 0, 0, 1 }.
	PolyMesh masked = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer masked.free();
	mesh::op_paint_vcolor(&masked, {
		.channel = RGBA,
		.source = CONSTANT,
		.blend = REPLACE,
		.strength = 1.0,
		.color = { 0.8f, 0.2f, 0.1f, 1.0f },
	});
	test::eq(masked.vcolor_mode, VColorMode.MASK);

	PolyMesh m3 = plain.clone(mem);
	defer m3.free();
	m3.append(&masked);
	test::eq(m3.vcolor_mode, VColorMode.MASK);
	test::eq(kiln_trim_vcolor_helpers::vec4_near(m3.vcolors[0], { 0.0f, 0.0f, 0.0f, 1.0f }), true);
	test::eq(kiln_trim_vcolor_helpers::vec4_near(m3.vcolors[plain.verts.len()], { 0.8f, 0.2f, 0.1f, 1.0f }), true);

	PolyMesh[2] pair_pm = { plain, masked };
	PolyMesh m4 = mesh::op_merge(pair_pm[..], mem);
	defer m4.free();
	test::eq(m4.vcolor_mode, VColorMode.MASK);
	test::eq(kiln_trim_vcolor_helpers::vec4_near(m4.vcolors[0], { 0.0f, 0.0f, 0.0f, 1.0f }), true);
}

fn void test_tint_sel_top_sharp_no_bleed()
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();
	sz orig_verts = box.verts.len();

	FaceSelector top_sel = { .kind = TOP };
	Vec4f srgb = { 0.2f, 0.4f, 0.8f, 1.0f };
	Vec4f want_lin = {
		kmath::srgb_to_linear(srgb.x),
		kmath::srgb_to_linear(srgb.y),
		kmath::srgb_to_linear(srgb.z),
		1.0f,
	};
	mesh::op_tint(&box, srgb, 1.0, REPLACE, sharp: true, sel: &top_sel)!!;

	test::eq(box.verts.len(), orig_verts + 4);
	for (sz fi = 0; fi < box.faces.len(); fi++)
	{
		Face f = box.faces[fi];
		bool is_top = box.face_normal(fi).y > 0.9;
		for (sz k = 0; k < f.count; k++)
		{
			Vec4f c = box.vcolors[box.face_verts[f.start + k]];
			if (is_top)
			{
				test::eq(kiln_trim_vcolor_helpers::vec4_near(c, want_lin), true);
			}
			else
			{
				test::eq(kiln_trim_vcolor_helpers::vec4_near(c, { 1.0f, 1.0f, 1.0f, 1.0f }), true);
			}
		}
	}
}

fn void test_vcolor_jitter_island_face_part_determinism()
{
	PolyMesh islands;
	islands.init(mem);
	defer islands.free();
	for (int i = 0; i < 4; i++)
	{
		PolyMesh b = mesh::prim_box(0.5, 0.5, 0.5)!!;
		defer b.free();
		mesh::op_move(&b, (double)i * 1.5, 0.0, 0.0);
		islands.append(&b);
	}

	PolyMesh isl_same = islands.clone(mem);
	defer isl_same.free();
	PolyMesh isl_diff = islands.clone(mem);
	defer isl_diff.free();

	mesh::op_vcolor_jitter(&islands, val: 0.4, hue: 0.3, sat: 0.4, seed: 7, by: ISLAND)!!;
	mesh::op_vcolor_jitter(&isl_same, val: 0.4, hue: 0.3, sat: 0.4, seed: 7, by: ISLAND)!!;
	mesh::op_vcolor_jitter(&isl_diff, val: 0.4, hue: 0.3, sat: 0.4, seed: 99, by: ISLAND)!!;

	Vec4f[4] isl_cols;
	bool any_diff_seed = false;
	for (sz i = 0; i < islands.vcolors.len(); i++)
	{
		Vec4f c = islands.vcolors[i];
		test::gt(c.x, 0.0f);
		test::le(c.x, 1.0f);
		test::gt(c.y, 0.0f);
		test::le(c.y, 1.0f);
		test::gt(c.z, 0.0f);
		test::le(c.z, 1.0f);
		test::eq(kiln_trim_vcolor_helpers::vec4_near(c, isl_same.vcolors[i], 1e-6f), true);
		if (!kiln_trim_vcolor_helpers::vec4_near(c, isl_diff.vcolors[i], 1e-4f)) any_diff_seed = true;
	}
	test::eq(any_diff_seed, true);
	for (sz i = 0; i < 4; i++)
	{
		isl_cols[i] = islands.vcolors[i * 8];
		for (sz k = 1; k < 8; k++)
		{
			test::eq(kiln_trim_vcolor_helpers::vec4_near(islands.vcolors[i * 8 + k], isl_cols[i], 1e-6f), true);
		}
	}
	test::ge(kiln_trim_vcolor_helpers::count_distinct_vec4(isl_cols[..]), (sz)3);

	// FACE mode splits shared vertices and produces distinct colors per face.
	PolyMesh fbox = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer fbox.free();
	mesh::op_vcolor_jitter(&fbox, val: 0.4, hue: 0.25, sat: 0.35, seed: 7, by: FACE, sharp: true)!!;
	Vec4f[6] face_cols;
	for (sz fi = 0; fi < 6; fi++)
	{
		Face f = fbox.faces[fi];
		Vec4f fc = fbox.vcolors[fbox.face_verts[f.start]];
		test::gt(fc.x, 0.0f);
		test::le(fc.x, 1.0f);
		face_cols[fi] = fc;
		for (sz k = 1; k < f.count; k++)
		{
			test::eq(kiln_trim_vcolor_helpers::vec4_near(fbox.vcolors[fbox.face_verts[f.start + k]], fc, 1e-6f), true);
		}
	}
	test::ge(kiln_trim_vcolor_helpers::count_distinct_vec4(face_cols[..]), (sz)4);

	// PART mode assigns one uniform color across multiple disconnected islands.
	PolyMesh p1;
	p1.init(mem);
	defer p1.free();
	for (int i = 0; i < 2; i++)
	{
		PolyMesh b = mesh::prim_box(0.5, 0.5, 0.5)!!;
		defer b.free();
		mesh::op_move(&b, (double)i * 2.0, 0.0, 0.0);
		p1.append(&b);
	}
	PolyMesh p2 = p1.clone(mem);
	defer p2.free();
	mesh::op_vcolor_jitter(&p1, val: 0.4, hue: 0.2, sat: 0.3, seed: 7, by: PART)!!;
	mesh::op_vcolor_jitter(&p2, val: 0.4, hue: 0.2, sat: 0.3, seed: 19, by: PART)!!;
	foreach (c : p1.vcolors)
	{
		test::eq(kiln_trim_vcolor_helpers::vec4_near(c, p1.vcolors[0], 1e-6f), true);
		test::gt(c.x, 0.0f);
		test::le(c.x, 1.0f);
	}
	test::eq(kiln_trim_vcolor_helpers::vec4_near(p1.vcolors[0], p2.vcolors[0], 1e-4f), false);
}

fn void test_vcolor_ao_darkens_concave_corner()
{
	PolyMesh prism = kiln_trim_vcolor_helpers::make_concave_l_prism();
	defer prism.free();
	mesh::op_vcolor_ao(&prism, strength: 0.85, radius: 1.5, blur: 0)!!;

	test::eq(prism.vcolor_mode, VColorMode.TINT);
	// Vertices 3 and 9 sit at the inner concave 90-degree crease (x=1, y=1).
	float concave_avg = 0.5f * (prism.vcolors[3].x + prism.vcolors[9].x);
	// Vertices 1 and 7 sit at an outer convex corner (x=2, y=0).
	float convex_avg = 0.5f * (prism.vcolors[1].x + prism.vcolors[7].x);
	test::lt(concave_avg, 0.99f);
	test::lt(concave_avg, convex_avg - 0.05f);
}

fn void test_vcolor_grad_mesh_and_dsl_group()
{
	PolyMesh bar = kiln_trim_vcolor_helpers::make_vertical_stack_bar(4, 1.0, 4.0);
	defer bar.free();

	float dark_srgb = 32.0f / 255.0f;
	float dark_lin = kmath::srgb_to_linear(dark_srgb);
	mesh::op_vcolor_grad(
		&bar, { dark_srgb, dark_srgb, dark_srgb, 1.0f }, { 1.0f, 1.0f, 1.0f, 1.0f },
		axis: Y, lo: 0.0, hi: 1.0, strength: 1.0, blend: MUL
	)!!;

	test::eq(bar.vcolor_mode, VColorMode.TINT);
	float prev_y_col = -1.0f;
	for (sz level = 0; level <= 4; level++)
	{
		float c = bar.vcolors[level * 4].x;
		test::gt(c, prev_y_col);
		prev_y_col = c;
	}
	test::eq_approx((double)bar.vcolors[0].x, (double)dark_lin, delta: 1e-4);
	test::eq_approx((double)bar.vcolors[8].x, (double)(0.5f * (dark_lin + 1.0f)), delta: 1e-4);
	test::eq_approx((double)bar.vcolors[16].x, 1.0, delta: 1e-4);

	// DSL GROUP variant shares global bounds across children for vcolor_grad.
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	EvalResult r = ev.eval(
`_low  = box(1, 1, 1) | move(0, 0.5, 0)
_high = box(1, 1, 1) | move(0, 3.5, 0)
_stack = group(low=_low, high=_high)
  | vcolor_jitter(val=0.25, seed=5, by="part")
  | vcolor_grad("#303030", "#ffffff", axis=y, lo=0, hi=1)`);
	defer r.free();
	assert(r.ok, "group vcolor DSL failed: %s", r.error);

	// Inspect the group's children directly from evaluator vars.
	lang::Value* g_val = ev.vars.get_ref("_stack") ?? null;
	assert(g_val != null && g_val.kind == GROUP && g_val.group != null, "Expected group var '_stack'");
	PolyMesh* low_m = null;
	PolyMesh* high_m = null;
	foreach (&ch : g_val.group.children)
	{
		if (ch.kind != MESH) continue;
		if (ch.name == "low") low_m = &ch.mesh;
		if (ch.name == "high") high_m = &ch.mesh;
	}
	assert(low_m != null && high_m != null, "Expected low and high child meshes");
	float low_bot = float::max;
	float low_top = -1.0f;
	float high_top = -1.0f;
	foreach (vi, v : low_m.verts)
	{
		if (v.y < 0.1 && low_m.vcolors[vi].x < low_bot) low_bot = low_m.vcolors[vi].x;
		if (v.y > 0.9 && low_m.vcolors[vi].x > low_top) low_top = low_m.vcolors[vi].x;
	}
	foreach (vi, v : high_m.verts)
	{
		if (v.y > 3.9 && high_m.vcolors[vi].x > high_top) high_top = high_m.vcolors[vi].x;
	}
	test::lt(low_bot, low_top);
	test::lt(low_top, high_top);
}

fn void test_dsl_trim_sheet_checkpoint_glb_and_errors()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`material trim_mat = pbr(color="#d8c0a0", rough=0.7)

sheet = trim_sheet(
  mat=trim_mat,
  size=(1024, 1024),
  meters=1.0,
  pad=2,
  grid=(4, 4),
  regions={
    oak_plank: strip(0, 256, px=true),
    iron_hoop: strip(256, 320, px=true, meters=0.5),
    crate_lid: rect(512, 512, 1024, 1024, px=true),
    emblem: cell(0, 2, w=1, h=1, mode="rect")
  }
)

r_names = sheet.regions
r_size = sheet.size
r_oak = sheet.oak_plank
r_hoop = sheet["iron_hoop"]
r_emblem = sheet.emblem
r_len = len(sheet)

crate = box(1.2, 0.8, 0.8)
  | trim(sheet, "oak_plank")
  | trim(sheet, "crate_lid", faces=top)
  | tint("#e8e0d0")
  | vcolor_jitter(val=0.15, seed=3, by="island")
  | vcolor_ao(strength=0.35, radius=0.4)
  | vcolor_grad("#909090", "#ffffff", axis=y, lo=0, hi=1)

hoop = cyl(0.55, 0.12, segs=20)
  | move(1.5, 0.4, 0.0)
  | trim(sheet, "iron_hoop")
  | tint("#a0a0a8")
  | vcolor_ao(strength=0.25, radius=0.3)

checkpoint("with_trim")
`;
	EvalResult r = ev.eval(script);
	defer r.free();
	assert(r.ok, "Trim DSL script failed: %s", r.error);

	// Check trim_sheet member & index access results.
	lang::Value* v_len = ev.vars.get_ref("r_len") ?? null;
	assert(v_len != null && v_len.kind == NUMBER);
	test::eq_approx(v_len.num, 4.0, delta: 1e-9);

	lang::Value* v_names = ev.vars.get_ref("r_names") ?? null;
	assert(v_names != null && v_names.kind == LIST && v_names.elems.len() == 4);

	lang::Value* v_size = ev.vars.get_ref("r_size") ?? null;
	assert(v_size != null && v_size.kind == TUPLE && v_size.elems.len() == 2);
	test::eq_approx(v_size.elems.get_ref(0).num, 1024.0, delta: 1e-9);
	test::eq_approx(v_size.elems.get_ref(1).num, 1024.0, delta: 1e-9);

	lang::Value* v_oak = ev.vars.get_ref("r_oak") ?? null;
	test::eq(kiln_trim_vcolor_helpers::record_str(v_oak, "kind")!!, "strip_u");
	test::eq_approx(kiln_trim_vcolor_helpers::record_num(v_oak, "v0")!!, 0.0, delta: 1e-9);
	test::eq_approx(kiln_trim_vcolor_helpers::record_num(v_oak, "v1")!!, 0.25, delta: 1e-9);

	lang::Value* v_hoop = ev.vars.get_ref("r_hoop") ?? null;
	test::eq(kiln_trim_vcolor_helpers::record_str(v_hoop, "name")!!, "iron_hoop");
	test::eq_approx(kiln_trim_vcolor_helpers::record_num(v_hoop, "v0")!!, 0.25, delta: 1e-9);
	test::eq_approx(kiln_trim_vcolor_helpers::record_num(v_hoop, "v1")!!, 0.3125, delta: 1e-9);
	test::eq_approx(kiln_trim_vcolor_helpers::record_num(v_hoop, "meters")!!, 0.5, delta: 1e-9);

	lang::Value* v_emblem = ev.vars.get_ref("r_emblem") ?? null;
	test::eq_approx(kiln_trim_vcolor_helpers::record_num(v_emblem, "u0")!!, 0.0, delta: 1e-9);
	test::eq_approx(kiln_trim_vcolor_helpers::record_num(v_emblem, "u1")!!, 0.25, delta: 1e-9);
	test::eq_approx(kiln_trim_vcolor_helpers::record_num(v_emblem, "v0")!!, 0.5, delta: 1e-9);
	test::eq_approx(kiln_trim_vcolor_helpers::record_num(v_emblem, "v1")!!, 0.75, delta: 1e-9);

	// Export GLB and verify single shared trim material, TEXCOORD_0, and COLOR_0 on multi-region mesh.
	String glb_path = "/tmp/kiln_trim_vcolor_test.glb";
	defer (void)file::delete(glb_path);
	GlbExportStats stats = glb::export_glb(&ev.scene, glb_path)!!;
	test::eq(stats.materials, (sz)1);

	Object* doc = kiln_trim_vcolor_helpers::parse_glb_json(glb_path, mem);
	defer doc.free();
	Object* mats = doc.get("materials")!!;
	test::eq(mats.get_len(), (sz)1);
	Object* meshes = doc.get("meshes")!!;
	Object* accessors = doc.get("accessors")!!;
	Object* crate_mesh = kiln_trim_vcolor_helpers::find_json_named(meshes, "crate")!!;
	Object* prims = crate_mesh.get("primitives")!!;
	test::eq(prims.get_len(), (sz)1);
	Object* prim0 = prims.get_at(0);
	test::eq(prim0.get_int("material")!!, 0);
	Object* attrs = prim0.get("attributes")!!;
	sz uv_acc = (sz)attrs.get_int("TEXCOORD_0")!!;
	sz col_acc = (sz)attrs.get_int("COLOR_0")!!;
	test::lt(uv_acc, accessors.get_len());
	test::lt(col_acc, accessors.get_len());
	test::gt(accessors.get_at(uv_acc).get_int("count")!!, 0);
	test::gt(accessors.get_at(col_acc).get_int("count")!!, 0);

	// Checkpoint / rollback / undo round-trip preserves TRIM_SHEET variable and regions.
	EvalResult r_mut = ev.eval("sheet = 123\ndel(\"crate\")");
	defer r_mut.free();
	assert(r_mut.ok, "Mutation failed: %s", r_mut.error);
	test::eq(ev.vars.get_ref("sheet")!!.kind, lang::ValueKind.NUMBER);
	test::eq(@ok(ev.scene.find_part("crate")), false);

	ev.rollback("with_trim")!!;
	lang::Value* restored_sheet = ev.vars.get_ref("sheet") ?? null;
	assert(restored_sheet != null && restored_sheet.kind == TRIM_SHEET && restored_sheet.trim_sheet != null);
	test::eq(restored_sheet.trim_sheet.regions.len(), (sz)4);
	test::eq(@ok(ev.scene.find_part("crate")), true);

	ev.undo()!!;
	test::eq(ev.vars.get_ref("sheet")!!.kind, lang::ValueKind.NUMBER);
	test::eq(@ok(ev.scene.find_part("crate")), false);

	ev.rollback("with_trim")!!;
	test::eq(ev.vars.get_ref("sheet")!!.kind, lang::ValueKind.TRIM_SHEET);

	// Invalid DSL inputs fail cleanly without corrupting evaluator state.
	String[6] bad_scripts = {
		`bad = box(1) | trim(sheet, "missing_region")`,
		`bad_sheet = trim_sheet(regions={ a: strip(0, 64, px=true) })`,
		`bad_sheet = trim_sheet(regions={ a: cell(0, 0) })`,
		`bad = box(1) | uv_jitter(offset=(-1, 0))`,
		`bad_sheet = trim_sheet(regions={ a: rect(0.2, 0.2, 1.2, 0.8) })`,
		`bad_sheet = trim_sheet(regions={ a: strip(0.8, 0.2) })`,
	};
	foreach (bad : bad_scripts)
	{
		EvalResult rb = ev.eval(bad);
		defer rb.free();
		test::eq(rb.ok, false);
		test::gt(rb.error.len, 0);
	}
	// Verify state stayed intact after all failed evals.
	test::eq(ev.vars.get_ref("sheet")!!.kind, lang::ValueKind.TRIM_SHEET);
	test::eq(@ok(ev.scene.find_part("crate")), true);
}

fn void test_preview_tinted_vs_untinted_luminance()
{
	Scene white_scene;
	white_scene.init(mem);
	defer white_scene.free();
	MatId w_mat = white_scene.upsert_material({
		.name = "white",
		.base_color = { 1.0f, 1.0f, 1.0f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.6f,
	});
	PolyMesh w_box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	w_box.set_material(w_mat);
	white_scene.set_part("box", w_box);

	Scene tinted_scene;
	tinted_scene.init(mem);
	defer tinted_scene.free();
	MatId t_mat = tinted_scene.upsert_material({
		.name = "white",
		.base_color = { 1.0f, 1.0f, 1.0f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.6f,
	});
	PolyMesh t_box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	t_box.set_material(t_mat);
	float q = 64.0f / 255.0f;
	mesh::op_tint(&t_box, { q, q, q, 1.0f })!!;
	tinted_scene.set_part("box", t_box);

	PreviewChannel[2] channels = { SHADED, ALBEDO };
	foreach (ch : channels)
	{
		Image img_white = preview::render_scene_image(&white_scene, {
			.view = FRONT, .width = 128, .height = 128, .channel = ch,
		}, mem)!!;
		defer img_white.free();

		Image img_tinted = preview::render_scene_image(&tinted_scene, {
			.view = FRONT, .width = 128, .height = 128, .channel = ch,
		}, mem)!!;
		defer img_tinted.free();

		int lum_white = kiln_trim_vcolor_helpers::pixel_luma(&img_white, 64, 64);
		int lum_tinted = kiln_trim_vcolor_helpers::pixel_luma(&img_tinted, 64, 64);
		test::gt(lum_white, lum_tinted + 4000);
	}
}

fn void test_glb_merge_all_tint_backfills_white()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	MatId mat = scene.upsert_material({
		.name = "shared",
		.base_color = { 1.0f, 1.0f, 1.0f, 1.0f },
		.roughness = 0.6f,
	});
	PolyMesh plain = mesh::prim_box(1.0, 1.0, 1.0)!!;
	plain.set_material(mat);
	PolyMesh tinted = mesh::prim_box(1.0, 1.0, 1.0)!!;
	tinted.set_material(mat);
	mesh::op_move(&tinted, 2.0, 0.0, 0.0);
	float mid = 128.0f / 255.0f;
	mesh::op_tint(&tinted, { mid, mid, mid, 1.0f })!!;

	scene.set_part("plain", plain);
	scene.set_part("tinted", tinted);

	String glb_path = "/tmp/kiln_trim_vcolor_merge_all.glb";
	defer (void)file::delete(glb_path);
	(void)glb::export_glb(&scene, glb_path, { .merge_all = true })!!;

	char[] raw = file::load(mem, glb_path)!!;
	defer alloc::free(mem, raw);
	uint json_len = (uint)raw[12] | ((uint)raw[13] << 8) | ((uint)raw[14] << 16) | ((uint)raw[15] << 24);
	sz bin_start = 20 + (sz)json_len + 8;

	Object* doc = kiln_trim_vcolor_helpers::parse_glb_json(glb_path, mem);
	defer doc.free();
	Object* accessors = doc.get("accessors")!!;
	Object* views = doc.get("bufferViews")!!;
	Object* prim = doc.get("meshes")!!.get_at(0).get("primitives")!!.get_at(0);
	sz col_idx = (sz)prim.get("attributes")!!.get_int("COLOR_0")!!;
	Object* col_acc = accessors.get_at(col_idx);
	sz view_idx = (sz)col_acc.get_int("bufferView")!!;
	sz count = (sz)col_acc.get_int("count")!!;
	sz byte_off = (sz)views.get_at(view_idx).get_int("byteOffset")!!;
	sz acc_off = (sz)(col_acc.get_int("byteOffset") ?? 0);
	sz base = bin_start + byte_off + acc_off;

	bool saw_white = false;
	bool saw_mid = false;
	uint min_rgb = 65535;
	for (sz i = 0; i < count; i++)
	{
		sz o = base + i * 8;
		uint r = (uint)raw[o] | ((uint)raw[o + 1] << 8);
		if (r < min_rgb) min_rgb = r;
		if (r == 65535) saw_white = true;
		if (r > 13000 && r < 15000) saw_mid = true;
	}
	test::eq(saw_white, true);
	test::eq(saw_mid, true);
	test::gt(min_rgb, 13000u);
}

fn void test_preview_skips_collider_only_parts_and_groups()
{
	Scene base_scene;
	base_scene.init(mem);
	defer base_scene.free();
	MatId mat = base_scene.upsert_material({
		.name = "red",
		.base_color = { 0.8f, 0.2f, 0.1f, 1.0f },
		.roughness = 0.6f,
	});
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	box.set_material(mat);
	base_scene.set_part("hero", box);

	Scene with_triggers;
	with_triggers.init(mem);
	defer with_triggers.free();
	MatId mat2 = with_triggers.upsert_material({
		.name = "red",
		.base_color = { 0.8f, 0.2f, 0.1f, 1.0f },
		.roughness = 0.6f,
	});
	PolyMesh box2 = mesh::prim_box(1.0, 1.0, 1.0)!!;
	box2.set_material(mat2);
	with_triggers.set_part("hero", box2);

	PolyMesh trig_top = mesh::prim_box(8.0, 8.0, 8.0)!!;
	trig_top.collider = BOX;
	trig_top.collider_is_trigger = true;
	trig_top.collider_only = true;
	with_triggers.set_part("trig_top", trig_top);

	SceneGroup grp;
	grp.init(mem);
	PolyMesh trig_child = mesh::prim_box(12.0, 12.0, 12.0)!!;
	trig_child.collider = BOX;
	trig_child.collider_only = true;
	grp.add_mesh("trig_child", trig_child);
	with_triggers.set_group("grp", grp);

	Image img_base = preview::render_scene_image(&base_scene, {
		.view = FRONT, .width = 128, .height = 128, .channel = SHADED,
	}, mem)!!;
	defer img_base.free();

	Image img_trig = preview::render_scene_image(&with_triggers, {
		.view = FRONT, .width = 128, .height = 128, .channel = SHADED,
	}, mem)!!;
	defer img_trig.free();

	test::eq(img_base.pixels.len, img_trig.pixels.len);
	for (sz i = 0; i < img_base.pixels.len; i++)
	{
		test::eq(img_base.pixels[i], img_trig.pixels[i]);
	}

	// Explicit single-part render still shows the collider_only mesh when requested by name.
	Image img_single = preview::render_scene_image(&with_triggers, {
		.view = FRONT, .width = 64, .height = 64, .part_name = "trig_top", .channel = SHADED,
	}, mem)!!;
	defer img_single.free();
	test::gt(img_single.pixels.len, (sz)0);
}

fn void test_trim_fit_square_and_non_square_sheet()
{
	// STRIP_U on 2048x1024 sheet (aspect 2.0): band v=[0.0, 0.25] (256 px tall), 0.08 m hoop.
	TrimSheet sheet;
	sheet.init(mem);
	defer sheet.free();
	sheet.tex_w = 2048.0;
	sheet.tex_h = 1024.0;
	sheet.meters = 1.2;
	sheet.add_region({
		.name = "hoop",
		.kind = STRIP_U,
		.u0 = 0.0, .v0 = 0.0, .u1 = 1.0, .v1 = 0.25,
		.pad_u = 0.0, .pad_v = 0.0, .meters = 1.2,
	});
	sheet.add_region({
		.name = "vert",
		.kind = STRIP_V,
		.u0 = 0.0, .v0 = 0.0, .u1 = 0.25, .v1 = 1.0,
		.pad_u = 0.0, .pad_v = 0.0, .meters = 1.2,
	});
	sheet.add_region({
		.name = "tile",
		.kind = RECT,
		.u0 = 0.0, .v0 = 0.0, .u1 = 0.5, .v1 = 0.5,
		.pad_u = 0.0, .pad_v = 0.0, .meters = 1.0,
	});

	double aspect = sheet.tex_w / sheet.tex_h;
	PolyMesh hoop = kiln_trim_vcolor_helpers::make_open_hoop(0.3, 0.08, 16);
	defer hoop.free();
	TrimMapOpts ho = mesh::default_trim_map_opts(sheet.effective_region(sheet.find_region("hoop")!!));
	ho.proj = CYLINDRICAL;
	ho.fit = mesh::parse_trim_fit("square")!!;
	ho.sheet_aspect = aspect;
	mesh::op_uv_trim(&hoop, ho)!!;

	float u_min = float::max;
	float u_max = -float::max;
	float v_min = float::max;
	float v_max = -float::max;
	foreach (uv : hoop.uvs)
	{
		if (uv.x < u_min) u_min = uv.x;
		if (uv.x > u_max) u_max = uv.x;
		if (uv.y < v_min) v_min = uv.y;
		if (uv.y > v_max) v_max = uv.y;
	}
	double circ = 2.0 * math::PI * 0.3;
	double px_u = (double)(u_max - u_min) * sheet.tex_w;
	double px_v = (double)(v_max - v_min) * sheet.tex_h;
	// Texel density along U and V must match 1:1 (px_u / circ == px_v / 0.08).
	test::eq_approx(px_u / circ, px_v / 0.08, delta: 1.0);

	// STRIP_V with proportional alias on a vertical 0.08 m wide x 0.6 m tall strip.
	PolyMesh vstrip = mesh::prim_plane(0.08, 0.6, 1, 1)!!;
	defer vstrip.free();
	mesh::op_rot(&vstrip, 90.0, 0.0, 0.0);
	TrimMapOpts vo = mesh::default_trim_map_opts(sheet.effective_region(sheet.find_region("vert")!!));
	vo.proj = FACE;
	vo.fit = mesh::parse_trim_fit("proportional")!!;
	vo.sheet_aspect = aspect;
	mesh::op_uv_trim(&vstrip, vo)!!;

	float vu_min = float::max;
	float vu_max = -float::max;
	float vv_min = float::max;
	float vv_max = -float::max;
	foreach (uv : vstrip.uvs)
	{
		if (uv.x < vu_min) vu_min = uv.x;
		if (uv.x > vu_max) vu_max = uv.x;
		if (uv.y < vv_min) vv_min = uv.y;
		if (uv.y > vv_max) vv_max = uv.y;
	}
	double v_px_u = (double)(vu_max - vu_min) * sheet.tex_w;
	double v_px_v = (double)(vv_max - vv_min) * sheet.tex_h;
	test::eq_approx(v_px_u / 0.08, v_px_v / 0.6, delta: 1.0);

	// RECT with SQUARE preserves 4:1 quad aspect inside the 0.5x0.5 (1024x512 px -> 2:1) rect.
	PolyMesh rquad = mesh::prim_plane(4.0, 1.0, 1, 1)!!;
	defer rquad.free();
	TrimMapOpts ro = mesh::default_trim_map_opts(sheet.effective_region(sheet.find_region("tile")!!));
	ro.proj = FACE;
	ro.fit = SQUARE;
	ro.sheet_aspect = aspect;
	mesh::op_uv_trim(&rquad, ro)!!;

	float ru_min = float::max;
	float ru_max = -float::max;
	float rv_min = float::max;
	float rv_max = -float::max;
	foreach (uv : rquad.uvs)
	{
		test::ge((double)uv.x, -1e-6);
		test::le((double)uv.x, 0.5 + 1e-6);
		test::ge((double)uv.y, -1e-6);
		test::le((double)uv.y, 0.5 + 1e-6);
		if (uv.x < ru_min) ru_min = uv.x;
		if (uv.x > ru_max) ru_max = uv.x;
		if (uv.y < rv_min) rv_min = uv.y;
		if (uv.y > rv_max) rv_max = uv.y;
	}
	double r_px_u = (double)(ru_max - ru_min) * sheet.tex_w;
	double r_px_v = (double)(rv_max - rv_min) * sheet.tex_h;
	test::eq_approx(r_px_u / r_px_v, 4.0, delta: 0.02);
}

fn void test_trim_proj_column_welded_lathe_barrel()
{
	Vec2d[6] prof = {
		{ 0.0, 0.0 },
		{ 0.25, 0.0 },
		{ 0.34, 0.28 },
		{ 0.34, 0.56 },
		{ 0.25, 0.84 },
		{ 0.0, 0.84 },
	};
	int segs = 12;
	PolyMesh barrel = mesh::build_lathe(prof[..], segs, 360.0)!!;
	defer barrel.free();

	TrimRegion plank = {
		.name = "plank",
		.kind = STRIP_U,
		.u0 = 0.0, .v0 = 0.25, .u1 = 1.0, .v1 = 0.50,
		.pad_u = 0.0, .pad_v = 2.0 / 1024.0,
		.meters = 1.0,
	};
	double ev0;
	double ev1;
	double eu0;
	double eu1;
	mesh::compute_effective_trim_bounds(plank, &eu0, &ev0, &eu1, &ev1);

	TrimMapOpts opts = mesh::default_trim_map_opts(plank);
	opts.proj = mesh::parse_trim_proj("column")!!;
	opts.fit = METER;
	opts.axis = Y;
	mesh::op_uv_trim(&barrel, opts)!!;

	sz side_checked = 0;
	for (sz fi = 0; fi < barrel.faces.len(); fi++)
	{
		Face f = barrel.faces[fi];
		float fmin_v = float::max;
		float fmax_v = -float::max;
		float fmin_u = float::max;
		float fmax_u = -float::max;
		for (sz k = 0; k < f.count; k++)
		{
			Vec2f uv = barrel.uvs[f.start + k];
			test::ge((double)uv.y, ev0 - 1e-6);
			test::le((double)uv.y, ev1 + 1e-6);
			if (uv.y < fmin_v) fmin_v = uv.y;
			if (uv.y > fmax_v) fmax_v = uv.y;
			if (uv.x < fmin_u) fmin_u = uv.x;
			if (uv.x > fmax_u) fmax_u = uv.x;
		}
		if (math::abs(barrel.face_normal(fi).y) < 0.75)
		{
			// Every stave quad (both narrow ends and wide belly) spans full strip V [ev0, ev1].
			test::eq_approx((double)fmin_v, ev0, delta: 1e-4);
			test::eq_approx((double)fmax_v, ev1, delta: 1e-4);
			test::eq_approx((double)(fmax_u - fmin_u), 0.28, delta: 0.01);
			side_checked++;
		}
	}
	test::eq(side_checked, (sz)(segs * 3));
}

fn void test_trim_pad_px_pad_uv_bulge_origin_and_trim_spec()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`s_px = trim_sheet(size=(1000, 500), pad_px=10, grid=(2, 2), regions={
  a: strip(0.0, 0.5),
  b: rect(0.0, 0.0, 0.5, 0.5, pad_uv=0.05),
  c: cell(1, 0, pad_px=(20, 10))
})
s_uv = trim_sheet(pad_uv=(0.02, 0.04), regions={
  p: rect(0.0, 0.0, 1.0, 1.0)
})
ra = s_px.a
rb = s_px.b
rc = s_px.c
rp = s_uv.p

m_px = box(1, 0.2, 0.2) | trim(s_px, "a", pad_px=5)
m_uv = box(1, 0.2, 0.2) | trim(s_uv, "p", pad_uv=0.1)

stave_b = box(0.2, 2.0, 0.1) | move(0, 1.0, 0.5) | bulge(axis=y, amount=0.5, subdivs=2, origin=(0, 0, 0))
stave_d = box(0.2, 2.0, 0.1) | move(0, 1.0, 0.5) | deform("bulge", axis=y, amount=0.5, subdivs=2, center=(0, 0, 0))
`;
	EvalResult r = ev.eval(script);
	defer r.free();
	assert(r.ok, "pad/bulge DSL failed: %s", r.error);

	// Sheet pad_px=10 on (1000, 500) -> pad_v=0.02; strip 'a' is full-span U so pad_u stays 0.
	lang::Value* s_px = ev.vars.get_ref("s_px") ?? null;
	assert(s_px != null && s_px.kind == TRIM_SHEET);
	TrimRegion eff_a = s_px.trim_sheet.effective_region(s_px.trim_sheet.find_region("a")!!);
	test::eq_approx(eff_a.u0, 0.0, delta: 1e-9);
	test::eq_approx(eff_a.u1, 1.0, delta: 1e-9);
	test::eq_approx(eff_a.v0, 0.02, delta: 1e-9);
	test::eq_approx(eff_a.v1, 0.48, delta: 1e-9);

	// Region pad_uv=0.05 overrides sheet pad_px=10 directly in UV units.
	TrimRegion eff_b = s_px.trim_sheet.effective_region(s_px.trim_sheet.find_region("b")!!);
	test::eq_approx(eff_b.u0, 0.05, delta: 1e-9);
	test::eq_approx(eff_b.v0, 0.05, delta: 1e-9);
	test::eq_approx(eff_b.u1, 0.45, delta: 1e-9);
	test::eq_approx(eff_b.v1, 0.45, delta: 1e-9);

	// Cell pad_px=(20, 10) on (1000, 500) -> pad_u=0.02, pad_v=0.02 inside [0.5, 1.0] x [0.0, 0.5].
	TrimRegion eff_c = s_px.trim_sheet.effective_region(s_px.trim_sheet.find_region("c")!!);
	test::eq_approx(eff_c.u0, 0.52, delta: 1e-9);
	test::eq_approx(eff_c.u1, 0.98, delta: 1e-9);
	test::eq_approx(eff_c.v0, 0.02, delta: 1e-9);
	test::eq_approx(eff_c.v1, 0.48, delta: 1e-9);

	// Sheet pad_uv=(0.02, 0.04) works with zero size=(0, 0).
	lang::Value* s_uv = ev.vars.get_ref("s_uv") ?? null;
	assert(s_uv != null && s_uv.kind == TRIM_SHEET);
	TrimRegion eff_p = s_uv.trim_sheet.effective_region(s_uv.trim_sheet.find_region("p")!!);
	test::eq_approx(eff_p.u0, 0.02, delta: 1e-9);
	test::eq_approx(eff_p.u1, 0.98, delta: 1e-9);
	test::eq_approx(eff_p.v0, 0.04, delta: 1e-9);
	test::eq_approx(eff_p.v1, 0.96, delta: 1e-9);

	// trim(..., pad_px=5) on height=500 -> v0=0.01, v1=0.49.
	ScenePart* m_px = ev.scene.find_part("m_px")!!;
	foreach (uv : m_px.mesh.uvs)
	{
		test::ge((double)uv.y, 0.01 - 1e-5);
		test::le((double)uv.y, 0.49 + 1e-5);
	}

	// DSL bulge(..., origin=(0,0,0)) and deform("bulge", ..., center=(0,0,0)) match.
	ScenePart* stave_b = ev.scene.find_part("stave_b")!!;
	ScenePart* stave_d = ev.scene.find_part("stave_d")!!;
	double max_z_b = 0.0;
	double max_z_d = 0.0;
	foreach (v : stave_b.mesh.verts) if (v.z > max_z_b) max_z_b = v.z;
	foreach (v : stave_d.mesh.verts) if (v.z > max_z_d) max_z_d = v.z;
	test::eq_approx(max_z_b, 0.825, delta: 1e-5);
	test::eq_approx(max_z_d, 0.825, delta: 1e-5);

	// Mixing pad keywords or using pad_px without size must fail cleanly.
	String[5] bad = {
		`bad = trim_sheet(size=(100, 100), pad=2, pad_uv=0.01)`,
		`bad = trim_sheet(pad_px=2, regions={ a: strip(0, 0.5) })`,
		`bad = trim_sheet(size=(100, 100), regions={ a: strip(0, 0.5, pad=0.01, pad_px=2) })`,
		`bad = box(1) | trim(s_uv, "p", pad_px=4)`,
		`bad = box(1) | trim(strip=strip(0, 0.5, pad_px=4))`,
	};
	foreach (b : bad)
	{
		EvalResult rb = ev.eval(b);
		defer rb.free();
		test::eq(rb.ok, false);
		test::gt(rb.error.len, 0);
	}

	// Split lazy `trim` spec topic and aliases.
	String trim_spec = lang::get_spec("trim");
	test::gt(trim_spec.len, (sz)0);
	test::lt(trim_spec.len, (sz)3500);
	test::eq(trim_spec, lang::get_spec("trim_sheet"));
	test::eq(trim_spec, lang::get_spec("trim_sheets"));
	test::eq(trim_spec, lang::get_spec("vcolor"));
	test::eq(trim_spec.contains(`fit:`), true);
	test::eq(trim_spec.contains(`square`), true);
	test::eq(trim_spec.contains(`column`), true);
	test::eq(trim_spec.contains(`pad_px`), true);
	test::eq(trim_spec.contains(`pad_uv`), true);
}

fn void test_trim_sheet_inline_load_mat_dedupes_across_sibling_imports()
{
	String tex_path    = "/tmp/kiln_test_trim_dedup_tex.png";
	String shared_path = "/tmp/kiln_test_trim_dedup_shared.kiln";
	String sib_a_path  = "/tmp/kiln_test_trim_dedup_a.kiln";
	String sib_b_path  = "/tmp/kiln_test_trim_dedup_b.kiln";
	defer
	{
		(void)file::delete(tex_path);
		(void)file::delete(shared_path);
		(void)file::delete(sib_a_path);
		(void)file::delete(sib_b_path);
	}

	{
		char[4 * 4 * 3] px;
		foreach (i, &b : px) *b = (char)(70 + (i % 140));
		image::Image img = { .width = 4, .height = 4, .bit_depth = 8, .format = RGB, .pixels = px[..] };
		char[] png_bytes = image::png::save_bytes(&img, mem)!!;
		defer alloc::free(mem, png_bytes);
		file::save(tex_path, png_bytes)!!;
	}

	file::save(shared_path, `sheet = trim_sheet(
  load_mat("kiln_test_trim_dedup_tex.png", mode="uv", tileable=true),
  size=(4, 4),
  regions={
    a: strip(v=(0.0, 0.5)),
    b: strip(v=(0.5, 1.0)),
  }
)
`)!!;
	file::save(sib_a_path, `import "kiln_test_trim_dedup_shared.kiln"
part_a = box(1, 1, 1) | trim(sheet, "a", apply_mat=true)
`)!!;
	file::save(sib_b_path, `import "kiln_test_trim_dedup_shared.kiln"
part_b = box(1, 1, 1) | move(x=2) | trim(sheet, "b", apply_mat=true)
`)!!;

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	ev.set_base_dir("/tmp");

	EvalResult res = ev.eval("import \"kiln_test_trim_dedup_a.kiln\"\nimport \"kiln_test_trim_dedup_b.kiln\"\n");
	defer res.free();
	assert(res.ok, "Sibling import trim dedup script failed: %s", res.error);

	sz tex_mat_count = 0;
	foreach (m : ev.scene.materials)
	{
		if (m.name.starts_with("__tex_mat_")) tex_mat_count++;
	}
	test::eq(tex_mat_count, (sz)1);
	test::eq(ev.tex_programs.len(), (sz)1);

	tex::BakedScene direct = tex::build_direct_scene(&ev.scene, &ev.tex_programs, {}, mem)!!;
	defer direct.free();

	String glb_path = "/tmp/kiln_test_trim_dedup.glb";
	defer (void)file::delete(glb_path);
	(void)glb::export_glb(&ev.scene, glb_path, { .baked = &direct })!!;

	Object* doc = kiln_trim_vcolor_helpers::parse_glb_json(glb_path, mem);
	defer doc.free();
	Object* mats = doc.get("materials")!!;
	test::eq(mats.get_len(), (sz)1);
	Object* imgs = doc.get("images")!!;
	test::eq(imgs.get_len(), (sz)1);
	Object* meshes = doc.get("meshes")!!;
	String[2] part_names = { "part_a", "part_b" };
	foreach (pn : part_names)
	{
		Object* m = kiln_trim_vcolor_helpers::find_json_named(meshes, pn)!!;
		Object* prims = m.get("primitives")!!;
		test::eq(prims.get_len(), (sz)1);
		test::eq(prims.get_at(0).get_int("material")!!, 0);
	}
}
