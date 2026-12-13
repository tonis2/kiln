module kiln_sculpt_ops_helpers;

import std::collections::list;
import std::math;
import std::math::vector;
import image;
import image::png;
import kiln::kmath;
import kiln::mesh;

fn char[] encode_face_relief_png(Allocator allocator, uint w = 64, uint h = 64)
{
	char[] px = alloc::new_array(allocator, char, (sz)w * (sz)h);
	defer alloc::free(allocator, px);

	for (uint y = 0; y < h; y++)
	{
		// Top row y=0 corresponds to +Y (v=1), bottom row y=h-1 corresponds to -Y (v=0).
		double v = 1.0 - ((double)y + 0.5) / (double)h;
		for (uint x = 0; x < w; x++)
		{
			double u = ((double)x + 0.5) / (double)w;
			double hval = 0.5;

			// Bright nose ridge centered at (u=0.5, v=0.5), taller vertically than horizontally.
			double nu = (u - 0.5) / 0.12;
			double nv = (v - 0.5) / 0.18;
			double nr2 = nu * nu + nv * nv;
			if (nr2 < 1.0)
			{
				double bell = (1.0 - nr2);
				hval += 0.48 * bell * bell;
			}

			// Recessed left & right eye sockets in upper half (v ~ 0.68, u ~ 0.32 and 0.68).
			double eu_l = (u - 0.32) / 0.10;
			double eu_r = (u - 0.68) / 0.10;
			double ev = (v - 0.68) / 0.09;
			double er2_l = eu_l * eu_l + ev * ev;
			double er2_r = eu_r * eu_r + ev * ev;
			if (er2_l < 1.0)
			{
				double pit = 1.0 - er2_l;
				hval -= 0.44 * pit * pit;
			}
			if (er2_r < 1.0)
			{
				double pit = 1.0 - er2_r;
				hval -= 0.44 * pit * pit;
			}

			int q = (int)math::round(math::clamp(hval, 0.0, 1.0) * 255.0);
			px[(sz)y * (sz)w + (sz)x] = (char)math::clamp(q, 0, 255);
		}
	}

	image::Image img = {
		.width = w,
		.height = h,
		.bit_depth = 8,
		.format = GRAYSCALE,
		.pixels = px,
	};
	return image::png::save_bytes(&img, allocator)!!;
}

fn char[] encode_top_left_quadrant_png(Allocator allocator, uint w = 32, uint h = 32)
{
	char[] px = alloc::new_array(allocator, char, (sz)w * (sz)h * 4);
	defer alloc::free(allocator, px);

	for (uint y = 0; y < h; y++)
	{
		for (uint x = 0; x < w; x++)
		{
			sz o = ((sz)y * (sz)w + (sz)x) * 4;
			// Top-left quadrant in PNG: y < h/2 (top/+Y), x < w/2 (left/-X).
			char val = (y < h / 2 && x < w / 2) ? (char)255 : (char)128;
			px[o + 0] = val;
			px[o + 1] = val;
			px[o + 2] = val;
			px[o + 3] = 255;
		}
	}

	image::Image img = {
		.width = w,
		.height = h,
		.bit_depth = 8,
		.format = RGBA,
		.pixels = px,
	};
	return image::png::save_bytes(&img, allocator)!!;
}

fn sz find_closest_vertex(PolyMesh* m, Vec3d target)
{
	sz best = 0;
	double best_d2 = double::max;
	foreach (i, v : m.verts)
	{
		Vec3d d = v - target;
		double d2 = d.dot(d);
		if (d2 < best_d2)
		{
			best_d2 = d2;
			best = i;
		}
	}
	return best;
}

fn PolyMesh make_open_patch(int divs, Allocator allocator = mem)
{
	PolyMesh out;
	out.init(allocator);
	int cols = divs + 1;
	for (int iy = 0; iy < cols; iy++)
	{
		double y = -0.5 + (double)iy / (double)divs;
		for (int ix = 0; ix < cols; ix++)
		{
			double x = -0.5 + (double)ix / (double)divs;
			out.add_vert({ x, y, 0.0 });
		}
	}
	for (int iy = 0; iy < divs; iy++)
	{
		for (int ix = 0; ix < divs; ix++)
		{
			uint v00 = (uint)(iy * cols + ix);
			uint v10 = (uint)(iy * cols + ix + 1);
			uint v11 = (uint)((iy + 1) * cols + ix + 1);
			uint v01 = (uint)((iy + 1) * cols + ix);
			out.add_face({ v00, v10, v11, v01 });
		}
	}
	return out;
}

module kiln_sculpt_ops_test @test;

import std::core::mem::allocators;
import std::core::test;
import std::io::file;
import std::math;
import std::math::vector;
import image;
import image::png;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;
import kiln_sculpt_ops_helpers;

fn void test_sculpt_ops_displace_proj_face_relief_png()
{
	PolyMesh head = mesh::prim_sphere(0.5, 48, 32)!!;
	defer head.free();
	mesh::op_uv_project(&head, BOX)!!;
	head.smooth_shading = true;
	head.smooth_angle_deg = 45.0f;
	head.pivot = { 0.0, -0.5, 0.0 };
	head.collider = SPHERE;
	head.extras.set("role", `"head"`);
	head.set_material(2);
	mesh::op_set_faces_tag(&head, { .kind = FRONT }, "face");

	char[] png_bytes = kiln_sculpt_ops_helpers::encode_face_relief_png(mem, 64, 64);
	defer alloc::free(mem, png_bytes);

	DisplaceProjParams params = {
		.pos = { 0.0, 0.0, 0.5 },
		.size = { 0.8, 0.8 },
		.depth = 0.05,
		.mid = 128.0 / 255.0,
	};
	PolyMesh displaced = mesh::op_displace_proj_bytes(&head, png_bytes, 0, params)!!;
	defer displaced.free();

	MeshInvariants inv = mesh::check_invariants(&displaced);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.genus, 0);

	// Attributes, UVs, collider, extras, and region tags survive intact.
	test::eq(displaced.uvs.len(), head.uvs.len());
	test::eq(displaced.faces[0].material, (MatId)2);
	test::eq(displaced.collider, ColliderMode.SPHERE);
	test::eq(displaced.smooth_angle_deg, 45.0f);
	test::eq_approx(displaced.pivot.y, -0.5, delta: 1e-12);
	test::ne(displaced.find_region("face"), (RegionId)0);

	// Front nose vertex moves +Z; left and right eye socket vertices move -Z.
	sz nose_vi = kiln_sculpt_ops_helpers::find_closest_vertex(&head, { 0.0, 0.0, 0.5 });
	double nose_dz = displaced.verts[nose_vi].z - head.verts[nose_vi].z;
	test::gt(nose_dz, 0.015);
	test::eq_approx(displaced.verts[nose_vi].x, head.verts[nose_vi].x, delta: 1e-12);
	test::eq_approx(displaced.verts[nose_vi].y, head.verts[nose_vi].y, delta: 1e-12);

	// Eye socket positions in projection box: u = 0.32 / 0.68 -> x = +/-0.144, v = 0.68 -> y = +0.144.
	double eye_z = math::sqrt(math::max(0.25 - 0.144 * 0.144 - 0.144 * 0.144, 0.0));
	sz eye_l_vi = kiln_sculpt_ops_helpers::find_closest_vertex(&head, { -0.144, 0.144, eye_z });
	sz eye_r_vi = kiln_sculpt_ops_helpers::find_closest_vertex(&head, {  0.144, 0.144, eye_z });
	double eye_l_dz = displaced.verts[eye_l_vi].z - head.verts[eye_l_vi].z;
	double eye_r_dz = displaced.verts[eye_r_vi].z - head.verts[eye_r_vi].z;
	test::lt(eye_l_dz, -0.010);
	test::lt(eye_r_dz, -0.010);

	// Side/temple vertices (dot(n, +Z) <= 0.1) and back-of-head vertices (z < 0) move by exact 0.0.
	sz checked_side = 0;
	sz checked_back = 0;
	foreach (i, orig : head.verts)
	{
		Vec3d n_sphere = kmath::vec3d_safe_norm(orig);
		Vec3d move = displaced.verts[i] - orig;
		double dist = math::sqrt(move.dot(move));
		if (n_sphere.z <= 0.1 && n_sphere.z >= -0.1)
		{
			checked_side++;
			test::eq_approx(dist, 0.0, delta: 1e-12);
		}
		if (orig.z < -1e-4)
		{
			checked_back++;
			test::eq_approx(dist, 0.0, delta: 1e-12);
		}
	}
	test::gt(checked_side, (sz)0);
	test::gt(checked_back, (sz)0);
}

fn void test_sculpt_ops_displace_proj_decal_orientation_modes_and_errors()
{
	// 1. Sub-pixel alignment check with `decal_proj`:
	//    Top-left PNG quadrant (x < w/2, y < h/2) must displace (-X, +Y) on a +Z front face.
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();
	box.set_region_tag("front", { 0 });

	char[] quad_png = kiln_sculpt_ops_helpers::encode_top_left_quadrant_png(mem, 32, 32);
	defer alloc::free(mem, quad_png);

	DisplaceProjParams q_params = {
		.pos = { 0.0, 0.0, 0.5 },
		.size = { 1.0, 1.0 },
		.depth = 0.08,
		.subdivs = 3,
		.no_border_fade = true,
		.no_blur = true,
		.faces = mesh::make_tag_selector("front")!!,
	};
	PolyMesh q_disp = mesh::op_displace_proj_bytes(&box, quad_png, 0, q_params)!!;
	defer q_disp.free();
	test::eq(mesh::check_invariants(&q_disp).ok, true);

	sz tl_vi = kiln_sculpt_ops_helpers::find_closest_vertex(&q_disp, { -0.25,  0.25, 0.5 });
	sz tr_vi = kiln_sculpt_ops_helpers::find_closest_vertex(&q_disp, {  0.25,  0.25, 0.5 });
	sz bl_vi = kiln_sculpt_ops_helpers::find_closest_vertex(&q_disp, { -0.25, -0.25, 0.5 });
	sz br_vi = kiln_sculpt_ops_helpers::find_closest_vertex(&q_disp, {  0.25, -0.25, 0.5 });
	test::gt(q_disp.verts[tl_vi].z, 0.53);
	test::lt(q_disp.verts[tr_vi].z, 0.505);
	test::lt(q_disp.verts[bl_vi].z, 0.505);
	test::lt(q_disp.verts[br_vi].z, 0.505);

	// 2. Compare ALONG_DIR vs ALONG_NORMAL on an off-axis sphere patch.
	PolyMesh sphere = mesh::prim_icosphere(0.5, 3)!!;
	defer sphere.free();
	float[16] flat_high;
	foreach (&h : flat_high) *h = 1.0f;

	DisplaceProjParams p_dir = {
		.pos = { 0.0, 0.0, 0.5 },
		.size = { 1.0, 1.0 },
		.depth = 0.05,
		.reach = 0.35,
		.mode = ALONG_DIR,
		.no_blur = true,
		.no_border_fade = true,
	};
	DisplaceProjParams p_norm = { ...p_dir, .mode = ALONG_NORMAL };
	PolyMesh d_dir = mesh::op_displace_proj_grid(&sphere, flat_high[..], 4, 4, p_dir)!!;
	defer d_dir.free();
	PolyMesh d_norm = mesh::op_displace_proj_grid(&sphere, flat_high[..], 4, 4, p_norm)!!;
	defer d_norm.free();

	sz off_vi = kiln_sculpt_ops_helpers::find_closest_vertex(&sphere, { 0.22, 0.0, 0.449 });
	Vec3d mv_dir = d_dir.verts[off_vi] - sphere.verts[off_vi];
	Vec3d mv_norm = d_norm.verts[off_vi] - sphere.verts[off_vi];
	test::eq_approx(mv_dir.x, 0.0, delta: 1e-12);
	test::gt(mv_dir.z, 0.01);
	test::gt(mv_norm.x, 0.004);
	test::gt(mv_norm.z, 0.01);

	// 3. Mirror X with angled projection direction `(0.3, 0, 0.95)` matches `decal_proj` mirror semantics.
	DisplaceProjParams p_mir = {
		.pos = { 0.15, 0.0, 0.47 },
		.dir = { 0.3, 0.0, 0.95 },
		.size = { 0.25, 0.25 },
		.depth = 0.04,
		.reach = 0.20,
		.mirror_x = true,
		.no_blur = true,
	};
	PolyMesh d_mir = mesh::op_displace_proj_grid(&sphere, flat_high[..], 4, 4, p_mir)!!;
	defer d_mir.free();
	test::eq(mesh::check_invariants(&d_mir).ok, true);

	sz right_cheek = kiln_sculpt_ops_helpers::find_closest_vertex(&sphere, {  0.15, 0.0, 0.477 });
	sz left_cheek  = kiln_sculpt_ops_helpers::find_closest_vertex(&sphere, { -0.15, 0.0, 0.477 });
	Vec3d dr = d_mir.verts[right_cheek] - sphere.verts[right_cheek];
	Vec3d dl = d_mir.verts[left_cheek] - sphere.verts[left_cheek];
	test::gt(dr.z, 0.005);
	test::gt(dr.x, 0.001);
	test::eq_approx(dl.z, dr.z, delta: 1e-6);
	test::eq_approx(dl.x, -dr.x, delta: 1e-6);

	// 4. Parallel up & dir safely falls back without NaN.
	DisplaceProjParams p_top = {
		.pos = { 0.0, 0.5, 0.0 },
		.dir = { 0.0, 1.0, 0.0 },
		.up = { 0.0, 1.0, 0.0 },
		.size = { 0.4, 0.4 },
		.depth = 0.03,
	};
	PolyMesh d_top = mesh::op_displace_proj_grid(&sphere, flat_high[..], 4, 4, p_top)!!;
	defer d_top.free();
	test::eq(mesh::check_invariants(&d_top).ok, true);

	// 5. Pixel-for-pixel orientation alignment with `kiln::tex` `decal_proj` under non-axis `dir`/`up`.
	//    Top-left PNG quadrant = 255 (+displacement), bottom-right = 0 (-displacement), others = 128 (~0).
	char[16 * 16 * 4] chart_px;
	for (uint y = 0; y < 16; y++)
	{
		for (uint x = 0; x < 16; x++)
		{
			sz o = ((sz)y * 16 + (sz)x) * 4;
			char val = (char)128;
			if (y < 7 && x < 7) { val = (char)255; }
			else if (y >= 9 && x >= 9) { val = (char)0; }
			chart_px[o + 0] = val;
			chart_px[o + 1] = val;
			chart_px[o + 2] = val;
			chart_px[o + 3] = 255;
		}
	}
	image::Image chart_img = { .width = 16, .height = 16, .bit_depth = 8, .format = RGBA, .pixels = chart_px[..] };
	char[] chart_png = image::png::save_bytes(&chart_img, mem)!!;
	defer alloc::free(mem, chart_png);

	// Construct a dense flat front plate facing +Z and compare `op_displace_proj_bytes` against `decal_proj` basis.
	PolyMesh plate = kiln_sculpt_ops_helpers::make_open_patch(16, mem);
	defer plate.free();
	DisplaceProjParams align_p = {
		.pos = { 0.0, 0.0, 0.0 },
		.dir = { 0.0, 0.0, 1.0 },
		.up = { 0.0, 1.0, 0.0 },
		.size = { 0.8, 0.8 },
		.depth = 0.04,
		.mid = 128.0 / 255.0,
		.no_blur = true,
		.no_border_fade = true,
	};
	PolyMesh plate_d = mesh::op_displace_proj_bytes(&plate, chart_png, 0, align_p)!!;
	defer plate_d.free();

	// Look along -Z with +Y up: (-X, +Y) is top-left (255 -> +Z), (+X, -Y) is bottom-right (0 -> -Z).
	sz pt_tl = kiln_sculpt_ops_helpers::find_closest_vertex(&plate, { -0.25,  0.25, 0.0 });
	sz pt_br = kiln_sculpt_ops_helpers::find_closest_vertex(&plate, {  0.25, -0.25, 0.0 });
	sz pt_tr = kiln_sculpt_ops_helpers::find_closest_vertex(&plate, {  0.25,  0.25, 0.0 });
	sz pt_bl = kiln_sculpt_ops_helpers::find_closest_vertex(&plate, { -0.25, -0.25, 0.0 });
	test::gt(plate_d.verts[pt_tl].z,  0.015);
	test::lt(plate_d.verts[pt_br].z, -0.015);
	test::eq_approx(plate_d.verts[pt_tr].z, 0.0, delta: 1e-4);
	test::eq_approx(plate_d.verts[pt_bl].z, 0.0, delta: 1e-4);

	// Direct cross-check against `kiln::tex` `decal_proj` under angled `dir`, `up`, and `mirror_x = true`:
	// every sample where `decal_proj` maps to bright (> 0.7) pushes outward and dark (< 0.3) recesses.
	String align_png_path = "/tmp/kiln_sculpt_decal_align_test.png";
	defer (void)file::delete(align_png_path);
	file::save(align_png_path, chart_png)!!;

	String mat_script =
		"material align_mat {\n"
		"    d = decal_proj(\"/tmp/kiln_sculpt_decal_align_test.png\", pos=(0.15, 0.0, 0.47), dir=(0.3, 0, 0.95), up=(0, 1, 0), size=(0.30, 0.30), depth=0.20, mirror_x=true)\n"
		"    pbr(color=rgb(d.r, d.g, d.b))\n"
		"}\n";
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();
	lang::EvalResult ev_res = ev.eval(mat_script);
	defer ev_res.free();
	assert(ev_res.ok, "%s", ev_res.error);
	tex::TexProgram* align_prog = ev.tex_programs.get_ref(ev.scene.mat_map["align_mat"]!!)!!;

	DisplaceProjParams d_align = {
		.pos = { 0.15, 0.0, 0.47 },
		.dir = { 0.3, 0.0, 0.95 },
		.up = { 0.0, 1.0, 0.0 },
		.size = { 0.30, 0.30 },
		.depth = 0.04,
		.reach = 0.20,
		.mid = 128.0 / 255.0,
		.mirror_x = true,
		.no_blur = true,
		.no_border_fade = true,
	};
	PolyMesh sph_align = mesh::op_displace_proj_bytes(&sphere, chart_png, 0, d_align)!!;
	defer sph_align.free();
	test::eq(mesh::check_invariants(&sph_align).ok, true);

	// Top-left of right eye (+0.08, +0.08) and mirrored left eye (-0.08, +0.08) hit bright 255 -> outward.
	// Bottom-right of right eye (+0.22, -0.08) and mirrored left eye (-0.22, -0.08) hit dark 0 -> inward.
	Vec3d[4] probes = {
		{  0.08,  0.08, 0.487 },
		{ -0.08,  0.08, 0.487 },
		{  0.22, -0.08, 0.442 },
		{ -0.22, -0.08, 0.442 },
	};
	foreach (idx, pr : probes)
	{
		sz vi = kiln_sculpt_ops_helpers::find_closest_vertex(&sphere, pr);
		Vec3d orig = sphere.verts[vi];
		Vec3d n = kmath::vec3d_safe_norm(orig);
		tex::EvalCtx ctx = { .pos = kmath::vec3d_to_f(orig), .normal = kmath::vec3d_to_f(n) };
		float tex_luma = align_prog.eval(&ctx).albedo.x;
		double radial_shift = (sph_align.verts[vi] - orig).dot(n);
		if (idx < 2)
		{
			test::gt(tex_luma, 0.85f);
			test::gt(radial_shift, 0.005);
		}
		else
		{
			test::lt(tex_luma, 0.15f);
			test::lt(radial_shift, -0.004);
		}
	}

	// 6. Validation & decode failure excuses.
	char[12] bad_img = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12 };
	test::@error(mesh::op_displace_proj_bytes(&sphere, bad_img[..]), mesh::SCULPT_IMAGE_ERROR);
	test::@error(mesh::op_displace_proj_bytes(&sphere, quad_png, layer: 1, params: p_dir), mesh::SCULPT_IMAGE_ERROR);
	test::@error(mesh::op_displace_proj_grid(&sphere, flat_high[..], 0, 4, p_dir), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_displace_proj_grid(&sphere, flat_high[..], 3, 4, p_dir), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_displace_proj_grid(&sphere, flat_high[..], 4, 4, { ...p_dir, .size = { 0.0, 1.0 } }), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_displace_proj_grid(&sphere, flat_high[..], 4, 4, { ...p_dir, .mid = 1.5 }), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_displace_proj_grid(&sphere, flat_high[..], 4, 4, { ...p_dir, .blur_radius = 17 }), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_displace_proj_grid(&sphere, flat_high[..], 4, 4, { ...p_dir, .normal_falloff = 0.99 }), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_displace_proj_grid(&sphere, flat_high[..], 4, 4, { ...p_dir, .border_fade = 0.6 }), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_displace_proj_grid(&sphere, flat_high[..], 4, 4, { ...p_dir, .subdivs = 5 }), mesh::INVALID_SCULPT_ARGS);
}

fn void test_sculpt_ops_grab_and_inflate()
{
	PolyMesh sphere = mesh::prim_sphere(0.5, 32, 20)!!;
	defer sphere.free();
	sphere.set_material(3);
	mesh::op_set_faces_tag(&sphere, { .kind = FRONT }, "front");

	// Mirrored grab on off-center cheeks preserves X=0 symmetry and watertightness.
	PolyMesh grabbed = mesh::op_sculpt_grab(
		&sphere,
		at: { 0.22, 0.0, 0.44 },
		delta: { 0.04, 0.02, 0.06 },
		radius: 0.20,
		mirror_x: true,
		subdivs: 1)!!;
	defer grabbed.free();

	MeshInvariants inv_g = mesh::check_invariants(&grabbed);
	test::eq(inv_g.ok, true);
	test::eq(inv_g.watertight, true);
	test::eq(inv_g.genus, 0);
	test::eq(grabbed.faces[0].material, (MatId)3);
	test::ne(grabbed.find_region("front"), (RegionId)0);

	sz r_vi = kiln_sculpt_ops_helpers::find_closest_vertex(&grabbed, {  0.22, 0.0, 0.44 });
	sz l_vi = kiln_sculpt_ops_helpers::find_closest_vertex(&grabbed, { -0.22, 0.0, 0.44 });
	test::gt(grabbed.verts[r_vi].z, 0.47);
	test::gt(grabbed.verts[l_vi].z, 0.47);
	test::eq_approx(grabbed.verts[l_vi].z, grabbed.verts[r_vi].z, delta: 1e-6);
	test::eq_approx(grabbed.verts[l_vi].x, -grabbed.verts[r_vi].x, delta: 1e-6);

	// Overlapping mirror spheres near X=0 must never exceed |delta| on the centerline.
	PolyMesh overlap_grab = mesh::op_sculpt_grab(
		&sphere,
		at: { 0.04, 0.0, 0.5 },
		delta: { 0.02, 0.0, 0.08 },
		radius: 0.25,
		mirror_x: true)!!;
	defer overlap_grab.free();
	sz center_vi = kiln_sculpt_ops_helpers::find_closest_vertex(&sphere, { 0.0, 0.0, 0.5 });
	test::eq_approx(overlap_grab.verts[center_vi].x, 0.0, delta: 1e-12);
	test::le(overlap_grab.verts[center_vi].z - sphere.verts[center_vi].z, 0.08 + 1e-12);

	// BY_TAG filtering keeps untagged back vertices untouched even if radius overlaps them.
	PolyMesh tag_grab = mesh::op_sculpt_grab(
		&sphere,
		at: { 0.0, 0.0, 0.0 },
		delta: { 0.0, 0.0, 0.05 },
		radius: 2.0,
		faces: mesh::make_tag_selector("front")!!)!!;
	defer tag_grab.free();
	sz back_vi = kiln_sculpt_ops_helpers::find_closest_vertex(&sphere, { 0.0, 0.0, -0.5 });
	test::eq_approx(tag_grab.verts[back_vi].z, sphere.verts[back_vi].z, delta: 1e-12);

	// Inflate (positive expands volume; negative deflates volume; mirror_x stays symmetric).
	MeshInvariants base_inv = mesh::check_invariants(&sphere);
	PolyMesh inflated = mesh::op_sculpt_inflate(
		&sphere,
		at: { 0.18, 0.0, 0.46 },
		amount: 0.06,
		radius: 0.22,
		mirror_x: true)!!;
	defer inflated.free();
	MeshInvariants inv_inf = mesh::check_invariants(&inflated);
	test::eq(inv_inf.ok, true);
	test::gt(inv_inf.volume, base_inv.volume);

	PolyMesh deflated = mesh::op_sculpt_inflate(
		&sphere,
		at: { 0.18, 0.0, 0.46 },
		amount: -0.05,
		radius: 0.22,
		mirror_x: true)!!;
	defer deflated.free();
	MeshInvariants inv_def = mesh::check_invariants(&deflated);
	test::eq(inv_def.ok, true);
	test::lt(inv_def.volume, base_inv.volume);

	// Invalid arguments.
	test::@error(mesh::op_sculpt_grab(&sphere, { 0, 0, 0 }, { 0, 0, 1 }, 0.0), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_sculpt_grab(&sphere, { 0, 0, 0 }, { 0, 0, 1 }, 0.2, subdivs: 4), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_sculpt_inflate(&sphere, { 0, 0, 0 }, 0.1, -0.1), mesh::INVALID_SCULPT_ARGS);
}

fn void test_sculpt_ops_crease_and_pinch()
{
	PolyMesh sphere = mesh::prim_sphere(0.5, 40, 28)!!;
	defer sphere.free();
	mesh::op_set_faces_tag(&sphere, { .kind = FRONT }, "front");

	// Vertical crease path on the right cheek (x = 0.15) with mirror_x = true.
	Vec3d[3] groove_path = {
		{ 0.15, -0.15, 0.453 },
		{ 0.15,  0.00, 0.477 },
		{ 0.15,  0.15, 0.453 },
	};

	PolyMesh creased = mesh::op_sculpt_crease(
		&sphere,
		groove_path[..],
		depth: 0.03,
		radius: 0.12,
		pinch: 0.6,
		mirror_x: true,
		subdivs: 0,
		faces: mesh::make_tag_selector("front")!!)!!;
	defer creased.free();

	MeshInvariants inv_c = mesh::check_invariants(&creased);
	test::eq(inv_c.ok, true);
	test::eq(inv_c.watertight, true);
	test::eq(inv_c.genus, 0);

	// Points directly on both right and left mirrored crease paths carve inward.
	sz r_mid = kiln_sculpt_ops_helpers::find_closest_vertex(&sphere, {  0.15, 0.0, 0.477 });
	sz l_mid = kiln_sculpt_ops_helpers::find_closest_vertex(&sphere, { -0.15, 0.0, 0.477 });
	double r_before = math::sqrt(sphere.verts[r_mid].dot(sphere.verts[r_mid]));
	double r_after  = math::sqrt(creased.verts[r_mid].dot(creased.verts[r_mid]));
	double l_before = math::sqrt(sphere.verts[l_mid].dot(sphere.verts[l_mid]));
	double l_after  = math::sqrt(creased.verts[l_mid].dot(creased.verts[l_mid]));
	test::lt(r_after, r_before - 0.015);
	test::lt(l_after, l_before - 0.015);
	test::eq_approx(creased.verts[l_mid].z, creased.verts[r_mid].z, delta: 1e-6);

	// Neighboring vertex inside crease radius pinches closer to x = 0.15 than without pinch.
	PolyMesh unpinched = mesh::op_sculpt_crease(
		&sphere,
		groove_path[..],
		depth: 0.03,
		radius: 0.12,
		pinch: 0.0,
		mirror_x: true)!!;
	defer unpinched.free();

	sz side_vi = kiln_sculpt_ops_helpers::find_closest_vertex(&sphere, { 0.21, 0.0, 0.453 });
	test::lt(math::abs(creased.verts[side_vi].x - 0.15), math::abs(unpinched.verts[side_vi].x - 0.15));

	// Negative depth raises a crisp outward ridge/vein.
	PolyMesh ridged = mesh::op_sculpt_crease(
		&sphere,
		groove_path[..],
		depth: -0.03,
		radius: 0.12,
		pinch: 0.5,
		mirror_x: false)!!;
	defer ridged.free();
	test::eq(mesh::check_invariants(&ridged).ok, true);
	double ridge_r = math::sqrt(ridged.verts[r_mid].dot(ridged.verts[r_mid]));
	test::gt(ridge_r, r_before + 0.015);
	// Left side untouched when mirror_x == false.
	double l_untouched = math::sqrt(ridged.verts[l_mid].dot(ridged.verts[l_mid]));
	test::eq_approx(l_untouched, l_before, delta: 1e-12);

	// Invalid crease arguments.
	test::@error(mesh::op_sculpt_crease(&sphere, groove_path[:1]), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_sculpt_crease(&sphere, groove_path[..], radius: 0.0), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_sculpt_crease(&sphere, groove_path[..], subdivs: 4), mesh::INVALID_SCULPT_ARGS);
}

fn void test_sculpt_ops_smooth_taubin_and_boundaries()
{
	// 1. Global Taubin smoothing removes high-frequency radial noise while preserving radius within < 2%.
	PolyMesh ico = mesh::prim_icosphere(1.0, 3)!!;
	defer ico.free();
	PolyMesh noisy = ico.clone(mem);
	defer noisy.free();

	double noisy_sq = 0.0;
	double noisy_max_dev = 0.0;
	for (sz i = 0; i < noisy.verts.len(); i++)
	{
		double jitter = (kmath::det_rand((long)i, 42) - 0.5) * 0.10;
		Vec3d dir = kmath::vec3d_safe_norm(noisy.verts[i]);
		noisy.verts[i] = dir * (1.0 + jitter);
		noisy_sq += jitter * jitter;
		if (math::abs(jitter) > noisy_max_dev) noisy_max_dev = math::abs(jitter);
	}
	double noisy_rms = math::sqrt(noisy_sq / (double)noisy.verts.len());
	test::eq(mesh::check_invariants(&noisy).ok, true);

	PolyMesh smoothed = mesh::op_sculpt_smooth(&noisy, strength: 0.9, iterations: 12)!!;
	defer smoothed.free();
	MeshInvariants inv_sm = mesh::check_invariants(&smoothed);
	test::eq(inv_sm.ok, true);
	test::eq(inv_sm.watertight, true);
	test::eq(inv_sm.genus, 0);

	double sum_r = 0.0;
	double smooth_sq = 0.0;
	double smooth_max_dev = 0.0;
	foreach (v : smoothed.verts)
	{
		double r = math::sqrt(v.dot(v));
		sum_r += r;
		double dev = math::abs(r - 1.0);
		smooth_sq += dev * dev;
		if (dev > smooth_max_dev) smooth_max_dev = dev;
	}
	double mean_r = sum_r / (double)smoothed.verts.len();
	double smooth_rms = math::sqrt(smooth_sq / (double)smoothed.verts.len());
	test::lt(math::abs(mean_r - 1.0), 0.01);
	test::lt(smooth_rms, noisy_rms * 0.45);
	test::lt(smooth_max_dev, noisy_max_dev * 0.70);

	// High-frequency faceting collapses rapidly without shrinking the sphere.
	PolyMesh hf_noisy = ico.clone(mem);
	defer hf_noisy.free();
	double hf_sq = 0.0;
	for (sz i = 0; i < hf_noisy.verts.len(); i++)
	{
		Vec3d p = hf_noisy.verts[i];
		double jitter = ((i % 2 == 0) ? 1.0 : -1.0) * 0.035;
		hf_noisy.verts[i] = kmath::vec3d_safe_norm(p) * (1.0 + jitter);
		hf_sq += jitter * jitter;
	}
	PolyMesh hf_sm = mesh::op_sculpt_smooth(&hf_noisy, strength: 0.9, iterations: 10)!!;
	defer hf_sm.free();
	double hf_sm_sq = 0.0;
	double hf_sum_r = 0.0;
	foreach (v : hf_sm.verts)
	{
		double r = math::sqrt(v.dot(v));
		hf_sum_r += r;
		hf_sm_sq += (r - 1.0) * (r - 1.0);
	}
	test::lt(math::abs(hf_sum_r / (double)hf_sm.verts.len() - 1.0), 0.01);
	test::lt(math::sqrt(hf_sm_sq / (double)hf_sm.verts.len()), math::sqrt(hf_sq / (double)hf_noisy.verts.len()) * 0.35);

	// 2. Localized smooth + mirror_x + BY_TAG leaves outside/untagged regions untouched and X=0 pinned.
	noisy.set_region_tag("top", mesh::select_faces(&noisy, { .kind = TOP }, tmem).array_view());
	PolyMesh local_sm = mesh::op_sculpt_smooth(
		&noisy,
		at: { 0.35, 0.85, 0.35 },
		radius: 0.45,
		strength: 0.6,
		iterations: 4,
		mirror_x: true,
		faces: mesh::make_tag_selector("top")!!)!!;
	defer local_sm.free();
	sz south_vi = kiln_sculpt_ops_helpers::find_closest_vertex(&noisy, { 0.0, -1.0, 0.0 });
	test::eq_approx(local_sm.verts[south_vi].y, noisy.verts[south_vi].y, delta: 1e-12);

	// 3. Open patch boundary vertices stay pinned while interior bump relaxes smoothly.
	PolyMesh patch = kiln_sculpt_ops_helpers::make_open_patch(4, mem);
	defer patch.free();
	sz center_vi = kiln_sculpt_ops_helpers::find_closest_vertex(&patch, { 0.0, 0.0, 0.0 });
	patch.verts[center_vi].z = 0.25;

	PolyMesh patch_sm = mesh::op_sculpt_smooth(&patch, strength: 0.6, iterations: 4, mirror_x: true)!!;
	defer patch_sm.free();
	test::lt(patch_sm.verts[center_vi].z, 0.18);
	foreach (i, orig : patch.verts)
	{
		if (math::abs(orig.x) > 0.49 || math::abs(orig.y) > 0.49)
		{
			test::eq_approx(patch_sm.verts[i].x, orig.x, delta: 1e-12);
			test::eq_approx(patch_sm.verts[i].y, orig.y, delta: 1e-12);
			test::eq_approx(patch_sm.verts[i].z, orig.z, delta: 1e-12);
		}
	}

	// Invalid smooth args.
	test::@error(mesh::op_sculpt_smooth(&noisy, strength: -0.1), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_sculpt_smooth(&noisy, strength: 1.5), mesh::INVALID_SCULPT_ARGS);
	test::@error(mesh::op_sculpt_smooth(&noisy, iterations: -1), mesh::INVALID_SCULPT_ARGS);
}

fn void test_sculpt_ops_tracking_allocator_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		PolyMesh sphere = mesh::prim_icosphere(0.5, 2, &tracker)!!;
		defer sphere.free();
		mesh::op_set_faces_tag(&sphere, { .kind = FRONT }, "front");

		char[] png_bytes = kiln_sculpt_ops_helpers::encode_face_relief_png(&tracker, 32, 32);
		defer alloc::free(&tracker, png_bytes);

		DisplaceProjParams params = {
			.pos = { 0.0, 0.0, 0.5 },
			.size = { 0.8, 0.8 },
			.depth = 0.03,
			.subdivs = 1,
			.faces = mesh::make_tag_selector("front")!!,
		};
		PolyMesh d_png = mesh::op_displace_proj_bytes(&sphere, png_bytes, 0, params, &tracker)!!;
		defer d_png.free();

		PolyMesh grab = mesh::op_sculpt_grab(&sphere, { 0.2, 0.0, 0.4 }, { 0.0, 0.0, 0.05 }, 0.25, true, 1, allocator: &tracker)!!;
		defer grab.free();

		PolyMesh inf = mesh::op_sculpt_inflate(&sphere, { 0.2, 0.0, 0.4 }, 0.03, 0.25, true, 1, allocator: &tracker)!!;
		defer inf.free();

		Vec3d[2] path = { { 0.1, -0.1, 0.48 }, { 0.1, 0.1, 0.48 } };
		PolyMesh cr = mesh::op_sculpt_crease(&sphere, path[..], 0.02, 0.1, 0.4, true, 1, allocator: &tracker)!!;
		defer cr.free();

		PolyMesh sm = mesh::op_sculpt_smooth(&sphere, strength: 0.5, iterations: 3, mirror_x: true, allocator: &tracker)!!;
		defer sm.free();

		char[8] garbage = { 0, 1, 2, 3, 4, 5, 6, 7 };
		test::@error(mesh::op_displace_proj_bytes(&sphere, garbage[..], 0, params, &tracker), mesh::SCULPT_IMAGE_ERROR);
		test::@error(mesh::op_displace_proj_bytes(&sphere, png_bytes, 0, { .size = { 0.0, 0.5 } }, &tracker), mesh::INVALID_SCULPT_ARGS);
		test::@error(mesh::op_sculpt_grab(&sphere, { 0, 0, 0 }, { 0, 0, 1 }, 0.0, allocator: &tracker), mesh::INVALID_SCULPT_ARGS);
		test::@error(mesh::op_sculpt_inflate(&sphere, { 0, 0, 0 }, 0.1, 0.0, allocator: &tracker), mesh::INVALID_SCULPT_ARGS);
		test::@error(mesh::op_sculpt_crease(&sphere, path[:1], allocator: &tracker), mesh::INVALID_SCULPT_ARGS);
		test::@error(mesh::op_sculpt_smooth(&sphere, strength: 2.0, allocator: &tracker), mesh::INVALID_SCULPT_ARGS);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}
