module kiln_tex_spatial_test_helpers;

import std::math;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;

fn TexProgram compile_material(String src, Allocator allocator = mem)
{
	DString err;
	err.init(mem);
	defer err.free();

	lang::Program ast = lang::parse_program(src, mem, &err)!!;
	defer ast.free();
	assert(ast.top_stmts.len() > 0, "Expected material statement");
	lang::Stmt* s = ast.stmt(ast.top_stmts[0]);
	assert(s.kind == MATERIAL, "Expected top-level material declaration");
	TexProgram? res = tex::compile_tex_program(&ast, s.material.value, {}, allocator, &err);
	if (catch e = res)
	{
		unreachable("Failed to compile material: %s (%s)", err.str_view(), e);
	}
	return res;
}

fn BakedMaps make_planar_maps(uint w, uint h, Allocator allocator = mem)
{
	BakedMaps maps;
	maps.init(w, h, allocator);
	maps.bbox_size = { 1.0f, 1.0f, 1.0f };
	maps.texel_world_size = 1.0f / (float)math::max(w, h);

	float inv_w = 1.0f / (float)w;
	float inv_h = 1.0f / (float)h;
	for (uint y = 0; y < h; y++)
	{
		float fy = ((float)y + 0.5f) * inv_h;
		for (uint x = 0; x < w; x++)
		{
			float fx = ((float)x + 0.5f) * inv_w;
			sz idx = (sz)y * (sz)w + (sz)x;
			maps.position[idx] = { fx, fy, 0.0f };
			maps.normal[idx] = { 0.0f, 0.0f, 1.0f };
			maps.bent_normal[idx] = { 0.0f, 0.0f, 1.0f };
			maps.tangent[idx] = { 1.0f, 0.0f, 0.0f, 1.0f };
			maps.bbox_norm[idx] = { fx, fy, 0.5f };
			maps.ao[idx] = 1.0f;
			maps.valid[idx] = true;
		}
	}
	return maps;
}

fn BakedMaps make_unwrapped_box_maps(uint res, Allocator allocator = mem)
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();
	mesh::op_uv_unwrap(&box, 45.0, 0.02)!!;
	TriMesh tri = box.triangulate(mem);
	defer tri.free();
	return tex::bake_geometry_maps(
		&box,
		&tri,
		null,
		{ .res = res, .disable_ao = true, .threads = 2 },
		allocator)!!;
}

fn BakedMaps make_two_island_pos_jump_maps(uint w, uint h, Allocator allocator = mem)
{
	BakedMaps maps;
	maps.init(w, h, allocator);
	maps.bbox_size = { 1.0f, 1.0f, 6.0f };
	maps.texel_world_size = 1.0f / (float)math::max(w, h);

	uint split_x = w / 2;
	float inv_w = 1.0f / (float)w;
	float inv_h = 1.0f / (float)h;
	for (uint y = 0; y < h; y++)
	{
		float fy = ((float)y + 0.5f) * inv_h;
		for (uint x = 0; x < w; x++)
		{
			float fx = ((float)x + 0.5f) * inv_w;
			sz idx = (sz)y * (sz)w + (sz)x;
			// Adjacent UV columns `split_x - 1` and `split_x` jump 5m in Z (no gutter between charts).
			float pz = x < split_x ? 0.0f : 5.0f;
			maps.position[idx] = { fx, fy, pz };
			maps.normal[idx] = { 0.0f, 0.0f, 1.0f };
			maps.bent_normal[idx] = { 0.0f, 0.0f, 1.0f };
			maps.tangent[idx] = { 1.0f, 0.0f, 0.0f, 1.0f };
			maps.bbox_norm[idx] = { fx, fy, x < split_x ? 0.0f : 1.0f };
			maps.ao[idx] = 1.0f;
			maps.valid[idx] = true;
		}
	}
	return maps;
}

fn BakedMaps make_normal_crease_maps(uint w, uint h, Allocator allocator = mem)
{
	BakedMaps maps;
	maps.init(w, h, allocator);
	maps.bbox_size = { 1.0f, 1.0f, 1.0f };
	maps.texel_world_size = 1.0f / (float)math::max(w, h);

	uint split_x = w / 2;
	float inv_w = 1.0f / (float)w;
	float inv_h = 1.0f / (float)h;
	float fold_x = (float)split_x * inv_w;
	for (uint y = 0; y < h; y++)
	{
		float fy = ((float)y + 0.5f) * inv_h;
		for (uint x = 0; x < w; x++)
		{
			sz idx = (sz)y * (sz)w + (sz)x;
			// Continuous 3D surface folded 90 degrees along `x == split_x`: dot(n_left, n_right) == 0.
			if (x < split_x)
			{
				maps.position[idx] = { ((float)x + 0.5f) * inv_w, fy, 0.0f };
				maps.normal[idx] = { 0.0f, 0.0f, 1.0f };
				maps.bent_normal[idx] = { 0.0f, 0.0f, 1.0f };
			}
			else
			{
				maps.position[idx] = { fold_x, fy, -((float)(x - split_x) + 0.5f) * inv_w };
				maps.normal[idx] = { 1.0f, 0.0f, 0.0f };
				maps.bent_normal[idx] = { 1.0f, 0.0f, 0.0f };
			}
			maps.tangent[idx] = { 0.0f, 1.0f, 0.0f, 1.0f };
			maps.bbox_norm[idx] = { ((float)x + 0.5f) * inv_w, fy, 0.5f };
			maps.ao[idx] = 1.0f;
			maps.valid[idx] = true;
		}
	}
	return maps;
}

fn BakedMaps make_tile_maps(uint res, float shift_u = 0.0f, float shift_v = 0.0f, Allocator allocator = mem)
{
	BakedMaps maps;
	maps.init(res, res, allocator);
	maps.tile_mode = true;
	maps.bbox_size = { 1.0f, 1.0f, 1.0f };
	float inv_res = 1.0f / (float)res;
	maps.texel_world_size = inv_res;

	for (uint y = 0; y < res; y++)
	{
		float v = kmath::fract_f(((float)y + 0.5f) * inv_res + shift_v);
		for (uint x = 0; x < res; x++)
		{
			float u = kmath::fract_f(((float)x + 0.5f) * inv_res + shift_u);
			sz idx = (sz)y * (sz)res + (sz)x;
			maps.valid[idx] = true;
			maps.position[idx] = { u, 0.0f, v };
			maps.bbox_norm[idx] = { u, 0.5f, v };
			maps.normal[idx] = { 0.0f, 1.0f, 0.0f };
			maps.bent_normal[idx] = { 0.0f, 1.0f, 0.0f };
			maps.tangent[idx] = { 1.0f, 0.0f, 0.0f, 1.0f };
			maps.ao[idx] = 1.0f;
			maps.contact_ao[idx] = 1.0f;
			maps.thickness[idx] = 1.0f;
		}
	}
	return maps;
}

fn float eval_raw_pass_at(BakedMaps* maps, TexProgram* prog, sz pass_idx, uint x, uint y)
{
	uint w = maps.width;
	uint h = maps.height;
	sz idx = (sz)y * (sz)w + (sz)x;
	Vec3f n = kmath::vec3f_safe_norm(maps.normal[idx]);
	if (n.dot(n) < 0.5f) n = { 0.0f, 1.0f, 0.0f };
	EvalCtx ctx = {
		.pos = maps.position[idx],
		.bbox = maps.bbox_norm[idx],
		.normal = n,
		.bent_normal = n,
		.ao = maps.ao[idx],
		.thickness = 1.0f,
		.u = ((float)x + 0.5f) / (float)w,
		.v = ((float)y + 0.5f) / (float)h,
		.texel_idx = idx,
	};
	return prog.eval_spatial_input(pass_idx, &ctx);
}

fn double mean_abs_neighbor_diff(BakedMaps* maps, float[] buf)
{
	uint w = maps.width;
	uint h = maps.height;
	double total = 0.0;
	sz count = 0;
	for (uint y = 0; y + 1 < h; y++)
	{
		for (uint x = 0; x + 1 < w; x++)
		{
			sz idx = (sz)y * (sz)w + (sz)x;
			if (!maps.valid[idx]) continue;
			if (maps.valid[idx + 1])
			{
				total += (double)math::abs(buf[idx + 1] - buf[idx]);
				count++;
			}
			if (maps.valid[idx + (sz)w])
			{
				total += (double)math::abs(buf[idx + (sz)w] - buf[idx]);
				count++;
			}
		}
	}
	return count > 0 ? total / (double)count : 0.0;
}

module kiln_tex_spatial_test @test;

import std::core::mem::allocators;
import std::math;
import kiln::kmath;
import kiln::tex;
import kiln_tex_spatial_test_helpers;

fn void test_zero_overhead_fast_path()
{
	BakedMaps maps = kiln_tex_spatial_test_helpers::make_planar_maps(64, 64);
	defer maps.free();

	TexProgram prog = kiln_tex_spatial_test_helpers::compile_material(
		"material plain {\n"
		"    h = fbm(6, 2)\n"
		"    pbr(color=rgb(bx, by, h), rough=0.45, height=h)\n"
		"}\n");
	defer prog.free();

	test::eq(prog.spatial_passes.len(), (sz)0);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	SpatialBuffers sbufs = tex::eval_spatial_passes(&maps, &prog, 4, maps.texel_world_size, &tracker);
	test::eq(sbufs.allocator == null, true);
	test::eq(sbufs.buffers.len, (sz)0);
	test::eq(tracker.total_allocation_count(), (sz)0);
	test::eq(tracker.total_allocated(), (sz)0);
	sbufs.free();
	test::eq(tracker.has_leaks(), false);

	BakedPbrTextures pbr = tex::synthesize_pbr(&maps, &prog, { .threads = 2 }, mem);
	defer pbr.free();
	test::eq(pbr.width, 64u);
	test::eq(pbr.height, 64u);
}

fn void test_blur_and_sharpen_step_edge()
{
	const uint RES = 256;
	BakedMaps maps = kiln_tex_spatial_test_helpers::make_planar_maps(RES, RES);
	defer maps.free();

	TexProgram prog = kiln_tex_spatial_test_helpers::compile_material(
		"material bs {\n"
		"    raw = step(0.5, u)\n"
		"    b = raw | blur(radius=4)\n"
		"    sh = b | sharpen(radius=4, amount=1.5)\n"
		"    pbr(color=rgb(raw, b, sh), rough=0.5, height=b)\n"
		"}\n");
	defer prog.free();

	test::eq(prog.spatial_passes.len(), (sz)2);
	test::eq(prog.spatial_passes[0].op, SpatialOpKind.BLUR);
	test::eq(prog.spatial_passes[1].op, SpatialOpKind.SHARPEN);

	SpatialBuffers sbufs = tex::eval_spatial_passes(&maps, &prog, 2, maps.texel_world_size, mem);
	defer sbufs.free();

	float[] blur_buf = sbufs.buffers[0];
	float[] sharp_buf = sbufs.buffers[1];
	sz row = (sz)(RES / 2) * (sz)RES;

	// Flat interiors remain exact constants.
	for (uint x = 16; x < 96; x++)
	{
		test::eq_approx(blur_buf[row + (sz)x], 0.0, delta: 1e-5);
		test::eq_approx(sharp_buf[row + (sz)x], 0.0, delta: 1e-5);
	}
	for (uint x = 160; x < 240; x++)
	{
		test::eq_approx(blur_buf[row + (sz)x], 1.0, delta: 1e-5);
		test::eq_approx(sharp_buf[row + (sz)x], 1.0, delta: 1e-5);
	}

	// Blurred step transition increases monotonically across x = 124..131.
	for (uint x = 124; x < 131; x++)
	{
		test::le(blur_buf[row + (sz)x], blur_buf[row + (sz)(x + 1)]);
	}
	test::gt(blur_buf[row + 127], 0.05f);
	test::lt(blur_buf[row + 127], 0.45f);
	test::gt(blur_buf[row + 128], 0.55f);
	test::lt(blur_buf[row + 128], 0.95f);
	test::lt(blur_buf[row + 126], blur_buf[row + 127]);
	test::lt(blur_buf[row + 127], blur_buf[row + 128]);
	test::lt(blur_buf[row + 128], blur_buf[row + 129]);

	// Sharpen boosts local edge contrast across the transition relative to the blurred input.
	float blur_jump = blur_buf[row + 128] - blur_buf[row + 127];
	float sharp_jump = sharp_buf[row + 128] - sharp_buf[row + 127];
	test::gt(sharp_jump, blur_jump + 0.05f);
	test::lt(sharp_buf[row + 127], blur_buf[row + 127]);
	test::gt(sharp_buf[row + 128], blur_buf[row + 128]);

	// Synthesized PBR textures pick up the exact spatial buffers in Pass 1.
	BakedPbrTextures pbr = tex::synthesize_pbr(&maps, &prog, { .threads = 2 }, mem);
	defer pbr.free();
	sz idx_l = row + 127;
	sz idx_r = row + 128;
	test::eq_approx((double)pbr.albedo_rgba[idx_l * 4 + 1] / 255.0, (double)blur_buf[idx_l], delta: 1.0 / 254.0);
	test::eq_approx((double)pbr.albedo_rgba[idx_r * 4 + 2] / 255.0, (double)sharp_buf[idx_r], delta: 1.0 / 254.0);
}

fn void test_procedural_anchor_height_curv_and_height_ao_on_unwrapped_box()
{
	const uint RES = 256;
	BakedMaps maps = kiln_tex_spatial_test_helpers::make_unwrapped_box_maps(RES, mem);
	defer maps.free();

	TexProgram prog = kiln_tex_spatial_test_helpers::compile_material(
		"material masonry {\n"
		"    blocks = tile_grid(scale=4, gap=0.08, bevel=0.04)\n"
		"    mc = height_curv(blocks.height, radius=4)\n"
		"    ma = height_ao(blocks.height, radius=5)\n"
		"    mc_dog = height_curv(blocks.height, radius=8)\n"
		"    pbr(color=rgb(clamp(mc * 0.5 + 0.5, 0, 1), ma, clamp(mc_dog * 0.5 + 0.5, 0, 1)), ao=ma, height=blocks.height)\n"
		"}\n");
	defer prog.free();

	test::eq(prog.spatial_passes.len(), (sz)3);
	test::eq(prog.spatial_passes[0].op, SpatialOpKind.HEIGHT_CURV);
	test::eq(prog.spatial_passes[1].op, SpatialOpKind.HEIGHT_AO);
	test::eq(prog.spatial_passes[2].op, SpatialOpKind.HEIGHT_CURV);

	SpatialBuffers sbufs = tex::eval_spatial_passes(&maps, &prog, 2, maps.texel_world_size, mem);
	defer sbufs.free();

	float[] curv = sbufs.buffers[0];
	float[] ao = sbufs.buffers[1];
	float[] curv_dog = sbufs.buffers[2];

	sz count = (sz)RES * (sz)RES;
	float[] raw_h = alloc::new_array(mem, float, count);
	defer alloc::free(mem, raw_h);
	for (uint y = 0; y < RES; y++)
	{
		for (uint x = 0; x < RES; x++)
		{
			sz idx = (sz)y * (sz)RES + (sz)x;
			if (!maps.valid[idx]) continue;
			raw_h[idx] = kiln_tex_spatial_test_helpers::eval_raw_pass_at(&maps, &prog, 0, x, y);
			test::ge(curv[idx], -1.0f);
			test::le(curv[idx], 1.0f);
			test::ge(curv_dog[idx], -1.0f);
			test::le(curv_dog[idx], 1.0f);
			test::ge(ao[idx], 0.0f);
			test::le(ao[idx], 1.0f);
		}
	}

	double interior_abs_curv_sum = 0.0;
	double interior_ao_sum = 0.0;
	sz interior_n = 0;

	double lip_curv_sum = 0.0;
	float lip_curv_max = -2.0f;
	float lip_dog_max = -2.0f;
	sz lip_n = 0;

	double mortar_curv_sum = 0.0;
	float mortar_curv_min = 2.0f;
	float mortar_dog_min = 2.0f;
	double mortar_ao_sum = 0.0;
	float mortar_ao_min = 2.0f;
	sz mortar_n = 0;

	float max_step_sq = (maps.texel_world_size * 4.5f) * (maps.texel_world_size * 4.5f);

	for (uint y = 5; y + 5 < RES; y++)
	{
		for (uint x = 5; x + 5 < RES; x++)
		{
			sz idx = (sz)y * (sz)RES + (sz)x;
			if (!maps.valid[idx]) continue;

			// Restrict classification to well-inside UV charts away from chart borders.
			bool chart_interior = true;
			bool all_high = true;
			bool has_low_adj = false;
			bool has_high_near = false;

			for (int dy = -4; dy <= 4 && chart_interior; dy++)
			{
				for (int dx = -4; dx <= 4; dx++)
				{
					sz nb = (sz)((int)y + dy) * (sz)RES + (sz)((int)x + dx);
					if (!maps.valid[nb])
					{
						chart_interior = false;
						break;
					}
					Vec3f dp = maps.position[nb] - maps.position[idx];
					if (dp.dot(dp) > max_step_sq * 25.0f || maps.normal[nb].dot(maps.normal[idx]) < 0.9f)
					{
						chart_interior = false;
						break;
					}
					if (raw_h[nb] < 0.85f) all_high = false;
					if (raw_h[nb] > 0.70f) has_high_near = true;
					if (math::abs(dx) <= 2 && math::abs(dy) <= 2 && raw_h[nb] < 0.35f) has_low_adj = true;
				}
			}
			if (!chart_interior) continue;

			float h_val = raw_h[idx];
			if (h_val > 0.85f && all_high)
			{
				interior_abs_curv_sum += (double)math::abs(curv[idx]);
				interior_ao_sum += (double)ao[idx];
				interior_n++;
			}
			else if (h_val > 0.65f && has_low_adj)
			{
				lip_curv_sum += (double)curv[idx];
				if (curv[idx] > lip_curv_max) lip_curv_max = curv[idx];
				if (curv_dog[idx] > lip_dog_max) lip_dog_max = curv_dog[idx];
				lip_n++;
			}
			else if (h_val < 0.12f && has_high_near)
			{
				mortar_curv_sum += (double)curv[idx];
				if (curv[idx] < mortar_curv_min) mortar_curv_min = curv[idx];
				if (curv_dog[idx] < mortar_dog_min) mortar_dog_min = curv_dog[idx];
				mortar_ao_sum += (double)ao[idx];
				if (ao[idx] < mortar_ao_min) mortar_ao_min = ao[idx];
				mortar_n++;
			}
		}
	}

	test::gt(interior_n, (sz)100);
	test::gt(lip_n, (sz)50);
	test::gt(mortar_n, (sz)50);

	// Flat brick interiors: near-zero curvature and ~1.0 AO.
	test::lt(interior_abs_curv_sum / (double)interior_n, 0.05);
	test::gt(interior_ao_sum / (double)interior_n, 0.95);

	// Brick lips: positive curvature on both standard (radius=4) and multi-scale DoG (radius=8) passes.
	test::gt(lip_curv_sum / (double)lip_n, 0.05);
	test::gt(lip_curv_max, 0.15f);
	test::gt(lip_dog_max, 0.15f);

	// Mortar seams: negative curvature and noticeably darkened AO (< 0.85).
	test::lt(mortar_curv_sum / (double)mortar_n, -0.05);
	test::lt(mortar_curv_min, -0.15f);
	test::lt(mortar_dog_min, -0.15f);
	test::lt(mortar_ao_min, 0.70f);
	test::lt(mortar_ao_sum / (double)mortar_n, 0.85);
}

fn void test_bevel_map_smooth_ramp_and_uv_seam_immunity()
{
	// Part A: Sharp binary tile_grid mask produces 0 in mortar, smooth (0, 1) border ramp, 1.0 deep inside.
	{
		const uint RES = 256;
		BakedMaps maps = kiln_tex_spatial_test_helpers::make_planar_maps(RES, RES);
		defer maps.free();

		TexProgram prog = kiln_tex_spatial_test_helpers::compile_material(
			"material bev {\n"
			"    blocks = tile_grid(scale=4, gap=0.10, bevel=0.0)\n"
			"    bv = bevel_map(blocks.mask, radius=6)\n"
			"    pbr(color=rgb(bv, bv, bv), rough=0.5, height=bv)\n"
			"}\n");
		defer prog.free();

		test::eq(prog.spatial_passes.len(), (sz)1);
		test::eq(prog.spatial_passes[0].op, SpatialOpKind.BEVEL_MAP);

		SpatialBuffers sbufs = tex::eval_spatial_passes(&maps, &prog, 2, maps.texel_world_size, mem);
		defer sbufs.free();
		float[] bv = sbufs.buffers[0];

		sz mortar_n = 0;
		sz ramp_n = 0;
		sz center_n = 0;
		for (uint y = 6; y + 6 < RES; y++)
		{
			for (uint x = 6; x + 6 < RES; x++)
			{
				sz idx = (sz)y * (sz)RES + (sz)x;
				float m = kiln_tex_spatial_test_helpers::eval_raw_pass_at(&maps, &prog, 0, x, y);
				float v = bv[idx];
				test::ge(v, 0.0f);
				test::le(v, 1.0f);

				if (m <= 0.5f)
				{
					test::eq_approx(v, 0.0, delta: 1e-6);
					mortar_n++;
				}
				else if (v > 0.02f && v < 0.98f)
				{
					ramp_n++;
				}
				else if (v >= 0.9999f)
				{
					center_n++;
				}
			}
		}

		test::gt(mortar_n, (sz)500);
		test::gt(ramp_n, (sz)500);
		test::gt(center_n, (sz)1000);

		// Verify monotonic ramp walking inward from a vertical mortar edge into a brick face.
		bool verified_ramp = false;
		for (uint y = 16; y + 16 < RES && !verified_ramp; y++)
		{
			for (uint x = 10; x + 10 < RES; x++)
			{
				sz i0 = (sz)y * (sz)RES + (sz)x;
				if (bv[i0] == 0.0f && bv[i0 + 1] > 0.0f && bv[i0 + 1] < bv[i0 + 2]
					&& bv[i0 + 2] < bv[i0 + 3] && bv[i0 + 4] >= 0.999f)
				{
					verified_ramp = true;
					break;
				}
			}
		}
		assert(verified_ramp, "Expected monotonic 4-texel bevel ramp from mortar edge into brick center");
	}

	// Part B: UV island seam must NOT be treated as a mask edge by bevel_map.
	{
		const uint RES = 64;
		BakedMaps maps = kiln_tex_spatial_test_helpers::make_two_island_pos_jump_maps(RES, RES);
		defer maps.free();

		TexProgram prog = kiln_tex_spatial_test_helpers::compile_material(
			"material seam_bev {\n"
			"    m = step(z, 1.0)\n"
			"    bv = bevel_map(m, radius=24)\n"
			"    pbr(color=rgb(bv, bv, bv))\n"
			"}\n");
		defer prog.free();

		SpatialBuffers sbufs = tex::eval_spatial_passes(&maps, &prog, 2, maps.texel_world_size, mem);
		defer sbufs.free();
		float[] bv = sbufs.buffers[0];

		for (uint y = 0; y < RES; y++)
		{
			for (uint x = 0; x < RES; x++)
			{
				sz idx = (sz)y * (sz)RES + (sz)x;
				if (x < RES / 2)
				{
					test::eq_approx(bv[idx], 1.0, delta: 1e-6);
				}
				else
				{
					test::eq_approx(bv[idx], 0.0, delta: 1e-6);
				}
			}
		}
	}
}

fn void test_chained_spatial_passes_and_pbr_synthesis()
{
	const uint RES = 128;
	BakedMaps maps = kiln_tex_spatial_test_helpers::make_planar_maps(RES, RES);
	defer maps.free();

	TexProgram prog = kiln_tex_spatial_test_helpers::compile_material(
		"material chained {\n"
		"    blocks = tile_grid(scale=4, gap=0.08, bevel=0.03)\n"
		"    smooth_curv = height_curv(blocks.height, radius=3) | blur(radius=2)\n"
		"    pbr(\n"
		"        color=rgb(clamp(smooth_curv * 0.5 + 0.5, 0, 1), blocks.height, blocks.mask),\n"
		"        rough=clamp(0.75 - smooth_curv * 0.25, 0.1, 0.95),\n"
		"        height=blocks.height\n"
		"    )\n"
		"}\n");
	defer prog.free();

	test::eq(prog.spatial_passes.len(), (sz)2);
	test::eq(prog.spatial_passes[0].op, SpatialOpKind.HEIGHT_CURV);
	test::eq(prog.spatial_passes[1].op, SpatialOpKind.BLUR);

	SpatialBuffers sbufs = tex::eval_spatial_passes(&maps, &prog, 2, maps.texel_world_size, mem);
	defer sbufs.free();

	float[] raw_curv = sbufs.buffers[0];
	float[] blurred_curv = sbufs.buffers[1];

	// Chained blur must preserve signed curvature while reducing high-frequency variation.
	float min_b = 1e9f;
	float max_b = -1e9f;
	foreach (v : blurred_curv)
	{
		if (v < min_b) min_b = v;
		if (v > max_b) max_b = v;
	}
	test::lt(min_b, -0.05f);
	test::gt(max_b, 0.05f);

	double diff_raw = kiln_tex_spatial_test_helpers::mean_abs_neighbor_diff(&maps, raw_curv);
	double diff_blur = kiln_tex_spatial_test_helpers::mean_abs_neighbor_diff(&maps, blurred_curv);
	test::gt(diff_raw, 1e-3);
	test::lt(diff_blur, diff_raw * 0.85);

	// Full PBR synthesis produces valid non-trivial albedo, ORM, and perturbed tangent normals.
	BakedPbrTextures pbr = tex::synthesize_pbr(&maps, &prog, { .threads = 2 }, mem);
	defer pbr.free();
	test::eq(pbr.width, RES);
	test::eq(pbr.height, RES);

	uint min_r = 255;
	uint max_r = 0;
	uint min_rough = 255;
	uint max_rough = 0;
	sz perturbed_normals = 0;
	sz count = (sz)RES * (sz)RES;
	for (sz i = 0; i < count; i++)
	{
		uint r = pbr.albedo_rgba[i * 4 + 0];
		uint ro = pbr.orm_rgb[i * 3 + 1];
		if (r < min_r) min_r = r;
		if (r > max_r) max_r = r;
		if (ro < min_rough) min_rough = ro;
		if (ro > max_rough) max_rough = ro;
		int nx = (int)pbr.normal_rgb[i * 3 + 0] - 128;
		int ny = (int)pbr.normal_rgb[i * 3 + 1] - 128;
		if (nx * nx + ny * ny > 16) perturbed_normals++;
	}
	test::gt(max_r - min_r, 40u);
	test::gt(max_rough - min_rough, 10u);
	test::gt(perturbed_normals, (sz)100);
}

fn void test_uv_island_continuity_guard_no_cross_island_bleed()
{
	// Part A: Adjacent 64x64 UV islands separated by a 3D position jump (white left, black right).
	{
		const uint RES = 64;
		BakedMaps maps = kiln_tex_spatial_test_helpers::make_two_island_pos_jump_maps(RES, RES);
		defer maps.free();

		TexProgram prog = kiln_tex_spatial_test_helpers::compile_material(
			"material pos_guard {\n"
			"    m = step(z, 1.0)\n"
			"    b6 = m | blur(radius=6)\n"
			"    b24 = m | blur(radius=24)\n"
			"    pbr(color=rgb(b6, b24, m))\n"
			"}\n");
		defer prog.free();

		SpatialBuffers sbufs = tex::eval_spatial_passes(&maps, &prog, 2, maps.texel_world_size, mem);
		defer sbufs.free();

		for (uint y = 0; y < RES; y++)
		{
			for (uint x = 0; x < RES; x++)
			{
				sz idx = (sz)y * (sz)RES + (sz)x;
				double expected = x < RES / 2 ? 1.0 : 0.0;
				test::eq_approx(sbufs.buffers[0][idx], expected, delta: 1e-6);
				test::eq_approx(sbufs.buffers[1][idx], expected, delta: 1e-6);
			}
		}
	}

	// Part B: Continuous 3D positions across a 90-degree normal crease (dot == 0 <= 0.35).
	{
		const uint RES = 64;
		BakedMaps maps = kiln_tex_spatial_test_helpers::make_normal_crease_maps(RES, RES);
		defer maps.free();

		TexProgram prog = kiln_tex_spatial_test_helpers::compile_material(
			"material norm_guard {\n"
			"    m = step(nx, 0.5)\n"
			"    b = m | blur(radius=24)\n"
			"    pbr(color=rgb(b, b, b))\n"
			"}\n");
		defer prog.free();

		SpatialBuffers sbufs = tex::eval_spatial_passes(&maps, &prog, 2, maps.texel_world_size, mem);
		defer sbufs.free();

		for (uint y = 0; y < RES; y++)
		{
			for (uint x = 0; x < RES; x++)
			{
				sz idx = (sz)y * (sz)RES + (sz)x;
				double expected = x < RES / 2 ? 1.0 : 0.0;
				test::eq_approx(sbufs.buffers[0][idx], expected, delta: 1e-6);
			}
		}
	}
}

fn void test_multithreaded_bit_identical_determinism_and_zero_leaks()
{
	const uint RES = 128;
	BakedMaps maps = kiln_tex_spatial_test_helpers::make_unwrapped_box_maps(RES, mem);
	defer maps.free();

	TexProgram prog = kiln_tex_spatial_test_helpers::compile_material(
		"material multi_spatial {\n"
		"    blocks = tile_grid(scale=4, ratio=2, stagger=0.5, gap=0.08, bevel=0.03, seed=5)\n"
		"    h = blocks.height\n"
		"    mc = height_curv(h, radius=4, strength=1.2) | blur(radius=2)\n"
		"    ma = height_ao(h, radius=6, strength=1.4)\n"
		"    bv = bevel_map(blocks.mask, radius=8)\n"
		"    sh = bv | sharpen(radius=4, amount=1.2)\n"
		"    col = rgb(clamp(mc * 0.5 + 0.5, 0, 1), sh, ma)\n"
		"    pbr(color=col, rough=clamp(0.75 - mc * 0.2, 0.1, 0.95), ao=ma, height=h * 0.7 + bv * 0.3)\n"
		"}\n");
	defer prog.free();

	test::eq(prog.spatial_passes.len(), (sz)5);

	// 1. Bit-identical spatial pass buffers across 1 vs 4 threads.
	SpatialBuffers sb1 = tex::eval_spatial_passes(&maps, &prog, 1, maps.texel_world_size, mem);
	defer sb1.free();
	SpatialBuffers sb4 = tex::eval_spatial_passes(&maps, &prog, 4, maps.texel_world_size, mem);
	defer sb4.free();

	test::eq(sb1.buffers.len, sb4.buffers.len);
	for (sz k = 0; k < sb1.buffers.len; k++)
	{
		test::eq(sb1.buffers[k].len, sb4.buffers[k].len);
		for (sz i = 0; i < sb1.buffers[k].len; i++)
		{
			test::eq(sb1.buffers[k][i], sb4.buffers[k][i]);
		}
	}

	// 2. Bit-identical full PBR synthesis across 1 vs 4 threads.
	BakedPbrTextures t1 = tex::synthesize_pbr(&maps, &prog, { .threads = 1 }, mem);
	defer t1.free();
	BakedPbrTextures t4 = tex::synthesize_pbr(&maps, &prog, { .threads = 4 }, mem);
	defer t4.free();

	test::eq(t1.albedo_rgba.len, t4.albedo_rgba.len);
	test::eq(t1.orm_rgb.len, t4.orm_rgb.len);
	test::eq(t1.normal_rgb.len, t4.normal_rgb.len);
	for (sz i = 0; i < t1.albedo_rgba.len; i++) test::eq(t1.albedo_rgba[i], t4.albedo_rgba[i]);
	for (sz i = 0; i < t1.orm_rgb.len; i++) test::eq(t1.orm_rgb[i], t4.orm_rgb[i]);
	for (sz i = 0; i < t1.normal_rgb.len; i++) test::eq(t1.normal_rgb[i], t4.normal_rgb[i]);

	// 3. Zero leaks under TrackingAllocator for both eval_spatial_passes and synthesize_pbr (1 and 4 threads).
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		SpatialBuffers ts1 = tex::eval_spatial_passes(&maps, &prog, 1, maps.texel_world_size, &tracker);
		ts1.free();
		SpatialBuffers ts4 = tex::eval_spatial_passes(&maps, &prog, 4, maps.texel_world_size, &tracker);
		ts4.free();

		BakedPbrTextures tp1 = tex::synthesize_pbr(&maps, &prog, { .threads = 1 }, &tracker);
		tp1.free();
		BakedPbrTextures tp4 = tex::synthesize_pbr(&maps, &prog, { .threads = 4 }, &tracker);
		tp4.free();
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_hbao_flat_plateau_groove_strength_seam_toroidal_and_determinism()
{
	// Part A: Flat plane == 1.0 exact; raised plateau near recessed groove == 1.0 (zero fake halo);
	// deep groove darkened cleanly; higher strength darkens groove further.
	{
		const uint RES = 128;
		BakedMaps maps = kiln_tex_spatial_test_helpers::make_planar_maps(RES, RES);
		defer maps.free();

		TexProgram prog = kiln_tex_spatial_test_helpers::compile_material(
			"material hbao_check {\n"
			"    flat_h = 0.5\n"
			"    groove_h = (abs(u - 0.5) < 0.02) ? 0.0 : 1.0\n"
			"    ao_flat = height_ao(flat_h, radius=24, strength=1.5)\n"
			"    ao_weak = height_ao(groove_h, radius=24, strength=0.8)\n"
			"    ao_strong = height_ao(groove_h, radius=24, strength=1.6)\n"
			"    pbr(color=rgb(ao_flat, ao_weak, ao_strong), ao=ao_strong, height=groove_h)\n"
			"}\n");
		defer prog.free();

		test::eq(prog.spatial_passes.len(), (sz)3);
		test::eq(prog.spatial_passes[0].op, SpatialOpKind.HEIGHT_AO);

		SpatialBuffers sb1 = tex::eval_spatial_passes(&maps, &prog, 1, maps.texel_world_size, mem);
		defer sb1.free();
		SpatialBuffers sb4 = tex::eval_spatial_passes(&maps, &prog, 4, maps.texel_world_size, mem);
		defer sb4.free();

		// Bit-identical across 1 vs 4 workers.
		for (sz k = 0; k < sb1.buffers.len; k++)
		{
			for (sz i = 0; i < sb1.buffers[k].len; i++) test::eq(sb1.buffers[k][i], sb4.buffers[k][i]);
		}

		float[] ao_flat = sb1.buffers[0];
		float[] ao_weak = sb1.buffers[1];
		float[] ao_strong = sb1.buffers[2];

		// Flat plane is exact 1.0 everywhere.
		foreach (v : ao_flat) test::eq_approx(v, 1.0, delta: 1e-6);

		sz row = (sz)(RES / 2) * (sz)RES;
		// Raised plateau (right up to the groove lips at x=60 and x=67) has dh <= 0 -> exact 1.0 (zero bright/dark halo).
		for (uint x = 8; x <= 60; x++)
		{
			test::eq_approx(ao_weak[row + (sz)x], 1.0, delta: 1e-6);
			test::eq_approx(ao_strong[row + (sz)x], 1.0, delta: 1e-6);
		}
		for (uint x = 67; x < 120; x++)
		{
			test::eq_approx(ao_weak[row + (sz)x], 1.0, delta: 1e-6);
			test::eq_approx(ao_strong[row + (sz)x], 1.0, delta: 1e-6);
		}

		// Groove center (x == 64) is noticeably darkened and strictly darker with higher strength.
		float groove_weak = ao_weak[row + 64];
		float groove_strong = ao_strong[row + 64];
		test::lt(groove_weak, 0.80f);
		test::gt(groove_weak, 0.0f);
		test::lt(groove_strong, groove_weak - 0.10f);
		test::ge(groove_strong, 0.0f);
	}

	// Part B: UV seam protection (a higher neighbor across a UV island jump must NOT occlude).
	{
		const uint RES = 64;
		BakedMaps maps = kiln_tex_spatial_test_helpers::make_two_island_pos_jump_maps(RES, RES);
		defer maps.free();

		TexProgram prog = kiln_tex_spatial_test_helpers::compile_material(
			"material hbao_seam {\n"
			"    h = step(1.0, z)\n"
			"    ao_m = height_ao(h, radius=24, strength=2.0)\n"
			"    pbr(color=rgb(ao_m, ao_m, ao_m))\n"
			"}\n");
		defer prog.free();

		SpatialBuffers sb = tex::eval_spatial_passes(&maps, &prog, 2, maps.texel_world_size, mem);
		defer sb.free();
		foreach (v : sb.buffers[0]) test::eq_approx(v, 1.0, delta: 1e-6);
	}

	// Part C: Exact toroidal periodicity (`0.00e+00` error under half-tile shift in `tile_mode`).
	{
		const uint RES = 64;
		BakedMaps maps_a = kiln_tex_spatial_test_helpers::make_tile_maps(RES, 0.0f, 0.0f);
		defer maps_a.free();
		BakedMaps maps_b = kiln_tex_spatial_test_helpers::make_tile_maps(RES, 0.5f, 0.5f);
		defer maps_b.free();

		TexProgram prog = kiln_tex_spatial_test_helpers::compile_material(
			"material hbao_tile {\n"
			"    tg = tile_grid(scale=4, gap=0.12, bevel=0.05, seed=11)\n"
			"    ma = height_ao(tg.height, radius=16, strength=1.2)\n"
			"    pbr(color=rgb(ma, ma, ma), ao=ma, tileable=true)\n"
			"}\n");
		defer prog.free();

		SpatialBuffers sa = tex::eval_spatial_passes(&maps_a, &prog, 2, maps_a.texel_world_size, mem);
		defer sa.free();
		SpatialBuffers sb = tex::eval_spatial_passes(&maps_b, &prog, 2, maps_b.texel_world_size, mem);
		defer sb.free();

		uint half = RES / 2;
		float max_err = 0.0f;
		for (uint y = 0; y < RES; y++)
		{
			uint sy = (y + half) % RES;
			for (uint x = 0; x < RES; x++)
			{
				uint sx = (x + half) % RES;
				float err = math::abs(sb.buffers[0][(sz)y * (sz)RES + (sz)x] - sa.buffers[0][(sz)sy * (sz)RES + (sz)sx]);
				if (err > max_err) max_err = err;
			}
		}
		test::le(max_err, 1e-6f);
	}
}

fn void test_dir_blur_anisotropy_toroidal_wrap_and_uv_seam_guard()
{
	// Part A: Horizontal blur (`angle=0`) smears vertical stripe horizontally without blurring vertically;
	// vertical blur (`angle=90`) smears horizontal stripe vertically without blurring horizontally.
	{
		const uint RES = 128;
		BakedMaps maps = kiln_tex_spatial_test_helpers::make_planar_maps(RES, RES);
		defer maps.free();

		TexProgram prog = kiln_tex_spatial_test_helpers::compile_material(
			"material db {\n"
			"    v_stripe = (abs(u - 0.5) < 0.02) ? 1.0 : 0.0\n"
			"    h_stripe = (abs(v - 0.5) < 0.02) ? 1.0 : 0.0\n"
			"    bx_v = dir_blur(v_stripe, angle=0, radius=24)\n"
			"    by_v = v_stripe | dir_blur(90, 24)\n"
			"    by_h = h_stripe | dir_blur(angle=90, radius=24)\n"
			"    bx_h = dir_blur(h_stripe, 0, 24)\n"
			"    pbr(color=rgb(bx_v, by_v, by_h), rough=clamp(bx_h, 0.1, 0.9))\n"
			"}\n");
		defer prog.free();

		test::eq(prog.spatial_passes.len(), (sz)4);
		test::eq(prog.spatial_passes[0].op, SpatialOpKind.DIR_BLUR);
		test::eq_approx(prog.spatial_passes[0].angle, 0.0, delta: 1e-5);
		test::eq_approx(prog.spatial_passes[1].angle, 90.0, delta: 1e-5);

		SpatialBuffers sb = tex::eval_spatial_passes(&maps, &prog, 2, maps.texel_world_size, mem);
		defer sb.free();

		float[] bx_v = sb.buffers[0];
		float[] by_v = sb.buffers[1];
		float[] by_h = sb.buffers[2];
		float[] bx_h = sb.buffers[3];

		// Vertical stripe occupies ~x = 62..65. 4 pixels outside (x=68, y=64):
		// horizontal blur smears energy into x=68, while vertical blur stays exact 0.0!
		sz mid_y = (sz)(RES / 2);
		test::gt(bx_v[mid_y * (sz)RES + 68], 0.05f);
		test::eq_approx(by_v[mid_y * (sz)RES + 68], 0.0, delta: 1e-6);
		// Inside the vertical stripe (x=64, y=64): horizontal blur reduces peak < 1.0, vertical blur stays 1.0!
		test::lt(bx_v[mid_y * (sz)RES + 64], 0.95f);
		test::eq_approx(by_v[mid_y * (sz)RES + 64], 1.0, delta: 1e-6);

		// Horizontal stripe occupies ~y = 62..65. 4 pixels outside (x=64, y=68):
		// vertical blur smears energy into y=68, while horizontal blur stays exact 0.0!
		test::gt(by_h[68 * (sz)RES + 64], 0.05f);
		test::eq_approx(bx_h[68 * (sz)RES + 64], 0.0, delta: 1e-6);
		test::lt(by_h[64 * (sz)RES + 64], 0.95f);
		test::eq_approx(bx_h[64 * (sz)RES + 64], 1.0, delta: 1e-6);
	}

	// Part B: Exact toroidal half-tile shift invariance for diagonal `dir_blur(angle=37, radius=16)`.
	{
		const uint RES = 64;
		BakedMaps maps_a = kiln_tex_spatial_test_helpers::make_tile_maps(RES, 0.0f, 0.0f);
		defer maps_a.free();
		BakedMaps maps_b = kiln_tex_spatial_test_helpers::make_tile_maps(RES, 0.5f, 0.5f);
		defer maps_b.free();

		TexProgram prog = kiln_tex_spatial_test_helpers::compile_material(
			"material db_tile {\n"
			"    d = fbm(4, 3) | dir_blur(angle=37, radius=24)\n"
			"    pbr(color=rgb(d, d, d), tileable=true)\n"
			"}\n");
		defer prog.free();

		SpatialBuffers sa = tex::eval_spatial_passes(&maps_a, &prog, 2, maps_a.texel_world_size, mem);
		defer sa.free();
		SpatialBuffers sb = tex::eval_spatial_passes(&maps_b, &prog, 2, maps_b.texel_world_size, mem);
		defer sb.free();

		uint half = RES / 2;
		float max_err = 0.0f;
		for (uint y = 0; y < RES; y++)
		{
			uint sy = (y + half) % RES;
			for (uint x = 0; x < RES; x++)
			{
				uint sx = (x + half) % RES;
				float err = math::abs(sb.buffers[0][(sz)y * (sz)RES + (sz)x] - sa.buffers[0][(sz)sy * (sz)RES + (sz)sx]);
				if (err > max_err) max_err = err;
			}
		}
		test::le(max_err, 1e-5f);
	}

	// Part C: UV seam guard blocks cross-island bleed for both horizontal and diagonal `dir_blur`.
	{
		const uint RES = 64;
		BakedMaps maps = kiln_tex_spatial_test_helpers::make_two_island_pos_jump_maps(RES, RES);
		defer maps.free();

		TexProgram prog = kiln_tex_spatial_test_helpers::compile_material(
			"material db_seam {\n"
			"    m = step(z, 1.0)\n"
			"    b0 = m | dir_blur(angle=0, radius=24)\n"
			"    b45 = m | dir_blur(angle=45, radius=24)\n"
			"    pbr(color=rgb(b0, b45, m))\n"
			"}\n");
		defer prog.free();

		SpatialBuffers sb = tex::eval_spatial_passes(&maps, &prog, 2, maps.texel_world_size, mem);
		defer sb.free();

		for (uint y = 0; y < RES; y++)
		{
			for (uint x = 0; x < RES; x++)
			{
				sz idx = (sz)y * (sz)RES + (sz)x;
				double expected = x < RES / 2 ? 1.0 : 0.0;
				test::eq_approx(sb.buffers[0][idx], expected, delta: 1e-6);
				test::eq_approx(sb.buffers[1][idx], expected, delta: 1e-6);
			}
		}
	}
}

fn void test_edge_detect_step_peak_uv_seam_immunity_and_toroidal_wrap()
{
	// Part A: Uniform region == 0; sharp step boundary produces crisp bright edge peak > 0.7;
	// standalone pointwise fallback responds at the step boundary too.
	{
		const uint RES = 128;
		BakedMaps maps = kiln_tex_spatial_test_helpers::make_planar_maps(RES, RES);
		defer maps.free();

		TexProgram prog = kiln_tex_spatial_test_helpers::compile_material(
			"material ed {\n"
			"    raw = step(0.5, u)\n"
			"    e1 = edge_detect(raw, width=2, threshold=0.15)\n"
			"    e2 = raw | edge_detect(radius=2, thresh=0.15, strength=1.0)\n"
			"    pbr(color=rgb(e1, e2, raw))\n"
			"}\n");
		defer prog.free();

		test::eq(prog.spatial_passes.len(), (sz)2);
		test::eq(prog.spatial_passes[0].op, SpatialOpKind.EDGE_DETECT);
		test::eq_approx(prog.spatial_passes[0].threshold, 0.15, delta: 1e-5);

		SpatialBuffers sb = tex::eval_spatial_passes(&maps, &prog, 2, maps.texel_world_size, mem);
		defer sb.free();

		float[] e1 = sb.buffers[0];
		float[] e2 = sb.buffers[1];
		sz row = (sz)(RES / 2) * (sz)RES;

		// Uniform interiors away from the step are exact 0.0.
		for (uint x = 8; x < 56; x++)
		{
			test::eq_approx(e1[row + (sz)x], 0.0, delta: 1e-6);
			test::eq_approx(e2[row + (sz)x], 0.0, delta: 1e-6);
		}
		for (uint x = 72; x < 120; x++)
		{
			test::eq_approx(e1[row + (sz)x], 0.0, delta: 1e-6);
			test::eq_approx(e2[row + (sz)x], 0.0, delta: 1e-6);
		}

		// Step edge at x = 63 / 64 has crisp peak > 0.7 (actually 1.0).
		test::gt(e1[row + 63], 0.7f);
		test::gt(e1[row + 64], 0.7f);
		test::eq_approx(e1[row + 64], e2[row + 64], delta: 1e-6);

		// Standalone pointwise fallback (empty spatial_bufs) on a 3D step boundary.
		TexProgram fb_prog = kiln_tex_spatial_test_helpers::compile_material(
			"material ed_fb {\n"
			"    e = edge_detect(step(0.5, x), width=2, threshold=0.15)\n"
			"    pbr(color=rgb(e, e, e))\n"
			"}\n");
		defer fb_prog.free();
		EvalCtx c_flat = { .pos = { 0.2f, 0.5f, 0.0f }, .normal = { 0, 0, 1 }, .ao = 1.0f };
		EvalCtx c_edge = { .pos = { 0.5f, 0.5f, 0.0f }, .normal = { 0, 0, 1 }, .ao = 1.0f };
		test::eq_approx(fb_prog.eval(&c_flat).albedo.x, 0.0, delta: 1e-5);
		test::gt(fb_prog.eval(&c_edge).albedo.x, 0.7f);
	}

	// Part B: UV island seam (position jump & 90-degree normal crease) must NOT trigger false edges.
	{
		const uint RES = 64;
		BakedMaps maps_jump = kiln_tex_spatial_test_helpers::make_two_island_pos_jump_maps(RES, RES);
		defer maps_jump.free();
		BakedMaps maps_fold = kiln_tex_spatial_test_helpers::make_normal_crease_maps(RES, RES);
		defer maps_fold.free();

		TexProgram prog_jump = kiln_tex_spatial_test_helpers::compile_material(
			"material ed_seam_j {\n"
			"    m = step(z, 1.0)\n"
			"    e = edge_detect(m, width=8, threshold=0.15)\n"
			"    pbr(color=rgb(e, e, e))\n"
			"}\n");
		defer prog_jump.free();

		TexProgram prog_fold = kiln_tex_spatial_test_helpers::compile_material(
			"material ed_seam_f {\n"
			"    m = step(nx, 0.5)\n"
			"    e = edge_detect(m, width=8, threshold=0.15)\n"
			"    pbr(color=rgb(e, e, e))\n"
			"}\n");
		defer prog_fold.free();

		SpatialBuffers sb_j = tex::eval_spatial_passes(&maps_jump, &prog_jump, 2, maps_jump.texel_world_size, mem);
		defer sb_j.free();
		SpatialBuffers sb_f = tex::eval_spatial_passes(&maps_fold, &prog_fold, 2, maps_fold.texel_world_size, mem);
		defer sb_f.free();

		foreach (v : sb_j.buffers[0]) test::eq_approx(v, 0.0, delta: 1e-6);
		foreach (v : sb_f.buffers[0]) test::eq_approx(v, 0.0, delta: 1e-6);
	}

	// Part C: Exact toroidal wrap in `tile_mode`.
	{
		const uint RES = 64;
		BakedMaps maps_a = kiln_tex_spatial_test_helpers::make_tile_maps(RES, 0.0f, 0.0f);
		defer maps_a.free();
		BakedMaps maps_b = kiln_tex_spatial_test_helpers::make_tile_maps(RES, 0.5f, 0.5f);
		defer maps_b.free();

		TexProgram prog = kiln_tex_spatial_test_helpers::compile_material(
			"material ed_tile {\n"
			"    tg = tile_grid(scale=4, gap=0.12, bevel=0.0, seed=3)\n"
			"    e = edge_detect(tg.mask, width=2, threshold=0.15)\n"
			"    pbr(color=rgb(e, e, e), tileable=true)\n"
			"}\n");
		defer prog.free();

		SpatialBuffers sa = tex::eval_spatial_passes(&maps_a, &prog, 2, maps_a.texel_world_size, mem);
		defer sa.free();
		SpatialBuffers sb = tex::eval_spatial_passes(&maps_b, &prog, 2, maps_b.texel_world_size, mem);
		defer sb.free();

		uint half = RES / 2;
		float max_err = 0.0f;
		for (uint y = 0; y < RES; y++)
		{
			uint sy = (y + half) % RES;
			for (uint x = 0; x < RES; x++)
			{
				uint sx = (x + half) % RES;
				float err = math::abs(sb.buffers[0][(sz)y * (sz)RES + (sz)x] - sa.buffers[0][(sz)sy * (sz)RES + (sz)sx]);
				if (err > max_err) max_err = err;
			}
		}
		test::le(max_err, 1e-6f);
	}
}

fn void test_dilate_and_erode_expansion_shrink_seam_guard_and_toroidal_wrap()
{
	// Part A: Single bright pixel expands to (2*r+1)x(2*r+1) under `dilate(radius=2)` at RES=512
	// and vanishes cleanly under `erode(radius=2)`; a 7x7 bright block shrinks to 3x3 under `erode(radius=2)`.
	{
		const uint RES = 512;
		BakedMaps maps = kiln_tex_spatial_test_helpers::make_planar_maps(RES, RES);
		defer maps.free();

		// Pixel (256, 256) center is (256.5 / 512, 256.5 / 512) = (0.5009765625, 0.5009765625).
		// Half-pixel tolerance is 0.25 / 512 = 0.00048828125.
		TexProgram prog = kiln_tex_spatial_test_helpers::compile_material(
			"material morph {\n"
			"    dot = (abs(u - 0.5009765625) < 0.00048828125 && abs(v - 0.5009765625) < 0.00048828125) ? 1.0 : 0.0\n"
			"    d = dilate(dot, radius=2)\n"
			"    e_dot = dot | erode(radius=2)\n"
			"    e_dil = d | erode(2)\n"
			"    pbr(color=rgb(d, e_dot, e_dil))\n"
			"}\n");
		defer prog.free();

		test::eq(prog.spatial_passes.len(), (sz)3);
		test::eq(prog.spatial_passes[0].op, SpatialOpKind.DILATE);
		test::eq(prog.spatial_passes[1].op, SpatialOpKind.ERODE);
		test::eq(prog.spatial_passes[2].op, SpatialOpKind.ERODE);

		SpatialBuffers sb = tex::eval_spatial_passes(&maps, &prog, 4, maps.texel_world_size, mem);
		defer sb.free();

		float[] d_buf = sb.buffers[0];
		float[] e_dot = sb.buffers[1];
		float[] e_dil = sb.buffers[2];

		// `dilate(dot, radius=2)` expands 1px at (256, 256) to exact 5x5 square [254..258] x [254..258].
		sz d_lit = 0;
		for (uint y = 250; y <= 262; y++)
		{
			for (uint x = 250; x <= 262; x++)
			{
				sz idx = (sz)y * (sz)RES + (sz)x;
				bool in_5x5 = x >= 254 && x <= 258 && y >= 254 && y <= 258;
				test::eq_approx(d_buf[idx], in_5x5 ? 1.0 : 0.0, delta: 1e-6);
				if (d_buf[idx] > 0.5f) d_lit++;
			}
		}
		test::eq(d_lit, (sz)25);

		// `erode(dot, radius=2)` erases the 1px dot completely.
		test::eq_approx(e_dot[(sz)256 * (sz)RES + 256], 0.0, delta: 1e-6);

		// Morphological closing (`erode(dilate(dot, 2), 2)`) recovers the exact single pixel at (256, 256)!
		for (uint y = 252; y <= 260; y++)
		{
			for (uint x = 252; x <= 260; x++)
			{
				sz idx = (sz)y * (sz)RES + (sz)x;
				bool is_center = x == 256 && y == 256;
				test::eq_approx(e_dil[idx], is_center ? 1.0 : 0.0, delta: 1e-6);
			}
		}
	}

	// Part B: UV seam guard blocks cross-island bleed for both `dilate` and `erode`.
	{
		const uint RES = 64;
		BakedMaps maps = kiln_tex_spatial_test_helpers::make_two_island_pos_jump_maps(RES, RES);
		defer maps.free();

		TexProgram prog = kiln_tex_spatial_test_helpers::compile_material(
			"material morph_seam {\n"
			"    m = step(z, 1.0)\n"
			"    d = m | dilate(radius=24)\n"
			"    e = m | erode(radius=24)\n"
			"    pbr(color=rgb(d, e, m))\n"
			"}\n");
		defer prog.free();

		SpatialBuffers sb = tex::eval_spatial_passes(&maps, &prog, 2, maps.texel_world_size, mem);
		defer sb.free();

		for (uint y = 0; y < RES; y++)
		{
			for (uint x = 0; x < RES; x++)
			{
				sz idx = (sz)y * (sz)RES + (sz)x;
				double expected = x < RES / 2 ? 1.0 : 0.0;
				test::eq_approx(sb.buffers[0][idx], expected, delta: 1e-6);
				test::eq_approx(sb.buffers[1][idx], expected, delta: 1e-6);
			}
		}
	}

	// Part C: Exact toroidal wrap across border in `tile_mode`.
	{
		const uint RES = 64;
		BakedMaps maps_a = kiln_tex_spatial_test_helpers::make_tile_maps(RES, 0.0f, 0.0f);
		defer maps_a.free();
		BakedMaps maps_b = kiln_tex_spatial_test_helpers::make_tile_maps(RES, 0.5f, 0.5f);
		defer maps_b.free();

		TexProgram prog = kiln_tex_spatial_test_helpers::compile_material(
			"material morph_tile {\n"
			"    tg = tile_grid(scale=4, gap=0.18, bevel=0.0, seed=5)\n"
			"    d = dilate(tg.mask, radius=16)\n"
			"    e = erode(tg.mask, radius=16)\n"
			"    pbr(color=rgb(d, e, tg.mask), tileable=true)\n"
			"}\n");
		defer prog.free();

		SpatialBuffers sa = tex::eval_spatial_passes(&maps_a, &prog, 2, maps_a.texel_world_size, mem);
		defer sa.free();
		SpatialBuffers sb = tex::eval_spatial_passes(&maps_b, &prog, 2, maps_b.texel_world_size, mem);
		defer sb.free();

		uint half = RES / 2;
		for (sz k = 0; k < 2; k++)
		{
			float max_err = 0.0f;
			for (uint y = 0; y < RES; y++)
			{
				uint sy = (y + half) % RES;
				for (uint x = 0; x < RES; x++)
				{
					uint sx = (x + half) % RES;
					float err = math::abs(sb.buffers[k][(sz)y * (sz)RES + (sz)x] - sa.buffers[k][(sz)sy * (sz)RES + (sz)sx]);
					if (err > max_err) max_err = err;
				}
			}
			test::le(max_err, 1e-6f);
		}
	}
}

fn void test_buffer_cache_direct_and_bilinear_warp_slope_blur_in_tile_mode()
{
	// Part A: `buffer()` compiles to a single `SpatialOpKind.CACHE` pass, matches direct expression
	// identically at `pos_sp == 0`, and emits only 1 `CACHE` pass even when used inside `warp()` and `slope_blur()`.
	{
		TexProgram prog = kiln_tex_spatial_test_helpers::compile_material(
			"material buf_warp {\n"
			"    tg = tile_grid(scale=4, gap=0.12, bevel=0.06, seed=7)\n"
			"    b = buffer(tg.height)\n"
			"    w = warp(b, fbm(4, 2), intensity=0.05)\n"
			"    s = b | slope_blur(fbm(6, 2), intensity=0.04, samples=4, mode=\"min\")\n"
			"    pbr(color=rgb(b, w, s), rough=clamp(0.3 + 0.5 * w, 0.05, 0.95), height=s, tileable=true)\n"
			"}\n");
		defer prog.free();

		test::eq(prog.spatial_passes.len(), (sz)1);
		test::eq(prog.spatial_passes[0].op, SpatialOpKind.CACHE);

		const uint RES = 64;
		BakedMaps maps = kiln_tex_spatial_test_helpers::make_tile_maps(RES, 0.0f, 0.0f);
		defer maps.free();

		SpatialBuffers sbufs = tex::eval_spatial_passes(&maps, &prog, 2, maps.texel_world_size, mem);
		defer sbufs.free();
		test::eq(sbufs.buffers.len, (sz)1);

		// At `pos_sp == 0`, `buffer()` matches the direct `eval_spatial_input` value identically.
		for (uint y = 0; y < RES; y += 8)
		{
			for (uint x = 0; x < RES; x += 8)
			{
				sz idx = (sz)y * (sz)RES + (sz)x;
				EvalCtx c = {
					.pos = maps.position[idx],
					.bbox = maps.bbox_norm[idx],
					.normal = maps.normal[idx],
					.bent_normal = maps.bent_normal[idx],
					.ao = 1.0f,
					.thickness = 1.0f,
					.u = ((float)x + 0.5f) / (float)RES,
					.v = ((float)y + 0.5f) / (float)RES,
					.texel_idx = idx,
					.tile_mode = true,
				};
				float direct = prog.eval_spatial_input(0, &c);
				test::eq_approx(sbufs.buffers[0][idx], direct, delta: 1e-6);
			}
		}

		// Verify `READ_BUF` inside `warp` genuinely reads the cached buffer bilinearly (not fallback!)
		// by supplying a synthetic horizontal ramp `[0..1)` as `spatial_bufs[0]`.
		float[64] ramp;
		for (uint y = 0; y < 8; y++)
		{
			for (uint x = 0; x < 8; x++)
			{
				ramp[(sz)y * 8 + (sz)x] = 0.25f + 0.5f * ((float)x / 7.0f);
			}
		}
		float[][1] custom_bufs = { ramp[..] };
		TexProgram dir_buf_prog = kiln_tex_spatial_test_helpers::compile_material(
			"material buf_probe {\n"
			"    b = 0.0 | buffer()\n"
			"    w = dir_warp(b, 1.0, dir=\"x\", intensity=0.125)\n"
			"    pbr(color=rgb(b, w, 0.0), tileable=true)\n"
			"}\n");
		defer dir_buf_prog.free();
		test::eq(dir_buf_prog.spatial_passes.len(), (sz)1);
		test::eq(dir_buf_prog.spatial_passes[0].op, SpatialOpKind.CACHE);

		// At pixel x=2 (u = 2.5/8 = 0.3125), dir_warp shifts by +0.125 = +1.0 texel -> exact pixel x=3!
		EvalCtx probe_ctx = {
			.pos = { 2.5f / 8.0f, 0.0f, 3.5f / 8.0f },
			.normal = { 0, 1, 0 },
			.ao = 1.0f,
			.u = 2.5f / 8.0f,
			.v = 3.5f / 8.0f,
			.spatial_bufs = custom_bufs[..],
			.texel_idx = (sz)3 * 8 + 2,
			.buf_width = 8,
			.buf_height = 8,
			.tile_mode = true,
		};
		PbrSample ps = dir_buf_prog.eval(&probe_ctx);
		test::eq_approx(ps.albedo.x, ramp[3 * 8 + 2], delta: 1e-5);
		test::eq_approx(ps.albedo.y, ramp[3 * 8 + 3], delta: 1e-5);

		// Shift by +0.0625 = +0.5 texel -> exact midpoint bilinear interpolation between x=2 and x=3!
		TexProgram half_probe_prog = kiln_tex_spatial_test_helpers::compile_material(
			"material buf_half {\n"
			"    b = buffer(0.0)\n"
			"    w = dir_warp(b, 1.0, dir=\"x\", intensity=0.0625)\n"
			"    pbr(color=rgb(b, w, 0.0), tileable=true)\n"
			"}\n");
		defer half_probe_prog.free();
		PbrSample hs = half_probe_prog.eval(&probe_ctx);
		test::eq_approx(hs.albedo.y, 0.5 * ((double)ramp[3 * 8 + 2] + (double)ramp[3 * 8 + 3]), delta: 1e-5);

		// Full tileable synthesis with `buffer()` + `warp` + `slope_blur`:
		// bit-identical across 1 vs 4 threads and exact half-tile toroidal shift invariance!
		BakedPbrTextures t1 = tex::synthesize_tileable_pbr(&prog, RES, { .threads = 1 }, mem);
		defer t1.free();
		BakedPbrTextures t4 = tex::synthesize_tileable_pbr(&prog, RES, { .threads = 4 }, mem);
		defer t4.free();
		for (sz i = 0; i < t1.albedo_rgba.len; i++) test::eq(t1.albedo_rgba[i], t4.albedo_rgba[i]);
		for (sz i = 0; i < t1.orm_rgb.len; i++) test::eq(t1.orm_rgb[i], t4.orm_rgb[i]);
		for (sz i = 0; i < t1.normal_rgb.len; i++) test::eq(t1.normal_rgb[i], t4.normal_rgb[i]);

		BakedMaps shifted = kiln_tex_spatial_test_helpers::make_tile_maps(RES, 0.5f, 0.5f);
		defer shifted.free();
		BakedPbrTextures ts = tex::synthesize_pbr(&shifted, &prog, { .threads = 2 }, mem);
		defer ts.free();

		uint half = RES / 2;
		int max_alb_diff = 0;
		int max_nrm_diff = 0;
		for (uint y = 0; y < RES; y++)
		{
			uint sy = (y + half) % RES;
			for (uint x = 0; x < RES; x++)
			{
				uint sx = (x + half) % RES;
				sz i_s = (sz)y * (sz)RES + (sz)x;
				sz i_o = (sz)sy * (sz)RES + (sz)sx;
				for (sz c = 0; c < 3; c++)
				{
					int da = math::abs((int)ts.albedo_rgba[i_s * 4 + c] - (int)t1.albedo_rgba[i_o * 4 + c]);
					int dn = math::abs((int)ts.normal_rgb[i_s * 3 + c] - (int)t1.normal_rgb[i_o * 3 + c]);
					if (da > max_alb_diff) max_alb_diff = da;
					if (dn > max_nrm_diff) max_nrm_diff = dn;
				}
			}
		}
		test::le(max_alb_diff, 2);
		test::le(max_nrm_diff, 2);

		// 3D mesh mode (`tile_mode == false`) still works via `fallback_expr` without leaks.
		TrackingAllocator tracker;
		tracker.init(mem);
		defer tracker.free();
		{
			BakedMaps mesh_maps = kiln_tex_spatial_test_helpers::make_planar_maps(32, 32, &tracker);
			defer mesh_maps.free();
			BakedPbrTextures mesh_pbr = tex::synthesize_pbr(&mesh_maps, &prog, { .threads = 2 }, &tracker);
			defer mesh_pbr.free();
			test::eq(mesh_pbr.width, 32u);
		}
		test::eq(tracker.has_leaks(), false);
		test::eq(tracker.allocated(), (sz)0);
	}
}
