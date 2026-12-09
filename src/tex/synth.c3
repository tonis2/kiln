<*
 Multi-threaded CPU PBR texture synthesizer and PNG map writer.

 Evaluates a compiled `TexProgram` across baked 3D geometry maps, computes tangent-space
 OpenGL normal maps by finite-differencing procedural height along each texel's MikkTSpace
 `(T, B)` frame, packs ORM and HDR-normalized emissive channels, and dilates across UV
 gutters for clean mipmapping.
*>
module kiln::tex;

import std::io::path;
import std::math;
import std::math::vector;
import std::os;
import std::thread;
import image;
import image::png;
import kiln::kmath;

<* Synthesis controls for `synthesize_pbr`. *>
struct SynthOptions
{
	<* Tangent-space bump gradient multiplier (`<= 0` defaults to `1.0`). *>
	float bump_strength;
	<* Gutter dilation passes across uncovered texels (`0` defaults to `8`). *>
	uint gutter_px;
	<* Worker thread count (`0` = auto from `os::num_cpu()`). *>
	uint threads;
}

fn char float_to_u8(float v) @private @inline
{
	float clamped = math::clamp(v, 0.0f, 1.0f);
	return (char)math::clamp(math::floor(clamped * 255.0f + 0.5f), 0.0f, 255.0f);
}

fn Vec3f build_fallback_tangent(Vec3f n) @private @inline
{
	Vec3f up = math::abs(n.y) < 0.99f ? (Vec3f){ 0.0f, 1.0f, 0.0f } : (Vec3f){ 1.0f, 0.0f, 0.0f };
	return kmath::vec3f_safe_norm(up.cross(n));
}

struct SynthWorkerJob @private
{
	BakedMaps* maps;
	TexProgram* prog;
	char[] albedo_rgba;
	char[] orm_rgb;
	char[] normal_rgb;
	Vec3f[] hdr_emissive;
	uint y_start;
	uint y_end;
	float eps;
	float bump_k;
	Vec3f inv_bbox;
	bool has_alpha;
	bool has_emissive;
	float peak_emissive;
}

fn void synth_scanline_range(SynthWorkerJob* job) @private
{
	BakedMaps* maps = job.maps;
	TexProgram* prog = job.prog;
	uint w = maps.width;
	uint h = maps.height;
	float inv_w = 1.0f / (float)w;
	float inv_h = 1.0f / (float)h;
	bool is_proc = prog.is_procedural;

	bool local_alpha = false;
	bool local_emissive = false;
	float local_peak = 0.0f;

	for (uint y = job.y_start; y < job.y_end; y++)
	{
		float v = ((float)y + 0.5f) * inv_h;
		sz row_off = (sz)y * (sz)w;

		for (uint x = 0; x < w; x++)
		{
			sz idx = row_off + (sz)x;
			sz o4 = idx * 4;
			sz o3 = idx * 3;

			if (!maps.valid[idx])
			{
				job.albedo_rgba[o4 + 0] = 0;
				job.albedo_rgba[o4 + 1] = 0;
				job.albedo_rgba[o4 + 2] = 0;
				job.albedo_rgba[o4 + 3] = 255;
				job.orm_rgb[o3 + 0] = 255;
				job.orm_rgb[o3 + 1] = 140;
				job.orm_rgb[o3 + 2] = 0;
				job.normal_rgb[o3 + 0] = 128;
				job.normal_rgb[o3 + 1] = 128;
				job.normal_rgb[o3 + 2] = 255;
				job.hdr_emissive[idx] = { 0, 0, 0 };
				continue;
			}

			Vec3f n = kmath::vec3f_safe_norm(maps.normal[idx]);
			if (n.dot(n) < 0.5f) n = { 0.0f, 1.0f, 0.0f };

			EvalCtx ctx = {
				.pos = maps.position[idx],
				.bbox = maps.bbox_norm[idx],
				.normal = n,
				.ao = math::clamp(maps.ao[idx], 0.0f, 1.0f),
				.edge_wear = math::clamp(maps.edge_wear[idx], 0.0f, 1.0f),
				.cavity = math::clamp(maps.cavity[idx], 0.0f, 1.0f),
				.u = ((float)x + 0.5f) * inv_w,
				.v = v,
			};

			PbrSample center = prog.eval(&ctx);

			// Tangent-space normal via finite-difference height along MikkTSpace (T, B).
			Vec3f tn = { 0.0f, 0.0f, 1.0f };
			if (is_proc)
			{
				Vec4f t4 = maps.tangent[idx];
				Vec3f t_raw = { t4.x, t4.y, t4.z };
				Vec3f t = kmath::vec3f_safe_norm(t_raw - n * n.dot(t_raw));
				if (t.dot(t) < 0.5f) t = build_fallback_tangent(n);
				float sign = t4.w < 0.0f ? -1.0f : 1.0f;
				Vec3f b = kmath::vec3f_safe_norm(n.cross(t) * sign);

				Vec3f dt = t * job.eps;
				EvalCtx ctx_t = ctx;
				ctx_t.pos = ctx.pos + dt;
				ctx_t.bbox = ctx.bbox + dt * job.inv_bbox;
				float h_t = prog.eval(&ctx_t).height;

				Vec3f db = b * job.eps;
				EvalCtx ctx_b = ctx;
				ctx_b.pos = ctx.pos + db;
				ctx_b.bbox = ctx.bbox + db * job.inv_bbox;
				float h_b = prog.eval(&ctx_b).height;

				float dh_t = (h_t - center.height) / job.eps;
				float dh_b = (h_b - center.height) / job.eps;
				float nx = math::clamp(-dh_t * job.bump_k, -4.0f, 4.0f);
				float ny = math::clamp(-dh_b * job.bump_k, -4.0f, 4.0f);
				tn = kmath::vec3f_safe_norm({ nx, ny, 1.0f });
				if (tn.dot(tn) < 0.5f) tn = { 0.0f, 0.0f, 1.0f };
			}

			char alpha_u8 = float_to_u8(center.alpha);
			if (alpha_u8 < 255) local_alpha = true;

			job.albedo_rgba[o4 + 0] = float_to_u8(center.albedo.x);
			job.albedo_rgba[o4 + 1] = float_to_u8(center.albedo.y);
			job.albedo_rgba[o4 + 2] = float_to_u8(center.albedo.z);
			job.albedo_rgba[o4 + 3] = alpha_u8;

			job.orm_rgb[o3 + 0] = float_to_u8(math::clamp(center.ao * ctx.ao, 0.0f, 1.0f));
			job.orm_rgb[o3 + 1] = float_to_u8(math::clamp(center.roughness, 0.02f, 1.0f));
			job.orm_rgb[o3 + 2] = float_to_u8(math::clamp(center.metallic, 0.0f, 1.0f));

			job.normal_rgb[o3 + 0] = float_to_u8(tn.x * 0.5f + 0.5f);
			job.normal_rgb[o3 + 1] = float_to_u8(tn.y * 0.5f + 0.5f);
			job.normal_rgb[o3 + 2] = float_to_u8(tn.z * 0.5f + 0.5f);

			Vec3f hdr = center.emissive * math::max(0.0f, center.emissive_strength);
			job.hdr_emissive[idx] = hdr;
			float c_max = math::max(hdr.x, math::max(hdr.y, hdr.z));
			if (c_max > 1e-4f)
			{
				local_emissive = true;
				if (c_max > local_peak) local_peak = c_max;
				if (center.emissive_strength > local_peak) local_peak = center.emissive_strength;
			}
		}
	}

	job.has_alpha = local_alpha;
	job.has_emissive = local_emissive;
	job.peak_emissive = local_peak;
}

fn int synth_worker_entry(void* raw) @private
{
	@pool_init(mem, 64 * 1024)
	{
		SynthWorkerJob* job = (SynthWorkerJob*)raw;
		synth_scanline_range(job);
	};
	return 0;
}

fn void dilate_pbr_gutters(BakedPbrTextures* tex, bool[] initial_valid, uint passes, Allocator allocator) @private
{
	uint w = tex.width;
	uint h = tex.height;
	sz count = (sz)w * (sz)h;

	bool has_valid = false;
	bool has_invalid = false;
	for (sz i = 0; i < count; i++)
	{
		if (initial_valid[i]) { has_valid = true; } else { has_invalid = true; }
		if (has_valid && has_invalid) break;
	}
	if (!has_valid || !has_invalid || passes == 0) return;

	bool[] filled = alloc::new_array(allocator, bool, count);
	defer alloc::free(allocator, filled);
	filled[..] = initial_valid[:count];

	bool[] newly = alloc::new_array(allocator, bool, count);
	defer alloc::free(allocator, newly);

	char[] tmp_albedo = alloc::new_array(allocator, char, count * 4);
	defer alloc::free(allocator, tmp_albedo);
	char[] tmp_orm = alloc::new_array(allocator, char, count * 3);
	defer alloc::free(allocator, tmp_orm);
	char[] tmp_normal = alloc::new_array(allocator, char, count * 3);
	defer alloc::free(allocator, tmp_normal);
	char[] tmp_emissive;
	if (tex.has_emissive)
	{
		tmp_emissive = alloc::new_array(allocator, char, count * 3);
	}
	defer if (tmp_emissive.len > 0) alloc::free(allocator, tmp_emissive);

	for (uint pass = 0; pass < passes; pass++)
	{
		bool any_filled = false;

		for (uint y = 0; y < h; y++)
		{
			for (uint x = 0; x < w; x++)
			{
				sz idx = (sz)y * (sz)w + (sz)x;
				newly[idx] = false;
				if (filled[idx]) continue;

				uint sum_r = 0;
				uint sum_g = 0;
				uint sum_b = 0;
				uint sum_a = 0;
				uint sum_ao = 0;
				uint sum_ro = 0;
				uint sum_me = 0;
				uint sum_er = 0;
				uint sum_eg = 0;
				uint sum_eb = 0;
				Vec3f sum_n = { 0, 0, 0 };
				uint weight = 0;

				for (int dy = -1; dy <= 1; dy++)
				{
					int ny = (int)y + dy;
					if (ny < 0 || ny >= (int)h) continue;
					for (int dx = -1; dx <= 1; dx++)
					{
						if (dx == 0 && dy == 0) continue;
						int nx = (int)x + dx;
						if (nx < 0 || nx >= (int)w) continue;

						sz n_idx = (sz)ny * (sz)w + (sz)nx;
						if (!filled[n_idx]) continue;

						// Favor 4-connected neighbors over diagonals for crisper chart edges.
						uint cw = (dx == 0 || dy == 0) ? 2 : 1;
						sz n4 = n_idx * 4;
						sz n3 = n_idx * 3;
						sum_r += (uint)tex.albedo_rgba[n4 + 0] * cw;
						sum_g += (uint)tex.albedo_rgba[n4 + 1] * cw;
						sum_b += (uint)tex.albedo_rgba[n4 + 2] * cw;
						sum_a += (uint)tex.albedo_rgba[n4 + 3] * cw;

						sum_ao += (uint)tex.orm_rgb[n3 + 0] * cw;
						sum_ro += (uint)tex.orm_rgb[n3 + 1] * cw;
						sum_me += (uint)tex.orm_rgb[n3 + 2] * cw;

						Vec3f nn = {
							(float)tex.normal_rgb[n3 + 0] / 255.0f * 2.0f - 1.0f,
							(float)tex.normal_rgb[n3 + 1] / 255.0f * 2.0f - 1.0f,
							(float)tex.normal_rgb[n3 + 2] / 255.0f * 2.0f - 1.0f,
						};
						sum_n += nn * (float)cw;

						if (tex.has_emissive)
						{
							sum_er += (uint)tex.emissive_rgb[n3 + 0] * cw;
							sum_eg += (uint)tex.emissive_rgb[n3 + 1] * cw;
							sum_eb += (uint)tex.emissive_rgb[n3 + 2] * cw;
						}
						weight += cw;
					}
				}

				if (weight == 0) continue;

				sz o4 = idx * 4;
				sz o3 = idx * 3;
				uint half_w = weight / 2;
				tmp_albedo[o4 + 0] = (char)((sum_r + half_w) / weight);
				tmp_albedo[o4 + 1] = (char)((sum_g + half_w) / weight);
				tmp_albedo[o4 + 2] = (char)((sum_b + half_w) / weight);
				tmp_albedo[o4 + 3] = (char)((sum_a + half_w) / weight);

				tmp_orm[o3 + 0] = (char)((sum_ao + half_w) / weight);
				tmp_orm[o3 + 1] = (char)((sum_ro + half_w) / weight);
				tmp_orm[o3 + 2] = (char)((sum_me + half_w) / weight);

				Vec3f avg_n = kmath::vec3f_safe_norm(sum_n);
				if (avg_n.dot(avg_n) < 0.5f) avg_n = { 0.0f, 0.0f, 1.0f };
				tmp_normal[o3 + 0] = float_to_u8(avg_n.x * 0.5f + 0.5f);
				tmp_normal[o3 + 1] = float_to_u8(avg_n.y * 0.5f + 0.5f);
				tmp_normal[o3 + 2] = float_to_u8(avg_n.z * 0.5f + 0.5f);

				if (tex.has_emissive)
				{
					tmp_emissive[o3 + 0] = (char)((sum_er + half_w) / weight);
					tmp_emissive[o3 + 1] = (char)((sum_eg + half_w) / weight);
					tmp_emissive[o3 + 2] = (char)((sum_eb + half_w) / weight);
				}

				newly[idx] = true;
				any_filled = true;
			}
		}

		if (!any_filled) break;

		for (sz idx = 0; idx < count; idx++)
		{
			if (!newly[idx]) continue;
			sz o4 = idx * 4;
			sz o3 = idx * 3;
			tex.albedo_rgba[o4 : 4] = tmp_albedo[o4 : 4];
			tex.orm_rgb[o3 : 3] = tmp_orm[o3 : 3];
			tex.normal_rgb[o3 : 3] = tmp_normal[o3 : 3];
			if (tex.has_emissive) tex.emissive_rgb[o3 : 3] = tmp_emissive[o3 : 3];
			filled[idx] = true;
		}
	}
}

<*
 Synthesize 8-bit PBR texture buffers from baked 3D geometry maps and a compiled `TexProgram`.

 Output is bit-identical across any worker thread count.

 @param [&in] maps : "Baked 3D geometry maps"
 @param [&in] prog : "Compiled procedural PBR program"
 @param opts : "Bump strength, gutter dilation passes, and worker thread count"
 @param [&inout] allocator : "Owner allocator for returned pixel buffers"
 @require maps.width > 0 && maps.height > 0 : "Baked maps must have positive dimensions"
 @require maps.valid.len >= (sz)maps.width * (sz)maps.height : "Baked maps buffers incomplete"

 @return "Synthesized texture set. Caller releases with `BakedPbrTextures.free()`"
*>
fn BakedPbrTextures synthesize_pbr(
	BakedMaps* maps,
	TexProgram* prog,
	SynthOptions opts = {},
	Allocator allocator = mem)
{
	uint w = maps.width;
	uint h = maps.height;
	sz count = (sz)w * (sz)h;

	float bump_strength = opts.bump_strength > 0.0f ? opts.bump_strength : 1.0f;
	uint gutter_px = opts.gutter_px > 0 ? opts.gutter_px : 8;

	uint req_threads = opts.threads;
	if (req_threads == 0)
	{
		int cpus = os::num_cpu();
		req_threads = cpus > 0 ? (uint)cpus : 1;
	}
	uint num_workers = math::min(req_threads, h);
	if (num_workers < 1) num_workers = 1;

	Vec3f bs = maps.bbox_size;
	float avg_bbox = (bs.x + bs.y + bs.z) / 3.0f;
	if (avg_bbox <= 1e-6f) avg_bbox = 1.0f;
	float eps = math::max(1e-4f, 0.0018f * avg_bbox);
	float bump_k = bump_strength * (0.08f * avg_bbox);
	Vec3f inv_bbox = {
		bs.x > 1e-6f ? 1.0f / bs.x : 0.0f,
		bs.y > 1e-6f ? 1.0f / bs.y : 0.0f,
		bs.z > 1e-6f ? 1.0f / bs.z : 0.0f,
	};

	BakedPbrTextures out = {
		.allocator = allocator,
		.width = w,
		.height = h,
		.albedo_rgba = alloc::new_array(allocator, char, count * 4),
		.orm_rgb = alloc::new_array(allocator, char, count * 3),
		.normal_rgb = alloc::new_array(allocator, char, count * 3),
	};

	Vec3f[] hdr_emissive = alloc::new_array(allocator, Vec3f, count);
	defer alloc::free(allocator, hdr_emissive);

	SynthWorkerJob[] jobs = alloc::new_array(allocator, SynthWorkerJob, (sz)num_workers);
	defer alloc::free(allocator, jobs);

	for (uint i = 0; i < num_workers; i++)
	{
		jobs[i] = {
			.maps = maps,
			.prog = prog,
			.albedo_rgba = out.albedo_rgba,
			.orm_rgb = out.orm_rgb,
			.normal_rgb = out.normal_rgb,
			.hdr_emissive = hdr_emissive,
			.y_start = (h * i) / num_workers,
			.y_end = (h * (i + 1)) / num_workers,
			.eps = eps,
			.bump_k = bump_k,
			.inv_bbox = inv_bbox,
		};
	}

	if (num_workers == 1)
	{
		synth_scanline_range(&jobs[0]);
	}
	else
	{
		sz spawned_count = (sz)(num_workers - 1);
		Thread[] threads = alloc::new_array(allocator, Thread, spawned_count);
		defer alloc::free(allocator, threads);
		bool[] started = alloc::new_array(allocator, bool, spawned_count);
		defer alloc::free(allocator, started);

		for (uint i = 1; i < num_workers; i++)
		{
			if (try threads[i - 1].create(&synth_worker_entry, &jobs[i]))
			{
				started[i - 1] = true;
			}
			else
			{
				synth_scanline_range(&jobs[i]);
			}
		}

		// Calling thread processes slice 0 while workers run slices 1..N-1.
		synth_scanline_range(&jobs[0]);

		for (sz i = 0; i < spawned_count; i++)
		{
			if (started[i]) (void)threads[i].join();
		}
	}

	// Deterministic reduction over worker slices in fixed order.
	bool has_alpha = false;
	bool has_emissive = false;
	float peak_emissive = 0.0f;
	for (uint i = 0; i < num_workers; i++)
	{
		if (jobs[i].has_alpha) has_alpha = true;
		if (jobs[i].has_emissive) has_emissive = true;
		if (jobs[i].peak_emissive > peak_emissive) peak_emissive = jobs[i].peak_emissive;
	}

	out.has_alpha = has_alpha;
	out.has_emissive = has_emissive;
	if (has_emissive)
	{
		out.emissive_strength = peak_emissive > 1.0f ? peak_emissive : 1.0f;
		float inv_peak = peak_emissive > 1.0f ? (1.0f / peak_emissive) : 1.0f;
		out.emissive_rgb = alloc::new_array(allocator, char, count * 3);
		for (sz idx = 0; idx < count; idx++)
		{
			Vec3f e = hdr_emissive[idx] * inv_peak;
			sz o3 = idx * 3;
			out.emissive_rgb[o3 + 0] = float_to_u8(e.x);
			out.emissive_rgb[o3 + 1] = float_to_u8(e.y);
			out.emissive_rgb[o3 + 2] = float_to_u8(e.z);
		}
	}

	dilate_pbr_gutters(&out, maps.valid, gutter_px, allocator);
	return out;
}

<*
 Write synthesized PBR texture buffers as PNG files into `dir`.

 Writes `<dir>/<prefix>albedo.png`, `orm.png`, `normal.png`, and `emissive.png` (only when
 `tex.has_emissive` is true). Creates `dir` recursively if it does not yet exist.

 @param [&in] tex : "Synthesized texture buffers"
 @param [in] dir : "Output directory path"
 @param [in] prefix : "Optional filename prefix (e.g. `crate_`)"
 @require tex.width > 0 && tex.height > 0 : "Textures must have positive dimensions"
 @require dir.len > 0 : "Output directory cannot be empty"

 @return? path::mkdir!, image::png::save_file!
*>
fn void? write_pbr_maps_dir(BakedPbrTextures* tex, String dir, String prefix = "")
{
	path::mkdir(dir, recursive: true)!;

	String clean_dir = dir;
	while (clean_dir.len > 1 && (clean_dir[clean_dir.len - 1] == '/' || clean_dir[clean_dir.len - 1] == '\\'))
	{
		clean_dir = clean_dir[:clean_dir.len - 1];
	}

	@pool()
	{
		Image albedo_img = {
			.width = tex.width,
			.height = tex.height,
			.bit_depth = 8,
			.format = RGBA,
			.pixels = tex.albedo_rgba,
		};
		image::png::save_file(&albedo_img, string::tformat("%s/%s%s", clean_dir, prefix, "albedo.png"))!;

		Image orm_img = {
			.width = tex.width,
			.height = tex.height,
			.bit_depth = 8,
			.format = RGB,
			.pixels = tex.orm_rgb,
		};
		image::png::save_file(&orm_img, string::tformat("%s/%s%s", clean_dir, prefix, "orm.png"))!;

		Image normal_img = {
			.width = tex.width,
			.height = tex.height,
			.bit_depth = 8,
			.format = RGB,
			.pixels = tex.normal_rgb,
		};
		image::png::save_file(&normal_img, string::tformat("%s/%s%s", clean_dir, prefix, "normal.png"))!;

		if (tex.has_emissive && tex.emissive_rgb.len >= (sz)tex.width * (sz)tex.height * 3)
		{
			Image emissive_img = {
				.width = tex.width,
				.height = tex.height,
				.bit_depth = 8,
				.format = RGB,
				.pixels = tex.emissive_rgb,
			};
			image::png::save_file(&emissive_img, string::tformat("%s/%s%s", clean_dir, prefix, "emissive.png"))!;
		}
	};
}
