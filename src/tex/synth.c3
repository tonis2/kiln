<*
 Multi-threaded CPU PBR texture synthesizer and PNG map writer.

 Evaluates a compiled `TexProgram` across baked 3D geometry maps: optional 2D spatial filter
 passes (`blur`, `sharpen`, `height_curv`, `height_ao`, `bevel_map`) run first in topological
 order, followed by two deterministic multi-threaded passes: Pass 1 evaluates surface channels
 and captures scalar micro-height; Pass 2 synthesizes texel-sharp OpenGL tangent-space normal
 maps via 2x2 UV-Jacobian Scharr differentiation on continuous interiors with centered 3D
 finite differences at UV island boundaries and seams, then packs ORM/emissive and dilates
 across UV gutters.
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
	<* Linear-space crevice AO grounding folded into albedo (`[0, 1]`, default `0.0`). *>
	float ao_in_albedo;
}

fn char float_to_u8(float v) @private @inline
{
	float clamped = math::clamp(v, 0.0f, 1.0f);
	return (char)math::clamp(math::floor(clamped * 255.0f + 0.5f), 0.0f, 255.0f);
}

fn uint mix_u32(uint h) @private @inline
{
	h ^= h >> 16;
	h *= 0x7feb352du;
	h ^= h >> 15;
	h *= 0x846ca68bu;
	h ^= h >> 16;
	return h;
}

// Deterministic zero-mean triangular-PDF (±1 LSB) dithering breaks 8-bit gradient banding
// while staying bit-identical across worker thread splits and preserving exact 0 / 255 endpoints.
fn char float_to_u8_dither(float v, uint x, uint y, uint salt) @private @inline
{
	float clamped = math::clamp(v, 0.0f, 1.0f);
	if (clamped <= 1e-4f) return 0;
	if (clamped >= 1.0f - 1e-4f) return 255;
	uint base = (x * 0x9e3779b1u) ^ (y * 0x85ebca77u) ^ (salt * 0xc2b2ae3du);
	uint h1 = mix_u32(base ^ 0x27d4eb2fu);
	uint h2 = mix_u32(base ^ 0x165667b1u);
	const float INV24 = 1.0f / 16777215.0f;
	float u1 = (float)(h1 >> 8) * INV24;
	float u2 = (float)(h2 >> 8) * INV24;
	float dither = (u1 - u2) * (0.95f / 255.0f);
	return (char)math::clamp(math::floor((clamped + dither) * 255.0f + 0.5f), 0.0f, 255.0f);
}

fn Vec3f combine_normals_rnm(Vec3f base, Vec3f detail) @private @inline
{
	Vec3f t = { base.x, base.y, base.z + 1.0f };
	Vec3f u = { -detail.x, -detail.y, detail.z };
	Vec3f r = t * t.dot(u) - u * t.z;
	Vec3f rn = kmath::vec3f_safe_norm(r);
	if (rn.dot(rn) < 0.5f) return base;
	// Steep macro + detail tilts can rotate past the tangent horizon; keep normals outward-facing.
	if (rn.z < 0.05f)
	{
		rn = kmath::vec3f_safe_norm({ rn.x, rn.y, 0.05f });
		if (rn.dot(rn) < 0.5f) return base;
	}
	return rn;
}

fn Vec3f build_fallback_tangent(Vec3f n) @private @inline
{
	Vec3f up = math::abs(n.y) < 0.99f ? (Vec3f){ 0.0f, 1.0f, 0.0f } : (Vec3f){ 1.0f, 0.0f, 0.0f };
	return kmath::vec3f_safe_norm(up.cross(n));
}

enum SynthPass : char @private
{
	SURFACE,
	NORMALS,
}

struct SynthWorkerJob @private
{
	BakedMaps* maps;
	TexProgram* prog;
	TexProgram*[] atlas_progs;
	float[][] spatial_bufs;
	float[][][] atlas_spatial;
	char[] albedo_rgba;
	char[] orm_rgb;
	char[] normal_rgb;
	char[] sheen_rgba;
	char[] clearcoat_rgb;
	char[] clearcoat_normal_rgb;
	char[] anisotropy_rgb;
	char[] specular_rgba;
	Vec3f[] hdr_emissive;
	float[] height_buf;
	float[] detail_buf;
	float[] norm_str_buf;
	Vec3f[] map_normal_buf;
	Vec3f[] transfer_normals;
	float[] cc_bump_buf;
	float[] trans_buf;
	float[] thick_buf;
	SynthPass pass;
	uint y_start;
	uint y_end;
	float texel_m;
	float eps_3d;
	float normal_scale;
	float ao_in_albedo;
	Vec3f inv_bbox;
	bool has_alpha;
	bool has_emissive;
	float peak_emissive;
	bool has_valid;
	bool has_sheen;
	Vec3f sheen_col_min;
	Vec3f sheen_col_max;
	float sheen_rough_min;
	float sheen_rough_max;
	bool has_clearcoat;
	float cc_min;
	float cc_max;
	float cc_rough_min;
	float cc_rough_max;
	float cc_bump_min;
	float cc_bump_max;
	bool has_cc_normal_detail;
	bool has_anisotropy;
	float aniso_min;
	float aniso_max;
	float aniso_cos_min;
	float aniso_cos_max;
	float aniso_sin_min;
	float aniso_sin_max;
	bool spec_non_default;
	float spec_f_min;
	float spec_f_max;
	Vec3f spec_c_min;
	Vec3f spec_c_max;
	float trans_min;
	float trans_max;
	float thick_min;
	float thick_max;
}

fn TexProgram* SynthWorkerJob.prog_for(&self, sz idx) @inline
{
	if (self.atlas_progs.len > 0 && idx < self.maps.mat_id.len)
	{
		uint mid = self.maps.mat_id[idx];
		if ((sz)mid < self.atlas_progs.len && self.atlas_progs[mid] != null) return self.atlas_progs[mid];
	}
	return self.prog;
}

fn float[][] SynthWorkerJob.spatial_for(&self, sz idx) @inline
{
	if (self.atlas_spatial.len > 0 && idx < self.maps.mat_id.len)
	{
		uint mid = self.maps.mat_id[idx];
		if ((sz)mid < self.atlas_spatial.len) return self.atlas_spatial[mid];
	}
	return self.spatial_bufs;
}

fn EvalCtx build_eval_ctx(
	BakedMaps* maps,
	sz idx,
	sz count,
	float u,
	float v,
	Vec3f n,
	float[][] spatial_bufs = {}) @private @inline
{
	float curv = maps.curvature.len >= count ? math::clamp(maps.curvature[idx], -1.0f, 1.0f) : 0.0f;
	Vec3f bn = maps.bent_normal.len >= count ? kmath::vec3f_safe_norm(maps.bent_normal[idx]) : n;
	if (bn.dot(bn) < 0.5f) bn = n;
	float thick = maps.thickness.len >= count ? math::clamp(maps.thickness[idx], 0.0f, 1.0f) : 1.0f;
	float cao = maps.contact_ao.len >= count ? math::clamp(maps.contact_ao[idx], 0.0f, 1.0f) : math::clamp(maps.ao[idx], 0.0f, 1.0f);
	return {
		.pos = maps.position[idx],
		.bbox = maps.bbox_norm[idx],
		.normal = n,
		.bent_normal = bn,
		.ao = math::clamp(maps.ao[idx], 0.0f, 1.0f),
		.contact_ao = cao,
		.edge_wear = math::clamp(maps.edge_wear[idx], 0.0f, 1.0f),
		.cavity = math::clamp(maps.cavity[idx], 0.0f, 1.0f),
		.curvature = curv,
		.thickness = thick,
		.u = u,
		.v = v,
		.time = maps.time,
		.spatial_bufs = spatial_bufs,
		.texel_idx = idx,
		.buf_width = spatial_bufs.len > 0 ? maps.width : 0u,
		.buf_height = spatial_bufs.len > 0 ? maps.height : 0u,
		.tile_mode = maps.tile_mode,
	};
}

fn Vec3f gradient_to_tangent_normal(float dh_dt, float dh_db, float normal_scale) @private @inline
{
	float nx = math::clamp(-dh_dt * normal_scale, -4.0f, 4.0f);
	float ny = math::clamp(-dh_db * normal_scale, -4.0f, 4.0f);
	Vec3f tn = kmath::vec3f_safe_norm({ nx, ny, 1.0f });
	if (tn.dot(tn) < 0.5f) return { 0.0f, 0.0f, 1.0f };
	return tn;
}

fn bool texel_continuous(
	BakedMaps* maps,
	sz nb_idx,
	Vec3f pos_c,
	Vec3f n_c,
	float min_dist_sq,
	float max_dist_sq) @private @inline
{
	if (!maps.valid[nb_idx]) return false;
	Vec3f dp = maps.position[nb_idx] - pos_c;
	float d2 = dp.dot(dp);
	if (d2 < min_dist_sq || d2 > max_dist_sq) return false;
	Vec3f nb_n = kmath::vec3f_safe_norm(maps.normal[nb_idx]);
	return nb_n.dot(n_c) > 0.75f;
}

fn bool texel_continuous_mat(
	BakedMaps* maps,
	sz nb_idx,
	Vec3f pos_c,
	Vec3f n_c,
	float min_dist_sq,
	float max_dist_sq,
	bool check_mat,
	uint center_mat) @private @inline
{
	if (check_mat && nb_idx < maps.mat_id.len && maps.mat_id[nb_idx] != center_mat) return false;
	return texel_continuous(maps, nb_idx, pos_c, n_c, min_dist_sq, max_dist_sq);
}

fn Vec2f apply_prog_uv_transform(Vec2f uv, TexProgram* prog) @private @inline
{
	Vec2f sc = (prog.uv_scale.x != 0.0f || prog.uv_scale.y != 0.0f) ? prog.uv_scale : (Vec2f){ 1.0f, 1.0f };
	float su = uv.x * sc.x;
	float sv = uv.y * sc.y;
	if (prog.uv_rot != 0.0f)
	{
		float c = math::cos(prog.uv_rot);
		float s = math::sin(prog.uv_rot);
		return { su * c + sv * s + prog.uv_offset.x, -su * s + sv * c + prog.uv_offset.y };
	}
	return { su + prog.uv_offset.x, sv + prog.uv_offset.y };
}

fn Vec3f reproject_tangent_normal(
	Vec3f n_src,
	Vec3f surf_n,
	Vec4f src_t4,
	Vec4f dst_t4,
	float uv_rot) @private @inline
{
	Vec3f rn = n_src;
	if (uv_rot != 0.0f)
	{
		float c = math::cos(uv_rot);
		float s = math::sin(uv_rot);
		// Inverse-rotate the sampled tangent XY to align back with unrotated source UV axes.
		rn = { n_src.x * c - n_src.y * s, n_src.x * s + n_src.y * c, n_src.z };
	}

	Vec3f st_raw = { src_t4.x, src_t4.y, src_t4.z };
	Vec3f st = kmath::vec3f_safe_norm(st_raw - surf_n * surf_n.dot(st_raw));
	if (st.dot(st) < 0.5f) st = build_fallback_tangent(surf_n);
	float s_sign = src_t4.w < 0.0f ? -1.0f : 1.0f;
	Vec3f sb = kmath::vec3f_safe_norm(surf_n.cross(st) * s_sign);

	Vec3f dt_raw = { dst_t4.x, dst_t4.y, dst_t4.z };
	Vec3f dt = kmath::vec3f_safe_norm(dt_raw - surf_n * surf_n.dot(dt_raw));
	if (dt.dot(dt) < 0.5f) dt = build_fallback_tangent(surf_n);
	float d_sign = dst_t4.w < 0.0f ? -1.0f : 1.0f;
	Vec3f db = kmath::vec3f_safe_norm(surf_n.cross(dt) * d_sign);

	Vec3f n_world = kmath::vec3f_safe_norm(st * rn.x + sb * rn.y + surf_n * rn.z);
	if (n_world.dot(n_world) < 0.5f) return { 0.0f, 0.0f, 1.0f };

	Vec3f out = { n_world.dot(dt), n_world.dot(db), math::max(0.05f, n_world.dot(surf_n)) };
	out = kmath::vec3f_safe_norm(out);
	if (out.dot(out) < 0.5f) return { 0.0f, 0.0f, 1.0f };
	return out;
}

fn void synth_surface_range(SynthWorkerJob* job) @private
{
	BakedMaps* maps = job.maps;
	uint w = maps.width;
	uint h = maps.height;
	sz count = (sz)w * (sz)h;
	float inv_w = 1.0f / (float)w;
	float inv_h = 1.0f / (float)h;
	bool is_proc = job.height_buf.len > 0;

	bool local_alpha = false;
	bool local_emissive = false;
	float local_peak = 0.0f;
	bool local_has_valid = false;
	bool local_has_sheen = false;
	Vec3f local_sc_min = { 0, 0, 0 };
	Vec3f local_sc_max = { 0, 0, 0 };
	float local_sr_min = 0.0f;
	float local_sr_max = 0.0f;
	bool local_has_cc = false;
	float local_cc_min = 0.0f;
	float local_cc_max = 0.0f;
	float local_ccr_min = 0.0f;
	float local_ccr_max = 0.0f;
	float local_ccb_min = 0.0f;
	float local_ccb_max = 0.0f;
	bool local_has_aniso = false;
	float local_aniso_min = 0.0f;
	float local_aniso_max = 0.0f;
	float local_aniso_cos_min = 1.0f;
	float local_aniso_cos_max = 1.0f;
	float local_aniso_sin_min = 0.0f;
	float local_aniso_sin_max = 0.0f;
	bool local_spec_non_default = false;
	float local_spec_f_min = 1.0f;
	float local_spec_f_max = 1.0f;
	Vec3f local_spec_c_min = { 1, 1, 1 };
	Vec3f local_spec_c_max = { 1, 1, 1 };
	float local_trans_min = 0.0f;
	float local_trans_max = 0.0f;
	float local_thick_min = 0.0f;
	float local_thick_max = 0.0f;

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
				if (is_proc) job.height_buf[idx] = 0.0f;
				if (job.detail_buf.len > 0) job.detail_buf[idx] = 0.0f;
				if (job.norm_str_buf.len > 0) job.norm_str_buf[idx] = 1.0f;
				if (job.map_normal_buf.len > 0) job.map_normal_buf[idx] = { 0.0f, 0.0f, 1.0f };
				if (job.sheen_rgba.len > 0)
				{
					job.sheen_rgba[o4 + 0] = 0;
					job.sheen_rgba[o4 + 1] = 0;
					job.sheen_rgba[o4 + 2] = 0;
					job.sheen_rgba[o4 + 3] = 0;
				}
				if (job.clearcoat_rgb.len > 0)
				{
					job.clearcoat_rgb[o3 + 0] = 0;
					job.clearcoat_rgb[o3 + 1] = 0;
					job.clearcoat_rgb[o3 + 2] = 0;
				}
				if (job.cc_bump_buf.len > 0) job.cc_bump_buf[idx] = 0.0f;
				if (job.anisotropy_rgb.len > 0)
				{
					job.anisotropy_rgb[o3 + 0] = 255;
					job.anisotropy_rgb[o3 + 1] = 128;
					job.anisotropy_rgb[o3 + 2] = 0;
				}
				if (job.specular_rgba.len > 0)
				{
					job.specular_rgba[o4 + 0] = 255;
					job.specular_rgba[o4 + 1] = 255;
					job.specular_rgba[o4 + 2] = 255;
					job.specular_rgba[o4 + 3] = 255;
				}
				if (job.trans_buf.len > 0) job.trans_buf[idx] = 0.0f;
				if (job.thick_buf.len > 0) job.thick_buf[idx] = 0.0f;
				continue;
			}

			Vec3f n = kmath::vec3f_safe_norm(maps.normal[idx]);
			if (n.dot(n) < 0.5f) n = { 0.0f, 1.0f, 0.0f };

			TexProgram* prog = job.prog_for(idx);
			float sample_u = ((float)x + 0.5f) * inv_w;
			float sample_v = v;
			if (maps.src_uv.len >= count && prog.uses_uv_images)
			{
				Vec2f tuv = apply_prog_uv_transform(maps.src_uv[idx], prog);
				sample_u = tuv.x;
				sample_v = tuv.y;
			}
			EvalCtx ctx = build_eval_ctx(maps, idx, count, sample_u, sample_v, n, job.spatial_for(idx));
			PbrSample center = prog.eval(&ctx);

			char alpha_u8 = float_to_u8(center.alpha);
			if (alpha_u8 < 255) local_alpha = true;

			Vec3f alb = center.albedo;
			if (job.ao_in_albedo > 1e-5f)
			{
				// Only darken dielectric albedo so pure metallic F0 reflectance is never muddied.
				float dielectric = 1.0f - math::clamp(center.metallic, 0.0f, 1.0f);
				if (dielectric > 1e-5f)
				{
					float tight = math::clamp(center.ao * ctx.contact_ao, 0.0f, 1.0f);
					float broad = math::clamp(center.ao * ctx.ao, 0.0f, 1.0f);
					float eff_ao = tight * 0.72f + broad * 0.28f;
					float mul = kmath::lerp_f(1.0f, eff_ao, job.ao_in_albedo * dielectric);
					alb = {
						kmath::linear_to_srgb(kmath::srgb_to_linear(alb.x) * mul),
						kmath::linear_to_srgb(kmath::srgb_to_linear(alb.y) * mul),
						kmath::linear_to_srgb(kmath::srgb_to_linear(alb.z) * mul),
					};
				}
			}

			job.albedo_rgba[o4 + 0] = float_to_u8_dither(alb.x, x, y, 1u);
			job.albedo_rgba[o4 + 1] = float_to_u8_dither(alb.y, x, y, 2u);
			job.albedo_rgba[o4 + 2] = float_to_u8_dither(alb.z, x, y, 3u);
			job.albedo_rgba[o4 + 3] = alpha_u8;

			job.orm_rgb[o3 + 0] = float_to_u8_dither(math::clamp(center.ao * ctx.ao, 0.0f, 1.0f), x, y, 4u);
			job.orm_rgb[o3 + 1] = float_to_u8_dither(math::clamp(center.roughness, 0.02f, 1.0f), x, y, 5u);
			job.orm_rgb[o3 + 2] = float_to_u8_dither(math::clamp(center.metallic, 0.0f, 1.0f), x, y, 6u);

			if (is_proc)
			{
				job.height_buf[idx] = center.height;
				if (job.detail_buf.len > 0) job.detail_buf[idx] = center.detail_bump;
				if (job.norm_str_buf.len > 0) job.norm_str_buf[idx] = math::clamp(center.normal_strength, 0.0f, 8.0f);
			}
			else if (job.map_normal_buf.len == 0 && job.transfer_normals.len == 0)
			{
				job.normal_rgb[o3 + 0] = 128;
				job.normal_rgb[o3 + 1] = 128;
				job.normal_rgb[o3 + 2] = 255;
			}
			if (job.map_normal_buf.len > 0)
			{
				if (center.has_tangent_normal)
				{
					float ns = math::clamp(center.normal_strength, 0.0f, 8.0f);
					Vec3f mn = kmath::vec3f_safe_norm({
						center.tangent_normal.x * ns,
						center.tangent_normal.y * ns,
						math::max(0.05f, center.tangent_normal.z),
					});
					if (mn.dot(mn) < 0.5f) mn = { 0.0f, 0.0f, 1.0f };
					if (maps.src_tangent.len >= count && prog.uses_uv_images)
					{
						mn = reproject_tangent_normal(mn, n, maps.src_tangent[idx], maps.tangent[idx], prog.uv_rot);
					}
					job.map_normal_buf[idx] = mn;
				}
				else
				{
					job.map_normal_buf[idx] = { 0.0f, 0.0f, 1.0f };
				}
			}

			Vec3f hdr = center.emissive * math::max(0.0f, center.emissive_strength);
			job.hdr_emissive[idx] = hdr;
			float c_max = math::max(hdr.x, math::max(hdr.y, hdr.z));
			if (c_max > 1e-4f)
			{
				local_emissive = true;
				if (c_max > local_peak) local_peak = c_max;
				if (center.emissive_strength > local_peak) local_peak = center.emissive_strength;
			}

			if (job.sheen_rgba.len > 0)
			{
				Vec3f sc = clamp_rgb(center.sheen_color);
				float sr = math::clamp(center.sheen_roughness, 0.0f, 1.0f);
				job.sheen_rgba[o4 + 0] = float_to_u8_dither(sc.x, x, y, 10u);
				job.sheen_rgba[o4 + 1] = float_to_u8_dither(sc.y, x, y, 11u);
				job.sheen_rgba[o4 + 2] = float_to_u8_dither(sc.z, x, y, 12u);
				job.sheen_rgba[o4 + 3] = float_to_u8_dither(sr, x, y, 13u);
				if (math::max(sc.x, math::max(sc.y, sc.z)) > 1e-4f) local_has_sheen = true;
				if (!local_has_valid)
				{
					local_sc_min = sc;
					local_sc_max = sc;
					local_sr_min = sr;
					local_sr_max = sr;
				}
				else
				{
					local_sc_min = {
						math::min(local_sc_min.x, sc.x),
						math::min(local_sc_min.y, sc.y),
						math::min(local_sc_min.z, sc.z),
					};
					local_sc_max = {
						math::max(local_sc_max.x, sc.x),
						math::max(local_sc_max.y, sc.y),
						math::max(local_sc_max.z, sc.z),
					};
					local_sr_min = math::min(local_sr_min, sr);
					local_sr_max = math::max(local_sr_max, sr);
				}
			}

			if (job.clearcoat_rgb.len > 0)
			{
				float cc = math::clamp(center.clearcoat, 0.0f, 1.0f);
				float ccr = math::clamp(center.clearcoat_roughness, 0.0f, 1.0f);
				job.clearcoat_rgb[o3 + 0] = float_to_u8_dither(cc, x, y, 14u);
				job.clearcoat_rgb[o3 + 1] = float_to_u8_dither(ccr, x, y, 15u);
				job.clearcoat_rgb[o3 + 2] = 0;
				if (cc > 1e-4f) local_has_cc = true;
				if (!local_has_valid)
				{
					local_cc_min = cc;
					local_cc_max = cc;
					local_ccr_min = ccr;
					local_ccr_max = ccr;
				}
				else
				{
					local_cc_min = math::min(local_cc_min, cc);
					local_cc_max = math::max(local_cc_max, cc);
					local_ccr_min = math::min(local_ccr_min, ccr);
					local_ccr_max = math::max(local_ccr_max, ccr);
				}
			}

			if (job.cc_bump_buf.len > 0)
			{
				float ccb = math::is_finite(center.clearcoat_bump) ? center.clearcoat_bump : 0.0f;
				job.cc_bump_buf[idx] = ccb;
				if (!local_has_valid)
				{
					local_ccb_min = ccb;
					local_ccb_max = ccb;
				}
				else
				{
					local_ccb_min = math::min(local_ccb_min, ccb);
					local_ccb_max = math::max(local_ccb_max, ccb);
				}
			}

			if (job.anisotropy_rgb.len > 0)
			{
				float an = math::clamp(center.anisotropy, 0.0f, 1.0f);
				float a_rot = math::is_finite(center.anisotropy_rotation) ? center.anisotropy_rotation : 0.0f;
				float c_rot = math::cos(a_rot);
				float s_rot = math::sin(a_rot);
				job.anisotropy_rgb[o3 + 0] = math::abs(c_rot) < 1e-5f
					? 128
					: float_to_u8_dither(c_rot * 0.5f + 0.5f, x, y, 19u);
				job.anisotropy_rgb[o3 + 1] = math::abs(s_rot) < 1e-5f
					? 128
					: float_to_u8_dither(s_rot * 0.5f + 0.5f, x, y, 20u);
				job.anisotropy_rgb[o3 + 2] = float_to_u8_dither(an, x, y, 21u);
				if (an > 1e-4f) local_has_aniso = true;
				if (!local_has_valid)
				{
					local_aniso_min = an;
					local_aniso_max = an;
					local_aniso_cos_min = c_rot;
					local_aniso_cos_max = c_rot;
					local_aniso_sin_min = s_rot;
					local_aniso_sin_max = s_rot;
				}
				else
				{
					local_aniso_min = math::min(local_aniso_min, an);
					local_aniso_max = math::max(local_aniso_max, an);
					local_aniso_cos_min = math::min(local_aniso_cos_min, c_rot);
					local_aniso_cos_max = math::max(local_aniso_cos_max, c_rot);
					local_aniso_sin_min = math::min(local_aniso_sin_min, s_rot);
					local_aniso_sin_max = math::max(local_aniso_sin_max, s_rot);
				}
			}

			if (job.specular_rgba.len > 0)
			{
				float sf = center.has_specular ? math::clamp(center.specular, 0.0f, 1.0f) : 1.0f;
				Vec3f spc = center.has_specular ? clamp_rgb(center.specular_color) : (Vec3f){ 1.0f, 1.0f, 1.0f };
				job.specular_rgba[o4 + 0] = float_to_u8_dither(spc.x, x, y, 22u);
				job.specular_rgba[o4 + 1] = float_to_u8_dither(spc.y, x, y, 23u);
				job.specular_rgba[o4 + 2] = float_to_u8_dither(spc.z, x, y, 24u);
				job.specular_rgba[o4 + 3] = float_to_u8_dither(sf, x, y, 25u);
				if (math::abs(sf - 1.0f) > 1e-4f
					|| math::abs(spc.x - 1.0f) > 1e-4f
					|| math::abs(spc.y - 1.0f) > 1e-4f
					|| math::abs(spc.z - 1.0f) > 1e-4f)
				{
					local_spec_non_default = true;
				}
				if (!local_has_valid)
				{
					local_spec_f_min = sf;
					local_spec_f_max = sf;
					local_spec_c_min = spc;
					local_spec_c_max = spc;
				}
				else
				{
					local_spec_f_min = math::min(local_spec_f_min, sf);
					local_spec_f_max = math::max(local_spec_f_max, sf);
					local_spec_c_min = {
						math::min(local_spec_c_min.x, spc.x),
						math::min(local_spec_c_min.y, spc.y),
						math::min(local_spec_c_min.z, spc.z),
					};
					local_spec_c_max = {
						math::max(local_spec_c_max.x, spc.x),
						math::max(local_spec_c_max.y, spc.y),
						math::max(local_spec_c_max.z, spc.z),
					};
				}
			}

			if (job.trans_buf.len > 0)
			{
				float tr = math::clamp(center.transmission, 0.0f, 1.0f);
				job.trans_buf[idx] = tr;
				if (!local_has_valid)
				{
					local_trans_min = tr;
					local_trans_max = tr;
				}
				else
				{
					local_trans_min = math::min(local_trans_min, tr);
					local_trans_max = math::max(local_trans_max, tr);
				}
			}

			if (job.thick_buf.len > 0)
			{
				float th = math::is_finite(center.thickness) ? math::max(0.0f, center.thickness) : 0.0f;
				job.thick_buf[idx] = th;
				if (!local_has_valid)
				{
					local_thick_min = th;
					local_thick_max = th;
				}
				else
				{
					local_thick_min = math::min(local_thick_min, th);
					local_thick_max = math::max(local_thick_max, th);
				}
			}

			local_has_valid = true;
		}
	}

	job.has_alpha = local_alpha;
	job.has_emissive = local_emissive;
	job.peak_emissive = local_peak;
	job.has_valid = local_has_valid;
	job.has_sheen = local_has_sheen;
	job.sheen_col_min = local_sc_min;
	job.sheen_col_max = local_sc_max;
	job.sheen_rough_min = local_sr_min;
	job.sheen_rough_max = local_sr_max;
	job.has_clearcoat = local_has_cc;
	job.cc_min = local_cc_min;
	job.cc_max = local_cc_max;
	job.cc_rough_min = local_ccr_min;
	job.cc_rough_max = local_ccr_max;
	job.cc_bump_min = local_ccb_min;
	job.cc_bump_max = local_ccb_max;
	job.has_anisotropy = local_has_aniso;
	job.aniso_min = local_aniso_min;
	job.aniso_max = local_aniso_max;
	job.aniso_cos_min = local_aniso_cos_min;
	job.aniso_cos_max = local_aniso_cos_max;
	job.aniso_sin_min = local_aniso_sin_min;
	job.aniso_sin_max = local_aniso_sin_max;
	job.spec_non_default = local_spec_non_default;
	job.spec_f_min = local_spec_f_min;
	job.spec_f_max = local_spec_f_max;
	job.spec_c_min = local_spec_c_min;
	job.spec_c_max = local_spec_c_max;
	job.trans_min = local_trans_min;
	job.trans_max = local_trans_max;
	job.thick_min = local_thick_min;
	job.thick_max = local_thick_max;
}

fn Vec3f sample_buf_normal_interior(
	float[] buf,
	sz i_l,
	sz i_r,
	sz i_u,
	sz i_d,
	bool use_scharr,
	sz i_ul,
	sz i_ur,
	sz i_dl,
	sz i_dr,
	float a,
	float bv,
	float c,
	float d,
	float inv_det,
	float scale) @private @inline
{
	float h_l = buf[i_l];
	float h_r = buf[i_r];
	float h_u = buf[i_u];
	float h_d = buf[i_d];

	float dh_du;
	float dh_dv;
	if (use_scharr)
	{
		float h_ul = buf[i_ul];
		float h_ur = buf[i_ur];
		float h_dl = buf[i_dl];
		float h_dr = buf[i_dr];
		dh_du = (3.0f * (h_ur - h_ul) + 10.0f * (h_r - h_l) + 3.0f * (h_dr - h_dl)) * (1.0f / 32.0f);
		dh_dv = (3.0f * (h_dl - h_ul) + 10.0f * (h_d - h_u) + 3.0f * (h_dr - h_ur)) * (1.0f / 32.0f);
	}
	else
	{
		dh_du = (h_r - h_l) * 0.5f;
		dh_dv = (h_d - h_u) * 0.5f;
	}

	float dh_dt = ( d * dh_du - bv * dh_dv) * inv_det;
	float dh_db = (-c * dh_du +  a * dh_dv) * inv_det;
	return gradient_to_tangent_normal(dh_dt, dh_db, scale);
}

fn Vec3f sample_buf_normal_tile_scharr(
	float[] buf,
	uint x,
	uint y,
	uint w,
	uint h,
	float inv_texel_m,
	float scale) @private @inline
{
	uint xl = (x + w - 1) % w;
	uint xr = (x + 1) % w;
	uint yu = (y + h - 1) % h;
	uint yd = (y + 1) % h;

	sz r_u = (sz)yu * (sz)w;
	sz r_c = (sz)y * (sz)w;
	sz r_d = (sz)yd * (sz)w;

	float h_ul = buf[r_u + (sz)xl];
	float h_u  = buf[r_u + (sz)x];
	float h_ur = buf[r_u + (sz)xr];
	float h_l  = buf[r_c + (sz)xl];
	float h_r  = buf[r_c + (sz)xr];
	float h_dl = buf[r_d + (sz)xl];
	float h_d  = buf[r_d + (sz)x];
	float h_dr = buf[r_d + (sz)xr];

	float dh_du = (3.0f * (h_ur - h_ul) + 10.0f * (h_r - h_l) + 3.0f * (h_dr - h_dl)) * (1.0f / 32.0f);
	float dh_dv = (3.0f * (h_dl - h_ul) + 10.0f * (h_d - h_u) + 3.0f * (h_dr - h_ur)) * (1.0f / 32.0f);

	// OpenGL tangent-space: +T runs right (+u) and +B runs up (-v).
	float dh_dt = dh_du * inv_texel_m;
	float dh_db = -dh_dv * inv_texel_m;
	return gradient_to_tangent_normal(dh_dt, dh_db, scale);
}

fn void synth_texel_normals(
	SynthWorkerJob* job,
	uint x,
	uint y,
	sz idx,
	sz count,
	float u,
	float v,
	float min_dist_sq,
	float max_dist_sq,
	float max_diag_sq,
	float min_det,
	float inv_2eps,
	Vec3f* out_base,
	Vec3f* out_cc) @private
{
	Vec3f transfer_n = job.transfer_normals.len > idx ? job.transfer_normals[idx] : (Vec3f){ 0.0f, 0.0f, 1.0f };
	bool has_tx_n = job.transfer_normals.len > idx
		&& (math::abs(transfer_n.x) > 1e-5f || math::abs(transfer_n.y) > 1e-5f || transfer_n.z < 0.99999f);
	Vec3f map_n = job.map_normal_buf.len > idx ? job.map_normal_buf[idx] : (Vec3f){ 0.0f, 0.0f, 1.0f };
	bool has_map_n = job.map_normal_buf.len > idx
		&& (math::abs(map_n.x) > 1e-5f || math::abs(map_n.y) > 1e-5f || map_n.z < 0.99999f);
	Vec3f base_map_n = has_tx_n
		? (has_map_n ? combine_normals_rnm(transfer_n, map_n) : transfer_n)
		: map_n;
	bool has_base_n = has_tx_n || has_map_n;
	*out_base = base_map_n;
	*out_cc = { 0.0f, 0.0f, 1.0f };

	float local_scale = job.normal_scale * (job.norm_str_buf.len > 0 ? job.norm_str_buf[idx] : 1.0f);
	bool do_base = job.height_buf.len > 0 && local_scale > 1e-6f;
	bool do_cc = job.clearcoat_normal_rgb.len > 0 && job.normal_scale > 1e-6f;
	if (!do_base && !do_cc) return;

	BakedMaps* maps = job.maps;
	uint w = maps.width;
	uint h = maps.height;
	bool has_detail = job.detail_buf.len > 0;

	if (maps.tile_mode)
	{
		float inv_texel_m = 1.0f / job.texel_m;
		if (do_base)
		{
			Vec3f n_macro = sample_buf_normal_tile_scharr(job.height_buf, x, y, w, h, inv_texel_m, local_scale);
			Vec3f n_proc = n_macro;
			if (has_detail)
			{
				Vec3f n_detail = sample_buf_normal_tile_scharr(job.detail_buf, x, y, w, h, inv_texel_m, local_scale * 1.15f);
				n_proc = combine_normals_rnm(n_macro, n_detail);
			}
			*out_base = has_base_n ? combine_normals_rnm(base_map_n, n_proc) : n_proc;
		}
		if (do_cc)
		{
			*out_cc = sample_buf_normal_tile_scharr(job.cc_bump_buf, x, y, w, h, inv_texel_m, job.normal_scale);
		}
		return;
	}

	Vec3f pos_c = maps.position[idx];
	Vec3f n = kmath::vec3f_safe_norm(maps.normal[idx]);
	if (n.dot(n) < 0.5f) n = { 0.0f, 1.0f, 0.0f };

	Vec4f t4 = maps.tangent[idx];
	Vec3f t_raw = { t4.x, t4.y, t4.z };
	Vec3f t = kmath::vec3f_safe_norm(t_raw - n * n.dot(t_raw));
	if (t.dot(t) < 0.5f) t = build_fallback_tangent(n);
	float sign = t4.w < 0.0f ? -1.0f : 1.0f;
	Vec3f b = kmath::vec3f_safe_norm(n.cross(t) * sign);

	bool atlas_mode = job.atlas_progs.len > 0 && idx < maps.mat_id.len;
	uint center_mat = atlas_mode ? maps.mat_id[idx] : 0;
	TexProgram* texel_prog = job.prog_for(idx);
	if (atlas_mode && !texel_prog.is_procedural) do_base = false;
	if (!do_base && !do_cc) return;

	// Fast interior path: invert the local 2x2 UV->(T,B) Jacobian from continuous neighbors.
	if (x > 0 && x + 1 < w && y > 0 && y + 1 < h)
	{
		sz i_l = idx - 1;
		sz i_r = idx + 1;
		sz i_u = idx - (sz)w;
		sz i_d = idx + (sz)w;

		if (texel_continuous_mat(maps, i_l, pos_c, n, min_dist_sq, max_dist_sq, atlas_mode, center_mat)
			&& texel_continuous_mat(maps, i_r, pos_c, n, min_dist_sq, max_dist_sq, atlas_mode, center_mat)
			&& texel_continuous_mat(maps, i_u, pos_c, n, min_dist_sq, max_dist_sq, atlas_mode, center_mat)
			&& texel_continuous_mat(maps, i_d, pos_c, n, min_dist_sq, max_dist_sq, atlas_mode, center_mat))
		{
			Vec3f dp_u = (maps.position[i_r] - maps.position[i_l]) * 0.5f;
			Vec3f dp_v = (maps.position[i_d] - maps.position[i_u]) * 0.5f;
			float a = dp_u.dot(t);
			float bv = dp_u.dot(b);
			float c = dp_v.dot(t);
			float d = dp_v.dot(b);
			float det = a * d - bv * c;

			if (math::abs(det) > min_det)
			{
				sz i_ul = i_u - 1;
				sz i_ur = i_u + 1;
				sz i_dl = i_d - 1;
				sz i_dr = i_d + 1;

				bool use_scharr = texel_continuous_mat(maps, i_ul, pos_c, n, min_dist_sq, max_diag_sq, atlas_mode, center_mat)
					&& texel_continuous_mat(maps, i_ur, pos_c, n, min_dist_sq, max_diag_sq, atlas_mode, center_mat)
					&& texel_continuous_mat(maps, i_dl, pos_c, n, min_dist_sq, max_diag_sq, atlas_mode, center_mat)
					&& texel_continuous_mat(maps, i_dr, pos_c, n, min_dist_sq, max_diag_sq, atlas_mode, center_mat);

				float inv_det = 1.0f / det;
				if (do_base)
				{
					Vec3f n_macro = sample_buf_normal_interior(
						job.height_buf, i_l, i_r, i_u, i_d, use_scharr, i_ul, i_ur, i_dl, i_dr,
						a, bv, c, d, inv_det, local_scale);
					Vec3f n_proc = n_macro;
					if (has_detail)
					{
						Vec3f n_detail = sample_buf_normal_interior(
							job.detail_buf, i_l, i_r, i_u, i_d, use_scharr, i_ul, i_ur, i_dl, i_dr,
							a, bv, c, d, inv_det, local_scale * 1.15f);
						n_proc = combine_normals_rnm(n_macro, n_detail);
					}
					*out_base = has_base_n ? combine_normals_rnm(base_map_n, n_proc) : n_proc;
				}
				if (do_cc)
				{
					*out_cc = sample_buf_normal_interior(
						job.cc_bump_buf, i_l, i_r, i_u, i_d, use_scharr, i_ul, i_ur, i_dl, i_dr,
						a, bv, c, d, inv_det, job.normal_scale);
				}
				return;
			}
		}
	}

	// Exact boundary / UV-seam fallback: centered 3D finite differences along (T, B).
	// Leave `spatial_bufs` empty so shifted 3D probes use `READ_BUF` pointwise fallback instead of the unshifted center texel.
	TexProgram* prog = texel_prog;
	EvalCtx ctx_base = build_eval_ctx(maps, idx, count, u, v, n);

	Vec3f dt = t * job.eps_3d;
	EvalCtx ctx_tp = ctx_base;
	ctx_tp.pos = ctx_base.pos + dt;
	ctx_tp.bbox = ctx_base.bbox + dt * job.inv_bbox;
	PbrSample s_tp = prog.eval(&ctx_tp);

	EvalCtx ctx_tm = ctx_base;
	ctx_tm.pos = ctx_base.pos - dt;
	ctx_tm.bbox = ctx_base.bbox - dt * job.inv_bbox;
	PbrSample s_tm = prog.eval(&ctx_tm);

	Vec3f db = b * job.eps_3d;
	EvalCtx ctx_bp = ctx_base;
	ctx_bp.pos = ctx_base.pos + db;
	ctx_bp.bbox = ctx_base.bbox + db * job.inv_bbox;
	PbrSample s_bp = prog.eval(&ctx_bp);

	EvalCtx ctx_bm = ctx_base;
	ctx_bm.pos = ctx_base.pos - db;
	ctx_bm.bbox = ctx_base.bbox - db * job.inv_bbox;
	PbrSample s_bm = prog.eval(&ctx_bm);

	if (do_base)
	{
		float dh_dt = (s_tp.height - s_tm.height) * inv_2eps;
		float dh_db = (s_bp.height - s_bm.height) * inv_2eps;
		Vec3f n_macro = gradient_to_tangent_normal(dh_dt, dh_db, local_scale);
		Vec3f n_proc = n_macro;
		if (has_detail)
		{
			float dd_dt = (s_tp.detail_bump - s_tm.detail_bump) * inv_2eps;
			float dd_db = (s_bp.detail_bump - s_bm.detail_bump) * inv_2eps;
			Vec3f n_detail = gradient_to_tangent_normal(dd_dt, dd_db, local_scale * 1.15f);
			n_proc = combine_normals_rnm(n_macro, n_detail);
		}
		*out_base = has_base_n ? combine_normals_rnm(base_map_n, n_proc) : n_proc;
	}

	if (do_cc)
	{
		float dcc_dt = (s_tp.clearcoat_bump - s_tm.clearcoat_bump) * inv_2eps;
		float dcc_db = (s_bp.clearcoat_bump - s_bm.clearcoat_bump) * inv_2eps;
		*out_cc = gradient_to_tangent_normal(dcc_dt, dcc_db, job.normal_scale);
	}
}

fn void synth_normals_range(SynthWorkerJob* job) @private
{
	BakedMaps* maps = job.maps;
	uint w = maps.width;
	uint h = maps.height;
	sz count = (sz)w * (sz)h;
	float inv_w = 1.0f / (float)w;
	float inv_h = 1.0f / (float)h;
	bool write_base = job.height_buf.len > 0 || job.map_normal_buf.len > 0 || job.transfer_normals.len > 0;
	bool write_cc = job.clearcoat_normal_rgb.len > 0;
	bool local_has_cc_norm = false;

	float min_dist = job.texel_m * 0.01f;
	float min_dist_sq = min_dist * min_dist;
	float max_dist = job.texel_m * 4.5f;
	float max_dist_sq = max_dist * max_dist;
	float max_diag_sq = max_dist_sq * 2.0f;
	float min_det = (job.texel_m * job.texel_m) * 0.01f;
	float inv_2eps = 0.5f / job.eps_3d;

	for (uint y = job.y_start; y < job.y_end; y++)
	{
		float v = ((float)y + 0.5f) * inv_h;
		sz row_off = (sz)y * (sz)w;

		for (uint x = 0; x < w; x++)
		{
			sz idx = row_off + (sz)x;
			if (!maps.valid[idx]) continue;

			Vec3f tn;
			Vec3f cc_tn;
			synth_texel_normals(
				job, x, y, idx, count, ((float)x + 0.5f) * inv_w, v,
				min_dist_sq, max_dist_sq, max_diag_sq, min_det, inv_2eps,
				&tn, &cc_tn);

			sz o3 = idx * 3;
			if (write_base)
			{
				if (math::abs(tn.x) < 1e-5f && math::abs(tn.y) < 1e-5f && tn.z > 0.99999f)
				{
					job.normal_rgb[o3 + 0] = 128;
					job.normal_rgb[o3 + 1] = 128;
					job.normal_rgb[o3 + 2] = 255;
				}
				else
				{
					job.normal_rgb[o3 + 0] = float_to_u8_dither(tn.x * 0.5f + 0.5f, x, y, 7u);
					job.normal_rgb[o3 + 1] = float_to_u8_dither(tn.y * 0.5f + 0.5f, x, y, 8u);
					job.normal_rgb[o3 + 2] = float_to_u8_dither(tn.z * 0.5f + 0.5f, x, y, 9u);
				}
			}

			if (write_cc)
			{
				char r = 128;
				char g = 128;
				char b = 255;
				if (!(math::abs(cc_tn.x) < 1e-5f && math::abs(cc_tn.y) < 1e-5f && cc_tn.z > 0.99999f))
				{
					r = float_to_u8_dither(cc_tn.x * 0.5f + 0.5f, x, y, 16u);
					g = float_to_u8_dither(cc_tn.y * 0.5f + 0.5f, x, y, 17u);
					b = float_to_u8_dither(cc_tn.z * 0.5f + 0.5f, x, y, 18u);
				}
				job.clearcoat_normal_rgb[o3 + 0] = r;
				job.clearcoat_normal_rgb[o3 + 1] = g;
				job.clearcoat_normal_rgb[o3 + 2] = b;
				if (r != 128 || g != 128 || b != 255) local_has_cc_norm = true;
			}
		}
	}

	job.has_cc_normal_detail = local_has_cc_norm;
}

fn void run_synth_job(SynthWorkerJob* job) @private
{
	switch (job.pass)
	{
		case SURFACE: synth_surface_range(job);
		case NORMALS: synth_normals_range(job);
	}
}

fn int synth_worker_entry(void* raw) @private
{
	@pool_init(mem, 64 * 1024)
	{
		run_synth_job((SynthWorkerJob*)raw);
	};
	return 0;
}

fn void dispatch_synth_jobs(SynthWorkerJob[] jobs, SynthPass pass, Allocator allocator) @private
{
	foreach (&j : jobs) j.pass = pass;
	if (jobs.len <= 1)
	{
		if (jobs.len == 1) run_synth_job(&jobs[0]);
		return;
	}

	sz spawned_count = jobs.len - 1;
	Thread[] threads = alloc::new_array(allocator, Thread, spawned_count);
	defer alloc::free(allocator, threads);
	bool[] started = alloc::new_array(allocator, bool, spawned_count);
	defer alloc::free(allocator, started);

	for (sz i = 1; i < jobs.len; i++)
	{
		if (try threads[i - 1].create(&synth_worker_entry, &jobs[i]))
		{
			started[i - 1] = true;
		}
		else
		{
			run_synth_job(&jobs[i]);
		}
	}

	// Calling thread processes slice 0 while workers run slices 1..N-1.
	run_synth_job(&jobs[0]);

	for (sz i = 0; i < spawned_count; i++)
	{
		if (started[i]) (void)threads[i].join();
	}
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

	bool dilate_sheen = tex.has_sheen_texture && tex.sheen_rgba.len >= count * 4;
	char[] tmp_sheen;
	if (dilate_sheen) tmp_sheen = alloc::new_array(allocator, char, count * 4);
	defer if (tmp_sheen.len > 0) alloc::free(allocator, tmp_sheen);

	bool dilate_cc = tex.has_clearcoat_texture && tex.clearcoat_rgb.len >= count * 3;
	char[] tmp_cc;
	if (dilate_cc) tmp_cc = alloc::new_array(allocator, char, count * 3);
	defer if (tmp_cc.len > 0) alloc::free(allocator, tmp_cc);

	bool dilate_cc_norm = tex.has_clearcoat_normal && tex.clearcoat_normal_rgb.len >= count * 3;
	char[] tmp_cc_norm;
	if (dilate_cc_norm) tmp_cc_norm = alloc::new_array(allocator, char, count * 3);
	defer if (tmp_cc_norm.len > 0) alloc::free(allocator, tmp_cc_norm);

	bool dilate_aniso = tex.has_anisotropy_texture && tex.anisotropy_rgb.len >= count * 3;
	char[] tmp_aniso;
	if (dilate_aniso) tmp_aniso = alloc::new_array(allocator, char, count * 3);
	defer if (tmp_aniso.len > 0) alloc::free(allocator, tmp_aniso);

	bool dilate_spec = tex.has_specular_texture && tex.specular_rgba.len >= count * 4;
	char[] tmp_spec;
	if (dilate_spec) tmp_spec = alloc::new_array(allocator, char, count * 4);
	defer if (tmp_spec.len > 0) alloc::free(allocator, tmp_spec);

	bool dilate_tv = (tex.has_transmission_texture || tex.has_thickness_texture) && tex.transmission_volume_rgb.len >= count * 3;
	char[] tmp_tv;
	if (dilate_tv) tmp_tv = alloc::new_array(allocator, char, count * 3);
	defer if (tmp_tv.len > 0) alloc::free(allocator, tmp_tv);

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
				uint sum_sr = 0;
				uint sum_sg = 0;
				uint sum_sb = 0;
				uint sum_sa = 0;
				uint sum_cc = 0;
				uint sum_ccr = 0;
				uint sum_aniso_str = 0;
				Vec2f sum_aniso_dir = { 0, 0 };
				uint sum_spr = 0;
				uint sum_spg = 0;
				uint sum_spb = 0;
				uint sum_spa = 0;
				uint sum_tvr = 0;
				uint sum_tvg = 0;
				Vec3f sum_n = { 0, 0, 0 };
				Vec3f sum_ccn = { 0, 0, 0 };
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
						if (dilate_sheen)
						{
							sum_sr += (uint)tex.sheen_rgba[n4 + 0] * cw;
							sum_sg += (uint)tex.sheen_rgba[n4 + 1] * cw;
							sum_sb += (uint)tex.sheen_rgba[n4 + 2] * cw;
							sum_sa += (uint)tex.sheen_rgba[n4 + 3] * cw;
						}
						if (dilate_cc)
						{
							sum_cc += (uint)tex.clearcoat_rgb[n3 + 0] * cw;
							sum_ccr += (uint)tex.clearcoat_rgb[n3 + 1] * cw;
						}
						if (dilate_cc_norm)
						{
							Vec3f cnn = {
								(float)tex.clearcoat_normal_rgb[n3 + 0] / 255.0f * 2.0f - 1.0f,
								(float)tex.clearcoat_normal_rgb[n3 + 1] / 255.0f * 2.0f - 1.0f,
								(float)tex.clearcoat_normal_rgb[n3 + 2] / 255.0f * 2.0f - 1.0f,
							};
							sum_ccn += cnn * (float)cw;
						}
						if (dilate_aniso)
						{
							float ax = (float)tex.anisotropy_rgb[n3 + 0] / 255.0f * 2.0f - 1.0f;
							float ay = (float)tex.anisotropy_rgb[n3 + 1] / 255.0f * 2.0f - 1.0f;
							sum_aniso_dir.x += ax * (float)cw;
							sum_aniso_dir.y += ay * (float)cw;
							sum_aniso_str += (uint)tex.anisotropy_rgb[n3 + 2] * cw;
						}
						if (dilate_spec)
						{
							sum_spr += (uint)tex.specular_rgba[n4 + 0] * cw;
							sum_spg += (uint)tex.specular_rgba[n4 + 1] * cw;
							sum_spb += (uint)tex.specular_rgba[n4 + 2] * cw;
							sum_spa += (uint)tex.specular_rgba[n4 + 3] * cw;
						}
						if (dilate_tv)
						{
							sum_tvr += (uint)tex.transmission_volume_rgb[n3 + 0] * cw;
							sum_tvg += (uint)tex.transmission_volume_rgb[n3 + 1] * cw;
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
				if (dilate_sheen)
				{
					tmp_sheen[o4 + 0] = (char)((sum_sr + half_w) / weight);
					tmp_sheen[o4 + 1] = (char)((sum_sg + half_w) / weight);
					tmp_sheen[o4 + 2] = (char)((sum_sb + half_w) / weight);
					tmp_sheen[o4 + 3] = (char)((sum_sa + half_w) / weight);
				}
				if (dilate_cc)
				{
					tmp_cc[o3 + 0] = (char)((sum_cc + half_w) / weight);
					tmp_cc[o3 + 1] = (char)((sum_ccr + half_w) / weight);
					tmp_cc[o3 + 2] = 0;
				}
				if (dilate_cc_norm)
				{
					Vec3f avg_ccn = kmath::vec3f_safe_norm(sum_ccn);
					if (avg_ccn.dot(avg_ccn) < 0.5f) avg_ccn = { 0.0f, 0.0f, 1.0f };
					tmp_cc_norm[o3 + 0] = float_to_u8(avg_ccn.x * 0.5f + 0.5f);
					tmp_cc_norm[o3 + 1] = float_to_u8(avg_ccn.y * 0.5f + 0.5f);
					tmp_cc_norm[o3 + 2] = float_to_u8(avg_ccn.z * 0.5f + 0.5f);
				}
				if (dilate_aniso)
				{
					float len_sq = sum_aniso_dir.x * sum_aniso_dir.x + sum_aniso_dir.y * sum_aniso_dir.y;
					float dx_n = 1.0f;
					float dy_n = 0.0f;
					if (len_sq > 1e-8f)
					{
						float inv_len = 1.0f / math::sqrt(len_sq);
						dx_n = sum_aniso_dir.x * inv_len;
						dy_n = sum_aniso_dir.y * inv_len;
					}
					tmp_aniso[o3 + 0] = float_to_u8(dx_n * 0.5f + 0.5f);
					tmp_aniso[o3 + 1] = float_to_u8(dy_n * 0.5f + 0.5f);
					tmp_aniso[o3 + 2] = (char)((sum_aniso_str + half_w) / weight);
				}
				if (dilate_spec)
				{
					tmp_spec[o4 + 0] = (char)((sum_spr + half_w) / weight);
					tmp_spec[o4 + 1] = (char)((sum_spg + half_w) / weight);
					tmp_spec[o4 + 2] = (char)((sum_spb + half_w) / weight);
					tmp_spec[o4 + 3] = (char)((sum_spa + half_w) / weight);
				}
				if (dilate_tv)
				{
					tmp_tv[o3 + 0] = (char)((sum_tvr + half_w) / weight);
					tmp_tv[o3 + 1] = (char)((sum_tvg + half_w) / weight);
					tmp_tv[o3 + 2] = 0;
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
			if (dilate_sheen) tex.sheen_rgba[o4 : 4] = tmp_sheen[o4 : 4];
			if (dilate_cc) tex.clearcoat_rgb[o3 : 3] = tmp_cc[o3 : 3];
			if (dilate_cc_norm) tex.clearcoat_normal_rgb[o3 : 3] = tmp_cc_norm[o3 : 3];
			if (dilate_aniso) tex.anisotropy_rgb[o3 : 3] = tmp_aniso[o3 : 3];
			if (dilate_spec) tex.specular_rgba[o4 : 4] = tmp_spec[o4 : 4];
			if (dilate_tv) tex.transmission_volume_rgb[o3 : 3] = tmp_tv[o3 : 3];
			filled[idx] = true;
		}
	}
}

fn bool tex_program_has_preset(TexProgram* prog) @private @inline
{
	foreach (&l : prog.layers)
	{
		if (l.kind == BASE_PRESET) return true;
	}
	return false;
}

fn BakedPbrTextures synthesize_pbr_impl(
	BakedMaps* maps,
	TexProgram* prog,
	TexProgram*[] progs_by_mat,
	SynthOptions opts,
	Allocator allocator,
	TransferredMaps* transfer = null,
	Vec3f[] out_hdr_emissive = {}) @private
{
	uint w = maps.width;
	uint h = maps.height;
	sz count = (sz)w * (sz)h;
	bool is_atlas = progs_by_mat.len > 0;
	Vec3f[] transfer_normals = (transfer != null && transfer.has_normal && transfer.tangent_normal.len >= count)
		? transfer.tangent_normal
		: {};

	float bump_strength = opts.bump_strength > 0.0f ? opts.bump_strength : 1.0f;
	uint gutter_px = opts.gutter_px > 0 ? opts.gutter_px : 8;
	float ao_in_albedo = math::is_finite(opts.ao_in_albedo) ? math::clamp(opts.ao_in_albedo, 0.0f, 1.0f) : 0.0f;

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
	float texel_m = maps.texel_world_size > 1e-6f
		? maps.texel_world_size
		: math::max(1e-4f, avg_bbox / (float)math::max(w, h));
	float eps_3d = math::clamp(texel_m * 0.5f, 1e-4f, 0.002f * avg_bbox);
	float normal_scale = bump_strength * math::clamp(0.06f * avg_bbox, 0.04f, 0.35f);
	Vec3f inv_bbox = {
		bs.x > 1e-6f ? 1.0f / bs.x : 0.0f,
		bs.y > 1e-6f ? 1.0f / bs.y : 0.0f,
		bs.z > 1e-6f ? 1.0f / bs.z : 0.0f,
	};

	// Aggregate static material flags across either the single shader or all active atlas shaders.
	bool any_proc = false;
	bool any_detail = false;
	bool any_norm_str = false;
	bool may_sheen = false;
	bool may_clearcoat = false;
	bool may_cc_bump = false;
	bool may_aniso = false;
	bool may_spec = false;
	bool may_trans = false;
	bool may_vol = false;
	bool any_attenuation = false;
	float atten_dist = 0.0f;
	Vec3f atten_col = { 1.0f, 1.0f, 1.0f };
	bool has_ior = false;
	float eff_ior = 1.5f;
	float eff_dispersion = 0.0f;
	bool all_unlit = true;
	bool saw_any_prog = false;
	KtxHint eff_ktx_hint = AUTO;

	bool any_normal_map = false;
	bool any_double_sided = false;
	sz scan_count = is_atlas ? progs_by_mat.len : 1;
	for (sz pi = 0; pi < scan_count; pi++)
	{
		TexProgram* p = is_atlas ? progs_by_mat[pi] : prog;
		if (p == null) continue;
		saw_any_prog = true;
		bool hp = tex_program_has_preset(p);
		if (p.is_procedural) any_proc = true;
		if (p.uses_detail_bump) any_detail = true;
		if (p.uses_normal_strength) any_norm_str = true;
		if (p.uses_normal_map) any_normal_map = true;
		if (p.double_sided) any_double_sided = true;
		if (p.uses_sheen || hp) may_sheen = true;
		if (p.uses_clearcoat || hp) may_clearcoat = true;
		if (p.uses_clearcoat_bump || hp) may_cc_bump = true;
		if (p.uses_anisotropy || hp) may_aniso = true;
		if (p.uses_specular || hp) may_spec = true;
		if (p.uses_transmission || hp) may_trans = true;
		if (p.uses_volume || p.has_attenuation || hp) may_vol = true;
		if (p.has_attenuation && !any_attenuation)
		{
			any_attenuation = true;
			atten_dist = p.attenuation_distance;
			atten_col = p.attenuation_color;
		}
		if (p.has_ior && !has_ior && math::abs(p.ior - 1.5f) > 1e-5f)
		{
			has_ior = true;
			eff_ior = p.ior;
		}
		if (math::is_finite(p.dispersion) && p.dispersion > eff_dispersion)
		{
			eff_dispersion = p.dispersion;
		}
		if (!p.unlit) all_unlit = false;
		if (!is_atlas)
		{
			eff_ktx_hint = p.ktx_hint;
		}
		else if (p.ktx_hint == UASTC)
		{
			eff_ktx_hint = UASTC;
		}
	}
	if (!saw_any_prog) all_unlit = false;

	bool baked_src_uv = !is_atlas && !maps.tile_mode && maps.src_uv.len >= count && prog.uses_uv_images;
	bool emit_uv_xform = !is_atlas && !baked_src_uv;
	BakedPbrTextures out = {
		.allocator = allocator,
		.width = w,
		.height = h,
		.albedo_rgba = alloc::new_array(allocator, char, count * 4),
		.orm_rgb = alloc::new_array(allocator, char, count * 3),
		.normal_rgb = alloc::new_array(allocator, char, count * 3),
		.tileable = !is_atlas && (prog.tileable || maps.tile_mode),
		.uv_scale = (emit_uv_xform && (prog.uv_scale.x != 0.0f || prog.uv_scale.y != 0.0f))
			? prog.uv_scale
			: (Vec2f){ 1.0f, 1.0f },
		.uv_offset = emit_uv_xform ? prog.uv_offset : (Vec2f){ 0.0f, 0.0f },
		.uv_rot = emit_uv_xform ? prog.uv_rot : 0.0f,
		.ktx_hint = eff_ktx_hint,
		.has_ior = has_ior,
		.ior = eff_ior,
		.unlit = all_unlit,
		.specular_factor = 1.0f,
		.specular_color_factor = { 1.0f, 1.0f, 1.0f },
		.attenuation_color = { 1.0f, 1.0f, 1.0f },
		.dispersion = eff_dispersion,
		.double_sided = any_double_sided,
	};

	bool capture_hdr = out_hdr_emissive.len >= count;
	Vec3f[] hdr_emissive = capture_hdr ? out_hdr_emissive : alloc::new_array(allocator, Vec3f, count);
	defer if (!capture_hdr) alloc::free(allocator, hdr_emissive);

	char[] sheen_rgba;
	if (may_sheen) sheen_rgba = alloc::new_array(allocator, char, count * 4);
	char[] clearcoat_rgb;
	if (may_clearcoat) clearcoat_rgb = alloc::new_array(allocator, char, count * 3);
	char[] anisotropy_rgb;
	if (may_aniso) anisotropy_rgb = alloc::new_array(allocator, char, count * 3);
	char[] specular_rgba;
	if (may_spec) specular_rgba = alloc::new_array(allocator, char, count * 4);

	float[] height_buf;
	float[] detail_buf;
	float[] norm_str_buf;
	Vec3f[] map_normal_buf;
	float[] cc_bump_buf;
	float[] trans_buf;
	float[] thick_buf;
	if (any_proc)
	{
		height_buf = alloc::new_array(allocator, float, count);
		if (any_detail) detail_buf = alloc::new_array(allocator, float, count);
		if (any_norm_str) norm_str_buf = alloc::new_array(allocator, float, count);
	}
	if (any_normal_map) map_normal_buf = alloc::new_array(allocator, Vec3f, count);
	if (may_cc_bump) cc_bump_buf = alloc::new_array(allocator, float, count);
	if (may_trans) trans_buf = alloc::new_array(allocator, float, count);
	if (may_vol) thick_buf = alloc::new_array(allocator, float, count);
	defer if (height_buf.len > 0) alloc::free(allocator, height_buf);
	defer if (detail_buf.len > 0) alloc::free(allocator, detail_buf);
	defer if (norm_str_buf.len > 0) alloc::free(allocator, norm_str_buf);
	defer if (map_normal_buf.len > 0) alloc::free(allocator, map_normal_buf);
	defer if (cc_bump_buf.len > 0) alloc::free(allocator, cc_bump_buf);
	defer if (trans_buf.len > 0) alloc::free(allocator, trans_buf);
	defer if (thick_buf.len > 0) alloc::free(allocator, thick_buf);

	SpatialBuffers sbufs;
	SpatialBuffers[] atlas_sbufs;
	float[][][] atlas_spatial;
	if (!is_atlas)
	{
		if (prog.spatial_passes.len() > 0)
		{
			sbufs = eval_spatial_passes(maps, prog, num_workers, texel_m, allocator);
		}
	}
	else
	{
		atlas_sbufs = alloc::new_array(allocator, SpatialBuffers, progs_by_mat.len);
		atlas_spatial = alloc::new_array(allocator, float[][], progs_by_mat.len);
		for (sz mi = 0; mi < progs_by_mat.len; mi++)
		{
			TexProgram* mp = progs_by_mat[mi];
			if (mp != null && mp.spatial_passes.len() > 0)
			{
				atlas_sbufs[mi] = eval_spatial_passes(
					maps, mp, num_workers, texel_m, allocator, filter_mat: true, mat_id: (uint)mi);
				atlas_spatial[mi] = atlas_sbufs[mi].buffers;
			}
		}
	}
	defer sbufs.free();
	defer if (atlas_sbufs.len > 0)
	{
		foreach (&sb : atlas_sbufs) sb.free();
		alloc::free(allocator, atlas_sbufs);
	}
	defer if (atlas_spatial.len > 0) alloc::free(allocator, atlas_spatial);

	SynthWorkerJob[] jobs = alloc::new_array(allocator, SynthWorkerJob, (sz)num_workers);
	defer alloc::free(allocator, jobs);

	for (uint i = 0; i < num_workers; i++)
	{
		jobs[i] = {
			.maps = maps,
			.prog = prog,
			.atlas_progs = progs_by_mat,
			.spatial_bufs = sbufs.buffers,
			.atlas_spatial = atlas_spatial,
			.albedo_rgba = out.albedo_rgba,
			.orm_rgb = out.orm_rgb,
			.normal_rgb = out.normal_rgb,
			.sheen_rgba = sheen_rgba,
			.clearcoat_rgb = clearcoat_rgb,
			.anisotropy_rgb = anisotropy_rgb,
			.specular_rgba = specular_rgba,
			.hdr_emissive = hdr_emissive,
			.height_buf = height_buf,
			.detail_buf = detail_buf,
			.norm_str_buf = norm_str_buf,
			.map_normal_buf = map_normal_buf,
			.transfer_normals = transfer_normals,
			.cc_bump_buf = cc_bump_buf,
			.trans_buf = trans_buf,
			.thick_buf = thick_buf,
			.pass = SURFACE,
			.y_start = (h * i) / num_workers,
			.y_end = (h * (i + 1)) / num_workers,
			.texel_m = texel_m,
			.eps_3d = eps_3d,
			.normal_scale = normal_scale,
			.ao_in_albedo = ao_in_albedo,
			.inv_bbox = inv_bbox,
		};
	}

	// Pass 1: evaluate surface PBR channels and populate scalar height/extension buffers.
	dispatch_synth_jobs(jobs, SURFACE, allocator);

	// Deterministic reduction over worker slices in fixed order.
	bool has_alpha = false;
	bool has_emissive = false;
	float peak_emissive = 0.0f;
	bool any_valid = false;
	bool has_sheen = false;
	Vec3f sc_min = { 0, 0, 0 };
	Vec3f sc_max = { 0, 0, 0 };
	float sr_min = 0.0f;
	float sr_max = 0.0f;
	bool has_clearcoat = false;
	float cc_min = 0.0f;
	float cc_max = 0.0f;
	float ccr_min = 0.0f;
	float ccr_max = 0.0f;
	float ccb_min = 0.0f;
	float ccb_max = 0.0f;
	bool has_aniso = false;
	float aniso_min = 0.0f;
	float aniso_max = 0.0f;
	float aniso_cos_min = 1.0f;
	float aniso_cos_max = 1.0f;
	float aniso_sin_min = 0.0f;
	float aniso_sin_max = 0.0f;
	bool spec_non_default = false;
	float spec_f_min = 1.0f;
	float spec_f_max = 1.0f;
	Vec3f spec_c_min = { 1, 1, 1 };
	Vec3f spec_c_max = { 1, 1, 1 };
	float trans_min = 0.0f;
	float trans_max = 0.0f;
	float thick_min = 0.0f;
	float thick_max = 0.0f;

	for (uint i = 0; i < num_workers; i++)
	{
		SynthWorkerJob* j = &jobs[i];
		if (j.has_alpha) has_alpha = true;
		if (j.has_emissive) has_emissive = true;
		if (j.peak_emissive > peak_emissive) peak_emissive = j.peak_emissive;
		if (!j.has_valid) continue;

		if (j.has_sheen) has_sheen = true;
		if (j.has_clearcoat) has_clearcoat = true;
		if (j.has_anisotropy) has_aniso = true;
		if (j.spec_non_default) spec_non_default = true;
		if (!any_valid)
		{
			sc_min = j.sheen_col_min;
			sc_max = j.sheen_col_max;
			sr_min = j.sheen_rough_min;
			sr_max = j.sheen_rough_max;
			cc_min = j.cc_min;
			cc_max = j.cc_max;
			ccr_min = j.cc_rough_min;
			ccr_max = j.cc_rough_max;
			ccb_min = j.cc_bump_min;
			ccb_max = j.cc_bump_max;
			aniso_min = j.aniso_min;
			aniso_max = j.aniso_max;
			aniso_cos_min = j.aniso_cos_min;
			aniso_cos_max = j.aniso_cos_max;
			aniso_sin_min = j.aniso_sin_min;
			aniso_sin_max = j.aniso_sin_max;
			spec_f_min = j.spec_f_min;
			spec_f_max = j.spec_f_max;
			spec_c_min = j.spec_c_min;
			spec_c_max = j.spec_c_max;
			trans_min = j.trans_min;
			trans_max = j.trans_max;
			thick_min = j.thick_min;
			thick_max = j.thick_max;
			any_valid = true;
		}
		else
		{
			sc_min = {
				math::min(sc_min.x, j.sheen_col_min.x),
				math::min(sc_min.y, j.sheen_col_min.y),
				math::min(sc_min.z, j.sheen_col_min.z),
			};
			sc_max = {
				math::max(sc_max.x, j.sheen_col_max.x),
				math::max(sc_max.y, j.sheen_col_max.y),
				math::max(sc_max.z, j.sheen_col_max.z),
			};
			sr_min = math::min(sr_min, j.sheen_rough_min);
			sr_max = math::max(sr_max, j.sheen_rough_max);
			cc_min = math::min(cc_min, j.cc_min);
			cc_max = math::max(cc_max, j.cc_max);
			ccr_min = math::min(ccr_min, j.cc_rough_min);
			ccr_max = math::max(ccr_max, j.cc_rough_max);
			ccb_min = math::min(ccb_min, j.cc_bump_min);
			ccb_max = math::max(ccb_max, j.cc_bump_max);
			aniso_min = math::min(aniso_min, j.aniso_min);
			aniso_max = math::max(aniso_max, j.aniso_max);
			aniso_cos_min = math::min(aniso_cos_min, j.aniso_cos_min);
			aniso_cos_max = math::max(aniso_cos_max, j.aniso_cos_max);
			aniso_sin_min = math::min(aniso_sin_min, j.aniso_sin_min);
			aniso_sin_max = math::max(aniso_sin_max, j.aniso_sin_max);
			spec_f_min = math::min(spec_f_min, j.spec_f_min);
			spec_f_max = math::max(spec_f_max, j.spec_f_max);
			spec_c_min = {
				math::min(spec_c_min.x, j.spec_c_min.x),
				math::min(spec_c_min.y, j.spec_c_min.y),
				math::min(spec_c_min.z, j.spec_c_min.z),
			};
			spec_c_max = {
				math::max(spec_c_max.x, j.spec_c_max.x),
				math::max(spec_c_max.y, j.spec_c_max.y),
				math::max(spec_c_max.z, j.spec_c_max.z),
			};
			trans_min = math::min(trans_min, j.trans_min);
			trans_max = math::max(trans_max, j.trans_max);
			thick_min = math::min(thick_min, j.thick_min);
			thick_max = math::max(thick_max, j.thick_max);
		}
	}

	const float CONST_TOL = 1.0f / 255.0f;

	if (may_sheen)
	{
		if (!has_sheen || !any_valid)
		{
			alloc::free(allocator, sheen_rgba);
		}
		else if ((sc_max.x - sc_min.x) <= CONST_TOL
			&& (sc_max.y - sc_min.y) <= CONST_TOL
			&& (sc_max.z - sc_min.z) <= CONST_TOL
			&& (sr_max - sr_min) <= CONST_TOL)
		{
			alloc::free(allocator, sheen_rgba);
			out.has_sheen = true;
			out.has_sheen_texture = false;
			out.sheen_color_factor = {
				(sc_min.x + sc_max.x) * 0.5f,
				(sc_min.y + sc_max.y) * 0.5f,
				(sc_min.z + sc_max.z) * 0.5f,
			};
			out.sheen_roughness_factor = (sr_min + sr_max) * 0.5f;
		}
		else
		{
			out.has_sheen = true;
			out.has_sheen_texture = true;
			out.sheen_color_factor = { 1.0f, 1.0f, 1.0f };
			out.sheen_roughness_factor = 1.0f;
			out.sheen_rgba = sheen_rgba;
		}
	}

	if (may_clearcoat)
	{
		if (!has_clearcoat || !any_valid)
		{
			alloc::free(allocator, clearcoat_rgb);
		}
		else if ((cc_max - cc_min) <= CONST_TOL && (ccr_max - ccr_min) <= CONST_TOL)
		{
			alloc::free(allocator, clearcoat_rgb);
			out.has_clearcoat = true;
			out.has_clearcoat_texture = false;
			out.clearcoat_factor = (cc_min + cc_max) * 0.5f;
			out.clearcoat_roughness_factor = (ccr_min + ccr_max) * 0.5f;
		}
		else
		{
			out.has_clearcoat = true;
			out.has_clearcoat_texture = true;
			out.clearcoat_factor = 1.0f;
			out.clearcoat_roughness_factor = 1.0f;
			out.clearcoat_rgb = clearcoat_rgb;
		}
	}

	if (may_aniso)
	{
		if (!has_aniso || !any_valid)
		{
			alloc::free(allocator, anisotropy_rgb);
		}
		else if ((aniso_max - aniso_min) <= CONST_TOL
			&& (aniso_cos_max - aniso_cos_min) <= CONST_TOL
			&& (aniso_sin_max - aniso_sin_min) <= CONST_TOL)
		{
			alloc::free(allocator, anisotropy_rgb);
			out.has_anisotropy = true;
			out.has_anisotropy_texture = false;
			out.anisotropy_strength = (aniso_min + aniso_max) * 0.5f;
			float avg_cos = (aniso_cos_min + aniso_cos_max) * 0.5f;
			float avg_sin = (aniso_sin_min + aniso_sin_max) * 0.5f;
			out.anisotropy_rotation = math::atan2(avg_sin, avg_cos);
		}
		else
		{
			out.has_anisotropy = true;
			out.has_anisotropy_texture = true;
			out.anisotropy_strength = 1.0f;
			out.anisotropy_rotation = 0.0f;
			out.anisotropy_rgb = anisotropy_rgb;
		}
	}

	if (may_spec)
	{
		if (!spec_non_default || !any_valid)
		{
			alloc::free(allocator, specular_rgba);
		}
		else if ((spec_f_max - spec_f_min) <= CONST_TOL
			&& (spec_c_max.x - spec_c_min.x) <= CONST_TOL
			&& (spec_c_max.y - spec_c_min.y) <= CONST_TOL
			&& (spec_c_max.z - spec_c_min.z) <= CONST_TOL)
		{
			alloc::free(allocator, specular_rgba);
			out.has_specular = true;
			out.has_specular_texture = false;
			out.specular_factor = (spec_f_min + spec_f_max) * 0.5f;
			out.specular_color_factor = {
				(spec_c_min.x + spec_c_max.x) * 0.5f,
				(spec_c_min.y + spec_c_max.y) * 0.5f,
				(spec_c_min.z + spec_c_max.z) * 0.5f,
			};
		}
		else
		{
			out.has_specular = true;
			out.has_specular_texture = true;
			out.specular_factor = 1.0f;
			out.specular_color_factor = { 1.0f, 1.0f, 1.0f };
			out.specular_rgba = specular_rgba;
		}
	}

	if (may_trans && any_valid && trans_max > 1e-4f)
	{
		out.has_transmission = true;
		if ((trans_max - trans_min) <= CONST_TOL)
		{
			out.has_transmission_texture = false;
			out.transmission_factor = (trans_min + trans_max) * 0.5f;
		}
		else
		{
			out.has_transmission_texture = true;
			out.transmission_factor = 1.0f;
		}
	}

	bool has_vol_thickness = may_vol && any_valid && thick_max > 1e-5f;
	out.has_volume = has_vol_thickness || any_attenuation;
	if (has_vol_thickness)
	{
		float thick_tol = math::max(1e-4f, thick_max * CONST_TOL);
		if ((thick_max - thick_min) <= thick_tol)
		{
			out.has_thickness_texture = false;
			out.thickness_factor = (thick_min + thick_max) * 0.5f;
		}
		else
		{
			out.has_thickness_texture = true;
			out.thickness_factor = thick_max;
		}
	}
	out.attenuation_distance = atten_dist;
	out.attenuation_color = any_attenuation ? atten_col : (Vec3f){ 1.0f, 1.0f, 1.0f };

	if (out.has_transmission_texture || out.has_thickness_texture)
	{
		out.transmission_volume_rgb = alloc::new_array(allocator, char, count * 3);
		char const_r = out.has_transmission ? float_to_u8(out.transmission_factor) : 0;
		char const_g = has_vol_thickness ? 255 : 0;
		float inv_peak_thick = (out.has_thickness_texture && thick_max > 1e-6f) ? (1.0f / thick_max) : 0.0f;
		for (uint y = 0; y < h; y++)
		{
			sz row_off = (sz)y * (sz)w;
			for (uint x = 0; x < w; x++)
			{
				sz idx = row_off + (sz)x;
				sz o3 = idx * 3;
				if (!maps.valid[idx])
				{
					out.transmission_volume_rgb[o3 + 0] = 0;
					out.transmission_volume_rgb[o3 + 1] = 0;
					out.transmission_volume_rgb[o3 + 2] = 0;
					continue;
				}
				out.transmission_volume_rgb[o3 + 0] = out.has_transmission_texture
					? float_to_u8_dither(trans_buf[idx], x, y, 26u)
					: const_r;
				out.transmission_volume_rgb[o3 + 1] = out.has_thickness_texture
					? float_to_u8_dither(thick_buf[idx] * inv_peak_thick, x, y, 27u)
					: const_g;
				out.transmission_volume_rgb[o3 + 2] = 0;
			}
		}
	}

	bool need_cc_normals = out.has_clearcoat && may_cc_bump && any_valid && (ccb_max - ccb_min) > 1e-6f;
	char[] cc_normal_rgb;
	if (need_cc_normals)
	{
		cc_normal_rgb = alloc::new_array(allocator, char, count * 3);
		for (sz idx = 0; idx < count; idx++)
		{
			sz o3 = idx * 3;
			cc_normal_rgb[o3 + 0] = 128;
			cc_normal_rgb[o3 + 1] = 128;
			cc_normal_rgb[o3 + 2] = 255;
		}
		foreach (&j : jobs) j.clearcoat_normal_rgb = cc_normal_rgb;
	}

	// Pass 2: synthesize tangent-space normal maps from height/normal_map/transfer/clearcoat_bump buffers + seam fallback.
	if (any_proc || any_normal_map || need_cc_normals || transfer_normals.len > 0)
	{
		dispatch_synth_jobs(jobs, NORMALS, allocator);
	}

	if (need_cc_normals)
	{
		bool has_cc_norm_detail = false;
		for (uint i = 0; i < num_workers; i++)
		{
			if (jobs[i].has_cc_normal_detail) has_cc_norm_detail = true;
		}
		if (has_cc_norm_detail)
		{
			out.has_clearcoat_normal = true;
			out.clearcoat_normal_rgb = cc_normal_rgb;
		}
		else
		{
			alloc::free(allocator, cc_normal_rgb);
		}
	}

	out.has_alpha = has_alpha;
	out.has_emissive = has_emissive;
	if (has_emissive)
	{
		out.emissive_strength = peak_emissive > 1.0f ? peak_emissive : 1.0f;
		if (!capture_hdr)
		{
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
	}

	if (!maps.tile_mode)
	{
		dilate_pbr_gutters(&out, maps.valid, gutter_px, allocator);
	}
	return out;
}

<*
 Synthesize 8-bit PBR texture buffers from baked 3D geometry maps and a compiled `TexProgram`.

 Output is bit-identical across any worker thread count.

 @param [&in] maps : "Baked 3D geometry maps"
 @param [&in] prog : "Compiled procedural PBR program"
 @param opts : "Bump strength, gutter dilation passes, and worker thread count"
 @param [&inout] allocator : "Owner allocator for returned pixel buffers"
 @param [in] transfer : "Optional high-to-low transferred normals to compose via RNM"
 @require maps.width > 0 && maps.height > 0 : "Baked maps must have positive dimensions"
 @require maps.valid.len >= (sz)maps.width * (sz)maps.height : "Baked maps buffers incomplete"

 @return "Synthesized texture set. Caller releases with `BakedPbrTextures.free()`"
*>
fn BakedPbrTextures synthesize_pbr(
	BakedMaps* maps,
	TexProgram* prog,
	SynthOptions opts = {},
	Allocator allocator = mem,
	TransferredMaps* transfer = null)
{
	return synthesize_pbr_impl(maps, prog, {}, opts, allocator, transfer);
}

<*
 Synthesize one unified PBR texture atlas by dispatching each texel to the compiled program
 matching `maps.mat_id[idx]`.

 Evaluates per-material 2D spatial anchor passes independently, prevents finite-difference normal
 bleeding across material boundaries, and merges all PBR channels and extensions into one compact
 texture set.

 @param [&in] maps : "UV-space baked geometry maps carrying per-texel `mat_id`"
 @param [in] progs_by_mat : "Program table indexed by `maps.mat_id[idx]` (null entries use `fallback_prog`)"
 @param [&in] fallback_prog : "Fallback shader used when a texel's material slot has no entry"
 @param opts : "Bump strength, gutter dilation, thread count, and dielectric AO options"
 @param [&inout] allocator : "Owner allocator for returned pixel buffers"
 @param [in] transfer : "Optional high-to-low transferred normals to compose via RNM"
 @require maps.width > 0 && maps.height > 0 : "Baked maps must have positive dimensions"
 @require maps.valid.len >= (sz)maps.width * (sz)maps.height : "Baked maps buffers incomplete"
 @require maps.mat_id.len >= (sz)maps.width * (sz)maps.height : "Baked maps missing mat_id buffer"
 @require progs_by_mat.len > 0 : "Atlas shader table cannot be empty"

 @return "Synthesized single-atlas texture set. Caller releases with `BakedPbrTextures.free()`"
*>
fn BakedPbrTextures synthesize_pbr_atlas(
	BakedMaps* maps,
	TexProgram*[] progs_by_mat,
	TexProgram* fallback_prog,
	SynthOptions opts = {},
	Allocator allocator = mem,
	TransferredMaps* transfer = null)
{
	return synthesize_pbr_impl(maps, fallback_prog, progs_by_mat, opts, allocator, transfer);
}

fn void init_tile_plane_maps(BakedMaps* maps, uint w, uint h, Allocator allocator) @private
{
	maps.init(w, h, allocator);
	maps.tile_mode = true;
	maps.bbox_size = { 1.0f, 1.0f, 1.0f };
	float inv_w = 1.0f / (float)w;
	float inv_h = 1.0f / (float)h;
	maps.texel_world_size = 1.0f / (float)math::max(w, h);

	for (uint y = 0; y < h; y++)
	{
		float v = ((float)y + 0.5f) * inv_h;
		sz row = (sz)y * (sz)w;
		for (uint x = 0; x < w; x++)
		{
			float u = ((float)x + 0.5f) * inv_w;
			sz idx = row + (sz)x;
			maps.valid[idx] = true;
			maps.position[idx] = { u, 0.0f, v };
			maps.bbox_norm[idx] = { u, 0.5f, v };
			maps.normal[idx] = { 0.0f, 1.0f, 0.0f };
			maps.bent_normal[idx] = { 0.0f, 1.0f, 0.0f };
			// `cross((0,1,0), (1,0,0)) * (+1) = (0,0,-1) = -dP/dv` matching OpenGL +G up.
			maps.tangent[idx] = { 1.0f, 0.0f, 0.0f, 1.0f };
			maps.ao[idx] = 1.0f;
			maps.contact_ao[idx] = 1.0f;
			maps.thickness[idx] = 1.0f;
		}
	}
}

<*
 Synthesize a seamless repeating 2D PBR texture set on a periodic `[0, 1)^2` tile plane.

 Evaluates periodic `*_tile` noises, patterns, toroidal spatial passes, and wrapped 3x3 Scharr
 OpenGL tangent-space normals directly without mesh geometry baking or BVH raytracing.

 @param [&in] prog : "Compiled procedural PBR program"
 @param res : "Square tile resolution in texels (`> 0`, default `512`)"
 @param opts : "Bump strength, worker thread count, and dielectric albedo AO options"
 @param [&inout] allocator : "Owner allocator for returned pixel buffers"
 @require res > 0 : "Tile resolution must be positive"

 @return "Synthesized seamless texture set. Caller releases with `BakedPbrTextures.free()`"
*>
fn BakedPbrTextures synthesize_tileable_pbr(
	TexProgram* prog,
	uint res = 512,
	SynthOptions opts = {},
	Allocator allocator = mem)
{
	BakedMaps maps;
	init_tile_plane_maps(&maps, res, res, allocator);
	defer maps.free();

	return synthesize_pbr(&maps, prog, opts, allocator);
}

struct FlipbookCellExt @private
{
	bool has_sheen;
	bool has_sheen_texture;
	Vec3f sheen_color_factor;
	float sheen_roughness_factor;
	char[] sheen_rgba;
	bool has_clearcoat;
	bool has_clearcoat_texture;
	float clearcoat_factor;
	float clearcoat_roughness_factor;
	char[] clearcoat_rgb;
	bool has_clearcoat_normal;
	char[] clearcoat_normal_rgb;
	bool has_anisotropy;
	bool has_anisotropy_texture;
	float anisotropy_strength;
	float anisotropy_rotation;
	char[] anisotropy_rgb;
	bool has_specular;
	bool has_specular_texture;
	float specular_factor;
	Vec3f specular_color_factor;
	char[] specular_rgba;
	bool has_transmission;
	bool has_transmission_texture;
	float transmission_factor;
	bool has_volume;
	bool has_thickness_texture;
	float thickness_factor;
	char[] transmission_volume_rgb;
}

fn void FlipbookCellExt.free(&self, Allocator allocator)
{
	if (self.sheen_rgba.len > 0) alloc::free(allocator, self.sheen_rgba);
	if (self.clearcoat_rgb.len > 0) alloc::free(allocator, self.clearcoat_rgb);
	if (self.clearcoat_normal_rgb.len > 0) alloc::free(allocator, self.clearcoat_normal_rgb);
	if (self.anisotropy_rgb.len > 0) alloc::free(allocator, self.anisotropy_rgb);
	if (self.specular_rgba.len > 0) alloc::free(allocator, self.specular_rgba);
	if (self.transmission_volume_rgb.len > 0) alloc::free(allocator, self.transmission_volume_rgb);
	*self = {};
}

fn FlipbookCellExt steal_cell_extensions(BakedPbrTextures* cell) @private
{
	FlipbookCellExt ext = {
		.has_sheen = cell.has_sheen,
		.has_sheen_texture = cell.has_sheen_texture,
		.sheen_color_factor = cell.sheen_color_factor,
		.sheen_roughness_factor = cell.sheen_roughness_factor,
		.sheen_rgba = cell.sheen_rgba,
		.has_clearcoat = cell.has_clearcoat,
		.has_clearcoat_texture = cell.has_clearcoat_texture,
		.clearcoat_factor = cell.clearcoat_factor,
		.clearcoat_roughness_factor = cell.clearcoat_roughness_factor,
		.clearcoat_rgb = cell.clearcoat_rgb,
		.has_clearcoat_normal = cell.has_clearcoat_normal,
		.clearcoat_normal_rgb = cell.clearcoat_normal_rgb,
		.has_anisotropy = cell.has_anisotropy,
		.has_anisotropy_texture = cell.has_anisotropy_texture,
		.anisotropy_strength = cell.anisotropy_strength,
		.anisotropy_rotation = cell.anisotropy_rotation,
		.anisotropy_rgb = cell.anisotropy_rgb,
		.has_specular = cell.has_specular,
		.has_specular_texture = cell.has_specular_texture,
		.specular_factor = cell.specular_factor,
		.specular_color_factor = cell.specular_color_factor,
		.specular_rgba = cell.specular_rgba,
		.has_transmission = cell.has_transmission,
		.has_transmission_texture = cell.has_transmission_texture,
		.transmission_factor = cell.transmission_factor,
		.has_volume = cell.has_volume,
		.has_thickness_texture = cell.has_thickness_texture,
		.thickness_factor = cell.thickness_factor,
		.transmission_volume_rgb = cell.transmission_volume_rgb,
	};
	cell.sheen_rgba = {};
	cell.clearcoat_rgb = {};
	cell.clearcoat_normal_rgb = {};
	cell.anisotropy_rgb = {};
	cell.specular_rgba = {};
	cell.transmission_volume_rgb = {};
	return ext;
}

fn void blit_cell_bytes(
	char[] dst,
	uint dst_w,
	char[] src,
	uint cell_w,
	uint cell_h,
	uint cx0,
	uint cy0,
	sz channels) @private
{
	sz row_bytes = (sz)cell_w * channels;
	for (uint y = 0; y < cell_h; y++)
	{
		sz dst_off = ((sz)(cy0 + y) * (sz)dst_w + (sz)cx0) * channels;
		sz src_off = (sz)y * row_bytes;
		dst[dst_off : row_bytes] = src[src_off : row_bytes];
	}
}

fn void fill_cell_bytes3(
	char[] dst,
	uint dst_w,
	uint cell_w,
	uint cell_h,
	uint cx0,
	uint cy0,
	char c0,
	char c1,
	char c2) @private
{
	for (uint y = 0; y < cell_h; y++)
	{
		sz row_off = ((sz)(cy0 + y) * (sz)dst_w + (sz)cx0) * 3;
		for (uint x = 0; x < cell_w; x++)
		{
			sz o = row_off + (sz)x * 3;
			dst[o + 0] = c0;
			dst[o + 1] = c1;
			dst[o + 2] = c2;
		}
	}
}

fn void fill_cell_bytes4(
	char[] dst,
	uint dst_w,
	uint cell_w,
	uint cell_h,
	uint cx0,
	uint cy0,
	char c0,
	char c1,
	char c2,
	char c3) @private
{
	for (uint y = 0; y < cell_h; y++)
	{
		sz row_off = ((sz)(cy0 + y) * (sz)dst_w + (sz)cx0) * 4;
		for (uint x = 0; x < cell_w; x++)
		{
			sz o = row_off + (sz)x * 4;
			dst[o + 0] = c0;
			dst[o + 1] = c1;
			dst[o + 2] = c2;
			dst[o + 3] = c3;
		}
	}
}

fn void blit_cell_vec3f(
	Vec3f[] dst,
	uint dst_w,
	Vec3f[] src,
	uint cell_w,
	uint cell_h,
	uint cx0,
	uint cy0) @private
{
	for (uint y = 0; y < cell_h; y++)
	{
		sz dst_off = (sz)(cy0 + y) * (sz)dst_w + (sz)cx0;
		sz src_off = (sz)y * (sz)cell_w;
		dst[dst_off : (sz)cell_w] = src[src_off : (sz)cell_w];
	}
}

fn void merge_flipbook_extensions(
	BakedPbrTextures* out,
	FlipbookCellExt[] exts,
	uint cols,
	uint cell_w,
	uint cell_h,
	Allocator allocator) @private
{
	const float TOL = 1.0f / 255.0f;
	uint atlas_w = out.width;
	sz atlas_count = (sz)atlas_w * (sz)out.height;

	bool any_sheen = false;
	bool sheen_tex = false;
	bool any_cc = false;
	bool cc_tex = false;
	bool any_cc_norm = false;
	bool any_aniso = false;
	bool aniso_tex = false;
	bool any_spec = false;
	bool spec_tex = false;
	bool any_trans = false;
	bool trans_tex = false;
	bool any_vol = false;
	bool thick_tex = false;
	float thick_max = 0.0f;

	FlipbookCellExt first = exts[0];
	foreach (e : exts)
	{
		if (e.has_sheen) any_sheen = true;
		if (e.has_sheen_texture
			|| e.has_sheen != first.has_sheen
			|| math::abs(e.sheen_color_factor.x - first.sheen_color_factor.x) > TOL
			|| math::abs(e.sheen_color_factor.y - first.sheen_color_factor.y) > TOL
			|| math::abs(e.sheen_color_factor.z - first.sheen_color_factor.z) > TOL
			|| math::abs(e.sheen_roughness_factor - first.sheen_roughness_factor) > TOL)
		{
			sheen_tex = true;
		}

		if (e.has_clearcoat) any_cc = true;
		if (e.has_clearcoat_texture
			|| e.has_clearcoat != first.has_clearcoat
			|| math::abs(e.clearcoat_factor - first.clearcoat_factor) > TOL
			|| math::abs(e.clearcoat_roughness_factor - first.clearcoat_roughness_factor) > TOL)
		{
			cc_tex = true;
		}

		if (e.has_clearcoat_normal) any_cc_norm = true;

		if (e.has_anisotropy) any_aniso = true;
		if (e.has_anisotropy_texture
			|| e.has_anisotropy != first.has_anisotropy
			|| math::abs(e.anisotropy_strength - first.anisotropy_strength) > TOL
			|| math::abs(e.anisotropy_rotation - first.anisotropy_rotation) > 1e-3f)
		{
			aniso_tex = true;
		}

		if (e.has_specular) any_spec = true;
		if (e.has_specular_texture
			|| e.has_specular != first.has_specular
			|| math::abs(e.specular_factor - first.specular_factor) > TOL
			|| math::abs(e.specular_color_factor.x - first.specular_color_factor.x) > TOL
			|| math::abs(e.specular_color_factor.y - first.specular_color_factor.y) > TOL
			|| math::abs(e.specular_color_factor.z - first.specular_color_factor.z) > TOL)
		{
			spec_tex = true;
		}

		if (e.has_transmission) any_trans = true;
		if (e.has_transmission_texture
			|| e.has_transmission != first.has_transmission
			|| math::abs(e.transmission_factor - first.transmission_factor) > TOL)
		{
			trans_tex = true;
		}

		if (e.has_volume) any_vol = true;
		if (e.thickness_factor > thick_max) thick_max = e.thickness_factor;
		if (e.has_thickness_texture
			|| math::abs(e.thickness_factor - first.thickness_factor) > math::max(1e-4f, first.thickness_factor * TOL))
		{
			thick_tex = true;
		}
	}

	if (any_sheen)
	{
		out.has_sheen = true;
		if (!sheen_tex)
		{
			out.has_sheen_texture = false;
			out.sheen_color_factor = first.sheen_color_factor;
			out.sheen_roughness_factor = first.sheen_roughness_factor;
		}
		else
		{
			out.has_sheen_texture = true;
			out.sheen_color_factor = { 1.0f, 1.0f, 1.0f };
			out.sheen_roughness_factor = 1.0f;
			out.sheen_rgba = alloc::new_array(allocator, char, atlas_count * 4);
			foreach (f, &e : exts)
			{
				uint cx0 = ((uint)f % cols) * cell_w;
				uint cy0 = ((uint)f / cols) * cell_h;
				if (e.has_sheen_texture && e.sheen_rgba.len >= (sz)cell_w * (sz)cell_h * 4)
				{
					blit_cell_bytes(out.sheen_rgba, atlas_w, e.sheen_rgba, cell_w, cell_h, cx0, cy0, 4);
				}
				else if (e.has_sheen)
				{
					fill_cell_bytes4(
						out.sheen_rgba, atlas_w, cell_w, cell_h, cx0, cy0,
						float_to_u8(e.sheen_color_factor.x),
						float_to_u8(e.sheen_color_factor.y),
						float_to_u8(e.sheen_color_factor.z),
						float_to_u8(e.sheen_roughness_factor));
				}
			}
		}
	}

	if (any_cc)
	{
		out.has_clearcoat = true;
		if (!cc_tex)
		{
			out.has_clearcoat_texture = false;
			out.clearcoat_factor = first.clearcoat_factor;
			out.clearcoat_roughness_factor = first.clearcoat_roughness_factor;
		}
		else
		{
			out.has_clearcoat_texture = true;
			out.clearcoat_factor = 1.0f;
			out.clearcoat_roughness_factor = 1.0f;
			out.clearcoat_rgb = alloc::new_array(allocator, char, atlas_count * 3);
			foreach (f, &e : exts)
			{
				uint cx0 = ((uint)f % cols) * cell_w;
				uint cy0 = ((uint)f / cols) * cell_h;
				if (e.has_clearcoat_texture && e.clearcoat_rgb.len >= (sz)cell_w * (sz)cell_h * 3)
				{
					blit_cell_bytes(out.clearcoat_rgb, atlas_w, e.clearcoat_rgb, cell_w, cell_h, cx0, cy0, 3);
				}
				else if (e.has_clearcoat)
				{
					fill_cell_bytes3(
						out.clearcoat_rgb, atlas_w, cell_w, cell_h, cx0, cy0,
						float_to_u8(e.clearcoat_factor),
						float_to_u8(e.clearcoat_roughness_factor),
						0);
				}
			}
		}
	}

	if (any_cc_norm)
	{
		out.has_clearcoat_normal = true;
		out.clearcoat_normal_rgb = alloc::new_array(allocator, char, atlas_count * 3);
		foreach (f, &e : exts)
		{
			uint cx0 = ((uint)f % cols) * cell_w;
			uint cy0 = ((uint)f / cols) * cell_h;
			if (e.has_clearcoat_normal && e.clearcoat_normal_rgb.len >= (sz)cell_w * (sz)cell_h * 3)
			{
				blit_cell_bytes(out.clearcoat_normal_rgb, atlas_w, e.clearcoat_normal_rgb, cell_w, cell_h, cx0, cy0, 3);
			}
			else
			{
				fill_cell_bytes3(out.clearcoat_normal_rgb, atlas_w, cell_w, cell_h, cx0, cy0, 128, 128, 255);
			}
		}
	}

	if (any_aniso)
	{
		out.has_anisotropy = true;
		if (!aniso_tex)
		{
			out.has_anisotropy_texture = false;
			out.anisotropy_strength = first.anisotropy_strength;
			out.anisotropy_rotation = first.anisotropy_rotation;
		}
		else
		{
			out.has_anisotropy_texture = true;
			out.anisotropy_strength = 1.0f;
			out.anisotropy_rotation = 0.0f;
			out.anisotropy_rgb = alloc::new_array(allocator, char, atlas_count * 3);
			foreach (f, &e : exts)
			{
				uint cx0 = ((uint)f % cols) * cell_w;
				uint cy0 = ((uint)f / cols) * cell_h;
				if (e.has_anisotropy_texture && e.anisotropy_rgb.len >= (sz)cell_w * (sz)cell_h * 3)
				{
					blit_cell_bytes(out.anisotropy_rgb, atlas_w, e.anisotropy_rgb, cell_w, cell_h, cx0, cy0, 3);
				}
				else if (e.has_anisotropy)
				{
					float cr = math::cos(e.anisotropy_rotation);
					float sr = math::sin(e.anisotropy_rotation);
					fill_cell_bytes3(
						out.anisotropy_rgb, atlas_w, cell_w, cell_h, cx0, cy0,
						math::abs(cr) < 1e-5f ? 128 : float_to_u8(cr * 0.5f + 0.5f),
						math::abs(sr) < 1e-5f ? 128 : float_to_u8(sr * 0.5f + 0.5f),
						float_to_u8(e.anisotropy_strength));
				}
				else
				{
					fill_cell_bytes3(out.anisotropy_rgb, atlas_w, cell_w, cell_h, cx0, cy0, 255, 128, 0);
				}
			}
		}
	}

	if (any_spec)
	{
		out.has_specular = true;
		if (!spec_tex)
		{
			out.has_specular_texture = false;
			out.specular_factor = first.specular_factor;
			out.specular_color_factor = first.specular_color_factor;
		}
		else
		{
			out.has_specular_texture = true;
			out.specular_factor = 1.0f;
			out.specular_color_factor = { 1.0f, 1.0f, 1.0f };
			out.specular_rgba = alloc::new_array(allocator, char, atlas_count * 4);
			foreach (f, &e : exts)
			{
				uint cx0 = ((uint)f % cols) * cell_w;
				uint cy0 = ((uint)f / cols) * cell_h;
				if (e.has_specular_texture && e.specular_rgba.len >= (sz)cell_w * (sz)cell_h * 4)
				{
					blit_cell_bytes(out.specular_rgba, atlas_w, e.specular_rgba, cell_w, cell_h, cx0, cy0, 4);
				}
				else if (e.has_specular)
				{
					fill_cell_bytes4(
						out.specular_rgba, atlas_w, cell_w, cell_h, cx0, cy0,
						float_to_u8(e.specular_color_factor.x),
						float_to_u8(e.specular_color_factor.y),
						float_to_u8(e.specular_color_factor.z),
						float_to_u8(e.specular_factor));
				}
				else
				{
					fill_cell_bytes4(out.specular_rgba, atlas_w, cell_w, cell_h, cx0, cy0, 255, 255, 255, 255);
				}
			}
		}
	}

	if (any_trans)
	{
		out.has_transmission = true;
		if (!trans_tex)
		{
			out.has_transmission_texture = false;
			out.transmission_factor = first.transmission_factor;
		}
		else
		{
			out.has_transmission_texture = true;
			out.transmission_factor = 1.0f;
		}
	}

	bool has_thick_val = any_vol && thick_max > 1e-5f;
	out.has_volume = any_vol;
	if (has_thick_val)
	{
		if (!thick_tex)
		{
			out.has_thickness_texture = false;
			out.thickness_factor = first.thickness_factor;
		}
		else
		{
			out.has_thickness_texture = true;
			out.thickness_factor = thick_max;
		}
	}

	if (out.has_transmission_texture || out.has_thickness_texture)
	{
		out.transmission_volume_rgb = alloc::new_array(allocator, char, atlas_count * 3);
		char def_r = out.has_transmission ? float_to_u8(out.transmission_factor) : 0;
		char def_g = has_thick_val ? 255 : 0;
		float inv_thick = (out.has_thickness_texture && thick_max > 1e-6f) ? (1.0f / thick_max) : 0.0f;
		foreach (f, &e : exts)
		{
			uint cx0 = ((uint)f % cols) * cell_w;
			uint cy0 = ((uint)f / cols) * cell_h;
			bool has_cell_tv = (e.has_transmission_texture || e.has_thickness_texture)
				&& e.transmission_volume_rgb.len >= (sz)cell_w * (sz)cell_h * 3;
			for (uint y = 0; y < cell_h; y++)
			{
				sz dst_row = ((sz)(cy0 + y) * (sz)atlas_w + (sz)cx0) * 3;
				sz src_row = (sz)y * (sz)cell_w * 3;
				for (uint x = 0; x < cell_w; x++)
				{
					sz dst_o = dst_row + (sz)x * 3;
					sz src_o = src_row + (sz)x * 3;
					char r_val = out.has_transmission_texture
						? (has_cell_tv && e.has_transmission_texture
							? e.transmission_volume_rgb[src_o + 0]
							: (e.has_transmission ? float_to_u8(e.transmission_factor) : 0))
						: def_r;
					char g_val;
					if (out.has_thickness_texture)
					{
						float raw_th = (has_cell_tv && e.has_thickness_texture)
							? ((float)e.transmission_volume_rgb[src_o + 1] / 255.0f) * e.thickness_factor
							: e.thickness_factor;
						g_val = float_to_u8(raw_th * inv_thick);
					}
					else
					{
						g_val = def_g;
					}
					out.transmission_volume_rgb[dst_o + 0] = r_val;
					out.transmission_volume_rgb[dst_o + 1] = g_val;
					out.transmission_volume_rgb[dst_o + 2] = 0;
				}
			}
		}
	}
}

<*
 Synthesize a multi-frame procedural sprite-sheet / flipbook PBR texture atlas.

 Evaluates each cell independently at `(cell_w, cell_h)` with `time` stepping from `0.0`
 across `cols * rows` frames (`k / (N - 1)` when `loop == false` so the final frame hits `1.0`,
 or `k / N` when `loop == true` for seamless cycle wrap) and packs them into an
 `atlas_w x atlas_h` sheet with zero cross-cell normal or spatial-pass bleed.

 @param [&in] prog : "Compiled procedural PBR program (typically referencing `time`)"
 @param res : "Target total atlas resolution before integer cell rounding (`> 0`, default `512`)"
 @param cols : "Horizontal frame count (`>= 1`, default `4`)"
 @param rows : "Vertical frame count (`>= 1`, default `4`)"
 @param loop : "True for seamless loop timing `k / N`; false for `k / (N - 1)` ending at `1.0`"
 @param opts : "Bump strength, worker thread count, and dielectric albedo AO options"
 @param [&inout] allocator : "Owner allocator for returned pixel buffers"
 @require res > 0 : "Flipbook resolution must be positive"
 @require cols >= 1 && rows >= 1 : "Flipbook grid dimensions must be at least 1"

 @return "Synthesized flipbook texture set. Caller releases with `BakedPbrTextures.free()`"
*>
fn BakedPbrTextures synthesize_flipbook_pbr(
	TexProgram* prog,
	uint res = 512,
	uint cols = 4,
	uint rows = 4,
	bool loop = false,
	SynthOptions opts = {},
	Allocator allocator = mem)
{
	uint cell_w = math::max(1u, res / cols);
	uint cell_h = math::max(1u, res / rows);
	uint atlas_w = cell_w * cols;
	uint atlas_h = cell_h * rows;
	sz cell_count = (sz)cell_w * (sz)cell_h;
	sz atlas_count = (sz)atlas_w * (sz)atlas_h;
	uint total_frames = cols * rows;

	BakedMaps cell_maps;
	init_tile_plane_maps(&cell_maps, cell_w, cell_h, allocator);
	defer cell_maps.free();

	Vec3f[] cell_hdr = alloc::new_array(allocator, Vec3f, cell_count);
	defer alloc::free(allocator, cell_hdr);
	Vec3f[] atlas_hdr = alloc::new_array(allocator, Vec3f, atlas_count);
	defer alloc::free(allocator, atlas_hdr);

	FlipbookCellExt[] exts = alloc::new_array(allocator, FlipbookCellExt, (sz)total_frames);
	defer
	{
		foreach (&e : exts) e.free(allocator);
		alloc::free(allocator, exts);
	}

	bool prog_auto_fb_scale = !prog.has_uv_scale && (prog.flipbook_cols > 1 || prog.flipbook_rows > 1);
	bool use_prog_uv_scale = prog.has_uv_scale
		|| (!prog_auto_fb_scale
			&& (prog.uv_scale.x != 0.0f || prog.uv_scale.y != 0.0f)
			&& (math::abs(prog.uv_scale.x - 1.0f) > 1e-6f || math::abs(prog.uv_scale.y - 1.0f) > 1e-6f));

	BakedPbrTextures out = {
		.allocator = allocator,
		.width = atlas_w,
		.height = atlas_h,
		.albedo_rgba = alloc::new_array(allocator, char, atlas_count * 4),
		.orm_rgb = alloc::new_array(allocator, char, atlas_count * 3),
		.normal_rgb = alloc::new_array(allocator, char, atlas_count * 3),
		.tileable = true,
		.flipbook_cols = cols,
		.flipbook_rows = rows,
		.flipbook_loop = loop,
		.uv_scale = use_prog_uv_scale
			? prog.uv_scale
			: (Vec2f){ 1.0f / (float)cols, 1.0f / (float)rows },
		.uv_offset = prog.uv_offset,
		.uv_rot = prog.uv_rot,
		.ktx_hint = prog.ktx_hint,
		.has_ior = prog.has_ior && math::abs(prog.ior - 1.5f) > 1e-5f,
		.ior = (prog.has_ior && math::abs(prog.ior - 1.5f) > 1e-5f) ? prog.ior : 1.5f,
		.unlit = prog.unlit,
		.specular_factor = 1.0f,
		.specular_color_factor = { 1.0f, 1.0f, 1.0f },
		.attenuation_color = prog.has_attenuation ? prog.attenuation_color : (Vec3f){ 1.0f, 1.0f, 1.0f },
		.attenuation_distance = prog.has_attenuation ? prog.attenuation_distance : 0.0f,
		.dispersion = math::is_finite(prog.dispersion) ? math::max(0.0f, prog.dispersion) : 0.0f,
		.double_sided = prog.double_sided,
	};

	bool global_has_emissive = false;
	float global_peak_emissive = 0.0f;

	for (uint f = 0; f < total_frames; f++)
	{
		uint r = f / cols;
		uint c = f % cols;
		uint cx0 = c * cell_w;
		uint cy0 = r * cell_h;

		float frame_time = total_frames <= 1
			? 0.0f
			: (loop ? (float)f / (float)total_frames : (float)f / (float)(total_frames - 1));
		cell_maps.time = frame_time;

		BakedPbrTextures cell = synthesize_pbr_impl(&cell_maps, prog, {}, opts, allocator, null, cell_hdr);
		if (cell.has_alpha) out.has_alpha = true;
		if (cell.has_emissive)
		{
			global_has_emissive = true;
			if (cell.emissive_strength > global_peak_emissive) global_peak_emissive = cell.emissive_strength;
			blit_cell_vec3f(atlas_hdr, atlas_w, cell_hdr, cell_w, cell_h, cx0, cy0);
		}

		blit_cell_bytes(out.albedo_rgba, atlas_w, cell.albedo_rgba, cell_w, cell_h, cx0, cy0, 4);
		blit_cell_bytes(out.orm_rgb, atlas_w, cell.orm_rgb, cell_w, cell_h, cx0, cy0, 3);
		blit_cell_bytes(out.normal_rgb, atlas_w, cell.normal_rgb, cell_w, cell_h, cx0, cy0, 3);

		exts[(sz)f] = steal_cell_extensions(&cell);
		cell.free();
	}

	merge_flipbook_extensions(&out, exts, cols, cell_w, cell_h, allocator);

	if (global_has_emissive)
	{
		out.has_emissive = true;
		out.emissive_strength = global_peak_emissive > 1.0f ? global_peak_emissive : 1.0f;
		float inv_peak = global_peak_emissive > 1.0f ? (1.0f / global_peak_emissive) : 1.0f;
		out.emissive_rgb = alloc::new_array(allocator, char, atlas_count * 3);
		for (sz idx = 0; idx < atlas_count; idx++)
		{
			Vec3f e = atlas_hdr[idx] * inv_peak;
			sz o3 = idx * 3;
			out.emissive_rgb[o3 + 0] = float_to_u8(e.x);
			out.emissive_rgb[o3 + 1] = float_to_u8(e.y);
			out.emissive_rgb[o3 + 2] = float_to_u8(e.z);
		}
	}

	return out;
}

fn char[] copy_ktx_passthrough(char[] raw, Allocator allocator) @private
{
	if (raw.len == 0) return {};
	char[] out = alloc::new_array(allocator, char, raw.len);
	out[..] = raw[..];
	return out;
}

fn char[] resample_tex_rgba(TexImage* src, uint dst_w, uint dst_h, Allocator allocator) @private
{
	if (src.width == dst_w && src.height == dst_h)
	{
		char[] out = alloc::new_array(allocator, char, src.rgba.len);
		out[..] = src.rgba[..];
		return out;
	}
	Image tmp = {
		.width = src.width,
		.height = src.height,
		.bit_depth = 8,
		.format = RGBA,
		.pixels = src.rgba,
	};
	Image resized = tmp.resize(dst_w, dst_h, allocator);
	return resized.pixels;
}

fn char extract_u8_channel(char[] rgba, sz px_off, int chan) @private @inline
{
	switch (chan)
	{
		case 1: return rgba[px_off + 0];
		case 2: return rgba[px_off + 1];
		case 3: return rgba[px_off + 2];
		case 4: return rgba[px_off + 3];
		default:
			float r = (float)rgba[px_off + 0];
			float g = (float)rgba[px_off + 1];
			float b = (float)rgba[px_off + 2];
			return (char)math::clamp(math::floor(r * 0.2126f + g * 0.7152f + b * 0.0722f + 0.5f), 0.0f, 255.0f);
	}
}

<*
 Assemble a native-resolution `BakedPbrTextures` directly from an unmodified `load_mat(...)` program.

 Preserves single-layer 2D KTX2 passthrough blobs verbatim so `.glb` export avoids lossy
 recompression, unpacks multi-layer KTX2 (`three.layers`) and separate PBR maps into standard
 glTF albedo/ORM/normal/emissive buffers, and omits dummy ORM or normal maps when absent.

 @param [&in] prog : "Compiled `load_mat(...)` texture program with `prog.direct.enabled == true`"
 @param [&inout] allocator : "Owner allocator for the returned texture buffers"
 @require prog.direct.enabled : "Program must have direct texture bindings enabled"

 @return "Direct native-resolution `BakedPbrTextures`. Caller releases with `BakedPbrTextures.free()`"
*>
fn BakedPbrTextures synthesize_direct_pbr(TexProgram* prog, Allocator allocator = mem)
{
	DirectTexDesc d = prog.direct;
	TexImage[] imgs = prog.images.array_view();

	uint w = 0;
	uint h = 0;
	int[8] cand = { d.albedo_img, d.normal_img, d.orm_img, d.rough_img, d.metal_img, d.ao_img, d.emissive_img, d.height_img };
	foreach (ci : cand)
	{
		if (ci >= 0 && (sz)ci < imgs.len && imgs[(sz)ci].width > 0 && imgs[(sz)ci].height > 0)
		{
			w = imgs[(sz)ci].width;
			h = imgs[(sz)ci].height;
			break;
		}
	}
	if (w == 0 || h == 0)
	{
		w = 4;
		h = 4;
	}

	sz count = (sz)w * (sz)h;
	BakedPbrTextures out = {
		.allocator = allocator,
		.width = w,
		.height = h,
		.tileable = prog.tileable,
		.uv_scale = (prog.uv_scale.x != 0.0f || prog.uv_scale.y != 0.0f) ? prog.uv_scale : (Vec2f){ 1.0f, 1.0f },
		.uv_offset = prog.uv_offset,
		.uv_rot = prog.uv_rot,
		.ktx_hint = prog.ktx_hint,
		.has_ior = prog.has_ior,
		.ior = prog.has_ior ? prog.ior : 1.5f,
		.unlit = prog.unlit,
		.specular_factor = 1.0f,
		.specular_color_factor = { 1.0f, 1.0f, 1.0f },
		.attenuation_color = { 1.0f, 1.0f, 1.0f },
		.dispersion = prog.dispersion,
		.double_sided = prog.double_sided,
		.is_direct = true,
		.direct_roughness = math::clamp(d.rough_factor, 0.02f, 1.0f),
		.direct_metallic = math::clamp(d.metal_factor, 0.0f, 1.0f),
		.direct_normal_scale = d.normal_strength > 0.0f ? d.normal_strength : 1.0f,
		.has_base_color_tint = d.has_tint,
		.base_color_tint = d.has_tint ? d.tint_srgb : (Vec3f){ 1.0f, 1.0f, 1.0f },
		.bump_strength = 1.0f,
	};

	if (d.albedo_img >= 0 && (sz)d.albedo_img < imgs.len)
	{
		out.albedo_rgba = resample_tex_rgba(&imgs[(sz)d.albedo_img], w, h, allocator);
		if (d.has_alpha_override)
		{
			char a8 = float_to_u8(d.alpha_override);
			for (sz i = 0; i < count; i++) out.albedo_rgba[i * 4 + 3] = a8;
			out.has_alpha = a8 < 255;
		}
		else if (!d.albedo_has_alpha)
		{
			for (sz i = 0; i < count; i++) out.albedo_rgba[i * 4 + 3] = 255;
			out.has_alpha = false;
		}
		else
		{
			for (sz i = 0; i < count; i++)
			{
				if (out.albedo_rgba[i * 4 + 3] < 255)
				{
					out.has_alpha = true;
					break;
				}
			}
		}
		if (d.albedo_passthrough)
		{
			out.raw_albedo_ktx2 = copy_ktx_passthrough(imgs[(sz)d.albedo_img].raw_ktx2, allocator);
		}
	}
	else
	{
		out.albedo_rgba = alloc::new_array(allocator, char, count * 4);
		char a8 = d.has_alpha_override ? float_to_u8(d.alpha_override) : 255;
		out.has_alpha = a8 < 255;
		for (sz i = 0; i < count; i++)
		{
			out.albedo_rgba[i * 4 + 0] = 255;
			out.albedo_rgba[i * 4 + 1] = 255;
			out.albedo_rgba[i * 4 + 2] = 255;
			out.albedo_rgba[i * 4 + 3] = a8;
		}
	}

	bool has_orm_src = d.orm_img >= 0 || d.ao_img >= 0 || d.rough_img >= 0 || d.metal_img >= 0;
	if (!has_orm_src)
	{
		out.omit_orm = true;
	}
	else
	{
		out.orm_rgb = alloc::new_array(allocator, char, count * 3);
		char def_ao = float_to_u8(d.ao_factor);
		char def_r = float_to_u8(math::clamp(d.rough_factor, 0.02f, 1.0f));
		char def_m = float_to_u8(d.metal_factor);

		@pool()
		{
			char[] orm_px = (d.orm_img >= 0 && (sz)d.orm_img < imgs.len) ? resample_tex_rgba(&imgs[(sz)d.orm_img], w, h, tmem) : {};
			char[] ao_px = (d.ao_img >= 0 && (sz)d.ao_img < imgs.len) ? resample_tex_rgba(&imgs[(sz)d.ao_img], w, h, tmem) : {};
			char[] r_px = (d.rough_img >= 0 && (sz)d.rough_img < imgs.len) ? resample_tex_rgba(&imgs[(sz)d.rough_img], w, h, tmem) : {};
			char[] m_px = (d.metal_img >= 0 && (sz)d.metal_img < imgs.len) ? resample_tex_rgba(&imgs[(sz)d.metal_img], w, h, tmem) : {};

			for (sz i = 0; i < count; i++)
			{
				sz o4 = i * 4;
				sz o3 = i * 3;
				char ao_v = orm_px.len > 0 ? orm_px[o4 + 0] : def_ao;
				char r_v  = orm_px.len > 0 ? orm_px[o4 + 1] : def_r;
				char m_v  = orm_px.len > 0 ? orm_px[o4 + 2] : def_m;
				if (ao_px.len > 0) ao_v = extract_u8_channel(ao_px, o4, d.ao_chan);
				if (r_px.len > 0)  r_v  = extract_u8_channel(r_px, o4, d.rough_chan);
				if (m_px.len > 0)  m_v  = extract_u8_channel(m_px, o4, d.metal_chan);
				out.orm_rgb[o3 + 0] = ao_v;
				out.orm_rgb[o3 + 1] = r_v;
				out.orm_rgb[o3 + 2] = m_v;
			}
		};

		if (d.orm_passthrough && d.orm_img >= 0 && (sz)d.orm_img < imgs.len)
		{
			out.raw_orm_ktx2 = copy_ktx_passthrough(imgs[(sz)d.orm_img].raw_ktx2, allocator);
		}
	}

	if (d.normal_img >= 0 && (sz)d.normal_img < imgs.len)
	{
		out.normal_rgb = alloc::new_array(allocator, char, count * 3);
		@pool()
		{
			char[] n_px = resample_tex_rgba(&imgs[(sz)d.normal_img], w, h, tmem);
			for (sz i = 0; i < count; i++)
			{
				sz o4 = i * 4;
				sz o3 = i * 3;
				out.normal_rgb[o3 + 0] = n_px[o4 + 0];
				out.normal_rgb[o3 + 1] = d.normal_flip_y ? (char)(255 - (uint)n_px[o4 + 1]) : n_px[o4 + 1];
				out.normal_rgb[o3 + 2] = n_px[o4 + 2];
			}
		};
		if (d.normal_passthrough)
		{
			out.raw_normal_ktx2 = copy_ktx_passthrough(imgs[(sz)d.normal_img].raw_ktx2, allocator);
		}
	}
	else
	{
		out.omit_normal = true;
	}

	if (d.emissive_img >= 0 && (sz)d.emissive_img < imgs.len)
	{
		out.emissive_rgb = alloc::new_array(allocator, char, count * 3);
		@pool()
		{
			char[] e_px = resample_tex_rgba(&imgs[(sz)d.emissive_img], w, h, tmem);
			for (sz i = 0; i < count; i++)
			{
				sz o4 = i * 4;
				sz o3 = i * 3;
				out.emissive_rgb[o3 + 0] = e_px[o4 + 0];
				out.emissive_rgb[o3 + 1] = e_px[o4 + 1];
				out.emissive_rgb[o3 + 2] = e_px[o4 + 2];
			}
		};
		out.has_emissive = true;
		out.emissive_strength = d.emissive_strength > 0.0f ? d.emissive_strength : 1.0f;
		if (d.emissive_passthrough)
		{
			out.raw_emissive_ktx2 = copy_ktx_passthrough(imgs[(sz)d.emissive_img].raw_ktx2, allocator);
		}
	}

	if (d.height_img >= 0 && (sz)d.height_img < imgs.len && d.bump_distance > 0.0f)
	{
		out.height_gray = alloc::new_array(allocator, char, count);
		@pool()
		{
			char[] h_px = resample_tex_rgba(&imgs[(sz)d.height_img], w, h, tmem);
			for (sz i = 0; i < count; i++)
			{
				out.height_gray[i] = extract_u8_channel(h_px, i * 4, d.height_chan);
			}
		};
		out.has_height = true;
		out.bump_distance = d.bump_distance;
		out.bump_strength = d.bump_strength;
		if (d.height_passthrough)
		{
			out.raw_height_ktx2 = copy_ktx_passthrough(imgs[(sz)d.height_img].raw_ktx2, allocator);
		}
	}

	return out;
}

<*
 Write synthesized PBR texture buffers as PNG files into `dir`.

 Writes `<dir>/<prefix>albedo.png`, `orm.png`, `normal.png`, and optional `emissive.png`,
 `sheen.png`, `clearcoat.png`, `clearcoat_normal.png`, `anisotropy.png`, `specular.png`,
 and `transmission_volume.png` when present. Creates `dir` recursively if it does not yet exist.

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

		if (tex.orm_rgb.len >= (sz)tex.width * (sz)tex.height * 3)
		{
			Image orm_img = {
				.width = tex.width,
				.height = tex.height,
				.bit_depth = 8,
				.format = RGB,
				.pixels = tex.orm_rgb,
			};
			image::png::save_file(&orm_img, string::tformat("%s/%s%s", clean_dir, prefix, "orm.png"))!;
		}

		if (tex.normal_rgb.len >= (sz)tex.width * (sz)tex.height * 3)
		{
			Image normal_img = {
				.width = tex.width,
				.height = tex.height,
				.bit_depth = 8,
				.format = RGB,
				.pixels = tex.normal_rgb,
			};
			image::png::save_file(&normal_img, string::tformat("%s/%s%s", clean_dir, prefix, "normal.png"))!;
		}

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

		if (tex.has_sheen_texture && tex.sheen_rgba.len >= (sz)tex.width * (sz)tex.height * 4)
		{
			Image sheen_img = {
				.width = tex.width,
				.height = tex.height,
				.bit_depth = 8,
				.format = RGBA,
				.pixels = tex.sheen_rgba,
			};
			image::png::save_file(&sheen_img, string::tformat("%s/%s%s", clean_dir, prefix, "sheen.png"))!;
		}

		if (tex.has_clearcoat_texture && tex.clearcoat_rgb.len >= (sz)tex.width * (sz)tex.height * 3)
		{
			Image cc_img = {
				.width = tex.width,
				.height = tex.height,
				.bit_depth = 8,
				.format = RGB,
				.pixels = tex.clearcoat_rgb,
			};
			image::png::save_file(&cc_img, string::tformat("%s/%s%s", clean_dir, prefix, "clearcoat.png"))!;
		}

		if (tex.has_clearcoat_normal && tex.clearcoat_normal_rgb.len >= (sz)tex.width * (sz)tex.height * 3)
		{
			Image ccn_img = {
				.width = tex.width,
				.height = tex.height,
				.bit_depth = 8,
				.format = RGB,
				.pixels = tex.clearcoat_normal_rgb,
			};
			image::png::save_file(&ccn_img, string::tformat("%s/%s%s", clean_dir, prefix, "clearcoat_normal.png"))!;
		}

		if (tex.has_anisotropy_texture && tex.anisotropy_rgb.len >= (sz)tex.width * (sz)tex.height * 3)
		{
			Image aniso_img = {
				.width = tex.width,
				.height = tex.height,
				.bit_depth = 8,
				.format = RGB,
				.pixels = tex.anisotropy_rgb,
			};
			image::png::save_file(&aniso_img, string::tformat("%s/%s%s", clean_dir, prefix, "anisotropy.png"))!;
		}

		if (tex.has_specular_texture && tex.specular_rgba.len >= (sz)tex.width * (sz)tex.height * 4)
		{
			Image spec_img = {
				.width = tex.width,
				.height = tex.height,
				.bit_depth = 8,
				.format = RGBA,
				.pixels = tex.specular_rgba,
			};
			image::png::save_file(&spec_img, string::tformat("%s/%s%s", clean_dir, prefix, "specular.png"))!;
		}

		if ((tex.has_transmission_texture || tex.has_thickness_texture)
			&& tex.transmission_volume_rgb.len >= (sz)tex.width * (sz)tex.height * 3)
		{
			Image tv_img = {
				.width = tex.width,
				.height = tex.height,
				.bit_depth = 8,
				.format = RGB,
				.pixels = tex.transmission_volume_rgb,
			};
			image::png::save_file(&tv_img, string::tformat("%s/%s%s", clean_dir, prefix, "transmission_volume.png"))!;
		}

		if (tex.has_height && tex.height_gray.len >= (sz)tex.width * (sz)tex.height)
		{
			Image h_img = {
				.width = tex.width,
				.height = tex.height,
				.bit_depth = 8,
				.format = GRAYSCALE,
				.pixels = tex.height_gray,
			};
			image::png::save_file(&h_img, string::tformat("%s/%s%s", clean_dir, prefix, "height.png"))!;
		}
	};
}
