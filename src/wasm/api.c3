<*
 Freestanding WebAssembly (`wasm32`) C-ABI for evaluating `.kiln` scripts in a browser or Worker.

 Compiles only when the `WASM` feature is active (`c3c build kiln_wasm`). Callers must invoke
 `_initialize()` once after instantiation before calling any export below.
*>
module kiln::wasm @feat(WASM);

import std::collections::list;
import std::core::mem;
import std::math;
import image;
import ktx::basis;
import ktx::codec;
import ktx::container;
import ktx::util;
import kiln::glb;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::preview;
import kiln::tex;

<* ABI version returned by `kiln_abi_version()`. *>
const uint ABI_VERSION = 1;

<* Return codes shared by `kiln_eval_glb`, `kiln_eval_preview_png`, and `kiln_eval_preview_rgba`. *>
constset KilnWasmStatus : inline int
{
	OK           = 0,
	INVALID_ARGS = 1,
	EVAL_ERROR   = 2,
	BAKE_ERROR   = 3,
	OUTPUT_ERROR = 4,
}

<* Feature bitmask passed via `flags` to `kiln_eval_*`. *>
constset KilnWasmFlags : inline uint
{
	BAKE         = 1u << 0,
	SKIP_FLAT    = 1u << 1,
	MERGE_ALL    = 1u << 2,
	QUANTIZE     = 1u << 3,
	CULL_HIDDEN  = 1u << 4,
	SINGLE_ATLAS = 1u << 5,
	WIREFRAME    = 1u << 6,
	SKELETON     = 1u << 7,
	FAST_BAKE    = 1u << 8,
	BATCH_FLAT   = 1u << 9,
	NO_AO        = 1u << 10,
}

<* Embedded glTF texture format codes accepted by `kiln_eval_glb_ex`. *>
constset KilnWasmTexFormat : inline uint
{
	PNG        = 0,
	KTX2       = 1,
	KTX2_UASTC = 2,
	KTX2_ETC1S = 3,
}

<* Feature bitmask passed via `flags` to `kiln_inspect_json`. *>
constset KilnWasmInspectFlags : inline uint
{
	LINT        = 1u << 0,
	CROSS_GROUP = 1u << 1,
	NO_CONTACTS = 1u << 2,
}

char[] g_result;
char[] g_error;
char[] g_info;
tex::BakeCache g_bake_cache;
bool g_bake_cache_ready;

fn tex::BakeCache* ensure_bake_cache() @local
{
	if (!g_bake_cache_ready)
	{
		g_bake_cache.init(mem);
		g_bake_cache_ready = true;
	}
	else if (g_bake_cache.geom_maps.len() + g_bake_cache.transfer_maps.len() > 32)
	{
		g_bake_cache.clear();
	}
	return &g_bake_cache;
}

fn void clear_buf(char[]* buf) @local
{
	if (buf.len > 0) alloc::free(mem, *buf);
	*buf = {};
}

fn void set_buf_copy(char[]* dst, char[] src) @local
{
	clear_buf(dst);
	if (src.len == 0) return;
	char[] out = alloc::new_array(mem, char, src.len);
	out[..] = src[..];
	*dst = out;
}

fn void set_error_str(String msg) @local
{
	set_buf_copy(&g_error, (char[])msg);
}

fn void set_info_str(String msg) @local
{
	set_buf_copy(&g_info, (char[])msg);
}

fn void append_json_escaped(DString* out, String s) @local
{
	out.append_char('"');
	foreach (c : s)
	{
		switch (c)
		{
			case '"':  out.append_string("\\\"");
			case '\\': out.append_string("\\\\");
			case '\b': out.append_string("\\b");
			case '\f': out.append_string("\\f");
			case '\n': out.append_string("\\n");
			case '\r': out.append_string("\\r");
			case '\t': out.append_string("\\t");
			default:
				if (c < 0x20)
				{
					out.appendf("\\u%04x", (uint)c);
				}
				else
				{
					out.append_char(c);
				}
		}
	}
	out.append_char('"');
}

fn void append_warnings_json(DString* out, List {String}* warnings) @local
{
	out.append_char('[');
	if (warnings != null)
	{
		foreach (i, w : *warnings)
		{
			if (i > 0) out.append_char(',');
			append_json_escaped(out, w);
		}
	}
	out.append_char(']');
}

fn double safe_json_num(double v) @local => math::is_finite(v) ? v : 0.0;

fn void append_vec3_json(DString* out, kmath::Vec3d v) @local
{
	out.appendf("[%.4f,%.4f,%.4f]", safe_json_num(v.x), safe_json_num(v.y), safe_json_num(v.z));
}

fn bool inspect_part_matches(String name, String filter) @local
{
	if (filter.len == 0) return true;
	if (name == filter) return true;
	return name.len > filter.len && name[:filter.len] == filter && name[filter.len] == '/';
}

fn bool build_bake_opts_ex(
	uint bake_res,
	uint flags,
	uint ao_samples,
	uint lods,
	float lod_ratio,
	tex::SceneBakeOptions* out) @local
{
	bool do_bake = (flags & KilnWasmFlags.BAKE) != 0;
	bool fast = (flags & KilnWasmFlags.FAST_BAKE) != 0;
	bool disable_ao = (flags & KilnWasmFlags.NO_AO) != 0;
	uint eff_ao = disable_ao ? 0 : (ao_samples > 0 ? math::clamp(ao_samples, 1u, 256u) : (fast ? 8u : 0u));
	*out = {
		.bake = {
			.res = bake_res == 0 ? tex::DEFAULT_BAKE_RES : bake_res,
			.ao_samples = eff_ao,
			.disable_ao = disable_ao,
			.gutter_px = fast ? 4 : 0,
			.threads = 1,
		},
		.synth = {
			.gutter_px = fast ? 4 : 0,
			.threads = 1,
		},
		.merge_all = (flags & KilnWasmFlags.MERGE_ALL) != 0,
		.skip_flat_materials = (flags & KilnWasmFlags.SKIP_FLAT) != 0,
		.cull_hidden = (flags & KilnWasmFlags.CULL_HIDDEN) != 0,
		.single_atlas = (flags & KilnWasmFlags.SINGLE_ATLAS) != 0,
		.lods = lods,
		.lod_ratio = lod_ratio > 0.0f ? (double)lod_ratio : 0.0,
	};
	return do_bake;
}

fn bool build_bake_opts(uint bake_res, uint flags, tex::SceneBakeOptions* out) @local
{
	return build_bake_opts_ex(bake_res, flags, 0, 0, 0.0f, out);
}

fn void free_warning_list(List {String}* warnings) @local
{
	foreach (w : *warnings)
	{
		if (w.len > 0) alloc::free(mem, w);
	}
	warnings.free();
}

<*
 Return the `kiln_wasm` ABI version (`1`).

 @return "Numeric ABI version constant"
*>
fn uint kiln_abi_version() @cname("kiln_abi_version") @wasm => ABI_VERSION;

<*
 Allocate `size` bytes from C3's freestanding WASM `mem` allocator for host-to-WASM inputs.

 @param size : "Number of bytes to allocate"

 @return "Pointer into linear memory, or `null` when `size <= 0`"
*>
fn void* kiln_alloc(sz size) @cname("kiln_alloc") @wasm
{
	if (size <= 0) return null;
	return mem::malloc(size);
}

<*
 Release a pointer previously returned by `kiln_alloc`.

 @param ptr : "Pointer to release (`null` is ignored)"
*>
fn void kiln_free(void* ptr) @cname("kiln_free") @wasm
{
	if (ptr != null) mem::free(ptr);
}

<*
 Release module-owned result, error, and info buffers.
*>
fn void kiln_reset() @cname("kiln_reset") @wasm
{
	clear_buf(&g_result);
	clear_buf(&g_error);
	clear_buf(&g_info);
}

<*
 Clear cached UV-space geometry maps retained across `kiln_eval_*` calls.
*>
fn void kiln_clear_cache() @cname("kiln_clear_cache") @wasm
{
	if (g_bake_cache_ready) g_bake_cache.clear();
}

<*
 Store raw bytes in the in-memory WASM VFS under `path` (normalized POSIX relative path).

 @param [in] path : "UTF-8 virtual file path"
 @param path_len : "Byte length of `path`"
 @param [in] data : "Raw file bytes (may be null when `data_len == 0`)"
 @param data_len : "Byte length of `data`"

 @return "`KilnWasmStatus.OK` (`0`) on success, `KilnWasmStatus.INVALID_ARGS` (`1`) on bad path/args"
*>
fn int kiln_vfs_put(char* path, sz path_len, char* data, sz data_len) @cname("kiln_vfs_put") @wasm
{
	if (path == null || path_len <= 0 || data_len < 0) return KilnWasmStatus.INVALID_ARGS;
	if (data_len > 0 && data == null) return KilnWasmStatus.INVALID_ARGS;
	char[] slice = data_len > 0 ? data[:data_len] : {};
	if (!tex::vfs_put((String)path[:path_len], slice)) return KilnWasmStatus.INVALID_ARGS;
	return KilnWasmStatus.OK;
}

<*
 Remove a file entry from the in-memory WASM VFS.

 @param [in] path : "UTF-8 virtual file path"
 @param path_len : "Byte length of `path`"

 @return "`0` if removed, `1` if missing or invalid"
*>
fn int kiln_vfs_remove(char* path, sz path_len) @cname("kiln_vfs_remove") @wasm
{
	if (path == null || path_len <= 0) return KilnWasmStatus.INVALID_ARGS;
	return tex::vfs_remove((String)path[:path_len]) ? KilnWasmStatus.OK : KilnWasmStatus.INVALID_ARGS;
}

<* Clear all entries from the in-memory WASM VFS. *>
fn void kiln_vfs_clear() @cname("kiln_vfs_clear") @wasm
{
	tex::vfs_clear();
}

<* Return the number of files currently stored in the in-memory WASM VFS. *>
fn sz kiln_vfs_count() @cname("kiln_vfs_count") @wasm => tex::vfs_count();

<* Return pointer to the last binary output buffer (`.glb`, `.png`, or RGBA8). *>
fn char* kiln_result_ptr() @cname("kiln_result_ptr") @wasm => g_result.ptr;

<* Return byte length of the last binary output buffer. *>
fn sz kiln_result_len() @cname("kiln_result_len") @wasm => g_result.len;

<* Return pointer to the last UTF-8 error message buffer. *>
fn char* kiln_error_ptr() @cname("kiln_error_ptr") @wasm => g_error.ptr;

<* Return byte length of the last UTF-8 error message buffer. *>
fn sz kiln_error_len() @cname("kiln_error_len") @wasm => g_error.len;

<* Return pointer to the last UTF-8 JSON metadata buffer. *>
fn char* kiln_info_ptr() @cname("kiln_info_ptr") @wasm => g_info.ptr;

<* Return byte length of the last UTF-8 JSON metadata buffer. *>
fn sz kiln_info_len() @cname("kiln_info_len") @wasm => g_info.len;

<*
 Evaluate a `.kiln` script in memory and export the scene as a binary glTF 2.0 (`.glb`) buffer
 with embedded PNG textures.

 @param [in] src : "Pointer to UTF-8 `.kiln` source bytes"
 @param src_len : "Length of `src` in bytes"
 @param bake_res : "Bake resolution in texels (`0` defaults to `512` when `BAKE` is set)"
 @param flags : "Bitmask of `KilnWasmFlags`"

 @return "`KilnWasmStatus` code (`0` on success)"
*>
fn int kiln_eval_glb(char* src, sz src_len, uint bake_res, uint flags) @cname("kiln_eval_glb") @wasm
{
	return kiln_eval_glb_ex(src, src_len, bake_res, flags, KilnWasmTexFormat.PNG, 0, 0, 0, 0.0f);
}

<*
 Evaluate a `.kiln` script in memory and export a binary glTF 2.0 (`.glb`) buffer with optional
 KTX2 texture compression (`KHR_texture_basisu`), custom AO samples, flat batching, and LODs.

 @param [in] src : "Pointer to UTF-8 `.kiln` source bytes"
 @param src_len : "Length of `src` in bytes"
 @param bake_res : "Bake resolution in texels (`0` defaults to `512` when `BAKE` is set)"
 @param flags : "Bitmask of `KilnWasmFlags`"
 @param tex_format : "`KilnWasmTexFormat` code (`0=PNG`, `1=KTX2`, `2=UASTC`, `3=ETC1S`)"
 @param ktx_quality : "KTX2 encoding quality in `1..100` (`0` uses default `90`)"
 @param ao_samples : "AO sample count override (`0` uses flag default; ignored when `NO_AO` is set)"
 @param lods : "Number of LOD levels (`0` or `1` = LOD0 only; `2..8` emits `_LOD0.._LOD{N-1}`)"
 @param lod_ratio : "Per-step LOD triangle retention ratio (`0` uses default `0.5`)"

 @return "`KilnWasmStatus` code (`0` on success)"
*>
fn int kiln_eval_glb_ex(
	char* src,
	sz src_len,
	uint bake_res,
	uint flags,
	uint tex_format,
	uint ktx_quality,
	uint ao_samples,
	uint lods,
	float lod_ratio) @cname("kiln_eval_glb_ex") @wasm
{
	kiln_reset();
	if (src == null || src_len <= 0)
	{
		set_error_str("Empty source buffer");
		return KilnWasmStatus.INVALID_ARGS;
	}

	glb::TextureFormat fmt;
	switch ((KilnWasmTexFormat)tex_format)
	{
		case PNG:        fmt = glb::TextureFormat.PNG;
		case KTX2:       fmt = glb::TextureFormat.KTX2;
		case KTX2_UASTC: fmt = glb::TextureFormat.KTX2_UASTC;
		case KTX2_ETC1S: fmt = glb::TextureFormat.KTX2_ETC1S;
		default:
			set_error_str("Invalid texture format");
			return KilnWasmStatus.INVALID_ARGS;
	}

	if (lods > tex::MAX_LOD_LEVELS)
	{
		set_error_str("Invalid LOD count");
		return KilnWasmStatus.INVALID_ARGS;
	}
	if (lod_ratio != 0.0f && (!math::is_finite(lod_ratio) || (double)lod_ratio < tex::MIN_LOD_RATIO || (double)lod_ratio > tex::MAX_LOD_RATIO))
	{
		set_error_str("Invalid LOD ratio");
		return KilnWasmStatus.INVALID_ARGS;
	}

	@pool()
	{
		lang::Evaluator ev;
		ev.init(mem);
		defer ev.free();

		lang::EvalResult er = ev.eval((String)src[:src_len]);
		defer er.free();
		if (!er.ok)
		{
			set_error_str(er.error);
			return KilnWasmStatus.EVAL_ERROR;
		}

		tex::SceneBakeOptions bake_opts;
		bool do_bake = build_bake_opts_ex(bake_res, flags, ao_samples, lods, lod_ratio, &bake_opts);
		tex::BakedScene baked;
		bool has_baked = false;
		defer if (has_baked) baked.free();

		if (do_bake)
		{
			tex::BakedScene? bs = tex::bake_scene(&ev.scene, &ev.tex_programs, bake_opts, ensure_bake_cache(), mem);
			if (catch err = bs)
			{
				set_error_str(string::tformat("Bake failed: %s", err));
				return KilnWasmStatus.BAKE_ERROR;
			}
			baked = bs;
			has_baked = true;
		}

		List {String} export_warnings;
		export_warnings.init(mem);
		defer free_warning_list(&export_warnings);

		glb::GlbExportOptions exp_opts = {
			.merge_all = (flags & KilnWasmFlags.MERGE_ALL) != 0,
			.baked = has_baked ? &baked : null,
			.texture_format = fmt,
			.ktx_quality = ktx_quality > 0 ? (int)math::clamp(ktx_quality, 1u, 100u) : 0,
			.disable_ktx_passthrough = (fmt == glb::TextureFormat.PNG),
			.cull_hidden = (flags & KilnWasmFlags.CULL_HIDDEN) != 0,
			.quantize = (flags & KilnWasmFlags.QUANTIZE) != 0,
			.batch_flat = (flags & KilnWasmFlags.BATCH_FLAT) != 0,
			.lods = lods,
			.lod_ratio = lod_ratio > 0.0f ? (double)lod_ratio : 0.0,
			.warnings_out = &export_warnings,
		};

		glb::GlbExportStats stats;
		char[]? glb_bytes = glb::export_glb_bytes(&ev.scene, exp_opts, &stats, mem);
		if (catch err = glb_bytes)
		{
			set_error_str(string::tformat("GLB export failed: %s", err));
			return KilnWasmStatus.OUTPUT_ERROR;
		}
		g_result = glb_bytes;

		List {String} all_warnings;
		all_warnings.tinit(er.warnings.len() + export_warnings.len());
		foreach (w : er.warnings) all_warnings.push(w);
		foreach (w : export_warnings) all_warnings.push(w);

		DString info;
		info.tinit(256);
		info.appendf(
			`{"nodes":%d,"meshes":%d,"primitives":%d,"materials":%d,"vertices":%d,"triangles":%d,"instances":%d,"colliders":%d,"lights":%d,"cameras":%d,"sockets":%d,"skins":%d,"joints":%d,"animations":%d,"bytes":%d,"warnings":`,
			stats.nodes, stats.meshes, stats.primitives, stats.materials,
			stats.vertices, stats.triangles, stats.instances, stats.colliders,
			stats.lights, stats.cameras, stats.sockets, stats.skins,
			stats.joints, stats.animations, stats.bytes
		);
		append_warnings_json(&info, &all_warnings);
		info.append_char('}');
		set_info_str(info.str_view());
	};

	return KilnWasmStatus.OK;
}

<*
 Decode mip level 0 of a KTX2 container (BasisU ETC1S/UASTC or plain VkFormat) to RGBA8 pixels.

 Does not clear `g_bake_cache`. Writes RGBA8 bytes to `g_result` and `{"width":W,"height":H,"bytes":N}`
 to `g_info`.

 @param [in] data : "Pointer to raw KTX2 container bytes"
 @param data_len : "Byte length of `data`"

 @return "`KilnWasmStatus` code (`0` on success)"
*>
fn int kiln_decode_ktx2_rgba(char* data, sz data_len) @cname("kiln_decode_ktx2_rgba") @wasm
{
	kiln_reset();
	if (data == null || data_len < ktx::container::HEADER_SIZE)
	{
		set_error_str("Invalid KTX2 buffer");
		return KilnWasmStatus.INVALID_ARGS;
	}
	char[] bytes = (char[])data[:data_len];
	if (bytes[:12] != ktx::container::IDENTIFIER[..])
	{
		set_error_str("Missing KTX2 header magic");
		return KilnWasmStatus.INVALID_ARGS;
	}

	uint vk_fmt = ktx::util::rd32(bytes, 12);
	uint out_w = 0;
	uint out_h = 0;
	char[] out_rgba;

	if (vk_fmt == 0)
	{
		ktx::basis::Transcoded? tr = ktx::basis::transcode(mem, bytes, 0, 0, 0, ktx::basis::TF_RGBA32, 1);
		if (catch err = tr)
		{
			set_error_str(string::tformat("KTX2 transcode failed: %s", err));
			return KilnWasmStatus.OUTPUT_ERROR;
		}
		if (tr.width == 0 || tr.height == 0 || tr.data.len < (sz)tr.width * (sz)tr.height * 4)
		{
			if (tr.data.len > 0) alloc::free(mem, tr.data);
			set_error_str("KTX2 transcode returned invalid dimensions");
			return KilnWasmStatus.OUTPUT_ERROR;
		}
		out_w = tr.width;
		out_h = tr.height;
		out_rgba = tr.data;
	}
	else
	{
		@pool()
		{
			ktx::container::Texture? tex = ktx::container::read(tmem, bytes);
			if (catch err = tex)
			{
				set_error_str(string::tformat("KTX2 read failed: %s", err));
				return KilnWasmStatus.OUTPUT_ERROR;
			}
			char[]? img_bytes = tex.image(0, 0, 0);
			if (catch err = img_bytes)
			{
				set_error_str(string::tformat("KTX2 image lookup failed: %s", err));
				return KilnWasmStatus.OUTPUT_ERROR;
			}
			uint w = tex.level_width(0);
			uint h = tex.level_height(0);
			char[]? dec = ktx::codec::decode_image(mem, tex.vk_format, img_bytes, w, h);
			if (catch err = dec)
			{
				set_error_str(string::tformat("KTX2 decode failed: %s", err));
				return KilnWasmStatus.OUTPUT_ERROR;
			}
			if (w == 0 || h == 0 || dec.len < (sz)w * (sz)h * 4)
			{
				if (dec.len > 0) alloc::free(mem, dec);
				set_error_str("KTX2 decode returned invalid dimensions");
				return KilnWasmStatus.OUTPUT_ERROR;
			}
			out_w = w;
			out_h = h;
			out_rgba = dec;
		};
		if (out_rgba.len == 0) return KilnWasmStatus.OUTPUT_ERROR;
	}

	g_result = out_rgba;
	@pool()
	{
		DString info;
		info.tinit(96);
		info.appendf(`{"width":%d,"height":%d,"bytes":%d}`, out_w, out_h, out_rgba.len);
		set_info_str(info.str_view());
	};
	return KilnWasmStatus.OK;
}

fn int eval_preview_impl(
	char* src,
	sz src_len,
	uint width,
	uint height,
	uint view_ord,
	uint channel_ord,
	uint bake_res,
	uint flags,
	bool encode_png) @local
{
	kiln_reset();
	if (src == null || src_len <= 0)
	{
		set_error_str("Empty source buffer");
		return KilnWasmStatus.INVALID_ARGS;
	}
	if ((sz)view_ord >= preview::PreviewView::len)
	{
		set_error_str("Invalid preview view ordinal");
		return KilnWasmStatus.INVALID_ARGS;
	}
	if ((sz)channel_ord >= preview::PreviewChannel::len)
	{
		set_error_str("Invalid preview channel ordinal");
		return KilnWasmStatus.INVALID_ARGS;
	}

	@pool()
	{
		lang::Evaluator ev;
		ev.init(mem);
		defer ev.free();

		lang::EvalResult er = ev.eval((String)src[:src_len]);
		defer er.free();
		if (!er.ok)
		{
			set_error_str(er.error);
			return KilnWasmStatus.EVAL_ERROR;
		}

		tex::SceneBakeOptions bake_opts;
		bool do_bake = build_bake_opts(bake_res, flags, &bake_opts);
		tex::BakedScene baked;
		bool has_baked = false;
		defer if (has_baked) baked.free();

		if (do_bake)
		{
			tex::BakedScene? bs = tex::bake_scene(&ev.scene, &ev.tex_programs, bake_opts, ensure_bake_cache(), mem);
			if (catch err = bs)
			{
				set_error_str(string::tformat("Bake failed: %s", err));
				return KilnWasmStatus.BAKE_ERROR;
			}
			baked = bs;
			has_baked = true;
		}

		preview::PreviewOptions opts = {
			.view = preview::PreviewView::from_ordinal((sz)view_ord),
			.width = width,
			.height = height,
			.wireframe = (flags & KilnWasmFlags.WIREFRAME) != 0,
			.baked = has_baked ? &baked : null,
			.channel = preview::PreviewChannel::from_ordinal((sz)channel_ord),
			.show_skeleton = (flags & KilnWasmFlags.SKELETON) != 0,
		};

		uint out_w = width == 0 ? preview::DEFAULT_WIDTH : width;
		uint out_h = height == 0 ? preview::DEFAULT_HEIGHT : height;
		if (out_w < preview::MIN_DIMENSION) out_w = preview::MIN_DIMENSION;
		if (out_w > preview::MAX_DIMENSION) out_w = preview::MAX_DIMENSION;
		if (out_h < preview::MIN_DIMENSION) out_h = preview::MIN_DIMENSION;
		if (out_h > preview::MAX_DIMENSION) out_h = preview::MAX_DIMENSION;

		if (encode_png)
		{
			char[]? png_bytes = preview::render_scene_png(&ev.scene, opts, mem);
			if (catch err = png_bytes)
			{
				set_error_str(string::tformat("Preview render failed: %s", err));
				return KilnWasmStatus.OUTPUT_ERROR;
			}
			g_result = png_bytes;
		}
		else
		{
			image::Image? img = preview::render_scene_image(&ev.scene, opts, mem);
			if (catch err = img)
			{
				set_error_str(string::tformat("Preview render failed: %s", err));
				return KilnWasmStatus.OUTPUT_ERROR;
			}
			defer img.free();
			out_w = img.width;
			out_h = img.height;
			sz px_count = (sz)out_w * (sz)out_h;
			if (img.format == RGBA)
			{
				set_buf_copy(&g_result, img.pixels[:px_count * 4]);
			}
			else
			{
				clear_buf(&g_result);
				char[] rgba = alloc::new_array(mem, char, px_count * 4);
				for (sz i = 0; i < px_count; i++)
				{
					rgba[i * 4 + 0] = img.pixels[i * 3 + 0];
					rgba[i * 4 + 1] = img.pixels[i * 3 + 1];
					rgba[i * 4 + 2] = img.pixels[i * 3 + 2];
					rgba[i * 4 + 3] = 255;
				}
				g_result = rgba;
			}
		}

		DString info;
		info.tinit(128);
		info.appendf(`{"width":%d,"height":%d,"bytes":%d,"warnings":`, out_w, out_h, g_result.len);
		append_warnings_json(&info, &er.warnings);
		info.append_char('}');
		set_info_str(info.str_view());
	};

	return KilnWasmStatus.OK;
}

<*
 Evaluate a `.kiln` script in memory and render an encoded PNG studio preview.

 @param [in] src : "Pointer to UTF-8 `.kiln` source bytes"
 @param src_len : "Length of `src` in bytes"
 @param width : "Output width in pixels (`0` defaults to `512`)"
 @param height : "Output height in pixels (`0` defaults to `512`)"
 @param view_ord : "`PreviewView` ordinal (`0=QUAD` .. `8=STRIP`)"
 @param channel_ord : "`PreviewChannel` ordinal (`0=SHADED` .. `14=WEIGHTS`)"
 @param bake_res : "Bake resolution in texels (`0` defaults to `512` when `BAKE` is set)"
 @param flags : "Bitmask of `KilnWasmFlags`"

 @return "`KilnWasmStatus` code (`0` on success)"
*>
fn int kiln_eval_preview_png(
	char* src,
	sz src_len,
	uint width,
	uint height,
	uint view_ord,
	uint channel_ord,
	uint bake_res,
	uint flags) @cname("kiln_eval_preview_png") @wasm
{
	return eval_preview_impl(src, src_len, width, height, view_ord, channel_ord, bake_res, flags, encode_png: true);
}

<*
 Evaluate a `.kiln` script in memory and render raw RGBA8 studio preview pixels.

 @param [in] src : "Pointer to UTF-8 `.kiln` source bytes"
 @param src_len : "Length of `src` in bytes"
 @param width : "Output width in pixels (`0` defaults to `512`)"
 @param height : "Output height in pixels (`0` defaults to `512`)"
 @param view_ord : "`PreviewView` ordinal (`0=QUAD` .. `8=STRIP`)"
 @param channel_ord : "`PreviewChannel` ordinal (`0=SHADED` .. `14=WEIGHTS`)"
 @param bake_res : "Bake resolution in texels (`0` defaults to `512` when `BAKE` is set)"
 @param flags : "Bitmask of `KilnWasmFlags`"

 @return "`KilnWasmStatus` code (`0` on success)"
*>
fn int kiln_eval_preview_rgba(
	char* src,
	sz src_len,
	uint width,
	uint height,
	uint view_ord,
	uint channel_ord,
	uint bake_res,
	uint flags) @cname("kiln_eval_preview_rgba") @wasm
{
	return eval_preview_impl(src, src_len, width, height, view_ord, channel_ord, bake_res, flags, encode_png: false);
}

<*
 Fetch concise progressive `.kiln` reference documentation for `topic`.

 Preserves `g_bake_cache`. Writes UTF-8 doc text into `g_result` on success, or an error
 message into `g_error` when `topic` is unknown.

 @param [in] topic : "UTF-8 topic name or alias (empty selects `core`)"
 @param topic_len : "Byte length of `topic`"

 @return "`KilnWasmStatus.OK` (`0`) on success, `KilnWasmStatus.INVALID_ARGS` (`1`) on unknown topic"
*>
fn int kiln_get_spec(char* topic, sz topic_len) @cname("kiln_get_spec") @wasm
{
	kiln_reset();
	String t = (topic != null && topic_len > 0) ? (String)topic[:topic_len] : "";
	if (!lang::is_known_spec_topic(t))
	{
		set_error_str(lang::get_spec(t));
		return KilnWasmStatus.INVALID_ARGS;
	}
	String doc = lang::get_spec(t);
	set_buf_copy(&g_result, (char[])doc);
	return KilnWasmStatus.OK;
}

<*
 Fetch an embedded `std/*.kiln` module source, or list available module paths as a JSON array.

 Preserves `g_bake_cache`. Empty name or `"list"` returns a JSON array of bundled paths in `g_result`.

 @param [in] name : "Module name, filename, 'std/...' path, or 'list'/empty"
 @param name_len : "Byte length of `name`"

 @return "`KilnWasmStatus.OK` (`0`) on success, `KilnWasmStatus.INVALID_ARGS` (`1`) on unknown module"
*>
fn int kiln_get_std(char* name, sz name_len) @cname("kiln_get_std") @wasm
{
	kiln_reset();
	String n = (name != null && name_len > 0) ? ((String)name[:name_len]).trim() : "";
	@pool()
	{
		if (n.len == 0 || n.to_lower_tcopy() == "list")
		{
			DString out;
			out.tinit(256);
			out.append_char('[');
			foreach (i, mod_path : lang::embedded_std_modules)
			{
				if (i > 0) out.append_char(',');
				append_json_escaped(&out, mod_path);
			}
			out.append_char(']');
			set_buf_copy(&g_result, (char[])out.str_view());
			return KilnWasmStatus.OK;
		}
		String? src = lang::get_embedded_std(n);
		if (catch src)
		{
			set_error_str(string::tformat("Unknown std module '%s'. Available: anatomy, anim, arch, characters, hardware, masks, materials, organic, vfx", n));
			return KilnWasmStatus.INVALID_ARGS;
		}
		set_buf_copy(&g_result, (char[])src);
		return KilnWasmStatus.OK;
	};
}

<*
 Evaluate a `.kiln` script and emit scene bounds, per-part metrics, and optional assembly lint JSON.

 Preserves `g_bake_cache`. Writes UTF-8 JSON into `g_result` and caps `contacts`/`issues` at 64 entries.

 @param [in] src : "Pointer to UTF-8 `.kiln` source bytes"
 @param src_len : "Length of `src` in bytes"
 @param [in] part_filter : "Optional part or group prefix filter (null/empty includes all parts)"
 @param part_len : "Byte length of `part_filter`"
 @param flags : "Bitmask of `KilnWasmInspectFlags`"

 @return "`KilnWasmStatus` code (`0` on success)"
*>
fn int kiln_inspect_json(
	char* src,
	sz src_len,
	char* part_filter,
	sz part_len,
	uint flags) @cname("kiln_inspect_json") @wasm
{
	kiln_reset();
	if (src == null || src_len <= 0)
	{
		set_error_str("Empty source buffer");
		return KilnWasmStatus.INVALID_ARGS;
	}

	const sz MAX_LIST_ITEMS = 64;

	@pool()
	{
		lang::Evaluator ev;
		ev.init(mem);
		defer ev.free();

		lang::EvalResult er = ev.eval((String)src[:src_len]);
		defer er.free();
		if (!er.ok)
		{
			set_error_str(er.error);
			return KilnWasmStatus.EVAL_ERROR;
		}

		String pf = (part_filter != null && part_len > 0) ? ((String)part_filter[:part_len]).trim() : "";
		bool include_lint = (flags & KilnWasmInspectFlags.LINT) != 0;
		bool cross_group = (flags & KilnWasmInspectFlags.CROSS_GROUP) != 0;
		bool no_contacts = (flags & KilnWasmInspectFlags.NO_CONTACTS) != 0;

		mesh::LintOptions opts = mesh::default_lint_options();
		opts.part_name = pf;
		if (cross_group) opts.contacts_mode = mesh::ContactsMode.CROSS_GROUP;

		mesh::SceneLintReport report = mesh::lint_scene(&ev.scene, opts, mem);
		defer report.free();

		kmath::Aabb3d scene_bounds;
		foreach (&p : report.parts)
		{
			if (p.inv.bounds.valid) scene_bounds.merge(p.inv.bounds);
		}

		sz err_count = 0;
		sz warn_count = 0;
		sz info_count = 0;
		foreach (&iss : report.issues)
		{
			switch (iss.severity)
			{
				case "error":   err_count++;
				case "warning": warn_count++;
				case "info":    info_count++;
				default:        break;
			}
		}

		DString out;
		out.tinit(2048);
		out.append_string(`{"summary":{"parts":`);
		out.appendf(
			`%d,"tris":%d,"verts":%d,"draw_calls":%d,"materials":%d,"bounds":{"valid":%s,"min":`,
			report.total_parts,
			report.total_tris,
			report.total_verts,
			report.draw_calls,
			report.unique_materials,
			scene_bounds.valid ? "true" : "false"
		);
		append_vec3_json(&out, scene_bounds.valid ? scene_bounds.min : (kmath::Vec3d){ 0, 0, 0 });
		out.append_string(`,"max":`);
		append_vec3_json(&out, scene_bounds.valid ? scene_bounds.max : (kmath::Vec3d){ 0, 0, 0 });
		out.append_string(`,"size":`);
		append_vec3_json(&out, scene_bounds.size());
		out.append_string(`,"center":`);
		append_vec3_json(&out, scene_bounds.center());
		out.appendf(
			`},"issue_counts":{"error":%d,"warning":%d,"info":%d}},"parts":[`,
			err_count,
			warn_count,
			info_count
		);

		sz emitted_parts = 0;
		foreach (&p : report.parts)
		{
			if (!inspect_part_matches(p.name, pf)) continue;
			if (emitted_parts > 0) out.append_char(',');
			emitted_parts++;

			out.append_string(`{"name":`);
			append_json_escaped(&out, p.name);
			out.appendf(
				`,"verts":%d,"tris":%d,"watertight":%s,"ok":%s,"volume":%.5f,"surface_area":%.5f,"min":`,
				p.inv.verts,
				p.inv.tris,
				p.inv.watertight ? "true" : "false",
				p.inv.ok ? "true" : "false",
				safe_json_num(p.inv.volume),
				safe_json_num(p.inv.surface_area)
			);
			append_vec3_json(&out, p.inv.bounds.valid ? p.inv.bounds.min : (kmath::Vec3d){ 0, 0, 0 });
			out.append_string(`,"max":`);
			append_vec3_json(&out, p.inv.bounds.valid ? p.inv.bounds.max : (kmath::Vec3d){ 0, 0, 0 });
			out.append_string(`,"size":`);
			append_vec3_json(&out, p.inv.bounds.size());
			out.append_string(`,"center":`);
			append_vec3_json(&out, p.inv.bounds.center());
			out.append_string(`,"pivot":`);
			append_vec3_json(&out, p.pivot);
			out.appendf(
				`,"grounded":%s,"supported":%s,"has_uvs":%s,"uv_coverage":%.4f,"materials":%d,"collider":`,
				p.grounded ? "true" : "false",
				p.supported ? "true" : "false",
				p.has_uvs ? "true" : "false",
				safe_json_num(p.uv_coverage),
				p.material_count
			);
			append_json_escaped(&out, p.collider.label());
			out.append_char('}');
		}
		out.append_string(`],"contacts":[`);

		sz contacts_total = 0;
		if (include_lint && !no_contacts)
		{
			sz emitted_contacts = 0;
			foreach (&r : report.relations)
			{
				if (pf.len > 0 && !inspect_part_matches(r.part_a, pf) && !inspect_part_matches(r.part_b, pf)) continue;
				if (cross_group && mesh::is_intra_group_pair(r.part_a, r.part_b)) continue;
				contacts_total++;
				if (emitted_contacts >= MAX_LIST_ITEMS) continue;
				if (emitted_contacts > 0) out.append_char(',');
				emitted_contacts++;

				out.append_string(`{"part_a":`);
				append_json_escaped(&out, r.part_a);
				out.append_string(`,"part_b":`);
				append_json_escaped(&out, r.part_b);
				out.append_string(`,"kind":`);
				append_json_escaped(&out, r.kind.label());
				out.appendf(`,"distance":%.5f,"penetration":%.5f`, safe_json_num(r.distance), safe_json_num(r.penetration));
				if (r.has_contact_pos)
				{
					out.append_string(`,"contact_pos":`);
					append_vec3_json(&out, r.contact_pos);
				}
				out.append_char('}');
			}
		}

		out.appendf(`],"contacts_total":%d,"issues":[`, contacts_total);
		if (include_lint)
		{
			sz emitted_issues = 0;
			foreach (&iss : report.issues)
			{
				if (emitted_issues >= MAX_LIST_ITEMS) break;
				if (emitted_issues > 0) out.append_char(',');
				emitted_issues++;

				out.append_string(`{"severity":`);
				append_json_escaped(&out, iss.severity);
				out.append_string(`,"code":`);
				append_json_escaped(&out, iss.code);
				out.append_string(`,"part":`);
				append_json_escaped(&out, iss.part);
				out.append_string(`,"other_part":`);
				append_json_escaped(&out, iss.other_part);
				out.append_string(`,"message":`);
				append_json_escaped(&out, iss.message);
				out.append_char('}');
			}
		}

		out.appendf(`],"issues_total":%d,"warnings":`, include_lint ? report.issues.len() : 0);
		append_warnings_json(&out, &er.warnings);
		out.append_char('}');
		set_buf_copy(&g_result, (char[])out.str_view());
	};

	return KilnWasmStatus.OK;
}

// Bridge missing C3 0.8.7 std::math::nolibc symbols required by LLVM/kiln on freestanding wasm32.
fn double wasm_fmin(double a, double b) @cname("fmin") @weak @nostrip
{
	if (a != a) return b;
	if (b != b) return a;
	return a < b ? a : b;
}

fn double wasm_fmax(double a, double b) @cname("fmax") @weak @nostrip
{
	if (a != a) return b;
	if (b != b) return a;
	return a > b ? a : b;
}

fn float wasm_fminf(float a, float b) @cname("fminf") @weak @nostrip
{
	if (a != a) return b;
	if (b != b) return a;
	return a < b ? a : b;
}

fn float wasm_fmaxf(float a, float b) @cname("fmaxf") @weak @nostrip
{
	if (a != a) return b;
	if (b != b) return a;
	return a > b ? a : b;
}

fn float wasm_tanhf(float x) @cname("tanhf") @weak @nostrip
{
	if (x != x) return x;
	if (x > 20.0f) return 1.0f;
	if (x < -20.0f) return -1.0f;
	double e = math::exp(2.0 * (double)x);
	return (float)((e - 1.0) / (e + 1.0));
}
