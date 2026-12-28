<*
 Image and KTX2 decoding, KVD metadata parsing, and folder PBR map discovery.

 Supports PNG, JPEG, and KTX2 (both BasisLZ/ETC1S + UASTC+Zstd and Vulkan block/uncompressed
 formats), multi-layer KTX2 array selection, `three.layers` packed-material metadata parsing,
 and verbatim single-layer KTX2 passthrough capture.
*>
module kiln::tex;

import std::io::file;
import std::io::path;
import std::math;
import image;
import image::png;
import image::jpeg;

<* Image decoding and metadata lookup failures. *>
excuse IMG_UNSUPPORTED_FORMAT, IMG_DECODE_FAILED, IMG_EMPTY, IMG_LAYER_OUT_OF_RANGE, IMG_KV_NOT_FOUND;

<* Scalar RGBA channel selector (`0`=luma, `1`=R, `2`=G, `3`=B, `4`=A). *>
constset TexChannel : inline int
{
	LUMA = 0,
	R    = 1,
	G    = 2,
	B    = 3,
	A    = 4,
}

<* Channel source inside a packed multi-layer KTX2 file (`three.layers`). *>
struct KtxChannelRef
{
	bool valid;  // true when this channel was assigned by `three.layers`
	uint layer;  // 0-based KTX2 array layer index
	int chan;    // `TexChannel` code (0=luma, 1=r, 2=g, 3=b, 4=a); ignored for RGB slots
}

<* Parsed channel assignments from a KTX2 `three.layers` metadata entry. *>
struct KtxLayerLayout
{
	bool valid;             // true when at least one recognized channel was parsed
	KtxChannelRef albedo;   // RGB basecolor/albedo layer
	bool albedo_has_alpha;  // true only when `rgba=basecolor` or `a=alpha|opacity` on albedo layer
	KtxChannelRef normal;   // RGB OpenGL tangent-space normal layer
	KtxChannelRef orm;      // RGB packed ORM layer
	KtxChannelRef ao;       // scalar AO channel
	KtxChannelRef rough;    // scalar roughness channel
	KtxChannelRef metal;    // scalar metallic channel
	KtxChannelRef height;   // scalar height channel
	KtxChannelRef emissive; // RGB emissive layer
}

<* Auto-discovered PBR map paths inside a material directory (all owned by `allocator`). *>
struct FolderPbrMaps
{
	Allocator allocator;
	String albedo;
	String normal;
	String orm;
	String rough;
	String metal;
	String ao;
	String height;
	String emissive;
}

<*
 Release all path strings owned by `self`.

 @param [&inout] self : "Discovered map set to free"
*>
fn void FolderPbrMaps.free(&self)
{
	if (self.allocator == null) return;
	if (self.albedo.len > 0) alloc::free(self.allocator, self.albedo);
	if (self.normal.len > 0) alloc::free(self.allocator, self.normal);
	if (self.orm.len > 0) alloc::free(self.allocator, self.orm);
	if (self.rough.len > 0) alloc::free(self.allocator, self.rough);
	if (self.metal.len > 0) alloc::free(self.allocator, self.metal);
	if (self.ao.len > 0) alloc::free(self.allocator, self.ao);
	if (self.height.len > 0) alloc::free(self.allocator, self.height);
	if (self.emissive.len > 0) alloc::free(self.allocator, self.emissive);
	*self = {};
}

<*
 Convert an 8-bit or 16-bit decoded `image::Image` into RGBA8 owned by `allocator`.

 @param [&in] img : "Decoded image"
 @param [&inout] allocator : "Owner allocator for returned buffer"

 @return "RGBA8 pixel buffer (`width * height * 4` bytes)"
 @return? IMG_DECODE_FAILED
*>
fn char[]? image_pixels_to_rgba8(image::Image* img, Allocator allocator)
{
	if (img.bit_depth == 8) return img.to_rgba(allocator);
	if (img.bit_depth != 16) return IMG_DECODE_FAILED~;

	sz pixel_count = (sz)img.width * (sz)img.height;
	char[] out = alloc::new_array(allocator, char, pixel_count * 4);
	switch (img.format)
	{
		case RGBA:
			for (sz p = 0; p < pixel_count; p++)
			{
				out[p * 4 + 0] = img.pixels[p * 8 + 0];
				out[p * 4 + 1] = img.pixels[p * 8 + 2];
				out[p * 4 + 2] = img.pixels[p * 8 + 4];
				out[p * 4 + 3] = img.pixels[p * 8 + 6];
			}
		case RGB:
			for (sz p = 0; p < pixel_count; p++)
			{
				out[p * 4 + 0] = img.pixels[p * 6 + 0];
				out[p * 4 + 1] = img.pixels[p * 6 + 2];
				out[p * 4 + 2] = img.pixels[p * 6 + 4];
				out[p * 4 + 3] = 0xff;
			}
		case GRAYSCALE:
			for (sz p = 0; p < pixel_count; p++)
			{
				char g = img.pixels[p * 2];
				out[p * 4 : 3] = g;
				out[p * 4 + 3] = 0xff;
			}
		case GRAYSCALE_ALPHA:
			for (sz p = 0; p < pixel_count; p++)
			{
				out[p * 4 : 3] = img.pixels[p * 4];
				out[p * 4 + 3] = img.pixels[p * 4 + 2];
			}
	}
	return out;
}

<*
 Decode a PNG, JPEG, or KTX2 file buffer into an owned `TexImage` (`RGBA8`).

 For single-layer 2D Basis/UASTC KTX2 inputs loaded at `layer == 0`, preserves the original
 KTX2 bytes in `TexImage.raw_ktx2` so glTF export can pass them through without recompression.

 @param [in] raw : "Encoded PNG, JPEG, or KTX2 file bytes"
 @param layer : "0-based KTX2 array layer index (must be 0 for PNG/JPEG)"
 @param [&inout] allocator : "Owner allocator for returned `TexImage`"

 @return "Decoded RGBA8 `TexImage` (caller frees with `TexImage.free()`)"
 @return? IMG_UNSUPPORTED_FORMAT, IMG_DECODE_FAILED, IMG_EMPTY, IMG_LAYER_OUT_OF_RANGE
*>
fn TexImage? decode_tex_image_bytes(char[] raw, uint layer = 0, Allocator allocator = mem)
{
	if (is_ktx2_bytes(raw))
	{
		return decode_ktx2_tex_image(raw, layer, allocator);
	}

	if (layer > 0) return IMG_LAYER_OUT_OF_RANGE~;

	image::Image? decoded;
	if (raw.len >= 8 && raw[0] == 0x89 && raw[1] == 'P' && raw[2] == 'N' && raw[3] == 'G')
	{
		decoded = image::png::load_bytes(raw, allocator);
	}
	else if (raw.len >= 2 && raw[0] == 0xFF && raw[1] == 0xD8)
	{
		decoded = image::jpeg::load_bytes(raw, allocator);
	}
	else
	{
		return IMG_UNSUPPORTED_FORMAT~;
	}

	if (catch decoded) return IMG_DECODE_FAILED~;
	defer decoded.free();

	if (decoded.width == 0 || decoded.height == 0) return IMG_EMPTY~;

	char[] rgba = image_pixels_to_rgba8(&decoded, allocator)!;
	return {
		.allocator = allocator,
		.width = decoded.width,
		.height = decoded.height,
		.rgba = rgba,
	};
}

<*
 Decode a PNG, JPEG, or KTX2 heightmap into normalized linear `[0, 1]` floats.

 Preserves full 16-bit big-endian sample precision for 16-bit PNGs; 8-bit PNG/JPEG/KTX2 inputs
 convert via Rec.709 luminance divided by 255.

 @param [in] raw : "Encoded PNG, JPEG, or KTX2 file bytes"
 @param [&out] width_out : "Decoded width in pixels"
 @param [&out] height_out : "Decoded height in pixels"
 @param [&inout] allocator : "Owner allocator for returned float buffer"

 @return "Owned row-major height buffer (`width * height` floats in `[0, 1]`)"
 @return? IMG_UNSUPPORTED_FORMAT, IMG_DECODE_FAILED, IMG_EMPTY, IMG_LAYER_OUT_OF_RANGE
*>
fn float[]? decode_height_image_f32(char[] raw, uint* width_out, uint* height_out, Allocator allocator = mem)
{
	const double INV255 = 1.0 / 255.0;
	const double INV65535 = 1.0 / 65535.0;

	if (!is_ktx2_bytes(raw))
	{
		image::Image? decoded;
		if (raw.len >= 8 && raw[0] == 0x89 && raw[1] == 'P' && raw[2] == 'N' && raw[3] == 'G')
		{
			decoded = image::png::load_bytes(raw, allocator);
		}
		else if (raw.len >= 2 && raw[0] == 0xFF && raw[1] == 0xD8)
		{
			decoded = image::jpeg::load_bytes(raw, allocator);
		}
		else
		{
			return IMG_UNSUPPORTED_FORMAT~;
		}
		if (catch decoded) return IMG_DECODE_FAILED~;
		defer decoded.free();
		if (decoded.width == 0 || decoded.height == 0) return IMG_EMPTY~;

		sz px_count = (sz)decoded.width * (sz)decoded.height;
		float[] out = alloc::new_array(allocator, float, px_count);
		if (decoded.bit_depth == 16)
		{
			switch (decoded.format)
			{
				case GRAYSCALE:
					for (sz p = 0; p < px_count; p++)
					{
						uint v = ((uint)decoded.pixels[p * 2] << 8) | (uint)decoded.pixels[p * 2 + 1];
						out[p] = (float)((double)v * INV65535);
					}
				case GRAYSCALE_ALPHA:
					for (sz p = 0; p < px_count; p++)
					{
						uint v = ((uint)decoded.pixels[p * 4] << 8) | (uint)decoded.pixels[p * 4 + 1];
						out[p] = (float)((double)v * INV65535);
					}
				case RGB:
					for (sz p = 0; p < px_count; p++)
					{
						sz o = p * 6;
						double r = (double)(((uint)decoded.pixels[o + 0] << 8) | (uint)decoded.pixels[o + 1]);
						double g = (double)(((uint)decoded.pixels[o + 2] << 8) | (uint)decoded.pixels[o + 3]);
						double b = (double)(((uint)decoded.pixels[o + 4] << 8) | (uint)decoded.pixels[o + 5]);
						out[p] = (float)((0.2126 * r + 0.7152 * g + 0.0722 * b) * INV65535);
					}
				case RGBA:
					for (sz p = 0; p < px_count; p++)
					{
						sz o = p * 8;
						double r = (double)(((uint)decoded.pixels[o + 0] << 8) | (uint)decoded.pixels[o + 1]);
						double g = (double)(((uint)decoded.pixels[o + 2] << 8) | (uint)decoded.pixels[o + 3]);
						double b = (double)(((uint)decoded.pixels[o + 4] << 8) | (uint)decoded.pixels[o + 5]);
						out[p] = (float)((0.2126 * r + 0.7152 * g + 0.0722 * b) * INV65535);
					}
			}
			*width_out = decoded.width;
			*height_out = decoded.height;
			return out;
		}
		if (decoded.bit_depth != 8)
		{
			alloc::free(allocator, out);
			return IMG_DECODE_FAILED~;
		}
		char[]? rgba_res = image_pixels_to_rgba8(&decoded, allocator);
		if (catch err = rgba_res)
		{
			alloc::free(allocator, out);
			return err~;
		}
		defer alloc::free(allocator, rgba_res);
		for (sz p = 0; p < px_count; p++)
		{
			sz o = p * 4;
			out[p] = (float)((0.2126 * (double)rgba_res[o] + 0.7152 * (double)rgba_res[o + 1] + 0.0722 * (double)rgba_res[o + 2]) * INV255);
		}
		*width_out = decoded.width;
		*height_out = decoded.height;
		return out;
	}

	TexImage img = decode_tex_image_bytes(raw, 0, allocator)!;
	defer img.free();
	if (img.width == 0 || img.height == 0) return IMG_EMPTY~;
	sz px_count = (sz)img.width * (sz)img.height;
	if (img.rgba.len < px_count * 4) return IMG_DECODE_FAILED~;
	float[] out = alloc::new_array(allocator, float, px_count);
	for (sz p = 0; p < px_count; p++)
	{
		sz o = p * 4;
		out[p] = (float)((0.2126 * (double)img.rgba[o] + 0.7152 * (double)img.rgba[o + 1] + 0.0722 * (double)img.rgba[o + 2]) * INV255);
	}
	*width_out = img.width;
	*height_out = img.height;
	return out;
}

fn TexChannel? parse_channel_spec(String lhs) @local
{
	switch (lhs)
	{
		case "r": return TexChannel.R;
		case "g": return TexChannel.G;
		case "b": return TexChannel.B;
		case "a": return TexChannel.A;
		default:  return NOT_FOUND~;
	}
}

fn void assign_three_layer_token(
	KtxLayerLayout* out,
	bool* has_alpha_layer,
	uint* alpha_layer,
	uint layer,
	String token) @local
{
	sz eq = 0;
	while (eq < token.len && token[eq] != '=') eq++;
	if (eq == 0 || eq + 1 >= token.len) return;

	String lhs = token[:eq];
	String rhs = token[eq + 1..];

	if (lhs == "rgb" || lhs == "rgba")
	{
		switch (rhs)
		{
			case "basecolor":
			case "base_color":
			case "albedo":
			case "color":
			case "diffuse":
				out.albedo = { .valid = true, .layer = layer, .chan = TexChannel.LUMA };
				if (lhs == "rgba") out.albedo_has_alpha = true;
				out.valid = true;
			case "normal":
			case "nrm":
				out.normal = { .valid = true, .layer = layer, .chan = TexChannel.LUMA };
				out.valid = true;
			case "orm":
			case "ORM":
				out.orm = { .valid = true, .layer = layer, .chan = TexChannel.LUMA };
				out.valid = true;
			case "emissive":
			case "emission":
				out.emissive = { .valid = true, .layer = layer, .chan = TexChannel.LUMA };
				out.valid = true;
		}
		return;
	}

	TexChannel? chan = parse_channel_spec(lhs);
	if (catch chan) return;

	switch (rhs)
	{
		case "rough":
		case "roughness":
			out.rough = { .valid = true, .layer = layer, .chan = chan };
			out.valid = true;
		case "metal":
		case "metallic":
		case "metalness":
			out.metal = { .valid = true, .layer = layer, .chan = chan };
			out.valid = true;
		case "ao":
		case "occlusion":
			out.ao = { .valid = true, .layer = layer, .chan = chan };
			out.valid = true;
		case "height":
		case "disp":
		case "displacement":
			out.height = { .valid = true, .layer = layer, .chan = chan };
			out.valid = true;
		case "alpha":
		case "opacity":
			if (chan == TexChannel.A)
			{
				*has_alpha_layer = true;
				*alpha_layer = layer;
			}
	}
}

<*
 Parse a `three.layers` KTX2 metadata value into per-channel PBR layer bindings.

 Example input: `"srgb rgb=basecolor a=height; linear rgb=normal a=roughness"`.

 @param spec : "Raw `three.layers` text value"

 @return "Parsed `KtxLayerLayout` (`valid == false` when no known PBR channel tokens exist)"
*>
fn KtxLayerLayout parse_three_layers_layout(String spec)
{
	KtxLayerLayout out;
	bool has_alpha_layer = false;
	uint alpha_layer = 0;
	uint layer = 0;
	sz pos = 0;
	while (pos <= spec.len)
	{
		sz end = pos;
		while (end < spec.len && spec[end] != ';') end++;
		String raw_seg = end > pos ? spec[pos..end - 1] : "";
		String seg = raw_seg.trim(" \t\r\n");
		if (seg.len > 0)
		{
			sz tp = 0;
			while (tp < seg.len)
			{
				while (tp < seg.len && (seg[tp] == ' ' || seg[tp] == '\t')) tp++;
				sz te = tp;
				while (te < seg.len && seg[te] != ' ' && seg[te] != '\t') te++;
				if (te > tp)
				{
					assign_three_layer_token(&out, &has_alpha_layer, &alpha_layer, layer, seg[tp..te - 1]);
				}
				tp = te;
			}
			layer++;
		}
		if (end >= spec.len) break;
		pos = end + 1;
	}
	if (out.albedo.valid && has_alpha_layer && alpha_layer == out.albedo.layer)
	{
		out.albedo_has_alpha = true;
	}
	return out;
}

fn String find_folder_map(String dir, String[] stems, Allocator allocator) @local => @pool()
{
	String[4] exts = { ".ktx2", ".png", ".jpg", ".jpeg" };
	Path? base = path::tnew(dir);
	if (catch base) return "";

	foreach (stem : stems)
	{
		foreach (ext : exts)
		{
			String fname = string::tformat("%s%s", stem, ext);
			if (try full = base.tappend(fname))
			{
				String full_s = (String)full;
				if (file::is_file(full_s)) return full_s.copy(allocator);
			}
		}
	}
	return "";
}

<*
 Scan a material directory for conventional PBR map filenames (preferring `.ktx2`, then `.png`, `.jpg`, `.jpeg`).

 @param dir : "Resolved directory path"
 @param [&inout] allocator : "Owner allocator for discovered path strings"

 @return "Discovered map paths; caller frees with `FolderPbrMaps.free()`"
*>
fn FolderPbrMaps discover_folder_pbr_maps(String dir, Allocator allocator)
{
	$if env::WASM:
		return { .allocator = allocator };
	$else
		String[5] albedo_stems   = { "basecolor", "base_color", "albedo", "color", "diffuse" };
		String[3] normal_stems   = { "normal", "normal_gl", "nrm" };
		String[4] orm_stems      = { "orm", "ORM", "metallicroughness", "occlusionroughnessmetallic" };
		String[2] rough_stems    = { "roughness", "rough" };
		String[3] metal_stems    = { "metallic", "metal", "metalness" };
		String[3] ao_stems       = { "ao", "occlusion", "ambient_occlusion" };
		String[3] height_stems   = { "height", "displacement", "disp" };
		String[2] emissive_stems = { "emissive", "emission" };

		return {
			.allocator = allocator,
			.albedo = find_folder_map(dir, albedo_stems[..], allocator),
			.normal = find_folder_map(dir, normal_stems[..], allocator),
			.orm = find_folder_map(dir, orm_stems[..], allocator),
			.rough = find_folder_map(dir, rough_stems[..], allocator),
			.metal = find_folder_map(dir, metal_stems[..], allocator),
			.ao = find_folder_map(dir, ao_stems[..], allocator),
			.height = find_folder_map(dir, height_stems[..], allocator),
			.emissive = find_folder_map(dir, emissive_stems[..], allocator),
		};
	$endif
}

module kiln::tex @feat(!WASM);

import std::math;
import ktx::basis;
import ktx::codec;
import ktx::container;
import ktx::util;

<*
 Return true if `raw` begins with the 12-byte KTX2 file identifier.

 @param [in] raw : "Encoded file bytes"

 @return "True when `raw` is a KTX2 container"
*>
fn bool is_ktx2_bytes(char[] raw) @inline
{
	return raw.len >= container::HEADER_SIZE && raw[:12] == container::IDENTIFIER[..];
}

<*
 Return true when `raw` is a single-layer 2D KTX2 file eligible for glTF `KHR_texture_basisu` passthrough.

 @param [in] raw : "Encoded file bytes"

 @return "True for a valid 2D single-layer BasisLZ/UASTC KTX2 image"
*>
fn bool is_passthrough_ktx2(char[] raw)
{
	if (!is_ktx2_bytes(raw)) return false;
	// glTF `KHR_texture_basisu` requires vkFormat == 0 (ETC1S or UASTC), non-array 2D (depth 0, layers 0), 1 face.
	uint vk_fmt = util::rd32(raw, 12);
	uint depth = util::rd32(raw, 28);
	uint layers = util::rd32(raw, 32);
	uint faces = util::rd32(raw, 36);
	if (vk_fmt != 0 || depth != 0 || layers != 0 || faces != 1) return false;
	if (try bi = basis::info(raw))
	{
		return bi.width > 0 && bi.height > 0;
	}
	return false;
}

fn TexImage? decode_ktx2_tex_image(char[] raw, uint layer, Allocator allocator) @private
{
	uint vk_fmt = util::rd32(raw, 12);
	uint w = 0;
	uint h = 0;
	char[] rgba;

	if (vk_fmt == 0)
	{
		basis::Info? bi = basis::info(raw);
		if (catch bi) return IMG_DECODE_FAILED~;
		uint total_layers = math::max(bi.layers, 1u);
		if (layer >= total_layers) return IMG_LAYER_OUT_OF_RANGE~;

		// `basis::transcode` opens its own `@pool()`, so allocate directly on `allocator`.
		basis::Transcoded? tr = basis::transcode(allocator, raw, 0, layer, 0, basis::TF_RGBA32, 4);
		if (catch tr) return IMG_DECODE_FAILED~;
		w = tr.width;
		h = tr.height;
		rgba = tr.data;
	}
	else
	{
		@pool()
		{
			container::Texture? tex = container::read(tmem, raw);
			if (catch tex) return IMG_DECODE_FAILED~;
			if (layer >= tex.layers()) return IMG_LAYER_OUT_OF_RANGE~;

			char[]? img_bytes = tex.image(0, layer, 0);
			if (catch img_bytes) return IMG_DECODE_FAILED~;

			w = tex.level_width(0);
			h = tex.level_height(0);
			char[]? dec = codec::decode_image(allocator, tex.vk_format, img_bytes, w, h);
			if (catch dec) return IMG_DECODE_FAILED~;
			rgba = dec;
		};
	}

	if (w == 0 || h == 0 || rgba.len < (sz)w * (sz)h * 4)
	{
		if (rgba.len > 0) alloc::free(allocator, rgba);
		return IMG_EMPTY~;
	}

	char[] raw_copy;
	if (layer == 0 && is_passthrough_ktx2(raw))
	{
		raw_copy = alloc::new_array(allocator, char, raw.len);
		raw_copy[..] = raw[..];
	}

	return {
		.allocator = allocator,
		.width = w,
		.height = h,
		.rgba = rgba,
		.raw_ktx2 = raw_copy,
	};
}

<*
 Read a UTF-8 text metadata entry from a KTX2 key-value data section without decoding levels.

 Works uniformly for BasisLZ, Zstd, Zlib, and uncompressed KTX2 files. Trailing NUL bytes
 are stripped from the returned string.

 @param [in] raw : "KTX2 file bytes"
 @param key : "Exact metadata key (e.g. `three.layers`)"
 @param [&inout] allocator : "Owner allocator for returned string"

 @return "Owned copy of the metadata value"
 @return? IMG_KV_NOT_FOUND
*>
fn String? read_ktx2_kv_string(char[] raw, String key, Allocator allocator)
{
	if (!is_ktx2_bytes(raw)) return IMG_KV_NOT_FOUND~;
	uint kvd_off = util::rd32(raw, 56);
	uint kvd_len = util::rd32(raw, 60);
	if (kvd_len == 0 || (ulong)kvd_off + (ulong)kvd_len > (ulong)raw.len) return IMG_KV_NOT_FOUND~;

	char[] kvd = raw[(sz)kvd_off : (sz)kvd_len];
	sz p = 0;
	while (p + 4 <= kvd.len)
	{
		uint pair_len = util::rd32(kvd, p);
		p += 4;
		if (pair_len == 0 || (ulong)p + (ulong)pair_len > (ulong)kvd.len) break;

		char[] pair = kvd[p : (sz)pair_len];
		sz nul = 0;
		while (nul < pair.len && pair[nul] != 0) nul++;
		if (nul < pair.len)
		{
			String cur_key = (String)pair[:nul];
			if (cur_key == key)
			{
				char[] val = pair[nul + 1..];
				while (val.len > 0 && val[val.len - 1] == 0) val = val[:val.len - 1];
				return ((String)val).copy(allocator);
			}
		}

		p += (sz)pair_len + util::pad_len(4, (sz)pair_len);
	}
	return IMG_KV_NOT_FOUND~;
}

module kiln::tex @feat(WASM);

<* WASM stub: KTX2 decoding is disabled on freestanding WebAssembly. *>
fn bool is_ktx2_bytes(char[] raw) @inline => false;

<* WASM stub: KTX2 decoding is disabled on freestanding WebAssembly. *>
fn bool is_passthrough_ktx2(char[] raw) => false;

fn TexImage? decode_ktx2_tex_image(char[] raw, uint layer, Allocator allocator) @private => IMG_UNSUPPORTED_FORMAT~;

<* WASM stub: KTX2 metadata parsing is disabled on freestanding WebAssembly. *>
fn String? read_ktx2_kv_string(char[] raw, String key, Allocator allocator) => IMG_KV_NOT_FOUND~;
