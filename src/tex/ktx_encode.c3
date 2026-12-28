<*
 Shared KTX2 / Basis Universal texture map encoding for `.glb` export and `--maps-dir`.

 Centralizes codec selection (`AUTO` smart hybrid vs forced `UASTC` / `ETC1S`),
 alpha-channel stripping, mipmap generation with normal-map renormalization,
 and BasisLZ / Zstd supercompression.
*>
module kiln::tex;

import image;

<* Returned when KTX2 texture encoding fails or source image buffers are invalid. *>
excuse MAP_ENCODE_FAILED;

<* Output image format for `write_pbr_maps_dir` and `write_baked_scene_maps`. *>
enum MapWriteFormat : char
{
	PNG,        // Lossless PNG files (default)
	KTX2,       // Smart hybrid KTX2: ETC1S for sRGB color/emissive, UASTC+Zstd for linear & extension maps (respects ktx= hint)
	KTX2_UASTC, // UASTC 4x4 + Zstd for every map
	KTX2_ETC1S, // ETC1S + BasisLZ for every map
}

<* Semantic PBR channel role controlling sRGB transfer, normal-mip renormalization, and `AUTO` KTX2 codec choice. *>
enum MapRole : char
{
	ALBEDO,
	ORM,
	NORMAL,
	EMISSIVE,
	SHEEN,
	CLEARCOAT,
	CLEARCOAT_NORMAL,
	ANISOTROPY,
	SPECULAR,
	TRANSMISSION_VOLUME,
	HEIGHT,
	MASK,
}

<* Disk map output options for `write_pbr_maps_dir` and `write_baked_scene_maps`. *>
struct MapWriteOptions
{
	MapWriteFormat format;        // output image format (zero-init = PNG)
	int ktx_quality;              // KTX2 quality 1..100 (`0` -> `90`)
	bool disable_ktx_passthrough; // when false (default), write raw single-layer `.ktx2` passthrough blobs verbatim
}

module kiln::tex @feat(!WASM);

import std::math;
import image;
import ktx::basis;
import ktx::mipgen;

<*
 Resolve the `ktx::basis` codec constant (`ETC1S` or `UASTC_4X4`) for a map's format, hint, and PBR role.

 @param fmt : "Requested output format"
 @param hint : "Per-material `ktx=` codec preference (`AUTO`, `UASTC`, or `ETC1S`)"
 @param role : "Semantic PBR channel role"

 @return "`basis::ETC1S` or `basis::UASTC_4X4`"
*>
fn uint resolve_ktx_codec(MapWriteFormat fmt, KtxHint hint, MapRole role)
{
	switch (fmt)
	{
		case PNG:        return basis::ETC1S;
		case KTX2_UASTC: return basis::UASTC_4X4;
		case KTX2_ETC1S: return basis::ETC1S;
		case KTX2:
			switch (hint)
			{
				case UASTC: return basis::UASTC_4X4;
				case ETC1S: return basis::ETC1S;
				case AUTO:
					switch (role)
					{
						case NORMAL:
						case ORM:
						case HEIGHT:
						case MASK:
						case SHEEN:
						case CLEARCOAT:
						case CLEARCOAT_NORMAL:
						case ANISOTROPY:
						case SPECULAR:
						case TRANSMISSION_VOLUME:
							return basis::UASTC_4X4;
						case ALBEDO:
						case EMISSIVE:
							return basis::ETC1S;
					}
			}
	}
}

<*
 Encode an 8-bit `image::Image` into a supercompressed 2D KTX2 blob with mipmaps.

 @param [&in] img : "Source 8-bit image (`GRAYSCALE`, `GRAYSCALE_ALPHA`, `RGB`, or `RGBA`)"
 @param hint : "Per-material `ktx=` codec preference (`AUTO`, `UASTC`, or `ETC1S`)"
 @param role : "Semantic PBR channel role controlling sRGB, normal renormalization, and `AUTO` codec"
 @param fmt : "Target map format (`KTX2`, `KTX2_UASTC`, or `KTX2_ETC1S`)"
 @param ktx_quality : "KTX2 encoder quality 1..100 (`<= 0` -> `90`)"
 @param force_opaque : "When true, forces alpha = 255 across all pixels"
 @param [&inout] allocator : "Owner allocator for the returned KTX2 bytes"
 @require img.width > 0 && img.height > 0 : "Image must have positive dimensions"

 @return "Owned KTX2 byte slice allocated from `allocator`"
 @return? MAP_ENCODE_FAILED
*>
fn char[]? encode_map_ktx2(
	image::Image* img,
	KtxHint hint,
	MapRole role,
	MapWriteFormat fmt,
	int ktx_quality = 90,
	bool force_opaque = false,
	Allocator allocator = mem)
{
	sz pixel_count = (sz)img.width * (sz)img.height;
	if (pixel_count <= 0) return MAP_ENCODE_FAILED~;

	sz chans;
	switch (img.format)
	{
		case RGBA:            chans = 4;
		case RGB:             chans = 3;
		case GRAYSCALE_ALPHA: chans = 2;
		case GRAYSCALE:       chans = 1;
	}
	if (img.pixels.len < pixel_count * chans) return MAP_ENCODE_FAILED~;

	uint basis_fmt = resolve_ktx_codec(fmt, hint, role);
	bool is_srgb = (role == ALBEDO || role == EMISSIVE || role == SHEEN || role == SPECULAR);
	bool is_normal = (role == NORMAL || role == CLEARCOAT_NORMAL);
	mipgen::Options[1] mips = { { .srgb = is_srgb, .renormalize = is_normal } };
	CInt quality = (CInt)(ktx_quality > 0 ? math::clamp(ktx_quality, 1, 100) : 90);
	CInt effort = basis_fmt == basis::UASTC_4X4 ? (CInt)5 : (CInt)2;

	// `basis::encode` / `container::write` run inside `@pool()`, so encode onto `mem` when caller asks for `tmem`.
	Allocator enc_alloc = allocator == tmem ? mem : allocator;
	char[]? encoded_opt;
	@pool()
	{
		char[] rgba;
		switch (img.format)
		{
			case RGBA:
				if (force_opaque)
				{
					bool all_opaque = true;
					for (sz i = 3; i < pixel_count * 4; i += 4)
					{
						if (img.pixels[i] != 255)
						{
							all_opaque = false;
							break;
						}
					}
					if (all_opaque)
					{
						rgba = img.pixels[:pixel_count * 4];
					}
					else
					{
						rgba = alloc::new_array(tmem, char, pixel_count * 4);
						rgba[..] = img.pixels[:pixel_count * 4];
						for (sz i = 3; i < pixel_count * 4; i += 4) rgba[i] = 255;
					}
				}
				else
				{
					rgba = img.pixels[:pixel_count * 4];
				}
			case GRAYSCALE:
				rgba = alloc::new_array(tmem, char, pixel_count * 4);
				for (sz i = 0; i < pixel_count; i++)
				{
					char g = img.pixels[i];
					rgba[i * 4 + 0] = g;
					rgba[i * 4 + 1] = g;
					rgba[i * 4 + 2] = g;
					rgba[i * 4 + 3] = 255;
				}
			case GRAYSCALE_ALPHA:
				rgba = alloc::new_array(tmem, char, pixel_count * 4);
				for (sz i = 0; i < pixel_count; i++)
				{
					char g = img.pixels[i * 2 + 0];
					rgba[i * 4 + 0] = g;
					rgba[i * 4 + 1] = g;
					rgba[i * 4 + 2] = g;
					rgba[i * 4 + 3] = force_opaque ? 255 : img.pixels[i * 2 + 1];
				}
			case RGB:
				rgba = alloc::new_array(tmem, char, pixel_count * 4);
				for (sz i = 0; i < pixel_count; i++)
				{
					rgba[i * 4 + 0] = img.pixels[i * 3 + 0];
					rgba[i * 4 + 1] = img.pixels[i * 3 + 1];
					rgba[i * 4 + 2] = img.pixels[i * 3 + 2];
					rgba[i * 4 + 3] = 255;
				}
		}

		char[][1] one = { rgba };
		encoded_opt = basis::encode(
			enc_alloc,
			basis_fmt,
			one[..],
			img.width,
			img.height,
			basis::TexType.D2,
			{
				.quality = quality,
				.effort = effort,
				.srgb = is_srgb,
				.mipmaps = true,
				.image_mips = mips[..],
			}
		);
	};

	char[] ktx2_mem = encoded_opt ?? MAP_ENCODE_FAILED~!;
	if (allocator == tmem)
	{
		char[] out = alloc::new_array(tmem, char, ktx2_mem.len);
		out[..] = ktx2_mem[..];
		alloc::free(mem, ktx2_mem);
		return out;
	}
	return ktx2_mem;
}

module kiln::tex @feat(WASM);

import image;

<* WASM stub: KTX2/BasisU encoding is disabled on freestanding WebAssembly. *>
fn uint resolve_ktx_codec(MapWriteFormat fmt, KtxHint hint, MapRole role) => 0u;

<* WASM stub: KTX2/BasisU encoding is disabled on freestanding WebAssembly. *>
fn char[]? encode_map_ktx2(
	image::Image* img,
	KtxHint hint,
	MapRole role,
	MapWriteFormat fmt,
	int ktx_quality = 90,
	bool force_opaque = false,
	Allocator allocator = mem) => MAP_ENCODE_FAILED~;
