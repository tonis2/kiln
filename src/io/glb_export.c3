<*
 Binary glTF 2.0 (`.glb`) exporter for `kiln` scenes.

 `kiln` uses native right-handed Y-up coordinates in meters, matching glTF 2.0 directly.
 Unbaked materials are converted from display sRGB to linear light and emitted only when
 referenced by exported primitives, including Khronos PBR extensions
 (`KHR_materials_emissive_strength`, `KHR_materials_sheen`, `KHR_materials_clearcoat`,
 `KHR_materials_ior`, `KHR_materials_unlit`, `KHR_materials_anisotropy`,
 `KHR_materials_specular`, `KHR_materials_transmission`, `KHR_materials_volume`, and
 `KHR_materials_dispersion`). When a `BakedScene` is attached, per-part PBR maps (albedo,
 shared ORM, OpenGL tangent-space normal, and optional emissive, sheen, clearcoat,
 clearcoat-normal, anisotropy, specular, and shared transmission/thickness maps) plus
 `TEXCOORD_0` and MikkTSpace `TANGENT` attributes are embedded as core glTF PNG or
 `KHR_texture_basisu` KTX2 textures.
*>
module kiln::glb;

import std::collections::list;
import std::io;
import std::io::file;
import std::math;
import std::math::vector;
import gltf;
import image;
import image::png;
import ktx::basis;
import ktx::mipgen;
import kiln::kmath;
import kiln::mesh;
import kiln::tex;

<* Export failure excuses. *>
excuse EXPORT_EMPTY_SCENE, EXPORT_PART_NOT_FOUND, EXPORT_WRITE_FAILED;

<* Returned by `parse_texture_format` for an unrecognized format name. *>
excuse INVALID_TEXTURE_FORMAT;

<* Embedded glTF texture encoding format. *>
enum TextureFormat : char
{
	PNG,        // Lossless adaptive-filtered PNG (core glTF 2.0, default)
	KTX2,       // Smart KHR_texture_basisu hybrid: ETC1S for albedo/emissive, UASTC+Zstd for linear & extension maps (respects material ktx= hint)
	KTX2_UASTC, // UASTC 4x4 + Zstd for every map (highest fidelity, fast encode)
	KTX2_ETC1S, // ETC1S + BasisLZ for every map (smallest download size)
}

<*
 Parse a texture encoding format name (ASCII case-insensitive): `png`,
 `ktx2` / `ktx` / `basisu` / `basis`, `uastc` / `ktx2-uastc` / `ktx2_uastc`,
 or `etc1s` / `ktx2-etc1s` / `ktx2_etc1s`.

 @param name : "Format name string"

 @return "Parsed `TextureFormat`"
 @return? INVALID_TEXTURE_FORMAT
*>
fn TextureFormat? parse_texture_format(String name) => @pool()
{
	if (name.len == 0) return INVALID_TEXTURE_FORMAT~;
	char[] lower = alloc::new_array(tmem, char, name.len);
	foreach (i, ch : name)
	{
		lower[i] = (ch >= 'A' && ch <= 'Z') ? (char)(ch + ('a' - 'A')) : ch;
	}
	switch ((String)lower)
	{
		case "png":
			return PNG;
		case "ktx2":
		case "ktx":
		case "basisu":
		case "basis":
			return KTX2;
		case "uastc":
		case "ktx2-uastc":
		case "ktx2_uastc":
			return KTX2_UASTC;
		case "etc1s":
		case "ktx2-etc1s":
		case "ktx2_etc1s":
			return KTX2_ETC1S;
		default:
			return INVALID_TEXTURE_FORMAT~;
	}
}

<*
 Return the canonical lowercase name of a `TextureFormat`.

 @param self : "Texture format"

 @return "Canonical lowercase label"
*>
fn String TextureFormat.label(self)
{
	switch (self)
	{
		case PNG:        return "png";
		case KTX2:       return "ktx2";
		case KTX2_UASTC: return "uastc";
		case KTX2_ETC1S: return "etc1s";
	}
}

<* Options controlling which parts are exported, whether they are merged, optional baked PBR maps, texture encoding, and colliders. *>
struct GlbExportOptions
{
	String part_name;             // empty = export all visible parts; non-empty = export that part only
	bool merge_all;               // when true and part_name is empty, merge visible parts into one mesh/node
	tex::BakedScene* baked;       // optional pre-baked PBR geometry + textures; null exports flat materials
	ColliderMode collider_mode;   // optional KHR_physics_rigid_bodies / KHR_implicit_shapes collider mode
	TextureFormat texture_format; // embedded glTF texture format (PNG default, or KTX2 / KTX2_UASTC / KTX2_ETC1S)
	int ktx_quality;              // KTX2 encoding quality (0 = default 90; clamped 1..100 when > 0)
	bool cull_hidden;             // when true, cull 100%-covered contact faces while keeping watertight colliders
}

<* Summary counts of geometry, colliders, and bytes written to a `.glb` file. *>
struct GlbExportStats
{
	sz nodes;            // glTF visual nodes emitted
	sz meshes;           // glTF visual meshes emitted
	sz primitives;       // glTF visual primitives emitted across all meshes
	sz materials;        // unique glTF materials emitted
	sz vertices;         // compacted visual vertices emitted across all primitives
	sz triangles;        // visual triangles emitted across all primitives
	sz colliders;        // KHR_physics_rigid_bodies colliders emitted
	sz collider_meshes;  // collision-only glTF hull meshes emitted
	sz bytes;            // `.glb` file size written to disk in bytes
}

fn MatId normalize_mat(mesh::Scene* scene, MatId id) @private @inline
{
	return (sz)id < scene.materials.len() ? id : (MatId)0;
}

fn uint resolve_material(
	GltfBuilder* builder,
	mesh::Scene* scene,
	int[] mat_remap,
	MatId id,
	GlbExportStats* stats
) @private
{
	sz key = (sz)id;
	if (mat_remap[key] >= 0) return (uint)mat_remap[key];

	MaterialDef def = scene.material_of(id);
	Vec4 base_color = {
		kmath::srgb_to_linear(def.base_color.x),
		kmath::srgb_to_linear(def.base_color.y),
		kmath::srgb_to_linear(def.base_color.z),
		math::clamp(def.base_color.w, 0.0f, 1.0f),
	};
	AlphaMode alpha_mode = base_color.w < 0.999f ? AlphaMode.BLEND : AlphaMode.OPAQUE;
	float metallic = math::clamp(def.metallic, 0.0f, 1.0f);
	float roughness = math::clamp(def.roughness, 0.0f, 1.0f);

	uint gltf_mat = builder.add_material(
		def.name,
		base_color: base_color,
		metallic: metallic,
		roughness: roughness,
		double_sided: def.double_sided,
		alpha_mode: alpha_mode
	);

	Vec3 em = {
		kmath::srgb_to_linear(def.emissive.x),
		kmath::srgb_to_linear(def.emissive.y),
		kmath::srgb_to_linear(def.emissive.z),
	};
	if (em.x > 0.0f || em.y > 0.0f || em.z > 0.0f)
	{
		float strength = def.emissive_strength > 0.0f ? def.emissive_strength : 1.0f;
		if (strength > 1.0f)
		{
			em = {
				math::clamp(em.x, 0.0f, 1.0f),
				math::clamp(em.y, 0.0f, 1.0f),
				math::clamp(em.z, 0.0f, 1.0f),
			};
			builder.set_material_maps(gltf_mat, emissive_factor: em);
			builder.set_material_emissive_strength(gltf_mat, strength);
		}
		else
		{
			em = em * strength;
			em = {
				math::clamp(em.x, 0.0f, 1.0f),
				math::clamp(em.y, 0.0f, 1.0f),
				math::clamp(em.z, 0.0f, 1.0f),
			};
			builder.set_material_maps(gltf_mat, emissive_factor: em);
		}
	}

	mat_remap[key] = (int)gltf_mat;
	stats.materials++;

	if (def.unlit)
	{
		// Per KHR_materials_unlit, unlit materials omit lighting extensions.
		builder.set_material_unlit(gltf_mat, true);
		return gltf_mat;
	}

	if (def.has_ior && def.ior >= 0.0f && math::abs(def.ior - 1.5f) > 1e-5f)
	{
		builder.set_material_ior(gltf_mat, def.ior);
	}
	if (def.sheen_color.x > 1e-5f || def.sheen_color.y > 1e-5f || def.sheen_color.z > 1e-5f)
	{
		Vec3 lin_sheen = {
			kmath::srgb_to_linear(def.sheen_color.x),
			kmath::srgb_to_linear(def.sheen_color.y),
			kmath::srgb_to_linear(def.sheen_color.z),
		};
		builder.set_material_sheen(
			gltf_mat,
			color_factor: lin_sheen,
			roughness_factor: math::clamp(def.sheen_roughness, 0.0f, 1.0f)
		);
	}
	if (def.clearcoat > 1e-5f)
	{
		builder.set_material_clearcoat(
			gltf_mat,
			factor: math::clamp(def.clearcoat, 0.0f, 1.0f),
			roughness_factor: math::clamp(def.clearcoat_roughness, 0.0f, 1.0f)
		);
	}
	if (def.anisotropy > 1e-5f)
	{
		float rot = math::is_finite(def.anisotropy_rotation) ? def.anisotropy_rotation : 0.0f;
		builder.set_material_anisotropy(
			gltf_mat,
			strength: math::clamp(def.anisotropy, 0.0f, 1.0f),
			rotation: rot
		);
	}
	if (def.has_specular)
	{
		Vec3 lin_sc = {
			kmath::srgb_to_linear(def.specular_color.x),
			kmath::srgb_to_linear(def.specular_color.y),
			kmath::srgb_to_linear(def.specular_color.z),
		};
		float spec_f = math::clamp(def.specular, 0.0f, 1.0f);
		if (math::abs(spec_f - 1.0f) > 1e-5f
			|| math::abs(lin_sc.x - 1.0f) > 1e-5f
			|| math::abs(lin_sc.y - 1.0f) > 1e-5f
			|| math::abs(lin_sc.z - 1.0f) > 1e-5f)
		{
			builder.set_material_specular(gltf_mat, factor: spec_f, color_factor: lin_sc);
		}
	}
	if (def.transmission > 1e-5f)
	{
		builder.set_material_transmission(gltf_mat, factor: math::clamp(def.transmission, 0.0f, 1.0f));
	}
	if (def.has_volume || def.thickness > 1e-5f || def.attenuation_distance > 1e-5f)
	{
		Vec3f att_srgb = def.effective_attenuation_color();
		Vec3 lin_ac = {
			kmath::srgb_to_linear(att_srgb.x),
			kmath::srgb_to_linear(att_srgb.y),
			kmath::srgb_to_linear(att_srgb.z),
		};
		float thick = math::is_finite(def.thickness) ? math::max(def.thickness, 0.0f) : 0.0f;
		float att_dist = (math::is_finite(def.attenuation_distance) && def.attenuation_distance > 1e-5f)
			? def.attenuation_distance
			: 0.0f;
		if (thick > 1e-5f
			|| att_dist > 1e-5f
			|| math::abs(lin_ac.x - 1.0f) > 1e-5f
			|| math::abs(lin_ac.y - 1.0f) > 1e-5f
			|| math::abs(lin_ac.z - 1.0f) > 1e-5f)
		{
			builder.set_material_volume(
				gltf_mat,
				thickness_factor: thick,
				attenuation_distance: att_dist,
				attenuation_color: lin_ac
			);
		}
	}
	if (math::is_finite(def.dispersion) && def.dispersion > 1e-5f)
	{
		builder.set_material_dispersion(gltf_mat, def.dispersion);
	}

	return gltf_mat;
}

enum MapRole : char @private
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
}

struct TexEncodeOpts @private
{
	TextureFormat format;
	int ktx_quality;
}

fn uint resolve_ktx_codec(TextureFormat fmt, tex::KtxHint hint, MapRole role) @private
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

fn uint? add_png_texture(
	GltfBuilder* builder,
	String name,
	image::Image* img,
	int sampler_idx
) @private => @pool()
{
	char[]? png_bytes = image::png::save_bytes(img, tmem);
	if (catch png_bytes) return EXPORT_WRITE_FAILED~;
	uint img_idx = builder.add_image(name, png_bytes, gltf::ImageType.IMAGE_PNG);
	return builder.add_texture(img_idx, sampler_idx);
}

fn uint? add_encoded_texture(
	GltfBuilder* builder,
	String name,
	image::Image* img,
	tex::KtxHint hint,
	MapRole role,
	int sampler_idx,
	TexEncodeOpts enc,
	bool force_opaque = false
) @private => @pool()
{
	if (enc.format == PNG)
	{
		return add_png_texture(builder, name, img, sampler_idx);
	}

	sz pixel_count = (sz)img.width * (sz)img.height;
	char[] rgba;
	if (img.format == RGBA)
	{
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
	}
	else
	{
		rgba = alloc::new_array(tmem, char, pixel_count * 4);
		for (sz i = 0; i < pixel_count; i++)
		{
			rgba[i * 4 + 0] = img.pixels[i * 3 + 0];
			rgba[i * 4 + 1] = img.pixels[i * 3 + 1];
			rgba[i * 4 + 2] = img.pixels[i * 3 + 2];
			rgba[i * 4 + 3] = 255;
		}
	}

	bool is_srgb = (role == ALBEDO || role == EMISSIVE || role == SHEEN || role == SPECULAR);
	bool is_normal = (role == NORMAL || role == CLEARCOAT_NORMAL);
	mipgen::Options[1] mips = { { .srgb = is_srgb, .renormalize = is_normal } };
	uint basis_fmt = resolve_ktx_codec(enc.format, hint, role);
	CInt quality = (CInt)(enc.ktx_quality > 0 ? math::clamp(enc.ktx_quality, 1, 100) : 90);
	CInt effort = basis_fmt == basis::UASTC_4X4 ? (CInt)5 : (CInt)2;
	char[][1] one = { rgba };

	// `basis::encode` / `container::write` run inside `@pool()`, so return bytes on `mem` to avoid popping them.
	char[]? ktx2_bytes = basis::encode(
		mem,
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
	if (catch ktx2_bytes) return EXPORT_WRITE_FAILED~;
	defer alloc::free(mem, ktx2_bytes);

	uint img_idx = builder.add_image(name, ktx2_bytes, gltf::ImageType.IMAGE_KTX2);
	builder.require_extension(gltf::TEXTURE_BASISU_EXTENSION);
	return builder.add_texture(img_idx, sampler_idx, extension: gltf::TEXTURE_BASISU_EXTENSION);
}

fn uint? add_albedo_png_texture(
	GltfBuilder* builder,
	String name,
	tex::BakedPbrTextures* btex,
	int sampler_idx
) @private => @pool()
{
	if (btex.has_alpha)
	{
		image::Image img = {
			.width = btex.width,
			.height = btex.height,
			.bit_depth = 8,
			.format = RGBA,
			.pixels = btex.albedo_rgba,
		};
		return add_png_texture(builder, name, &img, sampler_idx);
	}

	sz pixel_count = (sz)btex.width * (sz)btex.height;
	char[] rgb = alloc::new_array(tmem, char, pixel_count * 3);
	for (sz i = 0; i < pixel_count; i++)
	{
		rgb[i * 3 + 0] = btex.albedo_rgba[i * 4 + 0];
		rgb[i * 3 + 1] = btex.albedo_rgba[i * 4 + 1];
		rgb[i * 3 + 2] = btex.albedo_rgba[i * 4 + 2];
	}
	image::Image img = {
		.width = btex.width,
		.height = btex.height,
		.bit_depth = 8,
		.format = RGB,
		.pixels = rgb,
	};
	return add_png_texture(builder, name, &img, sampler_idx);
}

fn uint? add_albedo_texture(
	GltfBuilder* builder,
	String name,
	tex::BakedPbrTextures* btex,
	int sampler_idx,
	TexEncodeOpts enc
) @private
{
	if (enc.format == PNG)
	{
		return add_albedo_png_texture(builder, name, btex, sampler_idx);
	}
	image::Image img = {
		.width = btex.width,
		.height = btex.height,
		.bit_depth = 8,
		.format = RGBA,
		.pixels = btex.albedo_rgba,
	};
	return add_encoded_texture(
		builder,
		name,
		&img,
		btex.ktx_hint,
		ALBEDO,
		sampler_idx,
		enc,
		force_opaque: !btex.has_alpha
	);
}

fn WriteTextureRef texture_ref_transformed(uint tex_idx, tex::BakedPbrTextures* btex) @private @inline
{
	Vec2 scale = (btex.uv_scale.x != 0.0f || btex.uv_scale.y != 0.0f)
		? (Vec2){ btex.uv_scale.x, btex.uv_scale.y }
		: (Vec2){ 1.0f, 1.0f };
	return {
		.texture = (int)tex_idx,
		.rotation = btex.uv_rot,
		.offset = { btex.uv_offset.x, btex.uv_offset.y },
		.scale = scale,
	};
}

fn uint? emit_baked_material(
	GltfBuilder* builder,
	mesh::Scene* scene,
	String part_name,
	bool multi_part,
	MatId mat_id,
	tex::BakedPbrTextures* btex,
	int* sampler_idx,
	TexEncodeOpts enc,
	GlbExportStats* stats
) @private => @pool()
{
	if (*sampler_idx < 0)
	{
		*sampler_idx = (int)builder.add_texture_sampler();
	}
	int samp = *sampler_idx;

	MaterialDef mat_def = scene.material_of(mat_id);
	String mat_label = multi_part ? string::tformat("%s_%s", part_name, mat_def.name) : mat_def.name;
	sz pixel_count = (sz)btex.width * (sz)btex.height;

	uint albedo_tex = add_albedo_texture(
		builder,
		string::tformat("%s_albedo", mat_label),
		btex,
		samp,
		enc)!;

	image::Image orm_img = {
		.width = btex.width,
		.height = btex.height,
		.bit_depth = 8,
		.format = RGB,
		.pixels = btex.orm_rgb,
	};
	uint orm_tex = add_encoded_texture(
		builder,
		string::tformat("%s_orm", mat_label),
		&orm_img,
		btex.ktx_hint,
		ORM,
		samp,
		enc)!;

	image::Image normal_img = {
		.width = btex.width,
		.height = btex.height,
		.bit_depth = 8,
		.format = RGB,
		.pixels = btex.normal_rgb,
	};
	uint normal_tex = add_encoded_texture(
		builder,
		string::tformat("%s_normal", mat_label),
		&normal_img,
		btex.ktx_hint,
		NORMAL,
		samp,
		enc)!;

	bool has_emissive = btex.has_emissive && btex.emissive_rgb.len >= pixel_count * 3;
	WriteTextureRef emissive_ref = gltf::NO_TEXTURE_REF;
	Vec3 emissive_factor = { 0.0f, 0.0f, 0.0f };
	if (has_emissive)
	{
		image::Image emissive_img = {
			.width = btex.width,
			.height = btex.height,
			.bit_depth = 8,
			.format = RGB,
			.pixels = btex.emissive_rgb,
		};
		uint emissive_tex = add_encoded_texture(
			builder,
			string::tformat("%s_emissive", mat_label),
			&emissive_img,
			btex.ktx_hint,
			EMISSIVE,
			samp,
			enc)!;
		emissive_ref = texture_ref_transformed(emissive_tex, btex);
		emissive_factor = { 1.0f, 1.0f, 1.0f };
	}

	AlphaMode alpha_mode = btex.has_alpha ? AlphaMode.BLEND : AlphaMode.OPAQUE;
	uint gltf_mat = builder.add_material(
		mat_label,
		base_color: { 1.0f, 1.0f, 1.0f, 1.0f },
		metallic: 1.0f,
		roughness: 1.0f,
		base_color_texture: texture_ref_transformed(albedo_tex, btex),
		double_sided: mat_def.double_sided,
		alpha_mode: alpha_mode
	);

	// Occlusion (R) and metallic-roughness (G/B) share the single packed ORM texture.
	WriteTextureRef orm_ref = texture_ref_transformed(orm_tex, btex);
	builder.set_material_maps(
		gltf_mat,
		normal: texture_ref_transformed(normal_tex, btex),
		occlusion: orm_ref,
		emissive: emissive_ref,
		emissive_factor: emissive_factor,
		metallic_roughness: orm_ref
	);

	if (has_emissive && btex.emissive_strength > 1.0f + 1e-4f)
	{
		builder.set_material_emissive_strength(gltf_mat, btex.emissive_strength);
	}

	if (btex.unlit)
	{
		// Per KHR_materials_unlit, unlit materials omit lighting extensions and their maps.
		builder.set_material_unlit(gltf_mat, true);
		stats.materials++;
		return gltf_mat;
	}

	if (btex.has_ior && btex.ior >= 0.0f && math::abs(btex.ior - 1.5f) > 1e-5f)
	{
		builder.set_material_ior(gltf_mat, btex.ior);
	}

	if (btex.has_sheen)
	{
		if (btex.has_sheen_texture && btex.sheen_rgba.len >= pixel_count * 4)
		{
			image::Image sheen_img = {
				.width = btex.width,
				.height = btex.height,
				.bit_depth = 8,
				.format = RGBA,
				.pixels = btex.sheen_rgba,
			};
			// Preserve alpha (linear sheen roughness) alongside sRGB RGB sheen color.
			uint sheen_tex = add_encoded_texture(
				builder,
				string::tformat("%s_sheen", mat_label),
				&sheen_img,
				btex.ktx_hint,
				SHEEN,
				samp,
				enc,
				force_opaque: false)!;
			WriteTextureRef sheen_ref = texture_ref_transformed(sheen_tex, btex);
			builder.set_material_sheen(
				gltf_mat,
				color_factor: { 1.0f, 1.0f, 1.0f },
				color_texture: sheen_ref,
				roughness_factor: 1.0f,
				roughness_texture: sheen_ref
			);
		}
		else
		{
			Vec3 lin_sheen = {
				kmath::srgb_to_linear(btex.sheen_color_factor.x),
				kmath::srgb_to_linear(btex.sheen_color_factor.y),
				kmath::srgb_to_linear(btex.sheen_color_factor.z),
			};
			builder.set_material_sheen(
				gltf_mat,
				color_factor: lin_sheen,
				roughness_factor: math::clamp(btex.sheen_roughness_factor, 0.0f, 1.0f)
			);
		}
	}

	if (btex.has_clearcoat)
	{
		WriteTextureRef cc_ref = gltf::NO_TEXTURE_REF;
		float cc_factor = math::clamp(btex.clearcoat_factor, 0.0f, 1.0f);
		float cc_rough = math::clamp(btex.clearcoat_roughness_factor, 0.0f, 1.0f);
		if (btex.has_clearcoat_texture && btex.clearcoat_rgb.len >= pixel_count * 3)
		{
			image::Image cc_img = {
				.width = btex.width,
				.height = btex.height,
				.bit_depth = 8,
				.format = RGB,
				.pixels = btex.clearcoat_rgb,
			};
			uint cc_tex = add_encoded_texture(
				builder,
				string::tformat("%s_clearcoat", mat_label),
				&cc_img,
				btex.ktx_hint,
				CLEARCOAT,
				samp,
				enc)!;
			cc_ref = texture_ref_transformed(cc_tex, btex);
			cc_factor = 1.0f;
			cc_rough = 1.0f;
		}

		WriteTextureRef cc_norm_ref = gltf::NO_TEXTURE_REF;
		if (btex.has_clearcoat_normal && btex.clearcoat_normal_rgb.len >= pixel_count * 3)
		{
			image::Image cc_norm_img = {
				.width = btex.width,
				.height = btex.height,
				.bit_depth = 8,
				.format = RGB,
				.pixels = btex.clearcoat_normal_rgb,
			};
			uint cc_norm_tex = add_encoded_texture(
				builder,
				string::tformat("%s_clearcoat_normal", mat_label),
				&cc_norm_img,
				btex.ktx_hint,
				CLEARCOAT_NORMAL,
				samp,
				enc)!;
			cc_norm_ref = texture_ref_transformed(cc_norm_tex, btex);
		}

		builder.set_material_clearcoat(
			gltf_mat,
			factor: cc_factor,
			texture: cc_ref,
			roughness_factor: cc_rough,
			roughness_texture: cc_ref,
			normal_texture: cc_norm_ref,
			normal_scale: 1.0f
		);
	}

	if (btex.has_anisotropy)
	{
		if (btex.has_anisotropy_texture && btex.anisotropy_rgb.len >= pixel_count * 3)
		{
			image::Image aniso_img = {
				.width = btex.width,
				.height = btex.height,
				.bit_depth = 8,
				.format = RGB,
				.pixels = btex.anisotropy_rgb,
			};
			uint aniso_tex = add_encoded_texture(
				builder,
				string::tformat("%s_anisotropy", mat_label),
				&aniso_img,
				btex.ktx_hint,
				ANISOTROPY,
				samp,
				enc)!;
			builder.set_material_anisotropy(
				gltf_mat,
				strength: 1.0f,
				rotation: 0.0f,
				texture: texture_ref_transformed(aniso_tex, btex)
			);
		}
		else
		{
			float rot = math::is_finite(btex.anisotropy_rotation) ? btex.anisotropy_rotation : 0.0f;
			builder.set_material_anisotropy(
				gltf_mat,
				strength: math::clamp(btex.anisotropy_strength, 0.0f, 1.0f),
				rotation: rot
			);
		}
	}

	if (btex.has_specular)
	{
		if (btex.has_specular_texture && btex.specular_rgba.len >= pixel_count * 4)
		{
			image::Image spec_img = {
				.width = btex.width,
				.height = btex.height,
				.bit_depth = 8,
				.format = RGBA,
				.pixels = btex.specular_rgba,
			};
			// Preserve alpha (linear specularFactor) alongside sRGB RGB specularColor.
			uint spec_tex = add_encoded_texture(
				builder,
				string::tformat("%s_specular", mat_label),
				&spec_img,
				btex.ktx_hint,
				SPECULAR,
				samp,
				enc,
				force_opaque: false)!;
			WriteTextureRef spec_ref = texture_ref_transformed(spec_tex, btex);
			builder.set_material_specular(
				gltf_mat,
				factor: 1.0f,
				texture: spec_ref,
				color_factor: { 1.0f, 1.0f, 1.0f },
				color_texture: spec_ref
			);
		}
		else
		{
			Vec3 lin_sc = {
				kmath::srgb_to_linear(btex.specular_color_factor.x),
				kmath::srgb_to_linear(btex.specular_color_factor.y),
				kmath::srgb_to_linear(btex.specular_color_factor.z),
			};
			builder.set_material_specular(
				gltf_mat,
				factor: math::clamp(btex.specular_factor, 0.0f, 1.0f),
				color_factor: lin_sc
			);
		}
	}

	WriteTextureRef tv_ref = gltf::NO_TEXTURE_REF;
	if (((btex.has_transmission && btex.has_transmission_texture)
		|| (btex.has_volume && btex.has_thickness_texture))
		&& btex.transmission_volume_rgb.len >= pixel_count * 3)
	{
		image::Image tv_img = {
			.width = btex.width,
			.height = btex.height,
			.bit_depth = 8,
			.format = RGB,
			.pixels = btex.transmission_volume_rgb,
		};
		// R carries transmissionFactor and G carries normalized thicknessFactor in one shared map.
		uint tv_tex = add_encoded_texture(
			builder,
			string::tformat("%s_transmission_volume", mat_label),
			&tv_img,
			btex.ktx_hint,
			TRANSMISSION_VOLUME,
			samp,
			enc)!;
		tv_ref = texture_ref_transformed(tv_tex, btex);
	}

	if (btex.has_transmission)
	{
		if (btex.has_transmission_texture && tv_ref.texture >= 0)
		{
			builder.set_material_transmission(gltf_mat, factor: 1.0f, texture: tv_ref);
		}
		else
		{
			builder.set_material_transmission(
				gltf_mat,
				factor: math::clamp(btex.transmission_factor, 0.0f, 1.0f)
			);
		}
	}

	if (btex.has_volume)
	{
		Vec3 lin_ac = {
			kmath::srgb_to_linear(btex.attenuation_color.x),
			kmath::srgb_to_linear(btex.attenuation_color.y),
			kmath::srgb_to_linear(btex.attenuation_color.z),
		};
		float thick = math::is_finite(btex.thickness_factor) ? math::max(btex.thickness_factor, 0.0f) : 0.0f;
		float att_dist = (math::is_finite(btex.attenuation_distance) && btex.attenuation_distance > 1e-5f)
			? btex.attenuation_distance
			: 0.0f;
		WriteTextureRef thick_ref = (btex.has_thickness_texture && tv_ref.texture >= 0)
			? tv_ref
			: gltf::NO_TEXTURE_REF;
		builder.set_material_volume(
			gltf_mat,
			thickness_factor: thick,
			thickness_texture: thick_ref,
			attenuation_distance: att_dist,
			attenuation_color: lin_ac
		);
	}

	if (math::is_finite(btex.dispersion) && btex.dispersion > 1e-5f)
	{
		builder.set_material_dispersion(gltf_mat, btex.dispersion);
	}

	stats.materials++;
	return gltf_mat;
}

fn void emit_primitive_bucket(
	GltfBuilder* builder,
	uint gltf_mesh,
	uint gltf_mat,
	TriMesh* tri,
	Vec3 pos_offset,
	sz[] bucket_tris,
	bool has_uvs,
	bool has_tangents,
	uint[] remap,
	uint[] seen,
	uint tag,
	GlbExportStats* stats
) @private => @pool()
{
	List {Vec3} prim_pos;
	prim_pos.tinit();
	List {Vec3} prim_norm;
	prim_norm.tinit();
	List {Vec2} prim_uv;
	if (has_uvs) prim_uv.tinit();
	List {Vec4} prim_tan;
	if (has_tangents) prim_tan.tinit();
	List {uint} prim_idx;
	prim_idx.tinit(bucket_tris.len * 3);

	// Cache-order the triangles first; compacting in that order then numbers vertices by
	// first use, so attribute fetches also stream sequentially.
	List {uint} src_idx;
	src_idx.tinit(bucket_tris.len * 3);
	foreach (ti : bucket_tris) src_idx.push_all(tri.indices.array_view()[ti * 3 : 3]);
	mesh::optimize_vertex_cache(src_idx.array_view(), tri.positions.len());

	foreach (src : src_idx)
	{
		uint dst;
		if (seen[src] == tag)
		{
			dst = remap[src];
		}
		else
		{
			dst = (uint)prim_pos.len();
			seen[src] = tag;
			remap[src] = dst;
			prim_pos.push(tri.positions[src] + pos_offset);
			prim_norm.push(tri.normals[src]);
			if (has_uvs) prim_uv.push(tri.uvs[src]);
			if (has_tangents) prim_tan.push(tri.tangents[src]);
		}
		prim_idx.push(dst);
	}

	WriteAttribute[4] attrs;
	sz attr_count = 0;
	attrs[attr_count++] = { .name = "POSITION", .accessor = builder.add_positions(prim_pos.array_view()) };
	attrs[attr_count++] = { .name = "NORMAL", .accessor = builder.add_vec3(prim_norm.array_view()) };
	if (has_uvs)
	{
		attrs[attr_count++] = { .name = "TEXCOORD_0", .accessor = builder.add_vec2(prim_uv.array_view()) };
	}
	if (has_tangents)
	{
		attrs[attr_count++] = { .name = "TANGENT", .accessor = builder.add_vec4(prim_tan.array_view()) };
	}

	uint idx_acc = builder.add_indices(prim_idx.array_view());
	builder.add_primitive(gltf_mesh, attrs[0:attr_count], indices: (int)idx_acc, material: (int)gltf_mat);

	stats.primitives++;
	stats.vertices += prim_pos.len();
	stats.triangles += bucket_tris.len;
}

fn sz? emit_tri_primitives(
	GltfBuilder* builder,
	mesh::Scene* scene,
	int[] mat_remap,
	uint gltf_mesh,
	TriMesh* tri,
	Vec3 pos_offset,
	tex::BakedPart* baked_part,
	bool multi_part,
	int* sampler_idx,
	TexEncodeOpts enc,
	GlbExportStats* stats
) @private => @pool()
{
	sz vert_count = tri.positions.len();
	sz tri_count = math::min(tri.tri_materials.len(), tri.indices.len() / 3);
	if (vert_count == 0 || tri_count == 0) return 0;

	bool has_uvs = tri.uvs.len() == vert_count;
	bool has_tangents = tri.tangents.len() == vert_count;

	// Discover material buckets in first-seen order and count triangles per bucket.
	List {MatId} prim_mats;
	prim_mats.tinit();
	List {sz} mat_counts;
	mat_counts.tinit();
	sz[] mat_to_bucket = alloc::new_array(tmem, sz, scene.materials.len());
	foreach (&slot : mat_to_bucket) *slot = -1;

	sz[] tri_bucket = alloc::new_array(tmem, sz, tri_count);
	for (sz ti = 0; ti < tri_count; ti++)
	{
		MatId mid = normalize_mat(scene, tri.tri_materials[ti]);
		sz bucket = mat_to_bucket[(sz)mid];
		if (bucket >= 0)
		{
			mat_counts[bucket]++;
		}
		else
		{
			bucket = prim_mats.len();
			prim_mats.push(mid);
			mat_counts.push(1);
			mat_to_bucket[(sz)mid] = bucket;
		}
		tri_bucket[ti] = bucket;
	}

	// Counting-sort triangle indices by bucket so primitive face order stays deterministic.
	sz bucket_count = prim_mats.len();
	sz[] offsets = alloc::new_array(tmem, sz, bucket_count + 1);
	for (sz b = 0; b < bucket_count; b++) offsets[b + 1] = offsets[b] + mat_counts[b];

	sz[] cursor = alloc::new_array(tmem, sz, bucket_count);
	for (sz b = 0; b < bucket_count; b++) cursor[b] = offsets[b];

	sz[] ordered_tris = alloc::new_array(tmem, sz, tri_count);
	for (sz ti = 0; ti < tri_count; ti++)
	{
		sz b = tri_bucket[ti];
		ordered_tris[cursor[b]++] = ti;
	}

	uint[] remap = alloc::new_array(tmem, uint, vert_count);
	uint[] seen = alloc::new_array(tmem, uint, vert_count);

	for (sz b = 0; b < bucket_count; b++)
	{
		MatId mid = prim_mats[b];
		uint gltf_mat;
		tex::BakedPbrTextures* btex = baked_part != null ? (baked_part.find_texture(mid) ?? null) : null;
		if (btex != null)
		{
			gltf_mat = emit_baked_material(
				builder,
				scene,
				baked_part.part_name,
				multi_part,
				mid,
				btex,
				sampler_idx,
				enc,
				stats)!;
		}
		else
		{
			gltf_mat = resolve_material(builder, scene, mat_remap, mid, stats);
		}

		sz[] bucket_tris = ordered_tris[offsets[b]:mat_counts[b]];
		emit_primitive_bucket(
			builder,
			gltf_mesh,
			gltf_mat,
			tri,
			pos_offset,
			bucket_tris,
			has_uvs,
			has_tangents,
			remap,
			seen,
			(uint)(b + 1),
			stats
		);
	}

	return bucket_count;
}

fn void emit_watertight_node_collider(
	GltfBuilder* builder,
	uint node_idx,
	int visual_mesh_idx,
	String name,
	TriMesh* visual_tri,
	TriMesh* collider_tri,
	ColliderMode mode,
	GlbExportStats* stats
) @private => @pool()
{
	if (mode == NONE) return;
	TriMesh* src = collider_tri != null ? collider_tri : visual_tri;
	if (src == null || src.positions.len() == 0) return;
	// If visual triangles were culled, emit a collision-only watertight trimesh instead of reusing the open visual mesh.
	if (mode == MESH && collider_tri != null && collider_tri != visual_tri
		&& (visual_tri == null || collider_tri.indices.len() != visual_tri.indices.len()))
	{
		int col_mesh = emit_collision_trimesh(builder, string::tformat("%s.collider", name), collider_tri, stats);
		attach_mesh_collider(builder, node_idx, name, col_mesh, false, DIRECT, stats);
		return;
	}
	emit_node_collider(builder, node_idx, visual_mesh_idx, name, src, mode, stats);
}

fn TriMesh build_scene_combined_tri(mesh::Scene* scene, Allocator allocator) @private => @pool()
{
	TriMesh combined;
	combined.init(allocator);
	foreach (&part : scene.parts)
	{
		if (part.hidden || part.mesh.verts.len() == 0 || part.mesh.faces.len() == 0) continue;
		TriMesh ptri = part.mesh.triangulate(tmem);
		if (ptri.positions.len() == 0 || ptri.indices.len() < 3) continue;
		uint base_vert = (uint)combined.positions.len();
		Vec3f offset = kmath::vec3d_to_f(part.mesh.pivot);
		foreach (pos : ptri.positions) combined.positions.push(pos + offset);
		foreach (idx : ptri.indices) combined.indices.push(idx + base_vert);
	}
	return combined;
}

<*
 Emit one mesh and root node from `tri`, partitioning triangles by material id.
 @require tri.normals.len() == tri.positions.len() : "Normals must match positions"
*>
fn bool? emit_tri_mesh(
	GltfBuilder* builder,
	mesh::Scene* scene,
	int[] mat_remap,
	String name,
	TriMesh* tri,
	Vec3 translation,
	tex::BakedPart* baked_part,
	bool multi_part,
	int* sampler_idx,
	ColliderMode collider_mode,
	GlbExportStats* stats,
	uint* out_node = null,
	TexEncodeOpts enc = {},
	TriMesh* collider_tri = null
) @private
{
	sz vert_count = tri.positions.len();
	sz tri_count = math::min(tri.tri_materials.len(), tri.indices.len() / 3);
	if (vert_count == 0 || tri_count == 0) return false;

	uint gltf_mesh = builder.add_mesh(name);
	sz emitted = emit_tri_primitives(
		builder,
		scene,
		mat_remap,
		gltf_mesh,
		tri,
		{ 0, 0, 0 },
		baked_part,
		multi_part,
		sampler_idx,
		enc,
		stats)!;
	if (emitted == 0) return false;

	uint node = builder.add_node(name, mesh: (int)gltf_mesh, translation: translation);
	builder.add_root(node);
	if (out_node != null) *out_node = node;
	stats.meshes++;
	stats.nodes++;
	if (collider_mode != NONE)
	{
		emit_watertight_node_collider(builder, node, (int)gltf_mesh, name, tri, collider_tri, collider_mode, stats);
	}
	return true;
}

fn ColliderMode resolve_collider_mode(ColliderMode override_mode, ColliderMode authored_mode) @private @inline
{
	return override_mode != NONE ? override_mode : authored_mode;
}

fn void emit_scene_part_world_collider(
	GltfBuilder* builder,
	uint parent_node,
	ScenePart* part,
	GlbExportStats* stats
) @private => @pool()
{
	if (part.mesh.collider == NONE) return;
	TriMesh tri = part.mesh.triangulate(tmem);
	if (tri.positions.len() == 0 || tri.indices.len() < 3) return;
	Vec3 offset = kmath::vec3d_to_f(part.mesh.pivot);
	if (offset.x != 0.0f || offset.y != 0.0f || offset.z != 0.0f)
	{
		foreach (&p : tri.positions) *p += offset;
	}
	emit_child_collider(builder, parent_node, part.name, &tri, part.mesh.collider, stats);
}

fn void emit_baked_part_world_collider(
	GltfBuilder* builder,
	uint parent_node,
	tex::BakedPart* part,
	GlbExportStats* stats
) @private => @pool()
{
	if (part.collider == NONE || part.tri.positions.len() == 0 || part.tri.indices.len() < 3) return;
	TriMesh world_tri;
	world_tri.init(tmem);
	Vec3 offset = kmath::vec3d_to_f(part.pivot);
	world_tri.positions.reserve(part.tri.positions.len());
	foreach (pos : part.tri.positions) world_tri.positions.push(pos + offset);
	world_tri.indices.push_all(part.tri.indices.array_view());
	emit_child_collider(builder, parent_node, part.part_name, &world_tri, part.collider, stats);
}

fn bool emit_scene_part(
	GltfBuilder* builder,
	mesh::Scene* scene,
	int[] mat_remap,
	sz part_idx,
	ScenePart* part,
	ColliderMode override_mode,
	bool cull_hidden,
	GlbExportStats* stats
) @private => @pool()
{
	ColliderMode eff = resolve_collider_mode(override_mode, part.mesh.collider);
	Vec3 pivot = kmath::vec3d_to_f(part.mesh.pivot);
	int unused_sampler = -1;

	if (cull_hidden)
	{
		PolyMesh work = part.mesh.clone(mem);
		defer work.free();
		(void)mesh::cull_scene_part_contacts(scene, part_idx, &work);
		if (work.faces.len() == 0) return false;

		TriMesh tri = work.triangulate(tmem);
		if (tri.tri_materials.len() == 0) return false;

		TriMesh orig_tri;
		TriMesh* collider_tri = null;
		if (eff != NONE)
		{
			orig_tri = part.mesh.triangulate(tmem);
			collider_tri = &orig_tri;
		}
		return emit_tri_mesh(
			builder, scene, mat_remap, part.name, &tri, pivot, null, false, &unused_sampler, eff, stats, collider_tri: collider_tri
		) ?? false;
	}

	TriMesh tri = part.mesh.triangulate(tmem);
	if (tri.tri_materials.len() == 0) return false;
	return emit_tri_mesh(
		builder, scene, mat_remap, part.name, &tri, pivot, null, false, &unused_sampler, eff, stats
	) ?? false;
}

fn void append_mesh_to_merged(
	TriMesh* merged,
	PolyMesh* src_mesh,
	bool* keep_uvs,
	bool* keep_tangents
) @private => @pool()
{
	TriMesh part_tri = src_mesh.triangulate(tmem);
	sz vert_count = part_tri.positions.len();
	if (vert_count == 0 || part_tri.tri_materials.len() == 0) return;

	bool has_uvs = part_tri.uvs.len() == vert_count;
	bool has_tangents = part_tri.tangents.len() == vert_count;

	if (merged.positions.len() == 0)
	{
		*keep_uvs = has_uvs;
		*keep_tangents = has_tangents;
	}
	else
	{
		// Only keep optional attributes when every merged part provides them.
		if (*keep_uvs && !has_uvs)
		{
			merged.uvs.clear();
			*keep_uvs = false;
		}
		if (*keep_tangents && !has_tangents)
		{
			merged.tangents.clear();
			*keep_tangents = false;
		}
	}

	uint base_vert = (uint)merged.positions.len();
	Vec3f offset = kmath::vec3d_to_f(src_mesh.pivot);
	foreach (pos : part_tri.positions) merged.positions.push(pos + offset);
	merged.normals.push_all(part_tri.normals.array_view());
	if (*keep_uvs) merged.uvs.push_all(part_tri.uvs.array_view());
	if (*keep_tangents) merged.tangents.push_all(part_tri.tangents.array_view());
	foreach (idx : part_tri.indices) merged.indices.push(idx + base_vert);
	merged.tri_materials.push_all(part_tri.tri_materials.array_view());
}

fn bool emit_merged_scene(
	GltfBuilder* builder,
	mesh::Scene* scene,
	int[] mat_remap,
	ColliderMode collider_mode,
	bool cull_hidden,
	GlbExportStats* stats
) @private
{
	TriMesh merged;
	merged.init(mem);
	defer merged.free();

	bool keep_uvs = false;
	bool keep_tangents = false;

	foreach (part_idx, &part : scene.parts)
	{
		if (part.hidden) continue;
		if (cull_hidden)
		{
			PolyMesh work = part.mesh.clone(mem);
			defer work.free();
			(void)mesh::cull_scene_part_contacts(scene, part_idx, &work);
			if (work.faces.len() == 0) continue;
			append_mesh_to_merged(&merged, &work, &keep_uvs, &keep_tangents);
		}
		else
		{
			append_mesh_to_merged(&merged, &part.mesh, &keep_uvs, &keep_tangents);
		}
	}

	if (merged.tri_materials.len() == 0) return false;

	TriMesh orig_combined;
	bool has_orig_combined = false;
	defer if (has_orig_combined) orig_combined.free();
	if (cull_hidden && collider_mode != NONE)
	{
		orig_combined = build_scene_combined_tri(scene, mem);
		has_orig_combined = true;
	}

	int unused_sampler = -1;
	uint merged_node = 0;
	bool ok = emit_tri_mesh(
		builder,
		scene,
		mat_remap,
		"scene",
		&merged,
		{ 0, 0, 0 },
		null,
		false,
		&unused_sampler,
		collider_mode,
		stats,
		&merged_node,
		collider_tri: has_orig_combined ? &orig_combined : null
	) ?? false;
	if (!ok) return false;

	if (collider_mode == NONE)
	{
		foreach (&part : scene.parts)
		{
			if (part.hidden) continue;
			emit_scene_part_world_collider(builder, merged_node, part, stats);
		}
	}
	return true;
}

fn void? emit_baked_scene(
	GltfBuilder* builder,
	mesh::Scene* scene,
	tex::BakedScene* baked,
	GlbExportOptions opts,
	int[] mat_remap,
	GlbExportStats* stats
) @private
{
	int sampler_idx = -1;
	bool multi_part = baked.parts.len() > 1;
	bool use_scene_colliders = opts.cull_hidden || baked.culled;
	TexEncodeOpts enc = { .format = opts.texture_format, .ktx_quality = opts.ktx_quality };

	if (opts.part_name.len > 0)
	{
		sz idx = baked.part_map[opts.part_name] ?? EXPORT_PART_NOT_FOUND~!;
		tex::BakedPart* part = baked.parts.get_ref(idx);
		Vec3 pivot = kmath::vec3d_to_f(part.pivot);
		ColliderMode eff = resolve_collider_mode(opts.collider_mode, part.collider);
		TriMesh orig_tri;
		bool has_orig = false;
		defer if (has_orig) orig_tri.free();
		if (use_scene_colliders && eff != NONE)
		{
			if (try sp = scene.find_part(part.part_name))
			{
				orig_tri = sp.mesh.triangulate(mem);
				has_orig = true;
			}
		}
		if (!emit_tri_mesh(
			builder,
			scene,
			mat_remap,
			part.part_name,
			&part.tri,
			pivot,
			part,
			false,
			&sampler_idx,
			eff,
			stats,
			enc: enc,
			collider_tri: has_orig ? &orig_tri : null
		)!)
		{
			return EXPORT_EMPTY_SCENE~;
		}
		return;
	}

	if (opts.merge_all && !baked.merged)
	{
		bool any_tris = false;
		foreach (&part : baked.parts)
		{
			if (part.tri.positions.len() > 0 && part.tri.tri_materials.len() > 0 && part.tri.indices.len() >= 3)
			{
				any_tris = true;
				break;
			}
		}
		if (!any_tris) return EXPORT_EMPTY_SCENE~;

		uint gltf_mesh = builder.add_mesh("merged");
		foreach (&part : baked.parts)
		{
			Vec3 offset = kmath::vec3d_to_f(part.pivot);
			(void)emit_tri_primitives(
				builder,
				scene,
				mat_remap,
				gltf_mesh,
				&part.tri,
				offset,
				part,
				multi_part,
				&sampler_idx,
				enc,
				stats)!;
		}
		if (stats.primitives == 0) return EXPORT_EMPTY_SCENE~;

		uint node = builder.add_node("merged", mesh: (int)gltf_mesh, translation: { 0, 0, 0 });
		builder.add_root(node);
		stats.meshes++;
		stats.nodes++;
		if (opts.collider_mode != NONE)
		{
			if (use_scene_colliders)
			{
				TriMesh combined = build_scene_combined_tri(scene, mem);
				defer combined.free();
				emit_watertight_node_collider(builder, node, (int)gltf_mesh, "merged", null, &combined, opts.collider_mode, stats);
			}
			else
			{
				TriMesh combined;
				combined.init(mem);
				defer combined.free();
				foreach (&part : baked.parts)
				{
					if (part.tri.positions.len() == 0 || part.tri.indices.len() < 3) continue;
					uint base_vert = (uint)combined.positions.len();
					Vec3 offset = kmath::vec3d_to_f(part.pivot);
					foreach (pos : part.tri.positions) combined.positions.push(pos + offset);
					foreach (idx : part.tri.indices) combined.indices.push(idx + base_vert);
				}
				emit_node_collider(builder, node, (int)gltf_mesh, "merged", &combined, opts.collider_mode, stats);
			}
		}
		else if (use_scene_colliders)
		{
			foreach (&sp : scene.parts)
			{
				if (sp.hidden) continue;
				emit_scene_part_world_collider(builder, node, sp, stats);
			}
		}
		else
		{
			foreach (&part : baked.parts)
			{
				emit_baked_part_world_collider(builder, node, part, stats);
			}
		}
		return;
	}

	if (baked.merged)
	{
		TriMesh orig_combined;
		bool has_orig_combined = false;
		defer if (has_orig_combined) orig_combined.free();
		if (use_scene_colliders && opts.collider_mode != NONE)
		{
			orig_combined = build_scene_combined_tri(scene, mem);
			has_orig_combined = true;
		}

		foreach (&part : baked.parts)
		{
			Vec3 pivot = kmath::vec3d_to_f(part.pivot);
			uint merged_node = 0;
			bool emitted = emit_tri_mesh(
				builder,
				scene,
				mat_remap,
				part.part_name,
				&part.tri,
				pivot,
				part,
				false,
				&sampler_idx,
				opts.collider_mode,
				stats,
				&merged_node,
				enc,
				collider_tri: has_orig_combined ? &orig_combined : null
			)!;
			if (emitted && opts.collider_mode == NONE)
			{
				foreach (&sp : scene.parts)
				{
					if (sp.hidden) continue;
					emit_scene_part_world_collider(builder, merged_node, sp, stats);
				}
			}
		}
		if (stats.nodes == 0) return EXPORT_EMPTY_SCENE~;
		return;
	}

	foreach (&part : baked.parts)
	{
		Vec3 pivot = kmath::vec3d_to_f(part.pivot);
		ColliderMode eff = resolve_collider_mode(opts.collider_mode, part.collider);
		TriMesh orig_tri;
		bool has_orig = false;
		defer if (has_orig) orig_tri.free();
		if (use_scene_colliders && eff != NONE)
		{
			if (try sp = scene.find_part(part.part_name))
			{
				orig_tri = sp.mesh.triangulate(mem);
				has_orig = true;
			}
		}
		(void)emit_tri_mesh(
			builder,
			scene,
			mat_remap,
			part.part_name,
			&part.tri,
			pivot,
			part,
			multi_part,
			&sampler_idx,
			eff,
			stats,
			enc: enc,
			collider_tri: has_orig ? &orig_tri : null
		)!;
	}
	if (stats.nodes == 0) return EXPORT_EMPTY_SCENE~;
}

fn void? write_glb_file(String path, char[] data) @private
{
	File? handle = file::open(path, "wb");
	if (catch handle) return EXPORT_WRITE_FAILED~;

	if (catch io::write_all(&handle, data))
	{
		(void)handle.close();
		return EXPORT_WRITE_FAILED~;
	}

	if (catch handle.close()) return EXPORT_WRITE_FAILED~;
}

<*
 Export visible scene geometry (or one named part) to a binary glTF 2.0 `.glb` file.

 When `opts.baked` is non-null, exports baked triangulated meshes with `TEXCOORD_0` and
 MikkTSpace `TANGENT` attributes plus embedded PNG or KTX2 (`KHR_texture_basisu`) PBR textures
 (albedo, packed ORM, OpenGL tangent-space normal, and optional emissive, sheen, clearcoat,
 clearcoat-normal, anisotropy, specular, and shared transmission/thickness maps) and Khronos
 PBR material extensions.

 @param [&in] scene : "Scene to export"
 @param path : "Destination `.glb` file path"
 @param opts : "Part filter, merge flag, optional baked PBR scene, texture format, and collider mode"
 @require path.len > 0 : "Export path cannot be empty"
 @require scene.materials.len() > 0 : "Scene must be initialized"

 @return "Exported node, mesh, primitive, material, vertex, triangle, collider, and byte counts"
 @return? EXPORT_EMPTY_SCENE, EXPORT_PART_NOT_FOUND, EXPORT_WRITE_FAILED
*>
fn GlbExportStats? export_glb(mesh::Scene* scene, String path, GlbExportOptions opts = {})
{
	GltfBuilder builder = gltf::builder(mem);
	defer builder.free();
	builder.generator = "kiln";

	int[] mat_remap = alloc::new_array(mem, int, scene.materials.len());
	defer alloc::free(mem, mat_remap);
	foreach (&slot : mat_remap) *slot = -1;

	GlbExportStats stats;

	if (opts.baked != null)
	{
		emit_baked_scene(&builder, scene, opts.baked, opts, mat_remap, &stats)!;
	}
	else if (opts.part_name.len > 0)
	{
		sz idx = scene.part_map[opts.part_name] ?? EXPORT_PART_NOT_FOUND~!;
		if (!emit_scene_part(&builder, scene, mat_remap, idx, scene.parts.get_ref(idx), opts.collider_mode, opts.cull_hidden, &stats))
		{
			return EXPORT_EMPTY_SCENE~;
		}
	}
	else if (opts.merge_all)
	{
		if (!emit_merged_scene(&builder, scene, mat_remap, opts.collider_mode, opts.cull_hidden, &stats))
		{
			return EXPORT_EMPTY_SCENE~;
		}
	}
	else
	{
		foreach (part_idx, &part : scene.parts)
		{
			if (part.hidden) continue;
			emit_scene_part(&builder, scene, mat_remap, part_idx, part, opts.collider_mode, opts.cull_hidden, &stats);
		}
		if (stats.nodes == 0) return EXPORT_EMPTY_SCENE~;
	}

	char[]? glb_bytes = builder.to_glb(mem);
	if (catch glb_bytes) return EXPORT_EMPTY_SCENE~;
	defer alloc::free(mem, glb_bytes);

	write_glb_file(path, glb_bytes)!;
	stats.bytes = glb_bytes.len;
	return stats;
}
