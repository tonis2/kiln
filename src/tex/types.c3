<*
 Shared data types for Phase 3 geometry map baking and 3D procedural PBR synthesis.

 Kept in a lightweight header-like module so `baker.c3`, `presets.c3`, `vm.c3`,
 `synth.c3`, `glb_export.c3`, and `preview/render.c3` share one layout with no cycles.
*>
module kiln::tex;

import std::math;
import kiln::kmath;
import kiln::mesh;

<* UV-space baked 3D geometry maps consumed by procedural PBR presets and Tex-Pipe shaders. *>
struct BakedMaps
{
	Allocator allocator;    // owner of all texel arrays
	uint width;             // texture width in texels
	uint height;            // texture height in texels
	Vec3f[] position;       // 3D object/world position per texel
	Vec3f[] normal;         // interpolated smooth unit normal per texel
	Vec3f[] bent_normal;    // average unoccluded world-space hemisphere direction per texel (defaults to `normal`)
	Vec4f[] tangent;        // MikkTSpace tangent `(tx, ty, tz, sign)` per texel
	Vec3f[] bbox_norm;      // normalized `[0, 1]` bbox coordinates (`by` is Y-up height)
	float[] ao;             // hemisphere-raytraced ambient occlusion in `[0, 1]` (1 = lit)
	float[] contact_ao;     // tight micro-crevice contact ambient occlusion in `[0, 1]` (1 = unoccluded)
	float[] thickness;      // inverted-normal raytraced thickness in `[0, 1]` (0 = thin, 1 = deep solid)
	float[] seam_dist;      // world-space distance in meters to nearest other mesh (allocated lazily when `has_seams`)
	float[] seam_dot;       // `dot(n_self, n_other)` at nearest other mesh in `[-1, 1]` (allocated lazily when `has_seams`)
	float[] ground_dist;    // world-space distance in meters to nearest other ground/support mesh (allocated lazily when `has_seams`)
	float[] sky_exposure;   // upper-hemisphere sky visibility in `[0, 1]` (allocated lazily when `has_seams`)
	float[] edge_wear;      // convex edge wear + positive curvature mask in `[0, 1]`
	float[] cavity;         // concave crease + negative curvature + tight crevice mask in `[0, 1]`
	float[] curvature;      // signed multi-scale geometric mean curvature in `[-1, 1]` (+ convex, - concave)
	uint[] mat_id;          // source material slot index per texel (used by single-atlas baking)
	Vec2f[] src_uv;         // optional pre-atlas source UV coordinates for resampling UV-mapped textures
	Vec4f[] src_tangent;    // optional pre-atlas source tangent basis for normal-map reprojection
	bool[] valid;           // true where at least one UV triangle covered the texel
	bool has_thickness;     // true when `thickness` was raytraced during bake
	bool has_seams;         // true when seam maps were allocated and baked
	Vec3f bbox_size;        // world AABB extent (used to calibrate fallback bump step)
	float texel_world_size; // average world-space meters per valid texel (`> 0` when baked)
	ulong mesh_hash;        // topology + UV hash for cache reuse across shader tweaks
	bool tile_mode;         // true when rasterized as a seamless periodic `[0, 1)^2` tile plane
	float time;             // normalized animation/flipbook time `[0, 1]` passed into `EvalCtx`
}

<* Per-texel evaluation context passed into procedural presets and the Tex-Pipe VM. *>
struct EvalCtx
{
	Vec3f pos;              // 3D position `(x, y, z)`
	Vec3f bbox;             // normalized bbox `(bx, by, bz)` where `by` is Y-up height
	Vec3f normal;           // unit surface normal `(nx, ny, nz)`
	Vec3f bent_normal;      // average unoccluded world-space normal (defaults to `normal`)
	<* MikkTSpace vertex tangent (tx, ty, tz, sign), zero when unset. *>
	Vec4f tangent;
	float ao;               // baked ambient occlusion `[0, 1]`
	float contact_ao;       // tight micro-crevice contact AO `[0, 1]` (`1.0` when unbaked)
	float thickness;        // baked thickness `[0, 1]` (`1.0` when not baked)
	float seam_dist;        // distance in meters to nearest other mesh (`10.0` when unbaked)
	float seam_dot;         // `dot(n_self, n_other)` at nearest other mesh (`0.0` when unbaked)
	float ground_dist;      // distance in meters to nearest ground/support (`10.0` when unbaked)
	float sky_exposure;     // upper-hemisphere sky visibility `[0, 1]`
	float edge_wear;        // baked convex edge wear `[0, 1]`
	float cavity;           // baked crevice/cavity mask `[0, 1]`
	float curvature;        // baked signed geometric mean curvature `[-1, 1]`
	float u;                // UV U coordinate `[0, 1]`
	float v;                // UV V coordinate `[0, 1]`
	float time;             // normalized animation/flipbook progress `[0, 1]` (`0.0` when static)
	float[][] spatial_bufs; // borrowed multi-pass spatial buffers during synthesis (empty standalone)
	sz texel_idx;           // current flat texel index for `spatial_bufs` lookup
	uint buf_width;         // width of `spatial_bufs` textures (0 when standalone)
	uint buf_height;        // height of `spatial_bufs` textures (0 when standalone)
	bool tile_mode;         // true during tileable synthesis so VM calls periodic `*_tile` noises & patterns
}

<* Owned 8-bit RGBA image stored inside a `TexProgram` for triplanar/UV sampling and direct passthrough. *>
struct TexImage
{
	Allocator allocator;    // owner of `rgba` and optional `raw_ktx2`
	uint width;             // image width in pixels
	uint height;            // image height in pixels
	char[] rgba;            // 8-bit RGBA8 pixels (`width * height * 4`)
	char[] raw_ktx2;        // optional single-layer 2D KTX2 bytes for lossless glTF passthrough
}

<* Single-sample procedural PBR surface output before PNG packing. *>
struct PbrSample
{
	Vec3f albedo;               // display sRGB color in `[0, 1]`
	float alpha;                // opacity in `[0, 1]`
	float roughness;            // PBR roughness in `[0.02, 1.0]`
	float metallic;             // PBR metalness in `[0, 1]`
	float ao;                   // final AO in `[0, 1]`
	float height;               // scalar micro-height feeding finite-difference tangent normal map
	float detail_bump;          // high-frequency micro-detail bump combined over macro `height` normal via RNM
	float normal_strength;      // per-texel normal map strength multiplier (`<= 0` or default `1.0`)
	Vec3f tangent_normal;       // explicit OpenGL tangent-space unit normal from `normal=` map
	bool has_tangent_normal;    // true when a stage supplied an explicit tangent-space normal map
	Vec3f emissive;             // display sRGB emissive color in `[0, 1]`
	float emissive_strength;    // emissive multiplier (`0` when unlit)
	Vec3f sheen_color;          // display sRGB sheen color in `[0, 1]` (`{0, 0, 0}` disables sheen)
	float sheen_roughness;      // sheen roughness in `[0, 1]`
	float clearcoat;            // clearcoat intensity in `[0, 1]` (`0` disables clearcoat)
	float clearcoat_roughness;  // clearcoat roughness in `[0, 1]`
	float clearcoat_bump;       // scalar micro-height feeding optional clearcoat normal map
	float anisotropy;           // anisotropy strength in `[0, 1]` (`0` disables anisotropy)
	float anisotropy_rotation;  // anisotropy rotation in radians CCW from tangent
	float specular;             // dielectric specular factor in `[0, 1]` (valid when `has_specular`, else `1.0`)
	Vec3f specular_color;       // display sRGB dielectric specular tint in `[0, 1]` (valid when `has_specular`, else `{1, 1, 1}`)
	bool has_specular;          // false by default so zero-init presets stay at glTF default specular
	float transmission;         // diffuse/glass transmission factor in `[0, 1]`
	float thickness;            // volume thickness in meters (`>= 0`)
}

<* Optional per-material KTX2 compression preference applied when exporting with `--textures ktx2`. *>
enum KtxHint : char
{
	AUTO,  // smart per-channel default: ETC1S for sRGB color/emissive, UASTC for linear normal/ORM
	UASTC, // high-detail hero material: UASTC 4x4 + Zstd on all maps (including albedo/emissive)
	ETC1S, // smallest-size background material: ETC1S + BasisLZ on all maps
}

<* Synthesized 8-bit PBR texture set ready for glTF `.glb` embedding and GGX preview sampling. *>
struct BakedPbrTextures
{
	Allocator allocator;    // owner of all pixel buffers
	uint width;             // texture width in pixels
	uint height;            // texture height in pixels
	char[] albedo_rgba;     // sRGB RGBA8 (`width * height * 4`)
	char[] orm_rgb;         // linear RGB8 (`R=AO, G=Roughness, B=Metallic`, `width * height * 3`)
	char[] normal_rgb;      // tangent-space OpenGL normal RGB8 (`width * height * 3`)
	char[] emissive_rgb;    // optional sRGB RGB8 (`width * height * 3`, empty if `!has_emissive`)
	bool has_emissive;      // true if any texel emitted non-zero light
	bool has_alpha;         // true if any texel has opacity < 1.0
	float emissive_strength;// peak emissive strength factor for glTF material
	bool tileable;          // true when baked as a seamless repeating 2D tile
	uint flipbook_cols;     // sprite-sheet horizontal frame count (`0` or `1x1` = disabled)
	uint flipbook_rows;     // sprite-sheet vertical frame count (`0` or `1x1` = disabled)
	bool flipbook_loop;     // true when `time` wraps (`k / N`) instead of ending at `1.0` (`k / (N - 1)`)
	Vec2f uv_scale;         // glTF `KHR_texture_transform` scale (`{ 1, 1 }` = identity)
	Vec2f uv_offset;        // glTF `KHR_texture_transform` offset (`{ 0, 0 }` = identity)
	float uv_rot;           // glTF `KHR_texture_transform` rotation in radians (`0` = identity)
	KtxHint ktx_hint;           // optional per-material KTX2 codec hint (`AUTO`, `UASTC`, or `ETC1S`)
	bool has_sheen;             // true when sheen is active (constant factors or `sheen_rgba`)
	bool has_sheen_texture;     // true when `sheen_rgba` carries spatially varying sheen
	Vec3f sheen_color_factor;   // display sRGB `[0, 1]` when constant; `{1, 1, 1}` when textured
	float sheen_roughness_factor; // `[0, 1]` when constant; `1.0` when textured
	char[] sheen_rgba;          // optional shared RGBA8 (`RGB`=sRGB sheen color, `A`=linear sheen roughness)
	bool has_clearcoat;         // true when clearcoat is active (constant factors or `clearcoat_rgb`)
	bool has_clearcoat_texture; // true when `clearcoat_rgb` carries spatially varying clearcoat
	float clearcoat_factor;     // `[0, 1]` when constant; `1.0` when textured
	float clearcoat_roughness_factor; // `[0, 1]` when constant; `1.0` when textured
	char[] clearcoat_rgb;       // optional shared linear RGB8 (`R`=factor, `G`=roughness, `B`=0)
	bool has_clearcoat_normal;  // true when `clearcoat_normal_rgb` carries non-flat clearcoat normals
	char[] clearcoat_normal_rgb;// optional OpenGL tangent-space clearcoat normal RGB8
	bool has_ior;               // true when explicit non-default IOR was authored
	float ior;                  // dielectric index of refraction (default `1.5`)
	bool unlit;                 // `KHR_materials_unlit` shadeless flag
	bool has_anisotropy;        // true when anisotropy is active (constant factors or `anisotropy_rgb`)
	bool has_anisotropy_texture;// true when `anisotropy_rgb` carries spatially varying anisotropy
	float anisotropy_strength;  // `[0, 1]` when constant; `1.0` when textured
	float anisotropy_rotation;  // radians when constant; `0.0` when textured (baked into RG)
	char[] anisotropy_rgb;      // optional linear RGB8 (`R=cos(rot)*0.5+0.5`, `G=sin(rot)*0.5+0.5`, `B=strength`)
	bool has_specular;          // true when non-default specular is active (constant factors or `specular_rgba`)
	bool has_specular_texture;  // true when `specular_rgba` carries spatially varying specular
	float specular_factor;      // `[0, 1]` when constant; `1.0` when textured
	Vec3f specular_color_factor;// display sRGB `[0, 1]` when constant; `{1, 1, 1}` when textured
	char[] specular_rgba;       // optional shared RGBA8 (`RGB`=sRGB specular color, `A`=linear specular factor)
	bool has_transmission;      // true when transmission is active (constant factor or `transmission_volume_rgb.R`)
	bool has_transmission_texture;// true when `transmission_volume_rgb.R` carries spatially varying transmission
	float transmission_factor;  // `[0, 1]` when constant; `1.0` when `has_transmission_texture`
	bool has_volume;            // true when volume thickness or attenuation is active
	bool has_thickness_texture; // true when `transmission_volume_rgb.G` carries normalized thickness
	float thickness_factor;     // `>= 0` meters (peak thickness when textured, or constant thickness)
	float attenuation_distance; // `> 0` meters; `<= 0` means infinite
	Vec3f attenuation_color;    // display sRGB `[0, 1]`, default `{1, 1, 1}`
	char[] transmission_volume_rgb; // optional shared linear RGB8 (`R`=transmission, `G`=normalized thickness, `B=0`)
	float dispersion;           // `>= 0` (`> 1e-5` emits `KHR_materials_dispersion`)
	bool double_sided;          // true if any baked source material requested double-sided rendering
	mesh::AlphaMode alpha_mode; // AUTO infers OPAQUE/BLEND from `has_alpha`; MASK uses `alpha_cutoff`
	bool has_alpha_cutoff;      // true when an explicit alpha cutoff was set
	float alpha_cutoff;         // [0, 1] cutout threshold (default 0.5)
	bool is_direct;             // true when sourced directly from unmodified pre-made textures (`load_mat`)
	bool omit_albedo;           // true when a direct overlay-only material emits no baseColorTexture
	bool omit_normal;           // true when a direct material has no normal map (skip emitting flat purple map)
	bool omit_orm;              // true when a direct material has no ORM/rough/metal/AO map (use scalar factors)
	float direct_roughness;     // glTF `roughnessFactor` when `omit_orm` is true
	float direct_metallic;      // glTF `metallicFactor` when `omit_orm` is true
	float direct_normal_scale;  // glTF `normalTexture.scale` (`<= 0` -> `1.0`)
	bool has_base_color_tint;   // true when `base_color_tint` multiplies glTF `baseColorFactor`
	Vec3f base_color_tint;      // display sRGB `[0, 1]` tint (default `{ 1, 1, 1 }`)
	bool has_height;            // true when height relief emits `CUSTOM_materials_layers`
	float bump_distance;        // parallax/relief depth in meters (`> 0` when `has_height`)
	float bump_strength;        // parallax/relief strength multiplier (default `1.0`)
	char[] height_gray;         // optional linear 8-bit grayscale height (`width * height` bytes)
	char[] raw_albedo_ktx2;     // optional verbatim single-layer KTX2 albedo blob for zero-recompression export
	char[] raw_orm_ktx2;        // optional verbatim single-layer KTX2 ORM blob
	char[] raw_normal_ktx2;     // optional verbatim single-layer KTX2 normal blob
	char[] raw_emissive_ktx2;   // optional verbatim single-layer KTX2 emissive blob
	char[] raw_height_ktx2;     // optional verbatim single-layer KTX2 height blob
	BakedExportLayer[] export_layers; // optional runtime `CUSTOM_materials_layers` overlay stack
}

<* Blend mode for a runtime `CUSTOM_materials_layers` overlay layer. *>
enum ExportLayerBlend : char
{
	MIX,
	MULTIPLY,
	ADD,
	SUBTRACT,
	SCREEN,
	OVERLAY,
	SOFT_LIGHT,
	DIFFERENCE,
	DARKEN,
	LIGHTEN,
}

<* Mask source for a runtime `CUSTOM_materials_layers` overlay layer. *>
enum ExportLayerMaskSource : char
{
	NONE,
	TEXTURE,
	VERTEX_COLOR,
}

<* Mask channel selector for a runtime `CUSTOM_materials_layers` overlay layer. *>
enum ExportLayerMaskChannel : char
{
	R,
	G,
	B,
	A,
}

<* Synthesized textures and factors for one runtime `CUSTOM_materials_layers` overlay layer. *>
struct BakedExportLayer
{
	String name;                // owned layer label
	bool enabled;               // false keeps the layer disabled in glTF
	ExportLayerBlend blend_mode;
	float opacity;              // layer blend weight in `[0, 1]`
	Vec4f base_color_factor;    // display sRGB RGB `[0, 1]` + linear alpha `w`
	bool has_surface_factors;   // true when roughness/metalness are explicitly authored (false leaves glTF defaults omitted)
	float rough_factor;         // `[0, 1]` when `has_surface_factors`
	float metal_factor;         // `[0, 1]` when `has_surface_factors`
	Vec3f emissive_factor;      // display sRGB `[0, 1]`
	float emissive_strength;    // linear multiplier (`>= 0`)
	uint width;                 // texture width when any dynamic map is present
	uint height;                // texture height when any dynamic map is present
	char[] albedo_rgba;         // optional sRGB RGBA8 (`width * height * 4`)
	char[] raw_albedo_ktx2;     // optional verbatim single-layer KTX2 albedo blob
	char[] orm_rgb;             // optional linear RGB8 (`R=255, G=rough, B=metal`)
	char[] normal_rgb;          // optional linear tangent-space normal RGB8
	char[] raw_normal_ktx2;     // optional verbatim single-layer KTX2 normal blob
	char[] emissive_rgb;        // optional sRGB RGB8
	char[] height_gray;         // optional linear grayscale height (`width * height`)
	float bump_strength;        // layer bump strength (default `1.0`)
	float bump_distance;        // layer bump distance in meters (`> 0` emits layer height/bump)
	float height_blend;         // Mishkinis height-blending sharpness in `[0, 1]`
	float height_offset;        // additive height offset for height-blending
	char[] detail_gray;         // optional linear grayscale detail breakup map (`width * height`)
	float detail_strength;      // detail breakup amplitude in `[0, 1]`
	Vec2f detail_uv_scale;      // `KHR_texture_transform` scale on `detailTexture`
	Vec2f detail_uv_offset;     // `KHR_texture_transform` offset on `detailTexture`
	bool has_detail_uv_transform; // true when `detail_uv_scale` or `detail_uv_offset` is non-identity
	Vec2f uv_scale;             // `KHR_texture_transform` scale for surface maps
	Vec2f uv_offset;            // `KHR_texture_transform` offset for surface maps
	bool has_uv_transform;      // true when `uv_scale` or `uv_offset` is non-identity
	ExportLayerMaskSource mask_source;
	ExportLayerMaskChannel mask_channel;
	bool mask_invert;
	String mask_attribute;      // owned vertex-color attribute name (empty = `COLOR_0`)
	char[] mask_gray;           // optional linear grayscale mask (`width * height`)
	Vec2f mask_uv_scale;        // `KHR_texture_transform` scale on `mask.texture`
	Vec2f mask_uv_offset;       // `KHR_texture_transform` offset on `mask.texture`
	bool has_mask_uv_transform; // true when `mask_uv_scale` or `mask_uv_offset` is non-identity
}

<*
 Release all pixel buffers and owned strings belonging to `self`.

 @param [&inout] self : "Layer entry to free"
 @param [&inout] allocator : "Owner allocator matching the parent `BakedPbrTextures`"
*>
fn void BakedExportLayer.free(&self, Allocator allocator)
{
	if (self.name.len > 0) self.name.free(allocator);
	if (self.mask_attribute.len > 0) self.mask_attribute.free(allocator);
	if (self.albedo_rgba.len > 0) alloc::free(allocator, self.albedo_rgba);
	if (self.raw_albedo_ktx2.len > 0) alloc::free(allocator, self.raw_albedo_ktx2);
	if (self.orm_rgb.len > 0) alloc::free(allocator, self.orm_rgb);
	if (self.normal_rgb.len > 0) alloc::free(allocator, self.normal_rgb);
	if (self.raw_normal_ktx2.len > 0) alloc::free(allocator, self.raw_normal_ktx2);
	if (self.emissive_rgb.len > 0) alloc::free(allocator, self.emissive_rgb);
	if (self.height_gray.len > 0) alloc::free(allocator, self.height_gray);
	if (self.detail_gray.len > 0) alloc::free(allocator, self.detail_gray);
	if (self.mask_gray.len > 0) alloc::free(allocator, self.mask_gray);
	*self = {};
}

<*
 Allocate zeroed buffers for a `width x height` set of geometry maps.

 @param [&inout] self : "Maps container to initialize"
 @param width : "Texture width (> 0)"
 @param height : "Texture height (> 0)"
 @param [&inout] allocator : "Owner allocator"
 @require width > 0 && height > 0 : "Map dimensions must be positive"
*>
fn void BakedMaps.init(&self, uint width, uint height, Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	self.width = width;
	self.height = height;
	sz count = (sz)width * (sz)height;
	self.position = alloc::new_array(allocator, Vec3f, count);
	self.normal = alloc::new_array(allocator, Vec3f, count);
	self.bent_normal = alloc::new_array(allocator, Vec3f, count);
	self.tangent = alloc::new_array(allocator, Vec4f, count);
	self.bbox_norm = alloc::new_array(allocator, Vec3f, count);
	self.ao = alloc::new_array(allocator, float, count);
	self.contact_ao = alloc::new_array(allocator, float, count);
	self.thickness = alloc::new_array(allocator, float, count);
	self.edge_wear = alloc::new_array(allocator, float, count);
	self.cavity = alloc::new_array(allocator, float, count);
	self.curvature = alloc::new_array(allocator, float, count);
	self.mat_id = alloc::new_array(allocator, uint, count);
	self.valid = alloc::new_array(allocator, bool, count);
	for (sz i = 0; i < count; i++)
	{
		self.normal[i] = { 0, 1, 0 };
		self.bent_normal[i] = { 0, 1, 0 };
		self.tangent[i] = { 1, 0, 0, 1 };
		self.ao[i] = 1.0f;
		self.contact_ao[i] = 1.0f;
		self.thickness[i] = 1.0f;
	}
}

<*
 Lazily allocate and initialize seam-contact texel maps owned by `self`.

 @param [&inout] self : "Maps container receiving seam buffers"
 @param default_radius : "Fallback distance stored in `seam_dist` and `ground_dist`"
 @require self.allocator != null && self.width > 0 && self.height > 0 : "Maps must be initialized"
*>
fn void BakedMaps.alloc_seam_maps(&self, float default_radius)
{
	sz count = (sz)self.width * (sz)self.height;
	if (self.seam_dist.len < count)
	{
		if (self.seam_dist.len > 0) alloc::free(self.allocator, self.seam_dist);
		self.seam_dist = alloc::new_array(self.allocator, float, count);
	}
	if (self.seam_dot.len < count)
	{
		if (self.seam_dot.len > 0) alloc::free(self.allocator, self.seam_dot);
		self.seam_dot = alloc::new_array(self.allocator, float, count);
	}
	if (self.ground_dist.len < count)
	{
		if (self.ground_dist.len > 0) alloc::free(self.allocator, self.ground_dist);
		self.ground_dist = alloc::new_array(self.allocator, float, count);
	}
	if (self.sky_exposure.len < count)
	{
		if (self.sky_exposure.len > 0) alloc::free(self.allocator, self.sky_exposure);
		self.sky_exposure = alloc::new_array(self.allocator, float, count);
	}
	for (sz i = 0; i < count; i++)
	{
		self.seam_dist[i] = default_radius;
		self.seam_dot[i] = 0.0f;
		self.ground_dist[i] = default_radius;
		self.sky_exposure[i] = 1.0f;
	}
	self.has_seams = true;
}

<*
 Release all texel arrays owned by `self`.

 @param [&inout] self : "Maps container to free"
*>
fn void BakedMaps.free(&self)
{
	if (self.allocator == null) return;
	if (self.position.len > 0) alloc::free(self.allocator, self.position);
	if (self.normal.len > 0) alloc::free(self.allocator, self.normal);
	if (self.bent_normal.len > 0) alloc::free(self.allocator, self.bent_normal);
	if (self.tangent.len > 0) alloc::free(self.allocator, self.tangent);
	if (self.bbox_norm.len > 0) alloc::free(self.allocator, self.bbox_norm);
	if (self.ao.len > 0) alloc::free(self.allocator, self.ao);
	if (self.contact_ao.len > 0) alloc::free(self.allocator, self.contact_ao);
	if (self.thickness.len > 0) alloc::free(self.allocator, self.thickness);
	if (self.seam_dist.len > 0) alloc::free(self.allocator, self.seam_dist);
	if (self.seam_dot.len > 0) alloc::free(self.allocator, self.seam_dot);
	if (self.ground_dist.len > 0) alloc::free(self.allocator, self.ground_dist);
	if (self.sky_exposure.len > 0) alloc::free(self.allocator, self.sky_exposure);
	if (self.edge_wear.len > 0) alloc::free(self.allocator, self.edge_wear);
	if (self.cavity.len > 0) alloc::free(self.allocator, self.cavity);
	if (self.curvature.len > 0) alloc::free(self.allocator, self.curvature);
	if (self.mat_id.len > 0) alloc::free(self.allocator, self.mat_id);
	if (self.src_uv.len > 0) alloc::free(self.allocator, self.src_uv);
	if (self.src_tangent.len > 0) alloc::free(self.allocator, self.src_tangent);
	if (self.valid.len > 0) alloc::free(self.allocator, self.valid);
	*self = {};
}

<*
 Deep-copy `self` onto `allocator`.

 @param [&in] self : "Source image"
 @param [&inout] allocator : "Owner allocator for the copy"

 @return "Independent copy of `self`"
*>
fn TexImage TexImage.clone(&self, Allocator allocator)
{
	if (self.width == 0 || self.height == 0 || self.rgba.len == 0) return {};
	char[] copy = alloc::new_array(allocator, char, self.rgba.len);
	copy[..] = self.rgba[..];
	char[] ktx_copy;
	if (self.raw_ktx2.len > 0)
	{
		ktx_copy = alloc::new_array(allocator, char, self.raw_ktx2.len);
		ktx_copy[..] = self.raw_ktx2[..];
	}
	return {
		.allocator = allocator,
		.width = self.width,
		.height = self.height,
		.rgba = copy,
		.raw_ktx2 = ktx_copy,
	};
}

<*
 Release pixel storage owned by `self`.

 @param [&inout] self : "Image to free"
*>
fn void TexImage.free(&self)
{
	if (self.allocator != null)
	{
		if (self.rgba.len > 0) alloc::free(self.allocator, self.rgba);
		if (self.raw_ktx2.len > 0) alloc::free(self.allocator, self.raw_ktx2);
	}
	*self = {};
}

fn Vec4f sample_rgba8_bilinear_taps(
	char[] rgba,
	int w,
	int ix0,
	int ix1,
	int iy0,
	int iy1,
	float tx,
	float ty) @local @inline
{
	sz r0 = (sz)iy0 * (sz)w;
	sz r1 = (sz)iy1 * (sz)w;
	sz o00 = (r0 + (sz)ix0) * 4;
	sz o10 = (r0 + (sz)ix1) * 4;
	sz o01 = (r1 + (sz)ix0) * 4;
	sz o11 = (r1 + (sz)ix1) * 4;

	const float INV255 = 1.0f / 255.0f;
	Vec4f c00 = { (float)rgba[o00] * INV255, (float)rgba[o00 + 1] * INV255, (float)rgba[o00 + 2] * INV255, (float)rgba[o00 + 3] * INV255 };
	Vec4f c10 = { (float)rgba[o10] * INV255, (float)rgba[o10 + 1] * INV255, (float)rgba[o10 + 2] * INV255, (float)rgba[o10 + 3] * INV255 };
	Vec4f c01 = { (float)rgba[o01] * INV255, (float)rgba[o01 + 1] * INV255, (float)rgba[o01 + 2] * INV255, (float)rgba[o01 + 3] * INV255 };
	Vec4f c11 = { (float)rgba[o11] * INV255, (float)rgba[o11 + 1] * INV255, (float)rgba[o11 + 2] * INV255, (float)rgba[o11 + 3] * INV255 };

	Vec4f top = c00 + (c10 - c00) * tx;
	Vec4f bot = c01 + (c11 - c01) * tx;
	return top + (bot - top) * ty;
}

<*
 Sample `self` with wrapped repeat UV coordinates and bilinear filtering in `[0, 1]` RGBA.

 @param [&in] self : "Image to sample"
 @param u : "Horizontal UV coordinate (wraps modulo 1)"
 @param v : "Vertical UV coordinate (wraps modulo 1)"

 @return "Filtered display sRGB RGBA color in `[0, 1]`"
*>
fn Vec4f TexImage.sample_bilinear(&self, float u, float v)
{
	if (self.width == 0 || self.height == 0 || self.rgba.len < (sz)self.width * (sz)self.height * 4)
	{
		return { 1.0f, 1.0f, 1.0f, 1.0f };
	}
	float fu = kmath::fract_f(u) * (float)self.width - 0.5f;
	float fv = kmath::fract_f(v) * (float)self.height - 0.5f;
	int w = (int)self.width;
	int h = (int)self.height;
	int x0 = (int)math::floor(fu);
	int y0 = (int)math::floor(fv);
	float tx = fu - (float)x0;
	float ty = fv - (float)y0;
	int ix0 = ((x0 % w) + w) % w;
	int iy0 = ((y0 % h) + h) % h;
	int ix1 = (ix0 + 1) % w;
	int iy1 = (iy0 + 1) % h;
	return sample_rgba8_bilinear_taps(self.rgba, w, ix0, ix1, iy0, iy1, tx, ty);
}

<*
 Sample `self` with clamped UV coordinates in `[0, 1]^2` and bilinear filtering in `[0, 1]` RGBA.

 Prevents opposite-edge wrap bleed when projecting finite decals.

 @param [&in] self : "Image to sample"
 @param u : "Horizontal UV coordinate clamped to `[0, 1]`"
 @param v : "Vertical UV coordinate clamped to `[0, 1]` (`0` = top row, `1` = bottom row)"

 @return "Filtered display sRGB RGBA color in `[0, 1]`"
*>
fn Vec4f TexImage.sample_bilinear_clamped(&self, float u, float v)
{
	if (self.width == 0 || self.height == 0 || self.rgba.len < (sz)self.width * (sz)self.height * 4)
	{
		return { 1.0f, 1.0f, 1.0f, 1.0f };
	}
	float fu = math::clamp(u, 0.0f, 1.0f) * (float)self.width - 0.5f;
	float fv = math::clamp(v, 0.0f, 1.0f) * (float)self.height - 0.5f;
	int w = (int)self.width;
	int h = (int)self.height;
	int x0 = (int)math::floor(fu);
	int y0 = (int)math::floor(fv);
	float tx = fu - (float)x0;
	float ty = fv - (float)y0;
	int ix0 = math::clamp(x0, 0, w - 1);
	int iy0 = math::clamp(y0, 0, h - 1);
	int ix1 = math::clamp(x0 + 1, 0, w - 1);
	int iy1 = math::clamp(y0 + 1, 0, h - 1);
	return sample_rgba8_bilinear_taps(self.rgba, w, ix0, ix1, iy0, iy1, tx, ty);
}

<*
 Release all pixel buffers owned by `self`.

 @param [&inout] self : "Texture set to free"
*>
fn void BakedPbrTextures.free(&self)
{
	if (self.allocator == null) return;
	if (self.albedo_rgba.len > 0) alloc::free(self.allocator, self.albedo_rgba);
	if (self.orm_rgb.len > 0) alloc::free(self.allocator, self.orm_rgb);
	if (self.normal_rgb.len > 0) alloc::free(self.allocator, self.normal_rgb);
	if (self.emissive_rgb.len > 0) alloc::free(self.allocator, self.emissive_rgb);
	if (self.sheen_rgba.len > 0) alloc::free(self.allocator, self.sheen_rgba);
	if (self.clearcoat_rgb.len > 0) alloc::free(self.allocator, self.clearcoat_rgb);
	if (self.clearcoat_normal_rgb.len > 0) alloc::free(self.allocator, self.clearcoat_normal_rgb);
	if (self.anisotropy_rgb.len > 0) alloc::free(self.allocator, self.anisotropy_rgb);
	if (self.specular_rgba.len > 0) alloc::free(self.allocator, self.specular_rgba);
	if (self.transmission_volume_rgb.len > 0) alloc::free(self.allocator, self.transmission_volume_rgb);
	if (self.height_gray.len > 0) alloc::free(self.allocator, self.height_gray);
	if (self.raw_albedo_ktx2.len > 0) alloc::free(self.allocator, self.raw_albedo_ktx2);
	if (self.raw_orm_ktx2.len > 0) alloc::free(self.allocator, self.raw_orm_ktx2);
	if (self.raw_normal_ktx2.len > 0) alloc::free(self.allocator, self.raw_normal_ktx2);
	if (self.raw_emissive_ktx2.len > 0) alloc::free(self.allocator, self.raw_emissive_ktx2);
	if (self.raw_height_ktx2.len > 0) alloc::free(self.allocator, self.raw_height_ktx2);
	if (self.export_layers.len > 0)
	{
		foreach (&el : self.export_layers) el.free(self.allocator);
		alloc::free(self.allocator, self.export_layers);
	}
	*self = {};
}

<*
 Build a default neutral PBR sample before shader layers execute.

 @return "Neutral grey dielectric sample"
*>
fn PbrSample default_pbr_sample() @inline
{
	return {
		.albedo = { 0.78f, 0.78f, 0.80f },
		.alpha = 1.0f,
		.roughness = 0.55f,
		.metallic = 0.0f,
		.ao = 1.0f,
		.height = 0.0f,
		.detail_bump = 0.0f,
		.normal_strength = 1.0f,
		.tangent_normal = { 0.0f, 0.0f, 1.0f },
		.has_tangent_normal = false,
		.emissive = { 0, 0, 0 },
		.emissive_strength = 0.0f,
		.anisotropy = 0.0f,
		.anisotropy_rotation = 0.0f,
		.specular = 1.0f,
		.specular_color = { 1.0f, 1.0f, 1.0f },
		.has_specular = false,
		.transmission = 0.0f,
		.thickness = 0.0f,
	};
}

<* Build an orthonormal hemisphere basis `(out_t, out_b)` perpendicular to unit normal `n`. *>
fn void build_orthonormal_basis_f(Vec3f n, Vec3f* out_t, Vec3f* out_b) @private @inline
{
	Vec4f fb = kmath::fallback_tangent_f(n);
	Vec3f t = { fb.x, fb.y, fb.z };
	*out_t = t;
	*out_b = n.cross(t);
}

<* Orthonormalize a MikkTSpace `(tx, ty, tz, sign)` tangent against `n`, falling back deterministically if degenerate. *>
fn void build_tbn_from_tangent(Vec3f n, Vec4f t4, Vec3f* out_t, Vec3f* out_b) @private @inline
{
	Vec3f t_raw = { t4.x, t4.y, t4.z };
	Vec3f t = kmath::vec3f_safe_norm(t_raw - n * n.dot(t_raw));
	if (t.dot(t) < 0.5f)
	{
		Vec4f fb = kmath::fallback_tangent_f(n);
		t = { fb.x, fb.y, fb.z };
	}
	float sign = t4.w < 0.0f ? -1.0f : 1.0f;
	*out_t = t;
	*out_b = kmath::vec3f_safe_norm(n.cross(t) * sign);
}
