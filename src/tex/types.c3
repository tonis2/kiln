<*
 Shared data types for Phase 3 geometry map baking and 3D procedural PBR synthesis.

 Kept in a lightweight header-like module so `baker.c3`, `presets.c3`, `vm.c3`,
 `synth.c3`, `glb_export.c3`, and `preview/render.c3` share one layout with no cycles.
*>
module kiln::tex;

import kiln::kmath;

<* UV-space baked 3D geometry maps consumed by procedural PBR presets and Tex-Pipe shaders. *>
struct BakedMaps
{
	Allocator allocator;    // owner of all texel arrays
	uint width;             // texture width in texels
	uint height;            // texture height in texels
	Vec3f[] position;       // 3D object/world position per texel
	Vec3f[] normal;         // interpolated smooth unit normal per texel
	Vec4f[] tangent;        // MikkTSpace tangent `(tx, ty, tz, sign)` per texel
	Vec3f[] bbox_norm;      // normalized `[0, 1]` bbox coordinates (`by` is Y-up height)
	float[] ao;             // hemisphere-raytraced ambient occlusion in `[0, 1]` (1 = lit)
	float[] edge_wear;      // sharp convex edge wear mask in `[0, 1]`
	float[] cavity;         // sharp concave edge + tight crevice mask in `[0, 1]`
	bool[] valid;           // true where at least one UV triangle covered the texel
	Vec3f bbox_size;        // world AABB extent (used to calibrate finite-difference bump step)
	ulong mesh_hash;        // topology + UV hash for cache reuse across shader tweaks
}

<* Per-texel evaluation context passed into procedural presets and the Tex-Pipe VM. *>
struct EvalCtx
{
	Vec3f pos;              // 3D position `(x, y, z)`
	Vec3f bbox;             // normalized bbox `(bx, by, bz)` where `by` is Y-up height
	Vec3f normal;           // unit surface normal `(nx, ny, nz)`
	float ao;               // baked ambient occlusion `[0, 1]`
	float edge_wear;        // baked sharp convex edge wear `[0, 1]`
	float cavity;           // baked crevice/cavity mask `[0, 1]`
	float u;                // UV U coordinate `[0, 1]`
	float v;                // UV V coordinate `[0, 1]`
}

<* Single-sample procedural PBR surface output before PNG packing. *>
struct PbrSample
{
	Vec3f albedo;           // display sRGB color in `[0, 1]`
	float alpha;            // opacity in `[0, 1]`
	float roughness;        // PBR roughness in `[0.02, 1.0]`
	float metallic;         // PBR metalness in `[0, 1]`
	float ao;               // final AO in `[0, 1]`
	float height;           // scalar micro-height feeding finite-difference tangent normal map
	Vec3f emissive;         // display sRGB emissive color in `[0, 1]`
	float emissive_strength;// emissive multiplier (`0` when unlit)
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
	self.tangent = alloc::new_array(allocator, Vec4f, count);
	self.bbox_norm = alloc::new_array(allocator, Vec3f, count);
	self.ao = alloc::new_array(allocator, float, count);
	self.edge_wear = alloc::new_array(allocator, float, count);
	self.cavity = alloc::new_array(allocator, float, count);
	self.valid = alloc::new_array(allocator, bool, count);
	for (sz i = 0; i < count; i++)
	{
		self.normal[i] = { 0, 1, 0 };
		self.tangent[i] = { 1, 0, 0, 1 };
		self.ao[i] = 1.0f;
	}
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
	if (self.tangent.len > 0) alloc::free(self.allocator, self.tangent);
	if (self.bbox_norm.len > 0) alloc::free(self.allocator, self.bbox_norm);
	if (self.ao.len > 0) alloc::free(self.allocator, self.ao);
	if (self.edge_wear.len > 0) alloc::free(self.allocator, self.edge_wear);
	if (self.cavity.len > 0) alloc::free(self.allocator, self.cavity);
	if (self.valid.len > 0) alloc::free(self.allocator, self.valid);
	*self = {};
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
		.emissive = { 0, 0, 0 },
		.emissive_strength = 0.0f,
	};
}
