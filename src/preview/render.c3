<*
 Pure-CPU studio software preview renderer for `Scene` and `BakedScene`.

 Renders single orthographic/perspective views, a 2x2 quad sheet (`ISO`, `FRONT`,
 `RIGHT`, `TOP`), a 2x4 360-degree `RING` turntable sheet, or a 2-row animation `STRIP`
 contact sheet with Cook-Torrance GGX PBR shading (plus Khronos sheen, clearcoat,
 dielectric IOR, unlit, anisotropy, specular, transmission, volume, and dispersion
 extensions), two-pass alpha-blended VFX rendering, keyframe animation evaluation,
 sculptor clay inspection shading, bilinear texture sampling, MikkTSpace tangent-space
 normal mapping, PBR debug channels, studio 3-point + hemisphere softbox lighting, ACES
 filmic tonemapping, depth-discontinuity silhouette darkening, model-agnostic debug
 camera/focus framing, and optional wireframe overlay.
*>
module kiln::preview;

import std::collections::list;
import std::collections::map;
import std::io::file;
import std::io::path;
import std::math;
import std::math::matrix;
import std::math::quaternion;
import std::math::vector;
import std::sort;
import image;
import image::png;
import kiln::kmath;
import kiln::mesh;
import kiln::sandbox;
import kiln::tex;
import rig;

alias TriMesh @private = mesh::TriMesh;

excuse RENDER_EMPTY_SCENE, RENDER_INVALID_VIEW, RENDER_INVALID_CHANNEL, RENDER_ENCODE_FAILED, RENDER_INVALID_FOCUS, RENDER_INVALID_CLIP;

<* Default output width in pixels when `PreviewOptions.width` is zero. *>
const uint DEFAULT_WIDTH = 512;

<* Default output height in pixels when `PreviewOptions.height` is zero. *>
const uint DEFAULT_HEIGHT = 512;

<* Minimum supported preview dimension in pixels. *>
const uint MIN_DIMENSION = 64;

<* Maximum supported preview dimension in pixels. *>
const uint MAX_DIMENSION = 2048;

const float FILL_RATIO @private = 0.78f;
const float ISO_FOV_Y_DEG @private = 26.0f;
const float DEPTH_BG @private = 1e30f;

// Studio vertical gradient colors in sRGB [0, 1]: #3a414e (top) -> #242830 (bottom).
const Vec3f BG_TOP_SRGB @private = { 58.0f / 255.0f, 65.0f / 255.0f, 78.0f / 255.0f };
const Vec3f BG_BOT_SRGB @private = { 36.0f / 255.0f, 40.0f / 255.0f, 48.0f / 255.0f };
const Vec3f DIVIDER_SRGB @private = { 104.0f / 255.0f, 112.0f / 255.0f, 126.0f / 255.0f };
const Vec3f ENV_SKY_COL @private = { 0.34f, 0.38f, 0.44f };
const Vec3f ENV_GND_COL @private = { 0.08f, 0.085f, 0.10f };

<* Studio camera preset, 2x2 quad layout, 2x4 ring sheet, or animation filmstrip sheet. *>
enum PreviewView : char (String label)
{
	QUAD  { "quad" },
	ISO   { "iso" },
	FRONT { "front" },
	BACK  { "back" },
	RIGHT { "right" },
	LEFT  { "left" },
	TOP   { "top" },
	RING  { "ring" },
	STRIP { "strip" },
}

<* Output shading or PBR debug inspection channel. *>
enum PreviewChannel : char
{
	SHADED,
	CLAY,
	ALBEDO,
	NORMAL,
	ROUGHNESS,
	METALLIC,
	AO,
	UV,
	SHEEN,
	CLEARCOAT,
	ANISOTROPY,
	SPECULAR,
	TRANSMISSION,
	THICKNESS,
	WEIGHTS,
	VCOLOR,
}

<* Number of anatomical height bands reported by reference silhouette comparison. *>
const sz REF_BAND_COUNT = 7;

<* Horizontal silhouette width comparison at one anatomical height percentage (`0% = sole`, `100% = crown`). *>
struct RefBandMetric
{
	String label;          // "head", "shoulders", "chest", "waist", "hips", "thighs", "calves"
	float height_pct;      // 88, 78, 68, 56, 46, 32, 16 (% from sole=0% to crown=100%)
	float model_span_rel;  // model horizontal width at this band divided by model pixel height
	float ref_span_rel;    // ref horizontal width at this band divided by ref pixel height
	float err_pct;         // (model_span_rel - ref_span_rel) / ref_span_rel * 100.0f
}

<* Numerical silhouette IoU and 7-band proportional diff against an orthographic reference image. *>
struct RefComparisonReport
{
	bool valid;                             // true when both model and reference silhouettes are non-empty (>= 8 px tall)
	float iou;                              // silhouette intersection-over-union in [0, 1]
	float precision;                        // matched / model_area
	float recall;                           // matched / ref_area
	RefBandMetric[REF_BAND_COUNT] bands;    // 7 anatomical height-band comparisons
}

<* Configuration for software studio preview rendering. *>
struct PreviewOptions
{
	PreviewView view;                    // camera preset; defaults to QUAD
	uint width;                          // output width in pixels; 0 uses 512, otherwise clamped to 64..2048
	uint height;                         // output height in pixels; 0 uses 512, otherwise clamped to 64..2048
	String part_name;                    // empty renders all visible parts; non-empty isolates that part
	bool wireframe;                      // overlay triangle edge lines over shaded geometry
	tex::BakedScene* baked;              // optional baked PBR geometry + texture maps; null uses flat materials
	PreviewChannel channel;              // visualization channel; defaults to SHADED
	char[] ref_rgba;                     // optional reference RGBA8 pixels (`ref_width * ref_height * 4`)
	uint ref_width;                      // reference image width in pixels
	uint ref_height;                     // reference image height in pixels
	RefComparisonReport* ref_report_out; // optional output report for silhouette IoU and band diffs
	bool has_cam_yaw;                    // true applies `cam_yaw_deg` azimuth around +Y
	float cam_yaw_deg;                   // azimuth in degrees (`0`=+Z front, `+90`=+X right, `180`=-Z back)
	bool has_cam_pitch;                  // true applies `cam_pitch_deg` elevation
	float cam_pitch_deg;                 // elevation in degrees (clamped `-85..85`, `+` = looking down from above)
	float cam_zoom;                      // `> 0` multiplies framing zoom (`<= 0` defaults to `1.0`)
	float cam_dist;                      // `> 0` sets explicit distance / ortho framing span in meters (`<= 0` = auto-fit)
	bool has_cam_pos;                    // true uses explicit world camera eye position `cam_pos`
	Vec3f cam_pos;                       // world camera eye position in meters when `has_cam_pos` is true
	bool has_cam_target;                 // true overrides look-at center with `cam_target`
	Vec3f cam_target;                    // world look-at center in meters when `has_cam_target` is true
	bool has_proj_override;              // true overrides preset projection with `cam_perspective`
	bool cam_perspective;                // `true` = perspective, `false` = orthographic when `has_proj_override`
	float cam_fov_deg;                   // `> 0` overrides vertical FOV in degrees when perspective (clamped `10..120`)
	String focus;                        // auto-framing target: `"x,y,z[:r]"`, scene part name, or region tag expression
	double anim_time;                    // animation playback timestamp in seconds (when `has_anim_time` is true)
	bool has_anim_time;                  // true evaluates `anim_clip` / `scene.animations[0]` at `anim_time`
	String anim_clip;                    // optional clip name; empty selects `scene.animations[0]`
	uint anim_frames;                    // frame count for `STRIP` view (`0` uses `8`, clamped `2..16`)
	bool show_skeleton;                  // overlay skeleton bones and joints in X-ray mode
}

struct Viewport @private
{
	uint x;
	uint y;
	uint w;
	uint h;
}

struct StudioLight @private
{
	Vec3f dir;       // unit direction toward the light in world space
	Vec3f radiance;  // linear RGB light radiance
}

struct Camera @private
{
	Vec3f eye;
	Vec3f center;
	Vec3f right;
	Vec3f up;
	Vec3f forward;     // unit look direction (from eye toward target)
	Vec3f back;        // -forward (direction toward camera)
	bool perspective;
	float px_per_meter;
	float tan_half_x;
	float tan_half_y;
	StudioLight[3] lights;
}

struct LinearMaterial @private
{
	Vec3f albedo;
	Vec3f albedo_srgb;
	Vec3f f0;
	Vec3f diffuse_color;
	Vec3f emissive;
	Vec3f sheen_color;
	float sheen_roughness;
	float clearcoat;
	float clearcoat_roughness;
	float ior;
	float specular_factor;      // [0, 1], default 1.0
	Vec3f specular_color;       // linear RGB, default { 1, 1, 1 }
	float f90_dielectric;       // specular_factor (default 1.0)
	float anisotropy;           // [0, 1], default 0.0
	Vec2f aniso_dir;            // unit 2D tangent-plane direction (cos, sin), default { 1, 0 }
	float transmission;         // [0, 1], default 0.0
	float thickness;            // >= 0 meters, default 0.0
	float attenuation_distance; // > 0 meters; <= 0 = infinite
	Vec3f attenuation_color;    // linear RGB, default { 1, 1, 1 }
	float dispersion;           // >= 0, default 0.0
	float metallic;
	float roughness;
	float raw_roughness;
	float alpha2;
	float k_direct;
	float alpha;
	bool double_sided;
	bool unlit;
}

struct RenderBoneSeg @private
{
	Vec3f a;
	Vec3f b;
	bool is_root;
}

struct SkinPaletteEntry @private
{
	String name;         // borrowed from `Scene`
	Matrix4f[] palette;  // owned by `RenderGeometry.allocator`
	bool non_rest;       // true when any joint deviates from rest pose
}

struct RenderGeometry @private
{
	Allocator allocator;
	List {Vec3f} positions;
	List {Vec3f} normals;
	List {Vec2f} uvs;
	List {Vec4f} tangents;
	List {uint} indices;
	List {MatId} tri_materials;
	List {int} tri_part_ids;
	List {tex::BakedPbrTextures*} tri_textures;
	List {Vec4f} tri_tints; // lazily initialized only when a non-white tint is appended
	List {Vec4f} colors;    // lazily initialized only when a TINT-mode TriMesh supplies vertex colors
	bool weight_colors;     // true when rendering `--channel weights`
	bool vcolor_debug;      // true when rendering `--channel vcolor` / `mask`
	List {SkinPaletteEntry} skin_palettes;
	HashMap {String, sz} skin_palette_map;
	List {RenderBoneSeg} bone_segs;
	List {Vec3f} joint_pts;
	Aabb3d bounds;
}

struct ProjectedVert @private
{
	double sx;
	double sy;
	double z;
	double inv_z;
	Vec3f world_pos;
	Vec3f normal;
	Vec2f uv;
	Vec4f tangent;
	Vec4f color;
}

struct Framebuffer @private
{
	uint width;
	uint height;
	Vec3f[] colors;   // sRGB [0, 1] per pixel
	float[] depths;   // linear view depth in meters (`DEPTH_BG` for background)
	int[] part_ids;   // part index per pixel (`-1` for background)
}

fn void RenderGeometry.init(&self, Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	self.positions.init(allocator);
	self.normals.init(allocator);
	self.uvs.init(allocator);
	self.tangents.init(allocator);
	self.indices.init(allocator);
	self.tri_materials.init(allocator);
	self.tri_part_ids.init(allocator);
	self.tri_textures.init(allocator);
	self.skin_palettes.init(allocator);
	self.skin_palette_map.init(allocator);
	self.bone_segs.init(allocator);
	self.joint_pts.init(allocator);
}

fn void RenderGeometry.free(&self)
{
	if (self.allocator != null)
	{
		foreach (&sp : self.skin_palettes)
		{
			if (sp.palette.len > 0) alloc::free(self.allocator, sp.palette);
		}
	}
	self.skin_palettes.free();
	self.skin_palette_map.free();
	self.bone_segs.free();
	self.joint_pts.free();
	self.positions.free();
	self.normals.free();
	self.uvs.free();
	self.tangents.free();
	self.indices.free();
	self.tri_materials.free();
	self.tri_part_ids.free();
	self.tri_textures.free();
	self.tri_tints.free();
	self.colors.free();
}

<*
 Parse a camera preset name (`"quad"`, `"iso"`, `"front"`, `"back"`, `"right"`, `"left"`, `"top"`,
 `"ring"` / `"turntable"`, or `"strip"`), matching ASCII case-insensitively.

 @param name : "Camera view name"

 @return "Parsed `PreviewView` preset"
 @return? RENDER_INVALID_VIEW
*>
fn PreviewView? parse_view(String name) => @pool()
{
	String lower = name.to_lower_tcopy();
	switch (lower)
	{
		case "quad": return QUAD;
		case "iso": return ISO;
		case "front": return FRONT;
		case "back": return BACK;
		case "right": return RIGHT;
		case "left": return LEFT;
		case "top": return TOP;
		case "ring":
		case "turntable":
			return RING;
		case "strip":
			return STRIP;
		default: return RENDER_INVALID_VIEW~;
	}
}

<*
 Parse a preview channel name (`"shaded"`, `"clay"` / `"matcap"`, `"albedo"`, `"normal"`, `"roughness"`,
 `"metallic"`, `"ao"`, `"uv"`, `"sheen"`, `"clearcoat"`, `"anisotropy"`, `"specular"`,
 `"transmission"`, `"thickness"`), matching ASCII case-insensitively.

 @param name : "Preview channel name"

 @return "Parsed `PreviewChannel`"
 @return? RENDER_INVALID_CHANNEL
*>
fn PreviewChannel? parse_channel(String name) => @pool()
{
	String lower = name.to_lower_tcopy();
	switch (lower)
	{
		case "shaded":
		case "pbr":
		case "lit":
			return SHADED;
		case "clay":
		case "matcap":
			return CLAY;
		case "albedo":
		case "color":
		case "basecolor":
			return ALBEDO;
		case "normal":
		case "normals":
			return NORMAL;
		case "roughness":
		case "rough":
			return ROUGHNESS;
		case "metallic":
		case "metal":
			return METALLIC;
		case "ao":
		case "occlusion":
			return AO;
		case "uv":
		case "uvs":
			return UV;
		case "sheen":
			return SHEEN;
		case "clearcoat":
		case "coat":
			return CLEARCOAT;
		case "anisotropy":
		case "aniso":
			return ANISOTROPY;
		case "specular":
		case "spec":
			return SPECULAR;
		case "transmission":
		case "trans":
			return TRANSMISSION;
		case "thickness":
			return THICKNESS;
		case "weights":
		case "skin":
			return WEIGHTS;
		case "vcolor":
		case "vcolors":
		case "mask":
			return VCOLOR;
		default:
			return RENDER_INVALID_CHANNEL~;
	}
}

<*
 Parse a comma-separated 3D vector `"x,y,z"` into `out`.

 @param s : "Comma-separated vector string"
 @param [&out] out : "Parsed float vector (only written on success)"

 @return "True when three finite components were parsed"
*>
fn bool parse_vec3f_csv(String s, Vec3f* out) => @pool()
{
	String trimmed = s.trim();
	if (trimmed.len == 0) return false;
	String[] parts = trimmed.tsplit(",");
	if (parts.len != 3) return false;

	float[3] vals;
	for (sz i = 0; i < 3; i++)
	{
		String tok = parts[i].trim();
		if (tok.len == 0) return false;
		double? d = tok.to_double();
		if (catch d) return false;
		if (!math::is_finite(d)) return false;
		float f = (float)d;
		if (!math::is_finite(f)) return false;
		vals[i] = f;
	}

	*out = { vals[0], vals[1], vals[2] };
	return true;
}

<*
 Parse a world-space focus point `"x,y,z"` or sphere `"x,y,z:r"`.
 Sets `*radius_out` to `0.0f` when no explicit `:r` suffix is present.

 @param s : "World coordinate or sphere string"
 @param [&out] center_out : "Parsed center coordinates"
 @param [&out] radius_out : "Parsed positive radius, or `0.0f` when omitted"

 @return "True when syntax and numeric values are valid"
*>
fn bool parse_focus_sphere(String s, Vec3f* center_out, float* radius_out)
{
	String trimmed = s.trim();
	if (trimmed.len == 0) return false;

	if (try colon = trimmed.index_of_char(':'))
	{
		if (colon == 0 || colon + 1 >= trimmed.len) return false;
		Vec3f c;
		if (!parse_vec3f_csv(trimmed[:colon], &c)) return false;
		String rad_str = trimmed[colon + 1..].trim();
		if (rad_str.len == 0) return false;
		double? r_d = rad_str.to_double();
		if (catch r_d) return false;
		if (!math::is_finite(r_d) || r_d <= 0.0) return false;
		float r_f = (float)r_d;
		if (!math::is_finite(r_f) || r_f <= 0.0f) return false;
		*center_out = c;
		*radius_out = r_f;
		return true;
	}

	Vec3f c;
	if (!parse_vec3f_csv(trimmed, &c)) return false;
	*center_out = c;
	*radius_out = 0.0f;
	return true;
}

fn uint clamp_dim(uint requested, uint fallback) @private @inline
{
	if (requested == 0) return fallback;
	return math::clamp(requested, MIN_DIMENSION, MAX_DIMENSION);
}

fn float ior_to_f0(float ior) @private @inline
{
	if (!math::is_finite(ior) || ior <= 1.0f) return 0.0f;
	float r = (ior - 1.0f) / (ior + 1.0f);
	return math::clamp(r * r, 0.0f, 1.0f);
}

fn LinearMaterial make_linear_material(MaterialDef mat) @private
{
	Vec3f albedo_srgb = {
		math::clamp(mat.base_color.x, 0.0f, 1.0f),
		math::clamp(mat.base_color.y, 0.0f, 1.0f),
		math::clamp(mat.base_color.z, 0.0f, 1.0f),
	};
	Vec3f albedo = {
		kmath::srgb_to_linear(mat.base_color.x),
		kmath::srgb_to_linear(mat.base_color.y),
		kmath::srgb_to_linear(mat.base_color.z),
	};
	float metallic = math::clamp(mat.metallic, 0.0f, 1.0f);
	float raw_roughness = math::clamp(mat.roughness, 0.0f, 1.0f);
	float roughness = math::clamp(mat.roughness, 0.045f, 1.0f);
	float alpha = roughness * roughness;
	float r1 = roughness + 1.0f;

	float ior = mat.effective_ior();
	if (!math::is_finite(ior) || ior < 1.0f) ior = 1.5f;
	float f0_d = ior_to_f0(ior);

	float spec_factor = 1.0f;
	Vec3f spec_color = { 1.0f, 1.0f, 1.0f };
	if (mat.has_specular)
	{
		spec_factor = math::is_finite(mat.specular) ? math::clamp(mat.specular, 0.0f, 1.0f) : 1.0f;
		spec_color = {
			kmath::srgb_to_linear(mat.specular_color.x),
			kmath::srgb_to_linear(mat.specular_color.y),
			kmath::srgb_to_linear(mat.specular_color.z),
		};
	}
	Vec3f dielectric_f0 = {
		math::min(f0_d * spec_color.x, 1.0f) * spec_factor,
		math::min(f0_d * spec_color.y, 1.0f) * spec_factor,
		math::min(f0_d * spec_color.z, 1.0f) * spec_factor,
	};
	Vec3f f0 = dielectric_f0 * (1.0f - metallic) + albedo * metallic;

	Vec3f emissive = { 0, 0, 0 };
	if (mat.emissive_strength > 0.0f)
	{
		emissive = (Vec3f){
			kmath::srgb_to_linear(mat.emissive.x),
			kmath::srgb_to_linear(mat.emissive.y),
			kmath::srgb_to_linear(mat.emissive.z),
		} * mat.emissive_strength;
	}

	Vec3f sheen_color = {
		kmath::srgb_to_linear(mat.sheen_color.x),
		kmath::srgb_to_linear(mat.sheen_color.y),
		kmath::srgb_to_linear(mat.sheen_color.z),
	};

	float aniso = math::is_finite(mat.anisotropy) ? math::clamp(mat.anisotropy, 0.0f, 1.0f) : 0.0f;
	float aniso_rot = math::is_finite(mat.anisotropy_rotation) ? mat.anisotropy_rotation : 0.0f;
	Vec2f aniso_dir = aniso_rot != 0.0f
		? (Vec2f){ math::cos(aniso_rot), math::sin(aniso_rot) }
		: (Vec2f){ 1.0f, 0.0f };

	float transmission = math::is_finite(mat.transmission) ? math::clamp(mat.transmission, 0.0f, 1.0f) : 0.0f;
	float thickness = (math::is_finite(mat.thickness) && mat.thickness > 0.0f) ? mat.thickness : 0.0f;
	float atten_dist = (math::is_finite(mat.attenuation_distance) && mat.attenuation_distance > 0.0f)
		? mat.attenuation_distance : 0.0f;
	Vec3f atten_color = { 1.0f, 1.0f, 1.0f };
	if (mat.has_volume)
	{
		atten_color = {
			kmath::srgb_to_linear(mat.attenuation_color.x),
			kmath::srgb_to_linear(mat.attenuation_color.y),
			kmath::srgb_to_linear(mat.attenuation_color.z),
		};
	}
	float dispersion = (math::is_finite(mat.dispersion) && mat.dispersion > 0.0f) ? mat.dispersion : 0.0f;

	return {
		.albedo = albedo,
		.albedo_srgb = albedo_srgb,
		.f0 = f0,
		.diffuse_color = albedo * (1.0f - metallic),
		.emissive = emissive,
		.sheen_color = sheen_color,
		.sheen_roughness = math::clamp(mat.sheen_roughness, 0.0f, 1.0f),
		.clearcoat = math::clamp(mat.clearcoat, 0.0f, 1.0f),
		.clearcoat_roughness = math::clamp(mat.clearcoat_roughness, 0.0f, 1.0f),
		.ior = ior,
		.specular_factor = spec_factor,
		.specular_color = spec_color,
		.f90_dielectric = spec_factor,
		.anisotropy = aniso,
		.aniso_dir = aniso_dir,
		.transmission = transmission,
		.thickness = thickness,
		.attenuation_distance = atten_dist,
		.attenuation_color = atten_color,
		.dispersion = dispersion,
		.metallic = metallic,
		.roughness = roughness,
		.raw_roughness = raw_roughness,
		.alpha2 = alpha * alpha,
		.k_direct = (r1 * r1) * 0.125f,
		.alpha = math::clamp(mat.base_color.w, 0.0f, 1.0f),
		.double_sided = mat.double_sided,
		.unlit = mat.unlit,
	};
}

fn AnimClip* resolve_anim_clip(Scene* scene, PreviewOptions* opts) @private @inline
{
	if (scene.animations.len() == 0) return null;
	if (opts.anim_clip.len > 0)
	{
		if (try clip = scene.find_animation(opts.anim_clip)) return clip;
		return null;
	}
	return scene.animations.get_ref(0);
}

fn bool node_has_trs_anim(SampledNodeTrs trs) @private @inline
{
	return trs.has_translation || trs.has_rotation || trs.has_scale;
}

fn Mat4d compose_animated_node_matrix(
	Vec3d rest_t,
	Vec4d rest_r,
	Vec3d rest_s,
	SampledNodeTrs trs) @private @inline
{
	Vec3d eff_t = trs.has_translation ? kmath::vec3f_to_d(trs.translation) : rest_t;
	Vec4d eff_r = trs.has_rotation
		? (Vec4d){ (double)trs.rotation.x, (double)trs.rotation.y, (double)trs.rotation.z, (double)trs.rotation.w }
		: rest_r;
	Vec3d eff_s = trs.has_scale ? kmath::vec3f_to_d(trs.scale) : rest_s;
	return kmath::mat4d_from_trs(eff_t, eff_r, eff_s);
}

const int MAX_PROTO_NESTING @private = 16;

fn Vec4f instance_linear_tint(mesh::InstanceTransform* tr) @private @inline
{
	if (!tr.has_color) return { 1.0f, 1.0f, 1.0f, 1.0f };
	return {
		kmath::srgb_to_linear(tr.color.x),
		kmath::srgb_to_linear(tr.color.y),
		kmath::srgb_to_linear(tr.color.z),
		math::clamp(tr.color.w, 0.0f, 1.0f),
	};
}

fn Vec3f bone_debug_color(ushort joint) @private
{
	// Golden-angle HSV wheel keeps adjacent bone indices visually distinct.
	float h = ((float)joint * 0.6180339887f);
	h -= (float)math::floor(h);
	float s = 0.78f;
	float v = 0.92f;
	float sector = h * 6.0f;
	int idx = (int)math::floor(sector) % 6;
	float f = sector - (float)math::floor(sector);
	float p = v * (1.0f - s);
	float q = v * (1.0f - s * f);
	float t = v * (1.0f - s * (1.0f - f));
	switch (idx)
	{
		case 0:  return { v, t, p };
		case 1:  return { q, v, p };
		case 2:  return { p, v, t };
		case 3:  return { p, q, v };
		case 4:  return { t, p, v };
		default: return { v, p, q };
	}
}

fn Vec4f skin_influence_color(mesh::SkinInfluence inf) @private
{
	Vec3f rgb = { 0.0f, 0.0f, 0.0f };
	float total = 0.0f;
	for (sz s = 0; s < 4; s++)
	{
		float w = inf.weights[s];
		if (w <= 0.0f) continue;
		rgb += bone_debug_color(inf.joints[s]) * w;
		total += w;
	}
	if (total <= 1e-6f) return { 0.45f, 0.45f, 0.45f, 1.0f };
	rgb /= total;
	return { rgb.x, rgb.y, rgb.z, 1.0f };
}

fn void build_scene_skin_palettes(
	RenderGeometry* geom,
	Scene* scene,
	AnimClip* clip,
	float anim_t) @private => @pool()
{
	if (scene == null || scene.skeletons.len() == 0) return;

	foreach (&nsk : scene.skeletons)
	{
		SceneSkeleton* skel = &nsk.skeleton;
		sz n = skel.joints.len();
		if (n == 0) continue;

		rig::Skeleton rskel = skel.to_rig_skeleton(tmem);
		rig::Pose pose = skel.to_rig_pose(tmem);
		bool non_rest = skel.has_pose;

		if (clip != null)
		{
			for (sz ji = 0; ji < n; ji++)
			{
				String jname = skel.joints[ji].name;
				String jpath = string::tformat("%s/%s", nsk.name, jname);
				SampledNodeTrs trs = clip.sample_node(jpath, anim_t, fallback_leaf: jname);
				if (trs.has_rotation)
				{
					Vec4d qn = kmath::quat_norm({ (double)trs.rotation.x, (double)trs.rotation.y, (double)trs.rotation.z, (double)trs.rotation.w });
					pose.rotations[ji] = { .v = { (float)qn.x, (float)qn.y, (float)qn.z, (float)qn.w } };
					non_rest = true;
				}
				if (trs.has_translation)
				{
					pose.offsets[ji] = trs.translation;
					non_rest = true;
				}
			}
		}

		Matrix4f[] palette = {};
		if (try pal = rig::joint_palette(geom.allocator, &rskel, pose))
		{
			palette = pal;
		}
		sz entry_idx = geom.skin_palettes.len();
		geom.skin_palettes.push({
			.name = nsk.name,
			.palette = palette,
			.non_rest = non_rest && palette.len == n,
		});
		geom.skin_palette_map[nsk.name] = entry_idx;

		if (!nsk.hidden)
		{
			Vec3f[] tails = rskel.tails(tmem);
			Vec3f[] posed_pts = alloc::new_array(tmem, Vec3f, n);
			for (sz ji = 0; ji < n; ji++)
			{
				Vec3f jpos = rskel.joints[ji];
				posed_pts[ji] = (non_rest && palette.len == n) ? jpos.transform(palette[ji]) : jpos;
				geom.joint_pts.push(posed_pts[ji]);
			}
			for (sz ji = 0; ji < n; ji++)
			{
				int p = rskel.parents[ji];
				if (p >= 0 && (sz)p < n)
				{
					geom.bone_segs.push({ .a = posed_pts[(sz)p], .b = posed_pts[ji], .is_root = rskel.parents[(sz)p] < 0 });
				}
				else
				{
					Vec3f tail = (non_rest && palette.len == n) ? tails[ji].transform(palette[ji]) : tails[ji];
					geom.bone_segs.push({ .a = posed_pts[ji], .b = tail, .is_root = true });
				}
			}
		}
	}
}

fn void append_trimesh_geometry(
	RenderGeometry* geom,
	TriMesh* tri,
	Vec3d pivot,
	int part_id,
	tex::BakedPart* baked_part,
	tex::BakedScene* baked_scene = null,
	Mat4d world_xform = kmath::mat4d_identity(),
	Vec4f tint = { 1.0f, 1.0f, 1.0f, 1.0f }) @private
{
	if (tri.indices.len() < 3 || tri.positions.len() == 0) return;

	// `PolyMesh.triangulate` shifts vertices by `-pivot` for glTF local space; restore world coordinates.
	Vec3f pivot_f = kmath::vec3d_to_f(pivot);
	bool has_xform = !world_xform.is_identity();
	bool flip = has_xform && world_xform.det3() < 0.0;
	uint base_vert = (uint)geom.positions.len();
	bool has_uvs = tri.uvs.len() == tri.positions.len();
	bool has_tans = tri.tangents.len() == tri.positions.len();
	bool has_skin = tri.has_skin();
	SkinPaletteEntry* skin_pal = null;
	if (has_skin)
	{
		if (try pidx = geom.skin_palette_map[tri.skin_skeleton])
		{
			SkinPaletteEntry* cand = geom.skin_palettes.get_ref(pidx);
			if (cand.non_rest && cand.palette.len > 0) skin_pal = cand;
		}
	}

	bool has_vcolors = tri.color_mode == TINT && tri.colors.len() == tri.positions.len() && tri.colors.len() > 0;
	bool has_any_vcolors = tri.colors.len() == tri.positions.len() && tri.colors.len() > 0;
	bool has_vmasks = tri.masks.len() == tri.positions.len() && tri.masks.len() > 0;
	bool track_vcolors = geom.weight_colors || geom.vcolor_debug || has_vcolors || geom.colors.is_initialized();
	if (track_vcolors)
	{
		if (!geom.colors.is_initialized())
		{
			geom.colors.init(geom.allocator, (sz)base_vert + tri.positions.len());
		}
		Vec4f fill = geom.weight_colors
			? (Vec4f){ 0.45f, 0.45f, 0.45f, 1.0f }
			: (geom.vcolor_debug ? (Vec4f){ 0.12f, 0.12f, 0.14f, 1.0f } : (Vec4f){ 1.0f, 1.0f, 1.0f, 1.0f });
		while (geom.colors.len() < (sz)base_vert)
		{
			geom.colors.push(fill);
		}
	}

	for (sz i = 0; i < tri.positions.len(); i++)
	{
		Vec3f p = tri.positions[i] + pivot_f;
		Vec3f n = tri.normals[i];
		Vec4f tan = has_tans ? tri.tangents[i] : kmath::fallback_tangent_f(n);
		if (skin_pal != null)
		{
			mesh::SkinInfluence inf = tri.skin[i];
			Vec3f p_sum = { 0.0f, 0.0f, 0.0f };
			Vec3f n_sum = { 0.0f, 0.0f, 0.0f };
			Vec3f t_sum = { 0.0f, 0.0f, 0.0f };
			float w_sum = 0.0f;
			for (sz s = 0; s < 4; s++)
			{
				float w = inf.weights[s];
				if (w <= 0.0f) continue;
				sz j = (sz)inf.joints[s];
				if (j >= skin_pal.palette.len) continue;
				Matrix4f m = skin_pal.palette[j];
				p_sum += p.transform(m) * w;
				n_sum += (Vec3f){ m.m[0] * n.x + m.m[4] * n.y + m.m[8] * n.z, m.m[1] * n.x + m.m[5] * n.y + m.m[9] * n.z, m.m[2] * n.x + m.m[6] * n.y + m.m[10] * n.z } * w;
				t_sum += (Vec3f){ m.m[0] * tan.x + m.m[4] * tan.y + m.m[8] * tan.z, m.m[1] * tan.x + m.m[5] * tan.y + m.m[9] * tan.z, m.m[2] * tan.x + m.m[6] * tan.y + m.m[10] * tan.z } * w;
				w_sum += w;
			}
			if (w_sum > 0.0f)
			{
				p = p_sum;
				Vec3f nn = kmath::vec3f_safe_norm(n_sum);
				if (nn.dot(nn) > 0.5f) n = nn;
				Vec3f nt = kmath::vec3f_safe_norm(t_sum);
				tan = nt.dot(nt) > 0.5f ? (Vec4f){ nt.x, nt.y, nt.z, tan.w } : kmath::fallback_tangent_f(n);
			}
		}
		if (has_xform)
		{
			p = kmath::vec3d_to_f(world_xform.mul_point(kmath::vec3f_to_d(p)));
			n = kmath::vec3d_to_f(world_xform.mul_normal(kmath::vec3f_to_d(n)));
			if (has_tans)
			{
				Vec3f txyz = kmath::vec3d_to_f(kmath::vec3d_safe_norm(world_xform.mul_dir(kmath::vec3f_to_d({ tan.x, tan.y, tan.z }))));
				if (txyz.dot(txyz) < 0.5f)
				{
					tan = kmath::fallback_tangent_f(n);
				}
				else
				{
					tan = { txyz.x, txyz.y, txyz.z, flip ? -tan.w : tan.w };
				}
			}
			else
			{
				tan = kmath::fallback_tangent_f(n);
			}
		}
		geom.positions.push(p);
		geom.normals.push(n);
		geom.uvs.push(has_uvs ? tri.uvs[i] : (Vec2f){ 0.0f, 0.0f });
		geom.tangents.push(tan);
		if (track_vcolors)
		{
			if (geom.weight_colors)
			{
				geom.colors.push(has_skin ? skin_influence_color(tri.skin[i]) : (Vec4f){ 0.45f, 0.45f, 0.45f, 1.0f });
			}
			else if (geom.vcolor_debug)
			{
				Vec4f dbg = (Vec4f){ 0.12f, 0.12f, 0.14f, 1.0f };
				if (has_vmasks && tri.color_mode == TINT)
				{
					dbg = tri.masks[i];
				}
				else if (has_any_vcolors)
				{
					dbg = tri.colors[i];
				}
				geom.colors.push(dbg);
			}
			else
			{
				geom.colors.push(has_vcolors ? tri.colors[i] : (Vec4f){ 1.0f, 1.0f, 1.0f, 1.0f });
			}
		}
		if (kmath::is_finite_vec3f(p))
		{
			geom.bounds.expand(kmath::vec3f_to_d(p));
		}
	}

	sz prev_tri_count = geom.tri_materials.len();
	sz tri_count = tri.indices.len() / 3;
	bool has_tint = tint.x != 1.0f || tint.y != 1.0f || tint.z != 1.0f || tint.w != 1.0f;
	bool track_tints = has_tint || geom.tri_tints.is_initialized();
	if (track_tints)
	{
		if (!geom.tri_tints.is_initialized())
		{
			geom.tri_tints.init(geom.allocator, prev_tri_count + tri_count);
		}
		while (geom.tri_tints.len() < prev_tri_count)
		{
			geom.tri_tints.push({ 1.0f, 1.0f, 1.0f, 1.0f });
		}
	}

	for (sz t = 0; t < tri_count; t++)
	{
		MatId mid = tri.tri_materials[t];
		if (flip)
		{
			geom.indices.push(tri.indices[t * 3 + 0] + base_vert);
			geom.indices.push(tri.indices[t * 3 + 2] + base_vert);
			geom.indices.push(tri.indices[t * 3 + 1] + base_vert);
		}
		else
		{
			geom.indices.push(tri.indices[t * 3 + 0] + base_vert);
			geom.indices.push(tri.indices[t * 3 + 1] + base_vert);
			geom.indices.push(tri.indices[t * 3 + 2] + base_vert);
		}
		geom.tri_materials.push(mid);
		geom.tri_part_ids.push(part_id);
		tex::BakedPbrTextures* btex = baked_scene != null
			? baked_scene.find_texture_for(baked_part, mid)
			: (baked_part != null ? (baked_part.find_texture(mid) ?? null) : null);
		geom.tri_textures.push(btex);
		if (track_tints) geom.tri_tints.push(tint);
	}
}

fn void append_polymesh_geometry(
	RenderGeometry* geom,
	Scene* scene,
	PolyMesh* mesh_ptr,
	int part_id,
	Mat4d world_xform = kmath::mat4d_identity(),
	bool zero_pivot = false) @private
{
	if (mesh_ptr == null || mesh_ptr.is_empty()) return;

	PolyMesh wuv_copy;
	bool has_wuv = false;
	defer if (has_wuv) wuv_copy.free();
	PolyMesh* eff_mesh = mesh_ptr;
	if (scene != null && tex::mesh_has_world_uv_material(scene, mesh_ptr))
	{
		wuv_copy = mesh_ptr.clone(geom.allocator);
		has_wuv = true;
		// When `zero_pivot` is true, `append_trimesh_geometry` receives vertices shifted by `-pivot`
		// and applies `world_xform`; otherwise vertices in `tri` restore `+pivot` before `world_xform`.
		Mat4d uv_xform = zero_pivot
			? world_xform.mul(kmath::mat4d_translate(-mesh_ptr.pivot))
			: world_xform;
		tex::apply_world_uv_to_mesh(scene, &wuv_copy, uv_xform);
		eff_mesh = &wuv_copy;
	}

	TriMesh tri = eff_mesh.triangulate(geom.allocator);
	defer tri.free();
	Vec3d piv = zero_pivot ? (Vec3d){ 0.0, 0.0, 0.0 } : eff_mesh.pivot;
	append_trimesh_geometry(geom, &tri, piv, part_id, null, null, world_xform);
}

fn void append_animated_polymesh(
	RenderGeometry* geom,
	Scene* scene,
	String node_path,
	String leaf_name,
	PolyMesh* mesh_ptr,
	int part_id,
	Mat4d parent_xform,
	AnimClip* clip,
	float anim_t) @private
{
	if (mesh_ptr == null || mesh_ptr.is_empty()) return;
	if (clip != null)
	{
		SampledNodeTrs trs = clip.sample_node(node_path, anim_t, fallback_leaf: leaf_name);
		if (node_has_trs_anim(trs))
		{
			Mat4d xform = parent_xform.mul(
				compose_animated_node_matrix(mesh_ptr.pivot, { 0.0, 0.0, 0.0, 1.0 }, { 1.0, 1.0, 1.0 }, trs));
			append_polymesh_geometry(geom, scene, mesh_ptr, part_id, xform, zero_pivot: true);
			return;
		}
	}
	append_polymesh_geometry(geom, scene, mesh_ptr, part_id, parent_xform);
}

fn void append_animated_baked_part(
	RenderGeometry* geom,
	tex::BakedScene* baked,
	tex::BakedPart* bpart,
	int part_id,
	Mat4d base_xform,
	AnimClip* clip,
	float anim_t) @private
{
	if (clip != null)
	{
		String node_path = bpart.node_path.len > 0 ? bpart.node_path : bpart.part_name;
		SampledNodeTrs trs = clip.sample_node(node_path, anim_t, fallback_leaf: bpart.part_name);
		if (node_has_trs_anim(trs))
		{
			Mat4d xform = base_xform.mul(
				compose_animated_node_matrix(bpart.pivot, { 0.0, 0.0, 0.0, 1.0 }, { 1.0, 1.0, 1.0 }, trs));
			append_trimesh_geometry(geom, &bpart.tri, { 0.0, 0.0, 0.0 }, part_id, bpart, baked, xform);
			return;
		}
	}
	append_trimesh_geometry(geom, &bpart.tri, bpart.pivot, part_id, bpart, baked, base_xform);
}

struct ProtoTriLeaf @private
{
	TriMesh tri;
	Vec3d pivot;
}

fn void append_tri_leaf_from_polymesh(
	Scene* scene,
	PolyMesh* src,
	Mat4d xform,
	bool flatten_pivot,
	Allocator allocator,
	List {ProtoTriLeaf}* out_leaves) @private
{
	if (src == null || src.is_empty() || src.collider_only) return;

	bool need_xform = !xform.is_identity();
	bool need_wuv = scene != null && tex::mesh_has_world_uv_material(scene, src);
	if (need_xform || need_wuv)
	{
		PolyMesh work = src.clone(allocator);
		defer work.free();
		if (need_xform)
		{
			work.transform(xform);
			// Flatten GROUP leaves directly into prototype space with zero pivot, matching `pipeline.c3`.
			if (flatten_pivot) work.pivot = { 0.0, 0.0, 0.0 };
		}
		if (need_wuv)
		{
			tex::apply_world_uv_to_mesh(scene, &work, kmath::mat4d_identity());
		}
		TriMesh tri = work.triangulate(allocator);
		if (tri.indices.len() < 3 || tri.positions.len() == 0)
		{
			tri.free();
			return;
		}
		out_leaves.push({ .tri = tri, .pivot = work.pivot });
		return;
	}

	TriMesh tri = src.triangulate(allocator);
	if (tri.indices.len() < 3 || tri.positions.len() == 0)
	{
		tri.free();
		return;
	}
	out_leaves.push({ .tri = tri, .pivot = src.pivot });
}

fn void collect_proto_group_tri_leaves(
	Scene* scene,
	SceneGroup* grp,
	Mat4d parent_xform,
	int depth,
	Allocator allocator,
	List {ProtoTriLeaf}* out_leaves) @private
{
	if (grp == null) return;
	Mat4d cur_xform = parent_xform.mul(grp.local_matrix());
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				append_tri_leaf_from_polymesh(scene, &c.mesh, cur_xform, true, allocator, out_leaves);
			case GROUP:
				if (c.group != null)
				{
					collect_proto_group_tri_leaves(scene, c.group, cur_xform, depth, allocator, out_leaves);
				}
			case INSTANCES:
				if (c.inst == null || c.inst.transforms.len() == 0 || depth >= MAX_PROTO_NESTING) continue;
				ScenePrototype*? sub_res = scene.find_prototype(c.inst.proto_id);
				if (catch sub_res) continue;
				Mat4d set_xform = cur_xform.mul(c.inst.local_matrix());
				foreach (&tr : c.inst.transforms)
				{
					Mat4d inst_xform = set_xform.mul(tr.local_matrix());
					switch (sub_res.kind)
					{
						case EXTERNAL:
							if (sub_res.has_preview)
							{
								if (sub_res.preview_kind == GROUP)
								{
									collect_proto_group_tri_leaves(scene, &sub_res.group, inst_xform, depth + 1, allocator, out_leaves);
								}
								else
								{
									append_tri_leaf_from_polymesh(scene, &sub_res.mesh, inst_xform, true, allocator, out_leaves);
								}
							}
						case MESH:
							append_tri_leaf_from_polymesh(scene, &sub_res.mesh, inst_xform, true, allocator, out_leaves);
						case GROUP:
							collect_proto_group_tri_leaves(scene, &sub_res.group, inst_xform, depth + 1, allocator, out_leaves);
					}
				}
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn void append_scene_instance_set_geometry(
	RenderGeometry* geom,
	Scene* scene,
	String parent_path,
	String name,
	SceneInstanceSet* inst,
	Mat4d parent_xform,
	int* next_part_id,
	AnimClip* clip = null,
	float anim_t = 0.0f) @private => @pool()
{
	if (inst == null || inst.transforms.len() == 0) return;
	ScenePrototype*? proto_res = scene.find_prototype(inst.proto_id);
	if (catch proto_res) return;
	ScenePrototype* proto = proto_res;

	String inst_path = parent_path.len > 0 ? string::tformat("%s/%s", parent_path, name) : name;
	Mat4d local_m;
	if (clip != null)
	{
		SampledNodeTrs trs = clip.sample_node(inst_path, anim_t, fallback_leaf: name);
		local_m = compose_animated_node_matrix(inst.translation, inst.rotation, inst.scale, trs);
	}
	else
	{
		local_m = inst.local_matrix();
	}
	Mat4d node_xform = parent_xform.mul(local_m);

	List {ProtoTriLeaf} leaves;
	leaves.init(geom.allocator, 4);
	defer
	{
		foreach (&leaf : leaves) leaf.tri.free();
		leaves.free();
	}

	switch (proto.kind)
	{
		case MESH:
			append_tri_leaf_from_polymesh(scene, &proto.mesh, kmath::mat4d_identity(), false, geom.allocator, &leaves);
		case GROUP:
			collect_proto_group_tri_leaves(scene, &proto.group, kmath::mat4d_identity(), 0, geom.allocator, &leaves);
		case EXTERNAL:
			if (proto.has_preview)
			{
				if (proto.preview_kind == GROUP)
				{
					collect_proto_group_tri_leaves(scene, &proto.group, kmath::mat4d_identity(), 0, geom.allocator, &leaves);
				}
				else
				{
					append_tri_leaf_from_polymesh(scene, &proto.mesh, kmath::mat4d_identity(), false, geom.allocator, &leaves);
				}
			}
	}
	if (leaves.len() == 0) return;

	foreach (&tr : inst.transforms)
	{
		Mat4d inst_xform = node_xform.mul(tr.local_matrix());
		Vec4f tint = instance_linear_tint(tr);
		foreach (&leaf : leaves)
		{
			append_trimesh_geometry(
				geom,
				&leaf.tri,
				leaf.pivot,
				(*next_part_id)++,
				null,
				null,
				inst_xform,
				tint);
		}
	}
}

fn void append_baked_instance_set_geometry(
	RenderGeometry* geom,
	tex::BakedScene* baked,
	tex::BakedInstanceSet* binst,
	Mat4d parent_xform = kmath::mat4d_identity(),
	AnimClip* clip = null,
	float anim_t = 0.0f) @private
{
	if (binst == null || binst.transforms.len() == 0) return;
	if (binst.proto_idx < 0 || binst.proto_idx >= baked.prototypes.len()) return;
	tex::BakedPrototype* bproto = baked.prototypes.get_ref(binst.proto_idx);

	Mat4d local_m;
	if (clip != null)
	{
		String node_path = binst.node_path.len > 0 ? binst.node_path : binst.name;
		SampledNodeTrs trs = clip.sample_node(node_path, anim_t, fallback_leaf: binst.name);
		local_m = compose_animated_node_matrix(binst.translation, binst.rotation, binst.scale, trs);
	}
	else
	{
		local_m = kmath::mat4d_from_trs(binst.translation, binst.rotation, binst.scale);
	}
	Mat4d node_xform = parent_xform.mul(local_m);

	foreach (&tr : binst.transforms)
	{
		Mat4d inst_xform = node_xform.mul(tr.local_matrix());
		Vec4f tint = instance_linear_tint(tr);
		foreach (&leaf : bproto.leaves)
		{
			if (leaf.part_idx < 0 || leaf.part_idx >= baked.parts.len()) continue;
			tex::BakedPart* bpart = baked.parts.get_ref(leaf.part_idx);
			if (bpart.collider_only) continue;
			append_trimesh_geometry(
				geom,
				&bpart.tri,
				bpart.pivot,
				(int)leaf.part_idx,
				bpart,
				baked,
				inst_xform,
				tint);
		}
	}
}

fn void append_scene_group_geometry(
	RenderGeometry* geom,
	Scene* scene,
	String parent_path,
	String grp_name,
	SceneGroup* grp,
	Mat4d parent_xform,
	int* next_part_id,
	AnimClip* clip = null,
	float anim_t = 0.0f) @private => @pool()
{
	String grp_path = parent_path.len > 0 ? string::tformat("%s/%s", parent_path, grp_name) : grp_name;
	Mat4d local_m;
	if (clip != null)
	{
		SampledNodeTrs g_trs = clip.sample_node(grp_path, anim_t, fallback_leaf: grp_name);
		local_m = compose_animated_node_matrix(grp.translation, grp.rotation, grp.scale, g_trs);
	}
	else
	{
		local_m = grp.local_matrix();
	}
	Mat4d cur = parent_xform.mul(local_m);
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (c.mesh.is_empty() || c.mesh.collider_only) continue;
				String child_path = string::tformat("%s/%s", grp_path, c.name);
				append_animated_polymesh(geom, scene, child_path, c.name, &c.mesh, (*next_part_id)++, cur, clip, anim_t);
			case GROUP:
				if (c.group != null)
				{
					append_scene_group_geometry(geom, scene, grp_path, c.name, c.group, cur, next_part_id, clip, anim_t);
				}
			case INSTANCES:
				if (c.inst != null)
				{
					append_scene_instance_set_geometry(
						geom, scene, grp_path, c.name, c.inst, cur, next_part_id, clip, anim_t);
				}
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn void append_baked_group_geometry(
	RenderGeometry* geom,
	tex::BakedScene* baked,
	tex::BakedGroup* grp,
	Mat4d parent_xform = kmath::mat4d_identity(),
	AnimClip* clip = null,
	float anim_t = 0.0f,
	String parent_path = "") @private => @pool()
{
	String grp_path = grp.node_path.len > 0
		? grp.node_path
		: (parent_path.len > 0 ? string::tformat("%s/%s", parent_path, grp.name) : grp.name);
	Mat4d local_m;
	if (clip != null)
	{
		SampledNodeTrs g_trs = clip.sample_node(grp_path, anim_t, fallback_leaf: grp.name);
		local_m = compose_animated_node_matrix(grp.translation, grp.rotation, grp.scale, g_trs);
	}
	else
	{
		local_m = kmath::mat4d_from_trs(grp.translation, grp.rotation, grp.scale);
	}
	Mat4d cur = parent_xform.mul(local_m);
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (c.part_idx < 0 || c.part_idx >= baked.parts.len()) continue;
				tex::BakedPart* bpart = baked.parts.get_ref(c.part_idx);
				if (bpart.collider_only) continue;
				if (clip != null)
				{
					String child_path = bpart.node_path.len > 0
						? bpart.node_path
						: string::tformat("%s/%s", grp_path, bpart.part_name);
					SampledNodeTrs c_trs = clip.sample_node(child_path, anim_t, fallback_leaf: bpart.part_name);
					Mat4d cm = cur.mul(compose_animated_node_matrix(bpart.pivot, { 0.0, 0.0, 0.0, 1.0 }, { 1.0, 1.0, 1.0 }, c_trs));
					append_trimesh_geometry(geom, &bpart.tri, { 0.0, 0.0, 0.0 }, (int)c.part_idx, bpart, baked, cm);
				}
				else
				{
					Mat4d xform = bpart.has_world_xform ? bpart.world_xform : kmath::mat4d_identity();
					append_trimesh_geometry(geom, &bpart.tri, bpart.pivot, (int)c.part_idx, bpart, baked, xform);
				}
			case GROUP:
				if (c.group != null)
				{
					append_baked_group_geometry(geom, baked, c.group, cur, clip, anim_t, grp_path);
				}
			case INSTANCES:
				if (c.inst_idx < 0 || c.inst_idx >= baked.instances.len()) continue;
				append_baked_instance_set_geometry(
					geom, baked, baked.instances.get_ref(c.inst_idx), cur, clip, anim_t);
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn RenderGeometry? build_render_geometry(
	Scene* scene,
	tex::BakedScene* baked,
	String part_name,
	Allocator allocator,
	AnimClip* clip = null,
	float anim_t = 0.0f,
	bool weight_colors = false,
	bool vcolor_debug = false) @private
{
	RenderGeometry geom;
	geom.init(allocator);
	geom.weight_colors = weight_colors;
	geom.vcolor_debug = vcolor_debug;
	defer catch geom.free();
	build_scene_skin_palettes(&geom, scene, clip, anim_t);

	Mat4d ident = kmath::mat4d_identity();
	if (baked != null)
	{
		if (part_name.len > 0)
		{
			if (try idx = baked.part_map[part_name])
			{
				tex::BakedPart* bpart = baked.parts.get_ref(idx);
				Mat4d base_xform = bpart.has_world_xform ? bpart.world_xform : ident;
				append_animated_baked_part(&geom, baked, bpart, (int)idx, base_xform, clip, anim_t);
			}
			else if (try gidx = baked.group_map[part_name])
			{
				append_baked_group_geometry(&geom, baked, baked.groups.get_ref(gidx), ident, clip, anim_t);
			}
			else if (try iidx = baked.instance_map[part_name])
			{
				append_baked_instance_set_geometry(&geom, baked, baked.instances.get_ref(iidx), ident, clip, anim_t);
			}
		}
		else
		{
			for (sz i = 0; i < baked.parts.len(); i++)
			{
				tex::BakedPart* bpart = baked.parts.get_ref(i);
				// Prototype leaves are drawn exclusively through `BakedInstanceSet` transforms.
				if (bpart.is_group_child || bpart.is_proto_leaf || bpart.collider_only) continue;
				Mat4d base_xform = bpart.has_world_xform ? bpart.world_xform : ident;
				append_animated_baked_part(&geom, baked, bpart, (int)i, base_xform, clip, anim_t);
			}
			for (sz g = 0; g < baked.groups.len(); g++)
			{
				append_baked_group_geometry(&geom, baked, baked.groups.get_ref(g), ident, clip, anim_t);
			}
			for (sz ii = 0; ii < baked.instances.len(); ii++)
			{
				tex::BakedInstanceSet* binst = baked.instances.get_ref(ii);
				if (binst.is_group_child) continue;
				append_baked_instance_set_geometry(&geom, baked, binst, ident, clip, anim_t);
			}
		}
	}
	else
	{
		int next_part_id = (int)scene.parts.len();
		if (part_name.len > 0)
		{
			if (try idx = scene.part_map[part_name])
			{
				ScenePart* part = scene.parts.get_ref(idx);
				append_animated_polymesh(&geom, scene, part.name, part.name, &part.mesh, (int)idx, ident, clip, anim_t);
			}
			else if (try gidx = scene.group_map[part_name])
			{
				SceneNamedGroup* sgrp = scene.groups.get_ref(gidx);
				append_scene_group_geometry(&geom, scene, "", sgrp.name, &sgrp.group, ident, &next_part_id, clip, anim_t);
			}
			else if (try iidx = scene.instance_map[part_name])
			{
				SceneNamedInstanceSet* sinst = scene.instances.get_ref(iidx);
				append_scene_instance_set_geometry(
					&geom, scene, "", sinst.name, &sinst.inst, ident, &next_part_id, clip, anim_t);
			}
		}
		else
		{
			for (sz i = 0; i < scene.parts.len(); i++)
			{
				ScenePart* part = scene.parts.get_ref(i);
				if (part.hidden || part.mesh.collider_only || part.mesh.is_empty()) continue;
				append_animated_polymesh(&geom, scene, part.name, part.name, &part.mesh, (int)i, ident, clip, anim_t);
			}
			foreach (&grp : scene.groups)
			{
				if (grp.hidden) continue;
				append_scene_group_geometry(&geom, scene, "", grp.name, &grp.group, ident, &next_part_id, clip, anim_t);
			}
			foreach (&sinst : scene.instances)
			{
				if (sinst.hidden) continue;
				append_scene_instance_set_geometry(
					&geom, scene, "", sinst.name, &sinst.inst, ident, &next_part_id, clip, anim_t);
			}
		}
	}

	if (geom.indices.len() < 3 || !geom.bounds.valid) return RENDER_EMPTY_SCENE~;
	return geom;
}

enum FocusKind : char @private
{
	NONE,
	POINT,
	SPHERE,
	BOX,
}

struct FocusTarget @private
{
	FocusKind kind;
	Vec3f center;
	float radius;
	Aabb3d box;
}

fn FocusTarget focus_from_box(Aabb3d box) @private @inline
{
	return {
		.kind = BOX,
		.center = kmath::vec3d_to_f(box.center()),
		.box = box,
	};
}

fn String strip_tag_prefix(String s) @private => @pool()
{
	String lower = s.to_lower_tcopy();
	if (lower.starts_with("tag:") && s.len > 4) return s[4..];
	if (lower.starts_with("region:") && s.len > 7) return s[7..];
	return s;
}

fn void expand_selector_in_mesh(
	mesh::PolyMesh* m,
	mesh::FaceSelector sel,
	Mat4d world_xform,
	Aabb3d* box,
	bool include_collider_only = false) @private => @pool()
{
	if (m.faces.len() == 0 || m.verts.len() == 0) return;
	if (!include_collider_only && m.collider_only) return;
	bool has_xform = !world_xform.is_identity();
	List {sz} matched = mesh::select_faces(m, sel, tmem);
	foreach (fi : matched)
	{
		uint[] loop = m.face_indices(fi);
		foreach (vi : loop)
		{
			Vec3d p = m.verts[(sz)vi];
			if (has_xform) p = world_xform.mul_point(p);
			if (kmath::is_finite_vec3d(p)) box.expand(p);
		}
	}
}

fn void expand_selector_in_instance_set(
	Scene* scene,
	SceneInstanceSet* inst,
	mesh::FaceSelector sel,
	Mat4d parent_xform,
	Aabb3d* box,
	int depth = 0) @private
{
	if (scene == null || inst == null || inst.transforms.len() == 0 || depth >= MAX_PROTO_NESTING) return;
	ScenePrototype*? pr_res = scene.find_prototype(inst.proto_id);
	if (catch pr_res) return;
	ScenePrototype* pr = pr_res;

	Aabb3d proto_box;
	Mat4d ident = kmath::mat4d_identity();
	switch (pr.kind)
	{
		case EXTERNAL:
			if (pr.has_preview)
			{
				if (pr.preview_kind == GROUP)
				{
					expand_selector_in_group(scene, &pr.group, sel, ident, &proto_box, depth + 1);
				}
				else
				{
					expand_selector_in_mesh(&pr.mesh, sel, ident, &proto_box);
				}
			}
		case MESH:
			expand_selector_in_mesh(&pr.mesh, sel, ident, &proto_box);
		case GROUP:
			expand_selector_in_group(scene, &pr.group, sel, ident, &proto_box, depth + 1);
	}
	if (!proto_box.valid) return;

	Vec3d[8] corners = {
		{ proto_box.min.x, proto_box.min.y, proto_box.min.z },
		{ proto_box.max.x, proto_box.min.y, proto_box.min.z },
		{ proto_box.min.x, proto_box.max.y, proto_box.min.z },
		{ proto_box.max.x, proto_box.max.y, proto_box.min.z },
		{ proto_box.min.x, proto_box.min.y, proto_box.max.z },
		{ proto_box.max.x, proto_box.min.y, proto_box.max.z },
		{ proto_box.min.x, proto_box.max.y, proto_box.max.z },
		{ proto_box.max.x, proto_box.max.y, proto_box.max.z },
	};

	Mat4d set_xform = parent_xform.mul(inst.local_matrix());
	foreach (&tr : inst.transforms)
	{
		Mat4d xform = set_xform.mul(tr.local_matrix());
		foreach (c : corners)
		{
			Vec3d p = xform.mul_point(c);
			if (kmath::is_finite_vec3d(p)) box.expand(p);
		}
	}
}

fn void expand_selector_in_group(
	Scene* scene,
	SceneGroup* grp,
	mesh::FaceSelector sel,
	Mat4d parent_xform,
	Aabb3d* box,
	int depth = 0) @private
{
	if (grp == null) return;
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				expand_selector_in_mesh(&c.mesh, sel, cur, box);
			case GROUP:
				if (c.group != null) expand_selector_in_group(scene, c.group, sel, cur, box, depth);
			case INSTANCES:
				if (c.inst != null) expand_selector_in_instance_set(scene, c.inst, sel, cur, box, depth);
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn bool find_group_child_aabb(
	Scene* scene,
	SceneGroup* grp,
	String target_path,
	Mat4d parent_xform,
	Aabb3d* out_box,
	bool allow_deep_bare = true) @private
{
	if (grp == null) return false;
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	if (try slash = target_path.index_of_char('/'))
	{
		String head = target_path[:slash];
		String tail = target_path[slash + 1..];
		foreach (&c : grp.children)
		{
			if (c.kind == GROUP && c.group != null && c.name == head)
			{
				if (find_group_child_aabb(scene, c.group, tail, cur, out_box, allow_deep_bare: false)) return true;
			}
		}
		return false;
	}

	foreach (&c : grp.children)
	{
		if (c.name == target_path)
		{
			switch (c.kind)
			{
				case MESH:
					if (c.mesh.is_empty() || c.mesh.collider_only) return false;
					bool has_xform = !cur.is_identity();
					foreach (v : c.mesh.verts)
					{
						Vec3d p = has_xform ? cur.mul_point(v) : v;
						if (kmath::is_finite_vec3d(p)) out_box.expand(p);
					}
					return out_box.valid;
				case GROUP:
					if (c.group != null && c.group.has_geometry(scene))
					{
						*out_box = c.group.aabb(cur, scene);
						return out_box.valid;
					}
				case INSTANCES:
					if (c.inst != null && scene != null && c.inst.has_geometry(scene))
					{
						*out_box = c.inst.aabb(scene, cur);
						return out_box.valid;
					}
				case LIGHT:
				case CAMERA:
				case SOCKET:
					return false;
			}
			return false;
		}
		if (allow_deep_bare && c.kind == GROUP && c.group != null)
		{
			if (find_group_child_aabb(scene, c.group, target_path, cur, out_box, allow_deep_bare: true)) return true;
		}
	}
	return false;
}

fn Aabb3d collect_selector_aabb(Scene* scene, String part_name, mesh::FaceSelector sel) @private
{
	Aabb3d box;
	Mat4d ident = kmath::mat4d_identity();
	if (part_name.len > 0)
	{
		if (try idx = scene.part_map[part_name])
		{
			expand_selector_in_mesh(&scene.parts.get_ref(idx).mesh, sel, ident, &box, include_collider_only: true);
		}
		else if (try gidx = scene.group_map[part_name])
		{
			expand_selector_in_group(scene, &scene.groups.get_ref(gidx).group, sel, ident, &box);
		}
		else if (try iidx = scene.instance_map[part_name])
		{
			expand_selector_in_instance_set(scene, &scene.instances.get_ref(iidx).inst, sel, ident, &box);
		}
		return box;
	}

	foreach (&part : scene.parts)
	{
		if (part.hidden) continue;
		expand_selector_in_mesh(&part.mesh, sel, ident, &box);
	}
	foreach (&grp : scene.groups)
	{
		if (grp.hidden) continue;
		expand_selector_in_group(scene, &grp.group, sel, ident, &box);
	}
	foreach (&sinst : scene.instances)
	{
		if (sinst.hidden) continue;
		expand_selector_in_instance_set(scene, &sinst.inst, sel, ident, &box);
	}
	return box;
}

fn FocusTarget? build_focus_target(Scene* scene, PreviewOptions opts) @private => @pool()
{
	String f = opts.focus.trim();
	if (f.len == 0) return { .kind = NONE };

	// 1. World coordinate / sphere: "x,y,z:r" or "x,y,z".
	Vec3f sp_center;
	float sp_radius;
	if (parse_focus_sphere(f, &sp_center, &sp_radius))
	{
		return {
			.kind = sp_radius > 0.0f ? SPHERE : POINT,
			.center = sp_center,
			.radius = sp_radius,
		};
	}

	// 2. Scene part, group, or instance set name (frame that item while keeping full scene context visible).
	if (opts.part_name.len == 0 || opts.part_name == f)
	{
		if (try idx = scene.part_map[f])
		{
			ScenePart* part = scene.parts.get_ref(idx);
			if ((!part.hidden || opts.part_name == f) && (!part.mesh.collider_only || opts.part_name == f) && !part.mesh.is_empty())
			{
				Aabb3d box = part.mesh.aabb();
				if (box.valid) return focus_from_box(box);
			}
		}
		if (try gidx = scene.group_map[f])
		{
			SceneNamedGroup* grp = scene.groups.get_ref(gidx);
			if ((!grp.hidden || opts.part_name == f) && grp.group.has_geometry(scene))
			{
				Aabb3d box = grp.group.aabb(kmath::mat4d_identity(), scene);
				if (box.valid) return focus_from_box(box);
			}
		}
		if (try iidx = scene.instance_map[f])
		{
			SceneNamedInstanceSet* sinst = scene.instances.get_ref(iidx);
			if ((!sinst.hidden || opts.part_name == f) && sinst.inst.has_geometry(scene))
			{
				Aabb3d box = sinst.inst.aabb(scene);
				if (box.valid) return focus_from_box(box);
			}
		}
	}

	Mat4d ident = kmath::mat4d_identity();
	if (opts.part_name.len > 0)
	{
		if (try gidx = scene.group_map[opts.part_name])
		{
			String rel_f = f;
			String prefix = string::tformat("%s/", opts.part_name);
			if (f.starts_with(prefix) && f.len > prefix.len)
			{
				rel_f = f[prefix.len..];
			}
			Aabb3d child_box;
			if (find_group_child_aabb(
				scene, &scene.groups.get_ref(gidx).group, rel_f, ident, &child_box,
				allow_deep_bare: !rel_f.contains_char('/')))
			{
				return focus_from_box(child_box);
			}
		}
	}
	else
	{
		bool has_slash = f.contains_char('/');
		foreach (&grp : scene.groups)
		{
			if (grp.hidden) continue;
			String rel_f = f;
			if (has_slash)
			{
				String prefix = string::tformat("%s/", grp.name);
				if (!f.starts_with(prefix) || f.len <= prefix.len) continue;
				rel_f = f[prefix.len..];
			}
			Aabb3d child_box;
			if (find_group_child_aabb(
				scene, &grp.group, rel_f, ident, &child_box,
				allow_deep_bare: !has_slash))
			{
				return focus_from_box(child_box);
			}
		}
	}

	// 3. RegionId tag expression (e.g. "chest|upper_arm", "head") or semantic face selector.
	String tag_pat = strip_tag_prefix(f);
	if (try tag_sel = mesh::make_tag_selector(tag_pat))
	{
		Aabb3d box = collect_selector_aabb(scene, opts.part_name, tag_sel);
		if (box.valid) return focus_from_box(box);
	}

	if (try face_sel = mesh::parse_face_selector(f))
	{
		Aabb3d box = collect_selector_aabb(scene, opts.part_name, face_sel);
		if (box.valid) return focus_from_box(box);
	}

	return RENDER_INVALID_FOCUS~;
}

fn Vec3f orbit_dir_from_angles(float yaw_deg, float pitch_deg) @private @inline
{
	float yaw = (float)kmath::deg_to_rad((double)yaw_deg);
	float pitch = (float)kmath::deg_to_rad((double)math::clamp(pitch_deg, -85.0f, 85.0f));
	float cp = math::cos(pitch);
	return kmath::vec3f_safe_norm({
		cp * math::sin(yaw),
		math::sin(pitch),
		cp * math::cos(yaw),
	});
}

fn Vec3f[8] aabb_corners_f(Aabb3d box) @private @inline
{
	Vec3f bmin = kmath::vec3d_to_f(box.min);
	Vec3f bmax = kmath::vec3d_to_f(box.max);
	Vec3f[8] corners;
	for (int ci = 0; ci < 8; ci++)
	{
		corners[ci] = {
			(ci & 1) != 0 ? bmax.x : bmin.x,
			(ci & 2) != 0 ? bmax.y : bmin.y,
			(ci & 4) != 0 ? bmax.z : bmin.z,
		};
	}
	return corners;
}

fn float point_persp_fit_dist(
	Vec3f p,
	Camera* cam,
	float tan_half_x,
	float tan_half_y,
	float near_pad) @private @inline
{
	Vec3f d = p - cam.center;
	float u = math::abs(d.dot(cam.right));
	float v = math::abs(d.dot(cam.up));
	float z_front = d.dot(cam.back);
	float req_x = z_front + u / (FILL_RATIO * tan_half_x);
	float req_y = z_front + v / (FILL_RATIO * tan_half_y);
	float req_near = z_front + near_pad;
	return math::max(req_near, math::max(req_x, req_y));
}

fn float ortho_px_per_meter_for_extents(
	float max_u,
	float max_v,
	float vp_w,
	float vp_h,
	float fallback_diag) @private @inline
{
	float eps = fallback_diag * 1e-5f;
	float scale_x = max_u > eps ? (vp_w * 0.5f * FILL_RATIO) / max_u : float::max;
	float scale_y = max_v > eps ? (vp_h * 0.5f * FILL_RATIO) / max_v : float::max;
	float px_per_meter = math::min(scale_x, scale_y);
	if (px_per_meter >= float::max * 0.5f)
	{
		px_per_meter = math::min(vp_w, vp_h) * 0.5f * FILL_RATIO / fallback_diag;
	}
	return px_per_meter;
}

fn void fit_perspective_camera(
	Camera* cam,
	float aspect,
	float tan_half_y_base,
	float zoom,
	float diag,
	bool use_cam_pos,
	PreviewOptions* opts,
	FocusTarget* focus,
	RenderGeometry[] cam_geoms) @private
{
	float tan_half_y = use_cam_pos ? (tan_half_y_base / zoom) : tan_half_y_base;
	float tan_half_x = tan_half_y * aspect;
	cam.tan_half_y = tan_half_y;
	cam.tan_half_x = tan_half_x;

	if (use_cam_pos)
	{
		cam.eye = opts.cam_pos;
		return;
	}
	if (opts.cam_dist > 0.0f && math::is_finite(opts.cam_dist))
	{
		cam.eye = cam.center + cam.back * (opts.cam_dist / zoom);
		return;
	}

	FocusKind fk = focus != null ? focus.kind : NONE;
	float min_dist;
	switch (fk)
	{
		case BOX:
			float bdiag = math::max((float)focus.box.diagonal(), 1e-4f);
			min_dist = bdiag * 0.5f;
			Vec3f[8] corners = aabb_corners_f(focus.box);
			foreach (p : corners)
			{
				min_dist = math::max(min_dist, point_persp_fit_dist(p, cam, tan_half_x, tan_half_y, bdiag * 0.1f));
			}
		case SPHERE:
		case POINT:
			float r = fk == SPHERE ? focus.radius : math::max(diag * 0.2f, 0.25f);
			float min_tan = math::min(tan_half_x, tan_half_y);
			min_dist = r + r / (FILL_RATIO * math::max(min_tan, 1e-4f));
		case NONE:
			// Solve exact camera distance so every vertex fits inside FILL_RATIO with zero clipping.
			min_dist = diag * 0.5f;
			foreach (&cg : cam_geoms)
			{
				foreach (p : cg.positions)
				{
					if (!kmath::is_finite_vec3f(p)) continue;
					min_dist = math::max(min_dist, point_persp_fit_dist(p, cam, tan_half_x, tan_half_y, diag * 0.1f));
				}
			}
	}
	cam.eye = cam.center + cam.back * (min_dist / zoom);
}

fn void fit_ortho_camera(
	Camera* cam,
	float vp_w,
	float vp_h,
	float tan_half_y_base,
	float zoom,
	float diag,
	bool use_cam_pos,
	float explicit_pos_dist,
	PreviewOptions* opts,
	FocusTarget* focus,
	RenderGeometry[] cam_geoms) @private
{
	FocusKind fk = focus != null ? focus.kind : NONE;

	// Keep ortho eye strictly in front of ALL geometry in the scene so nothing clips behind eye.
	float max_z_front = 0.0f;
	float max_u = 0.0f;
	float max_v = 0.0f;
	foreach (&cg : cam_geoms)
	{
		foreach (p : cg.positions)
		{
			if (!kmath::is_finite_vec3f(p)) continue;
			Vec3f d = p - cam.center;
			max_z_front = math::max(max_z_front, d.dot(cam.back));
			if (fk == NONE)
			{
				max_u = math::max(max_u, math::abs(d.dot(cam.right)));
				max_v = math::max(max_v, math::abs(d.dot(cam.up)));
			}
		}
	}

	float px_per_meter;
	float explicit_span_dist = (opts.cam_dist > 0.0f && math::is_finite(opts.cam_dist))
		? opts.cam_dist
		: (use_cam_pos && explicit_pos_dist > 0.0f ? explicit_pos_dist : 0.0f);
	if (explicit_span_dist > 0.0f)
	{
		float half_span_y = math::max(explicit_span_dist * tan_half_y_base, 1e-4f);
		px_per_meter = (vp_h * 0.5f) / half_span_y;
	}
	else
	{
		switch (fk)
		{
			case BOX:
				float bdiag = math::max((float)focus.box.diagonal(), 1e-4f);
				Vec3f[8] corners = aabb_corners_f(focus.box);
				foreach (p : corners)
				{
					Vec3f d = p - cam.center;
					max_u = math::max(max_u, math::abs(d.dot(cam.right)));
					max_v = math::max(max_v, math::abs(d.dot(cam.up)));
				}
				px_per_meter = ortho_px_per_meter_for_extents(max_u, max_v, vp_w, vp_h, bdiag);
			case SPHERE:
			case POINT:
				float r = fk == SPHERE ? focus.radius : math::max(diag * 0.2f, 0.25f);
				px_per_meter = (math::min(vp_w, vp_h) * 0.5f * FILL_RATIO) / math::max(r, 1e-4f);
			case NONE:
				px_per_meter = ortho_px_per_meter_for_extents(max_u, max_v, vp_w, vp_h, diag);
		}
	}

	cam.px_per_meter = px_per_meter * zoom;
	cam.eye = cam.center + cam.back * (max_z_front + diag * 0.5f + 0.1f);
}

fn Camera build_camera(
	PreviewView view,
	Viewport vp,
	Aabb3d bounds,
	RenderGeometry[] cam_geoms,
	PreviewOptions* opts,
	FocusTarget* focus,
	int ring_idx,
	bool allow_orbit,
	bool allow_cam_pos) @private
{
	Vec3f default_dir;
	Vec3f world_up = { 0.0f, 1.0f, 0.0f };
	bool default_persp = false;
	float default_yaw = 0.0f;
	float default_pitch = 0.0f;

	switch (view)
	{
		case QUAD:
		case ISO:
		case STRIP:
			// Slight off-diagonal 3/4 hero angle keeps front, right, and top faces distinct on cubes.
			default_dir = kmath::vec3f_safe_norm({ 0.85f, 0.62f, 1.0f });
			default_persp = true;
			default_yaw = (float)kmath::rad_to_deg(math::atan2(0.85, 1.0));
			default_pitch = (float)kmath::rad_to_deg(math::asin((double)default_dir.y));
		case FRONT:
			default_dir = { 0.0f, 0.0f, 1.0f };
			default_yaw = 0.0f;
		case BACK:
			default_dir = { 0.0f, 0.0f, -1.0f };
			default_yaw = 180.0f;
		case RIGHT:
			default_dir = { 1.0f, 0.0f, 0.0f };
			default_yaw = 90.0f;
		case LEFT:
			default_dir = { -1.0f, 0.0f, 0.0f };
			default_yaw = -90.0f;
		case TOP:
			default_dir = { 0.0f, 1.0f, 0.0f };
			world_up = { 0.0f, 0.0f, -1.0f };
			default_pitch = 85.0f;
		case RING:
			default_persp = true;
			default_yaw = (float)(ring_idx >= 0 ? ring_idx : 0) * 45.0f;
			default_pitch = 10.0f;
			default_dir = orbit_dir_from_angles(default_yaw, default_pitch);
	}

	Vec3f center = kmath::vec3d_to_f(bounds.center());
	if (focus != null && focus.kind != NONE) center = focus.center;
	if (opts.has_cam_target && kmath::is_finite_vec3f(opts.cam_target)) center = opts.cam_target;

	bool use_cam_pos = allow_cam_pos && opts.has_cam_pos && kmath::is_finite_vec3f(opts.cam_pos);
	bool use_persp = opts.has_proj_override
		? opts.cam_perspective
		: (use_cam_pos ? true : default_persp);

	Vec3f dir_to_cam;
	float explicit_pos_dist = 0.0f;
	if (use_cam_pos)
	{
		Vec3f diff = opts.cam_pos - center;
		explicit_pos_dist = math::sqrt(diff.dot(diff));
		if (explicit_pos_dist > 1e-6f)
		{
			dir_to_cam = diff / explicit_pos_dist;
		}
		else
		{
			dir_to_cam = { 0.0f, 0.0f, 1.0f };
			explicit_pos_dist = 0.0f;
		}
		world_up = math::abs(dir_to_cam.y) > 0.999f
			? (Vec3f){ 0.0f, 0.0f, dir_to_cam.y > 0.0f ? -1.0f : 1.0f }
			: (Vec3f){ 0.0f, 1.0f, 0.0f };
	}
	else if (view == RING)
	{
		float yaw_deg = (opts.has_cam_yaw && math::is_finite(opts.cam_yaw_deg) ? opts.cam_yaw_deg : 0.0f) + default_yaw;
		float pitch_deg = (opts.has_cam_pitch && math::is_finite(opts.cam_pitch_deg)) ? opts.cam_pitch_deg : default_pitch;
		dir_to_cam = orbit_dir_from_angles(yaw_deg, pitch_deg);
	}
	else if (allow_orbit && (opts.has_cam_yaw || opts.has_cam_pitch))
	{
		float yaw_deg = (opts.has_cam_yaw && math::is_finite(opts.cam_yaw_deg)) ? opts.cam_yaw_deg : default_yaw;
		if (view == TOP && !opts.has_cam_pitch)
		{
			dir_to_cam = { 0.0f, 1.0f, 0.0f };
			float yrad = (float)kmath::deg_to_rad((double)yaw_deg);
			world_up = kmath::vec3f_safe_norm({ -math::sin(yrad), 0.0f, -math::cos(yrad) });
		}
		else
		{
			float pitch_deg = (opts.has_cam_pitch && math::is_finite(opts.cam_pitch_deg)) ? opts.cam_pitch_deg : default_pitch;
			dir_to_cam = orbit_dir_from_angles(yaw_deg, pitch_deg);
			world_up = { 0.0f, 1.0f, 0.0f };
		}
	}
	else
	{
		dir_to_cam = default_dir;
	}

	Vec3f forward = -dir_to_cam;
	Vec3f right = kmath::vec3f_safe_norm(forward.cross(world_up));
	if (right.dot(right) < 0.5f) right = { 1.0f, 0.0f, 0.0f };
	Vec3f up = kmath::vec3f_safe_norm(right.cross(forward));
	float diag = math::max((float)bounds.diagonal(), 1e-4f);

	float vp_w = (float)vp.w;
	float vp_h = (float)vp.h;
	float aspect = vp_w / vp_h;
	float zoom = (opts.cam_zoom > 0.0f && math::is_finite(opts.cam_zoom)) ? math::max(opts.cam_zoom, 1e-4f) : 1.0f;
	float fov_deg = (opts.cam_fov_deg > 0.0f && math::is_finite(opts.cam_fov_deg))
		? math::clamp(opts.cam_fov_deg, 10.0f, 120.0f)
		: ISO_FOV_Y_DEG;
	float tan_half_y_base = math::tan((float)kmath::deg_to_rad((double)fov_deg * 0.5));

	Camera cam = {
		.center = center,
		.right = right,
		.up = up,
		.forward = forward,
		.back = dir_to_cam,
		.perspective = use_persp,
	};

	// Camera-tracked 3-point studio lighting: front-top-right key, warm left fill, cool back-top rim.
	cam.lights[0] = {
		.dir = kmath::vec3f_safe_norm(right * 0.65f + up * 0.72f + dir_to_cam * 0.68f),
		.radiance = (Vec3f){ 1.00f, 0.98f, 0.95f } * 2.65f,
	};
	cam.lights[1] = {
		.dir = kmath::vec3f_safe_norm(right * -0.85f + up * 0.25f + dir_to_cam * 0.45f),
		.radiance = (Vec3f){ 1.00f, 0.88f, 0.76f } * 0.85f,
	};
	cam.lights[2] = {
		.dir = kmath::vec3f_safe_norm(right * -0.35f + up * 0.68f + dir_to_cam * -0.65f),
		.radiance = (Vec3f){ 0.74f, 0.86f, 1.00f } * 1.35f,
	};

	if (use_persp)
	{
		fit_perspective_camera(&cam, aspect, tan_half_y_base, zoom, diag, use_cam_pos, opts, focus, cam_geoms);
	}
	else
	{
		fit_ortho_camera(&cam, vp_w, vp_h, tan_half_y_base, zoom, diag, use_cam_pos, explicit_pos_dist, opts, focus, cam_geoms);
	}

	return cam;
}

fn ProjectedVert project_vertex(
	Camera* cam,
	Viewport vp,
	Vec3f world_pos,
	Vec3f normal,
	Vec2f uv,
	Vec4f tangent,
	Vec4f color = { 1.0f, 1.0f, 1.0f, 1.0f }) @private @inline
{
	double rx = (double)world_pos.x - (double)cam.eye.x;
	double ry = (double)world_pos.y - (double)cam.eye.y;
	double rz = (double)world_pos.z - (double)cam.eye.z;
	double cz = rx * (double)cam.forward.x + ry * (double)cam.forward.y + rz * (double)cam.forward.z;

	double sx;
	double sy;
	double inv_z;

	if (cam.perspective)
	{
		double safe_z = math::max(cz, 1e-5);
		inv_z = 1.0 / safe_z;
		double vx = rx * (double)cam.right.x + ry * (double)cam.right.y + rz * (double)cam.right.z;
		double vy = rx * (double)cam.up.x + ry * (double)cam.up.y + rz * (double)cam.up.z;
		double ndc_x = (vx * inv_z) / (double)cam.tan_half_x;
		double ndc_y = (vy * inv_z) / (double)cam.tan_half_y;
		sx = (double)vp.x + (ndc_x * 0.5 + 0.5) * (double)vp.w;
		sy = (double)vp.y + (0.5 - ndc_y * 0.5) * (double)vp.h;
	}
	else
	{
		double crx = (double)world_pos.x - (double)cam.center.x;
		double cry = (double)world_pos.y - (double)cam.center.y;
		double crz = (double)world_pos.z - (double)cam.center.z;
		double cx = crx * (double)cam.right.x + cry * (double)cam.right.y + crz * (double)cam.right.z;
		double cy = crx * (double)cam.up.x + cry * (double)cam.up.y + crz * (double)cam.up.z;
		inv_z = 1.0;
		sx = (double)vp.x + (double)vp.w * 0.5 + cx * (double)cam.px_per_meter;
		sy = (double)vp.y + (double)vp.h * 0.5 - cy * (double)cam.px_per_meter;
	}

	return {
		.sx = sx,
		.sy = sy,
		.z = cz,
		.inv_z = inv_z,
		.world_pos = world_pos,
		.normal = normal,
		.uv = uv,
		.tangent = tangent,
		.color = color,
	};
}

// Signed 2D edge function; positive for CCW 3D front faces in Y-down screen space.
fn double edge_fn(double ax, double ay, double bx, double by, double px, double py) @private @inline
{
	return (px - ax) * (by - ay) - (py - ay) * (bx - ax);
}

// Top-left fill tie-breaker for Y-down screen space where positive edge_fn lies inside:
// left edges go downward (by > ay); top edges go left horizontally (by == ay && bx < ax).
fn bool is_top_left_edge(double ax, double ay, double bx, double by) @private @inline
{
	return by > ay || (by == ay && bx < ax);
}

// Canonical endpoint ordering guarantees e(A, B, P) == -e(B, A, P) bit-for-bit across shared edges.
fn double edge_fn_canonical(double ax, double ay, double bx, double by, double px, double py) @private @inline
{
	if (ay > by || (ay == by && ax > bx))
	{
		return -edge_fn(bx, by, ax, ay, px, py);
	}
	return edge_fn(ax, ay, bx, by, px, py);
}

fn float resolve_uv_coord(float c) @private @inline
{
	if (!math::is_finite(c)) return 0.0f;
	if (c >= 0.0f && c <= 1.0f) return c;
	return c - math::floor(c);
}

fn Vec2f effective_tex_uv_scale(tex::BakedPbrTextures* btex, SampledMatAnim* ma) @private @inline
{
	if (ma != null && ma.has_uv_scale)
	{
		return (ma.uv_scale.x != 0.0f || ma.uv_scale.y != 0.0f) ? ma.uv_scale : (Vec2f){ 1.0f, 1.0f };
	}
	return (btex.uv_scale.x != 0.0f || btex.uv_scale.y != 0.0f) ? btex.uv_scale : (Vec2f){ 1.0f, 1.0f };
}

fn Vec2f apply_tex_uv_transform(Vec2f uv, tex::BakedPbrTextures* btex, SampledMatAnim* ma = null) @private @inline
{
	Vec2f s = effective_tex_uv_scale(btex, ma);
	Vec2f off = (ma != null && ma.has_uv_offset) ? ma.uv_offset : btex.uv_offset;
	float rot = (ma != null && ma.has_uv_rot) ? ma.uv_rot : btex.uv_rot;
	float su = uv.x * s.x;
	float sv = uv.y * s.y;
	if (rot == 0.0f)
	{
		return { su + off.x, sv + off.y };
	}
	float c = math::cos(rot);
	float sn = math::sin(rot);
	return { su * c + sv * sn + off.x, -su * sn + sv * c + off.y };
}

fn bool tex_uses_repeat_wrap(tex::BakedPbrTextures* btex, SampledMatAnim* ma = null) @private @inline
{
	if (btex == null) return false;
	Vec2f s = effective_tex_uv_scale(btex, ma);
	Vec2f off = (ma != null && ma.has_uv_offset) ? ma.uv_offset : btex.uv_offset;
	float rot = (ma != null && ma.has_uv_rot) ? ma.uv_rot : btex.uv_rot;
	return btex.tileable
		|| s.x != 1.0f || s.y != 1.0f
		|| off.x != 0.0f || off.y != 0.0f
		|| rot != 0.0f;
}

fn void calc_bilinear_coords(
	Vec2f uv,
	uint w,
	uint h,
	bool wrap,
	int* x0,
	int* x1,
	int* y0,
	int* y1,
	float* tx,
	float* ty) @private @inline
{
	// Match glTF top-left `(0, 0)` UV convention and `baker.c3` texel centers `(x + 0.5) / w`.
	float su = wrap ? kmath::fract_f(math::is_finite(uv.x) ? uv.x : 0.0f) : resolve_uv_coord(uv.x);
	float sv = wrap ? kmath::fract_f(math::is_finite(uv.y) ? uv.y : 0.0f) : resolve_uv_coord(uv.y);
	float fx = su * (float)w - 0.5f;
	float fy = sv * (float)h - 0.5f;
	int ix0 = (int)math::floor(fx);
	int iy0 = (int)math::floor(fy);
	*tx = fx - (float)ix0;
	*ty = fy - (float)iy0;
	if (wrap)
	{
		*x0 = kmath::wrap_period_i(ix0, (int)w);
		*x1 = kmath::wrap_period_i(ix0 + 1, (int)w);
		*y0 = kmath::wrap_period_i(iy0, (int)h);
		*y1 = kmath::wrap_period_i(iy0 + 1, (int)h);
	}
	else
	{
		*x0 = math::clamp(ix0, 0, (int)w - 1);
		*x1 = math::clamp(ix0 + 1, 0, (int)w - 1);
		*y0 = math::clamp(iy0, 0, (int)h - 1);
		*y1 = math::clamp(iy0 + 1, 0, (int)h - 1);
	}
}

fn Vec3f sample_rgb_bilinear(char[] buf, uint w, uint h, Vec2f uv, bool wrap = false) @private @inline
{
	if (w == 0 || h == 0 || buf.len < (sz)w * (sz)h * 3) return { 0.0f, 0.0f, 0.0f };
	int x0;
	int x1;
	int y0;
	int y1;
	float tx;
	float ty;
	calc_bilinear_coords(uv, w, h, wrap, &x0, &x1, &y0, &y1, &tx, &ty);

	sz r0 = (sz)y0 * (sz)w;
	sz r1 = (sz)y1 * (sz)w;
	sz i00 = (r0 + (sz)x0) * 3;
	sz i10 = (r0 + (sz)x1) * 3;
	sz i01 = (r1 + (sz)x0) * 3;
	sz i11 = (r1 + (sz)x1) * 3;

	float omx = 1.0f - tx;
	float omy = 1.0f - ty;
	float w00 = omx * omy;
	float w10 = tx * omy;
	float w01 = omx * ty;
	float w11 = tx * ty;
	const float INV255 = 1.0f / 255.0f;

	return {
		((float)buf[i00 + 0] * w00 + (float)buf[i10 + 0] * w10 + (float)buf[i01 + 0] * w01 + (float)buf[i11 + 0] * w11) * INV255,
		((float)buf[i00 + 1] * w00 + (float)buf[i10 + 1] * w10 + (float)buf[i01 + 1] * w01 + (float)buf[i11 + 1] * w11) * INV255,
		((float)buf[i00 + 2] * w00 + (float)buf[i10 + 2] * w10 + (float)buf[i01 + 2] * w01 + (float)buf[i11 + 2] * w11) * INV255,
	};
}

fn Vec4f sample_rgba_bilinear(char[] buf, uint w, uint h, Vec2f uv, bool wrap = false) @private @inline
{
	if (w == 0 || h == 0 || buf.len < (sz)w * (sz)h * 4) return { 0.0f, 0.0f, 0.0f, 1.0f };
	int x0;
	int x1;
	int y0;
	int y1;
	float tx;
	float ty;
	calc_bilinear_coords(uv, w, h, wrap, &x0, &x1, &y0, &y1, &tx, &ty);

	sz r0 = (sz)y0 * (sz)w;
	sz r1 = (sz)y1 * (sz)w;
	sz i00 = (r0 + (sz)x0) * 4;
	sz i10 = (r0 + (sz)x1) * 4;
	sz i01 = (r1 + (sz)x0) * 4;
	sz i11 = (r1 + (sz)x1) * 4;

	float omx = 1.0f - tx;
	float omy = 1.0f - ty;
	float w00 = omx * omy;
	float w10 = tx * omy;
	float w01 = omx * ty;
	float w11 = tx * ty;
	const float INV255 = 1.0f / 255.0f;

	return {
		((float)buf[i00 + 0] * w00 + (float)buf[i10 + 0] * w10 + (float)buf[i01 + 0] * w01 + (float)buf[i11 + 0] * w11) * INV255,
		((float)buf[i00 + 1] * w00 + (float)buf[i10 + 1] * w10 + (float)buf[i01 + 1] * w01 + (float)buf[i11 + 1] * w11) * INV255,
		((float)buf[i00 + 2] * w00 + (float)buf[i10 + 2] * w10 + (float)buf[i01 + 2] * w01 + (float)buf[i11 + 2] * w11) * INV255,
		((float)buf[i00 + 3] * w00 + (float)buf[i10 + 3] * w10 + (float)buf[i01 + 3] * w01 + (float)buf[i11 + 3] * w11) * INV255,
	};
}

fn void build_tangent_frame(
	Vec3f n,
	Vec3f tan_xyz,
	float tan_w,
	bool flipped,
	Vec3f* out_t,
	Vec3f* out_b) @private @inline
{
	Vec3f t_ortho = kmath::vec3f_safe_norm(tan_xyz - n * n.dot(tan_xyz));
	if (t_ortho.dot(t_ortho) < 0.5f)
	{
		Vec4f fb = kmath::fallback_tangent_f(n);
		t_ortho = { fb.x, fb.y, fb.z };
	}
	float sign = tan_w < 0.0f ? -1.0f : 1.0f;
	if (flipped) sign = -sign;
	Vec3f bitan = kmath::vec3f_safe_norm(n.cross(t_ortho) * sign);
	if (bitan.dot(bitan) < 0.5f)
	{
		Vec4f fb = kmath::fallback_tangent_f(n);
		t_ortho = { fb.x, fb.y, fb.z };
		bitan = kmath::vec3f_safe_norm(n.cross(t_ortho) * sign);
	}
	*out_t = t_ortho;
	*out_b = bitan;
}

fn Vec3f sample_world_normal_from(
	char[] norm_buf,
	uint w,
	uint h,
	Vec2f uv,
	bool wrap,
	Vec3f normal,
	Vec3f tan_xyz,
	float tan_w,
	bool flipped,
	float normal_scale = 1.0f) @private @inline
{
	if (w == 0 || h == 0 || norm_buf.len < (sz)w * (sz)h * 3) return normal;
	Vec3f n_raw = sample_rgb_bilinear(norm_buf, w, h, uv, wrap);
	float sc = normal_scale > 0.0f ? normal_scale : 1.0f;
	Vec3f tn = kmath::vec3f_safe_norm({
		(n_raw.x * 2.0f - 1.0f) * sc,
		(n_raw.y * 2.0f - 1.0f) * sc,
		math::max(0.05f, n_raw.z * 2.0f - 1.0f),
	});
	if (tn.dot(tn) < 0.5f) return normal;

	Vec3f t_ortho;
	Vec3f bitan;
	build_tangent_frame(normal, tan_xyz, tan_w, flipped, &t_ortho, &bitan);
	Vec3f world_n = kmath::vec3f_safe_norm(t_ortho * tn.x + bitan * tn.y + normal * tn.z);
	if (world_n.dot(world_n) < 0.5f) return normal;
	return world_n;
}

fn Vec3f sample_world_normal(
	tex::BakedPbrTextures* btex,
	Vec2f uv,
	bool wrap,
	Vec3f normal,
	Vec3f tan_xyz,
	float tan_w,
	bool flipped) @private @inline
{
	if (btex.omit_normal || btex.normal_rgb.len < (sz)btex.width * (sz)btex.height * 3) return normal;
	float sc = btex.direct_normal_scale > 0.0f ? btex.direct_normal_scale : 1.0f;
	return sample_world_normal_from(
		btex.normal_rgb, btex.width, btex.height, uv, wrap, normal, tan_xyz, tan_w, flipped, sc);
}

fn Vec3f sample_btex_orm(tex::BakedPbrTextures* btex, Vec2f uv, bool wrap) @private @inline
{
	if (btex.omit_orm || btex.orm_rgb.len < (sz)btex.width * (sz)btex.height * 3)
	{
		return {
			1.0f,
			math::clamp(btex.direct_roughness, 0.02f, 1.0f),
			math::clamp(btex.direct_metallic, 0.0f, 1.0f),
		};
	}
	return sample_rgb_bilinear(btex.orm_rgb, btex.width, btex.height, uv, wrap);
}

fn Vec3f aces_tonemap(Vec3f x) @private @inline
{
	const float A = 2.51f;
	const float B = 0.03f;
	const float C = 2.43f;
	const float D = 0.59f;
	const float E = 0.14f;
	Vec3f num = x * (x * A + (Vec3f){ B, B, B });
	Vec3f den = x * (x * C + (Vec3f){ D, D, D }) + (Vec3f){ E, E, E };
	Vec3f r = num / den;
	return {
		math::clamp(r.x, 0.0f, 1.0f),
		math::clamp(r.y, 0.0f, 1.0f),
		math::clamp(r.z, 0.0f, 1.0f),
	};
}

fn float sheen_directional_albedo(float cos_theta, float sr) @private @inline
{
	float om = math::clamp(1.0f - cos_theta, 0.0f, 1.0f);
	return math::clamp(0.15f + 0.55f * math::pow(om, 2.0f + sr), 0.0f, 1.0f);
}

fn Vec3f sample_studio_env(Vec3f refl, float roughness) @private @inline
{
	float r_hemi = math::clamp(refl.y * 0.5f + 0.5f, 0.0f, 1.0f);
	Vec3f env = ENV_GND_COL + (ENV_SKY_COL - ENV_GND_COL) * r_hemi;
	// Studio softbox overhead + gentle horizon cyclorama wrap so flat metals and coats read clearly.
	float softbox = math::clamp((refl.y - 0.30f) * 2.5f, 0.0f, 1.0f);
	float horizon = 1.0f - math::min(math::abs(refl.y) * 2.2f, 1.0f);
	float env_sharp = 1.0f - roughness * 0.65f;
	env += (Vec3f){ 0.55f, 0.58f, 0.62f } * (softbox * env_sharp);
	env += (Vec3f){ 0.24f, 0.26f, 0.30f } * (horizon * horizon * env_sharp);
	return env;
}

fn Vec3f refract_dir(Vec3f i_vec, Vec3f n_vec, float eta) @private @inline
{
	float cos_i = math::clamp(n_vec.dot(i_vec), -1.0f, 1.0f);
	float k = 1.0f - eta * eta * (1.0f - cos_i * cos_i);
	if (k < 0.0f) return i_vec;
	Vec3f r = i_vec * eta - n_vec * (eta * cos_i + math::sqrt(k));
	Vec3f rn = kmath::vec3f_safe_norm(r);
	return rn.dot(rn) > 0.5f ? rn : i_vec;
}

fn Vec3f shade_pbr(
	Camera* cam,
	LinearMaterial* mat,
	Vec3f world_pos,
	Vec3f n,
	Vec3f coat_n,
	Vec3f t_ortho,
	Vec3f bitan,
	float ao = 1.0f) @private @inline
{
	if (mat.unlit)
	{
		if (mat.emissive.x > 0.0f || mat.emissive.y > 0.0f || mat.emissive.z > 0.0f)
		{
			Vec3f mapped_unlit = aces_tonemap(mat.albedo + mat.emissive);
			return {
				kmath::linear_to_srgb(mapped_unlit.x),
				kmath::linear_to_srgb(mapped_unlit.y),
				kmath::linear_to_srgb(mapped_unlit.z),
			};
		}
		return mat.albedo_srgb;
	}

	Vec3f v = cam.perspective ? kmath::vec3f_safe_norm(cam.eye - world_pos) : cam.back;
	float n_dot_v = math::clamp(n.dot(v), 1e-4f, 1.0f);
	float k = mat.k_direct;
	float g_v = n_dot_v / (n_dot_v * (1.0f - k) + k);

	float f90_s = mat.f90_dielectric < 1.0f
		? (mat.metallic + mat.f90_dielectric * (1.0f - mat.metallic))
		: 1.0f;
	Vec3f f90 = { f90_s, f90_s, f90_s };

	bool has_aniso = mat.anisotropy > 1e-5f;
	Vec3f t_a = t_ortho;
	Vec3f b_a = bitan;
	float alpha_t = 0.0f;
	float alpha_b = 0.0f;
	float alpha_t2 = 0.0f;
	float alpha_b2 = 0.0f;
	float tv = 0.0f;
	float bv = 0.0f;
	if (has_aniso)
	{
		t_a = kmath::vec3f_safe_norm(t_ortho * mat.aniso_dir.x + bitan * mat.aniso_dir.y);
		if (t_a.dot(t_a) < 0.5f) t_a = t_ortho;
		b_a = kmath::vec3f_safe_norm(n.cross(t_a));
		if (b_a.dot(b_a) < 0.5f) b_a = bitan;
		alpha_b = math::max(mat.roughness * mat.roughness, 0.002f);
		alpha_t = math::max(kmath::lerp_f(alpha_b, 1.0f, mat.anisotropy), 0.002f);
		alpha_t2 = alpha_t * alpha_t;
		alpha_b2 = alpha_b * alpha_b;
		tv = t_a.dot(v);
		bv = b_a.dot(v);
	}

	float trans_w = (mat.metallic < 0.999f) ? math::clamp(mat.transmission, 0.0f, 1.0f) : 0.0f;
	bool has_trans = trans_w > 1e-5f;

	float max_sheen = math::clamp(
		math::max(mat.sheen_color.x, math::max(mat.sheen_color.y, mat.sheen_color.z)),
		0.0f, 1.0f);
	bool has_sheen = max_sheen > 1e-5f;
	float sr = 1.0f;
	float inv_sr = 1.0f;
	float e_v = 0.0f;
	if (has_sheen)
	{
		sr = math::clamp(mat.sheen_roughness, 0.07f, 1.0f);
		inv_sr = 1.0f / sr;
		e_v = sheen_directional_albedo(n_dot_v, sr);
	}

	float coat_w = math::clamp(mat.clearcoat, 0.0f, 1.0f);
	bool has_coat = coat_w > 1e-5f;
	float c_rough = 0.045f;
	float c_alpha2 = 0.0f;
	float c_k = 0.0f;
	float cn_dot_v = 1e-4f;
	float cg_v = 0.0f;
	if (has_coat)
	{
		c_rough = math::clamp(mat.clearcoat_roughness, 0.045f, 1.0f);
		float c_alpha = c_rough * c_rough;
		c_alpha2 = c_alpha * c_alpha;
		float c_r1 = c_rough + 1.0f;
		c_k = (c_r1 * c_r1) * 0.125f;
		cn_dot_v = math::clamp(coat_n.dot(v), 1e-4f, 1.0f);
		cg_v = cn_dot_v / (cn_dot_v * (1.0f - c_k) + c_k);
	}

	Vec3f radiance = mat.emissive;

	foreach (light : cam.lights)
	{
		float n_dot_l = math::min(n.dot(light.dir), 1.0f);
		float cn_dot_l = has_coat ? math::min(coat_n.dot(light.dir), 1.0f) : 0.0f;
		if (n_dot_l <= 0.0f && cn_dot_l <= 0.0f) continue;

		Vec3f h = kmath::vec3f_safe_norm(v + light.dir);
		float v_dot_h = math::clamp(v.dot(h), 0.0f, 1.0f);
		float om = 1.0f - v_dot_h;
		float om2 = om * om;
		float f5 = om2 * om2 * om;

		Vec3f light_contrib = { 0.0f, 0.0f, 0.0f };
		if (n_dot_l > 0.0f)
		{
			float n_dot_h = math::clamp(n.dot(h), 0.0f, 1.0f);
			Vec3f fresnel = mat.f0 + (f90 - mat.f0) * f5;

			Vec3f spec;
			if (has_aniso)
			{
				float th = t_a.dot(h);
				float bh = b_a.dot(h);
				float d_term = (th * th) / alpha_t2 + (bh * bh) / alpha_b2 + n_dot_h * n_dot_h;
				float d = 1.0f / ((float)math::PI * alpha_t * alpha_b * d_term * d_term + 1e-7f);

				float tl = t_a.dot(light.dir);
				float bl = b_a.dot(light.dir);
				float lambda_v = n_dot_l * math::sqrt(alpha_t2 * tv * tv + alpha_b2 * bv * bv + n_dot_v * n_dot_v);
				float lambda_l = n_dot_v * math::sqrt(alpha_t2 * tl * tl + alpha_b2 * bl * bl + n_dot_l * n_dot_l);
				float vis = 0.5f / math::max(lambda_v + lambda_l, 1e-5f);
				spec = fresnel * (d * vis);
			}
			else
			{
				float denom = n_dot_h * n_dot_h * (mat.alpha2 - 1.0f) + 1.0f;
				float d = mat.alpha2 / ((float)math::PI * denom * denom + 1e-7f);
				float g_l = n_dot_l / (n_dot_l * (1.0f - k) + k);
				float g = g_v * g_l;
				spec = fresnel * (d * g / (4.0f * n_dot_v * n_dot_l + 1e-5f));
			}

			Vec3f k_d = ((Vec3f){ 1.0f, 1.0f, 1.0f } - fresnel) * (1.0f - mat.metallic);
			Vec3f diff = k_d * mat.albedo * (1.0f / (float)math::PI);
			if (has_trans) diff = diff * (1.0f - trans_w);

			Vec3f base_brdf = diff + spec;
			if (has_sheen)
			{
				float sin2h = math::max(1.0f - n_dot_h * n_dot_h, 1e-5f);
				float d_sheen = (2.0f + inv_sr) * math::pow(sin2h, inv_sr * 0.5f) / (2.0f * (float)math::PI);
				float v_sheen = 1.0f / (4.0f * (n_dot_l + n_dot_v - n_dot_l * n_dot_v) + 1e-5f);
				Vec3f sheen_brdf = mat.sheen_color * (d_sheen * v_sheen);
				float e_l = sheen_directional_albedo(n_dot_l, sr);
				float sheen_scale = math::clamp(1.0f - max_sheen * math::max(e_v, e_l), 0.0f, 1.0f);
				base_brdf = base_brdf * sheen_scale + sheen_brdf;
			}

			light_contrib = base_brdf * light.radiance * n_dot_l;
		}

		if (has_coat)
		{
			float fc = 0.04f + 0.96f * f5;
			light_contrib = light_contrib * (1.0f - coat_w * fc);
			if (cn_dot_l > 0.0f)
			{
				float cn_dot_h = math::clamp(coat_n.dot(h), 0.0f, 1.0f);
				float c_denom = cn_dot_h * cn_dot_h * (c_alpha2 - 1.0f) + 1.0f;
				float d_c = c_alpha2 / ((float)math::PI * c_denom * c_denom + 1e-7f);
				float cg_l = cn_dot_l / (cn_dot_l * (1.0f - c_k) + c_k);
				float g_c = cg_v * cg_l;
				float coat_spec = fc * d_c * g_c / (4.0f * cn_dot_v * cn_dot_l + 1e-5f);
				light_contrib += light.radiance * (coat_w * coat_spec * cn_dot_l);
			}
		}

		radiance += light_contrib;
	}

	// Studio hemisphere softbox diffuse + analytic specular reflection so metals catch highlights.
	float hemi = math::clamp(n.y * 0.5f + 0.5f, 0.0f, 1.0f);
	Vec3f amb_diff = (ENV_GND_COL + (ENV_SKY_COL - ENV_GND_COL) * hemi) * mat.diffuse_color;
	if (has_trans) amb_diff = amb_diff * (1.0f - trans_w);

	Vec3f refl = n * (2.0f * n.dot(v)) - v;
	Vec3f env = sample_studio_env(refl, mat.roughness);

	float nv_om = 1.0f - n_dot_v;
	float nv2 = nv_om * nv_om;
	float nv5 = nv2 * nv2 * nv_om;
	float max_r = (1.0f - mat.roughness) * f90_s;
	Vec3f max_f = {
		math::max(max_r, mat.f0.x),
		math::max(max_r, mat.f0.y),
		math::max(max_r, mat.f0.z),
	};
	Vec3f amb_fresnel = mat.f0 + (max_f - mat.f0) * nv5;
	Vec3f amb_spec = env * amb_fresnel * (1.0f - mat.roughness * 0.45f);

	float ao_clamped = math::clamp(ao, 0.0f, 1.0f);
	Vec3f amb_total = (amb_diff + amb_spec) * ao_clamped;

	if (has_trans)
	{
		Vec3f vol_atten = { 1.0f, 1.0f, 1.0f };
		if (mat.thickness > 1e-5f && mat.attenuation_distance > 1e-5f)
		{
			float ratio = math::min(mat.thickness / mat.attenuation_distance, 32.0f);
			vol_atten = {
				math::pow(math::clamp(mat.attenuation_color.x, 1e-4f, 1.0f), ratio),
				math::pow(math::clamp(mat.attenuation_color.y, 1e-4f, 1.0f), ratio),
				math::pow(math::clamp(mat.attenuation_color.z, 1e-4f, 1.0f), ratio),
			};
		}

		Vec3f i_vec = -v;
		float ior_base = math::max(mat.ior, 1.0f);
		const Vec3f TRANS_BACKDROP = { 0.16f, 0.18f, 0.22f };
		Vec3f trans_env;
		if (mat.dispersion > 1e-5f)
		{
			float delta = math::min(mat.dispersion * (ior_base - 1.0f) * 0.08f, 0.25f);
			float ior_r = math::max(1.01f, ior_base - delta);
			float ior_g = ior_base;
			float ior_b = ior_base + delta;
			Vec3f rr = refract_dir(i_vec, n, 1.0f / ior_r);
			Vec3f rg = refract_dir(i_vec, n, 1.0f / ior_g);
			Vec3f rb = refract_dir(i_vec, n, 1.0f / ior_b);
			Vec3f er = sample_studio_env(rr, mat.roughness) + TRANS_BACKDROP;
			Vec3f eg = sample_studio_env(rg, mat.roughness) + TRANS_BACKDROP;
			Vec3f eb = sample_studio_env(rb, mat.roughness) + TRANS_BACKDROP;
			trans_env = { er.x, eg.y, eb.z };
		}
		else
		{
			Vec3f refr = refract_dir(i_vec, n, 1.0f / ior_base);
			trans_env = sample_studio_env(refr, mat.roughness) + TRANS_BACKDROP;
		}

		Vec3f trans_col = trans_env * mat.albedo * vol_atten * ((Vec3f){ 1.0f, 1.0f, 1.0f } - amb_fresnel)
			* (1.0f - mat.metallic) * trans_w;
		amb_total += trans_col;
	}

	if (has_sheen)
	{
		float amb_sheen_scale = math::clamp(1.0f - max_sheen * e_v, 0.0f, 1.0f);
		Vec3f amb_sheen = mat.sheen_color * (math::pow(nv_om, 2.2f + sr) * (0.35f + 0.45f * hemi) * ao_clamped);
		amb_total = amb_total * amb_sheen_scale + amb_sheen;
	}

	if (has_coat)
	{
		Vec3f c_refl = coat_n * (2.0f * coat_n.dot(v)) - v;
		Vec3f c_env = sample_studio_env(c_refl, c_rough);
		float cnv_om = 1.0f - cn_dot_v;
		float cnv2 = cnv_om * cnv_om;
		float cnv5 = cnv2 * cnv2 * cnv_om;
		float fc_amb = 0.04f + (math::max(1.0f - c_rough, 0.04f) - 0.04f) * cnv5;
		amb_total = amb_total * (1.0f - coat_w * fc_amb) + c_env * (coat_w * fc_amb * ao_clamped);
	}

	radiance += amb_total;

	Vec3f mapped = aces_tonemap(radiance);
	return {
		kmath::linear_to_srgb(mapped.x),
		kmath::linear_to_srgb(mapped.y),
		kmath::linear_to_srgb(mapped.z),
	};
}

fn LinearMaterial make_clay_material(bool double_sided) @private @inline
{
	// Warm terracotta-grey sculptor's clay in display sRGB, ignoring flat mesh base_color.
	const Vec3f CLAY_SRGB = { 0.62f, 0.58f, 0.54f };
	Vec3f albedo = {
		kmath::srgb_to_linear(CLAY_SRGB.x),
		kmath::srgb_to_linear(CLAY_SRGB.y),
		kmath::srgb_to_linear(CLAY_SRGB.z),
	};
	const float ROUGH = 0.42f;
	float alpha = ROUGH * ROUGH;
	float r1 = ROUGH + 1.0f;
	const float F0 = 0.04f;
	return {
		.albedo = albedo,
		.albedo_srgb = CLAY_SRGB,
		.f0 = { F0, F0, F0 },
		.diffuse_color = albedo,
		.emissive = { 0.0f, 0.0f, 0.0f },
		.sheen_color = { 0.20f, 0.19f, 0.17f },
		.sheen_roughness = 0.48f,
		.ior = 1.5f,
		.specular_factor = 1.0f,
		.specular_color = { 1.0f, 1.0f, 1.0f },
		.f90_dielectric = 1.0f,
		.metallic = 0.0f,
		.roughness = ROUGH,
		.raw_roughness = ROUGH,
		.alpha2 = alpha * alpha,
		.k_direct = (r1 * r1) * 0.125f,
		.alpha = 1.0f,
		.double_sided = double_sided,
		.unlit = false,
	};
}

struct SampledBakedMaterial @private
{
	LinearMaterial mat;
	Vec3f world_n;
	Vec3f coat_n;
	float ao;
}

fn LinearMaterial tint_linear_material(LinearMaterial* base, Vec4f tint) @private @inline
{
	LinearMaterial m = *base;
	m.albedo = {
		base.albedo.x * tint.x,
		base.albedo.y * tint.y,
		base.albedo.z * tint.z,
	};
	m.albedo_srgb = {
		kmath::linear_to_srgb(m.albedo.x),
		kmath::linear_to_srgb(m.albedo.y),
		kmath::linear_to_srgb(m.albedo.z),
	};
	m.diffuse_color = m.albedo * (1.0f - m.metallic);
	if (m.metallic > 1e-5f)
	{
		float f0_d = ior_to_f0(m.ior);
		Vec3f dielectric_f0 = {
			math::min(f0_d * m.specular_color.x, 1.0f) * m.specular_factor,
			math::min(f0_d * m.specular_color.y, 1.0f) * m.specular_factor,
			math::min(f0_d * m.specular_color.z, 1.0f) * m.specular_factor,
		};
		m.f0 = dielectric_f0 * (1.0f - m.metallic) + m.albedo * m.metallic;
	}
	m.alpha = math::clamp(base.alpha * tint.w, 0.0f, 1.0f);
	return m;
}

fn SampledBakedMaterial sample_baked_pbr_material(
	LinearMaterial* base_mat,
	tex::BakedPbrTextures* btex,
	SampledMatAnim* ma,
	Vec2f tuv,
	bool wrap,
	Vec3f normal,
	Vec3f tan_xyz,
	float tan_w,
	bool flipped,
	Vec4f tint = { 1.0f, 1.0f, 1.0f, 1.0f }) @private @inline
{
	Vec4f alb_srgb = sample_rgba_bilinear(btex.albedo_rgba, btex.width, btex.height, tuv, wrap);
	Vec3f orm = sample_btex_orm(btex, tuv, wrap);
	Vec3f world_n = sample_world_normal(btex, tuv, wrap, normal, tan_xyz, tan_w, flipped);

	Vec3f base_tint_srgb = { 1.0f, 1.0f, 1.0f };
	bool has_tint = false;
	float factor_alpha = 1.0f;
	if (ma != null && ma.has_base_color)
	{
		has_tint = true;
		base_tint_srgb = {
			math::clamp(ma.base_color.x, 0.0f, 1.0f),
			math::clamp(ma.base_color.y, 0.0f, 1.0f),
			math::clamp(ma.base_color.z, 0.0f, 1.0f),
		};
		factor_alpha = math::clamp(ma.base_color.w, 0.0f, 1.0f);
	}
	else
	{
		if (btex.has_base_color_tint)
		{
			has_tint = true;
			base_tint_srgb = {
				math::clamp(btex.base_color_tint.x, 0.0f, 1.0f),
				math::clamp(btex.base_color_tint.y, 0.0f, 1.0f),
				math::clamp(btex.base_color_tint.z, 0.0f, 1.0f),
			};
		}
		if (ma != null && ma.has_alpha)
		{
			factor_alpha = math::clamp(ma.alpha, 0.0f, 1.0f);
		}
	}

	Vec3f lin_albedo = {
		kmath::srgb_to_linear(alb_srgb.x),
		kmath::srgb_to_linear(alb_srgb.y),
		kmath::srgb_to_linear(alb_srgb.z),
	};
	Vec3f px_albedo_srgb = { alb_srgb.x, alb_srgb.y, alb_srgb.z };
	bool has_inst_rgb_tint = tint.x != 1.0f || tint.y != 1.0f || tint.z != 1.0f;
	if (has_tint || has_inst_rgb_tint)
	{
		if (has_tint)
		{
			lin_albedo.x *= kmath::srgb_to_linear(base_tint_srgb.x);
			lin_albedo.y *= kmath::srgb_to_linear(base_tint_srgb.y);
			lin_albedo.z *= kmath::srgb_to_linear(base_tint_srgb.z);
		}
		if (has_inst_rgb_tint)
		{
			lin_albedo.x *= tint.x;
			lin_albedo.y *= tint.y;
			lin_albedo.z *= tint.z;
		}
		px_albedo_srgb = {
			kmath::linear_to_srgb(lin_albedo.x),
			kmath::linear_to_srgb(lin_albedo.y),
			kmath::linear_to_srgb(lin_albedo.z),
		};
	}
	float px_alpha = math::clamp(alb_srgb.w * factor_alpha * tint.w, 0.0f, 1.0f);
	float rough = math::clamp(orm.y, 0.045f, 1.0f);
	float metal = math::clamp(orm.z, 0.0f, 1.0f);
	float alpha = rough * rough;
	float r1 = rough + 1.0f;

	Vec3f emissive = { 0.0f, 0.0f, 0.0f };
	if (btex.has_emissive && btex.emissive_rgb.len >= (sz)btex.width * (sz)btex.height * 3)
	{
		Vec3f e_srgb = sample_rgb_bilinear(btex.emissive_rgb, btex.width, btex.height, tuv, wrap);
		float e_str = (ma != null && ma.has_emissive_strength)
			? math::max(ma.emissive_strength, 0.0f)
			: (btex.emissive_strength > 0.0f ? btex.emissive_strength : 1.0f);
		Vec3f e_lin = {
			kmath::srgb_to_linear(e_srgb.x),
			kmath::srgb_to_linear(e_srgb.y),
			kmath::srgb_to_linear(e_srgb.z),
		};
		if (ma != null && ma.has_emissive_color)
		{
			e_lin.x *= kmath::srgb_to_linear(ma.emissive_color.x);
			e_lin.y *= kmath::srgb_to_linear(ma.emissive_color.y);
			e_lin.z *= kmath::srgb_to_linear(ma.emissive_color.z);
		}
		emissive = e_lin * e_str;
	}
	else if (ma != null && (ma.has_emissive_color || ma.has_emissive_strength))
	{
		emissive = base_mat.emissive;
	}

	Vec3f sheen_col = { 0.0f, 0.0f, 0.0f };
	float sheen_rough = 0.0f;
	if (btex.has_sheen_texture && btex.sheen_rgba.len >= (sz)btex.width * (sz)btex.height * 4)
	{
		Vec4f sh_tex = sample_rgba_bilinear(btex.sheen_rgba, btex.width, btex.height, tuv, wrap);
		sheen_col = {
			kmath::srgb_to_linear(sh_tex.x),
			kmath::srgb_to_linear(sh_tex.y),
			kmath::srgb_to_linear(sh_tex.z),
		};
		sheen_rough = math::clamp(sh_tex.w, 0.0f, 1.0f);
	}
	else if (btex.has_sheen)
	{
		sheen_col = {
			kmath::srgb_to_linear(btex.sheen_color_factor.x),
			kmath::srgb_to_linear(btex.sheen_color_factor.y),
			kmath::srgb_to_linear(btex.sheen_color_factor.z),
		};
		sheen_rough = math::clamp(btex.sheen_roughness_factor, 0.0f, 1.0f);
	}

	float clearcoat = 0.0f;
	float clearcoat_rough = 0.0f;
	if (btex.has_clearcoat_texture && btex.clearcoat_rgb.len >= (sz)btex.width * (sz)btex.height * 3)
	{
		Vec3f cc_tex = sample_rgb_bilinear(btex.clearcoat_rgb, btex.width, btex.height, tuv, wrap);
		clearcoat = math::clamp(cc_tex.x, 0.0f, 1.0f);
		clearcoat_rough = math::clamp(cc_tex.y, 0.0f, 1.0f);
	}
	else if (btex.has_clearcoat)
	{
		clearcoat = math::clamp(btex.clearcoat_factor, 0.0f, 1.0f);
		clearcoat_rough = math::clamp(btex.clearcoat_roughness_factor, 0.0f, 1.0f);
	}

	float aniso = 0.0f;
	Vec2f aniso_dir = { 1.0f, 0.0f };
	if (btex.has_anisotropy_texture && btex.anisotropy_rgb.len >= (sz)btex.width * (sz)btex.height * 3)
	{
		Vec3f a_tex = sample_rgb_bilinear(btex.anisotropy_rgb, btex.width, btex.height, tuv, wrap);
		float dx = a_tex.x * 2.0f - 1.0f;
		float dy = a_tex.y * 2.0f - 1.0f;
		float len_sq = dx * dx + dy * dy;
		if (len_sq > 1e-6f)
		{
			float inv_len = 1.0f / math::sqrt(len_sq);
			aniso_dir = { dx * inv_len, dy * inv_len };
		}
		aniso = math::clamp(a_tex.z, 0.0f, 1.0f);
	}
	else if (btex.has_anisotropy)
	{
		aniso = math::is_finite(btex.anisotropy_strength) ? math::clamp(btex.anisotropy_strength, 0.0f, 1.0f) : 0.0f;
		float rot = math::is_finite(btex.anisotropy_rotation) ? btex.anisotropy_rotation : 0.0f;
		if (rot != 0.0f) aniso_dir = { math::cos(rot), math::sin(rot) };
	}

	float spec_factor = 1.0f;
	Vec3f spec_color = { 1.0f, 1.0f, 1.0f };
	if (btex.has_specular_texture && btex.specular_rgba.len >= (sz)btex.width * (sz)btex.height * 4)
	{
		Vec4f sp_tex = sample_rgba_bilinear(btex.specular_rgba, btex.width, btex.height, tuv, wrap);
		spec_color = {
			kmath::srgb_to_linear(sp_tex.x),
			kmath::srgb_to_linear(sp_tex.y),
			kmath::srgb_to_linear(sp_tex.z),
		};
		spec_factor = math::clamp(sp_tex.w, 0.0f, 1.0f);
	}
	else if (btex.has_specular)
	{
		spec_factor = math::is_finite(btex.specular_factor) ? math::clamp(btex.specular_factor, 0.0f, 1.0f) : 1.0f;
		spec_color = {
			kmath::srgb_to_linear(btex.specular_color_factor.x),
			kmath::srgb_to_linear(btex.specular_color_factor.y),
			kmath::srgb_to_linear(btex.specular_color_factor.z),
		};
	}

	float transmission = 0.0f;
	float thickness = 0.0f;
	bool has_tv_buf = btex.transmission_volume_rgb.len >= (sz)btex.width * (sz)btex.height * 3;
	Vec3f tv_tex = { 0.0f, 0.0f, 0.0f };
	if (has_tv_buf && (btex.has_transmission_texture || btex.has_thickness_texture))
	{
		tv_tex = sample_rgb_bilinear(btex.transmission_volume_rgb, btex.width, btex.height, tuv, wrap);
	}
	if (btex.has_transmission_texture && has_tv_buf)
	{
		transmission = math::clamp(tv_tex.x, 0.0f, 1.0f);
	}
	else if (btex.has_transmission)
	{
		transmission = math::is_finite(btex.transmission_factor) ? math::clamp(btex.transmission_factor, 0.0f, 1.0f) : 0.0f;
	}
	if (btex.has_thickness_texture && has_tv_buf)
	{
		float tf = (math::is_finite(btex.thickness_factor) && btex.thickness_factor > 0.0f) ? btex.thickness_factor : 0.0f;
		thickness = math::clamp(tv_tex.y, 0.0f, 1.0f) * tf;
	}
	else if (btex.has_volume)
	{
		thickness = (math::is_finite(btex.thickness_factor) && btex.thickness_factor > 0.0f) ? btex.thickness_factor : 0.0f;
	}

	float atten_dist = (btex.has_volume && math::is_finite(btex.attenuation_distance) && btex.attenuation_distance > 0.0f)
		? btex.attenuation_distance : 0.0f;
	Vec3f atten_color = { 1.0f, 1.0f, 1.0f };
	if (btex.has_volume)
	{
		atten_color = {
			kmath::srgb_to_linear(btex.attenuation_color.x),
			kmath::srgb_to_linear(btex.attenuation_color.y),
			kmath::srgb_to_linear(btex.attenuation_color.z),
		};
	}
	float dispersion = (math::is_finite(btex.dispersion) && btex.dispersion > 0.0f) ? btex.dispersion : 0.0f;

	float ior = btex.has_ior ? btex.ior : 1.5f;
	if (!math::is_finite(ior) || ior < 1.0f) ior = 1.5f;
	float f0_d = ior_to_f0(ior);
	Vec3f dielectric_f0 = {
		math::min(f0_d * spec_color.x, 1.0f) * spec_factor,
		math::min(f0_d * spec_color.y, 1.0f) * spec_factor,
		math::min(f0_d * spec_color.z, 1.0f) * spec_factor,
	};

	// Per KHR_materials_clearcoat, unmapped clearcoat uses the smooth geometric normal, not base bump.
	Vec3f coat_n = (btex.has_clearcoat_normal && btex.clearcoat_normal_rgb.len >= (sz)btex.width * (sz)btex.height * 3)
		? sample_world_normal_from(btex.clearcoat_normal_rgb, btex.width, btex.height, tuv, wrap, normal, tan_xyz, tan_w, flipped)
		: normal;

	return {
		.mat = {
			.albedo = lin_albedo,
			.albedo_srgb = px_albedo_srgb,
			.f0 = dielectric_f0 * (1.0f - metal) + lin_albedo * metal,
			.diffuse_color = lin_albedo * (1.0f - metal),
			.emissive = emissive,
			.sheen_color = sheen_col,
			.sheen_roughness = sheen_rough,
			.clearcoat = clearcoat,
			.clearcoat_roughness = clearcoat_rough,
			.ior = ior,
			.specular_factor = spec_factor,
			.specular_color = spec_color,
			.f90_dielectric = spec_factor,
			.anisotropy = aniso,
			.aniso_dir = aniso_dir,
			.transmission = transmission,
			.thickness = thickness,
			.attenuation_distance = atten_dist,
			.attenuation_color = atten_color,
			.dispersion = dispersion,
			.metallic = metal,
			.roughness = rough,
			.raw_roughness = orm.y,
			.alpha2 = alpha * alpha,
			.k_direct = (r1 * r1) * 0.125f,
			.alpha = px_alpha,
			.double_sided = base_mat.double_sided || btex.double_sided,
			.unlit = btex.unlit,
		},
		.world_n = world_n,
		.coat_n = coat_n,
		.ao = orm.x,
	};
}

fn Vec3f shade_fragment(
	Camera* cam,
	LinearMaterial* mat,
	tex::BakedPbrTextures* btex,
	PreviewChannel channel,
	Vec3f world_pos,
	Vec3f normal,
	Vec2f uv,
	Vec3f tan_xyz,
	float tan_w,
	bool flipped,
	SampledMatAnim* ma = null,
	float* out_alpha = null,
	Vec3f* out_emissive = null,
	Vec4f tint = { 1.0f, 1.0f, 1.0f, 1.0f }) @private @inline
{
	Vec2f tuv = btex != null ? apply_tex_uv_transform(uv, btex, ma) : uv;
	bool wrap = tex_uses_repeat_wrap(btex, ma);

	if (channel != SHADED)
	{
		if (out_emissive != null) *out_emissive = { 0.0f, 0.0f, 0.0f };
		if (out_alpha != null)
		{
			if (btex != null)
			{
				float tex_a = sample_rgba_bilinear(btex.albedo_rgba, btex.width, btex.height, tuv, wrap).w;
				float factor_a = 1.0f;
				if (ma != null && ma.has_base_color)
				{
					factor_a = math::clamp(ma.base_color.w, 0.0f, 1.0f);
				}
				else if (ma != null && ma.has_alpha)
				{
					factor_a = math::clamp(ma.alpha, 0.0f, 1.0f);
				}
				*out_alpha = math::clamp(tex_a * factor_a * tint.w, 0.0f, 1.0f);
			}
			else
			{
				*out_alpha = mat.alpha;
			}
		}
	}

	switch (channel)
	{
		case CLAY:
			Vec3f clay_n = btex != null
				? sample_world_normal(btex, tuv, wrap, normal, tan_xyz, tan_w, flipped)
				: normal;
			float clay_ao = btex != null ? sample_btex_orm(btex, tuv, wrap).x : 1.0f;
			LinearMaterial clay_mat = make_clay_material(mat.double_sided || (btex != null && btex.double_sided));
			Vec3f ct_ortho;
			Vec3f c_bitan;
			build_tangent_frame(clay_n, tan_xyz, tan_w, flipped, &ct_ortho, &c_bitan);
			return shade_pbr(cam, &clay_mat, world_pos, clay_n, clay_n, ct_ortho, c_bitan, clay_ao);

		case SHADED:
			if (btex == null)
			{
				if (out_alpha != null) *out_alpha = mat.alpha;
				if (out_emissive != null) *out_emissive = mat.emissive;
				Vec3f t_ortho;
				Vec3f bitan;
				build_tangent_frame(normal, tan_xyz, tan_w, flipped, &t_ortho, &bitan);
				return shade_pbr(cam, mat, world_pos, normal, normal, t_ortho, bitan, 1.0f);
			}

			SampledBakedMaterial sampled = sample_baked_pbr_material(
				mat, btex, ma, tuv, wrap, normal, tan_xyz, tan_w, flipped, tint);
			if (out_alpha != null) *out_alpha = sampled.mat.alpha;
			if (out_emissive != null) *out_emissive = sampled.mat.emissive;

			Vec3f t_ortho;
			Vec3f bitan;
			build_tangent_frame(sampled.world_n, tan_xyz, tan_w, flipped, &t_ortho, &bitan);
			return shade_pbr(cam, &sampled.mat, world_pos, sampled.world_n, sampled.coat_n, t_ortho, bitan, sampled.ao);

		case ALBEDO:
			if (btex != null)
			{
				Vec4f a = sample_rgba_bilinear(btex.albedo_rgba, btex.width, btex.height, tuv, wrap);
				float lr = kmath::srgb_to_linear(a.x);
				float lg = kmath::srgb_to_linear(a.y);
				float lb = kmath::srgb_to_linear(a.z);
				bool any_tint = false;
				if (ma != null && ma.has_base_color)
				{
					lr *= kmath::srgb_to_linear(ma.base_color.x);
					lg *= kmath::srgb_to_linear(ma.base_color.y);
					lb *= kmath::srgb_to_linear(ma.base_color.z);
					any_tint = true;
				}
				else if (btex.has_base_color_tint)
				{
					lr *= kmath::srgb_to_linear(btex.base_color_tint.x);
					lg *= kmath::srgb_to_linear(btex.base_color_tint.y);
					lb *= kmath::srgb_to_linear(btex.base_color_tint.z);
					any_tint = true;
				}
				if (tint.x != 1.0f || tint.y != 1.0f || tint.z != 1.0f)
				{
					lr *= tint.x;
					lg *= tint.y;
					lb *= tint.z;
					any_tint = true;
				}
				if (any_tint)
				{
					return { kmath::linear_to_srgb(lr), kmath::linear_to_srgb(lg), kmath::linear_to_srgb(lb) };
				}
				return { a.x, a.y, a.z };
			}
			return mat.albedo_srgb;

		case NORMAL:
			Vec3f n_vis = btex != null
				? sample_world_normal(btex, tuv, wrap, normal, tan_xyz, tan_w, flipped)
				: normal;
			return {
				math::clamp(n_vis.x * 0.5f + 0.5f, 0.0f, 1.0f),
				math::clamp(n_vis.y * 0.5f + 0.5f, 0.0f, 1.0f),
				math::clamp(n_vis.z * 0.5f + 0.5f, 0.0f, 1.0f),
			};

		case ROUGHNESS:
			float r = btex != null
				? sample_btex_orm(btex, tuv, wrap).y
				: mat.raw_roughness;
			return { r, r, r };

		case METALLIC:
			float m = btex != null
				? sample_btex_orm(btex, tuv, wrap).z
				: mat.metallic;
			return { m, m, m };

		case AO:
			float ao = btex != null
				? sample_btex_orm(btex, tuv, wrap).x
				: 1.0f;
			return { ao, ao, ao };

		case UV:
			float su = resolve_uv_coord(tuv.x);
			float sv = resolve_uv_coord(tuv.y);
			int cx = (int)math::floor(tuv.x * 16.0f);
			int cy = (int)math::floor(tuv.y * 16.0f);
			float checker = ((cx + cy) & 1) != 0 ? 0.35f : 1.0f;
			return { su * checker, sv * checker, 0.25f * checker };

		case SHEEN:
			if (btex != null)
			{
				if (btex.has_sheen_texture && btex.sheen_rgba.len >= (sz)btex.width * (sz)btex.height * 4)
				{
					Vec4f sh = sample_rgba_bilinear(btex.sheen_rgba, btex.width, btex.height, tuv, wrap);
					return { sh.x, sh.y, sh.z };
				}
				if (btex.has_sheen)
				{
					return {
						math::clamp(btex.sheen_color_factor.x, 0.0f, 1.0f),
						math::clamp(btex.sheen_color_factor.y, 0.0f, 1.0f),
						math::clamp(btex.sheen_color_factor.z, 0.0f, 1.0f),
					};
				}
				return { 0.0f, 0.0f, 0.0f };
			}
			return {
				kmath::linear_to_srgb(mat.sheen_color.x),
				kmath::linear_to_srgb(mat.sheen_color.y),
				kmath::linear_to_srgb(mat.sheen_color.z),
			};

		case CLEARCOAT:
			float cc = 0.0f;
			if (btex != null)
			{
				if (btex.has_clearcoat_texture && btex.clearcoat_rgb.len >= (sz)btex.width * (sz)btex.height * 3)
				{
					cc = sample_rgb_bilinear(btex.clearcoat_rgb, btex.width, btex.height, tuv, wrap).x;
				}
				else if (btex.has_clearcoat)
				{
					cc = math::clamp(btex.clearcoat_factor, 0.0f, 1.0f);
				}
			}
			else
			{
				cc = mat.clearcoat;
			}
			return { cc, cc, cc };

		case ANISOTROPY:
			if (btex != null)
			{
				if (btex.has_anisotropy_texture && btex.anisotropy_rgb.len >= (sz)btex.width * (sz)btex.height * 3)
				{
					return sample_rgb_bilinear(btex.anisotropy_rgb, btex.width, btex.height, tuv, wrap);
				}
				if (btex.has_anisotropy)
				{
					float rot = math::is_finite(btex.anisotropy_rotation) ? btex.anisotropy_rotation : 0.0f;
					float dx = rot != 0.0f ? math::cos(rot) : 1.0f;
					float dy = rot != 0.0f ? math::sin(rot) : 0.0f;
					float s = math::is_finite(btex.anisotropy_strength) ? math::clamp(btex.anisotropy_strength, 0.0f, 1.0f) : 0.0f;
					return { dx * 0.5f + 0.5f, dy * 0.5f + 0.5f, s };
				}
				return { 1.0f, 0.5f, 0.0f };
			}
			return {
				math::clamp(mat.aniso_dir.x * 0.5f + 0.5f, 0.0f, 1.0f),
				math::clamp(mat.aniso_dir.y * 0.5f + 0.5f, 0.0f, 1.0f),
				math::clamp(mat.anisotropy, 0.0f, 1.0f),
			};

		case SPECULAR:
			if (btex != null)
			{
				if (btex.has_specular_texture && btex.specular_rgba.len >= (sz)btex.width * (sz)btex.height * 4)
				{
					Vec4f sp = sample_rgba_bilinear(btex.specular_rgba, btex.width, btex.height, tuv, wrap);
					return (Vec3f){ sp.x, sp.y, sp.z } * sp.w;
				}
				if (btex.has_specular)
				{
					float sf = math::is_finite(btex.specular_factor) ? math::clamp(btex.specular_factor, 0.0f, 1.0f) : 1.0f;
					return (Vec3f){
						math::clamp(btex.specular_color_factor.x, 0.0f, 1.0f),
						math::clamp(btex.specular_color_factor.y, 0.0f, 1.0f),
						math::clamp(btex.specular_color_factor.z, 0.0f, 1.0f),
					} * sf;
				}
				return { 1.0f, 1.0f, 1.0f };
			}
			return (Vec3f){
				kmath::linear_to_srgb(mat.specular_color.x),
				kmath::linear_to_srgb(mat.specular_color.y),
				kmath::linear_to_srgb(mat.specular_color.z),
			} * mat.specular_factor;

		case TRANSMISSION:
			float tr = 0.0f;
			if (btex != null)
			{
				if (btex.has_transmission_texture && btex.transmission_volume_rgb.len >= (sz)btex.width * (sz)btex.height * 3)
				{
					tr = sample_rgb_bilinear(btex.transmission_volume_rgb, btex.width, btex.height, tuv, wrap).x;
				}
				else if (btex.has_transmission)
				{
					tr = math::is_finite(btex.transmission_factor) ? math::clamp(btex.transmission_factor, 0.0f, 1.0f) : 0.0f;
				}
			}
			else
			{
				tr = mat.transmission;
			}
			return { tr, tr, tr };

		case THICKNESS:
			float th = 0.0f;
			if (btex != null)
			{
				if (btex.has_thickness_texture && btex.transmission_volume_rgb.len >= (sz)btex.width * (sz)btex.height * 3)
				{
					th = sample_rgb_bilinear(btex.transmission_volume_rgb, btex.width, btex.height, tuv, wrap).y;
				}
				else if (btex.has_volume)
				{
					th = math::is_finite(btex.thickness_factor) ? math::clamp(btex.thickness_factor, 0.0f, 1.0f) : 0.0f;
				}
			}
			else
			{
				th = math::clamp(mat.thickness, 0.0f, 1.0f);
			}
			return { th, th, th };

		case WEIGHTS:
			Vec3f key_dir = kmath::vec3f_safe_norm({ 0.42f, 0.78f, 0.46f });
			float lit = 0.38f + 0.62f * math::max(normal.dot(key_dir), 0.0f);
			return {
				math::clamp(tint.x * lit, 0.0f, 1.0f),
				math::clamp(tint.y * lit, 0.0f, 1.0f),
				math::clamp(tint.z * lit, 0.0f, 1.0f),
			};

		case VCOLOR:
			Vec3f key_dir = kmath::vec3f_safe_norm({ 0.42f, 0.78f, 0.46f });
			float lit = 0.45f + 0.55f * math::max(normal.dot(key_dir), 0.0f);
			return {
				math::clamp(tint.x * lit, 0.0f, 1.0f),
				math::clamp(tint.y * lit, 0.0f, 1.0f),
				math::clamp(tint.z * lit, 0.0f, 1.0f),
			};
	}
}

fn void fill_viewport_gradient(Framebuffer* fb, Viewport vp) @private
{
	float inv_h = vp.h > 1 ? 1.0f / (float)(vp.h - 1) : 0.0f;
	for (uint dy = 0; dy < vp.h; dy++)
	{
		float t = (float)dy * inv_h;
		Vec3f row_col = BG_TOP_SRGB + (BG_BOT_SRGB - BG_TOP_SRGB) * t;
		sz row_off = (sz)(vp.y + dy) * (sz)fb.width + (sz)vp.x;
		for (uint dx = 0; dx < vp.w; dx++)
		{
			sz idx = row_off + (sz)dx;
			fb.colors[idx] = row_col;
			fb.depths[idx] = DEPTH_BG;
			fb.part_ids[idx] = -1;
		}
	}
}

struct TransTri @private
{
	ProjectedVert v0;
	ProjectedVert v1;
	ProjectedVert v2;
	LinearMaterial* mat;
	tex::BakedPbrTextures* btex;
	SampledMatAnim* ma;
	float sort_z;
	sz tri_idx;
}

fn int cmp_trans_tri_back_to_front(TransTri a, TransTri b) @private
{
	if (a.sort_z > b.sort_z) return -1;
	if (a.sort_z < b.sort_z) return 1;
	if (a.tri_idx < b.tri_idx) return -1;
	if (a.tri_idx > b.tri_idx) return 1;
	return 0;
}

fn Vec3f blend_transparent_pixel(Vec3f src_rgb, Vec3f dst_rgb, float src_alpha, Vec3f src_emissive) @private @inline
{
	Vec3f out_col = src_rgb * src_alpha + dst_rgb * (1.0f - src_alpha);
	if (src_emissive.x > 0.0f || src_emissive.y > 0.0f || src_emissive.z > 0.0f)
	{
		Vec3f em_full_m = aces_tonemap(src_emissive);
		Vec3f em_part_m = aces_tonemap(src_emissive * src_alpha);
		Vec3f em_full_srgb = {
			kmath::linear_to_srgb(em_full_m.x),
			kmath::linear_to_srgb(em_full_m.y),
			kmath::linear_to_srgb(em_full_m.z),
		};
		Vec3f em_part_srgb = {
			kmath::linear_to_srgb(em_part_m.x),
			kmath::linear_to_srgb(em_part_m.y),
			kmath::linear_to_srgb(em_part_m.z),
		};
		Vec3f glow_boost = {
			math::max(em_part_srgb.x - em_full_srgb.x * src_alpha, 0.0f),
			math::max(em_part_srgb.y - em_full_srgb.y * src_alpha, 0.0f),
			math::max(em_part_srgb.z - em_full_srgb.z * src_alpha, 0.0f),
		};
		out_col = {
			math::clamp(out_col.x + glow_boost.x, 0.0f, 1.0f),
			math::clamp(out_col.y + glow_boost.y, 0.0f, 1.0f),
			math::clamp(out_col.z + glow_boost.z, 0.0f, 1.0f),
		};
	}
	return out_col;
}

fn void rasterize_triangle_impl(
	Framebuffer* fb,
	Viewport vp,
	Camera* cam,
	LinearMaterial* mat,
	tex::BakedPbrTextures* btex,
	SampledMatAnim* ma,
	PreviewChannel channel,
	ProjectedVert v0,
	ProjectedVert v1,
	ProjectedVert v2,
	int part_id,
	Vec4f tint = { 1.0f, 1.0f, 1.0f, 1.0f }) <TRANSPARENT> @private
{
	$if TRANSPARENT:
		(void)part_id;
	$endif
	if (v0.z <= 1e-5 || v1.z <= 1e-5 || v2.z <= 1e-5) return;

	double area = edge_fn(v0.sx, v0.sy, v1.sx, v1.sy, v2.sx, v2.sy);
	if (math::abs(area) < 1e-12) return;

	bool flipped = false;
	if (area < 0.0)
	{
		bool dbl = mat.double_sided || (btex != null && btex.double_sided);
		if (!dbl) return;
		ProjectedVert tmp = v1;
		v1 = v2;
		v2 = tmp;
		area = -area;
		flipped = true;
	}

	double fmin_x = math::min(v0.sx, math::min(v1.sx, v2.sx));
	double fmax_x = math::max(v0.sx, math::max(v1.sx, v2.sx));
	double fmin_y = math::min(v0.sy, math::min(v1.sy, v2.sy));
	double fmax_y = math::max(v0.sy, math::max(v1.sy, v2.sy));
	if (!math::is_finite(fmin_x) || !math::is_finite(fmax_x) || !math::is_finite(fmin_y) || !math::is_finite(fmax_y))
	{
		return;
	}

	int vp_x0 = (int)vp.x;
	int vp_y0 = (int)vp.y;
	int vp_x1 = (int)(vp.x + vp.w) - 1;
	int vp_y1 = (int)(vp.y + vp.h) - 1;

	// Clamp in double before casting to int so far off-screen projected vertices cannot overflow int.
	int min_x = fmin_x <= (double)vp_x0 ? vp_x0 : (fmin_x > (double)vp_x1 ? vp_x1 + 1 : (int)math::floor(fmin_x));
	int max_x = fmax_x >= (double)vp_x1 ? vp_x1 : (fmax_x < (double)vp_x0 ? vp_x0 - 1 : (int)math::ceil(fmax_x));
	int min_y = fmin_y <= (double)vp_y0 ? vp_y0 : (fmin_y > (double)vp_y1 ? vp_y1 + 1 : (int)math::floor(fmin_y));
	int max_y = fmax_y >= (double)vp_y1 ? vp_y1 : (fmax_y < (double)vp_y0 ? vp_y0 - 1 : (int)math::ceil(fmax_y));
	if (min_x > max_x || min_y > max_y) return;

	LinearMaterial tinted_mat_buf;
	LinearMaterial* eff_mat = mat;
	bool has_tint = tint.x != 1.0f || tint.y != 1.0f || tint.z != 1.0f || tint.w != 1.0f;
	bool has_vcolor = v0.color.x != 1.0f || v0.color.y != 1.0f || v0.color.z != 1.0f || v0.color.w != 1.0f
		|| v1.color.x != 1.0f || v1.color.y != 1.0f || v1.color.z != 1.0f || v1.color.w != 1.0f
		|| v2.color.x != 1.0f || v2.color.y != 1.0f || v2.color.z != 1.0f || v2.color.w != 1.0f;
	if (has_tint && btex == null && !has_vcolor)
	{
		tinted_mat_buf = tint_linear_material(mat, tint);
		eff_mat = &tinted_mat_buf;
	}

	// Geometric fallback normal in case a mesh supplied degenerate zero normals.
	Vec3f tri_geo_n = kmath::vec3f_safe_norm((v1.world_pos - v0.world_pos).cross(v2.world_pos - v0.world_pos));
	if (tri_geo_n.dot(tri_geo_n) < 0.5f) tri_geo_n = cam.back;

	Vec3f n0 = flipped ? -v0.normal : v0.normal;
	Vec3f n1 = flipped ? -v1.normal : v1.normal;
	Vec3f n2 = flipped ? -v2.normal : v2.normal;

	double inv_area = 1.0 / area;
	bool need_uv_tan = btex != null || channel == UV || (channel == SHADED && mat.anisotropy > 1e-5f);
	bool tl0 = is_top_left_edge(v1.sx, v1.sy, v2.sx, v2.sy);
	bool tl1 = is_top_left_edge(v2.sx, v2.sy, v0.sx, v0.sy);
	bool tl2 = is_top_left_edge(v0.sx, v0.sy, v1.sx, v1.sy);

	Vec3f t0_raw = { v0.tangent.x, v0.tangent.y, v0.tangent.z };
	Vec3f t1_raw = { v1.tangent.x, v1.tangent.y, v1.tangent.z };
	Vec3f t2_raw = { v2.tangent.x, v2.tangent.y, v2.tangent.z };

	for (int py = min_y; py <= max_y; py++)
	{
		double cy = (double)py + 0.5;
		sz row_off = (sz)py * (sz)fb.width;

		for (int px = min_x; px <= max_x; px++)
		{
			double cx = (double)px + 0.5;
			double e0 = edge_fn_canonical(v1.sx, v1.sy, v2.sx, v2.sy, cx, cy);
			if (e0 < 0.0 || (e0 == 0.0 && !tl0)) continue;
			double e1 = edge_fn_canonical(v2.sx, v2.sy, v0.sx, v0.sy, cx, cy);
			if (e1 < 0.0 || (e1 == 0.0 && !tl1)) continue;
			double e2 = edge_fn_canonical(v0.sx, v0.sy, v1.sx, v1.sy, cx, cy);
			if (e2 < 0.0 || (e2 == 0.0 && !tl2)) continue;

			double w0 = e0 * inv_area;
			double w1 = e1 * inv_area;
			double w2 = e2 * inv_area;

			float depth;
			float pw0;
			float pw1;
			float pw2;

			if (cam.perspective)
			{
				double inv_z = w0 * v0.inv_z + w1 * v1.inv_z + w2 * v2.inv_z;
				if (inv_z <= 1e-12) continue;
				double depth_d = 1.0 / inv_z;
				depth = (float)depth_d;
				pw0 = (float)(w0 * v0.inv_z * depth_d);
				pw1 = (float)(w1 * v1.inv_z * depth_d);
				pw2 = (float)(w2 * v2.inv_z * depth_d);
			}
			else
			{
				depth = (float)(w0 * v0.z + w1 * v1.z + w2 * v2.z);
				pw0 = (float)w0;
				pw1 = (float)w1;
				pw2 = (float)w2;
			}

			sz idx = row_off + (sz)px;
			if (depth >= fb.depths[idx]) continue;

			Vec3f world_pos = v0.world_pos * pw0 + v1.world_pos * pw1 + v2.world_pos * pw2;
			Vec3f normal = kmath::vec3f_safe_norm(n0 * pw0 + n1 * pw1 + n2 * pw2);
			Vec2f uv = { 0.0f, 0.0f };
			Vec3f tan_xyz = { 1.0f, 0.0f, 0.0f };
			float tan_w = 1.0f;
			if (need_uv_tan)
			{
				uv = v0.uv * pw0 + v1.uv * pw1 + v2.uv * pw2;
				tan_xyz = t0_raw * pw0 + t1_raw * pw1 + t2_raw * pw2;
				tan_w = v0.tangent.w * pw0 + v1.tangent.w * pw1 + v2.tangent.w * pw2;
			}

			if (normal.dot(normal) < 0.5f) normal = tri_geo_n;
			Vec4f px_tint = tint;
			LinearMaterial* px_mat = eff_mat;
			LinearMaterial px_tinted_mat;
			if (has_vcolor)
			{
				Vec4f vc = v0.color * pw0 + v1.color * pw1 + v2.color * pw2;
				px_tint = { tint.x * vc.x, tint.y * vc.y, tint.z * vc.z, tint.w * vc.w };
				if (btex == null)
				{
					px_tinted_mat = tint_linear_material(mat, px_tint);
					px_mat = &px_tinted_mat;
				}
			}
			$if TRANSPARENT:
				float src_alpha = 1.0f;
				Vec3f src_emissive = { 0.0f, 0.0f, 0.0f };
				Vec3f src_rgb = shade_fragment(
					cam, px_mat, btex, channel, world_pos, normal, uv, tan_xyz, tan_w, flipped,
					ma, &src_alpha, &src_emissive, px_tint);
				if (src_alpha > 1e-4f)
				{
					fb.colors[idx] = blend_transparent_pixel(src_rgb, fb.colors[idx], src_alpha, src_emissive);
				}
			$else
				fb.depths[idx] = depth;
				fb.part_ids[idx] = part_id;
				fb.colors[idx] = shade_fragment(
					cam, px_mat, btex, channel, world_pos, normal, uv, tan_xyz, tan_w, flipped,
					ma, null, null, px_tint);
			$endif
		}
	}
}

fn void rasterize_triangle(
	Framebuffer* fb,
	Viewport vp,
	Camera* cam,
	LinearMaterial* mat,
	tex::BakedPbrTextures* btex,
	SampledMatAnim* ma,
	PreviewChannel channel,
	ProjectedVert v0,
	ProjectedVert v1,
	ProjectedVert v2,
	int part_id,
	Vec4f tint = { 1.0f, 1.0f, 1.0f, 1.0f }) @private @inline
{
	rasterize_triangle_impl {false}(fb, vp, cam, mat, btex, ma, channel, v0, v1, v2, part_id, tint);
}

fn void rasterize_triangle_transparent(
	Framebuffer* fb,
	Viewport vp,
	Camera* cam,
	LinearMaterial* mat,
	tex::BakedPbrTextures* btex,
	SampledMatAnim* ma,
	PreviewChannel channel,
	ProjectedVert v0,
	ProjectedVert v1,
	ProjectedVert v2,
	Vec4f tint = { 1.0f, 1.0f, 1.0f, 1.0f }) @private @inline
{
	rasterize_triangle_impl {true}(fb, vp, cam, mat, btex, ma, channel, v0, v1, v2, -1, tint);
}

fn float planar_midpoint_depth(float da, float db, bool perspective) @private @inline
{
	if (!perspective) return 0.5f * (da + db);
	// In perspective projection, 1/z is linear on flat planes, so harmonic mean matches exact planar depth.
	double sum = (double)da + (double)db;
	if (sum <= 1e-12) return 0.5f * (da + db);
	return (float)((2.0 * (double)da * (double)db) / sum);
}

fn void apply_silhouette_pass(Framebuffer* fb, Viewport vp, float depth_scale, bool perspective) @private
{
	float inv_scale = 1.0f / math::max(depth_scale, 1e-4f);
	float bg_thresh = DEPTH_BG * 0.5f;

	for (uint dy = 0; dy < vp.h; dy++)
	{
		uint y = vp.y + dy;
		sz row_off = (sz)y * (sz)fb.width;

		for (uint dx = 0; dx < vp.w; dx++)
		{
			uint x = vp.x + dx;
			sz idx = row_off + (sz)x;
			float d_c = fb.depths[idx];
			if (d_c >= bg_thresh) continue;

			int p_c = fb.part_ids[idx];
			bool near_bg = false;
			bool near_seam = false;

			bool has_l = dx > 0;
			bool has_r = dx + 1 < vp.w;
			bool has_u = dy > 0;
			bool has_d = dy + 1 < vp.h;

			float d_l = has_l ? fb.depths[idx - 1] : DEPTH_BG;
			float d_r = has_r ? fb.depths[idx + 1] : DEPTH_BG;
			float d_u = has_u ? fb.depths[idx - (sz)fb.width] : DEPTH_BG;
			float d_d = has_d ? fb.depths[idx + (sz)fb.width] : DEPTH_BG;

			if (d_l >= bg_thresh || d_r >= bg_thresh || d_u >= bg_thresh || d_d >= bg_thresh)
			{
				near_bg = true;
			}
			if ((has_l && d_l < bg_thresh && fb.part_ids[idx - 1] != p_c)
				|| (has_r && d_r < bg_thresh && fb.part_ids[idx + 1] != p_c)
				|| (has_u && d_u < bg_thresh && fb.part_ids[idx - (sz)fb.width] != p_c)
				|| (has_d && d_d < bg_thresh && fb.part_ids[idx + (sz)fb.width] != p_c))
			{
				near_seam = true;
			}

			// Depth deviation from planar interpolation vanishes on flat tilted planes even at grazing angles.
			float lap = 0.0f;
			if (has_l && has_r && d_l < bg_thresh && d_r < bg_thresh)
			{
				float d_mid = planar_midpoint_depth(d_l, d_r, perspective);
				lap = math::max(lap, math::abs(d_mid - d_c) * 2.0f * inv_scale);
			}
			if (has_u && has_d && d_u < bg_thresh && d_d < bg_thresh)
			{
				float d_mid = planar_midpoint_depth(d_u, d_d, perspective);
				lap = math::max(lap, math::abs(d_mid - d_c) * 2.0f * inv_scale);
			}

			float shade = 1.0f;
			if (near_bg) shade = math::min(shade, 0.72f);
			if (lap > 0.03f)
			{
				float t = math::clamp((lap - 0.03f) / 0.09f, 0.0f, 1.0f);
				shade = math::min(shade, 1.0f - t * 0.30f);
			}
			if (near_seam) shade = math::min(shade, 0.84f);

			if (shade < 1.0f) fb.colors[idx] = fb.colors[idx] * shade;
		}
	}
}

fn void plot_wire_pixel(
	Framebuffer* fb,
	int x,
	int y,
	float z,
	float z_bias,
	bool[] wire_drawn) @private @inline
{
	sz idx = (sz)y * (sz)fb.width + (sz)x;
	if (wire_drawn[idx] || z > fb.depths[idx] + z_bias) return;

	wire_drawn[idx] = true;
	Vec3f dst = fb.colors[idx];
	float lum = dst.x * 0.2126f + dst.y * 0.7152f + dst.z * 0.0722f;
	Vec3f wire_col = lum > 0.55f ? (Vec3f){ 0.12f, 0.15f, 0.20f } : (Vec3f){ 0.84f, 0.92f, 1.00f };
	fb.colors[idx] = dst * 0.45f + wire_col * 0.55f;
}

fn bool clip_line_viewport(double x0, double y0, double x1, double y1, Viewport vp, double* out_t0, double* out_t1) @private
{
	double dx = x1 - x0;
	double dy = y1 - y0;
	double xmin = (double)vp.x;
	double xmax = (double)(vp.x + vp.w);
	double ymin = (double)vp.y;
	double ymax = (double)(vp.y + vp.h);

	double[4] p = { -dx, dx, -dy, dy };
	double[4] q = { x0 - xmin, xmax - x0, y0 - ymin, ymax - y0 };
	double t0 = 0.0;
	double t1 = 1.0;
	for (sz i = 0; i < 4; i++)
	{
		if (p[i] == 0.0)
		{
			if (q[i] < 0.0) return false;
		}
		else
		{
			double r = q[i] / p[i];
			if (p[i] < 0.0)
			{
				if (r > t1) return false;
				if (r > t0) t0 = r;
			}
			else
			{
				if (r < t0) return false;
				if (r < t1) t1 = r;
			}
		}
	}
	*out_t0 = t0;
	*out_t1 = t1;
	return true;
}

fn void draw_wire_edge(
	Framebuffer* fb,
	Viewport vp,
	Camera* cam,
	ProjectedVert a,
	ProjectedVert b,
	float z_bias,
	bool[] wire_drawn) @private
{
	if (!math::is_finite(a.sx) || !math::is_finite(a.sy) || !math::is_finite(b.sx) || !math::is_finite(b.sy))
	{
		return;
	}

	// Clip 2D screen segment to viewport so near-plane-clipped endpoints with large coords remain drawable.
	double t0;
	double t1;
	if (!clip_line_viewport(a.sx, a.sy, b.sx, b.sy, vp, &t0, &t1)) return;
	if (t0 > 0.0 || t1 < 1.0)
	{
		ProjectedVert ca = {
			.sx = a.sx + (b.sx - a.sx) * t0,
			.sy = a.sy + (b.sy - a.sy) * t0,
			.z = a.z + (b.z - a.z) * t0,
			.inv_z = a.inv_z + (b.inv_z - a.inv_z) * t0,
		};
		ProjectedVert cb = {
			.sx = a.sx + (b.sx - a.sx) * t1,
			.sy = a.sy + (b.sy - a.sy) * t1,
			.z = a.z + (b.z - a.z) * t1,
			.inv_z = a.inv_z + (b.inv_z - a.inv_z) * t1,
		};
		if (!math::is_finite(ca.sx) || !math::is_finite(ca.sy) || !math::is_finite(cb.sx) || !math::is_finite(cb.sy))
		{
			return;
		}
		a = ca;
		b = cb;
	}

	int x0 = (int)math::floor(a.sx);
	int y0 = (int)math::floor(a.sy);
	int x1 = (int)math::floor(b.sx);
	int y1 = (int)math::floor(b.sy);

	int dx = math::abs(x1 - x0);
	int dy = math::abs(y1 - y0);
	int steps = math::max(dx, dy);
	if (steps == 0 || steps > (int)(vp.w + vp.h) * 2) return;

	int sx = x0 < x1 ? 1 : -1;
	int sy = y0 < y1 ? 1 : -1;
	int err = dx - dy;

	int vp_x0 = (int)vp.x;
	int vp_y0 = (int)vp.y;
	int vp_x1 = (int)(vp.x + vp.w) - 1;
	int vp_y1 = (int)(vp.y + vp.h) - 1;

	double inv_steps = 1.0 / (double)steps;
	int cur_x = x0;
	int cur_y = y0;

	for (int s = 0; s <= steps; s++)
	{
		if (cur_x >= vp_x0 && cur_x <= vp_x1 && cur_y >= vp_y0 && cur_y <= vp_y1)
		{
			double t = (double)s * inv_steps;
			float z;
			if (cam.perspective)
			{
				double iz = a.inv_z + (b.inv_z - a.inv_z) * t;
				z = iz > 1e-12 ? (float)(1.0 / iz) : DEPTH_BG;
			}
			else
			{
				z = (float)(a.z + (b.z - a.z) * t);
			}
			plot_wire_pixel(fb, cur_x, cur_y, z, z_bias, wire_drawn);
		}

		if (cur_x == x1 && cur_y == y1) break;
		int e2 = err * 2;
		if (e2 > -dy)
		{
			err -= dy;
			cur_x += sx;
		}
		if (e2 < dx)
		{
			err += dx;
			cur_y += sy;
		}
	}
}

fn void apply_clay_cavity_pass(Framebuffer* fb, Viewport vp, float depth_scale, bool perspective) @private
{
	float scale = math::max(depth_scale, 1e-4f);
	float bg_thresh = DEPTH_BG * 0.5f;
	float max_step = scale * 0.04f;
	float norm_den = scale * 0.012f;

	for (uint dy = 1; dy + 1 < vp.h; dy++)
	{
		uint y = vp.y + dy;
		sz row_off = (sz)y * (sz)fb.width;

		for (uint dx = 1; dx + 1 < vp.w; dx++)
		{
			uint x = vp.x + dx;
			sz idx = row_off + (sz)x;
			float d_c = fb.depths[idx];
			if (d_c >= bg_thresh) continue;

			// Scale noise floor with both scene bounds and local depth so >100 m planes do not stipple.
			float noise_eps = math::max(scale * 1e-5f, d_c * 2e-5f);
			float concav = 0.0f;
			int pairs = 0;
			sz[4] offs_a = { idx - 1, idx - (sz)fb.width, idx - (sz)fb.width - 1, idx - (sz)fb.width + 1 };
			sz[4] offs_b = { idx + 1, idx + (sz)fb.width, idx + (sz)fb.width + 1, idx + (sz)fb.width - 1 };

			for (int p = 0; p < 4; p++)
			{
				float da = fb.depths[offs_a[p]];
				float db = fb.depths[offs_b[p]];
				if (da >= bg_thresh || db >= bg_thresh) continue;
				if (math::abs(da - d_c) > max_step || math::abs(db - d_c) > max_step) continue;
				float d_mid = planar_midpoint_depth(da, db, perspective);
				float diff = d_c - d_mid;
				if (diff > noise_eps) concav += diff - noise_eps;
				pairs++;
			}

			if (pairs > 0)
			{
				float cav = math::clamp((concav / (float)pairs) / norm_den, 0.0f, 1.0f);
				float shade = 1.0f - cav * 0.24f;
				fb.colors[idx] = fb.colors[idx] * shade;
			}
		}
	}
}

struct ClipVert @private
{
	Vec3f pos;
	Vec3f normal;
	Vec2f uv;
	Vec4f tangent;
	Vec4f color;
	float z;
}

// Canonical endpoint order (lo.z <= hi.z) guarantees identical near-clipped vertices across shared edges.
fn ClipVert clip_edge_near(ClipVert a, ClipVert b, float near_z) @private @inline
{
	ClipVert lo = a.z <= b.z ? a : b;
	ClipVert hi = a.z <= b.z ? b : a;
	float t = (float)(((double)near_z - (double)lo.z) / ((double)hi.z - (double)lo.z));
	Vec3f n = kmath::vec3f_safe_norm(lo.normal + (hi.normal - lo.normal) * t);
	if (n.dot(n) < 0.5f) n = hi.normal;
	return {
		.pos = lo.pos + (hi.pos - lo.pos) * t,
		.normal = n,
		.uv = lo.uv + (hi.uv - lo.uv) * t,
		.tangent = lo.tangent + (hi.tangent - lo.tangent) * t,
		.color = lo.color + (hi.color - lo.color) * t,
		.z = near_z,
	};
}

fn sz clip_tri_near(ClipVert[3] tri, float near_z, ClipVert[4]* out) @private
{
	ClipVert[4] poly;
	sz count = 0;
	for (sz i = 0; i < 3; i++)
	{
		ClipVert a = tri[i];
		ClipVert b = tri[(i + 1) % 3];
		bool a_in = a.z >= near_z;
		bool b_in = b.z >= near_z;
		if (a_in && b_in)
		{
			poly[count++] = b;
		}
		else if (a_in && !b_in)
		{
			poly[count++] = clip_edge_near(a, b, near_z);
		}
		else if (!a_in && b_in)
		{
			poly[count++] = clip_edge_near(a, b, near_z);
			poly[count++] = b;
		}
	}
	*out = poly;
	return count;
}

fn void emit_trans_tri_if_visible(
	List {TransTri}* out,
	ProjectedVert v0,
	ProjectedVert v1,
	ProjectedVert v2,
	LinearMaterial* mat,
	tex::BakedPbrTextures* btex,
	SampledMatAnim* ma,
	sz tri_idx) @private @inline
{
	double area = edge_fn(v0.sx, v0.sy, v1.sx, v1.sy, v2.sx, v2.sy);
	if (math::abs(area) < 1e-12) return;
	if (area < 0.0)
	{
		bool dbl = mat.double_sided || (btex != null && btex.double_sided);
		if (!dbl) return;
	}
	out.push({
		.v0 = v0,
		.v1 = v1,
		.v2 = v2,
		.mat = mat,
		.btex = btex,
		.ma = ma,
		.sort_z = (float)((v0.z + v1.z + v2.z) * (1.0 / 3.0)),
		.tri_idx = tri_idx,
	});
}

fn void render_viewport(
	Framebuffer* fb,
	Viewport vp,
	PreviewView view,
	PreviewOptions* opts,
	FocusTarget* focus,
	int ring_idx,
	bool allow_orbit,
	bool allow_cam_pos,
	RenderGeometry* geom,
	LinearMaterial[] materials,
	bool[] wire_drawn,
	SampledMatAnim[] mat_anims = {},
	Aabb3d* cam_bounds_override = null,
	RenderGeometry[] cam_geoms_override = {}) @private => @pool()
{
	fill_viewport_gradient(fb, vp);

	Aabb3d cam_bounds = cam_bounds_override != null ? *cam_bounds_override : geom.bounds;
	RenderGeometry[] cam_geoms = cam_geoms_override.len > 0 ? cam_geoms_override : geom[:1];

	Camera cam = build_camera(view, vp, cam_bounds, cam_geoms, opts, focus, ring_idx, allow_orbit, allow_cam_pos);
	PreviewChannel channel = opts.channel;
	float depth_scale = math::max((float)cam_bounds.diagonal(), 1e-4f);
	if (focus != null)
	{
		switch (focus.kind)
		{
			case BOX:
				depth_scale = math::min(depth_scale, math::max((float)focus.box.diagonal(), 1e-3f));
			case SPHERE:
				depth_scale = math::min(depth_scale, math::max(focus.radius * 2.0f, 1e-3f));
			case POINT:
			case NONE:
				break;
		}
	}
	sz tri_count = geom.indices.len() / 3;
	float near_clip_z = cam.perspective ? math::clamp(depth_scale * 1e-4f, 1e-4f, 0.02f) : 1e-4f;

	List {TransTri} trans_tris;
	trans_tris.tinit();

	for (sz t = 0; t < tri_count; t++)
	{
		uint i0 = geom.indices[t * 3 + 0];
		uint i1 = geom.indices[t * 3 + 1];
		uint i2 = geom.indices[t * 3 + 2];

		sz mat_idx = (sz)geom.tri_materials[t];
		if (mat_idx >= materials.len) mat_idx = 0;
		LinearMaterial* mat = &materials[mat_idx];
		tex::BakedPbrTextures* btex = geom.tri_textures[t];
		SampledMatAnim* ma = mat_idx < mat_anims.len ? &mat_anims[mat_idx] : null;
		Vec4f tri_tint = t < geom.tri_tints.len()
			? geom.tri_tints[t]
			: (Vec4f){ 1.0f, 1.0f, 1.0f, 1.0f };
		Vec4f vc0 = i0 < (usz)geom.colors.len() ? geom.colors[(sz)i0] : (Vec4f){ 1.0f, 1.0f, 1.0f, 1.0f };
		Vec4f vc1 = i1 < (usz)geom.colors.len() ? geom.colors[(sz)i1] : (Vec4f){ 1.0f, 1.0f, 1.0f, 1.0f };
		Vec4f vc2 = i2 < (usz)geom.colors.len() ? geom.colors[(sz)i2] : (Vec4f){ 1.0f, 1.0f, 1.0f, 1.0f };
		bool is_trans = (btex != null && btex.has_alpha) || mat.alpha < 0.999f || tri_tint.w < 0.999f
			|| vc0.w < 0.999f || vc1.w < 0.999f || vc2.w < 0.999f;

		Vec3f p0 = geom.positions[(sz)i0];
		Vec3f p1 = geom.positions[(sz)i1];
		Vec3f p2 = geom.positions[(sz)i2];
		float z0 = (p0 - cam.eye).dot(cam.forward);
		float z1 = (p1 - cam.eye).dot(cam.forward);
		float z2 = (p2 - cam.eye).dot(cam.forward);

		if (z0 > near_clip_z && z1 > near_clip_z && z2 > near_clip_z)
		{
			ProjectedVert v0 = project_vertex(&cam, vp, p0, geom.normals[(sz)i0], geom.uvs[(sz)i0], geom.tangents[(sz)i0], vc0);
			ProjectedVert v1 = project_vertex(&cam, vp, p1, geom.normals[(sz)i1], geom.uvs[(sz)i1], geom.tangents[(sz)i1], vc1);
			ProjectedVert v2 = project_vertex(&cam, vp, p2, geom.normals[(sz)i2], geom.uvs[(sz)i2], geom.tangents[(sz)i2], vc2);
			if (is_trans)
			{
				emit_trans_tri_if_visible(&trans_tris, v0, v1, v2, mat, btex, ma, t);
			}
			else
			{
				rasterize_triangle(fb, vp, &cam, mat, btex, ma, channel, v0, v1, v2, geom.tri_part_ids[t], tri_tint);
			}
		}
		else if (z0 > near_clip_z || z1 > near_clip_z || z2 > near_clip_z)
		{
			ClipVert[3] in_tri = {
				{ .pos = p0, .normal = geom.normals[(sz)i0], .uv = geom.uvs[(sz)i0], .tangent = geom.tangents[(sz)i0], .color = vc0, .z = z0 },
				{ .pos = p1, .normal = geom.normals[(sz)i1], .uv = geom.uvs[(sz)i1], .tangent = geom.tangents[(sz)i1], .color = vc1, .z = z1 },
				{ .pos = p2, .normal = geom.normals[(sz)i2], .uv = geom.uvs[(sz)i2], .tangent = geom.tangents[(sz)i2], .color = vc2, .z = z2 },
			};
			ClipVert[4] clipped;
			sz cn = clip_tri_near(in_tri, near_clip_z, &clipped);
			if (cn >= 3)
			{
				ProjectedVert pv0 = project_vertex(&cam, vp, clipped[0].pos, clipped[0].normal, clipped[0].uv, clipped[0].tangent, clipped[0].color);
				ProjectedVert pv1 = project_vertex(&cam, vp, clipped[1].pos, clipped[1].normal, clipped[1].uv, clipped[1].tangent, clipped[1].color);
				ProjectedVert pv2 = project_vertex(&cam, vp, clipped[2].pos, clipped[2].normal, clipped[2].uv, clipped[2].tangent, clipped[2].color);
				if (is_trans)
				{
					emit_trans_tri_if_visible(&trans_tris, pv0, pv1, pv2, mat, btex, ma, t);
					if (cn == 4)
					{
						ProjectedVert pv3 = project_vertex(&cam, vp, clipped[3].pos, clipped[3].normal, clipped[3].uv, clipped[3].tangent, clipped[3].color);
						emit_trans_tri_if_visible(&trans_tris, pv0, pv2, pv3, mat, btex, ma, t);
					}
				}
				else
				{
					rasterize_triangle(fb, vp, &cam, mat, btex, ma, channel, pv0, pv1, pv2, geom.tri_part_ids[t], tri_tint);
					if (cn == 4)
					{
						ProjectedVert pv3 = project_vertex(&cam, vp, clipped[3].pos, clipped[3].normal, clipped[3].uv, clipped[3].tangent, clipped[3].color);
						rasterize_triangle(fb, vp, &cam, mat, btex, ma, channel, pv0, pv2, pv3, geom.tri_part_ids[t], tri_tint);
					}
				}
			}
		}
	}

	if (channel == SHADED || channel == CLAY)
	{
		apply_silhouette_pass(fb, vp, depth_scale, cam.perspective);
		if (channel == CLAY)
		{
			apply_clay_cavity_pass(fb, vp, depth_scale, cam.perspective);
		}
	}

	if (trans_tris.len() > 0)
	{
		sort::quicksort(trans_tris.array_view(), &cmp_trans_tri_back_to_front);
		foreach (tt : trans_tris)
		{
			Vec4f tt_tint = tt.tri_idx < geom.tri_tints.len()
				? geom.tri_tints[tt.tri_idx]
				: (Vec4f){ 1.0f, 1.0f, 1.0f, 1.0f };
			rasterize_triangle_transparent(fb, vp, &cam, tt.mat, tt.btex, tt.ma, channel, tt.v0, tt.v1, tt.v2, tt_tint);
		}
	}

	if (wire_drawn.len > 0)
	{
		float z_bias = depth_scale * 0.008f;
		for (sz t = 0; t < tri_count; t++)
		{
			uint i0 = geom.indices[t * 3 + 0];
			uint i1 = geom.indices[t * 3 + 1];
			uint i2 = geom.indices[t * 3 + 2];

			sz mat_idx = (sz)geom.tri_materials[t];
			if (mat_idx >= materials.len) mat_idx = 0;
			LinearMaterial* mat = &materials[mat_idx];
			tex::BakedPbrTextures* btex = geom.tri_textures[t];
			bool dbl = mat.double_sided || (btex != null && btex.double_sided);

			Vec3f p0 = geom.positions[(sz)i0];
			Vec3f p1 = geom.positions[(sz)i1];
			Vec3f p2 = geom.positions[(sz)i2];
			float z0 = (p0 - cam.eye).dot(cam.forward);
			float z1 = (p1 - cam.eye).dot(cam.forward);
			float z2 = (p2 - cam.eye).dot(cam.forward);

			if (z0 > near_clip_z && z1 > near_clip_z && z2 > near_clip_z)
			{
				ProjectedVert v0 = project_vertex(&cam, vp, p0, geom.normals[(sz)i0], geom.uvs[(sz)i0], geom.tangents[(sz)i0]);
				ProjectedVert v1 = project_vertex(&cam, vp, p1, geom.normals[(sz)i1], geom.uvs[(sz)i1], geom.tangents[(sz)i1]);
				ProjectedVert v2 = project_vertex(&cam, vp, p2, geom.normals[(sz)i2], geom.uvs[(sz)i2], geom.tangents[(sz)i2]);

				double area = edge_fn(v0.sx, v0.sy, v1.sx, v1.sy, v2.sx, v2.sy);
				if (!dbl && area <= 0.0) continue;

				draw_wire_edge(fb, vp, &cam, v0, v1, z_bias, wire_drawn);
				draw_wire_edge(fb, vp, &cam, v1, v2, z_bias, wire_drawn);
				draw_wire_edge(fb, vp, &cam, v2, v0, z_bias, wire_drawn);
			}
			else if (z0 > near_clip_z || z1 > near_clip_z || z2 > near_clip_z)
			{
				ClipVert[3] in_tri = {
					{ .pos = p0, .normal = geom.normals[(sz)i0], .uv = geom.uvs[(sz)i0], .tangent = geom.tangents[(sz)i0], .z = z0 },
					{ .pos = p1, .normal = geom.normals[(sz)i1], .uv = geom.uvs[(sz)i1], .tangent = geom.tangents[(sz)i1], .z = z1 },
					{ .pos = p2, .normal = geom.normals[(sz)i2], .uv = geom.uvs[(sz)i2], .tangent = geom.tangents[(sz)i2], .z = z2 },
				};
				ClipVert[4] clipped;
				sz cn = clip_tri_near(in_tri, near_clip_z, &clipped);
				if (cn >= 3)
				{
					ProjectedVert[4] pv;
					for (sz k = 0; k < cn; k++)
					{
						pv[k] = project_vertex(&cam, vp, clipped[k].pos, clipped[k].normal, clipped[k].uv, clipped[k].tangent);
					}
					double area = edge_fn(pv[0].sx, pv[0].sy, pv[1].sx, pv[1].sy, pv[2].sx, pv[2].sy);
					if (cn == 4)
					{
						area += edge_fn(pv[0].sx, pv[0].sy, pv[2].sx, pv[2].sy, pv[3].sx, pv[3].sy);
					}
					if (!dbl && area <= 0.0) continue;

					for (sz k = 0; k < cn; k++)
					{
						sz kn = (k + 1) % cn;
						// Skip the artificial near-plane cap edge where both endpoints sit on near_clip_z.
						if (clipped[k].z <= near_clip_z && clipped[kn].z <= near_clip_z) continue;
						draw_wire_edge(fb, vp, &cam, pv[k], pv[kn], z_bias, wire_drawn);
					}
				}
			}
		}
	}

	if ((opts.show_skeleton || channel == WEIGHTS) && (geom.bone_segs.len() > 0 || geom.joint_pts.len() > 0))
	{
		draw_skeleton_overlay(fb, vp, &cam, geom, near_clip_z);
	}
}

fn void draw_xray_line(Framebuffer* fb, Viewport vp, double x0, double y0, double x1, double y1, Vec3f rgb) @private
{
	double t0;
	double t1;
	if (!clip_line_viewport(x0, y0, x1, y1, vp, &t0, &t1)) return;
	double sx0 = x0 + (x1 - x0) * t0;
	double sy0 = y0 + (y1 - y0) * t0;
	double sx1 = x0 + (x1 - x0) * t1;
	double sy1 = y0 + (y1 - y0) * t1;
	double dx = sx1 - sx0;
	double dy = sy1 - sy0;
	int steps = (int)math::ceil(math::max(math::abs(dx), math::abs(dy)));
	if (steps <= 0) steps = 1;
	for (int s = 0; s <= steps; s++)
	{
		double f = (double)s / (double)steps;
		int px = (int)math::floor(sx0 + dx * f);
		int py = (int)math::floor(sy0 + dy * f);
		if (px < (int)vp.x || px >= (int)(vp.x + vp.w) || py < (int)vp.y || py >= (int)(vp.y + vp.h)) continue;
		sz idx = (sz)py * (sz)fb.width + (sz)px;
		fb.colors[idx] = rgb;
	}
}

fn void draw_skeleton_overlay(Framebuffer* fb, Viewport vp, Camera* cam, RenderGeometry* geom, float near_clip_z) @private
{
	Vec3f bone_col = { 0.15f, 0.95f, 1.0f };
	Vec3f root_col = { 1.0f, 0.85f, 0.25f };
	Vec3f joint_col = { 1.0f, 0.35f, 0.10f };

	foreach (seg : geom.bone_segs)
	{
		float za = (seg.a - cam.eye).dot(cam.forward);
		float zb = (seg.b - cam.eye).dot(cam.forward);
		if (za <= near_clip_z && zb <= near_clip_z) continue;
		Vec3f pa = seg.a;
		Vec3f pb = seg.b;
		if (za <= near_clip_z)
		{
			float f = (near_clip_z - za) / (zb - za);
			pa = seg.a + (seg.b - seg.a) * f;
		}
		else if (zb <= near_clip_z)
		{
			float f = (near_clip_z - zb) / (za - zb);
			pb = seg.b + (seg.a - seg.b) * f;
		}
		ProjectedVert pva = project_vertex(cam, vp, pa, { 0, 1, 0 }, { 0, 0 }, { 1, 0, 0, 1 });
		ProjectedVert pvb = project_vertex(cam, vp, pb, { 0, 1, 0 }, { 0, 0 }, { 1, 0, 0, 1 });
		Vec3f col = seg.is_root ? root_col : bone_col;
		draw_xray_line(fb, vp, pva.sx, pva.sy, pvb.sx, pvb.sy, col);
	}

	foreach (jp : geom.joint_pts)
	{
		float zj = (jp - cam.eye).dot(cam.forward);
		if (zj <= near_clip_z) continue;
		ProjectedVert pv = project_vertex(cam, vp, jp, { 0, 1, 0 }, { 0, 0 }, { 1, 0, 0, 1 });
		int cx = (int)math::floor(pv.sx);
		int cy = (int)math::floor(pv.sy);
		for (int dy = -2; dy <= 2; dy++)
		{
			for (int dx = -2; dx <= 2; dx++)
			{
				if (math::abs(dx) + math::abs(dy) > 2) continue;
				int px = cx + dx;
				int py = cy + dy;
				if (px < (int)vp.x || px >= (int)(vp.x + vp.w) || py < (int)vp.y || py >= (int)(vp.y + vp.h)) continue;
				sz idx = (sz)py * (sz)fb.width + (sz)px;
				fb.colors[idx] = (dx == 0 && dy == 0) ? (Vec3f){ 1.0f, 1.0f, 1.0f } : joint_col;
			}
		}
	}
}

fn void draw_grid_dividers(Framebuffer* fb, uint[] div_x, uint[] div_y) @private
{
	foreach (dx : div_x)
	{
		for (uint y = 0; y < fb.height; y++)
		{
			fb.colors[(sz)y * (sz)fb.width + (sz)dx] = DIVIDER_SRGB;
		}
	}
	foreach (dy : div_y)
	{
		sz h_off = (sz)dy * (sz)fb.width;
		for (uint x = 0; x < fb.width; x++)
		{
			fb.colors[h_off + (sz)x] = DIVIDER_SRGB;
		}
	}
}

fn void sample_frame_materials(
	Scene* scene,
	LinearMaterial[] base_mats,
	AnimClip* clip,
	float t,
	LinearMaterial[] out_mats,
	SampledMatAnim[] out_anims) @private
{
	for (sz i = 0; i < out_mats.len; i++)
	{
		LinearMaterial lm = base_mats[i];
		SampledMatAnim ma = {};
		if (clip != null && i < scene.materials.len())
		{
			MaterialDef def = scene.material_of((MatId)i);
			ma = clip.sample_material(def.name, t);
			if (ma.has_base_color)
			{
				Vec3f srgb = {
					math::clamp(ma.base_color.x, 0.0f, 1.0f),
					math::clamp(ma.base_color.y, 0.0f, 1.0f),
					math::clamp(ma.base_color.z, 0.0f, 1.0f),
				};
				Vec3f lin = {
					kmath::srgb_to_linear(srgb.x),
					kmath::srgb_to_linear(srgb.y),
					kmath::srgb_to_linear(srgb.z),
				};
				float f0_d = ior_to_f0(lm.ior);
				Vec3f dielectric_f0 = {
					math::min(f0_d * lm.specular_color.x, 1.0f) * lm.specular_factor,
					math::min(f0_d * lm.specular_color.y, 1.0f) * lm.specular_factor,
					math::min(f0_d * lm.specular_color.z, 1.0f) * lm.specular_factor,
				};
				lm.albedo_srgb = srgb;
				lm.albedo = lin;
				lm.diffuse_color = lin * (1.0f - lm.metallic);
				lm.f0 = dielectric_f0 * (1.0f - lm.metallic) + lin * lm.metallic;
				lm.alpha = math::clamp(ma.base_color.w, 0.0f, 1.0f);
			}
			else if (ma.has_alpha)
			{
				lm.alpha = math::clamp(ma.alpha, 0.0f, 1.0f);
			}
			if (ma.has_emissive_color || ma.has_emissive_strength)
			{
				Vec3f em_srgb = ma.has_emissive_color ? ma.emissive_color : def.emissive;
				float em_str = ma.has_emissive_strength ? math::max(ma.emissive_strength, 0.0f) : def.emissive_strength;
				lm.emissive = (Vec3f){
					kmath::srgb_to_linear(em_srgb.x),
					kmath::srgb_to_linear(em_srgb.y),
					kmath::srgb_to_linear(em_srgb.z),
				} * em_str;
			}
		}
		out_mats[i] = lm;
		out_anims[i] = ma;
	}
}

fn char to_u8(float c) @private @inline
{
	return (char)math::clamp(c * 255.0f + 0.5f, 0.0f, 255.0f);
}

fn int ref_hist_median(uint[256]* hist, sz total) @private @inline
{
	sz target = total / 2;
	sz acc = 0;
	for (int b = 0; b < 256; b++)
	{
		acc += (sz)(*hist)[b];
		if (acc > target) return b;
	}
	return 0;
}

struct RefMask @private
{
	Allocator allocator;
	bool[] pixels;
	uint width;
	uint height;
	int x_left;
	int x_right;
	int y_top;
	int y_bot;
	bool valid;
}

fn void RefMask.free(&self)
{
	if (self.pixels.len > 0) alloc::free(self.allocator, self.pixels);
	*self = {};
}

fn bool RefMask.is_fg(&self, int x, int y) @inline
{
	return self.pixels[(sz)y * (sz)self.width + (sz)x];
}

struct FbSilhouette @private
{
	float[] depths;
	sz stride;
	sz base_off;
	float bg_thresh;
}

fn bool FbSilhouette.is_fg(&self, int x, int y) @inline
{
	return self.depths[self.base_off + (sz)y * self.stride + (sz)x] < self.bg_thresh;
}

fn float compute_band_span_rel(
	Src* src,
	int x_left,
	int x_right,
	int y_top,
	int y_bot,
	float height_pct) <Src> @private
{
	int bbox_h = y_bot - y_top + 1;
	if (bbox_h <= 0) return 0.0f;

	float frac_from_top = 1.0f - height_pct * 0.01f;
	int y_lo = math::max(y_top, (int)math::floor((float)y_top + (frac_from_top - 0.015f) * (float)bbox_h));
	int y_hi = math::min(y_bot, (int)math::ceil((float)y_top + (frac_from_top + 0.015f) * (float)bbox_h));

	float span_sum = 0.0f;
	sz row_cnt = 0;
	for (int y = y_lo; y <= y_hi; y++)
	{
		int min_x = x_right + 1;
		int max_x = x_left - 1;
		for (int x = x_left; x <= x_right; x++)
		{
			if (src.is_fg(x, y))
			{
				if (x < min_x) min_x = x;
				if (x > max_x) max_x = x;
			}
		}
		if (max_x >= min_x)
		{
			span_sum += (float)(max_x - min_x + 1);
			row_cnt++;
		}
	}

	if (row_cnt == 0) return 0.0f;
	return (span_sum / (float)row_cnt) / (float)bbox_h;
}

fn RefMask extract_ref_mask(char[] ref_rgba, uint ref_w, uint ref_h, Allocator allocator) @private
{
	if (ref_w == 0 || ref_h == 0 || ref_rgba.len < (sz)ref_w * (sz)ref_h * 4) return {};

	// Sample the outer 2px border of `ref_rgba` to auto-detect cutout alpha vs solid background.
	uint[256] hist_r;
	uint[256] hist_g;
	uint[256] hist_b;
	uint[256] hist_a;
	sz border_cnt = 0;

	for (uint ry = 0; ry < ref_h; ry++)
	{
		bool row_border = ry < 2 || ry + 2 >= ref_h;
		for (uint rx = 0; rx < ref_w; rx++)
		{
			if (!row_border && rx >= 2 && rx + 2 < ref_w) continue;
			sz roff = ((sz)ry * (sz)ref_w + (sz)rx) * 4;
			hist_r[(sz)ref_rgba[roff + 0]]++;
			hist_g[(sz)ref_rgba[roff + 1]]++;
			hist_b[(sz)ref_rgba[roff + 2]]++;
			hist_a[(sz)ref_rgba[roff + 3]]++;
			border_cnt++;
		}
	}
	if (border_cnt == 0) return {};

	int med_r = ref_hist_median(&hist_r, border_cnt);
	int med_g = ref_hist_median(&hist_g, border_cnt);
	int med_b = ref_hist_median(&hist_b, border_cnt);
	int med_a = ref_hist_median(&hist_a, border_cnt);
	bool use_alpha = med_a < 200;

	sz px_cnt = (sz)ref_w * (sz)ref_h;
	bool[] mask = alloc::new_array(allocator, bool, px_cnt);
	int x_left = (int)ref_w;
	int x_right = -1;
	int y_top = (int)ref_h;
	int y_bot = -1;

	for (uint ry = 0; ry < ref_h; ry++)
	{
		for (uint rx = 0; rx < ref_w; rx++)
		{
			sz rp = (sz)ry * (sz)ref_w + (sz)rx;
			sz roff = rp * 4;
			bool fg;
			if (use_alpha)
			{
				fg = (int)ref_rgba[roff + 3] >= 128;
			}
			else
			{
				int dr = math::abs((int)ref_rgba[roff + 0] - med_r);
				int dg = math::abs((int)ref_rgba[roff + 1] - med_g);
				int db = math::abs((int)ref_rgba[roff + 2] - med_b);
				fg = math::max(dr, math::max(dg, db)) > 24;
			}
			mask[rp] = fg;
			if (fg)
			{
				if ((int)rx < x_left) x_left = (int)rx;
				if ((int)rx > x_right) x_right = (int)rx;
				if ((int)ry < y_top) y_top = (int)ry;
				if ((int)ry > y_bot) y_bot = (int)ry;
			}
		}
	}

	if (!use_alpha && y_bot >= y_top && x_right >= x_left)
	{
		bool[] ext_bg = alloc::new_array(mem, bool, px_cnt);
		defer alloc::free(mem, ext_bg);
		uint[] q = alloc::new_array(mem, uint, px_cnt);
		defer alloc::free(mem, q);
		sz qh = 0;
		sz qt = 0;
		for (uint rx = 0; rx < ref_w; rx++)
		{
			sz ti = (sz)rx;
			if (!mask[ti] && !ext_bg[ti]) { ext_bg[ti] = true; q[qt++] = (uint)ti; }
			if (ref_h > 1)
			{
				sz bi = (sz)(ref_h - 1) * (sz)ref_w + (sz)rx;
				if (!mask[bi] && !ext_bg[bi]) { ext_bg[bi] = true; q[qt++] = (uint)bi; }
			}
		}
		for (uint ry = 1; ry + 1 < ref_h; ry++)
		{
			sz li = (sz)ry * (sz)ref_w;
			if (!mask[li] && !ext_bg[li]) { ext_bg[li] = true; q[qt++] = (uint)li; }
			if (ref_w > 1)
			{
				sz ri = li + (sz)(ref_w - 1);
				if (!mask[ri] && !ext_bg[ri]) { ext_bg[ri] = true; q[qt++] = (uint)ri; }
			}
		}
		while (qh < qt)
		{
			uint idx = q[qh++];
			uint cx = idx % ref_w;
			uint cy = idx / ref_w;
			if (cx > 0) { uint n = idx - 1; if (!mask[n] && !ext_bg[n]) { ext_bg[n] = true; q[qt++] = n; } }
			if (cx + 1 < ref_w) { uint n = idx + 1; if (!mask[n] && !ext_bg[n]) { ext_bg[n] = true; q[qt++] = n; } }
			if (cy > 0) { uint n = idx - ref_w; if (!mask[n] && !ext_bg[n]) { ext_bg[n] = true; q[qt++] = n; } }
			if (cy + 1 < ref_h) { uint n = idx + ref_w; if (!mask[n] && !ext_bg[n]) { ext_bg[n] = true; q[qt++] = n; } }
		}
		for (sz i = 0; i < px_cnt; i++) mask[i] = !ext_bg[i];
	}

	if (y_bot < y_top || x_right < x_left || (y_bot - y_top + 1) < 8)
	{
		alloc::free(allocator, mask);
		return {};
	}

	return {
		.allocator = allocator,
		.pixels = mask,
		.width = ref_w,
		.height = ref_h,
		.x_left = x_left,
		.x_right = x_right,
		.y_top = y_top,
		.y_bot = y_bot,
		.valid = true,
	};
}

fn void apply_ref_overlay_and_report(Framebuffer* fb, Viewport vp, PreviewOptions opts) @private
{
	if (vp.w == 0 || vp.h == 0) return;
	uint ref_w = opts.ref_width;
	uint ref_h = opts.ref_height;
	RefMask ref_mask = extract_ref_mask(opts.ref_rgba, ref_w, ref_h, mem);
	defer ref_mask.free();
	if (!ref_mask.valid) return;

	int ref_h_px = ref_mask.y_bot - ref_mask.y_top + 1;

	float bg_thresh = DEPTH_BG * 0.5f;
	int model_x_left = (int)vp.w;
	int model_x_right = -1;
	int model_y_top = (int)vp.h;
	int model_y_bot = -1;

	for (uint dy = 0; dy < vp.h; dy++)
	{
		sz row_off = (sz)(vp.y + dy) * (sz)fb.width + (sz)vp.x;
		for (uint dx = 0; dx < vp.w; dx++)
		{
			if (fb.depths[row_off + (sz)dx] < bg_thresh)
			{
				if ((int)dx < model_x_left) model_x_left = (int)dx;
				if ((int)dx > model_x_right) model_x_right = (int)dx;
				if ((int)dy < model_y_top) model_y_top = (int)dy;
				if ((int)dy > model_y_bot) model_y_bot = (int)dy;
			}
		}
	}

	if (model_y_bot < model_y_top || model_x_right < model_x_left) return;
	int model_h_px = model_y_bot - model_y_top + 1;
	if (model_h_px < 8) return;

	// Align vertical model span [model_y_top..model_y_bot] -> [ref_y_top..ref_y_bot] uniformly and center X.
	float scale = (float)ref_h_px / (float)model_h_px;
	float model_x_mid = 0.5f * (float)(model_x_left + model_x_right + 1);
	float ref_x_mid = 0.5f * (float)(ref_mask.x_left + ref_mask.x_right + 1);

	int ref_dx_lo = (int)math::floor(model_x_mid + ((float)ref_mask.x_left - ref_x_mid) / scale) - 1;
	int ref_dx_hi = (int)math::ceil(model_x_mid + ((float)(ref_mask.x_right + 1) - ref_x_mid) / scale) + 1;
	int scan_dx0 = math::min(0, ref_dx_lo);
	int scan_dx1 = math::max((int)vp.w - 1, ref_dx_hi);
	int scan_dy0 = math::min(0, model_y_top - 1);
	int scan_dy1 = math::max((int)vp.h - 1, model_y_bot + 1);

	const Vec3f CORAL = { 1.0f, 72.0f / 255.0f, 66.0f / 255.0f };
	const Vec3f CYAN = { 56.0f / 255.0f, 210.0f / 255.0f, 235.0f / 255.0f };
	const float INV255 = 1.0f / 255.0f;

	sz inter_cnt = 0;
	sz union_cnt = 0;
	sz model_area = 0;
	sz ref_area = 0;

	for (int dy = scan_dy0; dy <= scan_dy1; dy++)
	{
		bool in_vp_y = dy >= 0 && dy < (int)vp.h;
		float ry_f = (float)ref_mask.y_top + ((float)dy + 0.5f - (float)model_y_top) * scale;
		int ry = (int)math::floor(ry_f);
		bool ry_ok = ry >= 0 && ry < (int)ref_h;

		for (int dx = scan_dx0; dx <= scan_dx1; dx++)
		{
			bool in_vp = in_vp_y && dx >= 0 && dx < (int)vp.w;
			sz fb_idx = in_vp ? ((sz)(vp.y + (uint)dy) * (sz)fb.width + (sz)(vp.x + (uint)dx)) : 0;
			bool mfg = in_vp && fb.depths[fb_idx] < bg_thresh;

			float rx_f = ref_x_mid + ((float)dx + 0.5f - model_x_mid) * scale;
			int rx = (int)math::floor(rx_f);
			bool rfg = false;
			Vec3f ref_rgb = { 0.0f, 0.0f, 0.0f };
			if (ry_ok && rx >= 0 && rx < (int)ref_w)
			{
				sz rp = (sz)ry * (sz)ref_w + (sz)rx;
				rfg = ref_mask.pixels[rp];
				if (rfg && in_vp)
				{
					sz roff = rp * 4;
					ref_rgb = {
						(float)opts.ref_rgba[roff + 0] * INV255,
						(float)opts.ref_rgba[roff + 1] * INV255,
						(float)opts.ref_rgba[roff + 2] * INV255,
					};
				}
			}

			if (mfg) model_area++;
			if (rfg) ref_area++;
			if (mfg && rfg) inter_cnt++;
			if (mfg || rfg) union_cnt++;

			if (!in_vp) continue;
			if (mfg && rfg)
			{
				fb.colors[fb_idx] = fb.colors[fb_idx] * 0.82f + ref_rgb * 0.18f;
			}
			else if (mfg)
			{
				fb.colors[fb_idx] = fb.colors[fb_idx] * 0.55f + CORAL * 0.45f;
			}
			else if (rfg)
			{
				Vec3f cyan_ref = ref_rgb * 0.45f + CYAN * 0.55f;
				fb.colors[fb_idx] = fb.colors[fb_idx] * 0.45f + cyan_ref * 0.55f;
			}
		}
	}

	// Draw subtle 1px dashed horizontal ruler lines at 0%, 25%, 50%, 75%, 100% of model height.
	int ruler_x0 = math::max(0, math::min(model_x_left, ref_dx_lo) - 6);
	int ruler_x1 = math::min((int)vp.w - 1, math::max(model_x_right, ref_dx_hi) + 6);
	for (int r_i = 0; r_i < 5; r_i++)
	{
		float frac = (float)r_i * 0.25f;
		int dy = math::clamp(model_y_top + (int)math::round(frac * (float)(model_y_bot - model_y_top)), 0, (int)vp.h - 1);
		sz row_off = (sz)(vp.y + (uint)dy) * (sz)fb.width + (sz)vp.x;
		for (int dx = ruler_x0; dx <= ruler_x1; dx++)
		{
			if (((dx / 4) & 1) == 0)
			{
				sz idx = row_off + (sz)dx;
				fb.colors[idx] = fb.colors[idx] * 0.72f + (Vec3f){ 0.85f, 0.90f, 0.96f } * 0.28f;
			}
		}
	}

	if (opts.ref_report_out != null)
	{
		String[REF_BAND_COUNT] labels = { "head", "shoulders", "chest", "waist", "hips", "thighs", "calves" };
		float[REF_BAND_COUNT] pcts = { 88.0f, 78.0f, 68.0f, 56.0f, 46.0f, 32.0f, 16.0f };
		FbSilhouette fb_sil = {
			.depths = fb.depths,
			.stride = (sz)fb.width,
			.base_off = (sz)vp.y * (sz)fb.width + (sz)vp.x,
			.bg_thresh = bg_thresh,
		};

		RefComparisonReport rep = {
			.valid = true,
			.iou = union_cnt > 0 ? (float)inter_cnt / (float)union_cnt : 0.0f,
			.precision = model_area > 0 ? (float)inter_cnt / (float)model_area : 0.0f,
			.recall = ref_area > 0 ? (float)inter_cnt / (float)ref_area : 0.0f,
		};

		for (sz bi = 0; bi < REF_BAND_COUNT; bi++)
		{
			float m_span = compute_band_span_rel {FbSilhouette}(
				&fb_sil, model_x_left, model_x_right, model_y_top, model_y_bot, pcts[bi]);
			float r_span = compute_band_span_rel {RefMask}(
				&ref_mask, ref_mask.x_left, ref_mask.x_right, ref_mask.y_top, ref_mask.y_bot, pcts[bi]);
			float err = r_span > 1e-6f ? ((m_span - r_span) / r_span * 100.0f) : 0.0f;
			rep.bands[bi] = {
				.label = labels[bi],
				.height_pct = pcts[bi],
				.model_span_rel = m_span,
				.ref_span_rel = r_span,
				.err_pct = err,
			};
		}

		*opts.ref_report_out = rep;
	}
}

<*
 Format a `RefComparisonReport` into a concise multi-line silhouette IoU and 7-band width diff summary.

 @param [&in] r : "Comparison report generated by `render_scene_image`"
 @param [&inout] allocator : "Owner allocator for the returned string"

 @return "Owned formatted report string"
*>
fn String format_ref_report(RefComparisonReport* r, Allocator allocator = mem)
{
	if (!r.valid) return "ref diff: unavailable (empty model or reference silhouette)".copy(allocator);

	DString out;
	out.init(allocator, 256);
	defer out.free();

	out.appendf("ref diff: IoU=%.3f precision=%.3f recall=%.3f\n  bands:", r.iou, r.precision, r.recall);
	foreach (b : r.bands)
	{
		String sign = b.err_pct >= 0.0f ? "+" : "";
		out.appendf(" %s=%s%.1f%%", b.label, sign, b.err_pct);
	}
	return out.copy_str(allocator);
}

<*
 Render `scene` into an 8-bit RGB `image::Image` owned by `allocator`.

 @param [&in] scene : "Scene to render"
 @param opts : "Preview view, resolution, part filter, camera/focus overrides, wireframe, baked PBR scene, and channel"
 @param [&inout] allocator : "Allocator that owns the returned image pixel buffer"

 @return "Rendered 8-bit RGB image; free it with `Image.free()`"
 @return? RENDER_EMPTY_SCENE, RENDER_INVALID_FOCUS, RENDER_INVALID_CLIP
*>
fn Image? render_scene_image(Scene* scene, PreviewOptions opts = {}, Allocator allocator = mem)
{
	if (opts.ref_report_out != null) *opts.ref_report_out = {};

	uint width = clamp_dim(opts.width, DEFAULT_WIDTH);
	uint height = clamp_dim(opts.height, DEFAULT_HEIGHT);

	FocusTarget focus = build_focus_target(scene, opts)!;
	AnimClip* clip = resolve_anim_clip(scene, &opts);
	if (opts.anim_clip.len > 0 && clip == null) return RENDER_INVALID_CLIP~;

	// Keep internal scratch buffers on `mem` so callers may safely pass `tmem` for the output image.
	sz mat_count = math::max(scene.materials.len(), (sz)1);
	LinearMaterial[] base_materials = alloc::new_array(mem, LinearMaterial, mat_count);
	defer alloc::free(mem, base_materials);
	for (sz i = 0; i < mat_count; i++)
	{
		base_materials[i] = make_linear_material(scene.material_of((MatId)i));
	}

	LinearMaterial[] frame_materials = alloc::new_array(mem, LinearMaterial, mat_count);
	defer alloc::free(mem, frame_materials);
	SampledMatAnim[] frame_mat_anims = alloc::new_array(mem, SampledMatAnim, mat_count);
	defer alloc::free(mem, frame_mat_anims);

	sz pixel_count = (sz)width * (sz)height;
	Vec3f[] colors = alloc::new_array(mem, Vec3f, pixel_count);
	defer alloc::free(mem, colors);
	float[] depths = alloc::new_array(mem, float, pixel_count);
	defer alloc::free(mem, depths);
	int[] part_ids = alloc::new_array(mem, int, pixel_count);
	defer alloc::free(mem, part_ids);

	Framebuffer fb = {
		.width = width,
		.height = height,
		.colors = colors,
		.depths = depths,
		.part_ids = part_ids,
	};

	bool[] wire_drawn = opts.wireframe ? alloc::new_array(mem, bool, pixel_count) : {};
	defer if (wire_drawn.len > 0) alloc::free(mem, wire_drawn);

	Viewport ref_vp = { 0, 0, width, height };
	if (opts.view == STRIP)
	{
		uint frames = opts.anim_frames > 0 ? math::clamp(opts.anim_frames, 2u, 16u) : 8u;
		uint rows = frames <= 2 ? 1u : 2u;
		uint cols = rows == 1 ? frames : (frames + 1u) / 2u;

		float dur = clip != null ? clip.effective_duration() : 0.0f;
		RenderGeometry[] frame_geoms = alloc::new_array(mem, RenderGeometry, (sz)frames);
		sz built_frames = 0;
		defer
		{
			for (sz fi = 0; fi < built_frames; fi++) frame_geoms[fi].free();
			alloc::free(mem, frame_geoms);
		}
		float[16] frame_times;
		Aabb3d union_bounds;

		for (uint fi = 0; fi < frames; fi++)
		{
			float t_f = 0.0f;
			if (clip != null && dur > 0.0f)
			{
				t_f = clip.loop
					? (dur * (float)fi) / (float)frames
					: (dur * (float)fi) / (float)(frames - 1u);
			}
			frame_times[fi] = t_f;
			frame_geoms[fi] = build_render_geometry(scene, opts.baked, opts.part_name, mem, clip, t_f, opts.channel == WEIGHTS, opts.channel == VCOLOR)!;
			built_frames++;
			union_bounds.merge(frame_geoms[fi].bounds);
		}

		uint avail_w = width - (cols - 1u);
		uint avail_h = height - (rows - 1u);
		uint[8] col_x;
		uint[8] col_w;
		uint[7] div_x;
		for (uint c = 0; c < cols; c++)
		{
			uint x0 = (c * avail_w) / cols + c;
			uint x1 = ((c + 1u) * avail_w) / cols + c;
			col_x[c] = x0;
			col_w[c] = x1 - x0;
			if (c + 1u < cols) div_x[c] = x1;
		}
		uint[2] row_y;
		uint[2] row_h;
		uint[1] div_y;
		for (uint r = 0; r < rows; r++)
		{
			uint y0 = (r * avail_h) / rows + r;
			uint y1 = ((r + 1u) * avail_h) / rows + r;
			row_y[r] = y0;
			row_h[r] = y1 - y0;
			if (r + 1u < rows) div_y[r] = y1;
		}

		for (uint r = 0; r < rows; r++)
		{
			for (uint c = 0; c < cols; c++)
			{
				uint fi = r * cols + c;
				Viewport vp = { col_x[c], row_y[r], col_w[c], row_h[r] };
				if (fi < frames)
				{
					sample_frame_materials(scene, base_materials, clip, frame_times[fi], frame_materials, frame_mat_anims);
					render_viewport(
						&fb, vp, STRIP, &opts, &focus, -1, true, true,
						&frame_geoms[fi], frame_materials, wire_drawn, frame_mat_anims,
						&union_bounds, frame_geoms
					);
				}
				else
				{
					fill_viewport_gradient(&fb, vp);
				}
			}
		}
		draw_grid_dividers(&fb, div_x[0:(sz)(cols - 1u)], div_y[0:(sz)(rows - 1u)]);
		ref_vp = { col_x[0], row_y[0], col_w[0], row_h[0] };
	}
	else
	{
		bool eval_anim = (opts.has_anim_time || opts.anim_clip.len > 0) && clip != null;
		float eval_t = eval_anim ? (float)opts.anim_time : 0.0f;
		RenderGeometry geom = build_render_geometry(
			scene, opts.baked, opts.part_name, mem, eval_anim ? clip : null, eval_t, opts.channel == WEIGHTS, opts.channel == VCOLOR)!;
		defer geom.free();

		sample_frame_materials(
			scene, base_materials, eval_anim ? clip : null, eval_t, frame_materials, frame_mat_anims);

		if (opts.view == QUAD)
		{
			uint mid_x = width / 2;
			uint mid_y = height / 2;
			uint right_w = width - mid_x - 1;
			uint bot_h = height - mid_y - 1;

			Viewport front_vp = { mid_x + 1, 0, right_w, mid_y };
			render_viewport(&fb, { 0, 0, mid_x, mid_y }, ISO, &opts, &focus, -1, true, true, &geom, frame_materials, wire_drawn, frame_mat_anims);
			render_viewport(&fb, front_vp, FRONT, &opts, &focus, -1, false, false, &geom, frame_materials, wire_drawn, frame_mat_anims);
			render_viewport(&fb, { 0, mid_y + 1, mid_x, bot_h }, RIGHT, &opts, &focus, -1, false, false, &geom, frame_materials, wire_drawn, frame_mat_anims);
			render_viewport(&fb, { mid_x + 1, mid_y + 1, right_w, bot_h }, TOP, &opts, &focus, -1, false, false, &geom, frame_materials, wire_drawn, frame_mat_anims);
			draw_grid_dividers(&fb, { mid_x }, { mid_y });
			ref_vp = front_vp;
		}
		else if (opts.view == RING)
		{
			uint avail_w = width - 3;
			uint mid_y = height / 2;
			uint[4] col_x;
			uint[4] col_w;
			uint[3] div_x;
			for (uint c = 0; c < 4; c++)
			{
				uint x0 = (c * avail_w) / 4 + c;
				uint x1 = ((c + 1) * avail_w) / 4 + c;
				col_x[c] = x0;
				col_w[c] = x1 - x0;
				if (c < 3) div_x[c] = x1;
			}
			uint[2] row_y = { 0, mid_y + 1 };
			uint[2] row_h = { mid_y, height - mid_y - 1 };

			for (uint r = 0; r < 2; r++)
			{
				for (uint c = 0; c < 4; c++)
				{
					int ring_idx = (int)(r * 4 + c);
					Viewport vp = { col_x[c], row_y[r], col_w[c], row_h[r] };
					render_viewport(&fb, vp, RING, &opts, &focus, ring_idx, true, false, &geom, frame_materials, wire_drawn, frame_mat_anims);
				}
			}
			draw_grid_dividers(&fb, div_x[..], { mid_y });
			ref_vp = { col_x[0], row_y[0], col_w[0], row_h[0] };
		}
		else
		{
			render_viewport(&fb, ref_vp, opts.view, &opts, &focus, -1, true, true, &geom, frame_materials, wire_drawn, frame_mat_anims);
		}
	}

	if (opts.ref_width > 0 && opts.ref_height > 0 && opts.ref_rgba.len >= (sz)opts.ref_width * (sz)opts.ref_height * 4)
	{
		apply_ref_overlay_and_report(&fb, ref_vp, opts);
	}

	char[] pixels = alloc::new_array(allocator, char, pixel_count * 3);
	for (sz i = 0; i < pixel_count; i++)
	{
		Vec3f c = colors[i];
		pixels[i * 3 + 0] = to_u8(c.x);
		pixels[i * 3 + 1] = to_u8(c.y);
		pixels[i * 3 + 2] = to_u8(c.z);
	}

	return {
		.width = width,
		.height = height,
		.bit_depth = 8,
		.format = RGB,
		.pixels = pixels,
		.allocator = allocator,
	};
}

<*
 Render `scene` and encode the result as PNG bytes owned by `allocator`.

 @param [&in] scene : "Scene to render"
 @param opts : "Preview view, resolution, part filter, wireframe, baked PBR scene, and channel"
 @param [&inout] allocator : "Allocator that owns the returned PNG byte buffer"

 @return "Encoded PNG file bytes; free with `alloc::free(allocator, bytes)`"
 @return? RENDER_EMPTY_SCENE, RENDER_INVALID_FOCUS, RENDER_INVALID_CLIP, RENDER_ENCODE_FAILED
*>
fn char[]? render_scene_png(Scene* scene, PreviewOptions opts = {}, Allocator allocator = mem)
{
	Image img = render_scene_image(scene, opts, mem)!;
	defer img.free();
	return image::png::save_bytes(&img, allocator) ?? RENDER_ENCODE_FAILED~!;
}

<*
 Render `scene` as a PNG and write it to `out_path`.

 @param [&in] scene : "Scene to render"
 @param out_path : "Destination file path"
 @param opts : "Preview view, resolution, part filter, wireframe, baked PBR scene, and channel"
 @require out_path.len > 0 : "Output path cannot be empty"

 @return? RENDER_EMPTY_SCENE, RENDER_INVALID_FOCUS, RENDER_INVALID_CLIP, RENDER_ENCODE_FAILED, path::mkdir!, file::save!
*>
fn void? render_scene_to_file(Scene* scene, String out_path, PreviewOptions opts = {})
{
	$if env::WASM:
		return RENDER_ENCODE_FAILED~;
	$else
		char[] png_bytes = render_scene_png(scene, opts, mem)!;
		defer alloc::free(mem, png_bytes);
		@pool()
		{
			String dir = sandbox::path_dirname(out_path);
			if (dir.len > 0 && dir != "." && !file::is_dir(dir))
			{
				path::mkdir(dir, recursive: true)!;
			}
		};
		file::save(out_path, png_bytes)!;
	$endif
}
