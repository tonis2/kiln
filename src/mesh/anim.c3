<*
 Keyframe animation data model for glTF node transforms and material/UV properties.
*>
module kiln::mesh;

import std::collections::list;
import std::math;
import kiln::kmath;

<* Interpolation mode between consecutive animation keyframes. *>
enum AnimInterp : char
{
	LINEAR,
	STEP,
	CUBICSPLINE,
}

<* Coordinate composition mode when binding an animation definition to a scene node. *>
enum AnimSpace : char
{
	RELATIVE,
	ABSOLUTE,
}

<* Easing preset used to derive Hermite tangents or interpolation mode for animation tracks. *>
enum AnimEase : char
{
	LINEAR,
	SMOOTH,
	IN_OUT,
	IN,
	OUT,
	STEP,
}

<* Property driven by an `AnimChannel`, carrying its default 4-float payload when a channel is empty. *>
enum AnimTargetKind : char (float[4] default_value)
{
	NODE_TRANSLATION      { { 0.0f, 0.0f, 0.0f, 0.0f } }, // Vec3f meters in value[0..2]
	NODE_ROTATION         { { 0.0f, 0.0f, 0.0f, 1.0f } }, // Vec4f unit quaternion {x, y, z, w} in value[0..3]
	NODE_SCALE            { { 1.0f, 1.0f, 1.0f, 0.0f } }, // Vec3f scale factors in value[0..2]
	MAT_UV_OFFSET         { { 0.0f, 0.0f, 0.0f, 0.0f } }, // Vec2f UV offset in value[0..1]
	MAT_UV_SCALE          { { 1.0f, 1.0f, 0.0f, 0.0f } }, // Vec2f UV scale in value[0..1]
	MAT_UV_ROTATION       { { 0.0f, 0.0f, 0.0f, 0.0f } }, // float radians in value[0]
	MAT_BASE_COLOR        { { 1.0f, 1.0f, 1.0f, 1.0f } }, // Vec4f display sRGB RGB + alpha in value[0..3]
	MAT_ALPHA             { { 1.0f, 0.0f, 0.0f, 0.0f } }, // float opacity [0, 1] in value[0]
	MAT_EMISSIVE_STRENGTH { { 1.0f, 0.0f, 0.0f, 0.0f } }, // float HDR strength >= 0 in value[0]
	MAT_EMISSIVE_COLOR    { { 0.0f, 0.0f, 0.0f, 0.0f } }, // Vec3f display sRGB RGB in value[0..2]
}

<* Single keyframe sample at `time` seconds storing up to four float payload channels and optional Hermite tangents. *>
struct AnimKeyframe
{
	float time;            // timestamp in seconds
	float[4] value;        // packed target payload
	float[4] in_tangent;   // incoming tangent for `CUBICSPLINE` (units/sec)
	float[4] out_tangent;  // outgoing tangent for `CUBICSPLINE` (units/sec)
}

<* Single animated track targeting a named scene node (`NODE_*`) or material (`MAT_*`). *>
struct AnimChannel
{
	Allocator allocator;       // owner of `target_name` and `keys`
	AnimTargetKind kind;       // target property discriminant
	AnimInterp interp;         // interpolation mode
	String target_name;        // part/group or material name (owned by `allocator`)
	List {AnimKeyframe} keys;  // keyframes sorted by ascending `time`
}

<* Named animation clip combining node and material channels over a shared duration. *>
struct AnimClip
{
	Allocator allocator;         // owner of `name` and `channels`
	String name;                 // clip name (owned by `allocator`)
	float duration;              // explicit duration in seconds (`<= 0` derives from max key time)
	bool loop;                   // wrap playback modulo duration when true, clamp when false
	bool generated;              // true when synthesized by `Scene.materialize_animations`
	List {AnimChannel} channels; // owned animation tracks
}

<* Reusable target-agnostic animation track definition parameterized by kind, easing, and keyframes. *>
struct AnimTrackDef
{
	Allocator allocator;      // owner of `keys`
	AnimTargetKind kind;      // target property discriminant
	AnimInterp interp;        // interpolation mode (`LINEAR`, `STEP`, or `CUBICSPLINE`)
	AnimEase ease;            // easing preset used to construct tangents
	List {AnimKeyframe} keys; // keyframes sorted by ascending `time`
}

<* Reusable named or anonymous animation definition combining tracks, loop mode, and coordinate space. *>
struct AnimDef
{
	Allocator allocator;         // owner of `name` and `tracks`
	String name;                 // definition/preset name (empty when anonymous inline preset)
	float duration;              // explicit cycle duration in seconds (`<= 0` derives from max key time)
	bool loop;                   // default loop mode (`true`)
	AnimSpace space;             // default transform composition mode (`RELATIVE`)
	bool is_flipbook;            // true when created by `flipbook(...)` for lazy grid inference
	int flipbook_cols;           // flipbook columns (`0` = infer from material TexProgram)
	int flipbook_rows;           // flipbook rows (`0` = infer from material TexProgram)
	List {AnimTrackDef} tracks;  // owned track definitions
}

<* Per-node or per-material binding instantiating an `AnimDef` with playback overrides. *>
struct NodeAnimBinding
{
	Allocator allocator;      // owner of `clip_name` and `def`
	String clip_name;         // explicit clip override (empty falls back to `def.name`, else `"default"`)
	AnimDef def;              // owned animation definition
	float phase;              // normalized cyclic phase offset in `[0, 1)` for looping anims
	float speed;              // playback speed multiplier (`> 0`, default `1.0`)
	float delay;              // start delay in seconds (`>= 0`, default `0.0`)
	bool implicit_clip;       // true when clip defaulted implicitly to `"default"`
	bool has_space_override;  // true when `space_override` overrides `def.space`
	AnimSpace space_override; // per-binding space override
	bool has_loop_override;   // true when `loop_override` overrides `def.loop`
	bool loop_override;       // per-binding loop override
}

<* Scene-level explicit configuration override for a named animation clip. *>
struct SceneClipConfig
{
	Allocator allocator; // owner of `name`
	String name;         // clip name
	float duration;      // explicit duration in seconds (`<= 0` = auto)
	bool has_loop;       // true when `loop` explicitly overrides clip loop behavior
	bool loop;           // explicit loop flag
}

<* Sampled local node transform state produced by `AnimClip.sample_node`. *>
struct SampledNodeTrs
{
	bool has_translation;
	Vec3f translation;
	bool has_rotation;
	Vec4f rotation;
	bool has_scale;
	Vec3f scale;
}

<* Sampled material and UV animation state produced by `AnimClip.sample_material`. *>
struct SampledMatAnim
{
	bool has_uv_offset;
	Vec2f uv_offset;
	bool has_uv_scale;
	Vec2f uv_scale;
	bool has_uv_rot;
	float uv_rot;
	bool has_base_color;
	Vec4f base_color;
	bool has_alpha;
	float alpha;
	bool has_emissive_strength;
	float emissive_strength;
	bool has_emissive_color;
	Vec3f emissive_color;
}

fn float[4] normalize_quat_arr(float[4] q) @local @inline
{
	Vec4d n = kmath::quat_norm({ (double)q[0], (double)q[1], (double)q[2], (double)q[3] });
	return { (float)n.x, (float)n.y, (float)n.z, (float)n.w };
}

fn float[4] slerp_quat_arr(float[4] a, float[4] b, float u) @local
{
	Vec4d qa = kmath::quat_norm({ (double)a[0], (double)a[1], (double)a[2], (double)a[3] });
	Vec4d qb = kmath::quat_norm({ (double)b[0], (double)b[1], (double)b[2], (double)b[3] });

	double dot = qa.x * qb.x + qa.y * qb.y + qa.z * qb.z + qa.w * qb.w;
	if (dot < 0.0)
	{
		qb = -qb;
		dot = -dot;
	}
	dot = math::clamp(dot, -1.0, 1.0);

	double t = (double)u;
	Vec4d res;
	if (dot > 0.9995)
	{
		res = kmath::quat_norm(qa + (qb - qa) * t);
	}
	else
	{
		double theta0 = math::acos(dot);
		double sin_theta0 = math::sin(theta0);
		double theta = theta0 * t;
		double s0 = math::sin(theta0 - theta) / sin_theta0;
		double s1 = math::sin(theta) / sin_theta0;
		res = kmath::quat_norm(qa * s0 + qb * s1);
	}
	return { (float)res.x, (float)res.y, (float)res.z, (float)res.w };
}

<*
 Build a unit quaternion `{ x, y, z, w }` from intrinsic XYZ Euler angles in degrees (`Rz * Ry * Rx`),
 matching `SceneGroup.rot` and `op_rot`.

 @param deg : "Euler angles `(rx, ry, rz)` in degrees"
 @require math::is_finite(deg.x) && math::is_finite(deg.y) && math::is_finite(deg.z) : "Euler angles must be finite"

 @return "Unit rotation quaternion `{ x, y, z, w }`"
*>
fn Vec4f euler_deg_to_quat(Vec3f deg)
{
	Vec4d q = kmath::quat_from_euler_deg(kmath::vec3f_to_d(deg));
	return { (float)q.x, (float)q.y, (float)q.z, (float)q.w };
}

fn float arr4_dot(float[4] a, float[4] b) @local @inline
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
}

fn float[4] arr4_scale(float[4] a, float s) @local @inline
{
	return { a[0] * s, a[1] * s, a[2] * s, a[3] * s };
}

fn float arr4_max_diff(float[4] a, float[4] b) @local @inline
{
	float m = math::abs(a[0] - b[0]);
	for (sz c = 1; c < 4; c++)
	{
		float d = math::abs(a[c] - b[c]);
		if (d > m) m = d;
	}
	return m;
}

fn void insert_keyframe_sorted(List {AnimKeyframe}* keys, AnimKeyframe kf) @local
{
	sz n = keys.len();
	if (n == 0 || kf.time >= (*keys)[n - 1].time)
	{
		keys.push(kf);
		return;
	}

	keys.push(kf);
	sz pos = n;
	while (pos > 0 && (*keys)[pos - 1].time > kf.time)
	{
		(*keys)[pos] = (*keys)[pos - 1];
		pos--;
	}
	(*keys)[pos] = kf;
}

fn void sort_keyframes_slice(AnimKeyframe[] keys) @local
{
	sz n = keys.len;
	if (n <= 1) return;

	bool sorted = true;
	for (sz i = 1; i < n; i++)
	{
		if (keys[i].time < keys[i - 1].time)
		{
			sorted = false;
			break;
		}
	}
	if (sorted) return;

	// Stable insertion sort preserves relative order of duplicate timestamps.
	for (sz i = 1; i < n; i++)
	{
		AnimKeyframe key = keys[i];
		sz j = i;
		while (j > 0 && keys[j - 1].time > key.time)
		{
			keys[j] = keys[j - 1];
			j--;
		}
		keys[j] = key;
	}
}

fn void align_hemisphere_keys(AnimKeyframe[] keys) @local
{
	if (keys.len == 0) return;
	keys[0].value = normalize_quat_arr(keys[0].value);
	for (sz i = 1; i < keys.len; i++)
	{
		keys[i].value = normalize_quat_arr(keys[i].value);
		if (arr4_dot(keys[i - 1].value, keys[i].value) < 0.0f)
		{
			keys[i].value = arr4_scale(keys[i].value, -1.0f);
			keys[i].in_tangent = arr4_scale(keys[i].in_tangent, -1.0f);
			keys[i].out_tangent = arr4_scale(keys[i].out_tangent, -1.0f);
		}
	}
}

fn float[4] sample_keyframes(AnimKeyframe[] keys, AnimTargetKind kind, AnimInterp interp, float t)
{
	sz n = keys.len;
	if (n == 0) return kind.default_value;

	if (n == 1 || t <= keys[0].time)
	{
		float[4] v = keys[0].value;
		return kind == NODE_ROTATION ? normalize_quat_arr(v) : v;
	}
	if (t >= keys[n - 1].time)
	{
		float[4] v = keys[n - 1].value;
		return kind == NODE_ROTATION ? normalize_quat_arr(v) : v;
	}

	// Binary search invariant: keys[lo].time <= t < keys[hi].time.
	sz lo = 0;
	sz hi = n - 1;
	while (lo + 1 < hi)
	{
		sz mid = lo + (hi - lo) / 2;
		if (keys[mid].time <= t)
		{
			lo = mid;
		}
		else
		{
			hi = mid;
		}
	}

	AnimKeyframe k0 = keys[lo];
	if (interp == STEP)
	{
		return kind == NODE_ROTATION ? normalize_quat_arr(k0.value) : k0.value;
	}

	AnimKeyframe k1 = keys[hi];
	float dt = k1.time - k0.time;
	float u = dt > 0.0f ? math::clamp((t - k0.time) / dt, 0.0f, 1.0f) : 0.0f;

	if (interp == CUBICSPLINE)
	{
		if (dt <= 0.0f)
		{
			return kind == NODE_ROTATION ? normalize_quat_arr(k0.value) : k0.value;
		}
		float u2 = u * u;
		float u3 = u2 * u;
		float h00 = 2.0f * u3 - 3.0f * u2 + 1.0f;
		float h10 = u3 - 2.0f * u2 + u;
		float h01 = -2.0f * u3 + 3.0f * u2;
		float h11 = u3 - u2;
		float sign1 = (kind == NODE_ROTATION && arr4_dot(k0.value, k1.value) < 0.0f) ? -1.0f : 1.0f;

		float[4] out;
		for (sz c = 0; c < 4; c++)
		{
			out[c] = h00 * k0.value[c]
				+ h10 * dt * k0.out_tangent[c]
				+ h01 * (sign1 * k1.value[c])
				+ h11 * dt * (sign1 * k1.in_tangent[c]);
		}
		return kind == NODE_ROTATION ? normalize_quat_arr(out) : out;
	}

	if (kind == NODE_ROTATION)
	{
		return slerp_quat_arr(k0.value, k1.value, u);
	}

	float[4] out;
	for (sz c = 0; c < 4; c++)
	{
		out[c] = k0.value[c] + (k1.value[c] - k0.value[c]) * u;
	}
	return out;
}

fn float[4] sample_keyframe_tangent(AnimKeyframe[] keys, AnimTargetKind kind, AnimInterp interp, float t) @local
{
	sz n = keys.len;
	if (n <= 1 || interp != CUBICSPLINE || t <= keys[0].time || t >= keys[n - 1].time)
	{
		return {};
	}

	sz lo = 0;
	sz hi = n - 1;
	while (lo + 1 < hi)
	{
		sz mid = lo + (hi - lo) / 2;
		if (keys[mid].time <= t)
		{
			lo = mid;
		}
		else
		{
			hi = mid;
		}
	}

	AnimKeyframe k0 = keys[lo];
	AnimKeyframe k1 = keys[hi];
	float dt = k1.time - k0.time;
	if (dt <= 1e-6f) return {};

	float u = math::clamp((t - k0.time) / dt, 0.0f, 1.0f);
	float u2 = u * u;
	float u3 = u2 * u;
	float dh00 = 6.0f * u2 - 6.0f * u;
	float dh10 = 3.0f * u2 - 4.0f * u + 1.0f;
	float dh01 = -6.0f * u2 + 6.0f * u;
	float dh11 = 3.0f * u2 - 2.0f * u;
	float sign1 = (kind == NODE_ROTATION && arr4_dot(k0.value, k1.value) < 0.0f) ? -1.0f : 1.0f;

	float[4] dp_dt;
	for (sz c = 0; c < 4; c++)
	{
		dp_dt[c] = (dh00 * k0.value[c] + dh01 * (sign1 * k1.value[c])) / dt
			+ dh10 * k0.out_tangent[c]
			+ dh11 * (sign1 * k1.in_tangent[c]);
	}

	if (kind == NODE_ROTATION)
	{
		float h00 = 2.0f * u3 - 3.0f * u2 + 1.0f;
		float h10 = u3 - 2.0f * u2 + u;
		float h01 = -2.0f * u3 + 3.0f * u2;
		float h11 = u3 - u2;
		float[4] q;
		for (sz c = 0; c < 4; c++)
		{
			q[c] = h00 * k0.value[c]
				+ h10 * dt * k0.out_tangent[c]
				+ h01 * (sign1 * k1.value[c])
				+ h11 * dt * (sign1 * k1.in_tangent[c]);
		}
		float q_len = math::sqrt(arr4_dot(q, q));
		if (q_len > 1e-12f)
		{
			float[4] q_unit = arr4_scale(q, 1.0f / q_len);
			float proj = arr4_dot(q_unit, dp_dt);
			for (sz c = 0; c < 4; c++)
			{
				dp_dt[c] = (dp_dt[c] - q_unit[c] * proj) / q_len;
			}
		}
	}
	return dp_dt;
}

<*
 Return true when `kind` targets a 3D scene node TRS property (`NODE_*`) rather than a material property.

 @param kind : "Animation target kind"

 @return "True for `NODE_TRANSLATION`, `NODE_ROTATION`, or `NODE_SCALE`"
*>
fn bool anim_target_is_node(AnimTargetKind kind) @inline
{
	switch (kind)
	{
		case NODE_TRANSLATION:
		case NODE_ROTATION:
		case NODE_SCALE:
			return true;
		case MAT_UV_OFFSET:
		case MAT_UV_SCALE:
		case MAT_UV_ROTATION:
		case MAT_BASE_COLOR:
		case MAT_ALPHA:
		case MAT_EMISSIVE_STRENGTH:
		case MAT_EMISSIVE_COLOR:
			return false;
	}
}

<*
 Return true when `channel_target` matches hierarchical `node_path`, or matches `leaf_name`
 as a leaf-only fallback when `channel_target` contains no `'/'` separator.

 @param channel_target : "Channel target name or path"
 @param node_path : "Full hierarchical node path (e.g. `\"windmill/rotor/blade\"`)"
 @param leaf_name : "Leaf node name without parent prefixes"

 @return "True when the channel targets this node"
*>
fn bool anim_target_matches(String channel_target, String node_path, String leaf_name) @inline
{
	if (channel_target == node_path) return true;
	return leaf_name.len > 0 && !channel_target.contains_char('/') && channel_target == leaf_name;
}

<*
 Initialize an animation channel backed by `allocator`, copying `target_name`.

 @param [&out] self : "Channel to initialize"
 @param [&inout] allocator : "Owner allocator for `target_name` and `keys`"
 @param kind : "Target property kind"
 @param target_name : "Target part/group or material name (copied when non-empty)"
 @param interp : "Keyframe interpolation mode"
*>
fn void AnimChannel.init(
	&self,
	Allocator allocator,
	AnimTargetKind kind = NODE_TRANSLATION,
	String target_name = "",
	AnimInterp interp = LINEAR)
{
	*self = {};
	self.allocator = allocator;
	self.kind = kind;
	self.interp = interp;
	self.target_name = target_name.len > 0 ? target_name.copy(allocator) : "";
	self.keys.init(allocator);
}

<*
 Release `target_name` and all keyframe storage owned by `self`.

 @param [&inout] self : "Channel to free"
*>
fn void AnimChannel.free(&self)
{
	if (self.allocator != null)
	{
		if (self.target_name.len > 0) alloc::free(self.allocator, self.target_name);
		self.keys.free();
	}
	*self = {};
}

<*
 Deep-copy `self` onto `allocator`.

 @param [&in] self : "Source animation channel"
 @param [&inout] allocator : "Owner allocator for the copy"

 @return "Independent deep copy"
*>
fn AnimChannel AnimChannel.clone(&self, Allocator allocator)
{
	AnimChannel copy;
	copy.init(allocator, self.kind, self.target_name, self.interp);
	copy.keys.push_all(self.keys.array_view());
	return copy;
}

<*
 Insert a keyframe `(time, value)` into `self`, preserving ascending `time` order.

 @param [&inout] self : "Target animation channel"
 @param time : "Keyframe timestamp in seconds (finite)"
 @param value : "Target payload values (all finite)"
 @require self.allocator != null : "AnimChannel not initialized"
 @require math::is_finite(time) : "Keyframe time must be finite"
 @require math::is_finite(value[0]) && math::is_finite(value[1]) && math::is_finite(value[2]) && math::is_finite(value[3]) : "Keyframe value must be finite"
*>
fn void AnimChannel.add_key(&self, float time, float[4] value)
{
	insert_keyframe_sorted(&self.keys, { .time = time, .value = value });
}

<*
 Insert a cubic Hermite keyframe `(time, in_tan, value, out_tan)` into `self`, preserving ascending `time` order.

 @param [&inout] self : "Target animation channel"
 @param time : "Keyframe timestamp in seconds (finite)"
 @param in_tan : "Incoming Hermite tangent in units/sec (all finite)"
 @param value : "Target payload values (all finite)"
 @param out_tan : "Outgoing Hermite tangent in units/sec (all finite)"
 @require self.allocator != null : "AnimChannel not initialized"
 @require math::is_finite(time) : "Keyframe time must be finite"
 @require math::is_finite(in_tan[0]) && math::is_finite(in_tan[1]) && math::is_finite(in_tan[2]) && math::is_finite(in_tan[3]) : "Incoming tangent must be finite"
 @require math::is_finite(value[0]) && math::is_finite(value[1]) && math::is_finite(value[2]) && math::is_finite(value[3]) : "Keyframe value must be finite"
 @require math::is_finite(out_tan[0]) && math::is_finite(out_tan[1]) && math::is_finite(out_tan[2]) && math::is_finite(out_tan[3]) : "Outgoing tangent must be finite"
*>
fn void AnimChannel.add_cubic_key(&self, float time, float[4] in_tan, float[4] value, float[4] out_tan)
{
	insert_keyframe_sorted(&self.keys, {
		.time = time,
		.value = value,
		.in_tangent = in_tan,
		.out_tangent = out_tan,
	});
}

<*
 Stably sort `self.keys` in ascending `time` order.

 @param [&inout] self : "Channel whose keyframes are sorted in place"
 @require self.allocator != null : "AnimChannel not initialized"
*>
fn void AnimChannel.sort_keys(&self)
{
	sort_keyframes_slice(self.keys.array_view());
}

<*
 Sample `self` at time `t` seconds, clamping outside `[keys[0].time, keys[^1].time]` and
 applying shortest-path slerp (`LINEAR`) or glTF 2.0 cubic Hermite interpolation (`CUBICSPLINE`).

 @param [&in] self : "Channel to sample (keys must be sorted ascending)"
 @param t : "Sample timestamp in seconds (finite)"
 @require math::is_finite(t) : "Sample time must be finite"

 @return "Interpolated or stepped 4-float payload"
*>
fn float[4] AnimChannel.sample(&self, float t)
{
	return sample_keyframes(self.keys.array_view(), self.kind, self.interp, t);
}

<*
 Initialize an animation track definition backed by `allocator`.

 @param [&out] self : "Track definition to initialize"
 @param [&inout] allocator : "Owner allocator for `keys`"
 @param kind : "Target property kind"
 @param interp : "Keyframe interpolation mode"
 @param ease : "Easing preset"
*>
fn void AnimTrackDef.init(
	&self,
	Allocator allocator,
	AnimTargetKind kind = NODE_TRANSLATION,
	AnimInterp interp = LINEAR,
	AnimEase ease = LINEAR)
{
	*self = {};
	self.allocator = allocator;
	self.kind = kind;
	self.interp = interp;
	self.ease = ease;
	self.keys.init(allocator, 4);
}

<*
 Release keyframe storage owned by `self`.

 @param [&inout] self : "Track definition to free"
*>
fn void AnimTrackDef.free(&self)
{
	if (self.allocator != null)
	{
		self.keys.free();
	}
	*self = {};
}

<*
 Deep-copy `self` onto `allocator`.

 @param [&in] self : "Source track definition"
 @param [&inout] allocator : "Owner allocator for the copy"

 @return "Independent deep copy"
*>
fn AnimTrackDef AnimTrackDef.clone(&self, Allocator allocator)
{
	AnimTrackDef copy;
	copy.init(allocator, self.kind, self.interp, self.ease);
	copy.keys.push_all(self.keys.array_view());
	return copy;
}

<*
 Insert a keyframe `(time, value)` into `self`, preserving ascending `time` order.

 @param [&inout] self : "Target track definition"
 @param time : "Keyframe timestamp in seconds (finite)"
 @param value : "Target payload values (all finite)"
 @require self.allocator != null : "AnimTrackDef not initialized"
 @require math::is_finite(time) : "Keyframe time must be finite"
 @require math::is_finite(value[0]) && math::is_finite(value[1]) && math::is_finite(value[2]) && math::is_finite(value[3]) : "Keyframe value must be finite"
*>
fn void AnimTrackDef.add_key(&self, float time, float[4] value)
{
	insert_keyframe_sorted(&self.keys, { .time = time, .value = value });
}

<*
 Insert a cubic Hermite keyframe `(time, in_tan, value, out_tan)` into `self`, preserving ascending `time` order.

 @param [&inout] self : "Target track definition"
 @param time : "Keyframe timestamp in seconds (finite)"
 @param in_tan : "Incoming Hermite tangent in units/sec (all finite)"
 @param value : "Target payload values (all finite)"
 @param out_tan : "Outgoing Hermite tangent in units/sec (all finite)"
 @require self.allocator != null : "AnimTrackDef not initialized"
 @require math::is_finite(time) : "Keyframe time must be finite"
 @require math::is_finite(in_tan[0]) && math::is_finite(in_tan[1]) && math::is_finite(in_tan[2]) && math::is_finite(in_tan[3]) : "Incoming tangent must be finite"
 @require math::is_finite(value[0]) && math::is_finite(value[1]) && math::is_finite(value[2]) && math::is_finite(value[3]) : "Keyframe value must be finite"
 @require math::is_finite(out_tan[0]) && math::is_finite(out_tan[1]) && math::is_finite(out_tan[2]) && math::is_finite(out_tan[3]) : "Outgoing tangent must be finite"
*>
fn void AnimTrackDef.add_cubic_key(&self, float time, float[4] in_tan, float[4] value, float[4] out_tan)
{
	insert_keyframe_sorted(&self.keys, {
		.time = time,
		.value = value,
		.in_tangent = in_tan,
		.out_tangent = out_tan,
	});
}

<*
 Stably sort `self.keys` in ascending `time` order.

 @param [&inout] self : "Track definition whose keyframes are sorted in place"
 @require self.allocator != null : "AnimTrackDef not initialized"
*>
fn void AnimTrackDef.sort_keys(&self)
{
	sort_keyframes_slice(self.keys.array_view());
}

<*
 Sample `self` at time `t` seconds.

 @param [&in] self : "Track definition to sample (keys must be sorted ascending)"
 @param t : "Sample timestamp in seconds (finite)"
 @require math::is_finite(t) : "Sample time must be finite"

 @return "Interpolated or stepped 4-float payload"
*>
fn float[4] AnimTrackDef.sample(&self, float t)
{
	return sample_keyframes(self.keys.array_view(), self.kind, self.interp, t);
}

<*
 Initialize a reusable animation definition backed by `allocator`, copying `name`.

 @param [&out] self : "Animation definition to initialize"
 @param [&inout] allocator : "Owner allocator for `name` and `tracks`"
 @param name : "Definition name (`""` for anonymous inline presets)"
 @param duration : "Explicit cycle duration in seconds (`0` derives from max keyframe time)"
 @param loop : "Default loop mode"
 @param space : "Default transform composition mode (`RELATIVE` or `ABSOLUTE`)"
 @require math::is_finite(duration) && duration >= 0.0f : "Duration must be finite and non-negative"
*>
fn void AnimDef.init(
	&self,
	Allocator allocator,
	String name = "",
	float duration = 0.0f,
	bool loop = true,
	AnimSpace space = RELATIVE)
{
	*self = {};
	self.allocator = allocator;
	self.name = name.len > 0 ? name.copy(allocator) : "";
	self.duration = duration;
	self.loop = loop;
	self.space = space;
	self.tracks.init(allocator, 2);
}

<*
 Release `name` and every owned track in `self`.

 @param [&inout] self : "Animation definition to free"
*>
fn void AnimDef.free(&self)
{
	if (self.allocator != null)
	{
		if (self.name.len > 0) alloc::free(self.allocator, self.name);
		foreach (&t : self.tracks) t.free();
		self.tracks.free();
	}
	*self = {};
}

<*
 Deep-copy `self` and all tracks onto `allocator`.

 @param [&in] self : "Source animation definition"
 @param [&inout] allocator : "Owner allocator for the copy"

 @return "Independent deep copy"
*>
fn AnimDef AnimDef.clone(&self, Allocator allocator)
{
	AnimDef copy;
	copy.init(allocator, self.name, self.duration, self.loop, self.space);
	copy.is_flipbook = self.is_flipbook;
	copy.flipbook_cols = self.flipbook_cols;
	copy.flipbook_rows = self.flipbook_rows;
	copy.tracks.reserve(self.tracks.len());
	foreach (&t : self.tracks)
	{
		copy.tracks.push(t.clone(allocator));
	}
	return copy;
}

<*
 Append `track` to `self.tracks`, transferring ownership into `self`.

 Moves directly when `track.allocator == self.allocator`; otherwise clones onto `self.allocator`
 and frees `track`. Callers must not call `track.free()` afterwards.

 @param [&inout] self : "Target animation definition"
 @param track : "Owned track moved into `self`"
 @require self.allocator != null : "AnimDef not initialized"
*>
fn void AnimDef.add_track(&self, AnimTrackDef track)
{
	if (track.allocator == self.allocator)
	{
		self.tracks.push(track);
		return;
	}
	AnimTrackDef owned = track.clone(self.allocator);
	track.free();
	self.tracks.push(owned);
}

<*
 Return the effective cycle duration in seconds (`self.duration` if `> 0`, else max keyframe time).

 @param [&in] self : "Animation definition to inspect"

 @return "Non-negative duration in seconds"
*>
fn float AnimDef.effective_duration(&self)
{
	if (self.duration > 0.0f) return self.duration;
	float max_t = 0.0f;
	foreach (&t : self.tracks)
	{
		foreach (&k : t.keys)
		{
			if (k.time > max_t) max_t = k.time;
		}
	}
	return max_t;
}

<*
 Return true if `self` contains any `NODE_*` track.

 @param [&in] self : "Animation definition to inspect"

 @return "True when at least one track drives node TRS"
*>
fn bool AnimDef.has_node_tracks(&self)
{
	foreach (&t : self.tracks)
	{
		if (anim_target_is_node(t.kind)) return true;
	}
	return false;
}

<*
 Return true if `self` is a flipbook or contains any `MAT_*` track.

 @param [&in] self : "Animation definition to inspect"

 @return "True when material or flipbook tracks are present"
*>
fn bool AnimDef.has_material_tracks(&self)
{
	if (self.is_flipbook) return true;
	foreach (&t : self.tracks)
	{
		if (!anim_target_is_node(t.kind)) return true;
	}
	return false;
}

<*
 Return true if `self` contains a track with property discriminant `kind`.

 @param [&in] self : "Animation definition to inspect"
 @param kind : "Target property kind to search for"

 @return "True when a matching track exists"
*>
fn bool AnimDef.has_track_kind(&self, AnimTargetKind kind)
{
	foreach (&t : self.tracks)
	{
		if (t.kind == kind) return true;
	}
	return false;
}

<*
 Initialize a node or material animation binding backed by `allocator`, taking ownership of `def`.

 Moves `def` directly when `def.allocator == allocator`; otherwise clones onto `allocator` and
 frees `def`. Callers must not call `def.free()` afterwards.

 @param [&out] self : "Binding to initialize"
 @param [&inout] allocator : "Owner allocator for `clip_name` and `def`"
 @param def : "Owned animation definition moved into the binding"
 @param clip_name : "Optional clip name override (copied when non-empty)"
 @param phase : "Normalized cyclic phase offset for looping animations"
 @param speed : "Playback speed multiplier (`> 0`)"
 @param delay : "Start delay in seconds (`>= 0`)"
 @require math::is_finite(phase) : "Phase must be finite"
 @require math::is_finite(speed) && speed > 0.0f : "Speed must be positive and finite"
 @require math::is_finite(delay) && delay >= 0.0f : "Delay must be non-negative and finite"
*>
fn void NodeAnimBinding.init(
	&self,
	Allocator allocator,
	AnimDef def,
	String clip_name = "",
	float phase = 0.0f,
	float speed = 1.0f,
	float delay = 0.0f)
{
	*self = {};
	self.allocator = allocator;
	self.clip_name = clip_name.len > 0 ? clip_name.copy(allocator) : "";
	if (def.allocator == allocator)
	{
		self.def = def;
	}
	else
	{
		self.def = def.clone(allocator);
		def.free();
	}
	self.phase = phase;
	self.speed = speed;
	self.delay = delay;
}

<*
 Release `clip_name` and `def` owned by `self`.

 @param [&inout] self : "Binding to free"
*>
fn void NodeAnimBinding.free(&self)
{
	if (self.allocator != null)
	{
		if (self.clip_name.len > 0) alloc::free(self.allocator, self.clip_name);
		self.def.free();
	}
	*self = {};
}

<*
 Deep-copy `self` onto `allocator`.

 @param [&in] self : "Source binding"
 @param [&inout] allocator : "Owner allocator for the copy"

 @return "Independent deep copy"
*>
fn NodeAnimBinding NodeAnimBinding.clone(&self, Allocator allocator)
{
	NodeAnimBinding copy;
	copy.init(allocator, self.def.clone(allocator), self.clip_name, self.phase, self.speed, self.delay);
	copy.implicit_clip = self.implicit_clip;
	copy.has_space_override = self.has_space_override;
	copy.space_override = self.space_override;
	copy.has_loop_override = self.has_loop_override;
	copy.loop_override = self.loop_override;
	return copy;
}

<*
 Retarget `self` to `clip_name` when `self.implicit_clip` is true, clearing `implicit_clip`.

 @param [&inout] self : "Binding to inspect and optionally retarget"
 @param clip_name : "Target clip name (copied onto `self.allocator`)"
 @require self.allocator != null : "NodeAnimBinding not initialized"
 @require clip_name.len > 0 : "Clip name cannot be empty"
*>
fn void NodeAnimBinding.adopt_implicit_clip(&self, String clip_name)
{
	if (!self.implicit_clip) return;
	String next = clip_name.copy(self.allocator);
	if (self.clip_name.len > 0) alloc::free(self.allocator, self.clip_name);
	self.clip_name = next;
	self.implicit_clip = false;
}

<*
 Return the effective coordinate space for `self`, honoring `space_override` if set.

 @param [&in] self : "Binding to inspect"

 @return "Effective `AnimSpace`"
*>
fn AnimSpace NodeAnimBinding.effective_space(&self) @inline
{
	return self.has_space_override ? self.space_override : self.def.space;
}

<*
 Return the effective loop flag for `self`, honoring `loop_override` if set.

 @param [&in] self : "Binding to inspect"

 @return "Effective loop flag"
*>
fn bool NodeAnimBinding.effective_loop(&self) @inline
{
	return self.has_loop_override ? self.loop_override : self.def.loop;
}

<*
 Return the target clip name for `self`: `clip_name` if non-empty, else `def.name`, else `"default"`.

 @param [&in] self : "Binding to inspect"

 @return "Borrowed clip name string"
*>
fn String NodeAnimBinding.effective_clip_name(&self) @inline
{
	if (self.clip_name.len > 0) return self.clip_name;
	if (self.def.name.len > 0) return self.def.name;
	return "default";
}

<*
 Initialize a scene clip configuration override backed by `allocator`, copying `name`.

 @param [&out] self : "Config to initialize"
 @param [&inout] allocator : "Owner allocator for `name`"
 @param name : "Clip name (copied when non-empty)"
 @param duration : "Explicit duration in seconds (`<= 0` = auto)"
 @param has_loop : "True when `loop` explicitly overrides clip loop behavior"
 @param loop : "Explicit loop flag"
 @require math::is_finite(duration) && duration >= 0.0f : "Duration must be finite and non-negative"
*>
fn void SceneClipConfig.init(
	&self,
	Allocator allocator,
	String name,
	float duration = 0.0f,
	bool has_loop = false,
	bool loop = true)
{
	*self = {};
	self.allocator = allocator;
	self.name = name.len > 0 ? name.copy(allocator) : "";
	self.duration = duration;
	self.has_loop = has_loop;
	self.loop = loop;
}

<*
 Release `name` owned by `self`.

 @param [&inout] self : "Config to free"
*>
fn void SceneClipConfig.free(&self)
{
	if (self.allocator != null)
	{
		if (self.name.len > 0) alloc::free(self.allocator, self.name);
	}
	*self = {};
}

<*
 Deep-copy `self` onto `allocator`.

 @param [&in] self : "Source clip config"
 @param [&inout] allocator : "Owner allocator for the copy"

 @return "Independent deep copy"
*>
fn SceneClipConfig SceneClipConfig.clone(&self, Allocator allocator)
{
	SceneClipConfig copy;
	copy.init(allocator, self.name, self.duration, self.has_loop, self.loop);
	return copy;
}

<*
 Populate `dst` from `raw_keys` using `ease`, setting `dst.interp` and computing clean Hermite
 tangents for eased curves (`SMOOTH`, `IN_OUT`, `IN`, `OUT`) while aligning quaternion hemispheres.

 @param [&inout] dst : "Destination track definition whose keys are replaced"
 @param [in] raw_keys : "Input keyframes (may be unsorted)"
 @param ease : "Easing preset"
 @param is_rot : "True for `NODE_ROTATION` quaternion tracks"
 @require dst.allocator != null : "AnimTrackDef not initialized"
*>
fn void build_eased_track(AnimTrackDef* dst, AnimKeyframe[] raw_keys, AnimEase ease, bool is_rot, bool cyclic = false) => @pool()
{
	dst.keys.clear();
	dst.ease = ease;
	switch (ease)
	{
		case STEP:
			dst.interp = STEP;
		case LINEAR:
			dst.interp = LINEAR;
		case SMOOTH:
		case IN_OUT:
		case IN:
		case OUT:
			dst.interp = CUBICSPLINE;
	}

	sz n = raw_keys.len;
	if (n == 0) return;

	AnimKeyframe[] sorted = alloc::new_array(tmem, AnimKeyframe, n);
	for (sz i = 0; i < n; i++)
	{
		sorted[i] = {
			.time = raw_keys[i].time,
			.value = raw_keys[i].value,
		};
	}
	sort_keyframes_slice(sorted);
	if (is_rot) align_hemisphere_keys(sorted);

	if (ease == STEP || ease == LINEAR || n == 1)
	{
		dst.keys.push_all(sorted);
		return;
	}

	switch (ease)
	{
		case IN_OUT:
		case SMOOTH:
			// Zero endpoint tangents yield exact smoothstep for 2 keys; zero-at-extrema clamped
			// Catmull-Rom prevents overshoot on multi-key tracks. Cyclic closed loops wrap endpoints.
			for (sz i = 1; i + 1 < n; i++)
			{
				float dt_prev = sorted[i].time - sorted[i - 1].time;
				float dt_next = sorted[i + 1].time - sorted[i].time;
				float dt_span = sorted[i + 1].time - sorted[i - 1].time;
				if (dt_prev <= 1e-6f || dt_next <= 1e-6f || dt_span <= 1e-6f) continue;

				for (sz c = 0; c < 4; c++)
				{
					float s_prev = (sorted[i].value[c] - sorted[i - 1].value[c]) / dt_prev;
					float s_next = (sorted[i + 1].value[c] - sorted[i].value[c]) / dt_next;
					if (s_prev * s_next <= 0.0f) continue;

					float cr = (sorted[i + 1].value[c] - sorted[i - 1].value[c]) / dt_span;
					float max_mag = 3.0f * math::min(math::abs(s_prev), math::abs(s_next));
					if (math::abs(cr) > max_mag) cr = cr >= 0.0f ? max_mag : -max_mag;
					sorted[i].in_tangent[c] = cr;
					sorted[i].out_tangent[c] = cr;
				}
			}
			if (cyclic && n >= 3)
			{
				float end_dot = arr4_dot(sorted[0].value, sorted[n - 1].value);
				bool closed = is_rot
					? math::abs(end_dot) > 0.999f
					: arr4_max_diff(sorted[0].value, sorted[n - 1].value) < 1e-3f;
				if (closed)
				{
					float end_sign = (is_rot && end_dot < 0.0f) ? -1.0f : 1.0f;
					float dt_prev = sorted[n - 1].time - sorted[n - 2].time;
					float dt_next = sorted[1].time - sorted[0].time;
					float dt_span = dt_prev + dt_next;
					if (dt_prev > 1e-6f && dt_next > 1e-6f && dt_span > 1e-6f)
					{
						for (sz c = 0; c < 4; c++)
						{
							float dv_prev = end_sign * (sorted[n - 1].value[c] - sorted[n - 2].value[c]);
							float dv_next = sorted[1].value[c] - sorted[0].value[c];
							float s_prev = dv_prev / dt_prev;
							float s_next = dv_next / dt_next;
							if (s_prev * s_next <= 0.0f) continue;
							float cr = (dv_next + dv_prev) / dt_span;
							float max_mag = 3.0f * math::min(math::abs(s_prev), math::abs(s_next));
							if (math::abs(cr) > max_mag) cr = cr >= 0.0f ? max_mag : -max_mag;
							sorted[0].in_tangent[c] = cr;
							sorted[0].out_tangent[c] = cr;
							sorted[n - 1].in_tangent[c] = end_sign * cr;
							sorted[n - 1].out_tangent[c] = end_sign * cr;
						}
					}
				}
			}
		case IN:
			for (sz i = 0; i + 1 < n; i++)
			{
				float dt = sorted[i + 1].time - sorted[i].time;
				if (dt <= 1e-6f) continue;
				for (sz c = 0; c < 4; c++)
				{
					sorted[i + 1].in_tangent[c] = 2.0f * (sorted[i + 1].value[c] - sorted[i].value[c]) / dt;
				}
			}
		case OUT:
			for (sz i = 0; i + 1 < n; i++)
			{
				float dt = sorted[i + 1].time - sorted[i].time;
				if (dt <= 1e-6f) continue;
				for (sz c = 0; c < 4; c++)
				{
					sorted[i].out_tangent[c] = 2.0f * (sorted[i + 1].value[c] - sorted[i].value[c]) / dt;
				}
			}
		case LINEAR:
		case STEP:
			unreachable();
	}

	dst.keys.push_all(sorted);
}

fn void apply_phase_shift(
	List {AnimKeyframe}* work,
	AnimTargetKind kind,
	AnimInterp interp,
	float dur,
	float phase) @local
{
	sz n = work.len();
	if (n <= 1 || dur <= 1e-5f) return;

	float p = (float)((double)phase - math::floor((double)phase));
	if (p < 0.0f || p >= 1.0f) p = 0.0f;
	if (p <= 1e-5f || p >= 1.0f - 1e-5f) return;

	float offset = p * dur;
	AnimKeyframe[] src = work.array_view();
	bool is_rot = kind == NODE_ROTATION;

	// Check whether `offset` coincides with an existing keyframe timestamp.
	sz first_match = -1;
	sz last_match = -1;
	for (sz i = 0; i < n; i++)
	{
		if (math::abs(src[i].time - offset) <= 1e-5f)
		{
			if (first_match < 0) first_match = i;
			last_match = i;
		}
	}

	float[4] val0;
	float[4] in0;
	float[4] out0;
	if (first_match >= 0)
	{
		val0 = is_rot ? normalize_quat_arr(src[last_match].value) : src[last_match].value;
		in0 = src[first_match].in_tangent;
		out0 = src[last_match].out_tangent;
	}
	else
	{
		val0 = sample_keyframes(src, kind, interp, offset);
		float[4] tan0 = sample_keyframe_tangent(src, kind, interp, offset);
		in0 = tan0;
		out0 = tan0;
	}

	List {AnimKeyframe} shifted;
	shifted.tinit(n + 4);
	shifted.push({
		.time = 0.0f,
		.value = val0,
		.in_tangent = in0,
		.out_tangent = out0,
	});

	for (sz i = 0; i < n; i++)
	{
		if (src[i].time > offset + 1e-5f && src[i].time < dur - 1e-5f)
		{
			AnimKeyframe k = src[i];
			k.time -= offset;
			shifted.push(k);
		}
	}

	float t_seam = dur - offset;
	bool first_at_zero = src[0].time <= 1e-5f;
	bool last_at_dur = src[n - 1].time >= dur - 1e-5f;
	float rot_sign = 1.0f;

	if (interp == STEP)
	{
		if (first_at_zero)
		{
			shifted.push({ .time = t_seam, .value = src[0].value });
		}
	}
	else
	{
		float[4] v_end = src[n - 1].value;
		float[4] in_end = last_at_dur ? src[n - 1].in_tangent : (float[4]){};
		float[4] v_start = src[0].value;
		float[4] out_start = first_at_zero ? src[0].out_tangent : (float[4]){};

		if (is_rot)
		{
			if (arr4_dot(v_end, v_start) < 0.0f) rot_sign = -1.0f;
			float[4] v_start_aligned = arr4_scale(v_start, rot_sign);
			float[4] out_start_aligned = arr4_scale(out_start, rot_sign);
			if (math::abs(arr4_dot(v_end, v_start)) > 0.9999f)
			{
				shifted.push({
					.time = t_seam,
					.value = v_end,
					.in_tangent = in_end,
					.out_tangent = out_start_aligned,
				});
			}
			else
			{
				float prev_t = shifted.len() > 0 ? shifted[^1].time : 0.0f;
				float gap = t_seam - prev_t;
				if (gap > 2e-5f)
				{
					float nudge = math::min(1e-4f, 0.25f * gap);
					shifted.push({ .time = t_seam - nudge, .value = v_end, .in_tangent = in_end });
				}
				shifted.push({ .time = t_seam, .value = v_start_aligned, .out_tangent = out_start_aligned });
			}
		}
		else if (arr4_max_diff(v_end, v_start) <= 1e-4f)
		{
			shifted.push({
				.time = t_seam,
				.value = v_end,
				.in_tangent = in_end,
				.out_tangent = out_start,
			});
		}
		else
		{
			float prev_t = shifted.len() > 0 ? shifted[^1].time : 0.0f;
			float gap = t_seam - prev_t;
			if (gap > 2e-5f)
			{
				float nudge = math::min(1e-4f, 0.25f * gap);
				shifted.push({ .time = t_seam - nudge, .value = v_end, .in_tangent = in_end });
			}
			shifted.push({ .time = t_seam, .value = v_start, .out_tangent = out_start });
		}
	}

	for (sz i = 0; i < n; i++)
	{
		if (src[i].time > 1e-5f && src[i].time < offset - 1e-5f)
		{
			AnimKeyframe k = src[i];
			k.time += t_seam;
			if (is_rot && rot_sign < 0.0f)
			{
				k.value = arr4_scale(k.value, -1.0f);
				k.in_tangent = arr4_scale(k.in_tangent, -1.0f);
				k.out_tangent = arr4_scale(k.out_tangent, -1.0f);
			}
			shifted.push(k);
		}
	}

	float[4] end_val = first_match >= 0
		? (is_rot ? normalize_quat_arr(src[first_match].value) : src[first_match].value)
		: val0;
	float[4] end_in = in0;
	float[4] end_out = out0;
	if (is_rot && rot_sign < 0.0f)
	{
		end_val = arr4_scale(end_val, -1.0f);
		end_in = arr4_scale(end_in, -1.0f);
		end_out = arr4_scale(end_out, -1.0f);
	}
	shifted.push({
		.time = dur,
		.value = end_val,
		.in_tangent = end_in,
		.out_tangent = end_out,
	});

	work.clear();
	work.push_all(shifted.array_view());
}

<*
 Materialize `src` into a concrete `AnimChannel` owned by `allocator`, applying `speed`,
 cyclic `phase` shift (for `loop`), `delay`, and `RELATIVE`/`ABSOLUTE` TRS composition.

 @param [&in] src : "Source reusable track definition"
 @param target_name : "Resolved glTF node path or scene material name"
 @param src_duration : "Track cycle duration before speed scaling (`<= 0` derives from keys)"
 @param loop : "True when the binding loops"
 @param phase : "Normalized cyclic phase offset for looping tracks"
 @param speed : "Playback speed multiplier (`> 0`)"
 @param delay : "Start delay in seconds (`>= 0`)"
 @param space : "Coordinate composition mode (`RELATIVE` or `ABSOLUTE`)"
 @param rest_pos : "Target node rest translation in meters"
 @param rest_rot : "Target node rest unit quaternion `{ x, y, z, w }`"
 @param rest_scale : "Target node rest scale factors"
 @param [&inout] allocator : "Owner allocator for the returned `AnimChannel`"
 @require math::is_finite(speed) && speed > 0.0f : "Speed must be positive and finite"
 @require math::is_finite(delay) && delay >= 0.0f : "Delay must be non-negative and finite"
 @require math::is_finite(phase) : "Phase must be finite"

 @return "Owned materialized `AnimChannel`"
*>
fn AnimChannel materialize_track_channel(
	AnimTrackDef* src,
	String target_name,
	float src_duration,
	bool loop,
	float phase,
	float speed,
	float delay,
	AnimSpace space,
	Vec3d rest_pos,
	Vec4d rest_rot,
	Vec3d rest_scale,
	Allocator allocator) => @pool()
{
	AnimChannel out;
	out.init(allocator, src.kind, target_name, src.interp);
	if (src.keys.len() == 0) return out;

	List {AnimKeyframe} work;
	work.tinit(src.keys.len() + 4);
	work.push_all(src.keys.array_view());
	sort_keyframes_slice(work.array_view());

	float base_dur = src_duration;
	if (base_dur <= 0.0f && work.len() > 0) base_dur = work[^1].time;
	float scaled_dur = base_dur > 0.0f ? (base_dur / speed) : 0.0f;

	// Scale timestamps by `1 / speed` and Hermite tangents by `speed` to preserve curve shape.
	if (math::abs(speed - 1.0f) > 1e-6f)
	{
		float inv_speed = 1.0f / speed;
		foreach (&k : work)
		{
			k.time *= inv_speed;
			if (src.interp == CUBICSPLINE)
			{
				k.in_tangent = arr4_scale(k.in_tangent, speed);
				k.out_tangent = arr4_scale(k.out_tangent, speed);
			}
		}
	}

	if (loop && scaled_dur > 1e-5f)
	{
		apply_phase_shift(&work, src.kind, src.interp, scaled_dur, phase);
	}

	if (delay > 0.0f)
	{
		foreach (&k : work) k.time += delay;
	}

	if (space == RELATIVE)
	{
		switch (src.kind)
		{
			case NODE_TRANSLATION:
				foreach (&k : work)
				{
					k.value[0] += (float)rest_pos.x;
					k.value[1] += (float)rest_pos.y;
					k.value[2] += (float)rest_pos.z;
				}
			case NODE_ROTATION:
				Vec4d rq = kmath::quat_norm(rest_rot);
				foreach (&k : work)
				{
					Vec4d qk = { (double)k.value[0], (double)k.value[1], (double)k.value[2], (double)k.value[3] };
					Vec4d qout = kmath::quat_norm(kmath::quat_mul(rq, qk));
					k.value = { (float)qout.x, (float)qout.y, (float)qout.z, (float)qout.w };
					if (src.interp == CUBICSPLINE)
					{
						Vec4d tin = { (double)k.in_tangent[0], (double)k.in_tangent[1], (double)k.in_tangent[2], (double)k.in_tangent[3] };
						Vec4d tout = { (double)k.out_tangent[0], (double)k.out_tangent[1], (double)k.out_tangent[2], (double)k.out_tangent[3] };
						Vec4d rin = kmath::quat_mul(rq, tin);
						Vec4d rout = kmath::quat_mul(rq, tout);
						k.in_tangent = { (float)rin.x, (float)rin.y, (float)rin.z, (float)rin.w };
						k.out_tangent = { (float)rout.x, (float)rout.y, (float)rout.z, (float)rout.w };
					}
				}
			case NODE_SCALE:
				foreach (&k : work)
				{
					k.value[0] *= (float)rest_scale.x;
					k.value[1] *= (float)rest_scale.y;
					k.value[2] *= (float)rest_scale.z;
					if (src.interp == CUBICSPLINE)
					{
						k.in_tangent[0] *= (float)rest_scale.x;
						k.in_tangent[1] *= (float)rest_scale.y;
						k.in_tangent[2] *= (float)rest_scale.z;
						k.out_tangent[0] *= (float)rest_scale.x;
						k.out_tangent[1] *= (float)rest_scale.y;
						k.out_tangent[2] *= (float)rest_scale.z;
					}
				}
			case MAT_UV_OFFSET:
			case MAT_UV_SCALE:
			case MAT_UV_ROTATION:
			case MAT_BASE_COLOR:
			case MAT_ALPHA:
			case MAT_EMISSIVE_STRENGTH:
			case MAT_EMISSIVE_COLOR:
				break;
		}
	}

	if (src.kind == NODE_ROTATION) align_hemisphere_keys(work.array_view());
	out.keys.push_all(work.array_view());
	return out;
}

<*
 Repeat a looping channel `ch` across `[0, target_dur]` when `target_dur > track_dur + 1e-4`.
 Avoids duplicate timestamps at cycle boundaries while keeping the exact end key at `target_dur`.

 @param [&inout] ch : "Channel mutated in place"
 @param track_dur : "Single-cycle duration of `ch` in seconds"
 @param target_dur : "Target clip duration in seconds"
 @require ch.allocator != null : "AnimChannel not initialized"
 @require math::is_finite(track_dur) && math::is_finite(target_dur) : "Durations must be finite"

 @return "True when `target_dur / track_dur` is within `1e-3` of an integer (seamless loop), false on a non-integer loop seam"
*>
fn bool tile_channel_to_duration(AnimChannel* ch, float track_dur, float target_dur) => @pool()
{
	if (ch.keys.len() == 0 || track_dur <= 1e-5f || target_dur <= track_dur + 1e-4f) return true;

	AnimKeyframe[] base = alloc::new_array(tmem, AnimKeyframe, ch.keys.len());
	for (sz i = 0; i < ch.keys.len(); i++) base[i] = ch.keys[i];
	sort_keyframes_slice(base);

	double ratio = (double)target_dur / (double)track_dur;
	double nearest_int = math::round(ratio);
	bool seamless = nearest_int >= 1.0 && math::abs(ratio - nearest_int) <= 1e-3;
	sz full_cycles = seamless ? (sz)nearest_int : (sz)math::ceil(ratio);
	if (full_cycles < 1) full_cycles = 1;

	List {AnimKeyframe} tiled;
	tiled.tinit(base.len * full_cycles + 4);
	bool is_rot = ch.kind == NODE_ROTATION;
	float rot_sign = 1.0f;

	for (sz cyc = 0; cyc < full_cycles; cyc++)
	{
		float offset = (float)((double)cyc * (double)track_dur);
		if (cyc > 0 && is_rot && tiled.len() > 0)
		{
			if (arr4_dot(tiled[^1].value, arr4_scale(base[0].value, rot_sign)) < 0.0f)
			{
				rot_sign = -rot_sign;
			}
		}

		for (sz ki = 0; ki < base.len; ki++)
		{
			AnimKeyframe bk = base[ki];
			if (is_rot && rot_sign < 0.0f)
			{
				bk.value = arr4_scale(bk.value, -1.0f);
				bk.in_tangent = arr4_scale(bk.in_tangent, -1.0f);
				bk.out_tangent = arr4_scale(bk.out_tangent, -1.0f);
			}

			float t = offset + bk.time;
			bool is_seamless_final = seamless && cyc == full_cycles - 1 && ki == base.len - 1
				&& math::abs(bk.time - track_dur) <= 1e-4f;
			if (is_seamless_final)
			{
				t = target_dur;
			}
			else if (!seamless && t >= target_dur - 1e-4f)
			{
				break;
			}
			else if (seamless && t > target_dur + 1e-4f)
			{
				break;
			}
			else if (seamless && t >= target_dur - 1e-4f)
			{
				continue;
			}
			bk.time = t;

			if (tiled.len() > 0 && math::abs(t - tiled[^1].time) <= 1e-5f)
			{
				if (ch.interp == STEP)
				{
					bk.time = tiled[^1].time;
					tiled[^1] = bk;
					continue;
				}
				bool same_val = is_rot
					? math::abs(arr4_dot(tiled[^1].value, bk.value)) > 0.9999f
					: arr4_max_diff(tiled[^1].value, bk.value) <= 1e-4f;
				if (same_val)
				{
					tiled[^1].out_tangent = bk.out_tangent;
					continue;
				}
				float prev_t = tiled.len() >= 2 ? tiled[^2].time : 0.0f;
				float gap = tiled[^1].time - prev_t;
				if (gap > 2e-5f)
				{
					float nudge = math::min(1e-4f, 0.25f * gap);
					tiled[^1].time -= nudge;
					tiled[^1].out_tangent = {};
					bk.in_tangent = {};
				}
			}

			if (tiled.len() > 0 && bk.time < tiled[^1].time) bk.time = tiled[^1].time;
			tiled.push(bk);
		}
	}

	if (tiled.len() == 0 || tiled[^1].time < target_dur - 1e-4f)
	{
		double cyc_idx = math::floor((double)target_dur / (double)track_dur);
		float local_t = (float)((double)target_dur - cyc_idx * (double)track_dur);
		if (seamless || local_t <= 1e-5f) local_t = track_dur;

		float[4] end_val = sample_keyframes(base, ch.kind, ch.interp, local_t);
		float[4] end_tan = sample_keyframe_tangent(base, ch.kind, ch.interp, local_t);
		if (ch.interp == CUBICSPLINE && local_t >= track_dur - 1e-5f && base[base.len - 1].time >= track_dur - 1e-5f)
		{
			end_tan = base[base.len - 1].in_tangent;
		}
		if (is_rot && tiled.len() > 0 && arr4_dot(tiled[^1].value, end_val) < 0.0f)
		{
			end_val = arr4_scale(end_val, -1.0f);
			end_tan = arr4_scale(end_tan, -1.0f);
		}
		tiled.push({
			.time = target_dur,
			.value = end_val,
			.in_tangent = end_tan,
			.out_tangent = end_tan,
		});
	}
	else if (math::abs(tiled[^1].time - target_dur) <= 1e-4f)
	{
		tiled[^1].time = target_dur;
	}

	ch.keys.clear();
	ch.keys.push_all(tiled.array_view());
	return seamless;
}

<*
 Initialize an animation clip backed by `allocator`, copying `name`.

 @param [&out] self : "Clip to initialize"
 @param [&inout] allocator : "Owner allocator for `name` and `channels`"
 @param name : "Clip name (copied when non-empty)"
 @param duration : "Explicit duration in seconds (`0` auto-derives from max keyframe time)"
 @param loop : "True to wrap playback modulo duration"
 @require math::is_finite(duration) && duration >= 0.0f : "Duration must be finite and non-negative"
*>
fn void AnimClip.init(
	&self,
	Allocator allocator,
	String name = "",
	float duration = 0.0f,
	bool loop = false)
{
	*self = {};
	self.allocator = allocator;
	self.name = name.len > 0 ? name.copy(allocator) : "";
	self.duration = duration;
	self.loop = loop;
	self.channels.init(allocator);
}

<*
 Release `name` and every owned channel in `self`.

 @param [&inout] self : "Clip to free"
*>
fn void AnimClip.free(&self)
{
	if (self.allocator != null)
	{
		if (self.name.len > 0) alloc::free(self.allocator, self.name);
		foreach (&ch : self.channels) ch.free();
		self.channels.free();
	}
	*self = {};
}

<*
 Deep-copy `self` and all channels onto `allocator`.

 @param [&in] self : "Source animation clip"
 @param [&inout] allocator : "Owner allocator for the copy"

 @return "Independent deep copy"
*>
fn AnimClip AnimClip.clone(&self, Allocator allocator)
{
	AnimClip copy;
	copy.init(allocator, self.name, self.duration, self.loop);
	copy.generated = self.generated;
	copy.channels.reserve(self.channels.len());
	foreach (&ch : self.channels)
	{
		copy.channels.push(ch.clone(allocator));
	}
	return copy;
}

<*
 Append `ch` to `self.channels`, transferring ownership into `self`.

 Moves directly when `ch.allocator == self.allocator`; otherwise clones onto `self.allocator`
 and frees `ch`. Callers must not call `ch.free()` afterwards.

 @param [&inout] self : "Target animation clip"
 @param ch : "Owned channel moved into the clip"
 @require self.allocator != null : "AnimClip not initialized"
*>
fn void AnimClip.add_channel(&self, AnimChannel ch)
{
	if (ch.allocator == self.allocator)
	{
		self.channels.push(ch);
		return;
	}
	AnimChannel owned = ch.clone(self.allocator);
	ch.free();
	self.channels.push(owned);
}

<*
 Return the effective clip duration in seconds (`self.duration` if `> 0`, else max keyframe time).

 @param [&in] self : "Animation clip to inspect"

 @return "Non-negative duration in seconds"
*>
fn float AnimClip.effective_duration(&self)
{
	if (self.duration > 0.0f) return self.duration;
	float max_t = 0.0f;
	foreach (&ch : self.channels)
	{
		foreach (&k : ch.keys)
		{
			if (k.time > max_t) max_t = k.time;
		}
	}
	return max_t;
}

<*
 Map playback timestamp `t` into the clip domain: wraps modulo `effective_duration()` when
 `self.loop` is true, or clamps to `[0, effective_duration()]` when false.

 @param [&in] self : "Animation clip"
 @param t : "Playback time in seconds (finite)"
 @require math::is_finite(t) : "Playback time must be finite"

 @return "Wrapped or clamped timestamp in seconds"
*>
fn float AnimClip.wrap_time(&self, float t)
{
	float dur = self.effective_duration();
	if (dur <= 0.0f) return 0.0f;
	if (!self.loop) return math::clamp(t, 0.0f, dur);

	double td = (double)t;
	double dd = (double)dur;
	double wrapped = td - math::floor(td / dd) * dd;
	float res = (float)wrapped;
	if (res >= dur || res < 0.0f) res = 0.0f;
	return res;
}

<*
 Sample all `NODE_*` channels targeting `node_path` (matching hierarchical `node_path` first and
 falling back to `fallback_leaf` for channels whose target contains no `'/'`) at playback time `t`.

 @param [&in] self : "Animation clip to sample"
 @param node_path : "Hierarchical node path or leaf part/group name"
 @param t : "Playback time in seconds (wrapped/clamped via `wrap_time`)"
 @param fallback_leaf : "Optional leaf name fallback when `node_path` has parent prefixes"
 @require math::is_finite(t) : "Playback time must be finite"

 @return "Aggregated node TRS animation sample"
*>
fn SampledNodeTrs AnimClip.sample_node(&self, String node_path, float t, String fallback_leaf = "")
{
	float wt = self.wrap_time(t);
	SampledNodeTrs res = {
		.rotation = { 0.0f, 0.0f, 0.0f, 1.0f },
		.scale = { 1.0f, 1.0f, 1.0f },
	};
	bool exact_trans = false;
	bool exact_rot = false;
	bool exact_scale = false;

	foreach (&ch : self.channels)
	{
		if (ch.keys.len() == 0) continue;
		bool exact = ch.target_name == node_path;
		bool leaf_match = !exact && fallback_leaf.len > 0 && !ch.target_name.contains_char('/') && ch.target_name == fallback_leaf;
		if (!exact && !leaf_match) continue;

		switch (ch.kind)
		{
			case NODE_TRANSLATION:
				if (leaf_match && exact_trans) continue;
				float[4] v = ch.sample(wt);
				res.has_translation = true;
				res.translation = { v[0], v[1], v[2] };
				if (exact) exact_trans = true;
			case NODE_ROTATION:
				if (leaf_match && exact_rot) continue;
				float[4] v = ch.sample(wt);
				res.has_rotation = true;
				res.rotation = { v[0], v[1], v[2], v[3] };
				if (exact) exact_rot = true;
			case NODE_SCALE:
				if (leaf_match && exact_scale) continue;
				float[4] v = ch.sample(wt);
				res.has_scale = true;
				res.scale = { v[0], v[1], v[2] };
				if (exact) exact_scale = true;
			case MAT_UV_OFFSET:
			case MAT_UV_SCALE:
			case MAT_UV_ROTATION:
			case MAT_BASE_COLOR:
			case MAT_ALPHA:
			case MAT_EMISSIVE_STRENGTH:
			case MAT_EMISSIVE_COLOR:
				continue;
		}
	}
	return res;
}

<*
 Sample all `MAT_*` channels targeting `mat_name` at playback time `t`.

 @param [&in] self : "Animation clip to sample"
 @param mat_name : "Scene material name"
 @param t : "Playback time in seconds (wrapped/clamped via `wrap_time`)"
 @require math::is_finite(t) : "Playback time must be finite"

 @return "Aggregated material/UV animation sample"
*>
fn SampledMatAnim AnimClip.sample_material(&self, String mat_name, float t)
{
	float wt = self.wrap_time(t);
	SampledMatAnim res = {
		.uv_scale = { 1.0f, 1.0f },
		.base_color = { 1.0f, 1.0f, 1.0f, 1.0f },
		.alpha = 1.0f,
		.emissive_strength = 1.0f,
	};

	foreach (&ch : self.channels)
	{
		if (ch.target_name != mat_name || ch.keys.len() == 0) continue;
		switch (ch.kind)
		{
			case MAT_UV_OFFSET:
				float[4] v = ch.sample(wt);
				res.has_uv_offset = true;
				res.uv_offset = { v[0], v[1] };
			case MAT_UV_SCALE:
				float[4] v = ch.sample(wt);
				res.has_uv_scale = true;
				res.uv_scale = { v[0], v[1] };
			case MAT_UV_ROTATION:
				float[4] v = ch.sample(wt);
				res.has_uv_rot = true;
				res.uv_rot = v[0];
			case MAT_BASE_COLOR:
				float[4] v = ch.sample(wt);
				res.has_base_color = true;
				res.base_color = { v[0], v[1], v[2], v[3] };
			case MAT_ALPHA:
				float[4] v = ch.sample(wt);
				res.has_alpha = true;
				res.alpha = v[0];
			case MAT_EMISSIVE_STRENGTH:
				float[4] v = ch.sample(wt);
				res.has_emissive_strength = true;
				res.emissive_strength = v[0];
			case MAT_EMISSIVE_COLOR:
				float[4] v = ch.sample(wt);
				res.has_emissive_color = true;
				res.emissive_color = { v[0], v[1], v[2] };
			case NODE_TRANSLATION:
			case NODE_ROTATION:
			case NODE_SCALE:
				continue;
		}
	}
	return res;
}
