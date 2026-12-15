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
}

<* Property driven by an `AnimChannel`. *>
enum AnimTargetKind : char
{
	NODE_TRANSLATION,       // Vec3f meters in value[0..2]
	NODE_ROTATION,          // Vec4f unit quaternion {x, y, z, w} in value[0..3]
	NODE_SCALE,             // Vec3f scale factors in value[0..2]
	MAT_UV_OFFSET,          // Vec2f UV offset in value[0..1]
	MAT_UV_SCALE,           // Vec2f UV scale in value[0..1]
	MAT_UV_ROTATION,        // float radians in value[0]
	MAT_BASE_COLOR,         // Vec4f display sRGB RGB + alpha in value[0..3]
	MAT_ALPHA,              // float opacity [0, 1] in value[0]
	MAT_EMISSIVE_STRENGTH,  // float HDR strength >= 0 in value[0]
	MAT_EMISSIVE_COLOR,     // Vec3f display sRGB RGB in value[0..2]
}

<* Single keyframe sample at `time` seconds storing up to four float payload channels. *>
struct AnimKeyframe
{
	float time;     // timestamp in seconds
	float[4] value; // packed target payload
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
	List {AnimChannel} channels; // owned animation tracks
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

fn float[4] default_channel_value(AnimTargetKind kind) @local @inline
{
	switch (kind)
	{
		case NODE_ROTATION:         return { 0.0f, 0.0f, 0.0f, 1.0f };
		case NODE_SCALE:            return { 1.0f, 1.0f, 1.0f, 0.0f };
		case MAT_UV_SCALE:          return { 1.0f, 1.0f, 0.0f, 0.0f };
		case MAT_BASE_COLOR:        return { 1.0f, 1.0f, 1.0f, 1.0f };
		case MAT_ALPHA:             return { 1.0f, 0.0f, 0.0f, 0.0f };
		case MAT_EMISSIVE_STRENGTH: return { 1.0f, 0.0f, 0.0f, 0.0f };
		case NODE_TRANSLATION:
		case MAT_UV_OFFSET:
		case MAT_UV_ROTATION:
		case MAT_EMISSIVE_COLOR:    return { 0.0f, 0.0f, 0.0f, 0.0f };
	}
}

fn float[4] normalize_quat_arr(float[4] q) @local @inline
{
	double x = (double)q[0];
	double y = (double)q[1];
	double z = (double)q[2];
	double w = (double)q[3];
	double len_sq = x * x + y * y + z * z + w * w;
	if (len_sq <= 1e-20) return { 0.0f, 0.0f, 0.0f, 1.0f };
	double inv = 1.0 / math::sqrt(len_sq);
	return { (float)(x * inv), (float)(y * inv), (float)(z * inv), (float)(w * inv) };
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
	AnimKeyframe kf = { .time = time, .value = value };
	sz n = self.keys.len();
	if (n == 0 || time >= self.keys[n - 1].time)
	{
		self.keys.push(kf);
		return;
	}

	self.keys.push(kf);
	sz pos = n;
	while (pos > 0 && self.keys[pos - 1].time > time)
	{
		self.keys[pos] = self.keys[pos - 1];
		pos--;
	}
	self.keys[pos] = kf;
}

<*
 Stably sort `self.keys` in ascending `time` order.

 @param [&inout] self : "Channel whose keyframes are sorted in place"
 @require self.allocator != null : "AnimChannel not initialized"
*>
fn void AnimChannel.sort_keys(&self)
{
	sz n = self.keys.len();
	if (n <= 1) return;

	bool sorted = true;
	for (sz i = 1; i < n; i++)
	{
		if (self.keys[i].time < self.keys[i - 1].time)
		{
			sorted = false;
			break;
		}
	}
	if (sorted) return;

	// Stable insertion sort preserves relative order of duplicate timestamps.
	for (sz i = 1; i < n; i++)
	{
		AnimKeyframe key = self.keys[i];
		sz j = i;
		while (j > 0 && self.keys[j - 1].time > key.time)
		{
			self.keys[j] = self.keys[j - 1];
			j--;
		}
		self.keys[j] = key;
	}
}

<*
 Sample `self` at time `t` seconds, clamping outside `[keys[0].time, keys[^1].time]` and
 applying shortest-path slerp for `NODE_ROTATION` under `LINEAR` interpolation.

 @param [&in] self : "Channel to sample (keys must be sorted ascending)"
 @param t : "Sample timestamp in seconds (finite)"
 @require math::is_finite(t) : "Sample time must be finite"

 @return "Interpolated or stepped 4-float payload"
*>
fn float[4] AnimChannel.sample(&self, float t)
{
	sz n = self.keys.len();
	if (n == 0) return default_channel_value(self.kind);

	if (n == 1 || t <= self.keys[0].time)
	{
		float[4] v = self.keys[0].value;
		return self.kind == NODE_ROTATION ? normalize_quat_arr(v) : v;
	}
	if (t >= self.keys[n - 1].time)
	{
		float[4] v = self.keys[n - 1].value;
		return self.kind == NODE_ROTATION ? normalize_quat_arr(v) : v;
	}

	// Binary search invariant: keys[lo].time <= t < keys[hi].time.
	sz lo = 0;
	sz hi = n - 1;
	while (lo + 1 < hi)
	{
		sz mid = lo + (hi - lo) / 2;
		if (self.keys[mid].time <= t)
		{
			lo = mid;
		}
		else
		{
			hi = mid;
		}
	}

	AnimKeyframe k0 = self.keys[lo];
	if (self.interp == STEP)
	{
		return self.kind == NODE_ROTATION ? normalize_quat_arr(k0.value) : k0.value;
	}

	AnimKeyframe k1 = self.keys[hi];
	float dt = k1.time - k0.time;
	float u = dt > 0.0f ? math::clamp((t - k0.time) / dt, 0.0f, 1.0f) : 0.0f;

	if (self.kind == NODE_ROTATION)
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
 Sample all `NODE_*` channels targeting `part_name` at playback time `t`.

 @param [&in] self : "Animation clip to sample"
 @param part_name : "Scene part or group name"
 @param t : "Playback time in seconds (wrapped/clamped via `wrap_time`)"
 @require math::is_finite(t) : "Playback time must be finite"

 @return "Aggregated node TRS animation sample"
*>
fn SampledNodeTrs AnimClip.sample_node(&self, String part_name, float t)
{
	float wt = self.wrap_time(t);
	SampledNodeTrs res = {
		.rotation = { 0.0f, 0.0f, 0.0f, 1.0f },
		.scale = { 1.0f, 1.0f, 1.0f },
	};

	foreach (&ch : self.channels)
	{
		if (ch.target_name != part_name || ch.keys.len() == 0) continue;
		switch (ch.kind)
		{
			case NODE_TRANSLATION:
				float[4] v = ch.sample(wt);
				res.has_translation = true;
				res.translation = { v[0], v[1], v[2] };
			case NODE_ROTATION:
				float[4] v = ch.sample(wt);
				res.has_rotation = true;
				res.rotation = { v[0], v[1], v[2], v[3] };
			case NODE_SCALE:
				float[4] v = ch.sample(wt);
				res.has_scale = true;
				res.scale = { v[0], v[1], v[2] };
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
