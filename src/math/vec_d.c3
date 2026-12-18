<*
 Double-precision 3D math, transforms, bounds, color helpers, and deterministic RNG.

 The modeling kernel runs in `double[<3>]` so bevels, transforms, and CSG do not drift;
 baking, BVH, preview, and glTF export convert down to `float[<3>]` at the boundary.
*>
module kiln::kmath;

import std::math;
import std::math::vector;

excuse INVALID_HEX_COLOR;

alias Vec2d = double[<2>];
alias Vec3d = double[<3>];
alias Vec4d = double[<4>];
alias Vec2f = float[<2>];
alias Vec3f = float[<3>];
alias Vec4f = float[<4>];

<* Axis-aligned 3D bounding box in double precision. *>
struct Aabb3d
{
	Vec3d min;    // minimum corner when `valid` is true
	Vec3d max;    // maximum corner when `valid` is true
	bool valid;   // false until at least one point has been added
}

<* Column-major 4x4 double-precision transform matrix (m[col * 4 + row]). *>
struct Mat4d
{
	double[16] m;
}

<*
 Convert degrees to radians.
 @param deg : "Angle in degrees"
 @return "Angle in radians"
*>
fn double deg_to_rad(double deg) @inline => deg * (math::PI / 180.0);

<*
 Convert radians to degrees.
 @param rad : "Angle in radians"
 @return "Angle in degrees"
*>
fn double rad_to_deg(double rad) @inline => rad * (180.0 / math::PI);

<*
 Check that every component of `v` is finite (neither NaN nor infinite).

 @param v : "Vector to inspect"

 @return "True when x, y, and z are all finite"
*>
fn bool is_finite_vec3d(Vec3d v) @inline
{
	return math::is_finite(v.x) && math::is_finite(v.y) && math::is_finite(v.z);
}

<*
 Check that every component of `v` is finite (neither NaN nor infinite).

 @param v : "Vector to inspect"

 @return "True when x, y, and z are all finite"
*>
fn bool is_finite_vec3f(Vec3f v) @inline
{
	return math::is_finite(v.x) && math::is_finite(v.y) && math::is_finite(v.z);
}

<*
 Hermite smoothstep supporting both ascending (`edge0 < edge1`) and descending (`edge0 > edge1`) ramps.

 @param edge0 : "Lower or start edge"
 @param edge1 : "Upper or end edge"
 @param x : "Input value"

 @return "Smoothly clamped value in [0, 1]"
*>
fn double smoothstep_d(double edge0, double edge1, double x) @inline
{
	double denom = edge1 - edge0;
	if (math::abs(denom) < 1e-12) return x >= edge1 ? 1.0 : 0.0;
	double t = math::clamp((x - edge0) / denom, 0.0, 1.0);
	return t * t * (3.0 - 2.0 * t);
}

<*
 Convert a double-precision vector to single precision.
 @param v : "Double vector"
 @return "Single-precision vector"
*>
fn Vec3f vec3d_to_f(Vec3d v) @inline => (Vec3f){ (float)v.x, (float)v.y, (float)v.z };

<*
 Convert a single-precision vector to double precision.
 @param v : "Float vector"
 @return "Double-precision vector"
*>
fn Vec3d vec3f_to_d(Vec3f v) @inline => (Vec3d){ (double)v.x, (double)v.y, (double)v.z };

<*
 Safely normalize a vector, returning `{ 0, 0, 0 }` when its length is below `1e-15`.
 @param v : "Vector to normalize"
 @return "Unit vector or zero vector"
*>
fn Vec3d vec3d_safe_norm(Vec3d v) @inline
{
	double len_sq = v.dot(v);
	if (len_sq <= 1e-30) return { 0, 0, 0 };
	return v / math::sqrt(len_sq);
}

<*
 Safely normalize a float vector, returning `{ 0, 0, 0 }` when degenerate.
 @param v : "Vector to normalize"
 @return "Unit vector or zero vector"
*>
fn Vec3f vec3f_safe_norm(Vec3f v) @inline
{
	float len_sq = v.dot(v);
	if (len_sq <= 1e-20f) return { 0, 0, 0 };
	return v / math::sqrt(len_sq);
}

<*
 Build a right-handed orthonormal basis `(out_u, out_v)` perpendicular to `n` (`out_u x out_v == unit(n)`).

 @param n : "Surface normal (normalized internally; falls back to `+Y` if zero)"
 @param [&out] out_u : "First orthonormal tangent vector"
 @param [&out] out_v : "Second orthonormal tangent vector"
*>
fn void orthonormal_basis_d(Vec3d n, Vec3d* out_u, Vec3d* out_v)
{
	Vec3d unit_n = vec3d_safe_norm(n);
	if (unit_n.dot(unit_n) <= 0.5) unit_n = { 0.0, 1.0, 0.0 };
	Vec3d ref = math::abs(unit_n.y) < 0.9 ? (Vec3d){ 0.0, 1.0, 0.0 } : (Vec3d){ 1.0, 0.0, 0.0 };
	Vec3d u = vec3d_safe_norm(ref.cross(unit_n));
	Vec3d v = vec3d_safe_norm(unit_n.cross(u));
	*out_u = u;
	*out_v = v;
}

<*
 Build a deterministic fallback tangent `{ tx, ty, tz, 1.0 }` orthogonal to float normal `n`.

 @param n : "Surface normal"

 @return "Unit tangent vector with `+1` handedness sign"
*>
fn Vec4f fallback_tangent_f(Vec3f n) @inline
{
	Vec3f ref = math::abs(n.y) < 0.99f ? (Vec3f){ 0.0f, 1.0f, 0.0f } : (Vec3f){ 1.0f, 0.0f, 0.0f };
	Vec3f t = vec3f_safe_norm(ref.cross(n));
	if (t.dot(t) < 0.5f) t = { 1.0f, 0.0f, 0.0f };
	return { t.x, t.y, t.z, 1.0f };
}

<*
 Expand `self` to include point `p`.
 @param [&inout] self : "Bounding box to expand"
 @param p : "Point to include"
*>
fn void Aabb3d.expand(&self, Vec3d p)
{
	if (!self.valid)
	{
		self.min = p;
		self.max = p;
		self.valid = true;
		return;
	}
	if (p.x < self.min.x) self.min.x = p.x;
	if (p.y < self.min.y) self.min.y = p.y;
	if (p.z < self.min.z) self.min.z = p.z;
	if (p.x > self.max.x) self.max.x = p.x;
	if (p.y > self.max.y) self.max.y = p.y;
	if (p.z > self.max.z) self.max.z = p.z;
}

<*
 Merge another bounding box into `self`.
 @param [&inout] self : "Target bounding box"
 @param other : "Box to union"
*>
fn void Aabb3d.merge(&self, Aabb3d other)
{
	if (!other.valid) return;
	self.expand(other.min);
	self.expand(other.max);
}

<*
 Extent `(max - min)` of `self`, or `{ 0, 0, 0 }` when empty.
 @param self : "Bounding box"
 @return "Size along each axis"
*>
fn Vec3d Aabb3d.size(self) => self.valid ? (self.max - self.min) : (Vec3d){ 0, 0, 0 };

<*
 Center point of `self`, or `{ 0, 0, 0 }` when empty.
 @param self : "Bounding box"
 @return "Midpoint of min and max"
*>
fn Vec3d Aabb3d.center(self) => self.valid ? (self.min + self.max) * 0.5 : (Vec3d){ 0, 0, 0 };

<*
 Diagonal length of `self`, or `0` when empty.
 @param self : "Bounding box"
 @return "Euclidean diagonal length"
*>
fn double Aabb3d.diagonal(self)
{
	if (!self.valid) return 0.0;
	Vec3d s = self.max - self.min;
	return math::sqrt(s.dot(s));
}

<*
 Test whether `self` overlaps `other` when expanded by `pad` along each axis.

 @param [&in] self : "First bounding box"
 @param other : "Second bounding box"
 @param pad : "Tolerance padding added around `self` in meters"

 @return "True when both boxes are valid and overlap within `pad`"
*>
fn bool Aabb3d.overlaps_padded(&self, Aabb3d other, double pad) @inline
{
	if (!self.valid || !other.valid) return false;
	return self.max.x + pad >= other.min.x && self.min.x - pad <= other.max.x
		&& self.max.y + pad >= other.min.y && self.min.y - pad <= other.max.y
		&& self.max.z + pad >= other.min.z && self.min.z - pad <= other.max.z;
}

<*
 Test whether point `p` lies inside `self` (optionally expanded by `pad` along each axis).

 @param [&in] self : "Bounding box"
 @param p : "Query point"
 @param pad : "Optional padding tolerance in meters (default `0.0`)"

 @return "True when `self` is valid and contains `p` within `pad`"
*>
fn bool Aabb3d.contains_point(&self, Vec3d p, double pad = 0.0) @inline
{
	if (!self.valid) return false;
	return p.x >= self.min.x - pad && p.x <= self.max.x + pad
		&& p.y >= self.min.y - pad && p.y <= self.max.y + pad
		&& p.z >= self.min.z - pad && p.z <= self.max.z + pad;
}

<*
 Squared Euclidean distance from point `p` to `self` (`0` inside, `double::max` when empty).

 @param [&in] self : "Bounding box"
 @param p : "Query point"

 @return "Squared distance to the nearest point on or inside `self`"
*>
fn double Aabb3d.point_dist_sq(&self, Vec3d p) @inline
{
	if (!self.valid) return double::max;
	double dx = p.x < self.min.x ? self.min.x - p.x : (p.x > self.max.x ? p.x - self.max.x : 0.0);
	double dy = p.y < self.min.y ? self.min.y - p.y : (p.y > self.max.y ? p.y - self.max.y : 0.0);
	double dz = p.z < self.min.z ? self.min.z - p.z : (p.z > self.max.z ? p.z - self.max.z : 0.0);
	return dx * dx + dy * dy + dz * dz;
}

<*
 Build the 4x4 identity matrix.
 @return "Identity transform"
*>
fn Mat4d mat4d_identity()
{
	return (Mat4d){
		.m = {
			1, 0, 0, 0,
			0, 1, 0, 0,
			0, 0, 1, 0,
			0, 0, 0, 1,
		}
	};
}

<*
 Build a translation matrix.
 @param t : "Translation offset"
 @return "Translation matrix"
*>
fn Mat4d mat4d_translate(Vec3d t)
{
	Mat4d r = mat4d_identity();
	r.m[12] = t.x;
	r.m[13] = t.y;
	r.m[14] = t.z;
	return r;
}

<*
 Build a non-uniform scale matrix.
 @param s : "Scale factors per axis"
 @return "Scale matrix"
*>
fn Mat4d mat4d_scale(Vec3d s)
{
	Mat4d r = mat4d_identity();
	r.m[0] = s.x;
	r.m[5] = s.y;
	r.m[10] = s.z;
	return r;
}

<*
 Build a rotation matrix around the +X axis.
 @param rad : "Angle in radians"
 @return "Rotation matrix"
*>
fn Mat4d mat4d_rotate_x(double rad)
{
	double c = math::cos(rad);
	double s = math::sin(rad);
	Mat4d r = mat4d_identity();
	r.m[5] = c;
	r.m[6] = s;
	r.m[9] = -s;
	r.m[10] = c;
	return r;
}

<*
 Build a rotation matrix around the +Y axis.
 @param rad : "Angle in radians"
 @return "Rotation matrix"
*>
fn Mat4d mat4d_rotate_y(double rad)
{
	double c = math::cos(rad);
	double s = math::sin(rad);
	Mat4d r = mat4d_identity();
	r.m[0] = c;
	r.m[2] = -s;
	r.m[8] = s;
	r.m[10] = c;
	return r;
}

<*
 Build a rotation matrix around the +Z axis.
 @param rad : "Angle in radians"
 @return "Rotation matrix"
*>
fn Mat4d mat4d_rotate_z(double rad)
{
	double c = math::cos(rad);
	double s = math::sin(rad);
	Mat4d r = mat4d_identity();
	r.m[0] = c;
	r.m[1] = s;
	r.m[4] = -s;
	r.m[5] = c;
	return r;
}

<*
 Build an intrinsic XYZ / extrinsic ZYX Euler rotation matrix (`Rz * Ry * Rx`) from degrees.
 @param deg : "Euler angles `(rx, ry, rz)` in degrees"
 @return "Combined rotation matrix"
*>
fn Mat4d mat4d_rotate_euler_deg(Vec3d deg)
{
	Mat4d rx = mat4d_rotate_x(deg_to_rad(deg.x));
	Mat4d ry = mat4d_rotate_y(deg_to_rad(deg.y));
	Mat4d rz = mat4d_rotate_z(deg_to_rad(deg.z));
	return rz.mul(ry).mul(rx);
}

<*
 Multiply two 4x4 column-major matrices (`self * b`).
 @param self : "Left matrix"
 @param b : "Right matrix"
 @return "Product matrix"
*>
fn Mat4d Mat4d.mul(self, Mat4d b)
{
	Mat4d out;
	for (sz col = 0; col < 4; col++)
	{
		for (sz row = 0; row < 4; row++)
		{
			out.m[col * 4 + row] =
				self.m[0 * 4 + row] * b.m[col * 4 + 0] +
				self.m[1 * 4 + row] * b.m[col * 4 + 1] +
				self.m[2 * 4 + row] * b.m[col * 4 + 2] +
				self.m[3 * 4 + row] * b.m[col * 4 + 3];
		}
	}
	return out;
}

<*
 Transform a 3D point (`w = 1`) by `self`.
 @param self : "Transform matrix"
 @param p : "Input point"
 @return "Transformed point"
*>
fn Vec3d Mat4d.mul_point(self, Vec3d p) @inline
{
	return {
		self.m[0] * p.x + self.m[4] * p.y + self.m[8]  * p.z + self.m[12],
		self.m[1] * p.x + self.m[5] * p.y + self.m[9]  * p.z + self.m[13],
		self.m[2] * p.x + self.m[6] * p.y + self.m[10] * p.z + self.m[14],
	};
}

<*
 Transform a 3D direction (`w = 0`) by the upper 3x3 of `self`.
 @param self : "Transform matrix"
 @param d : "Input direction"
 @return "Transformed direction"
*>
fn Vec3d Mat4d.mul_dir(self, Vec3d d) @inline
{
	return {
		self.m[0] * d.x + self.m[4] * d.y + self.m[8]  * d.z,
		self.m[1] * d.x + self.m[5] * d.y + self.m[9]  * d.z,
		self.m[2] * d.x + self.m[6] * d.y + self.m[10] * d.z,
	};
}

<*
 Transform a surface normal by the inverse-transpose of the upper 3x3 of `self` and renormalize.
 Handles non-uniform scale and orientation-reversing reflections cleanly.
 @param self : "Transform matrix"
 @param n : "Input surface normal"
 @return "Transformed unit normal (or zero vector if degenerate)"
*>
fn Vec3d Mat4d.mul_normal(self, Vec3d n) @inline
{
	Vec3d c0 = { self.m[0], self.m[1], self.m[2] };
	Vec3d c1 = { self.m[4], self.m[5], self.m[6] };
	Vec3d c2 = { self.m[8], self.m[9], self.m[10] };
	Vec3d k0 = c1.cross(c2);
	Vec3d k1 = c2.cross(c0);
	Vec3d k2 = c0.cross(c1);
	Vec3d out = k0 * n.x + k1 * n.y + k2 * n.z;
	if (c0.dot(k0) < 0.0) out = -out;
	return vec3d_safe_norm(out);
}

<*
 Check whether `self` is exact identity (zero translation, identity linear 3x3).
 @param self : "Transform matrix"
 @return "True when `self` equals the 4x4 identity matrix"
*>
fn bool Mat4d.is_identity(self) @inline
{
	return self.m[0] == 1.0 && self.m[1] == 0.0 && self.m[2] == 0.0 && self.m[3] == 0.0
		&& self.m[4] == 0.0 && self.m[5] == 1.0 && self.m[6] == 0.0 && self.m[7] == 0.0
		&& self.m[8] == 0.0 && self.m[9] == 0.0 && self.m[10] == 1.0 && self.m[11] == 0.0
		&& self.m[12] == 0.0 && self.m[13] == 0.0 && self.m[14] == 0.0 && self.m[15] == 1.0;
}

<*
 Return the unit identity quaternion `{ x, y, z, w } = { 0, 0, 0, 1 }`.
 @return "Identity quaternion"
*>
fn Vec4d quat_identity() @inline => { 0.0, 0.0, 0.0, 1.0 };

<*
 Normalize a quaternion `{ x, y, z, w }`, returning identity if near-zero.
 @param q : "Input quaternion"
 @return "Unit quaternion"
*>
fn Vec4d quat_norm(Vec4d q) @inline
{
	double len_sq = q.dot(q);
	if (len_sq <= 1e-30) return quat_identity();
	return q / math::sqrt(len_sq);
}

<*
 Multiply two quaternions (`a * b`) using `{ x, y, z, w }` component order.
 @param a : "Left quaternion"
 @param b : "Right quaternion"
 @return "Hamilton product `a * b`"
*>
fn Vec4d quat_mul(Vec4d a, Vec4d b) @inline
{
	return {
		a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
		a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
		a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
		a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
	};
}

<*
 Build a unit quaternion `{ x, y, z, w }` from intrinsic XYZ Euler angles in degrees (`Rz * Ry * Rx`),
 matching `mat4d_rotate_euler_deg`.
 @param deg : "Euler angles `(rx, ry, rz)` in degrees"
 @return "Unit rotation quaternion"
*>
fn Vec4d quat_from_euler_deg(Vec3d deg)
{
	double hx = deg_to_rad(deg.x) * 0.5;
	double hy = deg_to_rad(deg.y) * 0.5;
	double hz = deg_to_rad(deg.z) * 0.5;
	Vec4d qx = { math::sin(hx), 0.0, 0.0, math::cos(hx) };
	Vec4d qy = { 0.0, math::sin(hy), 0.0, math::cos(hy) };
	Vec4d qz = { 0.0, 0.0, math::sin(hz), math::cos(hz) };
	return quat_norm(quat_mul(quat_mul(qz, qy), qx));
}

<*
 Rotate a 3D vector by unit quaternion `q = { x, y, z, w }`.
 @param q : "Unit rotation quaternion"
 @param v : "Input 3D vector"
 @return "Rotated 3D vector"
*>
fn Vec3d quat_rotate_vec3d(Vec4d q, Vec3d v) @inline
{
	Vec3d u = { q.x, q.y, q.z };
	Vec3d t = u.cross(v) * 2.0;
	return v + t * q.w + u.cross(t);
}

<*
 Build a unit quaternion `{ x, y, z, w }` whose columns map local `(+X, +Y, +Z)` to
 the right-handed orthonormal basis `(right, up, forward)`.
 @param right : "World-space local +X direction"
 @param up : "World-space local +Y direction"
 @param forward : "World-space local +Z direction"
 @return "Unit rotation quaternion"
*>
fn Vec4d quat_from_basis(Vec3d right, Vec3d up, Vec3d forward)
{
	Vec3d u = vec3d_safe_norm(up);
	if (u.dot(u) <= 0.5) u = { 0.0, 1.0, 0.0 };
	Vec3d f = vec3d_safe_norm(forward - u * u.dot(forward));
	if (f.dot(f) <= 0.5)
	{
		Vec3d r0 = vec3d_safe_norm(right - u * u.dot(right));
		if (r0.dot(r0) > 0.5)
		{
			f = vec3d_safe_norm(r0.cross(u));
		}
		else
		{
			Vec3d ref = math::abs(u.z) < 0.9 ? (Vec3d){ 0.0, 0.0, 1.0 } : (Vec3d){ 1.0, 0.0, 0.0 };
			f = vec3d_safe_norm(ref - u * u.dot(ref));
		}
	}
	Vec3d r = vec3d_safe_norm(u.cross(f));
	f = vec3d_safe_norm(r.cross(u));

	double m00 = r.x;
	double m10 = r.y;
	double m20 = r.z;
	double m01 = u.x;
	double m11 = u.y;
	double m21 = u.z;
	double m02 = f.x;
	double m12 = f.y;
	double m22 = f.z;

	double trace = m00 + m11 + m22;
	Vec4d q;
	if (trace > 0.0)
	{
		double s = 0.5 / math::sqrt(trace + 1.0);
		q = { (m21 - m12) * s, (m02 - m20) * s, (m10 - m01) * s, 0.25 / s };
	}
	else if (m00 > m11 && m00 > m22)
	{
		double s = 2.0 * math::sqrt(math::max(1.0 + m00 - m11 - m22, 1e-30));
		q = { 0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s };
	}
	else if (m11 > m22)
	{
		double s = 2.0 * math::sqrt(math::max(1.0 + m11 - m00 - m22, 1e-30));
		q = { (m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s };
	}
	else
	{
		double s = 2.0 * math::sqrt(math::max(1.0 + m22 - m00 - m11, 1e-30));
		q = { (m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s };
	}
	return quat_norm(q);
}

<*
 Convert a unit quaternion `{ x, y, z, w }` to intrinsic XYZ Euler angles `(rx, ry, rz)`
 in degrees matching `quat_from_euler_deg` (`Rz * Ry * Rx`).
 @param q : "Rotation quaternion"
 @return "Euler angles `(rx, ry, rz)` in degrees"
*>
fn Vec3d quat_to_euler_deg(Vec4d q)
{
	Vec4d nq = quat_norm(q);
	double x = nq.x;
	double y = nq.y;
	double z = nq.z;
	double w = nq.w;
	double xx = x * x;
	double yy = y * y;
	double zz = z * z;
	double r20 = 2.0 * (x * z - w * y);
	double sy = math::clamp(-r20, -1.0, 1.0);
	double ry = math::asin(sy);

	double rx;
	double rz;
	if (math::abs(r20) < 0.999999)
	{
		double r21 = 2.0 * (y * z + w * x);
		double r22 = 1.0 - 2.0 * (xx + yy);
		double r10 = 2.0 * (x * y + w * z);
		double r00 = 1.0 - 2.0 * (yy + zz);
		rx = math::atan2(r21, r22);
		rz = math::atan2(r10, r00);
	}
	else
	{
		double r01 = 2.0 * (x * y - w * z);
		double r11 = 1.0 - 2.0 * (xx + zz);
		rx = 0.0;
		rz = math::atan2(-r01, r11);
	}
	return { rad_to_deg(rx), rad_to_deg(ry), rad_to_deg(rz) };
}

<*
 Shortest-arc spherical linear interpolation between unit quaternions `a` and `b`.
 @param a : "Start quaternion"
 @param b : "End quaternion"
 @param t : "Blend factor clamped to `[0, 1]`"
 @return "Interpolated unit quaternion"
*>
fn Vec4d quat_slerp(Vec4d a, Vec4d b, double t)
{
	Vec4d qa = quat_norm(a);
	Vec4d qb = quat_norm(b);
	double u = math::clamp(t, 0.0, 1.0);
	double d = qa.dot(qb);
	if (d < 0.0)
	{
		qb = -qb;
		d = -d;
	}
	if (d > 0.9995)
	{
		return quat_norm(qa + (qb - qa) * u);
	}
	double theta = math::acos(math::clamp(d, -1.0, 1.0));
	double sin_t = math::sin(theta);
	double w0 = math::sin((1.0 - u) * theta) / sin_t;
	double w1 = math::sin(u * theta) / sin_t;
	return quat_norm(qa * w0 + qb * w1);
}

<*
 Compose a column-major 4x4 transform matrix `T * R * S` from glTF TRS components.
 @param t : "Translation in meters"
 @param q : "Unit rotation quaternion `{ x, y, z, w }`"
 @param s : "Non-uniform scale factors"
 @return "Combined 4x4 transform matrix"
*>
fn Mat4d mat4d_from_trs(Vec3d t, Vec4d q, Vec3d s)
{
	Vec4d nq = quat_norm(q);
	double x = nq.x;
	double y = nq.y;
	double z = nq.z;
	double w = nq.w;
	double xx = x * x;
	double yy = y * y;
	double zz = z * z;
	double xy = x * y;
	double xz = x * z;
	double yz = y * z;
	double wx = w * x;
	double wy = w * y;
	double wz = w * z;

	return (Mat4d){
		.m = {
			(1.0 - 2.0 * (yy + zz)) * s.x,
			(2.0 * (xy + wz)) * s.x,
			(2.0 * (xz - wy)) * s.x,
			0.0,
			(2.0 * (xy - wz)) * s.y,
			(1.0 - 2.0 * (xx + zz)) * s.y,
			(2.0 * (yz + wx)) * s.y,
			0.0,
			(2.0 * (xz + wy)) * s.z,
			(2.0 * (yz - wx)) * s.z,
			(1.0 - 2.0 * (xx + yy)) * s.z,
			0.0,
			t.x,
			t.y,
			t.z,
			1.0,
		}
	};
}

<*
 Determinant of the upper 3x3 linear part of `self`. Negative means orientation-reversing mirror.
 @param self : "Transform matrix"
 @return "3x3 determinant"
*>
fn double Mat4d.det3(self) @inline
{
	double a = self.m[0];
	double b = self.m[4];
	double c = self.m[8];
	double d = self.m[1];
	double e = self.m[5];
	double f = self.m[9];
	double g = self.m[2];
	double h = self.m[6];
	double i = self.m[10];
	return a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
}

<*
 Convert a single sRGB channel `[0, 1]` to linear light.
 @param c : "sRGB value"
 @return "Linear light value"
*>
fn float srgb_to_linear(float c) @inline
{
	float x = math::clamp(c, 0.0f, 1.0f);
	if (x <= 0.04045f) return x / 12.92f;
	return math::pow((x + 0.055f) / 1.055f, 2.4f);
}

<*
 Convert a linear light channel `[0, 1]` to sRGB.
 @param c : "Linear value"
 @return "sRGB value"
*>
fn float linear_to_srgb(float c) @inline
{
	float x = math::clamp(c, 0.0f, 1.0f);
	if (x <= 0.0031308f) return x * 12.92f;
	return 1.055f * math::pow(x, 1.0f / 2.4f) - 0.055f;
}

fn int? hex_nibble(char ch) @local
{
	if (ch >= '0' && ch <= '9') return (int)(ch - '0');
	if (ch >= 'a' && ch <= 'f') return 10 + (int)(ch - 'a');
	if (ch >= 'A' && ch <= 'F') return 10 + (int)(ch - 'A');
	return INVALID_HEX_COLOR~;
}

<*
 Decode two adjacent hex digits at `body[i..i+1]` into a byte value `[0, 255]`.

 @param [in] body : "Hex digit string"
 @param i : "Starting index of the two-digit byte"
*>
fn int? hex_byte(String body, sz i) @local
{
	int hi = hex_nibble(body[i])!;
	int lo = hex_nibble(body[i + 1])!;
	return (hi << 4) | lo;
}

<*
 Parse `#rgb`, `#rrggbb`, or `#rrggbbaa` into an sRGB `Vec4f` in `[0, 1]`.

 @param [in] hex : "Color string starting with `#`"

 @return "Parsed sRGB color with alpha"
 @return? INVALID_HEX_COLOR
*>
fn Vec4f? parse_hex_color(String hex)
{
	if (hex.len < 4 || hex[0] != '#') return INVALID_HEX_COLOR~;
	String body = hex[1..];
	switch (body.len)
	{
		case 3:
			int r = hex_nibble(body[0])!;
			int g = hex_nibble(body[1])!;
			int b = hex_nibble(body[2])!;
			return { (float)(r * 17) / 255.0f, (float)(g * 17) / 255.0f, (float)(b * 17) / 255.0f, 1.0f };
		case 6:
			int r = hex_byte(body, 0)!;
			int g = hex_byte(body, 2)!;
			int b = hex_byte(body, 4)!;
			return { (float)r / 255.0f, (float)g / 255.0f, (float)b / 255.0f, 1.0f };
		case 8:
			int r = hex_byte(body, 0)!;
			int g = hex_byte(body, 2)!;
			int b = hex_byte(body, 4)!;
			int a = hex_byte(body, 6)!;
			return { (float)r / 255.0f, (float)g / 255.0f, (float)b / 255.0f, (float)a / 255.0f };
		default:
			return INVALID_HEX_COLOR~;
	}
}

<*
 SplitMix64 mixing step for stateless deterministic hashing.
 @param x : "64-bit input state"
 @return "Mixed 64-bit integer"
*>
fn ulong splitmix64(ulong x) @inline
{
	ulong z = x + 0x9e3779b97f4a7c15;
	z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9;
	z = (z ^ (z >> 27)) * 0x94d049bb133111eb;
	return z ^ (z >> 31);
}

<*
 Stateless deterministic pseudo-random number in `[0, 1)` fixed by `(index, seed)`.
 @param index : "Whole-number sample index"
 @param seed : "Whole-number seed"
 @return "Uniform double in [0, 1)"
*>
fn double det_rand(long index, long seed = 0) @inline
{
	ulong h = splitmix64((ulong)index ^ splitmix64((ulong)seed));
	// Top 53 bits map evenly onto [0, 1) in IEEE-754 double precision.
	return (double)(h >> 11) * (1.0 / 9007199254740992.0);
}

<*
 Compute the principal unit eigenvector of a symmetric 3x3 covariance matrix via cyclic Jacobi rotations.

 @param sym_cov : "Upper triangle `{ cxx, cxy, cxz, cyy, cyz, czz }` of the covariance matrix"

 @return "Unit eigenvector corresponding to the largest eigenvalue"
 @return? NOT_FOUND
*>
fn Vec3d? jacobi_principal_axis(double[6] sym_cov)
{
	foreach (x : sym_cov)
	{
		if (!math::is_finite(x)) return NOT_FOUND~;
	}

	double[3][3] a = {
		{ sym_cov[0], sym_cov[1], sym_cov[2] },
		{ sym_cov[1], sym_cov[3], sym_cov[4] },
		{ sym_cov[2], sym_cov[4], sym_cov[5] },
	};
	double[3][3] v = {
		{ 1.0, 0.0, 0.0 },
		{ 0.0, 1.0, 0.0 },
		{ 0.0, 0.0, 1.0 },
	};

	const int[3] PAIR_P = { 0, 0, 1 };
	const int[3] PAIR_Q = { 1, 2, 2 };

	for (int sweep = 0; sweep < 20; sweep++)
	{
		for (int pair = 0; pair < 3; pair++)
		{
			int p = PAIR_P[pair];
			int q = PAIR_Q[pair];
			double g = a[p][q];
			if (math::abs(g) <= 1e-24) continue;

			double tau = (a[q][q] - a[p][p]) / (2.0 * g);
			double t = tau >= 0.0
				? 1.0 / (tau + math::sqrt(1.0 + tau * tau))
				: -1.0 / (-tau + math::sqrt(1.0 + tau * tau));
			double c = 1.0 / math::sqrt(1.0 + t * t);
			double s = t * c;

			a[p][p] -= t * g;
			a[q][q] += t * g;
			a[p][q] = 0.0;
			a[q][p] = 0.0;

			for (int r = 0; r < 3; r++)
			{
				if (r == p || r == q) continue;
				double arp = a[r][p];
				double arq = a[r][q];
				double np = c * arp - s * arq;
				double nq = s * arp + c * arq;
				a[r][p] = np;
				a[p][r] = np;
				a[r][q] = nq;
				a[q][r] = nq;
			}

			for (int r = 0; r < 3; r++)
			{
				double vrp = v[r][p];
				double vrq = v[r][q];
				v[r][p] = c * vrp - s * vrq;
				v[r][q] = s * vrp + c * vrq;
			}
		}
	}

	int best = 0;
	if (a[1][1] > a[best][best]) best = 1;
	if (a[2][2] > a[best][best]) best = 2;
	if (a[best][best] <= 1e-18) return NOT_FOUND~;

	Vec3d axis = vec3d_safe_norm({ v[0][best], v[1][best], v[2][best] });
	if (axis.dot(axis) <= 0.5) return NOT_FOUND~;
	return axis;
}

<*
 Evaluate a centripetal (`alpha = 0.5`) Catmull-Rom spline segment between `p1` and `p2`.

 @param p0 : "Control point preceding `p1`"
 @param p1 : "Segment start point (`t == 0`)"
 @param p2 : "Segment end point (`t == 1`)"
 @param p3 : "Control point following `p2`"
 @param t : "Local segment parameter in `[0, 1]`"

 @return "Interpolated point along the curve"
*>
fn Vec3d catmull_rom_centripetal(Vec3d p0, Vec3d p1, Vec3d p2, Vec3d p3, double t)
{
	double dist12 = (p2 - p1).length();
	if (dist12 <= 1e-15) return p1;

	double d12 = math::sqrt(dist12);
	double dist01 = (p1 - p0).length();
	double dist23 = (p3 - p2).length();
	double d01 = dist01 > 1e-15 ? math::sqrt(dist01) : d12;
	double d23 = dist23 > 1e-15 ? math::sqrt(dist23) : d12;

	double t0 = 0.0;
	double t1 = d01;
	double t2 = t1 + d12;
	double t3 = t2 + d23;
	double k = t1 + t * d12;

	Vec3d a1 = p0 * ((t1 - k) / (t1 - t0)) + p1 * ((k - t0) / (t1 - t0));
	Vec3d a2 = p1 * ((t2 - k) / (t2 - t1)) + p2 * ((k - t1) / (t2 - t1));
	Vec3d a3 = p2 * ((t3 - k) / (t3 - t2)) + p3 * ((k - t2) / (t3 - t2));

	Vec3d b1 = a1 * ((t2 - k) / (t2 - t0)) + a2 * ((k - t0) / (t2 - t0));
	Vec3d b2 = a2 * ((t3 - k) / (t3 - t1)) + a3 * ((k - t1) / (t3 - t1));

	return b1 * ((t2 - k) / (t2 - t1)) + b2 * ((k - t1) / (t2 - t1));
}

<*
 Parallel-transport unit normal `prev_n` from unit tangent `prev_t` onto `cur_t` via Rodrigues rotation.

 @param prev_n : "Previous frame unit normal"
 @param prev_t : "Previous frame unit tangent"
 @param cur_t : "Current frame unit tangent"

 @return "Minimal-twist unit normal orthogonal to `cur_t`"
*>
fn Vec3d transport_normal(Vec3d prev_n, Vec3d prev_t, Vec3d cur_t)
{
	Vec3d v = prev_t.cross(cur_t);
	double sin_a = v.length();
	double cos_a = math::clamp(prev_t.dot(cur_t), -1.0, 1.0);

	Vec3d n_rot = prev_n;
	if (sin_a > 1e-12)
	{
		Vec3d u = v / sin_a;
		n_rot = prev_n * cos_a
			+ u.cross(prev_n) * sin_a
			+ u * (u.dot(prev_n) * (1.0 - cos_a));
	}

	Vec3d ortho = vec3d_safe_norm(n_rot - cur_t * cur_t.dot(n_rot));
	if (ortho.length_sq() > 0.5) return ortho;

	// Fallback uses +Y (or +Z when near vertical) so parallel transport stays X-mirror symmetric.
	Vec3d ref = math::abs(cur_t.y) < 0.9 ? (Vec3d){ 0, 1, 0 } : (Vec3d){ 0, 0, 1 };
	return vec3d_safe_norm(ref - cur_t * cur_t.dot(ref));
}

<* Closest point query result on a 3D triangle. *>
struct ClosestTriHit
{
	<* Nearest point on or inside the triangle. *>
	Vec3d point;
	<* Barycentric weights `{ u, v, w }` for vertices `(a, b, c)` summing to 1. *>
	Vec3d bary;
	<* Squared Euclidean distance from the query point to `point`. *>
	double dist_sq;
}

fn ClosestTriHit make_tri_hit(Vec3d query, Vec3d point, Vec3d bary) @local @inline
{
	Vec3d d = query - point;
	return { point, bary, d.dot(d) };
}

<*
 Find the closest point on triangle `(a, b, c)` to `p` using Ericson's Voronoi-region algorithm.

 @param p : "Query point"
 @param a : "First triangle vertex"
 @param b : "Second triangle vertex"
 @param c : "Third triangle vertex"

 @return "Closest point, barycentric weights, and squared distance"
*>
fn ClosestTriHit closest_point_tri(Vec3d p, Vec3d a, Vec3d b, Vec3d c)
{
	Vec3d ab = b - a;
	Vec3d ac = c - a;
	Vec3d ap = p - a;
	double d1 = ab.dot(ap);
	double d2 = ac.dot(ap);
	if (d1 <= 0.0 && d2 <= 0.0) return make_tri_hit(p, a, { 1.0, 0.0, 0.0 });

	Vec3d bp = p - b;
	double d3 = ab.dot(bp);
	double d4 = ac.dot(bp);
	if (d3 >= 0.0 && d4 <= d3) return make_tri_hit(p, b, { 0.0, 1.0, 0.0 });

	double vc = d1 * d4 - d3 * d2;
	if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0)
	{
		double denom_ab = d1 - d3;
		double v = denom_ab > 1e-30 ? d1 / denom_ab : 0.0;
		return make_tri_hit(p, a + ab * v, { 1.0 - v, v, 0.0 });
	}

	Vec3d cp = p - c;
	double d5 = ab.dot(cp);
	double d6 = ac.dot(cp);
	if (d6 >= 0.0 && d5 <= d6) return make_tri_hit(p, c, { 0.0, 0.0, 1.0 });

	double vb = d5 * d2 - d1 * d6;
	if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0)
	{
		double denom_ac = d2 - d6;
		double w = denom_ac > 1e-30 ? d2 / denom_ac : 0.0;
		return make_tri_hit(p, a + ac * w, { 1.0 - w, 0.0, w });
	}

	double va = d3 * d6 - d5 * d4;
	if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0)
	{
		double d43 = d4 - d3;
		double denom_bc = d43 + (d5 - d6);
		double w = denom_bc > 1e-30 ? d43 / denom_bc : 0.0;
		return make_tri_hit(p, b + (c - b) * w, { 0.0, 1.0 - w, w });
	}

	double sum = va + vb + vc;
	if (sum <= 1e-30)
	{
		return make_tri_hit(p, (a + b + c) * (1.0 / 3.0), { 1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0 });
	}
	double denom = 1.0 / sum;
	double v = vb * denom;
	double w = vc * denom;
	return make_tri_hit(p, a + ab * v + ac * w, { 1.0 - v - w, v, w });
}
