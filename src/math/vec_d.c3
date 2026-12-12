<*
 Double-precision 3D math, transforms, bounds, color helpers, and deterministic RNG.

 The modeling kernel runs in `double[<3>]` so bevels, transforms, and CSG do not drift;
 baking, BVH, preview, and glTF export convert down to `float[<3>]` at the boundary.
*>
module kiln::kmath;

import std::math;
import std::math::vector;

excuse INVALID_HEX_COLOR, SINGULAR_MATRIX;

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
	double len_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
	if (len_sq <= 1e-30) return quat_identity();
	double inv = 1.0 / math::sqrt(len_sq);
	return { q.x * inv, q.y * inv, q.z * inv, q.w * inv };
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

fn int? hex_nibble(char ch) @private
{
	if (ch >= '0' && ch <= '9') return (int)(ch - '0');
	if (ch >= 'a' && ch <= 'f') return 10 + (int)(ch - 'a');
	if (ch >= 'A' && ch <= 'F') return 10 + (int)(ch - 'A');
	return INVALID_HEX_COLOR~;
}

<*
 Parse `#rgb`, `#rrggbb`, or `#rrggbbaa` into an sRGB `Vec4f` in `[0, 1]`.
 @param hex : "Color string starting with `#`"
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
			int r = (hex_nibble(body[0])! << 4) | hex_nibble(body[1])!;
			int g = (hex_nibble(body[2])! << 4) | hex_nibble(body[3])!;
			int b = (hex_nibble(body[4])! << 4) | hex_nibble(body[5])!;
			return { (float)r / 255.0f, (float)g / 255.0f, (float)b / 255.0f, 1.0f };
		case 8:
			int r = (hex_nibble(body[0])! << 4) | hex_nibble(body[1])!;
			int g = (hex_nibble(body[2])! << 4) | hex_nibble(body[3])!;
			int b = (hex_nibble(body[4])! << 4) | hex_nibble(body[5])!;
			int a = (hex_nibble(body[6])! << 4) | hex_nibble(body[7])!;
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
