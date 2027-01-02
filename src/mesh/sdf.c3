<*
 Signed Distance Field (SDF) organic sculpting graph and watertight mesh extractor.

 Evaluates analytic primitives, smooth/sharp CSG combinators, and spatial modifiers in
 native right-handed Y-up space (`1.0 = 1m`). Extracts guaranteed closed 2-manifold
 triangle meshes via coarse block-culled Kuhn 6-tetrahedra Marching Tetrahedra followed
 by optional guarded tangent relaxation and Newton isosurface projection.
*>
module kiln::mesh;

import std::collections::list;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Errors returned by SDF isosurface extraction. *>
excuse INVALID_SDF_ARGS, SDF_EMPTY_SURFACE, SDF_LIMIT_EXCEEDED;

<* Handle referencing one node in an `SdfGraph`. *>
typedef SdfNodeId @constinit = int;

<* Sentinel indicating no SDF node. *>
const SdfNodeId NO_SDF_NODE = -1;

<* Minimum supported grid resolution along the longest bounding axis. *>
const int MIN_SDF_RESOLUTION = 8;

<* Maximum supported grid resolution along the longest bounding axis. *>
const int MAX_SDF_RESOLUTION = 384;

<* Maximum active narrow-band cells permitted during block-sparse extraction. *>
const sz MAX_SDF_ACTIVE_VOXELS = 6_000_000;

<* Maximum bounding-grid cells permitted when clamping tiny explicit `voxel_size` (`256^3`). *>
const sz MAX_SDF_VOXELS = 256 * 256 * 256;

<* Maximum expression tree nesting depth permitted during extraction. *>
const int MAX_SDF_DEPTH = 128;

<* Safety cap on emitted triangles during extraction. *>
const sz MAX_SDF_TRIS = 6_000_000;

<* Node operation or primitive kind in an `SdfGraph`. *>
enum SdfNodeKind : char
{
	SPHERE,
	BOX,
	ROUND_BOX,
	CAPSULE,
	TAPER_CAPSULE,
	TORUS,
	ELLIPSOID,
	CONE,
	CYL,
	PLANE,
	UNION,
	SUBTRACT,
	INTERSECT,
	TRANSFORM,
	DISPLACE,
	SHELL,
	ROUND,
	MIRROR,
	GARMENT,
}

<* One immutable node inside an `SdfGraph`. *>
struct SdfNode
{
	SdfNodeKind kind;   // primitive, CSG combinator, or modifier kind
	SdfNodeId a;        // first child node (or `NO_SDF_NODE` for primitives)
	SdfNodeId b;        // second child node for binary CSG / optional GARMENT mask (or `NO_SDF_NODE`)
	Vec3d v0;           // half_extents / radii / capsule `a` / unit plane normal / GARMENT `(k, y_ref, 0)`
	Vec3d v1;           // capsule / taper_capsule `b`
	double p0;          // radius / r0 / major_r / radius_bottom / offset / blend `k` / amp / thickness
	double p1;          // r1 / minor_r / radius_top / height (CYL) / freq / min_scale / GARMENT thickness
	double p2;          // height (CONE) / max_scale (TRANSFORM) / GARMENT flare
	int octaves;        // FBM/ridged octave count for DISPLACE (1..8)
	uint seed;          // deterministic noise seed for DISPLACE
	bool ridged;        // true to use ridged3 instead of fbm3 in DISPLACE
	Axis axis;          // reflection axis for MIRROR
	Mat4d fwd_matrix;   // local-to-parent transform for TRANSFORM
	Mat4d inv_matrix;   // parent-to-local inverse transform for TRANSFORM
}

<* Owning SDF expression DAG backed by `allocator`. *>
struct SdfGraph
{
	Allocator allocator;  // owner of `nodes`
	List {SdfNode} nodes; // flat node pool indexed by `SdfNodeId`
}

<* Controls grid resolution, domain bounds, smoothing, and material for `sdf_extract_mesh`. *>
struct SdfExtractOptions
{
	int resolution;         // grid cells along longest axis (`8..384`; ignored when `voxel_size > 0`)
	double voxel_size;      // optional cell size in meters (> 0 overrides `resolution`, clamped to `MAX_SDF_RESOLUTION`)
	bool use_custom_bounds; // when true, extract within `custom_bounds` instead of graph auto-bounds
	Aabb3d custom_bounds;   // extraction domain when `use_custom_bounds` is true
	double iso_level;       // target signed-distance level set (default `0.0`)
	int project_iters;      // tangent relaxation + Newton projection passes (default `2`, range `0..32`)
	float smooth_angle_deg; // crease threshold stored on output `PolyMesh` (default `60.0`)
	MatId material;         // material id assigned to every extracted triangle (default `0`)
}

<* Default extraction options (`resolution = 48`, `project_iters = 2`, `smooth_angle_deg = 60`). *>
const SdfExtractOptions DEFAULT_SDF_EXTRACT_OPTIONS = {
	.resolution = 48,
	.voxel_size = 0.0,
	.use_custom_bounds = false,
	.custom_bounds = {},
	.iso_level = 0.0,
	.project_iters = 2,
	.smooth_angle_deg = 60.0f,
	.material = 0,
};

struct SdfBounds @local
{
	Vec3d min;
	Vec3d max;
	bool empty;
}

struct SdfLipBound @local
{
	double lip;           // multiplicative Lipschitz upper bound (>= 1.0)
	double slack;         // additive jump/displacement slack (>= 0.0)
	double iso_stretch;   // conservative world-space expansion factor per unit positive iso_level
	double scale_stretch; // pure non-uniform TRANSFORM max_scale / min_scale stretch (>= 1.0)
}

struct SdfAnalysisCache @local
{
	bool[] has_lip;
	SdfLipBound[] lips;
	bool[] has_bounds;
	SdfBounds[] bounds;
}

fn SdfAnalysisCache sdf_analysis_cache_tinit(sz node_count) @local
{
	return {
		.has_lip = alloc::new_array(tmem, bool, node_count),
		.lips = alloc::new_array(tmem, SdfLipBound, node_count),
		.has_bounds = alloc::new_array(tmem, bool, node_count),
		.bounds = alloc::new_array(tmem, SdfBounds, node_count),
	};
}

fn SdfBounds unbounded_bounds() @local @inline
{
	return {
		.min = { -double::inf, -double::inf, -double::inf },
		.max = {  double::inf,  double::inf,  double::inf },
		.empty = false,
	};
}

fn SdfBounds empty_bounds() @local @inline
{
	return { .min = { 0, 0, 0 }, .max = { 0, 0, 0 }, .empty = true };
}

fn bool bounds_is_finite(SdfBounds b) @local @inline
{
	return !b.empty && kmath::is_finite_vec3d(b.min) && kmath::is_finite_vec3d(b.max);
}

fn SdfBounds bounds_pad(SdfBounds b, double pad) @local @inline
{
	if (b.empty || pad <= 0.0) return b;
	Vec3d p = { pad, pad, pad };
	return { .min = b.min - p, .max = b.max + p, .empty = false };
}

fn SdfBounds bounds_intersect(SdfBounds ba, SdfBounds bb) @local @inline
{
	if (ba.empty || bb.empty) return empty_bounds();
	Vec3d lo = {
		math::max(ba.min.x, bb.min.x),
		math::max(ba.min.y, bb.min.y),
		math::max(ba.min.z, bb.min.z),
	};
	Vec3d hi = {
		math::min(ba.max.x, bb.max.x),
		math::min(ba.max.y, bb.max.y),
		math::min(ba.max.z, bb.max.z),
	};
	if (lo.x > hi.x || lo.y > hi.y || lo.z > hi.z) return empty_bounds();
	return { .min = lo, .max = hi, .empty = false };
}

// Polynomial smooth minimum (`k <= 0` reduces to exact `min`).
fn double sdf_smin(double a, double b, double k) @local @inline
{
	if (k <= 0.0) return math::min(a, b);
	double h = math::max(k - math::abs(a - b), 0.0) / k;
	return math::min(a, b) - h * h * k * 0.25;
}

// Polynomial smooth maximum (`k <= 0` reduces to exact `max`).
fn double sdf_smax(double a, double b, double k) @local @inline
{
	if (k <= 0.0) return math::max(a, b);
	double h = math::max(k - math::abs(a - b), 0.0) / k;
	return math::max(a, b) + h * h * k * 0.25;
}

// Analytic inverse of an affine 4x4 column-major matrix (bottom row `[0, 0, 0, 1]`).
fn Mat4d mat4d_invert_affine(Mat4d fwd) @private
{
	double a = fwd.m[0];
	double b = fwd.m[4];
	double c = fwd.m[8];
	double d = fwd.m[1];
	double e = fwd.m[5];
	double f = fwd.m[9];
	double g = fwd.m[2];
	double h = fwd.m[6];
	double i = fwd.m[10];

	double inv_det = 1.0 / (a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g));

	Mat4d inv;
	inv.m[0]  = (e * i - f * h) * inv_det;
	inv.m[1]  = (f * g - d * i) * inv_det;
	inv.m[2]  = (d * h - e * g) * inv_det;
	inv.m[3]  = 0.0;

	inv.m[4]  = (c * h - b * i) * inv_det;
	inv.m[5]  = (a * i - c * g) * inv_det;
	inv.m[6]  = (b * g - a * h) * inv_det;
	inv.m[7]  = 0.0;

	inv.m[8]  = (b * f - c * e) * inv_det;
	inv.m[9]  = (c * d - a * f) * inv_det;
	inv.m[10] = (a * e - b * d) * inv_det;
	inv.m[11] = 0.0;

	Vec3d t = { fwd.m[12], fwd.m[13], fwd.m[14] };
	Vec3d it = -inv.mul_dir(t);
	inv.m[12] = it.x;
	inv.m[13] = it.y;
	inv.m[14] = it.z;
	inv.m[15] = 1.0;
	return inv;
}

// Largest eigenvalue of a 3x3 symmetric positive semi-definite matrix via Smith's analytic formula.
fn double sym3_max_eigenvalue(
	double m00, double m01, double m02,
	double m11, double m12, double m22) @local
{
	double p1 = m01 * m01 + m02 * m02 + m12 * m12;
	if (p1 <= 1e-30)
	{
		return math::max(m00, math::max(m11, m22));
	}
	double q = (m00 + m11 + m22) / 3.0;
	double d0 = m00 - q;
	double d1 = m11 - q;
	double d2 = m22 - q;
	double p2 = d0 * d0 + d1 * d1 + d2 * d2 + 2.0 * p1;
	double p = math::sqrt(p2 / 6.0);
	if (p <= 1e-30) return q;

	double inv_p = 1.0 / p;
	double b00 = d0 * inv_p;
	double b11 = d1 * inv_p;
	double b22 = d2 * inv_p;
	double b01 = m01 * inv_p;
	double b02 = m02 * inv_p;
	double b12 = m12 * inv_p;

	double det_b = b00 * (b11 * b22 - b12 * b12)
		- b01 * (b01 * b22 - b12 * b02)
		+ b02 * (b01 * b12 - b11 * b02);
	double r = math::clamp(det_b * 0.5, -1.0, 1.0);
	double phi = math::acos(r) / 3.0;
	return q + 2.0 * p * math::cos(phi);
}

// Spectral norm (largest singular value) of the upper-left 3x3 linear block of `mat`.
fn double mat4d_spectral_norm3(Mat4d mat) @local
{
	Vec3d c0 = { mat.m[0], mat.m[1], mat.m[2] };
	Vec3d c1 = { mat.m[4], mat.m[5], mat.m[6] };
	Vec3d c2 = { mat.m[8], mat.m[9], mat.m[10] };
	double eig_max = sym3_max_eigenvalue(
		c0.dot(c0), c0.dot(c1), c0.dot(c2),
		c1.dot(c1), c1.dot(c2), c2.dot(c2));
	return math::sqrt(math::max(eig_max, 0.0));
}

<*
 Initialize an empty `SdfGraph` backed by `allocator`.

 @param [&inout] self : "Graph to initialize"
 @param [&inout] allocator : "Allocator for the node buffer"
*>
fn void SdfGraph.init(&self, Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	self.nodes.init(allocator);
}

<*
 Release all memory owned by `self`.

 @param [&inout] self : "Graph to free"
*>
fn void SdfGraph.free(&self)
{
	self.nodes.free();
}

<*
 Remove all nodes from `self` while retaining allocated capacity.

 @param [&inout] self : "Graph to clear"
*>
fn void SdfGraph.clear(&self)
{
	self.nodes.clear();
}

<*
 Deep-copy `self` using `allocator`.

 @param [&in] self : "Source graph"
 @param [&inout] allocator : "Allocator for the copy"

 @return "Owned copy of `self`"
*>
fn SdfGraph SdfGraph.clone(&self, Allocator allocator)
{
	SdfGraph copy;
	copy.init(allocator);
	copy.nodes.push_all(self.nodes.array_view());
	return copy;
}

<*
 Check whether `id` refers to an existing node in `self`.

 @param [&in] self : "Graph to inspect"
 @param id : "Candidate node handle"

 @return "True when `id` is within `0 .. nodes.len() - 1`"
*>
fn bool SdfGraph.valid_node(&self, SdfNodeId id) @inline
{
	int raw = (int)id;
	return raw >= 0 && (sz)raw < self.nodes.len();
}

fn SdfNodeId push_node(SdfGraph* g, SdfNode node) @local @inline
{
	g.nodes.push(node);
	return (SdfNodeId)(g.nodes.len() - 1);
}

<*
 Add a sphere centered at the origin.

 @param [&inout] self : "Target graph"
 @param radius : "Sphere radius in meters (> 0)"
 @require math::is_finite(radius) && radius > 0.0 : "Sphere radius must be positive"

 @return "Handle to the new sphere node"
*>
fn SdfNodeId SdfGraph.add_sphere(&self, double radius)
{
	return push_node(self, {
		.kind = SPHERE,
		.a = NO_SDF_NODE,
		.b = NO_SDF_NODE,
		.p0 = radius,
	});
}

<*
 Add an axis-aligned box centered at the origin.

 @param [&inout] self : "Target graph"
 @param half_extents : "Half-size along `(X, Y, Z)` in meters (all > 0)"
 @require kmath::is_finite_vec3d(half_extents) : "Box half-extents must be finite"
 @require half_extents.x > 0.0 && half_extents.y > 0.0 && half_extents.z > 0.0 : "Box half-extents must be positive"

 @return "Handle to the new box node"
*>
fn SdfNodeId SdfGraph.add_box(&self, Vec3d half_extents)
{
	return push_node(self, {
		.kind = BOX,
		.a = NO_SDF_NODE,
		.b = NO_SDF_NODE,
		.v0 = half_extents,
	});
}

<*
 Add a rounded box centered at the origin with outer half-extents `half_extents` and corner radius `radius`.

 @param [&inout] self : "Target graph"
 @param half_extents : "Outer half-size along `(X, Y, Z)` in meters (all > 0)"
 @param radius : "Corner fillet radius in meters (`0 <= radius <= min half-extent`)"
 @require kmath::is_finite_vec3d(half_extents) : "Box half-extents must be finite"
 @require half_extents.x > 0.0 && half_extents.y > 0.0 && half_extents.z > 0.0 : "Box half-extents must be positive"
 @require math::is_finite(radius) && radius >= 0.0 : "Corner radius must be non-negative"
 @require radius <= math::min(half_extents.x, math::min(half_extents.y, half_extents.z)) : "Corner radius exceeds box half-extents"

 @return "Handle to the new rounded-box node"
*>
fn SdfNodeId SdfGraph.add_round_box(&self, Vec3d half_extents, double radius)
{
	return push_node(self, {
		.kind = ROUND_BOX,
		.a = NO_SDF_NODE,
		.b = NO_SDF_NODE,
		.v0 = half_extents,
		.p0 = radius,
	});
}

<*
 Add a capsule along segment `a -> b` with hemispherical caps of radius `radius`.

 @param [&inout] self : "Target graph"
 @param a : "First segment endpoint in meters"
 @param b : "Second segment endpoint in meters"
 @param radius : "Capsule radius in meters (> 0)"
 @require kmath::is_finite_vec3d(a) && kmath::is_finite_vec3d(b) : "Capsule endpoints must be finite"
 @require math::is_finite(radius) && radius > 0.0 : "Capsule radius must be positive"

 @return "Handle to the new capsule node"
*>
fn SdfNodeId SdfGraph.add_capsule(&self, Vec3d a, Vec3d b, double radius)
{
	return push_node(self, {
		.kind = CAPSULE,
		.a = NO_SDF_NODE,
		.b = NO_SDF_NODE,
		.v0 = a,
		.v1 = b,
		.p0 = radius,
	});
}

<*
 Add a vertical Y-up capsule centered at the origin with cylindrical shaft height `height`.

 Total height along Y is `height + 2 * radius`, matching `prim_capsule`.

 @param [&inout] self : "Target graph"
 @param radius : "Hemisphere and shaft radius in meters (> 0)"
 @param height : "Cylindrical shaft length along Y in meters (>= 0)"
 @require math::is_finite(radius) && radius > 0.0 : "Capsule radius must be positive"
 @require math::is_finite(height) && height >= 0.0 : "Capsule height must be non-negative"

 @return "Handle to the new capsule node"
*>
fn SdfNodeId SdfGraph.add_capsule_y(&self, double radius, double height)
{
	double hh = height * 0.5;
	return self.add_capsule({ 0.0, -hh, 0.0 }, { 0.0, hh, 0.0 }, radius);
}

<*
 Add an exact tapered round-cone capsule connecting sphere `(a, r0)` and sphere `(b, r1)`.

 Produces smooth tangent-continuous spherical endcaps with linear radius taper and handles
 degenerate zero-length or sphere-enclosing cases without NaNs.

 @param [&inout] self : "Target graph"
 @param a : "First sphere center in meters"
 @param b : "Second sphere center in meters"
 @param r0 : "Radius at `a` in meters (>= 0)"
 @param r1 : "Radius at `b` in meters (>= 0)"
 @require kmath::is_finite_vec3d(a) && kmath::is_finite_vec3d(b) : "Taper capsule endpoints must be finite"
 @require math::is_finite(r0) && r0 >= 0.0 : "Taper capsule r0 must be non-negative"
 @require math::is_finite(r1) && r1 >= 0.0 : "Taper capsule r1 must be non-negative"
 @require r0 > 0.0 || r1 > 0.0 : "Taper capsule requires at least one positive radius"

 @return "Handle to the new taper-capsule node"
*>
fn SdfNodeId SdfGraph.add_taper_capsule(&self, Vec3d a, Vec3d b, double r0, double r1)
{
	return push_node(self, {
		.kind = TAPER_CAPSULE,
		.a = NO_SDF_NODE,
		.b = NO_SDF_NODE,
		.v0 = a,
		.v1 = b,
		.p0 = r0,
		.p1 = r1,
	});
}

<*
 Add a vertical Y-up tapered capsule centered at the origin from `-height/2` (`r0`) to `+height/2` (`r1`).

 @param [&inout] self : "Target graph"
 @param r0 : "Bottom sphere radius at `-height/2` in meters (>= 0)"
 @param r1 : "Top sphere radius at `+height/2` in meters (>= 0)"
 @param height : "Center-to-center segment length along Y in meters (>= 0)"
 @require math::is_finite(r0) && r0 >= 0.0 : "Taper capsule r0 must be non-negative"
 @require math::is_finite(r1) && r1 >= 0.0 : "Taper capsule r1 must be non-negative"
 @require r0 > 0.0 || r1 > 0.0 : "Taper capsule requires at least one positive radius"
 @require math::is_finite(height) && height >= 0.0 : "Taper capsule height must be non-negative"

 @return "Handle to the new taper-capsule node"
*>
fn SdfNodeId SdfGraph.add_taper_capsule_y(&self, double r0, double r1, double height)
{
	double hh = height * 0.5;
	return self.add_taper_capsule({ 0.0, -hh, 0.0 }, { 0.0, hh, 0.0 }, r0, r1);
}

fn SdfNodeId reduce_chain_balanced(SdfGraph* g, SdfNodeId[] segs, double k) @local
{
	if (segs.len == 1) return segs[0];
	sz mid = segs.len / 2;
	SdfNodeId left = reduce_chain_balanced(g, segs[0:mid], k);
	SdfNodeId right = reduce_chain_balanced(g, segs[mid : segs.len - mid], k);
	return g.add_union(left, right, k);
}

<*
 Add a multi-joint tapered chain built from consecutive `TAPER_CAPSULE` segments.

 Uses a balanced union tree so long spline chains stay well within `MAX_SDF_DEPTH`.
 A single node emits a sphere at `points[0]` with radius `radii[0]`.

 @param [&inout] self : "Target graph"
 @param [in] points : "Joint positions in meters (len >= 1)"
 @param [in] radii : "Per-joint radii in meters (same len as `points`)"
 @param k : "Smooth union blend radius (`<= 0` for sharp union)"
 @require points.len > 0 : "Chain requires at least one node"
 @require points.len == radii.len : "Chain points and radii lengths must match"
 @require math::is_finite(k) : "Chain blend radius must be finite"
 @require points.len > 1 || (math::is_finite(radii[0]) && radii[0] > 0.0) : "Single-node chain requires positive radius"

 @return "Handle to the combined chain root node"
*>
fn SdfNodeId SdfGraph.add_chain(&self, Vec3d[] points, double[] radii, double k = 0.0) => @pool()
{
	if (points.len == 1)
	{
		SdfNodeId sp = self.add_sphere(radii[0]);
		Vec3d p0 = points[0];
		if (p0.x != 0.0 || p0.y != 0.0 || p0.z != 0.0)
		{
			return self.add_transform(sp, kmath::mat4d_translate(p0));
		}
		return sp;
	}

	sz seg_count = points.len - 1;
	SdfNodeId[] segs = alloc::new_array(tmem, SdfNodeId, seg_count);
	for (sz i = 0; i < seg_count; i++)
	{
		segs[i] = self.add_taper_capsule(points[i], points[i + 1], radii[i], radii[i + 1]);
	}
	return reduce_chain_balanced(self, segs, k);
}

<*
 Add a torus centered at the origin with its ring in the XZ plane and hole axis along +Y.

 @param [&inout] self : "Target graph"
 @param major_r : "Distance from origin to tube centerline in meters (> 0)"
 @param minor_r : "Tube cross-section radius in meters (> 0)"
 @require math::is_finite(major_r) && major_r > 0.0 : "Torus major radius must be positive"
 @require math::is_finite(minor_r) && minor_r > 0.0 : "Torus minor radius must be positive"

 @return "Handle to the new torus node"
*>
fn SdfNodeId SdfGraph.add_torus(&self, double major_r, double minor_r)
{
	return push_node(self, {
		.kind = TORUS,
		.a = NO_SDF_NODE,
		.b = NO_SDF_NODE,
		.p0 = major_r,
		.p1 = minor_r,
	});
}

<*
 Add an ellipsoid centered at the origin using IQ's approximate-exact ellipsoid SDF.

 @param [&inout] self : "Target graph"
 @param radii : "Semi-axis radii along `(X, Y, Z)` in meters (all > 0)"
 @require kmath::is_finite_vec3d(radii) : "Ellipsoid radii must be finite"
 @require radii.x > 0.0 && radii.y > 0.0 && radii.z > 0.0 : "Ellipsoid radii must be positive"

 @return "Handle to the new ellipsoid node"
*>
fn SdfNodeId SdfGraph.add_ellipsoid(&self, Vec3d radii)
{
	return push_node(self, {
		.kind = ELLIPSOID,
		.a = NO_SDF_NODE,
		.b = NO_SDF_NODE,
		.v0 = radii,
	});
}

<*
 Add a capped cone or frustum centered at the origin along Y from `-height/2` to `+height/2`.

 @param [&inout] self : "Target graph"
 @param radius_bottom : "Radius at `-height/2` in meters (>= 0)"
 @param radius_top : "Radius at `+height/2` in meters (>= 0)"
 @param height : "Total height along Y in meters (> 0)"
 @require math::is_finite(radius_bottom) && radius_bottom >= 0.0 : "Cone bottom radius must be non-negative"
 @require math::is_finite(radius_top) && radius_top >= 0.0 : "Cone top radius must be non-negative"
 @require radius_bottom > 0.0 || radius_top > 0.0 : "Cone needs at least one positive radius"
 @require math::is_finite(height) && height > 0.0 : "Cone height must be positive"

 @return "Handle to the new cone node"
*>
fn SdfNodeId SdfGraph.add_cone(&self, double radius_bottom, double radius_top, double height)
{
	return push_node(self, {
		.kind = CONE,
		.a = NO_SDF_NODE,
		.b = NO_SDF_NODE,
		.p0 = radius_bottom,
		.p1 = radius_top,
		.p2 = height,
	});
}

<*
 Add a capped cylinder centered at the origin along Y from `-height/2` to `+height/2`.

 @param [&inout] self : "Target graph"
 @param radius : "Cylinder radius in meters (> 0)"
 @param height : "Total height along Y in meters (> 0)"
 @require math::is_finite(radius) && radius > 0.0 : "Cylinder radius must be positive"
 @require math::is_finite(height) && height > 0.0 : "Cylinder height must be positive"

 @return "Handle to the new cylinder node"
*>
fn SdfNodeId SdfGraph.add_cyl(&self, double radius, double height)
{
	return push_node(self, {
		.kind = CYL,
		.a = NO_SDF_NODE,
		.b = NO_SDF_NODE,
		.p0 = radius,
		.p1 = height,
	});
}

<*
 Add an infinite half-space plane `p.dot(normalize(normal)) - offset <= 0`.

 @param [&inout] self : "Target graph"
 @param normal : "Outward plane normal (normalized automatically)"
 @param offset : "Signed plane offset along the unit normal in meters"
 @require kmath::is_finite_vec3d(normal) && normal.dot(normal) > 1e-24 : "Plane normal must be finite and non-zero"
 @require math::is_finite(offset) : "Plane offset must be finite"

 @return "Handle to the new plane node"
*>
fn SdfNodeId SdfGraph.add_plane(&self, Vec3d normal, double offset = 0.0)
{
	return push_node(self, {
		.kind = PLANE,
		.a = NO_SDF_NODE,
		.b = NO_SDF_NODE,
		.v0 = kmath::vec3d_safe_norm(normal),
		.p0 = offset,
	});
}

<*
 Add a sharp (`k <= 0`) or polynomial smooth (`k > 0`) CSG union of `a` and `b`.

 @param [&inout] self : "Target graph"
 @param a : "First child node"
 @param b : "Second child node"
 @param k : "Smooth blend radius in meters (`<= 0` for sharp union)"
 @require self.valid_node(a) && self.valid_node(b) : "Invalid SDF child node"
 @require math::is_finite(k) : "Smooth blend radius must be finite"

 @return "Handle to the new union node"
*>
fn SdfNodeId SdfGraph.add_union(&self, SdfNodeId a, SdfNodeId b, double k = 0.0)
{
	return push_node(self, {
		.kind = UNION,
		.a = a,
		.b = b,
		.p0 = k,
	});
}

<*
 Add a sharp (`k <= 0`) or polynomial smooth (`k > 0`) CSG subtraction `a - b`.

 @param [&inout] self : "Target graph"
 @param a : "Base solid node"
 @param b : "Subtracted cutter node"
 @param k : "Smooth fillet radius in meters (`<= 0` for sharp subtract)"
 @require self.valid_node(a) && self.valid_node(b) : "Invalid SDF child node"
 @require math::is_finite(k) : "Smooth blend radius must be finite"

 @return "Handle to the new subtract node"
*>
fn SdfNodeId SdfGraph.add_subtract(&self, SdfNodeId a, SdfNodeId b, double k = 0.0)
{
	return push_node(self, {
		.kind = SUBTRACT,
		.a = a,
		.b = b,
		.p0 = k,
	});
}

<*
 Add a sharp (`k <= 0`) or polynomial smooth (`k > 0`) CSG intersection of `a` and `b`.

 @param [&inout] self : "Target graph"
 @param a : "First child node"
 @param b : "Second child node"
 @param k : "Smooth fillet radius in meters (`<= 0` for sharp intersect)"
 @require self.valid_node(a) && self.valid_node(b) : "Invalid SDF child node"
 @require math::is_finite(k) : "Smooth blend radius must be finite"

 @return "Handle to the new intersect node"
*>
fn SdfNodeId SdfGraph.add_intersect(&self, SdfNodeId a, SdfNodeId b, double k = 0.0)
{
	return push_node(self, {
		.kind = INTERSECT,
		.a = a,
		.b = b,
		.p0 = k,
	});
}

<*
 Add an affine transform modifier placing `child` by `fwd_matrix`.

 Uses `min_scale = 1 / ||inv_matrix||_2` (smallest singular value of `fwd_matrix`) so
 non-uniform scaling and shear remain conservative Lipschitz distance bounds.

 @param [&inout] self : "Target graph"
 @param child : "Child node in local space"
 @param fwd_matrix : "Invertible 4x4 affine transform placing `child` into parent space"
 @require self.valid_node(child) : "Invalid SDF child node"
 @require math::is_finite(fwd_matrix.det3()) && math::abs(fwd_matrix.det3()) > 1e-18 : "Transform matrix must be invertible"

 @return "Handle to the new transform node"
*>
fn SdfNodeId SdfGraph.add_transform(&self, SdfNodeId child, Mat4d fwd_matrix)
{
	Mat4d inv_matrix = mat4d_invert_affine(fwd_matrix);
	double inv_norm = mat4d_spectral_norm3(inv_matrix);
	double fwd_norm = mat4d_spectral_norm3(fwd_matrix);
	double min_scale = inv_norm > 1e-15 ? (1.0 / inv_norm) : 1.0;
	double max_scale = math::max(fwd_norm, min_scale);
	return push_node(self, {
		.kind = TRANSFORM,
		.a = child,
		.b = NO_SDF_NODE,
		.p1 = min_scale,
		.p2 = max_scale,
		.fwd_matrix = fwd_matrix,
		.inv_matrix = inv_matrix,
	});
}

<*
 Add organic 3D noise displacement using zero-centered `kmath::fbm3` or `kmath::ridged3`.

 @param [&inout] self : "Target graph"
 @param child : "Base child node to displace"
 @param amp : "Maximum surface displacement amplitude in meters"
 @param freq : "Spatial frequency multiplier in cycles per meter (> 0)"
 @param octaves : "Noise octave count (`1..8`)"
 @param seed : "Deterministic noise seed"
 @param ridged : "When true, use `ridged3` instead of `fbm3`"
 @require self.valid_node(child) : "Invalid SDF child node"
 @require math::is_finite(amp) : "Displacement amplitude must be finite"
 @require math::is_finite(freq) && freq > 0.0 : "Displacement frequency must be positive"
 @require octaves >= 1 && octaves <= 8 : "Octaves must be in 1..8"

 @return "Handle to the new displace node"
*>
fn SdfNodeId SdfGraph.add_displace(
	&self,
	SdfNodeId child,
	double amp,
	double freq,
	int octaves = 3,
	uint seed = 0,
	bool ridged = false)
{
	return push_node(self, {
		.kind = DISPLACE,
		.a = child,
		.b = NO_SDF_NODE,
		.p0 = amp,
		.p1 = freq,
		.octaves = octaves,
		.seed = seed,
		.ridged = ridged,
	});
}

<*
 Convert a solid `child` into a hollow shell of wall thickness `thickness` (`abs(d) - thickness * 0.5`).

 @param [&inout] self : "Target graph"
 @param child : "Child node to hollow"
 @param thickness : "Wall thickness in meters (> 0)"
 @require self.valid_node(child) : "Invalid SDF child node"
 @require math::is_finite(thickness) && thickness > 0.0 : "Shell thickness must be positive"

 @return "Handle to the new shell node"
*>
fn SdfNodeId SdfGraph.add_shell(&self, SdfNodeId child, double thickness)
{
	return push_node(self, {
		.kind = SHELL,
		.a = child,
		.b = NO_SDF_NODE,
		.p0 = thickness,
	});
}

<*
 Round/inflate `child` outward by `radius` (`d - radius`).

 @param [&inout] self : "Target graph"
 @param child : "Child node to round"
 @param radius : "Outward rounding radius in meters (>= 0)"
 @require self.valid_node(child) : "Invalid SDF child node"
 @require math::is_finite(radius) && radius >= 0.0 : "Round radius must be non-negative"

 @return "Handle to the new round node"
*>
fn SdfNodeId SdfGraph.add_round(&self, SdfNodeId child, double radius)
{
	return push_node(self, {
		.kind = ROUND,
		.a = child,
		.b = NO_SDF_NODE,
		.p0 = radius,
	});
}

<*
 Mirror `child` symmetrically across the origin plane perpendicular to `axis` (`p[axis] = abs(p[axis])`).

 @param [&inout] self : "Target graph"
 @param child : "Child node placed in the non-negative half-space of `axis`"
 @param axis : "Mirror symmetry axis"
 @require self.valid_node(child) : "Invalid SDF child node"

 @return "Handle to the new mirror node"
*>
fn SdfNodeId SdfGraph.add_mirror(&self, SdfNodeId child, Axis axis)
{
	return push_node(self, {
		.kind = MIRROR,
		.a = child,
		.b = NO_SDF_NODE,
		.axis = axis,
	});
}

<*
 Wrap `body` in an outward clothing/armor shell with optional skirt flare and clipping mask.

 Outer surface lies at `d_body = offset + thickness + flare_delta` and inner surface at
 `d_body = offset + flare_delta`, where `flare_delta = flare * max(0, y_ref - p.y)` below
 the top `y_ref` of the garment region. Guarantees `d_body >= offset` everywhere inside
 the shell (zero skin poke-through).

 @param [&inout] self : "Target graph"
 @param body : "Body SDF node to wrap"
 @param offset : "Minimum outward clearance from `body` in meters (>= 0)"
 @param thickness : "Outward wall thickness in meters (> 0)"
 @param mask : "Optional clipping SDF node (or `NO_SDF_NODE` for full wrap)"
 @param flare : "Downward `-Y` hem flare slope (>= 0, dimensionless)"
 @param k : "Smooth intersection blend radius against `mask` (`<= 0` for sharp clip)"
 @require self.valid_node(body) : "Invalid garment body node"
 @require mask == NO_SDF_NODE || self.valid_node(mask) : "Invalid garment mask node"
 @require math::is_finite(offset) && offset >= 0.0 : "Garment offset must be finite and non-negative"
 @require math::is_finite(thickness) && thickness > 0.0 : "Garment thickness must be positive"
 @require math::is_finite(flare) && flare >= 0.0 : "Garment flare must be finite and non-negative"
 @require math::is_finite(k) : "Garment mask blend radius must be finite"

 @return "Handle to the new garment node"
*>
fn SdfNodeId SdfGraph.add_garment(
	&self,
	SdfNodeId body,
	double offset = 0.015,
	double thickness = 0.015,
	SdfNodeId mask = NO_SDF_NODE,
	double flare = 0.0,
	double k = 0.008)
{
	double y_ref = 0.0;
	@pool()
	{
		SdfAnalysisCache cache = sdf_analysis_cache_tinit(self.nodes.len());
		SdfBounds body_b = sdf_node_bounds_memo(self, body, &cache);
		double y_top = body_b.empty ? double::inf : body_b.max.y;
		if (mask != NO_SDF_NODE)
		{
			SdfBounds mask_b = sdf_node_bounds_memo(self, mask, &cache);
			if (!mask_b.empty && mask_b.max.y < y_top) y_top = mask_b.max.y;
		}
		y_ref = math::is_finite(y_top) ? y_top : 0.0;
	};

	return push_node(self, {
		.kind = GARMENT,
		.a = body,
		.b = mask,
		.v0 = { k, y_ref, 0.0 },
		.p0 = offset,
		.p1 = thickness,
		.p2 = flare,
	});
}

<*
 Evaluate the signed distance of subgraph `root` at world-space point `p`.

 Negative values are inside the solid, zero is on the surface, and positive values are outside.

 @param [&in] self : "SDF graph"
 @param root : "Root node handle"
 @param p : "3D evaluation point in meters"
 @require self.valid_node(root) : "Invalid SDF root node"

 @return "Signed distance in meters"
*>
fn double SdfGraph.eval(&self, SdfNodeId root, Vec3d p)
{
	SdfNode* n = &self.nodes[(sz)(int)root];
	switch (n.kind)
	{
		case SPHERE:
			return math::sqrt(p.dot(p)) - n.p0;

		case BOX:
			Vec3d q = {
				math::abs(p.x) - n.v0.x,
				math::abs(p.y) - n.v0.y,
				math::abs(p.z) - n.v0.z,
			};
			Vec3d qp = { math::max(q.x, 0.0), math::max(q.y, 0.0), math::max(q.z, 0.0) };
			return math::sqrt(qp.dot(qp)) + math::min(math::max(q.x, math::max(q.y, q.z)), 0.0);

		case ROUND_BOX:
			double r = n.p0;
			Vec3d q = {
				math::abs(p.x) - (n.v0.x - r),
				math::abs(p.y) - (n.v0.y - r),
				math::abs(p.z) - (n.v0.z - r),
			};
			Vec3d qp = { math::max(q.x, 0.0), math::max(q.y, 0.0), math::max(q.z, 0.0) };
			return math::sqrt(qp.dot(qp)) + math::min(math::max(q.x, math::max(q.y, q.z)), 0.0) - r;

		case CAPSULE:
			Vec3d pa = p - n.v0;
			Vec3d ba = n.v1 - n.v0;
			double ba_dot = ba.dot(ba);
			double h = ba_dot > 1e-30 ? math::clamp(pa.dot(ba) / ba_dot, 0.0, 1.0) : 0.0;
			Vec3d diff = pa - ba * h;
			return math::sqrt(diff.dot(diff)) - n.p0;

		case TAPER_CAPSULE:
			Vec3d pa = p - n.v0;
			Vec3d ba = n.v1 - n.v0;
			double l2 = ba.dot(ba);
			double r0 = n.p0;
			double r1 = n.p1;
			if (l2 <= 1e-24)
			{
				return math::sqrt(pa.dot(pa)) - math::max(r0, r1);
			}
			double l = math::sqrt(l2);
			double rr = r0 - r1;
			double a2 = l2 - rr * rr;
			// When |r0 - r1| >= |b - a|, the larger sphere completely encloses the smaller one.
			if (a2 <= 1e-18 * l2)
			{
				if (r0 >= r1) return math::sqrt(pa.dot(pa)) - r0;
				Vec3d pb = p - n.v1;
				return math::sqrt(pb.dot(pb)) - r1;
			}
			double inv_l = 1.0 / l;
			double sin_a = rr * inv_l;
			double cos_a = math::sqrt(a2) * inv_l;
			double u = pa.dot(ba) * inv_l;
			Vec3d perp = pa - ba * (u * inv_l);
			double rho = math::sqrt(math::max(perp.dot(perp), 0.0));
			double s = u * cos_a - rho * sin_a;
			if (s <= 0.0)
			{
				return math::sqrt(pa.dot(pa)) - r0;
			}
			if (s >= l * cos_a)
			{
				Vec3d pb = p - n.v1;
				return math::sqrt(pb.dot(pb)) - r1;
			}
			return rho * cos_a + u * sin_a - r0;

		case TORUS:
			double qx = math::sqrt(p.x * p.x + p.z * p.z) - n.p0;
			return math::sqrt(qx * qx + p.y * p.y) - n.p1;

		case ELLIPSOID:
			Vec3d r = n.v0;
			Vec3d pr = { p.x / r.x, p.y / r.y, p.z / r.z };
			Vec3d pr2 = { pr.x / r.x, pr.y / r.y, pr.z / r.z };
			double k1_sq = pr2.dot(pr2);
			if (k1_sq <= 1e-30) return -math::min(r.x, math::min(r.y, r.z));
			double k0 = math::sqrt(pr.dot(pr));
			double k1 = math::sqrt(k1_sq);
			return k0 * (k0 - 1.0) / k1;

		case CONE:
			double r1 = n.p0;
			double r2 = n.p1;
			double hh = n.p2 * 0.5;
			double qx = math::sqrt(p.x * p.x + p.z * p.z);
			double qy = p.y;
			double cap_r = qy < 0.0 ? r1 : r2;
			double cax = qx - math::min(qx, cap_r);
			double cay = math::abs(qy) - hh;
			double k2x = r2 - r1;
			double k2y = n.p2;
			double k2_dot = k2x * k2x + k2y * k2y;
			double t = math::clamp(((r2 - qx) * k2x + (hh - qy) * k2y) / k2_dot, 0.0, 1.0);
			double cbx = qx - r2 + k2x * t;
			double cby = qy - hh + k2y * t;
			double sign = (cbx < 0.0 && cay < 0.0) ? -1.0 : 1.0;
			return sign * math::sqrt(math::min(cax * cax + cay * cay, cbx * cbx + cby * cby));

		case CYL:
			double dx = math::sqrt(p.x * p.x + p.z * p.z) - n.p0;
			double dy = math::abs(p.y) - n.p1 * 0.5;
			double ox = math::max(dx, 0.0);
			double oy = math::max(dy, 0.0);
			return math::sqrt(ox * ox + oy * oy) + math::min(math::max(dx, dy), 0.0);

		case PLANE:
			return p.dot(n.v0) - n.p0;

		case UNION:
			return sdf_smin(self.eval(n.a, p), self.eval(n.b, p), n.p0);

		case SUBTRACT:
			return sdf_smax(self.eval(n.a, p), -self.eval(n.b, p), n.p0);

		case INTERSECT:
			return sdf_smax(self.eval(n.a, p), self.eval(n.b, p), n.p0);

		case TRANSFORM:
			Vec3d local_p = n.inv_matrix.mul_point(p);
			return self.eval(n.a, local_p) * n.p1;

		case DISPLACE:
			double base = self.eval(n.a, p);
			Vec3f sp = kmath::vec3d_to_f(p * n.p1);
			float raw = n.ridged
				? kmath::ridged3(sp, n.octaves, n.seed)
				: kmath::fbm3(sp, n.octaves, n.seed);
			// Center [0, 1] noise onto [-1, 1] so `amp` displaces symmetrically.
			return base + n.p0 * (((double)raw - 0.5) * 2.0);

		case SHELL:
			return math::abs(self.eval(n.a, p)) - n.p0 * 0.5;

		case ROUND:
			return self.eval(n.a, p) - n.p0;

		case MIRROR:
			Vec3d mp = p;
			switch (n.axis)
			{
				case X: mp.x = math::abs(mp.x);
				case Y: mp.y = math::abs(mp.y);
				case Z: mp.z = math::abs(mp.z);
			}
			return self.eval(n.a, mp);

		case GARMENT:
			double d_body = self.eval(n.a, p);
			double flare_delta = n.p2 > 0.0 ? n.p2 * math::max(0.0, n.v0.y - p.y) : 0.0;
			double outer = d_body - (n.p0 + n.p1 + flare_delta);
			double inner = d_body - (n.p0 + flare_delta);
			double shell = math::max(outer, -inner);
			if (n.b != NO_SDF_NODE)
			{
				return sdf_smax(shell, self.eval(n.b, p), n.v0.x);
			}
			return shell;
	}
}

// Unnormalized tetrahedron 4-tap finite-difference gradient `grad f(p)`.
fn Vec3d sdf_grad_raw(SdfGraph* graph, SdfNodeId root, Vec3d p, double eps) @local
{
	const Vec3d K0 = {  1.0, -1.0, -1.0 };
	const Vec3d K1 = { -1.0, -1.0,  1.0 };
	const Vec3d K2 = { -1.0,  1.0, -1.0 };
	const Vec3d K3 = {  1.0,  1.0,  1.0 };

	Vec3d sum = K0 * graph.eval(root, p + K0 * eps)
		+ K1 * graph.eval(root, p + K1 * eps)
		+ K2 * graph.eval(root, p + K2 * eps)
		+ K3 * graph.eval(root, p + K3 * eps);
	return sum / (4.0 * eps);
}

<*
 Estimate the unit outward surface normal of `root` at `p` via a 4-tap tetrahedron stencil.

 @param [&in] self : "SDF graph"
 @param root : "Root node handle"
 @param p : "3D sample point in meters"
 @param eps : "Finite-difference step in meters (> 0)"
 @require self.valid_node(root) : "Invalid SDF root node"
 @require math::is_finite(eps) && eps > 0.0 : "Gradient step must be positive"

 @return "Unit normal pointing from inside to outside (or zero vector if flat)"
*>
fn Vec3d SdfGraph.gradient(&self, SdfNodeId root, Vec3d p, double eps = 1e-4)
{
	return kmath::vec3d_safe_norm(sdf_grad_raw(self, root, p, eps));
}

fn SdfBounds sdf_node_bounds_memo(SdfGraph* graph, SdfNodeId id, SdfAnalysisCache* cache) @local
{
	sz idx = (sz)(int)id;
	if (cache.has_bounds[idx]) return cache.bounds[idx];

	SdfNode* n = &graph.nodes[idx];
	SdfBounds res;
	switch (n.kind)
	{
		case SPHERE:
			Vec3d r = { n.p0, n.p0, n.p0 };
			res = { .min = -r, .max = r, .empty = false };

		case BOX:
		case ROUND_BOX:
			res = { .min = -n.v0, .max = n.v0, .empty = false };

		case CAPSULE:
			Vec3d r = { n.p0, n.p0, n.p0 };
			Vec3d lo = {
				math::min(n.v0.x, n.v1.x),
				math::min(n.v0.y, n.v1.y),
				math::min(n.v0.z, n.v1.z),
			};
			Vec3d hi = {
				math::max(n.v0.x, n.v1.x),
				math::max(n.v0.y, n.v1.y),
				math::max(n.v0.z, n.v1.z),
			};
			res = { .min = lo - r, .max = hi + r, .empty = false };

		case TAPER_CAPSULE:
			double r0 = n.p0;
			double r1 = n.p1;
			res = {
				.min = {
					math::min(n.v0.x - r0, n.v1.x - r1),
					math::min(n.v0.y - r0, n.v1.y - r1),
					math::min(n.v0.z - r0, n.v1.z - r1),
				},
				.max = {
					math::max(n.v0.x + r0, n.v1.x + r1),
					math::max(n.v0.y + r0, n.v1.y + r1),
					math::max(n.v0.z + r0, n.v1.z + r1),
				},
				.empty = false,
			};

		case TORUS:
			double xz = n.p0 + n.p1;
			double y = n.p1;
			res = { .min = { -xz, -y, -xz }, .max = { xz, y, xz }, .empty = false };

		case ELLIPSOID:
			res = { .min = -n.v0, .max = n.v0, .empty = false };

		case CONE:
			double rm = math::max(n.p0, n.p1);
			double hh = n.p2 * 0.5;
			res = { .min = { -rm, -hh, -rm }, .max = { rm, hh, rm }, .empty = false };

		case CYL:
			double r = n.p0;
			double hh = n.p1 * 0.5;
			res = { .min = { -r, -hh, -r }, .max = { r, hh, r }, .empty = false };

		case PLANE:
			SdfBounds b = unbounded_bounds();
			Vec3d vn = n.v0;
			if (math::abs(vn.y) < 1e-12 && math::abs(vn.z) < 1e-12)
			{
				if (vn.x > 0.0) { b.max.x = n.p0; } else { b.min.x = -n.p0; }
			}
			else if (math::abs(vn.x) < 1e-12 && math::abs(vn.z) < 1e-12)
			{
				if (vn.y > 0.0) { b.max.y = n.p0; } else { b.min.y = -n.p0; }
			}
			else if (math::abs(vn.x) < 1e-12 && math::abs(vn.y) < 1e-12)
			{
				if (vn.z > 0.0) { b.max.z = n.p0; } else { b.min.z = -n.p0; }
			}
			res = b;

		case UNION:
			SdfBounds ba = sdf_node_bounds_memo(graph, n.a, cache);
			SdfBounds bb = sdf_node_bounds_memo(graph, n.b, cache);
			double k = math::max(n.p0, 0.0);
			double pad = 0.0;
			if (k > 0.0)
			{
				// Polynomial smin lowers the SDF by at most 0.25 * k, so outward expansion is bounded by 0.25 * k * iso_stretch.
				SdfLipBound la = sdf_node_lip_memo(graph, n.a, cache);
				SdfLipBound lb = sdf_node_lip_memo(graph, n.b, cache);
				double stretch = math::max(la.iso_stretch, lb.iso_stretch);
				pad = math::max(k, 0.25 * k * stretch);
			}
			if (ba.empty)
			{
				res = bounds_pad(bb, pad);
			}
			else if (bb.empty)
			{
				res = bounds_pad(ba, pad);
			}
			else
			{
				SdfBounds merged = {
					.min = {
						math::min(ba.min.x, bb.min.x),
						math::min(ba.min.y, bb.min.y),
						math::min(ba.min.z, bb.min.z),
					},
					.max = {
						math::max(ba.max.x, bb.max.x),
						math::max(ba.max.y, bb.max.y),
						math::max(ba.max.z, bb.max.z),
					},
					.empty = false,
				};
				res = bounds_pad(merged, pad);
			}

		case SUBTRACT:
			SdfBounds ba = sdf_node_bounds_memo(graph, n.a, cache);
			res = bounds_pad(ba, math::max(n.p0, 0.0));

		case INTERSECT:
			res = bounds_intersect(
				sdf_node_bounds_memo(graph, n.a, cache),
				sdf_node_bounds_memo(graph, n.b, cache));

		case TRANSFORM:
			SdfBounds bc = sdf_node_bounds_memo(graph, n.a, cache);
			if (bc.empty)
			{
				res = empty_bounds();
			}
			else if (!bounds_is_finite(bc))
			{
				res = unbounded_bounds();
			}
			else
			{
				Aabb3d xformed;
				for (int corner = 0; corner < 8; corner++)
				{
					Vec3d c = {
						(corner & 1) != 0 ? bc.max.x : bc.min.x,
						(corner & 2) != 0 ? bc.max.y : bc.min.y,
						(corner & 4) != 0 ? bc.max.z : bc.min.z,
					};
					xformed.expand(n.fwd_matrix.mul_point(c));
				}
				res = { .min = xformed.min, .max = xformed.max, .empty = false };
			}

		case DISPLACE:
			// Non-uniform TRANSFORM scales distance by min_scale while geometry spans max_scale.
			// Axis-aligned ellipsoid distance is exact along principal axes for small displacements.
			double stretch = sdf_node_lip_memo(graph, n.a, cache).scale_stretch;
			res = bounds_pad(sdf_node_bounds_memo(graph, n.a, cache), math::abs(n.p0) * stretch);

		case SHELL:
			double stretch = sdf_node_lip_memo(graph, n.a, cache).iso_stretch;
			res = bounds_pad(sdf_node_bounds_memo(graph, n.a, cache), n.p0 * 0.5 * stretch);

		case ROUND:
			double stretch = sdf_node_lip_memo(graph, n.a, cache).iso_stretch;
			res = bounds_pad(sdf_node_bounds_memo(graph, n.a, cache), n.p0 * stretch);

		case MIRROR:
			SdfBounds bc = sdf_node_bounds_memo(graph, n.a, cache);
			if (bc.empty)
			{
				res = empty_bounds();
			}
			else
			{
				switch (n.axis)
				{
					case X:
						double ext = math::max(bc.max.x, 0.0);
						bc.min.x = -ext;
						bc.max.x = ext;
					case Y:
						double ext = math::max(bc.max.y, 0.0);
						bc.min.y = -ext;
						bc.max.y = ext;
					case Z:
						double ext = math::max(bc.max.z, 0.0);
						bc.min.z = -ext;
						bc.max.z = ext;
				}
				res = bc;
			}

		case GARMENT:
			SdfBounds ba = sdf_node_bounds_memo(graph, n.a, cache);
			if (ba.empty)
			{
				res = empty_bounds();
			}
			else
			{
				SdfLipBound body_lip = sdf_node_lip_memo(graph, n.a, cache);
				double base_pad = n.p0 + n.p1;
				double flare = n.p2;
				double y_ref = n.v0.y;
				bool has_mask = n.b != NO_SDF_NODE;
				SdfBounds bm = has_mask ? sdf_node_bounds_memo(graph, n.b, cache) : unbounded_bounds();
				if (has_mask && bm.empty)
				{
					res = empty_bounds();
				}
				else
				{
					SdfBounds inflated;
					if (flare <= 0.0)
					{
						inflated = bounds_pad(ba, base_pad * body_lip.iso_stretch);
					}
					else if (has_mask && math::is_finite(bm.min.y))
					{
						double max_flare = flare * math::max(0.0, y_ref - bm.min.y);
						inflated = bounds_pad(ba, (base_pad + max_flare) * body_lip.iso_stretch);
					}
					else
					{
						double eff_flare = flare * body_lip.iso_stretch;
						if (eff_flare >= 0.99 || !bounds_is_finite(ba))
						{
							inflated = unbounded_bounds();
						}
						else
						{
							double extra_down = (base_pad + flare * math::max(0.0, y_ref - ba.min.y))
								* body_lip.iso_stretch / (1.0 - eff_flare);
							double y_low = ba.min.y - extra_down;
							double xz_pad = (base_pad + flare * math::max(0.0, y_ref - y_low)) * body_lip.iso_stretch;
							double top_pad = base_pad * body_lip.iso_stretch;
							inflated = {
								.min = { ba.min.x - xz_pad, y_low, ba.min.z - xz_pad },
								.max = { ba.max.x + xz_pad, ba.max.y + top_pad, ba.max.z + xz_pad },
								.empty = false,
							};
						}
					}
					res = has_mask ? bounds_intersect(inflated, bm) : inflated;
				}
			}
	}

	cache.bounds[idx] = res;
	cache.has_bounds[idx] = true;
	return res;
}

<*
 Compute a tight conservative bounding box for subgraph `root`.

 Returns an invalid `Aabb3d` (`valid == false`) when the subgraph is empty or unbounded
 (such as an unclipped `PLANE`).

 @param [&in] self : "SDF graph"
 @param root : "Root node handle"
 @require self.valid_node(root) : "Invalid SDF root node"

 @return "Conservative finite bounding box, or invalid when empty/unbounded"
*>
fn Aabb3d SdfGraph.bounds(&self, SdfNodeId root) => @pool()
{
	SdfAnalysisCache cache = sdf_analysis_cache_tinit(self.nodes.len());
	SdfBounds b = sdf_node_bounds_memo(self, root, &cache);
	if (!bounds_is_finite(b)) return {};
	return { .min = b.min, .max = b.max, .valid = true };
}

// Validate node references and recursion depth in O(N) via per-node subtree-height memoization.
fn int? sdf_validate_depth_memo(SdfGraph* graph, SdfNodeId id, int depth, int[] memo_height) @local
{
	if (!graph.valid_node(id)) return INVALID_SDF_ARGS~;
	if (depth > MAX_SDF_DEPTH) return SDF_LIMIT_EXCEEDED~;

	sz idx = (sz)(int)id;
	int cached = memo_height[idx];
	if (cached == -2) return SDF_LIMIT_EXCEEDED~;
	if (cached >= 0)
	{
		if (depth + cached > MAX_SDF_DEPTH) return SDF_LIMIT_EXCEEDED~;
		return cached;
	}

	memo_height[idx] = -2;
	SdfNode* n = &graph.nodes[idx];
	int h = 0;
	switch (n.kind)
	{
		case SPHERE:
		case BOX:
		case ROUND_BOX:
		case CAPSULE:
		case TAPER_CAPSULE:
		case TORUS:
		case ELLIPSOID:
		case CONE:
		case CYL:
		case PLANE:
			h = 0;
		case UNION:
		case SUBTRACT:
		case INTERSECT:
			int ha = sdf_validate_depth_memo(graph, n.a, depth + 1, memo_height)!;
			int hb = sdf_validate_depth_memo(graph, n.b, depth + 1, memo_height)!;
			h = 1 + math::max(ha, hb);
		case TRANSFORM:
		case DISPLACE:
		case SHELL:
		case ROUND:
		case MIRROR:
			h = 1 + sdf_validate_depth_memo(graph, n.a, depth + 1, memo_height)!;
		case GARMENT:
			int ha = sdf_validate_depth_memo(graph, n.a, depth + 1, memo_height)!;
			if (n.b != NO_SDF_NODE)
			{
				int hb = sdf_validate_depth_memo(graph, n.b, depth + 1, memo_height)!;
				h = 1 + math::max(ha, hb);
			}
			else
			{
				h = 1 + ha;
			}
	}

	memo_height[idx] = h;
	return h;
}

fn void? sdf_validate_graph(SdfGraph* graph, SdfNodeId root) @local
{
	if (!graph.valid_node(root)) return INVALID_SDF_ARGS~;
	int[] memo_height = alloc::new_array(tmem, int, graph.nodes.len());
	foreach (&h : memo_height) *h = -1;
	(void)sdf_validate_depth_memo(graph, root, 0, memo_height)!;
}

// Compute provably safe block-culling Lipschitz factor, additive slack, and positive-iso stretch.
fn SdfLipBound sdf_node_lip_memo(SdfGraph* graph, SdfNodeId id, SdfAnalysisCache* cache) @local
{
	sz idx = (sz)(int)id;
	if (cache.has_lip[idx]) return cache.lips[idx];

	SdfNode* n = &graph.nodes[idx];
	SdfLipBound res;
	switch (n.kind)
	{
		case SPHERE:
		case BOX:
		case ROUND_BOX:
		case CAPSULE:
		case TAPER_CAPSULE:
		case TORUS:
		case CONE:
		case CYL:
		case PLANE:
			res = { .lip = 1.0, .slack = 0.0, .iso_stretch = 1.0, .scale_stretch = 1.0 };

		case ELLIPSOID:
			double rmin = math::min(n.v0.x, math::min(n.v0.y, n.v0.z));
			double rmax = math::max(n.v0.x, math::max(n.v0.y, n.v0.z));
			double ratio = rmax / math::max(rmin, 1e-12);
			res = { .lip = ratio * ratio, .slack = rmax - rmin, .iso_stretch = ratio, .scale_stretch = 1.0 };

		case UNION:
		case SUBTRACT:
		case INTERSECT:
			SdfLipBound la = sdf_node_lip_memo(graph, n.a, cache);
			SdfLipBound lb = sdf_node_lip_memo(graph, n.b, cache);
			res = {
				.lip = math::max(la.lip, lb.lip),
				.slack = math::max(la.slack, lb.slack),
				.iso_stretch = math::max(la.iso_stretch, lb.iso_stretch),
				.scale_stretch = math::max(la.scale_stretch, lb.scale_stretch),
			};

		case TRANSFORM:
			SdfLipBound lc = sdf_node_lip_memo(graph, n.a, cache);
			double ratio = n.p2 / math::max(n.p1, 1e-15);
			res = {
				.lip = lc.lip,
				.slack = lc.slack * n.p1,
				.iso_stretch = lc.iso_stretch * ratio,
				.scale_stretch = lc.scale_stretch * ratio,
			};

		case DISPLACE:
			SdfLipBound lc = sdf_node_lip_memo(graph, n.a, cache);
			// Zero-centered noise spans [-1, 1], so two samples differ by at most 2 * |amp|.
			res = {
				.lip = lc.lip,
				.slack = lc.slack + 2.0 * math::abs(n.p0),
				.iso_stretch = lc.iso_stretch,
				.scale_stretch = lc.scale_stretch,
			};

		case SHELL:
		case ROUND:
		case MIRROR:
			res = sdf_node_lip_memo(graph, n.a, cache);

		case GARMENT:
			SdfLipBound lb = sdf_node_lip_memo(graph, n.a, cache);
			double flare = n.p2;
			double eff_flare = flare * lb.iso_stretch;
			double shell_iso = eff_flare < 0.9
				? (lb.iso_stretch / (1.0 - eff_flare))
				: (lb.iso_stretch * 10.0);
			res = {
				.lip = lb.lip + flare,
				.slack = lb.slack,
				.iso_stretch = shell_iso,
				.scale_stretch = lb.scale_stretch,
			};
			if (n.b != NO_SDF_NODE)
			{
				SdfLipBound lm = sdf_node_lip_memo(graph, n.b, cache);
				res.lip = math::max(res.lip, lm.lip);
				res.slack = math::max(res.slack, lm.slack);
				res.iso_stretch = math::max(res.iso_stretch, lm.iso_stretch);
				res.scale_stretch = math::max(res.scale_stretch, lm.scale_stretch);
			}
	}

	cache.lips[idx] = res;
	cache.has_lip[idx] = true;
	return res;
}

struct SdfMtField (MtField) @private
{
	SdfGraph* graph;
	SdfNodeId root;
	SdfLipBound lip;
	double iso;
}

fn double SdfMtField.eval(&self, Vec3d pt) @dynamic => self.graph.eval(self.root, pt);

fn bool SdfMtField.can_cull_sphere(&self, Vec3d center, double half_diag) @dynamic
{
	double cull_r = half_diag * self.lip.lip * 1.05 + self.lip.slack + 1e-6;
	return math::abs(self.graph.eval(self.root, center) - self.iso) > cull_r;
}

struct SdfMtProjector (MtProjector) @private
{
	SdfGraph* graph;
	SdfNodeId root;
	double iso;
	double grad_eps;
	double max_disp;
	Vec3d last_g0;
}

fn Vec3d sdf_newton_step(Vec3d p, double d, Vec3d g, double max_disp) @local @inline
{
	double g_sq = g.dot(g);
	if (g_sq <= 1e-18) return p;
	Vec3d step = g * (d / g_sq);
	double step_len = math::sqrt(step.dot(step));
	if (step_len > max_disp) step *= max_disp / step_len;
	return p - step;
}

fn Vec3d SdfMtProjector.prepare_normal(&self, Vec3d p, Vec3d _mesh_n) @dynamic
{
	(void)_mesh_n;
	self.last_g0 = sdf_grad_raw(self.graph, self.root, p, self.grad_eps);
	return kmath::vec3d_safe_norm(self.last_g0);
}

fn Vec3d? SdfMtProjector.project_primary(&self, Vec3d p_smooth, Vec3d _mesh_n) @dynamic
{
	(void)_mesh_n;
	double d = self.graph.eval(self.root, p_smooth) - self.iso;
	Vec3d g = sdf_grad_raw(self.graph, self.root, p_smooth, self.grad_eps);
	return sdf_newton_step(p_smooth, d, g, self.max_disp);
}

fn Vec3d? SdfMtProjector.project_fallback(&self, Vec3d p, Vec3d _mesh_n) @dynamic
{
	(void)_mesh_n;
	if (self.last_g0.dot(self.last_g0) <= 1e-18) return NOT_FOUND~;
	double d_raw = self.graph.eval(self.root, p) - self.iso;
	return sdf_newton_step(p, d_raw, self.last_g0, self.max_disp);
}

<*
 Extract a closed watertight `PolyMesh` isosurface from `graph` at node `root`.

 Uses hierarchical narrow-band block-sparse culling (`16 -> 8 -> 4 -> 2`) with a fixed-size
 3D-tiled corner cache, raster-ordered `4x4x4` block traversal, and Kuhn 6-tetrahedra Marching
 Tetrahedra with canonical global edge vertex welding, followed by optional guarded tangent
 relaxation and Newton projection.

 @param [&in] graph : "SDF graph containing `root`"
 @param root : "Root node handle to polygonize"
 @param opts : "Grid resolution, bounds, iso-level, smoothing, and material options"
 @param [&inout] allocator : "Allocator for the returned `PolyMesh`"

 @return "Owned watertight triangulated `PolyMesh`"
 @return? INVALID_SDF_ARGS, SDF_EMPTY_SURFACE, SDF_LIMIT_EXCEEDED
*>
fn PolyMesh? sdf_extract_mesh(
	SdfGraph* graph,
	SdfNodeId root,
	SdfExtractOptions opts = DEFAULT_SDF_EXTRACT_OPTIONS,
	Allocator allocator = mem) => @pool()
{
	if (!math::is_finite(opts.voxel_size) || opts.voxel_size < 0.0) return INVALID_SDF_ARGS~;
	if (opts.voxel_size == 0.0 && (opts.resolution < MIN_SDF_RESOLUTION || opts.resolution > MAX_SDF_RESOLUTION))
	{
		return INVALID_SDF_ARGS~;
	}
	if (!math::is_finite(opts.iso_level)) return INVALID_SDF_ARGS~;
	if (opts.project_iters < 0 || opts.project_iters > 32) return INVALID_SDF_ARGS~;
	if (!math::is_finite(opts.smooth_angle_deg) || opts.smooth_angle_deg < 0.0f || opts.smooth_angle_deg > 180.0f)
	{
		return INVALID_SDF_ARGS~;
	}

	sdf_validate_graph(graph, root)!;
	SdfAnalysisCache cache = sdf_analysis_cache_tinit(graph.nodes.len());
	SdfLipBound lip = sdf_node_lip_memo(graph, root, &cache);

	Vec3d bmin;
	Vec3d bmax;
	if (opts.use_custom_bounds)
	{
		if (!opts.custom_bounds.valid
			|| !kmath::is_finite_vec3d(opts.custom_bounds.min)
			|| !kmath::is_finite_vec3d(opts.custom_bounds.max))
		{
			return INVALID_SDF_ARGS~;
		}
		bmin = opts.custom_bounds.min;
		bmax = opts.custom_bounds.max;
		if (bmax.x <= bmin.x || bmax.y <= bmin.y || bmax.z <= bmin.z) return INVALID_SDF_ARGS~;
	}
	else
	{
		SdfBounds auto_b = sdf_node_bounds_memo(graph, root, &cache);
		if (auto_b.empty) return SDF_EMPTY_SURFACE~;
		if (!bounds_is_finite(auto_b)) return SDF_LIMIT_EXCEEDED~;
		if (opts.iso_level > 0.0)
		{
			auto_b = bounds_pad(auto_b, opts.iso_level * lip.iso_stretch);
		}
		bmin = auto_b.min;
		bmax = auto_b.max;
	}

	Vec3d extent = bmax - bmin;
	double max_ext = math::max(extent.x, math::max(extent.y, extent.z));
	if (max_ext <= 1e-12 && opts.voxel_size == 0.0) return SDF_EMPTY_SURFACE~;

	double h = opts.voxel_size > 0.0 ? opts.voxel_size : (max_ext / (double)opts.resolution);
	if (!math::is_finite(h) || h <= 0.0) return INVALID_SDF_ARGS~;

	// Clamp tiny voxel_size to MAX_SDF_RESOLUTION along the longest axis and MAX_SDF_VOXELS total cells.
	if (opts.voxel_size > 0.0 && max_ext > 1e-12)
	{
		double min_h = max_ext / (double)MAX_SDF_RESOLUTION;
		if (h < min_h) h = min_h;
	}

	// Pad by at least 2 full voxels on every side so boundary corners stay strictly outside.
	double cx = math::max(1.0, math::ceil(extent.x / h)) + 4.0;
	double cy = math::max(1.0, math::ceil(extent.y / h)) + 4.0;
	double cz = math::max(1.0, math::ceil(extent.z / h)) + 4.0;
	if (opts.voxel_size > 0.0)
	{
		while (cx * cy * cz > (double)MAX_SDF_VOXELS)
		{
			double ratio = (cx * cy * cz) / (double)MAX_SDF_VOXELS;
			h *= math::pow(ratio, 1.0 / 3.0) * 1.02;
			cx = math::max(1.0, math::ceil(extent.x / h)) + 4.0;
			cy = math::max(1.0, math::ceil(extent.y / h)) + 4.0;
			cz = math::max(1.0, math::ceil(extent.z / h)) + 4.0;
		}
	}

	int nx = (int)cx;
	int ny = (int)cy;
	int nz = (int)cz;
	Vec3d center = (bmin + bmax) * 0.5;
	Vec3d origin = center - (Vec3d){ (double)nx * 0.5 * h, (double)ny * 0.5 * h, (double)nz * 0.5 * h };

	PolyMesh out;
	out.init(allocator);
	defer catch out.free();

	out.smooth_shading = true;
	out.smooth_angle_deg = opts.smooth_angle_deg > 0.0f ? opts.smooth_angle_deg : 60.0f;

	SdfMtField field = {
		.graph = graph,
		.root = root,
		.lip = lip,
		.iso = opts.iso_level,
	};

	MtGridConfig grid_cfg = {
		.origin = origin,
		.h = h,
		.iso = opts.iso_level,
		// Keep clamped cut vertices far enough from corners that triangles exceed MIN_FACE_AREA.
		.t_min = math::clamp(math::max(1e-3, 1e-5 / h), 1e-3, 0.15),
		.nx = nx,
		.ny = ny,
		.nz = nz,
		.sub_cull_2x2 = lip.slack <= 2.0 * h,
		.material = opts.material,
		.max_active_voxels = MAX_SDF_ACTIVE_VOXELS,
		.max_tris = MAX_SDF_TRIS,
	};

	if (catch mt_extract_surface(&field, grid_cfg, &out)) return SDF_LIMIT_EXCEEDED~;
	if (out.faces.len() == 0) return SDF_EMPTY_SURFACE~;

	if (opts.project_iters > 0)
	{
		SdfMtProjector projector = {
			.graph = graph,
			.root = root,
			.iso = opts.iso_level,
			.grad_eps = math::clamp(h * 0.01, 1e-6, 1e-4),
			.max_disp = 0.45 * h,
		};
		mt_relax_project_verts(&out, h, opts.project_iters, false, &projector);
	}

	return out;
}
