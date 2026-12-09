<*
 Signed Distance Field (SDF) organic sculpting graph and watertight mesh extractor.

 Evaluates analytic primitives, smooth/sharp CSG combinators, and spatial modifiers in
 native right-handed Y-up space (`1.0 = 1m`). Extracts guaranteed closed 2-manifold
 triangle meshes via coarse block-culled Kuhn 6-tetrahedra Marching Tetrahedra followed
 by optional guarded tangent relaxation and Newton isosurface projection.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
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
const int MAX_SDF_RESOLUTION = 160;

<* Maximum total grid cells permitted during extraction (`160^3`). *>
const sz MAX_SDF_VOXELS = 160 * 160 * 160;

<* Maximum expression tree nesting depth permitted during extraction. *>
const int MAX_SDF_DEPTH = 128;

<* Safety cap on emitted triangles during extraction. *>
const sz MAX_SDF_TRIS = 4_000_000;

<* Node operation or primitive kind in an `SdfGraph`. *>
enum SdfNodeKind : char
{
	SPHERE,
	BOX,
	ROUND_BOX,
	CAPSULE,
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
}

<* One immutable node inside an `SdfGraph`. *>
struct SdfNode
{
	SdfNodeKind kind;   // primitive, CSG combinator, or modifier kind
	SdfNodeId a;        // first child node (or `NO_SDF_NODE` for primitives)
	SdfNodeId b;        // second child node for binary CSG (or `NO_SDF_NODE`)
	Vec3d v0;           // half_extents / radii / capsule `a` / unit plane normal
	Vec3d v1;           // capsule `b`
	double p0;          // radius / major_r / radius_bottom / offset / blend `k` / amp / thickness
	double p1;          // minor_r / radius_top / height (CYL) / freq / min_scale
	double p2;          // height (CONE) / max_scale (TRANSFORM)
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
	int resolution;         // grid cells along longest axis (`8..160`; ignored when `voxel_size > 0`)
	double voxel_size;      // optional cell size in meters (> 0 overrides `resolution`, clamped to <= 160^3 cells)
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
	double lip;         // multiplicative Lipschitz upper bound (>= 1.0)
	double slack;       // additive jump/displacement slack (>= 0.0)
	double iso_stretch; // conservative world-space expansion factor per unit positive iso_level
}

// Kuhn 6-tetrahedra decomposition of unit cube corners `dx | (dy << 1) | (dz << 2)`.
// Every tet has positive orientation (`det > 0`) and opposite cube faces share identical diagonals.
const char[4][6] KUHN_TETS @local = {
	{ 0, 1, 3, 7 },
	{ 0, 1, 7, 5 },
	{ 0, 2, 7, 3 },
	{ 0, 2, 6, 7 },
	{ 0, 4, 5, 7 },
	{ 0, 4, 7, 6 },
};

// Local endpoint indices (0..3) for each of the 6 edges of a tetrahedron.
const char[2][6] TET_EDGE_CORNERS @local = {
	{ 0, 1 }, // 0: e01
	{ 0, 2 }, // 1: e02
	{ 0, 3 }, // 2: e03
	{ 1, 2 }, // 3: e12
	{ 1, 3 }, // 4: e13
	{ 2, 3 }, // 5: e23
};

// Triangle count (0, 1, or 2) emitted for each 4-bit inside mask (`d <= iso`).
const char[16] TET_TRI_COUNT @local = {
	0, 1, 1, 2, 1, 2, 2, 1,
	1, 2, 2, 1, 2, 1, 1, 0,
};

// Outward CCW edge triples (up to 2 triangles = 6 edge indices) per inside mask for a positive tet.
const char[6][16] TET_TRI_EDGES @local = {
	{ 0, 0, 0, 0, 0, 0 }, // 0
	{ 0, 1, 2, 0, 0, 0 }, // 1: v0 inside
	{ 0, 4, 3, 0, 0, 0 }, // 2: v1 inside
	{ 1, 2, 4, 1, 4, 3 }, // 3: v0, v1 inside
	{ 1, 3, 5, 0, 0, 0 }, // 4: v2 inside
	{ 0, 3, 5, 0, 5, 2 }, // 5: v0, v2 inside
	{ 0, 4, 5, 0, 5, 1 }, // 6: v1, v2 inside
	{ 2, 4, 5, 0, 0, 0 }, // 7: v3 outside
	{ 2, 5, 4, 0, 0, 0 }, // 8: v3 inside
	{ 0, 5, 4, 0, 1, 5 }, // 9: v0, v3 inside
	{ 0, 5, 3, 0, 2, 5 }, // 10: v1, v3 inside
	{ 1, 5, 3, 0, 0, 0 }, // 11: v2 outside
	{ 1, 4, 2, 1, 3, 4 }, // 12: v2, v3 inside
	{ 0, 3, 4, 0, 0, 0 }, // 13: v1 outside
	{ 0, 2, 1, 0, 0, 0 }, // 14: v0 outside
	{ 0, 0, 0, 0, 0, 0 }, // 15
};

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
fn Mat4d mat4d_invert_affine(Mat4d fwd) @local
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

fn SdfBounds sdf_node_bounds(SdfGraph* graph, SdfNodeId id) @local
{
	SdfNode* n = &graph.nodes[(sz)(int)id];
	switch (n.kind)
	{
		case SPHERE:
			Vec3d r = { n.p0, n.p0, n.p0 };
			return { .min = -r, .max = r, .empty = false };

		case BOX:
		case ROUND_BOX:
			return { .min = -n.v0, .max = n.v0, .empty = false };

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
			return { .min = lo - r, .max = hi + r, .empty = false };

		case TORUS:
			double xz = n.p0 + n.p1;
			double y = n.p1;
			return { .min = { -xz, -y, -xz }, .max = { xz, y, xz }, .empty = false };

		case ELLIPSOID:
			return { .min = -n.v0, .max = n.v0, .empty = false };

		case CONE:
			double rm = math::max(n.p0, n.p1);
			double hh = n.p2 * 0.5;
			return { .min = { -rm, -hh, -rm }, .max = { rm, hh, rm }, .empty = false };

		case CYL:
			double r = n.p0;
			double hh = n.p1 * 0.5;
			return { .min = { -r, -hh, -r }, .max = { r, hh, r }, .empty = false };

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
			return b;

		case UNION:
			SdfBounds ba = sdf_node_bounds(graph, n.a);
			SdfBounds bb = sdf_node_bounds(graph, n.b);
			double k = math::max(n.p0, 0.0);
			if (ba.empty) return bounds_pad(bb, k);
			if (bb.empty) return bounds_pad(ba, k);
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
			return bounds_pad(merged, k);

		case SUBTRACT:
			SdfBounds ba = sdf_node_bounds(graph, n.a);
			return bounds_pad(ba, math::max(n.p0, 0.0));

		case INTERSECT:
			SdfBounds ba = sdf_node_bounds(graph, n.a);
			SdfBounds bb = sdf_node_bounds(graph, n.b);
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

		case TRANSFORM:
			SdfBounds bc = sdf_node_bounds(graph, n.a);
			if (bc.empty) return empty_bounds();
			if (!bounds_is_finite(bc)) return unbounded_bounds();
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
			return { .min = xformed.min, .max = xformed.max, .empty = false };

		case DISPLACE:
			return bounds_pad(sdf_node_bounds(graph, n.a), math::abs(n.p0));

		case SHELL:
			return bounds_pad(sdf_node_bounds(graph, n.a), n.p0 * 0.5);

		case ROUND:
			return bounds_pad(sdf_node_bounds(graph, n.a), n.p0);

		case MIRROR:
			SdfBounds bc = sdf_node_bounds(graph, n.a);
			if (bc.empty) return empty_bounds();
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
			return bc;
	}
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
fn Aabb3d SdfGraph.bounds(&self, SdfNodeId root)
{
	SdfBounds b = sdf_node_bounds(self, root);
	if (!bounds_is_finite(b)) return {};
	return { .min = b.min, .max = b.max, .valid = true };
}

// Validate node references and recursion depth before running extraction.
fn int? sdf_validate_depth(SdfGraph* graph, SdfNodeId id, int depth) @local
{
	if (!graph.valid_node(id)) return INVALID_SDF_ARGS~;
	if (depth > MAX_SDF_DEPTH) return SDF_LIMIT_EXCEEDED~;
	SdfNode* n = &graph.nodes[(sz)(int)id];
	switch (n.kind)
	{
		case SPHERE:
		case BOX:
		case ROUND_BOX:
		case CAPSULE:
		case TORUS:
		case ELLIPSOID:
		case CONE:
		case CYL:
		case PLANE:
			return depth;
		case UNION:
		case SUBTRACT:
		case INTERSECT:
			int da = sdf_validate_depth(graph, n.a, depth + 1)!;
			int db = sdf_validate_depth(graph, n.b, depth + 1)!;
			return math::max(da, db);
		case TRANSFORM:
		case DISPLACE:
		case SHELL:
		case ROUND:
		case MIRROR:
			return sdf_validate_depth(graph, n.a, depth + 1)!;
	}
}

// Compute provably safe block-culling Lipschitz factor, additive slack, and positive-iso stretch.
fn SdfLipBound sdf_node_lip(SdfGraph* graph, SdfNodeId id) @local
{
	SdfNode* n = &graph.nodes[(sz)(int)id];
	switch (n.kind)
	{
		case SPHERE:
		case BOX:
		case ROUND_BOX:
		case CAPSULE:
		case TORUS:
		case CONE:
		case CYL:
		case PLANE:
			return { .lip = 1.0, .slack = 0.0, .iso_stretch = 1.0 };

		case ELLIPSOID:
			double rmin = math::min(n.v0.x, math::min(n.v0.y, n.v0.z));
			double rmax = math::max(n.v0.x, math::max(n.v0.y, n.v0.z));
			double ratio = rmax / math::max(rmin, 1e-12);
			return { .lip = ratio * ratio, .slack = rmax - rmin, .iso_stretch = ratio };

		case UNION:
		case SUBTRACT:
		case INTERSECT:
			SdfLipBound la = sdf_node_lip(graph, n.a);
			SdfLipBound lb = sdf_node_lip(graph, n.b);
			return {
				.lip = math::max(la.lip, lb.lip),
				.slack = math::max(la.slack, lb.slack),
				.iso_stretch = math::max(la.iso_stretch, lb.iso_stretch),
			};

		case TRANSFORM:
			SdfLipBound lc = sdf_node_lip(graph, n.a);
			double ratio = n.p2 / math::max(n.p1, 1e-15);
			return {
				.lip = lc.lip,
				.slack = lc.slack * n.p1,
				.iso_stretch = lc.iso_stretch * ratio,
			};

		case DISPLACE:
			SdfLipBound lc = sdf_node_lip(graph, n.a);
			// Zero-centered noise spans [-1, 1], so two samples differ by at most 2 * |amp|.
			return {
				.lip = lc.lip,
				.slack = lc.slack + 2.0 * math::abs(n.p0),
				.iso_stretch = lc.iso_stretch,
			};

		case SHELL:
		case ROUND:
		case MIRROR:
			return sdf_node_lip(graph, n.a);
	}
}

fn ulong grid_edge_key(uint c0, uint c1) @local @inline
{
	uint lo = c0 < c1 ? c0 : c1;
	uint hi = c0 < c1 ? c1 : c0;
	return ((ulong)lo << 32) | (ulong)hi;
}

// Fetch or emit the welded zero-crossing vertex on grid edge `(c0, c1)`.
fn uint get_or_add_edge_vert(
	PolyMesh* mesh,
	HashMap {ulong, uint}* edge_verts,
	uint c0,
	Vec3d p0,
	double d0,
	uint c1,
	Vec3d p1,
	double d1,
	double iso,
	double t_min) @local
{
	ulong key = grid_edge_key(c0, c1);
	if (try existing = (*edge_verts)[key]) return existing;

	// Always interpolate from lower corner id to higher for deterministic bit-exact placement.
	Vec3d a_p = p0;
	Vec3d b_p = p1;
	double a_d = d0;
	double b_d = d1;
	if (c1 < c0)
	{
		a_p = p1;
		b_p = p0;
		a_d = d1;
		b_d = d0;
	}

	double denom = b_d - a_d;
	double t = math::abs(denom) > 1e-18 ? (iso - a_d) / denom : 0.5;
	t = math::clamp(t, t_min, 1.0 - t_min);
	uint vid = mesh.add_vert(a_p + (b_p - a_p) * t);
	(*edge_verts)[key] = vid;
	return vid;
}

// Verify every triangle incident to `vi` remains non-degenerate and unflipped at `cand`.
fn bool vertex_move_is_safe(
	PolyMesh* mesh,
	uint vi,
	Vec3d cand,
	sz[] vert_tri_head,
	sz[] corner_next,
	sz[] corner_tri) @local
{
	if (!kmath::is_finite_vec3d(cand)) return false;

	Vec3d old_pos = mesh.verts[vi];
	sz cur = vert_tri_head[vi];
	while (cur >= 0)
	{
		sz fi = corner_tri[cur];
		sz base = mesh.faces[fi].start;
		uint i0 = mesh.face_verts[base];
		uint i1 = mesh.face_verts[base + 1];
		uint i2 = mesh.face_verts[base + 2];

		Vec3d o0 = i0 == vi ? old_pos : mesh.verts[i0];
		Vec3d o1 = i1 == vi ? old_pos : mesh.verts[i1];
		Vec3d o2 = i2 == vi ? old_pos : mesh.verts[i2];
		Vec3d old_cross = (o1 - o0).cross(o2 - o0);
		double old_len_sq = old_cross.dot(old_cross);
		if (old_len_sq <= 0.0) return false;
		double old_len = math::sqrt(old_len_sq);
		double old_area = 0.5 * old_len;

		Vec3d n0 = i0 == vi ? cand : mesh.verts[i0];
		Vec3d n1 = i1 == vi ? cand : mesh.verts[i1];
		Vec3d n2 = i2 == vi ? cand : mesh.verts[i2];
		Vec3d new_cross = (n1 - n0).cross(n2 - n0);
		double new_len_sq = new_cross.dot(new_cross);
		if (new_len_sq <= 0.0) return false;
		double new_len = math::sqrt(new_len_sq);
		double new_area = 0.5 * new_len;

		double area_floor = math::max(MIN_FACE_AREA * 2.0, old_area * 0.1);
		if (new_area <= area_floor) return false;

		double cos_angle = old_cross.dot(new_cross) / (old_len * new_len);
		if (cos_angle <= 0.3) return false;

		cur = corner_next[cur];
	}
	return true;
}

// Guarded Gauss-Seidel tangent Laplacian relaxation + Newton projection onto `f(p) = iso`.
fn void project_surface_verts(
	PolyMesh* mesh,
	SdfGraph* graph,
	SdfNodeId root,
	double iso,
	double h,
	int iters) @local
{
	sz n_verts = mesh.verts.len();
	sz n_faces = mesh.faces.len();
	if (n_verts == 0 || n_faces == 0 || iters <= 0) return;

	Vec3d[] orig_pos = alloc::new_array(tmem, Vec3d, n_verts);
	for (sz i = 0; i < n_verts; i++) orig_pos[i] = mesh.verts[i];

	// Build vertex -> incident triangle linked list in scratch memory.
	sz[] vert_tri_head = alloc::new_array(tmem, sz, n_verts);
	foreach (&hd : vert_tri_head) *hd = -1;
	sz[] corner_next = alloc::new_array(tmem, sz, mesh.face_verts.len());
	sz[] corner_tri = alloc::new_array(tmem, sz, mesh.face_verts.len());

	for (sz fi = 0; fi < n_faces; fi++)
	{
		Face f = mesh.faces[fi];
		for (sz k = 0; k < f.count; k++)
		{
			sz slot = f.start + k;
			uint vi = mesh.face_verts[slot];
			corner_next[slot] = vert_tri_head[vi];
			corner_tri[slot] = fi;
			vert_tri_head[vi] = slot;
		}
	}

	double max_disp = 0.45 * h;
	double grad_eps = math::clamp(h * 0.01, 1e-6, 1e-4);

	for (int iter = 0; iter < iters; iter++)
	{
		for (sz vi = 0; vi < n_verts; vi++)
		{
			sz cur = vert_tri_head[vi];
			if (cur < 0) continue;

			Vec3d p = mesh.verts[vi];

			// In a closed 2-manifold fan, every 1-ring neighbor appears twice across incident tris.
			Vec3d sum = { 0, 0, 0 };
			int count = 0;
			while (cur >= 0)
			{
				sz fi = corner_tri[cur];
				sz base = mesh.faces[fi].start;
				for (sz k = 0; k < 3; k++)
				{
					uint u = mesh.face_verts[base + k];
					if (u != (uint)vi)
					{
						sum += mesh.verts[u];
						count++;
					}
				}
				cur = corner_next[cur];
			}

			Vec3d g0 = sdf_grad_raw(graph, root, p, grad_eps);
			Vec3d p_smooth = p;
			if (count > 0)
			{
				Vec3d avg = sum / (double)count;
				Vec3d lap = avg - p;
				Vec3d n0 = kmath::vec3d_safe_norm(g0);
				Vec3d tang = lap - n0 * lap.dot(n0);
				p_smooth = p + tang * 0.25;
			}

			// Newton step onto `f(p) = iso` using true gradient magnitude.
			Vec3d cand = p_smooth;
			double d = graph.eval(root, p_smooth) - iso;
			Vec3d g = sdf_grad_raw(graph, root, p_smooth, grad_eps);
			double g_sq = g.dot(g);
			if (g_sq > 1e-18)
			{
				Vec3d step = g * (d / g_sq);
				double step_len = math::sqrt(step.dot(step));
				if (step_len > max_disp) step *= max_disp / step_len;
				cand = p_smooth - step;
			}

			Vec3d from_orig = cand - orig_pos[vi];
			double orig_dist = math::sqrt(from_orig.dot(from_orig));
			if (orig_dist > max_disp)
			{
				cand = orig_pos[vi] + from_orig * (max_disp / orig_dist);
			}

			if (vertex_move_is_safe(mesh, (uint)vi, cand, vert_tri_head, corner_next, corner_tri))
			{
				mesh.verts[vi] = cand;
				continue;
			}

			// Fallback: pure Newton projection without tangent smoothing near sharp creases.
			double g0_sq = g0.dot(g0);
			if (g0_sq > 1e-18)
			{
				double d_raw = graph.eval(root, p) - iso;
				Vec3d step = g0 * (d_raw / g0_sq);
				double step_len = math::sqrt(step.dot(step));
				if (step_len > max_disp) step *= max_disp / step_len;
				Vec3d newton_cand = p - step;
				Vec3d d_orig = newton_cand - orig_pos[vi];
				double d_len = math::sqrt(d_orig.dot(d_orig));
				if (d_len > max_disp) newton_cand = orig_pos[vi] + d_orig * (max_disp / d_len);
				if (vertex_move_is_safe(mesh, (uint)vi, newton_cand, vert_tri_head, corner_next, corner_tri))
				{
					mesh.verts[vi] = newton_cand;
				}
			}
		}
	}
}

struct GridContext @local
{
	SdfGraph* graph;
	SdfNodeId root;
	Vec3d origin;
	double h;
	double iso;
	double t_min;
	int stride_y;
	int stride_z;
	MatId material;
}

// March one active `4x4x4` block of cells using Kuhn 6-tetrahedra Marching Tetrahedra.
fn void? march_active_block(
	GridContext* ctx,
	PolyMesh* out,
	HashMap {ulong, uint}* edge_verts,
	int bx, int by, int bz,
	int sx_c, int sy_c, int sz_c) @local
{
	int cx_n = sx_c + 1;
	int cy_n = sy_c + 1;
	int cz_n = sz_c + 1;
	int b_sy = cx_n;
	int b_sz = cx_n * cy_n;

	double[125] block_d;
	Vec3d[125] block_p;
	bool any_in = false;
	bool any_out = false;

	for (int lz = 0; lz < cz_n; lz++)
	{
		double pz = ctx.origin.z + (double)(bz + lz) * ctx.h;
		for (int ly = 0; ly < cy_n; ly++)
		{
			double py = ctx.origin.y + (double)(by + ly) * ctx.h;
			for (int lx = 0; lx < cx_n; lx++)
			{
				int bi = lx + ly * b_sy + lz * b_sz;
				Vec3d pt = { ctx.origin.x + (double)(bx + lx) * ctx.h, py, pz };
				double dv = ctx.graph.eval(ctx.root, pt);
				block_p[bi] = pt;
				block_d[bi] = dv;
				if (dv <= ctx.iso) { any_in = true; } else { any_out = true; }
			}
		}
	}

	if (!any_in || !any_out) return;

	for (int lz = 0; lz < sz_c; lz++)
	{
		int gz = bz + lz;
		for (int ly = 0; ly < sy_c; ly++)
		{
			int gy = by + ly;
			for (int lx = 0; lx < sx_c; lx++)
			{
				int gx = bx + lx;
				int base_b = lx + ly * b_sy + lz * b_sz;
				int[8] bi_c = {
					base_b,
					base_b + 1,
					base_b + b_sy,
					base_b + 1 + b_sy,
					base_b + b_sz,
					base_b + 1 + b_sz,
					base_b + b_sy + b_sz,
					base_b + 1 + b_sy + b_sz,
				};

				uint cell_mask = 0;
				double[8] cd;
				for (int c = 0; c < 8; c++)
				{
					cd[c] = block_d[bi_c[c]];
					if (cd[c] <= ctx.iso) cell_mask |= (1u << c);
				}
				if (cell_mask == 0 || cell_mask == 255) continue;

				uint base_g = (uint)(gx + gy * ctx.stride_y + gz * ctx.stride_z);
				uint[8] cid = {
					base_g,
					base_g + 1,
					base_g + (uint)ctx.stride_y,
					base_g + 1 + (uint)ctx.stride_y,
					base_g + (uint)ctx.stride_z,
					base_g + 1 + (uint)ctx.stride_z,
					base_g + (uint)ctx.stride_y + (uint)ctx.stride_z,
					base_g + 1 + (uint)ctx.stride_y + (uint)ctx.stride_z,
				};

				march_cell_tets(ctx, out, edge_verts, &block_p, &bi_c, &cd, &cid)!;
			}
		}
	}
}

fn void? march_cell_tets(
	GridContext* ctx,
	PolyMesh* out,
	HashMap {ulong, uint}* edge_verts,
	Vec3d[125]* block_p,
	int[8]* bi_c,
	double[8]* cd,
	uint[8]* cid) @local
{
	for (int ti = 0; ti < 6; ti++)
	{
		char[4] tc = KUHN_TETS[ti];
		uint tmask = 0;
		for (int v = 0; v < 4; v++)
		{
			if ((*cd)[tc[v]] <= ctx.iso) tmask |= (1u << v);
		}
		int tri_n = (int)TET_TRI_COUNT[tmask];
		if (tri_n == 0) continue;

		if (out.faces.len() + (sz)tri_n > MAX_SDF_TRIS) return SDF_LIMIT_EXCEEDED~;

		char[6] edges = TET_TRI_EDGES[tmask];
		for (int k = 0; k < tri_n; k++)
		{
			uint[3] tri_v;
			for (int m = 0; m < 3; m++)
			{
				char e = edges[k * 3 + m];
				int c0 = tc[TET_EDGE_CORNERS[e][0]];
				int c1 = tc[TET_EDGE_CORNERS[e][1]];
				tri_v[m] = get_or_add_edge_vert(
					out, edge_verts,
					(*cid)[c0], (*block_p)[(*bi_c)[c0]], (*cd)[c0],
					(*cid)[c1], (*block_p)[(*bi_c)[c1]], (*cd)[c1],
					ctx.iso, ctx.t_min);
			}
			out.add_face(tri_v[..], ctx.material);
		}
	}
}

<*
 Extract a closed watertight `PolyMesh` isosurface from `graph` at node `root`.

 Uses coarse `4x4x4` block culling and Kuhn 6-tetrahedra Marching Tetrahedra with canonical
 edge vertex welding, followed by optional guarded tangent relaxation and Newton projection.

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

	(void)sdf_validate_depth(graph, root, 0)!;
	SdfLipBound lip = sdf_node_lip(graph, root);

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
		SdfBounds auto_b = sdf_node_bounds(graph, root);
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
	defer (catch err) out.free();

	out.smooth_shading = true;
	out.smooth_angle_deg = opts.smooth_angle_deg > 0.0f ? opts.smooth_angle_deg : 60.0f;

	GridContext ctx = {
		.graph = graph,
		.root = root,
		.origin = origin,
		.h = h,
		.iso = opts.iso_level,
		// Keep clamped cut vertices far enough from corners that triangles exceed MIN_FACE_AREA.
		.t_min = math::clamp(math::max(1e-3, 1e-5 / h), 1e-3, 0.15),
		.stride_y = nx + 1,
		.stride_z = (nx + 1) * (ny + 1),
		.material = opts.material,
	};

	HashMap {ulong, uint} edge_verts;
	edge_verts.tinit((sz)(nx + ny + nz) * 64 + 256);

	const int BLOCK = 4;
	for (int bz = 0; bz < nz; bz += BLOCK)
	{
		int z1 = math::min(bz + BLOCK, nz);
		int sz_c = z1 - bz;
		for (int by = 0; by < ny; by += BLOCK)
		{
			int y1 = math::min(by + BLOCK, ny);
			int sy_c = y1 - by;
			for (int bx = 0; bx < nx; bx += BLOCK)
			{
				int x1 = math::min(bx + BLOCK, nx);
				int sx_c = x1 - bx;

				Vec3d blk_center = {
					origin.x + (double)(bx + x1) * 0.5 * h,
					origin.y + (double)(by + y1) * 0.5 * h,
					origin.z + (double)(bz + z1) * 0.5 * h,
				};
				double bdx = (double)sx_c * h;
				double bdy = (double)sy_c * h;
				double bdz = (double)sz_c * h;
				double half_diag = 0.5 * math::sqrt(bdx * bdx + bdy * bdy + bdz * bdz);
				double cull_r = half_diag * lip.lip * 1.05 + lip.slack + 1e-6;

				if (math::abs(graph.eval(root, blk_center) - ctx.iso) > cull_r) continue;
				march_active_block(&ctx, &out, &edge_verts, bx, by, bz, sx_c, sy_c, sz_c)!;
			}
		}
	}

	if (out.faces.len() == 0) return SDF_EMPTY_SURFACE~;

	if (opts.project_iters > 0)
	{
		project_surface_verts(&out, graph, root, ctx.iso, h, opts.project_iters);
	}

	return out;
}
