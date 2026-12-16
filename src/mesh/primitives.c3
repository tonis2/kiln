<*
 Parametric 3D mesh primitives in native right-handed Y-up space (`1.0 = 1m`).

 Every closed solid primitive is centered at the origin with CCW outward face winding
 and satisfies `check_invariants(&m).ok == true`.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned when a primitive receives non-positive dimensions or out-of-range segment counts. *>
excuse INVALID_PRIMITIVE_ARGS;

<* Upper safety cap on radial/ring/grid subdivisions to prevent accidental OOM. *>
const int MAX_PRIM_SEGS = 256;

<* Upper safety cap on icosphere recursion levels (level 5 = 20,480 triangles). *>
const int MAX_ICOSPHERE_SUBDIV = 5;

struct RingProfile @local
{
	double y;
	double r;
}

fn bool valid_pos(double v) @local @inline => math::is_finite(v) && v > 0.0;

fn bool valid_nonneg(double v) @local @inline => math::is_finite(v) && v >= 0.0;

// Right-handed (det = +1) exact 90-degree rotation mapping canonical +Y onto `axis`.
fn Vec3d orient_from_y(Vec3d p, Axis axis) @local @inline
{
	switch (axis)
	{
		case X: return { p.y, -p.x, p.z };
		case Y: return p;
		case Z: return { p.x, -p.z, p.y };
	}
}

fn PolyMesh build_revolved_solid(double top_y, double bot_y, RingProfile[] rings, int segs, Axis axis, Allocator allocator) @local
{
	PolyMesh out;
	out.init(allocator);

	sz vert_count = 2 + rings.len * (sz)segs;
	sz face_count = (rings.len + 1) * (sz)segs;
	sz loop_count = 2 * 3 * (sz)segs + (rings.len - 1) * 4 * (sz)segs;
	out.verts.reserve(vert_count);
	out.faces.reserve(face_count);
	out.face_verts.reserve(loop_count);

	uint north = out.add_vert(orient_from_y({ 0.0, top_y, 0.0 }, axis));

	// Parameterize theta CCW around +Y (`cos, -sin`) to match `mat4d_rotate_y`.
	double step = (2.0 * math::PI) / (double)segs;
	foreach (ring : rings)
	{
		for (int j = 0; j < segs; j++)
		{
			double theta = step * (double)j;
			Vec3d p = { ring.r * math::cos(theta), ring.y, -ring.r * math::sin(theta) };
			out.add_vert(orient_from_y(p, axis));
		}
	}

	uint south = out.add_vert(orient_from_y({ 0.0, bot_y, 0.0 }, axis));

	// North pole triangle fan.
	for (int j = 0; j < segs; j++)
	{
		uint jn = (uint)((j + 1) % segs);
		out.add_face({ north, 1 + (uint)j, 1 + jn });
	}

	// Intermediate quad bands from top to bottom.
	for (sz ri = 0; ri + 1 < rings.len; ri++)
	{
		uint upper = 1 + (uint)(ri * (sz)segs);
		uint lower = 1 + (uint)((ri + 1) * (sz)segs);
		for (int j = 0; j < segs; j++)
		{
			uint jn = (uint)((j + 1) % segs);
			out.add_face({ lower + (uint)j, lower + jn, upper + jn, upper + (uint)j });
		}
	}

	// South pole triangle fan.
	uint last_ring = 1 + (uint)((rings.len - 1) * (sz)segs);
	for (int j = 0; j < segs; j++)
	{
		uint jn = (uint)((j + 1) % segs);
		out.add_face({ south, last_ring + jn, last_ring + (uint)j });
	}

	return out;
}

<*
 Create an axis-aligned box centered at the origin.

 @param w : "Width along X in meters (> 0)"
 @param h : "Height along Y in meters (> 0)"
 @param d : "Depth along Z in meters (> 0)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned watertight box mesh"
 @return? INVALID_PRIMITIVE_ARGS
*>
fn PolyMesh? prim_box(double w, double h, double d, Allocator allocator = mem)
{
	if (!valid_pos(w) || !valid_pos(h) || !valid_pos(d)) return INVALID_PRIMITIVE_ARGS~;

	PolyMesh out;
	out.init(allocator);
	out.verts.reserve(8);
	out.faces.reserve(6);
	out.face_verts.reserve(24);

	double hx = w * 0.5;
	double hy = h * 0.5;
	double hz = d * 0.5;

	out.add_vert({ -hx, -hy, -hz }); // 0
	out.add_vert({  hx, -hy, -hz }); // 1
	out.add_vert({  hx,  hy, -hz }); // 2
	out.add_vert({ -hx,  hy, -hz }); // 3
	out.add_vert({ -hx, -hy,  hz }); // 4
	out.add_vert({  hx, -hy,  hz }); // 5
	out.add_vert({  hx,  hy,  hz }); // 6
	out.add_vert({ -hx,  hy,  hz }); // 7

	out.add_face({ 4, 5, 6, 7 }); // +Z front
	out.add_face({ 1, 0, 3, 2 }); // -Z back
	out.add_face({ 5, 1, 2, 6 }); // +X right
	out.add_face({ 0, 4, 7, 3 }); // -X left
	out.add_face({ 7, 6, 2, 3 }); // +Y top
	out.add_face({ 0, 1, 5, 4 }); // -Y bottom

	return out;
}

<*
 Create a UV sphere centered at the origin with poles on +/-Y and shared seam vertices.

 @param r : "Radius in meters (> 0)"
 @param segs : "Longitude segments (3..256)"
 @param rings : "Latitude bands from north to south pole (2..256)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned watertight UV sphere mesh"
 @return? INVALID_PRIMITIVE_ARGS
*>
fn PolyMesh? prim_sphere(double r, int segs = 24, int rings = 16, Allocator allocator = mem)
{
	if (!valid_pos(r) || segs < 3 || segs > MAX_PRIM_SEGS || rings < 2 || rings > MAX_PRIM_SEGS)
	{
		return INVALID_PRIMITIVE_ARGS~;
	}

	RingProfile[MAX_PRIM_SEGS] profiles;
	sz count = (sz)(rings - 1);
	for (int i = 1; i < rings; i++)
	{
		double phi = (math::PI * (double)i) / (double)rings;
		profiles[i - 1] = { .y = r * math::cos(phi), .r = r * math::sin(phi) };
	}

	return build_revolved_solid(r, -r, profiles[:count], segs, Y, allocator);
}

fn uint icosphere_midpoint(PolyMesh* out, HashMap {ulong, uint}* cache, uint a, uint b, double r) @local
{
	ulong key = undirected_edge_key(a, b);
	if (try cached = (*cache)[key]) return cached;

	Vec3d mid = (out.verts[a] + out.verts[b]) * 0.5;
	uint idx = out.add_vert(kmath::vec3d_safe_norm(mid) * r);
	(*cache)[key] = idx;
	return idx;
}

<*
 Create a geodesic icosphere by subdividing a regular icosahedron and projecting onto radius `r`.

 @param r : "Radius in meters (> 0)"
 @param subdiv : "Subdivision iterations (0..5)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned watertight triangulated icosphere mesh"
 @return? INVALID_PRIMITIVE_ARGS
*>
fn PolyMesh? prim_icosphere(double r, int subdiv = 2, Allocator allocator = mem)
{
	if (!valid_pos(r) || subdiv < 0 || subdiv > MAX_ICOSPHERE_SUBDIV)
	{
		return INVALID_PRIMITIVE_ARGS~;
	}

	sz factor = (sz)1 << (2 * subdiv);
	sz final_f = 20 * factor;
	sz final_v = 10 * factor + 2;

	PolyMesh out;
	out.init(allocator);
	out.verts.reserve(final_v);
	out.faces.reserve(final_f);
	out.face_verts.reserve(final_f * 3);

	double phi = (1.0 + math::sqrt(5.0)) * 0.5;
	Vec3d[12] base_verts = {
		{ -1.0,  phi,  0.0 },
		{  1.0,  phi,  0.0 },
		{ -1.0, -phi,  0.0 },
		{  1.0, -phi,  0.0 },
		{  0.0, -1.0,  phi },
		{  0.0,  1.0,  phi },
		{  0.0, -1.0, -phi },
		{  0.0,  1.0, -phi },
		{  phi,  0.0, -1.0 },
		{  phi,  0.0,  1.0 },
		{ -phi,  0.0, -1.0 },
		{ -phi,  0.0,  1.0 },
	};

	foreach (v : base_verts)
	{
		out.add_vert(kmath::vec3d_safe_norm(v) * r);
	}

	uint[3][20] base_tris = {
		{ 0, 11, 5 }, { 0, 5, 1 }, { 0, 1, 7 }, { 0, 7, 10 }, { 0, 10, 11 },
		{ 1, 5, 9 }, { 5, 11, 4 }, { 11, 10, 2 }, { 10, 7, 6 }, { 7, 1, 8 },
		{ 3, 9, 4 }, { 3, 4, 2 }, { 3, 2, 6 }, { 3, 6, 8 }, { 3, 8, 9 },
		{ 4, 9, 5 }, { 2, 4, 11 }, { 6, 2, 10 }, { 8, 6, 7 }, { 9, 8, 1 },
	};

	if (subdiv == 0)
	{
		foreach (tri : base_tris) out.add_face(tri[..]);
		return out;
	}

	@pool()
	{
		List {uint[3]} cur_tris;
		cur_tris.tinit(final_f);
		cur_tris.push_all(&base_tris);

		List {uint[3]} next_tris;
		next_tris.tinit(final_f);

		HashMap {ulong, uint} mid_cache;
		mid_cache.tinit(final_v * 3);

		for (int level = 0; level < subdiv; level++)
		{
			next_tris.clear();
			mid_cache.clear();

			foreach (tri : cur_tris)
			{
				uint ab = icosphere_midpoint(&out, &mid_cache, tri[0], tri[1], r);
				uint bc = icosphere_midpoint(&out, &mid_cache, tri[1], tri[2], r);
				uint ca = icosphere_midpoint(&out, &mid_cache, tri[2], tri[0], r);

				next_tris.push({ tri[0], ab, ca });
				next_tris.push({ tri[1], bc, ab });
				next_tris.push({ tri[2], ca, bc });
				next_tris.push({ ab, bc, ca });
			}

			List {uint[3]} swap = cur_tris;
			cur_tris = next_tris;
			next_tris = swap;
		}

		foreach (tri : cur_tris) out.add_face(tri[..]);
	};

	return out;
}

<*
 Create a closed cylinder with n-gon end caps and quad sides centered along `axis`.

 `phase_deg = 0.0` places ring vertex 0 on `+X` when `axis == Y` (CCW around `axis`).

 @param r : "Radius in meters (> 0)"
 @param h : "Height along `axis` in meters (> 0)"
 @param segs : "Radial segments (3..256)"
 @param axis : "Principal symmetry axis"
 @param [&inout] allocator : "Allocator for the returned mesh"
 @param phase_deg : "Start angle offset around `axis` in degrees (finite; 0.0 places vertex 0 on +X for axis = Y)"

 @return "Owned watertight cylinder mesh"
 @return? INVALID_PRIMITIVE_ARGS
*>
fn PolyMesh? prim_cyl(double r, double h, int segs = 24, Axis axis = Y, Allocator allocator = mem, double phase_deg = 0.0)
{
	if (!valid_pos(r) || !valid_pos(h) || segs < 3 || segs > MAX_PRIM_SEGS || !math::is_finite(phase_deg))
	{
		return INVALID_PRIMITIVE_ARGS~;
	}

	return prim_cone(r, r, h, segs, axis, allocator, phase_deg);
}

fn void append_cone_ring(PolyMesh* out, double r, double y, int segs, double phase_rad, double step, Axis axis) @local
{
	for (int j = 0; j < segs; j++)
	{
		double theta = phase_rad + step * (double)j;
		out.add_vert(orient_from_y({ r * math::cos(theta), y, -r * math::sin(theta) }, axis));
	}
}

<*
 Create a closed cone or frustum centered along `axis`.

 Supports pointed top (`r_top == 0`), pointed bottom (`r_bottom == 0`), and frustum (`both > 0`).
 `phase_deg = 0.0` places ring vertex 0 on `+X` when `axis == Y` (CCW around `axis`).

 @param r_bottom : "Radius at `-h/2` along `axis` (>= 0)"
 @param r_top : "Radius at `+h/2` along `axis` (>= 0)"
 @param h : "Height along `axis` in meters (> 0)"
 @param segs : "Radial segments (3..256)"
 @param axis : "Principal symmetry axis"
 @param [&inout] allocator : "Allocator for the returned mesh"
 @param phase_deg : "Start angle offset around `axis` in degrees (finite; 0.0 places vertex 0 on +X for axis = Y)"

 @return "Owned watertight cone or frustum mesh"
 @return? INVALID_PRIMITIVE_ARGS
*>
fn PolyMesh? prim_cone(double r_bottom, double r_top, double h, int segs = 24, Axis axis = Y, Allocator allocator = mem, double phase_deg = 0.0)
{
	if (!valid_nonneg(r_bottom) || !valid_nonneg(r_top)
		|| (r_bottom == 0.0 && r_top == 0.0)
		|| !valid_pos(h)
		|| segs < 3 || segs > MAX_PRIM_SEGS
		|| !math::is_finite(phase_deg))
	{
		return INVALID_PRIMITIVE_ARGS~;
	}

	PolyMesh out;
	out.init(allocator);

	double hh = h * 0.5;
	double step = (2.0 * math::PI) / (double)segs;
	double phase_rad = phase_deg * (math::PI / 180.0);
	uint[MAX_PRIM_SEGS] cap;

	if (r_bottom > 0.0 && r_top > 0.0)
	{
		out.verts.reserve((sz)segs * 2);
		out.faces.reserve((sz)segs + 2);
		out.face_verts.reserve((sz)segs * 6);

		append_cone_ring(&out, r_bottom, -hh, segs, phase_rad, step, axis);
		append_cone_ring(&out, r_top, hh, segs, phase_rad, step, axis);

		for (int j = 0; j < segs; j++)
		{
			uint jn = (uint)((j + 1) % segs);
			uint s = (uint)segs;
			out.add_face({ (uint)j, jn, s + jn, s + (uint)j });
		}

		// Top cap (+Y in canonical space).
		for (int j = 0; j < segs; j++) cap[j] = (uint)(segs + j);
		out.add_face(cap[:segs]);

		// Bottom cap (-Y in canonical space).
		for (int j = 0; j < segs; j++) cap[j] = (uint)(segs - 1 - j);
		out.add_face(cap[:segs]);
	}
	else if (r_bottom > 0.0)
	{
		// Pointed apex at +h/2.
		out.verts.reserve((sz)segs + 1);
		out.faces.reserve((sz)segs + 1);
		out.face_verts.reserve((sz)segs * 4);

		append_cone_ring(&out, r_bottom, -hh, segs, phase_rad, step, axis);
		uint apex = out.add_vert(orient_from_y({ 0.0, hh, 0.0 }, axis));

		for (int j = 0; j < segs; j++)
		{
			uint jn = (uint)((j + 1) % segs);
			out.add_face({ (uint)j, jn, apex });
		}

		for (int j = 0; j < segs; j++) cap[j] = (uint)(segs - 1 - j);
		out.add_face(cap[:segs]);
	}
	else
	{
		// Inverted pointed apex at -h/2.
		out.verts.reserve((sz)segs + 1);
		out.faces.reserve((sz)segs + 1);
		out.face_verts.reserve((sz)segs * 4);

		uint apex = out.add_vert(orient_from_y({ 0.0, -hh, 0.0 }, axis));
		append_cone_ring(&out, r_top, hh, segs, phase_rad, step, axis);

		for (int j = 0; j < segs; j++)
		{
			uint jn = (uint)((j + 1) % segs);
			out.add_face({ apex, 1 + jn, 1 + (uint)j });
		}

		for (int j = 0; j < segs; j++) cap[j] = (uint)(1 + j);
		out.add_face(cap[:segs]);
	}

	return out;
}

<*
 Create a closed genus-1 torus centered at the origin with its ring perpendicular to `axis`.

 @param major_r : "Distance from torus center to tube centerline (> minor_r)"
 @param minor_r : "Tube cross-section radius (> 0)"
 @param major_segs : "Segments around the main ring (3..256)"
 @param minor_segs : "Segments around the tube cross-section (3..256)"
 @param axis : "Symmetry axis through the torus hole"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned watertight genus-1 torus mesh"
 @return? INVALID_PRIMITIVE_ARGS
*>
fn PolyMesh? prim_torus(double major_r, double minor_r, int major_segs = 32, int minor_segs = 16, Axis axis = Y, Allocator allocator = mem)
{
	if (!valid_pos(major_r) || !valid_pos(minor_r) || major_r <= minor_r
		|| major_segs < 3 || major_segs > MAX_PRIM_SEGS
		|| minor_segs < 3 || minor_segs > MAX_PRIM_SEGS)
	{
		return INVALID_PRIMITIVE_ARGS~;
	}

	PolyMesh out;
	out.init(allocator);

	sz total_quads = (sz)major_segs * (sz)minor_segs;
	out.verts.reserve(total_quads);
	out.faces.reserve(total_quads);
	out.face_verts.reserve(total_quads * 4);

	double u_step = (2.0 * math::PI) / (double)major_segs;
	double v_step = (2.0 * math::PI) / (double)minor_segs;

	for (int i = 0; i < major_segs; i++)
	{
		double u = u_step * (double)i;
		double cu = math::cos(u);
		double su = math::sin(u);
		for (int j = 0; j < minor_segs; j++)
		{
			double v = v_step * (double)j;
			double rho = major_r + minor_r * math::cos(v);
			double y = minor_r * math::sin(v);
			out.add_vert(orient_from_y({ rho * cu, y, -rho * su }, axis));
		}
	}

	uint m_segs = (uint)minor_segs;
	for (int i = 0; i < major_segs; i++)
	{
		uint i_cur = (uint)i * m_segs;
		uint i_next = (uint)((i + 1) % major_segs) * m_segs;
		for (int j = 0; j < minor_segs; j++)
		{
			uint j_cur = (uint)j;
			uint j_next = (uint)((j + 1) % minor_segs);
			out.add_face({
				i_cur + j_cur,
				i_next + j_cur,
				i_next + j_next,
				i_cur + j_next,
			});
		}
	}

	return out;
}

<*
 Create a closed capsule centered along `axis` with shaft height `h` and hemispherical caps of radius `r`.

 Total height along `axis` is `h + 2 * r`. When `h == 0`, collapses cleanly into a watertight sphere.

 @param r : "Hemisphere and shaft radius in meters (> 0)"
 @param h : "Cylindrical shaft height in meters (>= 0)"
 @param segs : "Radial segments (3..256)"
 @param rings : "Latitude rings per hemisphere (1..256)"
 @param axis : "Principal symmetry axis"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned watertight capsule mesh"
 @return? INVALID_PRIMITIVE_ARGS
*>
fn PolyMesh? prim_capsule(double r, double h, int segs = 24, int rings = 8, Axis axis = Y, Allocator allocator = mem)
{
	if (!valid_pos(r) || !valid_nonneg(h)
		|| segs < 3 || segs > MAX_PRIM_SEGS
		|| rings < 1 || rings > MAX_PRIM_SEGS)
	{
		return INVALID_PRIMITIVE_ARGS~;
	}

	RingProfile[MAX_PRIM_SEGS * 2] profiles;
	sz count = 0;
	double hh = h * 0.5;

	// Upper hemisphere rings from north pole down toward +hh.
	for (int i = 1; i < rings; i++)
	{
		double phi = (math::HALF_PI * (double)i) / (double)rings;
		profiles[count++] = { .y = hh + r * math::cos(phi), .r = r * math::sin(phi) };
	}

	// Avoid zero-area shaft quads when `h == 0` by sharing one equator ring.
	if (h > 0.0)
	{
		profiles[count++] = { .y = hh, .r = r };
		profiles[count++] = { .y = -hh, .r = r };
	}
	else
	{
		profiles[count++] = { .y = 0.0, .r = r };
	}

	// Lower hemisphere rings from -hh down toward south pole.
	for (int i = 1; i < rings; i++)
	{
		double phi = math::HALF_PI + (math::HALF_PI * (double)i) / (double)rings;
		profiles[count++] = { .y = -hh + r * math::cos(phi), .r = r * math::sin(phi) };
	}

	return build_revolved_solid(hh + r, -(hh + r), profiles[:count], segs, axis, allocator);
}

<*
 Create a subdivided open grid in the XZ plane at `y = 0` facing `+Y`.

 @param w : "Width along X in meters (> 0)"
 @param d : "Depth along Z in meters (> 0)"
 @param segs_x : "Grid divisions along X (1..256)"
 @param segs_z : "Grid divisions along Z (1..256)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned open plane mesh facing `+Y`"
 @return? INVALID_PRIMITIVE_ARGS
*>
fn PolyMesh? prim_plane(double w, double d, int segs_x = 1, int segs_z = 1, Allocator allocator = mem)
{
	if (!valid_pos(w) || !valid_pos(d)
		|| segs_x < 1 || segs_x > MAX_PRIM_SEGS
		|| segs_z < 1 || segs_z > MAX_PRIM_SEGS)
	{
		return INVALID_PRIMITIVE_ARGS~;
	}

	PolyMesh out;
	out.init(allocator);

	sz cols = (sz)(segs_x + 1);
	sz rows = (sz)(segs_z + 1);
	sz quads = (sz)segs_x * (sz)segs_z;
	out.verts.reserve(cols * rows);
	out.faces.reserve(quads);
	out.face_verts.reserve(quads * 4);

	double x0 = -w * 0.5;
	double z0 = -d * 0.5;
	double dx = w / (double)segs_x;
	double dz = d / (double)segs_z;

	for (int iz = 0; iz <= segs_z; iz++)
	{
		double z = z0 + dz * (double)iz;
		for (int ix = 0; ix <= segs_x; ix++)
		{
			out.add_vert({ x0 + dx * (double)ix, 0.0, z });
		}
	}

	uint stride = (uint)cols;
	for (int iz = 0; iz < segs_z; iz++)
	{
		for (int ix = 0; ix < segs_x; ix++)
		{
			uint v00 = (uint)iz * stride + (uint)ix;
			uint v10 = v00 + 1;
			uint v01 = v00 + stride;
			uint v11 = v01 + 1;
			out.add_face({ v00, v01, v11, v10 });
		}
	}

	return out;
}
