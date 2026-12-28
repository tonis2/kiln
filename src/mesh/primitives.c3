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

// Right-handed (det = +1) exact 90-degree rotation mapping canonical +Z onto `axis`.
fn Vec3d orient_from_z(Vec3d p, Axis axis) @local @inline
{
	switch (axis)
	{
		case X: return { p.z, p.y, -p.x };
		case Y: return { p.x, p.z, -p.y };
		case Z: return p;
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
	out.uvs.reserve(loop_count);

	double max_r = 0.0;
	foreach (ring : rings)
	{
		if (ring.r > max_r) max_r = ring.r;
	}

	// Cumulative meridional arc length increasing from south pole (0) to north pole.
	double[MAX_PRIM_SEGS * 2] v_ring;
	sz n_rings = rings.len;
	double dr_bot = rings[n_rings - 1].r;
	double dy_bot = rings[n_rings - 1].y - bot_y;
	double acc = math::sqrt(dr_bot * dr_bot + dy_bot * dy_bot);
	v_ring[n_rings - 1] = acc;
	for (sz ri = n_rings - 2; ri >= 0; ri--)
	{
		double dr = rings[ri].r - rings[ri + 1].r;
		double dy = rings[ri].y - rings[ri + 1].y;
		acc += math::sqrt(dr * dr + dy * dy);
		v_ring[ri] = acc;
	}
	double dr_top = rings[0].r;
	double dy_top = top_y - rings[0].y;
	double v_north = acc + math::sqrt(dr_top * dr_top + dy_top * dy_top);
	double v_south = 0.0;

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
		double u0 = (double)j * step * max_r;
		double u1 = (double)(j + 1) * step * max_r;
		out.add_face({ north, 1 + (uint)j, 1 + jn });
		out.uvs.push({ (float)(0.5 * (u0 + u1)), (float)v_north });
		out.uvs.push({ (float)u0, (float)v_ring[0] });
		out.uvs.push({ (float)u1, (float)v_ring[0] });
	}

	// Intermediate quad bands from top to bottom.
	for (sz ri = 0; ri + 1 < rings.len; ri++)
	{
		uint upper = 1 + (uint)(ri * (sz)segs);
		uint lower = 1 + (uint)((ri + 1) * (sz)segs);
		float v_hi = (float)v_ring[ri];
		float v_lo = (float)v_ring[ri + 1];
		for (int j = 0; j < segs; j++)
		{
			uint jn = (uint)((j + 1) % segs);
			float u0 = (float)((double)j * step * max_r);
			float u1 = (float)((double)(j + 1) * step * max_r);
			out.add_face({ lower + (uint)j, lower + jn, upper + jn, upper + (uint)j });
			out.uvs.push({ u0, v_lo });
			out.uvs.push({ u1, v_lo });
			out.uvs.push({ u1, v_hi });
			out.uvs.push({ u0, v_hi });
		}
	}

	// South pole triangle fan.
	uint last_ring = 1 + (uint)((rings.len - 1) * (sz)segs);
	float v_last = (float)v_ring[n_rings - 1];
	for (int j = 0; j < segs; j++)
	{
		uint jn = (uint)((j + 1) % segs);
		double u0 = (double)j * step * max_r;
		double u1 = (double)(j + 1) * step * max_r;
		out.add_face({ south, last_ring + jn, last_ring + (uint)j });
		out.uvs.push({ (float)(0.5 * (u0 + u1)), (float)v_south });
		out.uvs.push({ (float)u1, v_last });
		out.uvs.push({ (float)u0, v_last });
	}

	out.uvs_auto = true;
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

	out.fill_default_box_uvs(1.0);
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

	Vec3d mid = (out.verts[(sz)a] + out.verts[(sz)b]) * 0.5;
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
		out.fill_default_box_uvs(1.0);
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

	out.fill_default_box_uvs(1.0);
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
	double circ_r = math::max(r_bottom, r_top);
	uint[MAX_PRIM_SEGS] cap;

	if (r_bottom > 0.0 && r_top > 0.0)
	{
		out.verts.reserve((sz)segs * 2);
		out.faces.reserve((sz)segs + 2);
		out.face_verts.reserve((sz)segs * 6);
		out.uvs.reserve((sz)segs * 6);

		append_cone_ring(&out, r_bottom, -hh, segs, phase_rad, step, axis);
		append_cone_ring(&out, r_top, hh, segs, phase_rad, step, axis);

		for (int j = 0; j < segs; j++)
		{
			uint jn = (uint)((j + 1) % segs);
			uint s = (uint)segs;
			float u0 = (float)((phase_rad + step * (double)j) * circ_r);
			float u1 = (float)((phase_rad + step * (double)(j + 1)) * circ_r);
			out.add_face({ (uint)j, jn, s + jn, s + (uint)j });
			out.uvs.push({ u0, (float)(-hh) });
			out.uvs.push({ u1, (float)(-hh) });
			out.uvs.push({ u1, (float)hh });
			out.uvs.push({ u0, (float)hh });
		}

		// Top cap (+Y in canonical space).
		for (int j = 0; j < segs; j++)
		{
			cap[j] = (uint)(segs + j);
			double theta = phase_rad + step * (double)j;
			out.uvs.push({ (float)(r_top * math::cos(theta)), (float)(r_top * math::sin(theta)) });
		}
		out.add_face(cap[:segs]);

		// Bottom cap (-Y in canonical space).
		for (int j = 0; j < segs; j++)
		{
			int idx = segs - 1 - j;
			cap[j] = (uint)idx;
			double theta = phase_rad + step * (double)idx;
			out.uvs.push({ (float)(r_bottom * math::cos(theta)), (float)(-r_bottom * math::sin(theta)) });
		}
		out.add_face(cap[:segs]);
	}
	else if (r_bottom > 0.0)
	{
		// Pointed apex at +h/2.
		out.verts.reserve((sz)segs + 1);
		out.faces.reserve((sz)segs + 1);
		out.face_verts.reserve((sz)segs * 4);
		out.uvs.reserve((sz)segs * 4);

		append_cone_ring(&out, r_bottom, -hh, segs, phase_rad, step, axis);
		uint apex = out.add_vert(orient_from_y({ 0.0, hh, 0.0 }, axis));

		for (int j = 0; j < segs; j++)
		{
			uint jn = (uint)((j + 1) % segs);
			double u0 = (phase_rad + step * (double)j) * circ_r;
			double u1 = (phase_rad + step * (double)(j + 1)) * circ_r;
			out.add_face({ (uint)j, jn, apex });
			out.uvs.push({ (float)u0, (float)(-hh) });
			out.uvs.push({ (float)u1, (float)(-hh) });
			out.uvs.push({ (float)(0.5 * (u0 + u1)), (float)hh });
		}

		for (int j = 0; j < segs; j++)
		{
			int idx = segs - 1 - j;
			cap[j] = (uint)idx;
			double theta = phase_rad + step * (double)idx;
			out.uvs.push({ (float)(r_bottom * math::cos(theta)), (float)(-r_bottom * math::sin(theta)) });
		}
		out.add_face(cap[:segs]);
	}
	else
	{
		// Inverted pointed apex at -h/2.
		out.verts.reserve((sz)segs + 1);
		out.faces.reserve((sz)segs + 1);
		out.face_verts.reserve((sz)segs * 4);
		out.uvs.reserve((sz)segs * 4);

		uint apex = out.add_vert(orient_from_y({ 0.0, -hh, 0.0 }, axis));
		append_cone_ring(&out, r_top, hh, segs, phase_rad, step, axis);

		for (int j = 0; j < segs; j++)
		{
			uint jn = (uint)((j + 1) % segs);
			double u0 = (phase_rad + step * (double)j) * circ_r;
			double u1 = (phase_rad + step * (double)(j + 1)) * circ_r;
			out.add_face({ apex, 1 + jn, 1 + (uint)j });
			out.uvs.push({ (float)(0.5 * (u0 + u1)), (float)(-hh) });
			out.uvs.push({ (float)u1, (float)hh });
			out.uvs.push({ (float)u0, (float)hh });
		}

		for (int j = 0; j < segs; j++)
		{
			cap[j] = (uint)(1 + j);
			double theta = phase_rad + step * (double)j;
			out.uvs.push({ (float)(r_top * math::cos(theta)), (float)(r_top * math::sin(theta)) });
		}
		out.add_face(cap[:segs]);
	}

	out.uvs_auto = true;
	return out;
}

<*
 Create a closed full or partial-arc torus centered at the origin with its ring perpendicular to `axis`.

 When `arc_deg < 360`, emits a swept partial arc from `phase_deg` to `phase_deg + arc_deg`
 closed with two watertight planar end caps (`genus == 0`).

 @param major_r : "Distance from torus center to tube centerline (> minor_r)"
 @param minor_r : "Tube cross-section radius (> 0)"
 @param major_segs : "Segments around the main ring (3..256)"
 @param minor_segs : "Segments around the tube cross-section (3..256)"
 @param axis : "Symmetry axis through the torus hole"
 @param [&inout] allocator : "Allocator for the returned mesh"
 @param arc_deg : "Sweep arc angle around `axis` in degrees in `(0, 360]`"
 @param phase_deg : "Start angle offset around `axis` in degrees (finite)"

 @return "Owned watertight torus or partial-arc torus mesh"
 @return? INVALID_PRIMITIVE_ARGS
*>
fn PolyMesh? prim_torus(
	double major_r,
	double minor_r,
	int major_segs = 32,
	int minor_segs = 16,
	Axis axis = Y,
	Allocator allocator = mem,
	double arc_deg = 360.0,
	double phase_deg = 0.0)
{
	if (!valid_pos(major_r) || !valid_pos(minor_r) || major_r <= minor_r
		|| major_segs < 3 || major_segs > MAX_PRIM_SEGS
		|| minor_segs < 3 || minor_segs > MAX_PRIM_SEGS
		|| !math::is_finite(arc_deg) || arc_deg <= 0.0 || arc_deg > 360.0
		|| !math::is_finite(phase_deg))
	{
		return INVALID_PRIMITIVE_ARGS~;
	}

	PolyMesh out;
	out.init(allocator);

	bool full_arc = arc_deg >= 360.0 - 1e-6;
	int ring_count = full_arc ? major_segs : (major_segs + 1);
	double phase_rad = phase_deg * (math::PI / 180.0);
	double arc_rad = full_arc ? (2.0 * math::PI) : (arc_deg * (math::PI / 180.0));
	double u_step = arc_rad / (double)major_segs;
	double v_step = (2.0 * math::PI) / (double)minor_segs;

	sz total_quads = (sz)major_segs * (sz)minor_segs;
	sz extra_faces = full_arc ? 0 : 2;
	sz extra_loops = full_arc ? 0 : (2 * (sz)minor_segs);
	out.verts.reserve((sz)ring_count * (sz)minor_segs);
	out.faces.reserve(total_quads + extra_faces);
	out.face_verts.reserve(total_quads * 4 + extra_loops);
	out.uvs.reserve(total_quads * 4 + extra_loops);

	for (int i = 0; i < ring_count; i++)
	{
		double u = phase_rad + u_step * (double)i;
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
		uint i_next = full_arc ? ((uint)((i + 1) % major_segs) * m_segs) : ((uint)(i + 1) * m_segs);
		float u0 = (float)((phase_rad + u_step * (double)i) * major_r);
		float u1 = (float)((phase_rad + u_step * (double)(i + 1)) * major_r);
		for (int j = 0; j < minor_segs; j++)
		{
			uint j_cur = (uint)j;
			uint j_next = (uint)((j + 1) % minor_segs);
			float v0 = (float)(v_step * (double)j * minor_r);
			float v1 = (float)(v_step * (double)(j + 1) * minor_r);
			out.add_face({
				i_cur + j_cur,
				i_next + j_cur,
				i_next + j_next,
				i_cur + j_next,
			});
			out.uvs.push({ u0, v0 });
			out.uvs.push({ u1, v0 });
			out.uvs.push({ u1, v1 });
			out.uvs.push({ u0, v1 });
		}
	}

	if (!full_arc)
	{
		uint[MAX_PRIM_SEGS] cap;
		// Start cap at ring 0 (outward normal opposes +u tangent).
		for (int j = 0; j < minor_segs; j++)
		{
			cap[j] = (uint)j;
			double v = v_step * (double)j;
			out.uvs.push({ (float)(minor_r * math::cos(v)), (float)(minor_r * math::sin(v)) });
		}
		out.add_face(cap[:minor_segs]);

		// End cap at ring `major_segs` (outward normal points along +u tangent).
		uint end_base = (uint)major_segs * m_segs;
		for (int j = 0; j < minor_segs; j++)
		{
			int idx = minor_segs - 1 - j;
			cap[j] = end_base + (uint)idx;
			double v = v_step * (double)idx;
			out.uvs.push({ (float)(-minor_r * math::cos(v)), (float)(minor_r * math::sin(v)) });
		}
		out.add_face(cap[:minor_segs]);
	}

	out.uvs_auto = true;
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

	out.fill_default_box_uvs(1.0);
	return out;
}

<*
 Create a watertight rectangular-section arch ring centered at top (`y >= 0` for `arc_deg == 180` along `Z`).

 In canonical `axis == Z` space, sweeps from `90 - arc_deg / 2` to `90 + arc_deg / 2` degrees
 between inner radius `r` and outer radius `r + width`, extruded across `[-depth/2, +depth/2]`.
 When `arc_deg == 360`, stitches cleanly into a closed genus-1 ring without internal end caps.

 @param r : "Inner arch radius in meters (> 0)"
 @param width : "Radial arch wall thickness in meters (> 0)"
 @param depth : "Extrusion depth along `axis` in meters (> 0)"
 @param segs : "Arc segments (3..256)"
 @param arc_deg : "Angular span in degrees in `(0, 360]`"
 @param axis : "Extrusion axis (`Z` puts arch upright in XY plane)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned watertight arch mesh with metric UVs"
 @return? INVALID_PRIMITIVE_ARGS
*>
fn PolyMesh? prim_arch(
	double r,
	double width,
	double depth,
	int segs = 16,
	double arc_deg = 180.0,
	Axis axis = Z,
	Allocator allocator = mem)
{
	if (!valid_pos(r) || !valid_pos(width) || !valid_pos(depth)
		|| segs < 3 || segs > MAX_PRIM_SEGS
		|| !math::is_finite(arc_deg) || arc_deg <= 0.0 || arc_deg > 360.0)
	{
		return INVALID_PRIMITIVE_ARGS~;
	}

	PolyMesh out;
	out.init(allocator);

	bool full_arc = arc_deg >= 360.0 - 1e-6;
	int stations = full_arc ? segs : (segs + 1);
	double r_in = r;
	double r_out = r + width;
	double hz = depth * 0.5;
	double arc_rad = full_arc ? (2.0 * math::PI) : (arc_deg * (math::PI / 180.0));
	double theta_start = full_arc ? -math::HALF_PI : (math::HALF_PI - 0.5 * arc_rad);
	double step = arc_rad / (double)segs;

	sz quad_count = (sz)segs * 4 + (full_arc ? 0 : 2);
	out.verts.reserve((sz)stations * 4);
	out.faces.reserve(quad_count);
	out.face_verts.reserve(quad_count * 4);
	out.uvs.reserve(quad_count * 4);

	for (int i = 0; i < stations; i++)
	{
		double theta = theta_start + step * (double)i;
		double ct = math::cos(theta);
		double st = math::sin(theta);
		out.add_vert(orient_from_z({ r_in  * ct, r_in  * st, -hz }, axis));
		out.add_vert(orient_from_z({ r_out * ct, r_out * st, -hz }, axis));
		out.add_vert(orient_from_z({ r_out * ct, r_out * st,  hz }, axis));
		out.add_vert(orient_from_z({ r_in  * ct, r_in  * st,  hz }, axis));
	}

	for (int i = 0; i < segs; i++)
	{
		uint b0 = (uint)(i * 4);
		uint b1 = full_arc ? (uint)(((i + 1) % segs) * 4) : (uint)((i + 1) * 4);

		double t0 = theta_start + step * (double)i;
		double t1 = theta_start + step * (double)(i + 1);
		double c0 = math::cos(t0);
		double s0 = math::sin(t0);
		double c1 = math::cos(t1);
		double s1 = math::sin(t1);

		// +Z front face.
		out.add_face({ b0 + 3, b0 + 2, b1 + 2, b1 + 3 });
		out.uvs.push({ (float)(r_in * c0),  (float)(r_in * s0) });
		out.uvs.push({ (float)(r_out * c0), (float)(r_out * s0) });
		out.uvs.push({ (float)(r_out * c1), (float)(r_out * s1) });
		out.uvs.push({ (float)(r_in * c1),  (float)(r_in * s1) });

		// -Z back face.
		out.add_face({ b0 + 0, b1 + 0, b1 + 1, b0 + 1 });
		out.uvs.push({ (float)(-r_in * c0),  (float)(r_in * s0) });
		out.uvs.push({ (float)(-r_in * c1),  (float)(r_in * s1) });
		out.uvs.push({ (float)(-r_out * c1), (float)(r_out * s1) });
		out.uvs.push({ (float)(-r_out * c0), (float)(r_out * s0) });

		// Outer arc wall.
		float uo0 = (float)(step * (double)i * r_out);
		float uo1 = (float)(step * (double)(i + 1) * r_out);
		out.add_face({ b0 + 1, b1 + 1, b1 + 2, b0 + 2 });
		out.uvs.push({ uo0, (float)(-hz) });
		out.uvs.push({ uo1, (float)(-hz) });
		out.uvs.push({ uo1, (float)hz });
		out.uvs.push({ uo0, (float)hz });

		// Inner arc wall.
		float ui0 = (float)(step * (double)i * r_in);
		float ui1 = (float)(step * (double)(i + 1) * r_in);
		out.add_face({ b0 + 0, b0 + 3, b1 + 3, b1 + 0 });
		out.uvs.push({ ui0, (float)(-hz) });
		out.uvs.push({ ui0, (float)hz });
		out.uvs.push({ ui1, (float)hz });
		out.uvs.push({ ui1, (float)(-hz) });
	}

	if (!full_arc)
	{
		// Start cap at i == 0.
		out.add_face({ 0, 1, 2, 3 });
		out.uvs.push({ 0.0f,         (float)(-hz) });
		out.uvs.push({ (float)width, (float)(-hz) });
		out.uvs.push({ (float)width, (float)hz });
		out.uvs.push({ 0.0f,         (float)hz });

		// End cap at i == segs.
		uint be = (uint)(segs * 4);
		out.add_face({ be + 0, be + 3, be + 2, be + 1 });
		out.uvs.push({ 0.0f,         (float)(-hz) });
		out.uvs.push({ 0.0f,         (float)hz });
		out.uvs.push({ (float)width, (float)hz });
		out.uvs.push({ (float)width, (float)(-hz) });
	}

	out.uvs_auto = true;
	return out;
}

<*
 Create a watertight right-triangular wedge centered at the origin.

 High vertical back sits at `z = -d/2`, flat base at `y = -h/2`, and the sloped ramp
 descends from `(-d/2, +h/2)` to `(+d/2, -h/2)`.

 @param w : "Width along X in meters (> 0)"
 @param h : "Height along Y in meters (> 0)"
 @param d : "Depth along Z in meters (> 0)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned watertight wedge mesh with metric UVs"
 @return? INVALID_PRIMITIVE_ARGS
*>
fn PolyMesh? prim_wedge(double w, double h, double d, Allocator allocator = mem)
{
	if (!valid_pos(w) || !valid_pos(h) || !valid_pos(d)) return INVALID_PRIMITIVE_ARGS~;

	PolyMesh out;
	out.init(allocator);
	out.verts.reserve(6);
	out.faces.reserve(5);
	out.face_verts.reserve(18);

	double hx = w * 0.5;
	double hy = h * 0.5;
	double hz = d * 0.5;

	out.add_vert({ -hx, -hy, -hz }); // 0 back-left-bottom
	out.add_vert({  hx, -hy, -hz }); // 1 back-right-bottom
	out.add_vert({  hx, -hy,  hz }); // 2 front-right-bottom
	out.add_vert({ -hx, -hy,  hz }); // 3 front-left-bottom
	out.add_vert({ -hx,  hy, -hz }); // 4 back-left-top
	out.add_vert({  hx,  hy, -hz }); // 5 back-right-top

	out.add_face({ 1, 0, 4, 5 }); // -Z back
	out.add_face({ 0, 1, 2, 3 }); // -Y bottom
	out.add_face({ 3, 2, 5, 4 }); // +Y/+Z sloped ramp
	out.add_face({ 2, 1, 5 });    // +X right triangle
	out.add_face({ 0, 3, 4 });    // -X left triangle

	out.fill_default_box_uvs(1.0);
	return out;
}

<*
 Create a flat-shaded regular `sides`-sided prism centered along `axis`.

 @param r : "Circumradius in meters (> 0)"
 @param h : "Height along `axis` in meters (> 0)"
 @param sides : "Polygon side count (3..256)"
 @param axis : "Principal symmetry axis"
 @param [&inout] allocator : "Allocator for the returned mesh"
 @param phase_deg : "Start angle offset around `axis` in degrees (finite)"

 @return "Owned watertight flat-shaded prism mesh with metric UVs"
 @return? INVALID_PRIMITIVE_ARGS
*>
fn PolyMesh? prim_prism(
	double r,
	double h,
	int sides = 3,
	Axis axis = Y,
	Allocator allocator = mem,
	double phase_deg = 0.0)
{
	if (!valid_pos(r) || !valid_pos(h) || sides < 3 || sides > MAX_PRIM_SEGS || !math::is_finite(phase_deg))
	{
		return INVALID_PRIMITIVE_ARGS~;
	}

	PolyMesh out = prim_cone(r, r, h, sides, axis, allocator, phase_deg)!;
	out.smooth_shading = false;
	return out;
}

<*
 Create a watertight symmetric triangular pitched gable prism.

 In canonical `axis == Z` space, the base rests at `y = 0` spanning `x in [-span/2, +span/2]`,
 the ridge peaks at `(0, rise)`, and the body extrudes across `z in [-depth/2, +depth/2]`.

 @param span : "Base width in meters (> 0)"
 @param rise : "Ridge height above the base in meters (> 0)"
 @param depth : "Extrusion depth along `axis` in meters (> 0)"
 @param axis : "Extrusion axis (`Z` puts gable upright in XY plane)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned watertight gable mesh with metric UVs"
 @return? INVALID_PRIMITIVE_ARGS
*>
fn PolyMesh? prim_gable(
	double span,
	double rise,
	double depth,
	Axis axis = Z,
	Allocator allocator = mem)
{
	if (!valid_pos(span) || !valid_pos(rise) || !valid_pos(depth)) return INVALID_PRIMITIVE_ARGS~;

	PolyMesh out;
	out.init(allocator);
	out.verts.reserve(6);
	out.faces.reserve(5);
	out.face_verts.reserve(18);

	double hs = span * 0.5;
	double hd = depth * 0.5;

	out.add_vert(orient_from_z({ -hs,  0.0, -hd }, axis)); // 0 back-left
	out.add_vert(orient_from_z({  hs,  0.0, -hd }, axis)); // 1 back-right
	out.add_vert(orient_from_z({ 0.0, rise, -hd }, axis)); // 2 back-ridge
	out.add_vert(orient_from_z({ -hs,  0.0,  hd }, axis)); // 3 front-left
	out.add_vert(orient_from_z({  hs,  0.0,  hd }, axis)); // 4 front-right
	out.add_vert(orient_from_z({ 0.0, rise,  hd }, axis)); // 5 front-ridge

	out.add_face({ 0, 1, 4, 3 }); // bottom quad
	out.add_face({ 1, 2, 5, 4 }); // right roof quad
	out.add_face({ 2, 0, 3, 5 }); // left roof quad
	out.add_face({ 3, 4, 5 });    // front triangle
	out.add_face({ 1, 0, 2 });    // back triangle

	out.fill_default_box_uvs(1.0);
	return out;
}

<*
 Create a watertight rectangular (`segs == 0`) or elliptical-cylinder (`segs >= 3`) beam
 spanning from point `a` to point `b` with grain-aligned metric UVs along the beam axis.

 @param a : "Start endpoint in world meters (finite)"
 @param b : "End endpoint in world meters (finite, distinct from `a`)"
 @param w : "Cross-section width along local `right` in meters (> 0)"
 @param h : "Cross-section height along local `up` in meters (> 0)"
 @param extend : "Signed extension added beyond both endpoints along the beam axis (finite, `|b - a| + 2 * extend > 1e-9`)"
 @param segs : "0 for rectangular beam, or 3..256 for rounded/cylindrical beam"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned watertight beam mesh with grain-aligned metric UVs"
 @return? INVALID_PRIMITIVE_ARGS
*>
fn PolyMesh? prim_beam_between(
	Vec3d a,
	Vec3d b,
	double w,
	double h,
	double extend = 0.0,
	int segs = 0,
	Allocator allocator = mem)
{
	if (!kmath::is_finite_vec3d(a) || !kmath::is_finite_vec3d(b)
		|| !valid_pos(w) || !valid_pos(h) || !math::is_finite(extend)
		|| (segs != 0 && (segs < 3 || segs > MAX_PRIM_SEGS)))
	{
		return INVALID_PRIMITIVE_ARGS~;
	}

	Vec3d delta = b - a;
	double len = delta.length();
	double total_len = len + 2.0 * extend;
	if (!math::is_finite(len) || len <= 1e-9 || !math::is_finite(total_len) || total_len <= 1e-9)
	{
		return INVALID_PRIMITIVE_ARGS~;
	}

	Vec3d fwd = delta / len;
	Vec3d ref_up = math::abs(fwd.y) < 0.999 ? (Vec3d){ 0.0, 1.0, 0.0 } : (Vec3d){ 0.0, 0.0, 1.0 };
	Vec3d right = kmath::vec3d_safe_norm(fwd.cross(ref_up));
	// Note: `right = norm(fwd x ref_up)` and `up = right x fwd`, so `(right, fwd, up)` is right-handed.
	Vec3d up = right.cross(fwd);

	Vec3d mid = (a + b) * 0.5;
	double hw = w * 0.5;
	double hh = h * 0.5;
	double hl = total_len * 0.5;

	PolyMesh out;
	out.init(allocator);

	if (segs == 0)
	{
		out.verts.reserve(8);
		out.faces.reserve(6);
		out.face_verts.reserve(24);
		out.uvs.reserve(24);

		out.add_vert(mid - right * hw - up * hh - fwd * hl); // 0
		out.add_vert(mid + right * hw - up * hh - fwd * hl); // 1
		out.add_vert(mid + right * hw + up * hh - fwd * hl); // 2
		out.add_vert(mid - right * hw + up * hh - fwd * hl); // 3
		out.add_vert(mid - right * hw - up * hh + fwd * hl); // 4
		out.add_vert(mid + right * hw - up * hh + fwd * hl); // 5
		out.add_vert(mid + right * hw + up * hh + fwd * hl); // 6
		out.add_vert(mid - right * hw + up * hh + fwd * hl); // 7

		float f_hw = (float)hw;
		float f_hh = (float)hh;
		float f_hl = (float)hl;

		// +fwd end cap (normal +fwd = up x right)
		out.add_face({ 4, 7, 6, 5 });
		out.uvs.push({ -f_hw, -f_hh });
		out.uvs.push({ -f_hw,  f_hh });
		out.uvs.push({  f_hw,  f_hh });
		out.uvs.push({  f_hw, -f_hh });

		// -fwd end cap (normal -fwd = right x up)
		out.add_face({ 0, 1, 2, 3 });
		out.uvs.push({ -f_hw, -f_hh });
		out.uvs.push({  f_hw, -f_hh });
		out.uvs.push({  f_hw,  f_hh });
		out.uvs.push({ -f_hw,  f_hh });

		// +right wall (U along fwd, V along up)
		out.add_face({ 1, 5, 6, 2 });
		out.uvs.push({ -f_hl, -f_hh });
		out.uvs.push({  f_hl, -f_hh });
		out.uvs.push({  f_hl,  f_hh });
		out.uvs.push({ -f_hl,  f_hh });

		// -right wall (U along fwd, V along up)
		out.add_face({ 0, 3, 7, 4 });
		out.uvs.push({ -f_hl, -f_hh });
		out.uvs.push({ -f_hl,  f_hh });
		out.uvs.push({  f_hl,  f_hh });
		out.uvs.push({  f_hl, -f_hh });

		// +up wall (U along fwd, V along right)
		out.add_face({ 3, 2, 6, 7 });
		out.uvs.push({ -f_hl, -f_hw });
		out.uvs.push({ -f_hl,  f_hw });
		out.uvs.push({  f_hl,  f_hw });
		out.uvs.push({  f_hl, -f_hw });

		// -up wall (U along fwd, V along right)
		out.add_face({ 0, 4, 5, 1 });
		out.uvs.push({ -f_hl, -f_hw });
		out.uvs.push({  f_hl, -f_hw });
		out.uvs.push({  f_hl,  f_hw });
		out.uvs.push({ -f_hl,  f_hw });

		out.uvs_auto = true;
		return out;
	}

	double step = (2.0 * math::PI) / (double)segs;
	double circ_r = math::max(hw, hh);
	out.verts.reserve((sz)segs * 2);
	out.faces.reserve((sz)segs + 2);
	out.face_verts.reserve((sz)segs * 6);
	out.uvs.reserve((sz)segs * 6);

	for (int j = 0; j < segs; j++)
	{
		double theta = step * (double)j;
		Vec3d radial = right * (hw * math::cos(theta)) + up * (hh * math::sin(theta));
		out.add_vert(mid + radial - fwd * hl);
	}
	for (int j = 0; j < segs; j++)
	{
		double theta = step * (double)j;
		Vec3d radial = right * (hw * math::cos(theta)) + up * (hh * math::sin(theta));
		out.add_vert(mid + radial + fwd * hl);
	}

	uint s = (uint)segs;
	float f_hl = (float)hl;
	for (int j = 0; j < segs; j++)
	{
		uint jn = (uint)((j + 1) % segs);
		float v0 = (float)(step * (double)j * circ_r);
		float v1 = (float)(step * (double)(j + 1) * circ_r);
		out.add_face({ (uint)j, s + (uint)j, s + jn, jn });
		out.uvs.push({ -f_hl, v0 });
		out.uvs.push({  f_hl, v0 });
		out.uvs.push({  f_hl, v1 });
		out.uvs.push({ -f_hl, v1 });
	}

	uint[MAX_PRIM_SEGS] cap;
	// -fwd cap
	for (int j = 0; j < segs; j++)
	{
		cap[j] = (uint)j;
		double theta = step * (double)j;
		out.uvs.push({ (float)(hw * math::cos(theta)), (float)(hh * math::sin(theta)) });
	}
	out.add_face(cap[:segs]);

	// +fwd cap
	for (int j = 0; j < segs; j++)
	{
		int idx = segs - 1 - j;
		cap[j] = s + (uint)idx;
		double theta = step * (double)idx;
		out.uvs.push({ (float)(-hw * math::cos(theta)), (float)(hh * math::sin(theta)) });
	}
	out.add_face(cap[:segs]);

	out.uvs_auto = true;
	return out;
}
