<*
 B-Mesh / Skin-Modifier skeleton-to-quad-cage solid mesh generator.

 Converts a tree or forest of articulated `SkinNode` joints with elliptical cross-section
 radii and anatomical region tags into a single watertight, 2-manifold, outward-CCW
 `PolyMesh` control cage (or Catmull-Clark smoothed surface when `subdivs > 0`).
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned when `build_skin_tree` receives invalid topology, degenerate geometry, or out-of-range options. *>
excuse INVALID_SKIN_TREE;

<* Minimum valid bone length and cross-section radius in meters. *>
const double SKIN_MIN_EPS = 1e-6;

<* Initial normalized half-extent of a convex hub box (`> SKIN_MAX_PLANE_DIST` to prevent coplanar clips). *>
const double SKIN_HUB_BOX_BOUND = 1.04;

<* Maximum normalized plane offset for a hub branch facet (`< SKIN_HUB_BOX_BOUND`). *>
const double SKIN_MAX_PLANE_DIST = 0.92;

<* Maximum hub plane distance as a fraction of incident bone length. *>
const double SKIN_MAX_BONE_FRAC = 0.40;

<* Minimum dot product gap below `1.0` required between distinct branches on the same hub. *>
const double SKIN_COLLINEAR_DOT_LIMIT = 1.0 - 1e-5;

<* Normalized plane classification epsilon used during convex hub clipping. *>
const double SKIN_CLIP_EPS = 1e-7;

<* Minimum normalized edge length kept on a clipped hub polyhedron before safe collapse. *>
const double SKIN_EDGE_COLLAPSE_EPS = 5e-4;

<* Maximum miter flare multiplier along the bend plane on a degree-2 joint ring. *>
const double SKIN_MAX_MITER = 1.4;

<* Maximum socket fill ratio inside a convex hub branch facet (`<= 0.75` leaves clean collar margin). *>
const double SKIN_SOCKET_FIT_MARGIN = 0.72;

<* Single joint node in an articulated skeleton tree or forest. *>
struct SkinNode
{
	String name;      // optional node identifier
	int parent;       // parent index in `nodes` (`-1` for root; supports single tree or forest)
	Vec3d pos;        // joint position in right-handed Y-up meters
	Vec3d radii;      // local cross-section semi-axes `(rx, ry, rz)` (`> 1e-6`)
	double roll_deg;  // optional twist/roll around bone axis in degrees
	String tag;       // optional anatomical region tag interned onto faces for this node/segment
}

<* Controls subdivision, bone support loops, and UV density weighting for `build_skin_tree`. *>
struct SkinTreeOptions
{
	int subdivs;          // optional post-build Catmull-Clark `op_subsurf` levels (`0..3`, `0` = raw cage)
	int limb_segments;    // intermediate quad rings along each bone (`1..8`; `0` defaults to `1`; `>= 2` adds crease loops)
	float uv_weight;      // optional UV priority weight applied to generated faces (`0.0f` = default `1.0f`)
}

struct PolyCellFace @local
{
	List {uint} loop;
	int branch_id;
}

struct PolyCell @local
{
	List {Vec3d} pts;
	List {PolyCellFace} faces;
}

struct NodeAdj @local
{
	sz start;
	sz count;
}

struct HalfEdgeSocket @local
{
	int neighbor;
	uint[4] verts;
}

fn Vec3d scale_vec(Vec3d a, Vec3d b) @local @inline
{
	return { a.x * b.x, a.y * b.y, a.z * b.z };
}

fn double axial_radius(Vec3d dir, Vec3d radii) @local @inline
{
	Vec3d s = scale_vec(dir, radii);
	return math::sqrt(s.dot(s));
}

// Build an X-mirror-symmetric right-handed frame `(u_dir, v_dir, tangent)` with `u_dir x v_dir == tangent`.
fn void make_symmetric_frame(Vec3d tangent, double roll_deg, Vec3d* out_u, Vec3d* out_v) @local
{
	Vec3d ref = math::abs(tangent.y) < 0.9 ? (Vec3d){ 0, 1, 0 } : (Vec3d){ 0, 0, 1 };
	Vec3d v_base = kmath::vec3d_safe_norm(ref - tangent * tangent.dot(ref));
	if (v_base.dot(v_base) < 0.5)
	{
		Vec3d alt = { 1, 0, 0 };
		v_base = kmath::vec3d_safe_norm(alt - tangent * tangent.dot(alt));
	}
	Vec3d u_base = v_base.cross(tangent);

	if (roll_deg == 0.0)
	{
		*out_u = u_base;
		*out_v = v_base;
		return;
	}

	double rad = kmath::deg_to_rad(roll_deg);
	double cr = math::cos(rad);
	double sr = math::sin(rad);
	*out_u = u_base * cr + v_base * sr;
	*out_v = v_base * cr - u_base * sr;
}

fn void cross_section_radii(Vec3d u, Vec3d v, Vec3d radii, double* out_su, double* out_sv) @local @inline
{
	*out_su = axial_radius(u, radii);
	*out_sv = axial_radius(v, radii);
}

// Emit a 24-quad subdivided cube projected onto ellipsoid `radii` centered at `center`.
fn void emit_isolated_ellipsoid(
	PolyMesh* out,
	Vec3d center,
	Vec3d radii,
	float uv_weight,
	RegionId region_id) @local
{
	uint[3][3][3] vid;
	for (sz ix = 0; ix < 3; ix++)
	{
		for (sz iy = 0; iy < 3; iy++)
		{
			for (sz iz = 0; iz < 3; iz++)
			{
				if (ix == 1 && iy == 1 && iz == 1) continue;
				Vec3d dir = kmath::vec3d_safe_norm({ (double)(ix - 1), (double)(iy - 1), (double)(iz - 1) });
				vid[ix][iy][iz] = out.add_vert(center + scale_vec(dir, radii));
			}
		}
	}

	for (sz a = 0; a < 2; a++)
	{
		for (sz b = 0; b < 2; b++)
		{
			// +Z and -Z faces
			out.add_face({ vid[a][b][2], vid[a + 1][b][2], vid[a + 1][b + 1][2], vid[a][b + 1][2] }, 0, INHERIT, 0.0f, uv_weight, region_id);
			sz ax = 2 - a;
			out.add_face({ vid[ax][b][0], vid[ax - 1][b][0], vid[ax - 1][b + 1][0], vid[ax][b + 1][0] }, 0, INHERIT, 0.0f, uv_weight, region_id);

			// +X and -X faces
			sz az = 2 - a;
			out.add_face({ vid[2][b][az], vid[2][b][az - 1], vid[2][b + 1][az - 1], vid[2][b + 1][az] }, 0, INHERIT, 0.0f, uv_weight, region_id);
			out.add_face({ vid[0][b][a], vid[0][b][a + 1], vid[0][b + 1][a + 1], vid[0][b + 1][a] }, 0, INHERIT, 0.0f, uv_weight, region_id);

			// +Y and -Y faces
			sz bz = 2 - b;
			out.add_face({ vid[a][2][bz], vid[a + 1][2][bz], vid[a + 1][2][bz - 1], vid[a][2][bz - 1] }, 0, INHERIT, 0.0f, uv_weight, region_id);
			out.add_face({ vid[a][0][b], vid[a + 1][0][b], vid[a + 1][0][b + 1], vid[a][0][b + 1] }, 0, INHERIT, 0.0f, uv_weight, region_id);
		}
	}
}

fn void emit_quad_ring_vertices(
	PolyMesh* out,
	Vec3d center,
	Vec3d u_dir,
	Vec3d v_dir,
	double su,
	double sv,
	uint[4]* out_ids) @local
{
	(*out_ids)[0] = out.add_vert(center - u_dir * su - v_dir * sv);
	(*out_ids)[1] = out.add_vert(center + u_dir * su - v_dir * sv);
	(*out_ids)[2] = out.add_vert(center + u_dir * su + v_dir * sv);
	(*out_ids)[3] = out.add_vert(center - u_dir * su + v_dir * sv);
}

// Emit a 5-quad domed tip cap around `d_away`, returning the collar ring wound CCW around `+d_away`.
fn void emit_tip_cap(
	PolyMesh* out,
	Vec3d pos,
	Vec3d d_away,
	Vec3d radii,
	double roll_deg,
	float uv_weight,
	RegionId region_id,
	uint[4]* out_ring) @local
{
	Vec3d u_dir;
	Vec3d v_dir;
	make_symmetric_frame(d_away, roll_deg, &u_dir, &v_dir);

	double su;
	double sv;
	cross_section_radii(u_dir, v_dir, radii, &su, &sv);

	emit_quad_ring_vertices(out, pos, u_dir, v_dir, su, sv, out_ring);

	double s_ax = axial_radius(d_away, radii);
	double tip_len = 0.65 * math::min(s_ax, math::min(su, sv));
	tip_len = math::max(tip_len, 0.25 * s_ax);

	uint[4] cap_ring;
	emit_quad_ring_vertices(out, pos + d_away * tip_len, u_dir, v_dir, su * 0.55, sv * 0.55, &cap_ring);

	for (sz j = 0; j < 4; j++)
	{
		sz jn = (j + 1) % 4;
		out.add_face({ (*out_ring)[j], (*out_ring)[jn], cap_ring[jn], cap_ring[j] }, 0, INHERIT, 0.0f, uv_weight, region_id);
	}
	out.add_face({ cap_ring[0], cap_ring[1], cap_ring[2], cap_ring[3] }, 0, INHERIT, 0.0f, uv_weight, region_id);
}

fn void build_box_cell(PolyCell* cell, double b) @local
{
	cell.pts.tinit(32);
	cell.faces.tinit(24);

	cell.pts.push({ -b, -b, -b });
	cell.pts.push({  b, -b, -b });
	cell.pts.push({  b,  b, -b });
	cell.pts.push({ -b,  b, -b });
	cell.pts.push({ -b, -b,  b });
	cell.pts.push({  b, -b,  b });
	cell.pts.push({  b,  b,  b });
	cell.pts.push({ -b,  b,  b });

	uint[4][6] box_loops = {
		{ 4, 5, 6, 7 },
		{ 1, 0, 3, 2 },
		{ 5, 1, 2, 6 },
		{ 0, 4, 7, 3 },
		{ 7, 6, 2, 3 },
		{ 0, 1, 5, 4 },
	};
	foreach (loop : box_loops)
	{
		PolyCellFace f;
		f.loop.tinit(8);
		f.loop.push_all(loop[..]);
		f.branch_id = -1;
		cell.faces.push(f);
	}
}

fn bool face_all_on_plane(uint[] loop, int[] side) @local
{
	foreach (vi : loop)
	{
		if (side[vi] != 0) return false;
	}
	return true;
}

fn uint get_or_add_split_vert(
	PolyCell* cell,
	List {double}* dist,
	List {int}* side,
	HashMap {ulong, uint}* split_map,
	uint a,
	uint b,
	int sa) @local
{
	ulong ekey = undirected_edge_key(a, b);
	if (try existing = (*split_map)[ekey]) return existing;

	// Order endpoints consistently (INSIDE -> OUTSIDE) for symmetric floating-point evaluation.
	uint va = sa < 0 ? a : b;
	uint vb = sa < 0 ? b : a;
	double t = (*dist)[(sz)va] / ((*dist)[(sz)va] - (*dist)[(sz)vb]);
	Vec3d p_cut = cell.pts[(sz)va] + (cell.pts[(sz)vb] - cell.pts[(sz)va]) * t;
	uint mid_v = (uint)cell.pts.len();
	cell.pts.push(p_cut);
	dist.push(0.0);
	side.push(0);
	(*split_map)[ekey] = mid_v;
	return mid_v;
}

// Clip a single cell face against the active plane. Returns true if the face was coplanar with the plane.
fn bool clip_cell_face(
	PolyCell* cell,
	PolyCellFace* f,
	List {double}* dist,
	List {int}* side,
	HashMap {ulong, uint}* split_map,
	HashMap {uint, uint}* cap_next,
	List {PolyCellFace}* next_faces,
	int branch_id) @local
{
	sz n_in = 0;
	sz n_out = 0;
	foreach (vi : f.loop)
	{
		if ((*side)[(sz)vi] < 0) n_in++;
		if ((*side)[(sz)vi] > 0) n_out++;
	}

	if (n_in == 0)
	{
		if (n_out == 0 && f.loop.len() >= 3)
		{
			f.branch_id = branch_id;
			next_faces.push(*f);
			return true;
		}
		return false;
	}

	List {uint} clipped;
	clipped.tinit(f.loop.len() + 2);
	if (n_out == 0)
	{
		clipped.push_all(f.loop.array_view());
	}
	else
	{
		sz cnt = f.loop.len();
		for (sz i = 0; i < cnt; i++)
		{
			uint a = f.loop[i];
			uint b = f.loop[(i + 1) % cnt];
			int sa = (*side)[(sz)a];
			int sb = (*side)[(sz)b];

			if (sa <= 0) clipped.push(a);
			if ((sa < 0 && sb > 0) || (sa > 0 && sb < 0))
			{
				clipped.push(get_or_add_split_vert(cell, dist, side, split_map, a, b, sa));
			}
		}
	}

	// Compact consecutive duplicate indices that can occur if a split coincides with a vertex.
	List {uint} clean;
	clean.tinit(clipped.len());
	foreach (vi : clipped)
	{
		if (clean.len() == 0 || clean[^1] != vi) clean.push(vi);
	}
	while (clean.len() > 1 && clean[^1] == clean[0]) (void)clean.pop();
	if (clean.len() < 3) return false;

	// Record reverse half-edges on the clip plane (`ON -> ON`) for the new cap loop.
	for (sz i = 0; i < clean.len(); i++)
	{
		uint a = clean[i];
		uint b = clean[(i + 1) % clean.len()];
		if ((*side)[(sz)a] == 0 && (*side)[(sz)b] == 0) (*cap_next)[b] = a;
	}

	PolyCellFace nf;
	nf.loop = clean;
	nf.branch_id = f.branch_id;
	next_faces.push(nf);
	return false;
}

fn void build_cap_face(
	HashMap {uint, uint}* cap_next,
	int branch_id,
	List {PolyCellFace}* next_faces) @local
{
	if (cap_next.len() < 3) return;

	uint start_v = uint::max;
	cap_next.@each(; uint k, uint _v)
	{
		if (k < start_v) start_v = k;
	};
	if (start_v == uint::max) return;

	PolyCellFace cap;
	cap.loop.tinit(cap_next.len());
	cap.branch_id = branch_id;

	uint cur = start_v;
	sz limit = cap_next.len() + 2;
	for (sz step = 0; step < limit; step++)
	{
		cap.loop.push(cur);
		uint nxt = (*cap_next)[cur] ?? uint::max;
		if (nxt == uint::max || nxt == start_v) break;
		cur = nxt;
	}
	if (cap.loop.len() >= 3) next_faces.push(cap);
}

// Clip convex `cell` against half-space `normal . x <= plane_d` and tag the cap with `branch_id`.
fn bool clip_poly_cell(PolyCell* cell, Vec3d normal, double plane_d, int branch_id) @local
{
	sz n_pts = cell.pts.len();
	List {double} dist;
	dist.tinit(n_pts + 16);
	List {int} side;
	side.tinit(n_pts + 16);

	bool any_outside = false;
	for (sz i = 0; i < n_pts; i++)
	{
		double d = normal.dot(cell.pts[i]) - plane_d;
		dist.push(d);
		int s = 0;
		if (d < -SKIN_CLIP_EPS)
		{
			s = -1;
		}
		else if (d > SKIN_CLIP_EPS)
		{
			s = 1;
			any_outside = true;
		}
		side.push(s);
	}

	if (!any_outside)
	{
		foreach (&f : cell.faces)
		{
			if (face_all_on_plane(f.loop.array_view(), side.array_view()))
			{
				f.branch_id = branch_id;
				return true;
			}
		}
		return false;
	}

	HashMap {ulong, uint} split_map;
	split_map.tinit(64);
	HashMap {uint, uint} cap_next;
	cap_next.tinit(32);

	List {PolyCellFace} next_faces;
	next_faces.tinit(cell.faces.len() + 4);
	bool found_coplanar = false;

	foreach (&f : cell.faces)
	{
		if (clip_cell_face(cell, f, &dist, &side, &split_map, &cap_next, &next_faces, branch_id))
		{
			found_coplanar = true;
		}
	}

	if (!found_coplanar) build_cap_face(&cap_next, branch_id, &next_faces);
	cell.faces = next_faces;
	return true;
}

fn bool cell_edge_safe_to_collapse(PolyCell* cell, uint a, uint b, List {uint}* nbrs_a, List {uint}* nbrs_b) @local
{
	sz inc_count = 0;
	sz tri_common = 0;
	uint[2] tri_opp;

	foreach (&f : cell.faces)
	{
		bool has_a = false;
		bool has_b = false;
		foreach (vi : f.loop)
		{
			if (vi == a) has_a = true;
			if (vi == b) has_b = true;
		}
		if (!has_a || !has_b) continue;

		// Never collapse an edge on a 3-gon branch facet.
		if (f.branch_id >= 0 && f.loop.len() <= 3) return false;

		inc_count++;
		if (inc_count > 2) return false;

		if (f.loop.len() == 3)
		{
			foreach (vi : f.loop)
			{
				if (vi != a && vi != b && tri_common < 2) tri_opp[tri_common++] = vi;
			}
		}
	}
	if (inc_count != 2) return false;

	nbrs_a.clear();
	nbrs_b.clear();
	foreach (&f : cell.faces)
	{
		sz n = f.loop.len();
		for (sz i = 0; i < n; i++)
		{
			uint u = f.loop[i];
			uint v = f.loop[(i + 1) % n];
			if (u == a && v != b) nbrs_a.push(v);
			if (v == a && u != b) nbrs_a.push(u);
			if (u == b && v != a) nbrs_b.push(v);
			if (v == b && u != a) nbrs_b.push(u);
		}
	}

	foreach (va : *nbrs_a)
	{
		foreach (vb : *nbrs_b)
		{
			if (va != vb) continue;
			bool allowed = false;
			for (sz t = 0; t < tri_common; t++)
			{
				if (tri_opp[t] == va) allowed = true;
			}
			if (!allowed) return false;
		}
	}
	return true;
}

fn uint[2]? find_shortest_collapsible_edge(
	PolyCell* cell,
	double min_sq,
	List {uint}* nbrs_a,
	List {uint}* nbrs_b) @local
{
	uint best_a = 0;
	uint best_b = 0;
	double best_sq = min_sq;

	foreach (&f : cell.faces)
	{
		sz n = f.loop.len();
		for (sz i = 0; i < n; i++)
		{
			uint a = f.loop[i];
			uint b = f.loop[(i + 1) % n];
			if (a == b) continue;
			Vec3d d = cell.pts[(sz)a] - cell.pts[(sz)b];
			double d2 = d.dot(d);
			if (d2 < best_sq && cell_edge_safe_to_collapse(cell, a, b, nbrs_a, nbrs_b))
			{
				best_sq = d2;
				best_a = a < b ? a : b;
				best_b = a < b ? b : a;
			}
		}
	}
	if (best_a == best_b) return NOT_FOUND~;
	return { best_a, best_b };
}

fn void collapse_tiny_cell_edges(PolyCell* cell, double min_len) @local
{
	double min_sq = min_len * min_len;
	List {uint} nbrs_a;
	nbrs_a.tinit(16);
	List {uint} nbrs_b;
	nbrs_b.tinit(16);

	for (int pass = 0; pass < 8; pass++)
	{
		uint[2]? edge = find_shortest_collapsible_edge(cell, min_sq, &nbrs_a, &nbrs_b);
		if (catch edge) break;
		uint best_a = edge[0];
		uint best_b = edge[1];

		int branches_a = 0;
		int branches_b = 0;
		foreach (&f : cell.faces)
		{
			if (f.branch_id < 0) continue;
			foreach (vi : f.loop)
			{
				if (vi == best_a) branches_a++;
				if (vi == best_b) branches_b++;
			}
		}

		if (branches_b > branches_a)
		{
			cell.pts[(sz)best_a] = cell.pts[(sz)best_b];
		}
		else if (branches_a == branches_b)
		{
			cell.pts[(sz)best_a] = (cell.pts[(sz)best_a] + cell.pts[(sz)best_b]) * 0.5;
		}

		List {PolyCellFace} next_faces;
		next_faces.tinit(cell.faces.len());
		foreach (&f : cell.faces)
		{
			List {uint} clean;
			clean.tinit(f.loop.len());
			foreach (vi : f.loop)
			{
				uint mapped = (vi == best_b) ? best_a : vi;
				if (clean.len() == 0 || clean[^1] != mapped) clean.push(mapped);
			}
			while (clean.len() > 1 && clean[^1] == clean[0]) (void)clean.pop();
			if (clean.len() < 3) continue;

			PolyCellFace nf;
			nf.loop = clean;
			nf.branch_id = f.branch_id;
			next_faces.push(nf);
		}
		cell.faces = next_faces;
	}
}

// Compute convex polygon area centroid in world space (guaranteed strictly inside convex facet).
fn Vec3d convex_poly_centroid(Vec3d[] pts, uint[] loop) @local
{
	if (loop.len < 3) return { 0, 0, 0 };
	Vec3d p0 = pts[loop[0]];
	Vec3d sum_c = { 0, 0, 0 };
	double sum_a = 0.0;

	for (sz i = 1; i + 1 < loop.len; i++)
	{
		Vec3d p1 = pts[loop[i]];
		Vec3d p2 = pts[loop[i + 1]];
		Vec3d c = (p0 + p1 + p2) / 3.0;
		Vec3d cr = (p1 - p0).cross(p2 - p0);
		double a = math::sqrt(cr.dot(cr));
		sum_c += c * a;
		sum_a += a;
	}
	if (sum_a > 1e-24) return sum_c / sum_a;

	Vec3d avg = { 0, 0, 0 };
	foreach (vi : loop) avg += pts[vi];
	return avg / (double)loop.len;
}

// Fit rectangular socket half-extents `(su, sv)` strictly inside convex outer loop `p2`.
fn void fit_socket_inside_facet(Vec2d[] p2, double* io_su, double* io_sv) @local
{
	double su = *io_su;
	double sv = *io_sv;
	sz m = p2.len;

	for (sz i = 0; i < m; i++)
	{
		Vec2d a = p2[i];
		Vec2d b = p2[(i + 1) % m];
		Vec2d e = b - a;
		double len = math::sqrt(e.x * e.x + e.y * e.y);
		if (len <= 1e-18) continue;

		// Inward unit normal to CCW edge `a -> b`.
		Vec2d in_n = { -e.y / len, e.x / len };
		double h = -(a.x * in_n.x + a.y * in_n.y);
		if (h <= 0.0) continue;

		double nu = math::abs(in_n.x);
		double nv = math::abs(in_n.y);
		if (nu >= 0.85) su = math::min(su, (0.65 * h) / nu);
		if (nv >= 0.85) sv = math::min(sv, (0.65 * h) / nv);
	}

	double scale = 1.0;
	for (sz i = 0; i < m; i++)
	{
		Vec2d a = p2[i];
		Vec2d b = p2[(i + 1) % m];
		Vec2d e = b - a;
		double len = math::sqrt(e.x * e.x + e.y * e.y);
		if (len <= 1e-18) continue;

		Vec2d in_n = { -e.y / len, e.x / len };
		double h = -(a.x * in_n.x + a.y * in_n.y);
		double denom = math::abs(in_n.x) * su + math::abs(in_n.y) * sv;
		if (denom > 1e-18 && h > 0.0)
		{
			double limit = (SKIN_SOCKET_FIT_MARGIN * h) / denom;
			if (limit < scale) scale = limit;
		}
	}

	*io_su = math::max(su * scale, 1e-7);
	*io_sv = math::max(sv * scale, 1e-7);
}

// Bridge convex CCW outer loop `p_ids` to strictly-interior CCW quad `q_ids` without crossings.
fn void bridge_facet_to_quad(
	PolyMesh* out,
	Vec2d[] p2,
	uint[] p_ids,
	double su,
	double sv,
	uint[4] q_ids,
	float uv_weight,
	RegionId region_id) @local
{
	sz m = p2.len;
	Vec2d[4] q2 = {
		{ -su, -sv },
		{  su, -sv },
		{  su,  sv },
		{ -su,  sv },
	};

	// Start at minimum-v outer vertex so `q2[0] -> q2[1]` (at least) has `p2[i0]` strictly outside.
	sz i0 = 0;
	for (sz i = 1; i < m; i++)
	{
		if (p2[i].y < p2[i0].y - 1e-12 || (math::abs(p2[i].y - p2[i0].y) <= 1e-12 && p2[i].x < p2[i0].x))
		{
			i0 = i;
		}
	}

	sz j0 = 1;
	double best_d2 = 1e300;
	for (sz j = 0; j < 4; j++)
	{
		sz j_prev = (j + 3) % 4;
		if (kmath::orient2d(q2[j_prev], q2[j], p2[i0]) < -1e-12)
		{
			Vec2d diff = p2[i0] - q2[j];
			double d2 = diff.x * diff.x + diff.y * diff.y;
			if (d2 < best_d2)
			{
				best_d2 = d2;
				j0 = j;
			}
		}
	}

	sz pi = i0;
	sz qi = j0;
	sz p_done = 0;
	sz q_done = 0;

	while (p_done < m || q_done < 4)
	{
		sz p_next = (pi + 1) % m;
		sz q_next = (qi + 1) % 4;
		sz q_prev = (qi + 3) % 4;

		bool p_avail = p_done < m;
		bool q_avail = q_done < 4;
		bool q_ok = q_avail && kmath::orient2d(q2[qi], q2[q_next], p2[pi]) < -1e-12;
		bool p_next_out = p_avail && kmath::orient2d(q2[qi], q2[q_next], p2[p_next]) < -1e-12;
		bool p_ok = p_avail && (p_next_out || kmath::orient2d(q2[q_prev], q2[qi], p2[p_next]) < -1e-12);

		if (q_ok && p_next_out)
		{
			Vec2d d_pi_qi = p2[pi] - q2[qi];
			Vec2d d_pi_qn = p2[pi] - q2[q_next];
			Vec2d d_pn_qn = p2[p_next] - q2[q_next];
			Vec2d d_pn_qi = p2[p_next] - q2[qi];
			double l_pi_qi = d_pi_qi.x * d_pi_qi.x + d_pi_qi.y * d_pi_qi.y;
			double l_pi_qn = d_pi_qn.x * d_pi_qn.x + d_pi_qn.y * d_pi_qn.y;
			double l_pn_qn = d_pn_qn.x * d_pn_qn.x + d_pn_qn.y * d_pn_qn.y;
			double l_pn_qi = d_pn_qi.x * d_pn_qi.x + d_pn_qi.y * d_pn_qi.y;

			if (l_pi_qi <= l_pi_qn && l_pn_qn <= l_pn_qi)
			{
				out.add_face({ p_ids[pi], p_ids[p_next], q_ids[q_next], q_ids[qi] }, 0, INHERIT, 0.0f, uv_weight, region_id);
				pi = p_next;
				qi = q_next;
				p_done++;
				q_done++;
				continue;
			}
			if (l_pn_qi < l_pi_qn && !(p_done + 1 == m && q_done < 3))
			{
				out.add_face({ p_ids[pi], p_ids[p_next], q_ids[qi] }, 0, INHERIT, 0.0f, uv_weight, region_id);
				pi = p_next;
				p_done++;
				continue;
			}
			out.add_face({ p_ids[pi], q_ids[q_next], q_ids[qi] }, 0, INHERIT, 0.0f, uv_weight, region_id);
			qi = q_next;
			q_done++;
			continue;
		}

		if (q_ok)
		{
			out.add_face({ p_ids[pi], q_ids[q_next], q_ids[qi] }, 0, INHERIT, 0.0f, uv_weight, region_id);
			qi = q_next;
			q_done++;
			continue;
		}

		if (p_ok)
		{
			out.add_face({ p_ids[pi], p_ids[p_next], q_ids[qi] }, 0, INHERIT, 0.0f, uv_weight, region_id);
			pi = p_next;
			p_done++;
			continue;
		}

		if (p_avail)
		{
			out.add_face({ p_ids[pi], p_ids[p_next], q_ids[qi] }, 0, INHERIT, 0.0f, uv_weight, region_id);
			pi = p_next;
			p_done++;
		}
		else
		{
			out.add_face({ p_ids[pi], q_ids[q_next], q_ids[qi] }, 0, INHERIT, 0.0f, uv_weight, region_id);
			qi = q_next;
			q_done++;
		}
	}
}

fn void? emit_hub_and_sockets(
	PolyMesh* out,
	SkinNode[] nodes,
	int u,
	HalfEdgeSocket[] half_edges,
	NodeAdj adj,
	RegionId region_id,
	float uv_weight) @local => @pool()
{
	sz deg = adj.count;
	Vec3d[] dirs = alloc::new_array(tmem, Vec3d, deg);
	Vec3d[] q_dirs = alloc::new_array(tmem, Vec3d, deg);
	double[] bone_lens = alloc::new_array(tmem, double, deg);
	double[] r_dist = alloc::new_array(tmem, double, deg);

	Vec3d hub_pos = nodes[u].pos;
	Vec3d hub_radii = nodes[u].radii;

	for (sz k = 0; k < deg; k++)
	{
		int nb = half_edges[adj.start + k].neighbor;
		Vec3d diff = nodes[nb].pos - hub_pos;
		double len = math::sqrt(diff.dot(diff));
		Vec3d d = diff / len;
		dirs[k] = d;
		bone_lens[k] = len;

		Vec3d s_vec = scale_vec(d, hub_radii);
		double s_len = math::sqrt(s_vec.dot(s_vec));
		q_dirs[k] = s_vec / s_len;
		r_dist[k] = math::min(SKIN_MAX_PLANE_DIST, (SKIN_MAX_BONE_FRAC * len) / s_len);
		r_dist[k] = math::max(r_dist[k], 1e-4);
	}

	// Reject overlapping branches from the same hub, and relax facet distances so no narrow branch swallows another.
	for (sz j = 0; j < deg; j++)
	{
		for (sz k = j + 1; k < deg; k++)
		{
			if (q_dirs[j].dot(q_dirs[k]) >= SKIN_COLLINEAR_DOT_LIMIT) return INVALID_SKIN_TREE~;
		}
	}

	for (sz pass = 0; pass < deg * 3; pass++)
	{
		bool changed = false;
		for (sz j = 0; j < deg; j++)
		{
			for (sz k = 0; k < deg; k++)
			{
				if (j == k) continue;
				double dot = q_dirs[j].dot(q_dirs[k]);
				if (dot <= 0.0) continue;
				double limit = r_dist[k] * (0.5 + 0.5 / dot);
				if (r_dist[j] > limit)
				{
					r_dist[j] = limit;
					changed = true;
				}
			}
		}
		if (!changed) break;
	}

	PolyCell cell;
	build_box_cell(&cell, SKIN_HUB_BOX_BOUND);

	for (sz k = 0; k < deg; k++)
	{
		if (!clip_poly_cell(&cell, q_dirs[k], r_dist[k], (int)k))
		{
			return INVALID_SKIN_TREE~;
		}
	}

	collapse_tiny_cell_edges(&cell, SKIN_EDGE_COLLAPSE_EPS);

	// Map cell vertices to world space and allocate mesh vertex ids for surviving vertices.
	sz cell_pts = cell.pts.len();
	int[] pt_to_mesh = alloc::new_array(tmem, int, cell_pts);
	foreach (&slot : pt_to_mesh) *slot = -1;

	Vec3d[] world_pts = alloc::new_array(tmem, Vec3d, cell_pts);
	for (sz i = 0; i < cell_pts; i++)
	{
		Vec3d p_loc = scale_vec(cell.pts[i], hub_radii);
		// Snap X = 0 seam points cleanly when the hub itself sits on the symmetry plane.
		if (math::abs(hub_pos.x) <= 1e-12 && math::abs(p_loc.x) <= 1e-12) p_loc.x = 0.0;
		world_pts[i] = hub_pos + p_loc;
	}

	bool[] branch_emitted = alloc::new_array(tmem, bool, deg);
	List {uint} loop_ids;
	loop_ids.tinit(16);
	List {Vec2d} p2_buf;
	p2_buf.tinit(16);

	foreach (&f : cell.faces)
	{
		sz m = f.loop.len();
		if (m < 3) continue;

		loop_ids.clear();
		for (sz i = 0; i < m; i++)
		{
			uint cvi = f.loop[i];
			if (pt_to_mesh[cvi] < 0)
			{
				pt_to_mesh[cvi] = (int)out.add_vert(world_pts[cvi]);
			}
			loop_ids.push((uint)pt_to_mesh[cvi]);
		}

		if (f.branch_id < 0)
		{
			out.add_face(loop_ids.array_view(), 0, INHERIT, 0.0f, uv_weight, region_id);
			continue;
		}

		sz k = (sz)f.branch_id;
		if (k >= deg || branch_emitted[k]) return INVALID_SKIN_TREE~;
		branch_emitted[k] = true;

		int nb = half_edges[adj.start + k].neighbor;
		Vec3d d = dirs[k];
		Vec3d u_dir;
		Vec3d v_dir;
		make_symmetric_frame(d, nodes[u].roll_deg, &u_dir, &v_dir);

		Vec3d facet_c = convex_poly_centroid(world_pts, f.loop.array_view());
		p2_buf.clear();
		for (sz i = 0; i < m; i++)
		{
			Vec3d rel = world_pts[f.loop[i]] - facet_c;
			p2_buf.push({ rel.dot(u_dir), rel.dot(v_dir) });
		}

		Vec3d sock_radii = {
			math::min(hub_radii.x, nodes[nb].radii.x),
			math::min(hub_radii.y, nodes[nb].radii.y),
			math::min(hub_radii.z, nodes[nb].radii.z),
		};
		double su;
		double sv;
		cross_section_radii(u_dir, v_dir, sock_radii, &su, &sv);
		fit_socket_inside_facet(p2_buf.array_view(), &su, &sv);

		double collar_out = math::min(0.18 * math::min(su, sv), 0.08 * bone_lens[k]);
		Vec3d sock_center = facet_c + d * collar_out;

		uint[4] q_ids;
		emit_quad_ring_vertices(out, sock_center, u_dir, v_dir, su, sv, &q_ids);
		half_edges[adj.start + k].verts = q_ids;

		bridge_facet_to_quad(out, p2_buf.array_view(), loop_ids.array_view(), su, sv, q_ids, uv_weight, region_id);
	}

	foreach (ok : branch_emitted)
	{
		if (!ok) return INVALID_SKIN_TREE~;
	}
}

// Emit a mitered 4-vertex joint ring for a degree-2 chain node, storing both half-edge sockets.
fn void emit_chain_joint_ring(
	PolyMesh* out,
	SkinNode[] nodes,
	int u,
	HalfEdgeSocket[] half_edges,
	NodeAdj adj) @local
{
	int a = half_edges[adj.start].neighbor;
	int b = half_edges[adj.start + 1].neighbor;

	Vec3d da = nodes[u].pos - nodes[a].pos;
	Vec3d db = nodes[b].pos - nodes[u].pos;
	double la = math::sqrt(da.dot(da));
	double lb = math::sqrt(db.dot(db));
	Vec3d d_in = da / la;
	Vec3d d_out = db / lb;

	Vec3d t_bisect = kmath::vec3d_safe_norm(d_in + d_out);
	if (t_bisect.dot(t_bisect) < 0.5) t_bisect = d_out;

	Vec3d u_dir;
	Vec3d v_dir;
	make_symmetric_frame(t_bisect, nodes[u].roll_deg, &u_dir, &v_dir);

	double su;
	double sv;
	cross_section_radii(u_dir, v_dir, nodes[u].radii, &su, &sv);

	// Miter expansion along the bend plane clamped to `SKIN_MAX_MITER` and safe bone clearance.
	Vec3d bend_n = kmath::vec3d_safe_norm(d_in.cross(d_out));
	Vec3d p0 = -u_dir * su - v_dir * sv;
	Vec3d p1 =  u_dir * su - v_dir * sv;
	Vec3d p2 =  u_dir * su + v_dir * sv;
	Vec3d p3 = -u_dir * su + v_dir * sv;
	Vec3d[4] corners = { p0, p1, p2, p3 };

	double cos_half = math::clamp(t_bisect.dot(d_out), 0.25, 1.0);
	double miter = math::min(SKIN_MAX_MITER, 1.0 / cos_half);
	if (bend_n.dot(bend_n) > 0.5 && miter > 1.001)
	{
		Vec3d bend_dir = kmath::vec3d_safe_norm(t_bisect.cross(bend_n));
		double min_len = math::min(la, lb);
		double sin_half = math::sqrt(math::max(0.0, 1.0 - cos_half * cos_half));

		// Clamp bend-plane miter if bone length is very stubby relative to joint radius.
		double max_proj = 0.0;
		foreach (c : corners)
		{
			double comp = math::abs(c.dot(bend_dir));
			if (comp > max_proj) max_proj = comp;
		}
		if (sin_half > 1e-6 && max_proj * miter * sin_half > 0.42 * min_len)
		{
			miter = math::max(1.0, (0.42 * min_len) / (max_proj * sin_half));
		}

		foreach (&c : corners)
		{
			double proj = c.dot(bend_dir);
			*c += bend_dir * (proj * (miter - 1.0));
		}
	}

	uint[4] ring;
	for (sz i = 0; i < 4; i++)
	{
		ring[i] = out.add_vert(nodes[u].pos + corners[i]);
	}

	// `ring` winds CCW around `+t_bisect` (`a -> u -> b`).
	half_edges[adj.start + 1].verts = ring;
	half_edges[adj.start].verts = { ring[0], ring[3], ring[2], ring[1] };
}

// Sweep a 4-sided quad tube from `start_ring` to `end_ring` with minimal twist and `limb_segs` intermediate rings.
fn void emit_bone_tube(
	PolyMesh* out,
	uint[4] start_ring,
	uint[4] end_ring,
	int limb_segs,
	float uv_weight,
	RegionId region_id) @local
{
	sz best_shift = 0;
	double best_dist = 1e300;
	for (sz shift = 0; shift < 4; shift++)
	{
		double sum = 0.0;
		for (sz i = 0; i < 4; i++)
		{
			Vec3d d = out.verts[(sz)start_ring[i]] - out.verts[(sz)end_ring[(i + shift) % 4]];
			sum += d.dot(d);
		}
		if (sum < best_dist)
		{
			best_dist = sum;
			best_shift = shift;
		}
	}

	uint[4] aligned_end;
	for (sz i = 0; i < 4; i++) aligned_end[i] = end_ring[(i + best_shift) % 4];

	double[8] ring_ts;
	if (limb_segs == 1)
	{
		ring_ts[0] = 0.5;
	}
	else
	{
		ring_ts[0] = 0.15;
		ring_ts[limb_segs - 1] = 0.85;
		for (int i = 1; i < limb_segs - 1; i++)
		{
			ring_ts[i] = 0.15 + 0.70 * ((double)i / (double)(limb_segs - 1));
		}
	}

	uint[4] prev = start_ring;
	for (int s = 0; s < limb_segs; s++)
	{
		double t = ring_ts[s];
		uint[4] mid;
		for (sz i = 0; i < 4; i++)
		{
			Vec3d p = out.verts[(sz)start_ring[i]] + (out.verts[(sz)aligned_end[i]] - out.verts[(sz)start_ring[i]]) * t;
			mid[i] = out.add_vert(p);
		}
		for (sz i = 0; i < 4; i++)
		{
			sz inext = (i + 1) % 4;
			out.add_face({ prev[i], prev[inext], mid[inext], mid[i] }, 0, INHERIT, 0.0f, uv_weight, region_id);
		}
		prev = mid;
	}

	for (sz i = 0; i < 4; i++)
	{
		sz inext = (i + 1) % 4;
		out.add_face({ prev[i], prev[inext], aligned_end[inext], aligned_end[i] }, 0, INHERIT, 0.0f, uv_weight, region_id);
	}
}

fn void? validate_skin_tree(SkinNode[] nodes, SkinTreeOptions opts, int* out_limb_segs, float* out_uv_weight) @local
{
	if (nodes.len == 0) return INVALID_SKIN_TREE~;
	if (opts.subdivs < 0 || opts.subdivs > 3) return INVALID_SKIN_TREE~;

	int limb_segs = opts.limb_segments == 0 ? 1 : opts.limb_segments;
	if (limb_segs < 1 || limb_segs > 8) return INVALID_SKIN_TREE~;
	*out_limb_segs = limb_segs;

	if (!math::is_finite(opts.uv_weight)
		|| (opts.uv_weight != 0.0f && (opts.uv_weight < MIN_UV_WEIGHT || opts.uv_weight > MAX_UV_WEIGHT)))
	{
		return INVALID_SKIN_TREE~;
	}
	*out_uv_weight = opts.uv_weight > 0.0f ? opts.uv_weight : 0.0f;

	sz n = nodes.len;
	for (sz i = 0; i < n; i++)
	{
		SkinNode nd = nodes[i];
		if (!kmath::is_finite_vec3d(nd.pos) || !kmath::is_finite_vec3d(nd.radii)) return INVALID_SKIN_TREE~;
		if (nd.radii.x <= SKIN_MIN_EPS || nd.radii.y <= SKIN_MIN_EPS || nd.radii.z <= SKIN_MIN_EPS)
		{
			return INVALID_SKIN_TREE~;
		}
		if (!math::is_finite(nd.roll_deg)) return INVALID_SKIN_TREE~;
		if (nd.parent < -1 || nd.parent >= (int)n || nd.parent == (int)i) return INVALID_SKIN_TREE~;
		if (nd.parent >= 0)
		{
			Vec3d diff = nd.pos - nodes[nd.parent].pos;
			if (math::sqrt(diff.dot(diff)) <= SKIN_MIN_EPS) return INVALID_SKIN_TREE~;
		}
	}

	// Detect parent-pointer cycles in O(N) using 3-state DFS markers.
	char[] state = alloc::new_array(tmem, char, n);
	for (sz i = 0; i < n; i++)
	{
		if (state[i] == 2) continue;
		sz cur = i;
		while (nodes[cur].parent >= 0)
		{
			if (state[cur] == 2) break;
			if (state[cur] == 1) return INVALID_SKIN_TREE~;
			state[cur] = 1;
			cur = (sz)nodes[cur].parent;
		}
		cur = i;
		while (state[cur] == 1)
		{
			state[cur] = 2;
			if (nodes[cur].parent < 0) break;
			cur = (sz)nodes[cur].parent;
		}
	}
}

fn uint[4]? find_socket_ring(HalfEdgeSocket[] half_edges, NodeAdj adj, int target_neighbor) @local
{
	for (sz k = 0; k < adj.count; k++)
	{
		HalfEdgeSocket he = half_edges[adj.start + k];
		if (he.neighbor == target_neighbor) return he.verts;
	}
	return INVALID_SKIN_TREE~;
}

<*
 Build a watertight, 2-manifold, outward-CCW quad control cage (or Catmull-Clark smoothed
 surface) from an articulated tree or forest of `SkinNode` joints.

 Isolated nodes (`degree == 0`) produce a 24-quad projected ellipsoid; degree-1 endpoints
 emit 5-quad domed tips; degree-2 joints use clamped mitered rings; and degree >= 3 hubs
 compute convex half-space cells bridged cleanly to 4-vertex limb sockets.

 @param [in] nodes : "Non-empty articulated joint hierarchy (`parent == -1` for roots)"
 @param opts : "Subdivision levels, bone intermediate ring count, and UV weight"
 @param [&inout] allocator : "Allocator owning the returned `PolyMesh`"

 @return "Owned watertight 2-manifold `PolyMesh`"
 @return? INVALID_SKIN_TREE, op_subsurf!
*>
fn PolyMesh? build_skin_tree(
	SkinNode[] nodes,
	SkinTreeOptions opts = {},
	Allocator allocator = mem) => @pool()
{
	int limb_segs;
	float uv_weight;
	validate_skin_tree(nodes, opts, &limb_segs, &uv_weight)!;

	sz n = nodes.len;
	NodeAdj[] adj = alloc::new_array(tmem, NodeAdj, n);
	for (sz i = 0; i < n; i++)
	{
		int p = nodes[i].parent;
		if (p >= 0)
		{
			adj[i].count++;
			adj[p].count++;
		}
	}

	sz total_half_edges = 0;
	for (sz i = 0; i < n; i++)
	{
		adj[i].start = total_half_edges;
		total_half_edges += adj[i].count;
	}

	HalfEdgeSocket[] half_edges = alloc::new_array(tmem, HalfEdgeSocket, total_half_edges);
	sz[] fill = alloc::new_array(tmem, sz, n);

	// Insert parent first (if present), then children in ascending index order.
	for (sz i = 0; i < n; i++)
	{
		int p = nodes[i].parent;
		if (p >= 0)
		{
			half_edges[adj[i].start + fill[i]++].neighbor = p;
		}
	}
	for (sz i = 0; i < n; i++)
	{
		int p = nodes[i].parent;
		if (p >= 0)
		{
			half_edges[adj[p].start + fill[p]++].neighbor = (int)i;
		}
	}

	PolyMesh out;
	out.init(allocator);
	defer catch out.free();

	RegionId[] node_regions = alloc::new_array(tmem, RegionId, n);
	for (sz i = 0; i < n; i++)
	{
		node_regions[i] = out.intern_region(nodes[i].tag);
	}

	for (sz i = 0; i < n; i++)
	{
		sz deg = adj[i].count;
		RegionId reg = node_regions[i];

		if (deg == 0)
		{
			emit_isolated_ellipsoid(&out, nodes[i].pos, nodes[i].radii, uv_weight, reg);
		}
		else if (deg == 1)
		{
			int nb = half_edges[adj[i].start].neighbor;
			Vec3d d_away = kmath::vec3d_safe_norm(nodes[i].pos - nodes[nb].pos);
			uint[4] ring;
			emit_tip_cap(&out, nodes[i].pos, d_away, nodes[i].radii, nodes[i].roll_deg, uv_weight, reg, &ring);
			half_edges[adj[i].start].verts = { ring[0], ring[3], ring[2], ring[1] };
		}
		else if (deg == 2)
		{
			emit_chain_joint_ring(&out, nodes, (int)i, half_edges, adj[i]);
		}
		else
		{
			emit_hub_and_sockets(&out, nodes, (int)i, half_edges, adj[i], reg, uv_weight)!;
		}
	}

	// Connect every parent -> child bone between its aligned start and end sockets.
	for (sz c = 0; c < n; c++)
	{
		int p = nodes[c].parent;
		if (p < 0) continue;

		uint[4] start_ring = find_socket_ring(half_edges, adj[p], (int)c)!;

		// Parent link is always stored at slot 0 of child `c` when `parent >= 0`.
		uint[4] child_out = half_edges[adj[c].start].verts;
		uint[4] end_ring = { child_out[0], child_out[3], child_out[2], child_out[1] };

		RegionId seg_reg = node_regions[c] != 0 ? node_regions[c] : node_regions[p];
		emit_bone_tube(&out, start_ring, end_ring, limb_segs, uv_weight, seg_reg);
	}

	if (opts.subdivs > 0)
	{
		PolyMesh sub = op_subsurf(&out, levels: opts.subdivs, crease: false, allocator: allocator)!;
		out.free();
		return sub;
	}

	return out;
}
