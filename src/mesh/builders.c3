<*
 Curve evaluators and 2D/curve-based 3D solid builders in native right-handed Y-up space.

 Provides De Casteljau Bezier and centripetal Catmull-Rom curve sampling plus watertight
 `PolyMesh` solid builders for 2D polygon extrusion (with collinear-safe hole bridging and
 ear clipping), lathe revolution, multi-section lofting, and Bishop parallel-transport sweeps.
*>
module kiln::mesh;

import std::collections::list;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned when a curve evaluator or mesh builder receives degenerate or out-of-range inputs. *>
excuse INVALID_BUILDER_ARGS;

<* Upper safety cap on curve, radial, and resampled loft segment counts. *>
const int MAX_BUILDER_SEGS = 256;

<* Upper safety cap on default regular-polygon segments in `build_tube`. *>
const int MAX_TUBE_SEGS = 64;

<* Endcap style for lofted and tubular solids. *>
enum LoftCapMode : char
{
	FLAT,  // planar n-gon endcap
	DOME,  // 2-ring smooth rounded dome cap
	POINT, // tapered apex tip (e.g. hair locks, ears, horns, tails)
}

<* One cross-section station along a 3D `build_tube` path. *>
struct TubeStation
{
	Vec3d pos;       // station center in world meters
	double rx;       // local-right half-width (> 0)
	double rz;       // local-up/forward half-depth (> 0)
	double roll_deg; // optional roll around path tangent in degrees
}

<*
 Parse an endcap mode name (ASCII case-insensitive): `flat`, `dome`, or `point`.

 @param [in] name : "Cap mode name"

 @return "Parsed `LoftCapMode`"
 @return? INVALID_BUILDER_ARGS
*>
fn LoftCapMode? parse_loft_cap_mode(String name) => @pool()
{
	switch (name.to_lower_tcopy())
	{
		case "flat":  return FLAT;
		case "dome":  return DOME;
		case "point": return POINT;
		default:      return INVALID_BUILDER_ARGS~;
	}
}

<* Upper safety cap on total 2D polygon vertices before O(n^2) ear clipping. *>
const sz MAX_POLYGON_POINTS = 4096;

<* Geometric zero tolerance for 2D polygon predicates in double precision. *>
const double BUILDER_EPS = 1e-12;

<* Duplicate/pinch vertex tolerance in meters for 2D ring cleanup (catches trig float drift). *>
const double RING_DUP_EPS @local = 1e-7;
const double RING_DUP_EPS_SQ @local = RING_DUP_EPS * RING_DUP_EPS;

<* Sine tolerance for stripping 0-deg collinear and 180-deg hairpin vertices in closed 2D rings. *>
const double RING_COLLINEAR_SIN_EPS @local = 1e-9;

<* Twice the minimum triangle area (matches `MIN_FACE_AREA = 1e-12` in `invariants.c3`). *>
const double EAR_MIN_AREA2 = 2.5e-12;

<* Cosine tie tolerance for hole-bridging ray-angle comparisons in double precision. *>
const double BRIDGE_ANGLE_EPS = 1e-9;

<* Radius threshold below which a lathe profile point snaps to a single shared axis pole. *>
const double LATHE_POLE_EPS = 1e-12;

alias IndexedPt2 @local = CoplPt2;

fn bool is_finite_vec2d(Vec2d v) @local @inline
{
	return math::is_finite(v.x) && math::is_finite(v.y);
}

// Right-handed (det = +1) exact 90-degree rotation mapping canonical +Y onto `axis`.
fn Vec3d builder_orient_from_y(Vec3d p, Axis axis) @local @inline
{
	switch (axis)
	{
		case X: return { p.y, -p.x, p.z };
		case Y: return p;
		case Z: return { p.x, -p.z, p.y };
	}
}

// Lift 2D point `p` onto plane at coordinate `h` along `axis`.
fn Vec3d lift2d(Vec2d p, double h, Axis axis) @local @inline
{
	switch (axis)
	{
		case Y: return { p.x, h, p.y };
		case Z: return { p.x, p.y, h };
		case X: return { h, p.y, p.x };
	}
}

// True when `lift2d`'s basis `(e_u, e_v, e_h)` is left-handed (`e_u x e_v == -e_h`).
fn bool lift2d_flips_handedness(Axis axis) @local @inline
{
	switch (axis)
	{
		case Y: return true;
		case X: return true;
		case Z: return false;
	}
}

// Twice the signed 2D shoelace area; positive is CCW in `(x, y)`.
fn double ring_signed_area_2d(Vec2d[] ring) @local
{
	if (ring.len < 3) return 0.0;
	double area2 = 0.0;
	sz n = ring.len;
	for (sz i = 0; i < n; i++)
	{
		area2 += ring[i].cross(ring[(i + 1) % n]);
	}
	return area2;
}

fn void reverse_vec2d(Vec2d[] ring) @local
{
	sz n = ring.len;
	for (sz i = 0; i < n / 2; i++)
	{
		Vec2d tmp = ring[i];
		ring[i] = ring[n - 1 - i];
		ring[n - 1 - i] = tmp;
	}
}

fn void reverse_indexed_pt2(IndexedPt2[] ring) @local
{
	sz n = ring.len;
	for (sz i = 0; i < n / 2; i++)
	{
		IndexedPt2 tmp = ring[i];
		ring[i] = ring[n - 1 - i];
		ring[n - 1 - i] = tmp;
	}
}

// Copy a closed 2D ring into `tmem`, collapsing drift-level duplicates, stripping 0/180-deg
// collinear or hairpin vertices, and rejecting mid-ring duplicate/pinch vertices.
fn Vec2d[]? clean_closed_ring_2d(Vec2d[] input, bool strip_collinear) @local
{
	if (input.len < 3) return INVALID_BUILDER_ARGS~;
	foreach (p : input)
	{
		if (!is_finite_vec2d(p)) return INVALID_BUILDER_ARGS~;
	}

	Vec2d[] tmp = alloc::new_array(tmem, Vec2d, input.len);
	sz count = 0;
	foreach (p : input)
	{
		if (count > 0 && (p - tmp[count - 1]).length_sq() <= RING_DUP_EPS_SQ) continue;
		tmp[count++] = p;
	}
	while (count > 1 && (tmp[count - 1] - tmp[0]).length_sq() <= RING_DUP_EPS_SQ)
	{
		count--;
	}
	if (count < 3) return INVALID_BUILDER_ARGS~;

	// Reject mid-ring duplicate/pinch vertices before stripping 180-deg hairpins so a repeated
	// seam vertex (e.g. A -> B -> C -> A -> D) never silently collapses a polygon.
	for (sz i = 0; i < count; i++)
	{
		for (sz j = i + 1; j < count; j++)
		{
			if ((tmp[i] - tmp[j]).length_sq() <= RING_DUP_EPS_SQ) return INVALID_BUILDER_ARGS~;
		}
	}

	if (strip_collinear)
	{
		bool changed = true;
		while (changed && count >= 3)
		{
			changed = false;
			for (sz i = 0; i < count; i++)
			{
				sz next = (i + 1) % count;
				if ((tmp[i] - tmp[next]).length_sq() <= RING_DUP_EPS_SQ)
				{
					sz drop = next == 0 ? i : next;
					for (sz k = drop; k + 1 < count; k++) tmp[k] = tmp[k + 1];
					count--;
					changed = true;
					break;
				}
			}
			if (changed) continue;
			if (count <= 3) break;

			for (sz i = 0; i < count; i++)
			{
				Vec2d a = tmp[(i + count - 1) % count];
				Vec2d b = tmp[i];
				Vec2d c = tmp[(i + 1) % count];
				Vec2d e1 = b - a;
				Vec2d e2 = c - b;
				double l1 = e1.length();
				double l2 = e2.length();
				if (l1 <= RING_DUP_EPS || l2 <= RING_DUP_EPS
					|| math::abs(e1.cross(e2)) <= RING_COLLINEAR_SIN_EPS * l1 * l2)
				{
					for (sz k = i; k + 1 < count; k++) tmp[k] = tmp[k + 1];
					count--;
					changed = true;
					break;
				}
			}
		}
	}

	if (count < 3) return INVALID_BUILDER_ARGS~;

	// Reject mid-ring duplicate/pinch vertices (e.g. A -> B -> C -> A -> D) before ear clipping.
	for (sz i = 0; i < count; i++)
	{
		for (sz j = i + 1; j < count; j++)
		{
			if ((tmp[i] - tmp[j]).length_sq() <= RING_DUP_EPS_SQ) return INVALID_BUILDER_ARGS~;
		}
	}
	return tmp[:count];
}

// Copy an open 2D polyline into `tmem`, dropping consecutive near-duplicate points.
fn Vec2d[]? clean_open_polyline_2d(Vec2d[] input) @local
{
	if (input.len < 2) return INVALID_BUILDER_ARGS~;
	foreach (p : input)
	{
		if (!is_finite_vec2d(p)) return INVALID_BUILDER_ARGS~;
	}

	Vec2d[] tmp = alloc::new_array(tmem, Vec2d, input.len);
	sz count = 0;
	foreach (p : input)
	{
		if (count > 0 && (p - tmp[count - 1]).length_sq() <= RING_DUP_EPS_SQ) continue;
		tmp[count++] = p;
	}
	if (count < 2) return INVALID_BUILDER_ARGS~;
	return tmp[:count];
}

fn bool point_on_segment_2d(Vec2d p, Vec2d a, Vec2d b) @local @inline
{
	return p.x >= math::min(a.x, b.x) - RING_DUP_EPS
		&& p.x <= math::max(a.x, b.x) + RING_DUP_EPS
		&& p.y >= math::min(a.y, b.y) - RING_DUP_EPS
		&& p.y <= math::max(a.y, b.y) + RING_DUP_EPS;
}

fn bool segments_intersect_2d(Vec2d a0, Vec2d a1, Vec2d b0, Vec2d b1) @local
{
	if (math::max(a0.x, a1.x) < math::min(b0.x, b1.x) - RING_DUP_EPS
		|| math::max(b0.x, b1.x) < math::min(a0.x, a1.x) - RING_DUP_EPS
		|| math::max(a0.y, a1.y) < math::min(b0.y, b1.y) - RING_DUP_EPS
		|| math::max(b0.y, b1.y) < math::min(a0.y, a1.y) - RING_DUP_EPS)
	{
		return false;
	}

	Vec2d da = a1 - a0;
	Vec2d db = b1 - b0;
	double la = da.length();
	double lb = db.length();
	double scale_a = la * RING_DUP_EPS;
	double scale_b = lb * RING_DUP_EPS;

	double o1 = da.cross(b0 - a0);
	double o2 = da.cross(b1 - a0);
	double o3 = db.cross(a0 - b0);
	double o4 = db.cross(a1 - b0);

	if ((o1 > scale_a && o2 < -scale_a) || (o1 < -scale_a && o2 > scale_a))
	{
		if ((o3 > scale_b && o4 < -scale_b) || (o3 < -scale_b && o4 > scale_b)) return true;
	}
	if (math::abs(o1) <= scale_a && point_on_segment_2d(b0, a0, a1)) return true;
	if (math::abs(o2) <= scale_a && point_on_segment_2d(b1, a0, a1)) return true;
	if (math::abs(o3) <= scale_b && point_on_segment_2d(a0, b0, b1)) return true;
	if (math::abs(o4) <= scale_b && point_on_segment_2d(a1, b0, b1)) return true;
	return false;
}

fn bool ring_has_self_intersection_2d(Vec2d[] ring) @local
{
	sz n = ring.len;
	if (n < 4) return false;
	for (sz i = 0; i < n; i++)
	{
		sz i1 = (i + 1) % n;
		for (sz j = i + 1; j < n; j++)
		{
			sz j1 = (j + 1) % n;
			if (j == i1 || i == j1) continue;
			if (segments_intersect_2d(ring[i], ring[i1], ring[j], ring[j1])) return true;
		}
	}
	return false;
}

fn Vec2d miter_offset_vec(Vec2d n0, Vec2d n1, double delta, double miter_limit) @local
{
	Vec2d bis = n0 + n1;
	double denom = bis.dot(n0);
	if (denom <= 1e-9) return n0 * delta;
	Vec2d off = bis * (delta / denom);
	double max_len = math::abs(delta) * miter_limit;
	double len = off.length();
	if (len > max_len && len > BUILDER_EPS)
	{
		off = off * (max_len / len);
	}
	return off;
}

// Copy a closed 3D ring into `tmem`, dropping consecutive/closing duplicate points.
fn Vec3d[]? clean_closed_ring_3d(Vec3d[] input) @local
{
	if (input.len < 3) return INVALID_BUILDER_ARGS~;
	foreach (p : input)
	{
		if (!kmath::is_finite_vec3d(p)) return INVALID_BUILDER_ARGS~;
	}

	Vec3d[] tmp = alloc::new_array(tmem, Vec3d, input.len);
	sz count = 0;
	foreach (p : input)
	{
		if (count > 0 && (p - tmp[count - 1]).length_sq() <= 1e-24) continue;
		tmp[count++] = p;
	}
	while (count > 1 && (tmp[count - 1] - tmp[0]).length_sq() <= 1e-24)
	{
		count--;
	}
	if (count < 3) return INVALID_BUILDER_ARGS~;
	return tmp[:count];
}

// Exact bit equality used to ignore duplicated bridge seam vertices that coincide with an ear corner.
fn bool points_coincide_2d(Vec2d p, Vec2d q) @local @inline
{
	return p.x == q.x && p.y == q.y;
}

// Boundary-inclusive triangle containment test so collinear reflex vertices block invalid ears.
fn bool point_in_triangle_2d(Vec2d p, Vec2d a, Vec2d b, Vec2d c) @local
{
	double d1 = (p - a).cross(b - a);
	double d2 = (p - b).cross(c - b);
	double d3 = (p - c).cross(a - c);
	bool all_nonneg = d1 >= -BUILDER_EPS && d2 >= -BUILDER_EPS && d3 >= -BUILDER_EPS;
	bool all_nonpos = d1 <= BUILDER_EPS && d2 <= BUILDER_EPS && d3 <= BUILDER_EPS;
	return all_nonneg || all_nonpos;
}

// True when ray `v -> target` enters the local interior wedge of CCW corner `prev -> v -> next`.
fn bool in_interior_wedge_2d(Vec2d prev, Vec2d v, Vec2d next, Vec2d target) @local
{
	Vec2d e1 = v - prev;
	Vec2d e2 = next - v;
	Vec2d d = target - v;
	double c1 = e1.cross(d);
	double c2 = e2.cross(d);
	double turn = e1.cross(e2);
	if (turn > BUILDER_EPS || (math::abs(turn) <= BUILDER_EPS && e1.dot(e2) >= 0.0))
	{
		return c1 >= -BUILDER_EPS && c2 >= -BUILDER_EPS;
	}
	return c1 >= -BUILDER_EPS || c2 >= -BUILDER_EPS;
}

fn void insert_pt2(IndexedPt2[] buf, sz* count, sz index, IndexedPt2 value) @local
{
	for (sz i = *count; i > index; i--)
	{
		buf[i] = buf[i - 1];
	}
	buf[index] = value;
	*count += 1;
}

fn void remove_pt2(IndexedPt2[] buf, sz* count, sz index) @local
{
	for (sz i = index; i + 1 < *count; i++)
	{
		buf[i] = buf[i + 1];
	}
	*count -= 1;
}

fn void splice_hole_indexed(IndexedPt2[] outer, sz* outer_count, IndexedPt2[] hole, sz start, sz visible) @local
{
	sz m = hole.len;
	IndexedPt2 bridge_outer = outer[visible];
	IndexedPt2 bridge_hole = hole[start];
	sz at = visible + 1;
	for (sz j = 0; j < m; j++)
	{
		insert_pt2(outer, outer_count, at + j, hole[(start + j) % m]);
	}
	insert_pt2(outer, outer_count, at + m, bridge_hole);
	insert_pt2(outer, outer_count, at + m + 1, bridge_outer);
}

struct BridgeCrossing @local
{
	sz edge_at;
	double x;
}

// Upward edges (`b.y > a.y`) have polygon interior on their `-x` side, facing the `+x` ray from `m`.
fn BridgeCrossing? find_rightward_crossing(IndexedPt2[] outer, Vec2d m) @local
{
	sz n = outer.len;
	sz edge_at = -1;
	double crossing_x = double::max;
	for (sz i = 0; i < n; i++)
	{
		Vec2d a = outer[i].p;
		Vec2d b = outer[(i + 1) % n].p;
		if (b.y <= a.y || m.y < a.y || m.y > b.y) continue;
		double t = (m.y - a.y) / (b.y - a.y);
		double ix = a.x + t * (b.x - a.x);
		if (ix <= m.x + BUILDER_EPS) continue;
		if (edge_at < 0 || ix < crossing_x - BUILDER_EPS)
		{
			edge_at = i;
			crossing_x = ix;
		}
	}
	if (edge_at < 0) return NOT_FOUND~;
	return { .edge_at = edge_at, .x = crossing_x };
}

// Bridge one CW hole into the CCW working ring using rightward ray visibility and wedge disambiguation.
fn void bridge_hole_indexed(IndexedPt2[] outer, sz* outer_count, IndexedPt2[] hole) @local
{
	sz start = 0;
	for (sz i = 1; i < hole.len; i++)
	{
		if (hole[i].p.x > hole[start].p.x
			|| (hole[i].p.x == hole[start].p.x && hole[i].p.y > hole[start].p.y))
		{
			start = i;
		}
	}
	Vec2d m = hole[start].p;
	sz n = *outer_count;

	BridgeCrossing? cross_opt = find_rightward_crossing(outer[:n], m);
	if (catch cross_opt)
	{
		sz nearest = 0;
		double best_d = (outer[0].p - m).length_sq();
		for (sz i = 1; i < n; i++)
		{
			double d = (outer[i].p - m).length_sq();
			if (d < best_d)
			{
				best_d = d;
				nearest = i;
			}
		}
		splice_hole_indexed(outer, outer_count, hole, start, nearest);
		return;
	}
	BridgeCrossing cross = cross_opt;

	sz idx_a = cross.edge_at;
	sz idx_b = (cross.edge_at + 1) % n;
	Vec2d edge_a = outer[idx_a].p;
	Vec2d edge_b = outer[idx_b].p;
	Vec2d crossing = { cross.x, m.y };

	// Pick the endpoint with x >= crossing_x so triangle (m, crossing, P) stays strictly in x >= m.x.
	sz idx_p;
	if (math::abs(m.y - edge_a.y) <= BUILDER_EPS)
	{
		idx_p = idx_a;
	}
	else if (math::abs(m.y - edge_b.y) <= BUILDER_EPS)
	{
		idx_p = idx_b;
	}
	else if (edge_a.x > edge_b.x + BUILDER_EPS)
	{
		idx_p = idx_a;
	}
	else if (edge_b.x > edge_a.x + BUILDER_EPS)
	{
		idx_p = idx_b;
	}
	else
	{
		idx_p = (edge_a - m).length_sq() <= (edge_b - m).length_sq() ? idx_a : idx_b;
	}

	Vec2d p_cand = outer[idx_p].p;
	sz visible = idx_p;
	Vec2d to_p = p_cand - m;
	double best_len = to_p.length();
	double best_cos = best_len > 0.0 ? to_p.x / best_len : 1.0;
	double max_x = math::max(crossing.x, p_cand.x);

	// Check for closer/smaller-angle vertices obstructing (m, crossing, p_cand); break ties by nearer distance.
	for (sz i = 0; i < n; i++)
	{
		if (outer[i].id == outer[idx_p].id) continue;
		Vec2d v = outer[i].p;
		if (v.x < m.x - BUILDER_EPS || v.x > max_x + BUILDER_EPS) continue;
		if (points_coincide_2d(v, m) || points_coincide_2d(v, crossing) || points_coincide_2d(v, p_cand)) continue;
		if (!point_in_triangle_2d(v, m, crossing, p_cand)) continue;

		Vec2d to_v = v - m;
		double len = to_v.length();
		if (len <= BUILDER_EPS) continue;
		double cosang = to_v.x / len;
		if (cosang > best_cos + BRIDGE_ANGLE_EPS
			|| (cosang > best_cos - BRIDGE_ANGLE_EPS && len < best_len))
		{
			best_cos = cosang;
			best_len = len;
			visible = i;
		}
	}

	// If `visible`'s vertex id was already split by an earlier bridge, choose the occurrence whose wedge faces `m`.
	uint target_id = outer[visible].id;
	if (!in_interior_wedge_2d(outer[(visible + n - 1) % n].p, outer[visible].p, outer[(visible + 1) % n].p, m))
	{
		for (sz k = 0; k < n; k++)
		{
			if (outer[k].id != target_id) continue;
			if (in_interior_wedge_2d(outer[(k + n - 1) % n].p, outer[k].p, outer[(k + 1) % n].p, m))
			{
				visible = k;
				break;
			}
		}
	}

	splice_hole_indexed(outer, outer_count, hole, start, visible);
}

// Collapse adjacent duplicate IDs and zero-area bridge hairpins (`prev.id == next.id`).
fn void simplify_ear_ring(IndexedPt2[] pts, sz* count) @local
{
	while (*count >= 3)
	{
		sz n = *count;
		bool changed = false;
		for (sz i = 0; i < n; i++)
		{
			sz next = (i + 1) % n;
			if (pts[i].id == pts[next].id)
			{
				remove_pt2(pts, count, next);
				changed = true;
				break;
			}
		}
		if (changed) continue;
		if (n < 4) break;

		for (sz i = 0; i < n; i++)
		{
			sz prev = (i + n - 1) % n;
			sz next = (i + 1) % n;
			if (pts[prev].id != pts[next].id) continue;
			sz hi = next > i ? next : i;
			sz lo = next > i ? i : next;
			remove_pt2(pts, count, hi);
			remove_pt2(pts, count, lo);
			changed = true;
			break;
		}
		if (!changed) break;
	}
}

fn bool ear_contains_other_vertex(IndexedPt2[] pts, sz m, sz prev, sz cur, sz next) @local
{
	IndexedPt2 a = pts[prev];
	IndexedPt2 b = pts[cur];
	IndexedPt2 c = pts[next];
	for (sz j = 0; j < m; j++)
	{
		if (j == prev || j == cur || j == next) continue;
		IndexedPt2 v = pts[j];
		if (v.id == a.id || v.id == b.id || v.id == c.id) continue;
		if (points_coincide_2d(v.p, a.p) || points_coincide_2d(v.p, b.p) || points_coincide_2d(v.p, c.p)) continue;
		if (point_in_triangle_2d(v.p, a.p, b.p, c.p)) return true;
	}
	return false;
}

fn sz find_next_ear(IndexedPt2[] pts, sz m) @local
{
	sz fallback = m;
	double fallback_area2 = 0.0;
	for (sz i = 0; i < m; i++)
	{
		sz prev = (i + m - 1) % m;
		sz next = (i + 1) % m;
		double cross = (pts[i].p - pts[prev].p).cross(pts[next].p - pts[i].p);
		if (cross <= EAR_MIN_AREA2) continue;
		if (!ear_contains_other_vertex(pts, m, prev, i, next)) return i;
		if (fallback == m || cross < fallback_area2)
		{
			fallback = i;
			fallback_area2 = cross;
		}
	}
	return fallback != m ? fallback : 0;
}

// Ear-clip a CCW simple indexed polygon (possibly containing bridged slits) into `out_tris`.
fn void ear_clip_indexed(List {uint[3]}* out_tris, IndexedPt2[] ring) @local
{
	if (ring.len < 3) return;

	IndexedPt2[] pts = alloc::new_array(tmem, IndexedPt2, ring.len);
	pts[..] = ring[..];
	sz count = ring.len;

	while (count >= 3)
	{
		simplify_ear_ring(pts, &count);
		if (count < 3) break;
		if (count == 3)
		{
			IndexedPt2 a = pts[0];
			IndexedPt2 b = pts[1];
			IndexedPt2 c = pts[2];
			if (a.id != b.id && b.id != c.id && c.id != a.id
				&& math::abs((b.p - a.p).cross(c.p - a.p)) > EAR_MIN_AREA2)
			{
				out_tris.push({ a.id, b.id, c.id });
			}
			break;
		}

		sz m = count;
		sz chosen = find_next_ear(pts, m);
		sz prev = (chosen + m - 1) % m;
		sz next = (chosen + 1) % m;
		IndexedPt2 a = pts[prev];
		IndexedPt2 b = pts[chosen];
		IndexedPt2 c = pts[next];
		if (a.id != b.id && b.id != c.id && c.id != a.id
			&& math::abs((b.p - a.p).cross(c.p - a.p)) > EAR_MIN_AREA2)
		{
			out_tris.push({ a.id, b.id, c.id });
		}
		remove_pt2(pts, &count, chosen);
	}
}

// Bridge all CW holes (sorted by descending rightmost x) into CCW `outer` and ear-clip into `out_tris`.
fn void triangulate_polygon_2d(List {uint[3]}* out_tris, IndexedPt2[] outer_ring, IndexedPt2[][] hole_rings) @local
{
	sz total_hole_pts = 0;
	foreach (h : hole_rings) total_hole_pts += h.len;

	sz cap = outer_ring.len + total_hole_pts + hole_rings.len * 2;
	IndexedPt2[] work = alloc::new_array(tmem, IndexedPt2, cap);
	sz count = outer_ring.len;
	for (sz i = 0; i < outer_ring.len; i++) work[i] = outer_ring[i];

	if (hole_rings.len > 0)
	{
		double[] rightmost = alloc::new_array(tmem, double, hole_rings.len);
		sz[] order = alloc::new_array(tmem, sz, hole_rings.len);

		foreach (i, h : hole_rings)
		{
			double rx = h[0].p.x;
			foreach (pt : h)
			{
				if (pt.p.x > rx) rx = pt.p.x;
			}
			rightmost[i] = rx;
			order[i] = i;
		}

		// Insertion sort descending by rightmost x so later bridges cannot cross earlier ones.
		for (sz i = 1; i < order.len; i++)
		{
			sz key = order[i];
			double key_x = rightmost[key];
			sz j = i;
			while (j > 0 && rightmost[order[j - 1]] < key_x)
			{
				order[j] = order[j - 1];
				j--;
			}
			order[j] = key;
		}

		foreach (idx : order)
		{
			bridge_hole_indexed(work, &count, hole_rings[idx]);
		}
	}

	sz tri_start = out_tris.len();
	ear_clip_indexed(out_tris, work[:count]);
	copl_delaunay_flip(out_tris.array_view()[tri_start..], outer_ring, hole_rings);
}

// Ear-clip a simple 2D polygon preserving its input boundary direction (`0 -> 1 -> ... -> n-1 -> 0`).
fn void triangulate_directed_loop_2d(List {uint[3]}* out_tris, Vec2d[] pts) @local
{
	sz n = pts.len;
	if (n < 3) return;

	IndexedPt2[] ring = alloc::new_array(tmem, IndexedPt2, n);
	for (sz i = 0; i < n; i++) ring[i] = { .p = pts[i], .id = (uint)i };

	bool flip = ring_signed_area_2d(pts) < 0.0;
	if (flip) reverse_indexed_pt2(ring);

	sz start_len = out_tris.len();
	ear_clip_indexed(out_tris, ring);
	copl_delaunay_flip(out_tris.array_view()[start_len..], ring, {});

	if (flip)
	{
		for (sz i = start_len; i < out_tris.len(); i++)
		{
			uint[3] tri = (*out_tris)[i];
			(*out_tris)[i] = { tri[0], tri[2], tri[1] };
		}
	}
}

<*
 Evaluate an arbitrary-degree Bezier curve via De Casteljau's algorithm.

 @param [in] control_pts : "Control polygon points (`control_pts.len >= 2`, all finite)"
 @param segs : "Number of output segments (1..256); returns `segs + 1` points"
 @param [&inout] allocator : "Allocator for the returned point list"

 @return "Owned list of `segs + 1` sampled 3D points starting at `control_pts[0]` and ending at `control_pts[^1]`"
 @return? INVALID_BUILDER_ARGS
*>
fn List {Vec3d}? eval_bezier(Vec3d[] control_pts, int segs = 24, Allocator allocator = mem)
{
	if (control_pts.len < 2 || segs < 1 || segs > MAX_BUILDER_SEGS)
	{
		return INVALID_BUILDER_ARGS~;
	}
	foreach (p : control_pts)
	{
		if (!kmath::is_finite_vec3d(p)) return INVALID_BUILDER_ARGS~;
	}

	List {Vec3d} out;
	out.init(allocator);
	out.reserve((sz)segs + 1);

	@pool()
	{
		sz n = control_pts.len;
		Vec3d[] work = alloc::new_array(tmem, Vec3d, n);

		for (int i = 0; i <= segs; i++)
		{
			if (i == 0)
			{
				out.push(control_pts[0]);
				continue;
			}
			if (i == segs)
			{
				out.push(control_pts[^1]);
				continue;
			}

			double t = (double)i / (double)segs;
			double u = 1.0 - t;
			for (sz k = 0; k < n; k++) work[k] = control_pts[k];

			for (sz level = n - 1; level >= 1; level--)
			{
				for (sz k = 0; k < level; k++)
				{
					work[k] = work[k] * u + work[k + 1] * t;
				}
			}
			out.push(work[0]);
		}
	};

	return out;
}

<*
 Sample centripetal Catmull-Rom spline over `pts` at global span coordinate `s` in `[0, num_spans]`.

 @param [in] pts : "Control points (`pts.len >= 2`)"
 @param num_spans : "Span count (`pts.len` when closed, `pts.len - 1` when open)"
 @param closed : "True to wrap control points cyclically; false reflects phantom endpoints"
 @param s : "Global parameter along `[0, num_spans]`"

 @return "Interpolated 3D point"
*>
fn Vec3d sample_catmull_rom_at(Vec3d[] pts, sz num_spans, bool closed, double s) @private
{
	sz n = pts.len;
	sz span = (sz)math::floor(s);
	double u = s - (double)span;
	if (closed)
	{
		span = span % num_spans;
	}
	else if (span >= num_spans)
	{
		span = num_spans - 1;
		u = 1.0;
	}

	Vec3d p0;
	Vec3d p1;
	Vec3d p2;
	Vec3d p3;
	if (closed)
	{
		p0 = pts[(span + n - 1) % n];
		p1 = pts[span];
		p2 = pts[(span + 1) % n];
		p3 = pts[(span + 2) % n];
	}
	else
	{
		p1 = pts[span];
		p2 = pts[span + 1];
		p0 = span == 0 ? (p1 + (p1 - p2)) : pts[span - 1];
		p3 = (span + 2 >= n) ? (p2 + (p2 - p1)) : pts[span + 2];
	}
	return kmath::catmull_rom_centripetal(p0, p1, p2, p3, u);
}

<*
 Uniformly resample an open or closed 3D polyline by arc length into `tmem`.
 Must be called inside an active `@pool()`.

 @param [in] dense : "Input polyline (`>= 2` open, `>= 3` closed)"
 @param target_segs : "Target segment count (`> 0`); emits `target_segs` (closed) or `target_segs + 1` (open) points"
 @param closed : "True when `dense` wraps from last point back to `dense[0]`"
 @param min_len : "Minimum total arc length required (default `1e-15`)"
 @require dense.len >= 2 : "Polyline needs at least 2 points"
 @require target_segs > 0 : "Target segment count must be positive"

 @return "Resampled 3D stations backed by `tmem`"
 @return? INVALID_BUILDER_ARGS
*>
fn Vec3d[]? resample_polyline_arclen(
	Vec3d[] dense,
	sz target_segs,
	bool closed,
	double min_len = 1e-15) @private
{
	sz dense_n = dense.len;
	sz dense_segs = closed ? dense_n : (dense_n - 1);
	double[] cum = alloc::new_array(tmem, double, dense_segs + 1);
	cum[0] = 0.0;
	for (sz k = 0; k < dense_segs; k++)
	{
		Vec3d nxt = dense[(k + 1) % dense_n];
		cum[k + 1] = cum[k] + (nxt - dense[k]).length();
	}
	double total_len = cum[dense_segs];
	if (total_len <= min_len) return INVALID_BUILDER_ARGS~;

	sz out_count = closed ? target_segs : (target_segs + 1);
	Vec3d[] out = alloc::new_array(tmem, Vec3d, out_count);
	out[0] = dense[0];
	if (!closed) out[target_segs] = dense[dense_n - 1];

	sz seg = 0;
	sz end_idx = closed ? out_count : target_segs;
	for (sz i = 1; i < end_idx; i++)
	{
		double s = total_len * ((double)i / (double)target_segs);
		while (seg + 1 < dense_segs && cum[seg + 1] < s) seg++;
		double seg_len = cum[seg + 1] - cum[seg];
		double t = seg_len > 1e-15 ? (s - cum[seg]) / seg_len : 0.0;
		Vec3d a = dense[seg];
		Vec3d b = dense[(seg + 1) % dense_n];
		out[i] = a * (1.0 - t) + b * t;
	}
	return out;
}

<*
 Evaluate a centripetal Catmull-Rom spline densely and resample it uniformly by arc length in `tmem`.
 Must be called inside an active `@pool()`.

 @param [in] pts : "Control points (`>= 2` open, `>= 3` closed)"
 @param target_segs : "Target segment count (`> 0`)"
 @param closed : "True for a closed periodic spline"
 @param max_dense_segs : "Optional cap on dense evaluation segments (`0` = uncapped)"
 @require pts.len >= 2 : "Spline needs at least 2 control points"
 @require target_segs > 0 : "Target segment count must be positive"

 @return "Arc-length resampled spline stations backed by `tmem`"
 @return? INVALID_BUILDER_ARGS
*>
fn Vec3d[]? resample_catmull_rom_arclen(
	Vec3d[] pts,
	sz target_segs,
	bool closed,
	sz max_dense_segs = 0) @private
{
	sz n = pts.len;
	sz num_spans = closed ? n : (n - 1);
	sz dense_segs = math::max(target_segs * 4, num_spans * 8);
	if (max_dense_segs > 0 && dense_segs > max_dense_segs) dense_segs = max_dense_segs;

	sz dense_n = closed ? dense_segs : (dense_segs + 1);
	Vec3d[] dense = alloc::new_array(tmem, Vec3d, dense_n);
	dense[0] = pts[0];
	if (!closed) dense[dense_segs] = pts[n - 1];

	sz loop_end = closed ? dense_n : dense_segs;
	for (sz k = 1; k < loop_end; k++)
	{
		double s = ((double)k / (double)dense_segs) * (double)num_spans;
		dense[k] = sample_catmull_rom_at(pts, num_spans, closed, s);
	}
	return resample_polyline_arclen(dense, target_segs, closed);
}

<*
 Evaluate a centripetal Catmull-Rom 3D spline interpolating `control_pts`.

 Returns `segs + 1` points when open and `segs` points when `closed` is true (without repeating
 the start point at the end, ready for closed sweeps).

 @param [in] control_pts : "Interpolated control points (`control_pts.len >= 2`, all finite)"
 @param segs : "Total output segments across the spline (1..256)"
 @param closed : "True to close the spline smoothly from the last control point back to the first"
 @param [&inout] allocator : "Allocator for the returned point list"

 @return "Owned list of sampled 3D spline points"
 @return? INVALID_BUILDER_ARGS
*>
fn List {Vec3d}? eval_spline(Vec3d[] control_pts, int segs = 24, bool closed = false, Allocator allocator = mem)
{
	if (control_pts.len < 2 || segs < 1 || segs > MAX_BUILDER_SEGS)
	{
		return INVALID_BUILDER_ARGS~;
	}
	foreach (p : control_pts)
	{
		if (!kmath::is_finite_vec3d(p)) return INVALID_BUILDER_ARGS~;
	}

	sz n = control_pts.len;
	if (closed && n > 2 && (control_pts[^1] - control_pts[0]).length_sq() <= 1e-24)
	{
		n--;
	}
	Vec3d[] pts = control_pts[:n];
	sz num_spans = closed ? n : (n - 1);
	sz out_count = closed ? (sz)segs : ((sz)segs + 1);

	List {Vec3d} out;
	out.init(allocator);
	out.reserve(out_count);

	for (sz i = 0; i < out_count; i++)
	{
		if (i == 0)
		{
			out.push(pts[0]);
			continue;
		}
		if (!closed && i == (sz)segs)
		{
			out.push(pts[n - 1]);
			continue;
		}
		double s = ((double)i / (double)segs) * (double)num_spans;
		out.push(sample_catmull_rom_at(pts, num_spans, closed, s));
	}

	return out;
}

<*
 Extrude a simple 2D polygon with optional inner holes from `h0` to `h1` along `axis`.

 Automatically normalizes the outer boundary CCW and each hole CW in the 2D plane.
 Uses collinear-safe hole bridging and ear clipping for caps and shared-vertex quad side walls.

 @param [in] outer : "Outer 2D boundary polygon (`outer.len >= 3`)"
 @param h0 : "Start coordinate along `axis` in meters"
 @param h1 : "End coordinate along `axis` in meters (must differ from `h0`)"
 @param [in] holes : "Optional inner hole loops, each with at least 3 points"
 @param axis : "Extrusion axis (`Y`: XZ plane, `Z`: XY plane, `X`: ZY plane)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned watertight extruded solid (`genus == holes.len`)"
 @return? INVALID_BUILDER_ARGS
*>
fn PolyMesh? build_extrude2d(
	Vec2d[] outer,
	double h0,
	double h1,
	Vec2d[][] holes = {},
	Axis axis = Y,
	Allocator allocator = mem) => @pool()
{
	if (!math::is_finite(h0) || !math::is_finite(h1) || math::abs(h1 - h0) <= BUILDER_EPS)
	{
		return INVALID_BUILDER_ARGS~;
	}

	double lo = h0 < h1 ? h0 : h1;
	double hi = h0 < h1 ? h1 : h0;

	Vec2d[] clean_outer = clean_closed_ring_2d(outer, true)!;
	double outer_area2 = ring_signed_area_2d(clean_outer);
	if (math::abs(outer_area2) <= EAR_MIN_AREA2) return INVALID_BUILDER_ARGS~;
	if (ring_has_self_intersection_2d(clean_outer)) return INVALID_BUILDER_ARGS~;
	if (outer_area2 < 0.0) reverse_vec2d(clean_outer);

	Vec2d[][] clean_holes = alloc::new_array(tmem, Vec2d[], holes.len);
	sz total_2d = clean_outer.len;
	foreach (hi_idx, raw_hole : holes)
	{
		Vec2d[] ch = clean_closed_ring_2d(raw_hole, true)!;
		double ha2 = ring_signed_area_2d(ch);
		if (math::abs(ha2) <= EAR_MIN_AREA2) return INVALID_BUILDER_ARGS~;
		if (ring_has_self_intersection_2d(ch)) return INVALID_BUILDER_ARGS~;
		if (ha2 > 0.0) reverse_vec2d(ch);
		clean_holes[hi_idx] = ch;
		total_2d += ch.len;
	}

	if (total_2d > MAX_POLYGON_POINTS) return INVALID_BUILDER_ARGS~;

	// Build indexed 2D rings sharing canonical IDs 0 .. total_2d - 1.
	IndexedPt2[] idx_outer = alloc::new_array(tmem, IndexedPt2, clean_outer.len);
	uint next_id = 0;
	for (sz i = 0; i < clean_outer.len; i++)
	{
		idx_outer[i] = { .p = clean_outer[i], .id = next_id++ };
	}

	IndexedPt2[][] idx_holes = alloc::new_array(tmem, IndexedPt2[], clean_holes.len);
	foreach (hi_idx, ch : clean_holes)
	{
		IndexedPt2[] ring = alloc::new_array(tmem, IndexedPt2, ch.len);
		for (sz i = 0; i < ch.len; i++)
		{
			ring[i] = { .p = ch[i], .id = next_id++ };
		}
		idx_holes[hi_idx] = ring;
	}

	List {uint[3]} cap_tris;
	cap_tris.tinit(total_2d + holes.len * 2);
	triangulate_polygon_2d(&cap_tris, idx_outer, idx_holes);
	if (cap_tris.len() == 0) return INVALID_BUILDER_ARGS~;

	PolyMesh out;
	out.init(allocator);
	defer catch out.free();

	out.verts.reserve(total_2d * 2);
	out.faces.reserve(cap_tris.len() * 2 + total_2d);
	out.face_verts.reserve(cap_tris.len() * 6 + total_2d * 4);

	// Bottom ring vertices: 0 .. total_2d - 1.
	foreach (pt : idx_outer) out.add_vert(lift2d(pt.p, lo, axis));
	foreach (hr : idx_holes)
	{
		foreach (pt : hr) out.add_vert(lift2d(pt.p, lo, axis));
	}
	// Top ring vertices: total_2d .. 2 * total_2d - 1.
	foreach (pt : idx_outer) out.add_vert(lift2d(pt.p, hi, axis));
	foreach (hr : idx_holes)
	{
		foreach (pt : hr) out.add_vert(lift2d(pt.p, hi, axis));
	}

	uint top_off = (uint)total_2d;
	bool flip = lift2d_flips_handedness(axis);

	// Caps: flip swaps triangle orientation when `lift2d` has det = -1 (X and Y axes).
	foreach (tri : cap_tris)
	{
		uint a = tri[0];
		uint b = tri[1];
		uint c = tri[2];
		if (flip)
		{
			out.add_face({ a, b, c });
			out.add_face({ top_off + a, top_off + c, top_off + b });
		}
		else
		{
			out.add_face({ a, c, b });
			out.add_face({ top_off + a, top_off + b, top_off + c });
		}
	}

	// Outer side walls.
	for (sz i = 0; i < idx_outer.len; i++)
	{
		uint b0 = idx_outer[i].id;
		uint b1 = idx_outer[(i + 1) % idx_outer.len].id;
		uint t0 = top_off + b0;
		uint t1 = top_off + b1;
		if (flip)
		{
			out.add_face({ b0, t0, t1, b1 });
		}
		else
		{
			out.add_face({ b0, b1, t1, t0 });
		}
	}

	// Hole side walls (CW hole rings automatically orient wall normals inward into each hole).
	foreach (hr : idx_holes)
	{
		for (sz i = 0; i < hr.len; i++)
		{
			uint b0 = hr[i].id;
			uint b1 = hr[(i + 1) % hr.len].id;
			uint t0 = top_off + b0;
			uint t1 = top_off + b1;
			if (flip)
			{
				out.add_face({ b0, t0, t1, b1 });
			}
			else
			{
				out.add_face({ b0, b1, t1, t0 });
			}
		}
	}

	MeshInvariants inv = check_invariants(&out);
	if (!inv.watertight || !inv.consistent_winding || inv.volume <= BUILDER_EPS)
	{
		return INVALID_BUILDER_ARGS~;
	}
	out.fill_default_box_uvs(1.0);
	return out;
}

<*
 Offset a closed 2D polygon or open 2D polyline using mitered perpendicular normals.

 For closed rings, `delta > 0` expands outward and `delta < 0` shrinks inward regardless of input
 winding, preserving the original winding direction. For open polylines, `delta > 0` offsets to
 the left of the travel direction.

 @param [in] pts : "Input 2D points (`>= 3` when closed, `>= 2` when open)"
 @param delta : "Signed offset distance in meters"
 @param closed : "True for a closed ring, false for an open polyline"
 @param miter_limit : "Maximum miter length multiplier relative to `|delta|` (`> 0`)"
 @param [&inout] allocator : "Allocator owning the returned point list"

 @return "Owned list of offset 2D points"
 @return? INVALID_BUILDER_ARGS
*>
fn List {Vec2d}? offset_ring_2d(
	Vec2d[] pts,
	double delta,
	bool closed = true,
	double miter_limit = 4.0,
	Allocator allocator = mem) => @pool()
{
	if (!math::is_finite(delta) || !math::is_finite(miter_limit) || miter_limit <= 0.0)
	{
		return INVALID_BUILDER_ARGS~;
	}

	List {Vec2d} out;
	out.init(allocator);
	defer catch out.free();

	if (closed)
	{
		Vec2d[] clean = clean_closed_ring_2d(pts, true)!;
		double area2 = ring_signed_area_2d(clean);
		if (math::abs(area2) <= EAR_MIN_AREA2) return INVALID_BUILDER_ARGS~;

		out.reserve(clean.len);
		if (math::abs(delta) <= BUILDER_EPS)
		{
			out.push_all(clean);
			return out;
		}

		// Outward normal for CCW ring edge (dx, dy) is (dy, -dx); invert for CW rings.
		double sign = area2 > 0.0 ? 1.0 : -1.0;
		sz n = clean.len;
		Vec2d[] normals = alloc::new_array(tmem, Vec2d, n);
		for (sz i = 0; i < n; i++)
		{
			Vec2d e = clean[(i + 1) % n] - clean[i];
			double len = e.length();
			if (len <= RING_DUP_EPS) return INVALID_BUILDER_ARGS~;
			normals[i] = { sign * e.y / len, -sign * e.x / len };
		}
		for (sz i = 0; i < n; i++)
		{
			Vec2d off = miter_offset_vec(normals[(i + n - 1) % n], normals[i], delta, miter_limit);
			out.push(clean[i] + off);
		}
		return out;
	}

	Vec2d[] clean = clean_open_polyline_2d(pts)!;
	sz n = clean.len;
	out.reserve(n);
	if (math::abs(delta) <= BUILDER_EPS)
	{
		out.push_all(clean);
		return out;
	}

	Vec2d[] normals = alloc::new_array(tmem, Vec2d, n - 1);
	for (sz i = 0; i < n - 1; i++)
	{
		Vec2d e = clean[i + 1] - clean[i];
		double len = e.length();
		if (len <= RING_DUP_EPS) return INVALID_BUILDER_ARGS~;
		normals[i] = { -e.y / len, e.x / len };
	}

	out.push(clean[0] + normals[0] * delta);
	for (sz i = 1; i + 1 < n; i++)
	{
		Vec2d off = miter_offset_vec(normals[i - 1], normals[i], delta, miter_limit);
		out.push(clean[i] + off);
	}
	out.push(clean[n - 1] + normals[n - 2] * delta);
	return out;
}

<*
 Extrude a hollow 2D wall/shell from `h0` to `h1` along `axis`.

 When `open` is false, offsets a closed ring inward (for `wall > 0`) or outward (for `wall < 0`)
 to build a genus-1 hollow wall. When `open` is true, thickens an open polyline to its left
 (`wall > 0`) or right (`wall < 0`) into a simple closed strip (e.g. a U-shaped balcony trough).

 @param [in] pts : "2D boundary ring (closed) or spine polyline (open)"
 @param h0 : "Start coordinate along `axis` in meters"
 @param h1 : "End coordinate along `axis` in meters (must differ from `h0`)"
 @param wall : "Non-zero signed wall thickness in meters"
 @param open : "False for a closed hollow ring, true for an open ribbon/U-shell"
 @param axis : "Extrusion axis (`Y`: XZ plane, `Z`: XY plane, `X`: ZY plane)"
 @param miter_limit : "Maximum miter length multiplier relative to `|wall|` (`> 0`)"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned watertight hollow extruded solid"
 @return? INVALID_BUILDER_ARGS
*>
fn PolyMesh? build_extrude2d_shell(
	Vec2d[] pts,
	double h0,
	double h1,
	double wall,
	bool open = false,
	Axis axis = Y,
	double miter_limit = 4.0,
	Allocator allocator = mem) => @pool()
{
	if (!math::is_finite(wall) || math::abs(wall) <= BUILDER_EPS
		|| !math::is_finite(miter_limit) || miter_limit <= 0.0
		|| !math::is_finite(h0) || !math::is_finite(h1) || math::abs(h1 - h0) <= BUILDER_EPS)
	{
		return INVALID_BUILDER_ARGS~;
	}

	if (!open)
	{
		Vec2d[] base = clean_closed_ring_2d(pts, true)!;
		double base_area2 = ring_signed_area_2d(base);
		if (math::abs(base_area2) <= EAR_MIN_AREA2) return INVALID_BUILDER_ARGS~;

		List {Vec2d} shifted = offset_ring_2d(base, -wall, closed: true, miter_limit: miter_limit, allocator: tmem)!;
		Vec2d[] sh_slice = shifted.array_view();
		if (sh_slice.len != base.len) return INVALID_BUILDER_ARGS~;
		for (sz i = 0; i < base.len; i++)
		{
			Vec2d eb = base[(i + 1) % base.len] - base[i];
			Vec2d es = sh_slice[(i + 1) % base.len] - sh_slice[i];
			if (es.dot(eb) <= RING_DUP_EPS * eb.length()) return INVALID_BUILDER_ARGS~;
		}
		double sh_area2 = ring_signed_area_2d(sh_slice);
		if (base_area2 * sh_area2 <= 0.0 || math::abs(sh_area2) <= EAR_MIN_AREA2)
		{
			return INVALID_BUILDER_ARGS~;
		}
		if (ring_has_self_intersection_2d(sh_slice)) return INVALID_BUILDER_ARGS~;

		if (wall > 0.0)
		{
			if (math::abs(sh_area2) >= math::abs(base_area2)) return INVALID_BUILDER_ARGS~;
			Vec2d[][1] holes = { sh_slice };
			return build_extrude2d(base, h0, h1, holes[..], axis, allocator);
		}
		if (math::abs(sh_area2) <= math::abs(base_area2)) return INVALID_BUILDER_ARGS~;
		Vec2d[][1] holes = { base };
		return build_extrude2d(sh_slice, h0, h1, holes[..], axis, allocator);
	}

	Vec2d[] base = clean_open_polyline_2d(pts)!;
	List {Vec2d} shifted = offset_ring_2d(base, wall, closed: false, miter_limit: miter_limit, allocator: tmem)!;
	sz n = base.len;
	if (shifted.len() != n) return INVALID_BUILDER_ARGS~;
	for (sz i = 0; i + 1 < n; i++)
	{
		Vec2d eb = base[i + 1] - base[i];
		Vec2d es = shifted[i + 1] - shifted[i];
		if (es.dot(eb) <= RING_DUP_EPS * eb.length()) return INVALID_BUILDER_ARGS~;
	}
	Vec2d[] poly = alloc::new_array(tmem, Vec2d, n * 2);
	for (sz i = 0; i < n; i++) poly[i] = base[i];
	for (sz i = 0; i < n; i++) poly[n + i] = shifted[n - 1 - i];
	return build_extrude2d(poly, h0, h1, {}, axis, allocator);
}

<*
 Revolve a 2D `(radius, height)` profile around `axis` to produce a watertight solid.

 Points with `radius == 0` share a single pole vertex. Open profiles on full 360-degree
 revolutions are capped automatically; closed profiles (`profile[0] == profile[^1]`) stitch
 into a genus-1 ring when off-axis; partial revolutions (`angle_deg < 360`) emit clean end caps.

 @param [in] profile : "2D `(radius, height)` points (`profile.len >= 2`, `radius >= 0`)"
 @param segs : "Azimuthal segments around `axis` (3..256)"
 @param angle_deg : "Sweep angle in degrees in `(0, 360]`"
 @param axis : "Axis of revolution"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned watertight revolved solid with outward CCW winding"
 @return? INVALID_BUILDER_ARGS
*>
fn PolyMesh? build_lathe(
	Vec2d[] profile,
	int segs = 32,
	double angle_deg = 360.0,
	Axis axis = Y,
	Allocator allocator = mem) => @pool()
{
	if (profile.len < 2 || segs < 3 || segs > MAX_BUILDER_SEGS
		|| !math::is_finite(angle_deg) || angle_deg <= 0.0 || angle_deg > 360.0)
	{
		return INVALID_BUILDER_ARGS~;
	}

	foreach (p : profile)
	{
		if (!is_finite_vec2d(p) || p.x < -LATHE_POLE_EPS) return INVALID_BUILDER_ARGS~;
	}

	// Deduplicate consecutive identical points and snap tiny radii to exact axis poles.
	Vec2d[] cleaned = alloc::new_array(tmem, Vec2d, profile.len + 2);
	sz count = 0;
	foreach (raw : profile)
	{
		Vec2d p = { raw.x <= LATHE_POLE_EPS ? 0.0 : raw.x, raw.y };
		if (count > 0 && (p - cleaned[count - 1]).length_sq() <= 1e-24) continue;
		cleaned[count++] = p;
	}
	if (count < 2) return INVALID_BUILDER_ARGS~;

	bool closed_profile = count >= 3 && (cleaned[count - 1] - cleaned[0]).length_sq() <= 1e-20;
	if (closed_profile)
	{
		count--;
		if (count < 3) return INVALID_BUILDER_ARGS~;
	}
	else if (count >= 3
		&& cleaned[0].x > LATHE_POLE_EPS
		&& cleaned[count - 1].x > LATHE_POLE_EPS
		&& math::abs(cleaned[0].y - cleaned[count - 1].y) <= LATHE_POLE_EPS)
	{
		// Bridge off-axis endpoints at the same Y into an annular band instead of two overlapping caps.
		closed_profile = true;
	}

	bool full_revolve = (360.0 - angle_deg) <= 1e-9;
	double total_angle = full_revolve ? (2.0 * math::PI) : kmath::deg_to_rad(angle_deg);

	// For partial revolves of open profiles, close both ends to the revolution axis so the
	// 0-degree and angle_deg cut planes form a closed 2D polygon sharing the axis edge.
	Vec2d[] pts;
	if (!full_revolve && !closed_profile)
	{
		bool add_start = cleaned[0].x > LATHE_POLE_EPS;
		bool add_end = cleaned[count - 1].x > LATHE_POLE_EPS;
		sz extra = (sz)(add_start ? 1 : 0) + (sz)(add_end ? 1 : 0);
		Vec2d[] closed_pts = alloc::new_array(tmem, Vec2d, count + extra);
		sz dst = 0;
		if (add_start) closed_pts[dst++] = { 0.0, cleaned[0].y };
		for (sz i = 0; i < count; i++) closed_pts[dst++] = cleaned[i];
		if (add_end) closed_pts[dst++] = { 0.0, cleaned[count - 1].y };
		if (dst >= 3 && (closed_pts[dst - 1] - closed_pts[0]).length_sq() <= 1e-20) dst--;
		if (dst < 3) return INVALID_BUILDER_ARGS~;
		pts = closed_pts[:dst];
		closed_profile = true;
	}
	else
	{
		pts = cleaned[:count];
	}

	sz m = pts.len;
	sz num_segs = closed_profile ? m : (m - 1);
	bool[] is_pole = alloc::new_array(tmem, bool, m);
	bool[] point_used = alloc::new_array(tmem, bool, m);

	for (sz i = 0; i < m; i++) is_pole[i] = pts[i].x <= LATHE_POLE_EPS;
	for (sz s = 0; s < num_segs; s++)
	{
		sz a = s;
		sz b = (s + 1) % m;
		if (is_pole[a] && is_pole[b]) continue;
		point_used[a] = true;
		point_used[b] = true;
	}
	if (!full_revolve)
	{
		for (sz i = 0; i < m; i++) point_used[i] = true;
	}

	PolyMesh out;
	out.init(allocator);
	defer catch out.free();

	int ring_cols = full_revolve ? segs : (segs + 1);
	uint[] vert_base = alloc::new_array(tmem, uint, m);

	for (sz i = 0; i < m; i++)
	{
		if (!point_used[i]) continue;
		if (is_pole[i])
		{
			vert_base[i] = out.add_vert(builder_orient_from_y({ 0.0, pts[i].y, 0.0 }, axis));
		}
		else
		{
			vert_base[i] = (uint)out.verts.len();
			for (int j = 0; j < ring_cols; j++)
			{
				double theta = total_angle * (double)j / (double)segs;
				double r = pts[i].x;
				Vec3d canonical = { r * math::cos(theta), pts[i].y, -r * math::sin(theta) };
				out.add_vert(builder_orient_from_y(canonical, axis));
			}
		}
	}

	// Emit revolved bands (triangles at poles, quads between off-axis rings).
	for (sz s = 0; s < num_segs; s++)
	{
		sz a = s;
		sz b = (s + 1) % m;
		if (is_pole[a] && is_pole[b]) continue;

		for (int j = 0; j < segs; j++)
		{
			uint j0 = (uint)j;
			uint j1 = full_revolve ? (uint)((j + 1) % segs) : (uint)(j + 1);
			if (is_pole[a])
			{
				out.add_face({ vert_base[a], vert_base[b] + j1, vert_base[b] + j0 });
			}
			else if (is_pole[b])
			{
				out.add_face({ vert_base[a] + j0, vert_base[a] + j1, vert_base[b] });
			}
			else
			{
				out.add_face({ vert_base[a] + j0, vert_base[a] + j1, vert_base[b] + j1, vert_base[b] + j0 });
			}
		}
	}

	if (full_revolve)
	{
		// Close open endpoints on full 360-degree revolves with n-gon caps when off-axis.
		if (!closed_profile)
		{
			uint[] cap = alloc::new_array(tmem, uint, (sz)segs);
			if (!is_pole[0] && point_used[0])
			{
				for (int j = 0; j < segs; j++) cap[j] = vert_base[0] + (uint)(segs - 1 - j);
				out.add_face(cap);
			}
			if (!is_pole[m - 1] && point_used[m - 1])
			{
				for (int j = 0; j < segs; j++) cap[j] = vert_base[m - 1] + (uint)j;
				out.add_face(cap);
			}
		}
	}
	else
	{
		// Partial revolve: triangulate the 2D profile polygon once and emit cut-plane caps at 0 and angle_deg.
		if (math::abs(ring_signed_area_2d(pts)) <= EAR_MIN_AREA2) return INVALID_BUILDER_ARGS~;

		List {uint[3]} cap_tris;
		cap_tris.tinit(m);
		triangulate_directed_loop_2d(&cap_tris, pts);
		if (cap_tris.len() == 0) return INVALID_BUILDER_ARGS~;

		uint last_col = (uint)segs;
		foreach (tri : cap_tris)
		{
			uint ia = tri[0];
			uint ib = tri[1];
			uint ic = tri[2];

			out.add_face({ vert_base[ia], vert_base[ib], vert_base[ic] });

			uint a1 = is_pole[ia] ? vert_base[ia] : (vert_base[ia] + last_col);
			uint b1 = is_pole[ib] ? vert_base[ib] : (vert_base[ib] + last_col);
			uint c1 = is_pole[ic] ? vert_base[ic] : (vert_base[ic] + last_col);
			out.add_face({ a1, c1, b1 });
		}
	}

	double vol = out.signed_volume();
	if (math::abs(vol) <= BUILDER_EPS) return INVALID_BUILDER_ARGS~;
	if (vol < 0.0) out.flip_winding();
	out.fill_default_box_uvs(1.0);

	return out;
}

// Resample a closed 3D ring uniformly by arc length to `target_n` points.
fn Vec3d[]? resample_ring_3d(Vec3d[] ring, sz target_n) @local
{
	if (ring.len == target_n)
	{
		double perimeter = 0.0;
		for (sz i = 0; i < ring.len; i++) perimeter += (ring[(i + 1) % ring.len] - ring[i]).length();
		if (perimeter <= BUILDER_EPS) return INVALID_BUILDER_ARGS~;
		Vec3d[] out = alloc::new_array(tmem, Vec3d, ring.len);
		out[..] = ring[..];
		return out;
	}
	return resample_polyline_arclen(ring, target_n, true, BUILDER_EPS);
}

// Rotate `v` by the minimal rotation that maps unit vector `from_dir` onto `to_dir`.
fn Vec3d rotate_between_dirs(Vec3d v, Vec3d from_dir, Vec3d to_dir) @local
{
	Vec3d axis = from_dir.cross(to_dir);
	double sin_a = axis.length();
	double cos_a = math::clamp(from_dir.dot(to_dir), -1.0, 1.0);
	if (sin_a <= 1e-12) return v;
	Vec3d u = axis / sin_a;
	return v * cos_a + u.cross(v) * sin_a + u * (u.dot(v) * (1.0 - cos_a));
}

// Compute the centroid of a 3D ring.
fn Vec3d ring_centroid(Vec3d[] ring) @local
{
	Vec3d c = { 0, 0, 0 };
	foreach (p : ring) c += p;
	return c / (double)ring.len;
}

// Newell normal of a 3D polygon ring.
fn Vec3d ring_newell_normal(Vec3d[] ring) @local
{
	Vec3d n = { 0, 0, 0 };
	sz m = ring.len;
	for (sz i = 0; i < m; i++)
	{
		Vec3d a = ring[i];
		Vec3d b = ring[(i + 1) % m];
		n.x += (a.y - b.y) * (a.z + b.z);
		n.y += (a.z - b.z) * (a.x + b.x);
		n.z += (a.x - b.x) * (a.y + b.y);
	}
	return kmath::vec3d_safe_norm(n);
}

// Align `cur` to `prev` by matching plane orientation along the loft chord and picking the
// cyclic shift minimizing parallel-transported offset distance (prevents twist even on sharp bends).
fn Vec3d[] align_ring_to_prev(Vec3d[] prev, Vec3d[] cur) @local
{
	sz m = prev.len;
	Vec3d c_prev = ring_centroid(prev);
	Vec3d c_cur = ring_centroid(cur);
	Vec3d n_prev = ring_newell_normal(prev);
	Vec3d n_cur = ring_newell_normal(cur);
	Vec3d chord = kmath::vec3d_safe_norm(c_cur - c_prev);

	bool should_reverse = false;
	if (n_prev.length_sq() > 0.5 && n_cur.length_sq() > 0.5)
	{
		double d_prev = chord.dot(n_prev);
		double d_cur = chord.dot(n_cur);
		if (math::abs(d_prev) > 1e-6 && math::abs(d_cur) > 1e-6)
		{
			should_reverse = (d_prev * d_cur) < 0.0;
		}
		else
		{
			should_reverse = n_prev.dot(n_cur) < 0.0;
		}
	}

	Vec3d[] oriented = alloc::new_array(tmem, Vec3d, m);
	for (sz j = 0; j < m; j++)
	{
		oriented[j] = should_reverse ? cur[m - 1 - j] : cur[j];
	}

	sz best_shift = best_seam_shift(prev, oriented);
	Vec3d[] aligned = alloc::new_array(tmem, Vec3d, m);
	for (sz j = 0; j < m; j++)
	{
		aligned[j] = oriented[(j + best_shift) % m];
	}
	return aligned;
}

// Find the cyclic shift of `target` that minimizes parallel-transported offset distance from `source`.
fn sz best_seam_shift(Vec3d[] source, Vec3d[] target) @local
{
	sz m = source.len;
	Vec3d c_src = ring_centroid(source);
	Vec3d c_dst = ring_centroid(target);
	Vec3d n_src = ring_newell_normal(source);
	Vec3d n_dst = ring_newell_normal(target);
	bool can_transport = n_src.length_sq() > 0.5 && n_dst.length_sq() > 0.5;

	Vec3d[] src_offsets = alloc::new_array(tmem, Vec3d, m);
	for (sz j = 0; j < m; j++)
	{
		Vec3d off = source[j] - c_src;
		src_offsets[j] = can_transport ? rotate_between_dirs(off, n_src, n_dst) : off;
	}

	sz best_shift = 0;
	double best_cost = double::max;
	for (sz shift = 0; shift < m; shift++)
	{
		double cost = 0.0;
		for (sz j = 0; j < m; j++)
		{
			Vec3d dst_off = target[(j + shift) % m] - c_dst;
			cost += (src_offsets[j] - dst_off).length_sq();
		}
		if (cost < best_cost)
		{
			best_cost = cost;
			best_shift = shift;
		}
	}
	return best_shift;
}

// Cap a 3D ring as a single n-gon when strictly convex, or ear-clipped triangles otherwise.
// When `forward` is true, outer boundary follows `base .. base + m - 1`; otherwise reversed.
fn void? emit_ring_cap(PolyMesh* out, Vec3d[] ring, uint base, bool forward) @local
{
	sz m = ring.len;
	Vec3d normal = ring_newell_normal(ring);
	if (normal.length_sq() < 0.5) return INVALID_BUILDER_ARGS~;

	// Build an orthonormal 2D basis `(u_axis, v_axis)` in the ring's best-fit plane.
	Vec3d ref = math::abs(normal.y) < 0.9 ? (Vec3d){ 0, 1, 0 } : (Vec3d){ 1, 0, 0 };
	Vec3d u_axis = kmath::vec3d_safe_norm(ref - normal * normal.dot(ref));
	Vec3d v_axis = normal.cross(u_axis);

	Vec3d centroid = ring_centroid(ring);

	Vec2d[] proj = alloc::new_array(tmem, Vec2d, m);
	for (sz i = 0; i < m; i++)
	{
		Vec3d d = ring[i] - centroid;
		proj[i] = { d.dot(u_axis), d.dot(v_axis) };
	}

	double area2 = ring_signed_area_2d(proj);
	if (math::abs(area2) <= EAR_MIN_AREA2) return INVALID_BUILDER_ARGS~;

	// Use a clean single n-gon only when strictly convex (no concave or collinear vertices).
	double sign = area2 > 0.0 ? 1.0 : -1.0;
	bool strictly_convex = true;
	for (sz i = 0; i < m; i++)
	{
		Vec2d a = proj[(i + m - 1) % m];
		Vec2d b = proj[i];
		Vec2d c = proj[(i + 1) % m];
		if ((b - a).cross(c - b) * sign <= EAR_MIN_AREA2)
		{
			strictly_convex = false;
			break;
		}
	}

	if (strictly_convex)
	{
		uint[] loop = alloc::new_array(tmem, uint, m);
		if (forward)
		{
			for (sz i = 0; i < m; i++) loop[i] = base + (uint)i;
		}
		else
		{
			for (sz i = 0; i < m; i++) loop[i] = base + (uint)(m - 1 - i);
		}
		out.add_face(loop);
		return;
	}

	List {uint[3]} cap_tris;
	cap_tris.tinit(m);
	triangulate_directed_loop_2d(&cap_tris, proj);
	if (cap_tris.len() == 0) return INVALID_BUILDER_ARGS~;

	foreach (tri : cap_tris)
	{
		if (forward)
		{
			out.add_face({ base + tri[0], base + tri[1], base + tri[2] });
		}
		else
		{
			out.add_face({ base + tri[0], base + tri[2], base + tri[1] });
		}
	}
}

// Outward cap direction for an end ring `ring` pointing away from its adjacent `neighbor` ring.
fn Vec3d compute_ring_cap_dir(Vec3d[] ring, Vec3d[] neighbor) @local
{
	Vec3d away = kmath::vec3d_safe_norm(ring_centroid(ring) - ring_centroid(neighbor));
	Vec3d n = ring_newell_normal(ring);
	if (n.length_sq() > 0.5)
	{
		double d = n.dot(away);
		if (d > 1e-9) return n;
		if (d < -1e-9) return -n;
	}
	return away;
}

// Cap a 3D ring using `mode` (`FLAT`, 2-ring `DOME`, or tapered `POINT`) along unit `out_dir`.
fn void? emit_ring_cap_mode(
	PolyMesh* out,
	Vec3d[] ring,
	uint base,
	bool forward,
	LoftCapMode mode,
	Vec3d out_dir) @local
{
	if (mode == FLAT)
	{
		emit_ring_cap(out, ring, base, forward)!;
		return;
	}

	if (out_dir.length_sq() < 0.5) return INVALID_BUILDER_ARGS~;
	sz m = ring.len;
	Vec3d c = ring_centroid(ring);

	double sum_r = 0.0;
	double max_out = 0.0;
	foreach (p : ring)
	{
		Vec3d d = p - c;
		double proj = d.dot(out_dir);
		if (proj > max_out) max_out = proj;
		Vec3d perp = d - out_dir * proj;
		sum_r += perp.length();
	}
	double mean_r = sum_r / (double)m;
	if (mean_r <= BUILDER_EPS) return INVALID_BUILDER_ARGS~;

	if (mode == POINT)
	{
		double tip_h = math::max(mean_r * 0.8, max_out + mean_r * 0.5);
		uint apex = out.add_vert(c + out_dir * tip_h);
		for (sz j = 0; j < m; j++)
		{
			uint j0 = base + (uint)j;
			uint j1 = base + (uint)((j + 1) % m);
			if (forward)
			{
				out.add_face({ j0, j1, apex });
			}
			else
			{
				out.add_face({ j1, j0, apex });
			}
		}
		return;
	}

	// DOME: two smoothly tapered rings at latitudes 30 and 60 degrees, closed at a single apex pole.
	const double COS30 = 0.86602540378443864676;
	const double SIN30 = 0.5;
	const double COS60 = 0.5;
	const double SIN60 = 0.86602540378443864676;
	double dome_h = math::max(mean_r, max_out + mean_r * 0.5);

	uint base1 = (uint)out.verts.len();
	foreach (p : ring)
	{
		out.add_vert(c + (p - c) * COS30 + out_dir * (dome_h * SIN30));
	}
	uint base2 = (uint)out.verts.len();
	foreach (p : ring)
	{
		out.add_vert(c + (p - c) * COS60 + out_dir * (dome_h * SIN60));
	}
	uint apex = out.add_vert(c + out_dir * dome_h);

	uint[2] r_bases = { base1, base2 };
	uint prev_base = base;
	foreach (next_base : r_bases)
	{
		for (sz j = 0; j < m; j++)
		{
			uint j0 = (uint)j;
			uint j1 = (uint)((j + 1) % m);
			if (forward)
			{
				out.add_face({ prev_base + j0, prev_base + j1, next_base + j1, next_base + j0 });
			}
			else
			{
				out.add_face({ prev_base + j1, prev_base + j0, next_base + j0, next_base + j1 });
			}
		}
		prev_base = next_base;
	}

	for (sz j = 0; j < m; j++)
	{
		uint j0 = prev_base + (uint)j;
		uint j1 = prev_base + (uint)((j + 1) % m);
		if (forward)
		{
			out.add_face({ j0, j1, apex });
		}
		else
		{
			out.add_face({ j1, j0, apex });
		}
	}
}

// Core loft builder shared by `build_loft`, `build_sweep`, and `build_tube`.
fn PolyMesh? build_loft_core(
	Vec3d[][] rings,
	bool closed_caps,
	bool closed_loop,
	bool align_consecutive,
	bool align_seam,
	LoftCapMode cap_start,
	LoftCapMode cap_end,
	Vec3d explicit_start_dir,
	Vec3d explicit_end_dir,
	Allocator allocator) @local
{
	sz s_count = rings.len;
	sz m = rings[0].len;

	if (align_consecutive)
	{
		for (sz r = 1; r < s_count; r++)
		{
			rings[r] = align_ring_to_prev(rings[r - 1], rings[r]);
		}
	}

	PolyMesh out;
	out.init(allocator);
	defer catch out.free();

	sz band_count = closed_loop ? s_count : (s_count - 1);
	sz extra_verts = 0;
	sz extra_faces = 0;
	if (closed_caps && !closed_loop)
	{
		LoftCapMode[2] caps = { cap_start, cap_end };
		foreach (cm : caps)
		{
			switch (cm)
			{
				case FLAT:  extra_faces += m;
				case POINT: extra_verts += 1; extra_faces += m;
				case DOME:  extra_verts += 2 * m + 1; extra_faces += 3 * m;
			}
		}
	}
	out.verts.reserve(s_count * m + extra_verts);
	out.faces.reserve(band_count * m + extra_faces);
	out.face_verts.reserve(band_count * m * 4 + extra_faces * 4);

	for (sz r = 0; r < s_count; r++)
	{
		foreach (p : rings[r]) out.add_vert(p);
	}

	// Connect consecutive rings with quad bands.
	for (sz r = 0; r + 1 < s_count; r++)
	{
		uint base0 = (uint)(r * m);
		uint base1 = (uint)((r + 1) * m);
		for (sz j = 0; j < m; j++)
		{
			uint j0 = (uint)j;
			uint j1 = (uint)((j + 1) % m);
			out.add_face({ base0 + j0, base0 + j1, base1 + j1, base1 + j0 });
		}
	}

	if (closed_loop)
	{
		sz seam_shift = align_seam ? best_seam_shift(rings[s_count - 1], rings[0]) : 0;
		uint base_last = (uint)((s_count - 1) * m);
		for (sz j = 0; j < m; j++)
		{
			uint j0 = (uint)j;
			uint j1 = (uint)((j + 1) % m);
			uint k0 = (uint)((j + seam_shift) % m);
			uint k1 = (uint)(((j + 1) % m + seam_shift) % m);
			out.add_face({ base_last + j0, base_last + j1, k1, k0 });
		}
	}
	else if (closed_caps)
	{
		Vec3d start_dir = explicit_start_dir.length_sq() > 0.5
			? explicit_start_dir
			: compute_ring_cap_dir(rings[0], rings[1]);
		Vec3d end_dir = explicit_end_dir.length_sq() > 0.5
			? explicit_end_dir
			: compute_ring_cap_dir(rings[s_count - 1], rings[s_count - 2]);
		emit_ring_cap_mode(&out, rings[0], 0, false, cap_start, start_dir)!;
		emit_ring_cap_mode(&out, rings[s_count - 1], (uint)((s_count - 1) * m), true, cap_end, end_dir)!;
	}

	if (closed_caps || closed_loop)
	{
		double vol = out.signed_volume();
		if (math::abs(vol) <= BUILDER_EPS) return INVALID_BUILDER_ARGS~;
		if (vol < 0.0) out.flip_winding();
	}
	else
	{
		// Open tube: orient side normals outward relative to ring centroids.
		double outward_dot = 0.0;
		for (sz r = 0; r + 1 < s_count; r++)
		{
			Vec3d center = { 0, 0, 0 };
			foreach (p : rings[r]) center += p;
			foreach (p : rings[r + 1]) center += p;
			center /= (double)(2 * m);

			sz face_base = r * m;
			for (sz j = 0; j < m; j++)
			{
				uint[] loop = out.face_indices(face_base + j);
				Vec3d fc = (out.verts[(sz)loop[0]] + out.verts[(sz)loop[1]] + out.verts[(sz)loop[2]] + out.verts[(sz)loop[3]]) * 0.25;
				outward_dot += (fc - center).dot(out.face_normal(face_base + j));
			}
		}
		if (outward_dot < 0.0) out.flip_winding();
	}

	out.fill_default_box_uvs(1.0);
	return out;
}

<*
 Loft a solid through two or more ordered 3D closed cross-section rings.

 Rings with different point counts are resampled uniformly by arc length to the maximum ring size
 (`<= 256`). When `align` is true (default), consecutive rings are cyclic-shifted to minimize
 twist; setting `align = false` with equal-count rings preserves exact index-to-index quad
 correspondence for sculpted symmetric cages.

 @param [in] sections : "Ordered 3D cross-section rings (`sections.len >= 2`, or `>= 3` when `closed_loop`)"
 @param closed_caps : "Cap the first and last rings when `closed_loop` is false"
 @param closed_loop : "Stitch the last ring back to the first to form a genus-1 loop"
 @param [&inout] allocator : "Allocator for the returned mesh"
 @param align : "True to auto-align consecutive ring orientation/cyclic shift; false keeps exact index correspondence when ring sizes match"
 @param cap_start : "Endcap style for the first ring when `closed_caps && !closed_loop`"
 @param cap_end : "Endcap style for the last ring when `closed_caps && !closed_loop`"

 @return "Owned lofted mesh (watertight when `closed_caps || closed_loop`)"
 @return? INVALID_BUILDER_ARGS
*>
fn PolyMesh? build_loft(
	Vec3d[][] sections,
	bool closed_caps = true,
	bool closed_loop = false,
	Allocator allocator = mem,
	bool align = true,
	LoftCapMode cap_start = FLAT,
	LoftCapMode cap_end = FLAT) => @pool()
{
	if (sections.len < 2 || (closed_loop && sections.len < 3))
	{
		return INVALID_BUILDER_ARGS~;
	}

	Vec3d[][] cleaned = alloc::new_array(tmem, Vec3d[], sections.len);
	sz target_m = 0;
	bool all_equal = true;
	foreach (i, sec : sections)
	{
		Vec3d[] ring = clean_closed_ring_3d(sec)!;
		if (ring.len > (sz)MAX_BUILDER_SEGS) return INVALID_BUILDER_ARGS~;
		if (i > 0 && ring.len != cleaned[0].len) all_equal = false;
		if (ring.len > target_m) target_m = ring.len;
		cleaned[i] = ring;
	}

	Vec3d[][] resampled = alloc::new_array(tmem, Vec3d[], sections.len);
	foreach (i, ring : cleaned)
	{
		resampled[i] = resample_ring_3d(ring, target_m)!;
	}

	bool do_align = align || !all_equal;
	return build_loft_core(
		resampled,
		closed_caps,
		closed_loop,
		do_align,
		do_align,
		cap_start,
		cap_end,
		{ 0, 0, 0 },
		{ 0, 0, 0 },
		allocator);
}

<*
 Loft a solid through 2D cross-section profiles placed at specified coordinates along `axis`.

 @param [in] heights : "Coordinates along `axis` matching `profiles.len` (`>= 2`)"
 @param [in] profiles : "2D closed cross-section rings (each `>= 3` points)"
 @param axis : "Lofting axis (`Y`: XZ plane, `Z`: XY plane, `X`: ZY plane)"
 @param closed_caps : "Cap the first and last profiles"
 @param [&inout] allocator : "Allocator for the returned mesh"
 @param align : "True to auto-align consecutive ring orientation/cyclic shift; false keeps exact index correspondence when ring sizes match"
 @param cap_start : "Endcap style for the first profile when `closed_caps` is true"
 @param cap_end : "Endcap style for the last profile when `closed_caps` is true"

 @return "Owned lofted mesh"
 @return? INVALID_BUILDER_ARGS
*>
fn PolyMesh? build_loft_2d(
	double[] heights,
	Vec2d[][] profiles,
	Axis axis = Y,
	bool closed_caps = true,
	Allocator allocator = mem,
	bool align = true,
	LoftCapMode cap_start = FLAT,
	LoftCapMode cap_end = FLAT) => @pool()
{
	if (heights.len < 2 || heights.len != profiles.len)
	{
		return INVALID_BUILDER_ARGS~;
	}

	Vec3d[][] sections = alloc::new_array(tmem, Vec3d[], profiles.len);
	foreach (i, prof : profiles)
	{
		double h = heights[i];
		if (!math::is_finite(h) || prof.len < 3) return INVALID_BUILDER_ARGS~;

		Vec3d[] ring = alloc::new_array(tmem, Vec3d, prof.len);
		foreach (k, p : prof)
		{
			if (!is_finite_vec2d(p)) return INVALID_BUILDER_ARGS~;
			ring[k] = lift2d(p, h, axis);
		}
		sections[i] = ring;
	}

	return build_loft(sections, closed_caps, false, allocator, align, cap_start, cap_end);
}

struct PathFrames @private
{
	double[] arc_s;
	double total_len;
	Vec3d[] tangents;
	Vec3d[] primary;
	double holonomy;
}

// Compute cumulative arc length, averaged unit tangents, minimal-twist Bishop parallel-transport
// primary normals seeded from `+Y` (falling back to `vert_fallback` when near vertical), and closed holonomy.
fn PathFrames? build_path_frames(Vec3d[] pts, bool closed, Vec3d vert_fallback) @private
{
	sz n = pts.len;
	double[] arc_s = alloc::new_array(tmem, double, n);
	arc_s[0] = 0.0;
	for (sz i = 1; i < n; i++)
	{
		arc_s[i] = arc_s[i - 1] + (pts[i] - pts[i - 1]).length();
	}
	double total_len = closed
		? (arc_s[n - 1] + (pts[0] - pts[n - 1]).length())
		: arc_s[n - 1];
	if (total_len <= BUILDER_EPS) return INVALID_BUILDER_ARGS~;

	Vec3d[] tangents = alloc::new_array(tmem, Vec3d, n);
	for (sz i = 0; i < n; i++)
	{
		if (!closed && i == 0)
		{
			tangents[i] = kmath::vec3d_safe_norm(pts[1] - pts[0]);
		}
		else if (!closed && i == n - 1)
		{
			tangents[i] = kmath::vec3d_safe_norm(pts[n - 1] - pts[n - 2]);
		}
		else
		{
			Vec3d d0 = kmath::vec3d_safe_norm(pts[i] - pts[(i + n - 1) % n]);
			Vec3d d1 = kmath::vec3d_safe_norm(pts[(i + 1) % n] - pts[i]);
			Vec3d avg = kmath::vec3d_safe_norm(d0 + d1);
			tangents[i] = avg.length_sq() > 0.5 ? avg : d1;
		}
		if (tangents[i].length_sq() < 0.5) return INVALID_BUILDER_ARGS~;
	}

	Vec3d[] primary = alloc::new_array(tmem, Vec3d, n);
	Vec3d ref = math::abs(tangents[0].y) < 0.9 ? (Vec3d){ 0, 1, 0 } : vert_fallback;
	primary[0] = kmath::vec3d_safe_norm(ref - tangents[0] * tangents[0].dot(ref));
	for (sz i = 1; i < n; i++)
	{
		primary[i] = kmath::transport_normal(primary[i - 1], tangents[i - 1], tangents[i]);
	}

	double holonomy = 0.0;
	if (closed)
	{
		Vec3d p_back = kmath::transport_normal(primary[n - 1], tangents[n - 1], tangents[0]);
		double cos_d = math::clamp(p_back.dot(primary[0]), -1.0, 1.0);
		double sin_d = (p_back.cross(primary[0])).dot(tangents[0]);
		holonomy = math::atan2(sin_d, cos_d);
	}

	return {
		.arc_s = arc_s,
		.total_len = total_len,
		.tangents = tangents,
		.primary = primary,
		.holonomy = holonomy,
	};
}

<*
 Sweep a closed 2D cross-section along a 3D path using minimal-twist Bishop parallel-transport frames.

 Linearly interpolates cross-section scale from `1.0` to `scale_end` and smoothly applies
 `twist_deg` along path arc length. Caps both ends when open, or aligns holonomy and stitches
 cleanly when `closed` is true (`genus == 1`).

 @param [in] profile : "Closed 2D cross-section polygon (`profile.len >= 3`)"
 @param [in] path : "3D sweep path (`path.len >= 2`, or `>= 3` when `closed`)"
 @param scale_end : "Uniform cross-section scale at the path end (`> 0`)"
 @param twist_deg : "Total roll rotation in degrees applied smoothly along arc length"
 @param closed : "True to close the path into a smooth genus-1 loop"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned watertight swept solid with outward CCW winding"
 @return? INVALID_BUILDER_ARGS
*>
fn PolyMesh? build_sweep(
	Vec2d[] profile,
	Vec3d[] path,
	double scale_end = 1.0,
	double twist_deg = 0.0,
	bool closed = false,
	Allocator allocator = mem) => @pool()
{
	if (!math::is_finite(scale_end) || scale_end <= 0.0 || !math::is_finite(twist_deg))
	{
		return INVALID_BUILDER_ARGS~;
	}

	Vec2d[] clean_prof = clean_closed_ring_2d(profile, false)!;
	double prof_area2 = ring_signed_area_2d(clean_prof);
	if (math::abs(prof_area2) <= EAR_MIN_AREA2) return INVALID_BUILDER_ARGS~;
	if (prof_area2 < 0.0) reverse_vec2d(clean_prof);
	if (clean_prof.len > (sz)MAX_BUILDER_SEGS) return INVALID_BUILDER_ARGS~;

	if (path.len < 2) return INVALID_BUILDER_ARGS~;
	foreach (p : path)
	{
		if (!kmath::is_finite_vec3d(p)) return INVALID_BUILDER_ARGS~;
	}

	Vec3d[] pts = alloc::new_array(tmem, Vec3d, path.len);
	sz p_count = 0;
	foreach (p : path)
	{
		if (p_count > 0 && (p - pts[p_count - 1]).length_sq() <= 1e-24) continue;
		pts[p_count++] = p;
	}
	if (closed && p_count > 2 && (pts[p_count - 1] - pts[0]).length_sq() <= 1e-20)
	{
		p_count--;
	}
	if (p_count < 2 || (closed && p_count < 3)) return INVALID_BUILDER_ARGS~;
	pts = pts[:p_count];

	PathFrames pf = build_path_frames(pts, closed, { 1, 0, 0 })!;
	double twist_rad = kmath::deg_to_rad(twist_deg);
	sz m = clean_prof.len;
	Vec3d[][] rings = alloc::new_array(tmem, Vec3d[], p_count);

	for (sz i = 0; i < p_count; i++)
	{
		double t = pf.arc_s[i] / pf.total_len;
		double sc = 1.0 + (scale_end - 1.0) * t;
		double rot = twist_rad * t + pf.holonomy * t;
		double cr = math::cos(rot);
		double sr = math::sin(rot);

		Vec3d n_dir = pf.primary[i];
		Vec3d b_dir = pf.tangents[i].cross(n_dir);
		Vec3d u_dir = n_dir * cr + b_dir * sr;
		Vec3d v_dir = b_dir * cr - n_dir * sr;

		Vec3d[] ring = alloc::new_array(tmem, Vec3d, m);
		for (sz k = 0; k < m; k++)
		{
			Vec2d p2 = clean_prof[k] * sc;
			ring[k] = pts[i] + u_dir * p2.x + v_dir * p2.y;
		}
		rings[i] = ring;
	}

	return build_loft_core(rings, !closed, closed, false, true, FLAT, FLAT, { 0, 0, 0 }, { 0, 0, 0 }, allocator);
}

<*
 Build a variable-section 3D tubular solid along ordered `stations` with twist-free
 parallel-transport frames seeded from world `+Y` (falling back to `+Z` when near vertical)
 so left/right limbs and curved appendages stay mirror-symmetric across `X = 0`.

 When `profile` is empty, generates a regular `segs`-sided ring (`3..64`) aligned with the
 local frame axes (`segs = 4/6/8` get clean axis-aligned flat planes and X-mirror symmetry).
 Otherwise scales `profile` by `(rx, rz)` at each station.

 @param [in] stations : "Ordered 3D cross-section stations (`stations.len >= 2`, or `>= 3` when `closed_loop`)"
 @param segs : "Regular cross-section segment count (`3..64`) used when `profile` is empty"
 @param [in] profile : "Optional custom closed 2D cross-section polygon `[(px, pz), ...]`"
 @param closed_caps : "Cap the start and end rings when `closed_loop` is false"
 @param closed_loop : "Stitch the last station smoothly back to the first (`genus == 1`)"
 @param cap_start : "Start endcap style (`FLAT`, `DOME`, or `POINT`)"
 @param cap_end : "End endcap style (`FLAT`, `DOME`, or `POINT`)"
 @param twist_deg : "Cumulative roll rotation in degrees applied smoothly along path arc length"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned tubular solid with outward CCW winding (watertight when `closed_caps || closed_loop`)"
 @return? INVALID_BUILDER_ARGS
*>
fn PolyMesh? build_tube(
	TubeStation[] stations,
	int segs = 8,
	Vec2d[] profile = {},
	bool closed_caps = true,
	bool closed_loop = false,
	LoftCapMode cap_start = FLAT,
	LoftCapMode cap_end = FLAT,
	double twist_deg = 0.0,
	Allocator allocator = mem) => @pool()
{
	if (!math::is_finite(twist_deg) || stations.len < 2)
	{
		return INVALID_BUILDER_ARGS~;
	}

	foreach (st : stations)
	{
		if (!kmath::is_finite_vec3d(st.pos)
			|| !math::is_finite(st.rx) || st.rx <= BUILDER_EPS
			|| !math::is_finite(st.rz) || st.rz <= BUILDER_EPS
			|| !math::is_finite(st.roll_deg))
		{
			return INVALID_BUILDER_ARGS~;
		}
	}

	Vec2d[] clean_prof;
	if (profile.len > 0)
	{
		clean_prof = clean_closed_ring_2d(profile, false)!;
		double area2 = ring_signed_area_2d(clean_prof);
		if (math::abs(area2) <= EAR_MIN_AREA2 || clean_prof.len > (sz)MAX_BUILDER_SEGS)
		{
			return INVALID_BUILDER_ARGS~;
		}
		if (area2 < 0.0) reverse_vec2d(clean_prof);
	}
	else
	{
		if (segs < 3 || segs > MAX_TUBE_SEGS) return INVALID_BUILDER_ARGS~;
		clean_prof = alloc::new_array(tmem, Vec2d, (sz)segs);
		// Even segs shift by pi/segs for axis-aligned flats (4=box, 6=hex, 8=oct); odd segs start at +pi/2 for X-symmetry.
		double theta0 = (segs % 2 == 0) ? (math::PI / (double)segs) : math::HALF_PI;
		double step = (2.0 * math::PI) / (double)segs;
		for (int k = 0; k < segs; k++)
		{
			double theta = theta0 + step * (double)k;
			clean_prof[k] = { math::cos(theta), math::sin(theta) };
		}
	}

	// Collapse consecutive coincident station positions (and closing duplicate for closed loops).
	TubeStation[] sts = alloc::new_array(tmem, TubeStation, stations.len);
	sz s_count = 0;
	foreach (st : stations)
	{
		if (s_count > 0 && (st.pos - sts[s_count - 1].pos).length_sq() <= 1e-24) continue;
		sts[s_count++] = st;
	}
	if (closed_loop && s_count > 2 && (sts[s_count - 1].pos - sts[0].pos).length_sq() <= 1e-20)
	{
		s_count--;
	}
	if (s_count < 2 || (closed_loop && s_count < 3)) return INVALID_BUILDER_ARGS~;
	sts = sts[:s_count];

	Vec3d[] pts = alloc::new_array(tmem, Vec3d, s_count);
	for (sz i = 0; i < s_count; i++) pts[i] = sts[i].pos;

	// Seed fallback along `+Z` when near vertical so limbs stay X-mirror symmetric.
	PathFrames pf = build_path_frames(pts, closed_loop, { 0, 0, 1 })!;
	double twist_rad = kmath::deg_to_rad(twist_deg);
	sz m = clean_prof.len;
	Vec3d[][] rings = alloc::new_array(tmem, Vec3d[], s_count);

	for (sz i = 0; i < s_count; i++)
	{
		TubeStation st = sts[i];
		double t = pf.arc_s[i] / pf.total_len;
		double rot = twist_rad * t + pf.holonomy * t + kmath::deg_to_rad(st.roll_deg);
		double cr = math::cos(rot);
		double sr = math::sin(rot);

		Vec3d v_dir = pf.primary[i];
		Vec3d u_dir = v_dir.cross(pf.tangents[i]);
		Vec3d u = u_dir * cr + v_dir * sr;
		Vec3d v = v_dir * cr - u_dir * sr;

		Vec3d[] ring = alloc::new_array(tmem, Vec3d, m);
		for (sz k = 0; k < m; k++)
		{
			ring[k] = st.pos + u * (clean_prof[k].x * st.rx) + v * (clean_prof[k].y * st.rz);
		}
		rings[i] = ring;
	}

	return build_loft_core(
		rings,
		closed_caps,
		closed_loop,
		false,
		true,
		cap_start,
		cap_end,
		-pf.tangents[0],
		pf.tangents[s_count - 1],
		allocator);
}
