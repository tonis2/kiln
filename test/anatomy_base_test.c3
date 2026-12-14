module kiln_anatomy_base_test_helpers;

import std::collections::list;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

fn uint uf_find_vert(uint[] parent, uint x) @local
{
	uint root = x;
	while (parent[root] != root) root = parent[root];
	while (parent[x] != root)
	{
		uint nxt = parent[x];
		parent[x] = root;
		x = nxt;
	}
	return root;
}

fn sz count_connected_shells(PolyMesh* m) => @pool()
{
	sz nv = m.verts.len();
	if (nv == 0 || m.faces.len() == 0) return 0;

	uint[] parent = alloc::new_array(tmem, uint, nv);
	bool[] used = alloc::new_array(tmem, bool, nv);
	for (sz i = 0; i < nv; i++) parent[i] = (uint)i;

	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		uint[] loop = m.face_indices(fi);
		if (loop.len < 3) continue;
		uint r0 = uf_find_vert(parent, loop[0]);
		used[loop[0]] = true;
		for (sz k = 1; k < loop.len; k++)
		{
			used[loop[k]] = true;
			uint rk = uf_find_vert(parent, loop[k]);
			if (rk != r0) parent[rk] = r0;
		}
	}

	sz shells = 0;
	for (sz i = 0; i < nv; i++)
	{
		if (used[i] && uf_find_vert(parent, (uint)i) == (uint)i) shells++;
	}
	return shells;
}

fn sz count_tagged_faces(PolyMesh* m, String pattern) => @pool()
{
	FaceSelector sel = mesh::make_tag_selector(pattern)!!;
	List {sz} hits = mesh::select_faces(m, sel, tmem);
	return hits.len();
}

fn void assert_all_quads_and_manifold(PolyMesh* m, sz expected_shells, String label)
{
	MeshInvariants inv = mesh::check_invariants(m);
	assert(inv.ok, "%s failed check_invariants (bnd=%d, non_man=%d, wind=%d, nan=%d, deg=%d, vol=%.6g)",
		label, inv.boundary_edges, inv.non_manifold_edges, inv.consistent_winding ? 1 : 0,
		inv.nan_verts, inv.degenerate_faces, inv.volume);
	test::eq(inv.watertight, true);
	test::eq(inv.non_manifold_edges, (sz)0);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.nan_verts, (sz)0);
	test::eq(inv.degenerate_faces, (sz)0);
	test::gt(inv.volume, 0.0);

	foreach (f : m.faces) test::eq(f.count, (sz)4);
	test::eq(count_connected_shells(m), expected_shells);
}

fn void assert_x_symmetric(PolyMesh* m, String label, double tol = 1e-8)
{
	double tol_sq = tol * tol;
	sz n = m.verts.len();
	for (sz i = 0; i < n; i++)
	{
		Vec3d v = m.verts[i];
		Vec3d mirror_v = { -v.x, v.y, v.z };
		bool found = false;
		for (sz j = 0; j < n; j++)
		{
			if ((m.verts[j] - mirror_v).length_sq() <= tol_sq)
			{
				found = true;
				break;
			}
		}
		assert(found, "%s vertex %d (%.6f, %.6f, %.6f) lacks X-symmetric partner", label, i, v.x, v.y, v.z);
	}
}

fn double torso_width_in_y_band(PolyMesh* m, String region_pattern, double y_lo, double y_hi) => @pool()
{
	FaceSelector sel = mesh::make_tag_selector(region_pattern)!!;
	List {sz} faces = mesh::select_faces(m, sel, tmem);
	double min_x = 1e9;
	double max_x = -1e9;
	sz hits = 0;
	foreach (fi : faces)
	{
		uint[] loop = m.face_indices(fi);
		foreach (vi : loop)
		{
			Vec3d v = m.verts[vi];
			if (v.y >= y_lo && v.y <= y_hi)
			{
				if (v.x < min_x) min_x = v.x;
				if (v.x > max_x) max_x = v.x;
				hits++;
			}
		}
	}
	assert(hits > 0, "No vertices in region '%s' for Y band [%.3f, %.3f]", region_pattern, y_lo, y_hi);
	return max_x - min_x;
}

fn Vec3d region_centroid_half_x(PolyMesh* m, String region_pattern, bool positive_x_only) => @pool()
{
	FaceSelector sel = mesh::make_tag_selector(region_pattern)!!;
	List {sz} faces = mesh::select_faces(m, sel, tmem);
	bool[] seen = alloc::new_array(tmem, bool, m.verts.len());
	Vec3d sum = { 0.0, 0.0, 0.0 };
	sz count = 0;
	foreach (fi : faces)
	{
		foreach (vi : m.face_indices(fi))
		{
			if (seen[vi]) continue;
			seen[vi] = true;
			Vec3d v = m.verts[vi];
			if (positive_x_only && v.x <= 0.0) continue;
			sum += v;
			count++;
		}
	}
	assert(count > 0, "No vertices in region '%s'", region_pattern);
	return sum / (double)count;
}

fn double right_region_min_x_in_y_band(PolyMesh* m, String region_pattern, double y_lo, double y_hi) => @pool()
{
	FaceSelector sel = mesh::make_tag_selector(region_pattern)!!;
	List {sz} faces = mesh::select_faces(m, sel, tmem);
	double min_x = 1e9;
	sz hits = 0;
	foreach (fi : faces)
	{
		foreach (vi : m.face_indices(fi))
		{
			Vec3d v = m.verts[vi];
			if (v.x > 0.0 && v.y >= y_lo && v.y <= y_hi)
			{
				if (v.x < min_x) min_x = v.x;
				hits++;
			}
		}
	}
	assert(hits > 0, "No right-side vertices in '%s' band [%.3f, %.3f]", region_pattern, y_lo, y_hi);
	return min_x;
}

fn double right_region_x_span(PolyMesh* m, String region_pattern) => @pool()
{
	FaceSelector sel = mesh::make_tag_selector(region_pattern)!!;
	List {sz} faces = mesh::select_faces(m, sel, tmem);
	double min_x = 1e9;
	double max_x = -1e9;
	sz hits = 0;
	foreach (fi : faces)
	{
		foreach (vi : m.face_indices(fi))
		{
			Vec3d v = m.verts[vi];
			if (v.x > 0.0)
			{
				if (v.x < min_x) min_x = v.x;
				if (v.x > max_x) max_x = v.x;
				hits++;
			}
		}
	}
	assert(hits > 0, "No positive-X vertices in '%s'", region_pattern);
	return max_x - min_x;
}

fn double torso_mid_z_in_y_band(PolyMesh* m, String region_pattern, double y_lo, double y_hi) => @pool()
{
	FaceSelector sel = mesh::make_tag_selector(region_pattern)!!;
	List {sz} faces = mesh::select_faces(m, sel, tmem);
	double min_z = 1e9;
	double max_z = -1e9;
	sz hits = 0;
	foreach (fi : faces)
	{
		uint[] loop = m.face_indices(fi);
		foreach (vi : loop)
		{
			Vec3d v = m.verts[vi];
			if (v.y >= y_lo && v.y <= y_hi)
			{
				if (v.z < min_z) min_z = v.z;
				if (v.z > max_z) max_z = v.z;
				hits++;
			}
		}
	}
	assert(hits > 0, "No vertices in region '%s' for Z midpoint in Y band [%.3f, %.3f]", region_pattern, y_lo, y_hi);
	return 0.5 * (min_z + max_z);
}

fn double limb_radius_in_band(PolyMesh* m, String region_pattern, bool along_x, double lo, double hi) => @pool()
{
	FaceSelector sel = mesh::make_tag_selector(region_pattern)!!;
	List {sz} faces = mesh::select_faces(m, sel, tmem);
	bool[] seen = alloc::new_array(tmem, bool, m.verts.len());
	List {Vec3d} pts;
	pts.tinit(64);
	foreach (fi : faces)
	{
		uint[] loop = m.face_indices(fi);
		foreach (vi : loop)
		{
			if (seen[vi]) continue;
			seen[vi] = true;
			Vec3d v = m.verts[vi];
			if (!along_x && v.x <= 0.0) continue;
			double coord = along_x ? v.x : v.y;
			if (coord >= lo && coord <= hi) pts.push(v);
		}
	}
	assert(pts.len() >= 4, "Too few limb vertices (%d) in '%s' band [%.3f, %.3f]", pts.len(), region_pattern, lo, hi);

	double c1 = 0.0;
	double c2 = 0.0;
	foreach (v : pts)
	{
		c1 += along_x ? v.y : v.x;
		c2 += v.z;
	}
	c1 /= (double)pts.len();
	c2 /= (double)pts.len();

	double r_sum = 0.0;
	foreach (v : pts)
	{
		double d1 = (along_x ? v.y : v.x) - c1;
		double d2 = v.z - c2;
		r_sum += math::sqrt(d1 * d1 + d2 * d2);
	}
	return r_sum / (double)pts.len();
}

fn double point_triangle_dist_sq(Vec3d p, Vec3d a, Vec3d b, Vec3d c) @local
{
	Vec3d ab = b - a;
	Vec3d ac = c - a;
	Vec3d ap = p - a;
	double d1 = ab.dot(ap);
	double d2 = ac.dot(ap);
	if (d1 <= 0.0 && d2 <= 0.0) return (p - a).length_sq();

	Vec3d bp = p - b;
	double d3 = ab.dot(bp);
	double d4 = ac.dot(bp);
	if (d3 >= 0.0 && d4 <= d3) return (p - b).length_sq();

	double vc = d1 * d4 - d3 * d2;
	if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0)
	{
		double v = d1 / (d1 - d3);
		return (p - (a + ab * v)).length_sq();
	}

	Vec3d cp = p - c;
	double d5 = ab.dot(cp);
	double d6 = ac.dot(cp);
	if (d6 >= 0.0 && d5 <= d6) return (p - c).length_sq();

	double vb = d5 * d2 - d1 * d6;
	if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0)
	{
		double w = d2 / (d2 - d6);
		return (p - (a + ac * w)).length_sq();
	}

	double va = d3 * d6 - d5 * d4;
	if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0)
	{
		double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
		return (p - (b + (c - b) * w)).length_sq();
	}

	double denom = 1.0 / (va + vb + vc);
	double v = vb * denom;
	double w = vc * denom;
	return (p - (a + ab * v + ac * w)).length_sq();
}

fn double measure_iris_angular_deg(PolyMesh* m) => @pool()
{
	FaceSelector eye_sel = mesh::make_tag_selector("eye_sclera|eye_iris|eye_pupil")!!;
	List {sz} eye_faces = mesh::select_faces(m, eye_sel, tmem);
	Vec3d bmin = { 1e9, 1e9, 1e9 };
	Vec3d bmax = { -1e9, -1e9, -1e9 };
	foreach (fi : eye_faces)
	{
		foreach (vi : m.face_indices(fi))
		{
			Vec3d v = m.verts[vi];
			if (v.x <= 0.0) continue;
			if (v.x < bmin.x) bmin.x = v.x;
			if (v.y < bmin.y) bmin.y = v.y;
			if (v.z < bmin.z) bmin.z = v.z;
			if (v.x > bmax.x) bmax.x = v.x;
			if (v.y > bmax.y) bmax.y = v.y;
			if (v.z > bmax.z) bmax.z = v.z;
		}
	}
	Vec3d center = (bmin + bmax) * 0.5;

	FaceSelector iris_sel = mesh::make_tag_selector("eye_iris")!!;
	List {sz} iris_faces = mesh::select_faces(m, iris_sel, tmem);
	double max_ang = 0.0;
	foreach (fi : iris_faces)
	{
		foreach (vi : m.face_indices(fi))
		{
			Vec3d v = m.verts[vi];
			if (v.x <= 0.0) continue;
			Vec3d d = (v - center).normalize();
			double ang = kmath::rad_to_deg(math::acos(math::clamp(d.z, -1.0, 1.0)));
			if (ang > max_ang) max_ang = ang;
		}
	}
	return max_ang;
}

fn void assert_zero_eyeball_poke_through(PolyMesh* m, String label) => @pool()
{
	FaceSelector eye_sel = mesh::make_tag_selector("eye_sclera|eye_iris|eye_pupil")!!;
	List {sz} eye_faces = mesh::select_faces(m, eye_sel, tmem);
	assert(eye_faces.len() > 0, "%s missing eyeball faces", label);

	Vec3d bmin = { 1e9, 1e9, 1e9 };
	Vec3d bmax = { -1e9, -1e9, -1e9 };
	foreach (fi : eye_faces)
	{
		foreach (vi : m.face_indices(fi))
		{
			Vec3d v = m.verts[vi];
			if (v.x <= 0.0) continue;
			if (v.x < bmin.x) bmin.x = v.x;
			if (v.y < bmin.y) bmin.y = v.y;
			if (v.z < bmin.z) bmin.z = v.z;
			if (v.x > bmax.x) bmax.x = v.x;
			if (v.y > bmax.y) bmax.y = v.y;
			if (v.z > bmax.z) bmax.z = v.z;
		}
	}
	Vec3d eye_c = (bmin + bmax) * 0.5;
	double r_ball = 0.0;
	double r_min = 1e9;
	foreach (fi : eye_faces)
	{
		foreach (vi : m.face_indices(fi))
		{
			Vec3d v = m.verts[vi];
			if (v.x <= 0.0) continue;
			double d = (v - eye_c).length();
			if (d > r_ball) r_ball = d;
			if (d < r_min) r_min = d;
		}
	}
	assert(r_ball > 0.001 && r_min >= r_ball * 0.94, "%s right eyeball is not spherical (r_min=%.5f, r_max=%.5f)", label, r_min, r_ball);

	FaceSelector skin_sel = mesh::make_tag_selector("face|brows|nose|lips|scalp|ears|neck")!!;
	List {sz} skin_faces = mesh::select_faces(m, skin_sel, tmem);
	double min_skin_dist = 1e9;
	foreach (fi : skin_faces)
	{
		uint[] loop = m.face_indices(fi);
		Vec3d v0 = m.verts[loop[0]];
		Vec3d v1 = m.verts[loop[1]];
		Vec3d v2 = m.verts[loop[2]];
		Vec3d v3 = m.verts[loop[3]];
		if (v0.x < 0.0 && v1.x < 0.0 && v2.x < 0.0 && v3.x < 0.0) continue;
		double d0 = math::sqrt(point_triangle_dist_sq(eye_c, v0, v1, v2));
		double d1 = math::sqrt(point_triangle_dist_sq(eye_c, v0, v2, v3));
		if (d0 < min_skin_dist) min_skin_dist = d0;
		if (d1 < min_skin_dist) min_skin_dist = d1;
	}
	assert(min_skin_dist > r_ball,
		"%s eyeball pokes through outer skin (min_skin_dist=%.6f <= r_ball=%.6f)",
		label, min_skin_dist, r_ball);

	FaceSelector lid_sel = mesh::make_tag_selector("eyelids")!!;
	List {sz} lid_faces = mesh::select_faces(m, lid_sel, tmem);
	double min_lid_dist = 1e9;
	foreach (fi : lid_faces)
	{
		uint[] loop = m.face_indices(fi);
		Vec3d v0 = m.verts[loop[0]];
		Vec3d v1 = m.verts[loop[1]];
		Vec3d v2 = m.verts[loop[2]];
		Vec3d v3 = m.verts[loop[3]];
		if (v0.x < 0.0 && v1.x < 0.0 && v2.x < 0.0 && v3.x < 0.0) continue;
		double d0 = math::sqrt(point_triangle_dist_sq(eye_c, v0, v1, v2));
		double d1 = math::sqrt(point_triangle_dist_sq(eye_c, v0, v2, v3));
		if (d0 < min_lid_dist) min_lid_dist = d0;
		if (d1 < min_lid_dist) min_lid_dist = d1;
	}
	assert(min_lid_dist > r_ball,
		"%s eyeball clips eyelid pocket (min_lid_dist=%.6f <= r_ball=%.6f)",
		label, min_lid_dist, r_ball);
}

fn double right_region_max_x_in_y_band(PolyMesh* m, String region_pattern, double y_lo, double y_hi) => @pool()
{
	FaceSelector sel = mesh::make_tag_selector(region_pattern)!!;
	List {sz} faces = mesh::select_faces(m, sel, tmem);
	double max_x = -1e9;
	sz hits = 0;
	foreach (fi : faces)
	{
		foreach (vi : m.face_indices(fi))
		{
			Vec3d v = m.verts[vi];
			if (v.x > 0.0 && v.y >= y_lo && v.y <= y_hi)
			{
				if (v.x > max_x) max_x = v.x;
				hits++;
			}
		}
	}
	assert(hits > 0, "No right-side vertices in '%s' band [%.3f, %.3f]", region_pattern, y_lo, y_hi);
	return max_x;
}

fn double region_y_span_near_x(PolyMesh* m, String region_pattern, double x_target, double x_half_w) => @pool()
{
	FaceSelector sel = mesh::make_tag_selector(region_pattern)!!;
	List {sz} faces = mesh::select_faces(m, sel, tmem);
	double min_y = 1e9;
	double max_y = -1e9;
	sz hits = 0;
	foreach (fi : faces)
	{
		foreach (vi : m.face_indices(fi))
		{
			Vec3d v = m.verts[vi];
			if (v.x > 0.0 && math::abs(v.x - x_target) <= x_half_w)
			{
				if (v.y < min_y) min_y = v.y;
				if (v.y > max_y) max_y = v.y;
				hits++;
			}
		}
	}
	assert(hits > 0, "No vertices in '%s' near x=%.3f", region_pattern, x_target);
	return max_y - min_y;
}

fn void measure_ring_smoothness(
	PolyMesh* m,
	String region_pattern,
	bool along_x,
	double target_coord,
	double* out_roundness,
	double* out_max_gap_deg) => @pool()
{
	FaceSelector sel = mesh::make_tag_selector(region_pattern)!!;
	List {sz} faces = mesh::select_faces(m, sel, tmem);
	bool[] seen = alloc::new_array(tmem, bool, m.verts.len());
	List {Vec3d} all_pts;
	all_pts.tinit(128);
	double c_seed = 0.0;
	double best_d = 1e9;
	foreach (fi : faces)
	{
		foreach (vi : m.face_indices(fi))
		{
			if (seen[vi]) continue;
			seen[vi] = true;
			Vec3d v = m.verts[vi];
			if (v.x <= 0.0) continue;
			all_pts.push(v);
			double coord = along_x ? v.x : v.y;
			double d = math::abs(coord - target_coord);
			if (d < best_d)
			{
				best_d = d;
				c_seed = coord;
			}
		}
	}
	assert(all_pts.len() >= 12, "Too few vertices in '%s'", region_pattern);

	double c_sum = 0.0;
	sz c_cnt = 0;
	foreach (v : all_pts)
	{
		double coord = along_x ? v.x : v.y;
		if (math::abs(coord - c_seed) <= 0.008)
		{
			c_sum += coord;
			c_cnt++;
		}
	}
	double c_mid = c_sum / (double)c_cnt;

	List {Vec3d} pts;
	pts.tinit(64);
	foreach (v : all_pts)
	{
		double coord = along_x ? v.x : v.y;
		if (math::abs(coord - c_mid) <= 0.0065) pts.push(v);
	}
	assert(pts.len() >= 12, "Expected >= 12 ring vertices in '%s' near %.3f (c_mid=%.3f), got %d",
		region_pattern, target_coord, c_mid, pts.len());

	double c1 = 0.0;
	double c2 = 0.0;
	foreach (v : pts)
	{
		c1 += along_x ? v.y : v.x;
		c2 += v.z;
	}
	c1 /= (double)pts.len();
	c2 /= (double)pts.len();

	double s1 = 0.0;
	double s2 = 0.0;
	foreach (v : pts)
	{
		double d1 = (along_x ? v.y : v.x) - c1;
		double d2 = v.z - c2;
		s1 += d1 * d1;
		s2 += d2 * d2;
	}
	double r1 = math::sqrt(2.0 * s1 / (double)pts.len());
	double r2 = math::sqrt(2.0 * s2 / (double)pts.len());
	assert(r1 > 1e-4 && r2 > 1e-4, "Degenerate limb ring axes in '%s'", region_pattern);

	double[] angs = alloc::new_array(tmem, double, pts.len());
	double e_min = 1e9;
	double e_max = 0.0;
	foreach (i, v : pts)
	{
		double u1 = ((along_x ? v.y : v.x) - c1) / r1;
		double u2 = (v.z - c2) / r2;
		double e = math::sqrt(u1 * u1 + u2 * u2);
		if (e < e_min) e_min = e;
		if (e > e_max) e_max = e;
		angs[i] = math::atan2(u2, u1);
	}

	// Insertion sort small ring angle array (16..32 elements).
	for (sz i = 1; i < angs.len; i++)
	{
		double key = angs[i];
		sz j = i;
		while (j > 0 && angs[j - 1] > key)
		{
			angs[j] = angs[j - 1];
			j--;
		}
		angs[j] = key;
	}

	double max_gap = 0.0;
	for (sz i = 0; i + 1 < angs.len; i++)
	{
		double g = angs[i + 1] - angs[i];
		if (g > max_gap) max_gap = g;
	}
	double wrap_gap = (2.0 * math::PI + angs[0]) - angs[angs.len - 1];
	if (wrap_gap > max_gap) max_gap = wrap_gap;

	*out_roundness = e_min / e_max;
	*out_max_gap_deg = kmath::rad_to_deg(max_gap);
}



fn sz count_tagged_vertices(PolyMesh* m, String pattern) => @pool()
{
	FaceSelector sel = mesh::make_tag_selector(pattern)!!;
	List {sz} faces = mesh::select_faces(m, sel, tmem);
	bool[] seen = alloc::new_array(tmem, bool, m.verts.len());
	sz count = 0;
	foreach (fi : faces)
	{
		foreach (vi : m.face_indices(fi))
		{
			if (seen[vi]) continue;
			seen[vi] = true;
			count++;
		}
	}
	return count;
}

fn sz count_forward_components(PolyMesh* m, String pattern, bool right_only, double z_min) => @pool()
{
	FaceSelector sel = mesh::make_tag_selector(pattern)!!;
	List {sz} faces = mesh::select_faces(m, sel, tmem);
	uint[] parent = alloc::new_array(tmem, uint, m.verts.len());
	bool[] used = alloc::new_array(tmem, bool, m.verts.len());
	for (sz i = 0; i < m.verts.len(); i++) parent[i] = (uint)i;

	foreach (fi : faces)
	{
		uint[] loop = m.face_indices(fi);
		bool keep = true;
		foreach (vi : loop)
		{
			Vec3d v = m.verts[vi];
			if (v.z <= z_min || (right_only && v.x <= 0.0))
			{
				keep = false;
				break;
			}
		}
		if (!keep) continue;
		uint r0 = uf_find_vert(parent, loop[0]);
		used[loop[0]] = true;
		for (sz k = 1; k < loop.len; k++)
		{
			used[loop[k]] = true;
			uint rk = uf_find_vert(parent, loop[k]);
			if (rk != r0) parent[rk] = r0;
		}
	}

	sz comps = 0;
	for (sz i = 0; i < m.verts.len(); i++)
	{
		if (used[i] && uf_find_vert(parent, (uint)i) == (uint)i) comps++;
	}
	return comps;
}

fn double right_foot_arch_gap(PolyMesh* m) => @pool()
{
	FaceSelector sel = mesh::make_tag_selector("foot")!!;
	List {sz} faces = mesh::select_faces(m, sel, tmem);
	double min_x = 1e9;
	double max_x = -1e9;
	double min_z = 1e9;
	double max_z = -1e9;
	bool[] seen = alloc::new_array(tmem, bool, m.verts.len());
	foreach (fi : faces)
	{
		foreach (vi : m.face_indices(fi))
		{
			if (seen[vi]) continue;
			seen[vi] = true;
			Vec3d v = m.verts[vi];
			if (v.x <= 0.0) continue;
			if (v.x < min_x) min_x = v.x;
			if (v.x > max_x) max_x = v.x;
			if (v.z < min_z) min_z = v.z;
			if (v.z > max_z) max_z = v.z;
		}
	}
	double z0 = min_z + 0.30 * (max_z - min_z);
	double z1 = min_z + 0.55 * (max_z - min_z);
	double xc = 0.5 * (min_x + max_x);
	double inner_min = 1e9;
	double outer_min = 1e9;
	bool[] seen2 = alloc::new_array(tmem, bool, m.verts.len());
	foreach (fi : faces)
	{
		foreach (vi : m.face_indices(fi))
		{
			if (seen2[vi]) continue;
			seen2[vi] = true;
			Vec3d v = m.verts[vi];
			if (v.x <= 0.0 || v.z < z0 || v.z > z1) continue;
			if (v.x < xc)
			{
				if (v.y < inner_min) inner_min = v.y;
			}
			else
			{
				if (v.y < outer_min) outer_min = v.y;
			}
		}
	}
	return inner_min - outer_min;
}

fn sz count_unique_verts_in_band(
	PolyMesh* m,
	String region_pattern,
	bool right_only,
	bool along_x,
	double c_lo,
	double c_hi) => @pool()
{
	FaceSelector sel = mesh::make_tag_selector(region_pattern)!!;
	List {sz} faces = mesh::select_faces(m, sel, tmem);
	bool[] seen = alloc::new_array(tmem, bool, m.verts.len());
	sz count = 0;
	foreach (fi : faces)
	{
		foreach (vi : m.face_indices(fi))
		{
			if (seen[vi]) continue;
			seen[vi] = true;
			Vec3d v = m.verts[vi];
			if (right_only && v.x <= 0.0) continue;
			double coord = along_x ? v.x : v.y;
			if (coord >= c_lo && coord <= c_hi) count++;
		}
	}
	return count;
}

fn void assert_zero_body_subtri_folds(PolyMesh* m, String label) => @pool()
{
	String[10] body_regs = {
		"pelvis", "abdomen", "chest", "neck",
		"upper_arm", "forearm", "thigh", "shin", "foot", "palm"
	};
	foreach (rn : body_regs)
	{
		FaceSelector sel = mesh::make_tag_selector(rn)!!;
		List {sz} faces = mesh::select_faces(m, sel, tmem);
		foreach (fi : faces)
		{
			uint[] lp = m.face_indices(fi);
			assert(lp.len == 4, "%s expected quad in '%s', got %d", label, rn, lp.len);
			Vec3d p0 = m.verts[lp[0]];
			Vec3d p1 = m.verts[lp[1]];
			Vec3d p2 = m.verts[lp[2]];
			Vec3d p3 = m.verts[lp[3]];
			Vec3d t0 = (p1 - p0).cross(p2 - p0);
			Vec3d t1 = (p2 - p0).cross(p3 - p0);
			assert(t0.dot(t1) >= 0.0,
				"%s inverted sub-triangle fold in '%s' near (%.3f, %.3f, %.3f)",
				label, rn, p0.x, p0.y, p0.z);
		}
	}
}

module kiln_anatomy_base_test @test;

import std::collections::list;
import std::core::mem::allocators;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;
import kiln_anatomy_base_test_helpers;

fn void test_hand_base_topology_sides_curl_and_tags()
{
	String[7] hand_tags = { "wrist", "palm", "thumb", "index", "middle", "ring", "pinky" };

	for (int sub = 0; sub <= 2; sub++)
	{
		HandBaseParams rp = mesh::default_hand_base_params();
		rp.side = 1;
		rp.curl = 0.0;
		rp.subdivs = sub;
		PolyMesh rh = mesh::build_hand_base(rp)!!;
		defer rh.free();

		kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&rh, 1, "right_hand");
		MeshInvariants inv_r = mesh::check_invariants(&rh);
		test::eq_approx(inv_r.bounds.min.x, 0.0, delta: 0.01);
		if (sub == 0)
		{
			test::ge(inv_r.bounds.max.x, 0.180);
			test::le(inv_r.bounds.max.x, 0.196);
		}

		foreach (tag : hand_tags)
		{
			test::gt(kiln_anatomy_base_test_helpers::count_tagged_faces(&rh, tag), (sz)0);
		}

		// Left hand (`side = -1`) is an exact mirror of right hand (`side = 1`).
		HandBaseParams lp = rp;
		lp.side = -1;
		PolyMesh lh = mesh::build_hand_base(lp)!!;
		defer lh.free();
		kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&lh, 1, "left_hand");
		MeshInvariants inv_l = mesh::check_invariants(&lh);
		test::eq_approx(inv_l.bounds.min.x, -inv_r.bounds.max.x, delta: 1e-9);
		test::eq_approx(inv_l.bounds.max.x, -inv_r.bounds.min.x, delta: 1e-9);
	}

	// Curling fingers (`curl = 0.9`) reduces X-extent cleanly compared to open (`curl = 0.0`).
	HandBaseParams open_p = mesh::default_hand_base_params();
	open_p.curl = 0.0;
	open_p.subdivs = 1;
	PolyMesh open_h = mesh::build_hand_base(open_p)!!;
	defer open_h.free();

	HandBaseParams fist_p = open_p;
	fist_p.curl = 0.9;
	fist_p.thumb_curl = 0.85;
	PolyMesh fist_h = mesh::build_hand_base(fist_p)!!;
	defer fist_h.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&fist_h, 1, "fist_hand");

	Aabb3d ob = open_h.aabb();
	Aabb3d fb = fist_h.aabb();
	test::lt(fb.max.x, ob.max.x - 0.03);
	test::lt(fb.min.y, ob.min.y);

	// Extreme hand slider bounds (`curl = 1.2`, `spread = -0.5` and `1.2`) remain valid 2-manifold.
	HandBaseParams ext_h = mesh::default_hand_base_params();
	ext_h.curl = 1.2;
	ext_h.spread = -0.5;
	ext_h.thumb_curl = 1.2;
	ext_h.finger_len = 1.6;
	ext_h.thick = 1.7;
	PolyMesh m_ext_h = mesh::build_hand_base(ext_h)!!;
	defer m_ext_h.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&m_ext_h, 1, "hand_extreme_curl");
}

fn void test_head_base_symmetry_eyes_ears_morphs_and_uv_weights()
{
	String[11] eye_head_tags = {
		"face", "brows", "nose", "lips", "eyelids", "ears", "scalp", "neck",
		"eye_sclera", "eye_iris", "eye_pupil",
	};

	for (int sub = 0; sub <= 2; sub++)
	{
		HeadBaseParams hp = mesh::default_head_base_params();
		hp.subdivs = sub;
		hp.include_eyes = true;
		PolyMesh h = mesh::build_head_base(hp)!!;
		defer h.free();

		kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&h, 3, "head_with_eyes");
		kiln_anatomy_base_test_helpers::assert_x_symmetric(&h, "head_with_eyes");

		foreach (tag : eye_head_tags)
		{
			test::gt(kiln_anatomy_base_test_helpers::count_tagged_faces(&h, tag), (sz)0);
		}
	}

	// Verify facial faces carry UV weight 3.5f and ears carry 2.0f.
	{
		HeadBaseParams hp = mesh::default_head_base_params();
		hp.subdivs = 1;
		PolyMesh h = mesh::build_head_base(hp)!!;
		defer h.free();

		String[8] face_tags = { "face", "brows", "nose", "lips", "eyelids", "eye_sclera", "eye_iris", "eye_pupil" };
		foreach (tag : face_tags)
		{
			List {sz} faces = mesh::select_faces(&h, mesh::make_tag_selector(tag)!!);
			defer faces.free();
			test::gt(faces.len(), (sz)0);
			foreach (fi : faces) test::eq_approx(h.face_uv_weight(fi), 3.5f, delta: 1e-5f);
		}

		List {sz} ear_faces = mesh::select_faces(&h, mesh::make_tag_selector("ears")!!);
		defer ear_faces.free();
		test::gt(ear_faces.len(), (sz)0);
		foreach (fi : ear_faces) test::eq_approx(h.face_uv_weight(fi), 2.0f, delta: 1e-5f);
	}

	// Head without eyeballs has exactly 1 connected shell.
	{
		HeadBaseParams no_eyes = mesh::default_head_base_params();
		no_eyes.include_eyes = false;
		no_eyes.subdivs = 1;
		PolyMesh h1 = mesh::build_head_base(no_eyes)!!;
		defer h1.free();
		kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&h1, 1, "head_no_eyes");
		kiln_anatomy_base_test_helpers::assert_x_symmetric(&h1, "head_no_eyes");
		test::eq(kiln_anatomy_base_test_helpers::count_tagged_faces(&h1, "eye_sclera"), (sz)0);
	}

	// All 3 ear styles and morph sliders (`jaw_w`, `brow`, `nose_len`, `lip_fullness`, etc.).
	HeadBaseParams p_human = mesh::default_head_base_params();
	p_human.ear_style = HUMAN;
	PolyMesh mh = mesh::build_head_base(p_human)!!;
	defer mh.free();

	HeadBaseParams p_pointed = mesh::default_head_base_params();
	p_pointed.ear_style = POINTED;
	PolyMesh mp = mesh::build_head_base(p_pointed)!!;
	defer mp.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mp, 3, "head_pointed");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&mp, "head_pointed");

	HeadBaseParams p_goblin = mesh::default_head_base_params();
	p_goblin.ear_style = GOBLIN;
	p_goblin.jaw_w = 1.25;
	p_goblin.brow = 1.1;
	p_goblin.nose_len = 1.4;
	p_goblin.lip_fullness = 1.4;
	p_goblin.eye_size = 1.2;
	p_goblin.eye_tilt = -8.0;
	PolyMesh mg = mesh::build_head_base(p_goblin)!!;
	defer mg.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mg, 3, "head_goblin");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&mg, "head_goblin");

	Aabb3d bh = mh.aabb();
	Aabb3d bp = mp.aabb();
	Aabb3d bg = mg.aabb();
	test::gt(bp.max.x - bp.min.x, bh.max.x - bh.min.x);
	test::gt(bg.max.x - bg.min.x, bp.max.x - bp.min.x);
	test::gt(bg.max.z, bh.max.z);

	// Extreme morph slider bounds stay manifold and symmetric.
	HeadBaseParams p_ext = mesh::default_head_base_params();
	p_ext.eye_size = 1.8;
	p_ext.eye_spacing = 0.7;
	p_ext.nose_w = 1.8;
	p_ext.mouth_w = 1.6;
	p_ext.cranium = 1.5;
	p_ext.neck_thick = 0.6;
	p_ext.chin = 1.0;
	p_ext.cheekbones = 1.0;
	p_ext.eye_depth = -1.0;
	p_ext.nose_bridge = 1.0;
	PolyMesh mext = mesh::build_head_base(p_ext)!!;
	defer mext.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mext, 3, "head_extreme_morphs");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&mext, "head_extreme_morphs");

	// Open-neck mode produces 18 boundary edges and 0 non-manifold edges.
	HeadBaseParams p_open = mesh::default_head_base_params();
	p_open.open_neck = true;
	p_open.subdivs = 0;
	PolyMesh hopen = mesh::build_head_base(p_open)!!;
	defer hopen.free();
	MeshInvariants iopen = mesh::check_invariants(&hopen);
	test::eq(iopen.boundary_edges, (sz)18);
	test::eq(iopen.non_manifold_edges, (sz)0);
	test::eq(iopen.consistent_winding, true);
}

fn void test_humanoid_base_poses_morphs_and_garment_extraction()
{
	// 1. Subdivs 0 and 1 across default A-pose (3 shells: body+head+hands + 2 eyeballs).
	for (int sub = 0; sub <= 1; sub++)
	{
		HumanoidBaseParams p = mesh::default_humanoid_base_params();
		p.subdivs = sub;
		PolyMesh m = mesh::build_humanoid_base(p)!!;
		defer m.free();

		kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&m, 3, "humanoid_apose");
		kiln_anatomy_base_test_helpers::assert_x_symmetric(&m, "humanoid_apose");

		Aabb3d box = m.aabb();
		test::lt(math::abs(box.min.y), 1e-5);
		double h_actual = box.max.y - box.min.y;
		test::lt(math::abs(h_actual - p.height), p.height * 0.02);
	}

	// 2. Without eyes -> strictly 1 single connected watertight shell!
	{
		HumanoidBaseParams p = mesh::default_humanoid_base_params();
		p.head.include_eyes = false;
		PolyMesh m = mesh::build_humanoid_base(p)!!;
		defer m.free();
		kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&m, 1, "humanoid_no_eyes");
		kiln_anatomy_base_test_helpers::assert_x_symmetric(&m, "humanoid_no_eyes");
	}

	// 3. T-pose, Relaxed pose, Muscular build, Feminine, Heavy morphs.
	HumanoidBaseParams p_t = mesh::default_humanoid_base_params();
	p_t.pose = TPOSE;
	PolyMesh mt = mesh::build_humanoid_base(p_t)!!;
	defer mt.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mt, 3, "humanoid_tpose");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&mt, "humanoid_tpose");

	HumanoidBaseParams p_r = mesh::default_humanoid_base_params();
	p_r.pose = RELAXED;
	PolyMesh mr = mesh::build_humanoid_base(p_r)!!;
	defer mr.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mr, 3, "humanoid_relaxed");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&mr, "humanoid_relaxed");

	test::gt(mt.aabb().size().x, mr.aabb().size().x + 0.3);

	HumanoidBaseParams p_musc = mesh::default_humanoid_base_params();
	p_musc.build = 0.8;
	p_musc.heavy = 0.2;
	PolyMesh mm = mesh::build_humanoid_base(p_musc)!!;
	defer mm.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mm, 3, "humanoid_muscular");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&mm, "humanoid_muscular");

	HumanoidBaseParams p_fem = mesh::default_humanoid_base_params();
	p_fem.feminine = 0.8;
	p_fem.height = 1.68;
	PolyMesh mf = mesh::build_humanoid_base(p_fem)!!;
	defer mf.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mf, 3, "humanoid_feminine");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&mf, "humanoid_feminine");
	test::lt(math::abs(mf.aabb().min.y), 1e-5);
	test::lt(math::abs(mf.aabb().size().y - 1.68), 1.68 * 0.02);

	HumanoidBaseParams p_hvy = mesh::default_humanoid_base_params();
	p_hvy.heavy = 0.6;
	PolyMesh mh = mesh::build_humanoid_base(p_hvy)!!;
	defer mh.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mh, 3, "humanoid_heavy");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&mh, "humanoid_heavy");

	// 4. Garment extraction (`op_extract`) on tunic and 5-finger gloves produces watertight 2-manifold garments.
	HumanoidBaseParams p_gar = mesh::default_humanoid_base_params();
	PolyMesh body = mesh::build_humanoid_base(p_gar)!!;
	defer body.free();

	ExtractParams tunic_p = mesh::default_extract_params(mesh::make_tag_selector("chest|abdomen")!!);
	PolyMesh tunic = mesh::op_extract(&body, tunic_p)!!;
	defer tunic.free();
	MeshInvariants t_inv = mesh::check_invariants(&tunic);
	test::eq(t_inv.ok, true);
	test::eq(t_inv.watertight, true);
	test::eq(t_inv.non_manifold_edges, (sz)0);
	test::eq(t_inv.consistent_winding, true);
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&tunic, "extracted_tunic");

	ExtractParams glove_p = mesh::default_extract_params(mesh::make_tag_selector("palm|thumb|index|middle|ring|pinky")!!);
	glove_p.offset = 0.002;
	glove_p.thickness = 0.002;
	PolyMesh gloves = mesh::op_extract(&body, glove_p)!!;
	defer gloves.free();
	MeshInvariants g_inv = mesh::check_invariants(&gloves);
	test::eq(g_inv.ok, true);
	test::eq(g_inv.watertight, true);
	test::eq(g_inv.non_manifold_edges, (sz)0);
	test::eq(g_inv.consistent_winding, true);
	test::eq(kiln_anatomy_base_test_helpers::count_connected_shells(&gloves), (sz)2);
}

fn void test_humanoid_no_pipe_arms_and_waist_curvature()
{
	HumanoidBaseParams p = mesh::default_humanoid_base_params();
	p.pose = TPOSE;
	p.waist_w = 0.22;
	p.hip_w = 0.34;
	p.shoulder_w = 0.40;
	p.subdivs = 1;

	PolyMesh m = mesh::build_humanoid_base(p)!!;
	defer m.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&m, 3, "tpose_curvature");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&m, "tpose_curvature");

	double hip_actual = kiln_anatomy_base_test_helpers::torso_width_in_y_band(&m, "pelvis", 0.89, 0.96);
	double waist_actual = kiln_anatomy_base_test_helpers::torso_width_in_y_band(&m, "abdomen", 1.07, 1.13);
	double shoulder_actual = kiln_anatomy_base_test_helpers::torso_width_in_y_band(&m, "chest", 1.33, 1.42);
	test::lt(waist_actual, hip_actual * 0.78);
	test::lt(waist_actual, shoulder_actual * 0.72);

	// Verify 12-ring arm has genuine non-monotonic muscle silhouette (deltoid > elbow, forearm belly > elbow, forearm belly > wrist).
	double deltoid_r = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m, "upper_arm", true, 0.21, 0.27);
	double elbow_r = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m, "upper_arm|forearm", true, 0.43, 0.48);
	double forearm_belly_r = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m, "forearm", true, 0.50, 0.56);
	double wrist_r = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m, "forearm|wrist", true, 0.66, 0.72);
	test::gt(deltoid_r, elbow_r * 1.25);
	test::gt(forearm_belly_r, elbow_r * 1.06);
	test::gt(forearm_belly_r, wrist_r * 1.30);

	// Verify 11-ring leg has genuine thigh -> knee -> gastrocnemius calf -> Achilles ankle curvature.
	double thigh_r = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m, "thigh", false, 0.63, 0.71);
	double knee_r = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m, "thigh|shin", false, 0.44, 0.49);
	double calf_r = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m, "shin", false, 0.31, 0.37);
	double ankle_r = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m, "shin", false, 0.08, 0.11);
	test::gt(thigh_r, knee_r * 1.20);
	test::gt(calf_r, knee_r * 1.05);
	test::gt(calf_r, ankle_r * 1.35);

	// Verify spine_arch produces a real lumbar S-curve shift along +Z.
	HumanoidBaseParams p_flat = mesh::default_humanoid_base_params();
	p_flat.spine_arch = -0.35;
	PolyMesh m_flat = mesh::build_humanoid_base(p_flat)!!;
	defer m_flat.free();

	HumanoidBaseParams p_arch = mesh::default_humanoid_base_params();
	p_arch.spine_arch = 1.1;
	PolyMesh m_arch = mesh::build_humanoid_base(p_arch)!!;
	defer m_arch.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&m_arch, 3, "humanoid_spine_arch");

	double z_lumbar_flat = kiln_anatomy_base_test_helpers::torso_mid_z_in_y_band(&m_flat, "abdomen", 1.07, 1.13);
	double z_lumbar_arch = kiln_anatomy_base_test_helpers::torso_mid_z_in_y_band(&m_arch, "abdomen", 1.07, 1.13);
	test::gt(z_lumbar_arch, z_lumbar_flat + 0.025);
}

fn void test_humanoid_unlocked_proportions_and_exact_height()
{
	HumanoidBaseParams p = mesh::default_humanoid_base_params();
	p.height = 1.54;
	p.head_scale = 1.45;
	p.torso_len = 0.85;
	p.leg_len = 0.88;
	p.arm_len = 0.86;
	p.neck_len = 0.95;
	p.pose = TPOSE;
	p.head.style = ANIME;
	p.head.head_h = 0.84;
	p.head.head_w = 1.10;
	p.head.eye_size = 1.45;
	p.head.eye_height = 1.35;
	p.head.iris_size = 1.35;
	p.head.chin_taper = 0.7;

	for (int sub = 0; sub <= 1; sub++)
	{
		p.subdivs = sub;
		PolyMesh m = mesh::build_humanoid_base(p)!!;
		defer m.free();

		kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&m, 3, "jrpg_hero");
		kiln_anatomy_base_test_helpers::assert_x_symmetric(&m, "jrpg_hero");

		Aabb3d box = m.aabb();
		test::lt(math::abs(box.min.y), 1e-5);
		test::lt(math::abs(box.max.y - 1.54), 0.025);
		if (sub == 1)
		{
			kiln_anatomy_base_test_helpers::assert_zero_eyeball_poke_through(&m, "jrpg_hero_head");
		}
	}

	// Verify arm_len genuinely scales T-pose arm reach independently of height.
	HumanoidBaseParams p_short_arm = mesh::default_humanoid_base_params();
	p_short_arm.pose = TPOSE;
	p_short_arm.arm_len = 0.70;
	PolyMesh m_short = mesh::build_humanoid_base(p_short_arm)!!;
	defer m_short.free();

	HumanoidBaseParams p_long_arm = mesh::default_humanoid_base_params();
	p_long_arm.pose = TPOSE;
	p_long_arm.arm_len = 1.30;
	PolyMesh m_long = mesh::build_humanoid_base(p_long_arm)!!;
	defer m_long.free();

	test::gt(m_long.aabb().size().x, m_short.aabb().size().x + 0.45);
}

fn void test_anime_head_large_eye_zero_poke_through()
{
	HeadBaseParams p_real = mesh::default_head_base_params();

	HeadBaseParams p_anime = mesh::default_head_base_params();
	p_anime.style = ANIME;
	p_anime.eye_size = 1.55;
	p_anime.eye_height = 1.45;
	p_anime.iris_size = 1.40;
	p_anime.chin_taper = 0.75;
	p_anime.head_w = 1.08;
	p_anime.head_h = 0.86;
	p_anime.subdivs = 1;

	PolyMesh hr = mesh::build_head_base(p_real)!!;
	defer hr.free();
	PolyMesh ha = mesh::build_head_base(p_anime)!!;
	defer ha.free();

	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&ha, 3, "anime_head");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&ha, "anime_head");
	kiln_anatomy_base_test_helpers::assert_zero_eyeball_poke_through(&ha, "anime_head");

	// Verify 3D iris scales up cleanly and head aspect changes W/H ratio.
	double iris_real = kiln_anatomy_base_test_helpers::measure_iris_angular_deg(&hr);
	double iris_anime = kiln_anatomy_base_test_helpers::measure_iris_angular_deg(&ha);
	test::gt(iris_anime, iris_real * 1.45);
	test::lt(iris_anime, 47.9);

	Aabb3d br = hr.aabb();
	Aabb3d ba = ha.aabb();
	test::gt(ba.size().x / ba.size().y, (br.size().x / br.size().y) * 1.15);

	// Realistic head also has zero eyeball poke-through, and chin_taper narrows the mandible.
	kiln_anatomy_base_test_helpers::assert_zero_eyeball_poke_through(&hr, "realistic_head");
	HeadBaseParams p_broad = p_anime;
	p_broad.chin_taper = -0.8;
	PolyMesh hb = mesh::build_head_base(p_broad)!!;
	defer hb.free();
	double jaw_v = kiln_anatomy_base_test_helpers::torso_width_in_y_band(&ha, "face", -0.085, -0.062);
	double jaw_sq = kiln_anatomy_base_test_helpers::torso_width_in_y_band(&hb, "face", -0.085, -0.062);
	test::lt(jaw_v, jaw_sq * 0.85);

	// Extreme eye_size + eye_height + chin_taper remains zero-poke-through at subdivs 0, 1, and 2.
	HeadBaseParams p_ext_anime = p_anime;
	p_ext_anime.eye_size = 1.65;
	p_ext_anime.eye_height = 1.50;
	for (int sub = 0; sub <= 2; sub++)
	{
		p_ext_anime.subdivs = sub;
		PolyMesh hext = mesh::build_head_base(p_ext_anime)!!;
		defer hext.free();
		kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&hext, 3, "extreme_anime_head");
		kiln_anatomy_base_test_helpers::assert_x_symmetric(&hext, "extreme_anime_head");
		kiln_anatomy_base_test_helpers::assert_zero_eyeball_poke_through(&hext, "extreme_anime_head");
	}
}

fn void test_anatomy_base_errors_and_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	// Hand validation errors.
	HandBaseParams bad_hand = mesh::default_hand_base_params();
	bad_hand.scale = 0.0;
	test::@error(mesh::build_hand_base(bad_hand, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_hand = mesh::default_hand_base_params();
	bad_hand.side = 0;
	test::@error(mesh::build_hand_base(bad_hand, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_hand = mesh::default_hand_base_params();
	bad_hand.curl = 5.0;
	test::@error(mesh::build_hand_base(bad_hand, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_hand = mesh::default_hand_base_params();
	bad_hand.subdivs = 3;
	test::@error(mesh::build_hand_base(bad_hand, &tracker), mesh::INVALID_ANATOMY_ARGS);

	// Head validation errors.
	HeadBaseParams bad_head = mesh::default_head_base_params();
	bad_head.scale = -1.0;
	test::@error(mesh::build_head_base(bad_head, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_head = mesh::default_head_base_params();
	bad_head.jaw_w = 0.05;
	test::@error(mesh::build_head_base(bad_head, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_head = mesh::default_head_base_params();
	bad_head.eye_size = double::nan;
	test::@error(mesh::build_head_base(bad_head, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_head = mesh::default_head_base_params();
	bad_head.subdivs = 4;
	test::@error(mesh::build_head_base(bad_head, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_head = mesh::default_head_base_params();
	bad_head.head_w = 0.0;
	test::@error(mesh::build_head_base(bad_head, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_head = mesh::default_head_base_params();
	bad_head.anime = 1.5;
	test::@error(mesh::build_head_base(bad_head, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_head = mesh::default_head_base_params();
	bad_head.eye_height = 0.0;
	test::@error(mesh::build_head_base(bad_head, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_head = mesh::default_head_base_params();
	bad_head.iris_size = 5.0;
	test::@error(mesh::build_head_base(bad_head, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_head = mesh::default_head_base_params();
	bad_head.chin_taper = -2.0;
	test::@error(mesh::build_head_base(bad_head, &tracker), mesh::INVALID_ANATOMY_ARGS);

	// Humanoid validation errors.
	HumanoidBaseParams bad_hum = mesh::default_humanoid_base_params();
	bad_hum.height = 0.1;
	test::@error(mesh::build_humanoid_base(bad_hum, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_hum = mesh::default_humanoid_base_params();
	bad_hum.shoulder_w = -0.4;
	test::@error(mesh::build_humanoid_base(bad_hum, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_hum = mesh::default_humanoid_base_params();
	bad_hum.subdivs = -1;
	test::@error(mesh::build_humanoid_base(bad_hum, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_hum = mesh::default_humanoid_base_params();
	bad_hum.torso_len = 0.0;
	test::@error(mesh::build_humanoid_base(bad_hum, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_hum = mesh::default_humanoid_base_params();
	bad_hum.leg_len = 3.0;
	test::@error(mesh::build_humanoid_base(bad_hum, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_hum = mesh::default_humanoid_base_params();
	bad_hum.arm_len = -0.5;
	test::@error(mesh::build_humanoid_base(bad_hum, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_hum = mesh::default_humanoid_base_params();
	bad_hum.neck_len = 0.05;
	test::@error(mesh::build_humanoid_base(bad_hum, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_hum = mesh::default_humanoid_base_params();
	bad_hum.spine_arch = 3.0;
	test::@error(mesh::build_humanoid_base(bad_hum, &tracker), mesh::INVALID_ANATOMY_ARGS);

	// Parsers.
	test::eq(mesh::parse_ear_style("POINTED")!!, EarStyle.POINTED);
	test::eq(mesh::parse_ear_style("elf")!!, EarStyle.POINTED);
	test::eq(mesh::parse_ear_style("goblin")!!, EarStyle.GOBLIN);
	test::@error(mesh::parse_ear_style("unknown"), mesh::INVALID_ANATOMY_ARGS);
	test::eq(mesh::parse_humanoid_pose("a_pose")!!, HumanoidPose.APOSE);
	test::eq(mesh::parse_humanoid_pose("TPOSE")!!, HumanoidPose.TPOSE);
	test::eq(mesh::parse_humanoid_pose("natural")!!, HumanoidPose.RELAXED);
	test::@error(mesh::parse_humanoid_pose("sitting"), mesh::INVALID_ANATOMY_ARGS);
	test::eq(mesh::parse_head_style("western")!!, HeadStyle.REALISTIC);
	test::eq(mesh::parse_head_style("RPG")!!, HeadStyle.STYLIZED);
	test::eq(mesh::parse_head_style("JRPG")!!, HeadStyle.ANIME);
	test::eq(mesh::parse_head_style("chibi")!!, HeadStyle.ANIME);
	test::@error(mesh::parse_head_style("voxel"), mesh::INVALID_ANATOMY_ARGS);
	test::eq(mesh::parse_humanoid_archetype("adult")!!, HumanoidArchetype.ADULT);
	test::eq(mesh::parse_humanoid_archetype("REALISTIC")!!, HumanoidArchetype.ADULT);
	test::eq(mesh::parse_humanoid_archetype("youth")!!, HumanoidArchetype.TEEN);
	test::eq(mesh::parse_humanoid_archetype("anime")!!, HumanoidArchetype.JRPG);
	test::eq(mesh::parse_humanoid_archetype("chibi")!!, HumanoidArchetype.CHIBI);
	test::eq(mesh::parse_humanoid_archetype("heroic")!!, HumanoidArchetype.HEROIC);
	test::eq(mesh::parse_humanoid_archetype("heavy")!!, HumanoidArchetype.BRUTE);
	test::@error(mesh::parse_humanoid_archetype("mech"), mesh::INVALID_ANATOMY_ARGS);

	// New parameter bounds.
	bad_head = mesh::default_head_base_params();
	bad_head.eye_y = 3.0;
	test::@error(mesh::build_head_base(bad_head, &tracker), mesh::INVALID_ANATOMY_ARGS);
	bad_head = mesh::default_head_base_params();
	bad_head.nose_y = -3.0;
	test::@error(mesh::build_head_base(bad_head, &tracker), mesh::INVALID_ANATOMY_ARGS);
	bad_head = mesh::default_head_base_params();
	bad_head.mouth_y = double::nan;
	test::@error(mesh::build_head_base(bad_head, &tracker), mesh::INVALID_ANATOMY_ARGS);

	bad_hum = mesh::default_humanoid_base_params();
	bad_hum.hand_scale = 0.0;
	test::@error(mesh::build_humanoid_base(bad_hum, &tracker), mesh::INVALID_ANATOMY_ARGS);
	bad_hum = mesh::default_humanoid_base_params();
	bad_hum.foot_scale = 5.0;
	test::@error(mesh::build_humanoid_base(bad_hum, &tracker), mesh::INVALID_ANATOMY_ARGS);
	bad_hum = mesh::default_humanoid_base_params();
	bad_hum.wrist_thick = 0.05;
	test::@error(mesh::build_humanoid_base(bad_hum, &tracker), mesh::INVALID_ANATOMY_ARGS);
	bad_hum = mesh::default_humanoid_base_params();
	bad_hum.ankle_thick = 4.0;
	test::@error(mesh::build_humanoid_base(bad_hum, &tracker), mesh::INVALID_ANATOMY_ARGS);
	bad_hum = mesh::default_humanoid_base_params();
	bad_hum.hip_spacing = 0.1;
	test::@error(mesh::build_humanoid_base(bad_hum, &tracker), mesh::INVALID_ANATOMY_ARGS);
	bad_hum = mesh::default_humanoid_base_params();
	bad_hum.shoulder_slope = 2.0;
	test::@error(mesh::build_humanoid_base(bad_hum, &tracker), mesh::INVALID_ANATOMY_ARGS);
	bad_hum = mesh::default_humanoid_base_params();
	bad_hum.muscle_tone = -0.01;
	test::@error(mesh::build_humanoid_base(bad_hum, &tracker), mesh::INVALID_ANATOMY_ARGS);
	bad_hum = mesh::default_humanoid_base_params();
	bad_hum.muscle_tone = 1.01;
	test::@error(mesh::build_humanoid_base(bad_hum, &tracker), mesh::INVALID_ANATOMY_ARGS);
	bad_hum = mesh::default_humanoid_base_params();
	bad_hum.muscle_tone = double::nan;
	test::@error(mesh::build_humanoid_base(bad_hum, &tracker), mesh::INVALID_ANATOMY_ARGS);
	bad_hum = mesh::default_humanoid_base_params();
	bad_hum.muscle_tone = double::inf;
	test::@error(mesh::build_humanoid_base(bad_hum, &tracker), mesh::INVALID_ANATOMY_ARGS);

	// Happy paths leak zero bytes.
	{
		PolyMesh h = mesh::build_hand_base(allocator: &tracker)!!;
		defer h.free();
		PolyMesh hd = mesh::build_head_base(allocator: &tracker)!!;
		defer hd.free();
		HeadBaseParams anime_hp = mesh::default_head_base_params();
		anime_hp.style = ANIME;
		anime_hp.eye_size = 1.55;
		anime_hp.eye_height = 1.45;
		anime_hp.iris_size = 1.40;
		PolyMesh hda = mesh::build_head_base(anime_hp, allocator: &tracker)!!;
		defer hda.free();
		PolyMesh hm = mesh::build_humanoid_base(allocator: &tracker)!!;
		defer hm.free();
		HumanoidBaseParams jrpg = mesh::default_humanoid_base_params();
		jrpg.height = 1.54;
		jrpg.head_scale = 1.45;
		jrpg.head.style = ANIME;
		jrpg.head.head_h = 0.84;
		jrpg.head.head_w = 1.08;
		PolyMesh hmj = mesh::build_humanoid_base(jrpg, allocator: &tracker)!!;
		defer hmj.free();
		PolyMesh h_preset = mesh::build_humanoid_base(mesh::humanoid_base_for_archetype(JRPG), allocator: &tracker)!!;
		defer h_preset.free();
		PolyMesh h_chibi = mesh::build_humanoid_base(mesh::humanoid_base_for_archetype(CHIBI), allocator: &tracker)!!;
		defer h_chibi.free();
		HumanoidBaseParams smooth_zero = mesh::default_humanoid_base_params();
		smooth_zero.muscle_tone = 0.0;
		smooth_zero.subdivs = 2;
		PolyMesh h_zero_sub2 = mesh::build_humanoid_base(smooth_zero, allocator: &tracker)!!;
		defer h_zero_sub2.free();
		HeadBaseParams anime_sub2 = anime_hp;
		anime_sub2.subdivs = 2;
		PolyMesh hd_sub2 = mesh::build_head_base(anime_sub2, allocator: &tracker)!!;
		defer hd_sub2.free();
	}
	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_humanoid_archetypes_all_poses_watertight_and_exact_height()
{
	HumanoidArchetype[6] archs = { ADULT, TEEN, JRPG, CHIBI, HEROIC, BRUTE };
	HumanoidPose[3] poses = { APOSE, TPOSE, RELAXED };

	foreach (arch : archs)
	{
		foreach (pose : poses)
		{
			HumanoidBaseParams p = mesh::humanoid_base_for_archetype(arch);
			p.pose = pose;
			PolyMesh m = mesh::build_humanoid_base(p)!!;
			defer m.free();

			kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&m, 3, "archetype_pose");
			kiln_anatomy_base_test_helpers::assert_x_symmetric(&m, "archetype_pose");

			Aabb3d box = m.aabb();
			test::lt(math::abs(box.min.y), 1e-5);
			double actual_h = box.max.y - box.min.y;
			test::lt(math::abs(actual_h - p.height), 0.002);

			if (pose == APOSE)
			{
				kiln_anatomy_base_test_helpers::assert_zero_eyeball_poke_through(&m, "archetype_apose");
			}
		}
	}
}

fn void test_stylized_extremities_hips_shoulders_and_face_offsets()
{
	// 1. Hand scale, foot scale, wrist thick, ankle thick.
	HumanoidBaseParams p_base = mesh::default_humanoid_base_params();
	p_base.pose = TPOSE;
	PolyMesh m_base = mesh::build_humanoid_base(p_base)!!;
	defer m_base.free();

	HumanoidBaseParams p_ext = p_base;
	p_ext.hand_scale = 1.55;
	p_ext.foot_scale = 1.45;
	p_ext.wrist_thick = 1.35;
	p_ext.ankle_thick = 1.30;
	PolyMesh m_ext = mesh::build_humanoid_base(p_ext)!!;
	defer m_ext.free();

	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&m_ext, 3, "stylized_extremities");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&m_ext, "stylized_extremities");
	Aabb3d box_ext = m_ext.aabb();
	test::lt(math::abs(box_ext.min.y), 1e-5);
	test::lt(math::abs(box_ext.max.y - p_ext.height), 0.002);

	double hand_xb = kiln_anatomy_base_test_helpers::right_region_x_span(&m_base, "wrist|palm|middle");
	double hand_xe = kiln_anatomy_base_test_helpers::right_region_x_span(&m_ext, "wrist|palm|middle");
	Aabb3d palm_b = mesh::region_aabb(&m_base, mesh::make_tag_selector("palm|middle")!!);
	Aabb3d palm_e = mesh::region_aabb(&m_ext, mesh::make_tag_selector("palm|middle")!!);
	test::gt(hand_xe, hand_xb * 1.48);
	test::gt(palm_e.size().z, palm_b.size().z * 1.45);

	Aabb3d foot_b = mesh::region_aabb(&m_base, mesh::make_tag_selector("foot")!!);
	Aabb3d foot_e = mesh::region_aabb(&m_ext, mesh::make_tag_selector("foot")!!);
	double foot_wb = kiln_anatomy_base_test_helpers::right_region_x_span(&m_base, "foot");
	double foot_we = kiln_anatomy_base_test_helpers::right_region_x_span(&m_ext, "foot");
	test::gt(foot_e.size().z, foot_b.size().z * 1.38);
	test::gt(foot_e.size().y, foot_b.size().y * 1.30);
	test::gt(foot_we, foot_wb * 1.38);

	double wrist_b = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m_base, "forearm", true, 0.63, 0.72);
	double wrist_e = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m_ext, "forearm", true, 0.63, 0.72);
	test::gt(wrist_e, wrist_b * 1.20);

	double ankle_b = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m_base, "shin", false, 0.08, 0.13);
	double ankle_e = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m_ext, "shin", false, 0.08, 0.13);
	test::gt(ankle_e, ankle_b * 1.18);

	// 2. Hip spacing closes inner-thigh gap cleanly without X <= 0 self-intersection.
	HumanoidBaseParams p_hip = mesh::default_humanoid_base_params();
	p_hip.hip_spacing = 0.78;
	PolyMesh m_hip = mesh::build_humanoid_base(p_hip)!!;
	defer m_hip.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&m_hip, 3, "narrow_hip_spacing");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&m_hip, "narrow_hip_spacing");

	double th_gap_base = kiln_anatomy_base_test_helpers::right_region_min_x_in_y_band(&m_base, "thigh", 0.62, 0.76);
	double th_gap_narrow = kiln_anatomy_base_test_helpers::right_region_min_x_in_y_band(&m_hip, "thigh", 0.62, 0.76);
	test::lt(th_gap_narrow, th_gap_base - 0.006);
	test::gt(th_gap_narrow, 0.002);

	// 3. Shoulder slope lowers shoulder/arm root relative to collar across TPOSE, APOSE, RELAXED.
	HumanoidPose[3] poses = { TPOSE, APOSE, RELAXED };
	foreach (pose : poses)
	{
		HumanoidBaseParams pa = mesh::default_humanoid_base_params();
		pa.pose = pose;
		PolyMesh ma = mesh::build_humanoid_base(pa)!!;
		defer ma.free();

		HumanoidBaseParams pb = pa;
		pb.shoulder_slope = 0.45;
		PolyMesh mb = mesh::build_humanoid_base(pb)!!;
		defer mb.free();
		kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mb, 3, "sloped_shoulders");

		double ya = kiln_anatomy_base_test_helpers::region_centroid_half_x(&ma, "upper_arm", true).y;
		double yb = kiln_anatomy_base_test_helpers::region_centroid_half_x(&mb, "upper_arm", true).y;
		test::lt(yb, ya - 0.010);
	}

	// 4. Facial feature vertical offsets (`eye_y`, `nose_y`, `mouth_y`) + anime jaw/occiput polish.
	HeadBaseParams h_dn = mesh::default_head_base_params();
	h_dn.eye_y = -0.8;
	h_dn.nose_y = -0.8;
	h_dn.mouth_y = -0.8;
	PolyMesh mh_dn = mesh::build_head_base(h_dn)!!;
	defer mh_dn.free();

	HeadBaseParams h_up = mesh::default_head_base_params();
	h_up.eye_y = 0.8;
	h_up.nose_y = 0.8;
	h_up.mouth_y = 0.8;
	PolyMesh mh_up = mesh::build_head_base(h_up)!!;
	defer mh_up.free();

	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mh_dn, 3, "head_feats_down");
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mh_up, 3, "head_feats_up");
	kiln_anatomy_base_test_helpers::assert_zero_eyeball_poke_through(&mh_dn, "head_feats_down");
	kiln_anatomy_base_test_helpers::assert_zero_eyeball_poke_through(&mh_up, "head_feats_up");

	test::gt(
		kiln_anatomy_base_test_helpers::region_centroid_half_x(&mh_up, "eye_iris", true).y,
		kiln_anatomy_base_test_helpers::region_centroid_half_x(&mh_dn, "eye_iris", true).y + 0.012);
	test::gt(
		kiln_anatomy_base_test_helpers::region_centroid_half_x(&mh_up, "nose", false).y,
		kiln_anatomy_base_test_helpers::region_centroid_half_x(&mh_dn, "nose", false).y + 0.010);
	test::gt(
		kiln_anatomy_base_test_helpers::region_centroid_half_x(&mh_up, "lips", false).y,
		kiln_anatomy_base_test_helpers::region_centroid_half_x(&mh_dn, "lips", false).y + 0.010);

	// Opposing extremes never fold quads or cause eyeball poke-through.
	HeadBaseParams h_opp = mesh::default_head_base_params();
	h_opp.style = ANIME;
	h_opp.eye_size = 1.5;
	h_opp.eye_y = -1.0;
	h_opp.nose_y = 1.0;
	h_opp.mouth_y = 1.0;
	PolyMesh mh_opp = mesh::build_head_base(h_opp)!!;
	defer mh_opp.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mh_opp, 3, "head_feats_opposing");
	kiln_anatomy_base_test_helpers::assert_zero_eyeball_poke_through(&mh_opp, "head_feats_opposing");

	// Anime lower-face places lips closer to chin tip than realistic head.
	HeadBaseParams h_real = mesh::default_head_base_params();
	PolyMesh m_real = mesh::build_head_base(h_real)!!;
	defer m_real.free();
	HeadBaseParams h_an = mesh::default_head_base_params();
	h_an.style = ANIME;
	h_an.chin_taper = 0.6;
	PolyMesh m_an = mesh::build_head_base(h_an)!!;
	defer m_an.free();
	double chin_r = mesh::region_aabb(&m_real, mesh::make_tag_selector("face")!!).min.y;
	double chin_a = mesh::region_aabb(&m_an, mesh::make_tag_selector("face")!!).min.y;
	double lip_r = kiln_anatomy_base_test_helpers::region_centroid_half_x(&m_real, "lips", false).y;
	double lip_a = kiln_anatomy_base_test_helpers::region_centroid_half_x(&m_an, "lips", false).y;
	test::lt(lip_a - chin_a, lip_r - chin_r - 0.005);

	// Enlarged head_scale > 1.15 damps -Z occiput depth relative to head height without ballooning backward.
	HumanoidBaseParams p_hs1 = mesh::default_humanoid_base_params();
	PolyMesh m_hs1 = mesh::build_humanoid_base(p_hs1)!!;
	defer m_hs1.free();
	HumanoidBaseParams p_hs15 = p_hs1;
	p_hs15.head_scale = 1.45;
	PolyMesh m_hs15 = mesh::build_humanoid_base(p_hs15)!!;
	defer m_hs15.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&m_hs15, 3, "big_head_occiput");
	Aabb3d hb1 = mesh::region_aabb(&m_hs1, mesh::make_tag_selector("face|scalp")!!);
	Aabb3d hb15 = mesh::region_aabb(&m_hs15, mesh::make_tag_selector("face|scalp")!!);
	test::lt((-hb15.min.z) / hb15.size().y, (-hb1.min.z) / hb1.size().y - 0.02);
}

fn void test_muscle_tone_smoothness_and_circular_limbs()
{
	// 1. Default and archetype muscle_tone values match spec.
	test::eq_approx(mesh::default_humanoid_base_params().muscle_tone, 0.35, delta: 1e-12);
	test::eq_approx(mesh::humanoid_base_for_archetype(JRPG).muscle_tone, 0.10, delta: 1e-12);
	test::eq_approx(mesh::humanoid_base_for_archetype(CHIBI).muscle_tone, 0.10, delta: 1e-12);
	test::eq_approx(mesh::humanoid_base_for_archetype(TEEN).muscle_tone, 0.22, delta: 1e-12);
	test::eq_approx(mesh::humanoid_base_for_archetype(ADULT).muscle_tone, 0.35, delta: 1e-12);
	test::eq_approx(mesh::humanoid_base_for_archetype(HEROIC).muscle_tone, 0.75, delta: 1e-12);
	test::eq_approx(mesh::humanoid_base_for_archetype(BRUTE).muscle_tone, 0.95, delta: 1e-12);

	// 2. Watertight 2-manifold, X-symmetry, and exact height across muscle_tone, poses, and subdivs 0..2.
	double[3] tones = { 0.0, 0.35, 1.0 };
	HumanoidPose[3] poses = { APOSE, TPOSE, RELAXED };
	foreach (tone : tones)
	{
		foreach (pose : poses)
		{
			for (int sub = 0; sub <= 2; sub++)
			{
				HumanoidBaseParams p = mesh::default_humanoid_base_params();
				p.muscle_tone = tone;
				p.pose = pose;
				p.subdivs = sub;
				PolyMesh m = mesh::build_humanoid_base(p)!!;
				defer m.free();

				kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&m, 3, "muscle_tone_grid");
				kiln_anatomy_base_test_helpers::assert_x_symmetric(&m, "muscle_tone_grid");

				Aabb3d box = m.aabb();
				test::lt(math::abs(box.min.y), 1e-5);
				test::lt(math::abs(box.size().y - p.height), 0.002);
			}
		}
	}

	// 3. Quantitative limb oscillation & overhang comparison: muscle_tone=0.0 vs 1.0 (TPOSE, subdivs=1).
	HumanoidBaseParams p0 = mesh::default_humanoid_base_params();
	p0.pose = TPOSE;
	p0.muscle_tone = 0.0;
	p0.subdivs = 1;
	PolyMesh m0 = mesh::build_humanoid_base(p0)!!;
	defer m0.free();

	HumanoidBaseParams p1 = p0;
	p1.muscle_tone = 1.0;
	PolyMesh m1 = mesh::build_humanoid_base(p1)!!;
	defer m1.free();

	double delt0 = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m0, "upper_arm", true, 0.21, 0.27);
	double elbow0 = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m0, "upper_arm|forearm", true, 0.43, 0.48);
	double farm0 = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m0, "forearm", true, 0.50, 0.56);
	double delt1 = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m1, "upper_arm", true, 0.21, 0.27);
	double elbow1 = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m1, "upper_arm|forearm", true, 0.43, 0.48);
	double farm1 = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m1, "forearm", true, 0.50, 0.56);

	test::lt(farm0 / elbow0, 1.05);
	test::gt(farm1 / elbow1, farm0 / elbow0 + 0.22);
	test::gt(delt1 / elbow1, delt0 / elbow0 + 0.28);

	double thigh0 = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m0, "thigh", false, 0.63, 0.71);
	double knee0 = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m0, "thigh|shin", false, 0.44, 0.49);
	double calf0 = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m0, "shin", false, 0.31, 0.37);
	double thigh1 = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m1, "thigh", false, 0.63, 0.71);
	double knee1 = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m1, "thigh|shin", false, 0.44, 0.49);
	double calf1 = kiln_anatomy_base_test_helpers::limb_radius_in_band(&m1, "shin", false, 0.31, 0.37);

	test::lt(calf0 / knee0, 1.06);
	test::gt(calf1 / knee1, calf0 / knee0 + 0.14);
	test::gt(thigh1 / knee1, thigh0 / knee0 + 0.12);

	// Zero abrupt upper-thigh drumstick overhang step relative to pelvis hip width at muscle_tone = 0.0.
	double pelvis_outer_x = kiln_anatomy_base_test_helpers::right_region_max_x_in_y_band(&m0, "pelvis", 0.77, 0.82);
	double thigh_outer_x = kiln_anatomy_base_test_helpers::right_region_max_x_in_y_band(&m0, "thigh", 0.70, 0.74);
	test::le(thigh_outer_x, pelvis_outer_x + 0.002);

	// 4. Circular/elliptical harmonic limb rings have zero flat vertical ridges at subdivs=1 and subdivs=2.
	double[2] check_tones = { 0.0, 0.35 };
	foreach (tone : check_tones)
	{
		for (int sub = 1; sub <= 2; sub++)
		{
			HumanoidBaseParams pc = mesh::default_humanoid_base_params();
			pc.pose = TPOSE;
			pc.muscle_tone = tone;
			pc.subdivs = sub;
			PolyMesh mc = mesh::build_humanoid_base(pc)!!;
			defer mc.free();

			double max_gap_limit = sub == 1 ? 27.0 : 15.0;
			double r_uarm;
			double g_uarm;
			kiln_anatomy_base_test_helpers::measure_ring_smoothness(&mc, "upper_arm", true, 0.344, &r_uarm, &g_uarm);
			test::ge(r_uarm, 0.90);
			test::le(g_uarm, max_gap_limit);

			double r_farm;
			double g_farm;
			kiln_anatomy_base_test_helpers::measure_ring_smoothness(&mc, "forearm", true, 0.534, &r_farm, &g_farm);
			test::ge(r_farm, 0.90);
			test::le(g_farm, max_gap_limit);

			double r_thigh;
			double g_thigh;
			kiln_anatomy_base_test_helpers::measure_ring_smoothness(&mc, "thigh", false, 0.663, &r_thigh, &g_thigh);
			test::ge(r_thigh, 0.90);
			test::le(g_thigh, max_gap_limit);

			double r_shin;
			double g_shin;
			kiln_anatomy_base_test_helpers::measure_ring_smoothness(&mc, "shin", false, 0.257, &r_shin, &g_shin);
			test::ge(r_shin, 0.90);
			test::le(g_shin, max_gap_limit);
		}
	}
}

fn void test_anime_face_smooth_loops_and_brows()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		HeadBaseParams p_real = mesh::default_head_base_params();
		p_real.subdivs = 1;
		PolyMesh m_real = mesh::build_head_base(p_real, allocator: &tracker)!!;
		defer m_real.free();

		// Subdivs 1 and 2 on ANIME head: watertight, zero eyeball poke-through, slimmer brows, preserved tags.
		for (int sub = 1; sub <= 2; sub++)
		{
			HeadBaseParams p_an = mesh::default_head_base_params();
			p_an.style = ANIME;
			p_an.eye_size = 1.45;
			p_an.eye_height = 1.35;
			p_an.iris_size = 1.30;
			p_an.chin_taper = 0.60;
			p_an.subdivs = sub;

			PolyMesh m_an = mesh::build_head_base(p_an, allocator: &tracker)!!;
			defer m_an.free();
			kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&m_an, 3, "smooth_anime_head");
			kiln_anatomy_base_test_helpers::assert_x_symmetric(&m_an, "smooth_anime_head");
			kiln_anatomy_base_test_helpers::assert_zero_eyeball_poke_through(&m_an, "smooth_anime_head");

			sz expected_brows = sub == 1 ? (sz)16 : (sz)64;
			test::eq(kiln_anatomy_base_test_helpers::count_tagged_faces(&m_an, "brows"), expected_brows);

			if (sub == 1)
			{
				// Compare brow strip slimness at matched eye_size = 1.0 (both cage subdivs=0 and Catmull-Clark subdivs=1).
				HeadBaseParams p_r0_cmp = mesh::default_head_base_params();
				p_r0_cmp.subdivs = 0;
				PolyMesh m_r0_cmp = mesh::build_head_base(p_r0_cmp, allocator: &tracker)!!;
				defer m_r0_cmp.free();

				HeadBaseParams p_a0_cmp = p_r0_cmp;
				p_a0_cmp.style = ANIME;
				PolyMesh m_a0_cmp = mesh::build_head_base(p_a0_cmp, allocator: &tracker)!!;
				defer m_a0_cmp.free();

				double brow_h_r0 = kiln_anatomy_base_test_helpers::region_y_span_near_x(&m_r0_cmp, "brows", 0.0325, 0.005);
				double brow_h_a0 = kiln_anatomy_base_test_helpers::region_y_span_near_x(&m_a0_cmp, "brows", 0.0325, 0.005);
				test::lt(brow_h_a0, brow_h_r0 * 0.58);

				HeadBaseParams p_an_std = mesh::default_head_base_params();
				p_an_std.style = ANIME;
				p_an_std.subdivs = 1;
				PolyMesh m_an_std = mesh::build_head_base(p_an_std, allocator: &tracker)!!;
				defer m_an_std.free();

				Vec3d eye_c_std = kiln_anatomy_base_test_helpers::region_centroid_half_x(&m_an_std, "eye_iris", true);
				double brow_h_real = kiln_anatomy_base_test_helpers::region_y_span_near_x(&m_real, "brows", 0.0325, 0.005);
				double brow_h_an = kiln_anatomy_base_test_helpers::region_y_span_near_x(&m_an_std, "brows", eye_c_std.x, 0.005);
				test::lt(brow_h_an, brow_h_real * 0.85);
			}
		}

		// Verify anime nostril inset lies flush (much less Z pocket depth than realistic mode).
		HeadBaseParams p_r0 = mesh::default_head_base_params();
		p_r0.subdivs = 0;
		PolyMesh m_r0 = mesh::build_head_base(p_r0, allocator: &tracker)!!;
		defer m_r0.free();

		HeadBaseParams p_a0 = p_r0;
		p_a0.style = ANIME;
		PolyMesh m_a0 = mesh::build_head_base(p_a0, allocator: &tracker)!!;
		defer m_a0.free();

		// In Surgery 1, the inner nostril quad vertices lie strictly inside the nose region with 0.007 < x < 0.017 and -0.029 < y < -0.018.
		// Measure how much further back (-Z) the inner nostril medial edge sits relative to the outer medial edge in REALISTIC vs ANIME.
		double real_min_z = 1e9;
		double anime_min_z = 1e9;
		@pool()
		{
			List {sz} nr = mesh::select_faces(&m_r0, mesh::make_tag_selector("nose")!!, tmem);
			foreach (fi : nr)
			{
				foreach (vi : m_r0.face_indices(fi))
				{
					Vec3d v = m_r0.verts[vi];
					if (v.x > 0.009 && v.x < 0.018 && v.y > -0.030 && v.y < -0.016)
					{
						if (v.z < real_min_z) real_min_z = v.z;
					}
				}
			}
			List {sz} na = mesh::select_faces(&m_a0, mesh::make_tag_selector("nose")!!, tmem);
			foreach (fi : na)
			{
				foreach (vi : m_a0.face_indices(fi))
				{
					Vec3d v = m_a0.verts[vi];
					if (v.x > 0.009 && v.x < 0.018 && v.y > -0.030 && v.y < -0.016)
					{
						if (v.z < anime_min_z) anime_min_z = v.z;
					}
				}
			}
		};
		test::gt(anime_min_z, real_min_z + 0.0010);

		// JRPG humanoid at subdivs = 1 and 2 passes zero eyeball poke-through & manifold invariants.
		for (int sub = 1; sub <= 2; sub++)
		{
			HumanoidBaseParams p_jrpg = mesh::humanoid_base_for_archetype(JRPG);
			p_jrpg.subdivs = sub;
			PolyMesh m_jrpg = mesh::build_humanoid_base(p_jrpg, allocator: &tracker)!!;
			defer m_jrpg.free();
			kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&m_jrpg, 3, "jrpg_smooth_sub");
			kiln_anatomy_base_test_helpers::assert_x_symmetric(&m_jrpg, "jrpg_smooth_sub");
			kiln_anatomy_base_test_helpers::assert_zero_eyeball_poke_through(&m_jrpg, "jrpg_smooth_sub");
		}
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}





fn void test_head_feature_loop_density_and_topology()
{
	HeadBaseParams p = mesh::default_head_base_params();
	p.subdivs = 0;
	p.include_eyes = false;
	PolyMesh h = mesh::build_head_base(p)!!;
	defer h.free();

	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&h, 1, "head_feature_density");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&h, "head_feature_density");
	MeshInvariants inv = mesh::check_invariants(&h);
	test::eq(inv.watertight, true);
	test::eq(inv.non_manifold_edges, (sz)0);
	test::eq(inv.degenerate_faces, (sz)0);

	// Expanded face grid with explicit orbital, lip, alar, and pinna feature loops.
	test::ge(h.faces.len(), (sz)550);
	test::ge(h.verts.len(), (sz)550);
	test::ge(kiln_anatomy_base_test_helpers::count_tagged_vertices(&h, "face"), (sz)190);
	test::eq(kiln_anatomy_base_test_helpers::count_tagged_faces(&h, "brows"), (sz)4);
	test::ge(kiln_anatomy_base_test_helpers::count_tagged_faces(&h, "nose"), (sz)48);
	test::ge(kiln_anatomy_base_test_helpers::count_tagged_faces(&h, "lips"), (sz)40);
	test::ge(kiln_anatomy_base_test_helpers::count_tagged_vertices(&h, "lips"), (sz)48);
	test::ge(kiln_anatomy_base_test_helpers::count_tagged_faces(&h, "eyelids"), (sz)100);
	test::ge(kiln_anatomy_base_test_helpers::count_tagged_vertices(&h, "eyelids"), (sz)112);
	test::ge(kiln_anatomy_base_test_helpers::count_tagged_faces(&h, "ears"), (sz)48);
	test::ge(kiln_anatomy_base_test_helpers::count_tagged_vertices(&h, "ears"), (sz)60);

	String[8] tags = { "face", "brows", "nose", "lips", "eyelids", "ears", "scalp", "neck" };
	foreach (tag : tags)
	{
		test::gt(kiln_anatomy_base_test_helpers::count_tagged_faces(&h, tag), (sz)0);
	}

	// The sculpted nose projects past the surrounding facial plane.
	Aabb3d nose_box = mesh::region_aabb(&h, mesh::make_tag_selector("nose")!!);
	Aabb3d face_box = mesh::region_aabb(&h, mesh::make_tag_selector("face")!!);
	test::gt(nose_box.max.z, face_box.max.z + 0.005);
}

fn void test_foot_five_toes_arch_and_topology()
{
	HumanoidBaseParams p = mesh::default_humanoid_base_params();
	p.subdivs = 0;
	p.head.include_eyes = false;
	PolyMesh m = mesh::build_humanoid_base(p)!!;
	defer m.free();

	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&m, 1, "foot_five_toes");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&m, "foot_five_toes");

	Aabb3d fb = mesh::region_aabb(&m, mesh::make_tag_selector("foot")!!);
	test::gt(fb.size().z, 0.24);
	test::gt(fb.size().y, 0.075);
	test::lt(math::abs(fb.min.y), 1e-5);
	test::ge(kiln_anatomy_base_test_helpers::count_tagged_faces(&m, "foot"), (sz)140);

	// Ahead of the toe bases the right foot resolves into five separate toe tubes.
	double toe_cut = fb.max.z - 0.18 * fb.size().z;
	test::eq(kiln_anatomy_base_test_helpers::count_forward_components(&m, "foot", true, toe_cut), (sz)5);
	test::gt(kiln_anatomy_base_test_helpers::right_foot_arch_gap(&m), 0.005);

	// Scaled feet keep the same five-toe topology.
	p.foot_scale = 1.45;
	PolyMesh ms = mesh::build_humanoid_base(p)!!;
	defer ms.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&ms, 1, "foot_five_toes_scaled");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&ms, "foot_five_toes_scaled");
	Aabb3d fbs = mesh::region_aabb(&ms, mesh::make_tag_selector("foot")!!);
	double toe_cut_s = fbs.max.z - 0.18 * fbs.size().z;
	test::eq(kiln_anatomy_base_test_helpers::count_forward_components(&ms, "foot", true, toe_cut_s), (sz)5);
}

fn void test_hand_finger_ring_density_and_tip_pads()
{
	HandBaseParams p = mesh::default_hand_base_params();
	p.subdivs = 0;
	p.curl = 0.0;
	PolyMesh h = mesh::build_hand_base(p)!!;
	defer h.free();

	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&h, 1, "hand_ring_density");
	Aabb3d box = h.aabb();
	test::ge(box.max.x, 0.180);
	test::le(box.max.x, 0.196);

	String[4] fingers = { "index", "middle", "ring", "pinky" };
	foreach (tag : fingers)
	{
		test::ge(kiln_anatomy_base_test_helpers::count_tagged_faces(&h, tag), (sz)24);
		test::ge(kiln_anatomy_base_test_helpers::count_tagged_vertices(&h, tag), (sz)26);
	}
	test::ge(kiln_anatomy_base_test_helpers::count_tagged_vertices(&h, "thumb"), (sz)20);
}

fn void test_torso_surface_anatomy_hints()
{
	HumanoidBaseParams base = mesh::default_humanoid_base_params();
	base.subdivs = 0;
	base.head.include_eyes = false;
	base.build = 0.8;
	base.heavy = 0.2;

	HumanoidBaseParams smooth = base;
	smooth.muscle_tone = 0.0;
	PolyMesh ms = mesh::build_humanoid_base(smooth)!!;
	defer ms.free();
	HumanoidBaseParams toned = base;
	toned.muscle_tone = 1.0;
	PolyMesh mt = mesh::build_humanoid_base(toned)!!;
	defer mt.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&ms, 1, "torso_smooth_hints");
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mt, 1, "torso_toned_hints");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&mt, "torso_toned_hints");

	Aabb3d cs = mesh::region_aabb(&ms, mesh::make_tag_selector("chest")!!);
	Aabb3d ct = mesh::region_aabb(&mt, mesh::make_tag_selector("chest")!!);
	test::gt(ct.max.z, cs.max.z + 0.002);

	HumanoidBaseParams nf = mesh::default_humanoid_base_params();
	nf.subdivs = 0;
	nf.head.include_eyes = false;
	PolyMesh mnf = mesh::build_humanoid_base(nf)!!;
	defer mnf.free();
	HumanoidBaseParams fem = nf;
	fem.feminine = 0.9;
	PolyMesh mf = mesh::build_humanoid_base(fem)!!;
	defer mf.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mf, 1, "torso_feminine_glutes");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&mf, "torso_feminine_glutes");
	Aabb3d pnf = mesh::region_aabb(&mnf, mesh::make_tag_selector("pelvis")!!);
	Aabb3d pf = mesh::region_aabb(&mf, mesh::make_tag_selector("pelvis")!!);
	test::lt(pf.min.z, pnf.min.z - 0.005);
}

fn void test_anatomy_base_extreme_parameter_bounds()
{
	HeadBaseParams hp = mesh::default_head_base_params();
	hp.subdivs = 0;
	hp.ear_scale = 2.2;
	hp.ear_style = GOBLIN;
	hp.head_w = 0.5;
	hp.head_h = 1.8;
	hp.head_d = 0.5;
	hp.jaw_w = 0.4;
	hp.brow = -0.5;
	hp.cheekbones = -1.0;
	hp.nose_len = 0.4;
	hp.nose_w = 0.5;
	hp.lip_fullness = 0.3;
	hp.mouth_w = 0.5;
	hp.eye_spacing = 0.7;
	hp.eye_tilt = -25.0;
	hp.eye_depth = 1.0;
	hp.eye_height = 0.4;
	hp.iris_size = 0.4;
	hp.chin_taper = -1.0;
	hp.eye_y = -1.0;
	hp.nose_y = 1.0;
	hp.mouth_y = -1.0;
	PolyMesh h = mesh::build_head_base(hp)!!;
	defer h.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&h, 3, "head_extreme_bounds");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&h, "head_extreme_bounds");

	HandBaseParams hnd = mesh::default_hand_base_params();
	hnd.subdivs = 0;
	hnd.curl = 1.2;
	hnd.spread = 1.2;
	hnd.finger_len = 2.0;
	hnd.thick = 2.2;
	PolyMesh hm = mesh::build_hand_base(hnd)!!;
	defer hm.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&hm, 1, "hand_extreme_bounds");

	HumanoidBaseParams hp2 = mesh::default_humanoid_base_params();
	hp2.subdivs = 0;
	hp2.head.include_eyes = false;
	hp2.foot_scale = 2.8;
	hp2.limb_thick = 2.5;
	hp2.ankle_thick = 2.5;
	hp2.muscle_tone = 1.0;
	PolyMesh m = mesh::build_humanoid_base(hp2)!!;
	defer m.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&m, 1, "body_extreme_bounds");
	kiln_anatomy_base_test_helpers::assert_x_symmetric(&m, "body_extreme_bounds");
	Aabb3d fb = mesh::region_aabb(&m, mesh::make_tag_selector("foot")!!);
	double cut = fb.max.z - 0.18 * fb.size().z;
	test::eq(kiln_anatomy_base_test_helpers::count_forward_components(&m, "foot", true, cut), (sz)5);
}

fn void test_v3_modern_quad_budgets_and_topology_density()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		// Base and subdivs=1 budgets for humanoid_base, hand_base, head_base.
		HumanoidBaseParams hp0 = mesh::default_humanoid_base_params();
		hp0.subdivs = 0;
		PolyMesh b0 = mesh::build_humanoid_base(hp0, allocator: &tracker)!!;
		defer b0.free();

		HumanoidBaseParams hp1 = hp0;
		hp1.subdivs = 1;
		PolyMesh b1 = mesh::build_humanoid_base(hp1, allocator: &tracker)!!;
		defer b1.free();

		kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&b0, 3, "v3_body_sub0");
		kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&b1, 3, "v3_body_sub1");
		kiln_anatomy_base_test_helpers::assert_x_symmetric(&b0, "v3_body_sub0");
		kiln_anatomy_base_test_helpers::assert_x_symmetric(&b1, "v3_body_sub1");

		test::ge(b0.faces.len(), (sz)2500);
		test::le(b0.faces.len(), (sz)3200);
		test::ge(b1.faces.len(), (sz)8000);
		test::le(b1.faces.len(), (sz)16000);
		test::eq(b1.faces.len(), b0.faces.len() * (sz)4);

		// 24-column torso circumference on base mesh (`subdivs=0`).
		HumanoidBaseParams tp = hp0;
		tp.pose = TPOSE;
		tp.head.include_eyes = false;
		PolyMesh bt = mesh::build_humanoid_base(tp, allocator: &tracker)!!;
		defer bt.free();
		kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&bt, 1, "v3_tpose_sub0");

		// Single waist ring around `y = 1.11m` has 24 unique torso columns (`[1.105, 1.135]`).
		test::eq(kiln_anatomy_base_test_helpers::count_unique_verts_in_band(&bt, "abdomen", false, false, 1.105, 1.135), (sz)24);
		// Single 12-sided limb rings (`upper_arm` st=4, `forearm` st=9, `thigh` st=1, `shin` st=11) at subdivs=0.
		test::eq(kiln_anatomy_base_test_helpers::count_unique_verts_in_band(&bt, "upper_arm", true, true, 0.336, 0.352), (sz)12);
		test::eq(kiln_anatomy_base_test_helpers::count_unique_verts_in_band(&bt, "forearm", true, true, 0.526, 0.542), (sz)12);
		test::eq(kiln_anatomy_base_test_helpers::count_unique_verts_in_band(&bt, "thigh", true, false, 0.656, 0.670), (sz)12);
		test::eq(kiln_anatomy_base_test_helpers::count_unique_verts_in_band(&bt, "shin", true, false, 0.250, 0.264), (sz)12);

		// Seamless 24->18 neck bridge + 6-col 2-segment toe foot density.
		test::ge(kiln_anatomy_base_test_helpers::count_tagged_faces(&b0, "neck"), (sz)90);
		test::ge(kiln_anatomy_base_test_helpers::count_tagged_faces(&b0, "foot"), (sz)220);

		// Refined hand: 12-vert wrist + extra thumb station + palm hollow/pads.
		HandBaseParams ha0 = mesh::default_hand_base_params();
		ha0.subdivs = 0;
		PolyMesh mha0 = mesh::build_hand_base(ha0, allocator: &tracker)!!;
		defer mha0.free();
		HandBaseParams ha1 = ha0;
		ha1.subdivs = 1;
		PolyMesh mha1 = mesh::build_hand_base(ha1, allocator: &tracker)!!;
		defer mha1.free();

		kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mha0, 1, "v3_hand_sub0");
		kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mha1, 1, "v3_hand_sub1");
		test::eq(kiln_anatomy_base_test_helpers::count_unique_verts_in_band(&mha0, "wrist", false, true, -0.004, 0.004), (sz)12);
		test::ge(kiln_anatomy_base_test_helpers::count_tagged_faces(&mha0, "thumb"), (sz)24);
		test::ge(kiln_anatomy_base_test_helpers::count_tagged_vertices(&mha0, "thumb"), (sz)26);
		test::ge(kiln_anatomy_base_test_helpers::count_tagged_faces(&mha0, "palm"), (sz)28);
		test::eq(mha1.faces.len(), mha0.faces.len() * (sz)4);

		// Unchanged head topology budgets remain exact and clean.
		HeadBaseParams hd0 = mesh::default_head_base_params();
		hd0.subdivs = 0;
		PolyMesh mhd0 = mesh::build_head_base(hd0, allocator: &tracker)!!;
		defer mhd0.free();
		HeadBaseParams hd1 = hd0;
		hd1.subdivs = 1;
		PolyMesh mhd1 = mesh::build_head_base(hd1, allocator: &tracker)!!;
		defer mhd1.free();
		kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mhd0, 3, "v3_head_sub0");
		kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&mhd1, 3, "v3_head_sub1");
		test::eq(mhd1.faces.len(), mhd0.faces.len() * (sz)4);
	}
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_v3_anatomical_sculpt_reliefs_and_folds()
{
	HumanoidBaseParams p = mesh::default_humanoid_base_params();
	p.muscle_tone = 1.0;
	p.build = 0.60;
	p.head.include_eyes = false;
	p.subdivs = 0;
	PolyMesh m0 = mesh::build_humanoid_base(p)!!;
	defer m0.free();

	p.subdivs = 1;
	PolyMesh m1 = mesh::build_humanoid_base(p)!!;
	defer m1.free();

	kiln_anatomy_base_test_helpers::assert_zero_body_subtri_folds(&m0, "v3_musc_sub0");
	kiln_anatomy_base_test_helpers::assert_zero_body_subtri_folds(&m1, "v3_musc_sub1");

	// Verify midline sternal furrow between left/right pectoral columns and spinal furrow between scapulae.
	double z_sternum = 1e9;
	double z_pec = -1e9;
	double z_spine = -1e9;
	double z_scapula = 1e9;
	Vec3d v_med = { 1e9, 0.0, 0.0 };
	Vec3d v_lat = { -1e9, 0.0, 0.0 };
	@pool()
	{
		FaceSelector chest_sel = mesh::make_tag_selector("chest")!!;
		foreach (fi : mesh::select_faces(&m1, chest_sel, tmem))
		{
			foreach (vi : m1.face_indices(fi))
			{
				Vec3d v = m1.verts[vi];
				if (v.y >= 1.24 && v.y <= 1.34)
				{
					if (v.z > 0.0 && math::abs(v.x) < 0.008 && v.z < z_sternum) z_sternum = v.z;
					if (v.z > 0.0 && v.x >= 0.045 && v.x <= 0.095 && v.z > z_pec) z_pec = v.z;
					if (v.z < 0.0 && math::abs(v.x) < 0.008 && v.z > z_spine) z_spine = v.z;
					if (v.z < 0.0 && v.x >= 0.050 && v.x <= 0.115 && v.z < z_scapula) z_scapula = v.z;
				}
			}
		}

		// Verify asymmetric ankle malleoli (medial tip higher and more anterior than lateral tip on right ankle).
		FaceSelector shin_sel = mesh::make_tag_selector("shin")!!;
		foreach (fi : mesh::select_faces(&m0, shin_sel, tmem))
		{
			foreach (vi : m0.face_indices(fi))
			{
				Vec3d v = m0.verts[vi];
				if (v.x > 0.0 && v.y >= 0.075 && v.y <= 0.092)
				{
					if (v.x < v_med.x) v_med = v;
					if (v.x > v_lat.x) v_lat = v;
				}
			}
		}
	};
	test::gt(z_pec, z_sternum + 0.006);
	test::gt(z_spine, z_scapula + 0.006);
	test::gt(v_med.y, v_lat.y + 0.002);
	test::gt(v_med.z, v_lat.z + 0.002);

	// Smooth stylized body (`muscle_tone = 0.0`) remains clean, manifold, and fold-free at subdivs=1.
	HumanoidBaseParams ps = mesh::default_humanoid_base_params();
	ps.muscle_tone = 0.0;
	ps.subdivs = 1;
	PolyMesh ms = mesh::build_humanoid_base(ps)!!;
	defer ms.free();
	kiln_anatomy_base_test_helpers::assert_all_quads_and_manifold(&ms, 3, "v3_smooth_sub1");
	kiln_anatomy_base_test_helpers::assert_zero_body_subtri_folds(&ms, "v3_smooth_sub1");
}
