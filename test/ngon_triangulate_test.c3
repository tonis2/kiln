module kiln::ngon_triangulate_test;

import std::collections::map;
import std::core::mem;
import std::core::mem::allocators;
import std::core::test;
import std::io;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;
import kiln::tex;

// --- Local geometry verification helpers ---

fn ulong dir_edge_key(sz a, sz b) @local @inline
{
	return ((ulong)(uint)a << 32) | (ulong)(uint)b;
}

fn double tri_min_angle_deg_2d(Vec2d a, Vec2d b, Vec2d c) @local
{
	Vec2d[3] p = { a, b, c };
	double min_ang = 180.0;
	for (sz i = 0; i < 3; i++)
	{
		Vec2d u = p[(i + 1) % 3] - p[i];
		Vec2d v = p[(i + 2) % 3] - p[i];
		double lu = math::sqrt(u.dot(u));
		double lv = math::sqrt(v.dot(v));
		if (lu <= 0.0 || lv <= 0.0) return 0.0;
		double cos_a = math::clamp(u.dot(v) / (lu * lv), -1.0, 1.0);
		double deg = kmath::rad_to_deg(math::acos(cos_a));
		if (deg < min_ang) min_ang = deg;
	}
	return min_ang;
}

fn bool tri_separates_2d(Vec2d a0, Vec2d a1, Vec2d a2, Vec2d b0, Vec2d b1, Vec2d b2) @local
{
	Vec2d[3] ta = { a0, a1, a2 };
	Vec2d[3] tb = { b0, b1, b2 };
	double area2 = kmath::orient2d(a0, a1, a2);
	double sign = area2 < 0.0 ? -1.0 : 1.0;

	for (sz e = 0; e < 3; e++)
	{
		Vec2d p = ta[e];
		Vec2d q = ta[(e + 1) % 3];
		double nx = (q.y - p.y) * sign;
		double ny = -(q.x - p.x) * sign;
		bool all_out = true;
		foreach (v : tb)
		{
			if ((v.x - p.x) * nx + (v.y - p.y) * ny < -1e-11)
			{
				all_out = false;
				break;
			}
		}
		if (all_out) return true;
	}
	return false;
}

fn bool tris_interior_overlap_2d(Vec2d a0, Vec2d a1, Vec2d a2, Vec2d b0, Vec2d b1, Vec2d b2) @local
{
	if (tri_separates_2d(a0, a1, a2, b0, b1, b2)) return false;
	if (tri_separates_2d(b0, b1, b2, a0, a1, a2)) return false;
	return true;
}

fn double shoelace_area_2d(Vec2d[] pts) @local
{
	double a2 = 0.0;
	for (sz i = 0; i < pts.len; i++)
	{
		Vec2d p = pts[i];
		Vec2d q = pts[(i + 1) % pts.len];
		a2 += p.x * q.y - p.y * q.x;
	}
	return 0.5 * a2;
}

// Lift 2D CCW points into an arbitrarily rotated/translated 3D plane (returned normal is unit outward).
fn void lift_2d_to_3d(
	Vec2d[] pts2,
	Vec3d origin,
	Vec3d u_axis,
	Vec3d v_axis,
	Vec3d[] out_verts,
	uint[] out_loop,
	Vec3d* out_normal) @local
{
	Vec3d u = kmath::vec3d_safe_norm(u_axis);
	Vec3d n = kmath::vec3d_safe_norm(u.cross(v_axis));
	Vec3d v = kmath::vec3d_safe_norm(n.cross(u));
	*out_normal = n;
	for (sz i = 0; i < pts2.len; i++)
	{
		out_verts[i] = origin + u * pts2[i].x + v * pts2[i].y;
		out_loop[i] = (uint)i;
	}
}

// Thoroughly validate a face triangulation: count, bounds, strictly positive area, exact total area,
// zero pairwise interior overlap, exact 2-manifold edge pairing, and zero-normal determinism.
fn void verify_polygon_triangulation(
	Vec2d[] pts2,
	Vec3d[] verts3,
	uint[] loop,
	Vec3d normal,
	bool allow_zero_area = false) @local => @pool()
{
	sz n = loop.len;
	sz expected = n - 2;
	sz[3][] tris = alloc::new_array(tmem, sz[3], expected);
	sz[3][] tris_auto = alloc::new_array(tmem, sz[3], expected);

	sz count = mesh::triangulate_face_corners(verts3, loop, normal, tris);
	sz count_auto = mesh::triangulate_face_corners(verts3, loop, { 0, 0, 0 }, tris_auto);
	test::eq(count, expected);
	test::eq(count_auto, expected);

	// Caller-supplied normal and zero-normal Newell fallback must produce bit-identical triangles.
	for (sz i = 0; i < expected; i++)
	{
		test::eq(tris[i][0], tris_auto[i][0]);
		test::eq(tris[i][1], tris_auto[i][1]);
		test::eq(tris[i][2], tris_auto[i][2]);
	}

	double exact_area = shoelace_area_2d(pts2);
	test::gt(exact_area, 0.0);

	double sum_area_3d = 0.0;
	double sum_area_2d = 0.0;
	HashMap {ulong, int} dir_edges;
	dir_edges.tinit(expected * 4 + 8);

	for (sz i = 0; i < expected; i++)
	{
		sz[3] t = tris[i];
		test::ge(t[0], (sz)0);
		test::lt(t[0], n);
		test::ge(t[1], (sz)0);
		test::lt(t[1], n);
		test::ge(t[2], (sz)0);
		test::lt(t[2], n);
		test::ne(t[0], t[1]);
		test::ne(t[1], t[2]);
		test::ne(t[2], t[0]);

		Vec3d p0 = verts3[loop[t[0]]];
		Vec3d p1 = verts3[loop[t[1]]];
		Vec3d p2 = verts3[loop[t[2]]];
		double signed_3d = 0.5 * (p1 - p0).cross(p2 - p0).dot(normal);
		double signed_2d = 0.5 * kmath::orient2d(pts2[t[0]], pts2[t[1]], pts2[t[2]]);

		if (allow_zero_area)
		{
			test::ge(signed_3d, -1e-12);
			test::ge(signed_2d, 0.0);
		}
		else
		{
			test::gt(signed_3d, 0.0);
			test::gt(signed_2d, 0.0);
		}
		sum_area_3d += signed_3d;
		sum_area_2d += signed_2d;

		for (sz e = 0; e < 3; e++)
		{
			sz a = t[e];
			sz b = t[(e + 1) % 3];
			ulong dk = dir_edge_key(a, b);
			int prev = dir_edges.get(dk) ?? 0;
			test::eq(prev, 0);
			dir_edges.set(dk, 1);
		}
	}

	test::eq_approx(sum_area_3d, exact_area, delta: 1e-8);
	test::eq_approx(sum_area_2d, exact_area, delta: 1e-8);

	// Zero pairwise interior overlap across all triangles.
	for (sz i = 0; i < expected; i++)
	{
		sz[3] ti = tris[i];
		for (sz j = i + 1; j < expected; j++)
		{
			sz[3] tj = tris[j];
			bool overlap = tris_interior_overlap_2d(
				pts2[ti[0]], pts2[ti[1]], pts2[ti[2]],
				pts2[tj[0]], pts2[tj[1]], pts2[tj[2]]);
			test::eq(overlap, false);
		}
	}

	// Exact polygon boundary edges appear once; every internal diagonal has an exact opposite twin.
	for (sz i = 0; i < n; i++)
	{
		sz next = (i + 1) % n;
		test::eq(dir_edges.get(dir_edge_key(i, next)) ?? 0, 1);
		test::eq(dir_edges.get(dir_edge_key(next, i)) ?? 0, 0);
	}
	sz boundary_edges = 0;
	for (sz i = 0; i < expected; i++)
	{
		sz[3] t = tris[i];
		for (sz e = 0; e < 3; e++)
		{
			sz a = t[e];
			sz b = t[(e + 1) % 3];
			int twin = dir_edges.get(dir_edge_key(b, a)) ?? 0;
			if (twin == 0)
			{
				boundary_edges++;
			}
			else
			{
				test::eq(twin, 1);
			}
		}
	}
	test::eq(boundary_edges, n);
}

// Build a watertight concave L-shaped extruded PolyMesh with single-face concave 6-gon front/back caps.
// Vertex 0 on the +Z front cap is placed at (2, 0) so a naive vertex-0 fan would invert and cross the notch.
fn PolyMesh make_single_face_concave_l_mesh(Allocator allocator) @local
{
	PolyMesh m;
	m.init(allocator);

	// Front ring at z = +0.5 (CCW viewed from +Z): 2x2 square with 1x1 upper-right cutout.
	// Area of each L-cap = 3.0 m^2, perimeter = 8.0 m, depth = 1.0 m -> volume = 3.0 m^3, area = 14.0 m^2.
	Vec2d[6] ring = {
		{ 2.0, 0.0 }, // 0 (fan from here shoots across the empty notch!)
		{ 2.0, 1.0 }, // 1
		{ 1.0, 1.0 }, // 2 (reflex corner)
		{ 1.0, 2.0 }, // 3
		{ 0.0, 2.0 }, // 4
		{ 0.0, 0.0 }, // 5
	};

	for (sz i = 0; i < 6; i++) m.add_vert({ ring[i].x, ring[i].y, 0.5 });
	for (sz i = 0; i < 6; i++) m.add_vert({ ring[i].x, ring[i].y, -0.5 });

	// Single concave 6-gon front (+Z) and back (-Z) faces.
	m.add_face({ 0, 1, 2, 3, 4, 5 });
	m.add_face({ 11, 10, 9, 8, 7, 6 });

	// Six rectangular perimeter quads (CCW outward).
	for (uint i = 0; i < 6; i++)
	{
		uint j = (i + 1) % 6;
		m.add_face({ i, 6 + i, 6 + j, j });
	}
	return m;
}

// --- Tests ---

fn void test_ngon_concave_quads_and_convex_quad_diagonals() @test
{
	// Fast paths: < 3 and == 3.
	Vec3d[3] tri_v = { { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 } };
	uint[2] deg_loop = { 0, 1 };
	uint[3] tri_loop = { 0, 1, 2 };
	sz[3][2] out_buf;
	test::eq(mesh::triangulate_face_corners(tri_v[..], deg_loop[..], { 0, 0, 1 }, out_buf[..]), (sz)0);
	test::eq(mesh::triangulate_face_corners(tri_v[..], tri_loop[..], { 0, 0, 1 }, out_buf[..]), (sz)1);
	test::eq(out_buf[0][0], (sz)0);
	test::eq(out_buf[0][1], (sz)1);
	test::eq(out_buf[0][2], (sz)2);

	// Concave dart / arrowhead in all 4 cyclic rotations, embedded in an arbitrary tilted 3D plane.
	Vec2d[4] dart_base = {
		{ 0.0, 0.0 },
		{ 2.0, 1.0 },
		{ 0.6, 0.5 }, // reflex vertex at base index 2
		{ 0.2, 2.0 },
	};
	for (sz rot = 0; rot < 4; rot++)
	{
		Vec2d[4] pts2;
		for (sz i = 0; i < 4; i++) pts2[i] = dart_base[(i + rot) % 4];
		Vec3d[4] verts3;
		uint[4] loop;
		Vec3d normal;
		lift_2d_to_3d(pts2[..], { 12.0, -7.0, 4.0 }, { 0.8, 0.4, -0.4 }, { -0.3, 0.9, 0.2 }, verts3[..], loop[..], &normal);

		verify_polygon_triangulation(pts2[..], verts3[..], loop[..], normal);

		// Reflex corner is at index `r = (2 + 4 - rot) % 4`; both output triangles must start at `r`.
		sz r = (2 + 4 - rot) % 4;
		sz[3][2] qtris;
		test::eq(mesh::triangulate_face_corners(verts3[..], loop[..], normal, qtris[..]), (sz)2);
		test::eq(qtris[0][0], r);
		test::eq(qtris[0][1], (r + 1) % 4);
		test::eq(qtris[0][2], (r + 2) % 4);
		test::eq(qtris[1][0], r);
		test::eq(qtris[1][1], (r + 2) % 4);
		test::eq(qtris[1][2], (r + 3) % 4);

		// Inverted face normal must flip 2D projection v-axis and yield the identical valid split.
		sz[3][2] qtris_inv;
		test::eq(mesh::triangulate_face_corners(verts3[..], loop[..], -normal, qtris_inv[..]), (sz)2);
		for (sz ti = 0; ti < 2; ti++)
		{
			test::eq(qtris_inv[ti][0], qtris[ti][0]);
			test::eq(qtris_inv[ti][1], qtris[ti][1]);
			test::eq(qtris_inv[ti][2], qtris[ti][2]);
		}
	}

	// Skewed convex diamond where diagonal (0, 2) is long (length 8) and (1, 3) is short (length 1):
	// Delaunay / max-min-angle must flip to diagonal (1, 3).
	Vec2d[4] diamond = {
		{ -4.0,  0.0 },
		{  0.0, -0.5 },
		{  4.0,  0.0 },
		{  0.0,  0.5 },
	};
	Vec3d[4] dverts;
	uint[4] dloop;
	Vec3d dnorm;
	lift_2d_to_3d(diamond[..], { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 }, dverts[..], dloop[..], &dnorm);
	sz[3][2] dtris;
	test::eq(mesh::triangulate_face_corners(dverts[..], dloop[..], dnorm, dtris[..]), (sz)2);
	test::eq(dtris[0][0], (sz)1);
	test::eq(dtris[0][1], (sz)2);
	test::eq(dtris[0][2], (sz)3);
	test::eq(dtris[1][0], (sz)1);
	test::eq(dtris[1][1], (sz)3);
	test::eq(dtris[1][2], (sz)0);
	double fan_min = math::min(
		tri_min_angle_deg_2d(diamond[0], diamond[1], diamond[2]),
		tri_min_angle_deg_2d(diamond[0], diamond[2], diamond[3]));
	double cdt_min = math::min(
		tri_min_angle_deg_2d(diamond[dtris[0][0]], diamond[dtris[0][1]], diamond[dtris[0][2]]),
		tri_min_angle_deg_2d(diamond[dtris[1][0]], diamond[dtris[1][1]], diamond[dtris[1][2]]));
	test::gt(cdt_min, fan_min * 1.9);

	// Rotated 3D rectangle (cocircular): ties break deterministically in favor of diagonal (0, 2).
	Vec2d[4] rect = { { 0.0, 0.0 }, { 3.0, 0.0 }, { 3.0, 1.5 }, { 0.0, 1.5 } };
	Vec3d[4] rverts;
	uint[4] rloop;
	Vec3d rnorm;
	lift_2d_to_3d(rect[..], { 5.0, 2.0, -3.0 }, { 0.6, 0.7, 0.3 }, { -0.5, 0.6, -0.6 }, rverts[..], rloop[..], &rnorm);
	sz[3][2] rtris;
	test::eq(mesh::triangulate_face_corners(rverts[..], rloop[..], rnorm, rtris[..]), (sz)2);
	test::eq(rtris[0][0], (sz)0);
	test::eq(rtris[0][1], (sz)1);
	test::eq(rtris[0][2], (sz)2);
	test::eq(rtris[1][0], (sz)0);
	test::eq(rtris[1][1], (sz)2);
	test::eq(rtris[1][2], (sz)3);
}

fn void test_ngon_concave_l_c_u_and_star_polygons() @test
{
	// 1. Concave L-shape (6 verts) with vertex 0 placed so fan shoots across the empty notch.
	Vec2d[6] l_shape = {
		{ 2.0, 0.0 },
		{ 2.0, 0.8 },
		{ 0.8, 0.8 },
		{ 0.8, 2.5 },
		{ 0.0, 2.5 },
		{ 0.0, 0.0 },
	};
	Vec3d[6] l_verts;
	uint[6] l_loop;
	Vec3d l_norm;
	lift_2d_to_3d(l_shape[..], { 0, 1, 0 }, { 1, 0, 0 }, { 0, 0, -1 }, l_verts[..], l_loop[..], &l_norm);
	verify_polygon_triangulation(l_shape[..], l_verts[..], l_loop[..], l_norm);

	// 2. Concave C-shape / U-shape (8 verts) with deep interior recess.
	Vec2d[8] u_shape = {
		{ 0.0, 0.0 },
		{ 3.0, 0.0 },
		{ 3.0, 2.5 },
		{ 2.2, 2.5 },
		{ 2.2, 0.7 },
		{ 0.8, 0.7 },
		{ 0.8, 2.5 },
		{ 0.0, 2.5 },
	};
	Vec3d[8] u_verts;
	uint[8] u_loop;
	Vec3d u_norm;
	lift_2d_to_3d(u_shape[..], { -4.0, 2.0, 3.0 }, { 0.7, -0.5, 0.5 }, { 0.4, 0.8, 0.2 }, u_verts[..], u_loop[..], &u_norm);
	verify_polygon_triangulation(u_shape[..], u_verts[..], u_loop[..], u_norm);

	// 3. 5-pointed star (10 verts, 5 alternating reflex vertices).
	Vec2d[10] star10;
	for (sz i = 0; i < 10; i++)
	{
		double ang = (double)i * (2.0 * math::PI / 10.0);
		double r = (i % 2 == 0) ? 2.0 : 0.75;
		star10[i] = { r * math::cos(ang), r * math::sin(ang) };
	}
	Vec3d[10] s_verts;
	uint[10] s_loop;
	Vec3d s_norm;
	lift_2d_to_3d(star10[..], { 1.0, 2.0, 3.0 }, { 0.3, 0.9, -0.2 }, { -0.8, 0.4, 0.3 }, s_verts[..], s_loop[..], &s_norm);
	verify_polygon_triangulation(star10[..], s_verts[..], s_loop[..], s_norm);

	// 4. Notched 12-vertex architectural plaque (multiple deep rectangular recesses).
	Vec2d[12] plaque = {
		{ 0.0, 0.0 },
		{ 1.0, 0.0 },
		{ 1.0, 0.6 },
		{ 2.0, 0.6 },
		{ 2.0, 0.0 },
		{ 3.0, 0.0 },
		{ 3.0, 2.0 },
		{ 2.0, 2.0 },
		{ 2.0, 1.4 },
		{ 1.0, 1.4 },
		{ 1.0, 2.0 },
		{ 0.0, 2.0 },
	};
	Vec3d[12] p_verts;
	uint[12] p_loop;
	Vec3d p_norm;
	lift_2d_to_3d(plaque[..], { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 }, p_verts[..], p_loop[..], &p_norm);
	verify_polygon_triangulation(plaque[..], p_verts[..], p_loop[..], p_norm);
}

fn void test_ngon_convex_delaunay_improves_min_angle() @test
{
	// 1. Elongated convex 12-gon (5:1 ellipse): fan creates thin cross-span slivers;
	// Lawson Delaunay edge flips strictly maximize minimum triangle angle.
	Vec2d[12] ellipse12;
	for (sz i = 0; i < 12; i++)
	{
		double ang = (double)i * (2.0 * math::PI / 12.0);
		ellipse12[i] = { 5.0 * math::cos(ang), 1.0 * math::sin(ang) };
	}
	Vec3d[12] e_verts;
	uint[12] e_loop;
	Vec3d e_norm;
	lift_2d_to_3d(ellipse12[..], { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 }, e_verts[..], e_loop[..], &e_norm);
	verify_polygon_triangulation(ellipse12[..], e_verts[..], e_loop[..], e_norm);

	sz[3][10] e_tris;
	test::eq(mesh::triangulate_face_corners(e_verts[..], e_loop[..], e_norm, e_tris[..]), (sz)10);

	double fan_min_e = 180.0;
	for (sz k = 1; k + 1 < 12; k++)
	{
		double a = tri_min_angle_deg_2d(ellipse12[0], ellipse12[k], ellipse12[k + 1]);
		if (a < fan_min_e) fan_min_e = a;
	}
	double cdt_min_e = 180.0;
	foreach (t : e_tris)
	{
		double a = tri_min_angle_deg_2d(ellipse12[t[0]], ellipse12[t[1]], ellipse12[t[2]]);
		if (a < cdt_min_e) cdt_min_e = a;
	}
	io::printfn("convex 12-gon (5:1 ellipse) min angle: fan=%.2f deg -> cdt=%.2f deg", fan_min_e, cdt_min_e);
	test::gt(cdt_min_e, fan_min_e * 2.5);

	// Verify Delaunay empty-circumcircle criterion across every internal diagonal of the 12-gon.
	for (sz i = 0; i < 10; i++)
	{
		for (sz j = i + 1; j < 10; j++)
		{
			for (sz ei = 0; ei < 3; ei++)
			{
				sz a = e_tris[i][ei];
				sz b = e_tris[i][(ei + 1) % 3];
				sz c = e_tris[i][(ei + 2) % 3];
				for (sz ej = 0; ej < 3; ej++)
				{
					if (e_tris[j][ej] == b && e_tris[j][(ej + 1) % 3] == a)
					{
						sz d = e_tris[j][(ej + 2) % 3];
						test::le(kmath::incircle2d(ellipse12[a], ellipse12[b], ellipse12[c], ellipse12[d]), 1e-9);
					}
				}
			}
		}
	}

	// 2. Elongated chamfered octagon (8m x 1m bar).
	Vec2d[8] oct8 = {
		{ 0.3, 0.0 },
		{ 7.7, 0.0 },
		{ 8.0, 0.3 },
		{ 8.0, 0.7 },
		{ 7.7, 1.0 },
		{ 0.3, 1.0 },
		{ 0.0, 0.7 },
		{ 0.0, 0.3 },
	};
	Vec3d[8] o_verts;
	uint[8] o_loop;
	Vec3d o_norm;
	lift_2d_to_3d(oct8[..], { 0, 0, 0 }, { 1, 0, 0 }, { 0, 0, -1 }, o_verts[..], o_loop[..], &o_norm);
	verify_polygon_triangulation(oct8[..], o_verts[..], o_loop[..], o_norm);

	sz[3][6] o_tris;
	test::eq(mesh::triangulate_face_corners(o_verts[..], o_loop[..], o_norm, o_tris[..]), (sz)6);

	double fan_min_o = 180.0;
	for (sz k = 1; k + 1 < 8; k++)
	{
		double a = tri_min_angle_deg_2d(oct8[0], oct8[k], oct8[k + 1]);
		if (a < fan_min_o) fan_min_o = a;
	}
	double cdt_min_o = 180.0;
	foreach (t : o_tris)
	{
		double a = tri_min_angle_deg_2d(oct8[t[0]], oct8[t[1]], oct8[t[2]]);
		if (a < cdt_min_o) cdt_min_o = a;
	}
	io::printfn("elongated octagon (8x1) min angle: fan=%.2f deg -> cdt=%.2f deg", fan_min_o, cdt_min_o);
	test::gt(cdt_min_o, fan_min_o * 3.0);

	// 3. Regular 12-gon (all vertices cocircular): clean termination without flip cycling.
	Vec2d[12] reg12;
	for (sz i = 0; i < 12; i++)
	{
		double ang = (double)i * (2.0 * math::PI / 12.0);
		reg12[i] = { math::cos(ang), math::sin(ang) };
	}
	Vec3d[12] r_verts;
	uint[12] r_loop;
	Vec3d r_norm;
	lift_2d_to_3d(reg12[..], { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 }, r_verts[..], r_loop[..], &r_norm);
	verify_polygon_triangulation(reg12[..], r_verts[..], r_loop[..], r_norm);

	// 4. Large 140-vertex concave wavy ring (exercises `n > 128` ear-clipping fast path + Lawson flips).
	Vec2d[140] wave140;
	for (sz i = 0; i < 140; i++)
	{
		double ang = (double)i * (2.0 * math::PI / 140.0);
		double r = 3.0 + 0.45 * math::sin(ang * 7.0);
		wave140[i] = { r * math::cos(ang), r * math::sin(ang) };
	}
	Vec3d[140] w_verts;
	uint[140] w_loop;
	Vec3d w_norm;
	lift_2d_to_3d(wave140[..], { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 }, w_verts[..], w_loop[..], &w_norm);
	verify_polygon_triangulation(wave140[..], w_verts[..], w_loop[..], w_norm);
}

fn void test_ngon_collinear_vertices_along_edges() @test
{
	// 1. Quad with a collinear midpoint on one edge (4 verts forming a split triangle).
	Vec2d[4] col4 = {
		{ 0.0, 0.0 },
		{ 1.0, 0.0 },
		{ 2.0, 0.0 },
		{ 1.0, 1.5 },
	};
	Vec3d[4] v4;
	uint[4] l4;
	Vec3d n4;
	lift_2d_to_3d(col4[..], { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 }, v4[..], l4[..], &n4);
	verify_polygon_triangulation(col4[..], v4[..], l4[..], n4);

	// 2. Square with 3 collinear vertices on the bottom edge and 2 on the top edge (9 verts total).
	Vec2d[9] col9 = {
		{ 0.0,  0.0 },
		{ 0.25, 0.0 },
		{ 0.5,  0.0 },
		{ 0.75, 0.0 },
		{ 1.0,  0.0 },
		{ 1.0,  1.0 },
		{ 0.66, 1.0 },
		{ 0.33, 1.0 },
		{ 0.0,  1.0 },
	};
	Vec3d[9] v9;
	uint[9] l9;
	Vec3d n9;
	lift_2d_to_3d(col9[..], { 3.0, -2.0, 7.0 }, { 0.7, 0.6, -0.3 }, { -0.4, 0.7, 0.5 }, v9[..], l9[..], &n9);
	verify_polygon_triangulation(col9[..], v9[..], l9[..], n9);

	// 3. Concave L-shape with collinear CSG/coplanar edge splits on outer and inner reflex walls (12 verts),
	// tilted in 3D so projection introduces ~1e-16 collinear floating-point jitter.
	Vec2d[12] col_l = {
		{ 0.0, 0.0 },
		{ 1.0, 0.0 },
		{ 2.0, 0.0 },
		{ 2.0, 0.5 },
		{ 2.0, 1.0 },
		{ 1.5, 1.0 },
		{ 1.0, 1.0 }, // reflex corner flanked by collinear points
		{ 1.0, 1.5 },
		{ 1.0, 2.0 },
		{ 0.5, 2.0 },
		{ 0.0, 2.0 },
		{ 0.0, 1.0 },
	};
	Vec3d[12] vl;
	uint[12] ll;
	Vec3d nl;
	lift_2d_to_3d(col_l[..], { -5.0, 3.0, 1.0 }, { 0.5, -0.7, 0.5 }, { 0.6, 0.6, 0.5 }, vl[..], ll[..], &nl);
	verify_polygon_triangulation(col_l[..], vl[..], ll[..], nl);

	// 4. Completely degenerate zero-area collinear 5-gon falls back cleanly to vertex-0 fan.
	Vec3d[5] deg5 = {
		{ 0.0, 0.0, 0.0 },
		{ 1.0, 0.0, 0.0 },
		{ 2.0, 0.0, 0.0 },
		{ 3.0, 0.0, 0.0 },
		{ 4.0, 0.0, 0.0 },
	};
	uint[5] deg_loop = { 0, 1, 2, 3, 4 };
	sz[3][3] deg_tris;
	test::eq(mesh::triangulate_face_corners(deg5[..], deg_loop[..], { 0, 0, 1 }, deg_tris[..]), (sz)3);
	for (sz k = 0; k < 3; k++)
	{
		test::eq(deg_tris[k][0], (sz)0);
		test::eq(deg_tris[k][1], k + 1);
		test::eq(deg_tris[k][2], k + 2);
	}
}

fn void test_ngon_concave_l_mesh_uv_triangulate_lint_bake_decimate_parity() @test
{
	PolyMesh m = make_single_face_concave_l_mesh(mem);
	defer m.free();
	m.smooth_shading = false;

	MeshInvariants inv = mesh::check_invariants(&m);
	test::eq(inv.ok, true);
	test::eq(inv.watertight, true);
	test::eq(inv.boundary_edges, (sz)0);
	test::eq(inv.non_manifold_edges, (sz)0);
	test::eq(inv.genus, 0);
	test::eq_approx(inv.surface_area, 14.0, delta: 1e-9);
	test::eq_approx(inv.volume, 3.0, delta: 1e-9);

	// Unwrap concave L-mesh into non-overlapping UVs.
	mesh::op_uv_unwrap(&m)!!;
	test::eq(m.uvs.len(), m.face_verts.len());

	// Triangulate and verify exact triangle count, zero inverted 3D/UV tris, and zero UV overlap.
	TriMesh tri = m.triangulate(mem);
	defer tri.free();
	sz tri_count = tri.indices.len() / 3;
	test::eq(tri_count, m.tri_count());
	test::eq(tri_count, (sz)20);

	// 1. Exact triangle-by-triangle parity between `PolyMesh.triangulate()` and `triangulate_face_corners`.
	double total_3d_area = 0.0;
	double total_uv_area = 0.0;
	sz out_ti = 0;
	sz[3][8] face_tris;
	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		Face f = m.faces[fi];
		uint[] loop = m.face_indices(fi);
		Vec3d fn_d = m.face_normal(fi);
		sz n_tris = mesh::triangulate_face_corners(m.verts.array_view(), loop, fn_d, face_tris[..]);
		test::eq(n_tris, f.count - 2);

		for (sz k = 0; k < n_tris; k++)
		{
			sz[3] lt = face_tris[k];
			uint i0 = tri.indices[out_ti * 3 + 0];
			uint i1 = tri.indices[out_ti * 3 + 1];
			uint i2 = tri.indices[out_ti * 3 + 2];

			Vec3f ep0 = kmath::vec3d_to_f(m.verts[loop[lt[0]]]);
			Vec3f ep1 = kmath::vec3d_to_f(m.verts[loop[lt[1]]]);
			Vec3f ep2 = kmath::vec3d_to_f(m.verts[loop[lt[2]]]);
			test::eq(tri.positions[i0], ep0);
			test::eq(tri.positions[i1], ep1);
			test::eq(tri.positions[i2], ep2);

			Vec2f eu0 = m.uvs[f.start + lt[0]];
			Vec2f eu1 = m.uvs[f.start + lt[1]];
			Vec2f eu2 = m.uvs[f.start + lt[2]];
			test::eq(tri.uvs[i0], eu0);
			test::eq(tri.uvs[i1], eu1);
			test::eq(tri.uvs[i2], eu2);

			// Strictly positive 3D area aligned with outward face normal.
			Vec3d p0 = kmath::vec3f_to_d(tri.positions[i0]);
			Vec3d p1 = kmath::vec3f_to_d(tri.positions[i1]);
			Vec3d p2 = kmath::vec3f_to_d(tri.positions[i2]);
			double a3 = 0.5 * (p1 - p0).cross(p2 - p0).dot(fn_d);
			test::gt(a3, 0.0);
			total_3d_area += a3;

			// Strictly positive UV area (no folded UV triangles).
			Vec2d u0 = { (double)tri.uvs[i0].x, (double)tri.uvs[i0].y };
			Vec2d u1 = { (double)tri.uvs[i1].x, (double)tri.uvs[i1].y };
			Vec2d u2 = { (double)tri.uvs[i2].x, (double)tri.uvs[i2].y };
			double auv = 0.5 * kmath::orient2d(u0, u1, u2);
			test::gt(auv, 0.0);
			total_uv_area += auv;

			out_ti++;
		}
	}
	test::eq(out_ti, tri_count);
	test::eq_approx(total_3d_area, 14.0, delta: 1e-4);

	// 2. Zero pairwise overlapping UV triangles across the entire triangulated mesh.
	for (sz a = 0; a < tri_count; a++)
	{
		Vec2f fa0 = tri.uvs[tri.indices[a * 3 + 0]];
		Vec2f fa1 = tri.uvs[tri.indices[a * 3 + 1]];
		Vec2f fa2 = tri.uvs[tri.indices[a * 3 + 2]];
		Vec2d da0 = { (double)fa0.x, (double)fa0.y };
		Vec2d da1 = { (double)fa1.x, (double)fa1.y };
		Vec2d da2 = { (double)fa2.x, (double)fa2.y };
		for (sz b = a + 1; b < tri_count; b++)
		{
			Vec2f fb0 = tri.uvs[tri.indices[b * 3 + 0]];
			Vec2f fb1 = tri.uvs[tri.indices[b * 3 + 1]];
			Vec2f fb2 = tri.uvs[tri.indices[b * 3 + 2]];
			Vec2d db0 = { (double)fb0.x, (double)fb0.y };
			Vec2d db1 = { (double)fb1.x, (double)fb1.y };
			Vec2d db2 = { (double)fb2.x, (double)fb2.y };
			test::eq(tris_interior_overlap_2d(da0, da1, da2, db0, db1, db2), false);
		}
	}

	// 3. Lint parity: collision mesh must NOT falsely intersect a probe box placed inside the empty
	// concave notch, and `uv_coverage` must match the exact non-overlapping UV triangle area sum.
	mesh::Scene scene;
	scene.init(mem);
	defer scene.free();
	scene.set_part("l_bracket", m.clone(mem));

	PolyMesh notch_probe = mesh::prim_box(0.5, 0.5, 0.5, mem)!!;
	mesh::op_move(&notch_probe, 1.5, 1.5, 0.0);
	scene.set_part("notch_probe", notch_probe);

	SceneLintReport rep = mesh::lint_scene(&scene);
	defer rep.free();
	test::eq_approx(rep.parts[0].uv_coverage, total_uv_area, delta: 1e-5);
	foreach (&iss : rep.issues)
	{
		test::ne(iss.code, "intersecting");
	}

	// 4. Baker occluder parity: `BakeOccluder` triangles match `PolyMesh.triangulate()` identically.
	mesh::Scene single_scene;
	single_scene.init(mem);
	defer single_scene.free();
	single_scene.set_part("l_bracket", m.clone(mem));

	tex::BakeOccluder occ;
	occ.init(&single_scene, allocator: mem);
	defer occ.free();
	test::eq(occ.tris.len(), tri_count);
	for (sz ti = 0; ti < tri_count; ti++)
	{
		Vec3f op0 = occ.verts[occ.tris[ti][0]];
		Vec3f op1 = occ.verts[occ.tris[ti][1]];
		Vec3f op2 = occ.verts[occ.tris[ti][2]];
		Vec3f tp0 = tri.positions[tri.indices[ti * 3 + 0]];
		Vec3f tp1 = tri.positions[tri.indices[ti * 3 + 1]];
		Vec3f tp2 = tri.positions[tri.indices[ti * 3 + 2]];
		test::eq(op0, tp0);
		test::eq(op1, tp1);
		test::eq(op2, tp2);
	}

	// 5. Decimation parity: decimating with `ratio = 1.0` converts the concave n-gon mesh into a
	// valid watertight triangulated mesh with identical volume and surface area.
	DecimateOptions dec_opts = mesh::default_decimate_options();
	dec_opts.ratio = 1.0;
	PolyMesh dec = mesh::op_decimate(&m, dec_opts, mem)!!;
	defer dec.free();
	MeshInvariants dec_inv = mesh::check_invariants(&dec);
	test::eq(dec_inv.ok, true);
	test::eq(dec_inv.tris, tri_count);
	test::eq_approx(dec_inv.surface_area, 14.0, delta: 1e-8);
	test::eq_approx(dec_inv.volume, 3.0, delta: 1e-8);
}

fn void test_ngon_triangulate_zero_leaks_tracking_allocator() @test
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	// Exercise n-gon triangulation directly (quad, L-shape, star, convex 12-gon, collinear 12-gon).
	Vec2d[12] star12;
	for (sz i = 0; i < 12; i++)
	{
		double ang = (double)i * (2.0 * math::PI / 12.0);
		double r = (i % 2 == 0) ? 3.0 : 1.0;
		star12[i] = { r * math::cos(ang), r * math::sin(ang) };
	}
	Vec3d[12] sverts;
	uint[12] sloop;
	Vec3d snorm;
	lift_2d_to_3d(star12[..], { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 }, sverts[..], sloop[..], &snorm);
	sz[3][10] stris;
	test::eq(mesh::triangulate_face_corners(sverts[..], sloop[..], snorm, stris[..]), (sz)10);

	// Full vertical slice (unwrap, triangulate, lint, bake occluder, decimate) backed by TrackingAllocator.
	PolyMesh m = make_single_face_concave_l_mesh(&tracker);
	mesh::op_uv_unwrap(&m)!!;

	TriMesh tri = m.triangulate(&tracker);
	test::eq(tri.indices.len(), (sz)60);
	tri.free();

	mesh::Scene scene;
	scene.init(&tracker);
	scene.set_part("l_bracket", m.clone(&tracker));

	SceneLintReport rep = mesh::lint_scene(&scene, allocator: &tracker);
	test::eq(rep.total_parts, (sz)1);
	rep.free();

	tex::BakeOccluder occ;
	occ.init(&scene, allocator: &tracker);
	test::eq(occ.tris.len(), (sz)20);
	occ.free();

	DecimateOptions dec_opts = mesh::default_decimate_options();
	dec_opts.ratio = 1.0;
	PolyMesh dec = mesh::op_decimate(&m, dec_opts, &tracker)!!;
	test::eq(dec.tri_count(), (sz)20);
	dec.free();

	scene.free();
	m.free();

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
