module kiln_cdt2d_test @test;

import std::collections::list;
import std::collections::map;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

macro ulong undirected_key(uint a, uint b)
{
	uint lo = a < b ? a : b;
	uint hi = a < b ? b : a;
	return ((ulong)lo << 32) | (ulong)hi;
}

macro ulong directed_key(uint a, uint b)
{
	return ((ulong)a << 32) | (ulong)b;
}

macro Vec2d lookup_pos(CdtPoint[] pts, uint gid)
{
	Vec2d res = { 0, 0 };
	bool found = false;
	foreach (p : pts)
	{
		if (p.global_id == gid)
		{
			res = p.pos;
			found = true;
			break;
		}
	}
	test::eq(found, true);
	return res;
}

macro bool has_edge(List {CdtTri}* tris, uint a, uint b)
{
	ulong target = undirected_key(a, b);
	bool found = false;
	foreach (t : *tris)
	{
		if (undirected_key(t.v0, t.v1) == target
			|| undirected_key(t.v1, t.v2) == target
			|| undirected_key(t.v2, t.v0) == target)
		{
			found = true;
			break;
		}
	}
	return found;
}

// Verify strict CCW winding, exact total area, 2-manifold edge sharing, and exact outer boundary count.
macro void verify_triangulation(
	CdtPoint[] pts,
	List {CdtTri}* tris,
	sz expected_tris,
	sz expected_boundary_edges,
	double area_delta = 1e-9)
{
	@pool()
	{
		test::eq(tris.len(), expected_tris);

		double base_area = 0.5 * kmath::orient2d(pts[0].pos, pts[1].pos, pts[2].pos);
		double sum_area = 0.0;

		HashMap {ulong, int} dir_counts;
		dir_counts.tinit(tris.len() * 4 + 8);

		foreach (t : *tris)
		{
			Vec2d p0 = lookup_pos(pts, t.v0);
			Vec2d p1 = lookup_pos(pts, t.v1);
			Vec2d p2 = lookup_pos(pts, t.v2);
			double o = kmath::orient2d(p0, p1, p2);
			test::gt(o, 0.0);
			sum_area += 0.5 * o;

			uint[3] vs = { t.v0, t.v1, t.v2 };
			for (int e = 0; e < 3; e++)
			{
				uint a = vs[e];
				uint b = vs[(e + 1) % 3];
				test::ne(a, b);
				ulong dk = directed_key(a, b);
				int prev = dir_counts.get(dk) ?? 0;
				test::eq(prev, 0);
				dir_counts.set(dk, prev + 1);
			}
		}

		test::eq_approx(sum_area, base_area, delta: area_delta);

		// Every directed edge either has a unique opposite twin (interior) or no twin (outer boundary).
		sz boundary_edges = 0;
		sz interior_half_edges = 0;
		foreach (t : *tris)
		{
			uint[3] vs = { t.v0, t.v1, t.v2 };
			for (int e = 0; e < 3; e++)
			{
				uint a = vs[e];
				uint b = vs[(e + 1) % 3];
				int twin = dir_counts.get(directed_key(b, a)) ?? 0;
				if (twin == 0)
				{
					boundary_edges++;
				}
				else
				{
					test::eq(twin, 1);
					interior_half_edges++;
				}
			}
		}

		test::eq(boundary_edges, expected_boundary_edges);
		test::eq(interior_half_edges % 2, 0);
	};
}

// Verify that every unconstrained interior shared edge satisfies the exact Delaunay incircle criterion.
macro void verify_constrained_delaunay(
	CdtPoint[] pts,
	List {CdtTri}* tris,
	ulong[] constrained_undirected_keys)
{
	@pool()
	{
		HashMap {ulong, bool} con_set;
		con_set.tinit(constrained_undirected_keys.len * 2 + 8);
		foreach (k : constrained_undirected_keys) con_set.set(k, true);

		// Map directed half-edge (a -> b) to its opposite vertex c in the triangle (a, b, c).
		HashMap {ulong, uint} opp_map;
		opp_map.tinit(tris.len() * 4 + 8);
		foreach (t : *tris)
		{
			opp_map.set(directed_key(t.v0, t.v1), t.v2);
			opp_map.set(directed_key(t.v1, t.v2), t.v0);
			opp_map.set(directed_key(t.v2, t.v0), t.v1);
		}

		foreach (t : *tris)
		{
			uint[3] vs = { t.v0, t.v1, t.v2 };
			for (int e = 0; e < 3; e++)
			{
				uint a = vs[e];
				uint b = vs[(e + 1) % 3];
				uint c = vs[(e + 2) % 3];
				if (con_set.has_key(undirected_key(a, b))) continue;
				if (try d = opp_map.get(directed_key(b, a)))
				{
					Vec2d pa = lookup_pos(pts, a);
					Vec2d pb = lookup_pos(pts, b);
					Vec2d pc = lookup_pos(pts, c);
					Vec2d pd = lookup_pos(pts, d);
					// Only strictly convex quads can violate Delaunay; cocircular (== 0) is legal.
					if (kmath::orient2d(pc, pa, pd) > 0.0 && kmath::orient2d(pd, pb, pc) > 0.0)
					{
						test::le(kmath::incircle2d(pa, pb, pc, pd), 0.0);
					}
				}
			}
		}
	};
}

// 1. Plain base triangle with no extra points -> 1 exact CCW triangle.
fn void test_cdt_plain_base_triangle()
{
	CdtPoint[3] pts = {
		{ { 0.0, 0.0 }, 10 },
		{ { 2.0, 0.0 }, 20 },
		{ { 0.5, 1.5 }, 30 },
	};
	CdtSeg[] segs = {};

	List {CdtTri} tris = mesh::triangulate_constrained_tri(pts[..], segs)!!;
	defer tris.free();

	verify_triangulation(pts[..], &tris, 1, 3);
	test::eq(tris[0].v0, 10u);
	test::eq(tris[0].v1, 20u);
	test::eq(tris[0].v2, 30u);
}

// 2. Multiple collinear points on ALL 3 outer edges + interior points -> exact Euler count & zero T-junctions.
fn void test_cdt_outer_edges_and_interior_euler()
{
	// Base triangle (0,0)-(4,0)-(0,4): area = 8.0.
	// 3 points on edge (0,1), 2 points on edge (1,2), 2 points on edge (2,0) => B = 7 extra boundary points.
	// 4 interior points => I = 4.
	// Euler formula: F = 1 + 2*I + B = 1 + 8 + 7 = 16 triangles, outer boundary edges = 3 + B = 10.
	CdtPoint[14] pts = {
		{ { 0.0, 0.0 }, 100 },
		{ { 4.0, 0.0 }, 101 },
		{ { 0.0, 4.0 }, 102 },
		// Edge 0: (0,0) -> (4,0) (inserted out of order to test sorting)
		{ { 3.0, 0.0 }, 103 },
		{ { 1.0, 0.0 }, 104 },
		{ { 2.0, 0.0 }, 105 },
		// Edge 1: (4,0) -> (0,4)
		{ { 1.0, 3.0 }, 106 },
		{ { 3.0, 1.0 }, 107 },
		// Edge 2: (0,4) -> (0,0)
		{ { 0.0, 1.0 }, 108 },
		{ { 0.0, 2.5 }, 109 },
		// Strictly interior points
		{ { 1.0, 1.0 }, 110 },
		{ { 2.0, 1.0 }, 111 },
		{ { 1.0, 2.0 }, 112 },
		{ { 1.5, 1.5 }, 113 },
	};
	CdtSeg[] segs = {};

	List {CdtTri} tris = mesh::triangulate_constrained_tri(pts[..], segs)!!;
	defer tris.free();

	verify_triangulation(pts[..], &tris, 16, 10);
	ulong[] no_con = {};
	verify_constrained_delaunay(pts[..], &tris, no_con);

	// Verify EVERY consecutive sub-edge on all 3 outer edges exists explicitly (zero T-junctions).
	// Edge 0: 100 -> 104 -> 105 -> 103 -> 101
	test::eq(has_edge(&tris, 100, 104), true);
	test::eq(has_edge(&tris, 104, 105), true);
	test::eq(has_edge(&tris, 105, 103), true);
	test::eq(has_edge(&tris, 103, 101), true);
	// Edge 1: 101 -> 107 -> 106 -> 102
	test::eq(has_edge(&tris, 101, 107), true);
	test::eq(has_edge(&tris, 107, 106), true);
	test::eq(has_edge(&tris, 106, 102), true);
	// Edge 2: 102 -> 109 -> 108 -> 100
	test::eq(has_edge(&tris, 102, 109), true);
	test::eq(has_edge(&tris, 109, 108), true);
	test::eq(has_edge(&tris, 108, 100), true);
}

// 3. Long diagonal constrained segments cutting across many interior Delaunay triangles.
fn void test_cdt_long_diagonal_cavity_recovery()
{
	// Dense cloud of points around distant non-crossing constrained segments so initial Delaunay
	// edges cut across every segment many times, forcing multi-triangle non-convex cavity retriangulation.
	List {CdtPoint} pts;
	pts.init(mem);
	defer pts.free();

	pts.push({ { 0.0, 0.0 }, 0 });
	pts.push({ { 10.0, 0.0 }, 1 });
	pts.push({ { 5.0, 10.0 }, 2 });

	// Two long interior diagonals + closed cap forming non-crossing constraints:
	// 3 -> 4: (1.5, 1.0) -> (8.5, 1.5)
	// 5 -> 6: (2.5, 3.0) -> (7.5, 3.5)
	// top:    (5.0, 7.5)
	pts.push({ { 1.5, 1.0 }, 3 });
	pts.push({ { 8.5, 1.5 }, 4 });
	pts.push({ { 2.5, 3.0 }, 5 });
	pts.push({ { 7.5, 3.5 }, 6 });

	// Dense staggered points right above and below both long segments.
	uint next_id = 7;
	for (int k = 0; k < 8; k++)
	{
		double x = 2.2 + (double)k * 0.8;
		double y_line1 = 1.0 + 0.5 * ((x - 1.5) / 7.0);
		pts.push({ { x, y_line1 - 0.35 }, next_id++ });
		pts.push({ { x + 0.15, y_line1 + 0.35 }, next_id++ });
	}
	for (int k = 0; k < 6; k++)
	{
		double x = 3.0 + (double)k * 0.8;
		double y_line2 = 3.0 + 0.5 * ((x - 2.5) / 5.0);
		pts.push({ { x, y_line2 - 0.3 }, next_id++ });
		pts.push({ { x + 0.1, y_line2 + 0.35 }, next_id++ });
	}

	pts.push({ { 5.0, 7.5 }, next_id++ });
	sz top_idx = pts.len() - 1;

	// Extra points flanking diagonals (5 -> top) and (6 -> top) to create deep cavities there too.
	pts.push({ { 3.5, 5.2 }, next_id++ });
	pts.push({ { 4.1, 4.9 }, next_id++ });
	pts.push({ { 6.5, 5.4 }, next_id++ });
	pts.push({ { 5.9, 5.1 }, next_id++ });

	CdtSeg[6] segs = {
		{ 3, 4 },
		{ 5, 6 },
		{ 3, 5 },
		{ 4, 6 },
		{ 5, top_idx },
		{ 6, top_idx },
	};

	List {CdtTri} tris = mesh::triangulate_constrained_tri(pts.array_view(), segs[..])!!;
	defer tris.free();

	sz interior_count = pts.len() - 3;
	verify_triangulation(pts.array_view(), &tris, 1 + 2 * interior_count, 3);

	ulong[6] con_keys;
	foreach (i, s : segs)
	{
		uint a = pts[s.a].global_id;
		uint b = pts[s.b].global_id;
		test::eq(has_edge(&tris, a, b), true);
		con_keys[i] = undirected_key(a, b);
	}
	verify_constrained_delaunay(pts.array_view(), &tris, con_keys[..]);
}

// 4. Constrained segment passing directly through intermediate collinear vertices (interior & outer edge).
fn void test_cdt_collinear_segment_splitting()
{
	// Base triangle (0,0)-(6,0)-(0,6).
	// Interior collinear chain along y = 1: (1,1) -> (2,1) -> (3,1) -> (4,1) with single CdtSeg {3, 6}.
	// Diagonal collinear chain (0,0) -> (1,1) -> (1.5,1.5) -> (2,2) with single CdtSeg {0, 12}.
	// Outer-edge collinear chain (0,0) -> (3,0) -> (6,0) with single CdtSeg {0, 1}.
	CdtPoint[13] pts = {
		{ { 0.0, 0.0 }, 0 },
		{ { 6.0, 0.0 }, 1 },
		{ { 0.0, 6.0 }, 2 },
		// Collinear interior vertices along y = 1.0
		{ { 1.0, 1.0 }, 3 },
		{ { 3.0, 1.0 }, 4 }, // out-of-order middle
		{ { 2.0, 1.0 }, 5 }, // out-of-order middle
		{ { 4.0, 1.0 }, 6 },
		// Interior distractors right above/below y = 1.0 (note id 8 at (1.5,1.5) is also on (0,0)->(2,2))
		{ { 1.5, 0.5 }, 7 },
		{ { 1.5, 1.5 }, 8 },
		{ { 2.5, 0.5 }, 9 },
		{ { 2.5, 1.5 }, 10 },
		// Outer-edge midpoint on (0,0)-(6,0)
		{ { 3.0, 0.0 }, 11 },
		// Diagonal endpoint (2,2)
		{ { 2.0, 2.0 }, 12 },
	};
	CdtSeg[3] segs = {
		{ 3, 6 },  // splits into (3,5), (5,4), (4,6)
		{ 0, 12 }, // splits into (0,3), (3,8), (8,12)
		{ 0, 1 },  // outer edge splits into (0,11), (11,1)
	};

	List {CdtTri} tris = mesh::triangulate_constrained_tri(pts[..], segs[..])!!;
	defer tris.free();

	// I = 9 interior points, B = 1 outer-edge point => F = 1 + 18 + 1 = 20, boundary edges = 4.
	verify_triangulation(pts[..], &tris, 20, 4);

	test::eq(has_edge(&tris, 3, 5), true);
	test::eq(has_edge(&tris, 5, 4), true);
	test::eq(has_edge(&tris, 4, 6), true);
	test::eq(has_edge(&tris, 0, 3), true);
	test::eq(has_edge(&tris, 3, 8), true);
	test::eq(has_edge(&tris, 8, 12), true);
	test::eq(has_edge(&tris, 0, 11), true);
	test::eq(has_edge(&tris, 11, 1), true);

	ulong[8] con_keys = {
		undirected_key(3, 5),
		undirected_key(5, 4),
		undirected_key(4, 6),
		undirected_key(0, 3),
		undirected_key(3, 8),
		undirected_key(8, 12),
		undirected_key(0, 11),
		undirected_key(11, 1),
	};
	verify_constrained_delaunay(pts[..], &tris, con_keys[..]);
}

// 5. Circular ring of 16 constrained segments inscribed inside a triangle (cylinder cut into a box face).
fn void test_cdt_circular_ring_16_segments()
{
	const sz RING_N = 16;
	List {CdtPoint} pts;
	pts.init(mem);
	defer pts.free();

	// Large triangle containing the circle centered at (0, 0), radius 0.6.
	pts.push({ { -2.0, -1.5 }, 1000 });
	pts.push({ {  2.2, -1.4 }, 1001 });
	pts.push({ {  0.1,  2.5 }, 1002 });

	// 16 vertices on a circle of radius 0.6.
	for (sz i = 0; i < RING_N; i++)
	{
		double ang = (2.0 * math::PI * (double)i) / (double)RING_N;
		pts.push({ { 0.6 * math::cos(ang), 0.6 * math::sin(ang) }, (uint)(2000 + i) });
	}
	// Interior + exterior points to force non-trivial triangulation both inside and outside the ring.
	pts.push({ { 0.0, 0.0 }, 2100 });
	pts.push({ { 0.2, 0.1 }, 2101 });
	pts.push({ { -0.25, -0.15 }, 2102 });
	pts.push({ { 1.0, 0.2 }, 2103 });
	pts.push({ { -0.9, 0.3 }, 2104 });

	List {CdtSeg} segs;
	segs.init(mem);
	defer segs.free();
	List {ulong} con_keys;
	con_keys.init(mem);
	defer con_keys.free();

	for (sz i = 0; i < RING_N; i++)
	{
		sz a_idx = 3 + i;
		sz b_idx = 3 + ((i + 1) % RING_N);
		segs.push({ a_idx, b_idx });
		con_keys.push(undirected_key(pts[a_idx].global_id, pts[b_idx].global_id));
	}

	List {CdtTri} tris = mesh::triangulate_constrained_tri(pts.array_view(), segs.array_view())!!;
	defer tris.free();

	sz interior_count = pts.len() - 3;
	verify_triangulation(pts.array_view(), &tris, 1 + 2 * interior_count, 3);
	verify_constrained_delaunay(pts.array_view(), &tris, con_keys.array_view());

	for (sz i = 0; i < RING_N; i++)
	{
		uint a = (uint)(2000 + i);
		uint b = (uint)(2000 + ((i + 1) % RING_N));
		test::eq(has_edge(&tris, a, b), true);
	}
}

// 5b. Cocircular regular grid + 2-to-4 interior edge split + diagonal constraints (zero flip livelocks).
fn void test_cdt_cocircular_grid_and_interior_edge_splits()
{
	List {CdtPoint} pts;
	pts.init(mem);
	defer pts.free();

	pts.push({ { 0.0, 0.0 }, 0 });
	pts.push({ { 10.0, 0.0 }, 1 });
	pts.push({ { 0.0, 10.0 }, 2 });

	// 4x4 grid inside the lower-left quadrant (all 2x2 cells are exact cocircular squares!).
	uint gid = 10;
	for (int iy = 1; iy <= 4; iy++)
	{
		for (int ix = 1; ix <= 4; ix++)
		{
			pts.push({ { (double)ix, (double)iy }, gid++ });
		}
	}
	// Exact midpoints on interior grid edges to explicitly trigger 2-to-4 interior edge splits.
	pts.push({ { 1.5, 2.0 }, 100 });
	pts.push({ { 2.0, 1.5 }, 101 });
	pts.push({ { 2.5, 2.5 }, 102 });

	// Diagonal across the cocircular grid passing through (1,1), (2,2), (2.5,2.5), (3,3), (4,4).
	// idx 3 is (1,1) [gid 10], idx 18 is (4,4) [gid 25].
	CdtSeg[2] segs = {
		{ 3, 18 },  // (1,1) -> (2,2) -> (2.5,2.5) -> (3,3) -> (4,4)
		{ 6, 15 },  // (4,1) -> (1,4) would cross (3,18)! Instead use non-crossing (4,1) -> (4,3)
	};
	segs[1] = { 6, 14 }; // (4,1) [gid 13] -> (4,3) [gid 21], split at (4,2) [gid 17]

	List {CdtTri} tris = mesh::triangulate_constrained_tri(pts.array_view(), segs[..])!!;
	defer tris.free();

	sz interior_count = pts.len() - 3;
	verify_triangulation(pts.array_view(), &tris, 1 + 2 * interior_count, 3);

	// Diagonal sub-segments: 10 -> 15 -> 102 -> 20 -> 25
	test::eq(has_edge(&tris, 10, 15), true);
	test::eq(has_edge(&tris, 15, 102), true);
	test::eq(has_edge(&tris, 102, 20), true);
	test::eq(has_edge(&tris, 20, 25), true);
	// Vertical sub-segments: 13 -> 17 -> 21
	test::eq(has_edge(&tris, 13, 17), true);
	test::eq(has_edge(&tris, 17, 21), true);
}

// 5c. Stress test: 64 deterministic pseudo-random interior points + 12 outer-edge points + concentric rings.
fn void test_cdt_stress_random_and_concentric_rings()
{
	List {CdtPoint} pts;
	pts.init(mem);
	defer pts.free();

	Vec2d v0 = { -1.2, -0.9 };
	Vec2d v1 = {  3.7, -0.4 };
	Vec2d v2 = {  0.8,  3.5 };
	pts.push({ v0, 0 });
	pts.push({ v1, 1 });
	pts.push({ v2, 2 });

	uint gid = 3;
	// 4 outer-edge points on each of the 3 outer edges (B = 12).
	for (int k = 1; k <= 4; k++)
	{
		double t = (double)k / 5.0;
		pts.push({ v0 + (v1 - v0) * t, gid++ });
		pts.push({ v1 + (v2 - v1) * t, gid++ });
		pts.push({ v2 + (v0 - v2) * t, gid++ });
	}

	// Concentric 12-gon (r=0.9) and 8-gon (r=0.35) centered at (1.1, 0.7).
	Vec2d ctr = { 1.1, 0.7 };
	sz outer_ring_start = pts.len();
	for (sz i = 0; i < 12; i++)
	{
		double ang = (2.0 * math::PI * (double)i) / 12.0;
		pts.push({ ctr + (Vec2d){ 0.9 * math::cos(ang), 0.9 * math::sin(ang) }, gid++ });
	}
	sz inner_ring_start = pts.len();
	for (sz i = 0; i < 8; i++)
	{
		double ang = (2.0 * math::PI * (double)i) / 8.0 + 0.17;
		pts.push({ ctr + (Vec2d){ 0.35 * math::cos(ang), 0.35 * math::sin(ang) }, gid++ });
	}

	// 64 deterministic interior points via barycentric sampling strictly inside the triangle.
	for (long i = 0; i < 64; i++)
	{
		double u = 0.05 + 0.90 * kmath::det_rand(i * 2, 42);
		double v = 0.05 + 0.90 * kmath::det_rand(i * 2 + 1, 42);
		if (u + v > 0.95)
		{
			u = 1.0 - u;
			v = 1.0 - v;
		}
		if (u <= 0.02 || v <= 0.02 || (1.0 - u - v) <= 0.02)
		{
			u = 0.3;
			v = 0.3 + 0.002 * (double)i;
		}
		Vec2d p = v0 * (1.0 - u - v) + v1 * u + v2 * v;
		pts.push({ p, gid++ });
	}

	List {CdtSeg} segs;
	segs.init(mem);
	defer segs.free();
	List {ulong} con_keys;
	con_keys.init(mem);
	defer con_keys.free();

	for (sz i = 0; i < 12; i++)
	{
		sz a = outer_ring_start + i;
		sz b = outer_ring_start + ((i + 1) % 12);
		segs.push({ a, b });
		con_keys.push(undirected_key(pts[a].global_id, pts[b].global_id));
	}
	for (sz i = 0; i < 8; i++)
	{
		sz a = inner_ring_start + i;
		sz b = inner_ring_start + ((i + 1) % 8);
		segs.push({ a, b });
		con_keys.push(undirected_key(pts[a].global_id, pts[b].global_id));
	}

	List {CdtTri} tris = mesh::triangulate_constrained_tri(pts.array_view(), segs.array_view())!!;
	defer tris.free();

	sz b_pts = 12;
	sz i_pts = pts.len() - 3 - b_pts;
	verify_triangulation(pts.array_view(), &tris, 1 + 2 * i_pts + b_pts, 3 + b_pts);
	verify_constrained_delaunay(pts.array_view(), &tris, con_keys.array_view());

	foreach (s : segs)
	{
		test::eq(has_edge(&tris, pts[s.a].global_id, pts[s.b].global_id), true);
	}
}

// 6a. Rotated base triangle with near-edge points, near-collinear interior points, duplicates, and outside points.
fn void test_cdt_near_collinear_duplicates_and_rotated_outer_edges()
{
	// Non-axis-aligned rotated triangle where lerp(p, q, t) has 1-ULP rounding off the exact edge.
	Vec2d a = { 0.13, 0.27 };
	Vec2d b = { 3.41, 0.89 };
	Vec2d c = { 1.17, 3.63 };

	List {CdtPoint} pts;
	pts.init(mem);
	defer pts.free();

	pts.push({ a, 0 });
	pts.push({ b, 1 });
	pts.push({ c, 2 });

	// Points along each rotated outer edge, including +-1e-13 normal wobble simulating 3D->2D projection error.
	Vec2d e0_dir = b - a;
	Vec2d e0_n = (Vec2d){ -e0_dir.y, e0_dir.x } / math::sqrt(e0_dir.dot(e0_dir));
	pts.push({ a + e0_dir * (1.0 / 3.0) - e0_n * 1e-13, 3 }); // slightly outside by 1e-13 -> snaps onto edge 0
	pts.push({ a + e0_dir * (2.0 / 3.0) + e0_n * 1e-13, 4 }); // slightly inside by 1e-13 -> snaps onto edge 0

	Vec2d e1_dir = c - b;
	Vec2d e1_n = (Vec2d){ -e1_dir.y, e1_dir.x } / math::sqrt(e1_dir.dot(e1_dir));
	pts.push({ b + e1_dir * 0.4 - e1_n * 5e-13, 5 });
	pts.push({ b + e1_dir * 0.75 + e1_n * 5e-13, 6 });

	Vec2d e2_dir = a - c;
	pts.push({ c + e2_dir * 0.5, 7 });

	// Exact duplicate of corner 0 and near-duplicate (5e-13) of point 3 -> must alias cleanly!
	pts.push({ a, 900 });
	pts.push({ pts[3].pos + (Vec2d){ 3e-13, -4e-13 }, 901 });

	// Strictly outside point -> must be ignored cleanly!
	pts.push({ { -5.0, -5.0 }, 902 });

	// Interior constrained segment + near-collinear interior point 1e-13 off that interior segment!
	Vec2d s0 = { 1.2, 1.1 };
	Vec2d s1 = { 2.4, 1.7 };
	pts.push({ s0, 8 });
	pts.push({ s1, 9 });
	Vec2d s_mid = (s0 + s1) * 0.5;
	pts.push({ s_mid + (Vec2d){ 0.0, 1e-13 }, 10 });

	// Segment using the duplicate alias index 9 (pointing to pt 3) -> edge (3, 8) and (8, 9)!
	CdtSeg[3] segs = {
		{ 11, 12 }, // s0 -> s1 (id 8 -> id 9)
		{ 9, 11 },  // duplicate of pt 3 (aliases to id 3) -> id 8
		{ 8, 8 },   // self-segment after aliasing -> skipped cleanly
	};

	List {CdtTri} tris = mesh::triangulate_constrained_tri(pts.array_view(), segs[..])!!;
	defer tris.free();

	// Unique points: 3 corners + 5 outer-edge (3,4,5,6,7) + 3 interior (8,9,10).
	// F = 1 + 2*3 + 5 = 12 triangles, outer boundary edges = 3 + 5 = 8.
	verify_triangulation(pts.array_view(), &tris, 12, 8);
	test::eq(has_edge(&tris, 8, 9), true);
	test::eq(has_edge(&tris, 3, 8), true);
	// Verify all outer-edge sub-segments exist with zero T-junctions.
	test::eq(has_edge(&tris, 0, 3), true);
	test::eq(has_edge(&tris, 3, 4), true);
	test::eq(has_edge(&tris, 4, 1), true);
	test::eq(has_edge(&tris, 1, 5), true);
	test::eq(has_edge(&tris, 5, 6), true);
	test::eq(has_edge(&tris, 6, 2), true);
	test::eq(has_edge(&tris, 2, 7), true);
	test::eq(has_edge(&tris, 7, 0), true);
}

// 6b. Cavity touching 4 consecutive collinear outer-edge points + overlapping/reversed constraints + obtuse corner.
fn void test_cdt_cavity_collinear_wall_and_obtuse_corner()
{
	// Rotated base triangle with 4 consecutive wobbled points along outer edge (0 -> 1)
	// and a long segment parallel and very close to (0 -> 1), forcing the right cavity to have
	// 4 consecutive collinear outer-edge vertices on its boundary wall.
	Vec2d a = { 0.3, 0.2 };
	Vec2d b = { 9.7, 2.5 };
	Vec2d c = { 2.1, 8.9 };
	Vec2d dir = b - a;
	Vec2d nrm = (Vec2d){ -dir.y, dir.x } / math::sqrt(dir.dot(dir));

	// Exact-collinear rotated interior chain parallel to edge (0 -> 1) spanning across all 4 boundary points.
	// Using dyadic steps ensures exact orient2d == 0.0 along the rotated line.
	Vec2d s_base = { 1.25, 0.75 };
	Vec2d s_step = { 2.0, 0.5 };
	CdtPoint[11] pts = {
		{ a, 0 },
		{ b, 1 },
		{ c, 2 },
		// 4 consecutive outer-edge points with alternating +-2e-13 wobble
		{ a + dir * 0.2 - nrm * 2e-13, 3 },
		{ a + dir * 0.4 + nrm * 2e-13, 4 },
		{ a + dir * 0.6 - nrm * 2e-13, 5 },
		{ a + dir * 0.8 + nrm * 2e-13, 6 },
		// Parallel constrained segment just inside edge (0 -> 1) spanning across all 4 boundary points
		{ s_base, 7 },
		{ s_base + s_step * 3.0, 8 },
		// Two exact-collinear interior points along (7 -> 8) to also test overlapping & reversed segments
		{ s_base + s_step * 1.0, 9 },
		{ s_base + s_step * 2.0, 10 },
	};
	CdtSeg[3] segs = {
		{ 7, 10 }, // overlaps (9, 8) along (7 -> 9 -> 10 -> 8)
		{ 9, 8 },
		{ 8, 7 },  // reversed full duplicate
	};

	List {CdtTri} tris = mesh::triangulate_constrained_tri(pts[..], segs[..])!!;
	defer tris.free();

	// B = 4 outer-edge points, I = 4 interior points => F = 1 + 8 + 4 = 13, boundary edges = 7.
	verify_triangulation(pts[..], &tris, 13, 7);
	test::eq(has_edge(&tris, 7, 9), true);
	test::eq(has_edge(&tris, 9, 10), true);
	test::eq(has_edge(&tris, 10, 8), true);
	// Unsplit chords must NOT exist as edges.
	test::eq(has_edge(&tris, 7, 8), false);
	test::eq(has_edge(&tris, 7, 10), false);
	test::eq(has_edge(&tris, 9, 8), false);
	// All 5 outer-edge sub-segments on (0 -> 1) must exist with zero T-junctions.
	test::eq(has_edge(&tris, 0, 3), true);
	test::eq(has_edge(&tris, 3, 4), true);
	test::eq(has_edge(&tris, 4, 5), true);
	test::eq(has_edge(&tris, 5, 6), true);
	test::eq(has_edge(&tris, 6, 1), true);

	// Very obtuse corner (~178 deg) at (0, 0) with a near-edge point at (1e-6, -5e-12) on edge 0.
	CdtPoint[5] obtuse_pts = {
		{ { 0.0, 0.0 }, 20 },
		{ { 1.0, 0.0 }, 21 },
		{ { -1.0, 0.02 }, 22 },
		{ { 1e-6, -5e-12 }, 23 }, // within 1e-11 of edge 0 near obtuse vertex -> must snap to edge 0
		{ { 0.2, 0.005 }, 24 },
	};
	CdtSeg[1] obtuse_segs = { { 2, 3 } };
	List {CdtTri} ob_tris = mesh::triangulate_constrained_tri(obtuse_pts[..], obtuse_segs[..])!!;
	defer ob_tris.free();

	// B = 1, I = 1 => F = 1 + 2 + 1 = 4, boundary edges = 4.
	verify_triangulation(obtuse_pts[..], &ob_tris, 4, 4);
	test::eq(has_edge(&ob_tris, 20, 23), true);
	test::eq(has_edge(&ob_tris, 23, 21), true);
	test::eq(has_edge(&ob_tris, 22, 23), true);
}

// 6c. Invalid inputs, crossing constrained segments, microscopic scale, and zero leaks under TrackingAllocator.
fn void test_cdt_invalid_inputs_crossings_and_no_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	CdtSeg[] empty_segs = {};

	// Fewer than 3 points -> CDT_INVALID_INPUT.
	CdtPoint[2] too_few = { { { 0, 0 }, 0 }, { { 1, 0 }, 1 } };
	test::@error(mesh::triangulate_constrained_tri(too_few[..], empty_segs, &tracker), mesh::CDT_INVALID_INPUT);

	// Degenerate collinear base triangle -> CDT_INVALID_INPUT.
	CdtPoint[3] col_base = { { { 0, 0 }, 0 }, { { 1, 1 }, 1 }, { { 2, 2 }, 2 } };
	test::@error(mesh::triangulate_constrained_tri(col_base[..], empty_segs, &tracker), mesh::CDT_INVALID_INPUT);

	// Clockwise base triangle -> CDT_INVALID_INPUT.
	CdtPoint[3] cw_base = { { { 0, 0 }, 0 }, { { 0, 1 }, 1 }, { { 1, 0 }, 2 } };
	test::@error(mesh::triangulate_constrained_tri(cw_base[..], empty_segs, &tracker), mesh::CDT_INVALID_INPUT);

	// Non-finite coordinate -> CDT_INVALID_INPUT.
	CdtPoint[3] nan_base = { { { 0, 0 }, 0 }, { { double::nan, 0 }, 1 }, { { 0, 1 }, 2 } };
	test::@error(mesh::triangulate_constrained_tri(nan_base[..], empty_segs, &tracker), mesh::CDT_INVALID_INPUT);

	// Out-of-bounds segment index -> CDT_INVALID_INPUT.
	CdtPoint[3] good_base = { { { 0, 0 }, 0 }, { { 1, 0 }, 1 }, { { 0, 1 }, 2 } };
	CdtSeg[1] bad_seg = { { 0, 5 } };
	test::@error(mesh::triangulate_constrained_tri(good_base[..], bad_seg[..], &tracker), mesh::CDT_INVALID_INPUT);

	// Segment referencing an ignored strictly-outside point -> CDT_INVALID_INPUT.
	CdtPoint[4] with_out = {
		{ { 0, 0 }, 0 },
		{ { 1, 0 }, 1 },
		{ { 0, 1 }, 2 },
		{ { 2, 2 }, 3 },
	};
	CdtSeg[1] out_seg = { { 0, 3 } };
	test::@error(mesh::triangulate_constrained_tri(with_out[..], out_seg[..], &tracker), mesh::CDT_INVALID_INPUT);

	// Properly crossing constrained segments without a shared vertex -> CDT_FAILED.
	CdtPoint[7] cross_pts = {
		{ { 0.0, 0.0 }, 0 },
		{ { 4.0, 0.0 }, 1 },
		{ { 0.0, 4.0 }, 2 },
		{ { 0.5, 0.5 }, 3 },
		{ { 2.0, 1.5 }, 4 },
		{ { 0.5, 1.5 }, 5 },
		{ { 2.0, 0.5 }, 6 },
	};
	CdtSeg[2] cross_segs = { { 3, 4 }, { 5, 6 } };
	test::@error(mesh::triangulate_constrained_tri(cross_pts[..], cross_segs[..], &tracker), mesh::CDT_FAILED);

	// Microscopic base triangle (scale 1e-7) with interior constraint.
	double sc = 1e-7;
	CdtPoint[6] tiny_pts = {
		{ { 0.0, 0.0 }, 50 },
		{ { 4.0 * sc, 0.0 }, 51 },
		{ { 0.0, 4.0 * sc }, 52 },
		{ { 0.5 * sc, 0.5 * sc }, 53 },
		{ { 2.0 * sc, 1.0 * sc }, 54 },
		{ { 1.0 * sc, 2.0 * sc }, 55 },
	};
	CdtSeg[1] tiny_segs = { { 3, 4 } };
	List {CdtTri} tiny_res = mesh::triangulate_constrained_tri(tiny_pts[..], tiny_segs[..], &tracker)!!;
	verify_triangulation(tiny_pts[..], &tiny_res, 1 + 2 * 3, 3, area_delta: 1e-20);
	test::eq(has_edge(&tiny_res, 53, 54), true);
	tiny_res.free();

	// Happy path backed by TrackingAllocator (base + ring + outer points + constraints).
	CdtPoint[9] ok_pts = {
		{ { 0.0, 0.0 }, 10 },
		{ { 4.0, 0.0 }, 11 },
		{ { 0.0, 4.0 }, 12 },
		{ { 2.0, 0.0 }, 13 },
		{ { 2.0, 2.0 }, 14 },
		{ { 0.0, 2.0 }, 15 },
		{ { 0.5, 0.5 }, 16 },
		{ { 1.5, 0.5 }, 17 },
		{ { 1.0, 1.5 }, 18 },
	};
	CdtSeg[3] ok_segs = { { 6, 7 }, { 7, 8 }, { 8, 6 } };
	List {CdtTri} res = mesh::triangulate_constrained_tri(ok_pts[..], ok_segs[..], &tracker)!!;
	verify_triangulation(ok_pts[..], &res, 1 + 2 * 3 + 3, 6);
	test::eq(has_edge(&res, 16, 17), true);
	test::eq(has_edge(&res, 17, 18), true);
	test::eq(has_edge(&res, 18, 16), true);
	res.free();

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}
