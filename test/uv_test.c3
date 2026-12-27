module kiln_uv_test @test;

import std::collections::list;
import std::collections::map;
import std::core::test;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;

struct UvIslandBox
{
	float min_u;
	float max_u;
	float min_v;
	float max_v;
	MatId mat;
	bool single_material;
	sz face_count;
}

struct TestEdgeUse
{
	sz face_idx;
	Vec2f uv_lo;
	Vec2f uv_hi;
	sz next;
}

macro bool @uv_near(Vec2f a, Vec2f b)
{
	return math::abs(a.x - b.x) < 1e-4f && math::abs(a.y - b.y) < 1e-4f;
}

macro bool @tri_separates(Vec2f a0, Vec2f a1, Vec2f a2, Vec2f b0, Vec2f b1, Vec2f b2)
{
	Vec2f[3] tri_a = { a0, a1, a2 };
	Vec2f[3] tri_b = { b0, b1, b2 };
	double area = ((double)a1.x - (double)a0.x) * ((double)a2.y - (double)a0.y)
		- ((double)a1.y - (double)a0.y) * ((double)a2.x - (double)a0.x);
	double orient = area < 0.0 ? -1.0 : 1.0;

	for (sz e = 0; e < 3; e++)
	{
		Vec2f p = tri_a[e];
		Vec2f q = tri_a[(e + 1) % 3];
		double nx = ((double)q.y - (double)p.y) * orient;
		double ny = -((double)q.x - (double)p.x) * orient;
		bool all_out = true;
		foreach (v : tri_b)
		{
			if (((double)v.x - (double)p.x) * nx + ((double)v.y - (double)p.y) * ny <= 0.0)
			{
				all_out = false;
				break;
			}
		}
		if (all_out) return true;
	}
	return false;
}

macro bool @uv_tris_overlap(Vec2f a0, Vec2f a1, Vec2f a2, Vec2f b0, Vec2f b1, Vec2f b2)
{
	float a_min_u = math::min(a0.x, math::min(a1.x, a2.x));
	float a_max_u = math::max(a0.x, math::max(a1.x, a2.x));
	float b_min_u = math::min(b0.x, math::min(b1.x, b2.x));
	float b_max_u = math::max(b0.x, math::max(b1.x, b2.x));
	if (a_max_u <= b_min_u || b_max_u <= a_min_u) return false;

	float a_min_v = math::min(a0.y, math::min(a1.y, a2.y));
	float a_max_v = math::max(a0.y, math::max(a1.y, a2.y));
	float b_min_v = math::min(b0.y, math::min(b1.y, b2.y));
	float b_max_v = math::max(b0.y, math::max(b1.y, b2.y));
	if (a_max_v <= b_min_v || b_max_v <= a_min_v) return false;

	if (@tri_separates(a0, a1, a2, b0, b1, b2)) return false;
	if (@tri_separates(b0, b1, b2, a0, a1, a2)) return false;
	return true;
}

macro bool @faces_uv_overlap(PolyMesh* ma, sz fa_idx, PolyMesh* mb, sz fb_idx)
{
	Face fa = ma.faces[fa_idx];
	Face fb = mb.faces[fb_idx];
	Vec2f a0 = ma.uvs[fa.start];
	Vec2f b0 = mb.uvs[fb.start];
	for (sz ka = 1; ka + 1 < fa.count; ka++)
	{
		Vec2f a1 = ma.uvs[fa.start + ka];
		Vec2f a2 = ma.uvs[fa.start + ka + 1];
		for (sz kb = 1; kb + 1 < fb.count; kb++)
		{
			Vec2f b1 = mb.uvs[fb.start + kb];
			Vec2f b2 = mb.uvs[fb.start + kb + 1];
			if (@uv_tris_overlap(a0, a1, a2, b0, b1, b2)) return true;
		}
	}
	return false;
}

macro bool @boxes_overlap(UvIslandBox a, UvIslandBox b)
{
	const float EPS = 1e-5f;
	if (a.max_u <= b.min_u + EPS || b.max_u <= a.min_u + EPS) return false;
	if (a.max_v <= b.min_v + EPS || b.max_v <= a.min_v + EPS) return false;
	return true;
}

macro void @assert_no_cross_island_uv_overlap(PolyMesh* m, List {UvIslandBox}* islands, sz[] face_island)
{
	sz fc = m.faces.len();
	for (sz fa = 0; fa < fc; fa++)
	{
		sz ia = face_island[fa];
		if (ia < 0) continue;
		for (sz fb = fa + 1; fb < fc; fb++)
		{
			sz ib = face_island[fb];
			if (ib < 0 || ib == ia) continue;
			if (!@boxes_overlap((*islands)[ia], (*islands)[ib])) continue;
			test::eq(@faces_uv_overlap(m, fa, m, fb), false);
		}
	}
}

macro void @extract_uv_islands_with_map(PolyMesh* m, List {UvIslandBox}* islands, sz[] face_island)
{
	@pool()
	{
		sz fc = m.faces.len();
		if (fc == 0) return;

		HashMap {ulong, sz} edge_head;
		edge_head.tinit(m.face_verts.len() + 16);
		List {TestEdgeUse} uses;
		uses.tinit(m.face_verts.len() + 16);

		for (sz fi = 0; fi < fc; fi++)
		{
			Face f = m.faces[fi];
			for (sz k = 0; k < f.count; k++)
			{
				sz s0 = f.start + k;
				sz s1 = f.start + (k + 1) % f.count;
				uint v0 = m.face_verts[s0];
				uint v1 = m.face_verts[s1];
				if (v0 == v1) continue;

				uint lo = v0 < v1 ? v0 : v1;
				uint hi = v0 < v1 ? v1 : v0;
				Vec2f uv_lo = v0 < v1 ? m.uvs[s0] : m.uvs[s1];
				Vec2f uv_hi = v0 < v1 ? m.uvs[s1] : m.uvs[s0];
				ulong key = ((ulong)lo << 32) | (ulong)hi;

				sz prev = edge_head[key] ?? -1;
				sz idx = uses.len();
				uses.push({
					.face_idx = fi,
					.uv_lo = uv_lo,
					.uv_hi = uv_hi,
					.next = prev,
				});
				edge_head[key] = idx;
			}
		}

		bool[] visited = alloc::new_array(tmem, bool, fc);
		List {sz} queue;
		queue.tinit(fc);

		for (sz start = 0; start < fc; start++)
		{
			if (visited[start]) continue;
			visited[start] = true;
			queue.clear();
			queue.push(start);

			UvIslandBox box = {
				.min_u = float::max,
				.max_u = -float::max,
				.min_v = float::max,
				.max_v = -float::max,
				.mat = m.faces[start].material,
				.single_material = true,
				.face_count = 0,
			};

			sz island_idx = islands.len();
			sz qh = 0;
			while (qh < queue.len())
			{
				sz cur = queue[qh++];
				if (face_island.len > 0) face_island[cur] = island_idx;
				Face f = m.faces[cur];
				box.face_count++;
				if (f.material != box.mat) box.single_material = false;

				for (sz k = 0; k < f.count; k++)
				{
					Vec2f uv = m.uvs[f.start + k];
					if (uv.x < box.min_u) box.min_u = uv.x;
					if (uv.x > box.max_u) box.max_u = uv.x;
					if (uv.y < box.min_v) box.min_v = uv.y;
					if (uv.y > box.max_v) box.max_v = uv.y;

					sz s0 = f.start + k;
					sz s1 = f.start + (k + 1) % f.count;
					uint v0 = m.face_verts[s0];
					uint v1 = m.face_verts[s1];
					if (v0 == v1) continue;

					uint lo = v0 < v1 ? v0 : v1;
					uint hi = v0 < v1 ? v1 : v0;
					Vec2f uv_lo = v0 < v1 ? m.uvs[s0] : m.uvs[s1];
					Vec2f uv_hi = v0 < v1 ? m.uvs[s1] : m.uvs[s0];
					ulong key = ((ulong)lo << 32) | (ulong)hi;

					if (try head = edge_head[key])
					{
						for (sz u_idx = head; u_idx >= 0; u_idx = uses[u_idx].next)
						{
							TestEdgeUse u = uses[u_idx];
							if (visited[u.face_idx]) continue;
							if (@uv_near(uv_lo, u.uv_lo) && @uv_near(uv_hi, u.uv_hi))
							{
								visited[u.face_idx] = true;
								queue.push(u.face_idx);
							}
						}
					}
				}
			}

			islands.push(box);
		}
	};
}

macro void @extract_uv_islands(PolyMesh* m, List {UvIslandBox}* islands)
{
	@extract_uv_islands_with_map(m, islands, (sz[]){});
}

macro void @assert_valid_unwrap(PolyMesh* m, double min_coverage = 0.15)
{
	test::eq(m.uvs.len(), m.face_verts.len());
	test::gt(m.uvs.len(), 0);

	foreach (uv : m.uvs)
	{
		test::eq(math::is_finite(uv.x), true);
		test::eq(math::is_finite(uv.y), true);
		test::ge(uv.x, 0.0f);
		test::le(uv.x, 1.0f);
		test::ge(uv.y, 0.0f);
		test::le(uv.y, 1.0f);
	}

	double total_uv_area = 0.0;
	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		Face f = m.faces[fi];
		Vec2f uv0 = m.uvs[f.start];
		for (sz k = 1; k + 1 < f.count; k++)
		{
			Vec2f uv1 = m.uvs[f.start + k];
			Vec2f uv2 = m.uvs[f.start + k + 1];
			double area = 0.5 * (((double)uv1.x - (double)uv0.x) * ((double)uv2.y - (double)uv0.y)
				- ((double)uv1.y - (double)uv0.y) * ((double)uv2.x - (double)uv0.x));
			test::gt(area, 1e-9);
			total_uv_area += area;
		}
	}
	test::gt(total_uv_area, min_coverage);
	test::le(total_uv_area, 1.0 + 1e-4);

	List {UvIslandBox} islands;
	islands.init(mem);
	defer islands.free();
	@pool()
	{
		sz[] face_island = alloc::new_array(tmem, sz, m.faces.len());
		foreach (&fi : face_island) *fi = -1;
		@extract_uv_islands_with_map(m, &islands, face_island);
		test::gt(islands.len(), 0);

		foreach (isl : islands)
		{
			test::eq(isl.single_material, true);
		}
		@assert_no_cross_island_uv_overlap(m, &islands, face_island);
	};
}

macro double @material_uv_area(PolyMesh* m, MatId mat)
{
	double total = 0.0;
	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		Face f = m.faces[fi];
		if (f.material != mat) continue;
		Vec2f uv0 = m.uvs[f.start];
		for (sz k = 1; k + 1 < f.count; k++)
		{
			Vec2f uv1 = m.uvs[f.start + k];
			Vec2f uv2 = m.uvs[f.start + k + 1];
			total += 0.5 * (((double)uv1.x - (double)uv0.x) * ((double)uv2.y - (double)uv0.y)
				- ((double)uv1.y - (double)uv0.y) * ((double)uv2.x - (double)uv0.x));
		}
	}
	return total;
}

macro void @extract_material_uv_islands_with_map(PolyMesh* m, MatId mat, List {UvIslandBox}* islands, sz[] face_island)
{
	@pool()
	{
		sz fc = m.faces.len();
		if (fc == 0) return;

		HashMap {ulong, sz} edge_head;
		edge_head.tinit(m.face_verts.len() + 16);
		List {TestEdgeUse} uses;
		uses.tinit(m.face_verts.len() + 16);

		for (sz fi = 0; fi < fc; fi++)
		{
			Face f = m.faces[fi];
			if (f.material != mat) continue;
			for (sz k = 0; k < f.count; k++)
			{
				sz s0 = f.start + k;
				sz s1 = f.start + (k + 1) % f.count;
				uint v0 = m.face_verts[s0];
				uint v1 = m.face_verts[s1];
				if (v0 == v1) continue;

				uint lo = v0 < v1 ? v0 : v1;
				uint hi = v0 < v1 ? v1 : v0;
				Vec2f uv_lo = v0 < v1 ? m.uvs[s0] : m.uvs[s1];
				Vec2f uv_hi = v0 < v1 ? m.uvs[s1] : m.uvs[s0];
				ulong key = ((ulong)lo << 32) | (ulong)hi;

				sz prev = edge_head[key] ?? -1;
				sz idx = uses.len();
				uses.push({
					.face_idx = fi,
					.uv_lo = uv_lo,
					.uv_hi = uv_hi,
					.next = prev,
				});
				edge_head[key] = idx;
			}
		}

		bool[] visited = alloc::new_array(tmem, bool, fc);
		List {sz} queue;
		queue.tinit(fc);

		for (sz start = 0; start < fc; start++)
		{
			if (visited[start] || m.faces[start].material != mat) continue;
			visited[start] = true;
			queue.clear();
			queue.push(start);

			UvIslandBox box = {
				.min_u = float::max,
				.max_u = -float::max,
				.min_v = float::max,
				.max_v = -float::max,
				.mat = mat,
				.single_material = true,
				.face_count = 0,
			};

			sz island_idx = islands.len();
			sz qh = 0;
			while (qh < queue.len())
			{
				sz cur = queue[qh++];
				if (face_island.len > 0) face_island[cur] = island_idx;
				Face f = m.faces[cur];
				box.face_count++;

				for (sz k = 0; k < f.count; k++)
				{
					Vec2f uv = m.uvs[f.start + k];
					if (uv.x < box.min_u) box.min_u = uv.x;
					if (uv.x > box.max_u) box.max_u = uv.x;
					if (uv.y < box.min_v) box.min_v = uv.y;
					if (uv.y > box.max_v) box.max_v = uv.y;

					sz s0 = f.start + k;
					sz s1 = f.start + (k + 1) % f.count;
					uint v0 = m.face_verts[s0];
					uint v1 = m.face_verts[s1];
					if (v0 == v1) continue;

					uint lo = v0 < v1 ? v0 : v1;
					uint hi = v0 < v1 ? v1 : v0;
					Vec2f uv_lo = v0 < v1 ? m.uvs[s0] : m.uvs[s1];
					Vec2f uv_hi = v0 < v1 ? m.uvs[s1] : m.uvs[s0];
					ulong key = ((ulong)lo << 32) | (ulong)hi;

					if (try head = edge_head[key])
					{
						for (sz u_idx = head; u_idx >= 0; u_idx = uses[u_idx].next)
						{
							TestEdgeUse u = uses[u_idx];
							if (visited[u.face_idx]) continue;
							if (@uv_near(uv_lo, u.uv_lo) && @uv_near(uv_hi, u.uv_hi))
							{
								visited[u.face_idx] = true;
								queue.push(u.face_idx);
							}
						}
					}
				}
			}

			islands.push(box);
		}
	};
}

macro void @extract_material_uv_islands(PolyMesh* m, MatId mat, List {UvIslandBox}* islands)
{
	@extract_material_uv_islands_with_map(m, mat, islands, (sz[]){});
}

macro void @assert_valid_per_material_unwrap(PolyMesh* m, double min_per_mat_coverage = 0.20)
{
	test::eq(m.uvs.len(), m.face_verts.len());
	test::gt(m.uvs.len(), 0);

	foreach (uv : m.uvs)
	{
		test::eq(math::is_finite(uv.x), true);
		test::eq(math::is_finite(uv.y), true);
		test::ge(uv.x, 0.0f);
		test::le(uv.x, 1.0f);
		test::ge(uv.y, 0.0f);
		test::le(uv.y, 1.0f);
	}

	HashMap {uint, bool} seen_mats;
	seen_mats.init(mem);
	defer seen_mats.free();
	List {MatId} mats;
	mats.init(mem);
	defer mats.free();

	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		Face f = m.faces[fi];
		if (!seen_mats.has_key((uint)f.material))
		{
			seen_mats[(uint)f.material] = true;
			mats.push(f.material);
		}
		Vec2f uv0 = m.uvs[f.start];
		for (sz k = 1; k + 1 < f.count; k++)
		{
			Vec2f uv1 = m.uvs[f.start + k];
			Vec2f uv2 = m.uvs[f.start + k + 1];
			double area = 0.5 * (((double)uv1.x - (double)uv0.x) * ((double)uv2.y - (double)uv0.y)
				- ((double)uv1.y - (double)uv0.y) * ((double)uv2.x - (double)uv0.x));
			test::gt(area, 1e-9);
		}
	}

	List {UvIslandBox} islands;
	islands.init(mem);
	defer islands.free();

	foreach (mat : mats)
	{
		double mat_area = @material_uv_area(m, mat);
		test::gt(mat_area, min_per_mat_coverage);
		test::le(mat_area, 1.0 + 1e-4);

		islands.clear();
		@pool()
		{
			sz[] face_island = alloc::new_array(tmem, sz, m.faces.len());
			foreach (&fi : face_island) *fi = -1;
			@extract_material_uv_islands_with_map(m, mat, &islands, face_island);
			test::gt(islands.len(), 0);
			@assert_no_cross_island_uv_overlap(m, &islands, face_island);
		};
	}
}

macro void @assert_valid_tangents(TriMesh* tri)
{
	test::eq(tri.tangents.len(), tri.positions.len());
	test::gt(tri.tangents.len(), 0);

	for (sz i = 0; i < tri.tangents.len(); i++)
	{
		Vec4f t4 = tri.tangents[i];
		test::eq(math::is_finite(t4.x), true);
		test::eq(math::is_finite(t4.y), true);
		test::eq(math::is_finite(t4.z), true);
		test::eq(math::is_finite(t4.w), true);

		Vec3f t = { t4.x, t4.y, t4.z };
		float len = math::sqrt(t.dot(t));
		test::eq_approx(len, 1.0f, delta: 1e-4f);

		Vec3f n = tri.normals[i];
		float d = math::abs(t.dot(n));
		test::lt(d, 1e-4f);

		bool valid_w = math::abs(t4.w - 1.0f) < 1e-6f || math::abs(t4.w + 1.0f) < 1e-6f;
		test::eq(valid_w, true);
	}
}

fn void test_parse_uv_projection()
{
	test::eq(mesh::parse_uv_projection("box")!!, UvProjection.BOX);
	test::eq(mesh::parse_uv_projection("BOX")!!, UvProjection.BOX);
	test::eq(mesh::parse_uv_projection("Planar")!!, UvProjection.PLANAR);
	test::eq(mesh::parse_uv_projection("CYLINDRICAL")!!, UvProjection.CYLINDRICAL);
	test::@error(mesh::parse_uv_projection("spherical"), mesh::INVALID_UV_ARGS);
	test::@error(mesh::parse_uv_projection(""), mesh::INVALID_UV_ARGS);
}

fn void test_uv_unwrap_box()
{
	PolyMesh box = mesh::prim_box(4.0, 1.0, 0.25)!!;
	defer box.free();

	mesh::op_uv_unwrap(&box, margin: 0.02)!!;
	@assert_valid_unwrap(&box, 0.35);

	List {UvIslandBox} islands;
	islands.init(mem);
	defer islands.free();
	@extract_uv_islands(&box, &islands);
	test::eq(islands.len(), 6);

	// Verify exact margin gutter >= 0.02 between every pair of island bboxes and outer borders.
	foreach (isl : islands)
	{
		test::ge(isl.min_u, 0.02f - 1e-4f);
		test::le(isl.max_u, 0.98f + 1e-4f);
		test::ge(isl.min_v, 0.02f - 1e-4f);
		test::le(isl.max_v, 0.98f + 1e-4f);
	}
	for (sz i = 0; i < islands.len(); i++)
	{
		for (sz j = i + 1; j < islands.len(); j++)
		{
			UvIslandBox a = islands[i];
			UvIslandBox b = islands[j];
			float sep_u = math::max(b.min_u - a.max_u, a.min_u - b.max_u);
			float sep_v = math::max(b.min_v - a.max_v, a.min_v - b.max_v);
			test::ge(math::max(sep_u, sep_v), 0.02f - 2e-4f);
		}
	}

	// Verify uniform texel density across 16:1 face area ratio (4.0 vs 1.0 vs 0.25).
	double min_density = double::max;
	double max_density = 0.0;
	for (sz fi = 0; fi < box.faces.len(); fi++)
	{
		Face f = box.faces[fi];
		double area_3d = box.face_area(fi);
		double area_uv = 0.0;
		Vec2f uv0 = box.uvs[f.start];
		for (sz k = 1; k + 1 < f.count; k++)
		{
			Vec2f uv1 = box.uvs[f.start + k];
			Vec2f uv2 = box.uvs[f.start + k + 1];
			area_uv += 0.5 * (((double)uv1.x - (double)uv0.x) * ((double)uv2.y - (double)uv0.y)
				- ((double)uv1.y - (double)uv0.y) * ((double)uv2.x - (double)uv0.x));
		}
		double ratio = area_uv / area_3d;
		if (ratio < min_density) min_density = ratio;
		if (ratio > max_density) max_density = ratio;
	}
	test::eq_approx(max_density / min_density, 1.0, delta: 1e-3);
}

fn void test_uv_unwrap_beveled_box()
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();

	PolyMesh beveled = mesh::op_bevel_edges(&box, { .kind = ALL }, 0.08, segs: 2)!!;
	defer beveled.free();

	mesh::op_uv_unwrap(&beveled)!!;
	@assert_valid_unwrap(&beveled, 0.25);
}

fn void test_uv_unwrap_cylinder()
{
	PolyMesh cyl = mesh::prim_cyl(0.5, 1.5, segs: 24)!!;
	defer cyl.free();

	mesh::op_uv_unwrap(&cyl)!!;
	@assert_valid_unwrap(&cyl, 0.30);

	// LSCM unrolls a cylinder's developable curved sides nearly isometrically:
	// verify side quads have uniform texel density (planar fallback would squash edges by >3x).
	double min_side_density = double::max;
	double max_side_density = 0.0;
	for (sz fi = 0; fi < cyl.faces.len(); fi++)
	{
		if (math::abs(cyl.face_normal(fi).y) > 0.5) continue; // skip end caps
		Face f = cyl.faces[fi];
		double area_3d = cyl.face_area(fi);
		double area_uv = 0.0;
		Vec2f uv0 = cyl.uvs[f.start];
		for (sz k = 1; k + 1 < f.count; k++)
		{
			Vec2f uv1 = cyl.uvs[f.start + k];
			Vec2f uv2 = cyl.uvs[f.start + k + 1];
			area_uv += 0.5 * (((double)uv1.x - (double)uv0.x) * ((double)uv2.y - (double)uv0.y)
				- ((double)uv1.y - (double)uv0.y) * ((double)uv2.x - (double)uv0.x));
		}
		double ratio = area_uv / area_3d;
		if (ratio < min_side_density) min_side_density = ratio;
		if (ratio > max_side_density) max_side_density = ratio;
	}
	test::lt(max_side_density / min_side_density, 1.10);
}

fn void test_uv_unwrap_sphere()
{
	PolyMesh sphere = mesh::prim_sphere(1.0, segs: 24, rings: 16)!!;
	defer sphere.free();

	mesh::op_uv_unwrap(&sphere)!!;
	@assert_valid_unwrap(&sphere, 0.25);
}

fn void test_uv_unwrap_torus()
{
	PolyMesh torus = mesh::prim_torus(1.0, 0.3, major_segs: 32, minor_segs: 16)!!;
	defer torus.free();

	mesh::op_uv_unwrap(&torus)!!;
	@assert_valid_unwrap(&torus, 0.20);
}

fn void test_uv_unwrap_additional_primitives_and_margins()
{
	PolyMesh ico = mesh::prim_icosphere(1.0, subdiv: 2)!!;
	defer ico.free();
	mesh::op_uv_unwrap(&ico)!!;
	@assert_valid_unwrap(&ico, 0.25);

	PolyMesh capsule = mesh::prim_capsule(0.4, 1.0, segs: 20, rings: 6)!!;
	defer capsule.free();
	mesh::op_uv_unwrap(&capsule)!!;
	@assert_valid_unwrap(&capsule, 0.25);

	PolyMesh cone = mesh::prim_cone(0.6, 0.0, 1.2, segs: 20)!!;
	defer cone.free();
	mesh::op_uv_unwrap(&cone)!!;
	@assert_valid_unwrap(&cone, 0.25);

	PolyMesh plane = mesh::prim_plane(2.0, 3.0, segs_x: 4, segs_z: 4)!!;
	defer plane.free();
	mesh::op_uv_unwrap(&plane, margin: 0.0)!!;
	@assert_valid_unwrap(&plane, 0.60);

	// Extreme margin (0.2) on a multi-chart mesh must still succeed cleanly without overlap.
	PolyMesh ico_tight = mesh::prim_icosphere(1.0, subdiv: 1)!!;
	defer ico_tight.free();
	mesh::op_uv_unwrap(&ico_tight, angle_deg: 5.0, margin: 0.2)!!;
	@assert_valid_unwrap(&ico_tight, 0.15);
}

fn void test_uv_unwrap_multi_material_box()
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();

	// Assign distinct materials to top, bottom, and sides, then unwrap with high angle threshold
	// (120 deg > 90 deg cube creases) to prove material boundaries strictly split charts.
	mesh::op_set_faces_material(&box, { .kind = TOP }, 1);
	mesh::op_set_faces_material(&box, { .kind = BOTTOM }, 2);

	mesh::op_uv_unwrap(&box, angle_deg: 120.0, margin: 0.02)!!;
	@assert_valid_unwrap(&box, 0.20);

	List {UvIslandBox} islands;
	islands.init(mem);
	defer islands.free();
	@extract_uv_islands(&box, &islands);

	test::ge(islands.len(), 3);
	for (sz i = 0; i < islands.len(); i++)
	{
		test::eq(islands[i].single_material, true);
		for (sz j = i + 1; j < islands.len(); j++)
		{
			if (islands[i].mat != islands[j].mat)
			{
				test::eq(@boxes_overlap(islands[i], islands[j]), false);
			}
		}
	}
}

fn void test_uv_atlas_pack_shared_meshes()
{
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();
	PolyMesh cyl = mesh::prim_cyl(0.4, 1.2, segs: 20)!!;
	defer cyl.free();

	PolyMesh*[2] parts = { &box, &cyl };
	mesh::op_atlas_pack(parts[..], angle_deg: 45.0, margin: 0.015)!!;

	// Each individual mesh must have valid, non-overlapping positive-area UVs in [0, 1]^2.
	@assert_valid_unwrap(&box, 0.05);
	@assert_valid_unwrap(&cyl, 0.05);

	List {UvIslandBox} box_islands;
	box_islands.init(mem);
	defer box_islands.free();
	@extract_uv_islands(&box, &box_islands);

	List {UvIslandBox} cyl_islands;
	cyl_islands.init(mem);
	defer cyl_islands.free();
	@extract_uv_islands(&cyl, &cyl_islands);

	test::gt(box_islands.len(), 0);
	test::gt(cyl_islands.len(), 0);

	// No UV triangle from `box` may overlap any UV triangle from `cyl`.
	for (sz fb = 0; fb < box.faces.len(); fb++)
	{
		for (sz fc = 0; fc < cyl.faces.len(); fc++)
		{
			test::eq(@faces_uv_overlap(&box, fb, &cyl, fc), false);
		}
	}

	// Combined UV coverage across both meshes should fill the shared atlas tightly.
	double combined_area = 0.0;
	foreach (m : parts)
	{
		for (sz fi = 0; fi < m.faces.len(); fi++)
		{
			Face f = m.faces[fi];
			Vec2f uv0 = m.uvs[f.start];
			for (sz k = 1; k + 1 < f.count; k++)
			{
				Vec2f uv1 = m.uvs[f.start + k];
				Vec2f uv2 = m.uvs[f.start + k + 1];
				combined_area += 0.5 * (((double)uv1.x - (double)uv0.x) * ((double)uv2.y - (double)uv0.y)
					- ((double)uv1.y - (double)uv0.y) * ((double)uv2.x - (double)uv0.x));
			}
		}
	}
	test::gt(combined_area, 0.30);
	test::le(combined_area, 1.0 + 1e-4);
}

fn void test_uv_project_box_planar_cylindrical()
{
	// BOX projection on a unit box scaled by 2.0 produces exact 2x2 face extents.
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();
	mesh::op_uv_project(&box, BOX, scale: 2.0)!!;
	test::eq(box.uvs.len(), box.face_verts.len());
	for (sz fi = 0; fi < box.faces.len(); fi++)
	{
		Face f = box.faces[fi];
		Vec2f uv0 = box.uvs[f.start];
		Vec2f uv1 = box.uvs[f.start + 1];
		Vec2f uv2 = box.uvs[f.start + 2];
		double area = 0.5 * (((double)uv1.x - (double)uv0.x) * ((double)uv2.y - (double)uv0.y)
			- ((double)uv1.y - (double)uv0.y) * ((double)uv2.x - (double)uv0.x));
		test::eq_approx(area, 2.0, delta: 1e-5);
	}

	// PLANAR projection along Y on a 4x2 XZ plane maps X and -Z directly.
	PolyMesh plane = mesh::prim_plane(4.0, 2.0, segs_x: 2, segs_z: 2)!!;
	defer plane.free();
	mesh::op_uv_project(&plane, PLANAR, scale: 0.5, axis: Y)!!;
	test::eq(plane.uvs.len(), plane.face_verts.len());
	double min_u = double::max;
	double max_u = -double::max;
	double min_v = double::max;
	double max_v = -double::max;
	foreach (uv : plane.uvs)
	{
		if ((double)uv.x < min_u) min_u = (double)uv.x;
		if ((double)uv.x > max_u) max_u = (double)uv.x;
		if ((double)uv.y < min_v) min_v = (double)uv.y;
		if ((double)uv.y > max_v) max_v = (double)uv.y;
	}
	test::eq_approx(max_u - min_u, 2.0, delta: 1e-5);
	test::eq_approx(max_v - min_v, 1.0, delta: 1e-5);

	// CYLINDRICAL projection on both even- and odd-segment cylinders + sphere must be seam-free:
	// no triangle may span `du > 0.5`.
	PolyMesh cyl_even = mesh::prim_cyl(0.5, 1.0, segs: 24, axis: Y)!!;
	defer cyl_even.free();
	PolyMesh cyl_odd = mesh::prim_cyl(0.5, 1.0, segs: 23, axis: Z)!!;
	defer cyl_odd.free();
	PolyMesh sphere = mesh::prim_sphere(1.0, segs: 24, rings: 12)!!;
	defer sphere.free();

	mesh::op_uv_project(&cyl_even, CYLINDRICAL, scale: 1.0, axis: Y)!!;
	mesh::op_uv_project(&cyl_odd, CYLINDRICAL, scale: 1.0, axis: Z)!!;
	mesh::op_uv_project(&sphere, CYLINDRICAL, scale: 1.0, axis: Y)!!;

	PolyMesh*[3] cyl_meshes = { &cyl_even, &cyl_odd, &sphere };
	foreach (cm : cyl_meshes)
	{
		test::eq(cm.uvs.len(), cm.face_verts.len());
		TriMesh tri = cm.triangulate(mem);
		defer tri.free();
		for (sz ti = 0; ti + 2 < tri.indices.len(); ti += 3)
		{
			Vec2f u0 = tri.uvs[tri.indices[ti]];
			Vec2f u1 = tri.uvs[tri.indices[ti + 1]];
			Vec2f u2 = tri.uvs[tri.indices[ti + 2]];
			float lo_u = math::min(u0.x, math::min(u1.x, u2.x));
			float hi_u = math::max(u0.x, math::max(u1.x, u2.x));
			test::le(hi_u - lo_u, 0.5f);
		}
	}
}

fn void test_compute_tangents_unwrapped_and_fallback()
{
	// 1. Unwrapped sphere + beveled box: finite unit tangents orthogonal to smooth normals.
	PolyMesh sphere = mesh::prim_sphere(1.0, segs: 20, rings: 12)!!;
	defer sphere.free();
	mesh::op_uv_unwrap(&sphere)!!;

	TriMesh tri_s = sphere.triangulate(mem);
	defer tri_s.free();
	mesh::compute_tangents(&tri_s);
	@assert_valid_tangents(&tri_s);

	// 2. Fallback when `tri.uvs` is empty (no UV unwrap performed).
	PolyMesh box_no_uv = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box_no_uv.free();
	box_no_uv.uvs.clear();
	box_no_uv.uvs_auto = false;
	TriMesh tri_no_uv = box_no_uv.triangulate(mem);
	defer tri_no_uv.free();
	test::eq(tri_no_uv.uvs.len(), 0);

	mesh::compute_tangents(&tri_no_uv);
	@assert_valid_tangents(&tri_no_uv);
	foreach (t4 : tri_no_uv.tangents)
	{
		test::eq_approx(t4.w, 1.0f, delta: 1e-6f);
	}

	// 3. Handedness sign check under glTF 2.0 / OpenGL convention (B = cross(N, T) * w = -dP/dv).
	// Planar Y projection sets u = +X and v = -Z, so N = +Y, T = +X, N x T = -Z, while -dP/dv = +Z -> w = -1.
	PolyMesh quad = mesh::prim_plane(1.0, 1.0)!!;
	defer quad.free();
	mesh::op_uv_project(&quad, PLANAR, scale: 1.0, axis: Y)!!;

	TriMesh tri_pos = quad.triangulate(mem);
	defer tri_pos.free();
	mesh::compute_tangents(&tri_pos);
	@assert_valid_tangents(&tri_pos);
	for (sz i = 0; i < tri_pos.tangents.len(); i++)
	{
		Vec4f t4 = tri_pos.tangents[i];
		Vec3f n = tri_pos.normals[i];
		Vec3f t = { t4.x, t4.y, t4.z };
		Vec3f b = n.cross(t) * t4.w;
		test::eq_approx(t4.x, 1.0f, delta: 1e-4f);
		test::eq_approx(t4.w, -1.0f, delta: 1e-6f);
		test::eq_approx(b.x, 0.0f, delta: 1e-4f);
		test::eq_approx(b.y, 0.0f, delta: 1e-4f);
		test::eq_approx(b.z, 1.0f, delta: 1e-4f);
	}

	// Flip U on the quad to invert UV handedness -> w flips to +1.0f while B = -dP/dv stays +Z.
	foreach (&uv : quad.uvs) uv.x = -uv.x;
	TriMesh tri_neg = quad.triangulate(mem);
	defer tri_neg.free();
	mesh::compute_tangents(&tri_neg);
	@assert_valid_tangents(&tri_neg);
	for (sz i = 0; i < tri_neg.tangents.len(); i++)
	{
		Vec4f t4 = tri_neg.tangents[i];
		Vec3f n = tri_neg.normals[i];
		Vec3f t = { t4.x, t4.y, t4.z };
		Vec3f b = n.cross(t) * t4.w;
		test::eq_approx(t4.x, -1.0f, delta: 1e-4f);
		test::eq_approx(t4.w, 1.0f, delta: 1e-6f);
		test::eq_approx(b.x, 0.0f, delta: 1e-4f);
		test::eq_approx(b.y, 0.0f, delta: 1e-4f);
		test::eq_approx(b.z, 1.0f, delta: 1e-4f);
	}

	// 4. Degenerate (all-zero) UVs must cleanly fall back to orthonormal unit tangents with w = +1.
	foreach (&uv : tri_neg.uvs) *uv = { 0.0f, 0.0f };
	mesh::compute_tangents(&tri_neg);
	@assert_valid_tangents(&tri_neg);
	foreach (t4 : tri_neg.tangents)
	{
		test::eq_approx(t4.w, 1.0f, delta: 1e-6f);
	}

	// 5. Empty TriMesh is a safe no-op.
	TriMesh tri_empty;
	tri_empty.init(mem);
	defer tri_empty.free();
	mesh::compute_tangents(&tri_empty);
	test::eq(tri_empty.tangents.len(), 0);

	// 6. flip_v=true maps glTF top-down V (+Z on +Y faces, -Y on walls) with w = +1.0f.
	PolyMesh quad_gltf = mesh::prim_plane(1.0, 1.0)!!;
	defer quad_gltf.free();
	mesh::op_uv_project(&quad_gltf, PLANAR, scale: 1.0, axis: Y, flip_v: true)!!;
	TriMesh tri_gltf = quad_gltf.triangulate(mem);
	defer tri_gltf.free();
	mesh::compute_tangents(&tri_gltf);
	@assert_valid_tangents(&tri_gltf);
	for (sz i = 0; i < tri_gltf.tangents.len(); i++)
	{
		Vec4f t4 = tri_gltf.tangents[i];
		test::eq_approx(t4.x, 1.0f, delta: 1e-4f);
		test::eq_approx(t4.w, 1.0f, delta: 1e-6f);
	}
}

fn void test_uv_empty_invalid_args_and_no_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	PolyMesh empty;
	empty.init(&tracker);
	mesh::op_uv_unwrap(&empty)!!;
	test::eq(empty.uvs.len(), 0);
	mesh::op_uv_project(&empty, BOX)!!;
	test::eq(empty.uvs.len(), 0);

	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
	PolyMesh cyl = mesh::prim_cyl(0.5, 1.0, segs: 16, allocator: &tracker)!!;
	PolyMesh torus = mesh::prim_torus(1.0, 0.3, major_segs: 24, minor_segs: 12, allocator: &tracker)!!;

	// Invalid argument error paths.
	test::@error(mesh::op_uv_project(&box, BOX, scale: 0.0), mesh::INVALID_UV_ARGS);
	test::@error(mesh::op_uv_project(&box, PLANAR, scale: -1.0), mesh::INVALID_UV_ARGS);
	test::@error(mesh::op_uv_project(&box, CYLINDRICAL, scale: double::nan), mesh::INVALID_UV_ARGS);
	test::@error(mesh::op_uv_project(&box, BOX, scale: double::inf), mesh::INVALID_UV_ARGS);

	test::@error(mesh::op_uv_unwrap(&box, angle_deg: 0.0), mesh::INVALID_UV_ARGS);
	test::@error(mesh::op_uv_unwrap(&box, angle_deg: -10.0), mesh::INVALID_UV_ARGS);
	test::@error(mesh::op_uv_unwrap(&box, angle_deg: 181.0), mesh::INVALID_UV_ARGS);
	test::@error(mesh::op_uv_unwrap(&box, angle_deg: double::nan), mesh::INVALID_UV_ARGS);
	test::@error(mesh::op_uv_unwrap(&box, margin: -0.01), mesh::INVALID_UV_ARGS);
	test::@error(mesh::op_uv_unwrap(&box, margin: 0.25), mesh::INVALID_UV_ARGS);
	test::@error(mesh::op_uv_unwrap(&box, margin: double::inf), mesh::INVALID_UV_ARGS);

	PolyMesh*[2] pair = { &box, &cyl };
	test::@error(mesh::op_atlas_pack(pair[..], angle_deg: 0.0), mesh::INVALID_UV_ARGS);
	test::@error(mesh::op_atlas_pack(pair[..], margin: 0.3), mesh::INVALID_UV_ARGS);

	PolyMesh*[1] only_empty = { &empty };
	mesh::op_atlas_pack(only_empty[..])!!;
	test::eq(empty.uvs.len(), 0);

	// Happy paths across all APIs backed by TrackingAllocator.
	mesh::op_uv_project(&box, BOX, scale: 1.0)!!;
	mesh::op_uv_project(&cyl, CYLINDRICAL, scale: 1.0)!!;
	mesh::op_uv_unwrap(&torus, angle_deg: 45.0, margin: 0.01)!!;
	PolyMesh*[3] mixed = { &empty, &box, &cyl };
	mesh::op_atlas_pack(mixed[..], angle_deg: 45.0, margin: 0.01)!!;
	test::eq(empty.uvs.len(), 0);
	test::eq(box.uvs.len(), box.face_verts.len());
	test::eq(cyl.uvs.len(), cyl.face_verts.len());

	TriMesh tri = torus.triangulate(&tracker);
	mesh::compute_tangents(&tri);
	@assert_valid_tangents(&tri);
	tri.free();

	torus.free();
	cyl.free();
	box.free();
	empty.free();

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_uv_unwrap_per_material_asymmetric_box()
{
	// 4 x 1 x 1 box: mat 0 has 5 faces (area 17), mat 1 has 1 small end cap (area 1).
	PolyMesh shared = mesh::prim_box(4.0, 1.0, 1.0)!!;
	defer shared.free();
	mesh::op_set_faces_material(&shared, { .kind = RIGHT }, 1);

	PolyMesh per_mat = shared.clone(mem);
	defer per_mat.free();

	mesh::op_uv_unwrap(&shared, angle_deg: 45.0, margin: 0.01)!!;
	mesh::op_uv_unwrap_per_material(&per_mat, angle_deg: 45.0, margin: 0.01)!!;

	@assert_valid_unwrap(&shared, 0.30);
	@assert_valid_per_material_unwrap(&per_mat, 0.45);

	double shared_m1 = @material_uv_area(&shared, 1);
	double per_mat_m1 = @material_uv_area(&per_mat, 1);
	double per_mat_m0 = @material_uv_area(&per_mat, 0);

	// Under shared unwrap, mat 1 gets a tiny fraction (< 0.25); per-material fills ~96% of [0, 1]^2.
	test::lt(shared_m1, 0.15);
	test::gt(per_mat_m1, 0.90);
	test::gt(per_mat_m1, shared_m1 * 10.0);
	test::gt(per_mat_m0, 0.45);

	// Verify mat 0 keeps uniform texel density across its 5 faces (4:1 area ratio).
	double min_d = double::max;
	double max_d = 0.0;
	for (sz fi = 0; fi < per_mat.faces.len(); fi++)
	{
		Face f = per_mat.faces[fi];
		if (f.material != 0) continue;
		double area_3d = per_mat.face_area(fi);
		double area_uv = 0.0;
		Vec2f uv0 = per_mat.uvs[f.start];
		for (sz k = 1; k + 1 < f.count; k++)
		{
			Vec2f uv1 = per_mat.uvs[f.start + k];
			Vec2f uv2 = per_mat.uvs[f.start + k + 1];
			area_uv += 0.5 * (((double)uv1.x - (double)uv0.x) * ((double)uv2.y - (double)uv0.y)
				- ((double)uv1.y - (double)uv0.y) * ((double)uv2.x - (double)uv0.x));
		}
		double d = area_uv / area_3d;
		if (d < min_d) min_d = d;
		if (d > max_d) max_d = d;
	}
	test::eq_approx(max_d / min_d, 1.0, delta: 1e-3);

	// Verify mat 1 respects border margin 0.01 on all 4 sides.
	List {UvIslandBox} m1_islands;
	m1_islands.init(mem);
	defer m1_islands.free();
	@extract_material_uv_islands(&per_mat, 1, &m1_islands);
	test::eq(m1_islands.len(), 1);
	test::ge(m1_islands[0].min_u, 0.01f - 1e-4f);
	test::le(m1_islands[0].max_u, 0.99f + 1e-4f);
	test::ge(m1_islands[0].min_v, 0.01f - 1e-4f);
	test::le(m1_islands[0].max_v, 0.99f + 1e-4f);
}

fn void test_uv_unwrap_per_material_three_material_assembly()
{
	PolyMesh big = mesh::prim_box(3.0, 2.0, 2.0)!!;
	defer big.free();
	big.set_material(0);

	PolyMesh cyl = mesh::prim_cyl(0.5, 1.5, segs: 20)!!;
	defer cyl.free();
	mesh::op_move(&cyl, 3.0, 0.0, 0.0);
	cyl.set_material(1);

	PolyMesh small = mesh::prim_box(0.4, 0.4, 0.4)!!;
	defer small.free();
	mesh::op_move(&small, -2.5, 0.0, 0.0);
	small.set_material(5); // non-consecutive MatId to verify sparse material bucketing

	PolyMesh[3] parts = { big, cyl, small };
	PolyMesh shared = mesh::op_merge(parts[..], mem);
	defer shared.free();

	PolyMesh per_mat = shared.clone(mem);
	defer per_mat.free();

	mesh::op_uv_unwrap(&shared, angle_deg: 45.0, margin: 0.01)!!;
	mesh::op_uv_unwrap_per_material(&per_mat, angle_deg: 45.0, margin: 0.01)!!;

	@assert_valid_unwrap(&shared, 0.30);
	@assert_valid_per_material_unwrap(&per_mat, 0.35);

	// Small accent part (mat 5) and cylinder (mat 1) gain massive UV area under per-material packing.
	double shared_m1 = @material_uv_area(&shared, 1);
	double shared_m5 = @material_uv_area(&shared, 5);
	double per_mat_m0 = @material_uv_area(&per_mat, 0);
	double per_mat_m1 = @material_uv_area(&per_mat, 1);
	double per_mat_m5 = @material_uv_area(&per_mat, 5);

	test::lt(shared_m5, 0.05);
	test::gt(per_mat_m5, 0.55);
	test::lt(shared_m1, 0.25);
	test::gt(per_mat_m1, 0.35);
	test::gt(per_mat_m0, 0.45);
	test::gt(per_mat_m5, shared_m5 * 10.0);
}

fn void test_uv_unwrap_per_material_single_material_and_many_charts()
{
	// Single-material mesh must produce valid UVs matching `op_uv_unwrap` identically.
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0)!!;
	defer box.free();
	PolyMesh bevel_a = mesh::op_bevel_edges(&box, { .kind = ALL }, 0.08, segs: 2)!!;
	defer bevel_a.free();
	PolyMesh bevel_b = bevel_a.clone(mem);
	defer bevel_b.free();

	mesh::op_uv_unwrap(&bevel_a, angle_deg: 45.0, margin: 0.01)!!;
	mesh::op_uv_unwrap_per_material(&bevel_b, angle_deg: 45.0, margin: 0.01)!!;

	@assert_valid_unwrap(&bevel_b, 0.25);
	test::eq(bevel_a.uvs.len(), bevel_b.uvs.len());
	for (sz i = 0; i < bevel_a.uvs.len(); i++)
	{
		test::eq_approx(bevel_a.uvs[i].x, bevel_b.uvs[i].x, delta: 1e-6f);
		test::eq_approx(bevel_a.uvs[i].y, bevel_b.uvs[i].y, delta: 1e-6f);
	}

	// Many small charts in one material group (320 split icosphere triangles) + a 6-chart material:
	// gutter clamping must keep packing tight without starving scale or causing overlap.
	PolyMesh ico = mesh::prim_icosphere(1.0, subdiv: 2)!!;
	defer ico.free();
	ico.set_material(0);

	PolyMesh accent = mesh::prim_box(0.5, 0.5, 0.5)!!;
	defer accent.free();
	mesh::op_move(&accent, 2.5, 0.0, 0.0);
	accent.set_material(1);

	PolyMesh[2] parts = { ico, accent };
	PolyMesh dense = mesh::op_merge(parts[..], mem);
	defer dense.free();

	mesh::op_uv_unwrap_per_material(&dense, angle_deg: 5.0, margin: 0.02)!!;
	@assert_valid_per_material_unwrap(&dense, 0.25);
	test::gt(@material_uv_area(&dense, 1), 0.55);
}

fn void test_uv_unwrap_per_material_args_empty_and_no_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	PolyMesh empty;
	empty.init(&tracker);
	mesh::op_uv_unwrap_per_material(&empty)!!;
	test::eq(empty.uvs.len(), 0);

	PolyMesh box = mesh::prim_box(2.0, 1.0, 1.0, &tracker)!!;
	mesh::op_set_faces_material(&box, { .kind = TOP }, 1);
	mesh::op_set_faces_material(&box, { .kind = BOTTOM }, 2);

	// Invalid argument guards must match `op_uv_unwrap`.
	test::@error(mesh::op_uv_unwrap_per_material(&box, angle_deg: 0.0), mesh::INVALID_UV_ARGS);
	test::@error(mesh::op_uv_unwrap_per_material(&box, angle_deg: -5.0), mesh::INVALID_UV_ARGS);
	test::@error(mesh::op_uv_unwrap_per_material(&box, angle_deg: 181.0), mesh::INVALID_UV_ARGS);
	test::@error(mesh::op_uv_unwrap_per_material(&box, angle_deg: double::nan), mesh::INVALID_UV_ARGS);
	test::@error(mesh::op_uv_unwrap_per_material(&box, angle_deg: double::inf), mesh::INVALID_UV_ARGS);
	test::@error(mesh::op_uv_unwrap_per_material(&box, margin: -0.01), mesh::INVALID_UV_ARGS);
	test::@error(mesh::op_uv_unwrap_per_material(&box, margin: 0.25), mesh::INVALID_UV_ARGS);
	test::@error(mesh::op_uv_unwrap_per_material(&box, margin: double::nan), mesh::INVALID_UV_ARGS);
	test::@error(mesh::op_uv_unwrap_per_material(&box, margin: double::inf), mesh::INVALID_UV_ARGS);

	// Happy paths: multi-material and single-material under TrackingAllocator.
	mesh::op_uv_unwrap_per_material(&box, angle_deg: 45.0, margin: 0.01)!!;
	test::eq(box.uvs.len(), box.face_verts.len());

	PolyMesh single = mesh::prim_cyl(0.5, 1.0, segs: 16, allocator: &tracker)!!;
	mesh::op_uv_unwrap_per_material(&single, angle_deg: 45.0, margin: 0.01)!!;
	test::eq(single.uvs.len(), single.face_verts.len());

	// Unwrapping a mesh with 0 faces must clear any stale UVs cleanly.
	empty.uvs.push({ 0.25f, 0.75f });
	mesh::op_uv_unwrap_per_material(&empty)!!;
	test::eq(empty.uvs.len(), 0);

	single.free();
	box.free();
	empty.free();

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

macro sz @count_smooth_region_seams(PolyMesh* m, double min_z, double max_abs_x, double min_ndot)
{
	sz count = 0;
	@pool()
	{
		sz fc = m.faces.len();
		HashMap {ulong, sz} edge_head;
		edge_head.tinit(m.face_verts.len() + 16);
		List {TestEdgeUse} uses;
		uses.tinit(m.face_verts.len() + 16);

		for (sz fi = 0; fi < fc; fi++)
		{
			Face f = m.faces[fi];
			for (sz k = 0; k < f.count; k++)
			{
				sz s0 = f.start + k;
				sz s1 = f.start + (k + 1) % f.count;
				uint v0 = m.face_verts[s0];
				uint v1 = m.face_verts[s1];
				if (v0 == v1) continue;
				uint lo = v0 < v1 ? v0 : v1;
				uint hi = v0 < v1 ? v1 : v0;
				Vec2f uv_lo = v0 < v1 ? m.uvs[s0] : m.uvs[s1];
				Vec2f uv_hi = v0 < v1 ? m.uvs[s1] : m.uvs[s0];
				ulong key = ((ulong)lo << 32) | (ulong)hi;

				sz prev = edge_head[key] ?? -1;
				sz idx = uses.len();
				uses.push({ .face_idx = fi, .uv_lo = uv_lo, .uv_hi = uv_hi, .next = prev });
				edge_head[key] = idx;
			}
		}

		for (sz fi = 0; fi < fc; fi++)
		{
			Face f = m.faces[fi];
			for (sz k = 0; k < f.count; k++)
			{
				sz s0 = f.start + k;
				sz s1 = f.start + (k + 1) % f.count;
				uint v0 = m.face_verts[s0];
				uint v1 = m.face_verts[s1];
				if (v0 == v1) continue;
				uint lo = v0 < v1 ? v0 : v1;
				uint hi = v0 < v1 ? v1 : v0;
				Vec2f uv_lo = v0 < v1 ? m.uvs[s0] : m.uvs[s1];
				Vec2f uv_hi = v0 < v1 ? m.uvs[s1] : m.uvs[s0];
				ulong key = ((ulong)lo << 32) | (ulong)hi;

				for (sz u_idx = edge_head[key] ?? -1; u_idx >= 0; u_idx = uses[u_idx].next)
				{
					TestEdgeUse u = uses[u_idx];
					if (u.face_idx <= fi) continue;
					if (@uv_near(uv_lo, u.uv_lo) && @uv_near(uv_hi, u.uv_hi)) continue;

					Vec3d mid = (m.verts[v0] + m.verts[v1]) * 0.5;
					double ndot = m.face_normal(fi).dot(m.face_normal(u.face_idx));
					if (mid.z > min_z && math::abs(mid.x) < max_abs_x && ndot > min_ndot)
					{
						count++;
					}
				}
			}
		}
	};
	return count;
}

fn void test_compute_tangents_gltf_opengl_handedness()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	// 1. Front-facing +Z quad with glTF top-left UVs: u increases along +X, v increases along -Y.
	// OpenGL normal maps encode +G pointing UP the image (-dP/dv = +Y), so T = (+1,0,0), w = +1,
	// and B = cross(N, T) * w = (0, +1, 0).
	PolyMesh quad;
	quad.init(&tracker);
	quad.add_vert({ 0.0, 0.0, 0.0 });
	quad.add_vert({ 1.0, 0.0, 0.0 });
	quad.add_vert({ 1.0, 1.0, 0.0 });
	quad.add_vert({ 0.0, 1.0, 0.0 });
	quad.add_face({ 0, 1, 2, 3 });
	quad.uvs.push({ 0.0f, 1.0f });
	quad.uvs.push({ 1.0f, 1.0f });
	quad.uvs.push({ 1.0f, 0.0f });
	quad.uvs.push({ 0.0f, 0.0f });

	TriMesh tri_std = quad.triangulate(&tracker);
	mesh::compute_tangents(&tri_std);
	@assert_valid_tangents(&tri_std);

	for (sz i = 0; i < tri_std.tangents.len(); i++)
	{
		Vec4f t4 = tri_std.tangents[i];
		Vec3f n = tri_std.normals[i];
		Vec3f t = { t4.x, t4.y, t4.z };
		Vec3f b = n.cross(t) * t4.w;

		test::eq_approx(n.z, 1.0f, delta: 1e-4f);
		test::eq_approx(t.x, 1.0f, delta: 1e-4f);
		test::eq_approx(t.y, 0.0f, delta: 1e-4f);
		test::eq_approx(t.z, 0.0f, delta: 1e-4f);
		test::eq_approx(t4.w, 1.0f, delta: 1e-6f);
		test::eq_approx(b.x, 0.0f, delta: 1e-4f);
		test::eq_approx(b.y, 1.0f, delta: 1e-4f);
		test::eq_approx(b.z, 0.0f, delta: 1e-4f);
	}
	tri_std.free();

	// 2. Mirrored UV quad: u increases along -X, v still increases along -Y.
	// T flips to (-1, 0, 0) and w flips to -1 so B = cross(N, T) * w stays (0, +1, 0).
	quad.uvs[0] = { 1.0f, 1.0f };
	quad.uvs[1] = { 0.0f, 1.0f };
	quad.uvs[2] = { 0.0f, 0.0f };
	quad.uvs[3] = { 1.0f, 0.0f };

	TriMesh tri_mirror = quad.triangulate(&tracker);
	mesh::compute_tangents(&tri_mirror);
	@assert_valid_tangents(&tri_mirror);

	for (sz i = 0; i < tri_mirror.tangents.len(); i++)
	{
		Vec4f t4 = tri_mirror.tangents[i];
		Vec3f n = tri_mirror.normals[i];
		Vec3f t = { t4.x, t4.y, t4.z };
		Vec3f b = n.cross(t) * t4.w;

		test::eq_approx(t.x, -1.0f, delta: 1e-4f);
		test::eq_approx(t.y, 0.0f, delta: 1e-4f);
		test::eq_approx(t.z, 0.0f, delta: 1e-4f);
		test::eq_approx(t4.w, -1.0f, delta: 1e-6f);
		test::eq_approx(b.x, 0.0f, delta: 1e-4f);
		test::eq_approx(b.y, 1.0f, delta: 1e-4f);
		test::eq_approx(b.z, 0.0f, delta: 1e-4f);
	}
	tri_mirror.free();

	// 3. 90-degree rotated UV island on +Z quad: u along +Y, v along +X -> -dP/dv = (-1, 0, 0).
	quad.uvs[0] = { 0.0f, 0.0f };
	quad.uvs[1] = { 0.0f, 1.0f };
	quad.uvs[2] = { 1.0f, 1.0f };
	quad.uvs[3] = { 1.0f, 0.0f };

	TriMesh tri_rot = quad.triangulate(&tracker);
	mesh::compute_tangents(&tri_rot);
	@assert_valid_tangents(&tri_rot);

	for (sz i = 0; i < tri_rot.tangents.len(); i++)
	{
		Vec4f t4 = tri_rot.tangents[i];
		Vec3f n = tri_rot.normals[i];
		Vec3f t = { t4.x, t4.y, t4.z };
		Vec3f b = n.cross(t) * t4.w;

		test::eq_approx(t.x, 0.0f, delta: 1e-4f);
		test::eq_approx(t.y, 1.0f, delta: 1e-4f);
		test::eq_approx(t.z, 0.0f, delta: 1e-4f);
		test::eq_approx(t4.w, 1.0f, delta: 1e-6f);
		test::eq_approx(b.x, -1.0f, delta: 1e-4f);
		test::eq_approx(b.y, 0.0f, delta: 1e-4f);
		test::eq_approx(b.z, 0.0f, delta: 1e-4f);
	}
	tri_rot.free();
	quad.free();

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_uv_unwrap_front_hemisphere_seam_free()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	// 1. UV sphere + icosphere: entire center-front region (z > 0.5, |x| < 0.5) must be seam-free.
	PolyMesh sphere = mesh::prim_sphere(1.0, segs: 24, rings: 16, allocator: &tracker)!!;
	mesh::op_uv_unwrap(&sphere)!!;
	@assert_valid_unwrap(&sphere, 0.25);
	test::eq(@count_smooth_region_seams(&sphere, 0.5, 0.5, 0.707), 0);
	sphere.free();

	PolyMesh ico = mesh::prim_icosphere(1.0, subdiv: 2, allocator: &tracker)!!;
	mesh::op_uv_unwrap(&ico)!!;
	@assert_valid_unwrap(&ico, 0.25);
	test::eq(@count_smooth_region_seams(&ico, 0.5, 0.5, 0.707), 0);
	ico.free();

	// 2. Revolved hemisphere dome with collar (diving helmet crown profile): front face & brow seam-free.
	PolyMesh dome;
	dome.init(&tracker);
	int segs = 24;
	int dome_rings = 10;
	double step = (2.0 * math::PI) / (double)segs;

	// Bottom pole + skirt base ring (y = 0) + dome rings (y = 0.3..1.3) + top pole.
	uint bot_pole = dome.add_vert({ 0.0, 0.0, 0.0 });
	for (int j = 0; j < segs; j++)
	{
		double theta = step * (double)j;
		dome.add_vert({ math::cos(theta), 0.0, -math::sin(theta) });
	}
	for (int r = 0; r < dome_rings; r++)
	{
		double elev = (math::HALF_PI * (double)r) / (double)dome_rings;
		double rad = math::cos(elev);
		double y = 0.3 + math::sin(elev);
		for (int j = 0; j < segs; j++)
		{
			double theta = step * (double)j;
			dome.add_vert({ rad * math::cos(theta), y, -rad * math::sin(theta) });
		}
	}
	uint top_pole = dome.add_vert({ 0.0, 1.3, 0.0 });

	// Bottom cap fan (-Y), cylindrical skirt + curved dome quad rings, top pole fan (+Y).
	for (int j = 0; j < segs; j++)
	{
		uint jn = (uint)((j + 1) % segs);
		dome.add_face({ bot_pole, 1 + jn, 1 + (uint)j });
	}
	int total_rings = dome_rings + 1;
	for (int r = 0; r + 1 < total_rings; r++)
	{
		uint lo = 1 + (uint)(r * segs);
		uint hi = 1 + (uint)((r + 1) * segs);
		for (int j = 0; j < segs; j++)
		{
			uint jn = (uint)((j + 1) % segs);
			dome.add_face({ lo + (uint)j, lo + jn, hi + jn, hi + (uint)j });
		}
	}
	uint top_ring = 1 + (uint)((total_rings - 1) * segs);
	for (int j = 0; j < segs; j++)
	{
		uint jn = (uint)((j + 1) % segs);
		dome.add_face({ top_pole, top_ring + (uint)j, top_ring + jn });
	}

	mesh::op_uv_unwrap(&dome)!!;
	@assert_valid_unwrap(&dome, 0.25);
	test::eq(@count_smooth_region_seams(&dome, 0.5, 0.5, 0.707), 0);
	dome.free();

	// 3. Open curved annular dome crown (euler == 0 -> directly exercises `split_chart_and_recurse`):
	// front/back split along z = mean.z keeps the entire front half (z > 0.05) 100% seam-free.
	PolyMesh annulus;
	annulus.init(&tracker);
	int ann_rings = 4;
	for (int r = 0; r <= ann_rings; r++)
	{
		double elev = kmath::deg_to_rad(55.0 + 25.0 * (double)r / (double)ann_rings);
		double rad = math::cos(elev);
		double y = math::sin(elev);
		for (int j = 0; j < segs; j++)
		{
			double theta = step * (double)j;
			annulus.add_vert({ rad * math::cos(theta), y, -rad * math::sin(theta) });
		}
	}
	for (int r = 0; r < ann_rings; r++)
	{
		uint lo = (uint)(r * segs);
		uint hi = (uint)((r + 1) * segs);
		for (int j = 0; j < segs; j++)
		{
			uint jn = (uint)((j + 1) % segs);
			annulus.add_face({ lo + (uint)j, lo + jn, hi + jn, hi + (uint)j });
		}
	}

	mesh::op_uv_unwrap(&annulus)!!;
	@assert_valid_unwrap(&annulus, 0.25);
	test::eq(@count_smooth_region_seams(&annulus, 0.05, 10.0, 0.5), 0);
	List {UvIslandBox} ann_islands;
	ann_islands.init(&tracker);
	@extract_uv_islands(&annulus, &ann_islands);
	test::eq(ann_islands.len(), 2);
	ann_islands.free();
	annulus.free();

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_uv_exact_shape_nests_inside_hollow_ring()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	// One hollow square frame (outer 1.0 x 1.0, inner hole 0.72 x 0.72 -> area 0.4816) plus
	// one solid square (0.60 x 0.60 -> area 0.36) that fits strictly inside the frame's hole.
	// Rectangle-only packing cannot exceed 0.42 coverage (frame bbox 1.0 + square 0.36 -> max side 1.60);
	// exact-shape nesting puts the square inside the hole and exceeds 0.70 coverage.
	PolyMesh m;
	m.init(&tracker);

	// Outer ring (z = 0, +Y normal via XZ plane) built from 4 connected quads forming one planar chart.
	double o = 0.5;
	double h = 0.36;
	m.add_vert({ -o, 0.0,  o }); // 0
	m.add_vert({  o, 0.0,  o }); // 1
	m.add_vert({  o, 0.0, -o }); // 2
	m.add_vert({ -o, 0.0, -o }); // 3
	m.add_vert({ -h, 0.0,  h }); // 4
	m.add_vert({  h, 0.0,  h }); // 5
	m.add_vert({  h, 0.0, -h }); // 6
	m.add_vert({ -h, 0.0, -h }); // 7
	m.add_face({ 0, 1, 5, 4 });
	m.add_face({ 1, 2, 6, 5 });
	m.add_face({ 2, 3, 7, 6 });
	m.add_face({ 3, 0, 4, 7 });

	// Separate solid square that fits comfortably inside the 0.72 x 0.72 hole.
	double s = 0.30;
	uint b = m.add_vert({ -s, 0.5,  s });
	m.add_vert({  s, 0.5,  s });
	m.add_vert({  s, 0.5, -s });
	m.add_vert({ -s, 0.5, -s });
	m.add_face({ b, b + 1, b + 2, b + 3 });

	mesh::op_uv_unwrap(&m, angle_deg: 45.0, margin: 0.01)!!;
	@assert_valid_unwrap(&m, 0.70);

	// Determinism: a second unwrap produces bit-identical UVs.
	PolyMesh m2 = m.clone(&tracker);
	mesh::op_uv_unwrap(&m2, angle_deg: 45.0, margin: 0.01)!!;
	test::eq(m.uvs.len(), m2.uvs.len());
	for (sz i = 0; i < m.uvs.len(); i++)
	{
		test::eq(m.uvs[i].x, m2.uvs[i].x);
		test::eq(m.uvs[i].y, m2.uvs[i].y);
	}

	m2.free();
	m.free();
	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_uv_exact_shape_interlocks_l_brackets()
{
	// Two identical flat L-brackets (1.0 x 1.0, leg thickness 0.25 -> area 0.4375 each).
	// Their minimum-area bboxes (~1.24 x 0.79) cap rectangle-only packing at ~35% coverage;
	// 180-degree interlocking approaches the 1.25 x 1.25 geometric bound (~54% with margin).
	PolyMesh lmesh;
	lmesh.init(mem);
	defer lmesh.free();

	for (int k = 0; k < 2; k++)
	{
		double y = (double)k * 0.5;
		uint b = lmesh.add_vert({ 0.0,  y,  1.0 });
		lmesh.add_vert({ 1.0,  y,  1.0 });
		lmesh.add_vert({ 1.0,  y,  0.75 });
		lmesh.add_vert({ 0.25, y,  0.75 });
		lmesh.add_vert({ 0.25, y,  0.0 });
		lmesh.add_vert({ 0.0,  y,  0.0 });
		lmesh.add_face({ b, b + 1, b + 2, b + 3 });
		lmesh.add_face({ b, b + 3, b + 4, b + 5 });
	}

	mesh::op_uv_unwrap(&lmesh, angle_deg: 45.0, margin: 0.01)!!;
	@assert_valid_unwrap(&lmesh, 0.50);

	// Two right triangles (1.0 x 1.0, area 0.5 each): bbox-only packing caps at ~48% coverage,
	// while 180-degree interlocking nests them into a single square (> 75% coverage).
	PolyMesh tmesh;
	tmesh.init(mem);
	defer tmesh.free();
	for (int k = 0; k < 2; k++)
	{
		double y = (double)k * 0.5;
		uint b = tmesh.add_vert({ 0.0, y, 1.0 });
		tmesh.add_vert({ 1.0, y, 1.0 });
		tmesh.add_vert({ 0.0, y, 0.0 });
		tmesh.add_face({ b, b + 1, b + 2 });
	}
	mesh::op_uv_unwrap(&tmesh, angle_deg: 45.0, margin: 0.01)!!;
	@assert_valid_unwrap(&tmesh, 0.75);
}

macro double @tri_uv_density_ratio_by_y(TriMesh* tri, float split_y)
{
	double hi_uv = 0.0;
	double hi_3d = 0.0;
	double lo_uv = 0.0;
	double lo_3d = 0.0;
	for (sz ti = 0; ti + 2 < tri.indices.len(); ti += 3)
	{
		uint i0 = tri.indices[ti];
		uint i1 = tri.indices[ti + 1];
		uint i2 = tri.indices[ti + 2];
		Vec3f p0 = tri.positions[i0];
		Vec3f p1 = tri.positions[i1];
		Vec3f p2 = tri.positions[i2];
		float cy = (p0.y + p1.y + p2.y) / 3.0f;

		Vec3d e1 = kmath::vec3f_to_d(p1 - p0);
		Vec3d e2 = kmath::vec3f_to_d(p2 - p0);
		Vec3d cr = e1.cross(e2);
		double a3 = 0.5 * math::sqrt(cr.dot(cr));

		Vec2f u0 = tri.uvs[i0];
		Vec2f u1 = tri.uvs[i1];
		Vec2f u2 = tri.uvs[i2];
		double au = math::abs(0.5 * (((double)u1.x - (double)u0.x) * ((double)u2.y - (double)u0.y)
			- ((double)u1.y - (double)u0.y) * ((double)u2.x - (double)u0.x)));

		if (cy > split_y)
		{
			hi_uv += au;
			hi_3d += a3;
		}
		else
		{
			lo_uv += au;
			lo_3d += a3;
		}
	}
	return math::sqrt((hi_uv / hi_3d) / (lo_uv / lo_3d));
}

macro double @poly_uv_density_ratio_by_mat(PolyMesh* m, MatId hi_mat, MatId lo_mat)
{
	double hi_uv = 0.0;
	double hi_3d = 0.0;
	double lo_uv = 0.0;
	double lo_3d = 0.0;
	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		Face f = m.faces[fi];
		double a3 = m.face_area(fi);
		double au = 0.0;
		Vec2f u0 = m.uvs[f.start];
		for (sz k = 1; k + 1 < f.count; k++)
		{
			Vec2f u1 = m.uvs[f.start + k];
			Vec2f u2 = m.uvs[f.start + k + 1];
			au += math::abs(0.5 * (((double)u1.x - (double)u0.x) * ((double)u2.y - (double)u0.y)
				- ((double)u1.y - (double)u0.y) * ((double)u2.x - (double)u0.x)));
		}
		if (f.material == hi_mat)
		{
			hi_uv += au;
			hi_3d += a3;
		}
		else if (f.material == lo_mat)
		{
			lo_uv += au;
			lo_3d += a3;
		}
	}
	return math::sqrt((hi_uv / hi_3d) / (lo_uv / lo_3d));
}

fn void test_uv_weight_density_boost_unwrap_and_single_atlas()
{
	// 1. Direct C3 API: small head box (`uv_weight = 3.5`) merged with large body box (`uv_weight = 1.0`).
	PolyMesh head = mesh::prim_box(0.22, 0.24, 0.22)!!;
	defer head.free();
	mesh::op_move(&head, 0.0, 1.15, 0.0);
	head.set_material(1);
	head.set_uv_weight(3.5f);

	PolyMesh body = mesh::prim_box(0.48, 0.90, 0.28)!!;
	defer body.free();
	mesh::op_move(&body, 0.0, 0.45, 0.0);
	body.set_material(2);

	PolyMesh[2] parts = { head, body };
	PolyMesh merged = mesh::op_merge(parts[..]);
	defer merged.free();

	mesh::op_uv_unwrap(&merged, angle_deg: 45.0, margin: 0.01)!!;
	@assert_valid_unwrap(&merged, 0.20);

	double unwrap_linear_ratio = @poly_uv_density_ratio_by_mat(&merged, 1, 2);
	test::ge(unwrap_linear_ratio, 2.8);
	test::eq_approx(unwrap_linear_ratio, 3.5, delta: 0.15);

	// 2. Single-atlas baking on a merged multi-material `.kiln` character.
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult r = ev.eval(
`material skin = pbr("#dda985", rough=0.82)
material cloth = pbr("#4a634c", rough=0.88)
_head = box(0.22, 0.24, 0.22) | move(0, 1.15, 0) | mat(skin) | uv_weight(3.5)
_body = box(0.48, 0.90, 0.28) | move(0, 0.45, 0) | mat(cloth)
hero = merge(_head, _body)
`);
	assert(r.ok, "uv_weight character eval failed: %s", r.error);
	r.free();

	BakedScene baked = tex::bake_scene(
		&ev.scene,
		&ev.tex_programs,
		{
			.bake = { .res = 128, .ao_samples = 0 },
			.single_atlas = true,
		},
		null,
		mem
	)!!;
	defer baked.free();

	test::eq(baked.single_atlas, true);
	test::eq(baked.parts.len(), (sz)1);
	double atlas_linear_ratio = @tri_uv_density_ratio_by_y(&baked.parts[0].tri, 0.98f);
	test::ge(atlas_linear_ratio, 2.8);
	test::eq_approx(atlas_linear_ratio, 3.5, delta: 0.15);

	// 3. Shared multi-part single-atlas bake (`op_atlas_pack` across separate parts).
	lang::Evaluator ev_multi;
	ev_multi.init(mem);
	defer ev_multi.free();

	EvalResult rm = ev_multi.eval(
`material skin = pbr("#dda985", rough=0.82)
material cloth = pbr("#4a634c", rough=0.88)
head = box(0.22, 0.24, 0.22) | move(0, 1.15, 0) | mat(skin) | uv_weight(3.5)
body = box(0.48, 0.90, 0.28) | move(0, 0.45, 0) | mat(cloth)
`);
	assert(rm.ok, "uv_weight multi-part eval failed: %s", rm.error);
	rm.free();

	BakedScene baked_multi = tex::bake_scene(
		&ev_multi.scene,
		&ev_multi.tex_programs,
		{
			.bake = { .res = 128, .ao_samples = 0 },
			.single_atlas = true,
		},
		null,
		mem
	)!!;
	defer baked_multi.free();

	test::eq(baked_multi.has_shared_atlas, true);
	BakedPart* b_head = baked_multi.find_part("head")!!;
	BakedPart* b_body = baked_multi.find_part("body")!!;

	double head_uv = 0.0;
	double head_3d = 0.0;
	for (sz ti = 0; ti + 2 < b_head.tri.indices.len(); ti += 3)
	{
		uint i0 = b_head.tri.indices[ti];
		uint i1 = b_head.tri.indices[ti + 1];
		uint i2 = b_head.tri.indices[ti + 2];
		Vec3d cr = kmath::vec3f_to_d(b_head.tri.positions[i1] - b_head.tri.positions[i0])
			.cross(kmath::vec3f_to_d(b_head.tri.positions[i2] - b_head.tri.positions[i0]));
		head_3d += 0.5 * math::sqrt(cr.dot(cr));
		Vec2f u0 = b_head.tri.uvs[i0];
		Vec2f u1 = b_head.tri.uvs[i1];
		Vec2f u2 = b_head.tri.uvs[i2];
		head_uv += math::abs(0.5 * (((double)u1.x - (double)u0.x) * ((double)u2.y - (double)u0.y)
			- ((double)u1.y - (double)u0.y) * ((double)u2.x - (double)u0.x)));
	}
	double body_uv = 0.0;
	double body_3d = 0.0;
	for (sz ti = 0; ti + 2 < b_body.tri.indices.len(); ti += 3)
	{
		uint i0 = b_body.tri.indices[ti];
		uint i1 = b_body.tri.indices[ti + 1];
		uint i2 = b_body.tri.indices[ti + 2];
		Vec3d cr = kmath::vec3f_to_d(b_body.tri.positions[i1] - b_body.tri.positions[i0])
			.cross(kmath::vec3f_to_d(b_body.tri.positions[i2] - b_body.tri.positions[i0]));
		body_3d += 0.5 * math::sqrt(cr.dot(cr));
		Vec2f u0 = b_body.tri.uvs[i0];
		Vec2f u1 = b_body.tri.uvs[i1];
		Vec2f u2 = b_body.tri.uvs[i2];
		body_uv += math::abs(0.5 * (((double)u1.x - (double)u0.x) * ((double)u2.y - (double)u0.y)
			- ((double)u1.y - (double)u0.y) * ((double)u2.x - (double)u0.x)));
	}
	double multi_linear_ratio = math::sqrt((head_uv / head_3d) / (body_uv / body_3d));
	test::ge(multi_linear_ratio, 2.8);
	test::eq_approx(multi_linear_ratio, 3.5, delta: 0.15);
}

fn void test_uv_weight_splits_single_welded_mesh_chart()
{
	// 1. Single flat welded plane (all normals +Y -> normally 1 single UV chart).
	// Boosting the left half to uv_weight=3.0 must split it cleanly into 2 charts with ~3x linear density.
	PolyMesh plane = mesh::prim_plane(2.0, 2.0, segs_x: 4, segs_z: 4)!!;
	defer plane.free();

	FaceSelector left_half = {
		.kind = BY_BOX,
		.box = { .min = { -1.1, -0.5, -1.1 }, .max = { 0.0, 0.5, 1.1 }, .valid = true },
	};
	mesh::op_set_faces_uv_weight(&plane, left_half, 3.0f);
	mesh::op_uv_unwrap(&plane, angle_deg: 45.0, margin: 0.01)!!;
	@assert_valid_unwrap(&plane, 0.25);

	List {UvIslandBox} islands;
	islands.init(mem);
	defer islands.free();
	@extract_uv_islands(&plane, &islands);
	test::eq(islands.len(), (sz)2);

	double hi_uv = 0.0;
	double hi_3d = 0.0;
	double lo_uv = 0.0;
	double lo_3d = 0.0;
	for (sz fi = 0; fi < plane.faces.len(); fi++)
	{
		Face f = plane.faces[fi];
		double a3 = plane.face_area(fi);
		double au = 0.0;
		Vec2f u0 = plane.uvs[f.start];
		for (sz k = 1; k + 1 < f.count; k++)
		{
			Vec2f u1 = plane.uvs[f.start + k];
			Vec2f u2 = plane.uvs[f.start + k + 1];
			au += math::abs(0.5 * (((double)u1.x - (double)u0.x) * ((double)u2.y - (double)u0.y)
				- ((double)u1.y - (double)u0.y) * ((double)u2.x - (double)u0.x)));
		}
		if (plane.face_uv_weight(fi) > 2.0f)
		{
			hi_uv += au;
			hi_3d += a3;
		}
		else
		{
			lo_uv += au;
			lo_3d += a3;
		}
	}
	double plane_ratio = math::sqrt((hi_uv / hi_3d) / (lo_uv / lo_3d));
	test::eq_approx(plane_ratio, 3.0, delta: 0.10);

	// 2. `.kiln` DSL `uv_weight(3.0, faces=top)` on a single welded box (even at high unwrap angle=120).
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult r = ev.eval(`b = box(1, 1, 1) | uv_weight(3.0, faces=top) | unwrap(angle=120, margin=0.01)`);
	assert(r.ok, "uv_weight(faces=top) eval failed: %s", r.error);
	r.free();

	PolyMesh* b = &ev.scene.find_part("b")!!.mesh;
	@assert_valid_unwrap(b, 0.25);

	double top_uv = 0.0;
	double top_3d = 0.0;
	double rest_uv = 0.0;
	double rest_3d = 0.0;
	sz top_weighted = 0;
	for (sz fi = 0; fi < b.faces.len(); fi++)
	{
		Face f = b.faces[fi];
		double a3 = b.face_area(fi);
		double au = 0.0;
		Vec2f u0 = b.uvs[f.start];
		for (sz k = 1; k + 1 < f.count; k++)
		{
			Vec2f u1 = b.uvs[f.start + k];
			Vec2f u2 = b.uvs[f.start + k + 1];
			au += math::abs(0.5 * (((double)u1.x - (double)u0.x) * ((double)u2.y - (double)u0.y)
				- ((double)u1.y - (double)u0.y) * ((double)u2.x - (double)u0.x)));
		}
		if (b.face_normal(fi).y > 0.7)
		{
			test::eq_approx(b.face_uv_weight(fi), 3.0f, delta: 1e-5f);
			top_weighted++;
			top_uv += au;
			top_3d += a3;
		}
		else
		{
			test::eq_approx(b.face_uv_weight(fi), 1.0f, delta: 1e-5f);
			rest_uv += au;
			rest_3d += a3;
		}
	}
	test::eq(top_weighted, (sz)1);
	test::eq_approx(math::sqrt((top_uv / top_3d) / (rest_uv / rest_3d)), 3.0, delta: 0.10);
}

fn void test_uv_weight_propagates_across_mesh_ops()
{
	PolyMesh box = mesh::prim_box(0.6, 0.6, 0.6)!!;
	defer box.free();
	box.set_uv_weight(3.5f);

	// 1. clone & merge
	PolyMesh other = mesh::prim_box(0.6, 0.6, 0.6)!!;
	defer other.free();
	mesh::op_move(&other, 1.0, 0.0, 0.0);
	PolyMesh[2] pair = { box, other };
	PolyMesh merged = mesh::op_merge(pair[..]);
	defer merged.free();
	sz w_hi = 0;
	sz w_def = 0;
	for (sz fi = 0; fi < merged.faces.len(); fi++)
	{
		if (merged.face_uv_weight(fi) > 3.0f) { w_hi++; } else { w_def++; }
	}
	test::eq(w_hi, (sz)6);
	test::eq(w_def, (sz)6);

	// 2. mirror, array, radial
	PolyMesh half_box = mesh::prim_box(0.4, 0.4, 0.4)!!;
	defer half_box.free();
	mesh::op_move(&half_box, 0.2, 0.0, 0.0);
	half_box.set_uv_weight(2.75f);
	PolyMesh mir_w = mesh::op_mirror(&half_box, X, keep_original: true, weld: true);
	defer mir_w.free();
	test::gt(mir_w.faces.len(), (sz)0);
	for (sz fi = 0; fi < mir_w.faces.len(); fi++) test::eq_approx(mir_w.face_uv_weight(fi), 2.75f, delta: 1e-5f);

	PolyMesh arr = mesh::op_array(&box, 3, { 1.0, 0.0, 0.0 })!!;
	defer arr.free();
	test::eq(arr.faces.len(), (sz)18);
	for (sz fi = 0; fi < arr.faces.len(); fi++) test::eq_approx(arr.face_uv_weight(fi), 3.5f, delta: 1e-5f);

	PolyMesh rad = mesh::op_radial(&box, 3, 1.0, Y)!!;
	defer rad.free();
	test::eq(rad.faces.len(), (sz)18);
	for (sz fi = 0; fi < rad.faces.len(); fi++) test::eq_approx(rad.face_uv_weight(fi), 3.5f, delta: 1e-5f);

	// 2b. cull_contacts preserves `uv_weight` on surviving faces.
	Scene cull_scene;
	cull_scene.init(mem);
	defer cull_scene.free();
	PolyMesh top_b = mesh::prim_box(0.4, 0.4, 0.4)!!;
	mesh::op_move(&top_b, 0.0, 0.5, 0.0);
	top_b.set_uv_weight(3.5f);
	cull_scene.set_part("base", box.clone(mem));
	cull_scene.set_part("top_b", top_b);
	PolyMesh top_work = cull_scene.find_part("top_b")!!.mesh.clone(mem);
	defer top_work.free();
	CullStats cstats = mesh::cull_scene_part_contacts(&cull_scene, 1, &top_work);
	test::eq(cstats.faces_culled, (sz)1);
	test::eq(top_work.faces.len(), (sz)5);
	for (sz fi = 0; fi < top_work.faces.len(); fi++) test::eq_approx(top_work.face_uv_weight(fi), 3.5f, delta: 1e-5f);

	// 3. subsurf & subdivide
	PolyMesh sub = mesh::op_subsurf(&box, levels: 2)!!;
	defer sub.free();
	test::gt(sub.faces.len(), (sz)6);
	for (sz fi = 0; fi < sub.faces.len(); fi++) test::eq_approx(sub.face_uv_weight(fi), 3.5f, delta: 1e-5f);

	PolyMesh lin = mesh::op_subdivide_linear(&box, subdivs: 1)!!;
	defer lin.free();
	for (sz fi = 0; fi < lin.faces.len(); fi++) test::eq_approx(lin.face_uv_weight(fi), 3.5f, delta: 1e-5f);

	// 4. bevel (segs=1 and segs=2)
	PolyMesh bev = mesh::op_bevel_edges(&box, { .kind = ALL }, 0.05, segs: 2)!!;
	defer bev.free();
	test::gt(bev.faces.len(), (sz)6);
	for (sz fi = 0; fi < bev.faces.len(); fi++) test::eq_approx(bev.face_uv_weight(fi), 3.5f, delta: 1e-5f);

	// 5. extrude, inset, shell, bisect
	PolyMesh ext = mesh::op_extrude_faces(&box, { .kind = TOP }, 0.2)!!;
	defer ext.free();
	for (sz fi = 0; fi < ext.faces.len(); fi++) test::eq_approx(ext.face_uv_weight(fi), 3.5f, delta: 1e-5f);

	PolyMesh ins = mesh::op_inset_faces(&box, { .kind = TOP }, 0.08, depth: -0.04)!!;
	defer ins.free();
	for (sz fi = 0; fi < ins.faces.len(); fi++) test::eq_approx(ins.face_uv_weight(fi), 3.5f, delta: 1e-5f);

	PolyMesh sh = mesh::op_shell(&box, 0.05, { .kind = TOP }, has_open_faces: true)!!;
	defer sh.free();
	for (sz fi = 0; fi < sh.faces.len(); fi++) test::eq_approx(sh.face_uv_weight(fi), 3.5f, delta: 1e-5f);

	PolyMesh bis = mesh::op_bisect(&box, { 0, 1, 0 }, 0.0, clear_inner: false, cap: true)!!;
	defer bis.free();
	for (sz fi = 0; fi < bis.faces.len(); fi++) test::eq_approx(bis.face_uv_weight(fi), 3.5f, delta: 1e-5f);

	// 6. boolean union (preserving mixed weights across operands)
	PolyMesh b_other = mesh::prim_box(0.4, 0.4, 0.4)!!;
	defer b_other.free();
	mesh::op_move(&b_other, 0.35, 0.0, 0.0);
	PolyMesh u = mesh::op_bool_union(&box, &b_other)!!;
	defer u.free();
	sz u_hi = 0;
	sz u_lo = 0;
	for (sz fi = 0; fi < u.faces.len(); fi++)
	{
		if (u.face_uv_weight(fi) > 3.0f) { u_hi++; } else { u_lo++; }
	}
	test::gt(u_hi, (sz)0);
	test::gt(u_lo, (sz)0);

	// 7. decimate (both standard and symmetric)
	DecimateOptions dec_opts = mesh::default_decimate_options();
	dec_opts.ratio = 0.5;
	PolyMesh dec = mesh::op_decimate(&sub, dec_opts)!!;
	defer dec.free();
	test::gt(dec.faces.len(), (sz)0);
	for (sz fi = 0; fi < dec.faces.len(); fi++) test::eq_approx(dec.face_uv_weight(fi), 3.5f, delta: 1e-5f);

	dec_opts.symmetric = true;
	PolyMesh dec_sym = mesh::op_decimate(&sub, dec_opts)!!;
	defer dec_sym.free();
	test::gt(dec_sym.faces.len(), (sz)0);
	for (sz fi = 0; fi < dec_sym.faces.len(); fi++) test::eq_approx(dec_sym.face_uv_weight(fi), 3.5f, delta: 1e-5f);
}

fn void test_uv_weight_dsl_validation_and_no_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		EvalResult ok_res = ev.eval(
`a = box(1) | uv_weight(3.5)
b = uv_weight(box(1), 2.5, faces=front)
c = box(1) | uv_weight(4.0, faces=by_box((10, 10, 10), (11, 11, 11)))
`);
		assert(ok_res.ok, "uv_weight valid eval failed: %s", ok_res.error);
		ok_res.free();

		PolyMesh* pa = &ev.scene.find_part("a")!!.mesh;
		for (sz fi = 0; fi < pa.faces.len(); fi++) test::eq_approx(pa.face_uv_weight(fi), 3.5f, delta: 1e-5f);

		PolyMesh* pb = &ev.scene.find_part("b")!!.mesh;
		sz front_cnt = 0;
		for (sz fi = 0; fi < pb.faces.len(); fi++)
		{
			if (pb.face_normal(fi).z > 0.7)
			{
				test::eq_approx(pb.face_uv_weight(fi), 2.5f, delta: 1e-5f);
				front_cnt++;
			}
			else
			{
				test::eq_approx(pb.face_uv_weight(fi), 1.0f, delta: 1e-5f);
			}
		}
		test::eq(front_cnt, (sz)1);

		// Empty-match selector must NOT stamp the whole mesh.
		PolyMesh* pc = &ev.scene.find_part("c")!!.mesh;
		for (sz fi = 0; fi < pc.faces.len(); fi++) test::eq_approx(pc.face_uv_weight(fi), 1.0f, delta: 1e-5f);

		String[6] bad_scripts = {
			`bad1 = box(1) | uv_weight(0.0)`,
			`bad2 = box(1) | uv_weight(-1.5)`,
			`bad3 = box(1) | uv_weight(0.05)`,
			`bad4 = box(1) | uv_weight(8.5)`,
			`bad5 = box(1) | uv_weight(0.0 / 0.0)`,
			`bad6 = box(1) | uv_weight()`,
		};
		foreach (script : bad_scripts)
		{
			EvalResult bad = ev.eval(script);
			test::eq(bad.ok, false);
			bad.free();
		}
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_uv_unwrap_branching_humanoid_has_no_uv_overlap()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult res = ev.eval(
		"import \"std/anatomy.kiln\"\n"
		"hero = humanoid_base(height=1.80, pose=\"apose\", subdivs=0) | ground()\n"
	);
	defer res.free();
	assert(res.ok, "humanoid_base eval failed: %s", res.error);

	PolyMesh* hero = &ev.scene.find_part("hero")!!.mesh;
	mesh::op_uv_unwrap(hero, 66.0, 0.004)!!;
	TriMesh tri = hero.triangulate(mem);
	defer tri.free();

	const sz GRID = 512;
	int[] owner = alloc::new_array(mem, int, GRID * GRID);
	defer alloc::free(mem, owner);
	foreach (&o : owner) *o = -1;

	sz n_tris = tri.indices.len() / 3;
	sz overlaps = 0;
	for (sz ti = 0; ti < n_tris; ti++)
	{
		uint i0 = tri.indices[ti * 3 + 0];
		uint i1 = tri.indices[ti * 3 + 1];
		uint i2 = tri.indices[ti * 3 + 2];
		float u0 = tri.uvs[i0].x * (float)GRID;
		float v0 = tri.uvs[i0].y * (float)GRID;
		float u1 = tri.uvs[i1].x * (float)GRID;
		float v1 = tri.uvs[i1].y * (float)GRID;
		float u2 = tri.uvs[i2].x * (float)GRID;
		float v2 = tri.uvs[i2].y * (float)GRID;
		float area = (u1 - u0) * (v2 - v0) - (u2 - u0) * (v1 - v0);
		if (math::abs(area) < 1e-4f) continue;
		float inv = 1.0f / area;

		int x0 = math::max(0, (int)math::floor(math::min(u0, math::min(u1, u2))));
		int x1 = math::min((int)GRID - 1, (int)math::ceil(math::max(u0, math::max(u1, u2))));
		int y0 = math::max(0, (int)math::floor(math::min(v0, math::min(v1, v2))));
		int y1 = math::min((int)GRID - 1, (int)math::ceil(math::max(v0, math::max(v1, v2))));
		for (int y = y0; y <= y1; y++)
		{
			float py = (float)y + 0.5f;
			for (int x = x0; x <= x1; x++)
			{
				float px = (float)x + 0.5f;
				float w0 = ((u1 - px) * (v2 - py) - (u2 - px) * (v1 - py)) * inv;
				float w1 = ((u2 - px) * (v0 - py) - (u0 - px) * (v2 - py)) * inv;
				float w2 = 1.0f - w0 - w1;
				if (w0 >= 1e-3f && w1 >= 1e-3f && w2 >= 1e-3f)
				{
					sz k = (sz)y * GRID + (sz)x;
					if (owner[k] >= 0 && owner[k] != (int)ti) overlaps++;
					owner[k] = (int)ti;
				}
			}
		}
	}
	test::eq(overlaps, (sz)0);
}
