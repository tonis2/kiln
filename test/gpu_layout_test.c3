module kiln_gpu_layout_test @test;

import std::core::test;
import std::sort;
import kiln::kmath;
import kiln::mesh;

// Triangle list as sorted, rotation-canonical keys: equal iff same triangles with same winding.
macro ulong[] canonical_tris(uint[] idx)
{
	ulong[] keys = mem::talloc_array(ulong, idx.len / 3);
	foreach (t, &k : keys)
	{
		uint a = idx[t * 3];
		uint b = idx[t * 3 + 1];
		uint c = idx[t * 3 + 2];
		while (a > b || a > c)
		{
			uint tmp = a;
			a = b;
			b = c;
			c = tmp;
		}
		*k = ((ulong)a << 42) | ((ulong)b << 21) | (ulong)c;
	}
	sort::quicksort(keys);
	return keys;
}

// Deterministic Fisher-Yates shuffle of whole triangles.
macro void shuffle_tris(uint[] idx)
{
	uint state = 12345;
	for (sz t = idx.len / 3 - 1; t > 0; t--)
	{
		state = state * 1664525 + 1013904223;
		sz j = (sz)(state >> 8) % (t + 1);
		for (sz k = 0; k < 3; k++)
		{
			uint tmp = idx[t * 3 + k];
			idx[t * 3 + k] = idx[j * 3 + k];
			idx[j * 3 + k] = tmp;
		}
	}
}

fn void test_triangulate_welds_smooth_and_splits_hard_edges() => @pool()
{
	PolyMesh sphere = mesh::prim_sphere(1.0, 20, 12, tmem)!!;
	sphere.uvs.clear();
	sphere.uvs_auto = false;
	TriMesh st = sphere.triangulate(tmem);
	// 20 * 11 ring vertices + 2 poles, each shared by all its smooth faces.
	test::eq(st.positions.len(), 222);
	test::eq(st.indices.len() / 3, 440);

	// 90-degree cube edges exceed the smoothing angle: 8 corners x 3 normals.
	PolyMesh cube = mesh::prim_box(1.0, 1.0, 1.0, tmem)!!;
	TriMesh ct = cube.triangulate(tmem);
	test::eq(ct.positions.len(), 24);

	// Flat shading never shares across faces.
	sphere.smooth_shading = false;
	TriMesh ft = sphere.triangulate(tmem);
	test::eq(ft.positions.len(), 20 * 10 * 4 + 2 * 20 * 3);
}

fn void test_triangulate_splits_uv_seams_and_materials() => @pool()
{
	// Two coplanar quads sharing an edge: one shared vertex pair when UVs/material match.
	PolyMesh m;
	m.init(tmem);
	foreach (x : (double[3]){ 0.0, 1.0, 2.0 })
	{
		m.add_vert({ x, 0.0, 0.0 });
		m.add_vert({ x, 0.0, -1.0 });
	}
	m.add_face({ 0, 2, 3, 1 });
	m.add_face({ 2, 4, 5, 3 });
	foreach (uv : (Vec2f[8]){ { 0, 0 }, { 0.5, 0 }, { 0.5, 1 }, { 0, 1 }, { 0.5, 0 }, { 1, 0 }, { 1, 1 }, { 0.5, 1 } })
	{
		m.uvs.push(uv);
	}
	test::eq(m.triangulate(tmem).positions.len(), 6);

	// A UV seam on the shared edge splits it.
	m.uvs[4] = { 0.6f, 0.0f };
	m.uvs[7] = { 0.6f, 1.0f };
	test::eq(m.triangulate(tmem).positions.len(), 8);

	// So does a material boundary.
	m.uvs[4] = { 0.5f, 0.0f };
	m.uvs[7] = { 0.5f, 1.0f };
	m.faces[1].material = 1;
	test::eq(m.triangulate(tmem).positions.len(), 8);
}

fn void test_mirrored_uvs_split_tangent_handedness() => @pool()
{
	TriMesh t;
	t.init(tmem);
	foreach (p : (Vec3f[4]){ { 0, 0, 0 }, { 1, 0.5, 0 }, { 0, 1, 0 }, { -1, 0.5, 0 } })
	{
		t.positions.push(p);
		t.normals.push({ 0, 0, 1 });
	}
	// Vertex 3 mirrors vertex 1's UV, so the two triangles wind oppositely in UV space.
	foreach (uv : (Vec2f[4]){ { 0.5, 0 }, { 1, 0.5 }, { 0.5, 1 }, { 1, 0.5 } }) t.uvs.push(uv);
	t.indices.push_all((uint[6]){ 0, 1, 2, 0, 2, 3 }[..]);
	t.tri_materials.push_all((MatId[2]){ 0, 0 }[..]);

	mesh::compute_tangents(&t);

	// Shared vertices 0 and 2 each gain a copy for the minority handedness.
	test::eq(t.positions.len(), 6);
	test::eq(t.tangents.len(), 6);
	float wa = t.tangents[t.indices[0]].w;
	float wb = t.tangents[t.indices[3]].w;
	test::ne(wa, wb);
	for (sz k = 0; k < 3; k++)
	{
		test::eq(t.tangents[t.indices[k]].w, wa);
		test::eq(t.tangents[t.indices[3 + k]].w, wb);
	}
}

fn void test_acmr_counts_fifo_misses() => @pool()
{
	test::eq(mesh::acmr((uint[3]){ 0, 1, 2 }[..], 3), 3.0f);
	test::eq(mesh::acmr((uint[6]){ 0, 1, 2, 2, 1, 3 }[..], 4), 2.0f);
	test::eq(mesh::acmr((uint[]){}, 0), 0.0f);
	// A cache of 3 evicts vertex 0 before the third triangle reuses it.
	test::eq(mesh::acmr((uint[9]){ 0, 1, 2, 3, 4, 5, 0, 1, 2 }[..], 6, cache_size: 3), 3.0f);
}

fn void test_vertex_cache_order_preserves_triangles_and_improves_acmr() => @pool()
{
	PolyMesh sphere = mesh::prim_sphere(1.0, 32, 24, tmem)!!;
	TriMesh st = sphere.triangulate(tmem);
	uint[] idx = st.indices.array_view();
	sz nv = st.positions.len();
	ulong[] before = canonical_tris(idx);

	shuffle_tris(idx);
	float shuffled = mesh::acmr(idx, nv);
	test::gt(shuffled, 2.0f);

	mesh::optimize_vertex_cache(idx, nv);
	float optimized = mesh::acmr(idx, nv);
	test::lt(optimized, 0.8f);
	test::eq(canonical_tris(idx), before);

	// Deterministic: optimizing an identical shuffle gives identical output.
	uint[] again = mem::talloc_array(uint, idx.len);
	again[..] = sphere.triangulate(tmem).indices.array_view()[..];
	shuffle_tris(again);
	mesh::optimize_vertex_cache(again, nv);
	test::eq(again, idx);
}

fn void test_vertex_cache_order_edge_cases() => @pool()
{
	mesh::optimize_vertex_cache((uint[]){}, 0);

	uint[3] single = { 2, 0, 1 };
	mesh::optimize_vertex_cache(single[..], 3);
	test::eq(single, (uint[3]){ 2, 0, 1 });

	// Degenerate triangles survive unchanged in content.
	uint[9] degen = { 0, 0, 1, 1, 2, 3, 3, 3, 3 };
	ulong[] before = canonical_tris(degen[..]);
	mesh::optimize_vertex_cache(degen[..], 4);
	test::eq(canonical_tris(degen[..]), before);
}
