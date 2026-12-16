<*
 Topological and geometric invariant checks for `PolyMesh`.

 Verifies watertightness, 2-manifold edge sharing, consistent CCW half-edge orientation,
 finite vertices, positive enclosed volume, surface area, and Euler genus.
*>
module kiln::mesh;

import std::collections::map;
import std::math;
import kiln::kmath;

<* Minimum non-degenerate face area in square meters. *>
const double MIN_FACE_AREA = 1e-12;

<* Topology and geometry metrics computed for one `PolyMesh`. *>
struct MeshInvariants
{
	sz verts;                // vertex count
	sz faces;                // polygon face count
	sz tris;                 // triangulated face count
	sz edges;                // unique undirected edge count
	sz boundary_edges;       // edges shared by only 1 face
	sz non_manifold_edges;   // edges shared by 3+ faces or same-direction duplicates
	sz nan_verts;            // vertices with non-finite coordinates
	sz degenerate_faces;     // faces with < 3 vertices or area < MIN_FACE_AREA
	bool watertight;         // true when closed (boundary_edges == 0 and non_manifold == 0)
	bool consistent_winding; // true when every shared edge has opposite half-edge directions
	bool ok;                 // true when watertight, manifold, finite, and positive volume
	double volume;           // signed enclosed volume in cubic meters
	double surface_area;     // total face area in square meters
	int genus;               // Euler genus for closed manifold surface (0 for sphere/box, 1 for torus)
	Aabb3d bounds;           // axis-aligned bounding box
}

struct EdgeCount @private
{
	uint fwd;  // half-edges oriented (min -> max)
	uint rev;  // half-edges oriented (max -> min)
}

<* Find the union-find root of `x` with path compression. *>
fn uint uf_find(uint[] parent, uint x) @private
{
	uint root = x;
	while (parent[root] != root) root = parent[root];
	while (parent[x] != root)
	{
		uint next = parent[x];
		parent[x] = root;
		x = next;
	}
	return root;
}

<* Union the disjoint sets containing `a` and `b` in `parent`. *>
fn void uf_union(uint[] parent, uint a, uint b) @private @inline
{
	uint ra = uf_find(parent, a);
	uint rb = uf_find(parent, b);
	if (ra != rb) parent[rb] = ra;
}

<*
 Audit topology, winding, volume, surface area, and bounds of `mesh`.
 @param [&in] mesh : "Mesh to inspect"
 @return "Computed invariant summary"
*>
fn MeshInvariants check_invariants(PolyMesh* mesh) => @pool()
{
	MeshInvariants inv;
	inv.verts = mesh.verts.len();
	inv.faces = mesh.faces.len();
	inv.tris = mesh.tri_count();
	inv.consistent_winding = true;

	foreach (v : mesh.verts)
	{
		if (!kmath::is_finite_vec3d(v))
		{
			inv.nan_verts++;
		}
		else
		{
			inv.bounds.expand(v);
		}
	}

	uint[] uf_parent = alloc::new_array(tmem, uint, mesh.verts.len());
	bool[] vert_used = alloc::new_array(tmem, bool, mesh.verts.len());
	for (sz i = 0; i < mesh.verts.len(); i++) uf_parent[i] = (uint)i;

	HashMap {ulong, EdgeCount} edges;
	edges.tinit(mesh.face_verts.len() + 16);

	for (sz fi = 0; fi < mesh.faces.len(); fi++)
	{
		uint[] loop = mesh.face_indices(fi);
		if (loop.len < 3)
		{
			inv.degenerate_faces++;
			continue;
		}

		double area = mesh.face_area(fi);
		if (area < MIN_FACE_AREA || !std::math::is_finite(area))
		{
			inv.degenerate_faces++;
		}
		else
		{
			inv.surface_area += area;
		}

		// Record directed half-edges against their undirected edge key and union vertices.
		for (sz k = 0; k < loop.len; k++)
		{
			uint a = loop[k];
			uint b = loop[(k + 1) % loop.len];
			vert_used[a] = true;
			if (a == b) continue;
			uf_union(uf_parent, a, b);

			ulong key = undirected_edge_key(a, b);
			EdgeCount ec = edges[key] ?? {};
			if (a < b) { ec.fwd++; } else { ec.rev++; }
			edges[key] = ec;
		}
	}

	inv.volume = mesh.signed_volume();
	inv.edges = edges.len();

	edges.@each(; ulong _key, EdgeCount ec)
	{
		uint total = ec.fwd + ec.rev;
		if (total == 1)
		{
			inv.boundary_edges++;
		}
		else if (total == 2)
		{
			if (ec.fwd != 1 || ec.rev != 1)
			{
				inv.consistent_winding = false;
				inv.non_manifold_edges++;
			}
		}
		else if (total > 2)
		{
			inv.non_manifold_edges++;
			inv.consistent_winding = false;
		}
	};

	inv.watertight = inv.faces > 0 && inv.boundary_edges == 0 && inv.non_manifold_edges == 0;

	if (inv.watertight && inv.consistent_winding)
	{
		long used_verts = 0;
		long components = 0;
		for (sz i = 0; i < mesh.verts.len(); i++)
		{
			if (!vert_used[i]) continue;
			used_verts++;
			if (uf_find(uf_parent, (uint)i) == (uint)i) components++;
		}
		// Multi-shell Euler characteristic: V - E + F = 2*(C - g).
		long chi = used_verts - (long)inv.edges + (long)inv.faces;
		inv.genus = (int)((2 * components - chi) / 2);
	}

	inv.ok = inv.watertight
		&& inv.consistent_winding
		&& inv.nan_verts == 0
		&& inv.degenerate_faces == 0
		&& inv.volume > 0.0;

	return inv;
}
