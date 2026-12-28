<*
 `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` collider emission for glTF 2.0 export.

 Matches `three.c3` conventions: implicit primitives (`BOX`, `SPHERE`, `CAPSULE`) are
 deduplicated and offset via an invisible child node when not centered at the local origin
 (or always when attached as a compound child collider on a merged mesh); convex hulls
 (`CONVEX`) and compound trimeshes are written as collision-only glTF meshes referenced only
 by `KHR_physics_rigid_bodies` colliders so nothing draws them visually.
*>
module kiln::glb;

import std::collections::list;
import std::math;
import std::math::vector;
import collision;
import gltf;
import kiln::kmath;
import kiln::mesh;

enum ColliderAttach : char @private
{
	DIRECT,
	CHILD,
}

// Absent indices in `gltf::Collider` must be `-1`, not `0`.
fn gltf::Collider empty_collider() @private @inline
{
	return {
		.shape = -1,
		.node = -1,
		.mesh = -1,
		.material = -1,
		.collision_filter = -1,
		.base_node = -1,
	};
}

// Deduplicate implicit shapes so identical boxes/spheres/capsules share one entry.
fn uint add_unique_shape(GltfBuilder* builder, gltf::Shape shape) @private
{
	foreach (i, known : builder.shapes)
	{
		if (known.type == shape.type
			&& known.size.x == shape.size.x
			&& known.size.y == shape.size.y
			&& known.size.z == shape.size.z
			&& known.radius == shape.radius
			&& known.height == shape.height
			&& known.radius_top == shape.radius_top
			&& known.radius_bottom == shape.radius_bottom)
		{
			return (uint)i;
		}
	}
	return builder.add_shape(shape);
}

fn void attach_implicit_collider(
	GltfBuilder* builder,
	uint node_idx,
	String name,
	Vec3 center,
	gltf::Collider col,
	ColliderAttach attach,
	GlbExportStats* stats,
	bool is_trigger = false
) @private => @pool()
{
	col.is_trigger = is_trigger;
	if (attach == CHILD || center.length() > 1e-4f)
	{
		uint child = builder.add_node(string::tformat("%s.collider", name), mesh: -1, translation: center);
		builder.add_child(node_idx, child);
		builder.add_collider(child, col);
	}
	else
	{
		builder.add_collider(node_idx, col);
	}
	stats.colliders++;
}

fn void attach_mesh_collider(
	GltfBuilder* builder,
	uint node_idx,
	String name,
	int mesh_idx,
	bool convex_hull,
	ColliderAttach attach,
	GlbExportStats* stats,
	bool is_trigger = false
) @private => @pool()
{
	if (mesh_idx < 0) return;
	gltf::Collider col = empty_collider();
	col.mesh = mesh_idx;
	col.convex_hull = convex_hull;
	col.is_trigger = is_trigger;
	if (attach == CHILD)
	{
		uint child = builder.add_node(string::tformat("%s.collider", name), mesh: -1);
		builder.add_child(node_idx, child);
		builder.add_collider(child, col);
	}
	else
	{
		builder.add_collider(node_idx, col);
	}
	stats.colliders++;
}

fn void compute_local_bounds(Vec3[] positions, Vec3* out_min, Vec3* out_max) @private
{
	Vec3 bmin = positions[0];
	Vec3 bmax = positions[0];
	for (sz i = 1; i < positions.len; i++)
	{
		bmin = math::min(bmin, positions[i]);
		bmax = math::max(bmax, positions[i]);
	}
	*out_min = bmin;
	*out_max = bmax;
}

fn void push_flat_collision_tri(
	List {Vec3}* positions,
	List {Vec3}* normals,
	List {uint}* indices,
	Vec3 a,
	Vec3 b,
	Vec3 c
) @local
{
	Vec3 n = kmath::vec3f_safe_norm((b - a).cross(c - a));
	if (n.dot(n) < 0.5f) n = { 0.0f, 1.0f, 0.0f };

	uint base = (uint)positions.len();
	positions.push(a);
	positions.push(b);
	positions.push(c);
	normals.push(n);
	normals.push(n);
	normals.push(n);
	indices.push(base);
	indices.push(base + 1);
	indices.push(base + 2);
}

fn uint? upload_collision_mesh(
	GltfBuilder* builder,
	String name,
	Vec3[] positions,
	Vec3[] normals,
	uint[] indices,
	GlbExportStats* stats
) @local
{
	if (indices.len == 0) return NOT_FOUND~;

	uint gltf_mesh = builder.add_mesh(name);
	WriteAttribute[2] attrs = {
		{ .name = "POSITION", .accessor = builder.add_positions(positions) },
		{ .name = "NORMAL", .accessor = builder.add_vec3(normals) },
	};
	uint idx_acc = builder.add_indices(indices);
	builder.add_primitive(gltf_mesh, attrs[..], indices: (int)idx_acc, material: -1);
	stats.collider_meshes++;
	return gltf_mesh;
}

// Emit a collision-only glTF mesh (unreferenced by visual nodes) with flat face normals.
fn uint? emit_collision_mesh(
	GltfBuilder* builder,
	String name,
	collision::Mesh* hull,
	GlbExportStats* stats
) @private => @pool()
{
	sz vert_count = hull.vertices.len();
	sz tri_count = hull.triangles.len();
	if (vert_count == 0 || tri_count == 0) return NOT_FOUND~;

	List {Vec3} positions;
	positions.tinit(tri_count * 3);
	List {Vec3} normals;
	normals.tinit(tri_count * 3);
	List {uint} indices;
	indices.tinit(tri_count * 3);

	foreach (tri : hull.triangles)
	{
		if (!tri.in_range(vert_count)) continue;
		push_flat_collision_tri(
			&positions,
			&normals,
			&indices,
			hull.vertices[(sz)tri.x],
			hull.vertices[(sz)tri.y],
			hull.vertices[(sz)tri.z]
		);
	}

	return upload_collision_mesh(
		builder,
		name,
		positions.array_view(),
		normals.array_view(),
		indices.array_view(),
		stats
	);
}

// Emit a collision-only triangle glTF mesh directly from a `TriMesh` with flat face normals.
fn uint? emit_collision_trimesh(
	GltfBuilder* builder,
	String name,
	TriMesh* tri,
	GlbExportStats* stats
) @private => @pool()
{
	sz vert_count = tri.positions.len();
	sz tri_count = tri.indices.len() / 3;
	if (vert_count == 0 || tri_count == 0) return NOT_FOUND~;

	List {Vec3} positions;
	positions.tinit(tri_count * 3);
	List {Vec3} normals;
	normals.tinit(tri_count * 3);
	List {uint} indices;
	indices.tinit(tri_count * 3);

	for (sz ti = 0; ti < tri_count; ti++)
	{
		uint i0 = tri.indices[ti * 3 + 0];
		uint i1 = tri.indices[ti * 3 + 1];
		uint i2 = tri.indices[ti * 3 + 2];
		if ((sz)i0 >= vert_count || (sz)i1 >= vert_count || (sz)i2 >= vert_count) continue;
		push_flat_collision_tri(
			&positions,
			&normals,
			&indices,
			tri.positions[(sz)i0],
			tri.positions[(sz)i1],
			tri.positions[(sz)i2]
		);
	}

	return upload_collision_mesh(
		builder,
		name,
		positions.array_view(),
		normals.array_view(),
		indices.array_view(),
		stats
	);
}

fn void emit_convex_collider(
	GltfBuilder* builder,
	uint node_idx,
	int visual_mesh_idx,
	String name,
	TriMesh* tri,
	ColliderAttach attach,
	GlbExportStats* stats,
	bool is_trigger = false
) @private => @pool()
{
	collision::Mesh hull = collision::quickhull(tri.positions.array_view(), mem);
	defer hull.free();

	if (hull.triangles.len() == 0)
	{
		if (attach == CHILD || visual_mesh_idx < 0)
		{
			if (try fallback = emit_collision_trimesh(builder, string::tformat("%s.collider", name), tri, stats))
			{
				attach_mesh_collider(builder, node_idx, name, (int)fallback, true, attach, stats, is_trigger);
			}
		}
		else
		{
			attach_mesh_collider(builder, node_idx, name, visual_mesh_idx, true, attach, stats, is_trigger);
		}
		return;
	}

	if (try hull_mesh = emit_collision_mesh(builder, string::tformat("%s.collider", name), &hull, stats))
	{
		attach_mesh_collider(builder, node_idx, name, (int)hull_mesh, true, attach, stats, is_trigger);
	}
}

fn void emit_collider_impl(
	GltfBuilder* builder,
	uint node_idx,
	int visual_mesh_idx,
	String name,
	TriMesh* tri,
	ColliderMode mode,
	ColliderAttach attach,
	GlbExportStats* stats,
	bool is_trigger = false
) @private
{
	if (mode == NONE || tri.positions.len() == 0) return;

	switch (mode)
	{
		case NONE:
			return;
		case BOX:
		case SPHERE:
		case CAPSULE:
			Vec3 bmin;
			Vec3 bmax;
			compute_local_bounds(tri.positions.array_view(), &bmin, &bmax);
			Vec3 center = (bmin + bmax) * 0.5f;
			gltf::Shape shape;
			if (mode == BOX)
			{
				Vec3 size = math::max(bmax - bmin, (Vec3){ 1e-5f, 1e-5f, 1e-5f });
				shape = { .type = BOX, .size = size };
			}
			else if (mode == SPHERE)
			{
				float max_dist_sq = 0.0f;
				foreach (p : tri.positions)
				{
					Vec3 d = p - center;
					float dsq = d.dot(d);
					if (dsq > max_dist_sq) max_dist_sq = dsq;
				}
				float radius = math::max(math::sqrt(max_dist_sq), 1e-5f);
				shape = { .type = SPHERE, .radius = radius };
			}
			else
			{
				Vec3 size = bmax - bmin;
				float radius = math::max(math::max(size.x, size.z) * 0.5f, 1e-5f);
				float height = math::max(0.0f, size.y - 2.0f * radius);
				shape = {
					.type = CAPSULE,
					.height = height,
					.radius_top = radius,
					.radius_bottom = radius,
				};
			}
			gltf::Collider col = empty_collider();
			col.shape = (int)add_unique_shape(builder, shape);
			attach_implicit_collider(builder, node_idx, name, center, col, attach, stats, is_trigger);
		case CONVEX:
			emit_convex_collider(builder, node_idx, visual_mesh_idx, name, tri, attach, stats, is_trigger);
		case MESH:
			if (attach == CHILD || visual_mesh_idx < 0)
			{
				@pool()
				{
					if (try col_mesh = emit_collision_trimesh(builder, string::tformat("%s.collider", name), tri, stats))
					{
						attach_mesh_collider(builder, node_idx, name, (int)col_mesh, false, attach, stats, is_trigger);
					}
				};
			}
			else
			{
				attach_mesh_collider(builder, node_idx, name, visual_mesh_idx, false, DIRECT, stats, is_trigger);
			}
	}
}

<*
 Emit a `KHR_physics_rigid_bodies` / `KHR_implicit_shapes` collider for an exported glTF node.

 `tri.positions` must already be in `node_idx`'s local coordinate frame (the same space written
 to the visual `POSITION` accessor).

 @param [&inout] builder : "Target glTF builder"
 @param node_idx : "Index of the visual glTF node returned by `builder.add_node`"
 @param visual_mesh_idx : "Index of the node's visual glTF mesh, or `-1`"
 @param name : "Base name for collider child nodes and collision-only meshes"
 @param [&in] tri : "Node-local triangulated geometry"
 @param mode : "Collider shape mode"
 @param [&inout] stats : "Export statistics incremented with emitted colliders and hull meshes"
 @param is_trigger : "When true, emit a trigger/sensor volume instead of a solid collider"
 @require (sz)node_idx < builder.nodes.len() : "Node index out of bounds"
*>
fn void emit_node_collider(
	GltfBuilder* builder,
	uint node_idx,
	int visual_mesh_idx,
	String name,
	TriMesh* tri,
	ColliderMode mode,
	GlbExportStats* stats,
	bool is_trigger = false
) @private
{
	emit_collider_impl(builder, node_idx, visual_mesh_idx, name, tri, mode, DIRECT, stats, is_trigger);
}

<*
 Emit a compound `KHR_physics_rigid_bodies` / `KHR_implicit_shapes` collider on a dedicated
 `<name>.collider` child node under `parent_node_idx`.

 Always attaches to a child node so multiple per-part colliders on a merged visual node never
 overwrite each other. `tri.positions` must be in `parent_node_idx`'s local coordinate frame.

 @param [&inout] builder : "Target glTF builder"
 @param parent_node_idx : "Index of the parent visual glTF node returned by `builder.add_node`"
 @param name : "Base name for the `<name>.collider` child node and collision-only mesh"
 @param [&in] tri : "Parent-local triangulated geometry for this collider part"
 @param mode : "Collider shape mode"
 @param [&inout] stats : "Export statistics incremented with emitted colliders and hull meshes"
 @param is_trigger : "When true, emit a trigger/sensor volume instead of a solid collider"
 @require (sz)parent_node_idx < builder.nodes.len() : "Parent node index out of bounds"
*>
fn void emit_child_collider(
	GltfBuilder* builder,
	uint parent_node_idx,
	String name,
	TriMesh* tri,
	ColliderMode mode,
	GlbExportStats* stats,
	bool is_trigger = false
) @private
{
	emit_collider_impl(builder, parent_node_idx, -1, name, tri, mode, CHILD, stats, is_trigger);
}

<*
 Emit a `KHR_physics_rigid_bodies` / `KHR_implicit_shapes` collider from a custom `PolyMesh` proxy.

 Shifts triangulated proxy positions by `proxy.pivot - owner_pivot` so the collider aligns with
 `node_idx`'s local frame (pass `{ 0, 0, 0 }` when `node_idx` sits at world origin).

 @param [&inout] builder : "Target glTF builder"
 @param node_idx : "Target glTF node index"
 @param name : "Base name for collider child nodes and collision-only meshes"
 @param [in] proxy : "Proxy collision mesh; no-op when null or empty"
 @param mode : "Collider shape mode"
 @param is_trigger : "When true, emit a trigger/sensor volume instead of a solid collider"
 @param attach : "Attach directly on `node_idx` or on a `<name>.collider` child node"
 @param [&inout] stats : "Export statistics incremented with emitted colliders and hull meshes"
 @param owner_pivot : "Local export origin of the owning node subtracted from proxy coordinates"
 @require (sz)node_idx < builder.nodes.len() : "Node index out of bounds"
*>
fn void emit_proxy_collider(
	GltfBuilder* builder,
	uint node_idx,
	String name,
	PolyMesh* proxy,
	ColliderMode mode,
	bool is_trigger,
	ColliderAttach attach,
	GlbExportStats* stats,
	Vec3d owner_pivot = { 0.0, 0.0, 0.0 }
) @private => @pool()
{
	if (proxy == null || proxy.is_empty() || mode == NONE) return;
	TriMesh proxy_tri = proxy.triangulate(tmem);
	if (proxy_tri.positions.len() == 0 || proxy_tri.indices.len() < 3) return;
	Vec3f shift = kmath::vec3d_to_f(proxy.pivot - owner_pivot);
	if (shift.x != 0.0f || shift.y != 0.0f || shift.z != 0.0f)
	{
		foreach (&p : proxy_tri.positions) *p += shift;
	}
	emit_collider_impl(builder, node_idx, -1, name, &proxy_tri, mode, attach, stats, is_trigger);
}
