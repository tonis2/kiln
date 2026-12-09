<*
 `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` collider emission for glTF 2.0 export.

 Matches `three.c3` conventions: implicit primitives (`BOX`, `SPHERE`, `CAPSULE`) are
 deduplicated and offset via an invisible child node when not centered at the local origin;
 convex hulls (`CONVEX`, `COACD`, `AUTO`) are written as collision-only glTF meshes
 referenced only by `KHR_physics_rigid_bodies` colliders so nothing draws them visually.
*>
module kiln::glb;

import std::collections::list;
import std::math;
import std::math::vector;
import collision;
import gltf;
import kiln::kmath;
import kiln::mesh;

<* Returned by `parse_collider_mode` for an unrecognized mode name. *>
excuse INVALID_COLLIDER_MODE;

<* Physics collider generation mode for exported glTF nodes. *>
enum ColliderMode : char
{
	NONE,
	BOX,
	SPHERE,
	CAPSULE,
	CONVEX,
	COACD,
	MESH,
	AUTO,
}

<*
 Parse a collider mode name (case-insensitive): `none`, `box`, `sphere`, `capsule`,
 `convex` / `hull`, `coacd`, `mesh`, or `auto`.

 @param name : "Mode name string"
 @return "Parsed `ColliderMode`"
 @return? INVALID_COLLIDER_MODE
*>
fn ColliderMode? parse_collider_mode(String name) => @pool()
{
	char[] lower = alloc::new_array(tmem, char, name.len);
	foreach (i, ch : name)
	{
		lower[i] = (ch >= 'A' && ch <= 'Z') ? (char)(ch + ('a' - 'A')) : ch;
	}
	String s = (String)lower;
	switch (s)
	{
		case "none": return NONE;
		case "box": return BOX;
		case "sphere": return SPHERE;
		case "capsule": return CAPSULE;
		case "convex":
		case "hull":
			return CONVEX;
		case "coacd": return COACD;
		case "mesh": return MESH;
		case "auto": return AUTO;
		default: return INVALID_COLLIDER_MODE~;
	}
}

<*
 Return the canonical lowercase name of a `ColliderMode`.

 @param self : "Collider mode"
 @return "Canonical lowercase label"
*>
fn String ColliderMode.label(self)
{
	switch (self)
	{
		case NONE: return "none";
		case BOX: return "box";
		case SPHERE: return "sphere";
		case CAPSULE: return "capsule";
		case CONVEX: return "convex";
		case COACD: return "coacd";
		case MESH: return "mesh";
		case AUTO: return "auto";
	}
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
	GlbExportStats* stats
) @private => @pool()
{
	if (center.length() > 1e-4f)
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

// Emit a collision-only glTF mesh (unreferenced by visual nodes) with flat face normals.
fn int emit_collision_mesh(
	GltfBuilder* builder,
	String name,
	collision::Mesh* hull,
	GlbExportStats* stats
) @private => @pool()
{
	sz vert_count = hull.vertices.len();
	sz tri_count = hull.triangles.len();
	if (vert_count == 0 || tri_count == 0) return -1;

	List {Vec3} positions;
	positions.tinit(tri_count * 3);
	List {Vec3} normals;
	normals.tinit(tri_count * 3);
	List {uint} indices;
	indices.tinit(tri_count * 3);

	foreach (tri : hull.triangles)
	{
		if (!tri.in_range(vert_count)) continue;
		Vec3 a = hull.vertices[tri.x];
		Vec3 b = hull.vertices[tri.y];
		Vec3 c = hull.vertices[tri.z];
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

	if (indices.len() == 0) return -1;

	uint gltf_mesh = builder.add_mesh(name);
	WriteAttribute[2] attrs = {
		{ .name = "POSITION", .accessor = builder.add_positions(positions.array_view()) },
		{ .name = "NORMAL", .accessor = builder.add_vec3(normals.array_view()) },
	};
	uint idx_acc = builder.add_indices(indices.array_view());
	builder.add_primitive(gltf_mesh, attrs[..], indices: (int)idx_acc, material: -1);
	stats.collider_meshes++;
	return (int)gltf_mesh;
}

fn void emit_convex_collider(
	GltfBuilder* builder,
	uint node_idx,
	int visual_mesh_idx,
	String name,
	TriMesh* tri,
	GlbExportStats* stats
) @private => @pool()
{
	collision::Mesh hull = collision::quickhull(tri.positions.array_view(), mem);
	defer hull.free();

	if (hull.triangles.len() == 0)
	{
		if (visual_mesh_idx < 0) return;
		gltf::Collider col = empty_collider();
		col.mesh = visual_mesh_idx;
		col.convex_hull = true;
		builder.add_collider(node_idx, col);
		stats.colliders++;
		return;
	}

	int hull_mesh = emit_collision_mesh(builder, string::tformat("%s.collider", name), &hull, stats);
	if (hull_mesh < 0) return;

	gltf::Collider col = empty_collider();
	col.mesh = hull_mesh;
	col.convex_hull = true;
	builder.add_collider(node_idx, col);
	stats.colliders++;
}

fn void emit_coacd_from_mesh(
	GltfBuilder* builder,
	uint node_idx,
	int visual_mesh_idx,
	String name,
	TriMesh* tri,
	collision::Mesh* col_mesh,
	GlbExportStats* stats
) @private => @pool()
{
	collision::MeshList hulls = collision::coacd_decompose(col_mesh, collision::COACD_MEDIUM);
	defer hulls.release();

	if (hulls.len() == 0)
	{
		emit_convex_collider(builder, node_idx, visual_mesh_idx, name, tri, stats);
		return;
	}

	if (hulls.len() == 1)
	{
		int hull_mesh = emit_collision_mesh(builder, string::tformat("%s.collider", name), hulls.get_ref(0), stats);
		if (hull_mesh < 0) return;
		gltf::Collider col = empty_collider();
		col.mesh = hull_mesh;
		col.convex_hull = true;
		builder.add_collider(node_idx, col);
		stats.colliders++;
		return;
	}

	for (sz k = 0; k < hulls.len(); k++)
	{
		int hull_mesh = emit_collision_mesh(builder, string::tformat("%s.hull_%d", name, k), hulls.get_ref(k), stats);
		if (hull_mesh < 0) continue;

		uint child = builder.add_node(string::tformat("%s.collider_%d", name, k), mesh: -1);
		builder.add_child(node_idx, child);
		gltf::Collider col = empty_collider();
		col.mesh = hull_mesh;
		col.convex_hull = true;
		builder.add_collider(child, col);
		stats.colliders++;
	}
}

<*
 Emit `KHR_physics_rigid_bodies` / `KHR_implicit_shapes` collider(s) for an exported glTF node.

 `tri.positions` must already be in `node_idx`'s local coordinate frame (the same space written
 to the visual `POSITION` accessor).

 @param [&inout] builder : "Target glTF builder"
 @param node_idx : "Index of the visual glTF node returned by `builder.add_node`"
 @param visual_mesh_idx : "Index of the node's visual glTF mesh, or `-1`"
 @param name : "Base name for collider child nodes and collision-only meshes"
 @param [&in] tri : "Node-local triangulated geometry"
 @param mode : "Collider shape / decomposition mode"
 @param [&inout] stats : "Export statistics incremented with emitted colliders and hull meshes"
 @require (sz)node_idx < builder.nodes.len() : "Node index out of bounds"
*>
fn void emit_node_collider(
	GltfBuilder* builder,
	uint node_idx,
	int visual_mesh_idx,
	String name,
	TriMesh* tri,
	ColliderMode mode,
	GlbExportStats* stats
)
{
	if (mode == NONE || tri.positions.len() == 0) return;

	switch (mode)
	{
		case NONE:
			return;
		case BOX:
			Vec3 bmin;
			Vec3 bmax;
			compute_local_bounds(tri.positions.array_view(), &bmin, &bmax);
			Vec3 size = math::max(bmax - bmin, (Vec3){ 1e-5f, 1e-5f, 1e-5f });
			Vec3 center = (bmin + bmax) * 0.5f;
			uint shape_idx = add_unique_shape(builder, { .type = BOX, .size = size });
			gltf::Collider col = empty_collider();
			col.shape = (int)shape_idx;
			attach_implicit_collider(builder, node_idx, name, center, col, stats);
		case SPHERE:
			Vec3 bmin;
			Vec3 bmax;
			compute_local_bounds(tri.positions.array_view(), &bmin, &bmax);
			Vec3 center = (bmin + bmax) * 0.5f;
			float max_dist_sq = 0.0f;
			foreach (p : tri.positions)
			{
				Vec3 d = p - center;
				float dsq = d.dot(d);
				if (dsq > max_dist_sq) max_dist_sq = dsq;
			}
			float radius = math::max(math::sqrt(max_dist_sq), 1e-5f);
			uint shape_idx = add_unique_shape(builder, { .type = SPHERE, .radius = radius });
			gltf::Collider col = empty_collider();
			col.shape = (int)shape_idx;
			attach_implicit_collider(builder, node_idx, name, center, col, stats);
		case CAPSULE:
			Vec3 bmin;
			Vec3 bmax;
			compute_local_bounds(tri.positions.array_view(), &bmin, &bmax);
			Vec3 size = bmax - bmin;
			Vec3 center = (bmin + bmax) * 0.5f;
			float radius = math::max(math::max(size.x, size.z) * 0.5f, 1e-5f);
			float height = math::max(0.0f, size.y - 2.0f * radius);
			uint shape_idx = add_unique_shape(builder, {
				.type = CAPSULE,
				.height = height,
				.radius_top = radius,
				.radius_bottom = radius,
			});
			gltf::Collider col = empty_collider();
			col.shape = (int)shape_idx;
			attach_implicit_collider(builder, node_idx, name, center, col, stats);
		case CONVEX:
			emit_convex_collider(builder, node_idx, visual_mesh_idx, name, tri, stats);
		case COACD:
			collision::Mesh col_mesh = collision::create_mesh(tri.positions.array_view(), tri.indices.array_view(), mem);
			defer col_mesh.free();
			emit_coacd_from_mesh(builder, node_idx, visual_mesh_idx, name, tri, &col_mesh, stats);
		case MESH:
			if (visual_mesh_idx < 0) return;
			gltf::Collider col = empty_collider();
			col.mesh = visual_mesh_idx;
			col.convex_hull = false;
			builder.add_collider(node_idx, col);
			stats.colliders++;
		case AUTO:
			collision::Mesh col_mesh = collision::create_mesh(tri.positions.array_view(), tri.indices.array_view(), mem);
			defer col_mesh.free();
			if (col_mesh.is_convex())
			{
				emit_convex_collider(builder, node_idx, visual_mesh_idx, name, tri, stats);
			}
			else
			{
				emit_coacd_from_mesh(builder, node_idx, visual_mesh_idx, name, tri, &col_mesh, stats);
			}
	}
}
