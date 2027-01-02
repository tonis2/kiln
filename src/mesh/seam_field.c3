<*
 World-space tagged triangle contact field, sky-exposure ray queries,
 effective seam-width rules, and seam contour extraction for offline SoftSeam dressing.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned when a seam rule or area specification is invalid. *>
excuse INVALID_SEAM_ARGS;

<* Returned when seam subdivision or generation exceeds configured safety budgets. *>
excuse SEAM_LIMIT_EXCEEDED;

<* Default per-mesh triangle budget for adaptive local seam subdivision. *>
const sz SEAM_DEFAULT_MAX_SUBDIV_TRIS = 50_000;

<* Lower safety clamp on target edge length in meters during seam subdivision. *>
const double SEAM_MIN_EDGE_FLOOR = 0.005;

<* Default upper-hemisphere ray count for `SceneContactField.sky_exposure`. *>
const int SEAM_DEFAULT_SKY_RAYS = 16;

const sz SEAM_BVH_LEAF_MAX @local = 4;
const sz SEAM_BVH_STACK_CAP @local = 256;
const int SEAM_MAX_PROTO_DEPTH @private = 16;
const double SEAM_GOLDEN_ANGLE @local = 2.399963229728653;

<* Spatial bounding volume scoping a seam query or rule pass. *>
enum SeamAreaKind : char
{
	ALL,
	BOX,
	SPHERE,
	CYLINDER,
}

<* Area filter bounding where seam rules query neighbors and modify geometry. *>
struct SeamArea
{
	SeamAreaKind kind; // ALL, BOX, SPHERE, or CYLINDER
	Aabb3d box;        // world AABB when `kind == BOX`
	Vec3d center;      // world center when `kind == SPHERE` or `CYLINDER`
	double radius;     // radius in meters when `kind == SPHERE` or `CYLINDER`
	double min_y;      // optional lower Y cap for `CYLINDER` (ignored when `min_y >= max_y`)
	double max_y;      // optional upper Y cap for `CYLINDER` (ignored when `min_y >= max_y`)
}

<*
 Test whether world point `p` lies inside `self` expanded by `pad` meters.

 @param [&in] self : "Seam area volume"
 @param p : "World-space query point"
 @param pad : "Outward padding tolerance in meters"

 @return "True when `p` falls inside the padded volume"
*>
fn bool SeamArea.contains(&self, Vec3d p, double pad = 0.0)
{
	switch (self.kind)
	{
		case ALL:
			return true;
		case BOX:
			return self.box.contains_point(p, pad);
		case SPHERE:
			double r = math::max(self.radius + pad, 0.0);
			Vec3d d = p - self.center;
			return d.dot(d) <= r * r;
		case CYLINDER:
			double r = math::max(self.radius + pad, 0.0);
			double dx = p.x - self.center.x;
			double dz = p.z - self.center.z;
			if (dx * dx + dz * dz > r * r) return false;
			if (self.min_y < self.max_y)
			{
				return p.y >= self.min_y - pad && p.y <= self.max_y + pad;
			}
			return true;
	}
}

<*
 Test whether world bounding box `b` overlaps `self` expanded by `pad` meters.

 @param [&in] self : "Seam area volume"
 @param b : "World-space bounding box"
 @param pad : "Outward padding tolerance in meters"

 @return "True when `b` overlaps the padded area"
*>
fn bool SeamArea.overlaps_aabb(&self, Aabb3d b, double pad = 0.0)
{
	if (!b.valid) return false;
	switch (self.kind)
	{
		case ALL:
			return true;
		case BOX:
			return self.box.overlaps_padded(b, pad);
		case SPHERE:
			double r = math::max(self.radius + pad, 0.0);
			return b.point_dist_sq(self.center) <= r * r;
		case CYLINDER:
			double r = math::max(self.radius + pad, 0.0);
			double dx = self.center.x < b.min.x ? b.min.x - self.center.x : (self.center.x > b.max.x ? self.center.x - b.max.x : 0.0);
			double dz = self.center.z < b.min.z ? b.min.z - self.center.z : (self.center.z > b.max.z ? self.center.z - b.max.z : 0.0);
			if (dx * dx + dz * dz > r * r) return false;
			if (self.min_y < self.max_y)
			{
				return b.max.y >= self.min_y - pad && b.min.y <= self.max_y + pad;
			}
			return true;
	}
}

<*
 Match semantic face tag string `region` against a `|`-separated wildcard `pattern`.
 Empty patterns and `"*"` match every region including untagged faces.

 @param region : "Face region tag string (may be multi-tag)"
 @param pattern : "Tag pattern (empty, '*', 'stone', 'stone|plaster', or 'roof*')"

 @return "True when `region` matches `pattern`"
*>
fn bool seam_tag_matches(String region, String pattern)
{
	if (pattern.len == 0 || pattern == "*") return true;
	if (region.len == 0) return false;
	return region_matches_pattern(region, pattern);
}

<* One world-space tagged triangle stored in `SceneContactField`. *>
struct SeamTri
{
	Vec3d p0;
	Vec3d p1;
	Vec3d p2;
	Vec3d face_n;
	Vec3d centroid;
	Aabb3d box;
	int mesh_id;
	MatId material;
	String region; // borrowed slice owned by `SceneContactField.owned_tags`
}

<* Midpoint-split BVH node over `SceneContactField.tris`; leaf iff `left < 0`. *>
struct SeamBvhNode
{
	Aabb3d box;
	sz left;
	sz right;
	sz start;
	sz count;
}

<* Nearest neighbor surface hit returned by `SceneContactField.nearest_other`. *>
struct SeamContactHit
{
	bool hit;
	double dist;
	Vec3d closest;
	Vec3d normal;
	int mesh_id;
	MatId material;
	String region; // borrowed from `SceneContactField.owned_tags`
}

<* Unstitched world-space segment between two contacting triangle sets. *>
struct SeamContourSeg
{
	Vec3d a;
	Vec3d b;
	Vec3d normal_a;
	Vec3d normal_b;
	int mesh_a;
	int mesh_b;
}

<* Owned polyline contour along a mesh-to-mesh seam contact. *>
struct SeamContourLoop
{
	Allocator allocator;       // owner of all lists
	List {Vec3d} pts;          // ordered world-space contour points
	List {Vec3d} normals_a;    // surface A unit normal per point
	List {Vec3d} normals_b;    // surface B unit normal per point
	bool closed;               // true when endpoints close into a loop
}

<*
 Initialize an empty `SeamContourLoop` backed by `allocator`.

 @param [&out] self : "Contour loop to initialize"
 @param [&inout] allocator : "Owner allocator for point and normal lists"
*>
fn void SeamContourLoop.init(&self, Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	self.pts.init(allocator);
	self.normals_a.init(allocator);
	self.normals_b.init(allocator);
}

<*
 Release all buffers owned by `self`.

 @param [&inout] self : "Contour loop to free"
*>
fn void SeamContourLoop.free(&self)
{
	if (self.allocator != null)
	{
		self.pts.free();
		self.normals_a.free();
		self.normals_b.free();
	}
	*self = {};
}

<* World-space tagged triangle BVH supporting proximity, sky exposure, and contour queries. *>
struct SceneContactField
{
	Allocator allocator;             // owner of triangles, BVH, and interned tag strings
	List {SeamTri} tris;
	List {SeamBvhNode} nodes;
	List {sz} order;
	List {Aabb3d} mesh_bounds;       // world AABB indexed by `mesh_id` (`0..next_mesh_id - 1`)
	HashMap {ulong, int} geom_hashes;// world-space triangle-set hash -> unique `mesh_id` (`-2` if ambiguous)
	List {String} owned_tags;        // keeps heap char buffers alive across HashMap lookups
	HashMap {String, sz} tag_map;
	Aabb3d bounds;
	int next_mesh_id;
	bool built;
}

<*
 Initialize an empty `SceneContactField` backed by `allocator`.

 @param [&out] self : "Contact field to initialize"
 @param [&inout] allocator : "Owner allocator for all buffers"
*>
fn void SceneContactField.init(&self, Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	self.tris.init(allocator);
	self.nodes.init(allocator);
	self.order.init(allocator);
	self.mesh_bounds.init(allocator);
	self.geom_hashes.init(allocator);
	self.owned_tags.init(allocator);
	self.tag_map.init(allocator);
}

<*
 Release all triangles, BVH arrays, and interned tags owned by `self`.

 @param [&inout] self : "Contact field to free"
*>
fn void SceneContactField.free(&self)
{
	if (self.allocator != null)
	{
		foreach (s : self.owned_tags)
		{
			if (s.len > 0) alloc::free(self.allocator, s);
		}
		self.owned_tags.free();
		self.tag_map.free();
		self.geom_hashes.free();
		self.mesh_bounds.free();
		self.order.free();
		self.nodes.free();
		self.tris.free();
	}
	*self = {};
}

fn ulong seam_quantize_pt_hash(Vec3d p) @local @inline
{
	long qx = (long)math::round(p.x * 10_000.0);
	long qy = (long)math::round(p.y * 10_000.0);
	long qz = (long)math::round(p.z * 10_000.0);
	ulong h = kmath::splitmix64((ulong)qx ^ 0x9e3779b97f4a7c15);
	h = kmath::splitmix64(h ^ (ulong)qy);
	h = kmath::splitmix64(h ^ (ulong)qz);
	return h;
}

fn ulong seam_quantize_tri_hash(Vec3d p0, Vec3d p1, Vec3d p2) @local @inline
{
	ulong h0 = seam_quantize_pt_hash(p0);
	ulong h1 = seam_quantize_pt_hash(p1);
	ulong h2 = seam_quantize_pt_hash(p2);
	// Rotate cyclically so the smallest vertex hash leads while preserving winding order.
	ulong a = h0;
	ulong b = h1;
	ulong c = h2;
	if (h1 < a && h1 <= h2)
	{
		a = h1;
		b = h2;
		c = h0;
	}
	else if (h2 < a && h2 < h1)
	{
		a = h2;
		b = h0;
		c = h1;
	}
	ulong h = kmath::splitmix64(a ^ 0x517cc1b727220a95);
	h = kmath::splitmix64(h ^ (b * 0xbf58476d1ce4e5b9));
	h = kmath::splitmix64(h ^ (c * 0x94d049bb133111eb));
	return h;
}

struct SeamCoincSample @local
{
	Vec3d point;
	Vec3d normal;
}

fn bool seam_aabb_matches(Aabb3d a, Aabb3d b, double tol) @local @inline
{
	if (!a.valid || !b.valid) return false;
	for (int k = 0; k < 3; k++)
	{
		if (math::abs(a.min[k] - b.min[k]) > tol) return false;
		if (math::abs(a.max[k] - b.max[k]) > tol) return false;
	}
	return true;
}

fn bool seam_bvh_has_coinc_tri(
	SceneContactField* field,
	int target_mid,
	SeamCoincSample sample,
	double tol_sq,
	double min_dot) @local
{
	if (field.nodes.len() == 0) return false;
	if (field.nodes[0].box.point_dist_sq(sample.point) > tol_sq) return false;
	sz[SEAM_BVH_STACK_CAP] stack;
	sz sp = 0;
	stack[sp++] = 0;
	while (sp > 0)
	{
		SeamBvhNode node = field.nodes[stack[--sp]];
		if (node.box.point_dist_sq(sample.point) > tol_sq) continue;
		if (node.left < 0)
		{
			for (sz i = 0; i < node.count; i++)
			{
				SeamTri* t = field.tris.get_ref(field.order[node.start + i]);
				if (t.mesh_id != target_mid) continue;
				if (t.face_n.dot(sample.normal) < min_dot) continue;
				if (t.box.point_dist_sq(sample.point) > tol_sq) continue;
				ClosestTriHit hit = kmath::closest_point_tri(sample.point, t.p0, t.p1, t.p2);
				if (hit.dist_sq <= tol_sq) return true;
			}
			continue;
		}
		if (sp + 2 <= SEAM_BVH_STACK_CAP)
		{
			stack[sp++] = node.right;
			stack[sp++] = node.left;
		}
	}
	return false;
}

fn void seam_bvh_collect_coinc_candidates(
	SceneContactField* field,
	SeamCoincSample sample,
	Aabb3d m_bb,
	double bb_tol,
	double tol_sq,
	double min_dot,
	List {int}* out_cands) @local
{
	if (field.nodes.len() == 0) return;
	if (field.nodes[0].box.point_dist_sq(sample.point) > tol_sq) return;
	sz[SEAM_BVH_STACK_CAP] stack;
	sz sp = 0;
	stack[sp++] = 0;
	while (sp > 0)
	{
		SeamBvhNode node = field.nodes[stack[--sp]];
		if (node.box.point_dist_sq(sample.point) > tol_sq) continue;
		if (node.left < 0)
		{
			for (sz i = 0; i < node.count; i++)
			{
				SeamTri* t = field.tris.get_ref(field.order[node.start + i]);
				if (t.mesh_id < 0 || (sz)t.mesh_id >= field.mesh_bounds.len()) continue;
				if (t.face_n.dot(sample.normal) < min_dot) continue;
				if (t.box.point_dist_sq(sample.point) > tol_sq) continue;
				if (!seam_aabb_matches(field.mesh_bounds[(sz)t.mesh_id], m_bb, bb_tol)) continue;
				ClosestTriHit hit = kmath::closest_point_tri(sample.point, t.p0, t.p1, t.p2);
				if (hit.dist_sq > tol_sq) continue;
				bool seen = false;
				foreach (cid : *out_cands)
				{
					if (cid == t.mesh_id) { seen = true; break; }
				}
				if (!seen) out_cands.push(t.mesh_id);
			}
			continue;
		}
		if (sp + 2 <= SEAM_BVH_STACK_CAP)
		{
			stack[sp++] = node.right;
			stack[sp++] = node.left;
		}
	}
}

fn String SceneContactField.intern_tag(&self, String s)
{
	if (s.len == 0) return "";
	if (try idx = self.tag_map[s]) return self.owned_tags[idx];
	String copy = s.copy(self.allocator);
	sz idx = self.owned_tags.len();
	self.owned_tags.push(copy);
	self.tag_map[copy] = idx;
	return copy;
}

<*
 Append world-space triangles from `m` (transformed by `world_xform`) intersecting padded `area`.

 @param [&inout] self : "Destination contact field"
 @param [in] m : "Source mesh (nullable)"
 @param world_xform : "Mesh-to-world transform"
 @param area : "Spatial culling volume"
 @param pad : "Outward padding added to `area` in meters"

 @return "Unique `mesh_id` assigned to this mesh instance"
*>
fn int SceneContactField.add_polymesh(
	&self,
	PolyMesh* m,
	Mat4d world_xform,
	SeamArea area = {},
	double pad = 0.0) => @pool()
{
	int mid = self.next_mesh_id++;
	self.mesh_bounds.push({});
	self.built = false;
	if (m == null || m.is_empty()) return mid;

	bool has_xform = !world_xform.is_identity();
	bool flip = has_xform && world_xform.det3() < 0.0;
	sz nv = m.verts.len();
	Vec3d[] wverts = alloc::new_array(tmem, Vec3d, nv);
	Aabb3d mesh_bb;
	for (sz i = 0; i < nv; i++)
	{
		Vec3d p = has_xform ? world_xform.mul_point(m.verts[i]) : m.verts[i];
		wverts[i] = p;
		mesh_bb.expand(p);
	}
	if (!area.overlaps_aabb(mesh_bb, pad)) return mid;

	Aabb3d added_bb;
	ulong xor_acc = 0;
	ulong sum_acc = 0;
	sz added_tris = 0;

	foreach (fi, f : m.faces)
	{
		if (f.count < 3) continue;
		String reg = f.region_id != 0 ? self.intern_tag(m.region_name(f.region_id)) : "";
		uint i0 = m.face_verts[f.start];
		if ((sz)i0 >= nv) continue;
		Vec3d p0 = wverts[(sz)i0];
		for (sz k = 1; k + 1 < f.count; k++)
		{
			uint i1 = m.face_verts[f.start + (flip ? k + 1 : k)];
			uint i2 = m.face_verts[f.start + (flip ? k : k + 1)];
			if ((sz)i1 >= nv || (sz)i2 >= nv) continue;
			Vec3d p1 = wverts[(sz)i1];
			Vec3d p2 = wverts[(sz)i2];
			Vec3d cross = (p1 - p0).cross(p2 - p0);
			double len_sq = cross.dot(cross);
			if (!math::is_finite(len_sq) || len_sq <= 1e-22) continue;

			Aabb3d tbox;
			tbox.expand(p0);
			tbox.expand(p1);
			tbox.expand(p2);
			if (!area.overlaps_aabb(tbox, pad)) continue;

			Vec3d fn_dir = cross / math::sqrt(len_sq);
			Vec3d cent = (p0 + p1 + p2) * (1.0 / 3.0);
			self.tris.push({
				.p0 = p0,
				.p1 = p1,
				.p2 = p2,
				.face_n = fn_dir,
				.centroid = cent,
				.box = tbox,
				.mesh_id = mid,
				.material = f.material,
				.region = reg,
			});
			self.bounds.merge(tbox);
			added_bb.merge(tbox);
			ulong th = seam_quantize_tri_hash(p0, p1, p2);
			xor_acc ^= th;
			sum_acc += th;
			added_tris++;
		}
	}
	if (added_tris > 0)
	{
		self.mesh_bounds[(sz)mid] = added_bb;
		if (area.kind == ALL)
		{
			ulong gh = kmath::splitmix64(xor_acc ^ kmath::splitmix64(sum_acc) ^ ((ulong)added_tris * 0x9e3779b97f4a7c15));
			if (try existing = self.geom_hashes[gh])
			{
				if (existing != mid) self.geom_hashes[gh] = -2;
			}
			else
			{
				self.geom_hashes[gh] = mid;
			}
		}
	}
	return mid;
}

<*
 Find the `mesh_id` in `self` whose world-space geometry matches `m`, first via exact
 quantized triangle-set hash and then via BVH surface coincidence (handles cloned,
 subdivided, culled, or re-triangulated meshes).

 @param [&in] self : "Contact field to search"
 @param [in] m : "Target mesh (nullable)"
 @param world_xform : "Mesh-to-world transform"

 @return "Unique matching `mesh_id`, or `-1` when absent or ambiguous"
*>
fn int SceneContactField.find_matching_mesh_id(
	&self,
	PolyMesh* m,
	Mat4d world_xform = kmath::mat4d_identity()) => @pool()
{
	if (m == null || m.is_empty() || self.tris.len() == 0) return -1;

	bool has_xform = !world_xform.is_identity();
	bool flip = has_xform && world_xform.det3() < 0.0;
	sz nv = m.verts.len();
	Vec3d[] wverts = alloc::new_array(tmem, Vec3d, nv);
	for (sz i = 0; i < nv; i++)
	{
		wverts[i] = has_xform ? world_xform.mul_point(m.verts[i]) : m.verts[i];
	}

	Aabb3d m_bb;
	ulong xor_acc = 0;
	ulong sum_acc = 0;
	sz tri_count = 0;
	List {SeamCoincSample} all_tris;
	bool need_samples = self.built && self.nodes.len() > 0;
	if (need_samples) all_tris.tinit(m.faces.len());

	foreach (f : m.faces)
	{
		if (f.count < 3) continue;
		uint i0 = m.face_verts[f.start];
		if ((sz)i0 >= nv) continue;
		Vec3d p0 = wverts[(sz)i0];
		for (sz k = 1; k + 1 < f.count; k++)
		{
			uint i1 = m.face_verts[f.start + (flip ? k + 1 : k)];
			uint i2 = m.face_verts[f.start + (flip ? k : k + 1)];
			if ((sz)i1 >= nv || (sz)i2 >= nv) continue;
			Vec3d p1 = wverts[(sz)i1];
			Vec3d p2 = wverts[(sz)i2];
			Vec3d cross = (p1 - p0).cross(p2 - p0);
			double len_sq = cross.dot(cross);
			if (!math::is_finite(len_sq) || len_sq <= 1e-22) continue;

			m_bb.expand(p0);
			m_bb.expand(p1);
			m_bb.expand(p2);
			ulong th = seam_quantize_tri_hash(p0, p1, p2);
			xor_acc ^= th;
			sum_acc += th;
			if (need_samples)
			{
				all_tris.push({
					.point = (p0 + p1 + p2) * (1.0 / 3.0),
					.normal = cross / math::sqrt(len_sq),
				});
			}
			tri_count++;
		}
	}
	if (tri_count == 0 || !m_bb.valid) return -1;

	ulong gh = kmath::splitmix64(xor_acc ^ kmath::splitmix64(sum_acc) ^ ((ulong)tri_count * 0x9e3779b97f4a7c15));
	if (try id = self.geom_hashes[gh])
	{
		if (id >= 0) return id;
	}

	if (!need_samples) return -1;
	sz n_samples = math::min(tri_count, (sz)16);
	SeamCoincSample[16] samples;
	for (sz s = 0; s < n_samples; s++)
	{
		samples[s] = all_tris[(s * tri_count) / n_samples];
	}

	Vec3d ext = m_bb.size();
	double diag = math::sqrt(ext.dot(ext));
	double bb_tol = math::max(2e-3, 0.02 * diag);
	const double TOL_SQ = 2e-4 * 2e-4;
	const double MIN_DOT = 0.99;

	List {int} cands;
	cands.tinit(8);
	seam_bvh_collect_coinc_candidates(self, samples[0], m_bb, bb_tol, TOL_SQ, MIN_DOT, &cands);
	if (cands.len() == 0) return -1;

	sz required = n_samples <= 8 ? n_samples : (n_samples * 9 + 9) / 10;
	int best_mid = -1;
	sz best_hits = 0;
	bool tied = false;
	foreach (mid : cands)
	{
		sz hits = 1;
		for (sz s = 1; s < n_samples; s++)
		{
			if (seam_bvh_has_coinc_tri(self, mid, samples[s], TOL_SQ, MIN_DOT)) hits++;
		}
		if (hits < required) continue;
		if (hits > best_hits)
		{
			best_hits = hits;
			best_mid = mid;
			tied = false;
		}
		else if (hits == best_hits)
		{
			tied = true;
		}
	}
	return tied ? -1 : best_mid;
}

fn void SceneContactField.add_proto_instances(
	&self,
	SceneInstanceSet* inst,
	Mat4d parent_xform,
	Scene* proto_scene,
	SeamArea area,
	double pad,
	int depth)
{
	if (inst == null || proto_scene == null || depth >= SEAM_MAX_PROTO_DEPTH) return;
	if (inst.proto_id == INVALID_PROTO || (sz)inst.proto_id >= proto_scene.prototypes.len()) return;
	ScenePrototype* proto = proto_scene.prototypes.get_ref((sz)inst.proto_id);
	Mat4d set_xform = parent_xform.mul(inst.local_matrix());

	foreach (&tr : inst.transforms)
	{
		Mat4d xf = set_xform.mul(tr.local_matrix());
		switch (proto.kind)
		{
			case MESH:
				(void)self.add_polymesh(&proto.mesh, xf, area, pad);
			case GROUP:
				self.add_group_impl(&proto.group, xf, proto_scene, area, pad, depth + 1, null);
			case EXTERNAL:
				if (proto.has_preview)
				{
					if (proto.preview_kind == MESH)
					{
						(void)self.add_polymesh(&proto.mesh, xf, area, pad);
					}
					else if (proto.preview_kind == GROUP)
					{
						self.add_group_impl(&proto.group, xf, proto_scene, area, pad, depth + 1, null);
					}
				}
		}
	}
}

fn void SceneContactField.add_group_impl(
	&self,
	SceneGroup* grp,
	Mat4d parent_xform,
	Scene* proto_scene,
	SeamArea area,
	double pad,
	int depth,
	HashMap {usz, int}* mesh_ids,
	bool include_deposits = true)
{
	if (grp == null || depth >= SEAM_MAX_PROTO_DEPTH) return;
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (!include_deposits && c.mesh.is_seam_deposit) continue;
				int mid = self.add_polymesh(&c.mesh, cur, area, pad);
				if (mesh_ids != null) (*mesh_ids)[(usz)&c.mesh] = mid;
			case GROUP:
				self.add_group_impl(c.group, cur, proto_scene, area, pad, depth + 1, mesh_ids, include_deposits);
			case INSTANCES:
				self.add_proto_instances(c.inst, cur, proto_scene, area, pad, depth + 1);
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

<*
 Append all meshes and expanded instance sets inside `grp` into `self`.

 @param [&inout] self : "Destination contact field"
 @param [in] grp : "Group hierarchy to traverse (nullable)"
 @param parent_xform : "Transform applied above `grp`"
 @param [in] proto_scene : "Optional scene owning instanced prototypes"
 @param area : "Spatial culling volume"
 @param pad : "Outward padding added to `area` in meters"
 @param mesh_ids : "Optional temp map recording `PolyMesh*` address -> assigned `mesh_id`"
 @param include_deposits : "When false, skip generated seam deposit meshes"
*>
fn void SceneContactField.add_group(
	&self,
	SceneGroup* grp,
	Mat4d parent_xform,
	Scene* proto_scene = null,
	SeamArea area = {},
	double pad = 0.0,
	HashMap {usz, int}* mesh_ids = null,
	bool include_deposits = true)
{
	self.add_group_impl(grp, parent_xform, proto_scene, area, pad, 0, mesh_ids, include_deposits);
}

<*
 Append all visible parts, groups, and expanded instance sets from `scene` into `self`.

 @param [&inout] self : "Destination contact field"
 @param [in] scene : "Scene to index (nullable)"
 @param area : "Spatial culling volume"
 @param pad : "Outward padding added to `area` in meters"
 @param mesh_ids : "Optional temp map recording `PolyMesh*` address -> assigned `mesh_id`"
 @param include_deposits : "When false, skip generated seam deposit meshes"
*>
fn void SceneContactField.add_scene(
	&self,
	Scene* scene,
	SeamArea area = {},
	double pad = 0.0,
	HashMap {usz, int}* mesh_ids = null,
	bool include_deposits = true)
{
	if (scene == null) return;
	Mat4d ident = kmath::mat4d_identity();
	foreach (&part : scene.parts)
	{
		if (part.hidden || part.mesh.collider_only) continue;
		if (!include_deposits && part.mesh.is_seam_deposit) continue;
		int mid = self.add_polymesh(&part.mesh, ident, area, pad);
		if (mesh_ids != null) (*mesh_ids)[(usz)&part.mesh] = mid;
	}
	foreach (&grp : scene.groups)
	{
		if (grp.hidden) continue;
		self.add_group_impl(&grp.group, ident, scene, area, pad, 0, mesh_ids, include_deposits);
	}
	foreach (&named_inst : scene.instances)
	{
		if (named_inst.hidden) continue;
		self.add_proto_instances(&named_inst.inst, ident, scene, area, pad, 0);
	}
}

fn sz seam_bvh_build_node(
	List {SeamBvhNode}* nodes,
	SeamTri[] tris,
	sz[] order,
	sz start,
	sz count,
	int depth)
{
	Aabb3d box;
	Aabb3d cbox;
	for (sz i = 0; i < count; i++)
	{
		SeamTri* t = &tris[order[start + i]];
		box.merge(t.box);
		cbox.expand(t.centroid);
	}

	sz idx = nodes.len();
	nodes.push({
		.box = box,
		.left = -1,
		.right = -1,
		.start = start,
		.count = count,
	});
	if (count <= SEAM_BVH_LEAF_MAX || depth >= 60) return idx;

	Vec3d ext = cbox.size();
	int axis = 0;
	if (ext.y > ext.x && ext.y >= ext.z)
	{
		axis = 1;
	}
	else if (ext.z > ext.x && ext.z > ext.y)
	{
		axis = 2;
	}

	double split = 0.5 * (cbox.min[axis] + cbox.max[axis]);
	sz mid = start;
	sz end = start + count;
	for (sz i = start; i < end; i++)
	{
		if (tris[order[i]].centroid[axis] < split)
		{
			sz tmp = order[mid];
			order[mid] = order[i];
			order[i] = tmp;
			mid++;
		}
	}
	if (mid == start || mid == end) mid = start + count / 2;

	sz left_count = mid - start;
	sz left = seam_bvh_build_node(nodes, tris, order, start, left_count, depth + 1);
	sz right = seam_bvh_build_node(nodes, tris, order, start + left_count, count - left_count, depth + 1);
	(*nodes)[idx].left = left;
	(*nodes)[idx].right = right;
	return idx;
}

<*
 Construct the BVH acceleration structure over all triangles added to `self`.

 @param [&inout] self : "Contact field to build"
*>
fn void SceneContactField.build(&self)
{
	self.nodes.clear();
	self.order.clear();
	sz n = self.tris.len();
	if (n == 0)
	{
		self.built = true;
		return;
	}
	self.order.reserve(n);
	for (sz i = 0; i < n; i++) self.order.push(i);
	self.nodes.reserve(n * 2);
	(void)seam_bvh_build_node(&self.nodes, self.tris.array_view(), self.order.array_view(), 0, n, 0);
	self.built = true;
}

<*
 Find the closest triangle surface to `p` excluding `exclude_mesh_id` and `exclude_tag`,
 optionally restricting candidates to `tag_filter` and radius `max_dist`.

 @param [&in] self : "Built contact field"
 @param p : "World-space query point"
 @param exclude_mesh_id : "Mesh id to skip (`-1` checks all meshes)"
 @param tag_filter : "Tag pattern required on hit triangles (empty or '*' matches all)"
 @param max_dist : "Search cutoff in meters (`<= 0` means unlimited)"
 @param exclude_tag : "Optional tag pattern skipped on hit triangles (used for single-mesh multi-tag queries)"
 @require self.built || self.tris.len() == 0 : "Build contact field before querying"

 @return "Closest neighbor hit (with `hit == false` when none is within `max_dist`)"
*>
fn SeamContactHit SceneContactField.nearest_other(
	&self,
	Vec3d p,
	int exclude_mesh_id,
	String tag_filter,
	double max_dist,
	String exclude_tag = "")
{
	SeamContactHit res;
	if (self.nodes.len() == 0) return res;

	bool has_filter = tag_filter.len > 0 && tag_filter != "*";
	bool has_excl_tag = exclude_tag.len > 0;
	double best_d2 = max_dist > 0.0 ? max_dist * max_dist : double::max;
	if (self.nodes[0].box.point_dist_sq(p) > best_d2) return res;

	sz[SEAM_BVH_STACK_CAP] stack;
	sz sp = 0;
	stack[sp++] = 0;

	while (sp > 0)
	{
		SeamBvhNode node = self.nodes[stack[--sp]];
		if (node.box.point_dist_sq(p) > best_d2) continue;

		if (node.left < 0)
		{
			for (sz i = 0; i < node.count; i++)
			{
				SeamTri* t = self.tris.get_ref(self.order[node.start + i]);
				if (exclude_mesh_id >= 0 && t.mesh_id == exclude_mesh_id) continue;
				if (has_excl_tag && seam_tag_matches(t.region, exclude_tag)) continue;
				if (has_filter && !seam_tag_matches(t.region, tag_filter)) continue;
				if (t.box.point_dist_sq(p) > best_d2) continue;

				ClosestTriHit hit = kmath::closest_point_tri(p, t.p0, t.p1, t.p2);
				if (hit.dist_sq <= best_d2)
				{
					best_d2 = hit.dist_sq;
					res = {
						.hit = true,
						.dist = math::sqrt(hit.dist_sq),
						.closest = hit.point,
						.normal = t.face_n,
						.mesh_id = t.mesh_id,
						.material = t.material,
						.region = t.region,
					};
				}
			}
			continue;
		}

		double dl = self.nodes[node.left].box.point_dist_sq(p);
		double dr = self.nodes[node.right].box.point_dist_sq(p);
		if (sp + 2 <= SEAM_BVH_STACK_CAP)
		{
			if (dl < dr)
			{
				if (dr <= best_d2) stack[sp++] = node.right;
				if (dl <= best_d2) stack[sp++] = node.left;
			}
			else
			{
				if (dl <= best_d2) stack[sp++] = node.left;
				if (dr <= best_d2) stack[sp++] = node.right;
			}
		}
	}
	return res;
}

fn double seam_seg_seg_dist_sq(Vec3d p1, Vec3d q1, Vec3d p2, Vec3d q2) @local
{
	Vec3d d1 = q1 - p1;
	Vec3d d2 = q2 - p2;
	Vec3d r = p1 - p2;
	double a = d1.dot(d1);
	double e = d2.dot(d2);
	double f = d2.dot(r);
	const double EPS = 1e-12;
	double s = 0.0;
	double t = 0.0;

	if (a <= EPS && e <= EPS) return r.dot(r);
	if (a <= EPS)
	{
		t = math::clamp(f / e, 0.0, 1.0);
	}
	else
	{
		double c = d1.dot(r);
		if (e <= EPS)
		{
			s = math::clamp(-c / a, 0.0, 1.0);
		}
		else
		{
			double b = d1.dot(d2);
			double denom = a * e - b * b;
			if (denom > EPS)
			{
				s = math::clamp((b * f - c * e) / denom, 0.0, 1.0);
			}
			t = (b * s + f) / e;
			if (t < 0.0)
			{
				t = 0.0;
				s = math::clamp(-c / a, 0.0, 1.0);
			}
			else if (t > 1.0)
			{
				t = 1.0;
				s = math::clamp((b - c) / a, 0.0, 1.0);
			}
		}
	}

	Vec3d diff = (p1 + d1 * s) - (p2 + d2 * t);
	return diff.dot(diff);
}

fn bool seam_tri_within_dist_sq(Vec3d a0, Vec3d a1, Vec3d a2, Vec3d na, SeamTri* tb, double max_d2) @local
{
	if (kmath::closest_point_tri(tb.p0, a0, a1, a2).dist_sq <= max_d2) return true;
	if (kmath::closest_point_tri(tb.p1, a0, a1, a2).dist_sq <= max_d2) return true;
	if (kmath::closest_point_tri(tb.p2, a0, a1, a2).dist_sq <= max_d2) return true;

	if (kmath::closest_point_tri(a0, tb.p0, tb.p1, tb.p2).dist_sq <= max_d2) return true;
	if (kmath::closest_point_tri(a1, tb.p0, tb.p1, tb.p2).dist_sq <= max_d2) return true;
	if (kmath::closest_point_tri(a2, tb.p0, tb.p1, tb.p2).dist_sq <= max_d2) return true;

	if (na.dot(na) > 0.5 && tb.face_n.dot(tb.face_n) > 0.5)
	{
		SeamTri ta = { .p0 = a0, .p1 = a1, .p2 = a2, .face_n = na };
		Vec3d sa;
		Vec3d sb;
		if (tri_tri_intersect_segment(&ta, tb, &sa, &sb)) return true;
	}

	Vec3d[3] ea0 = { a0, a1, a2 };
	Vec3d[3] ea1 = { a1, a2, a0 };
	Vec3d[3] eb0 = { tb.p0, tb.p1, tb.p2 };
	Vec3d[3] eb1 = { tb.p1, tb.p2, tb.p0 };
	for (int i = 0; i < 3; i++)
	{
		for (int j = 0; j < 3; j++)
		{
			if (seam_seg_seg_dist_sq(ea0[i], ea1[i], eb0[j], eb1[j]) <= max_d2) return true;
		}
	}
	return false;
}

<*
 Test whether any other-mesh triangle matching `tag_filter` (and not `exclude_tag`) inside
 `area` lies within `max_dist` of the polygon `poly_verts` (catching props resting on or
 piercing strictly inside large unsubdivided faces).

 @param [&in] self : "Built contact field"
 @param [in] poly_verts : "World-space polygon vertices in loop order"
 @param exclude_mesh_id : "Mesh id to skip (`-1` checks all meshes)"
 @param tag_filter : "Tag pattern filter (empty or '*' matches all)"
 @param max_dist : "Maximum proximity distance in meters (`>= 0`)"
 @param exclude_tag : "Optional tag pattern to skip (for single-mesh multi-tag queries)"
 @param area : "Spatial volume limiting candidate neighbor triangles"
 @require self.built || self.tris.len() == 0 : "Build contact field before querying"

 @return "True when at least one qualifying triangle lies within `max_dist` of the polygon"
*>
fn bool SceneContactField.has_other_near_polygon(
	&self,
	Vec3d[] poly_verts,
	int exclude_mesh_id,
	String tag_filter,
	double max_dist,
	String exclude_tag = "",
	SeamArea area = {})
{
	if (poly_verts.len < 3 || self.nodes.len() == 0) return false;

	double r = math::max(max_dist, 0.0);
	double max_d2 = r * r;
	Aabb3d pbb;
	foreach (p : poly_verts) pbb.expand(p);
	if (!self.nodes[0].box.overlaps_padded(pbb, r)) return false;

	bool has_filter = tag_filter.len > 0 && tag_filter != "*";
	bool has_excl_tag = exclude_tag.len > 0;
	sz[SEAM_BVH_STACK_CAP] stack;
	sz sp = 0;
	stack[sp++] = 0;

	while (sp > 0)
	{
		SeamBvhNode node = self.nodes[stack[--sp]];
		if (!node.box.overlaps_padded(pbb, r)) continue;

		if (node.left < 0)
		{
			for (sz i = 0; i < node.count; i++)
			{
				SeamTri* t = self.tris.get_ref(self.order[node.start + i]);
				if (exclude_mesh_id >= 0 && t.mesh_id == exclude_mesh_id) continue;
				if (has_excl_tag && seam_tag_matches(t.region, exclude_tag)) continue;
				if (has_filter && !seam_tag_matches(t.region, tag_filter)) continue;
				if (!t.box.overlaps_padded(pbb, r)) continue;
				if (!area.overlaps_aabb(t.box, r)) continue;

				Vec3d a0 = poly_verts[0];
				for (sz k = 1; k + 1 < poly_verts.len; k++)
				{
					Vec3d a1 = poly_verts[k];
					Vec3d a2 = poly_verts[k + 1];
					Vec3d na = kmath::vec3d_safe_norm((a1 - a0).cross(a2 - a0));
					if (seam_tri_within_dist_sq(a0, a1, a2, na, t, max_d2)) return true;
				}
			}
			continue;
		}

		if (sp + 2 <= SEAM_BVH_STACK_CAP)
		{
			stack[sp++] = node.right;
			stack[sp++] = node.left;
		}
	}
	return false;
}

<* Default semantic tags identifying explicit ground or support surfaces for `nearest_ground`. *>
const String SEAM_DEFAULT_GROUND_TAGS = "ground|cobble_ground|floor|terrain|road|street|plaza|soil|sand";

<*
 Find the closest other-mesh ground or upward-facing support triangle to `p` within `max_dist`.

 @param [&in] self : "Built contact field"
 @param p : "World-space query point"
 @param exclude_mesh_id : "Mesh id to skip (`-1` checks all meshes)"
 @param max_dist : "Search cutoff in meters (`<= 0` means unlimited)"
 @param ground_tags : "Tag pattern identifying explicit ground triangles"
 @require self.built || self.tris.len() == 0 : "Build contact field before querying"

 @return "Closest ground/support hit (with `hit == false` when none is within `max_dist`)"
*>
fn SeamContactHit SceneContactField.nearest_ground(
	&self,
	Vec3d p,
	int exclude_mesh_id,
	double max_dist,
	String ground_tags = SEAM_DEFAULT_GROUND_TAGS)
{
	SeamContactHit res;
	if (self.nodes.len() == 0) return res;

	double best_d2 = max_dist > 0.0 ? max_dist * max_dist : double::max;
	if (self.nodes[0].box.point_dist_sq(p) > best_d2) return res;

	sz[SEAM_BVH_STACK_CAP] stack;
	sz sp = 0;
	stack[sp++] = 0;

	while (sp > 0)
	{
		SeamBvhNode node = self.nodes[stack[--sp]];
		if (node.box.point_dist_sq(p) > best_d2) continue;

		if (node.left < 0)
		{
			for (sz i = 0; i < node.count; i++)
			{
				SeamTri* t = self.tris.get_ref(self.order[node.start + i]);
				if (exclude_mesh_id >= 0 && t.mesh_id == exclude_mesh_id) continue;
				bool tagged_ground = t.region.len > 0 && seam_tag_matches(t.region, ground_tags);
				if (!tagged_ground && (t.face_n.y < 0.55 || t.box.min.y > p.y + 0.15)) continue;
				if (t.box.point_dist_sq(p) > best_d2) continue;

				ClosestTriHit hit = kmath::closest_point_tri(p, t.p0, t.p1, t.p2);
				if (!tagged_ground && hit.point.y > p.y + 0.15) continue;
				if (hit.dist_sq <= best_d2)
				{
					best_d2 = hit.dist_sq;
					res = {
						.hit = true,
						.dist = math::sqrt(hit.dist_sq),
						.closest = hit.point,
						.normal = t.face_n,
						.mesh_id = t.mesh_id,
						.material = t.material,
						.region = t.region,
					};
				}
			}
			continue;
		}

		double dl = self.nodes[node.left].box.point_dist_sq(p);
		double dr = self.nodes[node.right].box.point_dist_sq(p);
		if (sp + 2 <= SEAM_BVH_STACK_CAP)
		{
			if (dl < dr)
			{
				if (dr <= best_d2) stack[sp++] = node.right;
				if (dl <= best_d2) stack[sp++] = node.left;
			}
			else
			{
				if (dl <= best_d2) stack[sp++] = node.left;
				if (dr <= best_d2) stack[sp++] = node.right;
			}
		}
	}
	return res;
}

fn bool seam_ray_aabb_hit(Aabb3d box, Vec3d orig, Vec3d inv_dir, double t_min, double t_max) @local @inline
{
	double lo = t_min;
	double hi = t_max;
	for (int axis = 0; axis < 3; axis++)
	{
		double t0 = (box.min[axis] - orig[axis]) * inv_dir[axis];
		double t1 = (box.max[axis] - orig[axis]) * inv_dir[axis];
		if (t0 > t1)
		{
			double tmp = t0;
			t0 = t1;
			t1 = tmp;
		}
		if (t0 > lo) lo = t0;
		if (t1 < hi) hi = t1;
		if (hi < lo) return false;
	}
	return true;
}

fn bool seam_ray_tri_hit(Vec3d orig, Vec3d dir, SeamTri* t, double t_min, double t_max) @local @inline
{
	Vec3d e1 = t.p1 - t.p0;
	Vec3d e2 = t.p2 - t.p0;
	Vec3d pvec = dir.cross(e2);
	double det = e1.dot(pvec);
	if (math::abs(det) <= 1e-12) return false;
	double inv_det = 1.0 / det;
	Vec3d tvec = orig - t.p0;
	double u = tvec.dot(pvec) * inv_det;
	if (u < -1e-9 || u > 1.0 + 1e-9) return false;
	Vec3d qvec = tvec.cross(e1);
	double v = dir.dot(qvec) * inv_det;
	if (v < -1e-9 || u + v > 1.0 + 1e-9) return false;
	double hit_t = e2.dot(qvec) * inv_det;
	return hit_t >= t_min && hit_t <= t_max;
}

<*
 Test whether a ray hits any triangle in `self` within `[t_min, t_max]`.

 @param [&in] self : "Built contact field"
 @param orig : "Ray origin in world space"
 @param dir : "Ray direction vector"
 @param t_min : "Minimum parametric hit distance"
 @param t_max : "Maximum parametric hit distance"
 @param exclude_mesh_id : "Mesh id to skip (`-1` tests all meshes including self)"
 @require self.built || self.tris.len() == 0 : "Build contact field before querying"

 @return "True when at least one triangle intersects the ray segment"
*>
fn bool SceneContactField.ray_hit_any(
	&self,
	Vec3d orig,
	Vec3d dir,
	double t_min,
	double t_max,
	int exclude_mesh_id = -1)
{
	if (self.nodes.len() == 0) return false;
	Vec3d inv_dir = {
		math::abs(dir.x) > 1e-15 ? 1.0 / dir.x : (dir.x < 0.0 ? -1e30 : 1e30),
		math::abs(dir.y) > 1e-15 ? 1.0 / dir.y : (dir.y < 0.0 ? -1e30 : 1e30),
		math::abs(dir.z) > 1e-15 ? 1.0 / dir.z : (dir.z < 0.0 ? -1e30 : 1e30),
	};
	if (!seam_ray_aabb_hit(self.nodes[0].box, orig, inv_dir, t_min, t_max)) return false;

	sz[SEAM_BVH_STACK_CAP] stack;
	sz sp = 0;
	stack[sp++] = 0;

	while (sp > 0)
	{
		SeamBvhNode node = self.nodes[stack[--sp]];
		if (!seam_ray_aabb_hit(node.box, orig, inv_dir, t_min, t_max)) continue;
		if (node.left < 0)
		{
			for (sz i = 0; i < node.count; i++)
			{
				SeamTri* t = self.tris.get_ref(self.order[node.start + i]);
				if (exclude_mesh_id >= 0 && t.mesh_id == exclude_mesh_id) continue;
				if (seam_ray_tri_hit(orig, dir, t, t_min, t_max)) return true;
			}
			continue;
		}
		if (sp + 2 <= SEAM_BVH_STACK_CAP)
		{
			stack[sp++] = node.right;
			stack[sp++] = node.left;
		}
	}
	return false;
}

<*
 Estimate upper-hemisphere sky exposure in `[0, 1]` using Fibonacci rays against `self`.
 Passing `exclude_mesh_id = -1` lets self-overhangs (such as roof eaves) block the sky.

 @param [&in] self : "Built contact field"
 @param p : "World-space surface point"
 @param n : "Unit surface normal at `p`"
 @param exclude_mesh_id : "Mesh id to ignore (`-1` tests all meshes including self)"
 @param ray_count : "Upper-hemisphere sample count (clamped to `4..64`)"
 @param max_dist : "Maximum occlusion ray length in meters"
 @require self.built || self.tris.len() == 0 : "Build contact field before querying"

 @return "Sky exposure fraction in `[0, 1]` (`0` fully occluded/underside, `1` open sky)"
*>
fn double SceneContactField.sky_exposure(
	&self,
	Vec3d p,
	Vec3d n,
	int exclude_mesh_id = -1,
	int ray_count = SEAM_DEFAULT_SKY_RAYS,
	double max_dist = 10.0)
{
	Vec3d nn = kmath::vec3d_safe_norm(n);
	double up_fade = kmath::smoothstep_d(-0.35, 0.15, nn.y);
	if (up_fade <= 1e-6) return 0.0;
	if (self.tris.len() == 0) return up_fade;

	int count = math::clamp(ray_count, 4, 64);
	double reach = max_dist > 0.0 ? max_dist : 10.0;
	Vec3d orig = p + nn * 0.002 + (Vec3d){ 0.0, 0.002, 0.0 };
	int open_rays = 0;

	for (int i = 0; i < count; i++)
	{
		double y = 0.08 + ((double)i + 0.5) / (double)count * 0.90;
		double r = math::sqrt(math::max(1.0 - y * y, 0.0));
		double phi = (double)i * SEAM_GOLDEN_ANGLE;
		Vec3d dir = { math::cos(phi) * r, y, math::sin(phi) * r };
		if (!self.ray_hit_any(orig, dir, 0.001, reach, exclude_mesh_id)) open_rays++;
	}
	return ((double)open_rays / (double)count) * up_fade;
}

<*
 Compute effective seam blend width in meters following `softseam` contact-angle widening,
 horizontal wind/lee asymmetry, and overhang suppression.

 @param base_width : "Base seam reach in meters"
 @param n_self : "Unit normal of the surface being blended"
 @param n_other : "Unit normal of the neighboring surface"
 @param wind_dir : "Horizontal wind travel direction (`{0,0,0}` disables wind bias)"
 @param lee : "Multiplier on sheltered lee faces (`dot(n.xz, wind.xz) > 0`)"
 @param windward : "Multiplier on exposed windward faces (`dot(n.xz, wind.xz) < 0`)"
 @param overhang : "Multiplier on downward-facing overhangs (`n.y < 0`)"
 @param angle_scale : "Grazing-angle widening factor (`1 + angle_scale * sat(dot)^4`)"
 @param away_dir : "Optional vector from neighbor contact to blended point for horizontal wind bias on flat faces"

 @return "Effective seam width in meters (`>= 0`)"
*>
fn double seam_effective_width(
	double base_width,
	Vec3d n_self,
	Vec3d n_other,
	Vec3d wind_dir,
	double lee = 1.0,
	double windward = 1.0,
	double overhang = 1.0,
	double angle_scale = 1.5,
	Vec3d away_dir = { 0.0, 0.0, 0.0 })
{
	double dot_ab = math::clamp(n_self.dot(n_other), 0.0, 1.0);
	double d2 = dot_ab * dot_ab;
	double ang = 1.0 + math::max(angle_scale, 0.0) * d2 * d2;

	double wind_f = 1.0;
	double wxz_sq = wind_dir.x * wind_dir.x + wind_dir.z * wind_dir.z;
	if (wxz_sq > 1e-6)
	{
		double inv_w = 1.0 / math::sqrt(wxz_sq);
		Vec3d w_xz = { wind_dir.x * inv_w, 0.0, wind_dir.z * inv_w };
		Vec3d g_xz = { 0.0, 0.0, 0.0 };
		if (n_self.x * n_self.x + n_self.z * n_self.z > 0.25)
		{
			g_xz = kmath::vec3d_safe_norm({ n_self.x, 0.0, n_self.z });
		}
		else if (away_dir.x * away_dir.x + away_dir.z * away_dir.z > 1e-6)
		{
			g_xz = kmath::vec3d_safe_norm({ away_dir.x, 0.0, away_dir.z });
		}
		if (g_xz.dot(g_xz) > 0.25)
		{
			double u = g_xz.dot(w_xz);
			double t = kmath::smoothstep_d(-0.6, 0.9, u);
			wind_f = windward + (lee - windward) * t;
		}
	}

	double over_t = kmath::smoothstep_d(-0.4, 0.1, n_self.y);
	double over_f = overhang + (1.0 - overhang) * over_t;
	return math::max(base_width * ang * wind_f * over_f, 0.0);
}

fn bool clip_tri_plane_interval(
	Vec3d p0,
	Vec3d p1,
	Vec3d p2,
	Vec3d plane_p,
	Vec3d plane_n,
	Vec3d* out_a,
	Vec3d* out_b) @local
{
	double[3] d = {
		(p0 - plane_p).dot(plane_n),
		(p1 - plane_p).dot(plane_n),
		(p2 - plane_p).dot(plane_n),
	};
	Vec3d[3] pts = { p0, p1, p2 };
	Vec3d[6] hits;
	int hit_count = 0;

	const double EPS = 1e-9;
	for (int i = 0; i < 3; i++)
	{
		if (math::abs(d[i]) <= EPS) hits[hit_count++] = pts[i];
	}
	for (int i = 0; i < 3; i++)
	{
		int j = (i + 1) % 3;
		if ((d[i] > EPS && d[j] < -EPS) || (d[i] < -EPS && d[j] > EPS))
		{
			double t = d[i] / (d[i] - d[j]);
			hits[hit_count++] = pts[i] + (pts[j] - pts[i]) * t;
		}
	}
	if (hit_count < 2) return false;

	// Pick the farthest pair so collinear/grazing vertex hits span the full overlap interval.
	double best_sq = -1.0;
	Vec3d best_a = hits[0];
	Vec3d best_b = hits[1];
	for (int i = 0; i < hit_count; i++)
	{
		for (int j = i + 1; j < hit_count; j++)
		{
			Vec3d delta = hits[j] - hits[i];
			double sq = delta.dot(delta);
			if (sq > best_sq)
			{
				best_sq = sq;
				best_a = hits[i];
				best_b = hits[j];
			}
		}
	}
	if (best_sq <= 1e-12) return false;
	*out_a = best_a;
	*out_b = best_b;
	return true;
}

fn bool tri_tri_intersect_segment(SeamTri* ta, SeamTri* tb, Vec3d* out_a, Vec3d* out_b) @local
{
	Vec3d line_dir = ta.face_n.cross(tb.face_n);
	double line_len_sq = line_dir.dot(line_dir);
	// Coplanar triangles are handled by edge-proximity extraction below.
	if (line_len_sq <= 1e-12) return false;
	line_dir = line_dir / math::sqrt(line_len_sq);

	Vec3d a0;
	Vec3d a1;
	Vec3d b0;
	Vec3d b1;
	if (!clip_tri_plane_interval(ta.p0, ta.p1, ta.p2, tb.p0, tb.face_n, &a0, &a1)) return false;
	if (!clip_tri_plane_interval(tb.p0, tb.p1, tb.p2, ta.p0, ta.face_n, &b0, &b1)) return false;

	Vec3d ref = a0;
	double ta0 = (a0 - ref).dot(line_dir);
	double ta1 = (a1 - ref).dot(line_dir);
	if (ta0 > ta1)
	{
		double tmp = ta0;
		ta0 = ta1;
		ta1 = tmp;
	}
	double tb0 = (b0 - ref).dot(line_dir);
	double tb1 = (b1 - ref).dot(line_dir);
	if (tb0 > tb1)
	{
		double tmp = tb0;
		tb0 = tb1;
		tb1 = tmp;
	}

	double lo = math::max(ta0, tb0);
	double hi = math::min(ta1, tb1);
	if (hi - lo <= 1e-5) return false;
	*out_a = ref + line_dir * lo;
	*out_b = ref + line_dir * hi;
	return true;
}

fn void collect_near_edge_segs(
	SeamTri* src,
	SeamTri* dst,
	double tol_sq,
	Vec3d na,
	Vec3d nb,
	int mesh_a,
	int mesh_b,
	List {SeamContourSeg}* out_segs) @local
{
	Vec3d[3] pts = { src.p0, src.p1, src.p2 };
	for (int i = 0; i < 3; i++)
	{
		Vec3d e0 = pts[i];
		Vec3d e1 = pts[(i + 1) % 3];
		ClosestTriHit h0 = kmath::closest_point_tri(e0, dst.p0, dst.p1, dst.p2);
		if (h0.dist_sq > tol_sq) continue;
		ClosestTriHit h1 = kmath::closest_point_tri(e1, dst.p0, dst.p1, dst.p2);
		if (h1.dist_sq > tol_sq) continue;
		Vec3d d = h1.point - h0.point;
		if (d.dot(d) < 1e-8) continue;
		out_segs.push({
			.a = h0.point,
			.b = h1.point,
			.normal_a = na,
			.normal_b = nb,
			.mesh_a = mesh_a,
			.mesh_b = mesh_b,
		});
	}
}

fn ulong quantize_seam_pt_key(Vec3d p) @local @inline
{
	long qx = (long)math::round(p.x * 1000.0);
	long qy = (long)math::round(p.y * 1000.0);
	long qz = (long)math::round(p.z * 1000.0);
	ulong h = 0xcbf29ce484222325;
	h ^= (ulong)qx;
	h *= 0x100000001b3;
	h ^= (ulong)qy;
	h *= 0x100000001b3;
	h ^= (ulong)qz;
	h *= 0x100000001b3;
	return h;
}

struct SeamVertAdj @local
{
	sz seg_idx;
	sz other_v;
}

alias SeamSzList @local = List {sz};

fn sz intern_contour_vert(
	Vec3d p,
	Vec3d na,
	Vec3d nb,
	List {Vec3d}* verts,
	List {Vec3d}* vna,
	List {Vec3d}* vnb,
	List {int}* vcounts,
	HashMap {ulong, SeamSzList}* buckets) @local
{
	const double MERGE_SQ = 1.5e-3 * 1.5e-3;
	ulong key = quantize_seam_pt_key(p);
	if (try bucket = (*buckets)[key])
	{
		foreach (vi : bucket)
		{
			Vec3d d = (*verts)[vi] - p;
			if (d.dot(d) <= MERGE_SQ)
			{
				(*vna)[vi] += na;
				(*vnb)[vi] += nb;
				(*vcounts)[vi]++;
				return vi;
			}
		}
	}
	sz id = verts.len();
	verts.push(p);
	vna.push(na);
	vnb.push(nb);
	vcounts.push(1);
	if (try bucket = (*buckets)[key])
	{
		bucket.push(id);
		(*buckets)[key] = bucket;
	}
	else
	{
		SeamSzList nl;
		nl.tinit(2);
		nl.push(id);
		(*buckets)[key] = nl;
	}
	return id;
}

fn void collect_bvh_overlaps(
	SceneContactField* field,
	Aabb3d qbox,
	double pad,
	List {sz}* out_hits) @local
{
	if (field.nodes.len() == 0) return;
	if (!field.nodes[0].box.overlaps_padded(qbox, pad)) return;

	sz[SEAM_BVH_STACK_CAP] stack;
	sz sp = 0;
	stack[sp++] = 0;
	while (sp > 0)
	{
		SeamBvhNode node = field.nodes[stack[--sp]];
		if (!node.box.overlaps_padded(qbox, pad)) continue;
		if (node.left < 0)
		{
			for (sz i = 0; i < node.count; i++)
			{
				sz ti = field.order[node.start + i];
				if (field.tris[ti].box.overlaps_padded(qbox, pad)) out_hits.push(ti);
			}
			continue;
		}
		if (sp + 2 <= SEAM_BVH_STACK_CAP)
		{
			stack[sp++] = node.right;
			stack[sp++] = node.left;
		}
	}
}

<*
 Extract stitched seam contact polylines between triangles matching `tag_a` and `tag_b`
 inside `area`. Handles both intersecting triangles and near-touching edges within `contact_tol`.

 @param [&in] self : "Built contact field"
 @param tag_a : "First surface tag pattern (empty or '*' matches all)"
 @param tag_b : "Second surface tag pattern (empty or '*' matches all)"
 @param contact_tol : "Maximum gap in meters for near-contact edge extraction (`>= 0`)"
 @param area : "Spatial volume limiting candidate triangles"
 @param [&inout] out_alloc : "Owner allocator for returned loops and their lists"
 @require self.built || self.tris.len() == 0 : "Build contact field before querying"

 @return "Owned list of ordered open and closed `SeamContourLoop` polylines"
*>
fn List {SeamContourLoop} SceneContactField.extract_seam_contours(
	&self,
	String tag_a,
	String tag_b,
	double contact_tol,
	SeamArea area,
	Allocator out_alloc) => @pool()
{
	List {SeamContourLoop} loops;
	loops.init(out_alloc);
	if (self.tris.len() == 0) return loops;

	double tol = math::max(contact_tol, 0.0);
	double tol_sq = tol * tol;
	List {SeamContourSeg} segs;
	segs.tinit();
	List {sz} hits;
	hits.tinit();

	bool a_any = tag_a.len == 0 || tag_a == "*";
	bool b_any = tag_b.len == 0 || tag_b == "*";

	// Pass A: true triangle-triangle intersections (record intersecting mesh pairs).
	HashMap {ulong, bool} pair_has_isect;
	pair_has_isect.tinit(64);
	for (sz ia = 0; ia < self.tris.len(); ia++)
	{
		SeamTri* ta = self.tris.get_ref(ia);
		if (!area.overlaps_aabb(ta.box, tol)) continue;
		if (!a_any && !seam_tag_matches(ta.region, tag_a)) continue;

		hits.clear();
		collect_bvh_overlaps(self, ta.box, tol, &hits);
		foreach (ib : hits)
		{
			SeamTri* tb = self.tris.get_ref(ib);
			if (!b_any && !seam_tag_matches(tb.region, tag_b)) continue;
			if (ta.mesh_id == tb.mesh_id)
			{
				// Single-mesh multi-tag seams only pair distinct non-overlapping tag sets once.
				if (ia >= ib || ta.region == tb.region || seam_tag_matches(ta.region, tag_b)) continue;
			}

			Vec3d sa;
			Vec3d sb;
			if (tri_tri_intersect_segment(ta, tb, &sa, &sb))
			{
				Vec3d delta = sb - sa;
				if (delta.dot(delta) >= 1e-8)
				{
					segs.push({
						.a = sa,
						.b = sb,
						.normal_a = ta.face_n,
						.normal_b = tb.face_n,
						.mesh_a = ta.mesh_id,
						.mesh_b = tb.mesh_id,
					});
					int lo_m = ta.mesh_id < tb.mesh_id ? ta.mesh_id : tb.mesh_id;
					int hi_m = ta.mesh_id < tb.mesh_id ? tb.mesh_id : ta.mesh_id;
					pair_has_isect[((ulong)(uint)lo_m << 32) | (ulong)(uint)hi_m] = true;
				}
			}
		}
	}

	// Pass B: near-edge fallback only for mesh pairs with no true intersection (e.g. flush contacts).
	if (tol > 0.0)
	{
		for (sz ia = 0; ia < self.tris.len(); ia++)
		{
			SeamTri* ta = self.tris.get_ref(ia);
			if (!area.overlaps_aabb(ta.box, tol)) continue;
			if (!a_any && !seam_tag_matches(ta.region, tag_a)) continue;

			hits.clear();
			collect_bvh_overlaps(self, ta.box, tol, &hits);
			foreach (ib : hits)
			{
				SeamTri* tb = self.tris.get_ref(ib);
				if (!b_any && !seam_tag_matches(tb.region, tag_b)) continue;
				if (ta.mesh_id == tb.mesh_id)
				{
					if (ia >= ib || ta.region == tb.region || seam_tag_matches(ta.region, tag_b)) continue;
				}
				int lo_m = ta.mesh_id < tb.mesh_id ? ta.mesh_id : tb.mesh_id;
				int hi_m = ta.mesh_id < tb.mesh_id ? tb.mesh_id : ta.mesh_id;
				if (pair_has_isect.has_key(((ulong)(uint)lo_m << 32) | (ulong)(uint)hi_m)) continue;
				// Skip coplanar or nearly parallel faces so flat undersides never emit interior diagonals.
				if (math::abs(ta.face_n.dot(tb.face_n)) >= 0.75) continue;

				collect_near_edge_segs(ta, tb, tol_sq, ta.face_n, tb.face_n, ta.mesh_id, tb.mesh_id, &segs);
			}
		}
	}

	if (segs.len() == 0) return loops;

	List {Vec3d} verts;
	verts.tinit(segs.len());
	List {Vec3d} vna;
	vna.tinit(segs.len());
	List {Vec3d} vnb;
	vnb.tinit(segs.len());
	List {int} vcounts;
	vcounts.tinit(segs.len());
	HashMap {ulong, SeamSzList} buckets;
	buckets.tinit(segs.len() * 2 + 8);

	sz[] seg_va = alloc::new_array(tmem, sz, segs.len());
	sz[] seg_vb = alloc::new_array(tmem, sz, segs.len());
	bool[] seg_used = alloc::new_array(tmem, bool, segs.len());
	HashMap {ulong, bool} seen_edges;
	seen_edges.tinit(segs.len() * 2 + 8);

	foreach (si, &seg : segs)
	{
		sz va = intern_contour_vert(seg.a, seg.normal_a, seg.normal_b, &verts, &vna, &vnb, &vcounts, &buckets);
		sz vb = intern_contour_vert(seg.b, seg.normal_a, seg.normal_b, &verts, &vna, &vnb, &vcounts, &buckets);
		seg_va[si] = va;
		seg_vb[si] = vb;
		if (va == vb)
		{
			seg_used[si] = true;
			continue;
		}
		sz lo_v = va < vb ? va : vb;
		sz hi_v = va < vb ? vb : va;
		ulong ekey = ((ulong)lo_v << 32) | (ulong)hi_v;
		if (seen_edges.has_key(ekey))
		{
			seg_used[si] = true;
			continue;
		}
		seen_edges[ekey] = true;
	}

	sz nv = verts.len();
	List {SeamVertAdj}[] adj = alloc::new_array(tmem, List {SeamVertAdj}, nv);
	for (sz i = 0; i < nv; i++) adj[i].tinit(2);
	foreach (si, &seg : segs)
	{
		if (seg_used[si]) continue;
		sz va = seg_va[si];
		sz vb = seg_vb[si];
		adj[va].push({ .seg_idx = si, .other_v = vb });
		adj[vb].push({ .seg_idx = si, .other_v = va });
	}

	for (sz pass = 0; pass < 2; pass++)
	{
		for (sz start_v = 0; start_v < nv; start_v++)
		{
			sz unused_deg = 0;
			foreach (a : adj[start_v])
			{
				if (!seg_used[a.seg_idx]) unused_deg++;
			}
			// Trace open chains (degree 1) before closed loops (degree >= 2).
			if (pass == 0 && unused_deg != 1) continue;
			if (pass == 1 && unused_deg == 0) continue;

			SeamContourLoop loop;
			loop.init(out_alloc);
			sz cur_v = start_v;
			bool has_prev_dir = false;
			Vec3d prev_dir = { 0.0, 0.0, 0.0 };
			loop.pts.push(verts[cur_v]);
			loop.normals_a.push(kmath::vec3d_safe_norm(vna[cur_v]));
			loop.normals_b.push(kmath::vec3d_safe_norm(vnb[cur_v]));

			while (true)
			{
				sz best_idx = 0;
				bool found = false;
				double best_dot = -2.0;
				Vec3d best_dir = { 0.0, 0.0, 0.0 };
				foreach (ai, a : adj[cur_v])
				{
					if (seg_used[a.seg_idx]) continue;
					Vec3d next_dir = kmath::vec3d_safe_norm(verts[a.other_v] - verts[cur_v]);
					double score = has_prev_dir ? prev_dir.dot(next_dir) : 0.0;
					if (!found || score > best_dot)
					{
						found = true;
						best_idx = ai;
						best_dot = score;
						best_dir = next_dir;
					}
				}
				if (!found) break;
				SeamVertAdj chosen = adj[cur_v][best_idx];
				seg_used[chosen.seg_idx] = true;
				cur_v = chosen.other_v;
				if (best_dir.dot(best_dir) > 0.5)
				{
					prev_dir = best_dir;
					has_prev_dir = true;
				}
				loop.pts.push(verts[cur_v]);
				loop.normals_a.push(kmath::vec3d_safe_norm(vna[cur_v]));
				loop.normals_b.push(kmath::vec3d_safe_norm(vnb[cur_v]));
			}

			if (loop.pts.len() >= 2)
			{
				Vec3d delta = loop.pts[loop.pts.len() - 1] - loop.pts[0];
				if (loop.pts.len() >= 3 && delta.dot(delta) <= 2e-3 * 2e-3)
				{
					loop.closed = true;
					(void)loop.pts.pop();
					(void)loop.normals_a.pop();
					(void)loop.normals_b.pop();
				}
				loops.push(loop);
			}
			else
			{
				loop.free();
			}
		}
	}

	return loops;
}
