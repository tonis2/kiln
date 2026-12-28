<*
 Declarative skeleton data model, geodesic/geometric auto-skinning, barycentric weight transfer,
 humanoid landmark skeleton builder, and joint-limit/pose helpers backed by `rig.c3l`.
*>
module kiln::mesh;

import collision;
import gltf;
import kiln::kmath;
import rig;
import std::collections::list;
import std::collections::map;
import std::math;
import std::math::matrix;
import std::math::quaternion;
import std::math::vector;

excuse INVALID_SKELETON, JOINT_NOT_FOUND, SKELETON_NOT_FOUND, UNSKINNED_MESH;

<* Upper bound on joints per `SceneSkeleton` so rigid-shell vote tables stay bounded. *>
const sz MAX_SKELETON_JOINTS = 256;

<* Four bone indices and normalized weights attached to one mesh vertex. *>
struct SkinInfluence
{
	ushort[4] joints;
	float[4] weights;
}

<*
 Rescale positive weights in `self` to sum to `1.0f`, falling back to joint `0` with weight `1.0f`.

 @param [&inout] self : "Skin influence to normalize in place"
*>
fn void SkinInfluence.normalize(&self)
{
	float sum = 0.0f;
	foreach (&w : self.weights)
	{
		if (!math::is_finite(*w) || *w < 0.0f) *w = 0.0f;
		sum += *w;
	}
	if (sum > 0.0f)
	{
		float inv = 1.0f / sum;
		foreach (&w : self.weights) *w *= inv;
		return;
	}
	self.joints = { 0, 0, 0, 0 };
	self.weights = { 1.0f, 0.0f, 0.0f, 0.0f };
}

<* One joint node inside a `SceneSkeleton`, stored in model space with parent-before-child ordering after sorting. *>
struct SkeletonJoint
{
	String name;                  // owned by `SceneSkeleton.allocator`
	int parent;                   // parent joint index, or `-1` for a root
	Vec3d position;               // model-space bind position in Y-up meters
	float grow;                   // optional bone capsule radius in meters for geodesic weighting
	bool has_limit;               // true when explicit or auto-suggested limits are set
	rig::JointLimitSpec limit;    // bone-local swing-twist limits
	Vec4f pose_rotation;          // preview-only local quaternion `{x, y, z, w}`
	Vec3f pose_offset;            // preview-only local translation offset in meters
	List {NodeAnimBinding} anims; // declarative animation bindings targeting this joint
}

<* Named articulated skeleton owning its joints, lookup table, optional limits, and preview pose. *>
struct SceneSkeleton
{
	Allocator allocator;             // owner of `name`, joint names, containers, and anim bindings
	String name;                     // owned skeleton name (updated by `Scene.set_skeleton`)
	List {SkeletonJoint} joints;     // joint list (parents before children after `validate_and_sort`)
	HashMap {String, sz} joint_map;  // joint name -> index in `joints`
	bool has_pose;                   // true when any joint carries a non-rest preview pose
}

<* One named top-level skeleton stored inside a `Scene`. *>
struct SceneNamedSkeleton
{
	String name;            // owned by `Scene.allocator`
	SceneSkeleton skeleton; // owned skeleton definition
	bool hidden;            // skipped during standalone rig export/overlay when true
}

<* Skinning weight computation backend. *>
enum SkinMode : char
{
	GEODESIC,
	GEOMETRIC,
}

<* Forces every vertex touching faces matching `tag_pattern` rigidly onto `joint_idx`. *>
struct SkinTagPin
{
	String tag_pattern; // `by_tag` pattern (supports `|` and `*` wildcards)
	sz joint_idx;       // target joint index in the skeleton
}

<* Parameters controlling `op_skin_mesh`. *>
struct SkinOptions
{
	SkinMode mode;        // geodesic voxel flood (default) or straight-line segment fallback
	uint voxel_res;       // longest-axis voxel resolution (`0` = automatic `rig::fitted_resolution`)
	float sharpness;      // weight sharpening exponent (`2.0` default, `> 1` tightens blends)
	float eps;            // distance falloff softness in squared meters (`<= 0` = auto scale-aware `(1e-3 * size)^2`)
	float window_band;    // per-bone geodesic window band as share of bone length (`0.45` default; `<= 0` disables)
	bool isolate_chains;  // zero sibling-branch influence on geometric binds (geodesic always isolates)
	bool rigid_shells;    // let `rig::bind_geodesic` bind solid/prop disconnected shells rigidly
	SkinTagPin[] tag_pins; // optional rigid region-tag overrides applied before sparsification
}

<* Return default `SkinOptions` using geodesic voxel weights. *>
fn SkinOptions default_skin_options()
{
	return {
		.mode = GEODESIC,
		.voxel_res = 0,
		.sharpness = 2.0f,
		.eps = 0.0f,
		.window_band = 0.45f,
		.isolate_chains = true,
		.rigid_shells = true,
	};
}

<*
 Initialize an empty `SceneSkeleton` backed by `allocator`.

 @param [&out] self : "Skeleton to initialize"
 @param [&inout] allocator : "Owner allocator for all joints and strings"
*>
fn void SceneSkeleton.init(&self, Allocator allocator)
{
	*self = {};
	self.allocator = allocator;
	self.joints.init(allocator);
	self.joint_map.init(allocator);
}

<*
 Release every joint name, animation binding, and container owned by `self`.

 @param [&inout] self : "Skeleton to free"
*>
fn void SceneSkeleton.free(&self)
{
	if (self.allocator != null)
	{
		if (self.name.len > 0) alloc::free(self.allocator, self.name);
		foreach (&j : self.joints)
		{
			if (j.name.len > 0) alloc::free(self.allocator, j.name);
			foreach (&a : j.anims) a.free();
			j.anims.free();
		}
		self.joints.free();
		self.joint_map.free();
	}
	*self = {};
}

<*
 Deep-copy `self` onto `allocator`.

 @param [&in] self : "Source skeleton"
 @param [&inout] allocator : "Owner allocator for the copy"

 @return "Independent deep copy"
*>
fn SceneSkeleton SceneSkeleton.clone(&self, Allocator allocator)
{
	SceneSkeleton copy;
	copy.init(allocator);
	if (self.name.len > 0) copy.name = self.name.copy(allocator);
	copy.has_pose = self.has_pose;
	copy.joints.reserve(self.joints.len());
	foreach (i, &j : self.joints)
	{
		SkeletonJoint dj = {
			.name = j.name.copy(allocator),
			.parent = j.parent,
			.position = j.position,
			.grow = j.grow,
			.has_limit = j.has_limit,
			.limit = j.limit,
			.pose_rotation = j.pose_rotation,
			.pose_offset = j.pose_offset,
		};
		dj.anims.init(allocator, j.anims.len());
		foreach (&a : j.anims) dj.anims.push(a.clone(allocator));
		copy.joints.push(dj);
		copy.joint_map[dj.name] = i;
	}
	return copy;
}

<*
 Replace `self.name` with an owned copy of `name`.

 @param [&inout] self : "Target skeleton"
 @param name : "New skeleton name"
 @require self.allocator != null : "SceneSkeleton not initialized"
*>
fn void SceneSkeleton.set_name(&self, String name)
{
	String copied = name.len > 0 ? name.copy(self.allocator) : "";
	if (self.name.len > 0) alloc::free(self.allocator, self.name);
	self.name = copied;
}

<*
 Append a joint at rest pose with unconstrained limits.

 @param [&inout] self : "Target skeleton"
 @param name : "Joint name (copied)"
 @param pos : "Model-space bind position in meters"
 @param parent : "Parent joint index or `-1` for root"
 @require self.allocator != null : "SceneSkeleton not initialized"

 @return "Index of the appended joint"
*>
fn sz SceneSkeleton.add_joint(&self, String name, Vec3d pos, int parent)
{
	sz idx = self.joints.len();
	String owned = name.copy(self.allocator);
	SkeletonJoint j = {
		.name = owned,
		.parent = parent,
		.position = pos,
		.has_limit = false,
		.limit = rig::unconstrained_limit_spec(),
		.pose_rotation = { 0.0f, 0.0f, 0.0f, 1.0f },
		.pose_offset = { 0.0f, 0.0f, 0.0f },
	};
	j.anims.init(self.allocator, 0);
	self.joints.push(j);
	if (owned.len > 0) self.joint_map[owned] = idx;
	return idx;
}

<*
 Look up a joint index by name.

 @param [&in] self : "Skeleton to search"
 @param name : "Joint name"

 @return "Joint index in `self.joints`"
 @return? JOINT_NOT_FOUND
*>
fn sz? SceneSkeleton.find_joint(&self, String name)
{
	return self.joint_map[name] ?? JOINT_NOT_FOUND~!;
}

<*
 Return true if any joint in `self` has an attached animation binding.

 @param [&in] self : "Skeleton to inspect"

 @return "True when at least one joint animation binding exists"
*>
fn bool SceneSkeleton.has_animations(&self)
{
	foreach (&j : self.joints)
	{
		if (j.anims.len() > 0) return true;
	}
	return false;
}

<*
 Retarget any implicit `"default"` animation bindings across all joints to `clip_name`.

 @param [&inout] self : "Skeleton to update"
 @param clip_name : "Target clip name"
 @require clip_name.len > 0 : "Clip name cannot be empty"
*>
fn void SceneSkeleton.adopt_implicit_clip(&self, String clip_name)
{
	foreach (&j : self.joints)
	{
		foreach (&b : j.anims) b.adopt_implicit_clip(clip_name);
	}
}

<*
 Validate joint names, count, parent bounds, and acyclicity, then topologically reorder
 joints parents-before-children (preserving input order within each tier) and rebuild `joint_map`.

 @param [&inout] self : "Skeleton to validate and sort"
 @require self.allocator != null : "SceneSkeleton not initialized"

 @return? INVALID_SKELETON
*>
fn void? SceneSkeleton.validate_and_sort(&self) => @pool()
{
	sz n = self.joints.len();
	if (n == 0 || n > MAX_SKELETON_JOINTS) return INVALID_SKELETON~;

	HashMap {String, sz} seen;
	seen.tinit(n * 2 + 4);
	for (sz i = 0; i < n; i++)
	{
		SkeletonJoint* j = self.joints.get_ref(i);
		if (j.name.len == 0 || !kmath::is_finite_vec3d(j.position)) return INVALID_SKELETON~;
		if (seen.has_key(j.name)) return INVALID_SKELETON~;
		seen[j.name] = i;
		if (j.parent < -1 || j.parent >= (int)n || j.parent == (int)i) return INVALID_SKELETON~;
	}

	// Deterministic Kahn topological sort picking the lowest original index among ready joints.
	bool[] placed = alloc::new_array(tmem, bool, n);
	sz[] order = alloc::new_array(tmem, sz, n);
	int[] new_of = alloc::new_array(tmem, int, n);
	foreach (&slot : new_of) *slot = -1;

	sz emitted = 0;
	while (emitted < n)
	{
		sz next = n;
		for (sz i = 0; i < n; i++)
		{
			if (placed[i]) continue;
			int p = self.joints[i].parent;
			if (p < 0 || placed[(sz)p])
			{
				next = i;
				break;
			}
		}
		if (next == n) return INVALID_SKELETON~;
		placed[next] = true;
		order[emitted] = next;
		new_of[next] = (int)emitted;
		emitted++;
	}

	List {SkeletonJoint} sorted;
	sorted.init(self.allocator, n);
	self.joint_map.clear();
	for (sz ni = 0; ni < n; ni++)
	{
		SkeletonJoint j = self.joints[order[ni]];
		if (j.parent >= 0) j.parent = new_of[(sz)j.parent];
		if (j.limit.primary_child >= 0 && (sz)j.limit.primary_child < n)
		{
			j.limit.primary_child = new_of[(sz)j.limit.primary_child];
		}
		else if (j.limit.primary_child >= (int)n)
		{
			j.limit.primary_child = -1;
		}
		sorted.push(j);
		self.joint_map[j.name] = ni;
	}
	self.joints.free();
	self.joints = sorted;
}

<*
 Translate every joint position in `self` by `delta`.

 @param [&inout] self : "Target skeleton"
 @param delta : "Translation offset in meters"
*>
fn void SceneSkeleton.move(&self, Vec3d delta)
{
	foreach (&j : self.joints) j.position += delta;
}

<*
 Transform every joint position in `self` by `xform`.

 @param [&inout] self : "Target skeleton"
 @param xform : "Affine transform matrix in model space"
*>
fn void SceneSkeleton.transform(&self, Mat4d xform)
{
	double sx = ((Vec3d){ xform.m[0], xform.m[1], xform.m[2] }).length();
	double sy = ((Vec3d){ xform.m[4], xform.m[5], xform.m[6] }).length();
	double sz_col = ((Vec3d){ xform.m[8], xform.m[9], xform.m[10] }).length();
	float s_avg = (float)((sx + sy + sz_col) / 3.0);
	bool scale_grow = math::is_finite(s_avg) && s_avg > 0.0f;
	foreach (&j : self.joints)
	{
		j.position = xform.mul_point(j.position);
		if (scale_grow && j.grow > 0.0f) j.grow *= s_avg;
	}
}

fn String mirror_joint_suffix(String name, Allocator allocator) @local
{
	if (name.len <= 2) return "";
	String tail = name[^2..];
	String prefix = name[:name.len - 2];
	switch (tail)
	{
		case "_L": return string::format(allocator, "%s_R", prefix);
		case "_R": return string::format(allocator, "%s_L", prefix);
		case ".L": return string::format(allocator, "%s.R", prefix);
		case ".R": return string::format(allocator, "%s.L", prefix);
		case "_l": return string::format(allocator, "%s_r", prefix);
		case "_r": return string::format(allocator, "%s_l", prefix);
		default:   return "";
	}
}

fn rig::JointLimitSpec mirror_limit_spec(rig::Skeleton* rskel, sz orig_idx, rig::JointLimitSpec spec) @local
{
	rig::JointLimitSpec out = spec;
	out.primary_child = -1;
	rig::JointLimitFrame frame = rig::joint_limit_frame_for_spec(rskel, (usz)orig_idx, spec);
	if (frame.usable())
	{
		Vec3f signs = rig::natural_reflection_signs(frame.rotation);
		if (spec.has_saved_frame)
		{
			out.saved_frame = rig::reflected_limit_frame(spec.saved_frame, signs);
		}
		for (usz axis = 0; axis < 3; axis++)
		{
			// Reflecting across X=0 negates angles on axes whose sign was not flipped to compensate.
			if (signs[axis] > 0.0f) out.axes[axis] = spec.axes[axis].negated();
		}
	}
	else
	{
		out.axes[1] = spec.axes[1].negated();
		out.axes[2] = spec.axes[2].negated();
	}
	return out;
}

<*
 Mirror any `_L`/`.L`/`_l` or `_R`/`.R`/`_r` joint lacking its opposite twin across `X = 0`,
 linking mirrored parents and explicit joint limits, then topologically re-sort.

 @param [&inout] self : "Skeleton to mirror in place"
 @require self.allocator != null : "SceneSkeleton not initialized"

 @return? INVALID_SKELETON
*>
fn void? SceneSkeleton.mirror_x(&self) => @pool()
{
	self.validate_and_sort()!;
	sz orig_count = self.joints.len();
	rig::Skeleton rskel = self.to_rig_skeleton(tmem);

	int[] twin_of = alloc::new_array(tmem, int, orig_count);
	foreach (&t : twin_of) *t = -1;

	String[] mirror_names = alloc::new_array(tmem, String, orig_count);
	for (sz i = 0; i < orig_count; i++)
	{
		String mname = mirror_joint_suffix(self.joints[i].name, tmem);
		mirror_names[i] = mname;
		if (mname.len == 0) continue;
		if (try existing = self.joint_map[mname])
		{
			twin_of[i] = (int)existing;
		}
	}

	for (sz i = 0; i < orig_count; i++)
	{
		String mname = mirror_names[i];
		if (mname.len == 0 || twin_of[i] >= 0) continue;

		SkeletonJoint src = self.joints[i];
		int new_parent = src.parent;
		if (src.parent >= 0 && twin_of[(sz)src.parent] >= 0)
		{
			new_parent = twin_of[(sz)src.parent];
		}
		Vec3d mirrored_pos = { -src.position.x, src.position.y, src.position.z };
		sz added = self.add_joint(mname, mirrored_pos, new_parent);
		SkeletonJoint* dj = self.joints.get_ref(added);
		dj.grow = src.grow;
		if (src.has_limit)
		{
			dj.has_limit = true;
			dj.limit = mirror_limit_spec(&rskel, i, src.limit);
		}
		twin_of[i] = (int)added;
	}

	self.validate_and_sort()!;
}

<*
 Export joint positions and parent indices as a `rig::Skeleton` owned by `allocator`.

 @param [&in] self : "Source skeleton"
 @param [&inout] allocator : "Owner allocator for returned arrays"

 @return "Owned `rig::Skeleton`; release with `rig::Skeleton.free(allocator)`"
*>
fn rig::Skeleton SceneSkeleton.to_rig_skeleton(&self, Allocator allocator)
{
	sz n = self.joints.len();
	Vec3f[] joints = alloc::new_array(allocator, Vec3f, n);
	int[] parents = alloc::new_array(allocator, int, n);
	foreach (i, &j : self.joints)
	{
		joints[i] = kmath::vec3d_to_f(j.position);
		parents[i] = j.parent;
	}
	return { .joints = joints, .parents = parents };
}

<*
 Build a `rig::Pose` from `self`'s preview joint rotations and translation offsets.

 @param [&in] self : "Source skeleton"
 @param [&inout] allocator : "Owner allocator for returned pose"

 @return "Owned `rig::Pose`; release with `rig::Pose.free(allocator)`"
*>
fn rig::Pose SceneSkeleton.to_rig_pose(&self, Allocator allocator)
{
	sz n = self.joints.len();
	rig::Pose pose = rig::rest_pose(allocator, (usz)n);
	foreach (i, &j : self.joints)
	{
		Vec4d qn = kmath::quat_norm({ (double)j.pose_rotation.x, (double)j.pose_rotation.y, (double)j.pose_rotation.z, (double)j.pose_rotation.w });
		pose.rotations[i] = { .v = { (float)qn.x, (float)qn.y, (float)qn.z, (float)qn.w } };
		pose.offsets[i] = j.pose_offset;
	}
	return pose;
}

<*
 Build a joint-indexed `rig::JointLimitSpec[]` array owned by `allocator`.

 @param [&in] self : "Source skeleton"
 @param [&inout] allocator : "Owner allocator for returned slice"

 @return "Owned array of `self.joints.len()` limit specs"
*>
fn rig::JointLimitSpec[] SceneSkeleton.to_limit_specs(&self, Allocator allocator)
{
	sz n = self.joints.len();
	rig::JointLimitSpec[] specs = alloc::new_array(allocator, rig::JointLimitSpec, n);
	foreach (i, &j : self.joints)
	{
		specs[i] = j.has_limit ? j.limit : rig::unconstrained_limit_spec();
	}
	return specs;
}

<*
 Build `gltf::Bone[]` with bone directions derived from `rig::Skeleton.tails`.
 Returned bone name strings borrow from `self.joints`.

 @param [&in] self : "Source skeleton"
 @param [&inout] allocator : "Owner allocator for returned array"

 @return "Owned `gltf::Bone[]` slice"
*>
fn gltf::Bone[] SceneSkeleton.build_gltf_bones(&self, Allocator allocator) => @pool()
{
	sz n = self.joints.len();
	gltf::Bone[] bones = alloc::new_array(allocator, gltf::Bone, n);
	if (n == 0) return bones;

	rig::Skeleton rskel = self.to_rig_skeleton(tmem);
	Vec3f[] tails = rskel.tails(tmem);
	foreach (i, &j : self.joints)
	{
		Vec3f head = rskel.joints[i];
		bones[i] = {
			.name = j.name,
			.parent = j.parent,
			.position = head,
			.direction = tails[i] - head,
		};
	}
	return bones;
}

<*
 Return true if any joint on `self` carries an active constrained limit.

 @param [&in] self : "Skeleton to inspect"

 @return "True when at least one joint has a constrained limit"
*>
fn bool SceneSkeleton.has_constrained_limits(&self)
{
	foreach (&j : self.joints)
	{
		if (j.has_limit && j.limit.constrained) return true;
	}
	return false;
}

<*
 Populate default swing-twist limits on every joint from rest-pose geometry via `rig::suggest_limits`.

 @param [&inout] self : "Target skeleton"
 @require self.allocator != null : "SceneSkeleton not initialized"
*>
fn void SceneSkeleton.apply_auto_limits(&self) => @pool()
{
	if (self.joints.len() == 0) return;
	rig::Skeleton rskel = self.to_rig_skeleton(tmem);
	rig::JointLimitSpec[] specs = rig::suggest_limits(tmem, &rskel);
	foreach (i, &j : self.joints)
	{
		j.limit = specs[i];
		j.has_limit = specs[i].constrained;
	}
}

<*
 Assign a swing-twist limit spec to `joint_name`, optionally mirroring it to the `_L`/`_R` twin.

 @param [&inout] self : "Target skeleton"
 @param joint_name : "Target joint name"
 @param spec : "Limit specification to assign"
 @param mirror_x : "When true, mirror the limit onto the opposite `_L`/`_R` joint if present"

 @return? JOINT_NOT_FOUND, INVALID_SKELETON
*>
fn void? SceneSkeleton.set_joint_limit(&self, String joint_name, rig::JointLimitSpec spec, bool mirror_x = false) => @pool()
{
	if (!spec.valid()) return INVALID_SKELETON~;
	sz idx = self.find_joint(joint_name)!;
	SkeletonJoint* j = self.joints.get_ref(idx);
	j.limit = spec;
	j.has_limit = spec.constrained;
	if (!mirror_x) return;

	String mname = mirror_joint_suffix(joint_name, tmem);
	if (mname.len == 0) return;
	if (try midx = self.joint_map[mname])
	{
		rig::Skeleton rskel = self.to_rig_skeleton(tmem);
		SkeletonJoint* mj = self.joints.get_ref(midx);
		mj.limit = mirror_limit_spec(&rskel, idx, spec);
		mj.has_limit = mj.limit.constrained;
	}
}

<*
 Set preview local rotation and translation offset on `joint_name`, optionally clamping against limits.

 @param [&inout] self : "Target skeleton"
 @param joint_name : "Target joint name"
 @param rot : "Unit local quaternion `{x, y, z, w}`"
 @param offset : "Local translation offset in meters"
 @param clamp : "When true, clamp the pose against joint limits"

 @return? JOINT_NOT_FOUND
*>
fn void? SceneSkeleton.set_joint_pose(&self, String joint_name, Vec4f rot, Vec3f offset, bool clamp = true) => @pool()
{
	sz idx = self.find_joint(joint_name)!;
	Vec4d qn = kmath::quat_norm({ (double)rot.x, (double)rot.y, (double)rot.z, (double)rot.w });
	SkeletonJoint* j = self.joints.get_ref(idx);
	j.pose_rotation = { (float)qn.x, (float)qn.y, (float)qn.z, (float)qn.w };
	j.pose_offset = offset;
	self.has_pose = true;

	if (clamp && j.has_limit && j.limit.constrained)
	{
		rig::Skeleton rskel = self.to_rig_skeleton(tmem);
		rig::JointLimitSpec[] specs = self.to_limit_specs(tmem);
		rig::Pose pose = self.to_rig_pose(tmem);
		rig::constrain_pose(&rskel, specs, &pose);
		float[<4>] clamped = pose.rotations[idx].v;
		j.pose_rotation = { clamped.x, clamped.y, clamped.z, clamped.w };
	}
}

<*
 Attach a declarative animation binding to `joint_name`, taking ownership of `binding`.

 @param [&inout] self : "Target skeleton"
 @param joint_name : "Target joint name"
 @param binding : "Owned animation binding moved into the joint"

 @return? JOINT_NOT_FOUND
*>
fn void? SceneSkeleton.add_joint_anim(&self, String joint_name, NodeAnimBinding binding)
{
	sz? idx = self.find_joint(joint_name);
	if (catch idx)
	{
		binding.free();
		return JOINT_NOT_FOUND~;
	}
	SkeletonJoint* j = self.joints.get_ref(idx);
	if (binding.allocator == self.allocator)
	{
		j.anims.push(binding);
		return;
	}
	NodeAnimBinding owned = binding.clone(self.allocator);
	binding.free();
	j.anims.push(owned);
}

// --- Welded mesh skinning & barycentric transfer ---

fn void build_welded_rig_mesh(
	PolyMesh* mesh,
	Allocator allocator,
	Vec3f[]* out_positions,
	uint[]* out_indices) => @pool()
{
	sz vcount = mesh.verts.len();
	Vec3f[] positions = alloc::new_array(allocator, Vec3f, vcount);
	for (sz vi = 0; vi < vcount; vi++)
	{
		Vec3d p = mesh.verts[vi];
		positions[vi] = kmath::is_finite_vec3d(p) ? kmath::vec3d_to_f(p) : (Vec3f){ 0.0f, 0.0f, 0.0f };
	}

	sz max_face_tris = 0;
	sz est_tris = 0;
	foreach (f : mesh.faces)
	{
		if (f.count < 3) continue;
		sz nt = f.count - 2;
		est_tris += nt;
		if (nt > max_face_tris) max_face_tris = nt;
	}
	List {uint} indices;
	indices.tinit(est_tris * 3);
	sz[3][] face_tris = max_face_tris > 0 ? alloc::new_array(tmem, sz[3], max_face_tris) : {};
	Vec3d[] raw_verts = mesh.verts.array_view();

	for (sz fi = 0; fi < mesh.faces.len(); fi++)
	{
		uint[] loop = mesh.face_indices(fi);
		if (loop.len < 3) continue;
		sz nt = triangulate_face_corners(raw_verts, loop, { 0, 0, 0 }, face_tris);
		for (sz ti = 0; ti < nt; ti++)
		{
			sz[3] t = face_tris[ti];
			uint i0 = loop[t[0]];
			uint i1 = loop[t[1]];
			uint i2 = loop[t[2]];
			if (i0 == i1 || i1 == i2 || i2 == i0) continue;
			indices.push(i0);
			indices.push(i1);
			indices.push(i2);
		}
	}

	uint[] out_idx = alloc::new_array(allocator, uint, indices.len());
	if (indices.len() > 0) out_idx[..] = indices.array_view()[..];
	*out_positions = positions;
	*out_indices = out_idx;
}

fn float auto_bind_eps(Vec3f[] positions) @local
{
	if (positions.len == 0) return 1.0e-4f;
	Vec3f low = positions[0];
	Vec3f high = low;
	foreach (p : positions)
	{
		low = { math::min(low.x, p.x), math::min(low.y, p.y), math::min(low.z, p.z) };
		high = { math::max(high.x, p.x), math::max(high.y, p.y), math::max(high.z, p.z) };
	}
	Vec3f ext = high - low;
	float size = math::max(ext.x, math::max(ext.y, ext.z));
	if (!(size > 0.0f)) return 1.0e-4f;
	float soft = 1.0e-3f * size;
	return soft * soft;
}

<*
 Bind `mesh` vertices to `skel` on welded model-space vertices (before triangulation seam splits).

 @param [&inout] mesh : "Target polygonal mesh modified in place"
 @param [&in] skel : "Validated skeleton to bind against"
 @param skel_name : "Registered scene skeleton name recorded on `mesh`"
 @param opts : "Weight binder mode, voxel resolution, sharpness, windowing, rigid-shell, and pin options"

 @return? INVALID_SKELETON, INVALID_OP_ARGS
*>
fn void? op_skin_mesh(
	PolyMesh* mesh,
	SceneSkeleton* skel,
	String skel_name,
	SkinOptions opts = default_skin_options()) => @pool()
{
	if (mesh.is_empty()) return;
	sz bones = skel.joints.len();
	if (bones == 0 || skel_name.len == 0) return INVALID_SKELETON~;
	if (!math::is_finite(opts.eps) || !math::is_finite(opts.sharpness) || !math::is_finite(opts.window_band))
	{
		return INVALID_OP_ARGS~;
	}

	Vec3f[] positions;
	uint[] indices;
	build_welded_rig_mesh(mesh, mem, &positions, &indices);
	defer
	{
		if (positions.len > 0) alloc::free(mem, positions);
		if (indices.len > 0) alloc::free(mem, indices);
	}
	if (indices.len < 3) return INVALID_OP_ARGS~;

	float eps = opts.eps > 0.0f ? opts.eps : auto_bind_eps(positions);
	rig::TriMesh rmesh = { .positions = positions, .indices = indices };
	rig::Skeleton rskel = skel.to_rig_skeleton(tmem);

	float[] dense;
	if (opts.mode == GEODESIC)
	{
		rig::MeshShells shells = rig::build_shells(mem, rmesh);
		defer shells.free(mem);
		rig::MeshVoxels voxels = rig::build_voxels(mem, rmesh, opts.voxel_res, null, &shells);
		defer voxels.free(mem);
		float[] distances = alloc::new_array(mem, float, positions.len * bones);
		defer alloc::free(mem, distances);
		int[] riders = shells.count > 0 ? alloc::new_array(mem, int, (sz)shells.count) : {};
		defer if (riders.len > 0) alloc::free(mem, riders);
		foreach (&r : riders) *r = -1;

		rig::MeshShells* opt_shells = opts.rigid_shells ? &shells : null;
		int[] opt_riders = opts.rigid_shells ? riders : {};
		float[] grow = alloc::new_array(tmem, float, bones);
		for (sz b = 0; b < bones; b++) grow[b] = math::max(skel.joints[b].grow, 0.0f);
		dense = rig::bind_geodesic(
			mem,
			voxels.usable() ? &voxels : null,
			positions,
			rskel.joints,
			rskel.parents,
			opt_shells,
			riders: opt_riders,
			eps: eps,
			grow: grow,
			distances: distances);
		rig::normalise_loud_rows(dense, (usz)bones);
		if (opts.sharpness > 0.0f && opts.sharpness != 1.0f)
		{
			rig::sharpen_weights(dense, opts.sharpness);
		}
		rig::band_digits(mem, dense, positions, &rskel, 0.25f, shells.of, opt_riders, grow);
		if (opts.window_band > 0.0f)
		{
			Vec3f[] tails = rskel.tails(tmem);
			float[] widths = alloc::new_array(tmem, float, bones);
			float band_floor = math::sqrt(eps) * 10.0f;
			for (sz b = 0; b < bones; b++)
			{
				widths[b] = math::max(opts.window_band * (tails[b] - rskel.joints[b]).length(), band_floor);
			}
			rig::window_bind(dense, distances, (usz)bones, widths);
		}
	}
	else
	{
		dense = rig::bind_geometric(mem, positions, rskel.joints, rskel.parents, eps: eps);
		if (opts.isolate_chains) rig::isolate_chains(tmem, dense, rskel.parents);
		rig::normalise_loud_rows(dense, (usz)bones);
		if (opts.sharpness > 0.0f && opts.sharpness != 1.0f)
		{
			rig::sharpen_weights(dense, opts.sharpness);
		}
	}
	defer alloc::free(mem, dense);

	// Rigidly pin vertices touching matching region-tag faces after shaping/windowing
	// so explicit overrides stay strictly 1.0 on their target joint.
	if (opts.tag_pins.len > 0)
	{
		foreach (pin : opts.tag_pins)
		{
			if (pin.joint_idx >= bones || pin.tag_pattern.len == 0) continue;
			for (sz fi = 0; fi < mesh.faces.len(); fi++)
			{
				Face f = mesh.faces[fi];
				if (f.region_id == 0) continue;
				if (!region_matches_pattern(mesh.region_name(f.region_id), pin.tag_pattern)) continue;
				for (sz k = 0; k < f.count; k++)
				{
					sz vi = (sz)mesh.face_verts[f.start + k];
					sz base = vi * bones;
					for (sz b = 0; b < bones; b++) dense[base + b] = 0.0f;
					dense[base + pin.joint_idx] = 1.0f;
				}
			}
		}
	}

	gltf::SkinBinding? maybe_binding = rig::sparsify_skin(mem, dense, (usz)positions.len, (usz)bones, 4);
	if (catch maybe_binding) return INVALID_SKELETON~;
	gltf::SkinBinding binding = maybe_binding;
	defer binding.free(mem);

	mesh.set_skin_skeleton(skel_name);
	mesh.skin.clear();
	mesh.skin.reserve(positions.len);
	for (sz vi = 0; vi < positions.len; vi++)
	{
		sz base = vi * (sz)binding.slots;
		SkinInfluence inf = {
			.joints = { binding.joints[base + 0], binding.joints[base + 1], binding.joints[base + 2], binding.joints[base + 3] },
			.weights = { binding.weights[base + 0], binding.weights[base + 1], binding.weights[base + 2], binding.weights[base + 3] },
		};
		inf.normalize();
		mesh.skin.push(inf);
	}
}

fn double skin_aabb_dist_sq(collision::Aabb3 box, Vec3d p) @local @inline
{
	Aabb3d dbox = {
		.min = kmath::vec3f_to_d(box.min),
		.max = kmath::vec3f_to_d(box.max),
		.valid = true,
	};
	return dbox.point_dist_sq(p);
}

fn Vec3f barycentric_weights(Vec3f p, Vec3f a, Vec3f b, Vec3f c) @local
{
	Vec3f v0 = b - a;
	Vec3f v1 = c - a;
	Vec3f v2 = p - a;
	float d00 = v0.dot(v0);
	float d01 = v0.dot(v1);
	float d11 = v1.dot(v1);
	float d20 = v2.dot(v0);
	float d21 = v2.dot(v1);
	float denom = d00 * d11 - d01 * d01;
	if (!math::is_finite(denom) || math::abs(denom) < 1.0e-12f)
	{
		float da = (p - a).length_sq();
		float db = (p - b).length_sq();
		float dc = (p - c).length_sq();
		if (da <= db && da <= dc) return { 1.0f, 0.0f, 0.0f };
		return db <= dc ? (Vec3f){ 0.0f, 1.0f, 0.0f } : (Vec3f){ 0.0f, 0.0f, 1.0f };
	}
	float v = (d11 * d20 - d01 * d21) / denom;
	float w = (d00 * d21 - d01 * d20) / denom;
	float u = 1.0f - v - w;
	u = math::max(u, 0.0f);
	v = math::max(v, 0.0f);
	w = math::max(w, 0.0f);
	float sum = u + v + w;
	return sum > 0.0f ? (Vec3f){ u / sum, v / sum, w / sum } : (Vec3f){ 1.0f, 0.0f, 0.0f };
}

fn void accum_joint_weight(
	List {ushort}* joints,
	List {float}* weights,
	ushort joint,
	float weight) @local
{
	if (weight <= 0.0f) return;
	for (sz i = 0; i < joints.len(); i++)
	{
		if ((*joints)[i] == joint)
		{
			(*weights)[i] += weight;
			return;
		}
	}
	joints.push(joint);
	weights.push(weight);
}

fn SkinInfluence top4_influence(ushort[] joints, float[] weights) @local
{
	SkinInfluence out;
	bool[32] taken;
	sz count = math::min(joints.len, (sz)32);
	float total = 0.0f;
	for (sz slot = 0; slot < 4; slot++)
	{
		sz best = count;
		float best_w = 0.0f;
		for (sz i = 0; i < count; i++)
		{
			if (taken[i] || weights[i] <= best_w) continue;
			best = i;
			best_w = weights[i];
		}
		if (best == count) break;
		taken[best] = true;
		out.joints[slot] = joints[best];
		out.weights[slot] = best_w;
		total += best_w;
	}
	if (total > 0.0f)
	{
		out.normalize();
	}
	else
	{
		out.joints = { 0, 0, 0, 0 };
		out.weights = { 1.0f, 0.0f, 0.0f, 0.0f };
	}
	return out;
}

fn sz find_closest_tri(
	Vec3f p,
	collision::TriBVH* bvh,
	Vec3f* out_cp,
	double* out_dist_sq) @local
{
	if (bvh == null || bvh.nodes.len() == 0) return -1;

	collision::BvhNode* nodes = bvh.nodes.entries;
	uint[collision::BVH_STACK_DEPTH] node_stack;
	double[collision::BVH_STACK_DEPTH] dist_stack;
	Vec3d pd = kmath::vec3f_to_d(p);

	double best_sq = double::max;
	sz best_tri = -1;
	Vec3f best_cp = p;

	node_stack[0] = 0;
	dist_stack[0] = skin_aabb_dist_sq(nodes[0].aabb, pd);
	sz stack_size = 1;

	while (stack_size > 0)
	{
		--stack_size;
		if (dist_stack[stack_size] > best_sq) continue;
		collision::BvhNode* node = &nodes[node_stack[stack_size]];

		if (node.is_leaf())
		{
			for (uint i = 0; i < node.count; i++)
			{
				uint tri_idx = bvh.order[node.first + i];
				collision::TriangleVerts tri = bvh.leaf_tri(node, i);
				Vec3f cp = tri.closest_point(p);
				Vec3d diff = pd - kmath::vec3f_to_d(cp);
				double dsq = diff.dot(diff);
				if (dsq < best_sq || best_tri < 0)
				{
					best_sq = dsq;
					best_tri = (sz)tri_idx;
					best_cp = cp;
				}
			}
			continue;
		}

		uint left = (uint)(node - nodes) + 1;
		uint right = node.first;
		double dl = skin_aabb_dist_sq(nodes[left].aabb, pd);
		double dr = skin_aabb_dist_sq(nodes[right].aabb, pd);

		if (dl <= dr)
		{
			if (dr <= best_sq) { node_stack[stack_size] = right; dist_stack[stack_size++] = dr; }
			if (dl <= best_sq) { node_stack[stack_size] = left; dist_stack[stack_size++] = dl; }
		}
		else
		{
			if (dl <= best_sq) { node_stack[stack_size] = left; dist_stack[stack_size++] = dl; }
			if (dr <= best_sq) { node_stack[stack_size] = right; dist_stack[stack_size++] = dr; }
		}
	}

	*out_cp = best_cp;
	*out_dist_sq = best_sq;
	return best_tri;
}

fn void smooth_skin_weights(PolyMesh* mesh, int iters) @local => @pool()
{
	sz nv = mesh.verts.len();
	if (nv == 0 || iters <= 0 || !mesh.has_skin()) return;

	// Build undirected vertex adjacency via simple linked-edge list.
	sz[] head = alloc::new_array(tmem, sz, nv);
	foreach (&h : head) *h = -1;
	List {uint} adj_to;
	adj_to.tinit(mesh.face_verts.len() * 2);
	List {sz} adj_next;
	adj_next.tinit(mesh.face_verts.len() * 2);

	foreach (f : mesh.faces)
	{
		for (sz k = 0; k < f.count; k++)
		{
			uint a = mesh.face_verts[f.start + k];
			uint b = mesh.face_verts[f.start + (k + 1) % f.count];
			if (a == b || a >= (usz)nv || b >= (usz)nv) continue;
			adj_to.push(b);
			adj_next.push(head[a]);
			head[a] = adj_to.len() - 1;
			adj_to.push(a);
			adj_next.push(head[b]);
			head[b] = adj_to.len() - 1;
		}
	}

	SkinInfluence[] next_buf = alloc::new_array(tmem, SkinInfluence, nv);
	List {ushort} jlist;
	jlist.tinit(16);
	List {float} wlist;
	wlist.tinit(16);

	for (int pass = 0; pass < iters; pass++)
	{
		for (sz vi = 0; vi < nv; vi++)
		{
			sz deg = 0;
			jlist.clear();
			wlist.clear();
			for (sz slot = 0; slot < 4; slot++)
			{
				accum_joint_weight(&jlist, &wlist, mesh.skin[vi].joints[slot], mesh.skin[vi].weights[slot] * 0.5f);
			}
			for (sz e = head[vi]; e >= 0; e = adj_next[e]) deg++;
			if (deg == 0)
			{
				next_buf[vi] = mesh.skin[vi];
				continue;
			}
			float nb_scale = 0.5f / (float)deg;
			for (sz e = head[vi]; e >= 0; e = adj_next[e])
			{
				SkinInfluence nb = mesh.skin[(sz)adj_to[e]];
				for (sz slot = 0; slot < 4; slot++)
				{
					accum_joint_weight(&jlist, &wlist, nb.joints[slot], nb.weights[slot] * nb_scale);
				}
			}
			next_buf[vi] = top4_influence(jlist.array_view(), wlist.array_view());
		}
		for (sz vi = 0; vi < nv; vi++) mesh.skin[vi] = next_buf[vi];
	}
}

<*
 Transfer normalized 4-influence skin weights from `src` onto `dst` using nearest-triangle
 barycentric interpolation via `collision::TriBVH`, with optional Laplacian weight smoothing.

 @param [&inout] dst : "Destination mesh receiving `src`'s skeleton and transferred weights"
 @param [&in] src : "Skinned source mesh"
 @param max_dist : "Optional maximum match distance in meters (`<= 0` allows any distance)"
 @param smooth_iters : "Optional Laplacian smoothing iterations clamped to `0..16`"

 @return? UNSKINNED_MESH, INVALID_OP_ARGS
*>
fn void? op_transfer_weights(
	PolyMesh* dst,
	PolyMesh* src,
	double max_dist = 0.0,
	int smooth_iters = 0) => @pool()
{
	if (!src.has_skin()) return UNSKINNED_MESH~;
	if (!math::is_finite(max_dist) || max_dist < 0.0) return INVALID_OP_ARGS~;
	if (dst.verts.len() == 0) return;

	if (dst == src)
	{
		if (smooth_iters > 0) smooth_skin_weights(dst, math::clamp(smooth_iters, 0, 16));
		return;
	}

	Vec3f[] src_pos;
	uint[] src_idx;
	build_welded_rig_mesh(src, mem, &src_pos, &src_idx);
	defer
	{
		if (src_pos.len > 0) alloc::free(mem, src_pos);
		if (src_idx.len > 0) alloc::free(mem, src_idx);
	}
	sz tri_count = src_idx.len / 3;
	if (tri_count == 0) return UNSKINNED_MESH~;

	collision::Triangle[] tris = ((collision::Triangle*)src_idx.ptr)[:tri_count];
	collision::TriBVH* bvh = collision::create_tri_bvh(src_pos.ptr, tris.ptr, tri_count, mem);
	defer bvh.free();

	bool dst_same_skel = dst.has_skin() && dst.skin_skeleton == src.skin_skeleton;
	double limit_sq = max_dist > 0.0 ? max_dist * max_dist : double::max;
	List {SkinInfluence} out_skin;
	out_skin.tinit(dst.verts.len());
	List {ushort} jlist;
	jlist.tinit(12);
	List {float} wlist;
	wlist.tinit(12);

	for (sz vi = 0; vi < dst.verts.len(); vi++)
	{
		Vec3f q = kmath::vec3d_to_f(dst.verts[vi]);
		Vec3f cp;
		double dsq;
		sz tri_idx = find_closest_tri(q, bvh, &cp, &dsq);
		if (tri_idx < 0 || (max_dist > 0.0 && dsq > limit_sq && dst_same_skel))
		{
			out_skin.push(dst_same_skel ? dst.skin[vi] : (SkinInfluence){ .weights = { 1.0f, 0.0f, 0.0f, 0.0f } });
			continue;
		}
		uint i0 = src_idx[tri_idx * 3 + 0];
		uint i1 = src_idx[tri_idx * 3 + 1];
		uint i2 = src_idx[tri_idx * 3 + 2];
		Vec3f bary = barycentric_weights(cp, src_pos[i0], src_pos[i1], src_pos[i2]);

		jlist.clear();
		wlist.clear();
		SkinInfluence s0 = src.skin[(sz)i0];
		SkinInfluence s1 = src.skin[(sz)i1];
		SkinInfluence s2 = src.skin[(sz)i2];
		for (sz slot = 0; slot < 4; slot++)
		{
			accum_joint_weight(&jlist, &wlist, s0.joints[slot], s0.weights[slot] * bary.x);
			accum_joint_weight(&jlist, &wlist, s1.joints[slot], s1.weights[slot] * bary.y);
			accum_joint_weight(&jlist, &wlist, s2.joints[slot], s2.weights[slot] * bary.z);
		}
		out_skin.push(top4_influence(jlist.array_view(), wlist.array_view()));
	}

	dst.set_skin_skeleton(src.skin_skeleton);
	dst.skin.clear();
	dst.skin.push_all(out_skin.array_view());
	if (smooth_iters > 0) smooth_skin_weights(dst, math::clamp(smooth_iters, 0, 16));
}

// --- Humanoid auto-skeleton landmark derivation ---

struct RegionStats @local
{
	Aabb3d box;
	bool valid;
}

fn RegionStats measure_tag_stats(PolyMesh* mesh, String pattern, int side = 0) @local
{
	RegionStats st;
	for (sz fi = 0; fi < mesh.faces.len(); fi++)
	{
		Face f = mesh.faces[fi];
		if (f.region_id == 0) continue;
		if (!region_matches_pattern(mesh.region_name(f.region_id), pattern)) continue;
		Vec3d c = face_centroid(mesh, fi);
		if (side > 0 && c.x < 1.0e-5) continue;
		if (side < 0 && c.x > -1.0e-5) continue;
		for (sz k = 0; k < f.count; k++)
		{
			st.box.expand(mesh.verts[(sz)mesh.face_verts[f.start + k]]);
		}
	}
	st.valid = st.box.valid;
	return st;
}

fn Vec3d stats_lerp(RegionStats st, double fx, double fy, double fz, Vec3d fallback) @local
{
	if (!st.valid) return fallback;
	return {
		st.box.min.x + (st.box.max.x - st.box.min.x) * fx,
		st.box.min.y + (st.box.max.y - st.box.min.y) * fy,
		st.box.min.z + (st.box.max.z - st.box.min.z) * fz,
	};
}

fn bool boundary_centroid(PolyMesh* mesh, String pat_a, String pat_b, int side, Vec3d* out) @local => @pool()
{
	sz nv = mesh.verts.len();
	if (nv == 0) return false;
	char[] mask = alloc::new_array(tmem, char, nv);
	for (sz fi = 0; fi < mesh.faces.len(); fi++)
	{
		Face f = mesh.faces[fi];
		if (f.region_id == 0) continue;
		String rname = mesh.region_name(f.region_id);
		char bit = 0;
		if (region_matches_pattern(rname, pat_a)) bit |= 1;
		if (region_matches_pattern(rname, pat_b)) bit |= 2;
		if (bit == 0) continue;
		if (side != 0)
		{
			Vec3d c = face_centroid(mesh, fi);
			if (side > 0 && c.x < 1.0e-5) continue;
			if (side < 0 && c.x > -1.0e-5) continue;
		}
		for (sz k = 0; k < f.count; k++)
		{
			uint vi = mesh.face_verts[f.start + k];
			if ((sz)vi < nv) mask[vi] |= bit;
		}
	}

	Vec3d sum = { 0.0, 0.0, 0.0 };
	sz count = 0;
	for (sz vi = 0; vi < nv; vi++)
	{
		if (mask[vi] != 3) continue;
		Vec3d v = mesh.verts[vi];
		if (side > 0 && v.x < -1.0e-5) continue;
		if (side < 0 && v.x > 1.0e-5) continue;
		sum += v;
		count++;
	}
	if (count == 0) return false;
	*out = sum / (double)count;
	return true;
}

fn bool farthest_tag_vertex(PolyMesh* mesh, String pattern, int side, Vec3d origin, Vec3d* out) @local
{
	sz nv = mesh.verts.len();
	bool found = false;
	double best_sq = -1.0;
	Vec3d best = origin;
	for (sz fi = 0; fi < mesh.faces.len(); fi++)
	{
		Face f = mesh.faces[fi];
		if (f.region_id == 0) continue;
		if (!region_matches_pattern(mesh.region_name(f.region_id), pattern)) continue;
		if (side != 0)
		{
			Vec3d c = face_centroid(mesh, fi);
			if (side > 0 && c.x < 1.0e-5) continue;
			if (side < 0 && c.x > -1.0e-5) continue;
		}
		for (sz k = 0; k < f.count; k++)
		{
			uint vi = mesh.face_verts[f.start + k];
			if ((sz)vi >= nv) continue;
			Vec3d v = mesh.verts[(sz)vi];
			if (side > 0 && v.x < -1.0e-5) continue;
			if (side < 0 && v.x > 1.0e-5) continue;
			double dsq = (v - origin).length_sq();
			if (!found || dsq > best_sq)
			{
				found = true;
				best_sq = dsq;
				best = v;
			}
		}
	}
	if (!found) return false;
	*out = best;
	return true;
}

<*
 Build a symmetric humanoid `SceneSkeleton` positioned from `mesh`'s region tags
 (`pelvis`, `abdomen`, `chest`, `neck`, `face`/`scalp`, `upper_arm`, `forearm`, `wrist`,
 `palm`, optional digits, `thigh`, `shin`, `foot`), falling back to proportional AABB
 landmarks for any missing or culled regions.

 @param [&in] mesh : "Source humanoid character mesh"
 @param fingers : "When true, append 2-joint chains for each finger tag on `+X` (mirrored to `-X`)"
 @param auto_limits : "When true, populate default swing-twist joint limits via `apply_auto_limits`"
 @param [&inout] allocator : "Owner allocator for the returned skeleton"

 @return "Owned validated humanoid `SceneSkeleton`"
 @return? INVALID_SKELETON
*>
fn SceneSkeleton? build_humanoid_skeleton(
	PolyMesh* mesh,
	bool fingers = false,
	bool auto_limits = false,
	Allocator allocator = mem) => @pool()
{
	Aabb3d bounds = mesh.aabb();
	if (!bounds.valid) return INVALID_SKELETON~;

	Vec3d ext = bounds.max - bounds.min;
	double h = math::max(ext.y, 1.0e-3);
	double cx = (bounds.min.x + bounds.max.x) * 0.5;
	double cz = (bounds.min.z + bounds.max.z) * 0.5;
	double y0 = bounds.min.y;
	double half_w = math::max(ext.x * 0.5, 1.0e-3);

	RegionStats pelvis    = measure_tag_stats(mesh, "pelvis");
	RegionStats abdomen   = measure_tag_stats(mesh, "abdomen");
	RegionStats chest     = measure_tag_stats(mesh, "chest");
	RegionStats neck      = measure_tag_stats(mesh, "neck");
	RegionStats face      = measure_tag_stats(mesh, "face");
	RegionStats scalp     = measure_tag_stats(mesh, "scalp");
	RegionStats uarm_l    = measure_tag_stats(mesh, "upper_arm", 1);
	RegionStats farm_l    = measure_tag_stats(mesh, "forearm", 1);
	RegionStats wrist_l   = measure_tag_stats(mesh, "wrist", 1);
	RegionStats palm_l    = measure_tag_stats(mesh, "palm", 1);
	RegionStats thigh_l   = measure_tag_stats(mesh, "thigh", 1);
	RegionStats shin_l    = measure_tag_stats(mesh, "shin", 1);
	RegionStats foot_l    = measure_tag_stats(mesh, "foot", 1);

	Vec3d p_hips = stats_lerp(pelvis, 0.5, 0.45, 0.5, { cx, y0 + h * 0.52, cz });
	Vec3d p_pelvis_top;
	bool has_pelvis_top = boundary_centroid(mesh, "pelvis", "abdomen", 0, &p_pelvis_top);
	Vec3d p_ab_top;
	bool has_ab_top = boundary_centroid(mesh, "abdomen", "chest", 0, &p_ab_top);

	Vec3d p_spine;
	if (has_pelvis_top && has_ab_top)
	{
		p_spine = p_pelvis_top + (p_ab_top - p_pelvis_top) * 0.35;
	}
	else
	{
		p_spine = stats_lerp(abdomen, 0.5, 0.40, 0.5, { cx, y0 + h * 0.58, cz });
	}
	Vec3d p_neck;
	if (!boundary_centroid(mesh, "chest", "neck", 0, &p_neck))
	{
		p_neck = stats_lerp(neck, 0.5, 0.25, 0.5, { cx, y0 + h * 0.83, cz });
	}
	Vec3d p_chest;
	if (has_ab_top)
	{
		p_chest = p_ab_top + (p_neck - p_ab_top) * 0.25;
	}
	else
	{
		p_chest = stats_lerp(chest, 0.5, 0.35, 0.5, { cx, y0 + h * 0.69, cz });
	}
	Vec3d p_head;
	Vec3d p_neck_top;
	if (boundary_centroid(mesh, "neck", "face|scalp", 0, &p_neck_top))
	{
		p_head = p_neck_top + (Vec3d){ 0.0, h * 0.03, 0.0 };
	}
	else
	{
		p_head = face.valid
			? stats_lerp(face, 0.5, 0.50, 0.35, { cx, y0 + h * 0.90, cz })
			: stats_lerp(scalp, 0.5, 0.30, 0.5, { cx, y0 + h * 0.90, cz });
	}

	double sh_x = uarm_l.valid ? uarm_l.box.min.x : cx + math::min(half_w * 0.22, h * 0.11);
	double sh_y = uarm_l.valid ? (uarm_l.box.min.y + uarm_l.box.max.y) * 0.5 : y0 + h * 0.79;
	double sh_z = uarm_l.valid ? (uarm_l.box.min.z + uarm_l.box.max.z) * 0.5 : cz;
	Vec3d p_uarm;
	if (!boundary_centroid(mesh, "chest", "upper_arm", 1, &p_uarm))
	{
		p_uarm = { math::max(sh_x, cx + 0.02), sh_y, sh_z };
	}
	else if (p_uarm.x < cx + 0.02)
	{
		p_uarm.x = cx + 0.02;
	}
	Vec3d p_clav = { cx + math::max((p_uarm.x - cx) * 0.38, 0.01), p_uarm.y + (p_neck.y - p_uarm.y) * 0.35, p_uarm.z };
	Vec3d p_farm;
	if (!boundary_centroid(mesh, "upper_arm", "forearm", 1, &p_farm))
	{
		p_farm = stats_lerp(farm_l, 0.08, 0.50, 0.50, { cx + half_w * 0.52, y0 + h * 0.77, cz });
	}
	Vec3d p_hand;
	if (!boundary_centroid(mesh, "forearm", "wrist", 1, &p_hand)
		&& !boundary_centroid(mesh, "forearm", "palm", 1, &p_hand))
	{
		p_hand = wrist_l.valid
			? stats_lerp(wrist_l, 0.50, 0.50, 0.50, { cx + half_w * 0.82, y0 + h * 0.76, cz })
			: stats_lerp(palm_l, 0.10, 0.50, 0.50, { cx + half_w * 0.82, y0 + h * 0.76, cz });
	}

	double hip_x = thigh_l.valid ? (thigh_l.box.min.x + thigh_l.box.max.x) * 0.5 : cx + h * 0.06;
	Vec3d p_thigh;
	if (!boundary_centroid(mesh, "pelvis", "thigh", 1, &p_thigh))
	{
		p_thigh = { math::max(hip_x, cx + 0.01), thigh_l.valid ? thigh_l.box.max.y - 0.01 : y0 + h * 0.49, thigh_l.valid ? (thigh_l.box.min.z + thigh_l.box.max.z) * 0.5 : cz };
	}
	else if (p_thigh.x < cx + 0.01)
	{
		p_thigh.x = cx + 0.01;
	}
	Vec3d p_shin;
	if (!boundary_centroid(mesh, "thigh", "shin", 1, &p_shin))
	{
		p_shin = stats_lerp(shin_l, 0.50, 0.94, 0.50, { p_thigh.x, y0 + h * 0.27, cz });
	}
	Vec3d p_foot;
	if (!boundary_centroid(mesh, "shin", "foot", 1, &p_foot))
	{
		p_foot = stats_lerp(foot_l, 0.50, 0.65, 0.25, { p_thigh.x, y0 + h * 0.06, cz });
	}
	Vec3d p_toe = stats_lerp(foot_l, 0.50, 0.25, 0.82, { p_thigh.x, y0 + h * 0.02, cz + h * 0.07 });
	if (foot_l.valid) p_toe.x = p_foot.x;

	// Enforce X=0 center line and non-zero bone separation for symmetric mirroring.
	p_hips.x = 0.0;
	p_spine.x = 0.0;
	p_chest.x = 0.0;
	p_neck.x = 0.0;
	p_head.x = 0.0;

	SceneSkeleton skel;
	skel.init(allocator);
	defer catch skel.free();

	sz j_hips  = skel.add_joint("hips", p_hips, -1);
	sz j_spine = skel.add_joint("spine", p_spine, (int)j_hips);
	sz j_chest = skel.add_joint("chest", p_chest, (int)j_spine);
	sz j_neck  = skel.add_joint("neck", p_neck, (int)j_chest);
	sz j_head  = skel.add_joint("head", p_head, (int)j_neck);

	// Give torso and head joints anatomical volume radii kept inside the shoulder seam so arms stay isolated.
	double chest_rx = chest.valid ? (chest.box.max.x - chest.box.min.x) * 0.5 : p_uarm.x;
	double trunk_grow = math::min(chest_rx * 0.62, p_uarm.x * 0.66);
	skel.joints[j_hips].grow  = (float)(trunk_grow * 0.78);
	skel.joints[j_spine].grow = (float)(trunk_grow * 0.90);
	skel.joints[j_chest].grow = (float)(trunk_grow * 1.00);
	double head_rx = face.valid ? (face.box.max.x - face.box.min.x) * 0.5 : h * 0.045;
	skel.joints[j_head].grow  = (float)math::min(head_rx * 0.55, h * 0.04);

	sz j_clav  = skel.add_joint("shoulder_L", p_clav, (int)j_chest);
	sz j_uarm  = skel.add_joint("upper_arm_L", p_uarm, (int)j_clav);
	sz j_farm  = skel.add_joint("forearm_L", p_farm, (int)j_uarm);
	sz j_hand  = skel.add_joint("hand_L", p_hand, (int)j_farm);

	if (fingers)
	{
		String[5] ftags = { "thumb", "index", "middle", "ring", "pinky" };
		foreach (ftag : ftags)
		{
			RegionStats fs = measure_tag_stats(mesh, ftag, 1);
			Vec3d base;
			if (!boundary_centroid(mesh, "palm", ftag, 1, &base))
			{
				if (!fs.valid) continue;
				base = stats_lerp(fs, 0.15, 0.50, 0.50, p_hand);
			}
			Vec3d tip;
			if (!farthest_tag_vertex(mesh, ftag, 1, base, &tip))
			{
				if (!fs.valid) continue;
				tip = stats_lerp(fs, 0.85, 0.50, 0.50, p_hand);
			}
			if ((tip - base).length() < 1.0e-3) continue;
			Vec3d mid = (base + tip) * 0.5;
			sz jf0 = skel.add_joint(string::tformat("%s_1_L", ftag), base, (int)j_hand);
			(void)skel.add_joint(string::tformat("%s_2_L", ftag), mid, (int)jf0);
		}
	}

	sz j_thigh = skel.add_joint("thigh_L", p_thigh, (int)j_hips);
	sz j_shin  = skel.add_joint("shin_L", p_shin, (int)j_thigh);
	sz j_foot  = skel.add_joint("foot_L", p_foot, (int)j_shin);
	(void)skel.add_joint("toe_L", p_toe, (int)j_foot);

	skel.mirror_x()!;
	if (auto_limits) skel.apply_auto_limits();
	return skel;
}
