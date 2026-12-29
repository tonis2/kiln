<*
 Declarative rigging DSL builtins for `.kiln`.

 Implements `skeleton(...)`, `humanoid_skeleton(...)`, `joint_limits(...)`, `pose(...)`,
 `retarget(...)`, `ground_clip(...)`, `pin_joint(...)`, `| skin(...)`, and
 `| transfer_weights(...)`.
*>
module kiln::lang;

import gltf;
import kiln::kmath;
import kiln::mesh;
import rig;
import std::collections::list;
import std::math;
import std::math::quaternion;
import std::sort;

fn bool? EvalCtx.parse_limits_flag(&self, Value* v, sz line, sz col, String fn_name) => @pool()
{
	if (v.kind == BOOL) return v.flag;
	if (v.kind == STRING)
	{
		switch (v.str.to_lower_tcopy())
		{
			case "auto": return true;
			case "none":
			case "off":
			case "":
				return false;
			default:
				self.set_errorf(line, col, "%s() limits must be 'auto', 'none', or a boolean", fn_name);
				return EVAL_ERROR~;
		}
	}
	self.set_errorf(line, col, "%s() limits must be 'auto', 'none', or a boolean", fn_name);
	return EVAL_ERROR~;
}

fn String EvalCtx.alloc_unique_skeleton_name(&self)
{
	if (!self.ev.scene.skeleton_map.has_key("skeleton")) return "skeleton";
	for (sz i = 2; i < 4096; i++)
	{
		String cand = string::tformat("skeleton_%d", i);
		if (!self.ev.scene.skeleton_map.has_key(cand)) return cand;
	}
	return "skeleton_auto";
}

fn Value? EvalCtx.eval_rig_builtin(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	switch (e.name)
	{
		case "skeleton":          return self.eval_skeleton_builder(prog, e, args, piped);
		case "humanoid_skeleton": return self.eval_humanoid_skeleton(prog, e, args, piped);
		case "joint_limits":      return self.eval_joint_limits(prog, e, args, piped);
		case "pose":              return self.eval_pose(prog, e, args, piped);
		case "retarget":          return self.eval_retarget(prog, e, args, piped);
		case "ground_clip":       return self.eval_ground_clip(prog, e, args, piped);
		case "pin_joint":         return self.eval_pin_joint(prog, e, args, piped);
		case "optimize_clip":     return self.eval_optimize_clip(prog, e, args, piped);
		default:                  return EVAL_ERROR~;
	}
}

fn Value? EvalCtx.eval_skeleton_builder(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	if (piped != null)
	{
		self.set_error(e.line, e.col, "skeleton() cannot be used as a pipe stage");
		return EVAL_ERROR~;
	}

	Value joints_val;
	defer joints_val.free();
	bool has_joints = false;
	String from_path = "";
	sz from_line = e.line;
	sz from_col = e.col;
	int skin_idx = 0;
	bool mirror_x = false;
	bool auto_limits = false;

	String[*] pos_names = { "joints", "mirror_x", "limits" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key;
		if (arg.name.len == 0 && pos == 0 && v.kind == STRING)
		{
			key = "from";
			pos = 1;
		}
		else
		{
			key = self.resolve_arg_key(arg, &pos, pos_names[..], "skeleton")!;
		}
		switch (key)
		{
			case "from":
				if (v.kind != STRING || v.str.len == 0)
				{
					self.set_error(arg.line, arg.col, "skeleton() from must be a non-empty .glb/.gltf path string");
					return EVAL_ERROR~;
				}
				from_path = v.str.tcopy();
				from_line = arg.line;
				from_col = arg.col;
			case "skin":
				skin_idx = self.expect_int(&v, arg.line, arg.col, "skeleton skin")!;
				if (skin_idx < 0)
				{
					self.set_error(arg.line, arg.col, "skeleton() skin index must be >= 0");
					return EVAL_ERROR~;
				}
			case "joints":
				if (v.kind != LIST && v.kind != TUPLE)
				{
					self.set_error(arg.line, arg.col, "skeleton() joints must be a list of joint tuples");
					return EVAL_ERROR~;
				}
				joints_val.free();
				joints_val = v;
				v = {};
				has_joints = true;
			case "mirror_x":
				mirror_x = self.expect_bool(&v, arg.line, arg.col, "skeleton mirror_x")!;
			case "limits":
				auto_limits = self.parse_limits_flag(&v, arg.line, arg.col, "skeleton")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'skeleton'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (from_path.len > 0)
	{
		if (has_joints)
		{
			self.set_error(e.line, e.col, "skeleton() cannot combine 'from' and 'joints'");
			return EVAL_ERROR~;
		}
		if (mirror_x)
		{
			self.set_error(e.line, e.col, "skeleton() cannot combine 'from' and 'mirror_x'");
			return EVAL_ERROR~;
		}
		SceneSkeleton skel;
		skel.init(self.ev.allocator);
		defer catch skel.free();
		self.load_skeleton_from_gltf(&skel, from_path, from_line, from_col, skin_idx, auto_limits)!;
		return val_skeleton(skel, self.ev.allocator);
	}

	if (!has_joints || joints_val.elems == null || joints_val.elems.len() == 0)
	{
		self.set_error(e.line, e.col, "skeleton() requires a non-empty list of joint tuples or from=\"base.glb\"");
		return EVAL_ERROR~;
	}

	sz count = joints_val.elems.len();
	SceneSkeleton skel;
	skel.init(self.ev.allocator);
	defer catch skel.free();

	String[] parent_names = alloc::new_array(tmem, String, count);
	int[] parent_indices = alloc::new_array(tmem, int, count);
	foreach (&pi : parent_indices) *pi = -1;

	for (sz i = 0; i < count; i++)
	{
		Value* item = joints_val.elems.get_ref(i);
		if ((item.kind != TUPLE && item.kind != LIST) || item.elems == null)
		{
			self.set_errorf(e.line, e.col, "skeleton() joint %d must be a tuple or list", i);
			return EVAL_ERROR~;
		}
		sz elen = item.elems.len();
		if (elen < 2 || elen > 6)
		{
			self.set_errorf(e.line, e.col, "skeleton() joint %d must have 2..6 elements", i);
			return EVAL_ERROR~;
		}

		Value* name_v = item.elems.get_ref(0);
		if (name_v.kind != STRING || name_v.str.len == 0)
		{
			self.set_errorf(e.line, e.col, "skeleton() joint %d name must be a non-empty string", i);
			return EVAL_ERROR~;
		}
		if (skel.joint_map.has_key(name_v.str))
		{
			self.set_errorf(e.line, e.col, "skeleton(): duplicate joint name '%s'", name_v.str);
			return EVAL_ERROR~;
		}

		Vec3d jpos = self.expect_vec3(item.elems.get_ref(1), e.line, e.col, "skeleton joint pos")!;
		// Accept (name, pos), (name, pos, parent), or skin_tree-compatible (name, pos, r, parent[, tag[, roll]]).
		Value* parent_v = elen >= 4 ? item.elems.get_ref(3) : (elen == 3 ? item.elems.get_ref(2) : null);
		if (parent_v != null)
		{
			if (parent_v.kind == NUMBER)
			{
				int pidx = self.expect_int(parent_v, e.line, e.col, "skeleton parent")!;
				if (pidx < -1 || pidx >= (int)count || pidx == (int)i)
				{
					self.set_errorf(e.line, e.col, "skeleton() joint %d parent index %d is invalid", i, pidx);
					return EVAL_ERROR~;
				}
				parent_indices[i] = pidx;
			}
			else if (parent_v.kind == STRING)
			{
				parent_names[i] = parent_v.str.tcopy();
			}
			else if (parent_v.kind != NONE)
			{
				self.set_errorf(e.line, e.col, "skeleton() joint %d parent must be a joint name string, integer index, or '' / -1", i);
				return EVAL_ERROR~;
			}
		}

		(void)skel.add_joint(name_v.str, jpos, -1);
	}

	// Resolve parent references in a second pass so forward parent names sort cleanly.
	for (sz i = 0; i < count; i++)
	{
		if (parent_names[i].len > 0)
		{
			sz? pidx = skel.find_joint(parent_names[i]);
			if (catch pidx)
			{
				self.set_errorf(e.line, e.col, "skeleton() joint %d references unknown parent '%s'", i, parent_names[i]);
				return EVAL_ERROR~;
			}
			skel.joints[i].parent = (int)pidx;
		}
		else
		{
			skel.joints[i].parent = parent_indices[i];
		}
	}

	if (catch err = skel.validate_and_sort())
	{
		self.set_errorf(e.line, e.col, "skeleton() is invalid (check joint count, self-parenting, or cycles): %s", err);
		return EVAL_ERROR~;
	}
	if (mirror_x)
	{
		if (catch err = skel.mirror_x())
		{
			self.set_errorf(e.line, e.col, "skeleton() mirror_x failed: %s", err);
			return EVAL_ERROR~;
		}
	}
	if (auto_limits) skel.apply_auto_limits();

	return val_skeleton(skel, self.ev.allocator);
}

fn void? EvalCtx.load_skeleton_from_gltf(
	&self,
	SceneSkeleton* skel,
	String raw_path,
	sz path_line,
	sz path_col,
	int skin_idx,
	bool auto_limits) => @pool()
{
	String resolved = self.resolve_asset_read_path(raw_path, path_line, path_col, "skeleton", "glTF skeleton file", require_exists: true)!;
	defer alloc::free(self.ev.allocator, resolved);

	gltf::GltfStream? opened = gltf::open(resolved, mem);
	if (catch err = opened)
	{
		self.set_errorf(path_line, path_col, "skeleton() failed to open '%s': %s", raw_path, err);
		return EVAL_ERROR~;
	}
	gltf::GltfStream stream = opened;
	defer stream.close();

	sz skin_count = stream.gltf.skins.len();
	if (skin_count == 0)
	{
		self.set_errorf(path_line, path_col, "skeleton() file '%s' contains no skins", raw_path);
		return EVAL_ERROR~;
	}
	if (skin_idx >= (int)skin_count)
	{
		self.set_errorf(path_line, path_col, "skeleton() skin index %d out of range (%d skins in '%s')", skin_idx, skin_count, raw_path);
		return EVAL_ERROR~;
	}

	gltf::Skin skin = stream.gltf.skins[(sz)skin_idx];
	sz jcount = skin.joints.len();
	if (jcount == 0)
	{
		self.set_errorf(path_line, path_col, "skeleton() skin %d in '%s' has no joints", skin_idx, raw_path);
		return EVAL_ERROR~;
	}

	sz ncount = stream.gltf.nodes.len();
	int[] node_to_j = alloc::new_array(tmem, int, ncount);
	foreach (&m : node_to_j) *m = -1;
	for (sz ji = 0; ji < jcount; ji++)
	{
		uint ni = skin.joints[ji];
		if ((sz)ni >= ncount)
		{
			self.set_errorf(path_line, path_col, "skeleton() skin joint node %d out of range", ni);
			return EVAL_ERROR~;
		}
		node_to_j[(sz)ni] = (int)ji;
	}

	Vec3[] world_rest = alloc::new_array(tmem, Vec3, jcount);
	bool used_ibm = false;
	if ((sz)skin.inverseBindAccessor < stream.gltf.accessors.len())
	{
		gltf::Accessor ibm_acc = stream.gltf.accessors[(sz)skin.inverseBindAccessor];
		if (ibm_acc.type == gltf::AccessorType.MAT4
			&& ibm_acc.data_type == gltf::DataType.FLOAT
			&& (sz)ibm_acc.count == jcount
			&& (sz)ibm_acc.view < stream.gltf.bufferViews.len())
		{
			uint buf_idx = stream.gltf.bufferViews[(sz)ibm_acc.view].buffer;
			if (@ok(stream.load_buffer(buf_idx)))
			{
				bool all_ok = true;
				for (sz ji = 0; ji < jcount; ji++)
				{
					float[16] raw_m = stream.@cast_buffer(ibm_acc, ji, float[16]);
					Matrix4f m = { .m = raw_m };
					Matrix4f? inv = m.inverse();
					if (catch inv) { all_ok = false; break; }
					Vec3 p = { inv.m[12], inv.m[13], inv.m[14] };
					if (!math::is_finite(p.x) || !math::is_finite(p.y) || !math::is_finite(p.z)) { all_ok = false; break; }
					world_rest[ji] = p;
				}
				used_ibm = all_ok;
			}
		}
	}

	if (!used_ibm)
	{
		// Fall back to node-hierarchy rest FK when inverseBindMatrices are absent or singular.
		bool[] visited = alloc::new_array(tmem, bool, ncount);
		Vec3[] node_pos = alloc::new_array(tmem, Vec3, ncount);
		Quaternionf[] node_rot = alloc::new_array(tmem, Quaternionf, ncount);
		Vec3[] node_scl = alloc::new_array(tmem, Vec3, ncount);
		for (sz ni = 0; ni < ncount; ni++)
		{
			if (stream.gltf.nodes.get_ref(ni).parent == null)
			{
				compute_gltf_node_rest_fk(&stream, (uint)ni, { 0, 0, 0 }, quaternion::IDENTITY, { 1, 1, 1 }, node_pos, node_rot, node_scl, visited);
			}
		}
		for (sz ji = 0; ji < jcount; ji++)
		{
			world_rest[ji] = node_pos[(sz)skin.joints[ji]];
		}
	}

	for (sz ji = 0; ji < jcount; ji++)
	{
		gltf::Node* node = stream.gltf.nodes.get_ref((sz)skin.joints[ji]);
		if (node.name.len == 0)
		{
			self.set_errorf(path_line, path_col, "skeleton() joint %d in '%s' has an empty name", ji, raw_path);
			return EVAL_ERROR~;
		}
		if (skel.joint_map.has_key(node.name))
		{
			self.set_errorf(path_line, path_col, "skeleton() duplicate joint name '%s' in '%s'", node.name, raw_path);
			return EVAL_ERROR~;
		}
		int p_ji = -1;
		gltf::Node* cur = node.parent;
		while (cur != null)
		{
			if ((sz)cur.index < ncount && node_to_j[(sz)cur.index] >= 0)
			{
				p_ji = node_to_j[(sz)cur.index];
				break;
			}
			cur = cur.parent;
		}
		Vec3d jpos = { (double)world_rest[ji].x, (double)world_rest[ji].y, (double)world_rest[ji].z };
		(void)skel.add_joint(node.name, jpos, p_ji);
	}

	if (catch err = skel.validate_and_sort())
	{
		self.set_errorf(path_line, path_col, "skeleton() from '%s' is invalid: %s", raw_path, err);
		return EVAL_ERROR~;
	}
	if (auto_limits) skel.apply_auto_limits();
}

fn void compute_gltf_node_rest_fk(
	gltf::GltfStream* stream,
	uint ni,
	Vec3 p_pos,
	Quaternionf p_rot,
	Vec3 p_scl,
	Vec3[] out_pos,
	Quaternionf[] out_rot,
	Vec3[] out_scl,
	bool[] visited) @local
{
	if (visited[ni]) return;
	visited[ni] = true;
	gltf::Node* node = stream.gltf.nodes.get_ref((sz)ni);

	Vec3 t = node.translation;
	Quaternionf r = node.rotation.normalize();
	Vec3 s = node.scale;

	Matrix4f ident = matrix::IDENTITY4;
	bool is_id = true;
	for (usz i = 0; i < 16; i++)
	{
		if (node.matrix.m[i] != ident.m[i]) { is_id = false; break; }
	}
	if (!is_id)
	{
		Matrix4f m = node.matrix;
		Vec3 x = { m.m[0], m.m[1], m.m[2] };
		Vec3 y = { m.m[4], m.m[5], m.m[6] };
		Vec3 z = { m.m[8], m.m[9], m.m[10] };
		s = { x.length(), y.length(), z.length() };
		if (x.dot(y.cross(z)) < 0) s.x = -s.x;
		x = math::abs(s.x) > 1.0e-9f ? x / s.x : (Vec3){ 1, 0, 0 };
		y = s.y > 1.0e-9f ? y / s.y : (Vec3){ 0, 1, 0 };
		z = s.z > 1.0e-9f ? z / s.z : (Vec3){ 0, 0, 1 };
		r = rig::quat_from_basis(x, y, z);
		t = { m.m[12], m.m[13], m.m[14] };
	}

	Vec3 w_pos = p_pos + p_rot.rotate_vec3(p_scl * t);
	Quaternionf w_rot = p_rot.mul(r).normalize();
	Vec3 w_scl = p_scl * s;
	out_pos[ni] = w_pos;
	out_rot[ni] = w_rot;
	out_scl[ni] = w_scl;
	foreach (uint ch : node.children)
	{
		compute_gltf_node_rest_fk(stream, ch, w_pos, w_rot, w_scl, out_pos, out_rot, out_scl, visited);
	}
}

fn Value? EvalCtx.eval_humanoid_skeleton(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	Value mesh_val;
	defer mesh_val.free();
	bool has_mesh = false;
	bool fingers = false;
	bool auto_limits = false;

	CallArg[] rest = args;
	if (piped != null)
	{
		if (piped.kind != MESH && piped.kind != STRING)
		{
			self.set_error(e.line, e.col, "humanoid_skeleton() piped input must be a mesh or scene part name");
			return EVAL_ERROR~;
		}
		mesh_val = *piped;
		*piped = {};
		has_mesh = true;
	}

	String[*] pos_names = { "mesh", "fingers", "limits" };
	sz pos = has_mesh ? 1 : 0;

	foreach (arg : rest)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "humanoid_skeleton")!;
		switch (key)
		{
			case "mesh":
			case "source":
				mesh_val.free();
				mesh_val = v;
				v = {};
				has_mesh = true;
			case "fingers":
				fingers = self.expect_bool(&v, arg.line, arg.col, "humanoid_skeleton fingers")!;
			case "limits":
				auto_limits = self.parse_limits_flag(&v, arg.line, arg.col, "humanoid_skeleton")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'humanoid_skeleton'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (!has_mesh)
	{
		self.set_error(e.line, e.col, "humanoid_skeleton() requires a mesh or scene part name");
		return EVAL_ERROR~;
	}
	PolyMesh* src = self.resolve_mesh_or_part_name(&mesh_val, e.line, e.col, "humanoid_skeleton")!;
	SceneSkeleton? built = mesh::build_humanoid_skeleton(src, fingers, auto_limits, self.ev.allocator);
	if (catch err = built)
	{
		self.set_errorf(e.line, e.col, "humanoid_skeleton() failed on mesh: %s", err);
		return EVAL_ERROR~;
	}
	return val_skeleton(built, self.ev.allocator);
}

fn rig::JointAxisLimit? EvalCtx.parse_axis_range_deg(&self, Value* v, sz line, sz col, String axis_label)
{
	if ((v.kind != TUPLE && v.kind != LIST) || v.elems == null || v.elems.len() != 2)
	{
		self.set_errorf(line, col, "joint_limits() %s must be a (min_deg, max_deg) tuple", axis_label);
		return EVAL_ERROR~;
	}
	double lo = self.expect_num(v.elems.get_ref(0), line, col, "joint_limits min_deg")!;
	double hi = self.expect_num(v.elems.get_ref(1), line, col, "joint_limits max_deg")!;
	if (lo > hi)
	{
		self.set_errorf(line, col, "joint_limits() %s min_deg (%.2f) must be <= max_deg (%.2f)", axis_label, lo, hi);
		return EVAL_ERROR~;
	}
	return {
		.allowed = true,
		.minimum = (float)kmath::deg_to_rad(lo),
		.maximum = (float)kmath::deg_to_rad(hi),
		.locked = 0.0f,
	};
}

fn Value? EvalCtx.eval_joint_limits(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	Value skel_val;
	defer skel_val.free();
	CallArg[] rest = args;

	if (piped != null)
	{
		if (piped.kind != SKELETON || piped.skeleton == null)
		{
			self.set_error(e.line, e.col, "joint_limits() piped target must be a skeleton");
			return EVAL_ERROR~;
		}
		skel_val = *piped;
		*piped = {};
	}
	else
	{
		if (args.len == 0 || args[0].name.len > 0)
		{
			self.set_error(e.line, e.col, "joint_limits() requires a skeleton as piped input or first argument");
			return EVAL_ERROR~;
		}
		skel_val = self.eval_expr(prog, args[0].value)!;
		if (skel_val.kind != SKELETON || skel_val.skeleton == null)
		{
			self.set_error(args[0].line, args[0].col, "joint_limits() first argument must be a skeleton");
			return EVAL_ERROR~;
		}
		rest = args[1..];
	}

	if (rest.len == 0)
	{
		self.set_error(e.line, e.col, "joint_limits() expects 'auto' or (joint, x=..., y=..., z=...)");
		return EVAL_ERROR~;
	}

	String joint_name = "";
	bool auto_mode = false;
	bool mirror_x = false;
	rig::JointLimitSpec spec = rig::unconstrained_limit_spec();
	spec.constrained = true;
	bool any_axis = false;

	String[*] pos_names = { "joint", "x", "y", "z" };
	sz pos = 0;

	foreach (arg : rest)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "joint_limits")!;
		switch (key)
		{
			case "mode":
				if (v.kind == STRING && v.str.to_lower_tcopy() == "auto")
				{
					auto_mode = true;
				}
				else
				{
					self.set_error(arg.line, arg.col, "joint_limits() mode must be 'auto'");
					return EVAL_ERROR~;
				}
			case "joint":
				if (v.kind != STRING || v.str.len == 0)
				{
					self.set_error(arg.line, arg.col, "joint_limits() joint must be a non-empty string");
					return EVAL_ERROR~;
				}
				if (arg.name.len == 0 && rest.len == 1 && v.str.to_lower_tcopy() == "auto" && !@ok(skel_val.skeleton.find_joint(v.str)))
				{
					auto_mode = true;
				}
				else
				{
					joint_name = v.str.tcopy();
				}
			case "x":
				spec.axes[0] = self.parse_axis_range_deg(&v, arg.line, arg.col, "x")!;
				any_axis = true;
			case "y":
				spec.axes[1] = self.parse_axis_range_deg(&v, arg.line, arg.col, "y")!;
				any_axis = true;
			case "z":
				spec.axes[2] = self.parse_axis_range_deg(&v, arg.line, arg.col, "z")!;
				any_axis = true;
			case "lock_x":
				double deg = self.expect_num(&v, arg.line, arg.col, "joint_limits lock_x")!;
				float rad = (float)kmath::deg_to_rad(deg);
				spec.axes[0] = { .allowed = false, .minimum = rad, .maximum = rad, .locked = rad };
				any_axis = true;
			case "lock_y":
				double deg = self.expect_num(&v, arg.line, arg.col, "joint_limits lock_y")!;
				float rad = (float)kmath::deg_to_rad(deg);
				spec.axes[1] = { .allowed = false, .minimum = rad, .maximum = rad, .locked = rad };
				any_axis = true;
			case "lock_z":
				double deg = self.expect_num(&v, arg.line, arg.col, "joint_limits lock_z")!;
				float rad = (float)kmath::deg_to_rad(deg);
				spec.axes[2] = { .allowed = false, .minimum = rad, .maximum = rad, .locked = rad };
				any_axis = true;
			case "mirror_x":
				mirror_x = self.expect_bool(&v, arg.line, arg.col, "joint_limits mirror_x")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'joint_limits'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (auto_mode)
	{
		skel_val.skeleton.apply_auto_limits();
		Value out = skel_val;
		skel_val = {};
		return out;
	}

	if (joint_name.len == 0)
	{
		self.set_error(e.line, e.col, "joint_limits() requires a joint name or 'auto'");
		return EVAL_ERROR~;
	}
	if (!any_axis)
	{
		self.set_error(e.line, e.col, "joint_limits() requires at least one of x, y, z, lock_x, lock_y, or lock_z");
		return EVAL_ERROR~;
	}
	if (catch err = skel_val.skeleton.set_joint_limit(joint_name, spec, mirror_x))
	{
		self.set_errorf(e.line, e.col, "joint_limits() failed for joint '%s': %s", joint_name, err);
		return EVAL_ERROR~;
	}
	Value out = skel_val;
	skel_val = {};
	return out;
}

fn Value? EvalCtx.eval_pose(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	Value skel_val;
	defer skel_val.free();
	CallArg[] rest = args;

	if (piped != null)
	{
		if (piped.kind != SKELETON || piped.skeleton == null)
		{
			self.set_error(e.line, e.col, "pose() piped target must be a skeleton");
			return EVAL_ERROR~;
		}
		skel_val = *piped;
		*piped = {};
	}
	else
	{
		if (args.len == 0 || args[0].name.len > 0)
		{
			self.set_error(e.line, e.col, "pose() requires a skeleton as piped input or first argument");
			return EVAL_ERROR~;
		}
		skel_val = self.eval_expr(prog, args[0].value)!;
		if (skel_val.kind != SKELETON || skel_val.skeleton == null)
		{
			self.set_error(args[0].line, args[0].col, "pose() first argument must be a skeleton");
			return EVAL_ERROR~;
		}
		rest = args[1..];
	}

	if (rest.len == 0)
	{
		self.set_error(e.line, e.col, "pose() requires (joint, rot=..., pos=...) or a list of (joint, rot[, pos]) tuples");
		return EVAL_ERROR~;
	}

	bool clamp = true;
	String single_joint = "";
	Vec3d single_rot = { 0, 0, 0 };
	Vec3d single_pos = { 0, 0, 0 };
	bool has_batch = false;
	Value batch_val;
	defer batch_val.free();

	String[*] pos_names = { "joint", "rot", "pos", "clamp" };
	sz pos = 0;

	foreach (arg : rest)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "pose")!;
		switch (key)
		{
			case "joint":
				if (v.kind == LIST || v.kind == TUPLE)
				{
					batch_val.free();
					batch_val = v;
					v = {};
					has_batch = true;
				}
				else if (v.kind == STRING && v.str.len > 0)
				{
					single_joint = v.str.tcopy();
				}
				else
				{
					self.set_error(arg.line, arg.col, "pose() joint must be a non-empty name string or list of pose tuples");
					return EVAL_ERROR~;
				}
			case "rot":
				single_rot = self.expect_vec3(&v, arg.line, arg.col, "pose rot")!;
			case "pos":
				single_pos = self.expect_vec3(&v, arg.line, arg.col, "pose pos")!;
			case "clamp":
				clamp = self.expect_bool(&v, arg.line, arg.col, "pose clamp")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'pose'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (has_batch)
	{
		if (batch_val.elems == null)
		{
			self.set_error(e.line, e.col, "pose() batch list is invalid");
			return EVAL_ERROR~;
		}
		foreach (i, &item : *batch_val.elems)
		{
			if ((item.kind != TUPLE && item.kind != LIST) || item.elems == null || item.elems.len() < 2 || item.elems.len() > 3)
			{
				self.set_errorf(e.line, e.col, "pose() entry %d must be (joint, rot) or (joint, rot, pos)", i);
				return EVAL_ERROR~;
			}
			Value* jv = item.elems.get_ref(0);
			if (jv.kind != STRING || jv.str.len == 0)
			{
				self.set_errorf(e.line, e.col, "pose() entry %d joint name must be a non-empty string", i);
				return EVAL_ERROR~;
			}
			Vec3d rot = self.expect_vec3(item.elems.get_ref(1), e.line, e.col, "pose rot")!;
			Vec3d offs = item.elems.len() == 3 ? self.expect_vec3(item.elems.get_ref(2), e.line, e.col, "pose pos")! : (Vec3d){ 0, 0, 0 };
			Vec4f q = mesh::euler_deg_to_quat(kmath::vec3d_to_f(rot));
			if (catch err = skel_val.skeleton.set_joint_pose(jv.str, q, kmath::vec3d_to_f(offs), clamp))
			{
				self.set_errorf(e.line, e.col, "pose() unknown joint '%s'", jv.str);
				return EVAL_ERROR~;
			}
		}
	}
	else
	{
		if (single_joint.len == 0)
		{
			self.set_error(e.line, e.col, "pose() requires a joint name");
			return EVAL_ERROR~;
		}
		Vec4f q = mesh::euler_deg_to_quat(kmath::vec3d_to_f(single_rot));
		if (catch err = skel_val.skeleton.set_joint_pose(single_joint, q, kmath::vec3d_to_f(single_pos), clamp))
		{
			self.set_errorf(e.line, e.col, "pose() unknown joint '%s'", single_joint);
			return EVAL_ERROR~;
		}
	}

	Value out = skel_val;
	skel_val = {};
	return out;
}

fn Value? EvalCtx.eval_op_skin(&self, Program* prog, Expr e, Value* target, CallArg[] args) => @pool()
{
	Value skel_val;
	defer skel_val.free();
	ExprId skel_eid = NO_EXPR;
	bool has_skel = false;
	mesh::SkinOptions opts = mesh::default_skin_options();
	Value pin_val;
	defer pin_val.free();
	bool has_pins = false;

	String[*] pos_names = { "skeleton", "mode", "voxel_res", "sharpness", "eps", "band" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "skin")!;
		switch (key)
		{
			case "skeleton":
			case "skel":
				if (v.kind != SKELETON && v.kind != STRING)
				{
					self.set_error(arg.line, arg.col, "skin() skeleton must be a skeleton value or scene skeleton name");
					return EVAL_ERROR~;
				}
				skel_val.free();
				skel_val = v;
				v = {};
				skel_eid = arg.value;
				has_skel = true;
			case "mode":
				if (v.kind != STRING)
				{
					self.set_error(arg.line, arg.col, "skin() mode must be 'geodesic' or 'geometric'");
					return EVAL_ERROR~;
				}
				switch (v.str.to_lower_tcopy())
				{
					case "geodesic":  opts.mode = GEODESIC;
					case "geometric": opts.mode = GEOMETRIC;
					default:
						self.set_errorf(arg.line, arg.col, "Unknown skin mode '%s' (expected 'geodesic' or 'geometric')", v.str);
						return EVAL_ERROR~;
				}
			case "voxel_res":
				int vr = self.expect_int(&v, arg.line, arg.col, "skin voxel_res")!;
				if (vr < 0 || vr > 512)
				{
					self.set_error(arg.line, arg.col, "skin() voxel_res must be in 0..512");
					return EVAL_ERROR~;
				}
				opts.voxel_res = (uint)vr;
			case "sharpness":
				opts.sharpness = (float)self.expect_num(&v, arg.line, arg.col, "skin sharpness")!;
			case "eps":
				opts.eps = (float)self.expect_num(&v, arg.line, arg.col, "skin eps")!;
			case "band":
			case "window_band":
				float band = (float)self.expect_num(&v, arg.line, arg.col, "skin band")!;
				if (band < 0.0f)
				{
					self.set_error(arg.line, arg.col, "skin() band must be >= 0");
					return EVAL_ERROR~;
				}
				opts.window_band = band;
			case "rigid_shells":
				opts.rigid_shells = self.expect_bool(&v, arg.line, arg.col, "skin rigid_shells")!;
			case "isolate_chains":
				opts.isolate_chains = self.expect_bool(&v, arg.line, arg.col, "skin isolate_chains")!;
			case "pin":
				if (v.kind != LIST && v.kind != TUPLE)
				{
					self.set_error(arg.line, arg.col, "skin() pin must be a list of (tag_pattern, joint_name) tuples");
					return EVAL_ERROR~;
				}
				pin_val.free();
				pin_val = v;
				v = {};
				has_pins = true;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'skin'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (!has_skel)
	{
		self.set_error(e.line, e.col, "skin() requires a skeleton value or scene skeleton name");
		return EVAL_ERROR~;
	}

	SceneSkeleton* skel_ptr = null;
	String skel_name = "";
	if (skel_val.kind == STRING)
	{
		SceneNamedSkeleton*? found = self.ev.scene.find_skeleton(skel_val.str);
		if (catch found)
		{
			self.set_errorf(e.line, e.col, "skin() unknown scene skeleton '%s'", skel_val.str);
			return EVAL_ERROR~;
		}
		skel_name = found.name;
		skel_ptr = &found.skeleton;
	}
	else
	{
		if (skel_val.skeleton == null || skel_val.skeleton.joints.len() == 0)
		{
			self.set_error(e.line, e.col, "skin() skeleton is empty");
			return EVAL_ERROR~;
		}
		if (skel_val.skeleton.name.len > 0 && @ok(self.ev.scene.find_skeleton(skel_val.skeleton.name)))
		{
			skel_name = skel_val.skeleton.name;
			skel_ptr = skel_val.skeleton;
		}
		else
		{
			// Auto-register anonymous / `_`-prefixed skeletons so preview and .glb export find them.
			String reg_name = self.alloc_unique_skeleton_name();
			SceneSkeleton cloned = skel_val.skeleton.clone(self.ev.allocator);
			self.ev.scene.set_skeleton(reg_name, cloned);
			SceneNamedSkeleton* stored = self.ev.scene.find_skeleton(reg_name)!!;
			skel_name = stored.name;
			skel_ptr = &stored.skeleton;

			if (skel_eid != NO_EXPR)
			{
				Expr se = *prog.expr(skel_eid);
				if (se.kind == IDENT)
				{
					if (try var_v = self.ev.vars.get_ref(se.name))
					{
						if (var_v.kind == SKELETON && var_v.skeleton != null)
						{
							var_v.skeleton.set_name(reg_name);
						}
					}
				}
			}
		}
	}

	List {mesh::SkinTagPin} pins;
	pins.tinit(has_pins && pin_val.elems != null ? pin_val.elems.len() : 0);
	if (has_pins && pin_val.elems != null)
	{
		foreach (i, &item : *pin_val.elems)
		{
			if ((item.kind != TUPLE && item.kind != LIST) || item.elems == null || item.elems.len() != 2)
			{
				self.set_errorf(e.line, e.col, "skin() pin entry %d must be a (tag_pattern, joint_name) tuple", i);
				return EVAL_ERROR~;
			}
			Value* tv = item.elems.get_ref(0);
			Value* jv = item.elems.get_ref(1);
			if (tv.kind != STRING || jv.kind != STRING)
			{
				self.set_errorf(e.line, e.col, "skin() pin entry %d elements must be strings", i);
				return EVAL_ERROR~;
			}
			sz? jidx = skel_ptr.find_joint(jv.str);
			if (catch jidx)
			{
				self.set_errorf(e.line, e.col, "skin() pin references unknown joint '%s'", jv.str);
				return EVAL_ERROR~;
			}
			pins.push({ .tag_pattern = tv.str, .joint_idx = jidx });
		}
	}
	opts.tag_pins = pins.array_view();

	if (catch err = mesh::op_skin_mesh(target.mesh, skel_ptr, skel_name, opts))
	{
		self.set_errorf(e.line, e.col, "skin() failed: %s", err);
		return EVAL_ERROR~;
	}

	Value out = *target;
	*target = {};
	return out;
}

fn Value? EvalCtx.eval_op_transfer_weights(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	Value src_val;
	defer src_val.free();
	bool has_src = false;
	sz src_line = e.line;
	sz src_col = e.col;
	double max_dist = 0.0;
	int smooth_iters = 0;

	String[*] pos_names = { "source", "max_dist", "smooth" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "transfer_weights")!;
		switch (key)
		{
			case "source":
			case "src":
				src_val.free();
				src_val = v;
				v = {};
				has_src = true;
				src_line = arg.line;
				src_col = arg.col;
			case "max_dist":
				max_dist = self.expect_num(&v, arg.line, arg.col, "transfer_weights max_dist")!;
			case "smooth":
				smooth_iters = self.expect_int(&v, arg.line, arg.col, "transfer_weights smooth")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'transfer_weights'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (!has_src)
	{
		self.set_error(e.line, e.col, "transfer_weights() requires a skinned source mesh or scene part name");
		return EVAL_ERROR~;
	}

	PolyMesh* src = self.resolve_mesh_or_part_name(&src_val, src_line, src_col, "transfer_weights")!;
	if (catch err = mesh::op_transfer_weights(target.mesh, src, max_dist, smooth_iters))
	{
		self.set_errorf(e.line, e.col, "transfer_weights() failed: %s", err);
		return EVAL_ERROR~;
	}

	Value out = *target;
	*target = {};
	return out;
}

// --- Skeletal retargeting, grounding & pin IK builtins ---

fn void? EvalCtx.extract_skeleton_arg(
	&self,
	Program* prog,
	Expr e,
	CallArg[] args,
	Value* piped,
	String fn_name,
	Value* out_skel,
	CallArg[]* out_rest)
{
	if (piped != null)
	{
		if (piped.kind != SKELETON || piped.skeleton == null)
		{
			self.set_errorf(e.line, e.col, "%s() piped target must be a skeleton", fn_name);
			return EVAL_ERROR~;
		}
		*out_skel = *piped;
		*piped = {};
		*out_rest = args;
		return;
	}

	if (args.len == 0 || args[0].name.len > 0)
	{
		self.set_errorf(e.line, e.col, "%s() requires a skeleton as piped input or first argument", fn_name);
		return EVAL_ERROR~;
	}
	Value skel_val = self.eval_expr(prog, args[0].value)!;
	if (skel_val.kind != SKELETON || skel_val.skeleton == null)
	{
		skel_val.free();
		self.set_errorf(args[0].line, args[0].col, "%s() first argument must be a skeleton", fn_name);
		return EVAL_ERROR~;
	}
	*out_skel = skel_val;
	*out_rest = args[1..];
}

fn String[] skel_joint_names_tcopy(SceneSkeleton* skel) @local
{
	sz n = skel.joints.len();
	String[] names = alloc::new_array(tmem, String, n);
	foreach (i, &j : skel.joints) names[i] = j.name;
	return names;
}

fn void strip_skeleton_clip(SceneSkeleton* skel, String clip_name) @local
{
	foreach (&j : skel.joints)
	{
		for (sz i = j.anims.len(); i > 0; i--)
		{
			sz idx = i - 1;
			if (j.anims[idx].effective_clip_name() != clip_name) continue;
			j.anims.get_ref(idx).free();
			j.anims.remove_at(idx);
		}
	}
}

fn void attach_retargeted_poses(
	SceneSkeleton* skel,
	Allocator allocator,
	String clip_name,
	float duration,
	bool loop,
	float[] times,
	rig::Pose[] poses,
	bool replace_clip) @local
{
	if (replace_clip) strip_skeleton_clip(skel, clip_name);
	sz jcount = skel.joints.len();
	if (jcount == 0 || times.len == 0 || poses.len != times.len) return;

	sz attached = 0;
	for (sz ji = 0; ji < jcount; ji++)
	{
		bool rot_moved = false;
		bool trans_moved = false;
		for (sz s = 0; s < times.len; s++)
		{
			Quaternionf q = poses[s].rotations[ji].normalize();
			float vlen = q.v.xyz.length();
			float ang = 2.0f * (float)math::atan2((double)vlen, (double)math::abs(q.v.w));
			if (ang > 1.0e-4f) rot_moved = true;
			if (poses[s].offsets[ji].length() > 1.0e-5f) trans_moved = true;
		}
		if (!rot_moved && !trans_moved) continue;

		mesh::AnimDef def;
		def.init(allocator, clip_name, duration, loop, RELATIVE);
		if (rot_moved)
		{
			mesh::AnimTrackDef rot_tr;
			rot_tr.init(allocator, NODE_ROTATION, LINEAR, LINEAR);
			float[4] prev = {};
			bool has_prev = false;
			for (sz s = 0; s < times.len; s++)
			{
				Quaternionf q = poses[s].rotations[ji].normalize();
				float[4] qa = { q.v.x, q.v.y, q.v.z, q.v.w };
				if (has_prev && (prev[0] * qa[0] + prev[1] * qa[1] + prev[2] * qa[2] + prev[3] * qa[3]) < 0.0f)
				{
					qa = { -qa[0], -qa[1], -qa[2], -qa[3] };
				}
				prev = qa;
				has_prev = true;
				rot_tr.add_key(times[s], qa);
			}
			def.add_track(rot_tr);
		}
		if (trans_moved)
		{
			mesh::AnimTrackDef pos_tr;
			pos_tr.init(allocator, NODE_TRANSLATION, LINEAR, LINEAR);
			for (sz s = 0; s < times.len; s++)
			{
				Vec3f off = poses[s].offsets[ji];
				pos_tr.add_key(times[s], { off.x, off.y, off.z, 0.0f });
			}
			def.add_track(pos_tr);
		}

		mesh::NodeAnimBinding binding;
		binding.init(allocator, def, clip_name, 0.0f, 1.0f, 0.0f);
		binding.has_loop_override = true;
		binding.loop_override = loop;
		skel.joints.get_ref(ji).anims.push(binding);
		attached++;
	}

	if (attached == 0)
	{
		mesh::AnimDef def;
		def.init(allocator, clip_name, duration, loop, RELATIVE);
		mesh::AnimTrackDef rot_tr;
		rot_tr.init(allocator, NODE_ROTATION, LINEAR, LINEAR);
		rot_tr.add_key(0.0f, { 0.0f, 0.0f, 0.0f, 1.0f });
		if (duration > 0.0f) rot_tr.add_key(duration, { 0.0f, 0.0f, 0.0f, 1.0f });
		def.add_track(rot_tr);
		mesh::NodeAnimBinding binding;
		binding.init(allocator, def, clip_name, 0.0f, 1.0f, 0.0f);
		binding.has_loop_override = true;
		binding.loop_override = loop;
		skel.joints.get_ref(0).anims.push(binding);
	}
}

struct SampledClipTrack @local
{
	sz joint_idx;
	mesh::AnimChannel ch;
	float track_dur;
	bool loop;
	float delay;
}

fn bool sample_skeleton_clip(
	SceneSkeleton* skel,
	Allocator allocator,
	String clip_name,
	int requested_samples,
	float[]* out_times,
	rig::Pose[]* out_poses,
	float* out_duration,
	bool* out_loop) @local => @pool()
{
	sz jcount = skel.joints.len();
	if (jcount == 0) return false;

	List {SampledClipTrack} tracks;
	tracks.tinit(jcount);
	List {float} gathered_times;
	gathered_times.tinit(64);

	float max_dur = 0.0f;
	bool any_loop = false;
	Vec3d zero_pos = { 0.0, 0.0, 0.0 };
	Vec4d ident_rot = kmath::quat_identity();
	Vec3d ident_scale = { 1.0, 1.0, 1.0 };

	for (sz ji = 0; ji < jcount; ji++)
	{
		SkeletonJoint* j = skel.joints.get_ref(ji);
		foreach (&b : j.anims)
		{
			if (b.effective_clip_name() != clip_name) continue;
			bool b_loop = b.effective_loop();
			mesh::AnimSpace b_space = b.effective_space();
			float src_dur = b.def.effective_duration();
			float track_dur = src_dur > 0.0f ? (src_dur / b.speed) : 0.0f;
			float end_t = b.delay + track_dur;
			if (b_loop) any_loop = true;

			foreach (&tr : b.def.tracks)
			{
				if (tr.kind != NODE_ROTATION && tr.kind != NODE_TRANSLATION) continue;
				if (tr.keys.len() == 0) continue;
				mesh::AnimChannel ch = mesh::materialize_track_channel(
					tr, "", src_dur, b_loop, b.phase, b.speed, b.delay,
					b_space, zero_pos, ident_rot, ident_scale, tmem);
				if (ch.keys.len() == 0) continue;
				if (track_dur <= 0.0f) end_t = math::max(end_t, ch.keys[^1].time);
				foreach (k : ch.keys) gathered_times.push(k.time);
				tracks.push({
					.joint_idx = ji,
					.ch = ch,
					.track_dur = track_dur,
					.loop = b_loop,
					.delay = b.delay,
				});
			}
			if (end_t > max_dur) max_dur = end_t;
		}
	}

	if (tracks.len() == 0) return false;
	if (max_dur <= 0.0f) max_dur = 1.0f;

	float[] times = {};
	if (requested_samples > 0)
	{
		sz n = (sz)math::max(requested_samples, 2);
		times = alloc::new_array(allocator, float, n);
		for (sz i = 0; i < n; i++) times[i] = max_dur * (float)i / (float)(n - 1);
	}
	else
	{
		float[] sorted = gathered_times.array_view();
		sort::quicksort(sorted);
		List {float} uniq;
		uniq.tinit(sorted.len);
		foreach (t : sorted)
		{
			if (uniq.len() == 0 || t - uniq[^1] > 1.0e-5f) uniq.push(t);
		}
		if (uniq.len() >= 32)
		{
			times = alloc::new_array(allocator, float, uniq.len());
			times[:uniq.len()] = uniq.array_view()[:uniq.len()];
		}
		else
		{
			sz n = 48;
			times = alloc::new_array(allocator, float, n);
			for (sz i = 0; i < n; i++) times[i] = max_dur * (float)i / (float)(n - 1);
		}
	}

	rig::Pose[] poses = alloc::new_array(allocator, rig::Pose, times.len);
	for (sz s = 0; s < times.len; s++)
	{
		poses[s] = rig::rest_pose(allocator, (usz)jcount);
		float t = times[s];
		foreach (&tt : tracks)
		{
			float st = t;
			if (tt.loop && tt.delay == 0.0f && tt.track_dur > 1.0e-5f && st > tt.track_dur)
			{
				st = st - math::floor(st / tt.track_dur) * tt.track_dur;
			}
			float[4] val = mesh::sample_keyframes(tt.ch.keys.array_view(), tt.ch.kind, tt.ch.interp, st);
			if (tt.ch.kind == NODE_ROTATION)
			{
				poses[s].rotations[tt.joint_idx] = ((Quaternionf){ .v = { val[0], val[1], val[2], val[3] } }).normalize();
			}
			else if (tt.ch.kind == NODE_TRANSLATION)
			{
				poses[s].offsets[tt.joint_idx] = { val[0], val[1], val[2] };
			}
		}
	}

	*out_times = times;
	*out_poses = poses;
	*out_duration = max_dur;
	*out_loop = any_loop;
	return true;
}

fn rig::GroundSpec? EvalCtx.parse_feet_arg(
	&self,
	Value* v,
	Allocator allocator,
	sz line,
	sz col,
	String fn_name)
{
	if ((v.kind != LIST && v.kind != TUPLE) || v.elems == null)
	{
		self.set_errorf(line, col, "%s() feet must be a list of (joint, down, up[, off_floor]) tuples", fn_name);
		return EVAL_ERROR~;
	}
	sz count = v.elems.len();
	if (count == 0) return {};

	rig::FootContact[] feet = alloc::new_array(allocator, rig::FootContact, count);
	defer catch
	{
		foreach (&f : feet) if (f.joint.len > 0) alloc::free(allocator, f.joint.ptr);
		alloc::free(allocator, feet);
	}

	for (sz i = 0; i < count; i++)
	{
		Value* item = v.elems.get_ref(i);
		if ((item.kind != TUPLE && item.kind != LIST) || item.elems == null || item.elems.len() < 3 || item.elems.len() > 4)
		{
			self.set_errorf(line, col, "%s() feet entry %d must be (joint, down, up) or (joint, down, up, off_floor)", fn_name, i);
			return EVAL_ERROR~;
		}
		Value* jv = item.elems.get_ref(0);
		if (jv.kind != STRING || jv.str.len == 0)
		{
			self.set_errorf(line, col, "%s() feet entry %d joint name must be a non-empty string", fn_name, i);
			return EVAL_ERROR~;
		}
		double down = self.expect_num(item.elems.get_ref(1), line, col, string::tformat("%s feet down", fn_name))!;
		double up = self.expect_num(item.elems.get_ref(2), line, col, string::tformat("%s feet up", fn_name))!;
		if (!math::is_finite(down) || !math::is_finite(up) || down < 0.0 || down > 1.0 || up < 0.0 || up > 1.0)
		{
			self.set_errorf(line, col, "%s() feet entry %d down/up phases must be in [0, 1]", fn_name, i);
			return EVAL_ERROR~;
		}
		bool off_floor = item.elems.len() == 4
			? self.expect_bool(item.elems.get_ref(3), line, col, string::tformat("%s feet off_floor", fn_name))!
			: false;
		feet[i] = {
			.joint = jv.str.copy(allocator),
			.down = (float)down,
			.up = (float)up,
			.off_floor = off_floor,
		};
	}
	return { .feet = feet };
}

fn rig::LevelMode? EvalCtx.parse_level_mode(&self, Value* v, sz line, sz col, String fn_name) => @pool()
{
	if (v.kind == BOOL) return v.flag ? rig::LevelMode.ROLL : rig::LevelMode.NONE;
	if (v.kind == STRING)
	{
		switch (v.str.to_lower_tcopy())
		{
			case "none":
			case "off":
			case "":
				return NONE;
			case "roll":
			case "side":
				return ROLL;
			case "upright":
			case "both":
				return UPRIGHT;
			default:
				self.set_errorf(line, col, "%s() level must be 'none', 'roll', 'upright', or a boolean", fn_name);
				return EVAL_ERROR~;
		}
	}
	self.set_errorf(line, col, "%s() level must be 'none', 'roll', 'upright', or a boolean", fn_name);
	return EVAL_ERROR~;
}

fn Value? EvalCtx.eval_retarget(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	Value skel_val;
	defer skel_val.free();
	CallArg[] rest;
	self.extract_skeleton_arg(prog, e, args, piped, "retarget", &skel_val, &rest)!;

	String raw_path = "";
	sz path_line = e.line;
	sz path_col = e.col;
	String single_clip = "";
	List {String} clip_list;
	clip_list.tinit(4);
	bool has_clips_list = false;
	String as_name = "";
	bool auto_ground = true;
	bool every_run = false;
	rig::GroundSpec feet_spec;
	defer feet_spec.free(mem);
	bool has_floor = false;
	float floor_y = 0.0f;
	bool keep_root_travel = false;
	bool clamp = false;
	bool has_loop = false;
	bool loop_val = true;
	bool close_loop = false;
	String aim_from = "";
	String aim_to = "";
	double speed = 1.0;
	bool optimize = false;
	bool has_remove_translation = false;
	bool remove_translation = false;
	bool has_remove_rotation = false;
	bool remove_rotation = false;
	bool has_remove_jitter = false;
	bool remove_jitter = false;
	double smooth_window = 0.0;
	bool has_level = false;
	rig::LevelMode level_mode = NONE;
	bool on_root = false;
	bool vertical = false;

	String[*] pos_names = { "path", "clip", "as", "ground" };
	sz pos = 0;

	foreach (arg : rest)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "retarget")!;
		switch (key)
		{
			case "path":
				if (v.kind != STRING || v.str.len == 0)
				{
					self.set_error(arg.line, arg.col, "retarget() path must be a non-empty .glb/.gltf path string");
					return EVAL_ERROR~;
				}
				raw_path = v.str.tcopy();
				path_line = arg.line;
				path_col = arg.col;
			case "clip":
				if (v.kind != STRING)
				{
					self.set_error(arg.line, arg.col, "retarget() clip must be a string");
					return EVAL_ERROR~;
				}
				single_clip = v.str.tcopy();
			case "clips":
				if ((v.kind != LIST && v.kind != TUPLE) || v.elems == null)
				{
					self.set_error(arg.line, arg.col, "retarget() clips must be a list of clip name strings");
					return EVAL_ERROR~;
				}
				clip_list.clear();
				foreach (i, &cv : *v.elems)
				{
					if (cv.kind != STRING || cv.str.len == 0)
					{
						self.set_errorf(arg.line, arg.col, "retarget() clips[%d] must be a non-empty string", i);
						return EVAL_ERROR~;
					}
					clip_list.push(cv.str.tcopy());
				}
				has_clips_list = clip_list.len() > 0;
			case "as":
				if (v.kind != STRING)
				{
					self.set_error(arg.line, arg.col, "retarget() as must be a string");
					return EVAL_ERROR~;
				}
				as_name = v.str.tcopy();
			case "ground":
				if (v.kind == BOOL)
				{
					auto_ground = v.flag;
				}
				else if (v.kind == STRING)
				{
					switch (v.str.to_lower_tcopy())
					{
						case "auto":
							auto_ground = true;
						case "every":
							auto_ground = true;
							every_run = true;
						case "none":
						case "off":
						case "":
							auto_ground = false;
						default:
							self.set_error(arg.line, arg.col, "retarget() ground must be 'auto', 'every', 'none', or a boolean");
							return EVAL_ERROR~;
					}
				}
				else
				{
					self.set_error(arg.line, arg.col, "retarget() ground must be 'auto', 'every', 'none', or a boolean");
					return EVAL_ERROR~;
				}
			case "feet":
				feet_spec.free(mem);
				feet_spec = self.parse_feet_arg(&v, mem, arg.line, arg.col, "retarget")!;
			case "floor":
				floor_y = (float)self.expect_num(&v, arg.line, arg.col, "retarget floor")!;
				has_floor = true;
			case "every_run":
				every_run = self.expect_bool(&v, arg.line, arg.col, "retarget every_run")!;
			case "keep_root_travel":
				keep_root_travel = self.expect_bool(&v, arg.line, arg.col, "retarget keep_root_travel")!;
			case "clamp":
				clamp = self.expect_bool(&v, arg.line, arg.col, "retarget clamp")!;
			case "loop":
				loop_val = self.expect_bool(&v, arg.line, arg.col, "retarget loop")!;
				has_loop = true;
			case "close_loop":
				close_loop = self.expect_bool(&v, arg.line, arg.col, "retarget close_loop")!;
			case "aim":
				if ((v.kind != TUPLE && v.kind != LIST) || v.elems == null || v.elems.len() != 2)
				{
					self.set_error(arg.line, arg.col, "retarget() aim must be a 2-tuple of joint names (from, to)");
					return EVAL_ERROR~;
				}
				Value* af = v.elems.get_ref(0);
				Value* at = v.elems.get_ref(1);
				if (af.kind != STRING || at.kind != STRING || af.str.len == 0 || at.str.len == 0)
				{
					self.set_error(arg.line, arg.col, "retarget() aim entries must be non-empty joint name strings");
					return EVAL_ERROR~;
				}
				aim_from = af.str.tcopy();
				aim_to = at.str.tcopy();
			case "speed":
				speed = self.expect_num(&v, arg.line, arg.col, "retarget speed")!;
				if (!math::is_finite(speed) || speed <= 0.0)
				{
					self.set_error(arg.line, arg.col, "retarget() speed must be finite and > 0");
					return EVAL_ERROR~;
				}
			case "optimize":
				optimize = self.expect_bool(&v, arg.line, arg.col, "retarget optimize")!;
			case "remove_translation":
				remove_translation = self.expect_bool(&v, arg.line, arg.col, "retarget remove_translation")!;
				has_remove_translation = true;
			case "remove_rotation":
				remove_rotation = self.expect_bool(&v, arg.line, arg.col, "retarget remove_rotation")!;
				has_remove_rotation = true;
			case "remove_jitter":
				remove_jitter = self.expect_bool(&v, arg.line, arg.col, "retarget remove_jitter")!;
				has_remove_jitter = true;
			case "smooth_window":
				smooth_window = self.expect_num(&v, arg.line, arg.col, "retarget smooth_window")!;
				if (!math::is_finite(smooth_window) || smooth_window < 0.0)
				{
					self.set_error(arg.line, arg.col, "retarget() smooth_window must be finite and >= 0");
					return EVAL_ERROR~;
				}
			case "level":
				level_mode = self.parse_level_mode(&v, arg.line, arg.col, "retarget")!;
				has_level = true;
			case "on_root":
				on_root = self.expect_bool(&v, arg.line, arg.col, "retarget on_root")!;
			case "vertical":
				vertical = self.expect_bool(&v, arg.line, arg.col, "retarget vertical")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'retarget'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (raw_path.len == 0)
	{
		self.set_error(e.line, e.col, "retarget() requires a source .glb/.gltf path");
		return EVAL_ERROR~;
	}
	if (single_clip.len > 0 && has_clips_list)
	{
		self.set_error(e.line, e.col, "retarget() cannot combine 'clip' and 'clips'");
		return EVAL_ERROR~;
	}
	if (has_floor)
	{
		feet_spec.floor = floor_y;
		feet_spec.floor_set = true;
	}

	String resolved = self.resolve_asset_read_path(raw_path, path_line, path_col, "retarget", "glTF animation file", require_exists: true)!;
	defer alloc::free(self.ev.allocator, resolved);

	gltf::GltfStream? opened = gltf::open(resolved, mem);
	if (catch err = opened)
	{
		self.set_errorf(path_line, path_col, "retarget() failed to open '%s': %s", raw_path, err);
		return EVAL_ERROR~;
	}
	gltf::GltfStream stream = opened;
	defer stream.close();

	sz avail = stream.gltf.animations.len();
	if (avail == 0)
	{
		self.set_errorf(path_line, path_col, "retarget() file '%s' contains no animations", raw_path);
		return EVAL_ERROR~;
	}

	List {int} picked;
	picked.tinit(avail);
	if (single_clip.len > 0)
	{
		int found = -1;
		for (sz i = 0; i < avail; i++)
		{
			if (stream.gltf.animations[i].name == single_clip)
			{
				found = (int)i;
				break;
			}
		}
		if (found < 0)
		{
			self.set_errorf(e.line, e.col, "retarget() clip '%s' not found in '%s'", single_clip, raw_path);
			return EVAL_ERROR~;
		}
		picked.push(found);
	}
	else if (has_clips_list)
	{
		foreach (wanted : clip_list)
		{
			int found = -1;
			for (sz i = 0; i < avail; i++)
			{
				if (stream.gltf.animations[i].name == wanted)
				{
					found = (int)i;
					break;
				}
			}
			if (found < 0)
			{
				self.set_errorf(e.line, e.col, "retarget() clip '%s' not found in '%s'", wanted, raw_path);
				return EVAL_ERROR~;
			}
			picked.push(found);
		}
	}
	else
	{
		for (sz i = 0; i < avail; i++)
		{
			if (stream.gltf.animations[i].name.trim().to_lower_tcopy() == "rest") continue;
			picked.push((int)i);
		}
		if (picked.len() == 0)
		{
			self.set_errorf(e.line, e.col, "retarget() found no non-Rest animations in '%s'", raw_path);
			return EVAL_ERROR~;
		}
	}

	if (as_name.len > 0 && picked.len() > 1)
	{
		self.set_error(e.line, e.col, "retarget() 'as' can only be used when retargeting a single clip");
		return EVAL_ERROR~;
	}

	SceneSkeleton* skel = skel_val.skeleton;
	rig::Skeleton rskel = skel.to_rig_skeleton(tmem);
	String[] tnames = skel_joint_names_tcopy(skel);
	rig::JointLimitSpec[] limits = skel.to_limit_specs(tmem);
	bool has_limits = skel.has_constrained_limits();

	foreach (anim_idx : picked)
	{
		rig::SourceClip? imported = rig::import_gltf_clip_stream(mem, &stream, {
			.index = anim_idx,
			.keep_root_travel = keep_root_travel,
		});
		if (catch err = imported)
		{
			self.set_errorf(e.line, e.col, "retarget() failed to import animation %d from '%s': %s", anim_idx, raw_path, err);
			return EVAL_ERROR~;
		}
		rig::SourceClip src = imported;
		defer src.free(mem);
		if (has_loop) src.loop = loop_val;
		// Scale source timeline before retargeting so smooth_window uses real playback seconds.
		if (speed != 1.0)
		{
			float inv = 1.0f / (float)speed;
			src.duration *= inv;
			foreach (&t : src.times) *t *= inv;
		}

		rig::OptimizeOptions opt_opts = {
			.remove_jitter = has_remove_jitter ? remove_jitter : (optimize || smooth_window > 0.0),
			.remove_translation = has_remove_translation ? remove_translation : (optimize && !keep_root_travel),
			.remove_rotation = has_remove_rotation ? remove_rotation : (optimize && src.loop),
			.level = has_level ? level_mode : ((optimize && src.loop) ? rig::LevelMode.ROLL : rig::LevelMode.NONE),
			.smooth_window = (float)smooth_window,
			.hold_contacts = true,
			.on_root = on_root,
			.vertical = vertical,
		};

		rig::RetargetResult? retargeted = rig::retarget_clip(mem, &src, &rskel, tnames, {
			.auto_ground = auto_ground,
			.ground_every_run = every_run,
			.ground = feet_spec,
			.limits = limits,
			.clamp_limits = clamp,
			.close_loop = close_loop,
			.aim_from = aim_from,
			.aim_to = aim_to,
			.optimize = opt_opts,
		});
		if (catch err = retargeted)
		{
			self.set_errorf(e.line, e.col, "retarget() failed for clip '%s': %s", src.name, err);
			return EVAL_ERROR~;
		}
		rig::RetargetResult rres = retargeted;
		defer rres.free(mem);

		if (clamp && has_limits)
		{
			foreach (&pose : rres.poses) rig::constrain_pose(&rskel, limits, pose);
		}
		if (!rres.usable)
		{
			self.res.warnings.push(string::format(
				self.ev.allocator,
				"retarget() clip '%s': low skeleton match (%d/%d target joints mapped)",
				rres.name, rres.matched_joints, skel.joints.len()
			));
		}

		String out_name = as_name.len > 0 ? as_name : rres.name;
		attach_retargeted_poses(skel, self.ev.allocator, out_name, rres.duration, rres.loop, rres.times, rres.poses, replace_clip: true);
	}

	Value out = skel_val;
	skel_val = {};
	return out;
}

fn Value? EvalCtx.eval_ground_clip(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	Value skel_val;
	defer skel_val.free();
	CallArg[] rest;
	self.extract_skeleton_arg(prog, e, args, piped, "ground_clip", &skel_val, &rest)!;

	String clip_name = "";
	rig::GroundSpec feet_spec;
	defer feet_spec.free(mem);
	bool has_feet = false;
	bool has_floor = false;
	float floor_y = 0.0f;
	bool every_run = false;
	int samples = 0;

	String[*] pos_names = { "clip", "feet", "floor" };
	sz pos = 0;

	foreach (arg : rest)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "ground_clip")!;
		switch (key)
		{
			case "clip":
				if (v.kind != STRING || v.str.len == 0)
				{
					self.set_error(arg.line, arg.col, "ground_clip() clip must be a non-empty string");
					return EVAL_ERROR~;
				}
				clip_name = v.str.tcopy();
			case "feet":
				feet_spec.free(mem);
				feet_spec = self.parse_feet_arg(&v, mem, arg.line, arg.col, "ground_clip")!;
				has_feet = feet_spec.solves();
			case "floor":
				floor_y = (float)self.expect_num(&v, arg.line, arg.col, "ground_clip floor")!;
				has_floor = true;
			case "every_run":
				every_run = self.expect_bool(&v, arg.line, arg.col, "ground_clip every_run")!;
			case "samples":
				samples = self.expect_int(&v, arg.line, arg.col, "ground_clip samples")!;
				if (samples < 0 || samples > 4096)
				{
					self.set_error(arg.line, arg.col, "ground_clip() samples must be in 0..4096");
					return EVAL_ERROR~;
				}
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'ground_clip'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (clip_name.len == 0)
	{
		self.set_error(e.line, e.col, "ground_clip() requires a clip name");
		return EVAL_ERROR~;
	}

	SceneSkeleton* skel = skel_val.skeleton;
	float[] times;
	rig::Pose[] poses;
	float duration = 0.0f;
	bool loop = false;
	if (!sample_skeleton_clip(skel, mem, clip_name, samples, &times, &poses, &duration, &loop))
	{
		self.set_errorf(e.line, e.col, "ground_clip() clip '%s' not found on skeleton", clip_name);
		return EVAL_ERROR~;
	}
	defer
	{
		if (times.len > 0) alloc::free(mem, times);
		foreach (&p : poses) p.free(mem);
		if (poses.len > 0) alloc::free(mem, poses);
	}

	rig::Skeleton rskel = skel.to_rig_skeleton(tmem);
	String[] tnames = skel_joint_names_tcopy(skel);

	if (!has_feet)
	{
		feet_spec.free(mem);
		feet_spec = rig::detect_foot_contacts(mem, &rskel, tnames, poses, loop, every_run);
	}
	if (has_floor)
	{
		feet_spec.floor = floor_y;
		feet_spec.floor_set = true;
	}

	if (feet_spec.solves())
	{
		rig::ground_poses(mem, &rskel, tnames, feet_spec, times, poses, duration, loop);
	}

	attach_retargeted_poses(skel, self.ev.allocator, clip_name, duration, loop, times, poses, replace_clip: true);

	Value out = skel_val;
	skel_val = {};
	return out;
}

fn Value? EvalCtx.eval_pin_joint(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	Value skel_val;
	defer skel_val.free();
	CallArg[] rest;
	self.extract_skeleton_arg(prog, e, args, piped, "pin_joint", &skel_val, &rest)!;

	String joint_name = "";
	bool has_at = false;
	Vec3d at_m = { 0.0, 0.0, 0.0 };
	String clip_name = "";
	double from_t = 0.0;
	double to_t = -1.0;
	double blend = 0.05;
	bool has_orient = false;
	Quaternionf orient_q = quaternion::IDENTITY;
	Vec3d travel_m = { 0.0, 0.0, 0.0 };
	String relative_to = "";
	bool clamp = true;
	int samples = 0;

	String[*] pos_names = { "joint", "at", "clip", "from", "to" };
	sz pos = 0;

	foreach (arg : rest)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "pin_joint")!;
		switch (key)
		{
			case "joint":
				if (v.kind != STRING || v.str.len == 0)
				{
					self.set_error(arg.line, arg.col, "pin_joint() joint must be a non-empty string");
					return EVAL_ERROR~;
				}
				joint_name = v.str.tcopy();
			case "at":
				at_m = self.expect_vec3(&v, arg.line, arg.col, "pin_joint at")!;
				has_at = true;
			case "clip":
				if (v.kind != STRING)
				{
					self.set_error(arg.line, arg.col, "pin_joint() clip must be a string");
					return EVAL_ERROR~;
				}
				clip_name = v.str.tcopy();
			case "from":
				from_t = self.expect_num(&v, arg.line, arg.col, "pin_joint from")!;
			case "to":
				to_t = self.expect_num(&v, arg.line, arg.col, "pin_joint to")!;
			case "blend":
				blend = math::max(0.0, self.expect_num(&v, arg.line, arg.col, "pin_joint blend")!);
			case "orient":
				if ((v.kind == TUPLE || v.kind == LIST) && v.elems != null && v.elems.len() == 4)
				{
					float qx = (float)self.expect_num(v.elems.get_ref(0), arg.line, arg.col, "pin_joint orient x")!;
					float qy = (float)self.expect_num(v.elems.get_ref(1), arg.line, arg.col, "pin_joint orient y")!;
					float qz = (float)self.expect_num(v.elems.get_ref(2), arg.line, arg.col, "pin_joint orient z")!;
					float qw = (float)self.expect_num(v.elems.get_ref(3), arg.line, arg.col, "pin_joint orient w")!;
					orient_q = ((Quaternionf){ .v = { qx, qy, qz, qw } }).normalize();
				}
				else
				{
					Vec3d deg = self.expect_vec3(&v, arg.line, arg.col, "pin_joint orient")!;
					Vec4f q = mesh::euler_deg_to_quat(kmath::vec3d_to_f(deg));
					orient_q = ((Quaternionf){ .v = { q.x, q.y, q.z, q.w } }).normalize();
				}
				has_orient = true;
			case "travel":
				travel_m = self.expect_vec3(&v, arg.line, arg.col, "pin_joint travel")!;
			case "relative_to":
				if (v.kind != STRING)
				{
					self.set_error(arg.line, arg.col, "pin_joint() relative_to must be a string");
					return EVAL_ERROR~;
				}
				relative_to = v.str.tcopy();
			case "clamp":
				clamp = self.expect_bool(&v, arg.line, arg.col, "pin_joint clamp")!;
			case "samples":
				samples = self.expect_int(&v, arg.line, arg.col, "pin_joint samples")!;
				if (samples < 0 || samples > 4096)
				{
					self.set_error(arg.line, arg.col, "pin_joint() samples must be in 0..4096");
					return EVAL_ERROR~;
				}
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'pin_joint'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (joint_name.len == 0)
	{
		self.set_error(e.line, e.col, "pin_joint() requires a joint name");
		return EVAL_ERROR~;
	}
	if (!has_at && !has_orient)
	{
		self.set_error(e.line, e.col, "pin_joint() requires 'at' and/or 'orient'");
		return EVAL_ERROR~;
	}

	SceneSkeleton* skel = skel_val.skeleton;
	if (!@ok(skel.find_joint(joint_name)))
	{
		self.set_errorf(e.line, e.col, "pin_joint() unknown joint '%s'", joint_name);
		return EVAL_ERROR~;
	}
	if (relative_to.len > 0 && !@ok(skel.find_joint(relative_to)))
	{
		self.set_errorf(e.line, e.col, "pin_joint() unknown relative_to joint '%s'", relative_to);
		return EVAL_ERROR~;
	}

	rig::Skeleton rskel = skel.to_rig_skeleton(tmem);
	String[] tnames = skel_joint_names_tcopy(skel);
	rig::JointLimitSpec[] limits = skel.to_limit_specs(tmem);
	float scale = rskel.height() > 1.0e-6f ? rskel.height() : 1.0f;

	rig::LimitClampCtx clamp_ctx = { .skeleton = &rskel, .limits = limits };
	rig::JointClamp clamp_fn = (clamp && skel.has_constrained_limits()) ? &rig::clamp_with_limits : null;

	rig::PinSpec pin = {
		.joint = joint_name,
		.position = has_at,
		.rotation = has_orient,
		.at = kmath::vec3d_to_f(at_m) / scale,
		.travel = kmath::vec3d_to_f(travel_m) / scale,
		.orient = orient_q,
		.from = (float)from_t,
		.to = (float)to_t,
		.blend = (float)blend,
		.relative_to = relative_to,
	};

	if (clip_name.len == 0)
	{
		rig::Pose pose = skel.to_rig_pose(mem);
		defer pose.free(mem);
		pin.from = 0.0f;
		pin.to = 1.0f;
		pin.blend = 0.0f;
		rig::pin_pose(mem, &rskel, tnames, (&pin)[:1], 0.0f, 1.0f, false, &pose, scale, clamp_fn, &clamp_ctx);
		for (sz ji = 0; ji < skel.joints.len(); ji++)
		{
			Quaternionf q = pose.rotations[ji].normalize();
			SkeletonJoint* j = skel.joints.get_ref(ji);
			j.pose_rotation = { q.v.x, q.v.y, q.v.z, q.v.w };
			j.pose_offset = pose.offsets[ji];
		}
		skel.has_pose = true;
	}
	else
	{
		float[] times;
		rig::Pose[] poses;
		float duration = 0.0f;
		bool loop = false;
		if (!sample_skeleton_clip(skel, mem, clip_name, samples, &times, &poses, &duration, &loop))
		{
			self.set_errorf(e.line, e.col, "pin_joint() clip '%s' not found on skeleton", clip_name);
			return EVAL_ERROR~;
		}
		defer
		{
			if (times.len > 0) alloc::free(mem, times);
			foreach (&p : poses) p.free(mem);
			if (poses.len > 0) alloc::free(mem, poses);
		}
		if (to_t < 0.0) pin.to = duration;
		for (sz s = 0; s < times.len; s++)
		{
			rig::pin_pose(mem, &rskel, tnames, (&pin)[:1], times[s], duration, loop, &poses[s], scale, clamp_fn, &clamp_ctx);
		}
		attach_retargeted_poses(skel, self.ev.allocator, clip_name, duration, loop, times, poses, replace_clip: true);
	}

	Value out = skel_val;
	skel_val = {};
	return out;
}

fn Value? EvalCtx.eval_optimize_clip(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	Value skel_val;
	defer skel_val.free();
	CallArg[] rest;
	self.extract_skeleton_arg(prog, e, args, piped, "optimize_clip", &skel_val, &rest)!;

	String clip_name = "";
	bool translation = true;
	bool rotation = true;
	bool jitter = true;
	double window = (double)rig::SMOOTH_DEFAULT_WINDOW;
	rig::LevelMode level_mode = NONE;
	bool on_root = false;
	bool vertical = false;
	bool linear_travel = false;
	bool hold_contacts = true;
	bool auto_ground = true;
	bool every_run = false;
	rig::GroundSpec feet_spec;
	defer feet_spec.free(mem);
	bool has_feet = false;
	bool has_floor = false;
	float floor_y = 0.0f;
	int samples = 0;

	String[*] pos_names = { "clip" };
	sz pos = 0;

	foreach (arg : rest)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "optimize_clip")!;
		switch (key)
		{
			case "clip":
				if (v.kind != STRING)
				{
					self.set_error(arg.line, arg.col, "optimize_clip() clip must be a string");
					return EVAL_ERROR~;
				}
				clip_name = v.str.tcopy();
			case "translation":
				translation = self.expect_bool(&v, arg.line, arg.col, "optimize_clip translation")!;
			case "rotation":
				rotation = self.expect_bool(&v, arg.line, arg.col, "optimize_clip rotation")!;
			case "jitter":
				jitter = self.expect_bool(&v, arg.line, arg.col, "optimize_clip jitter")!;
			case "window":
				window = self.expect_num(&v, arg.line, arg.col, "optimize_clip window")!;
				if (!math::is_finite(window) || window <= 0.0)
				{
					self.set_error(arg.line, arg.col, "optimize_clip() window must be finite and > 0");
					return EVAL_ERROR~;
				}
			case "level":
				level_mode = self.parse_level_mode(&v, arg.line, arg.col, "optimize_clip")!;
			case "on_root":
				on_root = self.expect_bool(&v, arg.line, arg.col, "optimize_clip on_root")!;
			case "vertical":
				vertical = self.expect_bool(&v, arg.line, arg.col, "optimize_clip vertical")!;
			case "linear_travel":
				linear_travel = self.expect_bool(&v, arg.line, arg.col, "optimize_clip linear_travel")!;
			case "hold_contacts":
				hold_contacts = self.expect_bool(&v, arg.line, arg.col, "optimize_clip hold_contacts")!;
			case "ground":
				if (v.kind == BOOL)
				{
					auto_ground = v.flag;
				}
				else if (v.kind == STRING)
				{
					switch (v.str.to_lower_tcopy())
					{
						case "auto":
							auto_ground = true;
						case "every":
							auto_ground = true;
							every_run = true;
						case "none":
						case "off":
						case "":
							auto_ground = false;
						default:
							self.set_error(arg.line, arg.col, "optimize_clip() ground must be 'auto', 'every', 'none', or a boolean");
							return EVAL_ERROR~;
					}
				}
				else
				{
					self.set_error(arg.line, arg.col, "optimize_clip() ground must be 'auto', 'every', 'none', or a boolean");
					return EVAL_ERROR~;
				}
			case "feet":
				feet_spec.free(mem);
				feet_spec = self.parse_feet_arg(&v, mem, arg.line, arg.col, "optimize_clip")!;
				has_feet = feet_spec.solves();
			case "floor":
				floor_y = (float)self.expect_num(&v, arg.line, arg.col, "optimize_clip floor")!;
				has_floor = true;
			case "every_run":
				every_run = self.expect_bool(&v, arg.line, arg.col, "optimize_clip every_run")!;
			case "samples":
				samples = self.expect_int(&v, arg.line, arg.col, "optimize_clip samples")!;
				if (samples < 0 || samples > 4096)
				{
					self.set_error(arg.line, arg.col, "optimize_clip() samples must be in 0..4096");
					return EVAL_ERROR~;
				}
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'optimize_clip'", arg.name);
				return EVAL_ERROR~;
		}
	}

	SceneSkeleton* skel = skel_val.skeleton;
	List {String} clip_names;
	clip_names.tinit(4);
	if (clip_name.len > 0)
	{
		clip_names.push(clip_name);
	}
	else
	{
		foreach (&j : skel.joints)
		{
			foreach (&b : j.anims)
			{
				String cn = b.effective_clip_name();
				if (cn.len == 0) continue;
				bool seen = false;
				foreach (existing : clip_names.array_view())
				{
					if (existing == cn) { seen = true; break; }
				}
				if (!seen) clip_names.push(cn.tcopy());
			}
		}
		if (clip_names.len() == 0)
		{
			self.set_error(e.line, e.col, "optimize_clip() found no clips on skeleton");
			return EVAL_ERROR~;
		}
	}

	rig::Skeleton rskel = skel.to_rig_skeleton(tmem);
	String[] tnames = skel_joint_names_tcopy(skel);
	rig::OptimizeOptions opt_opts = {
		.remove_translation = translation,
		.remove_rotation = rotation,
		.remove_jitter = jitter,
		.on_root = on_root,
		.vertical = vertical,
		.linear_travel = linear_travel,
		.smooth_window = (float)window,
		.hold_contacts = hold_contacts,
		.level = level_mode,
	};

	foreach (cname : clip_names)
	{
		float[] times;
		rig::Pose[] poses;
		float duration = 0.0f;
		bool loop = false;
		if (!sample_skeleton_clip(skel, mem, cname, samples, &times, &poses, &duration, &loop))
		{
			self.set_errorf(e.line, e.col, "optimize_clip() clip '%s' not found on skeleton", cname);
			return EVAL_ERROR~;
		}
		defer
		{
			if (times.len > 0) alloc::free(mem, times);
			foreach (&p : poses) p.free(mem);
			if (poses.len > 0) alloc::free(mem, poses);
		}

		rig::GroundSpec detected;
		defer detected.free(mem);
		rig::GroundSpec eff_feet;
		if (has_feet)
		{
			eff_feet = feet_spec;
		}
		else if (auto_ground)
		{
			detected = rig::detect_foot_contacts(mem, &rskel, tnames, poses, loop, every_run);
			eff_feet = detected;
		}
		if (has_floor)
		{
			eff_feet.floor = floor_y;
			eff_feet.floor_set = true;
		}

		rig::optimize_poses(mem, &rskel, tnames, times, poses, duration, loop, opt_opts, eff_feet);

		if (level_mode != NONE && eff_feet.solves())
		{
			rig::ground_poses(mem, &rskel, tnames, eff_feet, times, poses, duration, loop);
		}

		attach_retargeted_poses(skel, self.ev.allocator, cname, duration, loop, times, poses, replace_clip: true);
	}

	Value out = skel_val;
	skel_val = {};
	return out;
}
