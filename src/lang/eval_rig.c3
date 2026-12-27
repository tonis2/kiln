<*
 Declarative rigging DSL builtins for `.kiln`.

 Implements `skeleton(...)`, `humanoid_skeleton(...)`, `joint_limits(...)`, `pose(...)`,
 `| skin(...)`, and `| transfer_weights(...)`.
*>
module kiln::lang;

import kiln::kmath;
import kiln::mesh;
import rig;
import std::collections::list;
import std::math;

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
	bool mirror_x = false;
	bool auto_limits = false;

	String[*] pos_names = { "joints", "mirror_x", "limits" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "skeleton")!;
		switch (key)
		{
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

	if (!has_joints || joints_val.elems == null || joints_val.elems.len() == 0)
	{
		self.set_error(e.line, e.col, "skeleton() requires a non-empty list of joint tuples");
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
