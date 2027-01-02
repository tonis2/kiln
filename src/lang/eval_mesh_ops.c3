<*
 Mesh transform, topology, selector, deformer, UV/atlas, and CSG boolean operators for `.kiln`.
*>
module kiln::lang;

import std::collections::list;
import std::collections::map;
import std::io::file;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;
import kiln::tex;

// --- Mesh pipe / direct operators ---

fn Value? EvalCtx.extract_mesh_target(&self, Program* prog, Expr e, CallArg[] args, Value* piped, CallArg[]* rest_out)
{
	if (piped != null)
	{
		if (piped.kind != MESH)
		{
			self.set_errorf(e.line, e.col, "'%s' requires a mesh target", e.call.callee);
			return EVAL_ERROR~;
		}
		*rest_out = args;
		Value moved = *piped;
		*piped = {};
		return moved;
	}
	if (args.len == 0 || args[0].name.len > 0)
	{
		if ((e.call.callee == "tag" || e.call.callee == "region") && args.len > 0 && args[0].name.len > 0)
		{
			self.set_errorf(
				e.line, e.col,
				"'%s' requires a mesh as piped input or first argument (to select faces by tag, did you mean by_tag(\"name\")?)",
				e.call.callee
			);
			return EVAL_ERROR~;
		}
		self.set_errorf(e.line, e.col, "'%s' requires a mesh as piped input or first argument", e.call.callee);
		return EVAL_ERROR~;
	}
	Value target = self.eval_expr(prog, args[0].value)!;
	if (target.kind != MESH)
	{
		if ((e.call.callee == "tag" || e.call.callee == "region") && target.kind == STRING)
		{
			@pool()
			{
				DString hint;
				hint.tinit(64);
				if (target.str.len > 0)
				{
					mesh::append_json_escaped_string(&hint, target.str);
				}
				else
				{
					hint.append_string(`"name"`);
				}
				target.free();
				self.set_errorf(
					args[0].line, args[0].col,
					"'%s' first argument must be a mesh (to select faces by tag, did you mean by_tag(%s)?)",
					e.call.callee, hint.str_view()
				);
			};
			return EVAL_ERROR~;
		}
		target.free();
		self.set_errorf(args[0].line, args[0].col, "'%s' first argument must be a mesh", e.call.callee);
		return EVAL_ERROR~;
	}
	*rest_out = args[1..];
	return target;
}

fn bool is_sdf_overloaded_op(String name) @local
{
	switch (name)
	{
		case "move":
		case "rot":
		case "rx":
		case "ry":
		case "rz":
		case "xform":
		case "scale":
		case "mirror":
		case "sym":
		case "shell":
		case "displace":
		case "add":
		case "union":
		case "cut":
		case "subtract":
		case "diff":
		case "intersect":
		case "common":
			return true;
		default:
			return false;
	}
}

fn bool is_group_overloaded_op(String name) @local
{
	switch (name)
	{
		case "move":
		case "rot":
		case "rx":
		case "ry":
		case "rz":
		case "xform":
		case "scale":
		case "ground":
		case "against":
		case "array":
		case "pattern_linear":
		case "radial":
		case "pattern_radial":
		case "mat":
		case "tag":
		case "region":
		case "add_tag":
		case "remove_tag":
		case "uv_project":
		case "uv_transform":
		case "uv_jitter":
		case "trim":
		case "collider":
		case "paint_vcolor":
		case "tint":
		case "vcolor_jitter":
		case "vcolor_ao":
		case "vcolor_grad":
			return true;
		default:
			return false;
	}
}

fn bool is_scene_node_overloaded_op(String name) @local
{
	switch (name)
	{
		case "move":
		case "rot":
		case "rx":
		case "ry":
		case "rz":
		case "xform":
		case "scale":
			return true;
		default:
			return false;
	}
}

fn bool is_skeleton_overloaded_op(String name) @local
{
	switch (name)
	{
		case "move":
		case "rot":
		case "rx":
		case "ry":
		case "rz":
		case "scale":
		case "xform":
			return true;
		default:
			return false;
	}
}

fn bool is_instances_overloaded_op(String name) @local
{
	switch (name)
	{
		case "move":
		case "rot":
		case "rx":
		case "ry":
		case "rz":
		case "xform":
		case "scale":
		case "ground":
			return true;
		default:
			return false;
	}
}

enum TagOpMode : char @private
{
	SET,
	ADD,
	REMOVE,
}

fn Mat4d mat4d_transpose_3x3(Mat4d m) @local @inline
{
	return { .m = {
		m.m[0], m.m[4], m.m[8],  0.0,
		m.m[1], m.m[5], m.m[9],  0.0,
		m.m[2], m.m[6], m.m[10], 0.0,
		0.0,    0.0,    0.0,     1.0,
	}};
}

fn Vec4d quat_conj(Vec4d q) @local @inline => { -q.x, -q.y, -q.z, q.w };

fn Mat4d build_xform_mat4d(Vec3d pos, Vec3d rot, Vec3d scale, bool inverse) @private
{
	Mat4d rot_m = kmath::mat4d_rotate_euler_deg(rot);
	if (inverse)
	{
		return kmath::mat4d_scale({ 1.0 / scale.x, 1.0 / scale.y, 1.0 / scale.z })
			.mul(mat4d_transpose_3x3(rot_m))
			.mul(kmath::mat4d_translate(-pos));
	}
	return kmath::mat4d_translate(pos).mul(rot_m).mul(kmath::mat4d_scale(scale));
}

fn double? EvalCtx.parse_single_rot_arg(&self, Program* prog, CallArg[] args, sz line, sz col, String name)
{
	if (args.len != 1)
	{
		self.set_errorf(line, col, "%s() requires exactly 1 angle argument in degrees", name);
		return EVAL_ERROR~;
	}
	if (args[0].name.len > 0 && args[0].name != "deg" && args[0].name != "angle")
	{
		self.set_errorf(args[0].line, args[0].col, "Unknown keyword argument '%s' for '%s'", args[0].name, name);
		return EVAL_ERROR~;
	}
	Value v = self.eval_expr(prog, args[0].value)!;
	defer v.free();
	return self.expect_num(&v, args[0].line, args[0].col, name);
}

fn void? EvalCtx.parse_xform_args(
	&self,
	Program* prog,
	CallArg[] args,
	sz line,
	sz col,
	Vec3d* pos,
	Vec3d* rot,
	Vec3d* scale,
	bool* inverse)
{
	*pos = { 0, 0, 0 };
	*rot = { 0, 0, 0 };
	*scale = { 1, 1, 1 };
	*inverse = false;
	String[*] pos_names = { "frame", "inverse" };
	sz p = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &p, pos_names[..], "xform")!;
		switch (key)
		{
			case "frame":
				self.read_frame_record(&v, arg.line, arg.col, pos, rot, scale)!;
			case "pos": case "move":
				*pos = self.expect_vec3(&v, arg.line, arg.col, "xform pos")!;
			case "rot":
				*rot = self.expect_vec3(&v, arg.line, arg.col, "xform rot")!;
			case "scale":
				if (v.kind == NUMBER)
				{
					double s = self.expect_num(&v, arg.line, arg.col, "xform scale")!;
					*scale = { s, s, s };
				}
				else
				{
					*scale = self.expect_vec3(&v, arg.line, arg.col, "xform scale")!;
				}
			case "inverse":
				*inverse = self.expect_bool(&v, arg.line, arg.col, "xform inverse")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'xform'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (!kmath::is_finite_vec3d(*pos) || !kmath::is_finite_vec3d(*rot) || !kmath::is_finite_vec3d(*scale)
		|| math::abs(scale.x) <= 1e-12 || math::abs(scale.y) <= 1e-12 || math::abs(scale.z) <= 1e-12)
	{
		self.set_error(line, col, "xform() requires finite pos/rot and non-zero finite scale");
		return EVAL_ERROR~;
	}
}

fn Value? EvalCtx.extract_mesh_sdf_or_group_target(
	&self,
	Program* prog,
	Expr e,
	CallArg[] args,
	Value* piped,
	bool allow_sdf,
	bool allow_group,
	CallArg[]* rest_out,
	bool allow_instances = false,
	bool allow_scene_nodes = false,
	bool allow_skeleton = false
)
{
	if (piped != null)
	{
		bool is_node = piped.kind == LIGHT || piped.kind == CAMERA || piped.kind == SOCKET;
		bool ok = piped.kind == MESH
			|| (allow_sdf && piped.kind == SDF)
			|| (allow_group && piped.kind == GROUP)
			|| (allow_instances && piped.kind == INSTANCES)
			|| (allow_scene_nodes && is_node)
			|| (allow_skeleton && piped.kind == SKELETON);
		if (!ok)
		{
			self.set_errorf(e.line, e.col, "'%s' cannot be applied to this target type", e.call.callee);
			return EVAL_ERROR~;
		}
		*rest_out = args;
		Value moved = *piped;
		*piped = {};
		return moved;
	}
	if (args.len == 0 || args[0].name.len > 0)
	{
		if ((e.call.callee == "tag" || e.call.callee == "region") && args.len > 0 && args[0].name.len > 0)
		{
			self.set_errorf(
				e.line, e.col,
				"'%s' requires a mesh as piped input or first argument (to select faces by tag, did you mean by_tag(\"name\")?)",
				e.call.callee
			);
			return EVAL_ERROR~;
		}
		self.set_errorf(e.line, e.col, "'%s' requires a target as piped input or first argument", e.call.callee);
		return EVAL_ERROR~;
	}
	Value target = self.eval_expr(prog, args[0].value)!;
	bool is_node = target.kind == LIGHT || target.kind == CAMERA || target.kind == SOCKET;
	bool ok = target.kind == MESH
		|| (allow_sdf && target.kind == SDF)
		|| (allow_group && target.kind == GROUP)
		|| (allow_instances && target.kind == INSTANCES)
		|| (allow_scene_nodes && is_node)
		|| (allow_skeleton && target.kind == SKELETON);
	if (!ok)
	{
		if ((e.call.callee == "tag" || e.call.callee == "region") && target.kind == STRING)
		{
			@pool()
			{
				DString hint;
				hint.tinit(64);
				if (target.str.len > 0)
				{
					mesh::append_json_escaped_string(&hint, target.str);
				}
				else
				{
					hint.append_string(`"name"`);
				}
				target.free();
				self.set_errorf(
					args[0].line, args[0].col,
					"'%s' first argument must be a mesh (to select faces by tag, did you mean by_tag(%s)?)",
					e.call.callee, hint.str_view()
				);
			};
			return EVAL_ERROR~;
		}
		target.free();
		if (e.call.callee == "tag" || e.call.callee == "region")
		{
			self.set_errorf(args[0].line, args[0].col, "'%s' first argument must be a mesh", e.call.callee);
		}
		else
		{
			self.set_errorf(args[0].line, args[0].col, "'%s' first argument has unsupported target type", e.call.callee);
		}
		return EVAL_ERROR~;
	}
	*rest_out = args[1..];
	return target;
}

fn double? EvalCtx.parse_ground_y_arg(&self, Program* prog, Expr e, CallArg[] rest)
{
	if (rest.len > 1)
	{
		self.set_error(e.line, e.col, "ground() accepts at most 1 argument (y=0)");
		return EVAL_ERROR~;
	}
	if (rest.len == 0) return 0.0;
	if (rest[0].name.len > 0 && rest[0].name != "y")
	{
		self.set_errorf(rest[0].line, rest[0].col, "Unknown keyword argument '%s' for 'ground'", rest[0].name);
		return EVAL_ERROR~;
	}
	Value v = self.eval_expr(prog, rest[0].value)!;
	defer v.free();
	return self.expect_num(&v, rest[0].line, rest[0].col, "ground y");
}

fn Value? EvalCtx.eval_group_overloaded_op(&self, Program* prog, Expr e, Value* target, CallArg[] rest, String target_hint = "")
{
	switch (e.call.callee)
	{
		case "move":
			Vec3d d = self.parse_vec3_args(prog, rest, e.line, e.col, "move", 0.0)!;
			target.group.move(d.x, d.y, d.z);
			Value out = *target;
			*target = {};
			return out;

		case "rot":
			Vec3d r = self.parse_vec3_args(prog, rest, e.line, e.col, "rot", 0.0)!;
			target.group.rot(r.x, r.y, r.z);
			Value out = *target;
			*target = {};
			return out;

		case "rx":
		case "ry":
		case "rz":
			double ang = self.parse_single_rot_arg(prog, rest, e.line, e.col, e.call.callee)!;
			if (e.call.callee == "rx") { target.group.rot(ang, 0.0, 0.0); }
			else if (e.call.callee == "ry") { target.group.rot(0.0, ang, 0.0); }
			else { target.group.rot(0.0, 0.0, ang); }
			Value out = *target;
			*target = {};
			return out;

		case "xform":
			Vec3d pos;
			Vec3d rot;
			Vec3d scale;
			bool inverse;
			self.parse_xform_args(prog, rest, e.line, e.col, &pos, &rot, &scale, &inverse)!;
			if (inverse)
			{
				target.group.move(-pos.x, -pos.y, -pos.z);
				Vec4d q_inv = quat_conj(kmath::quat_from_euler_deg(rot));
				target.group.translation = kmath::quat_rotate_vec3d(q_inv, target.group.translation);
				target.group.rotation = kmath::quat_norm(kmath::quat_mul(q_inv, target.group.rotation));
				if (catch target.group.apply_scale(1.0 / scale.x, 1.0 / scale.y, 1.0 / scale.z))
				{
					self.set_error(e.line, e.col, "xform() inverse scale factors must be finite and non-zero");
					return EVAL_ERROR~;
				}
			}
			else
			{
				if (catch target.group.apply_scale(scale.x, scale.y, scale.z))
				{
					self.set_error(e.line, e.col, "xform() scale factors must be finite and non-zero");
					return EVAL_ERROR~;
				}
				target.group.rot(rot.x, rot.y, rot.z);
				target.group.move(pos.x, pos.y, pos.z);
			}
			Value out = *target;
			*target = {};
			return out;

		case "scale":
			Vec3d s = self.parse_scale_args(prog, rest, e.line, e.col)!;
			if (catch target.group.apply_scale(s.x, s.y, s.z))
			{
				self.set_error(e.line, e.col, "scale() factors must be finite and non-zero");
				return EVAL_ERROR~;
			}
			Value out = *target;
			*target = {};
			return out;

		case "ground":
			double y = self.parse_ground_y_arg(prog, e, rest)!;
			Aabb3d box = target.group.aabb(kmath::mat4d_identity(), &self.ev.scene);
			if (box.valid) target.group.move(0.0, y - box.min.y, 0.0);
			Value out = *target;
			*target = {};
			return out;

		case "against":
			return self.eval_op_against(prog, e, target, rest);

		case "array":
		case "pattern_linear":
			return self.eval_op_array(prog, e, target, rest, target_hint);

		case "radial":
		case "pattern_radial":
			return self.eval_op_radial(prog, e, target, rest, target_hint);

		case "mat":
			return self.eval_group_mat(prog, e, target, rest);

		case "tag":
		case "region":
			return self.eval_group_tag_mode(prog, e, target, rest, SET);

		case "add_tag":
			return self.eval_group_tag_mode(prog, e, target, rest, ADD);

		case "remove_tag":
			return self.eval_group_tag_mode(prog, e, target, rest, REMOVE);

		case "uv_project":
			return self.eval_op_uv_project(prog, e, target, rest);

		case "uv_transform":
			return self.eval_op_uv_transform(prog, e, target, rest);

		case "uv_jitter":
			return self.eval_op_uv_jitter(prog, e, target, rest);

		case "trim":
			return self.eval_op_trim(prog, e, target, rest);

		case "collider":
			return self.eval_op_collider(prog, e, target, rest);

		case "paint_vcolor":
			return self.eval_op_paint_vcolor(prog, e, target, rest);

		case "tint":
			return self.eval_op_tint(prog, e, target, rest);

		case "vcolor_jitter":
			return self.eval_op_vcolor_jitter(prog, e, target, rest);

		case "vcolor_ao":
			return self.eval_op_vcolor_ao(prog, e, target, rest);

		case "vcolor_grad":
			return self.eval_op_vcolor_grad(prog, e, target, rest);

		default:
			self.set_errorf(e.line, e.col, "'%s' does not support groups", e.call.callee);
			return EVAL_ERROR~;
	}
}

fn Value? EvalCtx.eval_skeleton_overloaded_op(&self, Program* prog, Expr e, Value* target, CallArg[] rest)
{
	switch (e.call.callee)
	{
		case "move":
			Vec3d d = self.parse_vec3_args(prog, rest, e.line, e.col, "move", 0.0)!;
			target.skeleton.move(d);
		case "rot":
			Vec3d r = self.parse_vec3_args(prog, rest, e.line, e.col, "rot", 0.0)!;
			target.skeleton.transform(kmath::mat4d_rotate_euler_deg(r));
		case "rx":
		case "ry":
		case "rz":
			double ang = self.parse_single_rot_arg(prog, rest, e.line, e.col, e.call.callee)!;
			Vec3d r = e.call.callee == "rx" ? (Vec3d){ ang, 0.0, 0.0 }
				: (e.call.callee == "ry" ? (Vec3d){ 0.0, ang, 0.0 } : (Vec3d){ 0.0, 0.0, ang });
			target.skeleton.transform(kmath::mat4d_rotate_euler_deg(r));
		case "scale":
			Vec3d s = self.parse_scale_args(prog, rest, e.line, e.col)!;
			if (!math::is_finite(s.x) || !math::is_finite(s.y) || !math::is_finite(s.z)
				|| s.x == 0.0 || s.y == 0.0 || s.z == 0.0)
			{
				self.set_error(e.line, e.col, "scale() factors must be finite and non-zero");
				return EVAL_ERROR~;
			}
			target.skeleton.transform(kmath::mat4d_scale(s));
		case "xform":
			Vec3d pos;
			Vec3d rot;
			Vec3d scale;
			bool inverse;
			self.parse_xform_args(prog, rest, e.line, e.col, &pos, &rot, &scale, &inverse)!;
			target.skeleton.transform(build_xform_mat4d(pos, rot, scale, inverse));
		default:
			self.set_errorf(e.line, e.col, "'%s' does not support skeletons", e.call.callee);
			return EVAL_ERROR~;
	}
	Value out = *target;
	*target = {};
	return out;
}

fn Value? EvalCtx.eval_scene_node_overloaded_op(&self, Program* prog, Expr e, Value* target, CallArg[] rest)
{
	switch (e.call.callee)
	{
		case "move":
			Vec3d d = self.parse_vec3_args(prog, rest, e.line, e.col, "move", 0.0)!;
			switch (target.kind)
			{
				case LIGHT:  target.light.translation += d;
				case CAMERA: target.camera.translation += d;
				case SOCKET: target.socket.translation += d;
				default:     unreachable();
			}
			Value out = *target;
			*target = {};
			return out;

		case "rot":
			Vec3d r = self.parse_vec3_args(prog, rest, e.line, e.col, "rot", 0.0)!;
			// Rotate translation around the parent origin to match `SceneGroup.rot`.
			Vec4d q = kmath::quat_from_euler_deg(r);
			switch (target.kind)
			{
				case LIGHT:
					target.light.translation = kmath::quat_rotate_vec3d(q, target.light.translation);
					target.light.rotation = kmath::quat_norm(kmath::quat_mul(q, target.light.rotation));
				case CAMERA:
					target.camera.translation = kmath::quat_rotate_vec3d(q, target.camera.translation);
					target.camera.rotation = kmath::quat_norm(kmath::quat_mul(q, target.camera.rotation));
				case SOCKET:
					target.socket.translation = kmath::quat_rotate_vec3d(q, target.socket.translation);
					target.socket.rotation = kmath::quat_norm(kmath::quat_mul(q, target.socket.rotation));
				default:
					unreachable();
			}
			Value out = *target;
			*target = {};
			return out;

		case "rx":
		case "ry":
		case "rz":
			double ang = self.parse_single_rot_arg(prog, rest, e.line, e.col, e.call.callee)!;
			Vec3d r = e.call.callee == "rx" ? (Vec3d){ ang, 0.0, 0.0 }
				: (e.call.callee == "ry" ? (Vec3d){ 0.0, ang, 0.0 } : (Vec3d){ 0.0, 0.0, ang });
			Vec4d q = kmath::quat_from_euler_deg(r);
			switch (target.kind)
			{
				case LIGHT:
					target.light.translation = kmath::quat_rotate_vec3d(q, target.light.translation);
					target.light.rotation = kmath::quat_norm(kmath::quat_mul(q, target.light.rotation));
				case CAMERA:
					target.camera.translation = kmath::quat_rotate_vec3d(q, target.camera.translation);
					target.camera.rotation = kmath::quat_norm(kmath::quat_mul(q, target.camera.rotation));
				case SOCKET:
					target.socket.translation = kmath::quat_rotate_vec3d(q, target.socket.translation);
					target.socket.rotation = kmath::quat_norm(kmath::quat_mul(q, target.socket.rotation));
				default:
					unreachable();
			}
			Value out = *target;
			*target = {};
			return out;

		case "xform":
			Vec3d pos;
			Vec3d rot;
			Vec3d scale;
			bool inverse;
			self.parse_xform_args(prog, rest, e.line, e.col, &pos, &rot, &scale, &inverse)!;
			if (target.kind != SOCKET && (scale.x != 1.0 || scale.y != 1.0 || scale.z != 1.0))
			{
				self.set_error(e.line, e.col, "xform() non-unit scale is only supported on sockets (not lights or cameras)");
				return EVAL_ERROR~;
			}
			Vec4d q = kmath::quat_from_euler_deg(rot);
			if (inverse)
			{
				Vec4d q_inv = quat_conj(q);
				switch (target.kind)
				{
					case LIGHT:
						Vec3d shifted = target.light.translation - pos;
						target.light.translation = kmath::quat_rotate_vec3d(q_inv, shifted);
						target.light.rotation = kmath::quat_norm(kmath::quat_mul(q_inv, target.light.rotation));
					case CAMERA:
						Vec3d shifted = target.camera.translation - pos;
						target.camera.translation = kmath::quat_rotate_vec3d(q_inv, shifted);
						target.camera.rotation = kmath::quat_norm(kmath::quat_mul(q_inv, target.camera.rotation));
					case SOCKET:
						Vec3d shifted = target.socket.translation - pos;
						Vec3d unrot = kmath::quat_rotate_vec3d(q_inv, shifted);
						target.socket.translation = { unrot.x / scale.x, unrot.y / scale.y, unrot.z / scale.z };
						target.socket.rotation = kmath::quat_norm(kmath::quat_mul(q_inv, target.socket.rotation));
						target.socket.scale = { target.socket.scale.x / scale.x, target.socket.scale.y / scale.y, target.socket.scale.z / scale.z };
					default:
						unreachable();
				}
			}
			else
			{
				switch (target.kind)
				{
					case LIGHT:
						target.light.translation = kmath::quat_rotate_vec3d(q, target.light.translation) + pos;
						target.light.rotation = kmath::quat_norm(kmath::quat_mul(q, target.light.rotation));
					case CAMERA:
						target.camera.translation = kmath::quat_rotate_vec3d(q, target.camera.translation) + pos;
						target.camera.rotation = kmath::quat_norm(kmath::quat_mul(q, target.camera.rotation));
					case SOCKET:
						Vec3d scaled = { target.socket.translation.x * scale.x, target.socket.translation.y * scale.y, target.socket.translation.z * scale.z };
						target.socket.translation = kmath::quat_rotate_vec3d(q, scaled) + pos;
						target.socket.rotation = kmath::quat_norm(kmath::quat_mul(q, target.socket.rotation));
						target.socket.scale = { target.socket.scale.x * scale.x, target.socket.scale.y * scale.y, target.socket.scale.z * scale.z };
					default:
						unreachable();
				}
			}
			Value out = *target;
			*target = {};
			return out;

		case "scale":
			if (target.kind != SOCKET)
			{
				self.set_error(e.line, e.col, "scale() is only supported on sockets (not lights or cameras)");
				return EVAL_ERROR~;
			}
			Vec3d s = self.parse_scale_args(prog, rest, e.line, e.col)!;
			if (!math::is_finite(s.x) || !math::is_finite(s.y) || !math::is_finite(s.z)
				|| s.x == 0.0 || s.y == 0.0 || s.z == 0.0)
			{
				self.set_error(e.line, e.col, "scale() factors must be finite and non-zero");
				return EVAL_ERROR~;
			}
			target.socket.translation = {
				target.socket.translation.x * s.x,
				target.socket.translation.y * s.y,
				target.socket.translation.z * s.z,
			};
			target.socket.scale = {
				target.socket.scale.x * s.x,
				target.socket.scale.y * s.y,
				target.socket.scale.z * s.z,
			};
			Value out = *target;
			*target = {};
			return out;

		default:
			self.set_errorf(e.line, e.col, "'%s' does not support lights, cameras, or sockets", e.call.callee);
			return EVAL_ERROR~;
	}
}

fn Value? EvalCtx.eval_instances_overloaded_op(&self, Program* prog, Expr e, Value* target, CallArg[] rest)
{
	switch (e.call.callee)
	{
		case "move":
			Vec3d d = self.parse_vec3_args(prog, rest, e.line, e.col, "move", 0.0)!;
			target.inst_set.move(d.x, d.y, d.z);
			Value out = *target;
			*target = {};
			return out;

		case "rot":
			Vec3d r = self.parse_vec3_args(prog, rest, e.line, e.col, "rot", 0.0)!;
			target.inst_set.rot(r.x, r.y, r.z);
			Value out = *target;
			*target = {};
			return out;

		case "rx":
		case "ry":
		case "rz":
			double ang = self.parse_single_rot_arg(prog, rest, e.line, e.col, e.call.callee)!;
			if (e.call.callee == "rx") { target.inst_set.rot(ang, 0.0, 0.0); }
			else if (e.call.callee == "ry") { target.inst_set.rot(0.0, ang, 0.0); }
			else { target.inst_set.rot(0.0, 0.0, ang); }
			Value out = *target;
			*target = {};
			return out;

		case "xform":
			Vec3d pos;
			Vec3d rot;
			Vec3d scale;
			bool inverse;
			self.parse_xform_args(prog, rest, e.line, e.col, &pos, &rot, &scale, &inverse)!;
			if (inverse)
			{
				target.inst_set.move(-pos.x, -pos.y, -pos.z);
				Vec4d q_inv = quat_conj(kmath::quat_from_euler_deg(rot));
				target.inst_set.translation = kmath::quat_rotate_vec3d(q_inv, target.inst_set.translation);
				target.inst_set.rotation = kmath::quat_norm(kmath::quat_mul(q_inv, target.inst_set.rotation));
				if (catch target.inst_set.apply_scale(1.0 / scale.x, 1.0 / scale.y, 1.0 / scale.z))
				{
					self.set_error(e.line, e.col, "xform() inverse scale factors must be finite and non-zero");
					return EVAL_ERROR~;
				}
			}
			else
			{
				if (catch target.inst_set.apply_scale(scale.x, scale.y, scale.z))
				{
					self.set_error(e.line, e.col, "xform() scale factors must be finite and non-zero");
					return EVAL_ERROR~;
				}
				target.inst_set.rot(rot.x, rot.y, rot.z);
				target.inst_set.move(pos.x, pos.y, pos.z);
			}
			Value out = *target;
			*target = {};
			return out;

		case "scale":
			Vec3d s = self.parse_scale_args(prog, rest, e.line, e.col)!;
			if (catch target.inst_set.apply_scale(s.x, s.y, s.z))
			{
				self.set_error(e.line, e.col, "scale() factors must be finite and non-zero");
				return EVAL_ERROR~;
			}
			Value out = *target;
			*target = {};
			return out;

		case "ground":
			double y = self.parse_ground_y_arg(prog, e, rest)!;
			Aabb3d box = target.inst_set.aabb(&self.ev.scene);
			if (box.valid) target.inst_set.move(0.0, y - box.min.y, 0.0);
			Value out = *target;
			*target = {};
			return out;

		default:
			self.set_errorf(e.line, e.col, "'%s' does not support instances", e.call.callee);
			return EVAL_ERROR~;
	}
}

fn bool empty_sculpt_err_is_recoverable(String op_name, String err_msg) @local
{
	switch (op_name)
	{
		case "voxel_remesh":     return err_msg.contains("produced an empty surface");
		case "extract":          return err_msg.contains("matched zero faces on the source mesh");
		case "shrinkwrap":       return err_msg.contains("requires non-empty meshes");
		case "silhouette":       return err_msg.contains("requires curve.len >= 2");
		case "limb_profile":     return err_msg.contains("requires curve.len >= 2");
		case "fit_silhouette":   return err_msg.contains("requires non-empty face selection");
		case "trace_turnaround": return err_msg.contains("requires non-empty mesh");
		case "loop_cut":         return err_msg.contains("requires quad faces matched by 'faces'");
		case "shape_ring":       return err_msg.contains("requires non-empty face selection");
		case "ffd":              return err_msg.contains("requires grid dimensions in 2..7");
		default:                 return false;
	}
}

fn Value? EvalCtx.run_sculpt_op_empty_safe(&self, Program* prog, Expr e, Value* target, CallArg[] rest)
{
	String name = e.call.callee;
	sz prev_err_len = self.ev.err_buf.len();
	bool was_empty = target.mesh.is_empty();

	Value? res;
	switch (name)
	{
		case "extract":          res = self.eval_op_extract(prog, e, target, rest);
		case "shrinkwrap":       res = self.eval_op_shrinkwrap(prog, e, target, rest);
		case "voxel_remesh":     res = self.eval_op_voxel_remesh(prog, e, target, rest);
		case "silhouette":       res = self.eval_op_silhouette(prog, e, target, rest);
		case "limb_profile":     res = self.eval_op_limb_profile(prog, e, target, rest);
		case "fit_silhouette":   res = self.eval_op_fit_silhouette(prog, e, target, rest);
		case "trace_turnaround": res = self.eval_op_trace_turnaround(prog, e, target, rest);
		case "loop_cut":         res = self.eval_op_loop_cut(prog, e, target, rest);
		case "shape_ring":       res = self.eval_op_shape_ring(prog, e, target, rest);
		case "ffd":              res = self.eval_op_ffd(prog, e, target, rest);
		default:                 return EVAL_ERROR~;
	}

	if (catch err = res)
	{
		if (was_empty && prev_err_len == 0
			&& empty_sculpt_err_is_recoverable(name, self.ev.err_buf.str_view()))
		{
			self.ev.err_buf.clear();
			Value out = *target;
			*target = {};
			if (name == "voxel_remesh") out.smooth_set = true;
			return out;
		}
		return err~;
	}
	return res;
}

fn Value? EvalCtx.eval_mesh_op_builtin(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	String name = e.call.callee;

	if (name == "merge" || name == "union_parts") return self.eval_op_merge(prog, e, args, piped);
	if (name == "pivot") return self.eval_op_pivot(prog, e, args, piped);
	if (name == "smooth") return self.eval_op_smooth(prog, e, args, piped);
	if (name == "flat") return self.eval_op_flat(prog, e, args, piped);

	CallArg[] rest;
	bool allow_sdf = is_sdf_overloaded_op(name);
	bool allow_group = is_group_overloaded_op(name);
	bool allow_inst = is_instances_overloaded_op(name);
	bool allow_nodes = is_scene_node_overloaded_op(name);
	bool allow_skel = is_skeleton_overloaded_op(name);
	String target_hint = "";
	if (piped == null && args.len > 0 && args[0].name.len == 0)
	{
		target_hint = derive_ident_hint(prog, args[0].value);
	}
	Value target;
	if (allow_sdf || allow_group || allow_inst || allow_nodes || allow_skel)
	{
		target = self.extract_mesh_sdf_or_group_target(prog, e, args, piped, allow_sdf, allow_group, &rest, allow_inst, allow_nodes, allow_skel)!;
	}
	else
	{
		target = self.extract_mesh_target(prog, e, args, piped, &rest)!;
	}
	defer target.free();

	if (target.kind == SDF)
	{
		return self.eval_sdf_overloaded_op(prog, e, &target, rest);
	}
	if (target.kind == GROUP)
	{
		return self.eval_group_overloaded_op(prog, e, &target, rest, target_hint);
	}
	if (target.kind == INSTANCES)
	{
		return self.eval_instances_overloaded_op(prog, e, &target, rest);
	}
	if (target.kind == LIGHT || target.kind == CAMERA || target.kind == SOCKET)
	{
		return self.eval_scene_node_overloaded_op(prog, e, &target, rest);
	}
	if (target.kind == SKELETON)
	{
		return self.eval_skeleton_overloaded_op(prog, e, &target, rest);
	}

	switch (name)
	{
		case "move":
			Vec3d d = self.parse_vec3_args(prog, rest, e.line, e.col, "move", 0.0)!;
			mesh::op_move(target.mesh, d.x, d.y, d.z);
			Value out = target;
			target = {};
			return out;

		case "rot":
			Vec3d r = self.parse_vec3_args(prog, rest, e.line, e.col, "rot", 0.0)!;
			mesh::op_rot(target.mesh, r.x, r.y, r.z);
			Value out = target;
			target = {};
			return out;

		case "rx":
		case "ry":
		case "rz":
			double ang = self.parse_single_rot_arg(prog, rest, e.line, e.col, e.call.callee)!;
			if (e.call.callee == "rx") { mesh::op_rot(target.mesh, ang, 0.0, 0.0); }
			else if (e.call.callee == "ry") { mesh::op_rot(target.mesh, 0.0, ang, 0.0); }
			else { mesh::op_rot(target.mesh, 0.0, 0.0, ang); }
			Value out = target;
			target = {};
			return out;

		case "xform":
			Vec3d pos;
			Vec3d rot;
			Vec3d scale;
			bool inverse;
			self.parse_xform_args(prog, rest, e.line, e.col, &pos, &rot, &scale, &inverse)!;
			target.mesh.transform(build_xform_mat4d(pos, rot, scale, inverse));
			Value out = target;
			target = {};
			return out;

		case "scale":
			Vec3d s = self.parse_scale_args(prog, rest, e.line, e.col)!;
			if (catch mesh::op_scale(target.mesh, s.x, s.y, s.z))
			{
				self.set_error(e.line, e.col, "scale() factors must be finite and non-zero");
				return EVAL_ERROR~;
			}
			Value out = target;
			target = {};
			return out;

		case "align":
			return self.eval_op_align(prog, e, &target, rest);

		case "on":
			return self.eval_op_on(prog, e, &target, rest);

		case "against":
			return self.eval_op_against(prog, e, &target, rest);

		case "ground":
			double y = self.parse_ground_y_arg(prog, e, rest)!;
			mesh::op_ground(target.mesh, y);
			Value out = target;
			target = {};
			return out;

		case "center":
			return self.eval_op_center(prog, &target, rest);

		case "mirror":
		case "sym":
			return self.eval_op_mirror(prog, &target, rest);

		case "array":
		case "pattern_linear":
			return self.eval_op_array(prog, e, &target, rest, target_hint);

		case "radial":
		case "pattern_radial":
			return self.eval_op_radial(prog, e, &target, rest, target_hint);

		case "mat":
			return self.eval_op_mat(prog, e, &target, rest);

		case "collider":
			return self.eval_op_collider(prog, e, &target, rest);

		case "extrude":
		case "extrude_faces":
			return self.eval_op_extrude(prog, e, &target, rest);

		case "inset":
			return self.eval_op_inset(prog, e, &target, rest);

		case "bevel":
			return self.eval_op_bevel(prog, e, &target, rest);

		case "shell":
			return self.eval_op_shell(prog, e, &target, rest);

		case "solidify":
			return self.eval_op_solidify(prog, e, &target, rest);

		case "bisect":
			return self.eval_op_bisect(prog, e, &target, rest);

		case "trim_against":
			return self.eval_op_trim_against(prog, e, &target, rest);

		case "subsurf":
			return self.eval_op_subsurf(prog, e, &target, rest);

		case "subdivide":
			return self.eval_op_subdivide(prog, e, &target, rest);

		case "deform":
			return self.eval_op_deform(prog, e, &target, rest);

		case "bend":
			return self.eval_deform_bend(prog, e, &target, rest);

		case "twist":
			return self.eval_deform_twist(prog, e, &target, rest);

		case "taper":
			return self.eval_deform_taper(prog, e, &target, rest);

		case "bulge":
			return self.eval_deform_bulge(prog, e, &target, rest);

		case "displace":
			return self.eval_deform_displace(prog, e, &target, rest);

		case "unwrap":
			return self.eval_op_unwrap(prog, e, &target, rest);

		case "uv_project":
			return self.eval_op_uv_project(prog, e, &target, rest);

		case "uv_transform":
			return self.eval_op_uv_transform(prog, e, &target, rest);

		case "uv_jitter":
			return self.eval_op_uv_jitter(prog, e, &target, rest);

		case "uv_weight":
			return self.eval_op_uv_weight(prog, e, &target, rest);

		case "trim":
			return self.eval_op_trim(prog, e, &target, rest);

		case "crease":
			return self.eval_op_crease(prog, e, &target, rest);

		case "carve_curve":
			return self.eval_op_carve_curve(prog, e, &target, rest);

		case "paint_vcolor":
			return self.eval_op_paint_vcolor(prog, e, &target, rest);

		case "tint":
			return self.eval_op_tint(prog, e, &target, rest);

		case "vcolor_jitter":
			return self.eval_op_vcolor_jitter(prog, e, &target, rest);

		case "vcolor_ao":
			return self.eval_op_vcolor_ao(prog, e, &target, rest);

		case "vcolor_grad":
			return self.eval_op_vcolor_grad(prog, e, &target, rest);

		case "add":
		case "union":
			return self.eval_op_boolean(prog, e, &target, rest, UNION);

		case "cut":
		case "subtract":
		case "diff":
			return self.eval_op_boolean(prog, e, &target, rest, SUBTRACT);

		case "intersect":
		case "common":
			return self.eval_op_boolean(prog, e, &target, rest, INTERSECT);

		case "simplify_coplanar":
		case "merge_coplanar":
			return self.eval_op_simplify_coplanar(prog, e, &target, rest);

		case "decimate":
			return self.eval_op_decimate(prog, e, &target, rest);

		case "cull_contacts":
			return self.eval_op_cull_contacts(prog, e, &target, rest);

		case "cull_under":
			return self.eval_op_cull_under(prog, e, &target, rest);

		case "tag":
		case "region":
			return self.eval_op_tag(prog, e, &target, rest);

		case "add_tag":
			return self.eval_op_tag_mode(prog, e, &target, rest, ADD);

		case "remove_tag":
			return self.eval_op_tag_mode(prog, e, &target, rest, REMOVE);

		case "extract":
		case "shrinkwrap":
		case "voxel_remesh":
		case "silhouette":
		case "limb_profile":
		case "fit_silhouette":
		case "trace_turnaround":
		case "loop_cut":
		case "shape_ring":
		case "ffd":
			return self.run_sculpt_op_empty_safe(prog, e, &target, rest);

		case "displace_proj":
			return self.eval_op_displace_proj(prog, e, &target, rest);

		case "sculpt_grab":
			return self.eval_op_sculpt_grab(prog, e, &target, rest);

		case "sculpt_inflate":
			return self.eval_op_sculpt_inflate(prog, e, &target, rest);

		case "sculpt_crease":
			return self.eval_op_sculpt_crease(prog, e, &target, rest);

		case "sculpt_smooth":
			return self.eval_op_sculpt_smooth(prog, e, &target, rest);

		case "sculpt_brush":
			return self.eval_op_sculpt_brush(prog, e, &target, rest);

		case "sculpt_stroke":
			return self.eval_op_sculpt_stroke(prog, e, &target, rest);

		case "mesh_filter":
			return self.eval_op_mesh_filter(prog, e, &target, rest);

		case "transfer_tags":
			return self.eval_op_transfer_tags(prog, e, &target, rest);

		case "skin":
			return self.eval_op_skin(prog, e, &target, rest);

		case "transfer_weights":
			return self.eval_op_transfer_weights(prog, e, &target, rest);

		default:
			return EVAL_ERROR~;
	}
}

fn Vec3d? EvalCtx.parse_vec3_args(&self, Program* prog, CallArg[] args, sz line, sz col, String name, double def_val)
{
	if (args.len == 0)
	{
		self.set_errorf(line, col, "%s() requires (x, y, z) or ((x, y, z))", name);
		return EVAL_ERROR~;
	}

	sz n_pos = count_positional_args(args);
	if (args.len == 1 && n_pos == 1)
	{
		Value v = self.eval_expr(prog, args[0].value)!;
		defer v.free();
		return self.expect_vec3(&v, args[0].line, args[0].col, name);
	}

	Vec3d out = { def_val, def_val, def_val };
	if (n_pos > 0 && n_pos != 3)
	{
		self.set_errorf(line, col, "%s() requires 3 coordinates or a 3-tuple", name);
		return EVAL_ERROR~;
	}

	sz pos = 0;
	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		double num = self.expect_num(&v, arg.line, arg.col, name)!;
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: out.x = num;
				case 1: out.y = num;
				case 2: out.z = num;
				default: break;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "x": case "rx": case "dx": out.x = num;
				case "y": case "ry": case "dy": out.y = num;
				case "z": case "rz": case "dz": out.z = num;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, name);
					return EVAL_ERROR~;
			}
		}
	}
	return out;
}

fn Vec3d? EvalCtx.parse_scale_args(&self, Program* prog, CallArg[] args, sz line, sz col)
{
	if (args.len == 0)
	{
		self.set_error(line, col, "scale() requires (s), (sx, sy, sz), or ((sx, sy, sz))");
		return EVAL_ERROR~;
	}

	sz n_pos = count_positional_args(args);
	if (args.len == 1 && n_pos == 1)
	{
		Value v = self.eval_expr(prog, args[0].value)!;
		defer v.free();
		if (v.kind == NUMBER)
		{
			double s = self.expect_num(&v, args[0].line, args[0].col, "scale")!;
			return { s, s, s };
		}
		return self.expect_vec3(&v, args[0].line, args[0].col, "scale");
	}

	if (n_pos > 0 && n_pos != 3)
	{
		self.set_error(line, col, "scale() requires 1 uniform factor, 3 factors, or a 3-tuple");
		return EVAL_ERROR~;
	}

	Vec3d out = { 1.0, 1.0, 1.0 };
	sz pos = 0;
	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		double num = self.expect_num(&v, arg.line, arg.col, "scale")!;
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: out.x = num;
				case 1: out.y = num;
				case 2: out.z = num;
				default: break;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "x": case "sx": out.x = num;
				case "y": case "sy": out.y = num;
				case "z": case "sz": out.z = num;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'scale'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}
	return out;
}

fn Value? EvalCtx.eval_op_align(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	Axis axis = Y;
	AlignMode mode = MIN;
	double val = 0.0;
	bool has_axis = false;
	bool has_mode = false;
	sz pos = 0;

	foreach (arg : args)
	{
		if ((arg.name.len == 0 && pos == 0) || arg.name == "axis")
		{
			axis = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			has_axis = true;
			if (arg.name.len == 0) pos++;
		}
		else if ((arg.name.len == 0 && pos == 1) || arg.name == "mode")
		{
			mode = self.parse_align_mode_arg(prog, arg.value, arg.line, arg.col)!;
			has_mode = true;
			if (arg.name.len == 0) pos++;
		}
		else if ((arg.name.len == 0 && pos == 2) || arg.name == "val" || arg.name == "target" || arg.name == "at")
		{
			Value v = self.eval_expr(prog, arg.value)!;
			defer v.free();
			val = self.expect_num(&v, arg.line, arg.col, "align val")!;
			if (arg.name.len == 0) pos++;
		}
		else if (arg.name.len == 0)
		{
			self.set_error(arg.line, arg.col, "align() accepts at most 3 arguments (axis, mode, val=0)");
			return EVAL_ERROR~;
		}
		else
		{
			self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'align'", arg.name);
			return EVAL_ERROR~;
		}
	}

	if (!has_axis || !has_mode)
	{
		self.set_error(e.line, e.col, "align() requires axis and mode (e.g. align(y, min, 0))");
		return EVAL_ERROR~;
	}

	mesh::op_align(target.mesh, axis, mode, val);
	Value out = *target;
	*target = {};
	return out;
}

fn Value? EvalCtx.eval_op_on(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	Value base_val;
	defer base_val.free();
	bool has_base = false;
	double gap = 0.0;
	sz pos = 0;

	foreach (arg : args)
	{
		if ((arg.name.len == 0 && pos == 0) || arg.name == "base")
		{
			base_val.free();
			base_val = self.eval_expr(prog, arg.value)!;
			has_base = true;
			if (arg.name.len == 0) pos++;
		}
		else if ((arg.name.len == 0 && pos == 1) || arg.name == "gap")
		{
			Value v = self.eval_expr(prog, arg.value)!;
			defer v.free();
			gap = self.expect_num(&v, arg.line, arg.col, "on gap")!;
			if (arg.name.len == 0) pos++;
		}
		else if (arg.name.len == 0)
		{
			self.set_error(arg.line, arg.col, "on() accepts at most 2 arguments (base, gap=0)");
			return EVAL_ERROR~;
		}
		else
		{
			self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'on'", arg.name);
			return EVAL_ERROR~;
		}
	}

	if (!has_base)
	{
		self.set_error(e.line, e.col, "on() requires a base mesh or part name");
		return EVAL_ERROR~;
	}

	if (base_val.kind == MESH)
	{
		mesh::op_on(target.mesh, base_val.mesh, gap);
	}
	else if (base_val.kind == STRING)
	{
		ScenePart*? part = self.ev.scene.find_part(base_val.str);
		if (catch part)
		{
			self.set_errorf(e.line, e.col, "on(): part '%s' not found in scene", base_val.str);
			return EVAL_ERROR~;
		}
		mesh::op_on(target.mesh, &part.mesh, gap);
	}
	else
	{
		self.set_error(e.line, e.col, "on() base must be a mesh or a part name string");
		return EVAL_ERROR~;
	}

	Value out = *target;
	*target = {};
	return out;
}

fn Value? EvalCtx.eval_op_center(&self, Program* prog, Value* target, CallArg[] args)
{
	bool cx = true;
	bool cy = false;
	bool cz = true;
	String[*] pos_names = { "x", "y", "z" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		bool b = self.expect_bool(&v, arg.line, arg.col, "center axis flag")!;
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "center")!;
		switch (key)
		{
			case "x": cx = b;
			case "y": cy = b;
			case "z": cz = b;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'center'", arg.name);
				return EVAL_ERROR~;
		}
	}

	mesh::op_center(target.mesh, cx, cy, cz);
	Value out = *target;
	*target = {};
	return out;
}

fn Value? EvalCtx.apply_mesh_pivot(&self, Program* prog, Value* target, CallArg mode_arg)
{
	if (mode_arg.name.len > 0 && mode_arg.name != "mode")
	{
		self.set_errorf(mode_arg.line, mode_arg.col, "Unknown keyword argument '%s' for 'pivot'", mode_arg.name);
		return EVAL_ERROR~;
	}
	PivotMode mode;
	Vec3d custom;
	self.parse_pivot_arg(prog, mode_arg.value, mode_arg.line, mode_arg.col, &mode, &custom)!;
	mesh::op_set_pivot(target.mesh, mode, custom);
	target.pivot_set = true;
	Value out = *target;
	*target = {};
	return out;
}

fn Value? EvalCtx.eval_op_pivot(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	if (piped != null)
	{
		if (piped.kind != MESH)
		{
			self.set_error(e.line, e.col, "pivot() pipe target must be a mesh");
			return EVAL_ERROR~;
		}
		if (args.len != 1 || (args[0].name.len > 0 && args[0].name != "mode"))
		{
			self.set_error(e.line, e.col, "pivot() expects 1 argument ('origin', 'center', 'base', or (x, y, z))");
			return EVAL_ERROR~;
		}
		return self.apply_mesh_pivot(prog, piped, args[0]);
	}

	if (args.len == 2 && args[0].name.len == 0)
	{
		Value target = self.eval_expr(prog, args[0].value)!;
		defer target.free();
		if (target.kind != MESH)
		{
			self.set_error(args[0].line, args[0].col, "pivot(mesh, mode) first argument must be a mesh");
			return EVAL_ERROR~;
		}
		return self.apply_mesh_pivot(prog, &target, args[1]);
	}

	if (args.len != 1 || (args[0].name.len > 0 && args[0].name != "mode"))
	{
		self.set_error(e.line, e.col, "pivot() expects 1 argument ('origin', 'center', 'base', or (x, y, z))");
		return EVAL_ERROR~;
	}
	PivotMode mode;
	Vec3d custom;
	self.parse_pivot_arg(prog, args[0].value, args[0].line, args[0].col, &mode, &custom)!;
	self.ev.scene.default_pivot = mode;
	self.ev.default_pivot_custom = custom;
	return val_none();
}

fn Value? EvalCtx.eval_op_mirror(&self, Program* prog, Value* target, CallArg[] args)
{
	Axis axis = X;
	bool keep = true;
	bool weld = true;
	String[*] pos_names = { "axis", "keep", "weld" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "mirror")!;
		if (key == "axis")
		{
			axis = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "keep": case "keep_original": keep = self.expect_bool(&v, arg.line, arg.col, "mirror keep")!;
			case "weld":                       weld = self.expect_bool(&v, arg.line, arg.col, "mirror weld")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'mirror'", arg.name);
				return EVAL_ERROR~;
		}
	}

	PolyMesh mirrored = mesh::op_mirror(target.mesh, axis, keep, weld, self.ev.allocator);
	return val_mesh_from(mirrored, target, self.ev.allocator);
}

fn String derive_ident_hint(Program* prog, ExprId eid) @private
{
	Expr ae = *prog.expr(eid);
	if (ae.kind == IDENT && ae.name.len > 0)
	{
		return ae.name[0] == '_' ? (ae.name.len > 1 ? ae.name[1..] : "") : ae.name;
	}
	return "";
}

fn Vec4d quat_from_axis_angle_rad(Vec3d unit_axis, double rad) @local @inline
{
	double half = rad * 0.5;
	Vec3d s = unit_axis * math::sin(half);
	return kmath::quat_norm({ s.x, s.y, s.z, math::cos(half) });
}

fn ProtoId? EvalCtx.intern_instance_target(&self, Value* target, String hint_name, sz line, sz col)
{
	switch (target.kind)
	{
		case MESH:
			if ((ulong)self.ev.scene.prototypes.len() >= (ulong)mesh::INVALID_PROTO)
			{
				self.set_error(line, col, "Scene prototype table is full");
				return EVAL_ERROR~;
			}
			if (target.smooth_set && target.pivot_set)
			{
				return self.ev.scene.intern_mesh_prototype(target.mesh, hint_name);
			}
			PolyMesh prepared = target.mesh.clone(self.ev.allocator);
			defer prepared.free();
			self.apply_mesh_scene_defaults(&prepared, target.smooth_set, target.pivot_set);
			self.check_mesh_anim_pivot_warning(hint_name, &prepared, target.pivot_set);
			return self.ev.scene.intern_mesh_prototype(&prepared, hint_name);

		case GROUP:
			if ((ulong)self.ev.scene.prototypes.len() >= (ulong)mesh::INVALID_PROTO)
			{
				self.set_error(line, col, "Scene prototype table is full");
				return EVAL_ERROR~;
			}
			return self.ev.scene.intern_group_prototype(target.group, hint_name);

		case SOCKET:
			if (target.socket == null || target.socket.external_uri.len == 0)
			{
				self.set_error(line, col, "instances() target must be a mesh, group, or external_ref()");
				return EVAL_ERROR~;
			}
			if ((ulong)self.ev.scene.prototypes.len() >= (ulong)mesh::INVALID_PROTO)
			{
				self.set_error(line, col, "Scene prototype table is full");
				return EVAL_ERROR~;
			}
			mesh::PolyMesh* pmesh = null;
			mesh::SceneGroup* pgroup = null;
			if (target.socket.preview_proto != mesh::INVALID_PROTO)
			{
				if (try ppr = self.ev.scene.find_prototype(target.socket.preview_proto))
				{
					if (ppr.kind == MESH) { pmesh = &ppr.mesh; }
					else if (ppr.kind == GROUP) { pgroup = &ppr.group; }
				}
			}
			return self.ev.scene.intern_external_prototype(target.socket.external_uri, pmesh, pgroup, hint_name);

		default:
			self.set_error(line, col, "instances() target must be a mesh, group, or external_ref()");
			return EVAL_ERROR~;
	}
}

fn Vec3d? EvalCtx.parse_instance_scale_value(&self, Value* v, sz line, sz col)
{
	if (v.kind == NUMBER)
	{
		double s = self.expect_num(v, line, col, "instance scale")!;
		if (s == 0.0)
		{
			self.set_error(line, col, "instance scale must be finite and non-zero");
			return EVAL_ERROR~;
		}
		return { s, s, s };
	}
	if (v.kind == TUPLE || v.kind == LIST)
	{
		Vec3d sv = self.expect_vec3(v, line, col, "instance scale")!;
		if (sv.x == 0.0 || sv.y == 0.0 || sv.z == 0.0)
		{
			self.set_error(line, col, "instance scale must be finite and non-zero");
			return EVAL_ERROR~;
		}
		return sv;
	}
	self.set_error(line, col, "instance scale must be a non-zero finite number or 3-tuple (sx, sy, sz)");
	return EVAL_ERROR~;
}

fn Vec4d? EvalCtx.expect_quat(&self, Value* v, sz line, sz col, String what)
{
	if ((v.kind != TUPLE && v.kind != LIST) || v.elems == null || v.elems.len() != 4)
	{
		self.set_errorf(line, col, "Expected 4-tuple (qx, qy, qz, qw) for %s", what);
		return EVAL_ERROR~;
	}
	double[4] q;
	for (sz i = 0; i < 4; i++)
	{
		Value* el = v.elems.get_ref(i);
		if (el.kind != NUMBER || !math::is_finite(el.num))
		{
			self.set_errorf(line, col, "%s components must be finite numbers", what);
			return EVAL_ERROR~;
		}
		q[i] = el.num;
	}
	return kmath::quat_norm({ q[0], q[1], q[2], q[3] });
}

fn void? EvalCtx.apply_instance_transform_field(
	&self,
	String key,
	Value* val,
	InstanceTransform* tr,
	bool* has_pos,
	bool* has_rot,
	bool* has_quat,
	bool* has_scale,
	bool* has_color,
	sz line,
	sz col,
	String ctx_name)
{
	switch (key)
	{
		case "pos": case "position": case "t":
			if (*has_pos)
			{
				self.set_errorf(line, col, "%s() received conflicting 'pos' argument", ctx_name);
				return EVAL_ERROR~;
			}
			tr.translation = self.expect_vec3(val, line, col, "instance pos")!;
			*has_pos = true;
		case "rot": case "rotation": case "r":
			if (*has_rot)
			{
				self.set_errorf(line, col, "%s() received multiple 'rot' arguments", ctx_name);
				return EVAL_ERROR~;
			}
			Vec3d r = self.expect_vec3(val, line, col, "instance rot")!;
			if (!*has_quat) tr.rotation = kmath::quat_from_euler_deg(r);
			*has_rot = true;
		case "quat": case "q":
			if (*has_quat)
			{
				self.set_errorf(line, col, "%s() received multiple 'quat' arguments", ctx_name);
				return EVAL_ERROR~;
			}
			tr.rotation = self.expect_quat(val, line, col, "instance quat")!;
			*has_quat = true;
		case "scale": case "s":
			if (*has_scale)
			{
				self.set_errorf(line, col, "%s() received multiple 'scale' arguments", ctx_name);
				return EVAL_ERROR~;
			}
			tr.scale = self.parse_instance_scale_value(val, line, col)!;
			*has_scale = true;
		case "color": case "tint": case "c":
			if (*has_color)
			{
				self.set_errorf(line, col, "%s() received multiple 'color' arguments", ctx_name);
				return EVAL_ERROR~;
			}
			tr.color = self.expect_color(val, line, col, "instance color")!;
			tr.has_color = true;
			*has_color = true;
		case "normal": case "tangent": case "u": case "dist": case "radius": case "index":
			// PointFrame metadata fields from Geo-Pipe pass through cleanly to instances().
			return;
		default:
			if (ctx_name == "instance")
			{
				self.set_errorf(line, col, "Unknown keyword argument '%s' for 'instance'", key);
			}
			else
			{
				self.set_errorf(line, col, "Unknown instance transform key '%s' (expected pos, rot, quat, scale, or color)", key);
			}
			return EVAL_ERROR~;
	}
}

fn InstanceTransform? EvalCtx.parse_instance_record(
	&self,
	Value* v,
	sz line,
	sz col,
	bool* has_pos,
	bool* has_rot,
	bool* has_quat,
	bool* has_scale,
	bool* has_color)
{
	InstanceTransform tr = mesh::instance_transform_identity();
	if (v.fields != null)
	{
		foreach (&f : *v.fields)
		{
			self.apply_instance_transform_field(f.key, &f.val, &tr, has_pos, has_rot, has_quat, has_scale, has_color, line, col, "instances")!;
		}
	}
	return tr;
}

fn InstanceTransform? EvalCtx.parse_instance_transform_value(&self, Value* v, sz line, sz col)
{
	if (v.kind == TUPLE || v.kind == LIST)
	{
		InstanceTransform tr = mesh::instance_transform_identity();
		tr.translation = self.expect_vec3(v, line, col, "instance position")!;
		return tr;
	}
	if (v.kind == RECORD)
	{
		bool has_pos = false;
		bool has_rot = false;
		bool has_quat = false;
		bool has_scale = false;
		bool has_color = false;
		return self.parse_instance_record(v, line, col, &has_pos, &has_rot, &has_quat, &has_scale, &has_color);
	}
	self.set_error(line, col, "Instance transform must be a (x, y, z) tuple/list or { pos:, rot:, scale:, color: } record");
	return EVAL_ERROR~;
}

fn Value? EvalCtx.build_instance_set_from_list(
	&self,
	Value* target,
	String hint_name,
	Value* transforms_val,
	sz line,
	sz col,
	sz tf_line,
	sz tf_col)
{
	bool is_ext_ref = target.kind == SOCKET && target.socket != null && target.socket.external_uri.len > 0;
	if (target.kind != MESH && target.kind != GROUP && !is_ext_ref)
	{
		self.set_error(line, col, "instances() target must be a mesh, group, or external_ref()");
		return EVAL_ERROR~;
	}
	if (transforms_val.kind != LIST && transforms_val.kind != TUPLE)
	{
		self.set_error(tf_line, tf_col, "instances() transforms must be a list or tuple");
		return EVAL_ERROR~;
	}
	sz n = transforms_val.elems != null ? transforms_val.elems.len() : 0;
	if (n > mesh::MAX_INSTANCE_COUNT)
	{
		self.set_errorf(tf_line, tf_col, "instances() count %d exceeds maximum (%d)", n, mesh::MAX_INSTANCE_COUNT);
		return EVAL_ERROR~;
	}

	SceneInstanceSet inst;
	inst.init(self.ev.allocator);
	defer catch inst.free();
	if (is_ext_ref)
	{
		inst.translation = target.socket.translation;
		inst.rotation = target.socket.rotation;
		inst.scale = target.socket.scale;
		inst.extras.merge_from(&target.socket.extras);
	}
	inst.transforms.reserve(n);
	if (transforms_val.elems != null)
	{
		foreach (&el : *transforms_val.elems)
		{
			inst.transforms.push(self.parse_instance_transform_value(el, tf_line, tf_col)!);
		}
	}
	inst.proto_id = self.intern_instance_target(target, hint_name, line, col)!;
	return val_instances(inst, self.ev.allocator);
}

fn Value? EvalCtx.eval_op_instances(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	if (piped != null)
	{
		if (args.len != 1)
		{
			self.set_error(e.line, e.col, "instances() expects 1 argument (transforms) when piped");
			return EVAL_ERROR~;
		}
		if (args[0].name.len > 0 && args[0].name != "transforms" && args[0].name != "at")
		{
			self.set_errorf(args[0].line, args[0].col, "Unknown keyword argument '%s' for 'instances'", args[0].name);
			return EVAL_ERROR~;
		}
		Value tf_val = self.eval_expr(prog, args[0].value)!;
		defer tf_val.free();
		return self.build_instance_set_from_list(piped, "", &tf_val, e.line, e.col, args[0].line, args[0].col);
	}

	Value target_val;
	defer target_val.free();
	Value tf_val;
	defer tf_val.free();
	bool has_target = false;
	bool has_tf = false;
	String hint_name = "";
	sz tf_line = e.line;
	sz tf_col = e.col;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "target")
		{
			if (has_target)
			{
				self.set_error(arg.line, arg.col, "Multiple values for instances() target");
				return EVAL_ERROR~;
			}
			hint_name = derive_ident_hint(prog, arg.value);
			target_val = self.eval_expr(prog, arg.value)!;
			has_target = true;
		}
		else if (arg.name == "transforms" || arg.name == "at")
		{
			if (has_tf)
			{
				self.set_error(arg.line, arg.col, "Multiple values for instances() transforms");
				return EVAL_ERROR~;
			}
			tf_val = self.eval_expr(prog, arg.value)!;
			tf_line = arg.line;
			tf_col = arg.col;
			has_tf = true;
		}
		else if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0:
					if (has_target)
					{
						self.set_error(arg.line, arg.col, "Multiple values for instances() target");
						return EVAL_ERROR~;
					}
					hint_name = derive_ident_hint(prog, arg.value);
					target_val = self.eval_expr(prog, arg.value)!;
					has_target = true;
				case 1:
					if (has_tf)
					{
						self.set_error(arg.line, arg.col, "Multiple values for instances() transforms");
						return EVAL_ERROR~;
					}
					tf_val = self.eval_expr(prog, arg.value)!;
					tf_line = arg.line;
					tf_col = arg.col;
					has_tf = true;
				default:
					self.set_error(arg.line, arg.col, "instances() expects 2 arguments (target, transforms)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'instances'", arg.name);
			return EVAL_ERROR~;
		}
	}

	if (!has_target || !has_tf)
	{
		self.set_error(e.line, e.col, "instances() requires a target (mesh or group) and transforms list");
		return EVAL_ERROR~;
	}
	return self.build_instance_set_from_list(&target_val, hint_name, &tf_val, e.line, e.col, tf_line, tf_col);
}

fn Value? EvalCtx.eval_op_instance(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	Value target_val;
	defer target_val.free();
	Value* target_ptr = null;
	String hint_name = "";
	sz skip_arg_idx = -1;

	if (piped != null)
	{
		target_ptr = piped;
	}
	else
	{
		foreach (i, arg : args)
		{
			if (arg.name == "target")
			{
				skip_arg_idx = i;
				hint_name = derive_ident_hint(prog, arg.value);
				target_val = self.eval_expr(prog, arg.value)!;
				target_ptr = &target_val;
				break;
			}
		}
		if (target_ptr == null)
		{
			if (args.len == 0 || args[0].name.len > 0)
			{
				self.set_error(e.line, e.col, "instance() requires a target mesh or group");
				return EVAL_ERROR~;
			}
			skip_arg_idx = 0;
			hint_name = derive_ident_hint(prog, args[0].value);
			target_val = self.eval_expr(prog, args[0].value)!;
			target_ptr = &target_val;
		}
	}

	bool is_ext_ref = target_ptr.kind == SOCKET && target_ptr.socket != null && target_ptr.socket.external_uri.len > 0;
	if (target_ptr.kind != MESH && target_ptr.kind != GROUP && !is_ext_ref)
	{
		self.set_error(e.line, e.col, "instance() target must be a mesh, group, or external_ref()");
		return EVAL_ERROR~;
	}

	InstanceTransform tr = mesh::instance_transform_identity();
	bool pos_was_record = false;
	bool has_pos = false;
	bool has_rot = false;
	bool has_quat = false;
	bool has_scale = false;
	bool has_color = false;

	sz pos_arg_idx = -1;
	foreach (i, arg : args)
	{
		if (i == skip_arg_idx || arg.name.len > 0) continue;
		if (pos_arg_idx >= 0)
		{
			self.set_error(arg.line, arg.col, "instance() accepts at most one positional transform ((x, y, z) or { ... })");
			return EVAL_ERROR~;
		}
		pos_arg_idx = i;
	}

	if (pos_arg_idx >= 0)
	{
		CallArg pa = args[pos_arg_idx];
		Value pv = self.eval_expr(prog, pa.value)!;
		defer pv.free();
		if (pv.kind == RECORD)
		{
			pos_was_record = true;
			tr = self.parse_instance_record(&pv, pa.line, pa.col, &has_pos, &has_rot, &has_quat, &has_scale, &has_color)!;
		}
		else if (pv.kind == TUPLE || pv.kind == LIST)
		{
			tr.translation = self.expect_vec3(&pv, pa.line, pa.col, "instance position")!;
			has_pos = true;
		}
		else
		{
			self.set_error(pa.line, pa.col, "instance() positional transform must be a (x, y, z) tuple/list or { pos:, rot:, scale:, color: } record");
			return EVAL_ERROR~;
		}
	}

	foreach (i, arg : args)
	{
		if (i == skip_arg_idx || i == pos_arg_idx) continue;
		if (pos_was_record)
		{
			self.set_errorf(arg.line, arg.col, "instance() cannot mix a transform record with keyword argument '%s'", arg.name);
			return EVAL_ERROR~;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		self.apply_instance_transform_field(arg.name, &v, &tr, &has_pos, &has_rot, &has_quat, &has_scale, &has_color, arg.line, arg.col, "instance")!;
	}

	ProtoId pid = self.intern_instance_target(target_ptr, hint_name, e.line, e.col)!;
	SceneInstanceSet inst;
	inst.init(self.ev.allocator, pid);
	defer catch inst.free();
	if (is_ext_ref)
	{
		inst.translation = target_ptr.socket.translation;
		inst.rotation = target_ptr.socket.rotation;
		inst.scale = target_ptr.socket.scale;
		inst.extras.merge_from(&target_ptr.socket.extras);
	}
	inst.transforms.push(tr);
	return val_instances(inst, self.ev.allocator);
}

fn Value? EvalCtx.eval_op_array(&self, Program* prog, Expr e, Value* target, CallArg[] args, String target_hint = "")
{
	int count = 0;
	bool has_count = false;
	Vec3d step = { 0, 0, 0 };
	bool has_step = false;
	bool step_was_tuple = false;
	bool instanced = false;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0:
					count = self.expect_int(&v, arg.line, arg.col, "array count")!;
					has_count = true;
				case 1:
					if (v.kind == TUPLE || v.kind == LIST)
					{
						step = self.expect_vec3(&v, arg.line, arg.col, "array step")!;
						has_step = true;
						step_was_tuple = true;
					}
					else
					{
						step.x = self.expect_num(&v, arg.line, arg.col, "array dx")!;
						has_step = true;
					}
				case 2:
					if (step_was_tuple)
					{
						self.set_error(arg.line, arg.col, "Unexpected positional argument after array step tuple");
						return EVAL_ERROR~;
					}
					step.y = self.expect_num(&v, arg.line, arg.col, "array dy")!;
				case 3:
					if (step_was_tuple)
					{
						self.set_error(arg.line, arg.col, "Unexpected positional argument after array step tuple");
						return EVAL_ERROR~;
					}
					step.z = self.expect_num(&v, arg.line, arg.col, "array dz")!;
				default:
					self.set_error(arg.line, arg.col, "array() expects (n, dx, dy, dz) or (n, step=(dx, dy, dz))");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "n": case "count":
					count = self.expect_int(&v, arg.line, arg.col, "array count")!;
					has_count = true;
				case "step":
					step = self.expect_vec3(&v, arg.line, arg.col, "array step")!;
					has_step = true;
				case "dx": case "x": step.x = self.expect_num(&v, arg.line, arg.col, "array dx")!; has_step = true;
				case "dy": case "y": step.y = self.expect_num(&v, arg.line, arg.col, "array dy")!; has_step = true;
				case "dz": case "z": step.z = self.expect_num(&v, arg.line, arg.col, "array dz")!; has_step = true;
				case "instanced":    instanced = self.expect_bool(&v, arg.line, arg.col, "array instanced")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, e.call.callee);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_count || !has_step)
	{
		self.set_errorf(e.line, e.col, "%s() requires count 'n' and step offset", e.call.callee);
		return EVAL_ERROR~;
	}
	if (target.kind == GROUP && !instanced)
	{
		self.set_errorf(e.line, e.col, "%s() on a group requires instanced=true", e.call.callee);
		return EVAL_ERROR~;
	}

	if (instanced)
	{
		if (count < 1 || count > mesh::MAX_INSTANCE_COUNT || !kmath::is_finite_vec3d(step))
		{
			self.set_errorf(e.line, e.col, "%s(instanced=true) count must be in 1..%d with finite step", e.call.callee, mesh::MAX_INSTANCE_COUNT);
			return EVAL_ERROR~;
		}
		ProtoId pid = self.intern_instance_target(target, target_hint, e.line, e.col)!;
		SceneInstanceSet inst;
		inst.init(self.ev.allocator, pid);
		defer catch inst.free();
		inst.transforms.reserve((sz)count);
		for (int i = 0; i < count; i++)
		{
			InstanceTransform tr = mesh::instance_transform_identity();
			tr.translation = step * (double)i;
			inst.transforms.push(tr);
		}
		return val_instances(inst, self.ev.allocator);
	}

	PolyMesh? arrayed = mesh::op_array(target.mesh, count, step, self.ev.allocator);
	if (catch arrayed)
	{
		self.set_errorf(e.line, e.col, "%s() count must be in 1..%d with finite step", e.call.callee, mesh::MAX_ARRAY_COUNT);
		return EVAL_ERROR~;
	}
	return val_mesh_from(arrayed, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_op_radial(&self, Program* prog, Expr e, Value* target, CallArg[] args, String target_hint = "")
{
	int count = 0;
	bool has_count = false;
	double radius = 0.0;
	Axis axis = Y;
	bool instanced = false;
	sz pos = 0;

	foreach (arg : args)
	{
		if ((arg.name.len == 0 && pos == 2) || arg.name == "axis")
		{
			axis = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			if (arg.name.len == 0) pos++;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: count = self.expect_int(&v, arg.line, arg.col, "radial count")!; has_count = true;
				case 1: radius = self.expect_num(&v, arg.line, arg.col, "radial radius")!;
				default:
					self.set_error(arg.line, arg.col, "radial() accepts at most 3 arguments (n, r=0, axis=y)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "n": case "count":  count = self.expect_int(&v, arg.line, arg.col, "radial count")!; has_count = true;
				case "r": case "radius": radius = self.expect_num(&v, arg.line, arg.col, "radial radius")!;
				case "instanced":        instanced = self.expect_bool(&v, arg.line, arg.col, "radial instanced")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, e.call.callee);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_count)
	{
		self.set_errorf(e.line, e.col, "%s() requires count 'n'", e.call.callee);
		return EVAL_ERROR~;
	}
	if (target.kind == GROUP && !instanced)
	{
		self.set_errorf(e.line, e.col, "%s() on a group requires instanced=true", e.call.callee);
		return EVAL_ERROR~;
	}

	if (instanced)
	{
		if (count < 1 || count > mesh::MAX_INSTANCE_COUNT || !math::is_finite(radius))
		{
			self.set_errorf(e.line, e.col, "%s(instanced=true) count must be in 1..%d with finite radius", e.call.callee, mesh::MAX_INSTANCE_COUNT);
			return EVAL_ERROR~;
		}
		ProtoId pid = self.intern_instance_target(target, target_hint, e.line, e.col)!;
		SceneInstanceSet inst;
		inst.init(self.ev.allocator, pid);
		defer catch inst.free();
		inst.transforms.reserve((sz)count);

		Vec3d radial_offset;
		switch (axis)
		{
			case X: radial_offset = { 0.0, radius, 0.0 };
			case Y: radial_offset = { radius, 0.0, 0.0 };
			case Z: radial_offset = { radius, 0.0, 0.0 };
		}
		Vec3d axis_vec = axis_to_vec3d(axis);
		double angle_step = (2.0 * math::PI) / (double)count;
		for (int i = 0; i < count; i++)
		{
			Vec4d q = quat_from_axis_angle_rad(axis_vec, angle_step * (double)i);
			InstanceTransform tr = mesh::instance_transform_identity();
			tr.translation = kmath::quat_rotate_vec3d(q, radial_offset);
			tr.rotation = q;
			inst.transforms.push(tr);
		}
		return val_instances(inst, self.ev.allocator);
	}

	PolyMesh? out = mesh::op_radial(target.mesh, count, radius, axis, self.ev.allocator);
	if (catch out)
	{
		self.set_errorf(e.line, e.col, "%s() count must be in 1..%d with finite radius", e.call.callee, mesh::MAX_ARRAY_COUNT);
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn void? EvalCtx.collect_merge_meshes(&self, Value* v, List {PolyMesh}* out_meshes, bool* first_smooth, bool* first_pivot, bool* have_first, bool* have_non_empty, sz line, sz col)
{
	if (v.kind == INSTANCES)
	{
		self.set_error(line, col, "merge() flattens geometry and does not accept instances; use group(...) to combine instanced sets");
		return EVAL_ERROR~;
	}
	if (v.kind == MESH)
	{
		bool is_non_empty = !v.mesh.is_empty();
		// Prefer metadata (`smooth_set`, `pivot_set`) from the first non-empty input so `merge(empty(), a)` equals `a`.
		if (!*have_first || (!*have_non_empty && is_non_empty))
		{
			*first_smooth = v.smooth_set;
			*first_pivot = v.pivot_set;
			*have_first = true;
			if (is_non_empty) *have_non_empty = true;
		}
		PolyMesh cloned = v.mesh.clone(self.ev.allocator);
		if (!v.smooth_set)
		{
			cloned.smooth_shading = self.ev.scene.default_smooth;
			cloned.smooth_angle_deg = self.ev.scene.default_smooth_angle;
		}
		out_meshes.push(cloned);
		return;
	}
	if (v.kind == LIST || v.kind == TUPLE)
	{
		foreach (&el : *v.elems)
		{
			self.collect_merge_meshes(el, out_meshes, first_smooth, first_pivot, have_first, have_non_empty, line, col)!;
		}
		return;
	}
	self.set_error(line, col, "merge() expects meshes or lists of meshes");
	return EVAL_ERROR~;
}

fn void clear_mesh_anims(PolyMesh* m) @private
{
	foreach (&a : m.anims) a.free();
	m.anims.clear();
}

fn void EvalCtx.warn_dropped_mesh_anims(&self)
{
	self.res.warnings.push(string::format(
		self.ev.allocator,
		"animation attached to mesh was dropped by boolean/merge op; use group(...) to keep animated parts separate"
	));
}

fn Value? EvalCtx.eval_op_merge(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	self.reject_kwargs(args, e.call.callee)!;
	if (piped == null && args.len == 0)
	{
		self.set_errorf(e.line, e.col, "%s() requires at least one mesh or list of meshes", e.call.callee);
		return EVAL_ERROR~;
	}

	List {PolyMesh} collected;
	collected.init(self.ev.allocator);
	defer
	{
		foreach (&m : collected) m.free();
		collected.free();
	}

	bool first_smooth = false;
	bool first_pivot = false;
	bool have_first = false;
	bool have_non_empty = false;

	if (piped != null)
	{
		self.collect_merge_meshes(piped, &collected, &first_smooth, &first_pivot, &have_first, &have_non_empty, e.line, e.col)!;
	}
	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		self.collect_merge_meshes(&v, &collected, &first_smooth, &first_pivot, &have_first, &have_non_empty, arg.line, arg.col)!;
	}

	foreach (&m : collected)
	{
		if (m.has_animations())
		{
			self.warn_dropped_mesh_anims();
			break;
		}
	}

	List {PolyMesh} non_empty;
	non_empty.tinit(collected.len());
	foreach (&m : collected)
	{
		if (!m.is_empty()) non_empty.push(*m);
	}

	PolyMesh[] merge_inputs = non_empty.len() > 0 ? non_empty.array_view() : collected.array_view();
	PolyMesh merged = mesh::op_merge(merge_inputs, self.ev.allocator);
	clear_mesh_anims(&merged);
	if (merge_inputs.len > 0)
	{
		merged.collider = merge_inputs[0].collider;
		if (!merge_inputs[0].extras.is_empty()) merged.extras.merge_from(&merge_inputs[0].extras);
	}
	return val_mesh(merged, self.ev.allocator, first_smooth, first_pivot);
}

fn String make_unique_group_child_name(SceneGroup* grp, String hint, sz* auto_idx) @local
{
	if (hint.len > 0 && !grp.has_child(hint)) return hint;
	if (hint.len > 0)
	{
		for (sz k = 0; ; k++)
		{
			String cand = string::tformat("%s_%d", hint, k);
			if (!grp.has_child(cand)) return cand;
		}
	}
	for (;;)
	{
		String cand = string::tformat("child_%d", (*auto_idx)++);
		if (!grp.has_child(cand)) return cand;
	}
}

fn void? EvalCtx.add_group_child_value(
	&self,
	SceneGroup* grp,
	String hint,
	bool explicit_name,
	Value* val,
	sz* auto_idx,
	sz line,
	sz col
) => @pool()
{
	switch (val.kind)
	{
		case MESH:
			if (explicit_name && grp.has_child(hint))
			{
				self.set_errorf(line, col, "group(): duplicate child name '%s'", hint);
				return EVAL_ERROR~;
			}
			String cname = explicit_name ? hint : make_unique_group_child_name(grp, hint, auto_idx);
			PolyMesh m = *val.mesh;
			alloc::free(val.allocator, val.mesh);
			if (val.bake_src != null)
			{
				val.bake_src.high.free();
				alloc::free(val.allocator, val.bake_src);
			}
			bool smooth_set = val.smooth_set;
			bool pivot_set = val.pivot_set;
			*val = {};
			self.apply_mesh_scene_defaults(&m, smooth_set, pivot_set);
			self.check_mesh_anim_pivot_warning(cname, &m, pivot_set);
			grp.add_mesh(cname, m);
			return;

		case GROUP:
			if (explicit_name && grp.has_child(hint))
			{
				self.set_errorf(line, col, "group(): duplicate child name '%s'", hint);
				return EVAL_ERROR~;
			}
			String cname = explicit_name ? hint : make_unique_group_child_name(grp, hint, auto_idx);
			SceneGroup sub = *val.group;
			alloc::free(val.allocator, val.group);
			*val = {};
			grp.add_group(cname, sub);
			return;

		case INSTANCES:
			if (explicit_name && grp.has_child(hint))
			{
				self.set_errorf(line, col, "group(): duplicate child name '%s'", hint);
				return EVAL_ERROR~;
			}
			String cname = explicit_name ? hint : make_unique_group_child_name(grp, hint, auto_idx);
			SceneInstanceSet inst = *val.inst_set;
			alloc::free(val.allocator, val.inst_set);
			*val = {};
			grp.add_instances(cname, inst);
			return;

		case LIGHT:
			if (explicit_name && grp.has_child(hint))
			{
				self.set_errorf(line, col, "group(): duplicate child name '%s'", hint);
				return EVAL_ERROR~;
			}
			String cname = explicit_name ? hint : make_unique_group_child_name(grp, hint, auto_idx);
			mesh::SceneLight light = *val.light;
			alloc::free(val.allocator, val.light);
			*val = {};
			grp.add_light(cname, light);
			return;

		case CAMERA:
			if (explicit_name && grp.has_child(hint))
			{
				self.set_errorf(line, col, "group(): duplicate child name '%s'", hint);
				return EVAL_ERROR~;
			}
			String cname = explicit_name ? hint : make_unique_group_child_name(grp, hint, auto_idx);
			mesh::SceneCamera cam = *val.camera;
			alloc::free(val.allocator, val.camera);
			*val = {};
			grp.add_camera(cname, cam);
			return;

		case SOCKET:
			if (explicit_name && grp.has_child(hint))
			{
				self.set_errorf(line, col, "group(): duplicate child name '%s'", hint);
				return EVAL_ERROR~;
			}
			String cname = explicit_name ? hint : make_unique_group_child_name(grp, hint, auto_idx);
			mesh::SceneSocket sock = *val.socket;
			alloc::free(val.allocator, val.socket);
			*val = {};
			grp.add_socket(cname, sock);
			return;

		case LIST:
			if (val.elems == null) return;
			foreach (i, &el : *val.elems)
			{
				if (!explicit_name && (el.kind == TUPLE || el.kind == LIST) && el.elems != null && el.elems.len() == 2)
				{
					Value* first = el.elems.get_ref(0);
					Value* second = el.elems.get_ref(1);
					bool valid_child = second.kind == MESH || second.kind == GROUP || second.kind == INSTANCES
						|| second.kind == LIGHT || second.kind == CAMERA || second.kind == SOCKET;
					if (first.kind == STRING && first.str.len > 0 && valid_child)
					{
						self.add_group_child_value(grp, first.str, true, second, auto_idx, line, col)!;
						continue;
					}
				}
				String el_hint = explicit_name ? string::tformat("%s_%d", hint, i) : "";
				self.add_group_child_value(grp, el_hint, false, el, auto_idx, line, col)!;
			}
			return;

		default:
			self.set_error(line, col, "group() children must be meshes, groups, instance sets, lights, cameras, sockets, or lists of them");
			return EVAL_ERROR~;
	}
}

fn Value? EvalCtx.eval_op_group(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	SceneGroup grp;
	grp.init(self.ev.allocator);
	defer catch grp.free();

	sz auto_idx = 0;
	if (piped != null)
	{
		self.add_group_child_value(&grp, "", false, piped, &auto_idx, e.line, e.col)!;
	}

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len > 0)
		{
			self.add_group_child_value(&grp, arg.name, true, &v, &auto_idx, arg.line, arg.col)!;
		}
		else
		{
			// Derive a clean default node name from an identifier expression (stripping leading `_`).
			String hint = derive_ident_hint(prog, arg.value);
			self.add_group_child_value(&grp, hint, false, &v, &auto_idx, arg.line, arg.col)!;
		}
	}

	return val_group(grp, self.ev.allocator);
}

fn void? EvalCtx.append_extra_value_json(&self, Value* v, DString* out, sz line, sz col, int depth = 0)
{
	if (depth > 16)
	{
		self.set_error(line, col, "extras() nested value exceeds maximum depth (16)");
		return EVAL_ERROR~;
	}
	switch (v.kind)
	{
		case STRING:
			mesh::append_json_escaped_string(out, v.str);
			return;
		case BOOL:
			out.append_string(v.flag ? "true" : "false");
			return;
		case NUMBER:
			if (!math::is_finite(v.num))
			{
				self.set_error(line, col, "extras() numeric value must be finite");
				return EVAL_ERROR~;
			}
			double n = v.num == 0.0 ? 0.0 : v.num;
			if (math::floor(n) == n && math::abs(n) < 9007199254740992.0)
			{
				out.appendf("%d", (long)n);
			}
			else
			{
				out.appendf("%.9g", n);
			}
			return;
		case LIST:
		case TUPLE:
			out.append_char('[');
			if (v.elems != null)
			{
				foreach (i, &el : *v.elems)
				{
					if (i > 0) out.append_char(',');
					self.append_extra_value_json(el, out, line, col, depth + 1)!;
				}
			}
			out.append_char(']');
			return;
		case RECORD:
			out.append_char('{');
			if (v.fields != null)
			{
				foreach (i, &f : *v.fields)
				{
					if (i > 0) out.append_char(',');
					mesh::append_json_escaped_string(out, f.key);
					out.append_char(':');
					self.append_extra_value_json(&f.val, out, line, col, depth + 1)!;
				}
			}
			out.append_char('}');
			return;
		default:
			self.set_error(line, col, "extras() values must be strings, booleans, finite numbers, lists/tuples, or records");
			return EVAL_ERROR~;
	}
}

fn Value? EvalCtx.eval_op_extras(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	CallArg[] rest;
	Value target = self.extract_mesh_sdf_or_group_target(prog, e, args, piped, false, true, &rest, allow_instances: true, allow_scene_nodes: true)!;
	defer target.free();

	if (rest.len == 0)
	{
		self.set_error(e.line, e.col, "extras() requires at least one keyword argument (e.g. extras(walk=true))");
		return EVAL_ERROR~;
	}

	mesh::NodeExtras* dst;
	switch (target.kind)
	{
		case MESH:      dst = &target.mesh.extras;
		case GROUP:     dst = &target.group.extras;
		case INSTANCES: dst = &target.inst_set.extras;
		case LIGHT:     dst = &target.light.extras;
		case CAMERA:    dst = &target.camera.extras;
		case SOCKET:    dst = &target.socket.extras;
		default:        unreachable();
	}
	foreach (arg : rest)
	{
		if (arg.name.len == 0)
		{
			self.set_error(arg.line, arg.col, "extras() only accepts keyword arguments (key=value)");
			return EVAL_ERROR~;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		@pool()
		{
			DString jbuf;
			jbuf.tinit(32);
			self.append_extra_value_json(&v, &jbuf, arg.line, arg.col)!;
			dst.set(arg.name, jbuf.str_view());
		};
	}

	Value out = target;
	target = {};
	return out;
}

fn mesh::ColliderMode? EvalCtx.parse_collider_arg(&self, Program* prog, ExprId eid, sz line, sz col)
{
	Expr arg = *prog.expr(eid);
	if (arg.kind == IDENT && !self.has_bound_ident(arg.name))
	{
		if (try mode = mesh::parse_collider_mode(arg.name)) return mode;
	}
	Value v = self.eval_expr(prog, eid)!;
	defer v.free();
	if (v.kind == STRING)
	{
		if (try mode = mesh::parse_collider_mode(v.str)) return mode;
		self.set_errorf(
			line, col,
			"Unknown collider mode '%s' (expected 'none', 'box', 'sphere', 'capsule', 'convex', 'quickhull', 'hull', or 'mesh')",
			v.str
		);
		return EVAL_ERROR~;
	}
	self.set_error(
		line, col,
		"collider() mode must be 'none', 'box', 'sphere', 'capsule', 'convex', 'quickhull', 'hull', or 'mesh'"
	);
	return EVAL_ERROR~;
}

fn void collect_group_meshes_xform(SceneGroup* grp, Mat4d parent_xform, List {PolyMesh}* out, Allocator allocator) @local
{
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (c.mesh.is_empty()) continue;
				PolyMesh copy = c.mesh.clone(allocator);
				copy.transform(cur);
				out.push(copy);
			case GROUP:
				if (c.group != null)
				{
					collect_group_meshes_xform(c.group, cur, out, allocator);
				}
			case INSTANCES:
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn void apply_group_collider_recursive(
	SceneGroup* grp,
	mesh::ColliderMode mode,
	bool trigger,
	bool only) @local
{
	grp.collider = NONE;
	grp.collider_is_trigger = false;
	grp.clear_collider_proxy();
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				c.mesh.collider = mode;
				c.mesh.collider_is_trigger = trigger;
				c.mesh.collider_only = only;
				c.mesh.clear_collider_proxy();
			case GROUP:
				if (c.group != null)
				{
					apply_group_collider_recursive(c.group, mode, trigger, only);
				}
			case INSTANCES:
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn Value? EvalCtx.eval_op_collider(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	if (args.len == 0)
	{
		self.set_error(e.line, e.col, "collider() expects a mode or proxy mesh/group (e.g. collider('convex', trigger=false, visual=true))");
		return EVAL_ERROR~;
	}

	bool has_mode = false;
	mesh::ColliderMode mode = mesh::ColliderMode.CONVEX;
	bool trigger = false;
	bool visual = true;
	bool has_proxy = false;
	PolyMesh proxy_mesh;
	proxy_mesh.init(self.ev.allocator);
	defer proxy_mesh.free();

	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name == "mode")
		{
			mode = self.parse_collider_arg(prog, arg.value, arg.line, arg.col)!;
			has_mode = true;
			continue;
		}
		if (arg.name == "proxy")
		{
			Value pv = self.eval_expr(prog, arg.value)!;
			defer pv.free();
			if (pv.kind == MESH)
			{
				proxy_mesh.free();
				proxy_mesh = pv.mesh.clone(self.ev.allocator);
				has_proxy = true;
			}
			else if (pv.kind == GROUP)
			{
				List {PolyMesh} collected;
				collected.init(self.ev.allocator);
				defer
				{
					foreach (&cm : collected) cm.free();
					collected.free();
				}
				collect_group_meshes_xform(pv.group, kmath::mat4d_identity(), &collected, self.ev.allocator);
				proxy_mesh.free();
				proxy_mesh = mesh::op_merge(collected.array_view(), self.ev.allocator);
				has_proxy = true;
			}
			else
			{
				self.set_error(arg.line, arg.col, "collider() proxy must be a mesh or group");
				return EVAL_ERROR~;
			}
			continue;
		}
		if (arg.name == "trigger")
		{
			Value v = self.eval_expr(prog, arg.value)!;
			defer v.free();
			trigger = self.expect_bool(&v, arg.line, arg.col, "collider trigger")!;
			continue;
		}
		if (arg.name == "visual")
		{
			Value v = self.eval_expr(prog, arg.value)!;
			defer v.free();
			visual = self.expect_bool(&v, arg.line, arg.col, "collider visual")!;
			continue;
		}
		if (arg.name.len > 0)
		{
			self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'collider'", arg.name);
			return EVAL_ERROR~;
		}

		if (pos > 0)
		{
			self.set_error(arg.line, arg.col, "collider() accepts at most 1 positional argument (mode or proxy mesh/group)");
			return EVAL_ERROR~;
		}
		pos++;

		Expr aexpr = *prog.expr(arg.value);
		if (aexpr.kind == IDENT && !self.has_bound_ident(aexpr.name))
		{
			if (try parsed = mesh::parse_collider_mode(aexpr.name))
			{
				mode = parsed;
				has_mode = true;
				continue;
			}
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (v.kind == STRING)
		{
			if (try parsed = mesh::parse_collider_mode(v.str))
			{
				mode = parsed;
				has_mode = true;
				continue;
			}
			self.set_errorf(
				arg.line, arg.col,
				"Unknown collider mode '%s' (expected 'none', 'box', 'sphere', 'capsule', 'convex', 'quickhull', 'hull', or 'mesh')",
				v.str
			);
			return EVAL_ERROR~;
		}
		if (v.kind == MESH)
		{
			proxy_mesh.free();
			proxy_mesh = v.mesh.clone(self.ev.allocator);
			has_proxy = true;
			continue;
		}
		if (v.kind == GROUP)
		{
			List {PolyMesh} collected;
			collected.init(self.ev.allocator);
			defer
			{
				foreach (&cm : collected) cm.free();
				collected.free();
			}
			collect_group_meshes_xform(v.group, kmath::mat4d_identity(), &collected, self.ev.allocator);
			proxy_mesh.free();
			proxy_mesh = mesh::op_merge(collected.array_view(), self.ev.allocator);
			has_proxy = true;
			continue;
		}
		self.set_error(arg.line, arg.col, "collider() expects a mode string/identifier or a proxy mesh/group");
		return EVAL_ERROR~;
	}

	if (!has_mode && !has_proxy)
	{
		self.set_error(e.line, e.col, "collider() requires a mode or proxy mesh/group");
		return EVAL_ERROR~;
	}

	bool only = !visual;
	PolyMesh* proxy_ptr = has_proxy ? &proxy_mesh : null;
	if (target.kind == GROUP)
	{
		if (proxy_ptr != null)
		{
			// Attach a proxy once on the group node instead of duplicating it onto every child mesh.
			apply_group_collider_recursive(target.group, NONE, false, only);
			target.group.collider = mode;
			target.group.collider_is_trigger = trigger;
			target.group.set_collider_proxy(proxy_ptr);
		}
		else
		{
			apply_group_collider_recursive(target.group, mode, trigger, only);
		}
	}
	else
	{
		target.mesh.collider = mode;
		target.mesh.collider_is_trigger = trigger;
		target.mesh.collider_only = only;
		if (proxy_ptr != null)
		{
			target.mesh.set_collider_proxy(proxy_ptr);
		}
		else
		{
			target.mesh.clear_collider_proxy();
		}
	}

	Value out = *target;
	*target = {};
	return out;
}

fn Value? EvalCtx.eval_group_mat(&self, Program* prog, Expr e, Value* target, CallArg[] args) => @pool()
{
	if (args.len == 0)
	{
		self.set_error(e.line, e.col, "mat() requires a material, material name, or PBR keyword properties");
		return EVAL_ERROR~;
	}

	bool has_faces = false;
	FaceSelector faces_sel;
	CallArg[] mat_args = alloc::new_array(tmem, CallArg, args.len);
	sz n_mat = 0;

	foreach (arg : args)
	{
		if (arg.name == "faces")
		{
			faces_sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			has_faces = true;
			continue;
		}
		mat_args[n_mat++] = arg;
	}

	// Probe `eval_op_mat` once on a single triangle so args and inline Tex-Pipes are only evaluated once.
	PolyMesh probe;
	probe.init(self.ev.allocator);
	uint v0 = probe.add_vert({ 0.0, 0.0, 0.0 });
	uint v1 = probe.add_vert({ 1.0, 0.0, 0.0 });
	uint v2 = probe.add_vert({ 0.0, 0.0, 1.0 });
	uint[3] tri = { v0, v1, v2 };
	probe.add_face(tri[..]);
	Value probe_val = val_mesh(probe, self.ev.allocator);
	Value resolved = self.eval_op_mat(prog, e, &probe_val, mat_args[:n_mat])!;
	defer resolved.free();
	MatId mat_id = resolved.mesh.faces[0].material;

	apply_group_material_recursive(target.group, has_faces, faces_sel, mat_id);
	Value out = *target;
	*target = {};
	return out;
}

fn void apply_group_tag_mode_recursive(SceneGroup* grp, FaceSelector faces_sel, String tag_name, TagOpMode mode) @local
{
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				switch (mode)
				{
					case SET:    mesh::op_set_faces_tag(&c.mesh, faces_sel, tag_name);
					case ADD:    mesh::op_add_faces_tag(&c.mesh, faces_sel, tag_name);
					case REMOVE: mesh::op_remove_faces_tag(&c.mesh, faces_sel, tag_name);
				}
			case GROUP:
				if (c.group != null) apply_group_tag_mode_recursive(c.group, faces_sel, tag_name, mode);
			case INSTANCES:
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn Value? EvalCtx.eval_group_tag_mode(&self, Program* prog, Expr e, Value* target, CallArg[] args, TagOpMode mode)
{
	String op_name = e.call.callee;
	Value name_val;
	defer name_val.free();
	bool has_name = false;
	FaceSelector faces_sel = { .kind = ALL };
	String[*] pos_names = { "name", "faces" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], op_name)!;
		if (key == "faces" || key == "sel")
		{
			faces_sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "name": case "tag": case "region":
				if (v.kind != STRING)
				{
					self.set_errorf(arg.line, arg.col, "%s() region tag name must be a string", op_name);
					return EVAL_ERROR~;
				}
				foreach (ch : v.str)
				{
					if (ch == mesh::REGION_TAG_SEP)
					{
						self.set_errorf(arg.line, arg.col, "%s() tag name cannot contain control character 0x1f", op_name);
						return EVAL_ERROR~;
					}
				}
				name_val.free();
				name_val = v;
				v = {};
				has_name = true;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, op_name);
				return EVAL_ERROR~;
		}
	}

	if (!has_name)
	{
		self.set_errorf(e.line, e.col, "%s() requires a region tag name string", op_name);
		return EVAL_ERROR~;
	}

	apply_group_tag_mode_recursive(target.group, faces_sel, name_val.str, mode);
	Value out = *target;
	*target = {};
	return out;
}

fn mesh::Side? parse_side_string(String s) @local => @pool()
{
	switch (s.to_lower_tcopy())
	{
		case "front":  case "+z": return mesh::Side.FRONT;
		case "back":   case "-z": return mesh::Side.BACK;
		case "right":  case "+x": return mesh::Side.RIGHT;
		case "left":   case "-x": return mesh::Side.LEFT;
		case "top":    case "+y": return mesh::Side.TOP;
		case "bottom": case "-y": return mesh::Side.BOTTOM;
		default:                  return EVAL_ERROR~;
	}
}

fn mesh::Side? EvalCtx.parse_side_arg(&self, Program* prog, ExprId eid, sz line, sz col)
{
	Expr arg = *prog.expr(eid);
	if (arg.kind == IDENT && !self.has_bound_ident(arg.name))
	{
		if (try s = parse_side_string(arg.name)) return s;
	}
	if (arg.kind == UNARY && arg.unary.op == NEG)
	{
		Expr inner = *prog.expr(arg.unary.operand);
		if (inner.kind == IDENT && !self.has_bound_ident(inner.name) && is_axis_ident_name(inner.name))
		{
			char[2] signed_axis = { '-', inner.name[0] };
			if (try s = parse_side_string((String)signed_axis[..])) return s;
		}
	}
	Value v = self.eval_expr(prog, eid)!;
	defer v.free();
	if (v.kind == STRING)
	{
		if (try s = parse_side_string(v.str)) return s;
		self.set_errorf(line, col, "Unknown side '%s' (expected front, back, right, left, top, bottom, or ±x/±y/±z)", v.str);
		return EVAL_ERROR~;
	}
	self.set_error(line, col, "against() side must be front, back, right, left, top, bottom, or ±x/±y/±z");
	return EVAL_ERROR~;
}

fn Vec3d compute_against_delta(
	Aabb3d box,
	Vec3d target_min,
	Vec3d target_max,
	mesh::Side side,
	double gap,
	double embed,
	bool has_at,
	Vec2d at) @local
{
	double offset = gap - embed;
	Vec3d tc = (target_min + target_max) * 0.5;
	Vec3d mc = box.center();
	double dx = 0.0;
	double dy = 0.0;
	double dz = 0.0;

	switch (side)
	{
		case FRONT:
			dz = (target_max.z + offset) - box.min.z;
			if (has_at)
			{
				dx = (tc.x + at.x) - mc.x;
				dy = (tc.y + at.y) - mc.y;
			}
		case BACK:
			dz = (target_min.z - offset) - box.max.z;
			if (has_at)
			{
				dx = (tc.x + at.x) - mc.x;
				dy = (tc.y + at.y) - mc.y;
			}
		case RIGHT:
			dx = (target_max.x + offset) - box.min.x;
			if (has_at)
			{
				dz = (tc.z + at.x) - mc.z;
				dy = (tc.y + at.y) - mc.y;
			}
		case LEFT:
			dx = (target_min.x - offset) - box.max.x;
			if (has_at)
			{
				dz = (tc.z + at.x) - mc.z;
				dy = (tc.y + at.y) - mc.y;
			}
		case TOP:
			dy = (target_max.y + offset) - box.min.y;
			if (has_at)
			{
				dx = (tc.x + at.x) - mc.x;
				dz = (tc.z + at.y) - mc.z;
			}
		case BOTTOM:
			dy = (target_min.y - offset) - box.max.y;
			if (has_at)
			{
				dx = (tc.x + at.x) - mc.x;
				dz = (tc.z + at.y) - mc.z;
			}
	}
	return { dx, dy, dz };
}

fn Aabb3d mesh_aabb_with_selector(PolyMesh* m, Mat4d xform, bool has_sel, FaceSelector sel) @local => @pool()
{
	Aabb3d box;
	if (m == null || m.verts.len() == 0) return box;
	if (!has_sel)
	{
		foreach (v : m.verts) box.expand(xform.mul_point(v));
		return box;
	}
	List {sz} ids = mesh::select_faces(m, sel, tmem);
	foreach (fi : ids)
	{
		Face f = m.faces[fi];
		for (sz k = 0; k < f.count; k++)
		{
			box.expand(xform.mul_point(m.verts[(sz)m.face_verts[f.start + k]]));
		}
	}
	return box;
}

fn Aabb3d group_aabb_with_selector(
	SceneGroup* grp,
	Mat4d parent_xform,
	mesh::Scene* scene,
	bool has_sel,
	FaceSelector sel) @local
{
	if (grp == null) return {};
	if (!has_sel) return grp.aabb(parent_xform, scene);
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	Aabb3d box;
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				box.merge(mesh_aabb_with_selector(&c.mesh, cur, true, sel));
			case GROUP:
				if (c.group != null) box.merge(group_aabb_with_selector(c.group, cur, scene, true, sel));
			case INSTANCES:
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
	return box;
}

fn Value? EvalCtx.eval_op_against(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	Value ref_val;
	defer ref_val.free();
	bool has_ref = false;
	mesh::Side side = mesh::Side.FRONT;
	bool has_at = false;
	Vec2d at = { 0.0, 0.0 };
	double embed = 0.0;
	double gap = 0.0;
	bool has_target_faces = false;
	FaceSelector target_faces_sel;
	String[*] pos_names = { "target", "side", "at", "embed", "gap" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "against")!;
		if (key == "side")
		{
			side = self.parse_side_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		if (key == "target_faces")
		{
			target_faces_sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			has_target_faces = true;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "target":
				ref_val.free();
				ref_val = v;
				v = {};
				has_ref = true;
			case "at":
				at = self.expect_vec2(&v, arg.line, arg.col, "against at")!;
				has_at = true;
			case "embed":
				embed = self.expect_num(&v, arg.line, arg.col, "against embed")!;
			case "gap":
				gap = self.expect_num(&v, arg.line, arg.col, "against gap")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'against'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (!has_ref)
	{
		self.set_error(e.line, e.col, "against() requires a target mesh, group, or part/group name");
		return EVAL_ERROR~;
	}

	Aabb3d tbox;
	if (ref_val.kind == MESH)
	{
		tbox = mesh_aabb_with_selector(ref_val.mesh, kmath::mat4d_identity(), has_target_faces, target_faces_sel);
	}
	else if (ref_val.kind == GROUP)
	{
		tbox = group_aabb_with_selector(ref_val.group, kmath::mat4d_identity(), &self.ev.scene, has_target_faces, target_faces_sel);
	}
	else if (ref_val.kind == STRING)
	{
		if (try nref = self.ev.scene.find_node_by_path(ref_val.str))
		{
			if (nref.is_group)
			{
				tbox = group_aabb_with_selector(nref.group, nref.parent_xform, &self.ev.scene, has_target_faces, target_faces_sel);
			}
			else
			{
				tbox = mesh_aabb_with_selector(nref.mesh, nref.parent_xform, has_target_faces, target_faces_sel);
			}
		}
		else
		{
			self.set_errorf(e.line, e.col, "against(): target part or group '%s' not found in scene", ref_val.str);
			return EVAL_ERROR~;
		}
	}
	else
	{
		self.set_error(e.line, e.col, "against() target must be a mesh, group, or part/group name string");
		return EVAL_ERROR~;
	}

	if (!tbox.valid)
	{
		self.set_error(
			e.line,
			e.col,
			has_target_faces ? "against(): target_faces matched no geometry" : "against() target has no geometry");
		return EVAL_ERROR~;
	}

	if (target.kind == GROUP)
	{
		Aabb3d gbox = target.group.aabb(kmath::mat4d_identity(), &self.ev.scene);
		if (gbox.valid)
		{
			Vec3d d = compute_against_delta(gbox, tbox.min, tbox.max, side, gap, embed, has_at, at);
			if (d.x != 0.0 || d.y != 0.0 || d.z != 0.0) target.group.move(d.x, d.y, d.z);
		}
	}
	else
	{
		mesh::op_against(target.mesh, tbox.min, tbox.max, side, gap, embed, has_at, at);
	}

	Value out = *target;
	*target = {};
	return out;
}

fn Value? EvalCtx.eval_op_carve_curve(&self, Program* prog, Expr e, Value* target, CallArg[] args) => @pool()
{
	List {Vec3d} path_pts;
	path_pts.tinit();
	bool has_path = false;
	double width = 2.0;
	double depth = 0.0;
	double falloff = 1.5;
	bool flatten = true;
	bool has_target_y = false;
	double target_y = 0.0;
	double bank = 0.0;
	String[*] pos_names = { "path", "width", "depth", "falloff", "flatten", "target_y", "bank" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "carve_curve")!;
		switch (key)
		{
			case "path":
				path_pts.clear();
				self.extract_curve_points(&v, arg.line, arg.col, "carve_curve path", &path_pts)!;
				has_path = true;
			case "width":
				width = self.expect_num(&v, arg.line, arg.col, "carve_curve width")!;
			case "depth":
				depth = self.expect_num(&v, arg.line, arg.col, "carve_curve depth")!;
			case "falloff":
				falloff = self.expect_num(&v, arg.line, arg.col, "carve_curve falloff")!;
			case "flatten":
				flatten = self.expect_bool(&v, arg.line, arg.col, "carve_curve flatten")!;
			case "target_y":
				target_y = self.expect_num(&v, arg.line, arg.col, "carve_curve target_y")!;
				has_target_y = true;
			case "bank":
				bank = self.expect_num(&v, arg.line, arg.col, "carve_curve bank")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'carve_curve'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (!has_path || path_pts.len() == 0)
	{
		self.set_error(e.line, e.col, "carve_curve() requires a non-empty path list or curve");
		return EVAL_ERROR~;
	}
	mesh::op_carve_curve(target.mesh, path_pts.array_view(), width, depth, falloff, flatten, has_target_y, target_y, bank);
	Value out = *target;
	*target = {};
	return out;
}

fn mesh::VColorChannel? EvalCtx.parse_vcolor_channel_arg(&self, Program* prog, ExprId eid, sz line, sz col) => @pool()
{
	DString word;
	word.tinit(16);
	self.parse_enum_word_arg(prog, eid, line, col, "paint_vcolor channel", &word)!;
	switch (word.str_view().to_lower_tcopy())
	{
		case "r":    return mesh::VColorChannel.R;
		case "g":    return mesh::VColorChannel.G;
		case "b":    return mesh::VColorChannel.B;
		case "a":    return mesh::VColorChannel.A;
		case "rgba": return mesh::VColorChannel.RGBA;
		default:
			self.set_error(line, col, "paint_vcolor() channel must be one of: r, g, b, a, rgba");
			return EVAL_ERROR~;
	}
}

fn mesh::VColorSource? EvalCtx.parse_vcolor_source_arg(&self, Program* prog, ExprId eid, sz line, sz col) => @pool()
{
	DString word;
	word.tinit(16);
	self.parse_enum_word_arg(prog, eid, line, col, "paint_vcolor by", &word)!;
	switch (word.str_view().to_lower_tcopy())
	{
		case "slope":    return mesh::VColorSource.SLOPE;
		case "height":   return mesh::VColorSource.HEIGHT;
		case "curve":    return mesh::VColorSource.CURVE;
		case "noise":    return mesh::VColorSource.NOISE;
		case "tag":      return mesh::VColorSource.TAG;
		case "ao":       return mesh::VColorSource.AO;
		case "constant": return mesh::VColorSource.CONSTANT;
		case "image":    return mesh::VColorSource.IMAGE;
		case "contact":  return mesh::VColorSource.CONTACT;
		case "sky":      return mesh::VColorSource.SKY;
		default:
			self.set_error(line, col, "paint_vcolor() by must be one of: slope, height, curve, noise, tag, ao, constant, image, contact, sky");
			return EVAL_ERROR~;
	}
}

fn mesh::VColorBlend? EvalCtx.parse_vcolor_blend_arg(&self, Program* prog, ExprId eid, sz line, sz col) => @pool()
{
	DString word;
	word.tinit(16);
	self.parse_enum_word_arg(prog, eid, line, col, "paint_vcolor blend", &word)!;
	switch (word.str_view().to_lower_tcopy())
	{
		case "replace": return mesh::VColorBlend.REPLACE;
		case "max":     return mesh::VColorBlend.MAX;
		case "add":     return mesh::VColorBlend.ADD;
		case "mul":     return mesh::VColorBlend.MUL;
		default:
			self.set_error(line, col, "paint_vcolor() blend must be one of: replace, max, add, mul");
			return EVAL_ERROR~;
	}
}

fn void apply_paint_vcolor_to_mesh(
	PolyMesh* m,
	mesh::PaintVColorOpts opts,
	bool has_tag,
	String tag_str,
	bool has_faces,
	FaceSelector faces_sel) @local => @pool()
{
	if (m.is_empty()) return;

	bool[] mask = {};
	if (has_faces)
	{
		mask = alloc::new_array(tmem, bool, m.faces.len());
		List {sz} sel_ids = mesh::select_faces(m, faces_sel, tmem);
		foreach (fi : sel_ids)
		{
			if (fi < mask.len) mask[fi] = true;
		}
	}

	opts.tag_region_id = 0;
	if (opts.source == TAG && has_tag)
	{
		// Always match through `make_tag_selector` so multi-tagged faces are included.
		bool[] tag_mask = alloc::new_array(tmem, bool, m.faces.len());
		if (try tag_sel = mesh::make_tag_selector(tag_str))
		{
			List {sz} tag_ids = mesh::select_faces(m, tag_sel, tmem);
			foreach (fi : tag_ids)
			{
				if (fi < tag_mask.len && (!has_faces || mask[fi])) tag_mask[fi] = true;
			}
		}
		mask = tag_mask;
	}

	mesh::op_paint_vcolor(m, opts, mask);
}

fn void apply_paint_vcolor_to_group(
	SceneGroup* grp,
	Mat4d parent_xform,
	mesh::PaintVColorOpts opts,
	HashMap {usz, int}* mesh_ids,
	bool has_tag,
	String tag_str,
	bool has_faces,
	FaceSelector faces_sel) @local
{
	Mat4d cur_xform = parent_xform.mul(grp.local_matrix());
	bool has_xform = !cur_xform.is_identity();
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				mesh::PaintVColorOpts mesh_opts = opts;
				if (mesh_ids != null)
				{
					if (try id = (*mesh_ids)[(usz)&c.mesh]) mesh_opts.contact_exclude_mesh_id = id;
				}
				if (!has_xform)
				{
					apply_paint_vcolor_to_mesh(&c.mesh, mesh_opts, has_tag, tag_str, has_faces, faces_sel);
				}
				else
				{
					// Sample height/slope/curve/noise/contact in assembled group space without mutating local verts.
					PolyMesh tmp = c.mesh.clone(mem);
					defer tmp.free();
					tmp.transform(cur_xform);
					apply_paint_vcolor_to_mesh(&tmp, mesh_opts, has_tag, tag_str, has_faces, faces_sel);
					c.mesh.vcolors.clear();
					c.mesh.vcolors.reserve(tmp.vcolors.len());
					c.mesh.vcolors.push_all(tmp.vcolors.array_view());
					c.mesh.vcolor_mode = tmp.vcolor_mode;
				}
			case GROUP:
				if (c.group != null)
				{
					apply_paint_vcolor_to_group(c.group, cur_xform, opts, mesh_ids, has_tag, tag_str, has_faces, faces_sel);
				}
			case INSTANCES:
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn Value? EvalCtx.eval_op_paint_vcolor(&self, Program* prog, Expr e, Value* target, CallArg[] args) => @pool()
{
	List {Vec3d} path_pts;
	path_pts.tinit();
	mesh::PaintVColorOpts opts = {
		.channel = mesh::VColorChannel.R,
		.source = mesh::VColorSource.SLOPE,
		.blend = mesh::VColorBlend.REPLACE,
		.strength = 1.0,
		.invert = false,
		.blur = 0,
		.min_deg = 0.0,
		.max_deg = 90.0,
		.min_y = 0.0,
		.max_y = 1.0,
		.width = 1.0,
		.falloff = 1.0,
		.curve_3d = false,
		.freq = 1.0,
		.octaves = 4,
		.seed = 0,
		.lo = 0.0,
		.hi = 1.0,
		.radius = 1.0,
		.value = 1.0f,
		.color = { 1.0f, 1.0f, 1.0f, 1.0f },
		.img_uv_rect = { 0.0, 0.0, 1.0, 1.0 },
		.contact_exclude_mesh_id = -1,
		.lee = 1.0,
		.windward = 1.0,
		.overhang = 1.0,
		.sky_rays = mesh::SEAM_DEFAULT_SKY_RAYS,
	};
	Value contact_target;
	bool has_contact_target = false;
	defer if (has_contact_target) contact_target.free();
	String img_path = "";
	sz img_line = e.line;
	sz img_col = e.col;
	bool has_tag = false;
	String tag_str = "";
	bool has_faces = false;
	FaceSelector faces_sel;
	String[*] pos_names = { "channel", "by" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "paint_vcolor")!;
		switch (key)
		{
			case "channel":
				opts.channel = self.parse_vcolor_channel_arg(prog, arg.value, arg.line, arg.col)!;
				continue;
			case "by": case "source":
				opts.source = self.parse_vcolor_source_arg(prog, arg.value, arg.line, arg.col)!;
				continue;
			case "blend":
				opts.blend = self.parse_vcolor_blend_arg(prog, arg.value, arg.line, arg.col)!;
				continue;
			case "faces": case "sel":
				faces_sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
				has_faces = true;
				continue;
			default:
				break;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "strength":
				double s = self.expect_num(&v, arg.line, arg.col, "paint_vcolor strength")!;
				if (s < 0.0)
				{
					self.set_error(arg.line, arg.col, "paint_vcolor() strength must be >= 0");
					return EVAL_ERROR~;
				}
				opts.strength = s;
			case "invert":
				opts.invert = self.expect_bool(&v, arg.line, arg.col, "paint_vcolor invert")!;
			case "blur":
				opts.blur = self.expect_int(&v, arg.line, arg.col, "paint_vcolor blur")!;
			case "min_deg":
				opts.min_deg = self.expect_num(&v, arg.line, arg.col, "paint_vcolor min_deg")!;
			case "max_deg":
				opts.max_deg = self.expect_num(&v, arg.line, arg.col, "paint_vcolor max_deg")!;
			case "min_y":
				opts.min_y = self.expect_num(&v, arg.line, arg.col, "paint_vcolor min_y")!;
			case "max_y":
				opts.max_y = self.expect_num(&v, arg.line, arg.col, "paint_vcolor max_y")!;
			case "path":
				path_pts.clear();
				self.extract_curve_points(&v, arg.line, arg.col, "paint_vcolor path", &path_pts)!;
			case "width":
				opts.width = self.expect_num(&v, arg.line, arg.col, "paint_vcolor width")!;
			case "falloff":
				opts.falloff = self.expect_num(&v, arg.line, arg.col, "paint_vcolor falloff")!;
			case "curve_3d":
				opts.curve_3d = self.expect_bool(&v, arg.line, arg.col, "paint_vcolor curve_3d")!;
			case "freq":
				opts.freq = self.expect_num(&v, arg.line, arg.col, "paint_vcolor freq")!;
			case "octaves":
				opts.octaves = self.expect_int(&v, arg.line, arg.col, "paint_vcolor octaves")!;
			case "seed":
				long sv = self.expect_long(&v, arg.line, arg.col, "paint_vcolor seed")!;
				opts.seed = (uint)((ulong)sv ^ ((ulong)sv >> 32));
			case "lo":
				opts.lo = self.expect_num(&v, arg.line, arg.col, "paint_vcolor lo")!;
			case "hi":
				opts.hi = self.expect_num(&v, arg.line, arg.col, "paint_vcolor hi")!;
			case "tag":
				if (v.kind != STRING || v.str.len == 0)
				{
					self.set_error(arg.line, arg.col, "paint_vcolor() tag must be a non-empty string");
					return EVAL_ERROR~;
				}
				tag_str = v.str.tcopy();
				has_tag = true;
			case "radius":
				opts.radius = self.expect_num(&v, arg.line, arg.col, "paint_vcolor radius")!;
			case "value":
				opts.value = (float)self.expect_num(&v, arg.line, arg.col, "paint_vcolor value")!;
			case "color":
				opts.color = self.expect_color(&v, arg.line, arg.col, "paint_vcolor color")!;
			case "image":
				if (v.kind != STRING || v.str.len == 0)
				{
					self.set_error(arg.line, arg.col, "paint_vcolor() image must be a non-empty file path string");
					return EVAL_ERROR~;
				}
				img_path = v.str.tcopy();
				img_line = arg.line;
				img_col = arg.col;
			case "uv_rect":
				if ((v.kind != TUPLE && v.kind != LIST) || v.elems == null || v.elems.len() != 4)
				{
					self.set_error(arg.line, arg.col, "paint_vcolor() uv_rect must be a 4-tuple (u0, v0, u1, v1)");
					return EVAL_ERROR~;
				}
				opts.img_uv_rect = {
					self.expect_num(v.elems.get_ref(0), arg.line, arg.col, "paint_vcolor uv_rect.u0")!,
					self.expect_num(v.elems.get_ref(1), arg.line, arg.col, "paint_vcolor uv_rect.v0")!,
					self.expect_num(v.elems.get_ref(2), arg.line, arg.col, "paint_vcolor uv_rect.u1")!,
					self.expect_num(v.elems.get_ref(3), arg.line, arg.col, "paint_vcolor uv_rect.v1")!,
				};
			case "bounds":
				if ((v.kind != TUPLE && v.kind != LIST) || v.elems == null || v.elems.len() != 4)
				{
					self.set_error(arg.line, arg.col, "paint_vcolor() bounds must be a 4-tuple (min_x, min_z, max_x, max_z)");
					return EVAL_ERROR~;
				}
				opts.img_bounds = {
					self.expect_num(v.elems.get_ref(0), arg.line, arg.col, "paint_vcolor bounds.min_x")!,
					self.expect_num(v.elems.get_ref(1), arg.line, arg.col, "paint_vcolor bounds.min_z")!,
					self.expect_num(v.elems.get_ref(2), arg.line, arg.col, "paint_vcolor bounds.max_x")!,
					self.expect_num(v.elems.get_ref(3), arg.line, arg.col, "paint_vcolor bounds.max_z")!,
				};
				opts.has_img_bounds = true;
			case "target":
				if (has_contact_target) contact_target.free();
				contact_target = v;
				v = {};
				has_contact_target = true;
			case "other_tag":
				if (v.kind != STRING)
				{
					self.set_error(arg.line, arg.col, "paint_vcolor() other_tag must be a string");
					return EVAL_ERROR~;
				}
				opts.contact_tag = v.str.tcopy();
			case "reach":
				opts.reach = self.expect_num(&v, arg.line, arg.col, "paint_vcolor reach")!;
			case "climb":
				opts.climb = self.expect_num(&v, arg.line, arg.col, "paint_vcolor climb")!;
			case "wind":
				opts.wind = self.expect_vec3(&v, arg.line, arg.col, "paint_vcolor wind")!;
			case "lee":
				opts.lee = self.expect_num(&v, arg.line, arg.col, "paint_vcolor lee")!;
			case "windward":
				opts.windward = self.expect_num(&v, arg.line, arg.col, "paint_vcolor windward")!;
			case "overhang":
				opts.overhang = self.expect_num(&v, arg.line, arg.col, "paint_vcolor overhang")!;
			case "sky_rays":
				opts.sky_rays = self.expect_int(&v, arg.line, arg.col, "paint_vcolor sky_rays")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'paint_vcolor'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (opts.source == IMAGE)
	{
		if (img_path.len == 0)
		{
			self.set_error(e.line, e.col, "paint_vcolor(by=\"image\") requires an image= file path");
			return EVAL_ERROR~;
		}
		String resolved = self.resolve_asset_read_path(img_path, img_line, img_col, "paint_vcolor", "image", true)!;
		defer free_owned_str(&resolved, self.ev.allocator);

		char[] bytes;
		bool owns_bytes = false;
		$if env::WASM:
			char[]? vfs_bytes = tex::vfs_get(resolved);
			if (catch vfs_bytes)
			{
				self.set_errorf(img_line, img_col, "paint_vcolor(): failed to read image '%s' from browser VFS", img_path);
				return EVAL_ERROR~;
			}
			bytes = vfs_bytes;
		$else
			char[]? loaded = file::load(self.ev.allocator, resolved);
			if (catch loaded)
			{
				self.set_errorf(img_line, img_col, "paint_vcolor(): failed to read image '%s'", img_path);
				return EVAL_ERROR~;
			}
			bytes = loaded;
			owns_bytes = true;
		$endif
		defer if (owns_bytes) alloc::free(self.ev.allocator, bytes);

		tex::TexImage? img = tex::decode_tex_image_bytes(bytes, 0, self.ev.allocator);
		if (catch img)
		{
			self.set_errorf(img_line, img_col, "paint_vcolor(): failed to decode image '%s'", img_path);
			return EVAL_ERROR~;
		}
		defer img.free();

		opts.img_rgba = img.rgba;
		opts.img_w = img.width;
		opts.img_h = img.height;
		opts.path = path_pts.array_view();
		if (target.kind == GROUP)
		{
			apply_paint_vcolor_to_group(target.group, kmath::mat4d_identity(), opts, null, has_tag, tag_str, has_faces, faces_sel);
		}
		else
		{
			apply_paint_vcolor_to_mesh(target.mesh, opts, has_tag, tag_str, has_faces, faces_sel);
		}
		Value img_out = *target;
		*target = {};
		return img_out;
	}

	opts.path = path_pts.array_view();
	mesh::SceneContactField local_field;
	HashMap {usz, int} mesh_ids;
	bool owns_field = false;
	if (opts.source == CONTACT || opts.source == SKY)
	{
		local_field.init(tmem);
		mesh_ids.tinit(32);
		owns_field = true;
		Mat4d ident = kmath::mat4d_identity();
		if (has_contact_target)
		{
			switch (contact_target.kind)
			{
				case MESH:
					(void)local_field.add_polymesh(contact_target.mesh, ident);
				case GROUP:
					local_field.add_group(contact_target.group, ident, &self.ev.scene, {}, 0.0, &mesh_ids);
				case STRING:
					if (try sp = self.ev.scene.find_part(contact_target.str))
					{
						(void)local_field.add_polymesh(&sp.mesh, ident);
					}
					else if (try sg = self.ev.scene.find_group(contact_target.str))
					{
						local_field.add_group(&sg.group, ident, &self.ev.scene, {}, 0.0, &mesh_ids);
					}
					else
					{
						self.set_errorf(e.line, e.col, "paint_vcolor(): target '%s' not found in scene", contact_target.str);
						local_field.free();
						return EVAL_ERROR~;
					}
				default:
					self.set_error(e.line, e.col, "paint_vcolor() target must be a mesh, group, or part/group name string");
					local_field.free();
					return EVAL_ERROR~;
			}
			// Include target group/mesh self for SKY occlusion against own overhangs.
			if (opts.source == SKY)
			{
				if (target.kind == GROUP)
				{
					local_field.add_group(target.group, ident, &self.ev.scene);
				}
				else
				{
					(void)local_field.add_polymesh(target.mesh, ident);
				}
			}
		}
		else if (target.kind == GROUP)
		{
			local_field.add_group(target.group, ident, &self.ev.scene, {}, 0.0, &mesh_ids);
		}
		else
		{
			local_field.add_scene(&self.ev.scene, {}, 0.0, &mesh_ids);
			if (opts.source == SKY) (void)local_field.add_polymesh(target.mesh, ident);
		}
		local_field.build();
		opts.contact_field = &local_field;
	}
	defer if (owns_field) local_field.free();

	if (target.kind == GROUP)
	{
		apply_paint_vcolor_to_group(target.group, kmath::mat4d_identity(), opts, owns_field ? &mesh_ids : null, has_tag, tag_str, has_faces, faces_sel);
	}
	else
	{
		apply_paint_vcolor_to_mesh(target.mesh, opts, has_tag, tag_str, has_faces, faces_sel);
	}

	Value out = *target;
	*target = {};
	return out;
}

fn void? EvalCtx.parse_smooth_mesh_args(
	&self,
	Program* prog,
	CallArg[] args,
	sz line,
	sz col,
	double* angle_out,
	bool* has_faces_out,
	FaceSelector* faces_out)
{
	double angle = 35.0;
	bool has_faces = false;
	FaceSelector faces_sel;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "faces" || (arg.name.len == 0 && pos == 1))
		{
			faces_sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			has_faces = true;
			if (arg.name.len == 0) pos++;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			if (pos == 0)
			{
				angle = self.expect_num(&v, arg.line, arg.col, "smooth angle")!;
			}
			else
			{
				self.set_error(arg.line, arg.col, "smooth() accepts at most 2 arguments (angle=35, faces=...)");
				return EVAL_ERROR~;
			}
			pos++;
		}
		else if (arg.name == "angle")
		{
			angle = self.expect_num(&v, arg.line, arg.col, "smooth angle")!;
		}
		else
		{
			self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'smooth'", arg.name);
			return EVAL_ERROR~;
		}
	}

	if (angle < 0.0 || angle > 180.0)
	{
		self.set_error(line, col, "smooth() angle must be in [0, 180] degrees");
		return EVAL_ERROR~;
	}

	*angle_out = angle;
	*has_faces_out = has_faces;
	*faces_out = faces_sel;
}

fn Value? EvalCtx.apply_mesh_smooth(&self, Program* prog, Value* target, CallArg[] args, sz line, sz col)
{
	double angle = 35.0;
	bool has_faces = false;
	FaceSelector faces_sel;
	self.parse_smooth_mesh_args(prog, args, line, col, &angle, &has_faces, &faces_sel)!;
	if (has_faces)
	{
		mesh::op_set_faces_smooth(target.mesh, faces_sel, (float)angle);
	}
	else
	{
		target.mesh.set_smooth((float)angle);
		target.smooth_set = true;
	}
	Value out = *target;
	*target = {};
	return out;
}

fn Value? EvalCtx.eval_op_smooth(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	if (piped != null)
	{
		if (piped.kind != MESH)
		{
			self.set_error(e.line, e.col, "smooth() pipe target must be a mesh");
			return EVAL_ERROR~;
		}
		return self.apply_mesh_smooth(prog, piped, args, e.line, e.col);
	}

	double angle = 35.0;
	if (args.len >= 1 && args[0].name.len == 0)
	{
		Value first = self.eval_expr(prog, args[0].value)!;
		defer first.free();
		if (first.kind == MESH)
		{
			return self.apply_mesh_smooth(prog, &first, args[1..], e.line, e.col);
		}
		if (args.len > 1)
		{
			self.set_error(e.line, e.col, "smooth() accepts at most 1 argument (angle=35) without a mesh");
			return EVAL_ERROR~;
		}
		angle = self.expect_num(&first, args[0].line, args[0].col, "smooth angle")!;
	}
	else if (args.len == 1)
	{
		if (args[0].name == "faces")
		{
			self.set_error(args[0].line, args[0].col, "smooth(faces=...) requires a mesh target");
			return EVAL_ERROR~;
		}
		if (args[0].name != "angle")
		{
			self.set_errorf(args[0].line, args[0].col, "Unknown keyword argument '%s' for 'smooth'", args[0].name);
			return EVAL_ERROR~;
		}
		Value v = self.eval_expr(prog, args[0].value)!;
		defer v.free();
		angle = self.expect_num(&v, args[0].line, args[0].col, "smooth angle")!;
	}
	else if (args.len > 1)
	{
		self.set_error(e.line, e.col, "smooth() accepts at most 1 argument (angle=35) without a mesh");
		return EVAL_ERROR~;
	}

	if (angle < 0.0 || angle > 180.0)
	{
		self.set_error(e.line, e.col, "smooth() angle must be in [0, 180] degrees");
		return EVAL_ERROR~;
	}
	self.ev.scene.default_smooth = true;
	self.ev.scene.default_smooth_angle = (float)angle;
	return val_none();
}

fn Value? EvalCtx.apply_mesh_flat(&self, Program* prog, Value* target, CallArg[] args)
{
	bool has_faces = false;
	FaceSelector faces_sel;
	if (args.len == 1)
	{
		if (args[0].name.len > 0 && args[0].name != "faces")
		{
			self.set_errorf(args[0].line, args[0].col, "Unknown keyword argument '%s' for 'flat'", args[0].name);
			return EVAL_ERROR~;
		}
		faces_sel = self.parse_face_selector_arg(prog, args[0].value, args[0].line, args[0].col)!;
		has_faces = true;
	}
	if (has_faces)
	{
		mesh::op_set_faces_flat(target.mesh, faces_sel);
	}
	else
	{
		target.mesh.set_flat();
		target.smooth_set = true;
	}
	Value out = *target;
	*target = {};
	return out;
}

fn Value? EvalCtx.eval_op_flat(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	if (piped != null)
	{
		if (piped.kind != MESH)
		{
			self.set_error(e.line, e.col, "flat() pipe target must be a mesh");
			return EVAL_ERROR~;
		}
		if (args.len > 1)
		{
			self.set_error(e.line, e.col, "flat() accepts at most 1 argument (faces=...) when piped");
			return EVAL_ERROR~;
		}
		return self.apply_mesh_flat(prog, piped, args);
	}

	if (args.len == 0)
	{
		self.ev.scene.default_smooth = false;
		return val_none();
	}

	if (args[0].name.len > 0)
	{
		if (args[0].name == "faces")
		{
			self.set_error(args[0].line, args[0].col, "flat(faces=...) requires a mesh target");
			return EVAL_ERROR~;
		}
		self.set_errorf(args[0].line, args[0].col, "Unknown keyword argument '%s' for 'flat'", args[0].name);
		return EVAL_ERROR~;
	}

	if (args.len > 2)
	{
		self.set_error(e.line, e.col, "flat() accepts at most 2 arguments (mesh, faces=...)");
		return EVAL_ERROR~;
	}

	Value target = self.eval_expr(prog, args[0].value)!;
	defer target.free();
	if (target.kind != MESH)
	{
		self.set_error(args[0].line, args[0].col, "flat() first argument must be a mesh");
		return EVAL_ERROR~;
	}
	return self.apply_mesh_flat(prog, &target, args[1..]);
}


// --- Selector constructors ---

fn Value? EvalCtx.eval_selector_builtin(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	String name = e.call.callee;
	if (piped != null)
	{
		self.set_errorf(e.line, e.col, "Selector '%s' cannot receive a piped target", name);
		return EVAL_ERROR~;
	}

	switch (name)
	{
		case "by_normal": return self.eval_sel_by_normal(prog, e, args);
		case "by_box":    return self.eval_sel_by_box(prog, e, args);
		case "by_mat":    return self.eval_sel_by_mat(prog, e, args);
		case "by_tag":
		case "by_region":   return self.eval_sel_by_tag(prog, e, args);
		case "sharp":       return self.eval_sel_sharp(prog, e, args);
		case "boundary_of": return self.eval_sel_boundary_of(prog, e, args);
		case "sel_and":     return self.eval_sel_fold(prog, e, args, true);
		case "sel_or":    return self.eval_sel_fold(prog, e, args, false);
		case "sel_sub":   return self.eval_sel_sub(prog, e, args);
		case "sel_not":   return self.eval_sel_not(prog, e, args);
		default:          return EVAL_ERROR~;
	}
}

fn FaceSelector? EvalCtx.eval_sel_positional_arg(&self, Program* prog, CallArg arg, String fn_name)
{
	if (arg.name.len > 0)
	{
		self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, fn_name);
		return EVAL_ERROR~;
	}
	return self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col);
}

fn Value? EvalCtx.eval_sel_fold(&self, Program* prog, Expr e, CallArg[] args, bool is_and)
{
	String fn_name = e.call.callee;
	if (args.len < 2)
	{
		self.set_errorf(e.line, e.col, "'%s' expects at least 2 face selector arguments", fn_name);
		return EVAL_ERROR~;
	}
	FaceSelector acc = self.eval_sel_positional_arg(prog, args[0], fn_name)!;
	for (sz i = 1; i < args.len; i++)
	{
		FaceSelector rhs = self.eval_sel_positional_arg(prog, args[i], fn_name)!;
		FaceSelector? next = is_and ? mesh::face_sel_and(acc, rhs) : mesh::face_sel_or(acc, rhs);
		if (catch err = next) return self.fail_face_sel_excuse(err, e.line, e.col);
		acc = next;
	}
	return val_face_sel(acc, self.ev.allocator);
}

fn Value? EvalCtx.eval_sel_sub(&self, Program* prog, Expr e, CallArg[] args)
{
	if (args.len != 2) return self.arity_err(e, "sel_sub", "2");
	FaceSelector a = self.eval_sel_positional_arg(prog, args[0], "sel_sub")!;
	FaceSelector b = self.eval_sel_positional_arg(prog, args[1], "sel_sub")!;
	FaceSelector? res = mesh::face_sel_sub(a, b);
	if (catch err = res) return self.fail_face_sel_excuse(err, e.line, e.col);
	return val_face_sel(res, self.ev.allocator);
}

fn Value? EvalCtx.eval_sel_not(&self, Program* prog, Expr e, CallArg[] args)
{
	if (args.len != 1) return self.arity_err(e, "sel_not", "1");
	FaceSelector a = self.eval_sel_positional_arg(prog, args[0], "sel_not")!;
	FaceSelector? res = mesh::face_sel_not(a);
	if (catch err = res) return self.fail_face_sel_excuse(err, e.line, e.col);
	return val_face_sel(res, self.ev.allocator);
}

fn Value? EvalCtx.eval_sel_by_tag(&self, Program* prog, Expr e, CallArg[] args)
{
	String fn_name = e.call.callee;
	if (args.len != 1) return self.arity_err(e, fn_name, "1");
	if (args[0].name.len > 0
		&& args[0].name != "pattern"
		&& args[0].name != "pat"
		&& args[0].name != "tag"
		&& args[0].name != "tags"
		&& args[0].name != "region"
		&& args[0].name != "regions"
		&& args[0].name != "name")
	{
		self.set_errorf(args[0].line, args[0].col, "Unknown keyword argument '%s' for '%s'", args[0].name, fn_name);
		return EVAL_ERROR~;
	}

	Value v = self.eval_expr(prog, args[0].value)!;
	defer v.free();
	FaceSelector sel = self.build_tag_selector_from_val(&v, args[0].line, args[0].col, fn_name)!;
	return val_face_sel(sel, self.ev.allocator);
}

fn Value? EvalCtx.eval_sel_by_normal(&self, Program* prog, Expr e, CallArg[] args)
{
	Vec3d normal = { 0, 0, 0 };
	bool has_normal = false;
	bool scalar_normal = false;
	int scalar_count = 0;
	double angle = mesh::DEFAULT_NORMAL_ANGLE_DEG;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			if (pos == 0)
			{
				if (v.kind == TUPLE || v.kind == LIST)
				{
					normal = self.expect_vec3(&v, arg.line, arg.col, "by_normal normal")!;
					has_normal = true;
				}
				else
				{
					normal.x = self.expect_num(&v, arg.line, arg.col, "by_normal nx")!;
					scalar_normal = true;
					scalar_count = 1;
				}
			}
			else if (scalar_normal)
			{
				switch (pos)
				{
					case 1:
						normal.y = self.expect_num(&v, arg.line, arg.col, "by_normal ny")!;
						scalar_count = 2;
					case 2:
						normal.z = self.expect_num(&v, arg.line, arg.col, "by_normal nz")!;
						scalar_count = 3;
						has_normal = true;
					case 3:
						angle = self.expect_num(&v, arg.line, arg.col, "by_normal angle")!;
					default:
						self.set_error(arg.line, arg.col, "by_normal() accepts ((nx, ny, nz), angle=30) or (nx, ny, nz, angle=30)");
						return EVAL_ERROR~;
				}
			}
			else if (pos == 1)
			{
				angle = self.expect_num(&v, arg.line, arg.col, "by_normal angle")!;
			}
			else
			{
				self.set_error(arg.line, arg.col, "by_normal() accepts ((nx, ny, nz), angle=30) or (nx, ny, nz, angle=30)");
				return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "normal": case "n": case "dir":
					normal = self.expect_vec3(&v, arg.line, arg.col, "by_normal normal")!;
					has_normal = true;
				case "angle": case "angle_deg": case "tol":
					angle = self.expect_num(&v, arg.line, arg.col, "by_normal angle")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'by_normal'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_normal || (scalar_normal && scalar_count != 3))
	{
		self.set_error(e.line, e.col, "by_normal() requires a normal vector (nx, ny, nz)");
		return EVAL_ERROR~;
	}
	if (normal.dot(normal) <= 1e-24)
	{
		self.set_error(e.line, e.col, "by_normal() normal vector cannot be zero");
		return EVAL_ERROR~;
	}
	if (!math::is_finite(angle) || angle <= 0.0 || angle > 180.0)
	{
		self.set_error(e.line, e.col, "by_normal() angle must be in (0, 180] degrees");
		return EVAL_ERROR~;
	}

	return val_face_sel({ .kind = BY_NORMAL, .normal = normal, .angle_deg = angle }, self.ev.allocator);
}

fn Value? EvalCtx.eval_sel_by_box(&self, Program* prog, Expr e, CallArg[] args)
{
	Vec3d lo = { 0, 0, 0 };
	Vec3d hi = { 0, 0, 0 };
	bool has_lo = false;
	bool has_hi = false;
	bool scalar_mode = false;
	int scalar_count = 0;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			if (pos == 0)
			{
				if (v.kind == TUPLE || v.kind == LIST)
				{
					lo = self.expect_vec3(&v, arg.line, arg.col, "by_box min")!;
					has_lo = true;
				}
				else
				{
					lo.x = self.expect_num(&v, arg.line, arg.col, "by_box min_x")!;
					scalar_mode = true;
					scalar_count = 1;
				}
			}
			else if (scalar_mode)
			{
				switch (pos)
				{
					case 1: lo.y = self.expect_num(&v, arg.line, arg.col, "by_box min_y")!; scalar_count = 2;
					case 2: lo.z = self.expect_num(&v, arg.line, arg.col, "by_box min_z")!; scalar_count = 3; has_lo = true;
					case 3: hi.x = self.expect_num(&v, arg.line, arg.col, "by_box max_x")!; scalar_count = 4;
					case 4: hi.y = self.expect_num(&v, arg.line, arg.col, "by_box max_y")!; scalar_count = 5;
					case 5: hi.z = self.expect_num(&v, arg.line, arg.col, "by_box max_z")!; scalar_count = 6; has_hi = true;
					default:
						self.set_error(arg.line, arg.col, "by_box() accepts ((minx, miny, minz), (maxx, maxy, maxz))");
						return EVAL_ERROR~;
				}
			}
			else if (pos == 1)
			{
				hi = self.expect_vec3(&v, arg.line, arg.col, "by_box max")!;
				has_hi = true;
			}
			else
			{
				self.set_error(arg.line, arg.col, "by_box() accepts ((minx, miny, minz), (maxx, maxy, maxz))");
				return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "min": case "lo":
					lo = self.expect_vec3(&v, arg.line, arg.col, "by_box min")!;
					has_lo = true;
				case "max": case "hi":
					hi = self.expect_vec3(&v, arg.line, arg.col, "by_box max")!;
					has_hi = true;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'by_box'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_lo || !has_hi || (scalar_mode && scalar_count != 6))
	{
		self.set_error(e.line, e.col, "by_box() requires min and max 3-tuples");
		return EVAL_ERROR~;
	}
	if (lo.x > hi.x || lo.y > hi.y || lo.z > hi.z)
	{
		self.set_error(e.line, e.col, "by_box() min coordinates cannot exceed max coordinates");
		return EVAL_ERROR~;
	}

	return val_face_sel({
		.kind = BY_BOX,
		.box = { .min = lo, .max = hi, .valid = true },
	}, self.ev.allocator);
}

fn Value? EvalCtx.eval_sel_by_mat(&self, Program* prog, Expr e, CallArg[] args)
{
	if (args.len != 1) return self.arity_err(e, "by_mat", "1");
	if (args[0].name.len > 0 && args[0].name != "mat" && args[0].name != "material" && args[0].name != "name")
	{
		self.set_errorf(args[0].line, args[0].col, "Unknown keyword argument '%s' for 'by_mat'", args[0].name);
		return EVAL_ERROR~;
	}

	Value v = self.eval_expr(prog, args[0].value)!;
	defer v.free();

	MatId mat_id = 0;
	if (v.kind == MATERIAL)
	{
		if (v.mat.name.len > 0)
		{
			if (try found = self.ev.scene.find_material(v.mat.name))
			{
				mat_id = found;
				return val_face_sel({ .kind = BY_MAT, .material = mat_id }, self.ev.allocator);
			}
		}
		foreach (i, &existing : self.ev.scene.materials)
		{
			if (material_props_equal(*existing, *v.mat))
			{
				return val_face_sel({ .kind = BY_MAT, .material = (MatId)i }, self.ev.allocator);
			}
		}
		self.set_error(args[0].line, args[0].col, "by_mat(): material is not registered in the scene");
		return EVAL_ERROR~;
	}
	if (v.kind == STRING)
	{
		MatId? found = self.ev.scene.find_material(v.str);
		if (catch found)
		{
			self.set_errorf(args[0].line, args[0].col, "by_mat(): unknown material '%s'", v.str);
			return EVAL_ERROR~;
		}
		return val_face_sel({ .kind = BY_MAT, .material = found }, self.ev.allocator);
	}
	if (v.kind == NUMBER)
	{
		long idx = self.expect_long(&v, args[0].line, args[0].col, "by_mat slot")!;
		if (idx < 0 || idx >= (long)self.ev.scene.materials.len())
		{
			self.set_errorf(args[0].line, args[0].col, "by_mat(): material slot %d out of range", idx);
			return EVAL_ERROR~;
		}
		return val_face_sel({ .kind = BY_MAT, .material = (MatId)idx }, self.ev.allocator);
	}

	self.set_error(args[0].line, args[0].col, "by_mat() expects a material, material name string, or material slot index");
	return EVAL_ERROR~;
}

fn Value? EvalCtx.eval_sel_sharp(&self, Program* prog, Expr e, CallArg[] args)
{
	double deg = mesh::DEFAULT_SHARP_DEG;
	if (args.len > 1) return self.arity_err(e, "sharp", "0 or 1");
	if (args.len == 1)
	{
		if (args[0].name.len > 0 && args[0].name != "deg" && args[0].name != "angle")
		{
			self.set_errorf(args[0].line, args[0].col, "Unknown keyword argument '%s' for 'sharp'", args[0].name);
			return EVAL_ERROR~;
		}
		Value v = self.eval_expr(prog, args[0].value)!;
		defer v.free();
		deg = self.expect_num(&v, args[0].line, args[0].col, "sharp deg")!;
	}
	if (!math::is_finite(deg) || deg <= 0.0 || deg > 180.0)
	{
		self.set_error(e.line, e.col, "sharp() angle must be in (0, 180] degrees");
		return EVAL_ERROR~;
	}
	return val_edge_sel({ .kind = SHARP, .sharp_deg = deg });
}

fn Value? EvalCtx.eval_sel_boundary_of(&self, Program* prog, Expr e, CallArg[] args)
{
	if (args.len != 1) return self.arity_err(e, "boundary_of", "1");

	CallArg arg = args[0];
	FaceSelector sel;
	if (arg.name == "region" || arg.name == "tag")
	{
		sel = self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "boundary_of")!;
	}
	else if (arg.name.len == 0 || arg.name == "faces" || arg.name == "sel")
	{
		sel = self.parse_flex_face_selector_arg(prog, arg.value, arg.line, arg.col, null, "boundary_of")!;
	}
	else
	{
		self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'boundary_of'", arg.name);
		return EVAL_ERROR~;
	}
	return val_boundary_edge_sel(sel, self.ev.allocator);
}


// --- Topology Modifiers ---

fn Value? EvalCtx.eval_op_extrude(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	FaceSelector sel;
	bool has_sel = false;
	double dist = 0.0;
	bool has_dist = false;
	sz pos = 0;

	foreach (arg : args)
	{
		if ((arg.name.len == 0 && pos == 0) || arg.name == "faces" || arg.name == "sel")
		{
			sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			has_sel = true;
			if (arg.name.len == 0) pos++;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			if (pos == 1)
			{
				dist = self.expect_num(&v, arg.line, arg.col, "extrude dist")!;
				has_dist = true;
			}
			else
			{
				self.set_error(arg.line, arg.col, "extrude() accepts 2 arguments (faces, dist)");
				return EVAL_ERROR~;
			}
			pos++;
		}
		else if (arg.name == "dist" || arg.name == "d" || arg.name == "distance")
		{
			dist = self.expect_num(&v, arg.line, arg.col, "extrude dist")!;
			has_dist = true;
		}
		else
		{
			self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, e.call.callee);
			return EVAL_ERROR~;
		}
	}

	if (!has_sel || !has_dist)
	{
		self.set_errorf(e.line, e.col, "%s() requires face selector and distance (faces, dist)", e.call.callee);
		return EVAL_ERROR~;
	}

	PolyMesh? out = mesh::op_extrude_faces(target.mesh, sel, dist, self.ev.allocator);
	if (catch out)
	{
		self.set_errorf(e.line, e.col, "%s() failed: invalid distance", e.call.callee);
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_op_inset(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	FaceSelector sel;
	bool has_sel = false;
	double amount = 0.0;
	bool has_amount = false;
	double depth = 0.0;
	sz pos = 0;

	foreach (arg : args)
	{
		if ((arg.name.len == 0 && pos == 0) || arg.name == "faces" || arg.name == "sel")
		{
			sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			has_sel = true;
			if (arg.name.len == 0) pos++;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 1: amount = self.expect_num(&v, arg.line, arg.col, "inset amount")!; has_amount = true;
				case 2: depth = self.expect_num(&v, arg.line, arg.col, "inset depth")!;
				default:
					self.set_error(arg.line, arg.col, "inset() accepts at most 3 arguments (faces, amount, depth=0.0)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "amount": case "amt":
					amount = self.expect_num(&v, arg.line, arg.col, "inset amount")!;
					has_amount = true;
				case "depth": case "d":
					depth = self.expect_num(&v, arg.line, arg.col, "inset depth")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'inset'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_sel || !has_amount)
	{
		self.set_error(e.line, e.col, "inset() requires face selector and positive amount (faces, amount, depth=0.0)");
		return EVAL_ERROR~;
	}

	PolyMesh? out = mesh::op_inset_faces(target.mesh, sel, amount, depth, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "inset() amount must be finite and > 0");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_op_bevel(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	EdgeSelector sel = { .kind = SHARP, .sharp_deg = mesh::DEFAULT_SHARP_DEG };
	bool has_sel = false;
	bool width_first_shorthand = false;
	double width = 0.0;
	bool has_width = false;
	int segs = 1;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "edges" || arg.name == "sel")
		{
			sel = self.parse_edge_selector_arg(prog, arg.value, arg.line, arg.col)!;
			has_sel = true;
			continue;
		}
		if (arg.name.len == 0 && pos == 0)
		{
			Expr first_e = *prog.expr(arg.value);
			if (first_e.kind == IDENT && !self.has_bound_ident(first_e.name))
			{
				if (try es = mesh::parse_edge_selector(first_e.name))
				{
					sel = es;
					has_sel = true;
					pos++;
					continue;
				}
			}
			Value v = self.eval_expr(prog, arg.value)!;
			defer v.free();
			if (v.kind == NUMBER)
			{
				// Allow `bevel(width, segs=1)` shorthand defaulting to sharp edges.
				width = self.expect_num(&v, arg.line, arg.col, "bevel width")!;
				has_width = true;
				width_first_shorthand = true;
			}
			else
			{
				sel = self.resolve_edge_selector_value(&v, arg.line, arg.col)!;
				has_sel = true;
			}
			pos++;
			continue;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			if (width_first_shorthand)
			{
				if (pos == 1)
				{
					segs = self.expect_int(&v, arg.line, arg.col, "bevel segs")!;
				}
				else
				{
					self.set_error(arg.line, arg.col, "bevel() accepts (edges, width, segs=1)");
					return EVAL_ERROR~;
				}
			}
			else
			{
				switch (pos)
				{
					case 1: width = self.expect_num(&v, arg.line, arg.col, "bevel width")!; has_width = true;
					case 2: segs = self.expect_int(&v, arg.line, arg.col, "bevel segs")!;
					default:
						self.set_error(arg.line, arg.col, "bevel() accepts at most 3 arguments (edges, width, segs=1)");
						return EVAL_ERROR~;
				}
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "width": case "w": case "amount":
					width = self.expect_num(&v, arg.line, arg.col, "bevel width")!;
					has_width = true;
				case "segs": case "segments":
					segs = self.expect_int(&v, arg.line, arg.col, "bevel segs")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'bevel'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_width)
	{
		self.set_error(e.line, e.col, "bevel() requires edge selector and positive width (edges, width, segs=1)");
		return EVAL_ERROR~;
	}
	if (!has_sel && !width_first_shorthand)
	{
		sel = { .kind = SHARP, .sharp_deg = mesh::DEFAULT_SHARP_DEG };
	}

	PolyMesh? out = mesh::op_bevel_edges(target.mesh, sel, width, segs, self.ev.allocator);
	if (catch out)
	{
		self.set_errorf(e.line, e.col, "bevel() requires width > 0 and segs in 1..%d", mesh::MAX_BEVEL_SEGS);
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn bool str_is_none(String s) @local => @pool()
{
	return s.to_lower_tcopy() == "none";
}

fn void? EvalCtx.parse_shell_open_arg(
	&self,
	Program* prog,
	ExprId eid,
	sz line,
	sz col,
	FaceSelector* sel_out,
	bool* has_open_out)
{
	Expr arg = *prog.expr(eid);
	if (arg.kind == IDENT && !self.has_bound_ident(arg.name))
	{
		if (str_is_none(arg.name))
		{
			*has_open_out = false;
			*sel_out = {};
			return;
		}
		if (try fs = mesh::parse_face_selector(arg.name))
		{
			*sel_out = fs;
			*has_open_out = true;
			return;
		}
	}

	Value v = self.eval_expr(prog, eid)!;
	defer v.free();
	if (v.kind == BOOL)
	{
		*has_open_out = v.flag;
		*sel_out = { .kind = TOP };
		return;
	}
	if (v.kind == STRING && str_is_none(v.str))
	{
		*has_open_out = false;
		*sel_out = {};
		return;
	}
	*sel_out = self.resolve_face_selector_value(&v, line, col)!;
	*has_open_out = true;
}

fn Value? EvalCtx.eval_op_shell(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	double thickness = 0.0;
	bool has_thickness = false;
	FaceSelector open_sel = { .kind = TOP };
	bool open_has_faces = true;
	bool explicit_open = false;
	bool explicit_open_top = false;
	bool open_top_val = true;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "open" || arg.name == "open_faces" || arg.name == "faces"
			|| (arg.name.len == 0 && pos == 1))
		{
			self.parse_shell_open_arg(prog, arg.value, arg.line, arg.col, &open_sel, &open_has_faces)!;
			explicit_open = true;
			if (arg.name.len == 0) pos++;
			continue;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			if (pos == 0)
			{
				thickness = self.expect_num(&v, arg.line, arg.col, "shell thickness")!;
				has_thickness = true;
			}
			else
			{
				self.set_error(arg.line, arg.col, "shell() accepts (thickness, open=top, open_top=true)");
				return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "thickness": case "t": case "thick":
					thickness = self.expect_num(&v, arg.line, arg.col, "shell thickness")!;
					has_thickness = true;
				case "open_top":
					open_top_val = self.expect_bool(&v, arg.line, arg.col, "shell open_top")!;
					explicit_open_top = true;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'shell'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_thickness)
	{
		self.set_error(e.line, e.col, "shell() requires positive wall thickness");
		return EVAL_ERROR~;
	}

	bool final_has_open = true;
	FaceSelector final_sel = { .kind = TOP };
	if (explicit_open)
	{
		final_has_open = open_has_faces;
		final_sel = open_sel;
	}
	else if (explicit_open_top)
	{
		final_has_open = open_top_val;
		final_sel = { .kind = TOP };
	}

	PolyMesh? out = mesh::op_shell(target.mesh, thickness, final_sel, final_has_open, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "shell() failed: thickness must be > 0 and mesh must retain at least one face");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_op_solidify(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	if (args.len != 1) return self.arity_err(e, "solidify", "1");
	if (args[0].name.len > 0 && args[0].name != "thickness" && args[0].name != "t" && args[0].name != "thick")
	{
		self.set_errorf(args[0].line, args[0].col, "Unknown keyword argument '%s' for 'solidify'", args[0].name);
		return EVAL_ERROR~;
	}
	Value v = self.eval_expr(prog, args[0].value)!;
	defer v.free();
	double thickness = self.expect_num(&v, args[0].line, args[0].col, "solidify thickness")!;

	PolyMesh? out = mesh::op_shell(target.mesh, thickness, {}, false, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "solidify() requires positive thickness on a non-empty mesh");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Vec3d axis_to_vec3d(Axis ax) @local @inline
{
	switch (ax)
	{
		case X: return { 1.0, 0.0, 0.0 };
		case Y: return { 0.0, 1.0, 0.0 };
		case Z: return { 0.0, 0.0, 1.0 };
	}
}

fn Vec3d? EvalCtx.parse_normal_or_axis_arg(
	&self,
	Program* prog,
	ExprId eid,
	sz line,
	sz col,
	String what = "bisect normal",
	bool allow_auto = false)
{
	Expr arg = *prog.expr(eid);
	if (arg.kind == IDENT && !self.has_bound_ident(arg.name))
	{
		if (allow_auto && (arg.name == "auto" || arg.name == "AUTO")) return { 0.0, 0.0, 0.0 };
		if (try ax = parse_axis_string(arg.name)) return axis_to_vec3d(ax);
	}
	Value v = self.eval_expr(prog, eid)!;
	defer v.free();
	if (v.kind == STRING)
	{
		if (allow_auto && (v.str == "auto" || v.str == "AUTO")) return { 0.0, 0.0, 0.0 };
		if (try ax = parse_axis_string(v.str)) return axis_to_vec3d(ax);
		self.set_errorf(
			line, col,
			allow_auto ? "%s must be 'auto', x, y, z, or a 3-tuple (x, y, z)" : "%s must be x, y, z, or a 3-tuple (x, y, z)",
			what);
		return EVAL_ERROR~;
	}
	return self.expect_vec3(&v, line, col, what);
}

fn void? EvalCtx.parse_plane_record(
	&self,
	Value* v,
	sz line,
	sz col,
	String what,
	Vec3d* out_n,
	double* out_d
)
{
	if (v.kind != RECORD || v.fields == null)
	{
		self.set_errorf(line, col, "%s expects a plane record {normal, offset}", what);
		return EVAL_ERROR~;
	}
	bool has_n = false;
	bool has_d = false;
	bool has_c = false;
	Vec3d n;
	double d = 0.0;
	Vec3d c;
	foreach (&f : *v.fields)
	{
		switch (f.key)
		{
			case "normal": case "n":
				n = self.expect_vec3(&f.val, line, col, "plane normal")!;
				has_n = true;
			case "offset": case "d":
				d = self.expect_num(&f.val, line, col, "plane offset")!;
				has_d = true;
			case "center":
				c = self.expect_vec3(&f.val, line, col, "plane center")!;
				has_c = true;
			default: break;
		}
	}
	if (!has_n || (!has_d && !has_c))
	{
		self.set_errorf(line, col, "%s requires a plane record with 'normal' and 'offset' (or 'center')", what);
		return EVAL_ERROR~;
	}
	double len_sq = n.dot(n);
	if (len_sq <= 1e-24 || !math::is_finite(len_sq))
	{
		self.set_errorf(line, col, "%s plane normal must be finite and non-zero", what);
		return EVAL_ERROR~;
	}
	Vec3d unit = n / math::sqrt(len_sq);
	*out_n = unit;
	*out_d = has_d ? d : unit.dot(c);
}

fn FaceSelector side_to_face_selector(mesh::Side side) @local @inline
{
	switch (side)
	{
		case FRONT:  return { .kind = FRONT };
		case BACK:   return { .kind = BACK };
		case RIGHT:  return { .kind = RIGHT };
		case LEFT:   return { .kind = LEFT };
		case TOP:    return { .kind = TOP };
		case BOTTOM: return { .kind = BOTTOM };
	}
}

fn Vec3d side_outward_normal(mesh::Side side) @local @inline
{
	switch (side)
	{
		case FRONT:  return { 0.0, 0.0, 1.0 };
		case BACK:   return { 0.0, 0.0, -1.0 };
		case RIGHT:  return { 1.0, 0.0, 0.0 };
		case LEFT:   return { -1.0, 0.0, 0.0 };
		case TOP:    return { 0.0, 1.0, 0.0 };
		case BOTTOM: return { 0.0, -1.0, 0.0 };
	}
}

fn mesh::FacePlane aabb_side_plane(Aabb3d box, mesh::Side side) @local
{
	Vec3d n = side_outward_normal(side);
	Vec3d c = box.center();
	switch (side)
	{
		case FRONT:  c.z = box.max.z;
		case BACK:   c.z = box.min.z;
		case RIGHT:  c.x = box.max.x;
		case LEFT:   c.x = box.min.x;
		case TOP:    c.y = box.max.y;
		case BOTTOM: c.y = box.min.y;
	}
	return { .normal = n, .offset = n.dot(c), .center = c };
}

fn mesh::Side dominant_side_toward(Vec3d dir) @local
{
	double ax = math::abs(dir.x);
	double ay = math::abs(dir.y);
	double az = math::abs(dir.z);
	if (ax >= ay && ax >= az) return dir.x >= 0.0 ? RIGHT : LEFT;
	if (ay >= ax && ay >= az) return dir.y >= 0.0 ? TOP : BOTTOM;
	return dir.z >= 0.0 ? FRONT : BACK;
}

fn Value? EvalCtx.eval_op_bisect(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	Vec3d normal = { 0.0, 1.0, 0.0 };
	double offset = 0.0;
	bool has_plane_rec = false;
	bool has_explicit_offset = false;
	bool clear_inner = false;
	bool cap = true;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "plane")
		{
			Value pv = self.eval_expr(prog, arg.value)!;
			defer pv.free();
			double plane_d = 0.0;
			self.parse_plane_record(&pv, arg.line, arg.col, "bisect plane=", &normal, &plane_d)!;
			if (!has_explicit_offset) offset = plane_d;
			has_plane_rec = true;
			continue;
		}
		if ((arg.name.len == 0 && pos == 0) || arg.name == "normal" || arg.name == "n")
		{
			Expr first_ex = *prog.expr(arg.value);
			if (first_ex.kind == IDENT && !self.has_bound_ident(first_ex.name))
			{
				normal = self.parse_normal_or_axis_arg(prog, arg.value, arg.line, arg.col)!;
			}
			else
			{
				Value v0 = self.eval_expr(prog, arg.value)!;
				defer v0.free();
				if (v0.kind == RECORD && arg.name.len == 0)
				{
					double plane_d = 0.0;
					self.parse_plane_record(&v0, arg.line, arg.col, "bisect()", &normal, &plane_d)!;
					if (!has_explicit_offset) offset = plane_d;
					has_plane_rec = true;
				}
				else if (v0.kind == STRING)
				{
					if (try ax = parse_axis_string(v0.str))
					{
						normal = axis_to_vec3d(ax);
					}
					else
					{
						self.set_error(arg.line, arg.col, "bisect normal must be x, y, z, or a 3-tuple (x, y, z)");
						return EVAL_ERROR~;
					}
				}
				else
				{
					normal = self.expect_vec3(&v0, arg.line, arg.col, "bisect normal")!;
				}
			}
			if (arg.name.len == 0) pos++;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 1:
					if (has_plane_rec)
					{
						clear_inner = self.expect_bool(&v, arg.line, arg.col, "bisect clear_inner")!;
					}
					else
					{
						offset = self.expect_num(&v, arg.line, arg.col, "bisect offset")!;
						has_explicit_offset = true;
					}
				case 2:
					if (has_plane_rec)
					{
						cap = self.expect_bool(&v, arg.line, arg.col, "bisect cap")!;
					}
					else
					{
						clear_inner = self.expect_bool(&v, arg.line, arg.col, "bisect clear_inner")!;
					}
				case 3:
					if (has_plane_rec)
					{
						self.set_error(arg.line, arg.col, "bisect(plane, ...) accepts at most 3 positional arguments");
						return EVAL_ERROR~;
					}
					cap = self.expect_bool(&v, arg.line, arg.col, "bisect cap")!;
				default:
					self.set_error(arg.line, arg.col, "bisect() accepts at most 4 arguments (normal=(0,1,0), offset=0.0, clear_inner=false, cap=true)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "offset": case "d":
					offset = self.expect_num(&v, arg.line, arg.col, "bisect offset")!;
					has_explicit_offset = true;
				case "clear_inner":
					clear_inner = self.expect_bool(&v, arg.line, arg.col, "bisect clear_inner")!;
				case "cap":
					cap = self.expect_bool(&v, arg.line, arg.col, "bisect cap")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'bisect'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	PolyMesh? out = mesh::op_bisect(target.mesh, normal, offset, clear_inner, cap, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "bisect() requires a non-zero finite normal and finite offset");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_op_trim_against(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	Value neighbor;
	defer neighbor.free();
	bool has_neighbor = false;
	bool has_plane = false;
	Vec3d plane_n;
	double plane_d = 0.0;
	bool has_side = false;
	mesh::Side side = RIGHT;
	bool has_sel = false;
	bool sel_is_tag = false;
	CallArg sel_arg;
	double embed = 0.0;
	double gap = 0.0;
	bool cap = true;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "side" || (arg.name.len == 0 && pos == 1))
		{
			side = self.parse_side_arg(prog, arg.value, arg.line, arg.col)!;
			has_side = true;
			if (arg.name.len == 0) pos++;
			continue;
		}
		if (arg.name == "tag" || arg.name == "region")
		{
			sel_arg = arg;
			has_sel = true;
			sel_is_tag = true;
			continue;
		}
		if (arg.name == "faces" || arg.name == "sel")
		{
			sel_arg = arg;
			has_sel = true;
			sel_is_tag = false;
			continue;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0 && pos == 0)
		{
			if (v.kind == RECORD)
			{
				self.parse_plane_record(&v, arg.line, arg.col, "trim_against()", &plane_n, &plane_d)!;
				has_plane = true;
			}
			else
			{
				neighbor.free();
				neighbor = v;
				v = {};
				has_neighbor = true;
			}
			pos++;
			continue;
		}
		switch (arg.name)
		{
			case "neighbor": case "other": case "target":
				neighbor.free();
				neighbor = v;
				v = {};
				has_neighbor = true;
			case "plane":
				self.parse_plane_record(&v, arg.line, arg.col, "trim_against plane=", &plane_n, &plane_d)!;
				has_plane = true;
			case "embed":
				embed = self.expect_num(&v, arg.line, arg.col, "trim_against embed")!;
			case "gap":
				gap = self.expect_num(&v, arg.line, arg.col, "trim_against gap")!;
			case "cap":
				cap = self.expect_bool(&v, arg.line, arg.col, "trim_against cap")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'trim_against'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (!has_plane && !has_neighbor)
	{
		self.set_error(e.line, e.col, "trim_against() requires a neighbor mesh/group/name or plane= record");
		return EVAL_ERROR~;
	}

	if (!has_plane)
	{
		PolyMesh* n_mesh = null;
		mesh::SceneGroup* n_grp = null;
		Mat4d n_xform = kmath::mat4d_identity();
		Aabb3d n_box;

		if (neighbor.kind == MESH)
		{
			n_mesh = neighbor.mesh;
			n_box = n_mesh.aabb();
		}
		else if (neighbor.kind == GROUP)
		{
			n_grp = neighbor.group;
			n_box = n_grp.aabb(n_xform, &self.ev.scene);
		}
		else if (neighbor.kind == STRING)
		{
			SceneNodeRef? nref = self.ev.scene.find_node_by_path(neighbor.str);
			if (catch nref)
			{
				self.set_errorf(e.line, e.col, "trim_against(): neighbor '%s' not found in scene", neighbor.str);
				return EVAL_ERROR~;
			}
			n_xform = nref.parent_xform;
			if (nref.is_group)
			{
				n_grp = nref.group;
				n_box = n_grp.aabb(n_xform, &self.ev.scene);
			}
			else
			{
				n_mesh = nref.mesh;
				foreach (pt : n_mesh.verts) n_box.expand(n_xform.mul_point(pt));
			}
		}
		else
		{
			self.set_error(e.line, e.col, "trim_against() neighbor must be a mesh, group, scene path string, or plane record");
			return EVAL_ERROR~;
		}

		if (!n_box.valid)
		{
			self.set_error(e.line, e.col, "trim_against() neighbor has no geometry");
			return EVAL_ERROR~;
		}

		if (has_sel)
		{
			mesh::FacePlane? pl;
			if (n_grp != null)
			{
				FaceSelector sel = sel_is_tag
					? self.parse_region_selector_arg(prog, sel_arg.value, sel_arg.line, sel_arg.col, "trim_against")!
					: self.parse_face_selector_arg(prog, sel_arg.value, sel_arg.line, sel_arg.col)!;
				pl = mesh::group_face_plane(n_grp, sel, n_xform);
			}
			else
			{
				FaceSelector sel = sel_is_tag
					? self.parse_region_selector_arg(prog, sel_arg.value, sel_arg.line, sel_arg.col, "trim_against")!
					: self.parse_flex_face_selector_arg(prog, sel_arg.value, sel_arg.line, sel_arg.col, n_mesh, "trim_against")!;
				pl = mesh::region_face_plane(n_mesh, sel, n_xform);
			}
			if (catch pl)
			{
				self.set_error(e.line, e.col, "trim_against() selector matched zero faces on neighbor");
				return EVAL_ERROR~;
			}
			plane_n = pl.normal;
			plane_d = pl.offset;
		}
		else if (has_side)
		{
			FaceSelector sel = side_to_face_selector(side);
			mesh::FacePlane? pl = n_grp != null
				? mesh::group_face_plane(n_grp, sel, n_xform)
				: mesh::region_face_plane(n_mesh, sel, n_xform);
			if (try resolved = pl)
			{
				plane_n = resolved.normal;
				plane_d = resolved.offset;
			}
			else
			{
				mesh::FacePlane fp = aabb_side_plane(n_box, side);
				plane_n = fp.normal;
				plane_d = fp.offset;
			}
		}
		else
		{
			Vec3d dir = kmath::vec3d_safe_norm(target.mesh.aabb().center() - n_box.center());
			if (dir.dot(dir) < 0.5) dir = { 1.0, 0.0, 0.0 };
			FaceSelector sel = { .kind = BY_NORMAL, .normal = dir, .angle_deg = 35.0 };
			mesh::FacePlane? pl = n_grp != null
				? mesh::group_face_plane(n_grp, sel, n_xform)
				: mesh::region_face_plane(n_mesh, sel, n_xform);
			if (try resolved = pl)
			{
				plane_n = resolved.normal;
				plane_d = resolved.offset;
			}
			else
			{
				mesh::FacePlane fp = aabb_side_plane(n_box, dominant_side_toward(dir));
				plane_n = fp.normal;
				plane_d = fp.offset;
			}
		}
	}

	double eff_offset = plane_d - embed + gap;
	PolyMesh? out = mesh::op_bisect(target.mesh, plane_n, eff_offset, clear_inner: true, cap: cap, allocator: self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "trim_against() failed to bisect target mesh");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

// --- Subdivision & Deformers ---

fn Value? EvalCtx.eval_op_subsurf(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	int levels = 1;
	bool crease = false;
	double angle = 45.0;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: levels = self.expect_int(&v, arg.line, arg.col, "subsurf levels")!;
				case 1: crease = self.expect_bool(&v, arg.line, arg.col, "subsurf crease")!;
				case 2: angle = self.expect_num(&v, arg.line, arg.col, "subsurf angle")!;
				default:
					self.set_error(arg.line, arg.col, "subsurf() accepts at most 3 arguments (levels=1, crease=false, angle=45.0)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "levels": case "level": case "n":
					levels = self.expect_int(&v, arg.line, arg.col, "subsurf levels")!;
				case "crease":
					crease = self.expect_bool(&v, arg.line, arg.col, "subsurf crease")!;
				case "angle": case "crease_angle": case "crease_angle_deg":
					angle = self.expect_num(&v, arg.line, arg.col, "subsurf angle")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'subsurf'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (levels < 1 || levels > mesh::MAX_SUBSURF_LEVELS
		|| !math::is_finite(angle) || angle < 0.0 || angle > 180.0)
	{
		self.set_errorf(e.line, e.col, "subsurf() requires levels in 1..%d and angle in [0, 180]", mesh::MAX_SUBSURF_LEVELS);
		return EVAL_ERROR~;
	}
	if (target.mesh.is_empty())
	{
		Value out = *target;
		*target = {};
		return out;
	}

	PolyMesh? out = mesh::op_subsurf(target.mesh, levels, crease, angle, self.ev.allocator);
	if (catch err = out)
	{
		if (err == mesh::SUBSURF_LIMIT_EXCEEDED)
		{
			self.set_errorf(e.line, e.col, "subsurf() exceeds maximum face limit (%d)", mesh::MAX_SUBSURF_FACES);
		}
		else
		{
			self.set_errorf(e.line, e.col, "subsurf() requires levels in 1..%d and angle in [0, 180]", mesh::MAX_SUBSURF_LEVELS);
		}
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_op_subdivide(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	int levels = 1;
	if (args.len > 1) return self.arity_err(e, "subdivide", "0 or 1");
	if (args.len == 1)
	{
		if (args[0].name.len > 0 && args[0].name != "levels" && args[0].name != "subdivs" && args[0].name != "n")
		{
			self.set_errorf(args[0].line, args[0].col, "Unknown keyword argument '%s' for 'subdivide'", args[0].name);
			return EVAL_ERROR~;
		}
		Value v = self.eval_expr(prog, args[0].value)!;
		defer v.free();
		levels = self.expect_int(&v, args[0].line, args[0].col, "subdivide levels")!;
	}

	PolyMesh? out = mesh::op_subdivide_linear(target.mesh, levels, self.ev.allocator);
	if (catch out)
	{
		self.set_errorf(e.line, e.col, "subdivide() requires levels in 0..%d within face limit", mesh::MAX_DEFORM_SUBDIVS);
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_op_deform(&self, Program* prog, Expr e, Value* target, CallArg[] args) => @pool()
{
	if (args.len == 0)
	{
		self.set_error(e.line, e.col, "deform() requires a deformer kind ('bend', 'twist', 'taper', 'bulge', 'lattice', 'curve', or 'displace')");
		return EVAL_ERROR~;
	}

	sz kind_idx = -1;
	foreach (i, arg : args)
	{
		if ((i == 0 && arg.name.len == 0) || arg.name == "kind")
		{
			if (kind_idx >= 0)
			{
				self.set_error(arg.line, arg.col, "Multiple values for deform() kind");
				return EVAL_ERROR~;
			}
			kind_idx = i;
		}
	}
	if (kind_idx < 0)
	{
		self.set_error(e.line, e.col, "deform() requires a deformer kind string");
		return EVAL_ERROR~;
	}

	Value kind_val;
	defer kind_val.free();
	String kind_str = "";
	Expr kind_expr = *prog.expr(args[kind_idx].value);
	if (kind_expr.kind == IDENT && !self.has_bound_ident(kind_expr.name))
	{
		kind_str = kind_expr.name;
	}
	else
	{
		kind_val = self.eval_expr(prog, args[kind_idx].value)!;
		if (kind_val.kind != STRING)
		{
			self.set_error(args[kind_idx].line, args[kind_idx].col, "deform() kind must be a string");
			return EVAL_ERROR~;
		}
		kind_str = kind_val.str;
	}

	CallArg[] sub_args = alloc::new_array(tmem, CallArg, args.len - 1);
	sz dst = 0;
	foreach (i, arg : args)
	{
		if (i != kind_idx) sub_args[dst++] = arg;
	}

	switch (kind_str.to_lower_tcopy())
	{
		case "bend":     return self.eval_deform_bend(prog, e, target, sub_args);
		case "twist":    return self.eval_deform_twist(prog, e, target, sub_args);
		case "taper":    return self.eval_deform_taper(prog, e, target, sub_args);
		case "bulge":    return self.eval_deform_bulge(prog, e, target, sub_args);
		case "lattice":  return self.eval_deform_lattice(prog, e, target, sub_args);
		case "curve":    return self.eval_deform_curve(prog, e, target, sub_args);
		case "displace": return self.eval_deform_displace(prog, e, target, sub_args);
		default:
			self.set_errorf(args[kind_idx].line, args[kind_idx].col, "Unknown deformer kind '%s'", kind_str);
			return EVAL_ERROR~;
	}
}

fn Value? EvalCtx.eval_deform_bend(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	Axis axis = Y;
	Axis dir = X;
	bool has_dir = false;
	double angle = 90.0;
	int subdivs = 0;
	bool angle_first = false;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "axis")
		{
			axis = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		if (arg.name == "dir" || arg.name == "bend_dir")
		{
			dir = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			has_dir = true;
			continue;
		}
		if (arg.name.len == 0 && pos == 0)
		{
			Expr first_e = *prog.expr(arg.value);
			if (first_e.kind == IDENT && !self.has_bound_ident(first_e.name))
			{
				if (try ax = parse_axis_string(first_e.name))
				{
					axis = ax;
					pos++;
					continue;
				}
			}
			Value v = self.eval_expr(prog, arg.value)!;
			defer v.free();
			if (v.kind == STRING)
			{
				if (try ax = parse_axis_string(v.str))
				{
					axis = ax;
					pos++;
					continue;
				}
			}
			angle = self.expect_num(&v, arg.line, arg.col, "bend angle")!;
			angle_first = true;
			pos++;
			continue;
		}
		if (arg.name.len == 0 && !angle_first && pos == 1)
		{
			dir = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			has_dir = true;
			pos++;
			continue;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			if (angle_first)
			{
				if (pos == 1)
				{
					subdivs = self.expect_int(&v, arg.line, arg.col, "bend subdivs")!;
				}
				else
				{
					self.set_error(arg.line, arg.col, "bend() accepts (axis=y, dir=x, angle=90, subdivs=0)");
					return EVAL_ERROR~;
				}
			}
			else
			{
				switch (pos)
				{
					case 2: angle = self.expect_num(&v, arg.line, arg.col, "bend angle")!;
					case 3: subdivs = self.expect_int(&v, arg.line, arg.col, "bend subdivs")!;
					default:
						self.set_error(arg.line, arg.col, "bend() accepts at most 4 arguments (axis=y, dir=x, angle=90, subdivs=0)");
						return EVAL_ERROR~;
				}
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "angle": case "angle_deg":
					angle = self.expect_num(&v, arg.line, arg.col, "bend angle")!;
				case "subdivs": case "subdivisions":
					subdivs = self.expect_int(&v, arg.line, arg.col, "bend subdivs")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'bend'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_dir && axis == X) dir = Y;

	PolyMesh? out = mesh::op_deform_bend(target.mesh, axis, dir, angle, subdivs, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "bend() requires axis != dir, finite angle, and subdivs in 0..4");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn void? EvalCtx.parse_axis_scalar_subdivs(
	&self,
	Program* prog,
	CallArg[] args,
	String op_name,
	String scalar_kw1,
	String scalar_kw2,
	String scalar_label,
	String subdivs_label,
	String usage_hint,
	Axis* axis_io,
	double* scalar_io,
	int* subdivs_io)
{
	bool num_first = false;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "axis")
		{
			*axis_io = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		if (arg.name.len == 0 && pos == 0)
		{
			Expr first_e = *prog.expr(arg.value);
			if (first_e.kind == IDENT && !self.has_bound_ident(first_e.name))
			{
				if (try ax = parse_axis_string(first_e.name))
				{
					*axis_io = ax;
					pos++;
					continue;
				}
			}
			Value v = self.eval_expr(prog, arg.value)!;
			defer v.free();
			if (v.kind == STRING)
			{
				if (try ax = parse_axis_string(v.str))
				{
					*axis_io = ax;
					pos++;
					continue;
				}
			}
			*scalar_io = self.expect_num(&v, arg.line, arg.col, scalar_label)!;
			num_first = true;
			pos++;
			continue;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			sz slot = num_first ? pos + 1 : pos;
			switch (slot)
			{
				case 1: *scalar_io = self.expect_num(&v, arg.line, arg.col, scalar_label)!;
				case 2: *subdivs_io = self.expect_int(&v, arg.line, arg.col, subdivs_label)!;
				default:
					self.set_errorf(arg.line, arg.col, "%s() accepts at most 3 arguments %s", op_name, usage_hint);
					return EVAL_ERROR~;
			}
			pos++;
			continue;
		}

		if (arg.name == scalar_kw1 || arg.name == scalar_kw2)
		{
			*scalar_io = self.expect_num(&v, arg.line, arg.col, scalar_label)!;
		}
		else if (arg.name == "subdivs" || arg.name == "subdivisions")
		{
			*subdivs_io = self.expect_int(&v, arg.line, arg.col, subdivs_label)!;
		}
		else
		{
			self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, op_name);
			return EVAL_ERROR~;
		}
	}
}

fn Value? EvalCtx.eval_deform_twist(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	Axis axis = Y;
	double angle = 90.0;
	int subdivs = 0;
	self.parse_axis_scalar_subdivs(
		prog, args, "twist", "angle", "angle_deg", "twist angle", "twist subdivs",
		"(axis=y, angle=90, subdivs=0)", &axis, &angle, &subdivs)!;

	PolyMesh? out = mesh::op_deform_twist(target.mesh, axis, angle, subdivs, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "twist() requires finite angle and subdivs in 0..4");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_deform_taper(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	Axis axis = Y;
	double factor = 0.5;
	int subdivs = 0;
	self.parse_axis_scalar_subdivs(
		prog, args, "taper", "factor", "scale", "taper factor", "taper subdivs",
		"(axis=y, factor=0.5, subdivs=0)", &axis, &factor, &subdivs)!;

	PolyMesh? out = mesh::op_deform_taper(target.mesh, axis, factor, subdivs, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "taper() requires factor > 0 and subdivs in 0..4");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_deform_bulge(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	Axis axis = Y;
	double amount = 0.25;
	int subdivs = 0;
	bool has_origin = false;
	Vec3d origin = { 0.0, 0.0, 0.0 };
	bool num_first = false;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "axis")
		{
			axis = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		if (arg.name.len == 0 && pos == 0)
		{
			Expr first_e = *prog.expr(arg.value);
			if (first_e.kind == IDENT && !self.has_bound_ident(first_e.name))
			{
				if (try ax = parse_axis_string(first_e.name))
				{
					axis = ax;
					pos++;
					continue;
				}
			}
			Value v = self.eval_expr(prog, arg.value)!;
			defer v.free();
			if (v.kind == STRING)
			{
				if (try ax = parse_axis_string(v.str))
				{
					axis = ax;
					pos++;
					continue;
				}
			}
			amount = self.expect_num(&v, arg.line, arg.col, "bulge amount")!;
			num_first = true;
			pos++;
			continue;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			sz slot = num_first ? pos + 1 : pos;
			switch (slot)
			{
				case 1: amount = self.expect_num(&v, arg.line, arg.col, "bulge amount")!;
				case 2: subdivs = self.expect_int(&v, arg.line, arg.col, "bulge subdivs")!;
				default:
					self.set_error(arg.line, arg.col, "bulge() accepts at most 3 positional arguments (axis=y, amount=0.25, subdivs=0, origin=...)");
					return EVAL_ERROR~;
			}
			pos++;
			continue;
		}

		switch (arg.name)
		{
			case "amount":
			case "amt":
				amount = self.expect_num(&v, arg.line, arg.col, "bulge amount")!;
			case "subdivs":
			case "subdivisions":
				subdivs = self.expect_int(&v, arg.line, arg.col, "bulge subdivs")!;
			case "origin":
			case "center":
				origin = self.expect_vec3(&v, arg.line, arg.col, "bulge origin")!;
				has_origin = true;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'bulge'", arg.name);
				return EVAL_ERROR~;
		}
	}

	PolyMesh? out = mesh::op_deform_bulge(
		target.mesh, axis, amount, subdivs, self.ev.allocator, has_origin ? &origin : null);
	if (catch out)
	{
		self.set_error(e.line, e.col, "bulge() requires amount > -0.95, finite origin, and subdivs in 0..4");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_deform_lattice(&self, Program* prog, Expr e, Value* target, CallArg[] args) => @pool()
{
	Vec3d[8] corners;
	bool has_corners = false;
	int subdivs = 0;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0:
					List {Vec3d} pts;
					pts.tinit();
					self.expect_vec3_list(&v, arg.line, arg.col, "lattice corners", &pts)!;
					if (pts.len() != 8)
					{
						self.set_error(arg.line, arg.col, "deform('lattice') corners must contain exactly 8 3-tuples");
						return EVAL_ERROR~;
					}
					for (sz i = 0; i < 8; i++) corners[i] = pts[i];
					has_corners = true;
				case 1:
					subdivs = self.expect_int(&v, arg.line, arg.col, "lattice subdivs")!;
				default:
					self.set_error(arg.line, arg.col, "deform('lattice') accepts (corners, subdivs=0)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "corners":
					List {Vec3d} pts;
					pts.tinit();
					self.expect_vec3_list(&v, arg.line, arg.col, "lattice corners", &pts)!;
					if (pts.len() != 8)
					{
						self.set_error(arg.line, arg.col, "deform('lattice') corners must contain exactly 8 3-tuples");
						return EVAL_ERROR~;
					}
					for (sz i = 0; i < 8; i++) corners[i] = pts[i];
					has_corners = true;
				case "subdivs": case "subdivisions":
					subdivs = self.expect_int(&v, arg.line, arg.col, "lattice subdivs")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for deform('lattice')", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_corners)
	{
		self.set_error(e.line, e.col, "deform('lattice') requires 'corners' (8 3-tuples)");
		return EVAL_ERROR~;
	}

	PolyMesh? out = mesh::op_deform_lattice(target.mesh, corners, subdivs, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "deform('lattice') received invalid corners or subdivs");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_deform_curve(&self, Program* prog, Expr e, Value* target, CallArg[] args) => @pool()
{
	List {Vec3d} path;
	path.tinit();
	bool has_path = false;
	Axis axis = Y;
	int subdivs = 0;
	sz pos = 0;

	foreach (arg : args)
	{
		if ((arg.name.len == 0 && pos == 1) || arg.name == "axis")
		{
			axis = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			if (arg.name.len == 0) pos++;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0:
					self.expect_vec3_list(&v, arg.line, arg.col, "curve path", &path)!;
					has_path = true;
				case 2:
					subdivs = self.expect_int(&v, arg.line, arg.col, "curve subdivs")!;
				default:
					self.set_error(arg.line, arg.col, "deform('curve') accepts (path, axis=y, subdivs=0)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "path": case "pts":
					self.expect_vec3_list(&v, arg.line, arg.col, "curve path", &path)!;
					has_path = true;
				case "subdivs": case "subdivisions":
					subdivs = self.expect_int(&v, arg.line, arg.col, "curve subdivs")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for deform('curve')", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_path)
	{
		self.set_error(e.line, e.col, "deform('curve') requires a 3D 'path' polyline");
		return EVAL_ERROR~;
	}

	PolyMesh? out = mesh::op_deform_curve(target.mesh, path.array_view(), axis, subdivs, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "deform('curve') requires a non-degenerate path (>= 2 points) and subdivs in 0..4");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_deform_displace(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	double amplitude = 0.05;
	double scale = 2.0;
	int octaves = 3;
	long seed = 0;
	int subdivs = 0;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: amplitude = self.expect_num(&v, arg.line, arg.col, "displace amplitude")!;
				case 1: scale = self.expect_num(&v, arg.line, arg.col, "displace scale")!;
				case 2: octaves = self.expect_int(&v, arg.line, arg.col, "displace octaves")!;
				case 3: seed = self.expect_long(&v, arg.line, arg.col, "displace seed")!;
				case 4: subdivs = self.expect_int(&v, arg.line, arg.col, "displace subdivs")!;
				default:
					self.set_error(arg.line, arg.col, "displace() accepts at most 5 arguments (amplitude=0.05, scale=2.0, octaves=3, seed=0, subdivs=0)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "amplitude": case "amp":
					amplitude = self.expect_num(&v, arg.line, arg.col, "displace amplitude")!;
				case "scale": case "freq":
					scale = self.expect_num(&v, arg.line, arg.col, "displace scale")!;
				case "octaves":
					octaves = self.expect_int(&v, arg.line, arg.col, "displace octaves")!;
				case "seed":
					seed = self.expect_long(&v, arg.line, arg.col, "displace seed")!;
				case "subdivs": case "subdivisions":
					subdivs = self.expect_int(&v, arg.line, arg.col, "displace subdivs")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'displace'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	PolyMesh? out = mesh::op_deform_displace(target.mesh, amplitude, scale, octaves, seed, subdivs, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "displace() requires finite amplitude, scale > 0, octaves in 1..16, and subdivs in 0..4");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

// --- UV Mapping & Atlas Operators ---

fn Value? EvalCtx.eval_op_unwrap(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	double angle = 45.0;
	double margin = 0.01;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: angle = self.expect_num(&v, arg.line, arg.col, "unwrap angle")!;
				case 1: margin = self.expect_num(&v, arg.line, arg.col, "unwrap margin")!;
				default:
					self.set_error(arg.line, arg.col, "unwrap() accepts at most 2 arguments (angle=45.0, margin=0.01)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "angle": case "angle_deg":
					angle = self.expect_num(&v, arg.line, arg.col, "unwrap angle")!;
				case "margin": case "gutter": case "padding":
					margin = self.expect_num(&v, arg.line, arg.col, "unwrap margin")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'unwrap'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (catch err = mesh::op_uv_unwrap(target.mesh, angle, margin))
	{
		if (err == mesh::INVALID_UV_ARGS)
		{
			self.set_error(e.line, e.col, "unwrap() requires angle in (0, 180] and margin in [0, 0.2]");
		}
		else
		{
			self.set_error(e.line, e.col, "unwrap() failed to pack UV charts");
		}
		return EVAL_ERROR~;
	}

	Value out = *target;
	*target = {};
	return out;
}

fn UvProjection? EvalCtx.parse_uv_proj_arg(&self, Program* prog, ExprId eid, sz line, sz col)
{
	Expr arg = *prog.expr(eid);
	if (arg.kind == IDENT && !self.has_bound_ident(arg.name))
	{
		if (try proj = mesh::parse_uv_projection(arg.name)) return proj;
	}
	Value v = self.eval_expr(prog, eid)!;
	defer v.free();
	if (v.kind == STRING)
	{
		if (try proj = mesh::parse_uv_projection(v.str)) return proj;
		self.set_errorf(line, col, "Unknown uv_project mode '%s' (expected 'box', 'planar', 'cylindrical', or 'slope')", v.str);
		return EVAL_ERROR~;
	}
	self.set_error(line, col, "uv_project() mode must be 'box', 'planar', 'cylindrical', or 'slope'");
	return EVAL_ERROR~;
}

fn void? apply_group_uv_project_recursive(
	SceneGroup* grp,
	Mat4d parent_xform,
	UvProjection proj,
	double scale,
	Vec2d scale_uv,
	Axis axis,
	double rot_deg,
	bool flip_u,
	bool flip_v,
	Vec2d offset,
	FaceSelector* sel) @local
{
	Mat4d cur_xform = parent_xform.mul(grp.local_matrix());
	bool has_xform = !cur_xform.is_identity();
	bool flipped = has_xform && cur_xform.det3() < 0.0;
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (!has_xform)
				{
					mesh::op_uv_project(
						&c.mesh, proj, scale, axis, flip_v, offset,
						scale_uv: scale_uv, rot_deg: rot_deg, flip_u: flip_u, sel: sel
					)!;
				}
				else
				{
					// Project in assembled group space without baking parent TRS into child vertices.
					PolyMesh tmp = c.mesh.clone(mem);
					defer tmp.free();
					tmp.transform(cur_xform);
					mesh::op_uv_project(
						&tmp, proj, scale, axis, flip_v, offset,
						scale_uv: scale_uv, rot_deg: rot_deg, flip_u: flip_u, sel: sel
					)!;
					if (tmp.has_uvs())
					{
						c.mesh.uvs.clear();
						c.mesh.uvs.reserve(tmp.uvs.len());
						c.mesh.uvs.push_all(tmp.uvs.array_view());
						if (flipped)
						{
							// Undo the corner reversal performed by `flip_winding` on negative-det scales.
							foreach (f : c.mesh.faces)
							{
								for (sz i = 0; i < f.count / 2; i++)
								{
									sz a = f.start + i;
									sz b = f.start + f.count - 1 - i;
									Vec2f u = c.mesh.uvs[a];
									c.mesh.uvs[a] = c.mesh.uvs[b];
									c.mesh.uvs[b] = u;
								}
							}
						}
						c.mesh.uvs_auto = false;
					}
				}
			case GROUP:
				if (c.group != null)
				{
					apply_group_uv_project_recursive(
						c.group, cur_xform, proj, scale, scale_uv, axis, rot_deg, flip_u, flip_v, offset, sel
					)!;
				}
			case INSTANCES:
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn Value? EvalCtx.eval_op_uv_project(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	UvProjection proj = BOX;
	double scale = 1.0;
	Vec2d scale_uv = { 0.0, 0.0 };
	Axis axis = Y;
	double rot_deg = 0.0;
	bool flip_u = false;
	bool flip_v = false;
	Vec2d offset = { 0.0, 0.0 };
	bool has_faces = false;
	FaceSelector faces_sel;
	sz pos = 0;

	foreach (arg : args)
	{
		if ((arg.name.len == 0 && pos == 0) || arg.name == "mode" || arg.name == "proj" || arg.name == "projection")
		{
			proj = self.parse_uv_proj_arg(prog, arg.value, arg.line, arg.col)!;
			if (arg.name.len == 0) pos++;
			continue;
		}
		if ((arg.name.len == 0 && pos == 2) || arg.name == "axis")
		{
			axis = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			if (arg.name.len == 0) pos++;
			continue;
		}
		if (arg.name == "faces" || arg.name == "sel")
		{
			faces_sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			has_faces = true;
			continue;
		}
		if (arg.name == "tag" || arg.name == "region")
		{
			faces_sel = self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "uv_project")!;
			has_faces = true;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			if (pos == 1)
			{
				if (v.kind == NUMBER)
				{
					scale = self.expect_num(&v, arg.line, arg.col, "uv_project scale")!;
					scale_uv = { 0.0, 0.0 };
				}
				else
				{
					Vec2d s2 = self.expect_vec2(&v, arg.line, arg.col, "uv_project scale")!;
					if (s2.x <= 0.0 || s2.y <= 0.0)
					{
						self.set_error(arg.line, arg.col, "uv_project() scale components must be > 0");
						return EVAL_ERROR~;
					}
					scale_uv = s2;
				}
			}
			else
			{
				self.set_error(arg.line, arg.col, "uv_project() accepts at most 3 positional arguments (mode='box', scale=1.0, axis=y)");
				return EVAL_ERROR~;
			}
			pos++;
		}
		else if (arg.name == "scale")
		{
			if (v.kind == NUMBER)
			{
				scale = self.expect_num(&v, arg.line, arg.col, "uv_project scale")!;
				scale_uv = { 0.0, 0.0 };
			}
			else
			{
				Vec2d s2 = self.expect_vec2(&v, arg.line, arg.col, "uv_project scale")!;
				if (s2.x <= 0.0 || s2.y <= 0.0)
				{
					self.set_error(arg.line, arg.col, "uv_project() scale components must be > 0");
					return EVAL_ERROR~;
				}
				scale_uv = s2;
			}
		}
		else if (arg.name == "rot" || arg.name == "rot_deg")
		{
			rot_deg = self.expect_num(&v, arg.line, arg.col, "uv_project rot")!;
		}
		else if (arg.name == "flip_u")
		{
			flip_u = self.expect_bool(&v, arg.line, arg.col, "uv_project flip_u")!;
		}
		else if (arg.name == "flip_v")
		{
			flip_v = self.expect_bool(&v, arg.line, arg.col, "uv_project flip_v")!;
		}
		else if (arg.name == "offset")
		{
			if (v.kind == NUMBER)
			{
				offset = { self.expect_num(&v, arg.line, arg.col, "uv_project offset")!, 0.0 };
			}
			else
			{
				offset = self.expect_vec2(&v, arg.line, arg.col, "uv_project offset")!;
			}
		}
		else
		{
			self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'uv_project'", arg.name);
			return EVAL_ERROR~;
		}
	}

	if (target.kind == GROUP)
	{
		if (catch apply_group_uv_project_recursive(
			target.group, kmath::mat4d_identity(), proj, scale, scale_uv, axis, rot_deg, flip_u, flip_v, offset,
			has_faces ? &faces_sel : null))
		{
			self.set_error(e.line, e.col, "uv_project() requires finite scale > 0, finite offset, and finite rot");
			return EVAL_ERROR~;
		}
	}
	else if (catch mesh::op_uv_project(
		target.mesh, proj, scale, axis, flip_v, offset,
		scale_uv: scale_uv, rot_deg: rot_deg, flip_u: flip_u, sel: has_faces ? &faces_sel : null))
	{
		self.set_error(e.line, e.col, "uv_project() requires finite scale > 0, finite offset, and finite rot");
		return EVAL_ERROR~;
	}

	Value out = *target;
	*target = {};
	return out;
}

fn void? apply_group_uv_jitter_recursive(
	SceneGroup* grp,
	double offset,
	double offset_v,
	double rot_deg,
	double rot_step_deg,
	double scale_var,
	uint seed,
	bool flip_u,
	bool flip_v,
	FaceSelector* sel) @local
{
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				mesh::op_uv_jitter(
					&c.mesh,
					offset: offset,
					rot_deg: rot_deg,
					rot_step_deg: rot_step_deg,
					scale_var: scale_var,
					seed: seed,
					flip_u: flip_u,
					flip_v: flip_v,
					sel: sel,
					offset_v: offset_v
				)!;
			case GROUP:
				if (c.group != null)
				{
					apply_group_uv_jitter_recursive(
						c.group, offset, offset_v, rot_deg, rot_step_deg, scale_var, seed, flip_u, flip_v, sel
					)!;
				}
			case INSTANCES:
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn Value? EvalCtx.eval_op_uv_jitter(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	double offset = 1.0;
	double offset_v = -1.0;
	double rot_deg = 0.0;
	double rot_step_deg = 0.0;
	double scale_var = 0.0;
	long seed_val = 0;
	bool flip_all = false;
	bool flip_u = false;
	bool flip_v = false;
	bool has_flip_u = false;
	bool has_flip_v = false;
	bool has_faces = false;
	FaceSelector faces_sel;
	String[*] pos_names = { "offset", "rot", "seed" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "uv_jitter")!;
		if (key == "faces" || key == "sel")
		{
			faces_sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			has_faces = true;
			continue;
		}
		if (key == "region" || key == "tag")
		{
			faces_sel = self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "uv_jitter")!;
			has_faces = true;
			continue;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "offset":
				if (v.kind == NUMBER)
				{
					offset = self.expect_num(&v, arg.line, arg.col, "uv_jitter offset")!;
					offset_v = -1.0;
				}
				else
				{
					Vec2d off2 = self.expect_vec2(&v, arg.line, arg.col, "uv_jitter offset")!;
					if (off2.x < 0.0 || off2.y < 0.0)
					{
						self.set_error(arg.line, arg.col, "uv_jitter() offset components must be >= 0");
						return EVAL_ERROR~;
					}
					offset = off2.x;
					offset_v = off2.y;
				}
			case "rot":
			case "rot_deg":
				rot_deg = self.expect_num(&v, arg.line, arg.col, "uv_jitter rot")!;
			case "rot_step":
			case "rot_step_deg":
				rot_step_deg = self.expect_num(&v, arg.line, arg.col, "uv_jitter rot_step")!;
			case "scale":
			case "scale_var":
				scale_var = self.expect_num(&v, arg.line, arg.col, "uv_jitter scale")!;
			case "seed":
				seed_val = self.expect_long(&v, arg.line, arg.col, "uv_jitter seed")!;
			case "flip":
				flip_all = self.expect_bool(&v, arg.line, arg.col, "uv_jitter flip")!;
			case "flip_u":
				flip_u = self.expect_bool(&v, arg.line, arg.col, "uv_jitter flip_u")!;
				has_flip_u = true;
			case "flip_v":
				flip_v = self.expect_bool(&v, arg.line, arg.col, "uv_jitter flip_v")!;
				has_flip_v = true;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'uv_jitter'", arg.name);
				return EVAL_ERROR~;
		}
	}

	uint seed = (uint)((ulong)seed_val ^ ((ulong)seed_val >> 32));
	bool eff_flip_u = has_flip_u ? flip_u : flip_all;
	bool eff_flip_v = has_flip_v ? flip_v : flip_all;

	if (target.kind == GROUP)
	{
		if (catch err = apply_group_uv_jitter_recursive(
			target.group,
			offset, offset_v, rot_deg, rot_step_deg, scale_var, seed, eff_flip_u, eff_flip_v,
			has_faces ? &faces_sel : null))
		{
			if (err == mesh::UV_MISSING)
			{
				self.set_error(e.line, e.col, "uv_jitter() requires UVs; run unwrap() or uv_project() first");
			}
			else
			{
				self.set_error(e.line, e.col, "uv_jitter() requires finite offset >= 0, rot >= 0, rot_step >= 0, and scale in [0, 1)");
			}
			return EVAL_ERROR~;
		}
	}
	else if (catch err = mesh::op_uv_jitter(
		target.mesh,
		offset: offset,
		rot_deg: rot_deg,
		rot_step_deg: rot_step_deg,
		scale_var: scale_var,
		seed: seed,
		flip_u: eff_flip_u,
		flip_v: eff_flip_v,
		sel: has_faces ? &faces_sel : null,
		offset_v: offset_v))
	{
		if (err == mesh::UV_MISSING)
		{
			self.set_error(e.line, e.col, "uv_jitter() requires UVs; run unwrap() or uv_project() first");
		}
		else
		{
			self.set_error(e.line, e.col, "uv_jitter() requires finite offset >= 0, rot >= 0, rot_step >= 0, and scale in [0, 1)");
		}
		return EVAL_ERROR~;
	}

	Value out = *target;
	*target = {};
	return out;
}

fn Value? EvalCtx.eval_op_uv_weight(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	if (args.len == 0)
	{
		self.set_error(e.line, e.col, "uv_weight() requires a weight in [0.1, 8.0] (optional faces=all)");
		return EVAL_ERROR~;
	}

	bool has_weight = false;
	double weight = 1.0;
	bool has_faces = false;
	FaceSelector faces_sel;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0:
					Value v = self.eval_expr(prog, arg.value)!;
					defer v.free();
					weight = self.expect_num(&v, arg.line, arg.col, "uv_weight weight")!;
					has_weight = true;
				case 1:
					faces_sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
					has_faces = true;
				default:
					self.set_error(arg.line, arg.col, "uv_weight() accepts at most 2 arguments (weight, faces=all)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "weight": case "w":
					Value v = self.eval_expr(prog, arg.value)!;
					defer v.free();
					weight = self.expect_num(&v, arg.line, arg.col, "uv_weight weight")!;
					has_weight = true;
				case "faces":
					faces_sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
					has_faces = true;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'uv_weight'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_weight)
	{
		self.set_error(e.line, e.col, "uv_weight() requires a weight in [0.1, 8.0]");
		return EVAL_ERROR~;
	}
	if (!math::is_finite(weight) || weight < (double)mesh::MIN_UV_WEIGHT || weight > (double)mesh::MAX_UV_WEIGHT)
	{
		self.set_error(e.line, e.col, "uv_weight() requires finite weight in [0.1, 8.0]");
		return EVAL_ERROR~;
	}

	if (has_faces)
	{
		mesh::op_set_faces_uv_weight(target.mesh, faces_sel, (float)weight);
	}
	else
	{
		target.mesh.set_uv_weight((float)weight);
	}

	Value out = *target;
	*target = {};
	return out;
}

fn void? EvalCtx.parse_crease_edges_arg(
	&self,
	Program* prog,
	ExprId eid,
	sz line,
	sz col,
	EdgeSelector* out_edge_sel,
	FaceSelector* out_boundary_face_sel,
	bool* out_has_boundary_of)
{
	Expr arg = *prog.expr(eid);
	if (arg.kind == IDENT)
	{
		if (try es = mesh::parse_edge_selector(arg.name))
		{
			if (!self.has_bound_ident(arg.name))
			{
				*out_edge_sel = es;
				*out_has_boundary_of = false;
				return;
			}
		}
	}
	Value v = self.eval_expr(prog, eid)!;
	defer v.free();
	if (v.kind == BOUNDARY_EDGE_SEL)
	{
		*out_boundary_face_sel = *v.face_sel;
		*out_has_boundary_of = true;
		return;
	}
	*out_edge_sel = self.resolve_edge_selector_value(&v, line, col)!;
	*out_has_boundary_of = false;
}

fn Value? EvalCtx.eval_op_crease(&self, Program* prog, Expr e, Value* target, CallArg[] args) => @pool()
{
	EdgeSelector edge_sel = { .kind = EdgeSelectorKind.ALL };
	FaceSelector face_sel = { .kind = ALL };
	FaceSelector boundary_face_sel = { .kind = ALL };
	bool has_edges_arg = false;
	bool has_boundary_of = false;
	double weight = 1.0;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "faces" || arg.name == "sel")
		{
			face_sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		if (arg.name == "region" || arg.name == "tag")
		{
			face_sel = self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "crease")!;
			continue;
		}
		if (arg.name == "boundary_of")
		{
			if (has_edges_arg || has_boundary_of)
			{
				self.set_error(arg.line, arg.col, "crease() cannot specify both 'edges' and 'boundary_of'");
				return EVAL_ERROR~;
			}
			boundary_face_sel = self.parse_flex_face_selector_arg(prog, arg.value, arg.line, arg.col, target.mesh, "crease")!;
			has_boundary_of = true;
			continue;
		}
		if ((arg.name.len == 0 && pos == 0) || arg.name == "edges" || arg.name == "edge")
		{
			if (has_edges_arg || has_boundary_of)
			{
				self.set_error(arg.line, arg.col, "crease() cannot specify both 'edges' and 'boundary_of'");
				return EVAL_ERROR~;
			}
			bool is_bof = false;
			self.parse_crease_edges_arg(prog, arg.value, arg.line, arg.col, &edge_sel, &boundary_face_sel, &is_bof)!;
			if (is_bof) { has_boundary_of = true; } else { has_edges_arg = true; }
			if (arg.name.len == 0) pos++;
			continue;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 1:
					weight = self.expect_num(&v, arg.line, arg.col, "crease weight")!;
				default:
					self.set_error(arg.line, arg.col, "crease() accepts at most 2 positional arguments (edges, weight=1.0)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "weight": case "w":
					weight = self.expect_num(&v, arg.line, arg.col, "crease weight")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'crease'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!math::is_finite(weight) || weight < 0.0 || weight > 1.0)
	{
		self.set_error(e.line, e.col, "crease() requires finite weight in [0, 1]");
		return EVAL_ERROR~;
	}

	if (has_boundary_of)
	{
		sz face_count = target.mesh.faces.len();
		if (face_count > 0)
		{
			bool[] region_mask = alloc::new_array(tmem, bool, face_count);
			List {sz} reg_faces = mesh::select_faces(target.mesh, boundary_face_sel, tmem);
			foreach (fi : reg_faces) region_mask[fi] = true;

			bool use_filter = (face_sel.kind != ALL);
			bool[] filter_mask;
			if (use_filter)
			{
				filter_mask = alloc::new_array(tmem, bool, face_count);
				List {sz} f_faces = mesh::select_faces(target.mesh, face_sel, tmem);
				foreach (fi : f_faces) filter_mask[fi] = true;
			}

			List {mesh::UndirectedEdge} all_edges = mesh::extract_edges(target.mesh, tmem);
			foreach (edge : all_edges)
			{
				bool in_a = region_mask[edge.face_a];
				bool in_b = (edge.face_b >= 0) && region_mask[edge.face_b];
				if ((in_a == in_b) && !(in_a && edge.is_boundary)) continue;
				if (use_filter)
				{
					bool hit = filter_mask[edge.face_a] || (edge.face_b >= 0 && filter_mask[edge.face_b]);
					if (!hit) continue;
				}
				target.mesh.set_edge_crease(edge.a, edge.b, weight);
			}
		}
	}
	else
	{
		(void)mesh::op_crease_edges(target.mesh, edge_sel, face_sel, weight);
	}
	Value out = *target;
	*target = {};
	return out;
}

fn void? EvalCtx.collect_atlas_part_names(&self, Program* prog, ExprId eid, sz line, sz col, List {String}* out_names)
{
	Expr pe = *prog.expr(eid);
	if (pe.kind == LIST || pe.kind == TUPLE)
	{
		ExprId[] items = prog.expr_arg_slice(pe.elems.elem_start, pe.elems.elem_count);
		foreach (item_id : items)
		{
			Expr item = *prog.expr(item_id);
			if (item.kind == IDENT)
			{
				if (self.ev.scene.part_map.has_key(item.name) && !self.has_bound_ident(item.name))
				{
					out_names.push(item.name.tcopy());
					continue;
				}
				if (!self.has_bound_ident(item.name))
				{
					self.set_errorf(item.line, item.col, "atlas(): part '%s' not found in scene", item.name);
					return EVAL_ERROR~;
				}
			}
			Value v = self.eval_expr(prog, item_id)!;
			defer v.free();
			if (v.kind != STRING || v.str.len == 0)
			{
				self.set_error(item.line, item.col, "atlas() parts list must contain part names or part identifiers");
				return EVAL_ERROR~;
			}
			out_names.push(v.str.tcopy());
		}
		return;
	}

	Value v = self.eval_expr(prog, eid)!;
	defer v.free();
	if (v.kind != LIST && v.kind != TUPLE)
	{
		self.set_error(line, col, "atlas() 'parts' must be a list of part names or part identifiers");
		return EVAL_ERROR~;
	}
	foreach (&el : *v.elems)
	{
		if (el.kind != STRING || el.str.len == 0)
		{
			self.set_error(line, col, "atlas() 'parts' elements must be non-empty part name strings");
			return EVAL_ERROR~;
		}
		out_names.push(el.str.tcopy());
	}
}

fn Value? EvalCtx.eval_op_atlas(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	if (piped != null)
	{
		self.set_error(e.line, e.col, "'atlas' cannot be used in a pipe");
		return EVAL_ERROR~;
	}

	List {String} explicit_names;
	explicit_names.tinit();
	double angle = 45.0;
	double margin = 0.01;
	bool num_first = false;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "parts")
		{
			explicit_names.clear();
			self.collect_atlas_part_names(prog, arg.value, arg.line, arg.col, &explicit_names)!;
			continue;
		}
		if (arg.name.len == 0 && pos == 0)
		{
			Expr first_e = *prog.expr(arg.value);
			if (first_e.kind == LIST || first_e.kind == TUPLE)
			{
				self.collect_atlas_part_names(prog, arg.value, arg.line, arg.col, &explicit_names)!;
				pos++;
				continue;
			}
			Value v = self.eval_expr(prog, arg.value)!;
			defer v.free();
			if (v.kind == NUMBER)
			{
				angle = self.expect_num(&v, arg.line, arg.col, "atlas angle")!;
				num_first = true;
				pos++;
				continue;
			}
			if (v.kind == LIST || v.kind == TUPLE)
			{
				foreach (&el : *v.elems)
				{
					if (el.kind != STRING || el.str.len == 0)
					{
						self.set_error(arg.line, arg.col, "atlas() 'parts' elements must be non-empty part name strings");
						return EVAL_ERROR~;
					}
					explicit_names.push(el.str.tcopy());
				}
				pos++;
				continue;
			}
			self.set_error(arg.line, arg.col, "atlas() first argument must be a parts list or angle number");
			return EVAL_ERROR~;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			if (num_first)
			{
				if (pos == 1)
				{
					margin = self.expect_num(&v, arg.line, arg.col, "atlas margin")!;
				}
				else
				{
					self.set_error(arg.line, arg.col, "atlas() accepts (parts=[], angle=45.0, margin=0.01)");
					return EVAL_ERROR~;
				}
			}
			else
			{
				switch (pos)
				{
					case 1: angle = self.expect_num(&v, arg.line, arg.col, "atlas angle")!;
					case 2: margin = self.expect_num(&v, arg.line, arg.col, "atlas margin")!;
					default:
						self.set_error(arg.line, arg.col, "atlas() accepts at most 3 arguments (parts=[], angle=45.0, margin=0.01)");
						return EVAL_ERROR~;
				}
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "angle": case "angle_deg":
					angle = self.expect_num(&v, arg.line, arg.col, "atlas angle")!;
				case "margin": case "gutter": case "padding":
					margin = self.expect_num(&v, arg.line, arg.col, "atlas margin")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'atlas'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	List {PolyMesh*} meshes;
	meshes.tinit();
	List {String} mod_names;
	mod_names.tinit();

	if (explicit_names.len() > 0)
	{
		HashMap {String, bool} seen;
		seen.tinit();
		foreach (pname : explicit_names)
		{
			ScenePart*? sp = self.ev.scene.find_part(pname);
			if (catch sp)
			{
				self.set_errorf(e.line, e.col, "atlas(): part '%s' not found in scene", pname);
				return EVAL_ERROR~;
			}
			if (!seen.has_key(sp.name))
			{
				seen[sp.name] = true;
				meshes.push(&sp.mesh);
				mod_names.push(sp.name);
			}
		}
	}
	else
	{
		foreach (&sp : self.ev.scene.parts)
		{
			if (sp.hidden || sp.mesh.verts.len() == 0 || sp.mesh.faces.len() == 0) continue;
			meshes.push(&sp.mesh);
			mod_names.push(sp.name);
		}
	}

	if (catch err = mesh::op_atlas_pack(meshes.array_view(), angle, margin))
	{
		if (err == mesh::INVALID_UV_ARGS)
		{
			self.set_error(e.line, e.col, "atlas() requires angle in (0, 180] and margin in [0, 0.2]");
		}
		else
		{
			self.set_error(e.line, e.col, "atlas() failed to pack shared UV atlas");
		}
		return EVAL_ERROR~;
	}

	foreach (mname : mod_names) result_add_modified_part(self.res, mname);
	return val_none();
}

// --- Manifold CSG Boolean & Coplanar Simplification Operators ---

fn Value? EvalCtx.csg_err(&self, sz line, sz col, String op_name, fault err)
{
	switch (err)
	{
		case mesh::CSG_NON_MANIFOLD_INPUT:
			self.set_errorf(line, col, "%s(): boolean requires watertight manifold meshes", op_name);
		case mesh::CSG_FAILED:
			self.set_errorf(line, col, "%s(): boolean operation failed to produce a watertight manifold", op_name);
		case mesh::CSG_INVALID_INPUT:
			self.set_errorf(line, col, "%s(): boolean received empty or invalid mesh input", op_name);
		default:
			self.set_errorf(line, col, "%s(): boolean operation failed", op_name);
	}
	return EVAL_ERROR~;
}

fn void? EvalCtx.parse_bool_at_value(
	&self,
	Value* v,
	sz line,
	sz col,
	String op_name,
	bool* has_single,
	Vec3d* single_out,
	bool* has_batch,
	List {Vec3d}* offsets_out)
{
	if (v.kind != TUPLE && v.kind != LIST)
	{
		self.set_errorf(line, col, "%s() 'at' must be a 3-tuple (x, y, z) or a list of 3-tuples", op_name);
		return EVAL_ERROR~;
	}

	sz n = v.elems.len();
	if (n == 0)
	{
		if (v.kind == LIST)
		{
			offsets_out.clear();
			*has_batch = true;
			return;
		}
		self.set_errorf(line, col, "%s() 'at' must be a 3-tuple (x, y, z) or a list of 3-tuples", op_name);
		return EVAL_ERROR~;
	}

	// Distinguish a single 3-vector `(x, y, z)` / `[x, y, z]` from a list of 3-tuples `[(x, y, z), ...]`.
	ValueKind first_kind = v.elems.get_ref(0).kind;
	if (n == 3 && first_kind == NUMBER)
	{
		*single_out = self.expect_vec3(v, line, col, "boolean 'at' offset")!;
		*has_single = true;
		return;
	}

	if (v.kind == LIST || first_kind == TUPLE || first_kind == LIST)
	{
		self.expect_vec3_list(v, line, col, "boolean 'at' offsets", offsets_out)!;
		*has_batch = true;
		return;
	}

	self.set_errorf(line, col, "%s() 'at' must be a 3-tuple (x, y, z) or a list of 3-tuples", op_name);
	return EVAL_ERROR~;
}

fn Value? EvalCtx.eval_op_boolean(&self, Program* prog, Expr e, Value* target, CallArg[] args, BoolOp op) => @pool()
{
	String op_name = e.call.callee;
	Value other_val;
	defer other_val.free();
	bool has_other = false;

	bool has_single_at = false;
	Vec3d single_at = { 0, 0, 0 };
	bool has_batch_at = false;
	List {Vec3d} offsets;
	offsets.tinit();

	bool merge_coplanar = true;
	double coplanar_tol = 0.5;
	bool custom_tol = false;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();

		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0:
					if (has_other)
					{
						self.set_errorf(arg.line, arg.col, "Multiple values for '%s' mesh operand", op_name);
						return EVAL_ERROR~;
					}
					other_val = v;
					v = {};
					has_other = true;
				case 1:
					if (v.kind == BOOL)
					{
						merge_coplanar = v.flag;
					}
					else
					{
						if (has_single_at || has_batch_at)
						{
							self.set_errorf(arg.line, arg.col, "Multiple values for '%s' 'at' offset", op_name);
							return EVAL_ERROR~;
						}
						self.parse_bool_at_value(&v, arg.line, arg.col, op_name, &has_single_at, &single_at, &has_batch_at, &offsets)!;
					}
				case 2:
					merge_coplanar = self.expect_bool(&v, arg.line, arg.col, "merge_coplanar")!;
				default:
					self.set_errorf(arg.line, arg.col, "%s() accepts at most 3 positional arguments (other, at=..., merge_coplanar=true)", op_name);
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "other": case "cutter": case "tool": case "b": case "mesh":
					if (has_other)
					{
						self.set_errorf(arg.line, arg.col, "Multiple values for '%s' mesh operand", op_name);
						return EVAL_ERROR~;
					}
					other_val = v;
					v = {};
					has_other = true;
				case "at": case "offset": case "offsets": case "pos":
					if (has_single_at || has_batch_at)
					{
						self.set_errorf(arg.line, arg.col, "Multiple values for '%s' 'at' offset", op_name);
						return EVAL_ERROR~;
					}
					self.parse_bool_at_value(&v, arg.line, arg.col, op_name, &has_single_at, &single_at, &has_batch_at, &offsets)!;
				case "merge_coplanar": case "simplify":
					merge_coplanar = self.expect_bool(&v, arg.line, arg.col, "merge_coplanar")!;
				case "tol": case "coplanar_tol": case "tol_deg":
					coplanar_tol = self.expect_num(&v, arg.line, arg.col, "coplanar tolerance")!;
					custom_tol = true;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, op_name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_other)
	{
		self.set_errorf(e.line, e.col, "%s() requires a mesh operand or part name", op_name);
		return EVAL_ERROR~;
	}
	if (!math::is_finite(coplanar_tol) || coplanar_tol < 0.0 || coplanar_tol > 180.0)
	{
		self.set_errorf(e.line, e.col, "%s() coplanar tolerance must be in [0, 180] degrees", op_name);
		return EVAL_ERROR~;
	}

	PolyMesh* other_mesh = null;
	if (other_val.kind == MESH)
	{
		other_mesh = other_val.mesh;
	}
	else if (other_val.kind == STRING)
	{
		ScenePart*? part = self.ev.scene.find_part(other_val.str);
		if (catch part)
		{
			self.set_errorf(e.line, e.col, "%s(): part '%s' not found in scene", op_name, other_val.str);
			return EVAL_ERROR~;
		}
		other_mesh = &part.mesh;
	}
	else
	{
		self.set_errorf(e.line, e.col, "%s() operand must be a mesh or a part name string", op_name);
		return EVAL_ERROR~;
	}

	BoolOptions opts = {
		.merge_coplanar = merge_coplanar,
		.coplanar_tol_deg = coplanar_tol,
		.require_watertight_input = true,
	};

	if (has_batch_at)
	{
		if (offsets.len() == 0)
		{
			Value out = *target;
			*target = {};
			return out;
		}
		if (target.mesh.has_animations() || other_mesh.has_animations())
		{
			self.warn_dropped_mesh_anims();
		}
		if (op != INTERSECT && merge_coplanar && !custom_tol)
		{
			PolyMesh? out = mesh::op_bool_batch(target.mesh, other_mesh, offsets.array_view(), op, self.ev.allocator);
			if (catch err = out) return self.csg_err(e.line, e.col, op_name, err);
			clear_mesh_anims(&out);
			return val_mesh_from(out, target, self.ev.allocator);
		}
		// Sequential evaluation for `INTERSECT` (where batch-merging cutters would union them) or custom options.
		PolyMesh cur = target.mesh.clone(self.ev.allocator);
		defer catch cur.free();
		bool other_empty = other_mesh.is_empty();
		foreach (i, off : offsets)
		{
			if (cur.faces.len() == 0 && (op != UNION || other_empty)) break;
			PolyMesh shifted = other_mesh.clone(self.ev.allocator);
			defer shifted.free();
			mesh::op_move(&shifted, off.x, off.y, off.z);
			PolyMesh? next = mesh::op_boolean(&cur, &shifted, op, opts, self.ev.allocator);
			if (catch err = next) return self.csg_err(e.line, e.col, op_name, err);
			cur.free();
			cur = next;
		}
		if (cur.is_empty())
		{
			cur.uvs.clear();
			cur.uvs_auto = false;
		}
		clear_mesh_anims(&cur);
		return val_mesh_from(cur, target, self.ev.allocator);
	}

	if (target.mesh.has_animations() || other_mesh.has_animations())
	{
		self.warn_dropped_mesh_anims();
	}

	if (has_single_at)
	{
		PolyMesh shifted = other_mesh.clone(self.ev.allocator);
		defer shifted.free();
		mesh::op_move(&shifted, single_at.x, single_at.y, single_at.z);
		PolyMesh? out = mesh::op_boolean(target.mesh, &shifted, op, opts, self.ev.allocator);
		if (catch err = out) return self.csg_err(e.line, e.col, op_name, err);
		clear_mesh_anims(&out);
		return val_mesh_from(out, target, self.ev.allocator);
	}

	PolyMesh? out = mesh::op_boolean(target.mesh, other_mesh, op, opts, self.ev.allocator);
	if (catch err = out) return self.csg_err(e.line, e.col, op_name, err);
	clear_mesh_anims(&out);
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_op_simplify_coplanar(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	String op_name = e.call.callee;
	double tol = 0.5;
	if (args.len > 1)
	{
		self.set_errorf(e.line, e.col, "%s() accepts at most 1 argument (tol=0.5)", op_name);
		return EVAL_ERROR~;
	}
	if (args.len == 1)
	{
		if (args[0].name.len > 0 && args[0].name != "tol" && args[0].name != "tol_deg" && args[0].name != "angle")
		{
			self.set_errorf(args[0].line, args[0].col, "Unknown keyword argument '%s' for '%s'", args[0].name, op_name);
			return EVAL_ERROR~;
		}
		Value v = self.eval_expr(prog, args[0].value)!;
		defer v.free();
		tol = self.expect_num(&v, args[0].line, args[0].col, "simplify_coplanar tol")!;
	}
	if (!math::is_finite(tol) || tol < 0.0 || tol > 180.0)
	{
		self.set_errorf(e.line, e.col, "%s() tolerance must be in [0, 180] degrees", op_name);
		return EVAL_ERROR~;
	}
	PolyMesh out = mesh::op_merge_coplanar(target.mesh, tol, self.ev.allocator);
	return val_mesh_from(out, target, self.ev.allocator);
}

// --- Trim sheets, uv_transform, and albedo-ready vertex color operators ---

fn void trim_rec_push(Value* rec, String key, Value val, Allocator allocator) @local
{
	rec.fields.push({ .key = dup_owned_str(key, allocator), .val = val });
}

fn Value* trim_rec_find(Value* rec, String key) @local
{
	if (rec.kind != RECORD || rec.fields == null) return null;
	foreach (&f : *rec.fields)
	{
		if (f.key == key) return &f.val;
	}
	return null;
}

fn mesh::TrimRegionKind? parse_trim_strip_axis_string(String s) @local => @pool()
{
	switch (s.to_lower_tcopy())
	{
		case "u":
		case "strip_u":
		case "strip-u": return mesh::TrimRegionKind.STRIP_U;
		case "v":
		case "strip_v":
		case "strip-v": return mesh::TrimRegionKind.STRIP_V;
		default:        return EVAL_ERROR~;
	}
}

fn mesh::TrimRegionKind? EvalCtx.parse_strip_axis_arg(&self, Program* prog, ExprId eid, sz line, sz col, String ctx_name)
{
	Expr arg = *prog.expr(eid);
	if (arg.kind == IDENT && !self.has_bound_ident(arg.name))
	{
		if (try k = parse_trim_strip_axis_string(arg.name)) return k;
	}
	Value v = self.eval_expr(prog, eid)!;
	defer v.free();
	if (v.kind == STRING)
	{
		if (try k = parse_trim_strip_axis_string(v.str)) return k;
	}
	self.set_errorf(line, col, "%s() axis must be 'u' or 'v'", ctx_name);
	return EVAL_ERROR~;
}

fn mesh::TrimRegionKind? EvalCtx.parse_trim_region_kind_arg(&self, Program* prog, ExprId eid, sz line, sz col, String ctx_name)
{
	Expr arg = *prog.expr(eid);
	if (arg.kind == IDENT && !self.has_bound_ident(arg.name))
	{
		if (try k = mesh::parse_trim_region_kind(arg.name)) return k;
	}
	Value v = self.eval_expr(prog, eid)!;
	defer v.free();
	if (v.kind == STRING)
	{
		if (try k = mesh::parse_trim_region_kind(v.str)) return k;
	}
	self.set_errorf(line, col, "%s() mode must be 'rect', 'strip_u', or 'strip_v'", ctx_name);
	return EVAL_ERROR~;
}

fn mesh::TrimProj? EvalCtx.parse_trim_proj_arg(&self, Program* prog, ExprId eid, sz line, sz col)
{
	Expr arg = *prog.expr(eid);
	if (arg.kind == IDENT && !self.has_bound_ident(arg.name))
	{
		if (try p = mesh::parse_trim_proj(arg.name)) return p;
	}
	Value v = self.eval_expr(prog, eid)!;
	defer v.free();
	if (v.kind == STRING)
	{
		if (try p = mesh::parse_trim_proj(v.str)) return p;
		self.set_errorf(line, col, "Unknown trim proj '%s' (expected auto, face, box, planar, cylindrical, column, or existing)", v.str);
		return EVAL_ERROR~;
	}
	self.set_error(line, col, "trim() proj must be auto, face, box, planar, cylindrical, column, or existing");
	return EVAL_ERROR~;
}

fn mesh::TrimFit? EvalCtx.parse_trim_fit_arg(&self, Program* prog, ExprId eid, sz line, sz col)
{
	Expr arg = *prog.expr(eid);
	if (arg.kind == IDENT && !self.has_bound_ident(arg.name))
	{
		if (try f = mesh::parse_trim_fit(arg.name)) return f;
	}
	Value v = self.eval_expr(prog, eid)!;
	defer v.free();
	if (v.kind == STRING)
	{
		if (try f = mesh::parse_trim_fit(v.str)) return f;
		self.set_errorf(line, col, "Unknown trim fit '%s' (expected auto, stretch, contain, cover, meter, or square)", v.str);
		return EVAL_ERROR~;
	}
	self.set_error(line, col, "trim() fit must be auto, stretch, contain, cover, meter, or square");
	return EVAL_ERROR~;
}

fn mesh::TintBlend? EvalCtx.parse_tint_blend_arg(&self, Program* prog, ExprId eid, sz line, sz col, String ctx_name)
{
	Expr arg = *prog.expr(eid);
	if (arg.kind == IDENT && !self.has_bound_ident(arg.name))
	{
		if (try b = mesh::parse_tint_blend(arg.name)) return b;
	}
	Value v = self.eval_expr(prog, eid)!;
	defer v.free();
	if (v.kind == STRING)
	{
		if (try b = mesh::parse_tint_blend(v.str)) return b;
		self.set_errorf(line, col, "Unknown %s blend '%s' (expected mul, replace, add, or mix)", ctx_name, v.str);
		return EVAL_ERROR~;
	}
	self.set_errorf(line, col, "%s() blend must be mul, replace, add, or mix", ctx_name);
	return EVAL_ERROR~;
}

fn mesh::VColorGroupBy? EvalCtx.parse_vcolor_group_by_arg(&self, Program* prog, ExprId eid, sz line, sz col)
{
	Expr arg = *prog.expr(eid);
	if (arg.kind == IDENT && !self.has_bound_ident(arg.name))
	{
		if (try g = mesh::parse_vcolor_group_by(arg.name)) return g;
	}
	Value v = self.eval_expr(prog, eid)!;
	defer v.free();
	if (v.kind == STRING)
	{
		if (try g = mesh::parse_vcolor_group_by(v.str)) return g;
		self.set_errorf(line, col, "Unknown vcolor_jitter by '%s' (expected island, face, or part)", v.str);
		return EVAL_ERROR~;
	}
	self.set_error(line, col, "vcolor_jitter() by must be island, face, or part");
	return EVAL_ERROR~;
}

fn Vec2d? EvalCtx.expect_trim_pad(&self, Value* v, sz line, sz col, String what)
{
	if (v.kind == NUMBER)
	{
		double p = self.expect_num(v, line, col, what)!;
		return { p, p };
	}
	return self.expect_vec2(v, line, col, what);
}

fn Value? EvalCtx.eval_trim_region_desc(
	&self,
	Program* prog,
	Expr e,
	CallArg[] args,
	mesh::TrimRegionKind base_kind)
{
	bool is_rect = base_kind == mesh::TrimRegionKind.RECT;
	String op_name = is_rect ? "rect" : "strip";

	double[4] pos_vals = { 0, 0, 0, 0 };
	sz pos_count = 0;
	bool has_u = false;
	bool has_v = false;
	Vec2d u_span = { 0.0, 1.0 };
	Vec2d v_span = { 0.0, 1.0 };
	bool has_axis = false;
	mesh::TrimRegionKind kind = base_kind;
	Vec2d pad = { -1.0, -1.0 };
	String pad_unit = "auto";
	bool has_pad_kw = false;
	double meters = 0.0;
	bool px = false;
	bool px_explicit = false;

	foreach (arg : args)
	{
		if (!is_rect && ((arg.name.len == 0 && pos_count == 2) || arg.name == "axis"))
		{
			kind = self.parse_strip_axis_arg(prog, arg.value, arg.line, arg.col, op_name)!;
			has_axis = true;
			if (arg.name.len == 0) pos_count++;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			sz max_pos = is_rect ? 4 : 2;
			if (pos_count >= max_pos)
			{
				self.set_errorf(arg.line, arg.col, "Too many positional arguments for '%s'", op_name);
				return EVAL_ERROR~;
			}
			pos_vals[pos_count++] = self.expect_num(&v, arg.line, arg.col, op_name)!;
			continue;
		}
		switch (arg.name)
		{
			case "u":
				u_span = self.expect_vec2(&v, arg.line, arg.col, is_rect ? "rect u" : "strip u")!;
				has_u = true;
			case "v":
				v_span = self.expect_vec2(&v, arg.line, arg.col, is_rect ? "rect v" : "strip v")!;
				has_v = true;
			case "pad":
			case "pad_px":
			case "pad_uv":
				if (has_pad_kw)
				{
					self.set_errorf(arg.line, arg.col, "%s() accepts only one of pad, pad_px, or pad_uv", op_name);
					return EVAL_ERROR~;
				}
				pad = self.expect_trim_pad(&v, arg.line, arg.col, is_rect ? "rect pad" : "strip pad")!;
				if (arg.name == "pad_px")
				{
					if (pad.x < 0.0 || pad.y < 0.0)
					{
						self.set_errorf(arg.line, arg.col, "%s() pad_px must be >= 0", op_name);
						return EVAL_ERROR~;
					}
					pad_unit = "px";
				}
				else if (arg.name == "pad_uv")
				{
					if (pad.x < 0.0 || pad.y < 0.0)
					{
						self.set_errorf(arg.line, arg.col, "%s() pad_uv must be >= 0", op_name);
						return EVAL_ERROR~;
					}
					pad_unit = "uv";
				}
				else
				{
					pad_unit = "auto";
				}
				has_pad_kw = true;
			case "meters":
				meters = self.expect_num(&v, arg.line, arg.col, is_rect ? "rect meters" : "strip meters")!;
			case "px":
				px = self.expect_bool(&v, arg.line, arg.col, is_rect ? "rect px" : "strip px")!;
				px_explicit = true;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, op_name);
				return EVAL_ERROR~;
		}
	}

	if (meters < 0.0)
	{
		self.set_errorf(e.line, e.col, "%s() meters must be >= 0", op_name);
		return EVAL_ERROR~;
	}

	double u0 = 0.0;
	double v0 = 0.0;
	double u1 = 1.0;
	double v1 = 1.0;
	bool full_span = false;

	if (is_rect)
	{
		if (pos_count > 0 && (has_u || has_v))
		{
			self.set_error(e.line, e.col, "rect() cannot mix positional coordinates with u= or v=");
			return EVAL_ERROR~;
		}
		if (has_u || has_v)
		{
			if (!has_u || !has_v)
			{
				self.set_error(e.line, e.col, "rect() requires both u=(u0, u1) and v=(v0, v1)");
				return EVAL_ERROR~;
			}
			u0 = u_span.x;
			u1 = u_span.y;
			v0 = v_span.x;
			v1 = v_span.y;
		}
		else if (pos_count == 4)
		{
			u0 = pos_vals[0];
			v0 = pos_vals[1];
			u1 = pos_vals[2];
			v1 = pos_vals[3];
		}
		else
		{
			self.set_error(e.line, e.col, "rect() requires (u0, v0, u1, v1) or u=(u0, u1), v=(v0, v1)");
			return EVAL_ERROR~;
		}
		if (u0 >= u1 || v0 >= v1)
		{
			self.set_error(e.line, e.col, "rect() requires u0 < u1 and v0 < v1");
			return EVAL_ERROR~;
		}
	}
	else
	{
		sz coord_pos = pos_count >= 2 ? 2 : pos_count;
		if (coord_pos > 0 && (has_u || has_v))
		{
			self.set_error(e.line, e.col, "strip() cannot mix positional coordinates with u= or v=");
			return EVAL_ERROR~;
		}
		if (has_u && has_v)
		{
			u0 = u_span.x;
			u1 = u_span.y;
			v0 = v_span.x;
			v1 = v_span.y;
			full_span = false;
			if (u0 >= u1 || v0 >= v1)
			{
				self.set_error(e.line, e.col, "strip() requires u0 < u1 and v0 < v1");
				return EVAL_ERROR~;
			}
		}
		else if (has_u)
		{
			if (!has_axis) kind = mesh::TrimRegionKind.STRIP_V;
			u0 = u_span.x;
			u1 = u_span.y;
			v0 = 0.0;
			v1 = 1.0;
			full_span = true;
			if (u0 >= u1)
			{
				self.set_error(e.line, e.col, "strip() requires u0 < u1");
				return EVAL_ERROR~;
			}
		}
		else if (has_v)
		{
			if (!has_axis) kind = mesh::TrimRegionKind.STRIP_U;
			u0 = 0.0;
			u1 = 1.0;
			v0 = v_span.x;
			v1 = v_span.y;
			full_span = true;
			if (v0 >= v1)
			{
				self.set_error(e.line, e.col, "strip() requires v0 < v1");
				return EVAL_ERROR~;
			}
		}
		else if (coord_pos == 2)
		{
			if (pos_vals[0] >= pos_vals[1])
			{
				self.set_error(e.line, e.col, "strip() requires start < end");
				return EVAL_ERROR~;
			}
			full_span = true;
			if (kind == mesh::TrimRegionKind.STRIP_V)
			{
				u0 = pos_vals[0];
				u1 = pos_vals[1];
				v0 = 0.0;
				v1 = 1.0;
			}
			else
			{
				u0 = 0.0;
				u1 = 1.0;
				v0 = pos_vals[0];
				v1 = pos_vals[1];
			}
		}
		else
		{
			self.set_error(e.line, e.col, "strip() requires (v0, v1) or u=(...)/v=(...)");
			return EVAL_ERROR~;
		}
	}

	String kind_str;
	switch (kind)
	{
		case STRIP_U: kind_str = "strip_u";
		case STRIP_V: kind_str = "strip_v";
		case RECT:    kind_str = "rect";
	}

	Allocator alloc = self.ev.allocator;
	Value rec = val_record(alloc, 12);
	trim_rec_push(&rec, "_trim_kind", val_str(kind_str, alloc), alloc);
	trim_rec_push(&rec, "u0", val_num(u0), alloc);
	trim_rec_push(&rec, "v0", val_num(v0), alloc);
	trim_rec_push(&rec, "u1", val_num(u1), alloc);
	trim_rec_push(&rec, "v1", val_num(v1), alloc);
	trim_rec_push(&rec, "pad_u", val_num(pad.x), alloc);
	trim_rec_push(&rec, "pad_v", val_num(pad.y), alloc);
	trim_rec_push(&rec, "_pad_unit", val_str(pad_unit, alloc), alloc);
	trim_rec_push(&rec, "meters", val_num(meters), alloc);
	trim_rec_push(&rec, "px", val_bool(px), alloc);
	trim_rec_push(&rec, "_px_explicit", val_bool(px_explicit), alloc);
	trim_rec_push(&rec, "full_span", val_bool(full_span), alloc);
	return rec;
}

fn Value? EvalCtx.eval_trim_cell_desc(&self, Program* prog, Expr e, CallArg[] args)
{
	bool has_col = false;
	bool has_row = false;
	int col_idx = 0;
	int row_idx = 0;
	int w = 1;
	int h = 1;
	mesh::TrimRegionKind mode = mesh::TrimRegionKind.RECT;
	Vec2d pad = { -1.0, -1.0 };
	String pad_unit = "auto";
	bool has_pad_kw = false;
	double meters = 0.0;
	String[*] pos_names = { "col", "row", "w", "h" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "cell")!;
		if (key == "mode")
		{
			mode = self.parse_trim_region_kind_arg(prog, arg.value, arg.line, arg.col, "cell")!;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "col":
				col_idx = self.expect_int(&v, arg.line, arg.col, "cell col")!;
				has_col = true;
			case "row":
				row_idx = self.expect_int(&v, arg.line, arg.col, "cell row")!;
				has_row = true;
			case "w":
				w = self.expect_int(&v, arg.line, arg.col, "cell w")!;
			case "h":
				h = self.expect_int(&v, arg.line, arg.col, "cell h")!;
			case "pad":
			case "pad_px":
			case "pad_uv":
				if (has_pad_kw)
				{
					self.set_error(arg.line, arg.col, "cell() accepts only one of pad, pad_px, or pad_uv");
					return EVAL_ERROR~;
				}
				pad = self.expect_trim_pad(&v, arg.line, arg.col, "cell pad")!;
				if (key == "pad_px")
				{
					if (pad.x < 0.0 || pad.y < 0.0)
					{
						self.set_error(arg.line, arg.col, "cell() pad_px must be >= 0");
						return EVAL_ERROR~;
					}
					pad_unit = "px";
				}
				else if (key == "pad_uv")
				{
					if (pad.x < 0.0 || pad.y < 0.0)
					{
						self.set_error(arg.line, arg.col, "cell() pad_uv must be >= 0");
						return EVAL_ERROR~;
					}
					pad_unit = "uv";
				}
				else
				{
					pad_unit = "auto";
				}
				has_pad_kw = true;
			case "meters":
				meters = self.expect_num(&v, arg.line, arg.col, "cell meters")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'cell'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (!has_col || !has_row)
	{
		self.set_error(e.line, e.col, "cell() requires col and row integer indices");
		return EVAL_ERROR~;
	}
	if (col_idx < 0 || row_idx < 0 || w <= 0 || h <= 0)
	{
		self.set_error(e.line, e.col, "cell() requires col >= 0, row >= 0, w > 0, and h > 0");
		return EVAL_ERROR~;
	}
	if (meters < 0.0)
	{
		self.set_error(e.line, e.col, "cell() meters must be >= 0");
		return EVAL_ERROR~;
	}

	String mode_str;
	switch (mode)
	{
		case STRIP_U: mode_str = "strip_u";
		case STRIP_V: mode_str = "strip_v";
		case RECT:    mode_str = "rect";
	}

	Allocator alloc = self.ev.allocator;
	Value rec = val_record(alloc, 10);
	trim_rec_push(&rec, "_trim_kind", val_str("cell", alloc), alloc);
	trim_rec_push(&rec, "col", val_num((double)col_idx), alloc);
	trim_rec_push(&rec, "row", val_num((double)row_idx), alloc);
	trim_rec_push(&rec, "w", val_num((double)w), alloc);
	trim_rec_push(&rec, "h", val_num((double)h), alloc);
	trim_rec_push(&rec, "mode", val_str(mode_str, alloc), alloc);
	trim_rec_push(&rec, "pad_u", val_num(pad.x), alloc);
	trim_rec_push(&rec, "pad_v", val_num(pad.y), alloc);
	trim_rec_push(&rec, "_pad_unit", val_str(pad_unit, alloc), alloc);
	trim_rec_push(&rec, "meters", val_num(meters), alloc);
	return rec;
}

fn bool? EvalCtx.decode_trim_region_entry(
	&self,
	String region_name,
	Value* entry,
	mesh::TrimSheet* sheet,
	bool units_is_px,
	sz line,
	sz col,
	mesh::TrimRegion* out_region)
{
	if (region_name.len == 0)
	{
		self.set_error(line, col, "trim_sheet() region name cannot be empty");
		return EVAL_ERROR~;
	}

	mesh::TrimRegion r = {
		.name = region_name,
		.kind = mesh::TrimRegionKind.RECT,
		.pad_u = -1.0,
		.pad_v = -1.0,
		.meters = 0.0,
	};

	if ((entry.kind == TUPLE || entry.kind == LIST) && entry.elems != null && entry.elems.len() == 4)
	{
		double u0 = self.expect_num(entry.elems.get_ref(0), line, col, "trim_sheet region u0")!;
		double v0 = self.expect_num(entry.elems.get_ref(1), line, col, "trim_sheet region v0")!;
		double u1 = self.expect_num(entry.elems.get_ref(2), line, col, "trim_sheet region u1")!;
		double v1 = self.expect_num(entry.elems.get_ref(3), line, col, "trim_sheet region v1")!;
		if (units_is_px)
		{
			if (sheet.tex_w <= 0.0 || sheet.tex_h <= 0.0)
			{
				self.set_errorf(line, col, "trim_sheet() region '%s' uses pixel units and requires size=(w, h)", region_name);
				return EVAL_ERROR~;
			}
			u0 /= sheet.tex_w;
			u1 /= sheet.tex_w;
			v0 /= sheet.tex_h;
			v1 /= sheet.tex_h;
		}
		r.u0 = u0;
		r.v0 = v0;
		r.u1 = u1;
		r.v1 = v1;
	}
	else if (entry.kind == RECORD)
	{
		Value* kind_val = trim_rec_find(entry, "_trim_kind");
		if (kind_val == null || kind_val.kind != STRING)
		{
			self.set_errorf(line, col, "trim_sheet() region '%s' must be strip(...), rect(...), cell(...), or (u0, v0, u1, v1)", region_name);
			return EVAL_ERROR~;
		}
		Value* pad_u_v = trim_rec_find(entry, "pad_u");
		Value* pad_v_v = trim_rec_find(entry, "pad_v");
		Value* pad_unit_v = trim_rec_find(entry, "_pad_unit");
		Value* meters_v = trim_rec_find(entry, "meters");
		if (pad_u_v != null) r.pad_u = self.expect_num(pad_u_v, line, col, "trim region pad_u")!;
		if (pad_v_v != null) r.pad_v = self.expect_num(pad_v_v, line, col, "trim region pad_v")!;
		String pad_unit = (pad_unit_v != null && pad_unit_v.kind == STRING) ? pad_unit_v.str : "auto";
		if (meters_v != null) r.meters = self.expect_num(meters_v, line, col, "trim region meters")!;

		if (kind_val.str == "cell")
		{
			if (sheet.grid_cols <= 0 || sheet.grid_rows <= 0)
			{
				self.set_errorf(line, col, "trim_sheet() cell region '%s' requires grid=(cols, rows)", region_name);
				return EVAL_ERROR~;
			}
			Value* col_v = trim_rec_find(entry, "col");
			Value* row_v = trim_rec_find(entry, "row");
			Value* w_v = trim_rec_find(entry, "w");
			Value* h_v = trim_rec_find(entry, "h");
			Value* mode_v = trim_rec_find(entry, "mode");
			if (col_v == null || row_v == null || w_v == null || h_v == null || mode_v == null || mode_v.kind != STRING)
			{
				self.set_errorf(line, col, "trim_sheet() invalid cell descriptor for region '%s'", region_name);
				return EVAL_ERROR~;
			}
			int c = self.expect_int(col_v, line, col, "cell col")!;
			int row = self.expect_int(row_v, line, col, "cell row")!;
			int w = self.expect_int(w_v, line, col, "cell w")!;
			int h = self.expect_int(h_v, line, col, "cell h")!;
			if (c < 0 || row < 0 || w <= 0 || h <= 0
				|| c + w > sheet.grid_cols || row + h > sheet.grid_rows)
			{
				self.set_errorf(
					line, col,
					"trim_sheet() cell region '%s' (%d,%d,%dx%d) exceeds grid (%dx%d)",
					region_name, c, row, w, h, sheet.grid_cols, sheet.grid_rows
				);
				return EVAL_ERROR~;
			}
			mesh::TrimRegionKind? parsed_mode = mesh::parse_trim_region_kind(mode_v.str);
			if (catch parsed_mode)
			{
				self.set_errorf(line, col, "trim_sheet() invalid cell mode '%s' for region '%s'", mode_v.str, region_name);
				return EVAL_ERROR~;
			}
			r.kind = parsed_mode;
			r.u0 = (double)c / (double)sheet.grid_cols;
			r.u1 = (double)(c + w) / (double)sheet.grid_cols;
			r.v0 = (double)row / (double)sheet.grid_rows;
			r.v1 = (double)(row + h) / (double)sheet.grid_rows;
			bool pad_in_px = (pad_unit == "px") || (pad_unit == "auto" && units_is_px);
			if (pad_in_px && (r.pad_u >= 0.0 || r.pad_v >= 0.0))
			{
				if (sheet.tex_w <= 0.0 || sheet.tex_h <= 0.0)
				{
					self.set_errorf(line, col, "trim_sheet() cell region '%s' pad_px requires size=(w, h)", region_name);
					return EVAL_ERROR~;
				}
				if (r.pad_u >= 0.0) r.pad_u /= sheet.tex_w;
				if (r.pad_v >= 0.0) r.pad_v /= sheet.tex_h;
			}
		}
		else
		{
			mesh::TrimRegionKind? parsed_kind = mesh::parse_trim_region_kind(kind_val.str);
			if (catch parsed_kind)
			{
				self.set_errorf(line, col, "trim_sheet() unknown region kind '%s' for '%s'", kind_val.str, region_name);
				return EVAL_ERROR~;
			}
			r.kind = parsed_kind;
			Value* u0_v = trim_rec_find(entry, "u0");
			Value* v0_v = trim_rec_find(entry, "v0");
			Value* u1_v = trim_rec_find(entry, "u1");
			Value* v1_v = trim_rec_find(entry, "v1");
			if (u0_v == null || v0_v == null || u1_v == null || v1_v == null)
			{
				self.set_errorf(line, col, "trim_sheet() invalid region descriptor for '%s'", region_name);
				return EVAL_ERROR~;
			}
			double u0 = self.expect_num(u0_v, line, col, "trim region u0")!;
			double v0 = self.expect_num(v0_v, line, col, "trim region v0")!;
			double u1 = self.expect_num(u1_v, line, col, "trim region u1")!;
			double v1 = self.expect_num(v1_v, line, col, "trim region v1")!;

			Value* px_v = trim_rec_find(entry, "px");
			Value* px_exp_v = trim_rec_find(entry, "_px_explicit");
			Value* full_v = trim_rec_find(entry, "full_span");
			bool px_explicit = px_exp_v != null && px_exp_v.kind == BOOL && px_exp_v.flag;
			bool px_flag = px_v != null && px_v.kind == BOOL && px_v.flag;
			bool full_span = full_v != null && full_v.kind == BOOL && full_v.flag;
			bool use_px = px_explicit ? px_flag : units_is_px;

			if (use_px)
			{
				if (sheet.tex_w <= 0.0 || sheet.tex_h <= 0.0)
				{
					self.set_errorf(line, col, "trim_sheet() region '%s' uses pixel units and requires size=(w, h)", region_name);
					return EVAL_ERROR~;
				}
				if (full_span && r.kind == mesh::TrimRegionKind.STRIP_U)
				{
					u0 = 0.0;
					u1 = 1.0;
					v0 /= sheet.tex_h;
					v1 /= sheet.tex_h;
				}
				else if (full_span && r.kind == mesh::TrimRegionKind.STRIP_V)
				{
					u0 /= sheet.tex_w;
					u1 /= sheet.tex_w;
					v0 = 0.0;
					v1 = 1.0;
				}
				else
				{
					u0 /= sheet.tex_w;
					u1 /= sheet.tex_w;
					v0 /= sheet.tex_h;
					v1 /= sheet.tex_h;
				}
			}
			bool pad_in_px = (pad_unit == "px") || (pad_unit == "auto" && use_px);
			if (pad_in_px && (r.pad_u >= 0.0 || r.pad_v >= 0.0))
			{
				if (sheet.tex_w <= 0.0 || sheet.tex_h <= 0.0)
				{
					self.set_errorf(line, col, "trim_sheet() region '%s' pad_px requires size=(w, h)", region_name);
					return EVAL_ERROR~;
				}
				if (r.pad_u >= 0.0) r.pad_u /= sheet.tex_w;
				if (r.pad_v >= 0.0) r.pad_v /= sheet.tex_h;
			}
			r.u0 = u0;
			r.v0 = v0;
			r.u1 = u1;
			r.v1 = v1;
		}
	}
	else
	{
		self.set_errorf(line, col, "trim_sheet() region '%s' must be strip(...), rect(...), cell(...), or (u0, v0, u1, v1)", region_name);
		return EVAL_ERROR~;
	}

	if (!math::is_finite(r.u0) || !math::is_finite(r.v0) || !math::is_finite(r.u1) || !math::is_finite(r.v1)
		|| r.u0 < 0.0 || r.u1 > 1.0 || r.u0 >= r.u1
		|| r.v0 < 0.0 || r.v1 > 1.0 || r.v0 >= r.v1)
	{
		self.set_errorf(line, col, "trim_sheet() region '%s' bounds must satisfy 0 <= u0 < u1 <= 1 and 0 <= v0 < v1 <= 1", region_name);
		return EVAL_ERROR~;
	}
	if (!math::is_finite(r.pad_u) || !math::is_finite(r.pad_v) || !math::is_finite(r.meters) || r.meters < 0.0)
	{
		self.set_errorf(line, col, "trim_sheet() region '%s' has invalid pad or negative meters", region_name);
		return EVAL_ERROR~;
	}

	*out_region = r;
	return true;
}

fn Value? EvalCtx.eval_trim_sheet(&self, Program* prog, Expr e, CallArg[] args) => @pool()
{
	mesh::TrimSheet sheet;
	sheet.init(self.ev.allocator);
	sheet.meters = 1.0;
	bool moved = false;
	defer if (!moved) sheet.free();

	bool has_mat_arg = false;
	CallArg mat_arg;
	bool has_regions = false;
	Value regions_val;
	defer regions_val.free();
	sz regions_line = e.line;
	sz regions_col = e.col;
	bool units_is_px = false;
	bool has_pad_kw = false;

	String[*] pos_names = { "material", "regions" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "trim_sheet")!;
		if (key == "material" || key == "mat")
		{
			has_mat_arg = true;
			mat_arg = arg;
			continue;
		}
		if (key == "regions")
		{
			regions_val.free();
			regions_val = self.eval_expr(prog, arg.value)!;
			has_regions = true;
			regions_line = arg.line;
			regions_col = arg.col;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "size":
				Vec2d sz2 = self.expect_vec2(&v, arg.line, arg.col, "trim_sheet size")!;
				if ((sz2.x == 0.0 && sz2.y == 0.0) || (sz2.x > 0.0 && sz2.y > 0.0))
				{
					sheet.tex_w = sz2.x;
					sheet.tex_h = sz2.y;
				}
				else
				{
					self.set_error(arg.line, arg.col, "trim_sheet() size must be (0, 0) or positive (w, h)");
					return EVAL_ERROR~;
				}
			case "meters":
				double m = self.expect_num(&v, arg.line, arg.col, "trim_sheet meters")!;
				if (m <= 0.0)
				{
					self.set_error(arg.line, arg.col, "trim_sheet() meters must be > 0");
					return EVAL_ERROR~;
				}
				sheet.meters = m;
			case "pad":
			case "pad_px":
				if (has_pad_kw)
				{
					self.set_error(arg.line, arg.col, "trim_sheet() accepts only one of pad, pad_px, or pad_uv");
					return EVAL_ERROR~;
				}
				double p = self.expect_num(&v, arg.line, arg.col, key == "pad_px" ? "trim_sheet pad_px" : "trim_sheet pad")!;
				if (p < 0.0)
				{
					self.set_errorf(arg.line, arg.col, "trim_sheet() %s must be >= 0", key);
					return EVAL_ERROR~;
				}
				sheet.pad_px = p;
				sheet.has_pad_uv = false;
				has_pad_kw = true;
			case "pad_uv":
				if (has_pad_kw)
				{
					self.set_error(arg.line, arg.col, "trim_sheet() accepts only one of pad, pad_px, or pad_uv");
					return EVAL_ERROR~;
				}
				Vec2d puv = self.expect_trim_pad(&v, arg.line, arg.col, "trim_sheet pad_uv")!;
				if (puv.x < 0.0 || puv.y < 0.0)
				{
					self.set_error(arg.line, arg.col, "trim_sheet() pad_uv must be >= 0");
					return EVAL_ERROR~;
				}
				sheet.pad_u_uv = puv.x;
				sheet.pad_v_uv = puv.y;
				sheet.has_pad_uv = true;
				has_pad_kw = true;
			case "grid":
				if ((v.kind != TUPLE && v.kind != LIST) || v.elems == null || v.elems.len() != 2)
				{
					self.set_error(arg.line, arg.col, "trim_sheet() grid must be a 2-tuple (cols, rows)");
					return EVAL_ERROR~;
				}
				int cols = self.expect_int(v.elems.get_ref(0), arg.line, arg.col, "trim_sheet grid cols")!;
				int rows = self.expect_int(v.elems.get_ref(1), arg.line, arg.col, "trim_sheet grid rows")!;
				if ((cols == 0 && rows == 0) || (cols > 0 && rows > 0))
				{
					sheet.grid_cols = cols;
					sheet.grid_rows = rows;
				}
				else
				{
					self.set_error(arg.line, arg.col, "trim_sheet() grid must be (0, 0) or positive (cols, rows)");
					return EVAL_ERROR~;
				}
			case "units":
				if (v.kind != STRING)
				{
					self.set_error(arg.line, arg.col, "trim_sheet() units must be 'uv' or 'px'");
					return EVAL_ERROR~;
				}
				switch (v.str.to_lower_tcopy())
				{
					case "uv":
						units_is_px = false;
					case "px":
					case "pixel":
					case "pixels":
						units_is_px = true;
					default:
						self.set_errorf(arg.line, arg.col, "Unknown trim_sheet units '%s' (expected 'uv' or 'px')", v.str);
						return EVAL_ERROR~;
				}
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'trim_sheet'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (sheet.pad_px > 0.0 && (sheet.tex_w <= 0.0 || sheet.tex_h <= 0.0))
	{
		self.set_error(e.line, e.col, "trim_sheet() pad > 0 is in pixels and requires size=(w, h)");
		return EVAL_ERROR~;
	}

	if (has_mat_arg)
	{
		bool should_try_inline_tex = false;
		if (prog.expr(mat_arg.value).kind != IDENT)
		{
			tex::TexMacroBinding[] macros = self.collect_tex_macros(tmem);
			tex::TexMaterialBinding[] materials = self.collect_tex_materials(tmem);
			should_try_inline_tex = expr_starts_with_tex_base(prog, mat_arg.value, materials, macros);
		}

		bool compiled_tex = false;
		DString tex_err;
		tex_err.init(self.ev.allocator);
		defer tex_err.free();

		if (should_try_inline_tex)
		{
			MatId tex_mat_id = 0;
			if (self.try_compile_inline_tex_mat(prog, mat_arg.value, mat_arg.line, mat_arg.col, &tex_mat_id, &tex_err)!)
			{
				sheet.set_material(self.ev.scene.material_of(tex_mat_id));
				compiled_tex = true;
			}
		}

		if (!compiled_tex)
		{
			Value? mv_opt = self.eval_expr(prog, mat_arg.value);
			if (catch err = mv_opt)
			{
				if (should_try_inline_tex && tex_err.len() > 0)
				{
					self.ev.err_buf.clear();
					self.ev.err_buf.append_string(tex_err.str_view());
				}
				return err~;
			}
			Value mv = mv_opt;
			defer mv.free();
			switch (mv.kind)
			{
				case NONE:
					break;
				case MATERIAL:
					sheet.set_material(*mv.mat);
				case STRING:
					if (mv.str.len == 0)
					{
						self.set_error(mat_arg.line, mat_arg.col, "trim_sheet() material name cannot be empty");
						return EVAL_ERROR~;
					}
					MatId? found_id = self.ev.scene.find_material(mv.str);
					if (catch found_id)
					{
						self.set_errorf(mat_arg.line, mat_arg.col, "trim_sheet(): unknown material '%s'", mv.str);
						return EVAL_ERROR~;
					}
					sheet.set_material(self.ev.scene.material_of(found_id));
				default:
					self.set_error(mat_arg.line, mat_arg.col, "trim_sheet() material must be a material, material name, Tex-Pipe expression, or none");
					return EVAL_ERROR~;
			}
		}
	}

	if (has_regions)
	{
		if (regions_val.kind != RECORD)
		{
			self.set_error(regions_line, regions_col, "trim_sheet() regions must be a record { name: strip(...)|rect(...)|cell(...) }");
			return EVAL_ERROR~;
		}
		if (regions_val.fields != null)
		{
			foreach (&f : *regions_val.fields)
			{
				mesh::TrimRegion r;
				self.decode_trim_region_entry(f.key, &f.val, &sheet, units_is_px, regions_line, regions_col, &r)!;
				sheet.add_region(r);
			}
		}
	}

	moved = true;
	return val_trim_sheet(sheet, self.ev.allocator);
}

fn MatId EvalCtx.resolve_trim_sheet_material(&self, mesh::TrimSheet* sheet)
{
	MaterialDef def = sheet.material;
	if (def.name.len > 0)
	{
		if (try existing_id = self.ev.scene.find_material(def.name))
		{
			if (self.ev.tex_programs.has_key(existing_id)
				|| material_props_equal(self.ev.scene.material_of(existing_id), def))
			{
				return existing_id;
			}
			return self.upsert_inline_material(def);
		}
		return self.ev.scene.upsert_material(def);
	}
	return self.upsert_inline_material(def);
}

fn void? apply_group_uv_trim_recursive(
	SceneGroup* grp,
	Mat4d parent_xform,
	mesh::TrimMapOpts opts,
	FaceSelector* sel,
	bool assign_mat,
	MatId mat_id) @local
{
	Mat4d cur_xform = parent_xform.mul(grp.local_matrix());
	bool has_xform = !cur_xform.is_identity();
	bool flipped = has_xform && cur_xform.det3() < 0.0;
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (assign_mat)
				{
					if (sel != null)
					{
						mesh::op_set_faces_material(&c.mesh, *sel, mat_id);
					}
					else
					{
						c.mesh.set_material(mat_id);
					}
				}
				if (!has_xform)
				{
					mesh::op_uv_trim(&c.mesh, opts, sel)!;
				}
				else
				{
					PolyMesh tmp = c.mesh.clone(mem);
					defer tmp.free();
					tmp.transform(cur_xform);
					mesh::op_uv_trim(&tmp, opts, sel)!;
					if (tmp.has_uvs())
					{
						c.mesh.uvs.clear();
						c.mesh.uvs.reserve(tmp.uvs.len());
						c.mesh.uvs.push_all(tmp.uvs.array_view());
						if (flipped)
						{
							foreach (f : c.mesh.faces)
							{
								for (sz i = 0; i < f.count / 2; i++)
								{
									sz a = f.start + i;
									sz b = f.start + f.count - 1 - i;
									Vec2f u = c.mesh.uvs[a];
									c.mesh.uvs[a] = c.mesh.uvs[b];
									c.mesh.uvs[b] = u;
								}
							}
						}
						c.mesh.uvs_auto = false;
					}
				}
			case GROUP:
				if (c.group != null)
				{
					apply_group_uv_trim_recursive(c.group, cur_xform, opts, sel, assign_mat, mat_id)!;
				}
			case INSTANCES:
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn Value? EvalCtx.eval_op_trim(&self, Program* prog, Expr e, Value* target, CallArg[] args) => @pool()
{
	Value sheet_val;
	defer sheet_val.free();
	bool has_sheet = false;
	String region_name = "";
	bool has_region_name = false;

	bool has_rect = false;
	bool has_strip = false;
	mesh::TrimRegion inline_region = {
		.kind = mesh::TrimRegionKind.RECT,
		.u0 = 0.0, .v0 = 0.0, .u1 = 1.0, .v1 = 1.0,
		.pad_u = 0.0, .pad_v = 0.0, .meters = 1.0,
	};
	bool has_pad_override = false;
	bool pad_override_px = false;
	Vec2d pad_override = { 0.0, 0.0 };
	bool has_meters_override = false;
	double meters_override = 1.0;

	bool has_axis_arg = false;
	CallArg axis_arg;
	bool has_strip_axis_override = false;
	mesh::TrimRegionKind strip_axis_kind = mesh::TrimRegionKind.STRIP_U;

	mesh::TrimProj proj = mesh::TrimProj.AUTO;
	mesh::TrimFit fit = mesh::TrimFit.AUTO;
	Axis proj_axis = Axis.Y;
	double tile = 1.0;
	double rot_deg = 0.0;
	bool flip_u = false;
	bool flip_v = false;
	Vec2d offset = { 0.0, 0.0 };
	double align = 0.5;
	bool align_long_edge = true;
	bool apply_mat = true;
	bool has_faces = false;
	FaceSelector faces_sel;

	String[*] pos_names = { "sheet", "region" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "trim")!;
		switch (key)
		{
			case "faces":
			case "sel":
				faces_sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
				has_faces = true;
				continue;
			case "tag":
				faces_sel = self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "trim")!;
				has_faces = true;
				continue;
			case "proj":
				proj = self.parse_trim_proj_arg(prog, arg.value, arg.line, arg.col)!;
				continue;
			case "fit":
				fit = self.parse_trim_fit_arg(prog, arg.value, arg.line, arg.col)!;
				continue;
			case "axis":
				has_axis_arg = true;
				axis_arg = arg;
				continue;
			default:
				break;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "sheet":
				if (v.kind != TRIM_SHEET || v.trim_sheet == null)
				{
					self.set_error(arg.line, arg.col, "trim() sheet must be a trim_sheet(...) value");
					return EVAL_ERROR~;
				}
				sheet_val.free();
				sheet_val = v;
				v = {};
				has_sheet = true;
			case "region":
				if (v.kind != STRING || v.str.len == 0)
				{
					self.set_error(arg.line, arg.col, "trim() region name must be a non-empty string");
					return EVAL_ERROR~;
				}
				region_name = v.str.tcopy();
				has_region_name = true;
			case "rect":
				if (v.kind == RECORD)
				{
					Value* kind_v = trim_rec_find(&v, "_trim_kind");
					if (kind_v == null || kind_v.kind != STRING || kind_v.str != "rect")
					{
						self.set_error(arg.line, arg.col, "trim() rect must be (u0, v0, u1, v1) or rect(...)");
						return EVAL_ERROR~;
					}
					Value* px_v = trim_rec_find(&v, "px");
					Value* pad_unit_v = trim_rec_find(&v, "_pad_unit");
					if ((px_v != null && px_v.kind == BOOL && px_v.flag)
						|| (pad_unit_v != null && pad_unit_v.kind == STRING && pad_unit_v.str == "px"))
					{
						self.set_error(arg.line, arg.col, "trim() inline rect=... cannot use px=true or pad_px= without a trim_sheet size");
						return EVAL_ERROR~;
					}
					Value* u0_v = trim_rec_find(&v, "u0");
					Value* v0_v = trim_rec_find(&v, "v0");
					Value* u1_v = trim_rec_find(&v, "u1");
					Value* v1_v = trim_rec_find(&v, "v1");
					if (u0_v == null || v0_v == null || u1_v == null || v1_v == null)
					{
						self.set_error(arg.line, arg.col, "trim() rect descriptor is missing u0/v0/u1/v1 bounds");
						return EVAL_ERROR~;
					}
					inline_region.kind = mesh::TrimRegionKind.RECT;
					inline_region.u0 = self.expect_num(u0_v, arg.line, arg.col, "trim rect u0")!;
					inline_region.v0 = self.expect_num(v0_v, arg.line, arg.col, "trim rect v0")!;
					inline_region.u1 = self.expect_num(u1_v, arg.line, arg.col, "trim rect u1")!;
					inline_region.v1 = self.expect_num(v1_v, arg.line, arg.col, "trim rect v1")!;
					Value* pu = trim_rec_find(&v, "pad_u");
					Value* pv = trim_rec_find(&v, "pad_v");
					Value* mv = trim_rec_find(&v, "meters");
					if (pu != null) inline_region.pad_u = math::max(self.expect_num(pu, arg.line, arg.col, "trim rect pad")!, 0.0);
					if (pv != null) inline_region.pad_v = math::max(self.expect_num(pv, arg.line, arg.col, "trim rect pad")!, 0.0);
					if (mv != null)
					{
						double dm = self.expect_num(mv, arg.line, arg.col, "trim rect meters")!;
						if (dm > 0.0) inline_region.meters = dm;
					}
				}
				else if ((v.kind == TUPLE || v.kind == LIST) && v.elems != null && v.elems.len() == 4)
				{
					inline_region.kind = mesh::TrimRegionKind.RECT;
					inline_region.u0 = self.expect_num(v.elems.get_ref(0), arg.line, arg.col, "trim rect u0")!;
					inline_region.v0 = self.expect_num(v.elems.get_ref(1), arg.line, arg.col, "trim rect v0")!;
					inline_region.u1 = self.expect_num(v.elems.get_ref(2), arg.line, arg.col, "trim rect u1")!;
					inline_region.v1 = self.expect_num(v.elems.get_ref(3), arg.line, arg.col, "trim rect v1")!;
				}
				else
				{
					self.set_error(arg.line, arg.col, "trim() rect must be (u0, v0, u1, v1) or rect(...)");
					return EVAL_ERROR~;
				}
				has_rect = true;
			case "strip":
				if (v.kind == RECORD)
				{
					Value* kind_v = trim_rec_find(&v, "_trim_kind");
					if (kind_v == null || kind_v.kind != STRING
						|| (kind_v.str != "strip_u" && kind_v.str != "strip_v"))
					{
						self.set_error(arg.line, arg.col, "trim() strip must be (v0, v1) or strip(...)");
						return EVAL_ERROR~;
					}
					Value* px_v = trim_rec_find(&v, "px");
					Value* pad_unit_v = trim_rec_find(&v, "_pad_unit");
					if ((px_v != null && px_v.kind == BOOL && px_v.flag)
						|| (pad_unit_v != null && pad_unit_v.kind == STRING && pad_unit_v.str == "px"))
					{
						self.set_error(arg.line, arg.col, "trim() inline strip=... cannot use px=true or pad_px= without a trim_sheet size");
						return EVAL_ERROR~;
					}
					Value* u0_v = trim_rec_find(&v, "u0");
					Value* v0_v = trim_rec_find(&v, "v0");
					Value* u1_v = trim_rec_find(&v, "u1");
					Value* v1_v = trim_rec_find(&v, "v1");
					if (u0_v == null || v0_v == null || u1_v == null || v1_v == null)
					{
						self.set_error(arg.line, arg.col, "trim() strip descriptor is missing u0/v0/u1/v1 bounds");
						return EVAL_ERROR~;
					}
					inline_region.kind = kind_v.str == "strip_v"
						? mesh::TrimRegionKind.STRIP_V
						: mesh::TrimRegionKind.STRIP_U;
					strip_axis_kind = inline_region.kind;
					has_strip_axis_override = true;
					inline_region.u0 = self.expect_num(u0_v, arg.line, arg.col, "trim strip u0")!;
					inline_region.v0 = self.expect_num(v0_v, arg.line, arg.col, "trim strip v0")!;
					inline_region.u1 = self.expect_num(u1_v, arg.line, arg.col, "trim strip u1")!;
					inline_region.v1 = self.expect_num(v1_v, arg.line, arg.col, "trim strip v1")!;
					Value* pu = trim_rec_find(&v, "pad_u");
					Value* pv = trim_rec_find(&v, "pad_v");
					Value* mv = trim_rec_find(&v, "meters");
					if (pu != null) inline_region.pad_u = math::max(self.expect_num(pu, arg.line, arg.col, "trim strip pad")!, 0.0);
					if (pv != null) inline_region.pad_v = math::max(self.expect_num(pv, arg.line, arg.col, "trim strip pad")!, 0.0);
					if (mv != null)
					{
						double dm = self.expect_num(mv, arg.line, arg.col, "trim strip meters")!;
						if (dm > 0.0) inline_region.meters = dm;
					}
				}
				else
				{
					Vec2d sp = self.expect_vec2(&v, arg.line, arg.col, "trim strip")!;
					inline_region.kind = mesh::TrimRegionKind.STRIP_U;
					inline_region.u0 = 0.0;
					inline_region.u1 = 1.0;
					inline_region.v0 = sp.x;
					inline_region.v1 = sp.y;
				}
				has_strip = true;
			case "pad":
			case "pad_uv":
			case "pad_px":
				if (has_pad_override)
				{
					self.set_error(arg.line, arg.col, "trim() accepts only one of pad, pad_px, or pad_uv");
					return EVAL_ERROR~;
				}
				pad_override = self.expect_trim_pad(&v, arg.line, arg.col, "trim pad")!;
				if (pad_override.x < 0.0 || pad_override.y < 0.0)
				{
					self.set_errorf(arg.line, arg.col, "trim() %s must be >= 0", key);
					return EVAL_ERROR~;
				}
				pad_override_px = key == "pad_px";
				has_pad_override = true;
			case "meters":
				meters_override = self.expect_num(&v, arg.line, arg.col, "trim meters")!;
				if (meters_override <= 0.0)
				{
					self.set_error(arg.line, arg.col, "trim() meters must be > 0");
					return EVAL_ERROR~;
				}
				has_meters_override = true;
			case "tile":
				tile = self.expect_num(&v, arg.line, arg.col, "trim tile")!;
			case "rot":
			case "rot_deg":
				rot_deg = self.expect_num(&v, arg.line, arg.col, "trim rot")!;
			case "flip_u":
				flip_u = self.expect_bool(&v, arg.line, arg.col, "trim flip_u")!;
			case "flip_v":
				flip_v = self.expect_bool(&v, arg.line, arg.col, "trim flip_v")!;
			case "offset":
				if (v.kind == NUMBER)
				{
					offset = { self.expect_num(&v, arg.line, arg.col, "trim offset")!, 0.0 };
				}
				else
				{
					offset = self.expect_vec2(&v, arg.line, arg.col, "trim offset")!;
				}
			case "align":
				align = self.expect_num(&v, arg.line, arg.col, "trim align")!;
			case "align_long_edge":
				align_long_edge = self.expect_bool(&v, arg.line, arg.col, "trim align_long_edge")!;
			case "apply_mat":
				apply_mat = self.expect_bool(&v, arg.line, arg.col, "trim apply_mat")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'trim'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (has_axis_arg)
	{
		bool handled_strip_axis = false;
		if (has_strip && !has_sheet)
		{
			Expr ax_expr = *prog.expr(axis_arg.value);
			if (ax_expr.kind == IDENT && !self.has_bound_ident(ax_expr.name))
			{
				if (try sk = parse_trim_strip_axis_string(ax_expr.name))
				{
					strip_axis_kind = sk;
					has_strip_axis_override = true;
					handled_strip_axis = true;
				}
			}
			else
			{
				Value av = self.eval_expr(prog, axis_arg.value)!;
				defer av.free();
				if (av.kind == STRING)
				{
					if (try sk = parse_trim_strip_axis_string(av.str))
					{
						strip_axis_kind = sk;
						has_strip_axis_override = true;
						handled_strip_axis = true;
					}
				}
			}
		}
		if (!handled_strip_axis)
		{
			proj_axis = self.parse_axis_arg(prog, axis_arg.value, axis_arg.line, axis_arg.col)!;
		}
	}

	int source_count = (has_sheet ? 1 : 0) + (has_rect ? 1 : 0) + (has_strip ? 1 : 0);
	if (source_count != 1)
	{
		self.set_error(e.line, e.col, "trim() requires either (sheet, region), rect=..., or strip=...");
		return EVAL_ERROR~;
	}

	mesh::TrimRegion resolved_region;
	double sheet_aspect = 1.0;
	bool assign_mat = false;
	MatId mat_id = 0;

	if (has_sheet)
	{
		if (!has_region_name)
		{
			self.set_error(e.line, e.col, "trim(sheet, region) requires a region name string");
			return EVAL_ERROR~;
		}
		mesh::TrimSheet* sheet = sheet_val.trim_sheet;
		mesh::TrimRegion? found = sheet.find_region(region_name);
		if (catch found)
		{
			self.set_errorf(e.line, e.col, "trim(): trim sheet has no region '%s'", region_name);
			return EVAL_ERROR~;
		}
		if (has_pad_override)
		{
			if (pad_override_px)
			{
				if (sheet.tex_w <= 0.0 || sheet.tex_h <= 0.0)
				{
					self.set_error(e.line, e.col, "trim() pad_px requires a trim_sheet with size=(w, h)");
					return EVAL_ERROR~;
				}
				found.pad_u = pad_override.x / sheet.tex_w;
				found.pad_v = pad_override.y / sheet.tex_h;
			}
			else
			{
				found.pad_u = pad_override.x;
				found.pad_v = pad_override.y;
			}
		}
		if (has_meters_override) found.meters = meters_override;
		resolved_region = sheet.effective_region(found);
		sheet_aspect = (sheet.tex_w > 0.0 && sheet.tex_h > 0.0) ? (sheet.tex_w / sheet.tex_h) : 1.0;
		if (sheet.has_material && apply_mat)
		{
			mat_id = self.resolve_trim_sheet_material(sheet);
			assign_mat = true;
		}
	}
	else
	{
		if (has_region_name)
		{
			self.set_error(e.line, e.col, "trim() cannot combine a region name with inline rect= or strip=");
			return EVAL_ERROR~;
		}
		if (has_strip && has_strip_axis_override && strip_axis_kind != inline_region.kind)
		{
			// Swap the shorthand (start, end) span onto the requested strip orientation.
			double s0 = inline_region.v0;
			double s1 = inline_region.v1;
			inline_region.kind = strip_axis_kind;
			if (strip_axis_kind == mesh::TrimRegionKind.STRIP_V)
			{
				inline_region.u0 = s0;
				inline_region.u1 = s1;
				inline_region.v0 = 0.0;
				inline_region.v1 = 1.0;
			}
			else
			{
				inline_region.u0 = 0.0;
				inline_region.u1 = 1.0;
				inline_region.v0 = s0;
				inline_region.v1 = s1;
			}
		}
		if (has_pad_override)
		{
			if (pad_override_px)
			{
				self.set_error(e.line, e.col, "trim() pad_px requires a trim_sheet with size=(w, h)");
				return EVAL_ERROR~;
			}
			inline_region.pad_u = pad_override.x;
			inline_region.pad_v = pad_override.y;
		}
		if (has_meters_override) inline_region.meters = meters_override;
		resolved_region = inline_region;
	}

	mesh::TrimMapOpts opts = mesh::default_trim_map_opts(resolved_region);
	opts.proj = proj;
	opts.fit = fit;
	opts.axis = proj_axis;
	opts.tile = tile;
	opts.rot_deg = rot_deg;
	opts.flip_u = flip_u;
	opts.flip_v = flip_v;
	opts.offset = offset;
	opts.align = align;
	opts.align_long_edge = align_long_edge;
	opts.sheet_aspect = sheet_aspect;

	FaceSelector* sel_ptr = has_faces ? &faces_sel : null;
	if (target.kind == GROUP)
	{
		if (catch err = apply_group_uv_trim_recursive(target.group, kmath::mat4d_identity(), opts, sel_ptr, assign_mat, mat_id))
		{
			if (err == mesh::UV_MISSING)
			{
				self.set_error(e.line, e.col, "trim() with proj='existing' requires UVs; run unwrap() or uv_project() first");
			}
			else
			{
				self.set_error(e.line, e.col, "trim() requires valid region bounds in [0, 1], tile > 0, and finite arguments");
			}
			return EVAL_ERROR~;
		}
	}
	else
	{
		if (assign_mat)
		{
			if (has_faces)
			{
				mesh::op_set_faces_material(target.mesh, faces_sel, mat_id);
			}
			else
			{
				target.mesh.set_material(mat_id);
			}
		}
		if (catch err = mesh::op_uv_trim(target.mesh, opts, sel_ptr))
		{
			if (err == mesh::UV_MISSING)
			{
				self.set_error(e.line, e.col, "trim() with proj='existing' requires UVs; run unwrap() or uv_project() first");
			}
			else
			{
				self.set_error(e.line, e.col, "trim() requires valid region bounds in [0, 1], tile > 0, and finite arguments");
			}
			return EVAL_ERROR~;
		}
	}

	Value out = *target;
	*target = {};
	return out;
}

fn void? apply_group_uv_transform_recursive(
	SceneGroup* grp,
	Vec2d scale,
	Vec2d offset,
	double rot_deg,
	bool flip_u,
	bool flip_v,
	Vec2d pivot,
	bool center_pivot,
	FaceSelector* sel) @local
{
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				mesh::op_uv_transform(
					&c.mesh, scale, offset, rot_deg, flip_u, flip_v, pivot, center_pivot, sel
				)!;
			case GROUP:
				if (c.group != null)
				{
					apply_group_uv_transform_recursive(
						c.group, scale, offset, rot_deg, flip_u, flip_v, pivot, center_pivot, sel
					)!;
				}
			case INSTANCES:
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn Value? EvalCtx.eval_op_uv_transform(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	Vec2d scale = { 1.0, 1.0 };
	Vec2d offset = { 0.0, 0.0 };
	double rot_deg = 0.0;
	bool flip_u = false;
	bool flip_v = false;
	Vec2d pivot = { 0.0, 0.0 };
	bool center_pivot = false;
	bool has_faces = false;
	FaceSelector faces_sel;
	String[*] pos_names = { "scale", "offset", "rot" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "uv_transform")!;
		if (key == "faces" || key == "sel")
		{
			faces_sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			has_faces = true;
			continue;
		}
		if (key == "tag" || key == "region")
		{
			faces_sel = self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "uv_transform")!;
			has_faces = true;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "scale":
				if (v.kind == NUMBER)
				{
					double s = self.expect_num(&v, arg.line, arg.col, "uv_transform scale")!;
					scale = { s, s };
				}
				else
				{
					scale = self.expect_vec2(&v, arg.line, arg.col, "uv_transform scale")!;
				}
			case "offset":
				if (v.kind == NUMBER)
				{
					offset = { self.expect_num(&v, arg.line, arg.col, "uv_transform offset")!, 0.0 };
				}
				else
				{
					offset = self.expect_vec2(&v, arg.line, arg.col, "uv_transform offset")!;
				}
			case "rot":
			case "rot_deg":
				rot_deg = self.expect_num(&v, arg.line, arg.col, "uv_transform rot")!;
			case "flip_u":
				flip_u = self.expect_bool(&v, arg.line, arg.col, "uv_transform flip_u")!;
			case "flip_v":
				flip_v = self.expect_bool(&v, arg.line, arg.col, "uv_transform flip_v")!;
			case "pivot":
				pivot = self.expect_vec2(&v, arg.line, arg.col, "uv_transform pivot")!;
			case "center":
			case "center_pivot":
				center_pivot = self.expect_bool(&v, arg.line, arg.col, "uv_transform center")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'uv_transform'", arg.name);
				return EVAL_ERROR~;
		}
	}

	FaceSelector* sel_ptr = has_faces ? &faces_sel : null;
	if (target.kind == GROUP)
	{
		if (catch err = apply_group_uv_transform_recursive(
			target.group, scale, offset, rot_deg, flip_u, flip_v, pivot, center_pivot, sel_ptr))
		{
			if (err == mesh::UV_MISSING)
			{
				self.set_error(e.line, e.col, "uv_transform() requires UVs; run unwrap() or uv_project() first");
			}
			else
			{
				self.set_error(e.line, e.col, "uv_transform() requires finite scale, offset, rot, and pivot");
			}
			return EVAL_ERROR~;
		}
	}
	else if (catch err = mesh::op_uv_transform(
		target.mesh, scale, offset, rot_deg, flip_u, flip_v, pivot, center_pivot, sel_ptr))
	{
		if (err == mesh::UV_MISSING)
		{
			self.set_error(e.line, e.col, "uv_transform() requires UVs; run unwrap() or uv_project() first");
		}
		else
		{
			self.set_error(e.line, e.col, "uv_transform() requires finite scale, offset, rot, and pivot");
		}
		return EVAL_ERROR~;
	}

	Value out = *target;
	*target = {};
	return out;
}

fn void? apply_group_tint_recursive(
	SceneGroup* grp,
	Vec4f srgb_color,
	double strength,
	mesh::TintBlend blend,
	bool sharp,
	FaceSelector* sel) @local
{
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				mesh::op_tint(&c.mesh, srgb_color, strength, blend, sharp, sel)!;
			case GROUP:
				if (c.group != null)
				{
					apply_group_tint_recursive(c.group, srgb_color, strength, blend, sharp, sel)!;
				}
			case INSTANCES:
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn Value? EvalCtx.eval_op_tint(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	bool has_color = false;
	Vec4f srgb_color = { 1.0f, 1.0f, 1.0f, 1.0f };
	double strength = 1.0;
	mesh::TintBlend blend = mesh::TintBlend.MUL;
	bool sharp = true;
	bool has_faces = false;
	FaceSelector faces_sel;
	String[*] pos_names = { "color", "strength", "blend" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "tint")!;
		switch (key)
		{
			case "blend":
				blend = self.parse_tint_blend_arg(prog, arg.value, arg.line, arg.col, "tint")!;
				continue;
			case "faces":
			case "sel":
				faces_sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
				has_faces = true;
				continue;
			case "tag":
			case "region":
				faces_sel = self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "tint")!;
				has_faces = true;
				continue;
			default:
				break;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "color":
				srgb_color = self.expect_color(&v, arg.line, arg.col, "tint color")!;
				has_color = true;
			case "strength":
				strength = self.expect_num(&v, arg.line, arg.col, "tint strength")!;
			case "sharp":
				sharp = self.expect_bool(&v, arg.line, arg.col, "tint sharp")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'tint'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (!has_color)
	{
		self.set_error(e.line, e.col, "tint() requires a color argument");
		return EVAL_ERROR~;
	}

	FaceSelector* sel_ptr = has_faces ? &faces_sel : null;
	if (target.kind == GROUP)
	{
		if (catch apply_group_tint_recursive(target.group, srgb_color, strength, blend, sharp, sel_ptr))
		{
			self.set_error(e.line, e.col, "tint() requires finite color channels and strength >= 0");
			return EVAL_ERROR~;
		}
	}
	else if (catch mesh::op_tint(target.mesh, srgb_color, strength, blend, sharp, sel_ptr))
	{
		self.set_error(e.line, e.col, "tint() requires finite color channels and strength >= 0");
		return EVAL_ERROR~;
	}

	Value out = *target;
	*target = {};
	return out;
}

fn void? apply_group_vcolor_jitter_recursive(
	SceneGroup* grp,
	Mat4d parent_xform,
	double val,
	double hue,
	double sat,
	uint seed,
	mesh::VColorGroupBy by,
	bool sharp,
	FaceSelector* sel) @local
{
	Mat4d cur_xform = parent_xform.mul(grp.local_matrix());
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (by == mesh::VColorGroupBy.PART && !c.mesh.is_empty())
				{
					Vec3d centroid = cur_xform.mul_point(c.mesh.aabb().center());
					mesh::op_vcolor_jitter(&c.mesh, val, hue, sat, seed, by, sharp, sel, &centroid)!;
				}
				else
				{
					mesh::op_vcolor_jitter(&c.mesh, val, hue, sat, seed, by, sharp, sel, null)!;
				}
			case GROUP:
				if (c.group != null)
				{
					apply_group_vcolor_jitter_recursive(
						c.group, cur_xform, val, hue, sat, seed, by, sharp, sel
					)!;
				}
			case INSTANCES:
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn Value? EvalCtx.eval_op_vcolor_jitter(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	double val = 0.12;
	double hue = 0.0;
	double sat = 0.0;
	long seed_val = 0;
	mesh::VColorGroupBy by = mesh::VColorGroupBy.ISLAND;
	bool sharp = true;
	bool has_faces = false;
	FaceSelector faces_sel;
	String[*] pos_names = { "val", "hue", "sat", "seed" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "vcolor_jitter")!;
		switch (key)
		{
			case "by":
				by = self.parse_vcolor_group_by_arg(prog, arg.value, arg.line, arg.col)!;
				continue;
			case "faces":
			case "sel":
				faces_sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
				has_faces = true;
				continue;
			case "tag":
			case "region":
				faces_sel = self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "vcolor_jitter")!;
				has_faces = true;
				continue;
			default:
				break;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "val":
				val = self.expect_num(&v, arg.line, arg.col, "vcolor_jitter val")!;
			case "hue":
				hue = self.expect_num(&v, arg.line, arg.col, "vcolor_jitter hue")!;
			case "sat":
				sat = self.expect_num(&v, arg.line, arg.col, "vcolor_jitter sat")!;
			case "seed":
				seed_val = self.expect_long(&v, arg.line, arg.col, "vcolor_jitter seed")!;
			case "sharp":
				sharp = self.expect_bool(&v, arg.line, arg.col, "vcolor_jitter sharp")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'vcolor_jitter'", arg.name);
				return EVAL_ERROR~;
		}
	}

	uint seed = (uint)((ulong)seed_val ^ ((ulong)seed_val >> 32));
	FaceSelector* sel_ptr = has_faces ? &faces_sel : null;
	if (target.kind == GROUP)
	{
		if (catch apply_group_vcolor_jitter_recursive(
			target.group, kmath::mat4d_identity(), val, hue, sat, seed, by, sharp, sel_ptr))
		{
			self.set_error(e.line, e.col, "vcolor_jitter() requires val in [0, 1), hue in [0, 1], and sat in [0, 1]");
			return EVAL_ERROR~;
		}
	}
	else if (catch mesh::op_vcolor_jitter(target.mesh, val, hue, sat, seed, by, sharp, sel_ptr, null))
	{
		self.set_error(e.line, e.col, "vcolor_jitter() requires val in [0, 1), hue in [0, 1], and sat in [0, 1]");
		return EVAL_ERROR~;
	}

	Value out = *target;
	*target = {};
	return out;
}

fn void? apply_group_vcolor_ao_recursive(
	SceneGroup* grp,
	double strength,
	double radius,
	int blur,
	FaceSelector* sel) @local
{
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				mesh::op_vcolor_ao(&c.mesh, strength, radius, blur, sel)!;
			case GROUP:
				if (c.group != null)
				{
					apply_group_vcolor_ao_recursive(c.group, strength, radius, blur, sel)!;
				}
			case INSTANCES:
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn Value? EvalCtx.eval_op_vcolor_ao(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	double strength = 0.45;
	double radius = 0.35;
	int blur = 1;
	bool has_faces = false;
	FaceSelector faces_sel;
	String[*] pos_names = { "strength", "radius", "blur" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "vcolor_ao")!;
		if (key == "faces" || key == "sel")
		{
			faces_sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			has_faces = true;
			continue;
		}
		if (key == "tag" || key == "region")
		{
			faces_sel = self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "vcolor_ao")!;
			has_faces = true;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "strength":
				strength = self.expect_num(&v, arg.line, arg.col, "vcolor_ao strength")!;
			case "radius":
				radius = self.expect_num(&v, arg.line, arg.col, "vcolor_ao radius")!;
			case "blur":
				blur = self.expect_int(&v, arg.line, arg.col, "vcolor_ao blur")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'vcolor_ao'", arg.name);
				return EVAL_ERROR~;
		}
	}

	FaceSelector* sel_ptr = has_faces ? &faces_sel : null;
	if (target.kind == GROUP)
	{
		if (catch apply_group_vcolor_ao_recursive(target.group, strength, radius, blur, sel_ptr))
		{
			self.set_error(e.line, e.col, "vcolor_ao() requires finite strength >= 0, radius > 0, and blur >= 0");
			return EVAL_ERROR~;
		}
	}
	else if (catch mesh::op_vcolor_ao(target.mesh, strength, radius, blur, sel_ptr))
	{
		self.set_error(e.line, e.col, "vcolor_ao() requires finite strength >= 0, radius > 0, and blur >= 0");
		return EVAL_ERROR~;
	}

	Value out = *target;
	*target = {};
	return out;
}

fn void collect_group_mesh_bounds(SceneGroup* grp, Mat4d parent_xform, Aabb3d* out_box) @local
{
	Mat4d cur_xform = parent_xform.mul(grp.local_matrix());
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (c.mesh.is_empty()) continue;
				foreach (p : c.mesh.verts)
				{
					out_box.expand(cur_xform.mul_point(p));
				}
			case GROUP:
				if (c.group != null) collect_group_mesh_bounds(c.group, cur_xform, out_box);
			case INSTANCES:
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn void? apply_group_vcolor_grad_recursive(
	SceneGroup* grp,
	Mat4d parent_xform,
	Vec4f from_srgb,
	Vec4f to_srgb,
	Axis axis,
	double lo,
	double hi,
	double strength,
	mesh::TintBlend blend,
	FaceSelector* sel,
	Vec3d* world_min,
	Vec3d* world_max) @local
{
	Mat4d cur_xform = parent_xform.mul(grp.local_matrix());
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (c.mesh.is_empty()) continue;
				mesh::op_vcolor_grad(
					&c.mesh, from_srgb, to_srgb, axis, lo, hi, strength, blend, sel,
					world_min, world_max, &cur_xform
				)!;
			case GROUP:
				if (c.group != null)
				{
					apply_group_vcolor_grad_recursive(
						c.group, cur_xform, from_srgb, to_srgb, axis, lo, hi, strength, blend, sel,
						world_min, world_max
					)!;
				}
			case INSTANCES:
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn Value? EvalCtx.eval_op_vcolor_grad(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	bool has_from = false;
	bool has_to = false;
	Vec4f from_srgb = { 0.0f, 0.0f, 0.0f, 1.0f };
	Vec4f to_srgb = { 1.0f, 1.0f, 1.0f, 1.0f };
	Axis axis = Axis.Y;
	double lo = 0.0;
	double hi = 1.0;
	double strength = 1.0;
	mesh::TintBlend blend = mesh::TintBlend.MUL;
	bool has_faces = false;
	FaceSelector faces_sel;
	String[*] pos_names = { "bottom", "top", "axis" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "vcolor_grad")!;
		switch (key)
		{
			case "axis":
				axis = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
				continue;
			case "blend":
				blend = self.parse_tint_blend_arg(prog, arg.value, arg.line, arg.col, "vcolor_grad")!;
				continue;
			case "faces":
			case "sel":
				faces_sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
				has_faces = true;
				continue;
			case "tag":
			case "region":
				faces_sel = self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "vcolor_grad")!;
				has_faces = true;
				continue;
			default:
				break;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "bottom":
			case "from":
				from_srgb = self.expect_color(&v, arg.line, arg.col, "vcolor_grad bottom")!;
				has_from = true;
			case "top":
			case "to":
				to_srgb = self.expect_color(&v, arg.line, arg.col, "vcolor_grad top")!;
				has_to = true;
			case "lo":
				lo = self.expect_num(&v, arg.line, arg.col, "vcolor_grad lo")!;
			case "hi":
				hi = self.expect_num(&v, arg.line, arg.col, "vcolor_grad hi")!;
			case "strength":
				strength = self.expect_num(&v, arg.line, arg.col, "vcolor_grad strength")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'vcolor_grad'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (!has_from || !has_to)
	{
		self.set_error(e.line, e.col, "vcolor_grad() requires bottom (from) and top (to) colors");
		return EVAL_ERROR~;
	}

	FaceSelector* sel_ptr = has_faces ? &faces_sel : null;
	if (target.kind == GROUP)
	{
		Aabb3d box;
		collect_group_mesh_bounds(target.group, kmath::mat4d_identity(), &box);
		if (box.valid)
		{
			if (catch apply_group_vcolor_grad_recursive(
				target.group, kmath::mat4d_identity(), from_srgb, to_srgb, axis, lo, hi, strength, blend, sel_ptr,
				&box.min, &box.max))
			{
				self.set_error(e.line, e.col, "vcolor_grad() requires finite colors, lo/hi, and strength >= 0");
				return EVAL_ERROR~;
			}
		}
	}
	else if (catch mesh::op_vcolor_grad(
		target.mesh, from_srgb, to_srgb, axis, lo, hi, strength, blend, sel_ptr, null, null, null))
	{
		self.set_error(e.line, e.col, "vcolor_grad() requires finite colors, lo/hi, and strength >= 0");
		return EVAL_ERROR~;
	}

	Value out = *target;
	*target = {};
	return out;
}

// --- Offline SoftSeam Rules (`seam_blend`, `seam_shade`, `apply_seams`) ---

fn Value* seam_record_find(Value* rec, String key) @local
{
	if (rec == null || rec.kind != RECORD || rec.fields == null) return null;
	foreach (&f : *rec.fields)
	{
		if (f.key == key) return &f.val;
	}
	return null;
}

fn void seam_record_set(Value* rec, String key, Value val, Allocator allocator) @local
{
	foreach (&f : *rec.fields)
	{
		if (f.key == key)
		{
			f.val.free();
			f.val = val;
			return;
		}
	}
	rec.fields.push({ .key = dup_owned_str(key, allocator), .val = val });
}

fn String vcolor_channel_name(mesh::VColorChannel ch) @local
{
	switch (ch)
	{
		case R:    return "r";
		case G:    return "g";
		case B:    return "b";
		case A:    return "a";
		case RGBA: return "rgba";
	}
}

fn String vcolor_blend_name(mesh::VColorBlend bl) @local
{
	switch (bl)
	{
		case REPLACE: return "replace";
		case MAX:     return "max";
		case ADD:     return "add";
		case MUL:     return "mul";
	}
}

fn String seam_rule_kind_name(mesh::SeamRuleKind kind) @local
{
	switch (kind)
	{
		case BLEND:   return "blend";
		case SHADE:   return "shade";
		case DRIFT:   return "drift";
		case CAP:     return "cap";
		case CONFORM: return "conform";
		case LITTER:  return "litter";
		case JOIN:    return "join";
	}
}

fn Value? EvalCtx.eval_seam_rule_ctor(
	&self,
	Program* prog,
	Expr e,
	String fn_name,
	mesh::SeamRuleKind kind,
	CallArg[] args,
	Value* piped) => @pool()
{
	if (piped != null)
	{
		self.set_errorf(e.line, e.col, "'%s' cannot be used as a pipe stage", fn_name);
		return EVAL_ERROR~;
	}

	Allocator a = self.ev.allocator;
	Value rec = val_record(a, 28);
	defer catch rec.free();
	seam_record_set(&rec, "_seam_rule", val_bool(true), a);
	seam_record_set(&rec, "kind", val_str(seam_rule_kind_name(kind), a), a);

	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			self.set_errorf(arg.line, arg.col, "%s() expects keyword arguments", fn_name);
			return EVAL_ERROR~;
		}
		if ((kind == BLEND || kind == JOIN) && arg.name == "channel")
		{
			mesh::VColorChannel ch = self.parse_vcolor_channel_arg(prog, arg.value, arg.line, arg.col)!;
			seam_record_set(&rec, "channel", val_str(vcolor_channel_name(ch), a), a);
			if (kind == JOIN) seam_record_set(&rec, "join_paint_seam", val_bool(true), a);
			continue;
		}
		if (kind == BLEND && arg.name == "blend")
		{
			mesh::VColorBlend bl = self.parse_vcolor_blend_arg(prog, arg.value, arg.line, arg.col)!;
			seam_record_set(&rec, "blend", val_str(vcolor_blend_name(bl), a), a);
			continue;
		}
		if ((kind == BLEND || kind == JOIN) && arg.name == "attr")
		{
			Value av = self.eval_expr(prog, arg.value)!;
			defer av.free();
			if (av.kind != STRING)
			{
				self.set_errorf(arg.line, arg.col, "%s() attr must be 'auto', 'COLOR_0', or 'COLOR_1'", fn_name);
				return EVAL_ERROR~;
			}
			String lower = av.str.to_lower_tcopy();
			if (lower != "auto" && lower != "color_0" && lower != "color_1")
			{
				self.set_errorf(arg.line, arg.col, "%s() attr must be 'auto', 'COLOR_0', or 'COLOR_1' (got '%s')", fn_name, av.str);
				return EVAL_ERROR~;
			}
			seam_record_set(&rec, "attr", val_str(lower, a), a);
			if (kind == JOIN) seam_record_set(&rec, "join_paint_seam", val_bool(true), a);
			continue;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (arg.name)
		{
			case "between":
				if (kind == CAP)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument 'between' for '%s'", fn_name);
					return EVAL_ERROR~;
				}
				if ((v.kind != TUPLE && v.kind != LIST) || v.elems == null || v.elems.len() != 2)
				{
					self.set_errorf(arg.line, arg.col, "%s() between must be a 2-tuple (target_tag, other_tag)", fn_name);
					return EVAL_ERROR~;
				}
				Value* e0 = v.elems.get_ref(0);
				Value* e1 = v.elems.get_ref(1);
				if (e0.kind != STRING || e1.kind != STRING)
				{
					self.set_errorf(arg.line, arg.col, "%s() between elements must be tag strings", fn_name);
					return EVAL_ERROR~;
				}
				seam_record_set(&rec, "target_tag", val_str(e0.str, a), a);
				seam_record_set(&rec, "other_tag", val_str(e1.str, a), a);
			case "on":
			case "target_tag":
				if (v.kind != STRING)
				{
					self.set_errorf(arg.line, arg.col, "%s() %s must be a tag string", fn_name, arg.name);
					return EVAL_ERROR~;
				}
				seam_record_set(&rec, "target_tag", val_str(v.str, a), a);
			case "other":
			case "other_tag":
				if (v.kind != STRING)
				{
					self.set_errorf(arg.line, arg.col, "%s() %s must be a tag string", fn_name, arg.name);
					return EVAL_ERROR~;
				}
				seam_record_set(&rec, "other_tag", val_str(v.str, a), a);
			case "both_sides":
				if (kind != BLEND && kind != SHADE)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument 'both_sides' for '%s'", fn_name);
					return EVAL_ERROR~;
				}
				seam_record_set(&rec, "both_sides", val_bool(self.expect_bool(&v, arg.line, arg.col, fn_name)!), a);
			case "reach":
			case "climb":
			case "angle_scale":
			case "lee":
			case "windward":
			case "overhang":
			case "noise_freq":
			case "strength":
			case "min_up":
			case "shelter":
			case "edge_len":
				double n = self.expect_num(&v, arg.line, arg.col, arg.name)!;
				if (!math::is_finite(n))
				{
					self.set_errorf(arg.line, arg.col, "%s() %s must be finite", fn_name, arg.name);
					return EVAL_ERROR~;
				}
				seam_record_set(&rec, arg.name, val_num(n), a);
			case "noise":
			case "noise_amp":
				double n = self.expect_num(&v, arg.line, arg.col, arg.name)!;
				seam_record_set(&rec, "noise_amp", val_num(math::clamp(n, 0.0, 1.0)), a);
			case "wet":
				if (kind != BLEND)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument 'wet' for '%s'", fn_name);
					return EVAL_ERROR~;
				}
				double n = self.expect_num(&v, arg.line, arg.col, arg.name)!;
				seam_record_set(&rec, "wet", val_num(math::clamp(n, 0.0, 1.0)), a);
			case "shade":
				if (kind != SHADE)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument 'shade' for '%s'", fn_name);
					return EVAL_ERROR~;
				}
				double n = self.expect_num(&v, arg.line, arg.col, arg.name)!;
				seam_record_set(&rec, "shade", val_num(math::clamp(n, 0.0, 1.0)), a);
			case "color":
				if (kind != SHADE)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument 'color' for '%s'", fn_name);
					return EVAL_ERROR~;
				}
				Vec4f col = self.expect_color(&v, arg.line, arg.col, "seam_shade color")!;
				Value tup = val_seq(TUPLE, a, 4);
				tup.elems.push(val_num((double)col.x));
				tup.elems.push(val_num((double)col.y));
				tup.elems.push(val_num((double)col.z));
				tup.elems.push(val_num((double)col.w));
				seam_record_set(&rec, "color", tup, a);
			case "height":
				if (kind != DRIFT && kind != CONFORM)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument 'height' for '%s'", fn_name);
					return EVAL_ERROR~;
				}
				double n = self.expect_num(&v, arg.line, arg.col, arg.name)!;
				if (!math::is_finite(n) || n < 0.0)
				{
					self.set_errorf(arg.line, arg.col, "%s() height must be finite and >= 0", fn_name);
					return EVAL_ERROR~;
				}
				seam_record_set(&rec, "height", val_num(n), a);
			case "round":
				if (kind != DRIFT && kind != JOIN)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument 'round' for '%s'", fn_name);
					return EVAL_ERROR~;
				}
				double n = self.expect_num(&v, arg.line, arg.col, arg.name)!;
				seam_record_set(&rec, "round", val_num(math::clamp(n, 0.0, 1.0)), a);
			case "tuck":
				if (kind != DRIFT && kind != CAP)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument 'tuck' for '%s'", fn_name);
					return EVAL_ERROR~;
				}
				double n = self.expect_num(&v, arg.line, arg.col, arg.name)!;
				if (!math::is_finite(n) || n < 0.0)
				{
					self.set_errorf(arg.line, arg.col, "%s() tuck must be finite and >= 0", fn_name);
					return EVAL_ERROR~;
				}
				seam_record_set(&rec, "tuck", val_num(n), a);
			case "profile_segs":
				if (kind != DRIFT)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument 'profile_segs' for '%s'", fn_name);
					return EVAL_ERROR~;
				}
				int ps = self.expect_int(&v, arg.line, arg.col, "profile_segs")!;
				seam_record_set(&rec, "profile_segs", val_num((double)math::clamp(ps, 1, 12)), a);
			case "thick":
				if (kind != CAP)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument 'thick' for '%s'", fn_name);
					return EVAL_ERROR~;
				}
				double n = self.expect_num(&v, arg.line, arg.col, arg.name)!;
				if (!math::is_finite(n) || n < 0.0)
				{
					self.set_errorf(arg.line, arg.col, "%s() thick must be finite and >= 0", fn_name);
					return EVAL_ERROR~;
				}
				seam_record_set(&rec, "thick", val_num(n), a);
			case "clump":
				if (kind != CAP)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument 'clump' for '%s'", fn_name);
					return EVAL_ERROR~;
				}
				double n = self.expect_num(&v, arg.line, arg.col, arg.name)!;
				if (!math::is_finite(n) || n <= 0.0)
				{
					self.set_errorf(arg.line, arg.col, "%s() clump must be > 0", fn_name);
					return EVAL_ERROR~;
				}
				seam_record_set(&rec, "clump", val_num(n), a);
			case "fray":
			case "threshold":
			case "foot":
				if (kind != CAP)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, fn_name);
					return EVAL_ERROR~;
				}
				double n = self.expect_num(&v, arg.line, arg.col, arg.name)!;
				seam_record_set(&rec, arg.name, val_num(math::clamp(n, 0.0, 1.0)), a);
			case "scour":
				if (kind != CONFORM)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument 'scour' for '%s'", fn_name);
					return EVAL_ERROR~;
				}
				double n = self.expect_num(&v, arg.line, arg.col, arg.name)!;
				seam_record_set(&rec, "scour", val_num(math::clamp(n, 0.0, 1.0)), a);
			case "tail":
				if (kind != CONFORM)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument 'tail' for '%s'", fn_name);
					return EVAL_ERROR~;
				}
				double n = self.expect_num(&v, arg.line, arg.col, arg.name)!;
				if (!math::is_finite(n) || n <= 0.0)
				{
					self.set_errorf(arg.line, arg.col, "%s() tail must be > 0", fn_name);
					return EVAL_ERROR~;
				}
				seam_record_set(&rec, "tail", val_num(n), a);
			case "items":
				if (kind != LITTER)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument 'items' for '%s'", fn_name);
					return EVAL_ERROR~;
				}
				Value plist = val_seq(LIST, a, 4);
				defer catch plist.free();
				if (v.kind == LIST || v.kind == TUPLE)
				{
					if (v.elems == null || v.elems.len() == 0)
					{
						self.set_error(arg.line, arg.col, "seam_litter() items must not be empty");
						return EVAL_ERROR~;
					}
					foreach (&el : *v.elems)
					{
						mesh::ProtoId pid = self.intern_seam_litter_item(el, arg.line, arg.col)!;
						plist.elems.push(val_num((double)pid));
					}
				}
				else
				{
					mesh::ProtoId pid = self.intern_seam_litter_item(&v, arg.line, arg.col)!;
					plist.elems.push(val_num((double)pid));
				}
				seam_record_set(&rec, "proto_ids", plist, a);
			case "density":
			case "min_dist":
			case "lean":
			case "lee_bias":
			case "patch":
			case "lift":
				if (kind != LITTER)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, fn_name);
					return EVAL_ERROR~;
				}
				double n = self.expect_num(&v, arg.line, arg.col, arg.name)!;
				if (!math::is_finite(n) || n < 0.0)
				{
					self.set_errorf(arg.line, arg.col, "%s() %s must be finite and >= 0", fn_name, arg.name);
					return EVAL_ERROR~;
				}
				seam_record_set(&rec, arg.name, val_num(n), a);
			case "scale":
				if (kind != LITTER)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument 'scale' for '%s'", fn_name);
					return EVAL_ERROR~;
				}
				if (v.kind == NUMBER)
				{
					double s = self.expect_num(&v, arg.line, arg.col, "seam_litter scale")!;
					if (s <= 0.0)
					{
						self.set_error(arg.line, arg.col, "seam_litter() scale must be > 0");
						return EVAL_ERROR~;
					}
					seam_record_set(&rec, "scale_min", val_num(s), a);
					seam_record_set(&rec, "scale_max", val_num(s), a);
				}
				else if ((v.kind == TUPLE || v.kind == LIST) && v.elems != null && v.elems.len() == 2)
				{
					double s0 = self.expect_num(v.elems.get_ref(0), arg.line, arg.col, "seam_litter scale_min")!;
					double s1 = self.expect_num(v.elems.get_ref(1), arg.line, arg.col, "seam_litter scale_max")!;
					if (s0 <= 0.0 || s1 < s0)
					{
						self.set_error(arg.line, arg.col, "seam_litter() scale range requires 0 < min <= max");
						return EVAL_ERROR~;
					}
					seam_record_set(&rec, "scale_min", val_num(s0), a);
					seam_record_set(&rec, "scale_max", val_num(s1), a);
				}
				else
				{
					self.set_error(arg.line, arg.col, "seam_litter() scale must be a positive number or (min, max) tuple");
					return EVAL_ERROR~;
				}
			case "max_count":
				if (kind != LITTER)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument 'max_count' for '%s'", fn_name);
					return EVAL_ERROR~;
				}
				int mc = self.expect_int(&v, arg.line, arg.col, "max_count")!;
				if (mc < 0)
				{
					self.set_error(arg.line, arg.col, "seam_litter() max_count must be >= 0");
					return EVAL_ERROR~;
				}
				seam_record_set(&rec, "max_count", val_num((double)mc), a);
			case "k":
				if (kind != JOIN)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument 'k' for '%s'", fn_name);
					return EVAL_ERROR~;
				}
				double n = self.expect_num(&v, arg.line, arg.col, "k")!;
				if (!math::is_finite(n) || n < 0.0)
				{
					self.set_error(arg.line, arg.col, "seam_join() k must be finite and >= 0");
					return EVAL_ERROR~;
				}
				seam_record_set(&rec, "join_k", val_num(n), a);
			case "res":
				if (kind != JOIN)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument 'res' for '%s'", fn_name);
					return EVAL_ERROR~;
				}
				int r = self.expect_int(&v, arg.line, arg.col, "res")!;
				if (r < 12 || r > 128)
				{
					self.set_error(arg.line, arg.col, "seam_join() res must be in 12..128");
					return EVAL_ERROR~;
				}
				seam_record_set(&rec, "join_res", val_num((double)r), a);
			case "voxel_size":
				if (kind != JOIN)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument 'voxel_size' for '%s'", fn_name);
					return EVAL_ERROR~;
				}
				double vs = self.expect_num(&v, arg.line, arg.col, "voxel_size")!;
				if (!math::is_finite(vs) || vs < 0.0)
				{
					self.set_error(arg.line, arg.col, "seam_join() voxel_size must be finite and >= 0");
					return EVAL_ERROR~;
				}
				seam_record_set(&rec, "join_voxel_size", val_num(vs), a);
			case "smooth_iters":
				if (kind != JOIN)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument 'smooth_iters' for '%s'", fn_name);
					return EVAL_ERROR~;
				}
				int si = self.expect_int(&v, arg.line, arg.col, "smooth_iters")!;
				if (si < 0 || si > mesh::MAX_REMESH_SMOOTH_ITERS)
				{
					self.set_errorf(arg.line, arg.col, "seam_join() smooth_iters must be in 0..%d", mesh::MAX_REMESH_SMOOTH_ITERS);
					return EVAL_ERROR~;
				}
				seam_record_set(&rec, "join_smooth_iters", val_num((double)si), a);
			case "material":
			case "mat":
				if (kind != DRIFT && kind != CAP && kind != JOIN)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, fn_name);
					return EVAL_ERROR~;
				}
				MatId mid = self.resolve_material_slot_arg(&v, arg.line, arg.col, fn_name)!;
				seam_record_set(&rec, "material", val_num((double)mid), a);
			case "tag":
			case "deposit_tag":
				if (kind != DRIFT && kind != CAP && kind != JOIN)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, fn_name);
					return EVAL_ERROR~;
				}
				if (v.kind != STRING || v.str.len == 0)
				{
					self.set_errorf(arg.line, arg.col, "%s() %s must be a non-empty string", fn_name, arg.name);
					return EVAL_ERROR~;
				}
				seam_record_set(&rec, "deposit_tag", val_str(v.str, a), a);
			case "name":
			case "deposit_name":
				if (kind != DRIFT && kind != CAP && kind != LITTER && kind != JOIN)
				{
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, fn_name);
					return EVAL_ERROR~;
				}
				if (v.kind != STRING || v.str.len == 0)
				{
					self.set_errorf(arg.line, arg.col, "%s() %s must be a non-empty string", fn_name, arg.name);
					return EVAL_ERROR~;
				}
				seam_record_set(&rec, "deposit_name", val_str(v.str, a), a);
			case "seed":
				long sv = self.expect_long(&v, arg.line, arg.col, "seed")!;
				seam_record_set(&rec, "seed", val_num((double)sv), a);
			case "max_tris":
				int mt = self.expect_int(&v, arg.line, arg.col, "max_tris")!;
				if (mt < 0)
				{
					self.set_errorf(arg.line, arg.col, "%s() max_tris must be >= 0", fn_name);
					return EVAL_ERROR~;
				}
				seam_record_set(&rec, "max_tris", val_num((double)mt), a);
			case "blur":
				int bl = self.expect_int(&v, arg.line, arg.col, "blur")!;
				seam_record_set(&rec, "blur", val_num((double)bl), a);
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, fn_name);
				return EVAL_ERROR~;
		}
	}

	Value out = rec;
	rec = {};
	return out;
}

fn mesh::SeamArea? EvalCtx.parse_seam_area_arg(&self, Program* prog, ExprId eid, sz line, sz col)
{
	Expr* ae = prog.expr(eid);
	if (ae.kind == IDENT && ae.text == "all")
	{
		return { .kind = mesh::SeamAreaKind.ALL };
	}

	Value v = self.eval_expr(prog, eid)!;
	defer v.free();
	switch (v.kind)
	{
		case STRING:
			if (v.str.to_lower_tcopy() == "all") return { .kind = mesh::SeamAreaKind.ALL };
			self.set_error(line, col, "apply_seams() area string must be 'all'");
			return EVAL_ERROR~;
		case FACE_SELECTOR:
			if (v.face_sel.kind == ALL) return { .kind = mesh::SeamAreaKind.ALL };
			if (v.face_sel.kind == BY_BOX) return { .kind = mesh::SeamAreaKind.BOX, .box = v.face_sel.box };
			self.set_error(line, col, "apply_seams() area selector must be 'all' or by_box(...)");
			return EVAL_ERROR~;
		case TUPLE:
		case LIST:
			if (v.elems == null || v.elems.len() != 2)
			{
				self.set_error(line, col, "apply_seams() box area tuple must be ((min_x, min_y, min_z), (max_x, max_y, max_z))");
				return EVAL_ERROR~;
			}
			Vec3d bmin = self.expect_vec3(v.elems.get_ref(0), line, col, "area.min")!;
			Vec3d bmax = self.expect_vec3(v.elems.get_ref(1), line, col, "area.max")!;
			Aabb3d box;
			box.expand(bmin);
			box.expand(bmax);
			return { .kind = mesh::SeamAreaKind.BOX, .box = box };
		case RECORD:
			Value* kv = seam_record_find(&v, "kind");
			String kind = (kv != null && kv.kind == STRING) ? kv.str.to_lower_tcopy() : "box";
			switch (kind)
			{
				case "all":
					return { .kind = mesh::SeamAreaKind.ALL };
				case "box":
					Value* mn = seam_record_find(&v, "min");
					Value* mx = seam_record_find(&v, "max");
					if (mn == null || mx == null)
					{
						self.set_error(line, col, "apply_seams() box area record requires 'min' and 'max'");
						return EVAL_ERROR~;
					}
					Aabb3d box;
					box.expand(self.expect_vec3(mn, line, col, "area.min")!);
					box.expand(self.expect_vec3(mx, line, col, "area.max")!);
					return { .kind = mesh::SeamAreaKind.BOX, .box = box };
				case "sphere":
					Value* cv = seam_record_find(&v, "center");
					Value* rv = seam_record_find(&v, "radius");
					if (cv == null || rv == null)
					{
						self.set_error(line, col, "apply_seams() sphere area record requires 'center' and 'radius'");
						return EVAL_ERROR~;
					}
					double r = self.expect_num(rv, line, col, "area.radius")!;
					if (r < 0.0)
					{
						self.set_error(line, col, "apply_seams() sphere radius must be >= 0");
						return EVAL_ERROR~;
					}
					return {
						.kind = mesh::SeamAreaKind.SPHERE,
						.center = self.expect_vec3(cv, line, col, "area.center")!,
						.radius = r,
					};
				case "cylinder":
					Value* cv = seam_record_find(&v, "center");
					Value* rv = seam_record_find(&v, "radius");
					if (cv == null || rv == null)
					{
						self.set_error(line, col, "apply_seams() cylinder area record requires 'center' and 'radius'");
						return EVAL_ERROR~;
					}
					double r = self.expect_num(rv, line, col, "area.radius")!;
					if (r < 0.0)
					{
						self.set_error(line, col, "apply_seams() cylinder radius must be >= 0");
						return EVAL_ERROR~;
					}
					Value* miny = seam_record_find(&v, "min_y");
					Value* maxy = seam_record_find(&v, "max_y");
					double lo = miny != null ? self.expect_num(miny, line, col, "area.min_y")! : 0.0;
					double hi = maxy != null ? self.expect_num(maxy, line, col, "area.max_y")! : 0.0;
					return {
						.kind = mesh::SeamAreaKind.CYLINDER,
						.center = self.expect_vec3(cv, line, col, "area.center")!,
						.radius = r,
						.min_y = lo,
						.max_y = hi,
					};
				default:
					self.set_errorf(line, col, "apply_seams() unknown area kind '%s'", kind);
					return EVAL_ERROR~;
			}
		default:
			self.set_error(line, col, "apply_seams() area must be all, by_box(...), a (min, max) tuple, or an area record");
			return EVAL_ERROR~;
	}
}

fn mesh::ProtoId? EvalCtx.intern_seam_litter_item(&self, Value* item, sz line, sz col)
{
	switch (item.kind)
	{
		case MESH:
			if (item.mesh == null || item.mesh.is_empty())
			{
				self.set_error(line, col, "seam_litter() mesh item must be non-empty");
				return EVAL_ERROR~;
			}
			return self.ev.scene.intern_mesh_prototype(item.mesh);
		case GROUP:
			if (item.group == null)
			{
				self.set_error(line, col, "seam_litter() group item must be non-null");
				return EVAL_ERROR~;
			}
			return self.ev.scene.intern_group_prototype(item.group);
		case STRING:
			if (try sp = self.ev.scene.find_part(item.str))
			{
				return self.ev.scene.intern_mesh_prototype(&sp.mesh, sp.name);
			}
			if (try sg = self.ev.scene.find_group(item.str))
			{
				return self.ev.scene.intern_group_prototype(&sg.group, sg.name);
			}
			self.set_errorf(line, col, "seam_litter(): item '%s' not found in scene", item.str);
			return EVAL_ERROR~;
		default:
			self.set_error(line, col, "seam_litter() items must be meshes, groups, or part/group name strings");
			return EVAL_ERROR~;
	}
}

fn mesh::SeamRule? EvalCtx.decode_seam_rule(&self, Value* rec, sz line, sz col)
{
	Value* marker = seam_record_find(rec, "_seam_rule");
	Value* kind_v = seam_record_find(rec, "kind");
	if (marker == null || marker.kind != BOOL || !marker.flag || kind_v == null || kind_v.kind != STRING)
	{
		self.set_error(line, col, "apply_seams() rules must be created by seam_blend, seam_shade, seam_drift, seam_cap, seam_conform, seam_litter, or seam_join");
		return EVAL_ERROR~;
	}

	String kind_s = kind_v.str.to_lower_tcopy();
	mesh::SeamRule rule;
	if (kind_s == "blend")
	{
		rule = mesh::default_seam_blend_rule();
	}
	else if (kind_s == "shade")
	{
		rule = mesh::default_seam_shade_rule();
	}
	else if (kind_s == "drift")
	{
		rule = mesh::default_seam_drift_rule();
	}
	else if (kind_s == "cap")
	{
		rule = mesh::default_seam_cap_rule();
	}
	else if (kind_s == "conform")
	{
		rule = mesh::default_seam_conform_rule();
	}
	else if (kind_s == "litter")
	{
		rule = mesh::default_seam_litter_rule();
	}
	else if (kind_s == "join")
	{
		rule = mesh::default_seam_join_rule();
	}
	else
	{
		self.set_errorf(line, col, "apply_seams() unsupported seam rule kind '%s'", kind_s);
		return EVAL_ERROR~;
	}

	Value* v;
	if ((v = seam_record_find(rec, "target_tag")) != null && v.kind == STRING) rule.target_tag = v.str.tcopy();
	if ((v = seam_record_find(rec, "other_tag")) != null && v.kind == STRING) rule.other_tag = v.str.tcopy();
	if ((v = seam_record_find(rec, "both_sides")) != null && v.kind == BOOL) rule.both_sides = v.flag;
	if ((v = seam_record_find(rec, "reach")) != null && v.kind == NUMBER) rule.reach = v.num;
	if ((v = seam_record_find(rec, "climb")) != null && v.kind == NUMBER) rule.climb = v.num;
	if ((v = seam_record_find(rec, "angle_scale")) != null && v.kind == NUMBER) rule.angle_scale = v.num;
	if ((v = seam_record_find(rec, "lee")) != null && v.kind == NUMBER) rule.lee = v.num;
	if ((v = seam_record_find(rec, "windward")) != null && v.kind == NUMBER) rule.windward = v.num;
	if ((v = seam_record_find(rec, "overhang")) != null && v.kind == NUMBER) rule.overhang = v.num;
	if ((v = seam_record_find(rec, "noise_amp")) != null && v.kind == NUMBER) rule.noise_amp = v.num;
	if ((v = seam_record_find(rec, "noise_freq")) != null && v.kind == NUMBER) rule.noise_freq = v.num;
	if ((v = seam_record_find(rec, "seed")) != null && v.kind == NUMBER)
	{
		long sv = (long)v.num;
		rule.seed = (uint)((ulong)sv ^ ((ulong)sv >> 32));
	}
	if ((v = seam_record_find(rec, "strength")) != null && v.kind == NUMBER) rule.strength = v.num;
	if ((v = seam_record_find(rec, "wet")) != null && v.kind == NUMBER) rule.wet = v.num;
	if ((v = seam_record_find(rec, "shade")) != null && v.kind == NUMBER) rule.shade = v.num;
	if ((v = seam_record_find(rec, "min_up")) != null && v.kind == NUMBER) rule.min_up = v.num;
	if ((v = seam_record_find(rec, "shelter")) != null && v.kind == NUMBER) rule.shelter = v.num;
	if ((v = seam_record_find(rec, "edge_len")) != null && v.kind == NUMBER) rule.edge_len = v.num;
	if ((v = seam_record_find(rec, "max_tris")) != null && v.kind == NUMBER) rule.max_tris = (sz)math::max(v.num, 0.0);
	if ((v = seam_record_find(rec, "blur")) != null && v.kind == NUMBER) rule.blur = (int)v.num;
	if ((v = seam_record_find(rec, "height")) != null && v.kind == NUMBER) rule.height = v.num;
	if ((v = seam_record_find(rec, "round")) != null && v.kind == NUMBER) rule.round = v.num;
	if ((v = seam_record_find(rec, "tuck")) != null && v.kind == NUMBER) rule.tuck = v.num;
	if ((v = seam_record_find(rec, "profile_segs")) != null && v.kind == NUMBER) rule.profile_segs = (int)v.num;
	if ((v = seam_record_find(rec, "thick")) != null && v.kind == NUMBER) rule.thick = v.num;
	if ((v = seam_record_find(rec, "clump")) != null && v.kind == NUMBER) rule.clump = v.num;
	if ((v = seam_record_find(rec, "fray")) != null && v.kind == NUMBER) rule.fray = v.num;
	if ((v = seam_record_find(rec, "threshold")) != null && v.kind == NUMBER) rule.threshold = v.num;
	if ((v = seam_record_find(rec, "foot")) != null && v.kind == NUMBER) rule.foot = v.num;
	if ((v = seam_record_find(rec, "scour")) != null && v.kind == NUMBER) rule.scour = v.num;
	if ((v = seam_record_find(rec, "tail")) != null && v.kind == NUMBER) rule.tail = v.num;
	if ((v = seam_record_find(rec, "material")) != null && v.kind == NUMBER) rule.material = (MatId)(long)v.num;
	if ((v = seam_record_find(rec, "deposit_tag")) != null && v.kind == STRING) rule.deposit_tag = v.str.tcopy();
	if ((v = seam_record_find(rec, "deposit_name")) != null && v.kind == STRING) rule.deposit_name = v.str.tcopy();
	if ((v = seam_record_find(rec, "density")) != null && v.kind == NUMBER) rule.density = v.num;
	if ((v = seam_record_find(rec, "min_dist")) != null && v.kind == NUMBER) rule.min_dist = v.num;
	if ((v = seam_record_find(rec, "lean")) != null && v.kind == NUMBER) rule.lean = v.num;
	if ((v = seam_record_find(rec, "lee_bias")) != null && v.kind == NUMBER) rule.lee_bias = v.num;
	if ((v = seam_record_find(rec, "patch")) != null && v.kind == NUMBER) rule.patch = v.num;
	if ((v = seam_record_find(rec, "scale_min")) != null && v.kind == NUMBER) rule.scale_min = v.num;
	if ((v = seam_record_find(rec, "scale_max")) != null && v.kind == NUMBER) rule.scale_max = v.num;
	if ((v = seam_record_find(rec, "lift")) != null && v.kind == NUMBER) rule.lift = v.num;
	if ((v = seam_record_find(rec, "max_count")) != null && v.kind == NUMBER) rule.max_count = (sz)math::max(v.num, 0.0);
	if ((v = seam_record_find(rec, "join_k")) != null && v.kind == NUMBER) rule.join_k = v.num;
	if ((v = seam_record_find(rec, "join_res")) != null && v.kind == NUMBER) rule.join_res = (int)v.num;
	if ((v = seam_record_find(rec, "join_voxel_size")) != null && v.kind == NUMBER) rule.join_voxel_size = v.num;
	if ((v = seam_record_find(rec, "join_smooth_iters")) != null && v.kind == NUMBER) rule.join_smooth_iters = (int)v.num;
	if ((v = seam_record_find(rec, "join_paint_seam")) != null && v.kind == BOOL) rule.join_paint_seam = v.flag;
	if ((v = seam_record_find(rec, "proto_ids")) != null && v.kind == LIST && v.elems != null && v.elems.len() > 0)
	{
		mesh::ProtoId[] pids = alloc::new_array(tmem, mesh::ProtoId, v.elems.len());
		foreach (i, &el : *v.elems) pids[i] = (mesh::ProtoId)(long)el.num;
		rule.litter_protos = pids;
	}
	if ((v = seam_record_find(rec, "channel")) != null && v.kind == STRING)
	{
		switch (v.str.to_lower_tcopy())
		{
			case "r":    rule.channel = mesh::VColorChannel.R;
			case "g":    rule.channel = mesh::VColorChannel.G;
			case "b":    rule.channel = mesh::VColorChannel.B;
			case "a":    rule.channel = mesh::VColorChannel.A;
			case "rgba": rule.channel = mesh::VColorChannel.RGBA;
			default: break;
		}
	}
	if ((v = seam_record_find(rec, "blend")) != null && v.kind == STRING)
	{
		switch (v.str.to_lower_tcopy())
		{
			case "replace": rule.blend = mesh::VColorBlend.REPLACE;
			case "max":     rule.blend = mesh::VColorBlend.MAX;
			case "add":     rule.blend = mesh::VColorBlend.ADD;
			case "mul":     rule.blend = mesh::VColorBlend.MUL;
			default: break;
		}
	}
	if ((v = seam_record_find(rec, "attr")) != null && v.kind == STRING)
	{
		switch (v.str.to_lower_tcopy())
		{
			case "auto":    rule.mask_attr = mesh::SeamMaskAttr.AUTO;
			case "color_0": rule.mask_attr = mesh::SeamMaskAttr.COLOR_0;
			case "color_1": rule.mask_attr = mesh::SeamMaskAttr.COLOR_1;
			default: break;
		}
	}
	if ((v = seam_record_find(rec, "color")) != null && (v.kind == TUPLE || v.kind == LIST) && v.elems != null && v.elems.len() == 4)
	{
		rule.color = {
			(float)v.elems.get_ref(0).num,
			(float)v.elems.get_ref(1).num,
			(float)v.elems.get_ref(2).num,
			(float)v.elems.get_ref(3).num,
		};
	}
	return rule;
}

fn Value? EvalCtx.eval_op_apply_seams(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	mesh::SeamApplyOpts opts;
	List {mesh::SeamRule} rules;
	rules.tinit();
	List {String} explicit_parts;
	explicit_parts.tinit();
	String[*] pos_names = { "rules" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "apply_seams")!;
		if (key == "area")
		{
			opts.area = self.parse_seam_area_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "rules":
				if (v.kind == RECORD)
				{
					rules.push(self.decode_seam_rule(&v, arg.line, arg.col)!);
				}
				else if ((v.kind == LIST || v.kind == TUPLE) && v.elems != null)
				{
					foreach (&el : *v.elems)
					{
						if ((el.kind == LIST || el.kind == TUPLE) && el.elems != null)
						{
							foreach (&sub : *el.elems)
							{
								rules.push(self.decode_seam_rule(sub, arg.line, arg.col)!);
							}
						}
						else
						{
							rules.push(self.decode_seam_rule(el, arg.line, arg.col)!);
						}
					}
				}
				else
				{
					self.set_error(arg.line, arg.col, "apply_seams() rules must be a seam rule or list of seam rules");
					return EVAL_ERROR~;
				}
			case "wind":
				Vec3d w = self.expect_vec3(&v, arg.line, arg.col, "apply_seams wind")!;
				double xz_sq = w.x * w.x + w.z * w.z;
				opts.wind = xz_sq > 1e-12 ? (Vec3d){ w.x / math::sqrt(xz_sq), 0.0, w.z / math::sqrt(xz_sq) } : (Vec3d){ 0.0, 0.0, 0.0 };
			case "parts":
				if (piped != null)
				{
					self.set_error(arg.line, arg.col, "apply_seams() 'parts' is only valid for scene-level calls");
					return EVAL_ERROR~;
				}
				if ((v.kind != LIST && v.kind != TUPLE) || v.elems == null)
				{
					self.set_error(arg.line, arg.col, "apply_seams() parts must be a list of part or group name strings");
					return EVAL_ERROR~;
				}
				foreach (&el : *v.elems)
				{
					if (el.kind != STRING || el.str.len == 0)
					{
						self.set_error(arg.line, arg.col, "apply_seams() parts elements must be non-empty strings");
						return EVAL_ERROR~;
					}
					explicit_parts.push(el.str.tcopy());
				}
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'apply_seams'", arg.name);
				return EVAL_ERROR~;
		}
	}

	opts.rules = rules.array_view();
	if (piped != null)
	{
		if (piped.kind != MESH && piped.kind != GROUP)
		{
			self.set_error(e.line, e.col, "apply_seams() pipe target must be a mesh or group");
			return EVAL_ERROR~;
		}
		Value target = *piped;
		*piped = {};
		defer target.free();

		if (target.kind == GROUP)
		{
			(void)mesh::apply_seams_to_group(target.group, kmath::mat4d_identity(), &self.ev.scene, null, opts);
		}
		else
		{
			mesh::SceneContactField field;
			field.init(tmem);
			defer field.free();
			double pad = 1.0;
			foreach (&r : opts.rules)
			{
				double rp = math::max(r.reach, 0.0) * (1.0 + math::max(r.climb, 0.0)) * 2.5;
				if (rp > pad) pad = rp;
			}
			int self_id = field.add_polymesh(target.mesh, kmath::mat4d_identity(), opts.area, pad);
			field.add_scene(&self.ev.scene, opts.area, pad);
			field.build();
			(void)mesh::apply_seams_to_mesh(target.mesh, &field, opts, self_id);
		}

		Value out = target;
		target = {};
		return out;
	}

	List {String} mod_parts;
	mod_parts.tinit();
	(void)mesh::apply_seams_to_scene(&self.ev.scene, opts, explicit_parts.array_view(), &mod_parts);
	foreach (pname : mod_parts) result_add_modified_part(self.res, pname);
	return val_none();
}

fn Value? EvalCtx.eval_seam_builtin(&self, Program* prog, Expr e, String callee, CallArg[] args, Value* piped)
{
	switch (callee)
	{
		case "seam_blend":   return self.eval_seam_rule_ctor(prog, e, callee, mesh::SeamRuleKind.BLEND, args, piped);
		case "seam_shade":   return self.eval_seam_rule_ctor(prog, e, callee, mesh::SeamRuleKind.SHADE, args, piped);
		case "seam_drift":   return self.eval_seam_rule_ctor(prog, e, callee, mesh::SeamRuleKind.DRIFT, args, piped);
		case "seam_cap":     return self.eval_seam_rule_ctor(prog, e, callee, mesh::SeamRuleKind.CAP, args, piped);
		case "seam_conform": return self.eval_seam_rule_ctor(prog, e, callee, mesh::SeamRuleKind.CONFORM, args, piped);
		case "seam_litter":  return self.eval_seam_rule_ctor(prog, e, callee, mesh::SeamRuleKind.LITTER, args, piped);
		case "seam_join":    return self.eval_seam_rule_ctor(prog, e, callee, mesh::SeamRuleKind.JOIN, args, piped);
		case "apply_seams":  return self.eval_op_apply_seams(prog, e, args, piped);
		default:
			self.set_errorf(e.line, e.col, "Unknown seam builtin '%s'", callee);
			return EVAL_ERROR~;
	}
}


