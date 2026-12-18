<*
 Evaluator builtins for `.kiln` Geo-Pipe: procedural curve generators, curve modifiers,
 oriented point-frame clouds, surface scattering, filtering, snapping, and instanced/merged placement.
*>
module kiln::lang;

import std::collections::list;
import std::math;
import kiln::kmath;
import kiln::mesh;

// --- PointFrame <-> Value conversion ---

fn void record_push(Value* rec, String key, Value val, Allocator allocator) @local
{
	rec.fields.push({
		.key = dup_owned_str(key, allocator),
		.val = val,
	});
}

fn Value val_quat_tuple(Vec4d q, Allocator allocator) @local
{
	Value tup = val_seq(TUPLE, allocator, 4);
	tup.elems.push(val_num(q.x));
	tup.elems.push(val_num(q.y));
	tup.elems.push(val_num(q.z));
	tup.elems.push(val_num(q.w));
	return tup;
}

fn Value val_color_tuple(Vec4f c, Allocator allocator) @local
{
	Value tup = val_seq(TUPLE, allocator, 4);
	tup.elems.push(val_num((double)c.x));
	tup.elems.push(val_num((double)c.y));
	tup.elems.push(val_num((double)c.z));
	tup.elems.push(val_num((double)c.w));
	return tup;
}

fn Value point_frame_to_value(mesh::PointFrame pf, Allocator allocator) @local
{
	Value rec = val_record(allocator, pf.has_color ? 10 : 9);
	record_push(&rec, "pos", val_vec3_tuple(pf.pos, allocator), allocator);
	record_push(&rec, "rot", val_vec3_tuple(pf.euler_deg, allocator), allocator);
	record_push(&rec, "quat", val_quat_tuple(pf.quat, allocator), allocator);
	record_push(&rec, "scale", val_vec3_tuple(pf.scale, allocator), allocator);
	record_push(&rec, "normal", val_vec3_tuple(pf.normal, allocator), allocator);
	record_push(&rec, "tangent", val_vec3_tuple(pf.tangent, allocator), allocator);
	record_push(&rec, "u", val_num(pf.u), allocator);
	record_push(&rec, "dist", val_num(pf.dist), allocator);
	record_push(&rec, "index", val_num((double)pf.index), allocator);
	if (pf.has_color)
	{
		record_push(&rec, "color", val_color_tuple(pf.color, allocator), allocator);
	}
	return rec;
}

fn Value point_frames_to_list(mesh::PointFrame[] pts, Allocator allocator) @local
{
	Value out = val_seq(LIST, allocator, pts.len);
	foreach (pf : pts)
	{
		out.elems.push(point_frame_to_value(pf, allocator));
	}
	return out;
}

fn Value vec3_list_to_value(Vec3d[] pts, Allocator allocator) @local
{
	Value out = val_seq(LIST, allocator, pts.len);
	foreach (p : pts)
	{
		out.elems.push(val_vec3_tuple(p, allocator));
	}
	return out;
}

fn mesh::PointFrame? EvalCtx.value_to_point_frame(&self, Value* v, int idx, sz line, sz col, String what)
{
	if (v.kind == TUPLE || v.kind == LIST)
	{
		Vec3d p = self.expect_vec3(v, line, col, what)!;
		return mesh::point_frame_from_axes(p, { 0.0, 1.0, 0.0 }, { 0.0, 0.0, 1.0 }, 0.0, 0.0, idx);
	}
	if (v.kind != RECORD)
	{
		self.set_errorf(line, col, "%s elements must be (x, y, z) tuples or PointFrame records", what);
		return EVAL_ERROR~;
	}

	mesh::PointFrame pf = mesh::point_frame_from_axes(
		{ 0.0, 0.0, 0.0 },
		{ 0.0, 1.0, 0.0 },
		{ 0.0, 0.0, 1.0 },
		0.0,
		0.0,
		idx);
	bool has_quat = false;
	bool has_rot = false;
	bool has_normal = false;
	bool has_tangent = false;

	if (v.fields != null)
	{
		foreach (&f : *v.fields)
		{
			switch (f.key)
			{
				case "pos": case "position": case "t":
					pf.pos = self.expect_vec3(&f.val, line, col, what)!;
				case "quat": case "q":
					pf.quat = self.expect_quat(&f.val, line, col, what)!;
					has_quat = true;
				case "rot": case "rotation": case "r":
					Vec3d r = self.expect_vec3(&f.val, line, col, what)!;
					pf.euler_deg = r;
					if (!has_quat) pf.quat = kmath::quat_from_euler_deg(r);
					has_rot = true;
				case "scale": case "s":
					pf.scale = self.parse_instance_scale_value(&f.val, line, col)!;
				case "normal":
					Vec3d n = kmath::vec3d_safe_norm(self.expect_vec3(&f.val, line, col, what)!);
					if (n.dot(n) > 0.5)
					{
						pf.normal = n;
						has_normal = true;
					}
				case "tangent":
					Vec3d tg = kmath::vec3d_safe_norm(self.expect_vec3(&f.val, line, col, what)!);
					if (tg.dot(tg) > 0.5)
					{
						pf.tangent = tg;
						has_tangent = true;
					}
				case "u":
					pf.u = self.expect_num(&f.val, line, col, what)!;
				case "dist":
					pf.dist = self.expect_num(&f.val, line, col, what)!;
				case "index":
					pf.index = self.expect_int(&f.val, line, col, what)!;
				case "color": case "tint": case "c":
					pf.color = self.expect_color(&f.val, line, col, what)!;
					pf.has_color = true;
				case "radius":
					// Optional curve radius metadata ignored for point frames.
					continue;
				default:
					continue;
			}
		}
	}

	if (has_quat)
	{
		pf.euler_deg = kmath::quat_to_euler_deg(pf.quat);
		if (!has_normal) pf.normal = kmath::vec3d_safe_norm(kmath::quat_rotate_vec3d(pf.quat, { 0.0, 1.0, 0.0 }));
		if (!has_tangent) pf.tangent = kmath::vec3d_safe_norm(kmath::quat_rotate_vec3d(pf.quat, { 0.0, 0.0, 1.0 }));
	}
	else if (has_rot)
	{
		if (!has_normal) pf.normal = kmath::vec3d_safe_norm(kmath::quat_rotate_vec3d(pf.quat, { 0.0, 1.0, 0.0 }));
		if (!has_tangent) pf.tangent = kmath::vec3d_safe_norm(kmath::quat_rotate_vec3d(pf.quat, { 0.0, 0.0, 1.0 }));
	}
	else if (has_normal || has_tangent)
	{
		mesh::PointFrame rebuilt = mesh::point_frame_from_axes(pf.pos, pf.normal, pf.tangent, pf.u, pf.dist, pf.index);
		pf.quat = rebuilt.quat;
		pf.euler_deg = rebuilt.euler_deg;
		pf.normal = rebuilt.normal;
		pf.tangent = rebuilt.tangent;
	}
	return pf;
}

fn void? EvalCtx.expect_point_frame_list(
	&self,
	Value* v,
	sz line,
	sz col,
	String what,
	List {mesh::PointFrame}* out)
{
	if (v.kind != LIST && v.kind != TUPLE)
	{
		self.set_errorf(line, col, "%s must be a list of points or PointFrame records", what);
		return EVAL_ERROR~;
	}
	if (v.elems == null) return;
	out.reserve(v.elems.len());
	foreach (i, &el : *v.elems)
	{
		out.push(self.value_to_point_frame(el, (int)i, line, col, what)!);
	}
}

fn void? EvalCtx.extract_curve_points(
	&self,
	Value* v,
	sz line,
	sz col,
	String what,
	List {Vec3d}* out)
{
	if (v.kind != LIST && v.kind != TUPLE)
	{
		self.set_errorf(line, col, "%s must be a list of 3D points or PointFrame records", what);
		return EVAL_ERROR~;
	}
	if (v.elems == null) return;
	out.reserve(v.elems.len());
	foreach (i, &el : *v.elems)
	{
		if (el.kind == RECORD)
		{
			mesh::PointFrame pf = self.value_to_point_frame(el, (int)i, line, col, what)!;
			out.push(pf.pos);
		}
		else
		{
			out.push(self.expect_vec3(el, line, col, what)!);
		}
	}
}

fn bool is_curve_list_value(Value* v) @local
{
	if (v.kind != LIST || v.elems == null || v.elems.len() == 0) return false;
	Value* first = v.elems.get_ref(0);
	if (first.kind != LIST || first.elems == null) return false;
	if (first.elems.len() == 0) return true;
	Value* inner = first.elems.get_ref(0);
	return inner.kind == TUPLE || inner.kind == LIST || inner.kind == RECORD;
}

fn mesh::CurveAlignMode? EvalCtx.parse_curve_align_arg(&self, Program* prog, ExprId eid, sz line, sz col)
{
	Expr arg = prog.exprs[(sz)eid];
	String s;
	Value v;
	defer v.free();
	if (arg.kind == IDENT)
	{
		s = arg.name;
	}
	else
	{
		v = self.eval_expr(prog, eid)!;
		if (v.kind != STRING)
		{
			self.set_error(line, col, "align must be 'tangent', 'surface', or 'up'");
			return EVAL_ERROR~;
		}
		s = v.str;
	}
	switch (s)
	{
		case "tangent": case "path": case "frame": return TANGENT;
		case "surface": case "normal":             return SURFACE;
		case "up": case "world": case "vertical":  return UP;
		default:
			self.set_errorf(line, col, "Unknown align mode '%s' (expected 'tangent', 'surface', or 'up')", s);
			return EVAL_ERROR~;
	}
}

fn mesh::SnapMode? EvalCtx.parse_snap_mode_arg(&self, Program* prog, ExprId eid, sz line, sz col)
{
	Expr arg = prog.exprs[(sz)eid];
	String s;
	Value v;
	defer v.free();
	if (arg.kind == IDENT)
	{
		s = arg.name;
	}
	else
	{
		v = self.eval_expr(prog, eid)!;
		if (v.kind != STRING)
		{
			self.set_error(line, col, "snap_points mode must be 'nearest' or 'drop'");
			return EVAL_ERROR~;
		}
		s = v.str;
	}
	switch (s)
	{
		case "nearest": case "surface": case "closest": return NEAREST;
		case "drop": case "ray": case "raycast":        return DROP;
		default:
			self.set_errorf(line, col, "Unknown snap_points mode '%s' (expected 'nearest' or 'drop')", s);
			return EVAL_ERROR~;
	}
}

fn void? EvalCtx.expect_range_pair(
	&self,
	Value* v,
	sz line,
	sz col,
	String what,
	double* out_min,
	double* out_max)
{
	if (v.kind == NUMBER)
	{
		double x = self.expect_num(v, line, col, what)!;
		*out_min = x;
		*out_max = x;
		return;
	}
	if ((v.kind == TUPLE || v.kind == LIST) && v.elems != null && v.elems.len() == 2)
	{
		*out_min = self.expect_num(v.elems.get_ref(0), line, col, what)!;
		*out_max = self.expect_num(v.elems.get_ref(1), line, col, what)!;
		return;
	}
	self.set_errorf(line, col, "%s must be a number or (min, max) 2-tuple", what);
	return EVAL_ERROR~;
}

fn Vec3d? EvalCtx.expect_num_or_vec3(&self, Value* v, sz line, sz col, String what)
{
	if (v.kind == NUMBER)
	{
		double x = self.expect_num(v, line, col, what)!;
		return { x, x, x };
	}
	return self.expect_vec3(v, line, col, what);
}

// --- Dispatch entry ---

fn Value? EvalCtx.eval_geo_pipe_builtin(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	switch (e.call.callee)
	{
		case "curve_line":      return self.eval_geo_curve_line(prog, e, args, piped);
		case "curve_arc":       return self.eval_geo_curve_arc(prog, e, args, piped);
		case "curve_circle":    return self.eval_geo_curve_circle(prog, e, args, piped);
		case "curve_spiral":    return self.eval_geo_curve_spiral(prog, e, args, piped);
		case "curve_resample":  return self.eval_geo_curve_resample(prog, e, args, piped);
		case "curve_trim":      return self.eval_geo_curve_trim(prog, e, args, piped);
		case "curve_offset":    return self.eval_geo_curve_offset(prog, e, args, piped);
		case "curve_noise":     return self.eval_geo_curve_noise(prog, e, args, piped);
		case "curve_branch":    return self.eval_geo_curve_branch(prog, e, args, piped);
		case "curve_tube":      return self.eval_geo_curve_tube(prog, e, args, piped);
		case "sample_curve":    return self.eval_geo_sample_curve(prog, e, args, piped);
		case "scatter_surface": return self.eval_geo_scatter_surface(prog, e, args, piped);
		case "jitter_points":   return self.eval_geo_jitter_points(prog, e, args, piped);
		case "filter_points":   return self.eval_geo_filter_points(prog, e, args, piped);
		case "snap_points":     return self.eval_geo_snap_points(prog, e, args, piped);
		case "place":           return self.eval_geo_place(prog, e, args, piped);
		default:                return EVAL_ERROR~;
	}
}

// --- Curve Generators ---

fn Value? EvalCtx.eval_geo_curve_line(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	if (piped != null)
	{
		self.set_error(e.line, e.col, "'curve_line' cannot receive a piped target");
		return EVAL_ERROR~;
	}
	Vec3d a;
	Vec3d b;
	bool has_a = false;
	bool has_b = false;
	int segs = 8;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: a = self.expect_vec3(&v, arg.line, arg.col, "curve_line a")!; has_a = true;
				case 1: b = self.expect_vec3(&v, arg.line, arg.col, "curve_line b")!; has_b = true;
				case 2: segs = self.expect_int(&v, arg.line, arg.col, "curve_line segs")!;
				default:
					self.set_error(arg.line, arg.col, "curve_line() accepts (a, b, segs=8)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "a": case "start": a = self.expect_vec3(&v, arg.line, arg.col, "curve_line a")!; has_a = true;
				case "b": case "end":   b = self.expect_vec3(&v, arg.line, arg.col, "curve_line b")!; has_b = true;
				case "segs": case "segments": segs = self.expect_int(&v, arg.line, arg.col, "curve_line segs")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'curve_line'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}
	if (!has_a || !has_b)
	{
		self.set_error(e.line, e.col, "curve_line() requires start point 'a' and end point 'b'");
		return EVAL_ERROR~;
	}

	mesh::Vec3dList? pts = mesh::curve_line(a, b, segs, self.ev.allocator);
	if (catch pts)
	{
		self.set_error(e.line, e.col, "curve_line() requires distinct finite endpoints and segs in 1..2048");
		return EVAL_ERROR~;
	}
	defer pts.free();
	return vec3_list_to_value(pts.array_view(), self.ev.allocator);
}

fn Value? EvalCtx.eval_geo_curve_arc(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	if (piped != null)
	{
		self.set_error(e.line, e.col, "'curve_arc' cannot receive a piped target");
		return EVAL_ERROR~;
	}
	double r = 1.0;
	double start_deg = 0.0;
	double end_deg = 90.0;
	int segs = 16;
	Axis axis = Y;
	Vec3d center = { 0.0, 0.0, 0.0 };
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "axis")
		{
			axis = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: r = self.expect_num(&v, arg.line, arg.col, "curve_arc radius")!;
				case 1: start_deg = self.expect_num(&v, arg.line, arg.col, "curve_arc start")!;
				case 2: end_deg = self.expect_num(&v, arg.line, arg.col, "curve_arc end")!;
				case 3: segs = self.expect_int(&v, arg.line, arg.col, "curve_arc segs")!;
				default:
					self.set_error(arg.line, arg.col, "curve_arc() accepts (r=1, start=0, end=90, segs=16, axis=y, center=(0,0,0))");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "r": case "radius":         r = self.expect_num(&v, arg.line, arg.col, "curve_arc radius")!;
				case "start": case "start_deg":  start_deg = self.expect_num(&v, arg.line, arg.col, "curve_arc start")!;
				case "end": case "end_deg":      end_deg = self.expect_num(&v, arg.line, arg.col, "curve_arc end")!;
				case "segs": case "segments":    segs = self.expect_int(&v, arg.line, arg.col, "curve_arc segs")!;
				case "center":                   center = self.expect_vec3(&v, arg.line, arg.col, "curve_arc center")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'curve_arc'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	mesh::Vec3dList? pts = mesh::curve_arc(r, start_deg, end_deg, segs, axis, center, self.ev.allocator);
	if (catch pts)
	{
		self.set_error(e.line, e.col, "curve_arc() requires radius > 0, start != end, and segs in 1..2048");
		return EVAL_ERROR~;
	}
	defer pts.free();
	return vec3_list_to_value(pts.array_view(), self.ev.allocator);
}

fn Value? EvalCtx.eval_geo_curve_circle(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	if (piped != null)
	{
		self.set_error(e.line, e.col, "'curve_circle' cannot receive a piped target");
		return EVAL_ERROR~;
	}
	double r = 1.0;
	int segs = 24;
	Axis axis = Y;
	Vec3d center = { 0.0, 0.0, 0.0 };
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "axis")
		{
			axis = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: r = self.expect_num(&v, arg.line, arg.col, "curve_circle radius")!;
				case 1: segs = self.expect_int(&v, arg.line, arg.col, "curve_circle segs")!;
				default:
					self.set_error(arg.line, arg.col, "curve_circle() accepts (r=1, segs=24, axis=y, center=(0,0,0))");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "r": case "radius":      r = self.expect_num(&v, arg.line, arg.col, "curve_circle radius")!;
				case "segs": case "segments": segs = self.expect_int(&v, arg.line, arg.col, "curve_circle segs")!;
				case "center":                center = self.expect_vec3(&v, arg.line, arg.col, "curve_circle center")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'curve_circle'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	mesh::Vec3dList? pts = mesh::curve_circle(r, segs, axis, center, self.ev.allocator);
	if (catch pts)
	{
		self.set_error(e.line, e.col, "curve_circle() requires radius > 0 and segs in 3..2048");
		return EVAL_ERROR~;
	}
	defer pts.free();
	return vec3_list_to_value(pts.array_view(), self.ev.allocator);
}

fn Value? EvalCtx.eval_geo_curve_spiral(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	if (piped != null)
	{
		self.set_error(e.line, e.col, "'curve_spiral' cannot receive a piped target");
		return EVAL_ERROR~;
	}
	double r0 = 0.5;
	double r1 = 0.5;
	bool has_r1 = false;
	double h = 2.0;
	double turns = 2.0;
	int segs = 32;
	Axis axis = Y;
	Vec3d center = { 0.0, 0.0, 0.0 };
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "axis")
		{
			axis = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: r0 = self.expect_num(&v, arg.line, arg.col, "curve_spiral r0")!; if (!has_r1) r1 = r0;
				case 1: r1 = self.expect_num(&v, arg.line, arg.col, "curve_spiral r1")!; has_r1 = true;
				case 2: h = self.expect_num(&v, arg.line, arg.col, "curve_spiral h")!;
				case 3: turns = self.expect_num(&v, arg.line, arg.col, "curve_spiral turns")!;
				case 4: segs = self.expect_int(&v, arg.line, arg.col, "curve_spiral segs")!;
				default:
					self.set_error(arg.line, arg.col, "curve_spiral() accepts (r0=0.5, r1=r0, h=2, turns=2, segs=32, axis=y, center=(0,0,0))");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "r": case "radius":      r0 = self.expect_num(&v, arg.line, arg.col, "curve_spiral r")!; if (!has_r1) r1 = r0;
				case "r0":                    r0 = self.expect_num(&v, arg.line, arg.col, "curve_spiral r0")!; if (!has_r1) r1 = r0;
				case "r1":                    r1 = self.expect_num(&v, arg.line, arg.col, "curve_spiral r1")!; has_r1 = true;
				case "h": case "height":      h = self.expect_num(&v, arg.line, arg.col, "curve_spiral h")!;
				case "turns":                 turns = self.expect_num(&v, arg.line, arg.col, "curve_spiral turns")!;
				case "segs": case "segments": segs = self.expect_int(&v, arg.line, arg.col, "curve_spiral segs")!;
				case "center":                center = self.expect_vec3(&v, arg.line, arg.col, "curve_spiral center")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'curve_spiral'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	mesh::Vec3dList? pts = mesh::curve_spiral(r0, r1, h, turns, segs, axis, center, self.ev.allocator);
	if (catch pts)
	{
		self.set_error(e.line, e.col, "curve_spiral() requires valid radii, non-zero turns, and segs in 2..2048");
		return EVAL_ERROR~;
	}
	defer pts.free();
	return vec3_list_to_value(pts.array_view(), self.ev.allocator);
}

// --- Curve Modifiers ---

fn Value? EvalCtx.eval_geo_curve_resample(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	List {Vec3d} pts;
	pts.tinit(32);
	bool has_pts = false;
	if (piped != null)
	{
		self.extract_curve_points(piped, e.line, e.col, "curve_resample curve", &pts)!;
		has_pts = true;
	}

	int count = 0;
	double spacing = 0.0;
	bool closed = false;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			if (!has_pts && pos == 0)
			{
				self.extract_curve_points(&v, arg.line, arg.col, "curve_resample curve", &pts)!;
				has_pts = true;
			}
			else if ((piped != null && pos == 0) || (piped == null && pos == 1))
			{
				count = self.expect_int(&v, arg.line, arg.col, "curve_resample count")!;
			}
			else
			{
				self.set_error(arg.line, arg.col, "curve_resample() accepts (curve, count=0, spacing=0, closed=false)");
				return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "curve": case "pts": case "path":
					pts.clear();
					self.extract_curve_points(&v, arg.line, arg.col, "curve_resample curve", &pts)!;
					has_pts = true;
				case "count": case "segs": count = self.expect_int(&v, arg.line, arg.col, "curve_resample count")!;
				case "spacing":            spacing = self.expect_num(&v, arg.line, arg.col, "curve_resample spacing")!;
				case "closed":             closed = self.expect_bool(&v, arg.line, arg.col, "curve_resample closed")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'curve_resample'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}
	if (!has_pts)
	{
		self.set_error(e.line, e.col, "curve_resample() requires an input curve");
		return EVAL_ERROR~;
	}
	if (count == 0 && spacing <= 0.0) count = 16;

	mesh::Vec3dList? out = mesh::curve_resample(pts.array_view(), count, spacing, closed, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "curve_resample() requires >= 2 points (>= 3 closed) and valid count or spacing");
		return EVAL_ERROR~;
	}
	defer out.free();
	return vec3_list_to_value(out.array_view(), self.ev.allocator);
}

fn Value? EvalCtx.eval_geo_curve_trim(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	List {Vec3d} pts;
	pts.tinit(32);
	bool has_pts = false;
	if (piped != null)
	{
		self.extract_curve_points(piped, e.line, e.col, "curve_trim curve", &pts)!;
		has_pts = true;
	}

	double start_u = 0.0;
	double end_u = 1.0;
	bool closed = false;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			sz p_off = piped != null ? 1 : 0;
			switch (pos + p_off)
			{
				case 0:
					self.extract_curve_points(&v, arg.line, arg.col, "curve_trim curve", &pts)!;
					has_pts = true;
				case 1: start_u = self.expect_num(&v, arg.line, arg.col, "curve_trim start")!;
				case 2: end_u = self.expect_num(&v, arg.line, arg.col, "curve_trim end")!;
				default:
					self.set_error(arg.line, arg.col, "curve_trim() accepts (curve, start=0, end=1, closed=false)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "curve": case "pts": case "path":
					pts.clear();
					self.extract_curve_points(&v, arg.line, arg.col, "curve_trim curve", &pts)!;
					has_pts = true;
				case "start": case "start_u": start_u = self.expect_num(&v, arg.line, arg.col, "curve_trim start")!;
				case "end": case "end_u":     end_u = self.expect_num(&v, arg.line, arg.col, "curve_trim end")!;
				case "closed":                closed = self.expect_bool(&v, arg.line, arg.col, "curve_trim closed")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'curve_trim'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}
	if (!has_pts)
	{
		self.set_error(e.line, e.col, "curve_trim() requires an input curve");
		return EVAL_ERROR~;
	}

	mesh::Vec3dList? out = mesh::curve_trim(pts.array_view(), start_u, end_u, closed, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "curve_trim() requires valid curve and 0 <= start < end <= 1");
		return EVAL_ERROR~;
	}
	defer out.free();
	return vec3_list_to_value(out.array_view(), self.ev.allocator);
}

fn Value? EvalCtx.eval_geo_curve_offset(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	List {Vec3d} pts;
	pts.tinit(32);
	bool has_pts = false;
	if (piped != null)
	{
		self.extract_curve_points(piped, e.line, e.col, "curve_offset curve", &pts)!;
		has_pts = true;
	}

	double dist = 0.0;
	bool has_dist = false;
	Vec3d ref_up = { 0.0, 1.0, 0.0 };
	bool closed = false;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			sz p_off = piped != null ? 1 : 0;
			switch (pos + p_off)
			{
				case 0:
					self.extract_curve_points(&v, arg.line, arg.col, "curve_offset curve", &pts)!;
					has_pts = true;
				case 1:
					dist = self.expect_num(&v, arg.line, arg.col, "curve_offset dist")!;
					has_dist = true;
				default:
					self.set_error(arg.line, arg.col, "curve_offset() accepts (curve, dist, up=(0,1,0), closed=false)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "curve": case "pts": case "path":
					pts.clear();
					self.extract_curve_points(&v, arg.line, arg.col, "curve_offset curve", &pts)!;
					has_pts = true;
				case "dist": case "offset": case "d":
					dist = self.expect_num(&v, arg.line, arg.col, "curve_offset dist")!;
					has_dist = true;
				case "up": case "normal":
					ref_up = self.expect_vec3(&v, arg.line, arg.col, "curve_offset up")!;
				case "closed":
					closed = self.expect_bool(&v, arg.line, arg.col, "curve_offset closed")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'curve_offset'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}
	if (!has_pts || !has_dist)
	{
		self.set_error(e.line, e.col, "curve_offset() requires an input curve and offset distance");
		return EVAL_ERROR~;
	}

	mesh::Vec3dList? out = mesh::curve_offset(pts.array_view(), dist, ref_up, closed, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "curve_offset() requires valid curve, finite dist, and non-zero up vector");
		return EVAL_ERROR~;
	}
	defer out.free();
	return vec3_list_to_value(out.array_view(), self.ev.allocator);
}

fn Value? EvalCtx.eval_geo_curve_noise(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	List {Vec3d} pts;
	pts.tinit(32);
	bool has_pts = false;
	if (piped != null)
	{
		self.extract_curve_points(piped, e.line, e.col, "curve_noise curve", &pts)!;
		has_pts = true;
	}

	double amp = 0.05;
	double freq = 2.0;
	int octaves = 3;
	int seed = 0;
	double offset = 0.004;
	bool pin_ends = false;
	bool closed = false;
	Value target_val;
	defer target_val.free();
	bool has_target = false;
	sz target_line = e.line;
	sz target_col = e.col;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			sz p_off = piped != null ? 1 : 0;
			switch (pos + p_off)
			{
				case 0:
					self.extract_curve_points(&v, arg.line, arg.col, "curve_noise curve", &pts)!;
					has_pts = true;
				case 1: amp = self.expect_num(&v, arg.line, arg.col, "curve_noise amp")!;
				case 2: freq = self.expect_num(&v, arg.line, arg.col, "curve_noise freq")!;
				default:
					self.set_error(arg.line, arg.col, "curve_noise() accepts (curve, amp=0.05, freq=2, octaves=3, seed=0, target=, offset=0.004, pin_ends=false, closed=false)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "curve": case "pts": case "path":
					pts.clear();
					self.extract_curve_points(&v, arg.line, arg.col, "curve_noise curve", &pts)!;
					has_pts = true;
				case "amp": case "amplitude": amp = self.expect_num(&v, arg.line, arg.col, "curve_noise amp")!;
				case "freq": case "scale":    freq = self.expect_num(&v, arg.line, arg.col, "curve_noise freq")!;
				case "octaves":               octaves = self.expect_int(&v, arg.line, arg.col, "curve_noise octaves")!;
				case "seed":                  seed = self.expect_int(&v, arg.line, arg.col, "curve_noise seed")!;
				case "offset":                offset = self.expect_num(&v, arg.line, arg.col, "curve_noise offset")!;
				case "pin_ends":              pin_ends = self.expect_bool(&v, arg.line, arg.col, "curve_noise pin_ends")!;
				case "closed":                closed = self.expect_bool(&v, arg.line, arg.col, "curve_noise closed")!;
				case "target":
					target_val.free();
					target_val = v;
					v = {};
					has_target = true;
					target_line = arg.line;
					target_col = arg.col;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'curve_noise'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}
	if (!has_pts)
	{
		self.set_error(e.line, e.col, "curve_noise() requires an input curve");
		return EVAL_ERROR~;
	}

	PolyMesh* target_mesh = has_target
		? self.resolve_mesh_or_part_name(&target_val, target_line, target_col, "curve_noise")!
		: null;

	mesh::Vec3dList? out = mesh::curve_noise(
		pts.array_view(),
		amp,
		freq,
		octaves,
		(uint)seed,
		target_mesh,
		offset,
		pin_ends,
		closed,
		self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "curve_noise() requires valid curve, amp >= 0, freq > 0, and octaves in 1..8");
		return EVAL_ERROR~;
	}
	defer out.free();
	return vec3_list_to_value(out.array_view(), self.ev.allocator);
}

fn Value? EvalCtx.eval_geo_curve_branch(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	List {Vec3d} pts;
	pts.tinit(32);
	bool has_pts = false;
	if (piped != null)
	{
		self.extract_curve_points(piped, e.line, e.col, "curve_branch spine", &pts)!;
		has_pts = true;
	}

	mesh::CurveBranchOpts opts = mesh::curve_branch_defaults();
	Value target_val;
	defer target_val.free();
	bool has_target = false;
	sz target_line = e.line;
	sz target_col = e.col;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			sz p_off = piped != null ? 1 : 0;
			switch (pos + p_off)
			{
				case 0:
					self.extract_curve_points(&v, arg.line, arg.col, "curve_branch spine", &pts)!;
					has_pts = true;
				case 1:
					opts.count = self.expect_int(&v, arg.line, arg.col, "curve_branch count")!;
				default:
					self.set_error(arg.line, arg.col, "curve_branch() accepts (spine, count=6, spacing=0, start=0.12, end=0.92, len=(0.25,0.55), angle=(25,55), segs=8, noise=0.02, target=, offset=0.006, seed=0)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "spine": case "curve": case "pts": case "path":
					pts.clear();
					self.extract_curve_points(&v, arg.line, arg.col, "curve_branch spine", &pts)!;
					has_pts = true;
				case "count":   opts.count = self.expect_int(&v, arg.line, arg.col, "curve_branch count")!;
				case "spacing": opts.spacing = self.expect_num(&v, arg.line, arg.col, "curve_branch spacing")!;
				case "start": case "start_u": opts.start_u = self.expect_num(&v, arg.line, arg.col, "curve_branch start")!;
				case "end": case "end_u":     opts.end_u = self.expect_num(&v, arg.line, arg.col, "curve_branch end")!;
				case "len": case "length":
					self.expect_range_pair(&v, arg.line, arg.col, "curve_branch len", &opts.len_min, &opts.len_max)!;
				case "angle":
					self.expect_range_pair(&v, arg.line, arg.col, "curve_branch angle", &opts.angle_min, &opts.angle_max)!;
				case "segs": case "segments": opts.segs = self.expect_int(&v, arg.line, arg.col, "curve_branch segs")!;
				case "noise": case "noise_amp": opts.noise_amp = self.expect_num(&v, arg.line, arg.col, "curve_branch noise")!;
				case "offset":  opts.offset = self.expect_num(&v, arg.line, arg.col, "curve_branch offset")!;
				case "seed":    opts.seed = (uint)self.expect_int(&v, arg.line, arg.col, "curve_branch seed")!;
				case "target":
					target_val.free();
					target_val = v;
					v = {};
					has_target = true;
					target_line = arg.line;
					target_col = arg.col;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'curve_branch'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}
	if (!has_pts)
	{
		self.set_error(e.line, e.col, "curve_branch() requires an input spine curve");
		return EVAL_ERROR~;
	}

	PolyMesh* target_mesh = has_target
		? self.resolve_mesh_or_part_name(&target_val, target_line, target_col, "curve_branch")!
		: null;

	mesh::CurveList? branches = mesh::curve_branch(pts.array_view(), opts, target_mesh, self.ev.allocator);
	if (catch branches)
	{
		self.set_error(e.line, e.col, "curve_branch() received invalid spine or branching parameters");
		return EVAL_ERROR~;
	}
	defer
	{
		foreach (&b : branches) b.free();
		branches.free();
	}

	Value out = val_seq(LIST, self.ev.allocator, branches.len());
	foreach (&b : branches)
	{
		out.elems.push(vec3_list_to_value(b.array_view(), self.ev.allocator));
	}
	return out;
}

fn Value? EvalCtx.eval_geo_curve_tube(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	Value curve_val;
	defer curve_val.free();
	Value* curve_ptr = piped;
	bool has_curve = piped != null;

	double r0 = 0.02;
	double r1 = 0.02;
	bool has_r1 = false;
	int segs = 6;
	List {Vec2d} profile;
	profile.tinit(8);
	bool closed = false;
	LoftCapMode cap_start = FLAT;
	LoftCapMode cap_end = FLAT;
	bool has_cap_start = false;
	bool has_cap_end = false;
	double twist = 0.0;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			sz p_off = piped != null ? 1 : 0;
			switch (pos + p_off)
			{
				case 0:
					curve_val.free();
					curve_val = v;
					v = {};
					curve_ptr = &curve_val;
					has_curve = true;
				case 1:
					r0 = self.expect_num(&v, arg.line, arg.col, "curve_tube r0")!;
					if (!has_r1) r1 = r0;
				case 2:
					r1 = self.expect_num(&v, arg.line, arg.col, "curve_tube r1")!;
					has_r1 = true;
				case 3:
					segs = self.expect_int(&v, arg.line, arg.col, "curve_tube segs")!;
				default:
					self.set_error(arg.line, arg.col, "curve_tube() accepts (curve, r0=0.02, r1=r0, segs=6, profile=[], closed=false, cap='flat', twist=0)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "curve": case "curves": case "pts": case "path":
					curve_val.free();
					curve_val = v;
					v = {};
					curve_ptr = &curve_val;
					has_curve = true;
				case "r": case "radius":
					r0 = self.expect_num(&v, arg.line, arg.col, "curve_tube r")!;
					if (!has_r1) r1 = r0;
				case "r0":
					r0 = self.expect_num(&v, arg.line, arg.col, "curve_tube r0")!;
					if (!has_r1) r1 = r0;
				case "r1":
					r1 = self.expect_num(&v, arg.line, arg.col, "curve_tube r1")!;
					has_r1 = true;
				case "segs": case "segments":
					segs = self.expect_int(&v, arg.line, arg.col, "curve_tube segs")!;
				case "profile":
					profile.clear();
					self.expect_vec2_list(&v, arg.line, arg.col, "curve_tube profile", &profile)!;
				case "closed":
					closed = self.expect_bool(&v, arg.line, arg.col, "curve_tube closed")!;
				case "cap":
					if (v.kind != STRING)
					{
						self.set_error(arg.line, arg.col, "curve_tube cap must be 'flat', 'dome', or 'point'");
						return EVAL_ERROR~;
					}
					LoftCapMode? cm = mesh::parse_loft_cap_mode(v.str);
					if (catch cm)
					{
						self.set_errorf(arg.line, arg.col, "Unknown cap mode '%s' for curve_tube", v.str);
						return EVAL_ERROR~;
					}
					if (!has_cap_start) cap_start = cm;
					if (!has_cap_end) cap_end = cm;
				case "cap_start":
					if (v.kind != STRING)
					{
						self.set_error(arg.line, arg.col, "curve_tube cap_start must be 'flat', 'dome', or 'point'");
						return EVAL_ERROR~;
					}
					LoftCapMode? cm = mesh::parse_loft_cap_mode(v.str);
					if (catch cm)
					{
						self.set_errorf(arg.line, arg.col, "Unknown cap_start mode '%s' for curve_tube", v.str);
						return EVAL_ERROR~;
					}
					cap_start = cm;
					has_cap_start = true;
				case "cap_end":
					if (v.kind != STRING)
					{
						self.set_error(arg.line, arg.col, "curve_tube cap_end must be 'flat', 'dome', or 'point'");
						return EVAL_ERROR~;
					}
					LoftCapMode? cm = mesh::parse_loft_cap_mode(v.str);
					if (catch cm)
					{
						self.set_errorf(arg.line, arg.col, "Unknown cap_end mode '%s' for curve_tube", v.str);
						return EVAL_ERROR~;
					}
					cap_end = cm;
					has_cap_end = true;
				case "twist":
					twist = self.expect_num(&v, arg.line, arg.col, "curve_tube twist")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'curve_tube'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}
	if (!has_curve)
	{
		self.set_error(e.line, e.col, "curve_tube() requires a curve or list of curves");
		return EVAL_ERROR~;
	}

	if (curve_ptr.kind == LIST && curve_ptr.elems != null && curve_ptr.elems.len() == 0)
	{
		PolyMesh empty_m;
		empty_m.init(self.ev.allocator);
		return val_mesh(empty_m, self.ev.allocator);
	}

	if (is_curve_list_value(curve_ptr))
	{
		List {PolyMesh} parts;
		parts.tinit(curve_ptr.elems.len());
		defer foreach (&pm : parts) pm.free();

		foreach (&cv : *curve_ptr.elems)
		{
			List {Vec3d} pts;
			pts.tinit(32);
			self.extract_curve_points(cv, e.line, e.col, "curve_tube curve", &pts)!;
			if (pts.len() < 2) continue;
			PolyMesh? pm = mesh::build_curve_tube(
				pts.array_view(),
				r0,
				r1,
				segs,
				profile.array_view(),
				closed,
				cap_start,
				cap_end,
				twist,
				self.ev.allocator);
			if (catch pm)
			{
				self.set_error(e.line, e.col, "curve_tube() failed on curve list element (check radii > 0, segs in 3..64, distinct points)");
				return EVAL_ERROR~;
			}
			parts.push(pm);
		}
		if (parts.len() == 0)
		{
			PolyMesh empty_m;
			empty_m.init(self.ev.allocator);
			return val_mesh(empty_m, self.ev.allocator);
		}
		PolyMesh merged = mesh::op_merge(parts.array_view(), self.ev.allocator);
		return val_mesh(merged, self.ev.allocator);
	}

	List {Vec3d} pts;
	pts.tinit(32);
	self.extract_curve_points(curve_ptr, e.line, e.col, "curve_tube curve", &pts)!;
	PolyMesh? m = mesh::build_curve_tube(
		pts.array_view(),
		r0,
		r1,
		segs,
		profile.array_view(),
		closed,
		cap_start,
		cap_end,
		twist,
		self.ev.allocator);
	if (catch m)
	{
		self.set_error(e.line, e.col, "curve_tube() requires >= 2 distinct points (>= 3 closed), radii > 0, and segs in 3..64");
		return EVAL_ERROR~;
	}
	return val_mesh(m, self.ev.allocator);
}

// --- Point Distribution ---

fn Value? EvalCtx.eval_geo_sample_curve(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	Value curve_val;
	defer curve_val.free();
	Value* curve_ptr = piped;
	bool has_curve = piped != null;

	mesh::SampleCurveOpts opts = mesh::sample_curve_defaults();
	Value target_val;
	defer target_val.free();
	bool has_target = false;
	bool align_explicit = false;
	sz target_line = e.line;
	sz target_col = e.col;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "align")
		{
			opts.align = self.parse_curve_align_arg(prog, arg.value, arg.line, arg.col)!;
			align_explicit = true;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			sz p_off = piped != null ? 1 : 0;
			switch (pos + p_off)
			{
				case 0:
					curve_val.free();
					curve_val = v;
					v = {};
					curve_ptr = &curve_val;
					has_curve = true;
				case 1:
					opts.count = self.expect_int(&v, arg.line, arg.col, "sample_curve count")!;
				default:
					self.set_error(arg.line, arg.col, "sample_curve() accepts (curve, count=16, spacing=0, start=0, end=1, closed=false, rows=1, row_spacing=0, stagger=0, align='tangent', target=, offset=0)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "curve": case "curves": case "pts": case "path":
					curve_val.free();
					curve_val = v;
					v = {};
					curve_ptr = &curve_val;
					has_curve = true;
				case "count":               opts.count = self.expect_int(&v, arg.line, arg.col, "sample_curve count")!;
				case "spacing":             opts.spacing = self.expect_num(&v, arg.line, arg.col, "sample_curve spacing")!;
				case "start": case "start_u": opts.start_u = self.expect_num(&v, arg.line, arg.col, "sample_curve start")!;
				case "end": case "end_u":     opts.end_u = self.expect_num(&v, arg.line, arg.col, "sample_curve end")!;
				case "closed":              opts.closed = self.expect_bool(&v, arg.line, arg.col, "sample_curve closed")!;
				case "rows":                opts.rows = self.expect_int(&v, arg.line, arg.col, "sample_curve rows")!;
				case "row_spacing":         opts.row_spacing = self.expect_num(&v, arg.line, arg.col, "sample_curve row_spacing")!;
				case "stagger":             opts.stagger = self.expect_num(&v, arg.line, arg.col, "sample_curve stagger")!;
				case "offset":              opts.offset = self.expect_num(&v, arg.line, arg.col, "sample_curve offset")!;
				case "target":
					target_val.free();
					target_val = v;
					v = {};
					has_target = true;
					target_line = arg.line;
					target_col = arg.col;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sample_curve'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}
	if (!has_curve)
	{
		self.set_error(e.line, e.col, "sample_curve() requires a curve or list of curves");
		return EVAL_ERROR~;
	}
	if (has_target && !align_explicit)
	{
		opts.align = SURFACE;
	}

	PolyMesh* target_mesh = has_target
		? self.resolve_mesh_or_part_name(&target_val, target_line, target_col, "sample_curve")!
		: null;

	if (curve_ptr.kind == LIST && curve_ptr.elems != null && curve_ptr.elems.len() == 0)
	{
		return val_seq(LIST, self.ev.allocator, 0);
	}

	if (is_curve_list_value(curve_ptr))
	{
		List {mesh::PointFrame} all;
		all.tinit(64);
		foreach (&cv : *curve_ptr.elems)
		{
			List {Vec3d} pts;
			pts.tinit(32);
			self.extract_curve_points(cv, e.line, e.col, "sample_curve curve", &pts)!;
			if (pts.len() < 2) continue;
			List {mesh::PointFrame}? batch = mesh::sample_curve(pts.array_view(), opts, target_mesh, tmem);
			if (catch batch)
			{
				self.set_error(e.line, e.col, "sample_curve() received invalid curve or sampling arguments");
				return EVAL_ERROR~;
			}
			foreach (pf : batch)
			{
				mesh::PointFrame p = pf;
				p.index = (int)all.len();
				all.push(p);
			}
		}
		return point_frames_to_list(all.array_view(), self.ev.allocator);
	}

	List {Vec3d} pts;
	pts.tinit(32);
	self.extract_curve_points(curve_ptr, e.line, e.col, "sample_curve curve", &pts)!;
	List {mesh::PointFrame}? frames = mesh::sample_curve(pts.array_view(), opts, target_mesh, tmem);
	if (catch frames)
	{
		self.set_error(e.line, e.col, "sample_curve() requires >= 2 distinct points (>= 3 closed) and valid spacing/count/rows");
		return EVAL_ERROR~;
	}
	return point_frames_to_list(frames.array_view(), self.ev.allocator);
}

fn Value? EvalCtx.eval_geo_scatter_surface(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	Value target_val;
	defer target_val.free();
	PolyMesh* target_mesh = piped != null
		? self.resolve_mesh_or_part_name(piped, e.line, e.col, "scatter_surface")!
		: null;
	bool has_target = piped != null;
	sz target_line = e.line;
	sz target_col = e.col;

	FaceSelector sel = { .kind = ALL };
	mesh::ScatterSurfaceOpts opts = mesh::scatter_surface_defaults();
	bool count_set = false;
	bool density_set = false;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "faces")
		{
			sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		if (arg.name == "align")
		{
			opts.align = self.parse_curve_align_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			sz p_off = piped != null ? 1 : 0;
			switch (pos + p_off)
			{
				case 0:
					target_val.free();
					target_val = v;
					v = {};
					has_target = true;
					target_line = arg.line;
					target_col = arg.col;
				case 1:
					opts.count = self.expect_int(&v, arg.line, arg.col, "scatter_surface count")!;
					count_set = true;
				default:
					self.set_error(arg.line, arg.col, "scatter_surface() accepts (mesh, count=32, density=0, faces=all, min_dist=0, align='surface', offset=0, seed=0)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "mesh": case "target":
					target_val.free();
					target_val = v;
					v = {};
					has_target = true;
					target_line = arg.line;
					target_col = arg.col;
				case "count":
					opts.count = self.expect_int(&v, arg.line, arg.col, "scatter_surface count")!;
					count_set = true;
				case "density":
					opts.density = self.expect_num(&v, arg.line, arg.col, "scatter_surface density")!;
					density_set = true;
				case "min_dist": case "spacing":
					opts.min_dist = self.expect_num(&v, arg.line, arg.col, "scatter_surface min_dist")!;
				case "offset":
					opts.offset = self.expect_num(&v, arg.line, arg.col, "scatter_surface offset")!;
				case "seed":
					opts.seed = (uint)self.expect_int(&v, arg.line, arg.col, "scatter_surface seed")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'scatter_surface'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}
	if (!has_target)
	{
		self.set_error(e.line, e.col, "scatter_surface() requires a source mesh or scene part name");
		return EVAL_ERROR~;
	}
	if (target_mesh == null)
	{
		target_mesh = self.resolve_mesh_or_part_name(&target_val, target_line, target_col, "scatter_surface")!;
	}
	if (density_set && !count_set) opts.count = 0;

	List {mesh::PointFrame}? frames = mesh::scatter_surface(target_mesh, sel, opts, tmem);
	if (catch frames)
	{
		self.set_error(e.line, e.col, "scatter_surface() requires a non-empty mesh and valid count/density/min_dist");
		return EVAL_ERROR~;
	}
	return point_frames_to_list(frames.array_view(), self.ev.allocator);
}

// --- Point Modifiers ---

fn Value? EvalCtx.eval_geo_jitter_points(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	List {mesh::PointFrame} pts;
	pts.tinit(64);
	bool has_pts = false;
	if (piped != null)
	{
		self.expect_point_frame_list(piped, e.line, e.col, "jitter_points points", &pts)!;
		has_pts = true;
	}

	mesh::JitterPointsOpts opts = mesh::jitter_points_defaults();
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			if (!has_pts && pos == 0)
			{
				self.expect_point_frame_list(&v, arg.line, arg.col, "jitter_points points", &pts)!;
				has_pts = true;
			}
			else
			{
				self.set_error(arg.line, arg.col, "jitter_points() takes keyword arguments: pos=, rot=, scale=, color=, local=, uniform_scale=, seed=");
				return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "points": case "pts":
					pts.clear();
					self.expect_point_frame_list(&v, arg.line, arg.col, "jitter_points points", &pts)!;
					has_pts = true;
				case "pos": case "position":
					opts.pos_amt = self.expect_num_or_vec3(&v, arg.line, arg.col, "jitter_points pos")!;
				case "rot": case "rotation":
					opts.rot_deg = self.expect_num_or_vec3(&v, arg.line, arg.col, "jitter_points rot")!;
				case "scale":
					if ((v.kind == TUPLE || v.kind == LIST) && v.elems != null && v.elems.len() == 2)
					{
						opts.scale_min = self.expect_num_or_vec3(v.elems.get_ref(0), arg.line, arg.col, "jitter_points scale min")!;
						opts.scale_max = self.expect_num_or_vec3(v.elems.get_ref(1), arg.line, arg.col, "jitter_points scale max")!;
					}
					else if (v.kind == NUMBER)
					{
						double s = self.expect_num(&v, arg.line, arg.col, "jitter_points scale")!;
						opts.scale_min = { s, s, s };
						opts.scale_max = { s, s, s };
					}
					else
					{
						self.set_error(arg.line, arg.col, "jitter_points scale must be (min, max) or a scalar");
						return EVAL_ERROR~;
					}
				case "scale_min":
					opts.scale_min = self.expect_num_or_vec3(&v, arg.line, arg.col, "jitter_points scale_min")!;
				case "scale_max":
					opts.scale_max = self.expect_num_or_vec3(&v, arg.line, arg.col, "jitter_points scale_max")!;
				case "uniform_scale":
					opts.uniform_scale = self.expect_bool(&v, arg.line, arg.col, "jitter_points uniform_scale")!;
				case "local": case "local_pos":
					opts.local_pos = self.expect_bool(&v, arg.line, arg.col, "jitter_points local")!;
				case "color": case "tint":
					if ((v.kind == TUPLE || v.kind == LIST) && v.elems != null && v.elems.len() == 2)
					{
						opts.color_a = self.expect_color(v.elems.get_ref(0), arg.line, arg.col, "jitter_points color_a")!;
						opts.color_b = self.expect_color(v.elems.get_ref(1), arg.line, arg.col, "jitter_points color_b")!;
						opts.has_color = true;
					}
					else
					{
						self.set_error(arg.line, arg.col, "jitter_points color must be a (color_a, color_b) 2-tuple");
						return EVAL_ERROR~;
					}
				case "seed":
					opts.seed = (uint)self.expect_int(&v, arg.line, arg.col, "jitter_points seed")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'jitter_points'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}
	if (!has_pts)
	{
		self.set_error(e.line, e.col, "jitter_points() requires a list of points");
		return EVAL_ERROR~;
	}

	List {mesh::PointFrame}? out = mesh::jitter_points(pts.array_view(), opts, tmem);
	if (catch out)
	{
		self.set_error(e.line, e.col, "jitter_points() requires finite parameters and 0 < scale_min <= scale_max");
		return EVAL_ERROR~;
	}
	return point_frames_to_list(out.array_view(), self.ev.allocator);
}

fn Value? EvalCtx.eval_geo_filter_points(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	List {mesh::PointFrame} pts;
	pts.tinit(64);
	bool has_pts = false;
	if (piped != null)
	{
		self.expect_point_frame_list(piped, e.line, e.col, "filter_points points", &pts)!;
		has_pts = true;
	}

	mesh::FilterPointsOpts opts = mesh::filter_points_defaults();
	Value avoid_val;
	defer avoid_val.free();
	bool has_avoid = false;
	sz avoid_line = e.line;
	sz avoid_col = e.col;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			if (!has_pts && pos == 0)
			{
				self.expect_point_frame_list(&v, arg.line, arg.col, "filter_points points", &pts)!;
				has_pts = true;
			}
			else
			{
				self.set_error(arg.line, arg.col, "filter_points() takes keyword arguments: min_y=, max_y=, min_slope=, max_slope=, min_u=, max_u=, prob=, noise_scale=, noise_min=, noise_max=, avoid=, min_dist=, seed=");
				return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "points": case "pts":
					pts.clear();
					self.expect_point_frame_list(&v, arg.line, arg.col, "filter_points points", &pts)!;
					has_pts = true;
				case "min_y":
					opts.min_y = self.expect_num(&v, arg.line, arg.col, "filter_points min_y")!;
					opts.has_min_y = true;
				case "max_y":
					opts.max_y = self.expect_num(&v, arg.line, arg.col, "filter_points max_y")!;
					opts.has_max_y = true;
				case "min_slope":
					opts.min_slope_deg = self.expect_num(&v, arg.line, arg.col, "filter_points min_slope")!;
					opts.has_min_slope = true;
				case "max_slope":
					opts.max_slope_deg = self.expect_num(&v, arg.line, arg.col, "filter_points max_slope")!;
					opts.has_max_slope = true;
				case "min_u": case "min_t":
					opts.min_u = self.expect_num(&v, arg.line, arg.col, "filter_points min_u")!;
					opts.has_min_u = true;
				case "max_u": case "max_t":
					opts.max_u = self.expect_num(&v, arg.line, arg.col, "filter_points max_u")!;
					opts.has_max_u = true;
				case "prob": case "keep":
					opts.prob = self.expect_num(&v, arg.line, arg.col, "filter_points prob")!;
				case "noise_scale": case "noise_freq":
					opts.noise_scale = self.expect_num(&v, arg.line, arg.col, "filter_points noise_scale")!;
					opts.has_noise = true;
				case "noise_min": case "density_noise":
					opts.noise_min = self.expect_num(&v, arg.line, arg.col, "filter_points noise_min")!;
					opts.has_noise = true;
				case "noise_max":
					opts.noise_max = self.expect_num(&v, arg.line, arg.col, "filter_points noise_max")!;
					opts.has_noise = true;
				case "avoid":
					avoid_val.free();
					avoid_val = v;
					v = {};
					has_avoid = true;
					avoid_line = arg.line;
					avoid_col = arg.col;
				case "min_dist": case "avoid_dist":
					opts.avoid_dist = self.expect_num(&v, arg.line, arg.col, "filter_points min_dist")!;
				case "seed":
					opts.seed = (uint)self.expect_int(&v, arg.line, arg.col, "filter_points seed")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'filter_points'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}
	if (!has_pts)
	{
		self.set_error(e.line, e.col, "filter_points() requires a list of points");
		return EVAL_ERROR~;
	}

	PolyMesh* avoid_mesh = null;
	List {Vec3d} avoid_pts;
	avoid_pts.tinit(16);
	if (has_avoid && avoid_val.kind != NONE)
	{
		if (avoid_val.kind == MESH || avoid_val.kind == STRING)
		{
			avoid_mesh = self.resolve_mesh_or_part_name(&avoid_val, avoid_line, avoid_col, "filter_points avoid")!;
		}
		else if (avoid_val.kind == LIST || avoid_val.kind == TUPLE)
		{
			self.extract_curve_points(&avoid_val, avoid_line, avoid_col, "filter_points avoid", &avoid_pts)!;
		}
		else
		{
			self.set_error(avoid_line, avoid_col, "filter_points avoid must be a mesh, scene part name, or list of points");
			return EVAL_ERROR~;
		}
		if (opts.avoid_dist <= 0.0) opts.avoid_dist = 0.05;
	}

	List {mesh::PointFrame}? out = mesh::filter_points(pts.array_view(), opts, avoid_mesh, avoid_pts.array_view(), tmem);
	if (catch out)
	{
		self.set_error(e.line, e.col, "filter_points() requires prob in [0, 1], min_dist >= 0, and noise_scale > 0");
		return EVAL_ERROR~;
	}
	return point_frames_to_list(out.array_view(), self.ev.allocator);
}

fn Value? EvalCtx.eval_geo_snap_points(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	List {mesh::PointFrame} pts;
	pts.tinit(64);
	bool has_pts = false;
	if (piped != null)
	{
		self.expect_point_frame_list(piped, e.line, e.col, "snap_points points", &pts)!;
		has_pts = true;
	}

	Value target_val;
	defer target_val.free();
	bool has_target = false;
	sz target_line = e.line;
	sz target_col = e.col;
	mesh::SnapPointsOpts opts = mesh::snap_points_defaults();
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "mode")
		{
			opts.mode = self.parse_snap_mode_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			sz p_off = piped != null ? 1 : 0;
			switch (pos + p_off)
			{
				case 0:
					self.expect_point_frame_list(&v, arg.line, arg.col, "snap_points points", &pts)!;
					has_pts = true;
				case 1:
					target_val.free();
					target_val = v;
					v = {};
					has_target = true;
					target_line = arg.line;
					target_col = arg.col;
				default:
					self.set_error(arg.line, arg.col, "snap_points() accepts (points, target, mode='nearest', dir=(0,-1,0), lift=0.25, max_dist=0, offset=0, align_normal=1, drop_misses=true)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "points": case "pts":
					pts.clear();
					self.expect_point_frame_list(&v, arg.line, arg.col, "snap_points points", &pts)!;
					has_pts = true;
				case "target": case "mesh":
					target_val.free();
					target_val = v;
					v = {};
					has_target = true;
					target_line = arg.line;
					target_col = arg.col;
				case "dir":
					opts.dir = self.expect_vec3(&v, arg.line, arg.col, "snap_points dir")!;
				case "lift":
					opts.lift = self.expect_num(&v, arg.line, arg.col, "snap_points lift")!;
				case "max_dist":
					opts.max_dist = self.expect_num(&v, arg.line, arg.col, "snap_points max_dist")!;
				case "offset":
					opts.offset = self.expect_num(&v, arg.line, arg.col, "snap_points offset")!;
				case "align_normal": case "align":
					opts.align_normal = self.expect_num(&v, arg.line, arg.col, "snap_points align_normal")!;
				case "drop_misses":
					opts.drop_misses = self.expect_bool(&v, arg.line, arg.col, "snap_points drop_misses")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'snap_points'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}
	if (!has_pts || !has_target)
	{
		self.set_error(e.line, e.col, "snap_points() requires points and a target mesh or part name");
		return EVAL_ERROR~;
	}

	PolyMesh* target_mesh = self.resolve_mesh_or_part_name(&target_val, target_line, target_col, "snap_points")!;
	List {mesh::PointFrame}? out = mesh::snap_points(pts.array_view(), target_mesh, opts, tmem);
	if (catch out)
	{
		self.set_error(e.line, e.col, "snap_points() received invalid target mesh or snap options");
		return EVAL_ERROR~;
	}
	return point_frames_to_list(out.array_view(), self.ev.allocator);
}

// --- Realizer: place() ---

fn bool is_proto_or_proto_list(Value* v) @local
{
	if (v.kind == MESH || v.kind == GROUP) return true;
	if (v.kind == LIST && v.elems != null && v.elems.len() > 0)
	{
		Value* first = v.elems.get_ref(0);
		return first.kind == MESH || first.kind == GROUP;
	}
	return false;
}

fn Value? EvalCtx.eval_geo_place(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	Value proto_val;
	defer proto_val.free();
	Value* proto_ptr = null;
	bool has_proto = false;
	String proto_hint = "";

	Value pts_val;
	defer pts_val.free();
	Value* pts_ptr = null;
	bool has_pts = false;

	bool merged_mode = false;
	List {double} weights;
	weights.tinit(8);
	int seed = 0;
	sz pos = 0;

	bool piped_is_proto = piped != null && is_proto_or_proto_list(piped);
	if (piped != null)
	{
		if (piped_is_proto)
		{
			proto_ptr = piped;
			has_proto = true;
		}
		else
		{
			pts_ptr = piped;
			has_pts = true;
		}
	}

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			if (piped != null)
			{
				if (pos != 0)
				{
					self.set_error(arg.line, arg.col, "place() accepts 1 positional argument when piped (target or points)");
					return EVAL_ERROR~;
				}
				if (piped_is_proto)
				{
					pts_val.free();
					pts_val = v;
					v = {};
					pts_ptr = &pts_val;
					has_pts = true;
				}
				else
				{
					proto_hint = derive_ident_hint(prog, arg.value);
					proto_val.free();
					proto_val = v;
					v = {};
					proto_ptr = &proto_val;
					has_proto = true;
				}
			}
			else
			{
				switch (pos)
				{
					case 0:
						proto_hint = derive_ident_hint(prog, arg.value);
						proto_val.free();
						proto_val = v;
						v = {};
						proto_ptr = &proto_val;
						has_proto = true;
					case 1:
						pts_val.free();
						pts_val = v;
						v = {};
						pts_ptr = &pts_val;
						has_pts = true;
					default:
						self.set_error(arg.line, arg.col, "place() accepts (target, points, mode='instanced', weights=[], seed=0)");
						return EVAL_ERROR~;
				}
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "target": case "proto": case "mesh": case "variants":
					proto_hint = derive_ident_hint(prog, arg.value);
					proto_val.free();
					proto_val = v;
					v = {};
					proto_ptr = &proto_val;
					has_proto = true;
				case "points": case "pts": case "transforms": case "at":
					pts_val.free();
					pts_val = v;
					v = {};
					pts_ptr = &pts_val;
					has_pts = true;
				case "mode":
					if (v.kind != STRING)
					{
						self.set_error(arg.line, arg.col, "place() mode must be 'instanced' or 'merged'");
						return EVAL_ERROR~;
					}
					switch (v.str)
					{
						case "instanced": case "instance": merged_mode = false;
						case "merged": case "merge":       merged_mode = true;
						default:
							self.set_errorf(arg.line, arg.col, "Unknown place() mode '%s' (expected 'instanced' or 'merged')", v.str);
							return EVAL_ERROR~;
					}
				case "weights":
					if ((v.kind != LIST && v.kind != TUPLE) || v.elems == null)
					{
						self.set_error(arg.line, arg.col, "place() weights must be a list of positive numbers");
						return EVAL_ERROR~;
					}
					weights.clear();
					foreach (&wel : *v.elems)
					{
						double w = self.expect_num(wel, arg.line, arg.col, "place weight")!;
						if (w < 0.0)
						{
							self.set_error(arg.line, arg.col, "place() weights must be >= 0");
							return EVAL_ERROR~;
						}
						weights.push(w);
					}
				case "seed":
					seed = self.expect_int(&v, arg.line, arg.col, "place seed")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'place'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_proto || !has_pts)
	{
		self.set_error(e.line, e.col, "place() requires a target mesh/group (or variant list) and a list of points");
		return EVAL_ERROR~;
	}

	List {mesh::PointFrame} frames;
	frames.tinit(64);
	self.expect_point_frame_list(pts_ptr, e.line, e.col, "place points", &frames)!;

	// Normalize single prototype vs variant list.
	List {Value*} variants;
	variants.tinit(8);
	if (proto_ptr.kind == MESH || proto_ptr.kind == GROUP)
	{
		variants.push(proto_ptr);
	}
	else if (proto_ptr.kind == LIST && proto_ptr.elems != null && proto_ptr.elems.len() > 0)
	{
		foreach (&el : *proto_ptr.elems)
		{
			if (el.kind != MESH && el.kind != GROUP)
			{
				self.set_error(e.line, e.col, "place() variant list elements must be meshes or groups");
				return EVAL_ERROR~;
			}
			variants.push(el);
		}
	}
	else
	{
		self.set_error(e.line, e.col, "place() target must be a mesh, group, or non-empty list of meshes/groups");
		return EVAL_ERROR~;
	}

	sz n_vars = variants.len();
	double[] cdf = alloc::new_array(tmem, double, n_vars);
	double total_w = 0.0;
	for (sz vi = 0; vi < n_vars; vi++)
	{
		double w = vi < weights.len() ? weights[vi] : 1.0;
		total_w += w;
		cdf[vi] = total_w;
	}
	if (total_w <= 1e-12)
	{
		self.set_error(e.line, e.col, "place() weights must sum to > 0");
		return EVAL_ERROR~;
	}

	// Deterministic variant selection per point.
	sz[] pick = alloc::new_array(tmem, sz, frames.len());
	long seed_l = (long)seed;
	for (sz pi = 0; pi < frames.len(); pi++)
	{
		if (n_vars == 1)
		{
			pick[pi] = 0;
			continue;
		}
		double r = kmath::det_rand((long)pi * 7 + 3, seed_l) * total_w;
		sz chosen = n_vars - 1;
		for (sz vi = 0; vi < n_vars; vi++)
		{
			if (r <= cdf[vi])
			{
				chosen = vi;
				break;
			}
		}
		pick[pi] = chosen;
	}

	if (merged_mode)
	{
		foreach (vp : variants)
		{
			if (vp.kind != MESH)
			{
				self.set_error(e.line, e.col, "place(mode='merged') requires mesh targets (groups require mode='instanced')");
				return EVAL_ERROR~;
			}
		}
		if (frames.len() == 0)
		{
			PolyMesh empty_m;
			empty_m.init(self.ev.allocator);
			return val_mesh(empty_m, self.ev.allocator);
		}
		List {PolyMesh} baked;
		baked.tinit(frames.len());
		defer foreach (&bm : baked) bm.free();

		for (sz pi = 0; pi < frames.len(); pi++)
		{
			mesh::PointFrame pf = frames[pi];
			PolyMesh copy = variants[pick[pi]].mesh.clone(self.ev.allocator);
			copy.transform(kmath::mat4d_from_trs(pf.pos, pf.quat, pf.scale));
			baked.push(copy);
		}
		PolyMesh merged = mesh::op_merge(baked.array_view(), self.ev.allocator);
		return val_mesh(merged, self.ev.allocator);
	}

	if (frames.len() > mesh::MAX_INSTANCE_COUNT)
	{
		self.set_errorf(e.line, e.col, "place() point count %d exceeds maximum (%d)", frames.len(), mesh::MAX_INSTANCE_COUNT);
		return EVAL_ERROR~;
	}

	// Single prototype -> return a direct SceneInstanceSet.
	if (n_vars == 1)
	{
		ProtoId pid = self.intern_instance_target(variants[0], proto_hint, e.line, e.col)!;
		SceneInstanceSet inst;
		inst.init(self.ev.allocator, pid);
		defer catch inst.free();
		inst.transforms.reserve(frames.len());
		foreach (pf : frames)
		{
			inst.transforms.push({
				.translation = pf.pos,
				.rotation = pf.quat,
				.scale = pf.scale,
				.has_color = pf.has_color,
				.color = pf.color,
			});
		}
		return val_instances(inst, self.ev.allocator);
	}

	// Multi-variant -> return a SceneGroup containing one GPU-instanced set per used variant.
	SceneGroup grp;
	grp.init(self.ev.allocator);
	defer catch grp.free();

	for (sz vi = 0; vi < n_vars; vi++)
	{
		sz v_count = 0;
		for (sz pi = 0; pi < frames.len(); pi++)
		{
			if (pick[pi] == vi) v_count++;
		}
		if (v_count == 0) continue;

		String hint = string::tformat("%s_v%d", proto_hint.len > 0 ? proto_hint : "var", vi);
		ProtoId pid = self.intern_instance_target(variants[vi], hint, e.line, e.col)!;

		SceneInstanceSet inst;
		inst.init(self.ev.allocator, pid);
		defer catch inst.free();
		inst.transforms.reserve(v_count);
		for (sz pi = 0; pi < frames.len(); pi++)
		{
			if (pick[pi] != vi) continue;
			mesh::PointFrame pf = frames[pi];
			inst.transforms.push({
				.translation = pf.pos,
				.rotation = pf.quat,
				.scale = pf.scale,
				.has_color = pf.has_color,
				.color = pf.color,
			});
		}
		String child_name = string::tformat("v%d", vi);
		grp.add_instances(child_name, inst);
	}
	return val_group(grp, self.ev.allocator);
}
