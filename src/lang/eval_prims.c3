<*
 Geometry primitives, VFX generators, and 2D/curve/file solid builders for `.kiln`.
*>
module kiln::lang;

import std::collections::list;
import std::collections::map;
import std::io::file;
import std::math;
import kiln::kmath;
import kiln::mesh;
import kiln::glb;
import kiln::tex;

// --- Geometry primitives ---

fn Value? EvalCtx.eval_prim_builtin(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	String name = e.call.callee;
	if (piped != null)
	{
		self.set_errorf(e.line, e.col, "Primitive '%s' cannot receive a piped target", name);
		return EVAL_ERROR~;
	}

	switch (name)
	{
		case "empty":         return self.eval_prim_empty(e, args);
		case "box":           return self.eval_prim_box(prog, e, args);
		case "box_bounds":    return self.eval_prim_box_bounds(prog, e, args);
		case "sphere":        return self.eval_prim_sphere(prog, e, args);
		case "icosphere":     return self.eval_prim_icosphere(prog, e, args);
		case "cyl":           return self.eval_prim_cyl(prog, e, args);
		case "cone":          return self.eval_prim_cone(prog, e, args);
		case "torus":         return self.eval_prim_torus(prog, e, args);
		case "arch":          return self.eval_prim_arch(prog, e, args);
		case "wedge":         return self.eval_prim_wedge(prog, e, args);
		case "prism":         return self.eval_prim_prism(prog, e, args);
		case "gable":         return self.eval_prim_gable(prog, e, args);
		case "beam_between":  return self.eval_prim_beam_between(prog, e, args);
		case "capsule":       return self.eval_prim_capsule(prog, e, args);
		case "plane":         return self.eval_prim_plane(prog, e, args);
		case "head_base":     return self.eval_prim_head_base(prog, e, args);
		case "hand_base":     return self.eval_prim_hand_base(prog, e, args);
		case "humanoid_base": return self.eval_prim_humanoid_base(prog, e, args);
		case "heightfield":   return self.eval_prim_heightfield(prog, e, args);
		case "trigger_box":   return self.eval_prim_trigger_box(prog, e, args);
		default:              return EVAL_ERROR~;
	}
}

fn Value? EvalCtx.eval_prim_empty(&self, Expr e, CallArg[] args)
{
	if (args.len != 0) return self.arity_err(e, "empty", "0");
	PolyMesh m;
	m.init(self.ev.allocator);
	return val_mesh(m, self.ev.allocator);
}

fn Vec3d? EvalCtx.parse_anchor_arg(&self, Program* prog, ExprId eid, sz line, sz col)
{
	Expr ae = *prog.expr(eid);
	if (ae.kind == IDENT && !self.has_bound_ident(ae.name))
	{
		switch (ae.name)
		{
			case "center": return { 0.0, 0.0, 0.0 };
			case "bottom": return { 0.0, -1.0, 0.0 };
			case "top":    return { 0.0, 1.0, 0.0 };
			case "left":   return { -1.0, 0.0, 0.0 };
			case "right":  return { 1.0, 0.0, 0.0 };
			case "back":   return { 0.0, 0.0, -1.0 };
			case "front":  return { 0.0, 0.0, 1.0 };
			case "min":    return { -1.0, -1.0, -1.0 };
			case "max":    return { 1.0, 1.0, 1.0 };
			default: break;
		}
	}
	Value v = self.eval_expr(prog, eid)!;
	defer v.free();
	if (v.kind == STRING)
	{
		switch (v.str)
		{
			case "center": return { 0.0, 0.0, 0.0 };
			case "bottom": case "-y": return { 0.0, -1.0, 0.0 };
			case "top":    case "+y": return { 0.0, 1.0, 0.0 };
			case "left":   case "-x": return { -1.0, 0.0, 0.0 };
			case "right":  case "+x": return { 1.0, 0.0, 0.0 };
			case "back":   case "-z": return { 0.0, 0.0, -1.0 };
			case "front":  case "+z": return { 0.0, 0.0, 1.0 };
			case "min":    return { -1.0, -1.0, -1.0 };
			case "max":    return { 1.0, 1.0, 1.0 };
			default:
				self.set_errorf(line, col, "Unknown anchor '%s' (expected bottom, top, center, left, right, front, back, min, max, or (ax, ay, az))", v.str);
				return EVAL_ERROR~;
		}
	}
	Vec3d a = self.expect_vec3(&v, line, col, "anchor")!;
	if (a.x < -1.0 || a.x > 1.0 || a.y < -1.0 || a.y > 1.0 || a.z < -1.0 || a.z > 1.0)
	{
		self.set_error(line, col, "anchor tuple components must be in [-1, 1]");
		return EVAL_ERROR~;
	}
	return a;
}

fn void apply_prim_anchor(PolyMesh* m, Vec3d anchor, bool lock_x = false, bool lock_y = false, bool lock_z = false) @local
{
	Aabb3d box = m.aabb();
	if (!box.valid) return;
	Vec3d half = box.size() * 0.5;
	Vec3d center = box.center();
	double dx = (!lock_x && anchor.x != 0.0) ? (-anchor.x * half.x - center.x) : 0.0;
	double dy = (!lock_y && anchor.y != 0.0) ? (-anchor.y * half.y - center.y) : 0.0;
	double dz = (!lock_z && anchor.z != 0.0) ? (-anchor.z * half.z - center.z) : 0.0;
	if (dx != 0.0 || dy != 0.0 || dz != 0.0) mesh::op_move(m, dx, dy, dz);
}

fn void? EvalCtx.parse_axis_interval(&self, Value* v, sz line, sz col, String axis_name, double* size_out, double* center_out)
{
	Vec2d iv = self.expect_vec2(v, line, col, string::tformat("box %s interval", axis_name))!;
	if (iv.y <= iv.x)
	{
		self.set_errorf(line, col, "box() %s interval must satisfy hi > lo (got %g..%g)", axis_name, iv.x, iv.y);
		return EVAL_ERROR~;
	}
	*size_out = iv.y - iv.x;
	*center_out = (iv.x + iv.y) * 0.5;
}

fn Value? EvalCtx.eval_prim_box(&self, Program* prog, Expr e, CallArg[] args) => @pool()
{
	double w = 0.0;
	double h = 0.0;
	double d = 0.0;
	double cx = 0.0;
	double cy = 0.0;
	double cz = 0.0;
	bool has_w = false;
	bool has_h = false;
	bool has_d = false;
	bool has_ix = false;
	bool has_iy = false;
	bool has_iz = false;
	bool has_min = false;
	bool has_max = false;
	Vec3d min_pt = { 0, 0, 0 };
	Vec3d max_pt = { 0, 0, 0 };
	bool has_anchor = false;
	Vec3d anchor = { 0, 0, 0 };
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "anchor")
		{
			anchor = self.parse_anchor_arg(prog, arg.value, arg.line, arg.col)!;
			has_anchor = true;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			double num = self.expect_num(&v, arg.line, arg.col, "box dimension")!;
			switch (pos)
			{
				case 0:
					if (has_ix) { self.set_error(arg.line, arg.col, "box() cannot specify both width and x= interval"); return EVAL_ERROR~; }
					w = num; has_w = true;
				case 1:
					if (has_iy) { self.set_error(arg.line, arg.col, "box() cannot specify both height and y= interval"); return EVAL_ERROR~; }
					h = num; has_h = true;
				case 2:
					if (has_iz) { self.set_error(arg.line, arg.col, "box() cannot specify both depth and z= interval"); return EVAL_ERROR~; }
					d = num; has_d = true;
				default:
					self.set_error(arg.line, arg.col, "box() accepts 1 (cube) or 3 (w, h, d) arguments");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "w": case "width":
					if (has_ix) { self.set_error(arg.line, arg.col, "box() cannot specify both w= and x= interval"); return EVAL_ERROR~; }
					w = self.expect_num(&v, arg.line, arg.col, "box dimension")!; has_w = true;
				case "h": case "height":
					if (has_iy) { self.set_error(arg.line, arg.col, "box() cannot specify both h= and y= interval"); return EVAL_ERROR~; }
					h = self.expect_num(&v, arg.line, arg.col, "box dimension")!; has_h = true;
				case "d": case "depth":
					if (has_iz) { self.set_error(arg.line, arg.col, "box() cannot specify both d= and z= interval"); return EVAL_ERROR~; }
					d = self.expect_num(&v, arg.line, arg.col, "box dimension")!; has_d = true;
				case "s": case "size":
					if (has_ix || has_iy || has_iz) { self.set_error(arg.line, arg.col, "box() cannot combine s= with axis intervals"); return EVAL_ERROR~; }
					double num = self.expect_num(&v, arg.line, arg.col, "box dimension")!;
					w = num; h = num; d = num; has_w = true; has_h = true; has_d = true;
				case "x":
					if (has_w) { self.set_error(arg.line, arg.col, "box() cannot specify both w= and x= interval"); return EVAL_ERROR~; }
					self.parse_axis_interval(&v, arg.line, arg.col, "x", &w, &cx)!;
					has_w = true; has_ix = true;
				case "y":
					if (has_h) { self.set_error(arg.line, arg.col, "box() cannot specify both h= and y= interval"); return EVAL_ERROR~; }
					self.parse_axis_interval(&v, arg.line, arg.col, "y", &h, &cy)!;
					has_h = true; has_iy = true;
				case "z":
					if (has_d) { self.set_error(arg.line, arg.col, "box() cannot specify both d= and z= interval"); return EVAL_ERROR~; }
					self.parse_axis_interval(&v, arg.line, arg.col, "z", &d, &cz)!;
					has_d = true; has_iz = true;
				case "min":
					min_pt = self.expect_vec3(&v, arg.line, arg.col, "box min")!;
					has_min = true;
				case "max":
					max_pt = self.expect_vec3(&v, arg.line, arg.col, "box max")!;
					has_max = true;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'box'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (has_min || has_max)
	{
		if (!has_min || !has_max)
		{
			self.set_error(e.line, e.col, "box() requires both min= and max= when using bounds");
			return EVAL_ERROR~;
		}
		if (has_w || has_h || has_d || has_ix || has_iy || has_iz)
		{
			self.set_error(e.line, e.col, "box() cannot combine min=/max= with dimensions or axis intervals");
			return EVAL_ERROR~;
		}
		if (max_pt.x <= min_pt.x || max_pt.y <= min_pt.y || max_pt.z <= min_pt.z)
		{
			self.set_error(e.line, e.col, "box() requires max > min on all axes");
			return EVAL_ERROR~;
		}
		w = max_pt.x - min_pt.x;
		h = max_pt.y - min_pt.y;
		d = max_pt.z - min_pt.z;
		cx = (min_pt.x + max_pt.x) * 0.5;
		cy = (min_pt.y + max_pt.y) * 0.5;
		cz = (min_pt.z + max_pt.z) * 0.5;
		has_w = true; has_h = true; has_d = true;
		has_ix = true; has_iy = true; has_iz = true;
	}

	if (has_anchor && ((has_ix && anchor.x != 0.0) || (has_iy && anchor.y != 0.0) || (has_iz && anchor.z != 0.0)))
	{
		self.set_error(e.line, e.col, "box() anchor= cannot shift an axis already fixed by an interval or min=/max=");
		return EVAL_ERROR~;
	}

	if (pos == 1 && !has_h && !has_d)
	{
		h = w;
		d = w;
		has_h = true;
		has_d = true;
	}
	if (!has_w || !has_h || !has_d)
	{
		self.set_error(e.line, e.col, "box() requires (s), (w, h, d), x=/y=/z= intervals, or min=/max=");
		return EVAL_ERROR~;
	}
	PolyMesh? m = mesh::prim_box(w, h, d, self.ev.allocator);
	if (catch m) return self.prim_err(e.line, e.col, "box");
	if (has_ix || has_iy || has_iz) mesh::op_move(&m, cx, cy, cz);
	if (has_anchor) apply_prim_anchor(&m, anchor, has_ix, has_iy, has_iz);
	return val_mesh(m, self.ev.allocator);
}

fn Value? EvalCtx.eval_prim_box_bounds(&self, Program* prog, Expr e, CallArg[] args)
{
	bool has_min = false;
	bool has_max = false;
	Vec3d min_pt = { 0, 0, 0 };
	Vec3d max_pt = { 0, 0, 0 };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			if (pos == 0 && v.kind == RECORD && args.len == 1)
			{
				if (v.fields != null)
				{
					foreach (&f : *v.fields)
					{
						if (f.key == "min") { min_pt = self.expect_vec3(&f.val, arg.line, arg.col, "box_bounds min")!; has_min = true; }
						else if (f.key == "max") { max_pt = self.expect_vec3(&f.val, arg.line, arg.col, "box_bounds max")!; has_max = true; }
					}
				}
			}
			else if (pos == 0)
			{
				min_pt = self.expect_vec3(&v, arg.line, arg.col, "box_bounds min")!;
				has_min = true;
			}
			else if (pos == 1)
			{
				max_pt = self.expect_vec3(&v, arg.line, arg.col, "box_bounds max")!;
				has_max = true;
			}
			else
			{
				self.set_error(arg.line, arg.col, "box_bounds() accepts (min_pt, max_pt) or (bounds_record)");
				return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "min": min_pt = self.expect_vec3(&v, arg.line, arg.col, "box_bounds min")!; has_min = true;
				case "max": max_pt = self.expect_vec3(&v, arg.line, arg.col, "box_bounds max")!; has_max = true;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'box_bounds'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_min || !has_max)
	{
		self.set_error(e.line, e.col, "box_bounds() requires (min_pt, max_pt) or a bounds record {min, max}");
		return EVAL_ERROR~;
	}
	if (max_pt.x <= min_pt.x || max_pt.y <= min_pt.y || max_pt.z <= min_pt.z)
	{
		self.set_error(e.line, e.col, "box_bounds() requires max > min on all axes");
		return EVAL_ERROR~;
	}
	Vec3d sz_v = max_pt - min_pt;
	Vec3d mid = (min_pt + max_pt) * 0.5;
	PolyMesh? m = mesh::prim_box(sz_v.x, sz_v.y, sz_v.z, self.ev.allocator);
	if (catch m) return self.prim_err(e.line, e.col, "box_bounds");
	mesh::op_move(&m, mid.x, mid.y, mid.z);
	return val_mesh(m, self.ev.allocator);
}

fn Value? EvalCtx.eval_prim_trigger_box(&self, Program* prog, Expr e, CallArg[] args)
{
	double w = 0.0;
	double h = 0.0;
	double d = 0.0;
	bool has_w = false;
	bool has_h = false;
	bool has_d = false;
	String[*] pos_names = { "w", "h", "d" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		double num = self.expect_num(&v, arg.line, arg.col, "trigger_box dimension")!;
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "trigger_box")!;
		switch (key)
		{
			case "w": case "width":  w = num; has_w = true;
			case "h": case "height": h = num; has_h = true;
			case "d": case "depth":  d = num; has_d = true;
			case "s": case "size":   w = num; h = num; d = num; has_w = true; has_h = true; has_d = true;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'trigger_box'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (!has_w)
	{
		self.set_error(e.line, e.col, "trigger_box() requires width 'w' (w, h=w, d=w)");
		return EVAL_ERROR~;
	}
	if (!has_h) h = w;
	if (!has_d) d = w;

	PolyMesh? m = mesh::prim_box(w, h, d, self.ev.allocator);
	if (catch m) return self.prim_err(e.line, e.col, "trigger_box");
	m.collider = mesh::ColliderMode.BOX;
	m.collider_is_trigger = true;
	m.collider_only = true;
	return val_mesh(m, self.ev.allocator);
}

fn Value? EvalCtx.eval_prim_heightfield(&self, Program* prog, Expr e, CallArg[] args) => @pool()
{
	double w = 10.0;
	double d = 10.0;
	int segs_x = 32;
	int segs_z = 32;
	double amp = 1.0;
	double freq = 0.25;
	int octaves = 4;
	long seed_val = 0;
	bool ridged = false;
	String img_path = "";
	sz img_line = e.line;
	sz img_col = e.col;
	double thickness = 0.5;
	bool solid = true;
	bool has_min_y = false;
	bool has_max_y = false;
	double min_y = 0.0;
	double max_y = 1.0;
	bool uv_unit = false;
	Vec4d uv_rect = { 0.0, 0.0, 1.0, 1.0 };
	mesh::HeightfieldDiagonal diagonal = QUAD;

	String[*] pos_names = { "w", "d", "segs_x", "segs_z", "amp", "freq", "octaves", "seed", "ridged", "image", "thickness", "solid" };
	sz pos = 0;
	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "heightfield")!;
		switch (key)
		{
			case "w": case "width":
				w = self.expect_num(&v, arg.line, arg.col, "heightfield w")!;
			case "d": case "depth":
				d = self.expect_num(&v, arg.line, arg.col, "heightfield d")!;
			case "segs": case "segments":
				int s = self.expect_int(&v, arg.line, arg.col, "heightfield segs")!;
				segs_x = s;
				segs_z = s;
			case "segs_x":
				segs_x = self.expect_int(&v, arg.line, arg.col, "heightfield segs_x")!;
			case "segs_z":
				segs_z = self.expect_int(&v, arg.line, arg.col, "heightfield segs_z")!;
			case "amp": case "amplitude":
				amp = self.expect_num(&v, arg.line, arg.col, "heightfield amp")!;
			case "freq": case "frequency":
				freq = self.expect_num(&v, arg.line, arg.col, "heightfield freq")!;
			case "octaves":
				octaves = self.expect_int(&v, arg.line, arg.col, "heightfield octaves")!;
			case "seed":
				seed_val = self.expect_long(&v, arg.line, arg.col, "heightfield seed")!;
			case "ridged":
				ridged = self.expect_bool(&v, arg.line, arg.col, "heightfield ridged")!;
			case "image": case "path":
				if (v.kind != STRING)
				{
					self.set_error(arg.line, arg.col, "heightfield() image must be a file path string");
					return EVAL_ERROR~;
				}
				img_path = v.str.tcopy();
				img_line = arg.line;
				img_col = arg.col;
			case "thickness":
				thickness = self.expect_num(&v, arg.line, arg.col, "heightfield thickness")!;
			case "solid":
				solid = self.expect_bool(&v, arg.line, arg.col, "heightfield solid")!;
			case "min_y":
				min_y = self.expect_num(&v, arg.line, arg.col, "heightfield min_y")!;
				has_min_y = true;
			case "max_y":
				max_y = self.expect_num(&v, arg.line, arg.col, "heightfield max_y")!;
				has_max_y = true;
			case "uv_unit":
				uv_unit = self.expect_bool(&v, arg.line, arg.col, "heightfield uv_unit")!;
			case "uv_rect":
				if ((v.kind != TUPLE && v.kind != LIST) || v.elems == null || v.elems.len() != 4)
				{
					self.set_error(arg.line, arg.col, "heightfield() uv_rect must be a 4-tuple (u0, v0, u1, v1)");
					return EVAL_ERROR~;
				}
				uv_rect = {
					self.expect_num(v.elems.get_ref(0), arg.line, arg.col, "heightfield uv_rect.u0")!,
					self.expect_num(v.elems.get_ref(1), arg.line, arg.col, "heightfield uv_rect.v0")!,
					self.expect_num(v.elems.get_ref(2), arg.line, arg.col, "heightfield uv_rect.u1")!,
					self.expect_num(v.elems.get_ref(3), arg.line, arg.col, "heightfield uv_rect.v1")!,
				};
			case "diagonal": case "diag":
				if (v.kind != STRING)
				{
					self.set_error(arg.line, arg.col, "heightfield() diagonal must be \"quad\", \"+x+z\", or \"+x-z\"");
					return EVAL_ERROR~;
				}
				switch (v.str)
				{
					case "": case "quad":
						diagonal = QUAD;
					case "+x+z": case "main":
						diagonal = POS_X_POS_Z;
					case "+x-z": case "anti":
						diagonal = POS_X_NEG_Z;
					default:
						self.set_errorf(arg.line, arg.col, "Unknown heightfield() diagonal '%s' (expected \"quad\", \"+x+z\", or \"+x-z\")", v.str);
						return EVAL_ERROR~;
				}
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'heightfield'", arg.name);
				return EVAL_ERROR~;
		}
	}

	float[] height_img = {};
	uint img_w = 0;
	uint img_h = 0;
	if (img_path.len > 0)
	{
		String resolved = self.resolve_asset_read_path(img_path, img_line, img_col, "heightfield", "image", true)!;
		defer free_owned_str(&resolved, self.ev.allocator);

		char[] bytes;
		bool owns_bytes = false;
		$if env::WASM:
			char[]? vfs_bytes = tex::vfs_get(resolved);
			if (catch vfs_bytes)
			{
				self.set_errorf(img_line, img_col, "heightfield(): failed to read image '%s' from browser VFS", img_path);
				return EVAL_ERROR~;
			}
			bytes = vfs_bytes;
		$else
			char[]? loaded = file::load(self.ev.allocator, resolved);
			if (catch loaded)
			{
				self.set_errorf(img_line, img_col, "heightfield(): failed to read image '%s'", img_path);
				return EVAL_ERROR~;
			}
			bytes = loaded;
			owns_bytes = true;
		$endif
		defer if (owns_bytes) alloc::free(self.ev.allocator, bytes);

		float[]? dec = tex::decode_height_image_f32(bytes, &img_w, &img_h, tmem);
		if (catch dec)
		{
			self.set_errorf(img_line, img_col, "heightfield(): failed to decode image '%s'", img_path);
			return EVAL_ERROR~;
		}
		if (img_w == 0 || img_h == 0 || dec.len < (sz)img_w * (sz)img_h)
		{
			self.set_errorf(img_line, img_col, "heightfield(): image '%s' is empty or truncated", img_path);
			return EVAL_ERROR~;
		}
		height_img = dec;
	}

	uint seed = (uint)((ulong)seed_val ^ ((ulong)seed_val >> 32));
	bool has_range = has_min_y || has_max_y;
	PolyMesh? m = mesh::prim_heightfield(
		self.ev.allocator,
		w, d, segs_x, segs_z,
		amp, freq, octaves, seed, ridged,
		height_img, img_w, img_h,
		thickness, solid,
		has_range: has_range,
		min_y: min_y,
		max_y: max_y,
		uv_unit: uv_unit,
		uv_rect: uv_rect,
		diagonal: diagonal
	);
	if (catch m)
	{
		self.set_error(e.line, e.col, "heightfield() received invalid dimensions, segment counts (1..2048), frequency, or thickness");
		return EVAL_ERROR~;
	}
	return val_mesh(m, self.ev.allocator);
}

fn Value? EvalCtx.eval_prim_sphere(&self, Program* prog, Expr e, CallArg[] args)
{
	double r = 0.0;
	bool has_r = false;
	bool has_segs = false;
	bool has_rings = false;
	int segs = 24;
	int rings = 16;
	String[*] pos_names = { "r", "segs", "rings" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "sphere")!;
		switch (key)
		{
			case "r": case "radius":      r = self.expect_num(&v, arg.line, arg.col, "sphere radius")!; has_r = true;
			case "segs": case "segments": segs = self.expect_int(&v, arg.line, arg.col, "sphere segs")!; has_segs = true;
			case "rings":                 rings = self.expect_int(&v, arg.line, arg.col, "sphere rings")!; has_rings = true;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sphere'", arg.name);
				return EVAL_ERROR~;
		}
	}
	if (!has_r)
	{
		self.set_error(e.line, e.col, "sphere() requires radius 'r'");
		return EVAL_ERROR~;
	}
	// Scale rings proportionally when the caller lowers segs without specifying rings explicitly.
	if (has_segs && !has_rings) rings = math::max(2, (segs * 2) / 3);
	PolyMesh? m = mesh::prim_sphere(r, segs, rings, self.ev.allocator);
	if (catch m) return self.prim_err(e.line, e.col, "sphere");
	return val_mesh(m, self.ev.allocator);
}

fn Value? EvalCtx.eval_prim_icosphere(&self, Program* prog, Expr e, CallArg[] args)
{
	double r = 0.0;
	bool has_r = false;
	int subdiv = 2;
	String[*] pos_names = { "r", "subdiv" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "icosphere")!;
		switch (key)
		{
			case "r": case "radius":                           r = self.expect_num(&v, arg.line, arg.col, "icosphere radius")!; has_r = true;
			case "subdiv": case "subdivisions": case "levels": subdiv = self.expect_int(&v, arg.line, arg.col, "icosphere subdiv")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'icosphere'", arg.name);
				return EVAL_ERROR~;
		}
	}
	if (!has_r)
	{
		self.set_error(e.line, e.col, "icosphere() requires radius 'r'");
		return EVAL_ERROR~;
	}
	PolyMesh? m = mesh::prim_icosphere(r, subdiv, self.ev.allocator);
	if (catch m) return self.prim_err(e.line, e.col, "icosphere");
	return val_mesh(m, self.ev.allocator);
}

fn Value? EvalCtx.eval_prim_cyl(&self, Program* prog, Expr e, CallArg[] args)
{
	double r = 0.0;
	double h = 0.0;
	bool has_r = false;
	bool has_h = false;
	int segs = 24;
	Axis axis = Y;
	double phase = 0.0;
	bool has_anchor = false;
	Vec3d anchor = { 0, 0, 0 };
	String[*] pos_names = { "r", "h", "segs", "axis", "phase" };
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "anchor")
		{
			anchor = self.parse_anchor_arg(prog, arg.value, arg.line, arg.col)!;
			has_anchor = true;
			continue;
		}
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "cyl")!;
		if (key == "axis")
		{
			axis = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "r": case "radius":      r = self.expect_num(&v, arg.line, arg.col, "cyl radius")!; has_r = true;
			case "h": case "height":      h = self.expect_num(&v, arg.line, arg.col, "cyl height")!; has_h = true;
			case "segs": case "segments": segs = self.expect_int(&v, arg.line, arg.col, "cyl segs")!;
			case "phase": case "phase_deg": phase = self.expect_num(&v, arg.line, arg.col, "cyl phase")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'cyl'", arg.name);
				return EVAL_ERROR~;
		}
	}
	if (!has_r || !has_h)
	{
		self.set_error(e.line, e.col, "cyl() requires radius 'r' and height 'h'");
		return EVAL_ERROR~;
	}
	PolyMesh? m = mesh::prim_cyl(r, h, segs, axis, self.ev.allocator, phase_deg: phase);
	if (catch m) return self.prim_err(e.line, e.col, "cyl");
	if (has_anchor) apply_prim_anchor(&m, anchor);
	return val_mesh(m, self.ev.allocator);
}

fn Value? EvalCtx.eval_prim_cone(&self, Program* prog, Expr e, CallArg[] args)
{
	sz n_pos = count_positional_args(args);
	bool kw_has_h = false;
	foreach (a : args)
	{
		if (a.name == "h" || a.name == "height") kw_has_h = true;
	}
	bool two_arg_pointed = (n_pos == 2 && !kw_has_h);

	double r_bot = 0.0;
	double r_top = 0.0;
	double h = 0.0;
	bool has_r_bot = false;
	bool has_h = false;
	int segs = 24;
	Axis axis = Y;
	double phase = 0.0;
	bool has_anchor = false;
	Vec3d anchor = { 0, 0, 0 };
	String[*] pointed_pos = { "r_bottom", "h" };
	String[*] frustum_pos = { "r_bottom", "r_top", "h", "segs", "axis", "phase" };
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "anchor")
		{
			anchor = self.parse_anchor_arg(prog, arg.value, arg.line, arg.col)!;
			has_anchor = true;
			continue;
		}
		String key = self.resolve_arg_key(arg, &pos, two_arg_pointed ? pointed_pos[..] : frustum_pos[..], "cone")!;
		if (key == "axis")
		{
			axis = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "r_bottom": case "r_bot": case "r": case "r1":
				r_bot = self.expect_num(&v, arg.line, arg.col, "cone r_bottom")!;
				has_r_bot = true;
			case "r_top": case "r2":
				r_top = self.expect_num(&v, arg.line, arg.col, "cone r_top")!;
			case "h": case "height":
				h = self.expect_num(&v, arg.line, arg.col, "cone height")!;
				has_h = true;
			case "segs": case "segments":
				segs = self.expect_int(&v, arg.line, arg.col, "cone segs")!;
			case "phase": case "phase_deg":
				phase = self.expect_num(&v, arg.line, arg.col, "cone phase")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'cone'", arg.name);
				return EVAL_ERROR~;
		}
	}
	if (!has_r_bot || !has_h)
	{
		self.set_error(e.line, e.col, "cone() requires (r, h) or (r_bottom, r_top, h)");
		return EVAL_ERROR~;
	}
	PolyMesh? m = mesh::prim_cone(r_bot, r_top, h, segs, axis, self.ev.allocator, phase_deg: phase);
	if (catch m) return self.prim_err(e.line, e.col, "cone");
	if (has_anchor) apply_prim_anchor(&m, anchor);
	return val_mesh(m, self.ev.allocator);
}

fn Value? EvalCtx.eval_prim_torus(&self, Program* prog, Expr e, CallArg[] args)
{
	double major_r = 0.0;
	double minor_r = 0.0;
	bool has_major = false;
	bool has_minor = false;
	int major_segs = 32;
	int minor_segs = 16;
	Axis axis = Y;
	double arc = 360.0;
	double phase = 0.0;
	String[*] pos_names = { "major_r", "minor_r", "major_segs", "minor_segs", "axis", "arc", "phase" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "torus")!;
		if (key == "axis")
		{
			axis = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "major_r": case "major":    major_r = self.expect_num(&v, arg.line, arg.col, "torus major_r")!; has_major = true;
			case "minor_r": case "minor":    minor_r = self.expect_num(&v, arg.line, arg.col, "torus minor_r")!; has_minor = true;
			case "major_segs": case "segs":  major_segs = self.expect_int(&v, arg.line, arg.col, "torus major_segs")!;
			case "minor_segs":               minor_segs = self.expect_int(&v, arg.line, arg.col, "torus minor_segs")!;
			case "arc": case "arc_deg":      arc = self.expect_num(&v, arg.line, arg.col, "torus arc")!;
			case "phase": case "phase_deg":  phase = self.expect_num(&v, arg.line, arg.col, "torus phase")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'torus'", arg.name);
				return EVAL_ERROR~;
		}
	}
	if (!has_major || !has_minor)
	{
		self.set_error(e.line, e.col, "torus() requires major_r and minor_r");
		return EVAL_ERROR~;
	}
	PolyMesh? m = mesh::prim_torus(
		major_r, minor_r, major_segs, minor_segs, axis, self.ev.allocator, arc_deg: arc, phase_deg: phase);
	if (catch m) return self.prim_err(e.line, e.col, "torus");
	return val_mesh(m, self.ev.allocator);
}

fn Value? EvalCtx.eval_prim_arch(&self, Program* prog, Expr e, CallArg[] args)
{
	double r = 0.0;
	double width = 0.0;
	double depth = 0.0;
	bool has_r = false;
	bool has_width = false;
	bool has_depth = false;
	int segs = 16;
	double arc = 180.0;
	Axis axis = Z;
	String[*] pos_names = { "r", "width", "depth", "segs", "arc", "axis" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "arch")!;
		if (key == "axis")
		{
			axis = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "r": case "radius": case "r_inner":
				r = self.expect_num(&v, arg.line, arg.col, "arch r")!;
				has_r = true;
			case "width": case "w": case "thick": case "thickness":
				width = self.expect_num(&v, arg.line, arg.col, "arch width")!;
				has_width = true;
			case "depth": case "d":
				depth = self.expect_num(&v, arg.line, arg.col, "arch depth")!;
				has_depth = true;
			case "segs": case "segments":
				segs = self.expect_int(&v, arg.line, arg.col, "arch segs")!;
			case "arc": case "arc_deg":
				arc = self.expect_num(&v, arg.line, arg.col, "arch arc")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'arch'", arg.name);
				return EVAL_ERROR~;
		}
	}
	if (!has_r || !has_width || !has_depth)
	{
		self.set_error(e.line, e.col, "arch() requires r, width, and depth");
		return EVAL_ERROR~;
	}
	PolyMesh? m = mesh::prim_arch(r, width, depth, segs, arc, axis, self.ev.allocator);
	if (catch m) return self.prim_err(e.line, e.col, "arch");
	return val_mesh(m, self.ev.allocator);
}

fn Value? EvalCtx.eval_prim_wedge(&self, Program* prog, Expr e, CallArg[] args)
{
	double w = 0.0;
	double h = 0.0;
	double d = 0.0;
	bool has_w = false;
	bool has_h = false;
	bool has_d = false;
	String[*] pos_names = { "w", "h", "d" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "wedge")!;
		switch (key)
		{
			case "w": case "width":  w = self.expect_num(&v, arg.line, arg.col, "wedge width")!; has_w = true;
			case "h": case "height": h = self.expect_num(&v, arg.line, arg.col, "wedge height")!; has_h = true;
			case "d": case "depth":  d = self.expect_num(&v, arg.line, arg.col, "wedge depth")!; has_d = true;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'wedge'", arg.name);
				return EVAL_ERROR~;
		}
	}
	if (!has_w || !has_h || !has_d)
	{
		self.set_error(e.line, e.col, "wedge() requires width 'w', height 'h', and depth 'd'");
		return EVAL_ERROR~;
	}
	PolyMesh? m = mesh::prim_wedge(w, h, d, self.ev.allocator);
	if (catch m) return self.prim_err(e.line, e.col, "wedge");
	return val_mesh(m, self.ev.allocator);
}

fn Value? EvalCtx.eval_prim_prism(&self, Program* prog, Expr e, CallArg[] args)
{
	double r = 0.0;
	double h = 0.0;
	bool has_r = false;
	bool has_h = false;
	int sides = 3;
	Axis axis = Y;
	double phase = 0.0;
	String[*] pos_names = { "r", "h", "sides", "axis", "phase" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "prism")!;
		if (key == "axis")
		{
			axis = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "r": case "radius":
				r = self.expect_num(&v, arg.line, arg.col, "prism radius")!;
				has_r = true;
			case "h": case "height":
				h = self.expect_num(&v, arg.line, arg.col, "prism height")!;
				has_h = true;
			case "sides": case "segs": case "segments": case "n":
				sides = self.expect_int(&v, arg.line, arg.col, "prism sides")!;
			case "phase": case "phase_deg":
				phase = self.expect_num(&v, arg.line, arg.col, "prism phase")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'prism'", arg.name);
				return EVAL_ERROR~;
		}
	}
	if (!has_r || !has_h)
	{
		self.set_error(e.line, e.col, "prism() requires radius 'r' and height 'h'");
		return EVAL_ERROR~;
	}
	PolyMesh? m = mesh::prim_prism(r, h, sides, axis, self.ev.allocator, phase_deg: phase);
	if (catch m) return self.prim_err(e.line, e.col, "prism");
	return val_mesh(m, self.ev.allocator, smooth_set: true);
}

fn Value? EvalCtx.eval_prim_gable(&self, Program* prog, Expr e, CallArg[] args)
{
	double span = 0.0;
	double rise = 0.0;
	double thick = 0.0;
	bool has_span = false;
	bool has_rise = false;
	bool has_thick = false;
	Axis axis = Z;
	String[*] pos_names = { "span", "rise", "thick", "axis" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "gable")!;
		if (key == "axis")
		{
			axis = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "span": case "w": case "width":
				span = self.expect_num(&v, arg.line, arg.col, "gable span")!;
				has_span = true;
			case "rise": case "h": case "height":
				rise = self.expect_num(&v, arg.line, arg.col, "gable rise")!;
				has_rise = true;
			case "thick": case "thickness": case "depth": case "d":
				thick = self.expect_num(&v, arg.line, arg.col, "gable thick")!;
				has_thick = true;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'gable'", arg.name);
				return EVAL_ERROR~;
		}
	}
	if (!has_span || !has_rise || !has_thick)
	{
		self.set_error(e.line, e.col, "gable() requires span, rise, and thick");
		return EVAL_ERROR~;
	}
	PolyMesh? m = mesh::prim_gable(span, rise, thick, axis, self.ev.allocator);
	if (catch m) return self.prim_err(e.line, e.col, "gable");
	return val_mesh(m, self.ev.allocator);
}

fn Value? EvalCtx.eval_prim_beam_between(&self, Program* prog, Expr e, CallArg[] args)
{
	Vec3d a = { 0, 0, 0 };
	Vec3d b = { 0, 0, 0 };
	double w = 0.0;
	double h = 0.0;
	double extend = 0.0;
	int segs = 0;
	bool has_a = false;
	bool has_b = false;
	bool has_w = false;
	bool has_h = false;
	bool round_true = false;
	String[*] pos_names = { "a", "b", "w", "h", "extend", "segs" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "beam_between")!;
		switch (key)
		{
			case "a": case "from": case "start":
				a = self.expect_vec3(&v, arg.line, arg.col, "beam_between a")!;
				has_a = true;
			case "b": case "to": case "end":
				b = self.expect_vec3(&v, arg.line, arg.col, "beam_between b")!;
				has_b = true;
			case "w": case "width":
				w = self.expect_num(&v, arg.line, arg.col, "beam_between w")!;
				has_w = true;
			case "h": case "height":
				h = self.expect_num(&v, arg.line, arg.col, "beam_between h")!;
				has_h = true;
			case "extend": case "ext":
				extend = self.expect_num(&v, arg.line, arg.col, "beam_between extend")!;
			case "segs": case "segments":
				segs = self.expect_int(&v, arg.line, arg.col, "beam_between segs")!;
			case "round":
				if (v.kind == BOOL)
				{
					round_true = v.flag;
				}
				else
				{
					segs = self.expect_int(&v, arg.line, arg.col, "beam_between round")!;
				}
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'beam_between'", arg.name);
				return EVAL_ERROR~;
		}
	}
	if (!has_a || !has_b || !has_w)
	{
		self.set_error(e.line, e.col, "beam_between() requires endpoints 'a', 'b', and width 'w'");
		return EVAL_ERROR~;
	}
	if (!has_h) h = w;
	if (round_true && segs == 0) segs = 12;

	PolyMesh? m = mesh::prim_beam_between(a, b, w, h, extend, segs, self.ev.allocator);
	if (catch m) return self.prim_err(e.line, e.col, "beam_between");
	return val_mesh(m, self.ev.allocator);
}

fn Value? EvalCtx.eval_prim_capsule(&self, Program* prog, Expr e, CallArg[] args)
{
	double r = 0.0;
	double h = 0.0;
	bool has_r = false;
	bool has_h = false;
	bool has_segs = false;
	bool has_rings = false;
	int segs = 24;
	int rings = 8;
	Axis axis = Y;
	String[*] pos_names = { "r", "h", "segs", "rings", "axis" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "capsule")!;
		if (key == "axis")
		{
			axis = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "r": case "radius":      r = self.expect_num(&v, arg.line, arg.col, "capsule radius")!; has_r = true;
			case "h": case "height":      h = self.expect_num(&v, arg.line, arg.col, "capsule height")!; has_h = true;
			case "segs": case "segments": segs = self.expect_int(&v, arg.line, arg.col, "capsule segs")!; has_segs = true;
			case "rings":                 rings = self.expect_int(&v, arg.line, arg.col, "capsule rings")!; has_rings = true;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'capsule'", arg.name);
				return EVAL_ERROR~;
		}
	}
	if (!has_r || !has_h)
	{
		self.set_error(e.line, e.col, "capsule() requires radius 'r' and height 'h'");
		return EVAL_ERROR~;
	}
	if (has_segs && !has_rings) rings = math::max(2, segs / 3);
	PolyMesh? m = mesh::prim_capsule(r, h, segs, rings, axis, self.ev.allocator);
	if (catch m) return self.prim_err(e.line, e.col, "capsule");
	return val_mesh(m, self.ev.allocator);
}

fn Value? EvalCtx.eval_prim_plane(&self, Program* prog, Expr e, CallArg[] args)
{
	double w = 0.0;
	double d = 0.0;
	bool has_w = false;
	bool has_d = false;
	int segs_x = 1;
	int segs_z = 1;
	String[*] pos_names = { "w", "d", "segs_x", "segs_z" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "plane")!;
		switch (key)
		{
			case "w": case "width": w = self.expect_num(&v, arg.line, arg.col, "plane width")!; has_w = true;
			case "d": case "depth": d = self.expect_num(&v, arg.line, arg.col, "plane depth")!; has_d = true;
			case "segs_x":          segs_x = self.expect_int(&v, arg.line, arg.col, "plane segs_x")!;
			case "segs_z":          segs_z = self.expect_int(&v, arg.line, arg.col, "plane segs_z")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'plane'", arg.name);
				return EVAL_ERROR~;
		}
	}
	if (!has_w || !has_d)
	{
		self.set_error(e.line, e.col, "plane() requires width 'w' and depth 'd'");
		return EVAL_ERROR~;
	}
	PolyMesh? m = mesh::prim_plane(w, d, segs_x, segs_z, self.ev.allocator);
	if (catch m) return self.prim_err(e.line, e.col, "plane");
	return val_mesh(m, self.ev.allocator);
}

fn double*? head_base_double_field(mesh::HeadBaseParams* hp, String name) @local
{
	switch (name)
	{
		case "jaw_w":        return &hp.jaw_w;
		case "chin":         return &hp.chin;
		case "cheekbones":   return &hp.cheekbones;
		case "brow":         return &hp.brow;
		case "eye_size":     return &hp.eye_size;
		case "eye_spacing":  return &hp.eye_spacing;
		case "eye_tilt":     return &hp.eye_tilt;
		case "eye_depth":    return &hp.eye_depth;
		case "nose_len":     return &hp.nose_len;
		case "nose_w":       return &hp.nose_w;
		case "nose_bridge":  return &hp.nose_bridge;
		case "lip_fullness": return &hp.lip_fullness;
		case "mouth_w":      return &hp.mouth_w;
		case "ear_scale":    return &hp.ear_scale;
		case "cranium":      return &hp.cranium;
		case "neck_thick":   return &hp.neck_thick;
		case "head_w":       return &hp.head_w;
		case "head_h":       return &hp.head_h;
		case "head_d":       return &hp.head_d;
		case "anime":        return &hp.anime;
		case "eye_height":
		case "eye_h":        return &hp.eye_height;
		case "iris_size":    return &hp.iris_size;
		case "chin_taper":   return &hp.chin_taper;
		case "eye_y":        return &hp.eye_y;
		case "nose_y":       return &hp.nose_y;
		case "mouth_y":      return &hp.mouth_y;
		default:             return EVAL_ERROR~;
	}
}

fn bool? EvalCtx.try_bind_head_base_kwarg(&self, Program* prog, CallArg arg, mesh::HeadBaseParams* hp, String fn_name, bool allow_auto = false)
{
	if (arg.name == "ear_style")
	{
		@pool()
		{
			DString word;
			word.tinit(32);
			self.parse_enum_word_arg(prog, arg.value, arg.line, arg.col, "ear_style", &word)!;
			if (allow_auto && word.str_view().to_lower_tcopy() == "auto") return true;
			mesh::EarStyle? es = mesh::parse_ear_style(word.str_view());
			if (catch es)
			{
				self.set_errorf(arg.line, arg.col, "%s() ear_style must be 'human', 'pointed' ('elf'), or 'goblin'", fn_name);
				return EVAL_ERROR~;
			}
			hp.ear_style = es;
		};
		return true;
	}
	if (arg.name == "style")
	{
		@pool()
		{
			DString word;
			word.tinit(32);
			self.parse_enum_word_arg(prog, arg.value, arg.line, arg.col, "style", &word)!;
			if (allow_auto && word.str_view().to_lower_tcopy() == "auto") return true;
			mesh::HeadStyle? hs = mesh::parse_head_style(word.str_view());
			if (catch hs)
			{
				self.set_errorf(arg.line, arg.col, "%s() style must be 'realistic', 'stylized', or 'anime' ('jrpg', 'chibi')", fn_name);
				return EVAL_ERROR~;
			}
			hp.style = hs;
		};
		return true;
	}
	if (try field = head_base_double_field(hp, arg.name))
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (allow_auto && v.kind == STRING && v.str == "auto") return true;
		*field = self.expect_num(&v, arg.line, arg.col, arg.name)!;
		return true;
	}
	if (arg.name == "include_eyes" || arg.name == "eyes")
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (allow_auto && v.kind == STRING && v.str == "auto") return true;
		hp.include_eyes = self.expect_bool(&v, arg.line, arg.col, arg.name)!;
		return true;
	}
	return false;
}

fn Value? EvalCtx.eval_prim_head_base(&self, Program* prog, Expr e, CallArg[] args)
{
	mesh::HeadBaseParams params = mesh::default_head_base_params();
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			if (pos > 0)
			{
				self.set_error(arg.line, arg.col, "head_base() accepts at most 1 positional argument (scale=1.0); pass facial parameters as keywords");
				return EVAL_ERROR~;
			}
			Value v = self.eval_expr(prog, arg.value)!;
			defer v.free();
			params.scale = self.expect_num(&v, arg.line, arg.col, "head_base scale")!;
			pos++;
			continue;
		}
		if (self.try_bind_head_base_kwarg(prog, arg, &params, "head_base")!) continue;

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (arg.name)
		{
			case "scale":
				params.scale = self.expect_num(&v, arg.line, arg.col, "head_base scale")!;
			case "subdivs": case "subdivisions":
				params.subdivs = self.expect_int(&v, arg.line, arg.col, "head_base subdivs")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'head_base'", arg.name);
				return EVAL_ERROR~;
		}
	}

	PolyMesh? m = mesh::build_head_base(params, self.ev.allocator);
	if (catch m)
	{
		self.set_error(e.line, e.col, "head_base() received invalid or out-of-range parameters");
		return EVAL_ERROR~;
	}
	return val_mesh(m, self.ev.allocator);
}

fn int? parse_hand_side_str(String s) @local => @pool()
{
	String lower = s.to_lower_tcopy();
	if (lower == "right" || lower == "r") return 1;
	if (lower == "left" || lower == "l") return -1;
	return EVAL_ERROR~;
}

fn int? EvalCtx.parse_hand_side_arg(&self, Program* prog, CallArg arg)
{
	Expr se = *prog.expr(arg.value);
	if (se.kind == IDENT && !self.has_bound_ident(se.name))
	{
		if (try side = parse_hand_side_str(se.name)) return side;
		self.set_error(arg.line, arg.col, "hand_base() side must be 1, -1, 'right', or 'left'");
		return EVAL_ERROR~;
	}
	Value v = self.eval_expr(prog, arg.value)!;
	defer v.free();
	if (v.kind == NUMBER)
	{
		int s = self.expect_int(&v, arg.line, arg.col, "hand_base side")!;
		if (s == 1 || s == -1) return s;
	}
	else if (v.kind == STRING)
	{
		if (try side = parse_hand_side_str(v.str)) return side;
	}
	self.set_error(arg.line, arg.col, "hand_base() side must be 1, -1, 'right', or 'left'");
	return EVAL_ERROR~;
}

fn Value? EvalCtx.eval_prim_hand_base(&self, Program* prog, Expr e, CallArg[] args)
{
	mesh::HandBaseParams params = mesh::default_hand_base_params();
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			if (pos > 0)
			{
				self.set_error(arg.line, arg.col, "hand_base() accepts at most 1 positional argument (scale=1.0); pass hand parameters as keywords");
				return EVAL_ERROR~;
			}
			Value v = self.eval_expr(prog, arg.value)!;
			defer v.free();
			params.scale = self.expect_num(&v, arg.line, arg.col, "hand_base scale")!;
			pos++;
			continue;
		}
		if (arg.name == "side")
		{
			params.side = self.parse_hand_side_arg(prog, arg)!;
			continue;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (arg.name)
		{
			case "scale":
				params.scale = self.expect_num(&v, arg.line, arg.col, "hand_base scale")!;
			case "curl":
				params.curl = self.expect_num(&v, arg.line, arg.col, "hand_base curl")!;
			case "spread":
				params.spread = self.expect_num(&v, arg.line, arg.col, "hand_base spread")!;
			case "thumb_curl":
				params.thumb_curl = self.expect_num(&v, arg.line, arg.col, "hand_base thumb_curl")!;
			case "finger_len":
				params.finger_len = self.expect_num(&v, arg.line, arg.col, "hand_base finger_len")!;
			case "thick": case "thickness":
				params.thick = self.expect_num(&v, arg.line, arg.col, "hand_base thick")!;
			case "subdivs": case "subdivisions":
				params.subdivs = self.expect_int(&v, arg.line, arg.col, "hand_base subdivs")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'hand_base'", arg.name);
				return EVAL_ERROR~;
		}
	}

	PolyMesh? m = mesh::build_hand_base(params, self.ev.allocator);
	if (catch m)
	{
		self.set_error(e.line, e.col, "hand_base() received invalid or out-of-range parameters");
		return EVAL_ERROR~;
	}
	return val_mesh(m, self.ev.allocator);
}

fn double*? humanoid_base_double_field(mesh::HumanoidBaseParams* p, String name) @local
{
	switch (name)
	{
		case "height":         return &p.height;
		case "build":          return &p.build;
		case "heavy":          return &p.heavy;
		case "feminine":       return &p.feminine;
		case "head_scale":     return &p.head_scale;
		case "shoulder_w":     return &p.shoulder_w;
		case "waist_w":        return &p.waist_w;
		case "hip_w":          return &p.hip_w;
		case "limb_thick":     return &p.limb_thick;
		case "hand_curl":      return &p.hand_curl;
		case "hand_spread":    return &p.hand_spread;
		case "thumb_curl":     return &p.thumb_curl;
		case "torso_len":      return &p.torso_len;
		case "leg_len":        return &p.leg_len;
		case "arm_len":        return &p.arm_len;
		case "neck_len":       return &p.neck_len;
		case "spine_arch":     return &p.spine_arch;
		case "hand_scale":     return &p.hand_scale;
		case "foot_scale":     return &p.foot_scale;
		case "wrist_thick":    return &p.wrist_thick;
		case "ankle_thick":    return &p.ankle_thick;
		case "hip_spacing":    return &p.hip_spacing;
		case "shoulder_slope": return &p.shoulder_slope;
		case "muscle_tone":    return &p.muscle_tone;
		default:               return EVAL_ERROR~;
	}
}

fn Value? EvalCtx.eval_prim_humanoid_base(&self, Program* prog, Expr e, CallArg[] args)
{
	mesh::HumanoidBaseParams params = mesh::default_humanoid_base_params();
	// Pre-scan `archetype` so it initializes the preset before any explicit overrides run.
	foreach (arg : args)
	{
		if (arg.name != "archetype") continue;
		@pool()
		{
			DString word;
			word.tinit(32);
			self.parse_enum_word_arg(prog, arg.value, arg.line, arg.col, "archetype", &word)!;
			if (word.str_view().to_lower_tcopy() == "auto") break;
			mesh::HumanoidArchetype? arch = mesh::parse_humanoid_archetype(word.str_view());
			if (catch arch)
			{
				self.set_error(arg.line, arg.col, "humanoid_base() archetype must be 'adult', 'teen', 'jrpg', 'chibi', 'heroic', or 'brute'");
				return EVAL_ERROR~;
			}
			params = mesh::humanoid_base_for_archetype(arch);
		};
		break;
	}

	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			if (pos > 0)
			{
				self.set_error(arg.line, arg.col, "humanoid_base() accepts at most 1 positional argument (height=1.80); pass body and facial parameters as keywords");
				return EVAL_ERROR~;
			}
			Value v = self.eval_expr(prog, arg.value)!;
			defer v.free();
			if (!(v.kind == STRING && v.str == "auto"))
			{
				params.height = self.expect_num(&v, arg.line, arg.col, "humanoid_base height")!;
			}
			pos++;
			continue;
		}
		if (arg.name == "archetype") continue;
		if (arg.name == "pose")
		{
			@pool()
			{
				DString word;
				word.tinit(32);
				self.parse_enum_word_arg(prog, arg.value, arg.line, arg.col, "pose", &word)!;
				if (word.str_view().to_lower_tcopy() != "auto")
				{
					mesh::HumanoidPose? hp = mesh::parse_humanoid_pose(word.str_view());
					if (catch hp)
					{
						self.set_error(arg.line, arg.col, "humanoid_base() pose must be 'apose', 'tpose', or 'relaxed'");
						return EVAL_ERROR~;
					}
					params.pose = hp;
				}
			};
			continue;
		}
		if (self.try_bind_head_base_kwarg(prog, arg, &params.head, "humanoid_base", allow_auto: true)!) continue;

		if (try field = humanoid_base_double_field(&params, arg.name))
		{
			Value v = self.eval_expr(prog, arg.value)!;
			defer v.free();
			if (v.kind == STRING && v.str == "auto") continue;
			*field = self.expect_num(&v, arg.line, arg.col, arg.name)!;
			continue;
		}
		if (arg.name == "subdivs" || arg.name == "subdivisions")
		{
			Value v = self.eval_expr(prog, arg.value)!;
			defer v.free();
			if (v.kind == STRING && v.str == "auto") continue;
			params.subdivs = self.expect_int(&v, arg.line, arg.col, "humanoid_base subdivs")!;
			continue;
		}
		self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'humanoid_base'", arg.name);
		return EVAL_ERROR~;
	}

	PolyMesh? m = mesh::build_humanoid_base(params, self.ev.allocator);
	if (catch m)
	{
		self.set_error(e.line, e.col, "humanoid_base() received invalid or out-of-range parameters");
		return EVAL_ERROR~;
	}
	return val_mesh(m, self.ev.allocator);
}

// --- VFX UV-mapped mesh generators ---

fn Value? EvalCtx.eval_vfx_prim_builtin(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	String name = e.call.callee;
	if (piped != null)
	{
		self.set_errorf(e.line, e.col, "Primitive '%s' cannot receive a piped target", name);
		return EVAL_ERROR~;
	}

	switch (name)
	{
		case "vfx_ribbon":    return self.eval_vfx_ribbon(prog, e, args);
		case "vfx_slash":     return self.eval_vfx_slash(prog, e, args);
		case "vfx_cone":      return self.eval_vfx_cone(prog, e, args);
		case "vfx_ring":      return self.eval_vfx_ring(prog, e, args);
		case "vfx_dome":      return self.eval_vfx_dome(prog, e, args);
		case "vfx_billboard": return self.eval_vfx_billboard(prog, e, args);
		default:              return EVAL_ERROR~;
	}
}

fn Value? EvalCtx.eval_vfx_ribbon(&self, Program* prog, Expr e, CallArg[] args) => @pool()
{
	List {Vec3d} pts;
	pts.tinit();
	bool has_pts = false;
	double width = 0.2;
	double twist_deg = 0.0;
	double taper = 0.0;
	int segs = 0;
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
					self.expect_vec3_list(&v, arg.line, arg.col, "vfx_ribbon points", &pts)!;
					has_pts = true;
				case 1: width = self.expect_num(&v, arg.line, arg.col, "vfx_ribbon width")!;
				case 2: twist_deg = self.expect_num(&v, arg.line, arg.col, "vfx_ribbon twist")!;
				case 3: taper = self.expect_num(&v, arg.line, arg.col, "vfx_ribbon taper")!;
				case 4: segs = self.expect_int(&v, arg.line, arg.col, "vfx_ribbon segs")!;
				default:
					self.set_error(arg.line, arg.col, "vfx_ribbon() accepts at most 5 arguments (points, width=0.2, twist=0.0, taper=0.0, segs=0)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "points": case "pts": case "path":
					self.expect_vec3_list(&v, arg.line, arg.col, "vfx_ribbon points", &pts)!;
					has_pts = true;
				case "width": case "w":
					width = self.expect_num(&v, arg.line, arg.col, "vfx_ribbon width")!;
				case "twist": case "twist_deg":
					twist_deg = self.expect_num(&v, arg.line, arg.col, "vfx_ribbon twist")!;
				case "taper":
					taper = self.expect_num(&v, arg.line, arg.col, "vfx_ribbon taper")!;
				case "segs": case "segments":
					segs = self.expect_int(&v, arg.line, arg.col, "vfx_ribbon segs")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'vfx_ribbon'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_pts)
	{
		self.set_error(e.line, e.col, "vfx_ribbon() requires 'points' list of 3-tuples");
		return EVAL_ERROR~;
	}
	PolyMesh? m = mesh::vfx_ribbon(pts.array_view(), width, twist_deg, taper, segs, self.ev.allocator);
	if (catch m)
	{
		self.set_error(e.line, e.col, "vfx_ribbon() requires >= 2 non-coincident points, width > 0, taper in [0, 1], and segs <= 256");
		return EVAL_ERROR~;
	}
	return val_mesh(m, self.ev.allocator);
}

fn Value? EvalCtx.eval_vfx_slash(&self, Program* prog, Expr e, CallArg[] args)
{
	double radius = 1.0;
	double arc_deg = 150.0;
	double width = 0.35;
	double tilt_deg = 0.0;
	double taper = 0.85;
	int segs = 32;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: radius = self.expect_num(&v, arg.line, arg.col, "vfx_slash radius")!;
				case 1: arc_deg = self.expect_num(&v, arg.line, arg.col, "vfx_slash arc")!;
				case 2: width = self.expect_num(&v, arg.line, arg.col, "vfx_slash width")!;
				case 3: tilt_deg = self.expect_num(&v, arg.line, arg.col, "vfx_slash tilt")!;
				case 4: taper = self.expect_num(&v, arg.line, arg.col, "vfx_slash taper")!;
				case 5: segs = self.expect_int(&v, arg.line, arg.col, "vfx_slash segs")!;
				default:
					self.set_error(arg.line, arg.col, "vfx_slash() accepts at most 6 arguments (radius=1.0, arc=150.0, width=0.35, tilt=0.0, taper=0.85, segs=32)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "radius": case "r":
					radius = self.expect_num(&v, arg.line, arg.col, "vfx_slash radius")!;
				case "arc": case "arc_deg":
					arc_deg = self.expect_num(&v, arg.line, arg.col, "vfx_slash arc")!;
				case "width": case "w":
					width = self.expect_num(&v, arg.line, arg.col, "vfx_slash width")!;
				case "tilt": case "tilt_deg":
					tilt_deg = self.expect_num(&v, arg.line, arg.col, "vfx_slash tilt")!;
				case "taper":
					taper = self.expect_num(&v, arg.line, arg.col, "vfx_slash taper")!;
				case "segs": case "segments":
					segs = self.expect_int(&v, arg.line, arg.col, "vfx_slash segs")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'vfx_slash'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	PolyMesh? m = mesh::vfx_slash(radius, arc_deg, width, tilt_deg, taper, segs, self.ev.allocator);
	if (catch m) return self.prim_err(e.line, e.col, "vfx_slash");
	return val_mesh(m, self.ev.allocator);
}

fn Value? EvalCtx.eval_vfx_cone(&self, Program* prog, Expr e, CallArg[] args)
{
	double r_bot = 0.15;
	double r_top = 0.8;
	double height = 1.5;
	double twist_deg = 0.0;
	int segs = 24;
	int rings = 8;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: r_bot = self.expect_num(&v, arg.line, arg.col, "vfx_cone r_bot")!;
				case 1: r_top = self.expect_num(&v, arg.line, arg.col, "vfx_cone r_top")!;
				case 2: height = self.expect_num(&v, arg.line, arg.col, "vfx_cone h")!;
				case 3: twist_deg = self.expect_num(&v, arg.line, arg.col, "vfx_cone twist")!;
				case 4: segs = self.expect_int(&v, arg.line, arg.col, "vfx_cone segs")!;
				case 5: rings = self.expect_int(&v, arg.line, arg.col, "vfx_cone rings")!;
				default:
					self.set_error(arg.line, arg.col, "vfx_cone() accepts at most 6 arguments (r_bot=0.15, r_top=0.8, h=1.5, twist=0.0, segs=24, rings=8)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "r_bot": case "r_bottom": case "r1":
					r_bot = self.expect_num(&v, arg.line, arg.col, "vfx_cone r_bot")!;
				case "r_top": case "r2":
					r_top = self.expect_num(&v, arg.line, arg.col, "vfx_cone r_top")!;
				case "h": case "height":
					height = self.expect_num(&v, arg.line, arg.col, "vfx_cone h")!;
				case "twist": case "twist_deg":
					twist_deg = self.expect_num(&v, arg.line, arg.col, "vfx_cone twist")!;
				case "segs": case "segments":
					segs = self.expect_int(&v, arg.line, arg.col, "vfx_cone segs")!;
				case "rings":
					rings = self.expect_int(&v, arg.line, arg.col, "vfx_cone rings")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'vfx_cone'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	PolyMesh? m = mesh::vfx_cone(r_bot, r_top, height, twist_deg, segs, rings, self.ev.allocator);
	if (catch m) return self.prim_err(e.line, e.col, "vfx_cone");
	return val_mesh(m, self.ev.allocator);
}

fn Value? EvalCtx.eval_vfx_ring(&self, Program* prog, Expr e, CallArg[] args)
{
	double r_inner = 0.4;
	double r_outer = 1.0;
	double dome_h = 0.0;
	int segs = 32;
	int radial_rings = 1;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: r_inner = self.expect_num(&v, arg.line, arg.col, "vfx_ring r_inner")!;
				case 1: r_outer = self.expect_num(&v, arg.line, arg.col, "vfx_ring r_outer")!;
				case 2: dome_h = self.expect_num(&v, arg.line, arg.col, "vfx_ring dome_h")!;
				case 3: segs = self.expect_int(&v, arg.line, arg.col, "vfx_ring segs")!;
				case 4: radial_rings = self.expect_int(&v, arg.line, arg.col, "vfx_ring rings")!;
				default:
					self.set_error(arg.line, arg.col, "vfx_ring() accepts at most 5 arguments (r_inner=0.4, r_outer=1.0, dome_h=0.0, segs=32, rings=1)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "r_inner": case "r_in": case "inner":
					r_inner = self.expect_num(&v, arg.line, arg.col, "vfx_ring r_inner")!;
				case "r_outer": case "r_out": case "outer":
					r_outer = self.expect_num(&v, arg.line, arg.col, "vfx_ring r_outer")!;
				case "dome_h": case "h": case "height":
					dome_h = self.expect_num(&v, arg.line, arg.col, "vfx_ring dome_h")!;
				case "segs": case "segments":
					segs = self.expect_int(&v, arg.line, arg.col, "vfx_ring segs")!;
				case "rings": case "radial_rings":
					radial_rings = self.expect_int(&v, arg.line, arg.col, "vfx_ring rings")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'vfx_ring'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	PolyMesh? m = mesh::vfx_ring(r_inner, r_outer, dome_h, segs, radial_rings, self.ev.allocator);
	if (catch m) return self.prim_err(e.line, e.col, "vfx_ring");
	return val_mesh(m, self.ev.allocator);
}

fn Value? EvalCtx.eval_vfx_dome(&self, Program* prog, Expr e, CallArg[] args)
{
	double radius = 1.0;
	double height_frac = 0.5;
	int segs = 24;
	int rings = 12;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: radius = self.expect_num(&v, arg.line, arg.col, "vfx_dome r")!;
				case 1: height_frac = self.expect_num(&v, arg.line, arg.col, "vfx_dome height_frac")!;
				case 2: segs = self.expect_int(&v, arg.line, arg.col, "vfx_dome segs")!;
				case 3: rings = self.expect_int(&v, arg.line, arg.col, "vfx_dome rings")!;
				default:
					self.set_error(arg.line, arg.col, "vfx_dome() accepts at most 4 arguments (r=1.0, height_frac=0.5, segs=24, rings=12)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "r": case "radius":
					radius = self.expect_num(&v, arg.line, arg.col, "vfx_dome r")!;
				case "height_frac":
					height_frac = self.expect_num(&v, arg.line, arg.col, "vfx_dome height_frac")!;
				case "segs": case "segments":
					segs = self.expect_int(&v, arg.line, arg.col, "vfx_dome segs")!;
				case "rings":
					rings = self.expect_int(&v, arg.line, arg.col, "vfx_dome rings")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'vfx_dome'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	PolyMesh? m = mesh::vfx_dome(radius, height_frac, segs, rings, self.ev.allocator);
	if (catch m) return self.prim_err(e.line, e.col, "vfx_dome");
	return val_mesh(m, self.ev.allocator);
}

fn Value? EvalCtx.eval_vfx_billboard(&self, Program* prog, Expr e, CallArg[] args)
{
	double w = 1.0;
	double h = 1.0;
	bool has_h = false;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: w = self.expect_num(&v, arg.line, arg.col, "vfx_billboard w")!;
				case 1: h = self.expect_num(&v, arg.line, arg.col, "vfx_billboard h")!; has_h = true;
				default:
					self.set_error(arg.line, arg.col, "vfx_billboard() accepts at most 2 arguments (w=1.0, h=1.0)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "w": case "width":
					w = self.expect_num(&v, arg.line, arg.col, "vfx_billboard w")!;
				case "h": case "height":
					h = self.expect_num(&v, arg.line, arg.col, "vfx_billboard h")!;
					has_h = true;
				case "s": case "size":
					double s = self.expect_num(&v, arg.line, arg.col, "vfx_billboard size")!;
					w = s;
					h = s;
					has_h = true;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'vfx_billboard'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (pos == 1 && !has_h) h = w;
	PolyMesh? m = mesh::vfx_billboard(w, h, self.ev.allocator);
	if (catch m) return self.prim_err(e.line, e.col, "vfx_billboard");
	return val_mesh(m, self.ev.allocator);
}


// --- 2D & Curve Solid Builders + GLB Import ---

fn Value? EvalCtx.eval_builder_builtin(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	String name = e.call.callee;
	if (piped != null)
	{
		self.set_errorf(e.line, e.col, "'%s' cannot receive a piped target", name);
		return EVAL_ERROR~;
	}

	switch (name)
	{
		case "bezier":    return self.eval_builder_bezier(prog, e, args);
		case "spline":    return self.eval_builder_spline(prog, e, args);
		case "extrude2d": return self.eval_builder_extrude2d(prog, e, args);
		case "lathe":     return self.eval_builder_lathe(prog, e, args);
		case "loft":      return self.eval_builder_loft(prog, e, args);
		case "sweep":     return self.eval_builder_sweep(prog, e, args);
		case "tube":      return self.eval_builder_tube(prog, e, args);
		case "skin_tree":   return self.eval_builder_skin_tree(prog, e, args);
		case "load":
		case "import_mesh": return self.eval_builder_load(prog, e, args);
		default:            return EVAL_ERROR~;
	}
}

fn Vec3d? EvalCtx.parse_skin_radii(&self, Value* v, sz line, sz col)
{
	if (v.kind == NUMBER)
	{
		double r = self.expect_num(v, line, col, "skin_tree radius")!;
		return { r, r, r };
	}
	if ((v.kind == TUPLE || v.kind == LIST) && v.elems != null && v.elems.len() == 3)
	{
		return self.expect_vec3(v, line, col, "skin_tree radii");
	}
	self.set_error(line, col, "skin_tree() radii must be a number r or a 3-tuple (rx, ry, rz)");
	return EVAL_ERROR~;
}

fn void? EvalCtx.parse_skin_parent(
	&self,
	Value* v,
	sz node_idx,
	sz node_count,
	sz line,
	sz col,
	int* out_parent,
	String* out_parent_name,
	bool* out_has_name)
{
	*out_has_name = false;
	*out_parent_name = "";
	if (v.kind == NUMBER)
	{
		int pidx = self.expect_int(v, line, col, "skin_tree parent")!;
		if (pidx < -1 || pidx >= (int)node_count || pidx == (int)node_idx)
		{
			self.set_errorf(line, col, "skin_tree() node %d parent index %d is out of range or self-referential", node_idx, pidx);
			return EVAL_ERROR~;
		}
		*out_parent = pidx;
		return;
	}
	if (v.kind == STRING)
	{
		if (v.str.len == 0)
		{
			*out_parent = -1;
			return;
		}
		*out_parent = -1;
		*out_parent_name = v.str;
		*out_has_name = true;
		return;
	}
	self.set_errorf(line, col, "skin_tree() node %d parent must be an integer index, a parent name string, or \"\" / -1", node_idx);
	return EVAL_ERROR~;
}

fn Value? EvalCtx.eval_builder_skin_tree(&self, Program* prog, Expr e, CallArg[] args) => @pool()
{
	Value nodes_val;
	defer nodes_val.free();
	bool has_nodes = false;
	mesh::SkinTreeOptions opts = { .subdivs = 0, .limb_segments = 1, .uv_weight = 0.0f };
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
					nodes_val.free();
					nodes_val = v;
					v = {};
					has_nodes = true;
				case 1:
					opts.subdivs = self.expect_int(&v, arg.line, arg.col, "skin_tree subdivs")!;
				case 2:
					opts.limb_segments = self.expect_int(&v, arg.line, arg.col, "skin_tree limb_segments")!;
				case 3:
					opts.uv_weight = (float)self.expect_num(&v, arg.line, arg.col, "skin_tree uv_weight")!;
				default:
					self.set_error(arg.line, arg.col, "skin_tree() accepts at most 4 positional arguments (nodes, subdivs=0, limb_segments=1, uv_weight=0.0)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "nodes":
					nodes_val.free();
					nodes_val = v;
					v = {};
					has_nodes = true;
				case "subdivs": case "subdivisions": case "levels":
					opts.subdivs = self.expect_int(&v, arg.line, arg.col, "skin_tree subdivs")!;
				case "limb_segments": case "segs": case "segments":
					opts.limb_segments = self.expect_int(&v, arg.line, arg.col, "skin_tree limb_segments")!;
				case "uv_weight":
					opts.uv_weight = (float)self.expect_num(&v, arg.line, arg.col, "skin_tree uv_weight")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'skin_tree'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_nodes || (nodes_val.kind != LIST && nodes_val.kind != TUPLE) || nodes_val.elems == null || nodes_val.elems.len() == 0)
	{
		self.set_error(e.line, e.col, "skin_tree() requires a non-empty list of joint node tuples");
		return EVAL_ERROR~;
	}

	sz n = nodes_val.elems.len();
	mesh::SkinNode[] skin_nodes = alloc::new_array(tmem, mesh::SkinNode, n);
	String[] parent_names = alloc::new_array(tmem, String, n);
	bool[] has_parent_name = alloc::new_array(tmem, bool, n);
	HashMap {String, int} name_to_idx;
	name_to_idx.tinit(n * 2 + 8);

	for (sz i = 0; i < n; i++)
	{
		Value* item = nodes_val.elems.get_ref(i);
		if ((item.kind != TUPLE && item.kind != LIST) || item.elems == null)
		{
			self.set_errorf(e.line, e.col, "skin_tree() node %d must be a tuple or list", i);
			return EVAL_ERROR~;
		}
		sz ilen = item.elems.len();
		if (ilen < 2 || ilen > 6)
		{
			self.set_errorf(e.line, e.col, "skin_tree() node %d must have 2..6 elements", i);
			return EVAL_ERROR~;
		}

		mesh::SkinNode sn = { .parent = -1 };
		Value* e0 = item.elems.get_ref(0);

		if (ilen == 2)
		{
			sn.pos = self.expect_vec3(e0, e.line, e.col, "skin_tree node pos")!;
			sn.radii = self.parse_skin_radii(item.elems.get_ref(1), e.line, e.col)!;
			sn.parent = i == 0 ? -1 : (int)(i - 1);
		}
		else if (ilen == 3 && (e0.kind == TUPLE || e0.kind == LIST))
		{
			sn.pos = self.expect_vec3(e0, e.line, e.col, "skin_tree node pos")!;
			sn.radii = self.parse_skin_radii(item.elems.get_ref(1), e.line, e.col)!;
			self.parse_skin_parent(
				item.elems.get_ref(2), i, n, e.line, e.col,
				&sn.parent, &parent_names[i], &has_parent_name[i])!;
		}
		else
		{
			if (e0.kind != STRING)
			{
				self.set_errorf(e.line, e.col, "skin_tree() node %d first element must be a node name string (or (x, y, z) pos for 2/3-tuples)", i);
				return EVAL_ERROR~;
			}
			sn.name = e0.str;
			sn.pos = self.expect_vec3(item.elems.get_ref(1), e.line, e.col, "skin_tree node pos")!;
			sn.radii = self.parse_skin_radii(item.elems.get_ref(2), e.line, e.col)!;

			if (ilen == 3)
			{
				sn.parent = -1;
				sn.tag = sn.name;
			}
			else
			{
				self.parse_skin_parent(
					item.elems.get_ref(3), i, n, e.line, e.col,
					&sn.parent, &parent_names[i], &has_parent_name[i])!;
				if (ilen >= 5)
				{
					Value* e4 = item.elems.get_ref(4);
					if (e4.kind != STRING)
					{
						self.set_errorf(e.line, e.col, "skin_tree() node %d tag must be a string", i);
						return EVAL_ERROR~;
					}
					sn.tag = e4.str;
				}
				else
				{
					sn.tag = sn.name;
				}
				if (ilen == 6)
				{
					sn.roll_deg = self.expect_num(item.elems.get_ref(5), e.line, e.col, "skin_tree node roll_deg")!;
				}
			}
		}

		if (sn.name.len > 0)
		{
			if (name_to_idx.has_key(sn.name))
			{
				self.set_errorf(e.line, e.col, "skin_tree(): duplicate node name '%s'", sn.name);
				return EVAL_ERROR~;
			}
			name_to_idx[sn.name] = (int)i;
		}
		skin_nodes[i] = sn;
	}

	for (sz i = 0; i < n; i++)
	{
		if (!has_parent_name[i]) continue;
		if (try pidx = name_to_idx[parent_names[i]])
		{
			if (pidx == (int)i)
			{
				self.set_errorf(e.line, e.col, "skin_tree(): node '%s' cannot be its own parent", parent_names[i]);
				return EVAL_ERROR~;
			}
			skin_nodes[i].parent = pidx;
		}
		else
		{
			self.set_errorf(e.line, e.col, "skin_tree(): node %d references unknown parent '%s'", i, parent_names[i]);
			return EVAL_ERROR~;
		}
	}

	PolyMesh? built = mesh::build_skin_tree(skin_nodes, opts, self.ev.allocator);
	if (catch built)
	{
		self.set_error(e.line, e.col, "skin_tree() received invalid topology, cycles, zero-length bones, collinear hub branches, or out-of-range options");
		return EVAL_ERROR~;
	}
	return val_mesh(built, self.ev.allocator);
}

fn Value? EvalCtx.eval_builder_bezier(&self, Program* prog, Expr e, CallArg[] args) => @pool()
{
	List {Vec3d} pts;
	pts.tinit();
	bool has_pts = false;
	int segs = 24;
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
					self.expect_vec3_list(&v, arg.line, arg.col, "bezier pts", &pts)!;
					has_pts = true;
				case 1:
					segs = self.expect_int(&v, arg.line, arg.col, "bezier segs")!;
				default:
					self.set_error(arg.line, arg.col, "bezier() accepts at most 2 arguments (pts, segs=24)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "pts": case "points": case "control_pts":
					self.expect_vec3_list(&v, arg.line, arg.col, "bezier pts", &pts)!;
					has_pts = true;
				case "segs": case "segments":
					segs = self.expect_int(&v, arg.line, arg.col, "bezier segs")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'bezier'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_pts)
	{
		self.set_error(e.line, e.col, "bezier() requires control points 'pts'");
		return EVAL_ERROR~;
	}

	List {Vec3d}? sampled = mesh::eval_bezier(pts.array_view(), segs, tmem);
	if (catch sampled)
	{
		self.set_error(e.line, e.col, "bezier() requires >= 2 finite 3D points and segs in 1..256");
		return EVAL_ERROR~;
	}

	Value out = val_seq(LIST, self.ev.allocator, sampled.len());
	foreach (p : sampled) out.elems.push(val_vec3_tuple(p, self.ev.allocator));
	return out;
}

fn Value? EvalCtx.eval_builder_spline(&self, Program* prog, Expr e, CallArg[] args) => @pool()
{
	List {Vec3d} pts;
	pts.tinit();
	bool has_pts = false;
	int segs = 24;
	bool closed = false;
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
					self.expect_vec3_list(&v, arg.line, arg.col, "spline pts", &pts)!;
					has_pts = true;
				case 1:
					segs = self.expect_int(&v, arg.line, arg.col, "spline segs")!;
				case 2:
					closed = self.expect_bool(&v, arg.line, arg.col, "spline closed")!;
				default:
					self.set_error(arg.line, arg.col, "spline() accepts at most 3 arguments (pts, segs=24, closed=false)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "pts": case "points": case "control_pts":
					self.expect_vec3_list(&v, arg.line, arg.col, "spline pts", &pts)!;
					has_pts = true;
				case "segs": case "segments":
					segs = self.expect_int(&v, arg.line, arg.col, "spline segs")!;
				case "closed":
					closed = self.expect_bool(&v, arg.line, arg.col, "spline closed")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'spline'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_pts)
	{
		self.set_error(e.line, e.col, "spline() requires control points 'pts'");
		return EVAL_ERROR~;
	}

	List {Vec3d}? sampled = mesh::eval_spline(pts.array_view(), segs, closed, tmem);
	if (catch sampled)
	{
		self.set_error(e.line, e.col, "spline() requires >= 2 finite 3D points and segs in 1..256");
		return EVAL_ERROR~;
	}

	Value out = val_seq(LIST, self.ev.allocator, sampled.len());
	foreach (p : sampled) out.elems.push(val_vec3_tuple(p, self.ev.allocator));
	return out;
}

fn void? EvalCtx.parse_holes_list(&self, Value* v, sz line, sz col, List {Vec2d[]}* out_holes)
{
	if (v.kind != LIST && v.kind != TUPLE)
	{
		self.set_error(line, col, "extrude2d() 'holes' must be a list of 2D point lists");
		return EVAL_ERROR~;
	}
	out_holes.clear();
	foreach (&hole_val : *v.elems)
	{
		List {Vec2d} ring;
		ring.tinit();
		self.expect_vec2_list(hole_val, line, col, "extrude2d hole", &ring)!;
		out_holes.push(ring.array_view());
	}
}

fn Value? EvalCtx.eval_builder_offset2d(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	List {Vec2d} pts;
	pts.tinit();
	bool has_pts = false;
	bool has_delta = false;
	double delta = 0.0;
	bool closed = true;
	double miter_limit = 4.0;
	sz pos = 0;

	if (piped != null)
	{
		self.expect_vec2_list(piped, e.line, e.col, "offset2d pts", &pts)!;
		has_pts = true;
		pos = 1;
	}

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();

		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0:
					self.expect_vec2_list(&v, arg.line, arg.col, "offset2d pts", &pts)!;
					has_pts = true;
				case 1:
					delta = self.expect_num(&v, arg.line, arg.col, "offset2d delta")!;
					has_delta = true;
				case 2:
					closed = self.expect_bool(&v, arg.line, arg.col, "offset2d closed")!;
				case 3:
					miter_limit = self.expect_num(&v, arg.line, arg.col, "offset2d miter_limit")!;
				default:
					self.set_error(arg.line, arg.col, "offset2d() accepts at most 4 positional arguments (pts, delta, closed=true, miter_limit=4.0)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "pts": case "profile": case "outer":
					self.expect_vec2_list(&v, arg.line, arg.col, "offset2d pts", &pts)!;
					has_pts = true;
				case "delta": case "dist": case "d":
					delta = self.expect_num(&v, arg.line, arg.col, "offset2d delta")!;
					has_delta = true;
				case "closed":
					closed = self.expect_bool(&v, arg.line, arg.col, "offset2d closed")!;
				case "miter_limit":
					miter_limit = self.expect_num(&v, arg.line, arg.col, "offset2d miter_limit")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'offset2d'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_pts || !has_delta)
	{
		self.set_error(e.line, e.col, "offset2d() requires (pts, delta)");
		return EVAL_ERROR~;
	}

	List {Vec2d}? offset_pts = mesh::offset_ring_2d(pts.array_view(), delta, closed, miter_limit, tmem);
	if (catch offset_pts)
	{
		self.set_error(e.line, e.col, "offset2d() received degenerate polygon, polyline, or invalid delta/miter_limit");
		return EVAL_ERROR~;
	}

	Value out = val_seq(LIST, self.ev.allocator, offset_pts.len());
	foreach (p : offset_pts) out.elems.push(val_vec2_tuple(p, self.ev.allocator));
	return out;
}

fn Value? EvalCtx.eval_builder_arc2d(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	if (piped != null)
	{
		self.set_error(e.line, e.col, "'arc2d' cannot receive a piped target");
		return EVAL_ERROR~;
	}
	double rx = 0.0;
	double ry = 0.0;
	bool has_r = false;
	bool has_rx = false;
	bool has_ry = false;
	double start_deg = 0.0;
	double end_deg = 90.0;
	bool has_start = false;
	bool has_end = false;
	int segs = 16;
	Vec2d center = { 0.0, 0.0 };
	bool closed = false;
	String[*] pos_names = { "r", "start", "end", "segs" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "arc2d")!;
		switch (key)
		{
			case "r": case "radius":
				double r = self.expect_num(&v, arg.line, arg.col, "arc2d r")!;
				if (!has_rx) rx = r;
				if (!has_ry) ry = r;
				has_r = true;
			case "rx":
				rx = self.expect_num(&v, arg.line, arg.col, "arc2d rx")!;
				has_rx = true;
			case "ry":
				ry = self.expect_num(&v, arg.line, arg.col, "arc2d ry")!;
				has_ry = true;
			case "start": case "start_deg": case "a0":
				start_deg = self.expect_num(&v, arg.line, arg.col, "arc2d start")!;
				has_start = true;
			case "end": case "end_deg": case "a1":
				end_deg = self.expect_num(&v, arg.line, arg.col, "arc2d end")!;
				has_end = true;
			case "segs": case "segments":
				segs = self.expect_int(&v, arg.line, arg.col, "arc2d segs")!;
			case "center": case "c":
				center = self.expect_vec2(&v, arg.line, arg.col, "arc2d center")!;
			case "closed":
				closed = self.expect_bool(&v, arg.line, arg.col, "arc2d closed")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'arc2d'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (!has_r && !(has_rx && has_ry))
	{
		self.set_error(e.line, e.col, "arc2d() requires r (or both rx and ry)");
		return EVAL_ERROR~;
	}
	if (!has_start || !has_end)
	{
		self.set_error(e.line, e.col, "arc2d() requires start and end angles in degrees");
		return EVAL_ERROR~;
	}
	if (rx <= 0.0 || ry <= 0.0)
	{
		self.set_error(e.line, e.col, "arc2d() radii must be > 0");
		return EVAL_ERROR~;
	}
	if (segs < 1 || segs > (int)MAX_RANGE_LEN)
	{
		self.set_errorf(e.line, e.col, "arc2d() segs must be in 1..%d", MAX_RANGE_LEN);
		return EVAL_ERROR~;
	}

	sz count = closed ? (sz)segs : (sz)segs + 1;
	Value out = val_seq(LIST, self.ev.allocator, count);
	defer catch out.free();
	double span = end_deg - start_deg;
	for (sz i = 0; i < count; i++)
	{
		double deg = (!closed && i == (sz)segs) ? end_deg : (start_deg + span * ((double)i / (double)segs));
		double rad = kmath::deg_to_rad(deg);
		out.elems.push(val_vec2_tuple({ center.x + rx * math::cos(rad), center.y + ry * math::sin(rad) }, self.ev.allocator));
	}
	return out;
}

fn Value? EvalCtx.eval_builder_arch2d(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	if (piped != null)
	{
		self.set_error(e.line, e.col, "'arch2d' cannot receive a piped target");
		return EVAL_ERROR~;
	}
	double w = 0.0;
	double h = 0.0;
	bool has_w = false;
	bool has_h = false;
	double spring = 0.0;
	bool has_spring = false;
	int segs = 12;
	double cx = 0.0;
	double base_y = 0.0;
	String[*] pos_names = { "w", "h", "spring", "segs", "center_x", "base_y" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "arch2d")!;
		switch (key)
		{
			case "w": case "width":
				w = self.expect_num(&v, arg.line, arg.col, "arch2d w")!;
				has_w = true;
			case "h": case "height":
				h = self.expect_num(&v, arg.line, arg.col, "arch2d h")!;
				has_h = true;
			case "spring":
				spring = self.expect_num(&v, arg.line, arg.col, "arch2d spring")!;
				has_spring = true;
			case "segs": case "segments":
				segs = self.expect_int(&v, arg.line, arg.col, "arch2d segs")!;
			case "center_x": case "cx":
				cx = self.expect_num(&v, arg.line, arg.col, "arch2d center_x")!;
			case "base_y": case "y0":
				base_y = self.expect_num(&v, arg.line, arg.col, "arch2d base_y")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'arch2d'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (!has_w || !has_h)
	{
		self.set_error(e.line, e.col, "arch2d() requires w and h");
		return EVAL_ERROR~;
	}
	if (w <= 0.0 || h <= 0.0)
	{
		self.set_error(e.line, e.col, "arch2d() w and h must be > 0");
		return EVAL_ERROR~;
	}
	if (!has_spring) spring = math::max(0.0, h - w * 0.5);
	if (spring < 0.0 || spring >= h)
	{
		self.set_error(e.line, e.col, "arch2d() requires 0 <= spring < h");
		return EVAL_ERROR~;
	}
	if (segs < 2 || segs > (int)MAX_RANGE_LEN)
	{
		self.set_errorf(e.line, e.col, "arch2d() segs must be in 2..%d", MAX_RANGE_LEN);
		return EVAL_ERROR~;
	}

	double rx = w * 0.5;
	double ry = h - spring;
	bool skip_ends = (spring <= 1e-12);
	Value out = val_seq(LIST, self.ev.allocator, (sz)segs + 3);
	out.elems.push(val_vec2_tuple({ cx - rx, base_y }, self.ev.allocator));
	out.elems.push(val_vec2_tuple({ cx + rx, base_y }, self.ev.allocator));
	for (int i = 0; i <= segs; i++)
	{
		if (skip_ends && (i == 0 || i == segs)) continue;
		double rad = kmath::deg_to_rad(180.0 * ((double)i / (double)segs));
		out.elems.push(val_vec2_tuple({ cx + rx * math::cos(rad), base_y + spring + ry * math::sin(rad) }, self.ev.allocator));
	}
	return out;
}

fn Value? EvalCtx.eval_builder_extrude2d(&self, Program* prog, Expr e, CallArg[] args) => @pool()
{
	sz n_pos = count_positional_args(args);
	bool kw_has_h0 = false;
	bool kw_has_h1 = false;
	foreach (a : args)
	{
		if (a.name == "h0") kw_has_h0 = true;
		if (a.name == "h1") kw_has_h1 = true;
	}

	List {Vec2d} outer;
	outer.tinit();
	List {Vec2d[]} holes;
	holes.tinit();
	bool has_outer = false;
	bool has_h0 = false;
	bool has_h1 = false;
	bool used_height_shorthand = false;
	double h0 = 0.0;
	double h1 = 0.0;
	bool has_wall = false;
	double wall = 0.0;
	bool open = false;
	double miter_limit = 4.0;
	Axis axis = Y;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "axis"
			|| (arg.name.len == 0 && ((!used_height_shorthand && pos == 4) || (used_height_shorthand && pos == 3))))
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
					self.expect_vec2_list(&v, arg.line, arg.col, "extrude2d outer", &outer)!;
					has_outer = true;
				case 1:
					double num = self.expect_num(&v, arg.line, arg.col, "extrude2d height")!;
					if (n_pos == 2 && !kw_has_h0 && !kw_has_h1)
					{
						h0 = 0.0;
						h1 = num;
						has_h0 = true;
						has_h1 = true;
						used_height_shorthand = true;
					}
					else
					{
						h0 = num;
						has_h0 = true;
					}
				case 2:
					if (v.kind == LIST && !kw_has_h0 && !kw_has_h1)
					{
						h1 = h0;
						h0 = 0.0;
						has_h1 = true;
						used_height_shorthand = true;
						self.parse_holes_list(&v, arg.line, arg.col, &holes)!;
					}
					else
					{
						h1 = self.expect_num(&v, arg.line, arg.col, "extrude2d h1")!;
						has_h1 = true;
					}
				case 3:
					self.parse_holes_list(&v, arg.line, arg.col, &holes)!;
				default:
					self.set_error(arg.line, arg.col, "extrude2d() accepts at most 5 positional arguments (outer, h0, h1, holes=[], axis=y)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "outer": case "profile": case "pts":
					self.expect_vec2_list(&v, arg.line, arg.col, "extrude2d outer", &outer)!;
					has_outer = true;
				case "h0":
					h0 = self.expect_num(&v, arg.line, arg.col, "extrude2d h0")!;
					has_h0 = true;
				case "h1":
					h1 = self.expect_num(&v, arg.line, arg.col, "extrude2d h1")!;
					has_h1 = true;
				case "h": case "height":
					h0 = 0.0;
					h1 = self.expect_num(&v, arg.line, arg.col, "extrude2d height")!;
					has_h0 = true;
					has_h1 = true;
				case "holes":
					self.parse_holes_list(&v, arg.line, arg.col, &holes)!;
				case "wall":
					wall = self.expect_num(&v, arg.line, arg.col, "extrude2d wall")!;
					has_wall = true;
				case "open":
					open = self.expect_bool(&v, arg.line, arg.col, "extrude2d open")!;
				case "miter_limit":
					miter_limit = self.expect_num(&v, arg.line, arg.col, "extrude2d miter_limit")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'extrude2d'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_outer || !has_h0 || !has_h1)
	{
		self.set_error(e.line, e.col, "extrude2d() requires (outer, height) or (outer, h0, h1)");
		return EVAL_ERROR~;
	}

	if (has_wall && math::abs(wall) > 0.0)
	{
		if (holes.len() > 0)
		{
			self.set_error(e.line, e.col, "extrude2d() cannot combine 'wall' with 'holes'");
			return EVAL_ERROR~;
		}
		PolyMesh? m = mesh::build_extrude2d_shell(outer.array_view(), h0, h1, wall, open, axis, miter_limit, self.ev.allocator);
		if (catch m)
		{
			self.set_error(e.line, e.col, "extrude2d(wall=...) received degenerate, self-intersecting, or over-thick wall polygon");
			return EVAL_ERROR~;
		}
		return val_mesh(m, self.ev.allocator);
	}
	if (open)
	{
		self.set_error(e.line, e.col, "extrude2d() 'open=true' requires a non-zero 'wall' thickness");
		return EVAL_ERROR~;
	}

	PolyMesh? m = mesh::build_extrude2d(outer.array_view(), h0, h1, holes.array_view(), axis, self.ev.allocator);
	if (catch m)
	{
		self.set_error(e.line, e.col, "extrude2d() received degenerate polygon, holes, or zero height");
		return EVAL_ERROR~;
	}
	return val_mesh(m, self.ev.allocator);
}

fn Value? EvalCtx.eval_builder_lathe(&self, Program* prog, Expr e, CallArg[] args) => @pool()
{
	List {Vec2d} profile;
	profile.tinit();
	bool has_profile = false;
	int segs = 32;
	double angle = 360.0;
	Axis axis = Y;
	sz pos = 0;

	foreach (arg : args)
	{
		if ((arg.name.len == 0 && pos == 3) || arg.name == "axis")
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
					self.expect_vec2_list(&v, arg.line, arg.col, "lathe profile", &profile)!;
					has_profile = true;
				case 1:
					segs = self.expect_int(&v, arg.line, arg.col, "lathe segs")!;
				case 2:
					angle = self.expect_num(&v, arg.line, arg.col, "lathe angle")!;
				default:
					self.set_error(arg.line, arg.col, "lathe() accepts at most 4 arguments (profile, segs=32, angle=360, axis=y)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "profile": case "pts":
					self.expect_vec2_list(&v, arg.line, arg.col, "lathe profile", &profile)!;
					has_profile = true;
				case "segs": case "segments":
					segs = self.expect_int(&v, arg.line, arg.col, "lathe segs")!;
				case "angle": case "angle_deg":
					angle = self.expect_num(&v, arg.line, arg.col, "lathe angle")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'lathe'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_profile)
	{
		self.set_error(e.line, e.col, "lathe() requires a 2D (r, h) profile list");
		return EVAL_ERROR~;
	}

	PolyMesh? m = mesh::build_lathe(profile.array_view(), segs, angle, axis, self.ev.allocator);
	if (catch m)
	{
		self.set_error(e.line, e.col, "lathe() received invalid profile, segment count, or angle");
		return EVAL_ERROR~;
	}
	return val_mesh(m, self.ev.allocator);
}

fn mesh::LoftCapMode? EvalCtx.parse_loft_cap_arg(&self, Program* prog, ExprId eid, sz line, sz col, String fn_name)
{
	Expr arg = *prog.expr(eid);
	if (arg.kind == IDENT && !self.has_bound_ident(arg.name))
	{
		if (try mode = mesh::parse_loft_cap_mode(arg.name)) return mode;
	}
	Value v = self.eval_expr(prog, eid)!;
	defer v.free();
	if (v.kind == STRING)
	{
		if (try mode = mesh::parse_loft_cap_mode(v.str)) return mode;
		self.set_errorf(line, col, "Unknown %s cap mode '%s' (expected 'flat', 'dome', or 'point')", fn_name, v.str);
		return EVAL_ERROR~;
	}
	self.set_errorf(line, col, "%s() cap mode must be 'flat', 'dome', or 'point'", fn_name);
	return EVAL_ERROR~;
}

fn Value? EvalCtx.eval_builder_loft(&self, Program* prog, Expr e, CallArg[] args) => @pool()
{
	Value sections_val;
	defer sections_val.free();
	bool has_sections = false;
	bool closed_caps = true;
	bool closed_loop = false;
	bool align = true;
	mesh::LoftCapMode cap_both = FLAT;
	bool has_cap_start = false;
	mesh::LoftCapMode cap_start_override = FLAT;
	bool has_cap_end = false;
	mesh::LoftCapMode cap_end_override = FLAT;
	Axis axis = Y;
	sz pos = 0;

	foreach (arg : args)
	{
		if ((arg.name.len == 0 && pos == 3) || arg.name == "axis")
		{
			axis = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			if (arg.name.len == 0) pos++;
			continue;
		}
		if (arg.name == "cap")
		{
			cap_both = self.parse_loft_cap_arg(prog, arg.value, arg.line, arg.col, "loft")!;
			continue;
		}
		if (arg.name == "cap_start")
		{
			cap_start_override = self.parse_loft_cap_arg(prog, arg.value, arg.line, arg.col, "loft")!;
			has_cap_start = true;
			continue;
		}
		if (arg.name == "cap_end")
		{
			cap_end_override = self.parse_loft_cap_arg(prog, arg.value, arg.line, arg.col, "loft")!;
			has_cap_end = true;
			continue;
		}
		if ((arg.name.len == 0 && pos == 0) || arg.name == "sections")
		{
			sections_val.free();
			sections_val = self.eval_expr(prog, arg.value)!;
			has_sections = true;
			if (arg.name.len == 0) pos++;
			continue;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 1: closed_caps = self.expect_bool(&v, arg.line, arg.col, "loft closed_caps")!;
				case 2: closed_loop = self.expect_bool(&v, arg.line, arg.col, "loft closed_loop")!;
				default:
					self.set_error(arg.line, arg.col, "loft() accepts at most 4 positional arguments (sections, closed_caps=true, closed_loop=false, axis=y)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "closed_caps": case "caps":
					closed_caps = self.expect_bool(&v, arg.line, arg.col, "loft closed_caps")!;
				case "closed_loop": case "loop": case "closed":
					closed_loop = self.expect_bool(&v, arg.line, arg.col, "loft closed_loop")!;
				case "align":
					align = self.expect_bool(&v, arg.line, arg.col, "loft align")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'loft'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_sections || (sections_val.kind != LIST && sections_val.kind != TUPLE) || sections_val.elems.len() < 2)
	{
		self.set_error(e.line, e.col, "loft() requires a list of at least 2 cross-sections");
		return EVAL_ERROR~;
	}

	mesh::LoftCapMode cap_start = has_cap_start ? cap_start_override : cap_both;
	mesh::LoftCapMode cap_end = has_cap_end ? cap_end_override : cap_both;

	sz count = sections_val.elems.len();
	Value* first = sections_val.elems.get_ref(0);
	bool is_2d_sections = (first.kind == TUPLE || first.kind == LIST)
		&& first.elems.len() == 2
		&& first.elems.get_ref(0).kind == NUMBER
		&& (first.elems.get_ref(1).kind == LIST || first.elems.get_ref(1).kind == TUPLE);

	if (is_2d_sections)
	{
		double[] heights = alloc::new_array(tmem, double, count);
		Vec2d[][] profiles = alloc::new_array(tmem, Vec2d[], count);
		for (sz i = 0; i < count; i++)
		{
			Value* sec = sections_val.elems.get_ref(i);
			if ((sec.kind != TUPLE && sec.kind != LIST) || sec.elems.len() != 2)
			{
				self.set_error(e.line, e.col, "loft() 2D section must be a (height, 2d_points) tuple");
				return EVAL_ERROR~;
			}
			heights[i] = self.expect_num(sec.elems.get_ref(0), e.line, e.col, "loft section height")!;
			List {Vec2d} ring;
			ring.tinit();
			self.expect_vec2_list(sec.elems.get_ref(1), e.line, e.col, "loft 2D profile", &ring)!;
			profiles[i] = ring.array_view();
		}

		PolyMesh? m = mesh::build_loft_2d(
			heights, profiles, axis, closed_caps, self.ev.allocator,
			align: align, cap_start: cap_start, cap_end: cap_end);
		if (catch m)
		{
			self.set_error(e.line, e.col, "loft() received invalid or degenerate 2D cross-sections");
			return EVAL_ERROR~;
		}
		return val_mesh(m, self.ev.allocator);
	}

	Vec3d[][] rings = alloc::new_array(tmem, Vec3d[], count);
	for (sz i = 0; i < count; i++)
	{
		List {Vec3d} ring;
		ring.tinit();
		self.expect_vec3_list(sections_val.elems.get_ref(i), e.line, e.col, "loft 3D section", &ring)!;
		rings[i] = ring.array_view();
	}

	PolyMesh? m = mesh::build_loft(
		rings, closed_caps, closed_loop, self.ev.allocator,
		align: align, cap_start: cap_start, cap_end: cap_end);
	if (catch m)
	{
		self.set_error(e.line, e.col, "loft() received invalid or degenerate 3D cross-sections");
		return EVAL_ERROR~;
	}
	return val_mesh(m, self.ev.allocator);
}

fn Value? EvalCtx.eval_builder_sweep(&self, Program* prog, Expr e, CallArg[] args) => @pool()
{
	List {Vec2d} profile;
	profile.tinit();
	List {Vec3d} path;
	path.tinit();
	bool has_profile = false;
	bool has_path = false;
	double scale_end = 1.0;
	double twist = 0.0;
	bool closed = false;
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
					self.expect_vec2_list(&v, arg.line, arg.col, "sweep profile", &profile)!;
					has_profile = true;
				case 1:
					self.expect_vec3_list(&v, arg.line, arg.col, "sweep path", &path)!;
					has_path = true;
				case 2:
					scale_end = self.expect_num(&v, arg.line, arg.col, "sweep scale_end")!;
				case 3:
					twist = self.expect_num(&v, arg.line, arg.col, "sweep twist")!;
				case 4:
					closed = self.expect_bool(&v, arg.line, arg.col, "sweep closed")!;
				default:
					self.set_error(arg.line, arg.col, "sweep() accepts at most 5 arguments (profile, path, scale_end=1.0, twist=0.0, closed=false)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "profile":
					self.expect_vec2_list(&v, arg.line, arg.col, "sweep profile", &profile)!;
					has_profile = true;
				case "path":
					self.expect_vec3_list(&v, arg.line, arg.col, "sweep path", &path)!;
					has_path = true;
				case "scale_end": case "taper":
					scale_end = self.expect_num(&v, arg.line, arg.col, "sweep scale_end")!;
				case "twist": case "twist_deg":
					twist = self.expect_num(&v, arg.line, arg.col, "sweep twist")!;
				case "closed":
					closed = self.expect_bool(&v, arg.line, arg.col, "sweep closed")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sweep'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_profile || !has_path)
	{
		self.set_error(e.line, e.col, "sweep() requires a 2D profile and a 3D path");
		return EVAL_ERROR~;
	}

	PolyMesh? m = mesh::build_sweep(profile.array_view(), path.array_view(), scale_end, twist, closed, self.ev.allocator);
	if (catch m)
	{
		self.set_error(e.line, e.col, "sweep() received invalid profile, path, scale_end, or twist");
		return EVAL_ERROR~;
	}
	return val_mesh(m, self.ev.allocator);
}

fn void? EvalCtx.parse_tube_radii(&self, Value* r_val, sz line, sz col, double* rx_out, double* rz_out)
{
	if (r_val.kind == NUMBER)
	{
		double r = self.expect_num(r_val, line, col, "tube radius")!;
		*rx_out = r;
		*rz_out = r;
		return;
	}
	if ((r_val.kind == TUPLE || r_val.kind == LIST) && r_val.elems.len() == 2)
	{
		*rx_out = self.expect_num(r_val.elems.get_ref(0), line, col, "tube rx")!;
		*rz_out = self.expect_num(r_val.elems.get_ref(1), line, col, "tube rz")!;
		return;
	}
	self.set_error(line, col, "tube() station radius must be a positive number r or 2-tuple (rx, rz)");
	return EVAL_ERROR~;
}

fn Value? EvalCtx.eval_builder_tube(&self, Program* prog, Expr e, CallArg[] args) => @pool()
{
	Value sections_val;
	defer sections_val.free();
	bool has_sections = false;
	int segs = 8;
	List {Vec2d} profile;
	profile.tinit();
	bool closed_caps = true;
	bool closed_loop = false;
	mesh::LoftCapMode cap_both = FLAT;
	bool has_cap_start = false;
	mesh::LoftCapMode cap_start_override = FLAT;
	bool has_cap_end = false;
	mesh::LoftCapMode cap_end_override = FLAT;
	double twist = 0.0;
	sz pos = 0;

	foreach (arg : args)
	{
		if ((arg.name.len == 0 && pos == 5) || arg.name == "cap")
		{
			cap_both = self.parse_loft_cap_arg(prog, arg.value, arg.line, arg.col, "tube")!;
			if (arg.name.len == 0) pos++;
			continue;
		}
		if (arg.name == "cap_start")
		{
			cap_start_override = self.parse_loft_cap_arg(prog, arg.value, arg.line, arg.col, "tube")!;
			has_cap_start = true;
			continue;
		}
		if (arg.name == "cap_end")
		{
			cap_end_override = self.parse_loft_cap_arg(prog, arg.value, arg.line, arg.col, "tube")!;
			has_cap_end = true;
			continue;
		}
		if ((arg.name.len == 0 && pos == 0) || arg.name == "sections" || arg.name == "stations" || arg.name == "path")
		{
			sections_val.free();
			sections_val = self.eval_expr(prog, arg.value)!;
			has_sections = true;
			if (arg.name.len == 0) pos++;
			continue;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 1: segs = self.expect_int(&v, arg.line, arg.col, "tube segs")!;
				case 2: self.expect_vec2_list(&v, arg.line, arg.col, "tube profile", &profile)!;
				case 3: closed_caps = self.expect_bool(&v, arg.line, arg.col, "tube closed_caps")!;
				case 4: closed_loop = self.expect_bool(&v, arg.line, arg.col, "tube closed_loop")!;
				case 6: twist = self.expect_num(&v, arg.line, arg.col, "tube twist")!;
				default:
					self.set_error(arg.line, arg.col, "tube() accepts at most 7 positional arguments (sections, segs=8, profile=[], closed_caps=true, closed_loop=false, cap='flat', twist=0.0)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "segs": case "segments":
					segs = self.expect_int(&v, arg.line, arg.col, "tube segs")!;
				case "profile":
					self.expect_vec2_list(&v, arg.line, arg.col, "tube profile", &profile)!;
				case "closed_caps": case "caps":
					closed_caps = self.expect_bool(&v, arg.line, arg.col, "tube closed_caps")!;
				case "closed_loop": case "loop": case "closed":
					closed_loop = self.expect_bool(&v, arg.line, arg.col, "tube closed_loop")!;
				case "twist": case "twist_deg":
					twist = self.expect_num(&v, arg.line, arg.col, "tube twist")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'tube'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_sections || (sections_val.kind != LIST && sections_val.kind != TUPLE) || sections_val.elems.len() < 2)
	{
		self.set_error(e.line, e.col, "tube() requires a list of at least 2 stations");
		return EVAL_ERROR~;
	}

	sz n = sections_val.elems.len();
	mesh::TubeStation[] stations = alloc::new_array(tmem, mesh::TubeStation, n);
	for (sz i = 0; i < n; i++)
	{
		Value* item = sections_val.elems.get_ref(i);
		if (item.kind != TUPLE && item.kind != LIST)
		{
			self.set_error(e.line, e.col, "tube() stations must be (pos, r), (pos, (rx, rz)), (pos, r|(rx, rz), roll_deg), or (x, y, z, r)");
			return EVAL_ERROR~;
		}
		sz ilen = item.elems.len();
		Vec3d st_pos;
		double rx;
		double rz;
		double roll_deg = 0.0;

		if (ilen == 2)
		{
			st_pos = self.expect_vec3(item.elems.get_ref(0), e.line, e.col, "tube station pos")!;
			self.parse_tube_radii(item.elems.get_ref(1), e.line, e.col, &rx, &rz)!;
		}
		else if (ilen == 3)
		{
			st_pos = self.expect_vec3(item.elems.get_ref(0), e.line, e.col, "tube station pos")!;
			self.parse_tube_radii(item.elems.get_ref(1), e.line, e.col, &rx, &rz)!;
			roll_deg = self.expect_num(item.elems.get_ref(2), e.line, e.col, "tube station roll")!;
		}
		else if (ilen == 4)
		{
			double x = self.expect_num(item.elems.get_ref(0), e.line, e.col, "tube station x")!;
			double y = self.expect_num(item.elems.get_ref(1), e.line, e.col, "tube station y")!;
			double z = self.expect_num(item.elems.get_ref(2), e.line, e.col, "tube station z")!;
			st_pos = { x, y, z };
			self.parse_tube_radii(item.elems.get_ref(3), e.line, e.col, &rx, &rz)!;
		}
		else
		{
			self.set_error(e.line, e.col, "tube() stations must be (pos, r), (pos, (rx, rz)), (pos, r|(rx, rz), roll_deg), or (x, y, z, r)");
			return EVAL_ERROR~;
		}

		stations[i] = { .pos = st_pos, .rx = rx, .rz = rz, .roll_deg = roll_deg };
	}

	mesh::LoftCapMode cap_start = has_cap_start ? cap_start_override : cap_both;
	mesh::LoftCapMode cap_end = has_cap_end ? cap_end_override : cap_both;

	PolyMesh? m = mesh::build_tube(
		stations, segs, profile.array_view(), closed_caps, closed_loop,
		cap_start, cap_end, twist, self.ev.allocator);
	if (catch m)
	{
		self.set_error(e.line, e.col, "tube() received invalid stations, radii, segs (3..64), profile, or twist");
		return EVAL_ERROR~;
	}
	return val_mesh(m, self.ev.allocator);
}

fn Value? EvalCtx.eval_builder_load(&self, Program* prog, Expr e, CallArg[] args) => @pool()
{
	String fn_name = e.call.callee;
	Value path_val;
	defer path_val.free();
	Value node_val;
	defer node_val.free();
	bool has_path = false;
	glb::MeshImportOptions opts = glb::default_mesh_import_options();
	String[*] pos_names = { "path", "weld", "node" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], fn_name)!;
		switch (key)
		{
			case "path":
				if (v.kind != STRING || v.str.len == 0)
				{
					self.set_errorf(arg.line, arg.col, "%s() path must be a non-empty string", fn_name);
					return EVAL_ERROR~;
				}
				path_val.free();
				path_val = v;
				v = {};
				has_path = true;
			case "scale":
				opts.scale = self.expect_num(&v, arg.line, arg.col, string::tformat("%s scale", fn_name))!;
				if (!math::is_finite(opts.scale) || opts.scale <= 0.0)
				{
					self.set_errorf(arg.line, arg.col, "%s() requires finite scale > 0", fn_name);
					return EVAL_ERROR~;
				}
			case "weld":
				opts.weld = self.expect_bool(&v, arg.line, arg.col, string::tformat("%s weld", fn_name))!;
			case "weld_eps":
				opts.weld_eps = self.expect_num(&v, arg.line, arg.col, string::tformat("%s weld_eps", fn_name))!;
				if (!math::is_finite(opts.weld_eps) || opts.weld_eps <= 0.0)
				{
					self.set_errorf(arg.line, arg.col, "%s() requires finite weld_eps > 0", fn_name);
					return EVAL_ERROR~;
				}
			case "center":
				opts.center = self.expect_bool(&v, arg.line, arg.col, string::tformat("%s center", fn_name))!;
			case "ground":
				opts.ground = self.expect_bool(&v, arg.line, arg.col, string::tformat("%s ground", fn_name))!;
			case "groups_as_tags":
				opts.groups_as_tags = self.expect_bool(&v, arg.line, arg.col, string::tformat("%s groups_as_tags", fn_name))!;
			case "node": case "node_name":
				if (v.kind != STRING)
				{
					self.set_errorf(arg.line, arg.col, "%s() node must be a string", fn_name);
					return EVAL_ERROR~;
				}
				node_val.free();
				node_val = v;
				v = {};
			case "import_materials":
				opts.import_materials = self.expect_bool(&v, arg.line, arg.col, string::tformat("%s import_materials", fn_name))!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, fn_name);
				return EVAL_ERROR~;
		}
	}

	if (!has_path)
	{
		self.set_errorf(e.line, e.col, "%s() requires a file path string", fn_name);
		return EVAL_ERROR~;
	}

	opts.node_name = node_val.kind == STRING ? node_val.str : "";
	String resolved_path = self.resolve_asset_read_path(path_val.str, e.line, e.col, fn_name, "mesh", false)!;
	defer free_owned_str(&resolved_path, self.ev.allocator);

	PolyMesh? loaded = glb::import_mesh(
		resolved_path,
		&self.ev.scene,
		opts,
		self.ev.allocator
	);
	if (catch err = loaded)
	{
		switch (err)
		{
			case glb::IMPORT_OPEN_FAILED:
				self.set_errorf(e.line, e.col, "%s(): failed to open or parse '%s'", fn_name, path_val.str);
			case glb::IMPORT_EMPTY_MESH:
				self.set_errorf(e.line, e.col, "%s(): no mesh geometry found in '%s'", fn_name, path_val.str);
			case glb::IMPORT_BUDGET_EXCEEDED:
				self.set_errorf(e.line, e.col, "%s(): '%s' exceeds maximum face or node budget", fn_name, path_val.str);
			default:
				self.set_errorf(e.line, e.col, "%s(): failed to import '%s'", fn_name, path_val.str);
		}
		return EVAL_ERROR~;
	}
	return val_mesh(loaded, self.ev.allocator);
}

