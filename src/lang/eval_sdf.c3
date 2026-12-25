<*
 SDF primitives, combinators, modifiers, overloaded ops, and mesh extraction for `.kiln`.
*>
module kiln::lang;

import std::collections::list;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::mesh;

// --- SDF graph merging ---

fn mesh::SdfNodeId merge_sdf_node_rec(
	mesh::SdfGraph* dst,
	mesh::SdfGraph* src,
	mesh::SdfNodeId id,
	mesh::SdfNodeId[] remap
) @local
{
	if (id == mesh::NO_SDF_NODE || !src.valid_node(id)) return mesh::NO_SDF_NODE;
	if (remap[(sz)id] != mesh::NO_SDF_NODE) return remap[(sz)id];

	mesh::SdfNode node = src.nodes[(sz)id];
	mesh::SdfNode copy = node;
	if (node.a != mesh::NO_SDF_NODE)
	{
		copy.a = merge_sdf_node_rec(dst, src, node.a, remap);
	}
	if (node.b != mesh::NO_SDF_NODE)
	{
		copy.b = merge_sdf_node_rec(dst, src, node.b, remap);
	}
	mesh::SdfNodeId new_id = (mesh::SdfNodeId)dst.nodes.len();
	dst.nodes.push(copy);
	remap[(sz)id] = new_id;
	return new_id;
}

fn mesh::SdfNodeId merge_sdf_into(
	mesh::SdfGraph* dst,
	mesh::SdfGraph* src,
	mesh::SdfNodeId src_root
) @local => @pool()
{
	mesh::SdfNodeId[] remap = alloc::new_array(tmem, mesh::SdfNodeId, src.nodes.len());
	foreach (&slot : remap) *slot = mesh::NO_SDF_NODE;
	return merge_sdf_node_rec(dst, src, src_root, remap);
}

fn bool? EvalCtx.detect_sdf_segment_mode(
	&self,
	Program* prog,
	CallArg[] args,
	Value* first_val_out,
	bool* have_first_out)
{
	*have_first_out = false;
	foreach (a : args)
	{
		switch (a.name)
		{
			case "a": case "b": case "p0": case "p1": case "start": case "end":
				return true;
			default:
				break;
		}
	}
	if (args.len > 0 && args[0].name.len == 0)
	{
		*first_val_out = self.eval_expr(prog, args[0].value)!;
		*have_first_out = true;
		return first_val_out.kind == TUPLE || first_val_out.kind == LIST;
	}
	return false;
}

// --- SDF Primitives ---

fn Value? EvalCtx.eval_sdf_prim_builtin(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	String name = e.call.callee;
	if (piped != null)
	{
		self.set_errorf(e.line, e.col, "SDF primitive '%s' cannot receive a piped target", name);
		return EVAL_ERROR~;
	}

	switch (name)
	{
		case "sdf_sphere":        return self.eval_sdf_sphere(prog, e, args);
		case "sdf_box":           return self.eval_sdf_box(prog, e, args);
		case "sdf_round_box":     return self.eval_sdf_round_box(prog, e, args);
		case "sdf_capsule":       return self.eval_sdf_capsule(prog, e, args);
		case "sdf_taper_capsule": return self.eval_sdf_taper_capsule(prog, e, args);
		case "sdf_chain":         return self.eval_sdf_chain(prog, e, args);
		case "sdf_torus":         return self.eval_sdf_torus(prog, e, args);
		case "sdf_ellipsoid":     return self.eval_sdf_ellipsoid(prog, e, args);
		case "sdf_cone":          return self.eval_sdf_cone(prog, e, args);
		case "sdf_cyl":           return self.eval_sdf_cyl(prog, e, args);
		case "sdf_plane":         return self.eval_sdf_plane(prog, e, args);
		default:                  return EVAL_ERROR~;
	}
}

fn Value? EvalCtx.eval_sdf_sphere(&self, Program* prog, Expr e, CallArg[] args)
{
	double r = 0.5;
	String[*] pos_names = { "r" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "sdf_sphere")!;
		switch (key)
		{
			case "r": case "radius":
				r = self.expect_num(&v, arg.line, arg.col, "sdf_sphere radius")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sdf_sphere'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (r <= 0.0)
	{
		self.set_error(e.line, e.col, "sdf_sphere() radius must be > 0");
		return EVAL_ERROR~;
	}

	Value out = val_sdf_new(self.ev.allocator);
	out.sdf.root = out.sdf.graph.add_sphere(r);
	return out;
}

fn Value? EvalCtx.eval_sdf_box(&self, Program* prog, Expr e, CallArg[] args)
{
	double w = 0.0;
	double h = 0.0;
	double d = 0.0;
	bool has_w = false;
	bool has_h = false;
	bool has_d = false;
	bool first_was_tuple = false;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			if (pos == 0 && (v.kind == TUPLE || v.kind == LIST))
			{
				Vec3d dims = self.expect_vec3(&v, arg.line, arg.col, "sdf_box size")!;
				w = dims.x;
				h = dims.y;
				d = dims.z;
				has_w = true;
				has_h = true;
				has_d = true;
				first_was_tuple = true;
			}
			else if (first_was_tuple)
			{
				self.set_error(arg.line, arg.col, "sdf_box() accepts (s) or (w, h, d)");
				return EVAL_ERROR~;
			}
			else
			{
				double num = self.expect_num(&v, arg.line, arg.col, "sdf_box dimension")!;
				switch (pos)
				{
					case 0: w = num; has_w = true;
					case 1: h = num; has_h = true;
					case 2: d = num; has_d = true;
					default:
						self.set_error(arg.line, arg.col, "sdf_box() accepts (s) or (w, h, d)");
						return EVAL_ERROR~;
				}
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "w": case "width":  w = self.expect_num(&v, arg.line, arg.col, "sdf_box w")!; has_w = true;
				case "h": case "height": h = self.expect_num(&v, arg.line, arg.col, "sdf_box h")!; has_h = true;
				case "d": case "depth":  d = self.expect_num(&v, arg.line, arg.col, "sdf_box d")!; has_d = true;
				case "s": case "size":
					if (v.kind == TUPLE || v.kind == LIST)
					{
						Vec3d dims = self.expect_vec3(&v, arg.line, arg.col, "sdf_box size")!;
						w = dims.x;
						h = dims.y;
						d = dims.z;
					}
					else
					{
						double s = self.expect_num(&v, arg.line, arg.col, "sdf_box size")!;
						w = s;
						h = s;
						d = s;
					}
					has_w = true;
					has_h = true;
					has_d = true;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sdf_box'", arg.name);
					return EVAL_ERROR~;
			}
		}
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
		self.set_error(e.line, e.col, "sdf_box() requires (s) or (w, h, d)");
		return EVAL_ERROR~;
	}
	if (w <= 0.0 || h <= 0.0 || d <= 0.0)
	{
		self.set_error(e.line, e.col, "sdf_box() dimensions must be > 0");
		return EVAL_ERROR~;
	}

	Value out = val_sdf_new(self.ev.allocator);
	out.sdf.root = out.sdf.graph.add_box({ w * 0.5, h * 0.5, d * 0.5 });
	return out;
}

fn Value? EvalCtx.eval_sdf_round_box(&self, Program* prog, Expr e, CallArg[] args)
{
	sz n_pos = count_positional_args(args);
	bool kw_has_d = false;
	foreach (a : args)
	{
		if (a.name == "d" || a.name == "depth") kw_has_d = true;
	}

	double w = 0.0;
	double h = 0.0;
	double d = 0.0;
	double r = 0.05;
	bool has_w = false;
	bool has_h = false;
	bool has_d = false;
	bool has_r = false;
	bool first_was_tuple = false;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			if (pos == 0 && (v.kind == TUPLE || v.kind == LIST))
			{
				Vec3d dims = self.expect_vec3(&v, arg.line, arg.col, "sdf_round_box size")!;
				w = dims.x;
				h = dims.y;
				d = dims.z;
				has_w = true;
				has_h = true;
				has_d = true;
				first_was_tuple = true;
			}
			else if (first_was_tuple)
			{
				if (pos == 1)
				{
					r = self.expect_num(&v, arg.line, arg.col, "sdf_round_box radius")!;
					has_r = true;
				}
				else
				{
					self.set_error(arg.line, arg.col, "sdf_round_box() accepts ((w, h, d), r=0.05)");
					return EVAL_ERROR~;
				}
			}
			else if (n_pos == 2 && !kw_has_d)
			{
				double num = self.expect_num(&v, arg.line, arg.col, "sdf_round_box argument")!;
				if (pos == 0)
				{
					w = num;
					h = num;
					d = num;
					has_w = true;
					has_h = true;
					has_d = true;
				}
				else
				{
					r = num;
					has_r = true;
				}
			}
			else
			{
				double num = self.expect_num(&v, arg.line, arg.col, "sdf_round_box argument")!;
				switch (pos)
				{
					case 0: w = num; has_w = true;
					case 1: h = num; has_h = true;
					case 2: d = num; has_d = true;
					case 3: r = num; has_r = true;
					default:
						self.set_error(arg.line, arg.col, "sdf_round_box() accepts (s, r=0.05) or (w, h, d, r=0.05)");
						return EVAL_ERROR~;
				}
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "w": case "width":  w = self.expect_num(&v, arg.line, arg.col, "sdf_round_box w")!; has_w = true;
				case "h": case "height": h = self.expect_num(&v, arg.line, arg.col, "sdf_round_box h")!; has_h = true;
				case "d": case "depth":  d = self.expect_num(&v, arg.line, arg.col, "sdf_round_box d")!; has_d = true;
				case "s": case "size":
					if (v.kind == TUPLE || v.kind == LIST)
					{
						Vec3d dims = self.expect_vec3(&v, arg.line, arg.col, "sdf_round_box size")!;
						w = dims.x;
						h = dims.y;
						d = dims.z;
					}
					else
					{
						double s = self.expect_num(&v, arg.line, arg.col, "sdf_round_box size")!;
						w = s;
						h = s;
						d = s;
					}
					has_w = true;
					has_h = true;
					has_d = true;
				case "r": case "radius":
					r = self.expect_num(&v, arg.line, arg.col, "sdf_round_box radius")!;
					has_r = true;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sdf_round_box'", arg.name);
					return EVAL_ERROR~;
			}
		}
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
		self.set_error(e.line, e.col, "sdf_round_box() requires (s, r=0.05) or (w, h, d, r=0.05)");
		return EVAL_ERROR~;
	}
	if (w <= 0.0 || h <= 0.0 || d <= 0.0)
	{
		self.set_error(e.line, e.col, "sdf_round_box() dimensions must be > 0");
		return EVAL_ERROR~;
	}

	Vec3d half = { w * 0.5, h * 0.5, d * 0.5 };
	double min_half = math::min(half.x, math::min(half.y, half.z));
	if (!has_r && r > min_half) r = min_half;
	if (r < 0.0 || r > min_half)
	{
		self.set_error(e.line, e.col, "sdf_round_box() corner radius must be in [0, min(w, h, d) / 2]");
		return EVAL_ERROR~;
	}

	Value out = val_sdf_new(self.ev.allocator);
	out.sdf.root = out.sdf.graph.add_round_box(half, r);
	return out;
}

fn Value? EvalCtx.eval_sdf_capsule(&self, Program* prog, Expr e, CallArg[] args)
{
	Value first_val;
	defer first_val.free();
	bool have_first = false;
	bool is_segment = self.detect_sdf_segment_mode(prog, args, &first_val, &have_first)!;
	Value* pre_first = have_first ? &first_val : null;

	if (is_segment)
	{
		Vec3d pt_a = { 0, 0, 0 };
		Vec3d pt_b = { 0, 0, 0 };
		bool has_a = false;
		bool has_b = false;
		double r = 0.25;
		String[*] pos_names = { "a", "b", "r" };
		sz pos = 0;

		foreach (i, arg : args)
		{
			Value tmp;
			defer tmp.free();
			Value* vp = self.eval_or_first_val(prog, i, arg.value, pre_first, &tmp)!;
			String key = self.resolve_arg_key(arg, &pos, pos_names[..], "sdf_capsule")!;
			switch (key)
			{
				case "a": case "p0": case "start":
					pt_a = self.expect_vec3(vp, arg.line, arg.col, "sdf_capsule a")!;
					has_a = true;
				case "b": case "p1": case "end":
					pt_b = self.expect_vec3(vp, arg.line, arg.col, "sdf_capsule b")!;
					has_b = true;
				case "r": case "radius":
					r = self.expect_num(vp, arg.line, arg.col, "sdf_capsule radius")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sdf_capsule'", arg.name);
					return EVAL_ERROR~;
			}
		}

		if (!has_a || !has_b)
		{
			self.set_error(e.line, e.col, "sdf_capsule(a, b, r=0.25) requires both endpoints 'a' and 'b'");
			return EVAL_ERROR~;
		}
		if (r <= 0.0)
		{
			self.set_error(e.line, e.col, "sdf_capsule() radius must be > 0");
			return EVAL_ERROR~;
		}

		Value out = val_sdf_new(self.ev.allocator);
		out.sdf.root = out.sdf.graph.add_capsule(pt_a, pt_b, r);
		return out;
	}

	double r = 0.25;
	double h = 1.0;
	String[*] pos_names = { "r", "h" };
	sz pos = 0;

	foreach (i, arg : args)
	{
		Value tmp;
		defer tmp.free();
		Value* vp = self.eval_or_first_val(prog, i, arg.value, pre_first, &tmp)!;
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "sdf_capsule")!;
		switch (key)
		{
			case "r": case "radius": r = self.expect_num(vp, arg.line, arg.col, "sdf_capsule radius")!;
			case "h": case "height": h = self.expect_num(vp, arg.line, arg.col, "sdf_capsule height")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sdf_capsule'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (r <= 0.0 || h < 0.0)
	{
		self.set_error(e.line, e.col, "sdf_capsule() requires radius > 0 and height >= 0");
		return EVAL_ERROR~;
	}

	Value out = val_sdf_new(self.ev.allocator);
	out.sdf.root = out.sdf.graph.add_capsule_y(r, h);
	return out;
}

fn Value? EvalCtx.eval_sdf_taper_capsule(&self, Program* prog, Expr e, CallArg[] args)
{
	Value first_val;
	defer first_val.free();
	bool have_first = false;
	bool is_segment = self.detect_sdf_segment_mode(prog, args, &first_val, &have_first)!;
	Value* pre_first = have_first ? &first_val : null;

	if (is_segment)
	{
		Vec3d pt_a = { 0, 0, 0 };
		Vec3d pt_b = { 0, 0, 0 };
		double r0 = 0.0;
		double r1 = 0.0;
		bool has_a = false;
		bool has_b = false;
		bool has_r0 = false;
		bool has_r1 = false;
		String[*] pos_names = { "a", "b", "r0", "r1" };
		sz pos = 0;

		foreach (i, arg : args)
		{
			Value tmp;
			defer tmp.free();
			Value* vp = self.eval_or_first_val(prog, i, arg.value, pre_first, &tmp)!;
			String key = self.resolve_arg_key(arg, &pos, pos_names[..], "sdf_taper_capsule")!;
			switch (key)
			{
				case "a": case "p0": case "start":
					pt_a = self.expect_vec3(vp, arg.line, arg.col, "sdf_taper_capsule a")!;
					has_a = true;
				case "b": case "p1": case "end":
					pt_b = self.expect_vec3(vp, arg.line, arg.col, "sdf_taper_capsule b")!;
					has_b = true;
				case "r0": case "r_bot": case "r_bottom": case "r_start":
					r0 = self.expect_num(vp, arg.line, arg.col, "sdf_taper_capsule r0")!;
					has_r0 = true;
				case "r1": case "r_top": case "r_end":
					r1 = self.expect_num(vp, arg.line, arg.col, "sdf_taper_capsule r1")!;
					has_r1 = true;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sdf_taper_capsule'", arg.name);
					return EVAL_ERROR~;
			}
		}

		if (!has_a || !has_b || !has_r0 || !has_r1)
		{
			self.set_error(e.line, e.col, "sdf_taper_capsule(a, b, r0, r1) requires endpoints 'a', 'b' and radii 'r0', 'r1'");
			return EVAL_ERROR~;
		}
		if (r0 < 0.0 || r1 < 0.0 || (r0 <= 0.0 && r1 <= 0.0))
		{
			self.set_error(e.line, e.col, "sdf_taper_capsule() requires non-negative radii with at least one > 0");
			return EVAL_ERROR~;
		}

		Value out = val_sdf_new(self.ev.allocator);
		out.sdf.root = out.sdf.graph.add_taper_capsule(pt_a, pt_b, r0, r1);
		return out;
	}

	double r0 = 0.0;
	double r1 = 0.0;
	double h = 0.0;
	bool has_r0 = false;
	bool has_r1 = false;
	bool has_h = false;
	String[*] pos_names = { "r0", "r1", "h" };
	sz pos = 0;

	foreach (i, arg : args)
	{
		Value tmp;
		defer tmp.free();
		Value* vp = self.eval_or_first_val(prog, i, arg.value, pre_first, &tmp)!;
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "sdf_taper_capsule")!;
		switch (key)
		{
			case "r0": case "r_bot": case "r_bottom": case "r_start":
				r0 = self.expect_num(vp, arg.line, arg.col, "sdf_taper_capsule r0")!;
				has_r0 = true;
			case "r1": case "r_top": case "r_end":
				r1 = self.expect_num(vp, arg.line, arg.col, "sdf_taper_capsule r1")!;
				has_r1 = true;
			case "h": case "height":
				h = self.expect_num(vp, arg.line, arg.col, "sdf_taper_capsule h")!;
				has_h = true;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sdf_taper_capsule'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (!has_r0 || !has_r1 || !has_h)
	{
		self.set_error(e.line, e.col, "sdf_taper_capsule() requires (a, b, r0, r1) or (r0, r1, h)");
		return EVAL_ERROR~;
	}
	if (r0 < 0.0 || r1 < 0.0 || (r0 <= 0.0 && r1 <= 0.0) || h < 0.0)
	{
		self.set_error(e.line, e.col, "sdf_taper_capsule() requires non-negative radii (at least one > 0) and height >= 0");
		return EVAL_ERROR~;
	}

	Value out = val_sdf_new(self.ev.allocator);
	out.sdf.root = out.sdf.graph.add_taper_capsule_y(r0, r1, h);
	return out;
}

fn Value? EvalCtx.eval_sdf_chain(&self, Program* prog, Expr e, CallArg[] args) => @pool()
{
	Value nodes_val;
	defer nodes_val.free();
	bool has_nodes = false;
	double k = 0.0;
	String[*] pos_names = { "nodes", "k" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "sdf_chain")!;
		switch (key)
		{
			case "nodes": case "points": case "pts": case "joints":
				if (has_nodes)
				{
					self.set_error(arg.line, arg.col, "Multiple values for sdf_chain() 'nodes'");
					return EVAL_ERROR~;
				}
				nodes_val = v;
				v = {};
				has_nodes = true;
			case "k": case "smooth": case "blend":
				k = self.expect_num(&v, arg.line, arg.col, "sdf_chain blend k")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sdf_chain'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (!has_nodes || (nodes_val.kind != LIST && nodes_val.kind != TUPLE))
	{
		self.set_error(e.line, e.col, "sdf_chain() requires a list of ((x, y, z), r) or (x, y, z, r) nodes");
		return EVAL_ERROR~;
	}
	if (k < 0.0)
	{
		self.set_error(e.line, e.col, "sdf_chain() blend radius 'k' must be >= 0");
		return EVAL_ERROR~;
	}

	sz n = nodes_val.elems.len();
	if (n == 0)
	{
		self.set_error(e.line, e.col, "sdf_chain() requires at least 1 node");
		return EVAL_ERROR~;
	}

	Vec3d[] pts = alloc::new_array(tmem, Vec3d, n);
	double[] rads = alloc::new_array(tmem, double, n);

	for (sz i = 0; i < n; i++)
	{
		Value* item = nodes_val.elems.get_ref(i);
		if (item.kind != TUPLE && item.kind != LIST)
		{
			self.set_error(e.line, e.col, "sdf_chain() nodes must be ((x, y, z), r) or (x, y, z, r)");
			return EVAL_ERROR~;
		}
		sz ilen = item.elems.len();
		if (ilen == 2)
		{
			pts[i] = self.expect_vec3(item.elems.get_ref(0), e.line, e.col, "sdf_chain point")!;
			rads[i] = self.expect_num(item.elems.get_ref(1), e.line, e.col, "sdf_chain radius")!;
		}
		else if (ilen == 4)
		{
			double x = self.expect_num(item.elems.get_ref(0), e.line, e.col, "sdf_chain x")!;
			double y = self.expect_num(item.elems.get_ref(1), e.line, e.col, "sdf_chain y")!;
			double z = self.expect_num(item.elems.get_ref(2), e.line, e.col, "sdf_chain z")!;
			rads[i] = self.expect_num(item.elems.get_ref(3), e.line, e.col, "sdf_chain radius")!;
			pts[i] = { x, y, z };
		}
		else
		{
			self.set_error(e.line, e.col, "sdf_chain() nodes must be ((x, y, z), r) or (x, y, z, r)");
			return EVAL_ERROR~;
		}
		if (rads[i] < 0.0)
		{
			self.set_error(e.line, e.col, "sdf_chain() node radii must be >= 0");
			return EVAL_ERROR~;
		}
	}

	if (n == 1 && rads[0] <= 0.0)
	{
		self.set_error(e.line, e.col, "sdf_chain() single node requires radius > 0");
		return EVAL_ERROR~;
	}
	for (sz i = 0; i + 1 < n; i++)
	{
		if (rads[i] <= 0.0 && rads[i + 1] <= 0.0)
		{
			self.set_error(e.line, e.col, "sdf_chain() consecutive nodes cannot both have radius 0");
			return EVAL_ERROR~;
		}
	}

	Value out = val_sdf_new(self.ev.allocator);
	out.sdf.root = out.sdf.graph.add_chain(pts, rads, k);
	return out;
}

fn Value? EvalCtx.eval_sdf_torus(&self, Program* prog, Expr e, CallArg[] args)
{
	double major_r = 0.5;
	double minor_r = 0.15;
	String[*] pos_names = { "major", "minor" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "sdf_torus")!;
		switch (key)
		{
			case "major": case "major_r": major_r = self.expect_num(&v, arg.line, arg.col, "sdf_torus major")!;
			case "minor": case "minor_r": minor_r = self.expect_num(&v, arg.line, arg.col, "sdf_torus minor")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sdf_torus'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (major_r <= 0.0 || minor_r <= 0.0)
	{
		self.set_error(e.line, e.col, "sdf_torus() major and minor radii must be > 0");
		return EVAL_ERROR~;
	}

	Value out = val_sdf_new(self.ev.allocator);
	out.sdf.root = out.sdf.graph.add_torus(major_r, minor_r);
	return out;
}

fn Value? EvalCtx.eval_sdf_ellipsoid(&self, Program* prog, Expr e, CallArg[] args)
{
	double rx = 0.0;
	double ry = 0.0;
	double rz = 0.0;
	bool has_x = false;
	bool has_y = false;
	bool has_z = false;
	bool first_was_tuple = false;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			if (pos == 0 && (v.kind == TUPLE || v.kind == LIST))
			{
				Vec3d rad = self.expect_vec3(&v, arg.line, arg.col, "sdf_ellipsoid radii")!;
				rx = rad.x;
				ry = rad.y;
				rz = rad.z;
				has_x = true;
				has_y = true;
				has_z = true;
				first_was_tuple = true;
			}
			else if (first_was_tuple)
			{
				self.set_error(arg.line, arg.col, "sdf_ellipsoid() accepts (rx, ry, rz) or ((rx, ry, rz))");
				return EVAL_ERROR~;
			}
			else
			{
				double num = self.expect_num(&v, arg.line, arg.col, "sdf_ellipsoid radius")!;
				switch (pos)
				{
					case 0: rx = num; has_x = true;
					case 1: ry = num; has_y = true;
					case 2: rz = num; has_z = true;
					default:
						self.set_error(arg.line, arg.col, "sdf_ellipsoid() accepts (rx, ry, rz) or ((rx, ry, rz))");
						return EVAL_ERROR~;
				}
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "rx": case "x": rx = self.expect_num(&v, arg.line, arg.col, "sdf_ellipsoid rx")!; has_x = true;
				case "ry": case "y": ry = self.expect_num(&v, arg.line, arg.col, "sdf_ellipsoid ry")!; has_y = true;
				case "rz": case "z": rz = self.expect_num(&v, arg.line, arg.col, "sdf_ellipsoid rz")!; has_z = true;
				case "r": case "radii":
					Vec3d rad = self.expect_vec3(&v, arg.line, arg.col, "sdf_ellipsoid radii")!;
					rx = rad.x;
					ry = rad.y;
					rz = rad.z;
					has_x = true;
					has_y = true;
					has_z = true;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sdf_ellipsoid'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_x || !has_y || !has_z)
	{
		self.set_error(e.line, e.col, "sdf_ellipsoid() requires (rx, ry, rz) or ((rx, ry, rz))");
		return EVAL_ERROR~;
	}
	if (rx <= 0.0 || ry <= 0.0 || rz <= 0.0)
	{
		self.set_error(e.line, e.col, "sdf_ellipsoid() radii must be > 0");
		return EVAL_ERROR~;
	}

	Value out = val_sdf_new(self.ev.allocator);
	out.sdf.root = out.sdf.graph.add_ellipsoid({ rx, ry, rz });
	return out;
}

fn Value? EvalCtx.eval_sdf_cone(&self, Program* prog, Expr e, CallArg[] args)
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
	String[*] pointed_pos = { "r_bot", "h" };
	String[*] frustum_pos = { "r_bot", "r_top", "h" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, two_arg_pointed ? pointed_pos[..] : frustum_pos[..], "sdf_cone")!;
		switch (key)
		{
			case "r_bottom": case "r_bot": case "r": case "r1":
				r_bot = self.expect_num(&v, arg.line, arg.col, "sdf_cone r_bot")!;
				has_r_bot = true;
			case "r_top": case "r2":
				r_top = self.expect_num(&v, arg.line, arg.col, "sdf_cone r_top")!;
			case "h": case "height":
				h = self.expect_num(&v, arg.line, arg.col, "sdf_cone height")!;
				has_h = true;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sdf_cone'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (!has_r_bot || !has_h)
	{
		self.set_error(e.line, e.col, "sdf_cone() requires (r, h) or (r_bot, r_top, h)");
		return EVAL_ERROR~;
	}
	if (r_bot < 0.0 || r_top < 0.0 || (r_bot <= 0.0 && r_top <= 0.0) || h <= 0.0)
	{
		self.set_error(e.line, e.col, "sdf_cone() requires non-negative radii (at least one > 0) and height > 0");
		return EVAL_ERROR~;
	}

	Value out = val_sdf_new(self.ev.allocator);
	out.sdf.root = out.sdf.graph.add_cone(r_bot, r_top, h);
	return out;
}

fn Value? EvalCtx.eval_sdf_cyl(&self, Program* prog, Expr e, CallArg[] args)
{
	double r = 0.5;
	double h = 1.0;
	String[*] pos_names = { "r", "h" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "sdf_cyl")!;
		switch (key)
		{
			case "r": case "radius": r = self.expect_num(&v, arg.line, arg.col, "sdf_cyl radius")!;
			case "h": case "height": h = self.expect_num(&v, arg.line, arg.col, "sdf_cyl height")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sdf_cyl'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (r <= 0.0 || h <= 0.0)
	{
		self.set_error(e.line, e.col, "sdf_cyl() radius and height must be > 0");
		return EVAL_ERROR~;
	}

	Value out = val_sdf_new(self.ev.allocator);
	out.sdf.root = out.sdf.graph.add_cyl(r, h);
	return out;
}

fn Value? EvalCtx.eval_sdf_plane(&self, Program* prog, Expr e, CallArg[] args)
{
	Vec3d normal = { 0.0, 1.0, 0.0 };
	double offset = 0.0;
	String[*] pos_names = { "normal", "offset" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "sdf_plane")!;
		if (key == "normal" || key == "n")
		{
			normal = self.parse_normal_or_axis_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (key == "offset" || key == "d")
		{
			offset = self.expect_num(&v, arg.line, arg.col, "sdf_plane offset")!;
		}
		else
		{
			self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sdf_plane'", arg.name);
			return EVAL_ERROR~;
		}
	}

	if (!kmath::is_finite_vec3d(normal) || normal.dot(normal) <= 1e-24)
	{
		self.set_error(e.line, e.col, "sdf_plane() normal must be finite and non-zero");
		return EVAL_ERROR~;
	}

	Value out = val_sdf_new(self.ev.allocator);
	out.sdf.root = out.sdf.graph.add_plane(normal, offset);
	return out;
}

// --- SDF Operators & Mesh Extraction ---

fn Value? EvalCtx.extract_sdf_target(&self, Program* prog, Expr e, CallArg[] args, Value* piped, CallArg[]* rest_out)
{
	if (piped != null)
	{
		if (piped.kind != SDF)
		{
			self.set_errorf(e.line, e.col, "'%s' requires an SDF target", e.call.callee);
			return EVAL_ERROR~;
		}
		*rest_out = args;
		Value moved = *piped;
		*piped = {};
		return moved;
	}
	if (args.len == 0 || args[0].name.len > 0)
	{
		self.set_errorf(e.line, e.col, "'%s' requires an SDF as piped input or first argument", e.call.callee);
		return EVAL_ERROR~;
	}
	Value target = self.eval_expr(prog, args[0].value)!;
	defer catch target.free();
	if (target.kind != SDF)
	{
		self.set_errorf(args[0].line, args[0].col, "'%s' first argument must be an SDF", e.call.callee);
		return EVAL_ERROR~;
	}
	*rest_out = args[1..];
	return target;
}

fn Value? EvalCtx.eval_sdf_op_builtin(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	CallArg[] rest;
	Value target = self.extract_sdf_target(prog, e, args, piped, &rest)!;
	defer target.free();

	switch (e.call.callee)
	{
		case "smin":
		case "sdf_union":
			return self.eval_sdf_combinator(prog, e, &target, rest, UNION, 0.1);
		case "ssub":
		case "sdf_sub":
			return self.eval_sdf_combinator(prog, e, &target, rest, SUBTRACT, 0.1);
		case "smax":
		case "sdf_intersect":
			return self.eval_sdf_combinator(prog, e, &target, rest, INTERSECT, 0.1);
		case "sdf_shell":
			return self.eval_sdf_shell(prog, e, &target, rest);
		case "sdf_round":
			return self.eval_sdf_round(prog, e, &target, rest);
		case "sdf_displace":
			return self.eval_sdf_displace(prog, e, &target, rest);
		case "sdf_garment":
			return self.eval_sdf_garment(prog, e, &target, rest);
		case "sdf_mesh":
		case "to_mesh":
		case "sculpt":
			return self.eval_sdf_mesh(prog, e, &target, rest);
		default:
			return EVAL_ERROR~;
	}
}

fn Value? EvalCtx.eval_sdf_overloaded_op(&self, Program* prog, Expr e, Value* target, CallArg[] rest)
{
	switch (e.call.callee)
	{
		case "move":
			Vec3d d = self.parse_vec3_args(prog, rest, e.line, e.col, "move", 0.0)!;
			target.sdf.root = target.sdf.graph.add_transform(target.sdf.root, kmath::mat4d_translate(d));
			Value out = *target;
			*target = {};
			return out;

		case "rot":
			Vec3d r = self.parse_vec3_args(prog, rest, e.line, e.col, "rot", 0.0)!;
			target.sdf.root = target.sdf.graph.add_transform(target.sdf.root, kmath::mat4d_rotate_euler_deg(r));
			Value out = *target;
			*target = {};
			return out;

		case "rx":
		case "ry":
		case "rz":
			double ang = self.parse_single_rot_arg(prog, rest, e.line, e.col, e.call.callee)!;
			Vec3d r = e.call.callee == "rx" ? (Vec3d){ ang, 0.0, 0.0 }
				: (e.call.callee == "ry" ? (Vec3d){ 0.0, ang, 0.0 } : (Vec3d){ 0.0, 0.0, ang });
			target.sdf.root = target.sdf.graph.add_transform(target.sdf.root, kmath::mat4d_rotate_euler_deg(r));
			Value out = *target;
			*target = {};
			return out;

		case "xform":
			Vec3d pos = { 0, 0, 0 };
			Vec3d rot = { 0, 0, 0 };
			Vec3d scale = { 1, 1, 1 };
			bool inverse = false;
			self.parse_xform_args(prog, rest, e.line, e.col, &pos, &rot, &scale, &inverse)!;
			target.sdf.root = target.sdf.graph.add_transform(target.sdf.root, build_xform_mat4d(pos, rot, scale, inverse));
			Value out = *target;
			*target = {};
			return out;

		case "scale":
			Vec3d s = self.parse_scale_args(prog, rest, e.line, e.col)!;
			if (!kmath::is_finite_vec3d(s) || math::abs(s.x * s.y * s.z) <= 1e-18)
			{
				self.set_error(e.line, e.col, "scale() factors must be finite and non-zero");
				return EVAL_ERROR~;
			}
			target.sdf.root = target.sdf.graph.add_transform(target.sdf.root, kmath::mat4d_scale(s));
			Value out = *target;
			*target = {};
			return out;

		case "mirror":
		case "sym":
			return self.eval_sdf_mirror(prog, e, target, rest);

		case "shell":
			return self.eval_sdf_shell(prog, e, target, rest);

		case "displace":
			return self.eval_sdf_displace(prog, e, target, rest);

		case "add":
		case "union":
			return self.eval_sdf_combinator(prog, e, target, rest, UNION, 0.0);

		case "cut":
		case "subtract":
		case "diff":
			return self.eval_sdf_combinator(prog, e, target, rest, SUBTRACT, 0.0);

		case "intersect":
		case "common":
			return self.eval_sdf_combinator(prog, e, target, rest, INTERSECT, 0.0);

		default:
			return EVAL_ERROR~;
	}
}

fn mesh::SdfNodeId sdf_combine_nodes(mesh::SdfGraph* g, mesh::SdfNodeId a, mesh::SdfNodeId b, BoolOp op, double k) @local
{
	switch (op)
	{
		case UNION:     return g.add_union(a, b, k);
		case SUBTRACT:  return g.add_subtract(a, b, k);
		case INTERSECT: return g.add_intersect(a, b, k);
	}
}

fn Value? EvalCtx.eval_sdf_combinator(
	&self,
	Program* prog,
	Expr e,
	Value* target,
	CallArg[] args,
	BoolOp op,
	double default_k
) => @pool()
{
	String op_name = e.call.callee;
	Value other_val;
	defer other_val.free();
	bool has_other = false;
	double k = default_k;
	bool has_k = false;

	bool has_single_at = false;
	Vec3d single_at = { 0, 0, 0 };
	bool has_batch_at = false;
	List {Vec3d} offsets;
	offsets.tinit();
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
						self.set_errorf(arg.line, arg.col, "Multiple values for '%s' SDF operand", op_name);
						return EVAL_ERROR~;
					}
					other_val = v;
					v = {};
					has_other = true;
				case 1:
					if (v.kind == NUMBER)
					{
						k = self.expect_num(&v, arg.line, arg.col, "SDF blend k")!;
						has_k = true;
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
					if (!has_k && v.kind == NUMBER)
					{
						k = self.expect_num(&v, arg.line, arg.col, "SDF blend k")!;
						has_k = true;
					}
					else if (!has_single_at && !has_batch_at)
					{
						self.parse_bool_at_value(&v, arg.line, arg.col, op_name, &has_single_at, &single_at, &has_batch_at, &offsets)!;
					}
					else
					{
						self.set_errorf(arg.line, arg.col, "%s() accepts (other, k=..., at=...)", op_name);
						return EVAL_ERROR~;
					}
				default:
					self.set_errorf(arg.line, arg.col, "%s() accepts at most 3 positional arguments (other, k=..., at=...)", op_name);
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "other": case "b": case "cutter": case "tool":
					if (has_other)
					{
						self.set_errorf(arg.line, arg.col, "Multiple values for '%s' SDF operand", op_name);
						return EVAL_ERROR~;
					}
					other_val = v;
					v = {};
					has_other = true;
				case "k": case "smooth": case "blend": case "r": case "radius":
					k = self.expect_num(&v, arg.line, arg.col, "SDF blend k")!;
					has_k = true;
				case "at": case "offset": case "offsets": case "pos":
					if (has_single_at || has_batch_at)
					{
						self.set_errorf(arg.line, arg.col, "Multiple values for '%s' 'at' offset", op_name);
						return EVAL_ERROR~;
					}
					self.parse_bool_at_value(&v, arg.line, arg.col, op_name, &has_single_at, &single_at, &has_batch_at, &offsets)!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, op_name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_other || other_val.kind != SDF)
	{
		self.set_errorf(e.line, e.col, "%s() requires an SDF operand", op_name);
		return EVAL_ERROR~;
	}
	if (k < 0.0)
	{
		self.set_errorf(e.line, e.col, "%s() blend radius 'k' must be >= 0", op_name);
		return EVAL_ERROR~;
	}

	mesh::SdfGraph* g = &target.sdf.graph;
	mesh::SdfNodeId cur = target.sdf.root;

	if (has_batch_at)
	{
		if (offsets.len() > 0)
		{
			mesh::SdfNodeId b_base = merge_sdf_into(g, &other_val.sdf.graph, other_val.sdf.root);
			foreach (off : offsets)
			{
				mesh::SdfNodeId shifted = g.add_transform(b_base, kmath::mat4d_translate(off));
				cur = sdf_combine_nodes(g, cur, shifted, op, k);
			}
		}
	}
	else if (has_single_at)
	{
		mesh::SdfNodeId b_id = merge_sdf_into(g, &other_val.sdf.graph, other_val.sdf.root);
		mesh::SdfNodeId shifted = g.add_transform(b_id, kmath::mat4d_translate(single_at));
		cur = sdf_combine_nodes(g, cur, shifted, op, k);
	}
	else
	{
		mesh::SdfNodeId b_id = merge_sdf_into(g, &other_val.sdf.graph, other_val.sdf.root);
		cur = sdf_combine_nodes(g, cur, b_id, op, k);
	}

	target.sdf.root = cur;
	Value out = *target;
	*target = {};
	return out;
}

fn Value? EvalCtx.eval_sdf_mirror(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	Axis axis = X;
	if (args.len > 1)
	{
		self.set_error(e.line, e.col, "mirror() on SDF accepts at most 1 argument (axis=x)");
		return EVAL_ERROR~;
	}
	if (args.len == 1)
	{
		if (args[0].name.len > 0 && args[0].name != "axis")
		{
			self.set_errorf(args[0].line, args[0].col, "Unknown keyword argument '%s' for SDF 'mirror'", args[0].name);
			return EVAL_ERROR~;
		}
		axis = self.parse_axis_arg(prog, args[0].value, args[0].line, args[0].col)!;
	}

	target.sdf.root = target.sdf.graph.add_mirror(target.sdf.root, axis);
	Value out = *target;
	*target = {};
	return out;
}

fn Value? EvalCtx.eval_sdf_shell(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	String op_name = e.call.callee;
	if (args.len != 1) return self.arity_err(e, op_name, "1");
	if (args[0].name.len > 0 && args[0].name != "thickness" && args[0].name != "t" && args[0].name != "thick")
	{
		self.set_errorf(args[0].line, args[0].col, "Unknown keyword argument '%s' for '%s'", args[0].name, op_name);
		return EVAL_ERROR~;
	}
	Value v = self.eval_expr(prog, args[0].value)!;
	defer v.free();
	double thickness = self.expect_num(&v, args[0].line, args[0].col, "SDF shell thickness")!;
	if (thickness <= 0.0)
	{
		self.set_errorf(e.line, e.col, "%s() thickness must be > 0", op_name);
		return EVAL_ERROR~;
	}

	target.sdf.root = target.sdf.graph.add_shell(target.sdf.root, thickness);
	Value out = *target;
	*target = {};
	return out;
}

fn Value? EvalCtx.eval_sdf_round(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	if (args.len != 1) return self.arity_err(e, "sdf_round", "1");
	if (args[0].name.len > 0 && args[0].name != "radius" && args[0].name != "r")
	{
		self.set_errorf(args[0].line, args[0].col, "Unknown keyword argument '%s' for 'sdf_round'", args[0].name);
		return EVAL_ERROR~;
	}
	Value v = self.eval_expr(prog, args[0].value)!;
	defer v.free();
	double radius = self.expect_num(&v, args[0].line, args[0].col, "sdf_round radius")!;
	if (radius < 0.0)
	{
		self.set_error(e.line, e.col, "sdf_round() radius must be >= 0");
		return EVAL_ERROR~;
	}

	target.sdf.root = target.sdf.graph.add_round(target.sdf.root, radius);
	Value out = *target;
	*target = {};
	return out;
}

fn Value? EvalCtx.eval_sdf_displace(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	String op_name = e.call.callee;
	double amp = 0.05;
	double freq = 3.0;
	int octaves = 3;
	long seed = 0;
	bool ridged = false;
	String[*] pos_names = { "amp", "freq", "octaves", "seed", "ridged" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], op_name)!;
		switch (key)
		{
			case "amp": case "amplitude":
				amp = self.expect_num(&v, arg.line, arg.col, "SDF displace amp")!;
			case "freq": case "scale":
				freq = self.expect_num(&v, arg.line, arg.col, "SDF displace freq")!;
			case "octaves":
				octaves = self.expect_int(&v, arg.line, arg.col, "SDF displace octaves")!;
			case "seed":
				seed = self.expect_long(&v, arg.line, arg.col, "SDF displace seed")!;
			case "ridged":
				ridged = self.expect_bool(&v, arg.line, arg.col, "SDF displace ridged")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, op_name);
				return EVAL_ERROR~;
		}
	}

	if (freq <= 0.0 || octaves < 1 || octaves > 8)
	{
		self.set_errorf(e.line, e.col, "%s() requires freq > 0 and octaves in 1..8", op_name);
		return EVAL_ERROR~;
	}

	target.sdf.root = target.sdf.graph.add_displace(target.sdf.root, amp, freq, octaves, (uint)(ulong)seed, ridged);
	Value out = *target;
	*target = {};
	return out;
}

fn Value? EvalCtx.eval_sdf_garment(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	double offset = 0.015;
	double thickness = 0.015;
	double flare = 0.0;
	double k = 0.008;
	Value mask_val;
	defer mask_val.free();
	bool has_mask = false;
	String[*] pos_names = { "offset", "thickness", "mask", "flare", "k" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0 && pos == 0 && v.kind == SDF && !has_mask)
		{
			mask_val = v;
			v = {};
			has_mask = true;
			continue;
		}
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "sdf_garment")!;
		switch (key)
		{
			case "offset": case "clearance": case "gap":
				offset = self.expect_num(&v, arg.line, arg.col, "sdf_garment offset")!;
			case "thickness": case "thick": case "t":
				thickness = self.expect_num(&v, arg.line, arg.col, "sdf_garment thickness")!;
			case "mask": case "clip":
				if (has_mask)
				{
					self.set_error(arg.line, arg.col, "Multiple values for sdf_garment() 'mask'");
					return EVAL_ERROR~;
				}
				if (v.kind != SDF)
				{
					self.set_error(arg.line, arg.col, "sdf_garment() 'mask' must be an SDF");
					return EVAL_ERROR~;
				}
				mask_val = v;
				v = {};
				has_mask = true;
			case "flare":
				flare = self.expect_num(&v, arg.line, arg.col, "sdf_garment flare")!;
			case "k": case "smooth": case "blend":
				k = self.expect_num(&v, arg.line, arg.col, "sdf_garment k")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sdf_garment'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (offset < 0.0 || thickness <= 0.0 || flare < 0.0 || k < 0.0)
	{
		self.set_error(e.line, e.col, "sdf_garment() requires offset >= 0, thickness > 0, flare >= 0, and k >= 0");
		return EVAL_ERROR~;
	}

	mesh::SdfGraph* g = &target.sdf.graph;
	mesh::SdfNodeId mask_id = mesh::NO_SDF_NODE;
	if (has_mask)
	{
		mask_id = merge_sdf_into(g, &mask_val.sdf.graph, mask_val.sdf.root);
	}
	target.sdf.root = g.add_garment(target.sdf.root, offset, thickness, mask_id, flare, k);
	Value out = *target;
	*target = {};
	return out;
}

fn Value? EvalCtx.eval_sdf_mesh(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	String op_name = e.call.callee;
	mesh::SdfExtractOptions opts = mesh::DEFAULT_SDF_EXTRACT_OPTIONS;
	String[*] pos_names = { "res", "project", "angle" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], op_name)!;
		switch (key)
		{
			case "res": case "resolution":
				opts.resolution = self.expect_int(&v, arg.line, arg.col, "sdf_mesh res")!;
			case "voxel_size": case "voxel":
				opts.voxel_size = self.expect_num(&v, arg.line, arg.col, "sdf_mesh voxel_size")!;
			case "iso": case "iso_level":
				opts.iso_level = self.expect_num(&v, arg.line, arg.col, "sdf_mesh iso")!;
			case "project": case "project_iters":
				opts.project_iters = self.expect_int(&v, arg.line, arg.col, "sdf_mesh project")!;
			case "angle": case "smooth_angle": case "smooth_angle_deg":
				opts.smooth_angle_deg = (float)self.expect_num(&v, arg.line, arg.col, "sdf_mesh angle")!;
			case "bounds":
				if ((v.kind != TUPLE && v.kind != LIST) || v.elems.len() != 2)
				{
					self.set_error(arg.line, arg.col, "sdf_mesh() bounds must be ((min_x, min_y, min_z), (max_x, max_y, max_z))");
					return EVAL_ERROR~;
				}
				Vec3d bmin = self.expect_vec3(v.elems.get_ref(0), arg.line, arg.col, "sdf_mesh bounds min")!;
				Vec3d bmax = self.expect_vec3(v.elems.get_ref(1), arg.line, arg.col, "sdf_mesh bounds max")!;
				opts.use_custom_bounds = true;
				opts.custom_bounds = { .min = bmin, .max = bmax, .valid = true };
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, op_name);
				return EVAL_ERROR~;
		}
	}

	PolyMesh? extracted = mesh::sdf_extract_mesh(&target.sdf.graph, target.sdf.root, opts, self.ev.allocator);
	if (catch err = extracted)
	{
		switch (err)
		{
			case mesh::INVALID_SDF_ARGS:
				self.set_errorf(e.line, e.col, "%s() received invalid arguments (res in 8..%d, project in 0..32, angle in 0..180)", op_name, mesh::MAX_SDF_RESOLUTION);
			case mesh::SDF_EMPTY_SURFACE:
				self.set_errorf(e.line, e.col, "%s() produced an empty surface", op_name);
			case mesh::SDF_LIMIT_EXCEEDED:
				self.set_errorf(e.line, e.col, "%s() bounds are unbounded or exceeded safety limits", op_name);
			default:
				self.set_errorf(e.line, e.col, "%s() extraction failed", op_name);
		}
		return EVAL_ERROR~;
	}
	return val_mesh(extracted, self.ev.allocator, smooth_set: true, pivot_set: false);
}
