<*
 Decimation, culling, tagging, sculpt, remesh, bake transfer, silhouette, and FFD operators for `.kiln`.
*>
module kiln::lang;

import std::collections::list;
import std::io::file;
import std::math;
import kiln::kmath;
import kiln::mesh;
import kiln::tex;

// --- QEM Mesh Decimation ---

fn bool is_single_focus_tuple(Value* v) @local
{
	if ((v.kind != TUPLE && v.kind != LIST) || v.elems == null || v.elems.len() != 3) return false;
	Value* e0 = v.elems.get_ref(0);
	Value* e1 = v.elems.get_ref(1);
	Value* e2 = v.elems.get_ref(2);
	return (e0.kind == TUPLE || e0.kind == LIST) && e1.kind == NUMBER && e2.kind == NUMBER;
}

fn mesh::DecimateFocus? EvalCtx.parse_decimate_focus_entry(&self, Value* v, sz line, sz col)
{
	if ((v.kind != TUPLE && v.kind != LIST) || v.elems == null || v.elems.len() != 3)
	{
		self.set_error(line, col, "decimate() focus entries must be 3-tuples ((x, y, z), radius, weight)");
		return EVAL_ERROR~;
	}
	Vec3d center = self.expect_vec3(v.elems.get_ref(0), line, col, "decimate focus center")!;
	double radius = self.expect_num(v.elems.get_ref(1), line, col, "decimate focus radius")!;
	double weight = self.expect_num(v.elems.get_ref(2), line, col, "decimate focus weight")!;
	if (!math::is_finite(radius) || radius <= 0.0)
	{
		self.set_error(line, col, "decimate() focus radius must be > 0");
		return EVAL_ERROR~;
	}
	if (!math::is_finite(weight) || weight <= 0.0)
	{
		self.set_error(line, col, "decimate() focus weight must be > 0");
		return EVAL_ERROR~;
	}
	return { .center = center, .radius = radius, .weight = weight };
}

fn void? EvalCtx.parse_decimate_focus(&self, Value* v, sz line, sz col, List {mesh::DecimateFocus}* out)
{
	out.clear();
	if (is_single_focus_tuple(v))
	{
		out.push(self.parse_decimate_focus_entry(v, line, col)!);
		return;
	}
	if ((v.kind != LIST && v.kind != TUPLE) || v.elems == null)
	{
		self.set_error(line, col, "decimate() focus must be a list of ((x, y, z), radius, weight) tuples");
		return EVAL_ERROR~;
	}
	out.reserve(v.elems.len());
	foreach (&el : *v.elems)
	{
		out.push(self.parse_decimate_focus_entry(el, line, col)!);
	}
}

fn Value? EvalCtx.eval_op_decimate(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	mesh::DecimateOptions opts = mesh::default_decimate_options();
	List {mesh::DecimateFocus} focus_list;
	focus_list.init(self.ev.allocator);
	defer focus_list.free();
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();

		if (arg.name.len == 0)
		{
			if (pos == 0)
			{
				double val = self.expect_num(&v, arg.line, arg.col, "decimate ratio or target_tris")!;
				if (val > 1.0)
				{
					if (math::floor(val) != val || val > 9007199254740992.0)
					{
						self.set_error(arg.line, arg.col, "decimate() ratio must be in (0, 1] or an integer target_tris > 1");
						return EVAL_ERROR~;
					}
					opts.target_tris = (sz)val;
				}
				else
				{
					opts.ratio = val;
					opts.target_tris = 0;
				}
			}
			else
			{
				self.set_error(arg.line, arg.col, "decimate() accepts at most 1 positional argument (ratio or target_tris); pass additional options as keywords");
				return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "ratio":
					opts.ratio = self.expect_num(&v, arg.line, arg.col, "decimate ratio")!;
				case "target_tris": case "tris": case "target":
					long n = self.expect_long(&v, arg.line, arg.col, "decimate target_tris")!;
					if (n < 0)
					{
						self.set_error(arg.line, arg.col, "decimate() target_tris must be >= 0");
						return EVAL_ERROR~;
					}
					opts.target_tris = (sz)n;
				case "max_error": case "error":
					opts.max_error = self.expect_num(&v, arg.line, arg.col, "decimate max_error")!;
				case "preserve_boundary": case "boundary":
					opts.preserve_boundary = self.expect_bool(&v, arg.line, arg.col, "decimate preserve_boundary")!;
				case "preserve_uv": case "uv":
					opts.preserve_uv = self.expect_bool(&v, arg.line, arg.col, "decimate preserve_uv")!;
				case "relax_uv_seams":
					opts.relax_uv_seams = self.expect_bool(&v, arg.line, arg.col, "decimate relax_uv_seams")!;
				case "preserve_materials": case "materials":
					opts.preserve_materials = self.expect_bool(&v, arg.line, arg.col, "decimate preserve_materials")!;
				case "angle": case "sharp_angle": case "sharp_angle_deg":
					opts.sharp_angle_deg = self.expect_num(&v, arg.line, arg.col, "decimate angle")!;
				case "focus":
					self.parse_decimate_focus(&v, arg.line, arg.col, &focus_list)!;
				case "symmetric": case "sym":
					opts.symmetric = self.expect_bool(&v, arg.line, arg.col, "decimate symmetric")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'decimate'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	opts.focus = focus_list.array_view();
	PolyMesh? out = mesh::op_decimate(target.mesh, opts, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "decimate() requires ratio in (0, 1] or target_tris > 0, max_error >= 0, angle in [0, 180], and focus radius/weight > 0");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn void? EvalCtx.collect_cull_occluders(
	&self,
	Value* val,
	sz line,
	sz col,
	List {PolyMesh*}* out,
	String op_name = "cull_contacts")
{
	switch (val.kind)
	{
		case MESH:
			out.push(val.mesh);
		case STRING:
			ScenePart*? part = self.ev.scene.find_part(val.str);
			if (catch part)
			{
				self.set_errorf(line, col, "%s(): part '%s' not found in scene", op_name, val.str);
				return EVAL_ERROR~;
			}
			out.push(&part.mesh);
		case LIST:
		case TUPLE:
			if (val.elems == null) return;
			foreach (&item : *val.elems)
			{
				if (item.kind == MESH)
				{
					out.push(item.mesh);
				}
				else if (item.kind == STRING)
				{
					ScenePart*? part = self.ev.scene.find_part(item.str);
					if (catch part)
					{
						self.set_errorf(line, col, "%s(): part '%s' not found in scene", op_name, item.str);
						return EVAL_ERROR~;
					}
					out.push(&part.mesh);
				}
				else
				{
					self.set_errorf(line, col, "%s() occluder list elements must be meshes or part name strings", op_name);
					return EVAL_ERROR~;
				}
			}
		default:
			self.set_errorf(line, col, "%s() occluder must be a mesh, part name string, or list of meshes/names", op_name);
			return EVAL_ERROR~;
	}
}

fn Value? EvalCtx.eval_op_cull_contacts(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	Value other_val;
	defer other_val.free();
	bool has_other = false;
	sz other_line = e.line;
	sz other_col = e.col;
	double eps = mesh::DEFAULT_CONTACT_EPS;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();

		if (arg.name.len == 0)
		{
			if (pos == 0)
			{
				if (has_other)
				{
					self.set_error(arg.line, arg.col, "cull_contacts() received duplicate occluder argument");
					return EVAL_ERROR~;
				}
				other_val = v;
				v = {};
				has_other = true;
				other_line = arg.line;
				other_col = arg.col;
			}
			else if (pos == 1)
			{
				eps = self.expect_num(&v, arg.line, arg.col, "cull_contacts eps")!;
			}
			else
			{
				self.set_error(arg.line, arg.col, "cull_contacts() accepts at most 2 positional arguments ([other], [eps=0.002])");
				return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "other":
				case "occluder":
					if (has_other)
					{
						self.set_error(arg.line, arg.col, "cull_contacts() received duplicate occluder argument");
						return EVAL_ERROR~;
					}
					other_val = v;
					v = {};
					has_other = true;
					other_line = arg.line;
					other_col = arg.col;
				case "eps":
				case "tol":
					eps = self.expect_num(&v, arg.line, arg.col, "cull_contacts eps")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'cull_contacts'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!math::is_finite(eps) || eps <= 0.0)
	{
		self.set_error(e.line, e.col, "cull_contacts() eps must be a positive finite number");
		return EVAL_ERROR~;
	}

	@pool()
	{
		List {PolyMesh*} extras;
		extras.tinit(4);
		if (has_other)
		{
			self.collect_cull_occluders(&other_val, other_line, other_col, &extras)!;
		}
		bool[] mat_opaque = mesh::scene_material_opaque_mask(&self.ev.scene, tmem);
		(void)mesh::cull_contact_faces(
			target.mesh,
			extra_occluders: extras.array_view(),
			contact_eps: eps,
			cull_internal_shells: true,
			mat_opaque: mat_opaque
		);
	};

	Value out = *target;
	*target = {};
	return out;
}

fn Value? EvalCtx.eval_op_cull_under(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	Value garments_val;
	defer garments_val.free();
	bool has_garments = false;
	sz g_line = e.line;
	sz g_col = e.col;
	double max_depth = 0.045;
	int keep_rim = 1;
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
					if (has_garments)
					{
						self.set_error(arg.line, arg.col, "cull_under() received duplicate garments argument");
						return EVAL_ERROR~;
					}
					garments_val = v;
					v = {};
					has_garments = true;
					g_line = arg.line;
					g_col = arg.col;
				case 1:
					max_depth = self.expect_num(&v, arg.line, arg.col, "cull_under max_depth")!;
				case 2:
					keep_rim = self.expect_int(&v, arg.line, arg.col, "cull_under keep_rim")!;
				default:
					self.set_error(arg.line, arg.col, "cull_under() accepts at most 3 positional arguments (garments, max_depth=0.045, keep_rim=1)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "garments":
				case "occluders":
				case "garment":
				case "occluder":
					if (has_garments)
					{
						self.set_error(arg.line, arg.col, "cull_under() received duplicate garments argument");
						return EVAL_ERROR~;
					}
					garments_val = v;
					v = {};
					has_garments = true;
					g_line = arg.line;
					g_col = arg.col;
				case "max_depth":
				case "depth":
					max_depth = self.expect_num(&v, arg.line, arg.col, "cull_under max_depth")!;
				case "keep_rim":
				case "keep_rim_rings":
				case "rings":
					keep_rim = self.expect_int(&v, arg.line, arg.col, "cull_under keep_rim")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'cull_under'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_garments)
	{
		self.set_error(e.line, e.col, "cull_under() requires a 'garments' mesh, part name, or list");
		return EVAL_ERROR~;
	}

	PolyMesh? out;
	@pool()
	{
		List {PolyMesh*} garments;
		garments.tinit(4);
		self.collect_cull_occluders(&garments_val, g_line, g_col, &garments, "cull_under")!;
		out = mesh::op_cull_under(target.mesh, garments.array_view(), max_depth, keep_rim, null, self.ev.allocator);
	};
	if (catch out)
	{
		self.set_error(e.line, e.col, "cull_under() requires max_depth > 0 and keep_rim in 0..8");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn PolyMesh*? EvalCtx.resolve_mesh_or_part_name(&self, Value* v, sz line, sz col, String op_name)
{
	if (v.kind == MESH) return v.mesh;
	if (v.kind == STRING)
	{
		ScenePart*? part = self.ev.scene.find_part(v.str);
		if (catch part)
		{
			self.set_errorf(line, col, "%s(): part '%s' not found in scene", op_name, v.str);
			return EVAL_ERROR~;
		}
		return &part.mesh;
	}
	self.set_errorf(line, col, "%s() target must be a mesh or a part name string", op_name);
	return EVAL_ERROR~;
}


fn Value? EvalCtx.eval_op_tag_mode(&self, Program* prog, Expr e, Value* target, CallArg[] args, TagOpMode mode)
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

	switch (mode)
	{
		case SET:    mesh::op_set_faces_tag(target.mesh, faces_sel, name_val.str);
		case ADD:    mesh::op_add_faces_tag(target.mesh, faces_sel, name_val.str);
		case REMOVE: mesh::op_remove_faces_tag(target.mesh, faces_sel, name_val.str);
	}
	Value out = *target;
	*target = {};
	return out;
}

fn Value? EvalCtx.eval_op_tag(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	return self.eval_op_tag_mode(prog, e, target, args, SET);
}

fn Value? EvalCtx.eval_op_extract(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	mesh::ExtractParams params = mesh::default_extract_params();
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "faces" || arg.name == "sel")
		{
			params.faces = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		if (arg.name == "region" || arg.name == "tag")
		{
			params.faces = self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "extract")!;
			continue;
		}
		if (arg.name.len == 0 && pos == 0)
		{
			Expr ae = *prog.expr(arg.value);
			if (ae.kind == IDENT && !self.has_bound_ident(ae.name))
			{
				params.faces = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
				pos = 1;
				continue;
			}
			Value v = self.eval_expr(prog, arg.value)!;
			defer v.free();
			if (v.kind == NUMBER)
			{
				params.offset = self.expect_num(&v, arg.line, arg.col, "extract offset")!;
				pos = 2;
				continue;
			}
			params.faces = self.resolve_face_selector_value(&v, arg.line, arg.col)!;
			pos = 1;
			continue;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 1: params.offset = self.expect_num(&v, arg.line, arg.col, "extract offset")!;
				case 2: params.thickness = self.expect_num(&v, arg.line, arg.col, "extract thickness")!;
				default:
					self.set_error(arg.line, arg.col, "extract() accepts at most 3 positional arguments (faces=all, offset=0.006, thickness=0.004)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "offset":
					params.offset = self.expect_num(&v, arg.line, arg.col, "extract offset")!;
				case "thickness": case "thick":
					params.thickness = self.expect_num(&v, arg.line, arg.col, "extract thickness")!;
				case "border_smooth": case "smooth_border":
					params.border_smooth = self.expect_int(&v, arg.line, arg.col, "extract border_smooth")!;
				case "flare":
					params.flare = self.expect_num(&v, arg.line, arg.col, "extract flare")!;
				case "solid":
					params.solid = self.expect_bool(&v, arg.line, arg.col, "extract solid")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'extract'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	PolyMesh? out = mesh::op_extract(target.mesh, params, self.ev.allocator);
	if (catch err = out)
	{
		if (err == mesh::GARMENT_EMPTY_SELECTION)
		{
			self.set_error(e.line, e.col, "extract() matched zero faces on the source mesh");
		}
		else
		{
			self.set_error(e.line, e.col, "extract() requires offset >= -1.0, thickness >= 1e-5 (when solid), border_smooth in 0..16, and flare >= -1.0");
		}
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_op_shrinkwrap(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	Value tgt_val;
	defer tgt_val.free();
	bool has_tgt = false;
	sz tgt_line = e.line;
	sz tgt_col = e.col;
	mesh::ShrinkwrapParams params = mesh::default_shrinkwrap_params();
	params.offset = 0.004;
	sz pos = 0;

	foreach (arg : args)
	{
		if ((arg.name.len == 0 && pos == 2) || arg.name == "mode")
		{
			@pool()
			{
				DString word;
				word.tinit(32);
				self.parse_enum_word_arg(prog, arg.value, arg.line, arg.col, "shrinkwrap mode", &word)!;
				switch (word.str_view().to_lower_tcopy())
				{
					case "nearest":
					case "nearest_surface":
					case "closest":
						params.mode = NEAREST_SURFACE;
					case "normal":
					case "project_normal":
					case "project":
						params.mode = PROJECT_NORMAL;
					default:
						self.set_error(arg.line, arg.col, "shrinkwrap() mode must be 'nearest' or 'normal'");
						return EVAL_ERROR~;
				}
			};
			if (arg.name.len == 0) pos++;
			continue;
		}
		if ((arg.name.len == 0 && pos == 3) || arg.name == "faces" || arg.name == "sel")
		{
			params.faces = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			if (arg.name.len == 0) pos++;
			continue;
		}
		if (arg.name == "region" || arg.name == "tag")
		{
			params.faces = self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "shrinkwrap")!;
			continue;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0:
					if (has_tgt)
					{
						self.set_error(arg.line, arg.col, "shrinkwrap() received duplicate target argument");
						return EVAL_ERROR~;
					}
					tgt_val = v;
					v = {};
					has_tgt = true;
					tgt_line = arg.line;
					tgt_col = arg.col;
				case 1: params.offset = self.expect_num(&v, arg.line, arg.col, "shrinkwrap offset")!;
				case 4: params.strength = self.expect_num(&v, arg.line, arg.col, "shrinkwrap strength")!;
				default:
					self.set_error(arg.line, arg.col, "shrinkwrap() accepts at most 5 positional arguments (target, offset=0.004, mode=\"nearest\", faces=all, blend=1.0)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "target": case "other": case "surface":
					if (has_tgt)
					{
						self.set_error(arg.line, arg.col, "shrinkwrap() received duplicate target argument");
						return EVAL_ERROR~;
					}
					tgt_val = v;
					v = {};
					has_tgt = true;
					tgt_line = arg.line;
					tgt_col = arg.col;
				case "offset":
					params.offset = self.expect_num(&v, arg.line, arg.col, "shrinkwrap offset")!;
				case "blend": case "factor": case "strength":
					params.strength = self.expect_num(&v, arg.line, arg.col, "shrinkwrap strength")!;
				case "feather":
					params.feather = self.expect_num(&v, arg.line, arg.col, "shrinkwrap feather")!;
				case "max_dist": case "max_distance":
					params.max_dist = self.expect_num(&v, arg.line, arg.col, "shrinkwrap max_dist")!;
				case "max_angle": case "max_angle_deg":
					params.max_angle_deg = self.expect_num(&v, arg.line, arg.col, "shrinkwrap max_angle")!;
				case "relax": case "relax_iters":
					params.relax_iters = self.expect_int(&v, arg.line, arg.col, "shrinkwrap relax")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'shrinkwrap'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_tgt)
	{
		self.set_error(e.line, e.col, "shrinkwrap() requires a target mesh or scene part name");
		return EVAL_ERROR~;
	}
	PolyMesh* tgt_mesh = self.resolve_mesh_or_part_name(&tgt_val, tgt_line, tgt_col, "shrinkwrap")!;
	PolyMesh? out = mesh::op_shrinkwrap_ex(target.mesh, tgt_mesh, params, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "shrinkwrap() requires non-empty meshes, finite offset, blend/strength in [0.0, 1.0], feather >= 0, max_angle <= 180, and relax in 0..16");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_op_displace_proj(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	Value path_val;
	defer path_val.free();
	bool has_path = false;
	sz path_line = e.line;
	sz path_col = e.col;
	mesh::DisplaceProjParams params = mesh::default_displace_proj_params();
	uint layer = 0;
	sz pos_idx = 0;

	foreach (arg : args)
	{
		if ((arg.name.len == 0 && pos_idx == 11) || arg.name == "mode")
		{
			@pool()
			{
				DString word;
				word.tinit(32);
				self.parse_enum_word_arg(prog, arg.value, arg.line, arg.col, "displace_proj mode", &word)!;
				switch (word.str_view().to_lower_tcopy())
				{
					case "dir":
					case "along_dir":
						params.mode = ALONG_DIR;
					case "normal":
					case "along_normal":
						params.mode = ALONG_NORMAL;
					default:
						self.set_error(arg.line, arg.col, "displace_proj() mode must be 'dir' or 'normal'");
						return EVAL_ERROR~;
				}
			};
			if (arg.name.len == 0) pos_idx++;
			continue;
		}
		if ((arg.name.len == 0 && pos_idx == 15) || arg.name == "faces" || arg.name == "sel")
		{
			params.faces = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			if (arg.name.len == 0) pos_idx++;
			continue;
		}
		if (arg.name == "region" || arg.name == "tag")
		{
			params.faces = self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "displace_proj")!;
			continue;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos_idx)
			{
				case 0:
					if (v.kind != STRING || v.str.len == 0)
					{
						self.set_error(arg.line, arg.col, "displace_proj() path must be a non-empty string");
						return EVAL_ERROR~;
					}
					path_val.free();
					path_val = v;
					v = {};
					has_path = true;
					path_line = arg.line;
					path_col = arg.col;
				case 1:  params.pos = self.expect_vec3(&v, arg.line, arg.col, "displace_proj pos")!;
				case 2:  params.dir = self.expect_vec3(&v, arg.line, arg.col, "displace_proj dir")!;
				case 3:  params.up = self.expect_vec3(&v, arg.line, arg.col, "displace_proj up")!;
				case 4:  params.size = self.parse_vec2_or_scalar(&v, arg.line, arg.col, "displace_proj size")!;
				case 5:  params.depth = self.expect_num(&v, arg.line, arg.col, "displace_proj depth")!;
				case 6:
					params.reach = self.expect_num(&v, arg.line, arg.col, "displace_proj reach")!;
					if (!math::is_finite(params.reach) || params.reach <= 0.0)
					{
						self.set_error(arg.line, arg.col, "displace_proj() reach must be > 0");
						return EVAL_ERROR~;
					}
				case 7:  params.mid = self.expect_num(&v, arg.line, arg.col, "displace_proj mid")!;
				case 8:  params.blur_radius = self.expect_int(&v, arg.line, arg.col, "displace_proj blur")!;
				case 9:  params.normal_falloff = self.expect_num(&v, arg.line, arg.col, "displace_proj normal_falloff")!;
				case 10: params.border_fade = self.expect_num(&v, arg.line, arg.col, "displace_proj border_fade")!;
				case 12: params.mirror_x = self.expect_bool(&v, arg.line, arg.col, "displace_proj mirror_x")!;
				case 13:
					long l = self.expect_long(&v, arg.line, arg.col, "displace_proj layer")!;
					if (l < 0 || l > (long)uint::max)
					{
						self.set_error(arg.line, arg.col, "displace_proj() layer must be >= 0");
						return EVAL_ERROR~;
					}
					layer = (uint)l;
				case 14: params.subdivs = self.expect_int(&v, arg.line, arg.col, "displace_proj subdivs")!;
				default:
					self.set_error(arg.line, arg.col, "displace_proj() received too many positional arguments");
					return EVAL_ERROR~;
			}
			pos_idx++;
		}
		else
		{
			switch (arg.name)
			{
				case "path": case "src": case "source":
					if (v.kind != STRING || v.str.len == 0)
					{
						self.set_error(arg.line, arg.col, "displace_proj() path must be a non-empty string");
						return EVAL_ERROR~;
					}
					path_val.free();
					path_val = v;
					v = {};
					has_path = true;
					path_line = arg.line;
					path_col = arg.col;
				case "pos": case "center":
					params.pos = self.expect_vec3(&v, arg.line, arg.col, "displace_proj pos")!;
				case "dir":
					params.dir = self.expect_vec3(&v, arg.line, arg.col, "displace_proj dir")!;
				case "up":
					params.up = self.expect_vec3(&v, arg.line, arg.col, "displace_proj up")!;
				case "size":
					params.size = self.parse_vec2_or_scalar(&v, arg.line, arg.col, "displace_proj size")!;
				case "depth":
					params.depth = self.expect_num(&v, arg.line, arg.col, "displace_proj depth")!;
				case "reach":
					params.reach = self.expect_num(&v, arg.line, arg.col, "displace_proj reach")!;
					if (!math::is_finite(params.reach) || params.reach <= 0.0)
					{
						self.set_error(arg.line, arg.col, "displace_proj() reach must be > 0");
						return EVAL_ERROR~;
					}
				case "mid":
					params.mid = self.expect_num(&v, arg.line, arg.col, "displace_proj mid")!;
				case "blur": case "blur_radius":
					params.blur_radius = self.expect_int(&v, arg.line, arg.col, "displace_proj blur")!;
				case "normal_falloff":
					params.normal_falloff = self.expect_num(&v, arg.line, arg.col, "displace_proj normal_falloff")!;
				case "border_fade":
					params.border_fade = self.expect_num(&v, arg.line, arg.col, "displace_proj border_fade")!;
				case "mirror_x": case "mirror":
					params.mirror_x = self.expect_bool(&v, arg.line, arg.col, "displace_proj mirror_x")!;
				case "layer":
					long l = self.expect_long(&v, arg.line, arg.col, "displace_proj layer")!;
					if (l < 0 || l > (long)uint::max)
					{
						self.set_error(arg.line, arg.col, "displace_proj() layer must be >= 0");
						return EVAL_ERROR~;
					}
					layer = (uint)l;
				case "subdivs": case "subdivisions":
					params.subdivs = self.expect_int(&v, arg.line, arg.col, "displace_proj subdivs")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'displace_proj'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_path)
	{
		self.set_error(e.line, e.col, "displace_proj() requires an image file 'path' string");
		return EVAL_ERROR~;
	}

	params.zero_mid = params.mid == 0.0;
	params.no_blur = params.blur_radius == 0;
	params.no_normal_falloff = params.normal_falloff == 0.0;
	params.no_border_fade = params.border_fade == 0.0;

	String resolved = self.resolve_asset_read_path(path_val.str, path_line, path_col, "displace_proj", "image", true)!;
	defer free_owned_str(&resolved, self.ev.allocator);

	char[] bytes;
	bool owns_bytes = false;
	$if env::WASM:
		char[]? vfs_bytes = tex::vfs_get(resolved);
		if (catch vfs_bytes)
		{
			self.set_errorf(path_line, path_col, "displace_proj(): failed to read '%s' from browser VFS", path_val.str);
			return EVAL_ERROR~;
		}
		bytes = vfs_bytes;
	$else
		char[]? loaded = file::load(self.ev.allocator, resolved);
		if (catch loaded)
		{
			self.set_errorf(path_line, path_col, "displace_proj(): failed to read '%s'", path_val.str);
			return EVAL_ERROR~;
		}
		bytes = loaded;
		owns_bytes = true;
	$endif
	defer if (owns_bytes) alloc::free(self.ev.allocator, bytes);

	PolyMesh? out = mesh::op_displace_proj_bytes(target.mesh, bytes, layer, params, self.ev.allocator);
	if (catch err = out)
	{
		if (err == mesh::SCULPT_IMAGE_ERROR)
		{
			self.set_errorf(path_line, path_col, "displace_proj(): failed to decode image '%s' (or unsupported layer)", path_val.str);
		}
		else
		{
			self.set_error(e.line, e.col, "displace_proj() received invalid parameters (size > 0, reach > 0, mid in [0,1], blur in 0..16, normal_falloff in [0,0.95], border_fade in [0,0.5], subdivs in 0..4)");
		}
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_op_sculpt_grab(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	Vec3d at = { 0, 0, 0 };
	Vec3d delta = { 0, 0, 0 };
	bool has_at = false;
	bool has_delta = false;
	double radius = 0.08;
	bool mirror_x = false;
	int subdivs = 0;
	FaceSelector faces_sel = { .kind = ALL };
	sz pos = 0;

	foreach (arg : args)
	{
		if ((arg.name.len == 0 && pos == 5) || arg.name == "faces" || arg.name == "sel")
		{
			faces_sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			if (arg.name.len == 0) pos++;
			continue;
		}
		if (arg.name == "region" || arg.name == "tag")
		{
			faces_sel = self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "sculpt_grab")!;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: at = self.expect_vec3(&v, arg.line, arg.col, "sculpt_grab at")!; has_at = true;
				case 1: delta = self.expect_vec3(&v, arg.line, arg.col, "sculpt_grab delta")!; has_delta = true;
				case 2: radius = self.expect_num(&v, arg.line, arg.col, "sculpt_grab radius")!;
				case 3: mirror_x = self.expect_bool(&v, arg.line, arg.col, "sculpt_grab mirror_x")!;
				case 4: subdivs = self.expect_int(&v, arg.line, arg.col, "sculpt_grab subdivs")!;
				default:
					self.set_error(arg.line, arg.col, "sculpt_grab() accepts at most 6 positional arguments (at, delta, radius=0.08, mirror_x=false, subdivs=0, faces=all)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "at": case "pos":
					at = self.expect_vec3(&v, arg.line, arg.col, "sculpt_grab at")!;
					has_at = true;
				case "delta": case "offset": case "move":
					delta = self.expect_vec3(&v, arg.line, arg.col, "sculpt_grab delta")!;
					has_delta = true;
				case "radius": case "r":
					radius = self.expect_num(&v, arg.line, arg.col, "sculpt_grab radius")!;
				case "mirror_x": case "mirror":
					mirror_x = self.expect_bool(&v, arg.line, arg.col, "sculpt_grab mirror_x")!;
				case "subdivs": case "subdivisions":
					subdivs = self.expect_int(&v, arg.line, arg.col, "sculpt_grab subdivs")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sculpt_grab'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_at || !has_delta)
	{
		self.set_error(e.line, e.col, "sculpt_grab() requires 'at' and 'delta' 3-tuples");
		return EVAL_ERROR~;
	}

	PolyMesh? out = mesh::op_sculpt_grab(target.mesh, at, delta, radius, mirror_x, subdivs, faces_sel, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "sculpt_grab() requires finite 'at'/'delta', radius > 0, and subdivs in 0..3");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_op_sculpt_inflate(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	Vec3d at = { 0, 0, 0 };
	bool has_at = false;
	double amount = 0.01;
	double radius = 0.06;
	bool mirror_x = false;
	int subdivs = 0;
	FaceSelector faces_sel = { .kind = ALL };
	sz pos = 0;

	foreach (arg : args)
	{
		if ((arg.name.len == 0 && pos == 5) || arg.name == "faces" || arg.name == "sel")
		{
			faces_sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			if (arg.name.len == 0) pos++;
			continue;
		}
		if (arg.name == "region" || arg.name == "tag")
		{
			faces_sel = self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "sculpt_inflate")!;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: at = self.expect_vec3(&v, arg.line, arg.col, "sculpt_inflate at")!; has_at = true;
				case 1: amount = self.expect_num(&v, arg.line, arg.col, "sculpt_inflate amount")!;
				case 2: radius = self.expect_num(&v, arg.line, arg.col, "sculpt_inflate radius")!;
				case 3: mirror_x = self.expect_bool(&v, arg.line, arg.col, "sculpt_inflate mirror_x")!;
				case 4: subdivs = self.expect_int(&v, arg.line, arg.col, "sculpt_inflate subdivs")!;
				default:
					self.set_error(arg.line, arg.col, "sculpt_inflate() accepts at most 6 positional arguments (at, amount=0.01, radius=0.06, mirror_x=false, subdivs=0, faces=all)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "at": case "pos":
					at = self.expect_vec3(&v, arg.line, arg.col, "sculpt_inflate at")!;
					has_at = true;
				case "amount": case "amp":
					amount = self.expect_num(&v, arg.line, arg.col, "sculpt_inflate amount")!;
				case "radius": case "r":
					radius = self.expect_num(&v, arg.line, arg.col, "sculpt_inflate radius")!;
				case "mirror_x": case "mirror":
					mirror_x = self.expect_bool(&v, arg.line, arg.col, "sculpt_inflate mirror_x")!;
				case "subdivs": case "subdivisions":
					subdivs = self.expect_int(&v, arg.line, arg.col, "sculpt_inflate subdivs")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sculpt_inflate'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_at)
	{
		self.set_error(e.line, e.col, "sculpt_inflate() requires brush center 'at' (x, y, z)");
		return EVAL_ERROR~;
	}

	PolyMesh? out = mesh::op_sculpt_inflate(target.mesh, at, amount, radius, mirror_x, subdivs, faces_sel, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "sculpt_inflate() requires finite 'at'/'amount', radius > 0, and subdivs in 0..3");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_op_sculpt_crease(&self, Program* prog, Expr e, Value* target, CallArg[] args) => @pool()
{
	List {Vec3d} path;
	path.tinit();
	bool has_path = false;
	double depth = 0.005;
	double radius = 0.015;
	double pinch = 0.4;
	bool mirror_x = false;
	int subdivs = 0;
	FaceSelector faces_sel = { .kind = ALL };
	sz pos = 0;

	foreach (arg : args)
	{
		if ((arg.name.len == 0 && pos == 6) || arg.name == "faces" || arg.name == "sel")
		{
			faces_sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			if (arg.name.len == 0) pos++;
			continue;
		}
		if (arg.name == "region" || arg.name == "tag")
		{
			faces_sel = self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "sculpt_crease")!;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: self.expect_vec3_list(&v, arg.line, arg.col, "sculpt_crease path", &path)!; has_path = true;
				case 1: depth = self.expect_num(&v, arg.line, arg.col, "sculpt_crease depth")!;
				case 2: radius = self.expect_num(&v, arg.line, arg.col, "sculpt_crease radius")!;
				case 3: pinch = self.expect_num(&v, arg.line, arg.col, "sculpt_crease pinch")!;
				case 4: mirror_x = self.expect_bool(&v, arg.line, arg.col, "sculpt_crease mirror_x")!;
				case 5: subdivs = self.expect_int(&v, arg.line, arg.col, "sculpt_crease subdivs")!;
				default:
					self.set_error(arg.line, arg.col, "sculpt_crease() accepts at most 7 positional arguments (path, depth=0.005, radius=0.015, pinch=0.4, mirror_x=false, subdivs=0, faces=all)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "path": case "pts":
					self.expect_vec3_list(&v, arg.line, arg.col, "sculpt_crease path", &path)!;
					has_path = true;
				case "depth":
					depth = self.expect_num(&v, arg.line, arg.col, "sculpt_crease depth")!;
				case "radius": case "r":
					radius = self.expect_num(&v, arg.line, arg.col, "sculpt_crease radius")!;
				case "pinch":
					pinch = self.expect_num(&v, arg.line, arg.col, "sculpt_crease pinch")!;
				case "mirror_x": case "mirror":
					mirror_x = self.expect_bool(&v, arg.line, arg.col, "sculpt_crease mirror_x")!;
				case "subdivs": case "subdivisions":
					subdivs = self.expect_int(&v, arg.line, arg.col, "sculpt_crease subdivs")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sculpt_crease'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_path)
	{
		self.set_error(e.line, e.col, "sculpt_crease() requires a 3D 'path' polyline (>= 2 points)");
		return EVAL_ERROR~;
	}

	PolyMesh? out = mesh::op_sculpt_crease(target.mesh, path.array_view(), depth, radius, pinch, mirror_x, subdivs, faces_sel, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "sculpt_crease() requires path.len >= 2, finite depth/pinch, radius > 0, and subdivs in 0..3");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_op_sculpt_smooth(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	Vec3d at = { 0, 0, 0 };
	double radius = 0.0;
	double strength = 0.5;
	int iters = 3;
	bool mirror_x = false;
	FaceSelector faces_sel = { .kind = ALL };
	sz pos = 0;

	foreach (arg : args)
	{
		if ((arg.name.len == 0 && pos == 5) || arg.name == "faces" || arg.name == "sel")
		{
			faces_sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			if (arg.name.len == 0) pos++;
			continue;
		}
		if (arg.name == "region" || arg.name == "tag")
		{
			faces_sel = self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "sculpt_smooth")!;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: at = self.expect_vec3(&v, arg.line, arg.col, "sculpt_smooth at")!;
				case 1: radius = self.expect_num(&v, arg.line, arg.col, "sculpt_smooth radius")!;
				case 2: strength = self.expect_num(&v, arg.line, arg.col, "sculpt_smooth strength")!;
				case 3: iters = self.expect_int(&v, arg.line, arg.col, "sculpt_smooth iters")!;
				case 4: mirror_x = self.expect_bool(&v, arg.line, arg.col, "sculpt_smooth mirror_x")!;
				default:
					self.set_error(arg.line, arg.col, "sculpt_smooth() accepts at most 6 positional arguments (at=(0,0,0), radius=0.0, strength=0.5, iters=3, mirror_x=false, faces=all)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "at": case "pos":
					at = self.expect_vec3(&v, arg.line, arg.col, "sculpt_smooth at")!;
				case "radius": case "r":
					radius = self.expect_num(&v, arg.line, arg.col, "sculpt_smooth radius")!;
				case "strength":
					strength = self.expect_num(&v, arg.line, arg.col, "sculpt_smooth strength")!;
				case "iters": case "iterations":
					iters = self.expect_int(&v, arg.line, arg.col, "sculpt_smooth iters")!;
				case "mirror_x": case "mirror":
					mirror_x = self.expect_bool(&v, arg.line, arg.col, "sculpt_smooth mirror_x")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sculpt_smooth'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	PolyMesh? out = mesh::op_sculpt_smooth(target.mesh, at, radius, strength, iters, mirror_x, faces_sel, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "sculpt_smooth() requires finite at/radius, strength in [0, 1], and iters in 0..64");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_op_sculpt_brush(&self, Program* prog, Expr e, Value* target, CallArg[] args) => @pool()
{
	mesh::SculptBrushParams params = mesh::default_sculpt_brush_params();
	bool has_kind = false;
	bool has_at = false;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name.len == 0 && pos == 8)
		{
			params.faces = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			pos++;
			continue;
		}
		if (arg.name == "faces" || arg.name == "sel")
		{
			params.faces = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		if (arg.name == "region" || arg.name == "tag")
		{
			params.faces = self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "sculpt_brush")!;
			continue;
		}
		if ((arg.name.len == 0 && pos == 0) || arg.name == "kind" || arg.name == "brush" || arg.name == "mode")
		{
			params.kind = self.parse_sculpt_brush_kind_arg(prog, arg.value, arg.line, arg.col)!;
			has_kind = true;
			if (arg.name.len == 0) pos++;
			continue;
		}
		if ((arg.name.len == 0 && pos == 5) || arg.name == "falloff")
		{
			params.falloff = self.parse_sculpt_falloff_arg(prog, arg.value, arg.line, arg.col)!;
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
					params.at = self.expect_vec3(&v, arg.line, arg.col, "sculpt_brush at")!;
					has_at = true;
				case 2:
					params.amount = self.expect_num(&v, arg.line, arg.col, "sculpt_brush amount")!;
				case 3:
					params.radius = self.expect_num(&v, arg.line, arg.col, "sculpt_brush radius")!;
				case 4:
					params.dir = self.expect_vec3(&v, arg.line, arg.col, "sculpt_brush dir")!;
				case 6:
					params.mirror_x = self.expect_bool(&v, arg.line, arg.col, "sculpt_brush mirror_x")!;
				case 7:
					params.subdivs = self.expect_int(&v, arg.line, arg.col, "sculpt_brush subdivs")!;
				default:
					self.set_error(arg.line, arg.col, "sculpt_brush() accepts at most 9 positional arguments (kind, at, amount=0.01, radius=0.1, dir=(0,0,0), falloff=\"smooth\", mirror_x=false, subdivs=0, faces=all)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "at": case "pos":
					params.at = self.expect_vec3(&v, arg.line, arg.col, "sculpt_brush at")!;
					has_at = true;
				case "amount": case "amp": case "strength":
					params.amount = self.expect_num(&v, arg.line, arg.col, "sculpt_brush amount")!;
				case "radius": case "r":
					params.radius = self.expect_num(&v, arg.line, arg.col, "sculpt_brush radius")!;
				case "dir": case "direction": case "axis":
					params.dir = self.expect_vec3(&v, arg.line, arg.col, "sculpt_brush dir")!;
				case "mirror_x": case "mirror":
					params.mirror_x = self.expect_bool(&v, arg.line, arg.col, "sculpt_brush mirror_x")!;
				case "subdivs": case "subdivisions":
					params.subdivs = self.expect_int(&v, arg.line, arg.col, "sculpt_brush subdivs")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sculpt_brush'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_kind)
	{
		self.set_error(e.line, e.col, "sculpt_brush() requires kind (clay, flatten, pinch, draw, scrape, crease)");
		return EVAL_ERROR~;
	}
	if (!has_at)
	{
		self.set_error(e.line, e.col, "sculpt_brush() requires brush center 'at' (x, y, z)");
		return EVAL_ERROR~;
	}

	PolyMesh? out = mesh::op_sculpt_brush(target.mesh, params, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "sculpt_brush() requires amount > 0, radius > 0, finite at/dir, and subdivs in 0..3");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}


fn Value? EvalCtx.eval_op_voxel_remesh(&self, Program* prog, Expr e, Value* target, CallArg[] args) => @pool()
{
	mesh::VoxelRemeshOptions opts = mesh::default_voxel_remesh_options();
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: opts.voxel_size = self.expect_num(&v, arg.line, arg.col, "voxel_remesh voxel_size")!;
				case 1: opts.resolution = self.expect_int(&v, arg.line, arg.col, "voxel_remesh resolution")!;
				case 2: opts.smooth_iters = self.expect_int(&v, arg.line, arg.col, "voxel_remesh smooth_iters")!;
				case 3: opts.project_iters = self.expect_int(&v, arg.line, arg.col, "voxel_remesh project_iters")!;
				case 4: opts.mirror_x = self.expect_bool(&v, arg.line, arg.col, "voxel_remesh mirror_x")!;
				case 5: opts.iso_offset = self.expect_num(&v, arg.line, arg.col, "voxel_remesh iso_offset")!;
				case 6: opts.smooth_angle_deg = (float)self.expect_num(&v, arg.line, arg.col, "voxel_remesh smooth_angle")!;
				case 7: opts.material = self.resolve_material_slot_arg(&v, arg.line, arg.col, "voxel_remesh")!;
				default:
					self.set_error(arg.line, arg.col, "voxel_remesh() accepts at most 8 positional arguments (voxel_size=0, resolution=48, smooth_iters=2, project_iters=2, mirror_x=false, iso_offset=0, smooth_angle=60, material=0)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "voxel_size": case "voxel":
					opts.voxel_size = self.expect_num(&v, arg.line, arg.col, "voxel_remesh voxel_size")!;
				case "resolution": case "res":
					opts.resolution = self.expect_int(&v, arg.line, arg.col, "voxel_remesh resolution")!;
				case "smooth_iters": case "smooth":
					opts.smooth_iters = self.expect_int(&v, arg.line, arg.col, "voxel_remesh smooth_iters")!;
				case "project_iters": case "project":
					opts.project_iters = self.expect_int(&v, arg.line, arg.col, "voxel_remesh project_iters")!;
				case "mirror_x": case "mirror":
					opts.mirror_x = self.expect_bool(&v, arg.line, arg.col, "voxel_remesh mirror_x")!;
				case "iso_offset": case "iso":
					opts.iso_offset = self.expect_num(&v, arg.line, arg.col, "voxel_remesh iso_offset")!;
				case "smooth_angle": case "smooth_angle_deg": case "angle":
					opts.smooth_angle_deg = (float)self.expect_num(&v, arg.line, arg.col, "voxel_remesh smooth_angle")!;
				case "material": case "mat":
					opts.material = self.resolve_material_slot_arg(&v, arg.line, arg.col, "voxel_remesh")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'voxel_remesh'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	PolyMesh? out = mesh::op_voxel_remesh(target.mesh, opts, self.ev.allocator);
	if (catch err = out)
	{
		switch (err)
		{
			case mesh::REMESH_EMPTY_SURFACE:
				self.set_error(e.line, e.col, "voxel_remesh() produced an empty surface (input must enclose non-empty volume)");
			case mesh::REMESH_LIMIT_EXCEEDED:
				self.set_error(e.line, e.col, "voxel_remesh() exceeded voxel or triangle safety limits");
			default:
				self.set_errorf(
					e.line, e.col,
					"voxel_remesh() requires resolution in %d..%d, smooth_iters in 0..%d, project_iters in 0..%d, and smooth_angle in 0..180",
					mesh::MIN_REMESH_RESOLUTION, mesh::MAX_REMESH_RESOLUTION,
					mesh::MAX_REMESH_SMOOTH_ITERS, mesh::MAX_REMESH_PROJECT_ITERS);
		}
		return EVAL_ERROR~;
	}
	Value res = val_mesh_from(out, target, self.ev.allocator);
	res.smooth_set = true;
	return res;
}

fn Value? EvalCtx.eval_op_sculpt_stroke(&self, Program* prog, Expr e, Value* target, CallArg[] args) => @pool()
{
	mesh::SculptStrokeParams params = mesh::default_sculpt_stroke_params();
	bool has_kind = false;
	bool has_pts = false;
	List {Vec3d} pts;
	pts.tinit();
	sz pos = 0;

	foreach (arg : args)
	{
		if ((arg.name.len == 0 && pos == 0) || arg.name == "kind" || arg.name == "brush" || arg.name == "mode")
		{
			params.kind = self.parse_sculpt_brush_kind_arg(prog, arg.value, arg.line, arg.col, "sculpt_stroke")!;
			has_kind = true;
			if (arg.name.len == 0) pos++;
			continue;
		}
		if ((arg.name.len == 0 && pos == 6) || arg.name == "falloff")
		{
			params.falloff = self.parse_sculpt_falloff_arg(prog, arg.value, arg.line, arg.col, "sculpt_stroke")!;
			if (arg.name.len == 0) pos++;
			continue;
		}
		if ((arg.name.len == 0 && pos == 10) || arg.name == "faces" || arg.name == "sel")
		{
			params.faces = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			if (arg.name.len == 0) pos++;
			continue;
		}
		if (arg.name == "region" || arg.name == "tag")
		{
			params.faces = self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "sculpt_stroke")!;
			continue;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 1:
					self.expect_vec3_list(&v, arg.line, arg.col, "sculpt_stroke points", &pts)!;
					has_pts = true;
				case 2: params.amount = self.expect_num(&v, arg.line, arg.col, "sculpt_stroke amount")!;
				case 3: params.radius = self.expect_num(&v, arg.line, arg.col, "sculpt_stroke radius")!;
				case 4: params.taper = self.expect_num(&v, arg.line, arg.col, "sculpt_stroke taper")!;
				case 5: params.spacing = self.expect_num(&v, arg.line, arg.col, "sculpt_stroke spacing")!;
				case 7: params.mirror_x = self.expect_bool(&v, arg.line, arg.col, "sculpt_stroke mirror_x")!;
				case 8: params.smooth_curve = self.expect_bool(&v, arg.line, arg.col, "sculpt_stroke smooth_curve")!;
				case 9: params.smooth_post = self.expect_int(&v, arg.line, arg.col, "sculpt_stroke smooth_post")!;
				default:
					self.set_error(arg.line, arg.col, "sculpt_stroke() accepts at most 11 positional arguments (kind, points, amount=0.01, radius=0.05, taper=0.20, spacing=0, falloff=\"smooth\", mirror_x=false, smooth_curve=true, smooth_post=0, faces=all)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "points": case "pts": case "path": case "curve":
					self.expect_vec3_list(&v, arg.line, arg.col, "sculpt_stroke points", &pts)!;
					has_pts = true;
				case "amount": case "amp": case "strength": case "depth":
					params.amount = self.expect_num(&v, arg.line, arg.col, "sculpt_stroke amount")!;
				case "radius": case "r":
					params.radius = self.expect_num(&v, arg.line, arg.col, "sculpt_stroke radius")!;
				case "taper":
					params.taper = self.expect_num(&v, arg.line, arg.col, "sculpt_stroke taper")!;
				case "spacing":
					params.spacing = self.expect_num(&v, arg.line, arg.col, "sculpt_stroke spacing")!;
				case "mirror_x": case "mirror":
					params.mirror_x = self.expect_bool(&v, arg.line, arg.col, "sculpt_stroke mirror_x")!;
				case "smooth_curve":
					params.smooth_curve = self.expect_bool(&v, arg.line, arg.col, "sculpt_stroke smooth_curve")!;
				case "smooth_post":
					params.smooth_post = self.expect_int(&v, arg.line, arg.col, "sculpt_stroke smooth_post")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sculpt_stroke'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_kind)
	{
		self.set_error(e.line, e.col, "sculpt_stroke() requires kind (clay, flatten, pinch, draw, scrape, crease)");
		return EVAL_ERROR~;
	}
	if (!has_pts)
	{
		self.set_error(e.line, e.col, "sculpt_stroke() requires a 'points' list of >= 2 3D points");
		return EVAL_ERROR~;
	}

	if (catch mesh::op_sculpt_stroke(target.mesh, pts.array_view(), params))
	{
		self.set_errorf(
			e.line, e.col,
			"sculpt_stroke() requires >= 2 finite points, radius > 0, taper in [0, 0.5], spacing >= 0, smooth_post in 0..%d, and non-negative amount for flatten/pinch/scrape",
			mesh::MAX_SCULPT_STROKE_SMOOTH_POST);
		return EVAL_ERROR~;
	}
	Value out = *target;
	*target = {};
	return out;
}

fn Value? EvalCtx.eval_op_mesh_filter(&self, Program* prog, Expr e, Value* target, CallArg[] args) => @pool()
{
	mesh::MeshFilterParams params = mesh::default_mesh_filter_params();
	sz pos = 0;

	foreach (arg : args)
	{
		if ((arg.name.len == 0 && pos == 0) || arg.name == "kind" || arg.name == "filter" || arg.name == "mode")
		{
			params.kind = self.parse_mesh_filter_kind_arg(prog, arg.value, arg.line, arg.col)!;
			if (arg.name.len == 0) pos++;
			continue;
		}
		if ((arg.name.len == 0 && pos == 3) || arg.name == "faces" || arg.name == "sel")
		{
			params.faces = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			if (arg.name.len == 0) pos++;
			continue;
		}
		if (arg.name == "region" || arg.name == "tag")
		{
			params.faces = self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "mesh_filter")!;
			continue;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 1: params.strength = self.expect_num(&v, arg.line, arg.col, "mesh_filter strength")!;
				case 2: params.iters = self.expect_int(&v, arg.line, arg.col, "mesh_filter iters")!;
				case 4: params.feather = self.expect_num(&v, arg.line, arg.col, "mesh_filter feather")!;
				case 5: params.mirror_x = self.expect_bool(&v, arg.line, arg.col, "mesh_filter mirror_x")!;
				default:
					self.set_error(arg.line, arg.col, "mesh_filter() accepts at most 6 positional arguments (kind=\"smooth\", strength=0.35, iters=3, faces=all, feather=0.02, mirror_x=false)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "strength": case "amount": case "amp": case "factor":
					params.strength = self.expect_num(&v, arg.line, arg.col, "mesh_filter strength")!;
				case "iters": case "iterations":
					params.iters = self.expect_int(&v, arg.line, arg.col, "mesh_filter iters")!;
				case "feather":
					params.feather = self.expect_num(&v, arg.line, arg.col, "mesh_filter feather")!;
				case "mirror_x": case "mirror":
					params.mirror_x = self.expect_bool(&v, arg.line, arg.col, "mesh_filter mirror_x")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'mesh_filter'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (catch mesh::op_mesh_filter(target.mesh, params))
	{
		self.set_errorf(
			e.line, e.col,
			"mesh_filter() requires strength in [0, 1] (or finite meters for inflate), iters in 1..%d, and feather >= 0",
			mesh::MAX_SCULPT_SMOOTH_ITERS);
		return EVAL_ERROR~;
	}
	Value out = *target;
	*target = {};
	return out;
}

fn Value? EvalCtx.eval_op_transfer_tags(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	Value src_val;
	defer src_val.free();
	bool has_src = false;
	sz src_line = e.line;
	sz src_col = e.col;
	double max_dist = 0.0;
	bool normalize_bounds = true;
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
					if (has_src)
					{
						self.set_error(arg.line, arg.col, "transfer_tags() received duplicate source argument");
						return EVAL_ERROR~;
					}
					src_val = v;
					v = {};
					has_src = true;
					src_line = arg.line;
					src_col = arg.col;
				case 1: max_dist = self.expect_num(&v, arg.line, arg.col, "transfer_tags max_dist")!;
				case 2: normalize_bounds = self.expect_bool(&v, arg.line, arg.col, "transfer_tags normalize_bounds")!;
				default:
					self.set_error(arg.line, arg.col, "transfer_tags() accepts at most 3 positional arguments (source, max_dist=0.0, normalize_bounds=true)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "source": case "src": case "from": case "ref":
					if (has_src)
					{
						self.set_error(arg.line, arg.col, "transfer_tags() received duplicate source argument");
						return EVAL_ERROR~;
					}
					src_val = v;
					v = {};
					has_src = true;
					src_line = arg.line;
					src_col = arg.col;
				case "max_dist": case "dist": case "distance":
					max_dist = self.expect_num(&v, arg.line, arg.col, "transfer_tags max_dist")!;
				case "normalize_bounds": case "normalize":
					normalize_bounds = self.expect_bool(&v, arg.line, arg.col, "transfer_tags normalize_bounds")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'transfer_tags'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_src)
	{
		self.set_error(e.line, e.col, "transfer_tags() requires a tagged source mesh or scene part name");
		return EVAL_ERROR~;
	}
	PolyMesh* src_mesh = self.resolve_mesh_or_part_name(&src_val, src_line, src_col, "transfer_tags")!;
	if (catch mesh::op_transfer_tags(target.mesh, src_mesh, max_dist, normalize_bounds))
	{
		self.set_error(e.line, e.col, "transfer_tags() requires finite max_dist >= 0");
		return EVAL_ERROR~;
	}
	Value out = *target;
	*target = {};
	return out;
}

fn void? EvalCtx.parse_bake_maps_value(
	&self,
	Value* v,
	sz line,
	sz col,
	String op_name,
	bool* bake_normal,
	bool* bake_ao,
	bool* bake_curvature,
	bool* bake_height) => @pool()
{
	*bake_normal = false;
	*bake_ao = false;
	*bake_curvature = false;
	*bake_height = false;

	List {String} tokens;
	tokens.tinit(4);
	if (v.kind == STRING)
	{
		sz start = 0;
		for (sz i = 0; i <= v.str.len; i++)
		{
			bool sep = (i == v.str.len) || v.str[i] == ',' || v.str[i] == '|' || v.str[i] == ';' || v.str[i] == ' ' || v.str[i] == '\t';
			if (!sep) continue;
			if (i > start) tokens.push(v.str[start:i - start]);
			start = i + 1;
		}
	}
	else if ((v.kind == LIST || v.kind == TUPLE) && v.elems != null)
	{
		foreach (&el : *v.elems)
		{
			if (el.kind != STRING)
			{
				self.set_errorf(line, col, "%s() maps list entries must be strings", op_name);
				return EVAL_ERROR~;
			}
			String t = el.str.trim();
			if (t.len > 0) tokens.push(t);
		}
	}
	else
	{
		self.set_errorf(line, col, "%s() maps must be a comma-separated string or list of map names", op_name);
		return EVAL_ERROR~;
	}

	foreach (tok : tokens)
	{
		switch (tok.to_lower_tcopy())
		{
			case "normal": case "normals":
				*bake_normal = true;
			case "ao": case "ambient_occlusion":
				*bake_ao = true;
			case "curvature": case "curv": case "cavity":
				*bake_curvature = true;
			case "height": case "disp": case "displacement":
				*bake_height = true;
			case "all":
				*bake_normal = true;
				*bake_ao = true;
				*bake_curvature = true;
				*bake_height = true;
			default:
				self.set_errorf(line, col, "%s() unknown bake map '%s' (expected normal, ao, curvature, height)", op_name, tok);
				return EVAL_ERROR~;
		}
	}
	if (!*bake_normal && !*bake_ao && !*bake_curvature && !*bake_height)
	{
		self.set_errorf(line, col, "%s() maps must enable at least one map (normal, ao, curvature, height)", op_name);
		return EVAL_ERROR~;
	}
}

fn Value? EvalCtx.eval_mesh_or_part_arg(&self, Program* prog, ExprId eid)
{
	Expr arg = *prog.expr(eid);
	if (arg.kind == IDENT && !self.has_bound_ident(arg.name) && self.ev.scene.part_map.has_key(arg.name))
	{
		return val_str(arg.name, self.ev.allocator);
	}
	return self.eval_expr(prog, eid);
}

fn bool has_bake_target_kwarg(CallArg[] args) @local
{
	foreach (arg : args)
	{
		if (arg.name == "part" || arg.name == "target" || arg.name == "low") return true;
	}
	return false;
}

fn float? EvalCtx.expect_nonneg_float_arg(&self, Program* prog, CallArg arg, String op_name, String field_name) => @pool()
{
	Value v = self.eval_expr(prog, arg.value)!;
	defer v.free();
	double num = self.expect_num(&v, arg.line, arg.col, string::tformat("%s %s", op_name, field_name))!;
	if (num < 0.0)
	{
		self.set_errorf(arg.line, arg.col, "%s() %s must be >= 0", op_name, field_name);
		return EVAL_ERROR~;
	}
	float f = (float)num;
	if (!math::is_finite(f))
	{
		self.set_errorf(arg.line, arg.col, "%s() %s must be a finite 32-bit float", op_name, field_name);
		return EVAL_ERROR~;
	}
	return f;
}

fn Value? EvalCtx.eval_bake_from(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	String op_name = e.call.callee;
	Value target_val;
	defer target_val.free();
	bool has_target = false;
	sz tgt_line = e.line;
	sz tgt_col = e.col;

	if (piped != null)
	{
		if (piped.kind != MESH)
		{
			self.set_errorf(e.line, e.col, "'%s' piped target must be a mesh", op_name);
			return EVAL_ERROR~;
		}
		target_val = *piped;
		*piped = {};
		has_target = true;
	}

	Value high_val;
	defer high_val.free();
	bool has_high = false;
	sz high_line = e.line;
	sz high_col = e.col;
	float distance = 0.0f;
	float cage_offset = 0.0f;
	bool match_tags = true;
	bool bake_normal = true;
	bool bake_ao = true;
	bool bake_curvature = true;
	bool bake_height = false;
	int pos_shift = (piped != null || has_bake_target_kwarg(args)) ? 0 : -1;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			if (pos_shift < 0 && pos == 0)
			{
				target_val = self.eval_mesh_or_part_arg(prog, arg.value)!;
				has_target = true;
				tgt_line = arg.line;
				tgt_col = arg.col;
			}
			else
			{
				int slot = (int)pos + pos_shift;
				switch (slot)
				{
					case 0:
						if (has_high)
						{
							self.set_errorf(arg.line, arg.col, "%s() received duplicate high-poly source argument", op_name);
							return EVAL_ERROR~;
						}
						high_val = self.eval_mesh_or_part_arg(prog, arg.value)!;
						has_high = true;
						high_line = arg.line;
						high_col = arg.col;
					case 1:
						distance = self.expect_nonneg_float_arg(prog, arg, op_name, "distance")!;
					case 2:
						cage_offset = self.expect_nonneg_float_arg(prog, arg, op_name, "cage_offset")!;
					case 3:
						Value v = self.eval_expr(prog, arg.value)!;
						defer v.free();
						match_tags = self.expect_bool(&v, arg.line, arg.col, string::tformat("%s match_tags", op_name))!;
					case 4:
						Value v = self.eval_expr(prog, arg.value)!;
						defer v.free();
						self.parse_bake_maps_value(&v, arg.line, arg.col, op_name, &bake_normal, &bake_ao, &bake_curvature, &bake_height)!;
					default:
						self.set_errorf(arg.line, arg.col, "%s() accepts (high, distance=0, cage_offset=0, match_tags=true, maps=\"normal,ao,curvature\")", op_name);
						return EVAL_ERROR~;
				}
			}
			pos++;
			continue;
		}

		switch (arg.name)
		{
			case "part": case "target": case "low":
				if (has_target)
				{
					self.set_errorf(arg.line, arg.col, "%s() received duplicate target argument", op_name);
					return EVAL_ERROR~;
				}
				target_val = self.eval_mesh_or_part_arg(prog, arg.value)!;
				has_target = true;
				tgt_line = arg.line;
				tgt_col = arg.col;
			case "high": case "source": case "src": case "from":
				if (has_high)
				{
					self.set_errorf(arg.line, arg.col, "%s() received duplicate high-poly source argument", op_name);
					return EVAL_ERROR~;
				}
				high_val = self.eval_mesh_or_part_arg(prog, arg.value)!;
				has_high = true;
				high_line = arg.line;
				high_col = arg.col;
			case "distance": case "dist":
				distance = self.expect_nonneg_float_arg(prog, arg, op_name, "distance")!;
			case "cage_offset": case "cage":
				cage_offset = self.expect_nonneg_float_arg(prog, arg, op_name, "cage_offset")!;
			case "match_tags":
				Value v = self.eval_expr(prog, arg.value)!;
				defer v.free();
				match_tags = self.expect_bool(&v, arg.line, arg.col, string::tformat("%s match_tags", op_name))!;
			case "maps":
				Value v = self.eval_expr(prog, arg.value)!;
				defer v.free();
				self.parse_bake_maps_value(&v, arg.line, arg.col, op_name, &bake_normal, &bake_ao, &bake_curvature, &bake_height)!;
			case "normal":
				Value v = self.eval_expr(prog, arg.value)!;
				defer v.free();
				bake_normal = self.expect_bool(&v, arg.line, arg.col, string::tformat("%s normal", op_name))!;
			case "ao":
				Value v = self.eval_expr(prog, arg.value)!;
				defer v.free();
				bake_ao = self.expect_bool(&v, arg.line, arg.col, string::tformat("%s ao", op_name))!;
			case "curvature": case "curv":
				Value v = self.eval_expr(prog, arg.value)!;
				defer v.free();
				bake_curvature = self.expect_bool(&v, arg.line, arg.col, string::tformat("%s curvature", op_name))!;
			case "height":
				Value v = self.eval_expr(prog, arg.value)!;
				defer v.free();
				bake_height = self.expect_bool(&v, arg.line, arg.col, string::tformat("%s height", op_name))!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, op_name);
				return EVAL_ERROR~;
		}
	}

	if (!has_target)
	{
		self.set_errorf(e.line, e.col, "%s() requires a target mesh or scene part name", op_name);
		return EVAL_ERROR~;
	}
	if (!has_high)
	{
		self.set_errorf(e.line, e.col, "%s() requires a high-poly source mesh or scene part name", op_name);
		return EVAL_ERROR~;
	}
	if (!bake_normal && !bake_ao && !bake_curvature && !bake_height)
	{
		self.set_errorf(e.line, e.col, "%s() requires at least one enabled map (normal, ao, curvature, height)", op_name);
		return EVAL_ERROR~;
	}

	PolyMesh* high_mesh = self.resolve_mesh_or_part_name(&high_val, high_line, high_col, op_name)!;
	if (high_mesh.faces.len() == 0 || high_mesh.verts.len() == 0)
	{
		self.set_errorf(high_line, high_col, "%s() high-poly source mesh is empty", op_name);
		return EVAL_ERROR~;
	}

	PolyMesh high_clone = high_mesh.clone(self.ev.allocator);
	defer catch high_clone.free();
	if (target_val.kind == STRING)
	{
		if (target_val.str.len == 0)
		{
			self.set_errorf(tgt_line, tgt_col, "%s() part name cannot be empty", op_name);
			return EVAL_ERROR~;
		}
		if (catch err = self.ev.scene.set_part_bake_source(
			target_val.str,
			high_clone,
			distance,
			cage_offset,
			match_tags,
			bake_normal,
			bake_ao,
			bake_curvature,
			bake_height))
		{
			if (err == mesh::PART_NOT_FOUND)
			{
				self.set_errorf(tgt_line, tgt_col, "%s(): part '%s' not found in scene", op_name, target_val.str);
			}
			else
			{
				self.set_errorf(e.line, e.col, "%s() received invalid bake transfer parameters", op_name);
			}
			return EVAL_ERROR~;
		}
		return val_none();
	}

	if (target_val.kind != MESH)
	{
		self.set_errorf(tgt_line, tgt_col, "%s() target must be a mesh or scene part name", op_name);
		return EVAL_ERROR~;
	}

	if (target_val.bake_src != null)
	{
		target_val.bake_src.high.free();
		alloc::free(target_val.allocator, target_val.bake_src);
	}
	BakeSourceAttachment* bs = alloc::new(self.ev.allocator, BakeSourceAttachment);
	*bs = {
		.high = high_clone,
		.distance = distance,
		.cage_offset = cage_offset,
		.match_tags = match_tags,
		.bake_normal = bake_normal,
		.bake_ao = bake_ao,
		.bake_curvature = bake_curvature,
		.bake_height = bake_height,
	};
	target_val.bake_src = bs;
	Value out = target_val;
	target_val = {};
	return out;
}

fn FaceSelector? EvalCtx.resolve_flex_face_selector_value(
	&self,
	Value* v,
	sz line,
	sz col,
	PolyMesh* mesh_ctx,
	String ctx_name)
{
	if (v.kind == FACE_SELECTOR) return *v.face_sel;
	if (v.kind == STRING)
	{
		if (mesh_ctx != null && v.str.len > 0 && mesh_ctx.has_region_tag(v.str))
		{
			if (try fs = mesh::make_tag_selector(v.str)) return fs;
		}
		if (try fs = mesh::parse_face_selector(v.str)) return fs;
		if (try fs = mesh::make_tag_selector(v.str)) return fs;
		self.set_errorf(line, col, "%s() selector/tag pattern must be a non-empty string (max %d bytes)", ctx_name, mesh::MAX_TAG_PATTERN_LEN);
		return EVAL_ERROR~;
	}
	if (v.kind == LIST || v.kind == TUPLE)
	{
		return self.build_tag_selector_from_val(v, line, col, ctx_name);
	}
	self.set_errorf(line, col, "%s() expects a face selector, tag string, or list of tag strings", ctx_name);
	return EVAL_ERROR~;
}

fn FaceSelector? EvalCtx.parse_flex_face_selector_arg(
	&self,
	Program* prog,
	ExprId eid,
	sz line,
	sz col,
	PolyMesh* mesh_ctx,
	String ctx_name)
{
	Expr arg = *prog.expr(eid);
	if (arg.kind == IDENT && !self.has_bound_ident(arg.name))
	{
		if (try fs = mesh::parse_face_selector(arg.name)) return fs;
	}
	Value v = self.eval_expr(prog, eid)!;
	defer v.free();
	return self.resolve_flex_face_selector_value(&v, line, col, mesh_ctx, ctx_name);
}

fn double[5]? EvalCtx.parse_profile_knot(&self, Value* el, sz line, sz col, String fn_name)
{
	if ((el.kind != TUPLE && el.kind != LIST) || el.elems == null)
	{
		self.set_errorf(line, col, "%s() curve knots must be tuples of 2 to 5 numbers", fn_name);
		return EVAL_ERROR~;
	}
	sz n = el.elems.len();
	if (n < 2 || n > 5)
	{
		self.set_errorf(line, col, "%s() curve knot must have 2 to 5 elements", fn_name);
		return EVAL_ERROR~;
	}

	double t = self.expect_num(el.elems.get_ref(0), line, col, fn_name)!;
	double a1 = 1.0;
	double a2 = 1.0;
	double b1 = 0.0;
	double b2 = 0.0;

	if (n == 2)
	{
		Value* second = el.elems.get_ref(1);
		if (second.kind == NUMBER)
		{
			double s = self.expect_num(second, line, col, fn_name)!;
			a1 = s;
			a2 = s;
		}
		else if ((second.kind == TUPLE || second.kind == LIST) && second.elems != null && (second.elems.len() == 2 || second.elems.len() == 3))
		{
			a1 = self.expect_num(second.elems.get_ref(0), line, col, fn_name)!;
			a2 = self.expect_num(second.elems.get_ref(1), line, col, fn_name)!;
			if (second.elems.len() == 3)
			{
				b2 = self.expect_num(second.elems.get_ref(2), line, col, fn_name)!;
			}
		}
		else
		{
			self.set_errorf(line, col, "%s() 2-element knot must be (t, w) or (t, (w1, w2[, shift2]))", fn_name);
			return EVAL_ERROR~;
		}
	}
	else
	{
		a1 = self.expect_num(el.elems.get_ref(1), line, col, fn_name)!;
		a2 = self.expect_num(el.elems.get_ref(2), line, col, fn_name)!;
		if (n == 4)
		{
			b2 = self.expect_num(el.elems.get_ref(3), line, col, fn_name)!;
		}
		else if (n == 5)
		{
			b1 = self.expect_num(el.elems.get_ref(3), line, col, fn_name)!;
			b2 = self.expect_num(el.elems.get_ref(4), line, col, fn_name)!;
		}
	}

	return { t, a1, a2, b1, b2 };
}

fn bool? EvalCtx.try_eval_leading_selector(
	&self,
	Program* prog,
	CallArg arg,
	PolyMesh* mesh_ctx,
	String fn_name,
	FaceSelector* sel_out,
	Value* val_out)
{
	Expr ae = *prog.expr(arg.value);
	if (ae.kind == IDENT && !self.has_bound_ident(ae.name))
	{
		if (try fs = mesh::parse_face_selector(ae.name))
		{
			*sel_out = fs;
			return true;
		}
	}
	Value v = self.eval_expr(prog, arg.value)!;
	bool is_tag_list = (v.kind == LIST || v.kind == TUPLE)
		&& v.elems != null && v.elems.len() > 0 && v.elems.get_ref(0).kind == STRING;
	if (v.kind == FACE_SELECTOR || v.kind == STRING || is_tag_list)
	{
		defer v.free();
		*sel_out = self.resolve_flex_face_selector_value(&v, arg.line, arg.col, mesh_ctx, fn_name)!;
		return true;
	}
	*val_out = v;
	return false;
}

fn void? EvalCtx.parse_profile_knots(&self, Value* v, sz line, sz col, String fn_name, List {double[5]}* out)
{
	if (v.kind != LIST && v.kind != TUPLE)
	{
		self.set_errorf(line, col, "%s() curve must be a list of knots", fn_name);
		return EVAL_ERROR~;
	}
	out.clear();
	out.reserve(v.elems.len());
	foreach (&el : *v.elems)
	{
		out.push(self.parse_profile_knot(el, line, col, fn_name)!);
	}
}

fn mesh::SilhouetteMode? EvalCtx.parse_silhouette_mode_arg(&self, Program* prog, ExprId eid, sz line, sz col, String fn_name = "silhouette")
{
	mesh::SilhouetteMode mode = SCALE;
	@pool()
	{
		DString word;
		word.tinit(32);
		self.parse_enum_word_arg(prog, eid, line, col, fn_name, &word)!;
		switch (word.str_view().to_lower_tcopy())
		{
			case "scale":
				mode = SCALE;
			case "target":
			case "meters":
			case "width":
				mode = TARGET;
			default:
				self.set_errorf(line, col, "%s() mode must be 'scale' or 'target' ('meters'/'width')", fn_name);
				return EVAL_ERROR~;
		}
	};
	return mode;
}

fn Value? EvalCtx.eval_op_silhouette(&self, Program* prog, Expr e, Value* target, CallArg[] args) => @pool()
{
	List {double[5]} knots;
	knots.tinit();
	bool has_curve = false;
	bool has_faces = false;
	bool saw_faces_first = false;
	Axis axis = Y;
	mesh::SilhouetteMode mode = SCALE;
	FaceSelector faces = { .kind = ALL };
	double feather = 0.04;
	int subdivs = 0;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "faces" || arg.name == "sel" || arg.name == "region" || arg.name == "tag")
		{
			if (has_faces)
			{
				self.set_error(arg.line, arg.col, "Duplicate 'faces' argument for 'silhouette'");
				return EVAL_ERROR~;
			}
			faces = (arg.name == "region" || arg.name == "tag")
				? self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "silhouette")!
				: self.parse_flex_face_selector_arg(prog, arg.value, arg.line, arg.col, target.mesh, "silhouette")!;
			has_faces = true;
			continue;
		}
		if (arg.name == "axis")
		{
			axis = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}
		if (arg.name == "mode")
		{
			mode = self.parse_silhouette_mode_arg(prog, arg.value, arg.line, arg.col)!;
			continue;
		}

		if (arg.name.len == 0 && pos == 0)
		{
			Value v;
			defer v.free();
			if (self.try_eval_leading_selector(prog, arg, target.mesh, "silhouette", &faces, &v)!)
			{
				has_faces = true;
				saw_faces_first = true;
			}
			else
			{
				self.parse_profile_knots(&v, arg.line, arg.col, "silhouette", &knots)!;
				has_curve = true;
			}
			pos = 1;
			continue;
		}

		sz slot = saw_faces_first ? pos : pos + 1;
		if (arg.name.len == 0 && slot == 2)
		{
			axis = self.parse_axis_arg(prog, arg.value, arg.line, arg.col)!;
			pos++;
			continue;
		}
		if (arg.name.len == 0 && slot == 3)
		{
			mode = self.parse_silhouette_mode_arg(prog, arg.value, arg.line, arg.col)!;
			pos++;
			continue;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (slot)
			{
				case 1:
					if (has_curve)
					{
						self.set_error(arg.line, arg.col, "Duplicate 'curve' argument for 'silhouette'");
						return EVAL_ERROR~;
					}
					self.parse_profile_knots(&v, arg.line, arg.col, "silhouette", &knots)!;
					has_curve = true;
				case 4:
					feather = self.expect_num(&v, arg.line, arg.col, "silhouette feather")!;
				case 5:
					subdivs = self.expect_int(&v, arg.line, arg.col, "silhouette subdivs")!;
				default:
					self.set_error(arg.line, arg.col, "silhouette() accepts ([faces], curve, axis=y, mode=\"scale\", feather=0.04, subdivs=0)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "curve":
					if (has_curve)
					{
						self.set_error(arg.line, arg.col, "Duplicate 'curve' argument for 'silhouette'");
						return EVAL_ERROR~;
					}
					self.parse_profile_knots(&v, arg.line, arg.col, "silhouette", &knots)!;
					has_curve = true;
				case "feather":
					feather = self.expect_num(&v, arg.line, arg.col, "silhouette feather")!;
				case "subdivs": case "subdivisions":
					subdivs = self.expect_int(&v, arg.line, arg.col, "silhouette subdivs")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'silhouette'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_curve)
	{
		self.set_error(e.line, e.col, "silhouette() requires a 'curve' list of >= 2 knots");
		return EVAL_ERROR~;
	}

	mesh::SilhouettePoint[] curve = alloc::new_array(tmem, mesh::SilhouettePoint, knots.len());
	foreach (i, k : knots)
	{
		curve[i] = { .t = k[0], .w1 = k[1], .w2 = k[2], .shift1 = k[3], .shift2 = k[4] };
	}

	PolyMesh? out = mesh::op_silhouette(target.mesh, curve, axis, mode, faces, feather, subdivs, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "silhouette() requires curve.len >= 2 with distinct t in [0, 1], valid positive widths, non-empty face selection, feather in [0, 0.5], and subdivs in 0..3");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_op_limb_profile(&self, Program* prog, Expr e, Value* target, CallArg[] args) => @pool()
{
	List {double[5]} knots;
	knots.tinit();
	bool has_curve = false;
	bool has_faces = false;
	bool saw_faces_first = false;
	FaceSelector faces = { .kind = ALL };
	mesh::SilhouetteMode mode = SCALE;
	bool mirror_x = true;
	double feather = 0.04;
	int subdivs = 0;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "faces" || arg.name == "sel" || arg.name == "region" || arg.name == "tag")
		{
			if (has_faces)
			{
				self.set_error(arg.line, arg.col, "Duplicate 'faces' argument for 'limb_profile'");
				return EVAL_ERROR~;
			}
			faces = (arg.name == "region" || arg.name == "tag")
				? self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "limb_profile")!
				: self.parse_flex_face_selector_arg(prog, arg.value, arg.line, arg.col, target.mesh, "limb_profile")!;
			has_faces = true;
			continue;
		}
		if (arg.name == "mode")
		{
			mode = self.parse_silhouette_mode_arg(prog, arg.value, arg.line, arg.col, "limb_profile")!;
			continue;
		}

		if (arg.name.len == 0 && pos == 0)
		{
			Value v;
			defer v.free();
			if (self.try_eval_leading_selector(prog, arg, target.mesh, "limb_profile", &faces, &v)!)
			{
				has_faces = true;
				saw_faces_first = true;
			}
			else
			{
				self.parse_profile_knots(&v, arg.line, arg.col, "limb_profile", &knots)!;
				has_curve = true;
			}
			pos = 1;
			continue;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			sz slot = saw_faces_first ? pos : pos + 1;
			switch (slot)
			{
				case 1:
					if (has_curve)
					{
						self.set_error(arg.line, arg.col, "Duplicate 'curve' argument for 'limb_profile'");
						return EVAL_ERROR~;
					}
					self.parse_profile_knots(&v, arg.line, arg.col, "limb_profile", &knots)!;
					has_curve = true;
				case 2:
					mirror_x = self.expect_bool(&v, arg.line, arg.col, "limb_profile mirror_x")!;
				case 3:
					feather = self.expect_num(&v, arg.line, arg.col, "limb_profile feather")!;
				case 4:
					subdivs = self.expect_int(&v, arg.line, arg.col, "limb_profile subdivs")!;
				default:
					self.set_error(arg.line, arg.col, "limb_profile() accepts ([faces], curve, mirror_x=true, feather=0.04, subdivs=0, mode=\"scale\")");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "curve": case "profile":
					if (has_curve)
					{
						self.set_error(arg.line, arg.col, "Duplicate 'curve' argument for 'limb_profile'");
						return EVAL_ERROR~;
					}
					self.parse_profile_knots(&v, arg.line, arg.col, "limb_profile", &knots)!;
					has_curve = true;
				case "mirror_x": case "mirror":
					mirror_x = self.expect_bool(&v, arg.line, arg.col, "limb_profile mirror_x")!;
				case "feather":
					feather = self.expect_num(&v, arg.line, arg.col, "limb_profile feather")!;
				case "subdivs": case "subdivisions":
					subdivs = self.expect_int(&v, arg.line, arg.col, "limb_profile subdivs")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'limb_profile'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_curve)
	{
		self.set_error(e.line, e.col, "limb_profile() requires a 'curve' list of >= 2 knots");
		return EVAL_ERROR~;
	}

	mesh::LimbProfilePoint[] curve = alloc::new_array(tmem, mesh::LimbProfilePoint, knots.len());
	foreach (i, k : knots)
	{
		curve[i] = { .t = k[0], .r_up = k[1], .r_fwd = k[2], .bow_up = k[3], .bow_fwd = k[4] };
	}

	PolyMesh? out = mesh::op_limb_profile(target.mesh, curve, faces, mirror_x, feather, subdivs, self.ev.allocator, mode);
	if (catch out)
	{
		self.set_error(e.line, e.col, "limb_profile() requires curve.len >= 2 with distinct t in [0, 1], r_up/r_fwd > 0.02 (or > 0.004 in target mode), non-empty face selection, feather in [0, 0.5], and subdivs in 0..3");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.fail_turnaround_op(
	&self,
	fault err,
	sz img_line,
	sz img_col,
	sz call_line,
	sz call_col,
	String op_name,
	String invalid_args_msg)
{
	if (err == mesh::INVALID_TURNAROUND_IMAGE)
	{
		self.set_errorf(img_line, img_col, "%s(): failed to load/decode turnaround image", op_name);
	}
	else if (err == mesh::TURNAROUND_EMPTY_MASK)
	{
		self.set_errorf(img_line, img_col, "%s(): turnaround image foreground mask is empty", op_name);
	}
	else
	{
		self.set_error(call_line, call_col, invalid_args_msg);
	}
	return EVAL_ERROR~;
}

fn Value? EvalCtx.eval_op_fit_silhouette(&self, Program* prog, Expr e, Value* target, CallArg[] args) => @pool()
{
	Value front_val;
	defer front_val.free();
	Value side_val;
	defer side_val.free();
	bool has_front = false;
	bool has_side = false;
	bool has_faces = false;
	bool saw_faces_first = false;
	sz front_line = e.line;
	sz front_col = e.col;
	sz side_line = e.line;
	sz side_col = e.col;
	FaceSelector faces = { .kind = ALL };
	double feather = 0.04;
	int subdivs = 0;
	bool pin_ends = false;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "faces" || arg.name == "sel" || arg.name == "region" || arg.name == "tag")
		{
			if (has_faces)
			{
				self.set_error(arg.line, arg.col, "Duplicate 'faces' argument for 'fit_silhouette'");
				return EVAL_ERROR~;
			}
			faces = (arg.name == "region" || arg.name == "tag")
				? self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "fit_silhouette")!
				: self.parse_flex_face_selector_arg(prog, arg.value, arg.line, arg.col, target.mesh, "fit_silhouette")!;
			has_faces = true;
			continue;
		}

		if (arg.name.len == 0 && pos == 0)
		{
			Expr ae = *prog.expr(arg.value);
			if (ae.kind == IDENT && !self.has_bound_ident(ae.name))
			{
				if (try fs = mesh::parse_face_selector(ae.name))
				{
					if (has_faces)
					{
						self.set_error(arg.line, arg.col, "Duplicate 'faces' argument for 'fit_silhouette'");
						return EVAL_ERROR~;
					}
					faces = fs;
					has_faces = true;
					saw_faces_first = true;
					pos = 1;
					continue;
				}
			}
			Value v = self.eval_expr(prog, arg.value)!;
			defer v.free();
			bool is_tag_list = (v.kind == LIST || v.kind == TUPLE)
				&& v.elems != null && v.elems.len() > 0 && v.elems.get_ref(0).kind == STRING;
			if (v.kind == FACE_SELECTOR || is_tag_list)
			{
				if (has_faces)
				{
					self.set_error(arg.line, arg.col, "Duplicate 'faces' argument for 'fit_silhouette'");
					return EVAL_ERROR~;
				}
				faces = self.resolve_flex_face_selector_value(&v, arg.line, arg.col, target.mesh, "fit_silhouette")!;
				has_faces = true;
				saw_faces_first = true;
				pos = 1;
				continue;
			}
			if (v.kind == STRING)
			{
				if (has_front)
				{
					self.set_error(arg.line, arg.col, "Duplicate 'front' argument for 'fit_silhouette'");
					return EVAL_ERROR~;
				}
				if (v.str.len == 0)
				{
					self.set_error(arg.line, arg.col, "fit_silhouette() front image path cannot be empty");
					return EVAL_ERROR~;
				}
				front_val = v;
				v = {};
				has_front = true;
				front_line = arg.line;
				front_col = arg.col;
				pos = 1;
				continue;
			}
			self.set_error(arg.line, arg.col, "fit_silhouette() first argument must be a face selector or front image path string");
			return EVAL_ERROR~;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			sz slot = saw_faces_first ? pos : pos + 1;
			switch (slot)
			{
				case 1:
					if (has_front)
					{
						self.set_error(arg.line, arg.col, "Duplicate 'front' argument for 'fit_silhouette'");
						return EVAL_ERROR~;
					}
					if (v.kind != STRING || v.str.len == 0)
					{
						self.set_error(arg.line, arg.col, "fit_silhouette() front image path must be a non-empty string");
						return EVAL_ERROR~;
					}
					front_val = v;
					v = {};
					has_front = true;
					front_line = arg.line;
					front_col = arg.col;
				case 2:
					if (has_side)
					{
						self.set_error(arg.line, arg.col, "Duplicate 'side' argument for 'fit_silhouette'");
						return EVAL_ERROR~;
					}
					if (v.kind != STRING)
					{
						self.set_error(arg.line, arg.col, "fit_silhouette() side image path must be a string");
						return EVAL_ERROR~;
					}
					side_val = v;
					v = {};
					has_side = true;
					side_line = arg.line;
					side_col = arg.col;
				case 3:
					feather = self.expect_num(&v, arg.line, arg.col, "fit_silhouette feather")!;
				case 4:
					subdivs = self.expect_int(&v, arg.line, arg.col, "fit_silhouette subdivs")!;
				case 5:
					pin_ends = self.expect_bool(&v, arg.line, arg.col, "fit_silhouette pin_ends")!;
				default:
					self.set_error(arg.line, arg.col, "fit_silhouette() accepts ([faces], front_path, side=\"\", feather=0.04, subdivs=0, pin_ends=false)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "front":
				case "front_path":
					if (has_front)
					{
						self.set_error(arg.line, arg.col, "Duplicate 'front' argument for 'fit_silhouette'");
						return EVAL_ERROR~;
					}
					if (v.kind != STRING || v.str.len == 0)
					{
						self.set_error(arg.line, arg.col, "fit_silhouette() front image path must be a non-empty string");
						return EVAL_ERROR~;
					}
					front_val = v;
					v = {};
					has_front = true;
					front_line = arg.line;
					front_col = arg.col;
				case "side":
				case "side_path":
					if (has_side)
					{
						self.set_error(arg.line, arg.col, "Duplicate 'side' argument for 'fit_silhouette'");
						return EVAL_ERROR~;
					}
					if (v.kind != STRING)
					{
						self.set_error(arg.line, arg.col, "fit_silhouette() side image path must be a string");
						return EVAL_ERROR~;
					}
					side_val = v;
					v = {};
					has_side = true;
					side_line = arg.line;
					side_col = arg.col;
				case "feather":
					feather = self.expect_num(&v, arg.line, arg.col, "fit_silhouette feather")!;
				case "subdivs":
				case "subdivisions":
					subdivs = self.expect_int(&v, arg.line, arg.col, "fit_silhouette subdivs")!;
				case "pin_ends":
					pin_ends = self.expect_bool(&v, arg.line, arg.col, "fit_silhouette pin_ends")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'fit_silhouette'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_front)
	{
		self.set_error(e.line, e.col, "fit_silhouette() requires a 'front' turnaround image path string");
		return EVAL_ERROR~;
	}

	String resolved_front = self.resolve_asset_read_path(front_val.str, front_line, front_col, "fit_silhouette", "image", true)!;
	defer free_owned_str(&resolved_front, self.ev.allocator);

	String resolved_side;
	defer free_owned_str(&resolved_side, self.ev.allocator);
	if (has_side && side_val.str.len > 0)
	{
		resolved_side = self.resolve_asset_read_path(side_val.str, side_line, side_col, "fit_silhouette", "image", true)!;
	}

	PolyMesh? out = mesh::op_fit_silhouette_files(
		target.mesh, faces, resolved_front, resolved_side, feather, subdivs, self.ev.allocator, pin_ends);
	if (catch err = out)
	{
		return self.fail_turnaround_op(
			err, front_line, front_col, e.line, e.col, "fit_silhouette",
			"fit_silhouette() requires non-empty face selection, valid turnaround image(s), feather in [0, 0.5], and subdivs in 0..3");
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_op_trace_turnaround(&self, Program* prog, Expr e, Value* target, CallArg[] args) => @pool()
{
	Value front_val;
	defer front_val.free();
	Value side_val;
	defer side_val.free();
	bool has_front = false;
	bool has_side = false;
	sz front_line = e.line;
	sz front_col = e.col;
	sz side_line = e.line;
	sz side_col = e.col;
	double strength = 1.0;
	int smooth_iters = 2;
	String[*] pos_names = { "front", "side", "strength", "smooth" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "trace_turnaround")!;
		switch (key)
		{
			case "front":
			case "front_path":
				if (has_front)
				{
					self.set_error(arg.line, arg.col, "Duplicate 'front' argument for 'trace_turnaround'");
					return EVAL_ERROR~;
				}
				if (v.kind != STRING || v.str.len == 0)
				{
					self.set_error(arg.line, arg.col, "trace_turnaround() front image path must be a non-empty string");
					return EVAL_ERROR~;
				}
				front_val = v;
				v = {};
				has_front = true;
				front_line = arg.line;
				front_col = arg.col;
			case "side":
			case "side_path":
				if (has_side)
				{
					self.set_error(arg.line, arg.col, "Duplicate 'side' argument for 'trace_turnaround'");
					return EVAL_ERROR~;
				}
				if (v.kind != STRING)
				{
					self.set_error(arg.line, arg.col, "trace_turnaround() side image path must be a string");
					return EVAL_ERROR~;
				}
				side_val = v;
				v = {};
				has_side = true;
				side_line = arg.line;
				side_col = arg.col;
			case "strength":
				strength = self.expect_num(&v, arg.line, arg.col, "trace_turnaround strength")!;
			case "smooth":
			case "iters":
			case "smooth_iters":
				smooth_iters = self.expect_int(&v, arg.line, arg.col, "trace_turnaround smooth")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'trace_turnaround'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (!has_front)
	{
		self.set_error(e.line, e.col, "trace_turnaround() requires a 'front' turnaround image path string");
		return EVAL_ERROR~;
	}

	String resolved_front = self.resolve_asset_read_path(front_val.str, front_line, front_col, "trace_turnaround", "image", true)!;
	defer free_owned_str(&resolved_front, self.ev.allocator);

	String resolved_side;
	defer free_owned_str(&resolved_side, self.ev.allocator);
	if (has_side && side_val.str.len > 0)
	{
		resolved_side = self.resolve_asset_read_path(side_val.str, side_line, side_col, "trace_turnaround", "image", true)!;
	}

	PolyMesh? out = mesh::op_trace_turnaround_files(
		target.mesh, resolved_front, resolved_side, strength, smooth_iters, self.ev.allocator);
	if (catch err = out)
	{
		return self.fail_turnaround_op(
			err, front_line, front_col, e.line, e.col, "trace_turnaround",
			"trace_turnaround() requires non-empty mesh, valid turnaround image(s), strength in [0.0, 1.5], and smooth in 0..12");
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_op_loop_cut(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	Vec3d at = { 0.0, 0.0, 0.0 };
	bool has_at = false;
	Vec3d dir = { 0.0, 1.0, 0.0 };
	bool has_dir = false;
	int cuts = 1;
	double slide = 0.0;
	bool smooth = true;
	bool mirror_x = false;
	FaceSelector faces_sel = { .kind = ALL };
	bool has_faces = false;
	sz pos = 0;

	foreach (arg : args)
	{
		if ((arg.name.len == 0 && pos == 6) || arg.name == "faces" || arg.name == "sel" || arg.name == "region" || arg.name == "tag")
		{
			if (has_faces)
			{
				self.set_error(arg.line, arg.col, "Duplicate 'faces' argument for 'loop_cut'");
				return EVAL_ERROR~;
			}
			faces_sel = (arg.name == "region" || arg.name == "tag")
				? self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "loop_cut")!
				: self.parse_flex_face_selector_arg(prog, arg.value, arg.line, arg.col, target.mesh, "loop_cut")!;
			has_faces = true;
			if (arg.name.len == 0) pos++;
			continue;
		}
		if ((arg.name.len == 0 && pos == 1) || arg.name == "dir" || arg.name == "axis")
		{
			if (has_dir)
			{
				self.set_error(arg.line, arg.col, "Duplicate 'dir' argument for 'loop_cut'");
				return EVAL_ERROR~;
			}
			dir = self.parse_normal_or_axis_arg(prog, arg.value, arg.line, arg.col, "loop_cut dir")!;
			has_dir = true;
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
					if (has_at)
					{
						self.set_error(arg.line, arg.col, "Duplicate 'at' argument for 'loop_cut'");
						return EVAL_ERROR~;
					}
					at = self.expect_vec3(&v, arg.line, arg.col, "loop_cut at")!;
					has_at = true;
				case 2: cuts = self.expect_int(&v, arg.line, arg.col, "loop_cut cuts")!;
				case 3: slide = self.expect_num(&v, arg.line, arg.col, "loop_cut slide")!;
				case 4: smooth = self.expect_bool(&v, arg.line, arg.col, "loop_cut smooth")!;
				case 5: mirror_x = self.expect_bool(&v, arg.line, arg.col, "loop_cut mirror_x")!;
				default:
					self.set_error(arg.line, arg.col, "loop_cut() accepts at most 7 positional arguments (at, dir=(0,1,0), cuts=1, slide=0.0, smooth=true, mirror_x=false, faces=all)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "at": case "pos":
					if (has_at)
					{
						self.set_error(arg.line, arg.col, "Duplicate 'at' argument for 'loop_cut'");
						return EVAL_ERROR~;
					}
					at = self.expect_vec3(&v, arg.line, arg.col, "loop_cut at")!;
					has_at = true;
				case "cuts": case "n":
					cuts = self.expect_int(&v, arg.line, arg.col, "loop_cut cuts")!;
				case "slide":
					slide = self.expect_num(&v, arg.line, arg.col, "loop_cut slide")!;
				case "smooth":
					smooth = self.expect_bool(&v, arg.line, arg.col, "loop_cut smooth")!;
				case "mirror_x": case "mirror":
					mirror_x = self.expect_bool(&v, arg.line, arg.col, "loop_cut mirror_x")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'loop_cut'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_at)
	{
		self.set_error(e.line, e.col, "loop_cut() requires pick location 'at' (x, y, z)");
		return EVAL_ERROR~;
	}

	PolyMesh? out = mesh::op_loop_cut(target.mesh, at, dir, cuts, slide, smooth, mirror_x, faces_sel, self.ev.allocator);
	if (catch out)
	{
		self.set_errorf(e.line, e.col, "loop_cut() requires quad faces matched by 'faces', non-zero finite 'dir', cuts in 1..%d, and slide in [-0.9, 0.9]", mesh::MAX_LOOP_CUTS);
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_op_shape_ring(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	Vec3d at = { 0.0, 0.0, 0.0 };
	bool has_at = false;
	Vec2d scale = { 1.0, 1.0 };
	Vec3d shift = { 0.0, 0.0, 0.0 };
	Vec3d axis = { 0.0, 0.0, 0.0 };
	double radius = 0.10;
	int smooth_iters = 2;
	bool mirror_x = false;
	FaceSelector faces_sel = { .kind = ALL };
	bool has_faces = false;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "faces" || arg.name == "sel" || arg.name == "region" || arg.name == "tag")
		{
			if (has_faces)
			{
				self.set_error(arg.line, arg.col, "Duplicate 'faces' argument for 'shape_ring'");
				return EVAL_ERROR~;
			}
			faces_sel = (arg.name == "region" || arg.name == "tag")
				? self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "shape_ring")!
				: self.parse_flex_face_selector_arg(prog, arg.value, arg.line, arg.col, target.mesh, "shape_ring")!;
			has_faces = true;
			continue;
		}
		if (arg.name == "axis")
		{
			axis = self.parse_normal_or_axis_arg(prog, arg.value, arg.line, arg.col, "shape_ring axis", allow_auto: true)!;
			continue;
		}
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0:
					if (has_at)
					{
						self.set_error(arg.line, arg.col, "Duplicate 'at' argument for 'shape_ring'");
						return EVAL_ERROR~;
					}
					at = self.expect_vec3(&v, arg.line, arg.col, "shape_ring at")!;
					has_at = true;
				case 1:
					scale = self.parse_vec2_or_scalar(&v, arg.line, arg.col, "shape_ring scale")!;
				case 2:
					radius = self.expect_num(&v, arg.line, arg.col, "shape_ring radius")!;
				default:
					self.set_error(arg.line, arg.col, "shape_ring() accepts at most 3 positional arguments (at, scale=(1,1), radius=0.10); pass shift, axis, smooth, mirror_x, and faces as keywords");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "at": case "pos":
					if (has_at)
					{
						self.set_error(arg.line, arg.col, "Duplicate 'at' argument for 'shape_ring'");
						return EVAL_ERROR~;
					}
					at = self.expect_vec3(&v, arg.line, arg.col, "shape_ring at")!;
					has_at = true;
				case "scale":
					scale = self.parse_vec2_or_scalar(&v, arg.line, arg.col, "shape_ring scale")!;
				case "shift": case "delta":
					shift = self.expect_vec3(&v, arg.line, arg.col, "shape_ring shift")!;
				case "radius": case "r":
					radius = self.expect_num(&v, arg.line, arg.col, "shape_ring radius")!;
				case "smooth": case "iters": case "smooth_iters":
					smooth_iters = self.expect_int(&v, arg.line, arg.col, "shape_ring smooth")!;
				case "mirror_x": case "mirror":
					mirror_x = self.expect_bool(&v, arg.line, arg.col, "shape_ring mirror_x")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'shape_ring'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_at)
	{
		self.set_error(e.line, e.col, "shape_ring() requires center 'at' (x, y, z)");
		return EVAL_ERROR~;
	}

	PolyMesh? out = mesh::op_shape_ring(target.mesh, at, scale, shift, axis, radius, smooth_iters, mirror_x, faces_sel, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "shape_ring() requires non-empty face selection, scale in [0.1, 4.0], finite shift/axis, radius in (1e-4, 2.0], and smooth in 0..16");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn bool eval_has_target_kwarg(CallArg[] args) @local
{
	foreach (arg : args)
	{
		if (arg.name == "target" || arg.name == "surface" || arg.name == "mesh") return true;
	}
	return false;
}

fn Value? EvalCtx.eval_project_curve(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	Value tgt_val;
	defer tgt_val.free();
	bool piped_is_pts = piped != null && (piped.kind == LIST || piped.kind == TUPLE);
	bool has_tgt = piped != null && !piped_is_pts;
	PolyMesh* tgt_mesh = has_tgt ? self.resolve_mesh_or_part_name(piped, e.line, e.col, "project_curve")! : null;
	sz tgt_line = e.line;
	sz tgt_col = e.col;

	List {Vec3d} pts;
	pts.tinit();
	bool has_pts = false;
	if (piped_is_pts)
	{
		self.extract_curve_points(piped, e.line, e.col, "project_curve pts", &pts)!;
		has_pts = true;
	}
	int pos_shift = (has_tgt || eval_has_target_kwarg(args)) ? 0 : -1;
	if (piped_is_pts) pos_shift = eval_has_target_kwarg(args) ? 1 : 0;
	double offset = 0.004;
	int smooth_iters = 2;
	bool closed = false;
	int segs = 0;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			if ((pos_shift < 0 && pos == 0) || (piped_is_pts && !has_tgt && pos == 0))
			{
				tgt_val = v;
				v = {};
				has_tgt = true;
				tgt_line = arg.line;
				tgt_col = arg.col;
			}
			else
			{
				int slot = (int)pos + pos_shift;
				switch (slot)
				{
					case 0:
						if (has_pts)
						{
							self.set_error(arg.line, arg.col, "Duplicate 'pts' argument for 'project_curve'");
							return EVAL_ERROR~;
						}
						self.extract_curve_points(&v, arg.line, arg.col, "project_curve pts", &pts)!;
						has_pts = true;
					case 1:
						offset = self.expect_num(&v, arg.line, arg.col, "project_curve offset")!;
					case 2:
						smooth_iters = self.expect_int(&v, arg.line, arg.col, "project_curve smooth")!;
					case 3:
						closed = self.expect_bool(&v, arg.line, arg.col, "project_curve closed")!;
					case 4:
						segs = self.expect_int(&v, arg.line, arg.col, "project_curve segs")!;
					default:
						self.set_error(arg.line, arg.col, "project_curve() accepts (target, pts, offset=0.004, smooth=2, closed=false, segs=0)");
						return EVAL_ERROR~;
				}
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "target":
				case "surface":
				case "mesh":
					if (has_tgt)
					{
						self.set_error(arg.line, arg.col, "Duplicate 'target' argument for 'project_curve'");
						return EVAL_ERROR~;
					}
					tgt_val = v;
					v = {};
					has_tgt = true;
					tgt_line = arg.line;
					tgt_col = arg.col;
				case "pts":
				case "points":
					if (has_pts)
					{
						self.set_error(arg.line, arg.col, "Duplicate 'pts' argument for 'project_curve'");
						return EVAL_ERROR~;
					}
					self.extract_curve_points(&v, arg.line, arg.col, "project_curve pts", &pts)!;
					has_pts = true;
				case "offset":
					offset = self.expect_num(&v, arg.line, arg.col, "project_curve offset")!;
				case "smooth":
				case "iters":
				case "smooth_iters":
					smooth_iters = self.expect_int(&v, arg.line, arg.col, "project_curve smooth")!;
				case "closed":
					closed = self.expect_bool(&v, arg.line, arg.col, "project_curve closed")!;
				case "segs":
				case "segments":
					segs = self.expect_int(&v, arg.line, arg.col, "project_curve segs")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'project_curve'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_tgt)
	{
		self.set_error(e.line, e.col, "project_curve() requires a target mesh or scene part name");
		return EVAL_ERROR~;
	}
	if (tgt_mesh == null)
	{
		tgt_mesh = self.resolve_mesh_or_part_name(&tgt_val, tgt_line, tgt_col, "project_curve")!;
	}
	if (!has_pts)
	{
		self.set_error(e.line, e.col, "project_curve() requires control points 'pts'");
		return EVAL_ERROR~;
	}

	List {Vec3d}? projected = mesh::project_curve(
		tgt_mesh, pts.array_view(), offset, smooth_iters, closed, segs, self.ev.allocator);
	if (catch projected)
	{
		self.set_error(e.line, e.col, "project_curve() requires non-empty target mesh, >= 2 finite points (>= 3 when closed), smooth in 0..32, and segs in 0..512");
		return EVAL_ERROR~;
	}
	defer projected.free();

	Value out = val_seq(LIST, self.ev.allocator, projected.len());
	foreach (p : projected) out.elems.push(val_vec3_tuple(p, self.ev.allocator));
	return out;
}

fn Value? EvalCtx.eval_hair_lock(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	Value tgt_val;
	defer tgt_val.free();
	bool has_tgt = piped != null;
	PolyMesh* tgt_mesh = piped != null ? self.resolve_mesh_or_part_name(piped, e.line, e.col, "hair_lock")! : null;
	sz tgt_line = e.line;
	sz tgt_col = e.col;
	int pos_shift = (piped != null || eval_has_target_kwarg(args)) ? 0 : -1;

	mesh::HairLockParams params = mesh::hair_lock_defaults();
	bool has_root = false;
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			if (pos_shift < 0 && pos == 0)
			{
				tgt_val = v;
				v = {};
				has_tgt = true;
				tgt_line = arg.line;
				tgt_col = arg.col;
			}
			else
			{
				int slot = (int)pos + pos_shift;
				switch (slot)
				{
					case 0:
						params.root = self.expect_vec3(&v, arg.line, arg.col, "hair_lock root")!;
						has_root = true;
					case 1:
						params.tip_dir = self.expect_vec3(&v, arg.line, arg.col, "hair_lock tip_dir")!;
					default:
						self.set_error(arg.line, arg.col, "hair_lock() accepts at most 2 positional arguments after target: (root[, tip_dir])");
						return EVAL_ERROR~;
				}
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "target":
				case "surface":
				case "mesh":
					if (has_tgt)
					{
						self.set_error(arg.line, arg.col, "Duplicate 'target' argument for 'hair_lock'");
						return EVAL_ERROR~;
					}
					tgt_val = v;
					v = {};
					has_tgt = true;
					tgt_line = arg.line;
					tgt_col = arg.col;
				case "root":
					params.root = self.expect_vec3(&v, arg.line, arg.col, "hair_lock root")!;
					has_root = true;
				case "tip_dir":
				case "dir":
					params.tip_dir = self.expect_vec3(&v, arg.line, arg.col, "hair_lock tip_dir")!;
				case "len":
				case "length":
					params.len = self.expect_num(&v, arg.line, arg.col, "hair_lock len")!;
				case "width":
				case "w":
					params.width = self.expect_num(&v, arg.line, arg.col, "hair_lock width")!;
				case "thick":
				case "thickness":
					params.thick = self.expect_num(&v, arg.line, arg.col, "hair_lock thick")!;
				case "curl":
					params.curl = self.expect_num(&v, arg.line, arg.col, "hair_lock curl")!;
				case "flare_out":
				case "flare":
					params.flare_out = self.expect_num(&v, arg.line, arg.col, "hair_lock flare_out")!;
				case "taper":
					params.taper = self.expect_num(&v, arg.line, arg.col, "hair_lock taper")!;
				case "clearance":
				case "offset":
					params.clearance = self.expect_num(&v, arg.line, arg.col, "hair_lock clearance")!;
				case "segs":
				case "segments":
					params.segs = self.expect_int(&v, arg.line, arg.col, "hair_lock segs")!;
				case "mirror_x":
				case "mirror":
					params.mirror_x = self.expect_bool(&v, arg.line, arg.col, "hair_lock mirror_x")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'hair_lock'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_tgt)
	{
		self.set_error(e.line, e.col, "hair_lock() requires a target mesh or scene part name");
		return EVAL_ERROR~;
	}
	if (tgt_mesh == null)
	{
		tgt_mesh = self.resolve_mesh_or_part_name(&tgt_val, tgt_line, tgt_col, "hair_lock")!;
	}
	if (!has_root)
	{
		self.set_error(e.line, e.col, "hair_lock() requires a 'root' 3-tuple (x, y, z)");
		return EVAL_ERROR~;
	}

	PolyMesh? built = mesh::build_hair_lock(tgt_mesh, params, self.ev.allocator);
	if (catch built)
	{
		self.set_error(e.line, e.col, "hair_lock() received invalid or out-of-range parameters (len > 0.005, width > 0.002, thick > 0.001, curl in [-2, 2], flare_out in [-0.1, 0.3], taper in [0, 1], clearance >= 0, segs in 3..48)");
		return EVAL_ERROR~;
	}
	return val_mesh(built, self.ev.allocator, smooth_set: true);
}

fn int[3]? EvalCtx.parse_ffd_grid(&self, Value* v, sz line, sz col)
{
	if (v.kind == NUMBER)
	{
		int n = self.expect_int(v, line, col, "ffd grid")!;
		return { n, n, n };
	}
	if ((v.kind == TUPLE || v.kind == LIST) && v.elems != null && v.elems.len() == 3)
	{
		int nx = self.expect_int(v.elems.get_ref(0), line, col, "ffd grid nx")!;
		int ny = self.expect_int(v.elems.get_ref(1), line, col, "ffd grid ny")!;
		int nz = self.expect_int(v.elems.get_ref(2), line, col, "ffd grid nz")!;
		return { nx, ny, nz };
	}
	self.set_error(line, col, "ffd() grid must be an integer n or 3-tuple (nx, ny, nz)");
	return EVAL_ERROR~;
}

fn void? EvalCtx.parse_ffd_edits(&self, Value* v, sz line, sz col, List {mesh::FfdEdit}* out)
{
	if (v.kind != LIST && v.kind != TUPLE)
	{
		self.set_error(line, col, "ffd() edits must be a list of ((ix, iy, iz), (dx, dy, dz)) or (ix, iy, iz, dx, dy, dz) tuples");
		return EVAL_ERROR~;
	}
	out.clear();
	out.reserve(v.elems.len());
	foreach (&el : *v.elems)
	{
		if ((el.kind != TUPLE && el.kind != LIST) || el.elems == null)
		{
			self.set_error(line, col, "ffd() edit must be ((ix, iy, iz), (dx, dy, dz)) or (ix, iy, iz, dx, dy, dz)");
			return EVAL_ERROR~;
		}
		sz n = el.elems.len();
		if (n == 2)
		{
			Value* idx_v = el.elems.get_ref(0);
			if ((idx_v.kind != TUPLE && idx_v.kind != LIST) || idx_v.elems == null || idx_v.elems.len() != 3)
			{
				self.set_error(line, col, "ffd() edit index must be a 3-tuple (ix, iy, iz)");
				return EVAL_ERROR~;
			}
			int ix = self.expect_int(idx_v.elems.get_ref(0), line, col, "ffd edit ix")!;
			int iy = self.expect_int(idx_v.elems.get_ref(1), line, col, "ffd edit iy")!;
			int iz = self.expect_int(idx_v.elems.get_ref(2), line, col, "ffd edit iz")!;
			Vec3d delta = self.expect_vec3(el.elems.get_ref(1), line, col, "ffd edit delta")!;
			out.push({ .ix = ix, .iy = iy, .iz = iz, .delta = delta });
		}
		else if (n == 6)
		{
			int ix = self.expect_int(el.elems.get_ref(0), line, col, "ffd edit ix")!;
			int iy = self.expect_int(el.elems.get_ref(1), line, col, "ffd edit iy")!;
			int iz = self.expect_int(el.elems.get_ref(2), line, col, "ffd edit iz")!;
			double dx = self.expect_num(el.elems.get_ref(3), line, col, "ffd edit dx")!;
			double dy = self.expect_num(el.elems.get_ref(4), line, col, "ffd edit dy")!;
			double dz = self.expect_num(el.elems.get_ref(5), line, col, "ffd edit dz")!;
			out.push({ .ix = ix, .iy = iy, .iz = iz, .delta = { dx, dy, dz } });
		}
		else
		{
			self.set_error(line, col, "ffd() edit must be ((ix, iy, iz), (dx, dy, dz)) or (ix, iy, iz, dx, dy, dz)");
			return EVAL_ERROR~;
		}
	}
}

fn Value? EvalCtx.eval_op_ffd(&self, Program* prog, Expr e, Value* target, CallArg[] args) => @pool()
{
	int[3] grid = { 3, 3, 3 };
	List {mesh::FfdEdit} edits;
	edits.tinit();
	bool has_grid = false;
	bool has_edits = false;
	bool saw_grid_first = false;
	FaceSelector faces = { .kind = ALL };
	bool has_faces = false;
	bool mirror_x = false;
	double feather = 0.05;
	int subdivs = 0;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name == "faces" || arg.name == "sel")
		{
			if (has_faces)
			{
				self.set_error(arg.line, arg.col, "Duplicate 'faces' argument for 'ffd'");
				return EVAL_ERROR~;
			}
			faces = self.parse_flex_face_selector_arg(prog, arg.value, arg.line, arg.col, target.mesh, "ffd")!;
			has_faces = true;
			continue;
		}
		if (arg.name == "region" || arg.name == "tag")
		{
			if (has_faces)
			{
				self.set_error(arg.line, arg.col, "Duplicate 'faces' argument for 'ffd'");
				return EVAL_ERROR~;
			}
			faces = self.parse_region_selector_arg(prog, arg.value, arg.line, arg.col, "ffd")!;
			has_faces = true;
			continue;
		}

		if (arg.name.len == 0 && pos == 0)
		{
			Value v = self.eval_expr(prog, arg.value)!;
			defer v.free();
			bool looks_like_grid = v.kind == NUMBER
				|| (v.kind == TUPLE && v.elems != null && v.elems.len() == 3
					&& v.elems.get_ref(0).kind != TUPLE && v.elems.get_ref(0).kind != LIST)
				|| (v.kind == LIST && v.elems != null && v.elems.len() == 3
					&& v.elems.get_ref(0).kind == NUMBER);
			if (looks_like_grid)
			{
				grid = self.parse_ffd_grid(&v, arg.line, arg.col)!;
				has_grid = true;
				saw_grid_first = true;
			}
			else
			{
				self.parse_ffd_edits(&v, arg.line, arg.col, &edits)!;
				has_edits = true;
			}
			pos = 1;
			continue;
		}

		sz slot = saw_grid_first ? pos : pos + 1;
		if (arg.name.len == 0 && slot == 2)
		{
			if (has_faces)
			{
				self.set_error(arg.line, arg.col, "Duplicate 'faces' argument for 'ffd'");
				return EVAL_ERROR~;
			}
			faces = self.parse_flex_face_selector_arg(prog, arg.value, arg.line, arg.col, target.mesh, "ffd")!;
			has_faces = true;
			pos++;
			continue;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (slot)
			{
				case 1:
					if (has_edits)
					{
						self.set_error(arg.line, arg.col, "Duplicate 'edits' argument for 'ffd'");
						return EVAL_ERROR~;
					}
					self.parse_ffd_edits(&v, arg.line, arg.col, &edits)!;
					has_edits = true;
				case 3:
					mirror_x = self.expect_bool(&v, arg.line, arg.col, "ffd mirror_x")!;
				case 4:
					feather = self.expect_num(&v, arg.line, arg.col, "ffd feather")!;
				case 5:
					subdivs = self.expect_int(&v, arg.line, arg.col, "ffd subdivs")!;
				default:
					self.set_error(arg.line, arg.col, "ffd() accepts (grid=(3,3,3), edits=[], faces=all, mirror_x=false, feather=0.05, subdivs=0)");
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "grid":
					if (has_grid)
					{
						self.set_error(arg.line, arg.col, "Duplicate 'grid' argument for 'ffd'");
						return EVAL_ERROR~;
					}
					grid = self.parse_ffd_grid(&v, arg.line, arg.col)!;
					has_grid = true;
				case "edits":
					if (has_edits)
					{
						self.set_error(arg.line, arg.col, "Duplicate 'edits' argument for 'ffd'");
						return EVAL_ERROR~;
					}
					self.parse_ffd_edits(&v, arg.line, arg.col, &edits)!;
					has_edits = true;
				case "mirror_x": case "mirror":
					mirror_x = self.expect_bool(&v, arg.line, arg.col, "ffd mirror_x")!;
				case "feather":
					feather = self.expect_num(&v, arg.line, arg.col, "ffd feather")!;
				case "subdivs": case "subdivisions":
					subdivs = self.expect_int(&v, arg.line, arg.col, "ffd subdivs")!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'ffd'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	PolyMesh? out = mesh::op_ffd(
		target.mesh, grid[0], grid[1], grid[2], edits.array_view(),
		faces, mirror_x, feather, subdivs, self.ev.allocator);
	if (catch out)
	{
		self.set_error(e.line, e.col, "ffd() requires grid dimensions in 2..7, valid lattice edit indices, non-empty face selection, feather in [0, 0.5], and subdivs in 0..3");
		return EVAL_ERROR~;
	}
	return val_mesh_from(out, target, self.ev.allocator);
}

fn Value? EvalCtx.eval_region_query_builtin(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	String name = e.call.callee;
	CallArg[] rest;
	Value target = self.extract_mesh_target(prog, e, args, piped, &rest)!;
	defer target.free();

	if (rest.len != 1)
	{
		self.set_errorf(e.line, e.col, "%s() expects 1 selector argument (sel)", name);
		return EVAL_ERROR~;
	}

	CallArg sel_arg = rest[0];
	FaceSelector sel;
	if (sel_arg.name == "region" || sel_arg.name == "tag")
	{
		sel = self.parse_region_selector_arg(prog, sel_arg.value, sel_arg.line, sel_arg.col, name)!;
	}
	else if (sel_arg.name.len == 0 || sel_arg.name == "sel" || sel_arg.name == "faces")
	{
		sel = self.parse_flex_face_selector_arg(prog, sel_arg.value, sel_arg.line, sel_arg.col, target.mesh, name)!;
	}
	else
	{
		self.set_errorf(sel_arg.line, sel_arg.col, "Unknown keyword argument '%s' for '%s'", sel_arg.name, name);
		return EVAL_ERROR~;
	}

	switch (name)
	{
		case "region_min":
		case "region_max":
		case "region_size":
			Aabb3d box = mesh::region_aabb(target.mesh, sel);
			if (!box.valid)
			{
				self.set_errorf(e.line, e.col, "%s() matched zero faces", name);
				return EVAL_ERROR~;
			}
			if (name == "region_min") return val_vec3_tuple(box.min, self.ev.allocator);
			if (name == "region_max") return val_vec3_tuple(box.max, self.ev.allocator);
			return val_vec3_tuple(box.size(), self.ev.allocator);

		case "region_center":
			Vec3d? c = mesh::region_surface_centroid(target.mesh, sel);
			if (catch c)
			{
				self.set_error(e.line, e.col, "region_center() matched zero faces");
				return EVAL_ERROR~;
			}
			return val_vec3_tuple(c, self.ev.allocator);

		case "region_normal":
			Vec3d? n = mesh::region_surface_normal(target.mesh, sel);
			if (catch n)
			{
				self.set_error(e.line, e.col, "region_normal() requires a non-empty face selection with non-cancelling surface normals");
				return EVAL_ERROR~;
			}
			return val_vec3_tuple(n, self.ev.allocator);

		default:
			return EVAL_ERROR~;
	}
}

fn Value val_bounds_record(Aabb3d box, Allocator allocator) @local
{
	Vec3d bmin = box.valid ? box.min : (Vec3d){ 0, 0, 0 };
	Vec3d bmax = box.valid ? box.max : (Vec3d){ 0, 0, 0 };
	Vec3d center = box.valid ? box.center() : (Vec3d){ 0, 0, 0 };
	Vec3d size = box.valid ? box.size() : (Vec3d){ 0, 0, 0 };
	Value rec = val_record(allocator, 4);
	rec.fields.push({ .key = dup_owned_str("min", allocator),    .val = val_vec3_tuple(bmin, allocator) });
	rec.fields.push({ .key = dup_owned_str("max", allocator),    .val = val_vec3_tuple(bmax, allocator) });
	rec.fields.push({ .key = dup_owned_str("center", allocator), .val = val_vec3_tuple(center, allocator) });
	rec.fields.push({ .key = dup_owned_str("size", allocator),   .val = val_vec3_tuple(size, allocator) });
	return rec;
}

fn Value val_plane_record(mesh::FacePlane pl, Allocator allocator) @private
{
	Value rec = val_record(allocator, 3);
	rec.fields.push({ .key = dup_owned_str("normal", allocator), .val = val_vec3_tuple(pl.normal, allocator) });
	rec.fields.push({ .key = dup_owned_str("offset", allocator), .val = val_num(pl.offset) });
	rec.fields.push({ .key = dup_owned_str("center", allocator), .val = val_vec3_tuple(pl.center, allocator) });
	return rec;
}

fn bool? EvalCtx.accumulate_bounds_value(&self, Value* v, sz line, sz col, Aabb3d* out)
{
	switch (v.kind)
	{
		case MESH:
			if (v.mesh != null) out.merge(v.mesh.aabb());
			return true;
		case GROUP:
			if (v.group != null) out.merge(v.group.aabb(kmath::mat4d_identity(), &self.ev.scene));
			return true;
		case INSTANCES:
			if (v.inst_set != null) out.merge(v.inst_set.aabb(&self.ev.scene));
			return true;
		case STRING:
			if (try nref = self.ev.scene.find_node_by_path(v.str))
			{
				if (nref.is_group)
				{
					out.merge(nref.group.aabb(nref.parent_xform, &self.ev.scene));
				}
				else if (nref.mesh != null)
				{
					foreach (pt : nref.mesh.verts) out.expand(nref.parent_xform.mul_point(pt));
				}
				return true;
			}
			if (try ni = self.ev.scene.find_instance_set(v.str))
			{
				out.merge(ni.inst.aabb(&self.ev.scene));
				return true;
			}
			self.set_errorf(line, col, "bounds(): part, group, or instance set '%s' not found in scene", v.str);
			return EVAL_ERROR~;
		case TUPLE:
		case LIST:
			if (v.elems == null || v.elems.len() == 0) return true;
			// A 3-element numeric tuple counts as a single world point.
			if (v.kind == TUPLE && v.elems.len() == 3
				&& v.elems.get_ref(0).kind == NUMBER
				&& v.elems.get_ref(1).kind == NUMBER
				&& v.elems.get_ref(2).kind == NUMBER)
			{
				Vec3d pt = self.expect_vec3(v, line, col, "bounds point")!;
				out.expand(pt);
				return true;
			}
			foreach (&el : *v.elems)
			{
				self.accumulate_bounds_value(el, line, col, out)!;
			}
			return true;
		default:
			self.set_error(line, col, "bounds() expects a mesh, group, instances, scene path string, point, or list of them");
			return EVAL_ERROR~;
	}
}

fn Value? EvalCtx.eval_bounds_builtin(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	Aabb3d box;
	if (piped != null)
	{
		if (args.len != 0)
		{
			self.set_error(e.line, e.col, "bounds() takes no arguments when piped");
			return EVAL_ERROR~;
		}
		self.accumulate_bounds_value(piped, e.line, e.col, &box)!;
		return val_bounds_record(box, self.ev.allocator);
	}
	if (args.len != 1)
	{
		self.set_error(e.line, e.col, "bounds() expects 1 target argument");
		return EVAL_ERROR~;
	}
	if (args[0].name.len > 0 && args[0].name != "target")
	{
		self.set_errorf(args[0].line, args[0].col, "Unknown keyword argument '%s' for 'bounds'", args[0].name);
		return EVAL_ERROR~;
	}
	Value v = self.eval_expr(prog, args[0].value)!;
	defer v.free();
	self.accumulate_bounds_value(&v, args[0].line, args[0].col, &box)!;
	return val_bounds_record(box, self.ev.allocator);
}

fn Value? EvalCtx.eval_face_plane_builtin(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	Value target;
	defer target.free();
	bool has_target = false;
	CallArg sel_arg;
	bool has_sel = false;
	bool sel_is_tag = false;
	sz pos = 0;

	if (piped != null)
	{
		target = piped.clone(self.ev.allocator);
		has_target = true;
		pos = 1;
	}

	foreach (arg : args)
	{
		if ((arg.name.len == 0 && pos == 0) || arg.name == "target")
		{
			target.free();
			target = self.eval_expr(prog, arg.value)!;
			has_target = true;
			if (arg.name.len == 0) pos++;
		}
		else if (arg.name == "tag" || arg.name == "region")
		{
			sel_arg = arg;
			has_sel = true;
			sel_is_tag = true;
		}
		else if ((arg.name.len == 0 && pos == 1) || arg.name == "sel" || arg.name == "faces")
		{
			sel_arg = arg;
			has_sel = true;
			sel_is_tag = false;
			if (arg.name.len == 0) pos++;
		}
		else
		{
			self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'face_plane'", arg.name);
			return EVAL_ERROR~;
		}
	}

	if (!has_target || !has_sel)
	{
		self.set_error(e.line, e.col, "face_plane() requires (target, selector) or (target, tag=...)");
		return EVAL_ERROR~;
	}

	mesh::FacePlane? pl;
	if (target.kind == MESH)
	{
		FaceSelector sel = sel_is_tag
			? self.parse_region_selector_arg(prog, sel_arg.value, sel_arg.line, sel_arg.col, "face_plane")!
			: self.parse_flex_face_selector_arg(prog, sel_arg.value, sel_arg.line, sel_arg.col, target.mesh, "face_plane")!;
		pl = mesh::region_face_plane(target.mesh, sel);
	}
	else if (target.kind == GROUP)
	{
		FaceSelector sel = sel_is_tag
			? self.parse_region_selector_arg(prog, sel_arg.value, sel_arg.line, sel_arg.col, "face_plane")!
			: self.parse_face_selector_arg(prog, sel_arg.value, sel_arg.line, sel_arg.col)!;
		pl = mesh::group_face_plane(target.group, sel);
	}
	else if (target.kind == STRING)
	{
		SceneNodeRef? nref = self.ev.scene.find_node_by_path(target.str);
		if (catch nref)
		{
			self.set_errorf(e.line, e.col, "face_plane(): part or group '%s' not found in scene", target.str);
			return EVAL_ERROR~;
		}
		if (nref.is_group)
		{
			FaceSelector sel = sel_is_tag
				? self.parse_region_selector_arg(prog, sel_arg.value, sel_arg.line, sel_arg.col, "face_plane")!
				: self.parse_face_selector_arg(prog, sel_arg.value, sel_arg.line, sel_arg.col)!;
			pl = mesh::group_face_plane(nref.group, sel, nref.parent_xform);
		}
		else
		{
			FaceSelector sel = sel_is_tag
				? self.parse_region_selector_arg(prog, sel_arg.value, sel_arg.line, sel_arg.col, "face_plane")!
				: self.parse_flex_face_selector_arg(prog, sel_arg.value, sel_arg.line, sel_arg.col, nref.mesh, "face_plane")!;
			pl = mesh::region_face_plane(nref.mesh, sel, nref.parent_xform);
		}
	}
	else
	{
		self.set_error(e.line, e.col, "face_plane() target must be a mesh, group, or part/group path string");
		return EVAL_ERROR~;
	}

	if (catch pl)
	{
		self.set_error(e.line, e.col, "face_plane() selector matched zero faces or normals cancel");
		return EVAL_ERROR~;
	}
	return val_plane_record(pl, self.ev.allocator);
}

fn void collect_group_world_for_hit(SceneGroup* grp, Mat4d parent_xform, PolyMesh* out, Allocator allocator) @local
{
	if (grp == null) return;
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	bool has_xform = !cur.is_identity();
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				if (c.mesh.is_empty()) continue;
				if (has_xform)
				{
					PolyMesh tmp = c.mesh.clone(allocator);
					defer tmp.free();
					tmp.transform(cur);
					out.append(&tmp);
				}
				else
				{
					out.append(&c.mesh);
				}
			case GROUP:
				if (c.group != null) collect_group_world_for_hit(c.group, cur, out, allocator);
			case INSTANCES:
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
}

fn Value? EvalCtx.eval_surface_hit_builtin(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	Value target;
	defer target.free();
	bool has_target = false;
	Vec3d origin = { 0.0, 0.0, 0.0 };
	bool has_origin = false;
	Vec3d dir = { 0.0, -1.0, 0.0 };
	bool use_ray = false;
	double max_dist = 0.0;
	double offset = 0.0;
	sz pos = 0;

	if (piped != null)
	{
		target = piped.clone(self.ev.allocator);
		has_target = true;
		pos = 1;
	}

	foreach (arg : args)
	{
		if ((arg.name.len == 0 && pos == 0) || arg.name == "target")
		{
			target.free();
			target = self.eval_expr(prog, arg.value)!;
			has_target = true;
			if (arg.name.len == 0) pos++;
		}
		else if ((arg.name.len == 0 && pos == 1) || arg.name == "origin" || arg.name == "at")
		{
			Value v = self.eval_expr(prog, arg.value)!;
			defer v.free();
			origin = self.expect_vec3(&v, arg.line, arg.col, "surface_hit origin")!;
			has_origin = true;
			if (arg.name.len == 0) pos++;
		}
		else if ((arg.name.len == 0 && pos == 2) || arg.name == "dir")
		{
			Value v = self.eval_expr(prog, arg.value)!;
			defer v.free();
			dir = self.expect_vec3(&v, arg.line, arg.col, "surface_hit dir")!;
			use_ray = true;
			if (arg.name.len == 0) pos++;
		}
		else if (arg.name == "max_dist")
		{
			Value v = self.eval_expr(prog, arg.value)!;
			defer v.free();
			max_dist = self.expect_num(&v, arg.line, arg.col, "surface_hit max_dist")!;
		}
		else if (arg.name == "offset")
		{
			Value v = self.eval_expr(prog, arg.value)!;
			defer v.free();
			offset = self.expect_num(&v, arg.line, arg.col, "surface_hit offset")!;
		}
		else
		{
			self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'surface_hit'", arg.name);
			return EVAL_ERROR~;
		}
	}

	if (!has_target || !has_origin)
	{
		self.set_error(e.line, e.col, "surface_hit() requires (target, origin[, dir=, max_dist=0, offset=0])");
		return EVAL_ERROR~;
	}

	PolyMesh merged;
	bool owns_merged = false;
	defer if (owns_merged) merged.free();
	PolyMesh* query_mesh = null;

	switch (target.kind)
	{
		case MESH:
			query_mesh = target.mesh;
		case GROUP:
			merged.init(mem);
			owns_merged = true;
			collect_group_world_for_hit(target.group, kmath::mat4d_identity(), &merged, mem);
			query_mesh = &merged;
		case STRING:
			SceneNodeRef? nref = self.ev.scene.find_node_by_path(target.str);
			if (catch nref)
			{
				self.set_errorf(e.line, e.col, "surface_hit(): part or group '%s' not found in scene", target.str);
				return EVAL_ERROR~;
			}
			if (nref.is_group)
			{
				merged.init(mem);
				owns_merged = true;
				collect_group_world_for_hit(nref.group, nref.parent_xform, &merged, mem);
				query_mesh = &merged;
			}
			else if (nref.mesh != null && !nref.parent_xform.is_identity())
			{
				merged = nref.mesh.clone(mem);
				owns_merged = true;
				merged.transform(nref.parent_xform);
				query_mesh = &merged;
			}
			else
			{
				query_mesh = nref.mesh;
			}
		default:
			self.set_error(e.line, e.col, "surface_hit() target must be a mesh, group, or part/group path string");
			return EVAL_ERROR~;
	}

	mesh::SurfaceHitResult? res = mesh::query_surface_hit(query_mesh, origin, dir, use_ray, max_dist, offset);
	if (catch res)
	{
		self.set_error(e.line, e.col, "surface_hit() received invalid dir, max_dist, offset, or origin");
		return EVAL_ERROR~;
	}

	Value rec = val_record(self.ev.allocator, 4);
	rec.fields.push({ .key = dup_owned_str("hit", self.ev.allocator), .val = val_bool(res.hit) });
	rec.fields.push({ .key = dup_owned_str("pos", self.ev.allocator), .val = val_vec3_tuple(res.pos, self.ev.allocator) });
	rec.fields.push({ .key = dup_owned_str("normal", self.ev.allocator), .val = val_vec3_tuple(res.normal, self.ev.allocator) });
	rec.fields.push({ .key = dup_owned_str("dist", self.ev.allocator), .val = val_num(res.dist) });
	return rec;
}

fn Vec3d mat4d_mul_transpose_dir(Mat4d m, Vec3d v) @local @inline
{
	return {
		m.m[0] * v.x + m.m[1] * v.y + m.m[2]  * v.z,
		m.m[4] * v.x + m.m[5] * v.y + m.m[6]  * v.z,
		m.m[8] * v.x + m.m[9] * v.y + m.m[10] * v.z,
	};
}

fn void? EvalCtx.read_frame_record(&self, Value* rec, sz line, sz col, Vec3d* pos, Vec3d* rot, Vec3d* scale)
{
	if (rec.kind != RECORD || rec.fields == null)
	{
		self.set_error(line, col, "frame= must be a frame record {pos, rot, scale}");
		return EVAL_ERROR~;
	}
	foreach (&f : *rec.fields)
	{
		switch (f.key)
		{
			case "pos":   *pos = self.expect_vec3(&f.val, line, col, "frame pos")!;
			case "rot":   *rot = self.expect_vec3(&f.val, line, col, "frame rot")!;
			case "scale":
				if (f.val.kind == NUMBER)
				{
					double s = self.expect_num(&f.val, line, col, "frame scale")!;
					*scale = { s, s, s };
				}
				else
				{
					*scale = self.expect_vec3(&f.val, line, col, "frame scale")!;
				}
			default: break;
		}
	}
}

fn Value? EvalCtx.eval_frame_builtin(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	if (piped != null)
	{
		self.set_error(e.line, e.col, "frame() cannot receive a piped target");
		return EVAL_ERROR~;
	}

	Vec3d pos = { 0, 0, 0 };
	Vec3d rot = { 0, 0, 0 };
	Vec3d scale = { 1, 1, 1 };
	sz p = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		if (arg.name.len == 0)
		{
			switch (p)
			{
				case 0: pos = self.expect_vec3(&v, arg.line, arg.col, "frame pos")!;
				case 1: rot = self.expect_vec3(&v, arg.line, arg.col, "frame rot")!;
				case 2:
					if (v.kind == NUMBER)
					{
						double s = self.expect_num(&v, arg.line, arg.col, "frame scale")!;
						scale = { s, s, s };
					}
					else
					{
						scale = self.expect_vec3(&v, arg.line, arg.col, "frame scale")!;
					}
				default:
					self.set_error(arg.line, arg.col, "frame() accepts at most 3 positional arguments (pos, rot, scale)");
					return EVAL_ERROR~;
			}
			p++;
		}
		else
		{
			switch (arg.name)
			{
				case "pos": case "move": case "origin":
					pos = self.expect_vec3(&v, arg.line, arg.col, "frame pos")!;
				case "rot":
					rot = self.expect_vec3(&v, arg.line, arg.col, "frame rot")!;
				case "scale":
					if (v.kind == NUMBER)
					{
						double s = self.expect_num(&v, arg.line, arg.col, "frame scale")!;
						scale = { s, s, s };
					}
					else
					{
						scale = self.expect_vec3(&v, arg.line, arg.col, "frame scale")!;
					}
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'frame'", arg.name);
					return EVAL_ERROR~;
			}
		}
	}

	Mat4d r = kmath::mat4d_rotate_euler_deg(rot);
	Value rec = val_record(self.ev.allocator, 6);
	rec.fields.push({ .key = dup_owned_str("pos", self.ev.allocator),     .val = val_vec3_tuple(pos, self.ev.allocator) });
	rec.fields.push({ .key = dup_owned_str("rot", self.ev.allocator),     .val = val_vec3_tuple(rot, self.ev.allocator) });
	rec.fields.push({ .key = dup_owned_str("scale", self.ev.allocator),   .val = val_vec3_tuple(scale, self.ev.allocator) });
	rec.fields.push({ .key = dup_owned_str("right", self.ev.allocator),   .val = val_vec3_tuple(r.mul_dir({ 1, 0, 0 }), self.ev.allocator) });
	rec.fields.push({ .key = dup_owned_str("up", self.ev.allocator),      .val = val_vec3_tuple(r.mul_dir({ 0, 1, 0 }), self.ev.allocator) });
	rec.fields.push({ .key = dup_owned_str("forward", self.ev.allocator), .val = val_vec3_tuple(r.mul_dir({ 0, 0, 1 }), self.ev.allocator) });
	return rec;
}

fn Vec3d apply_vec_xform(Vec3d v, bool is_point, bool inverse, Mat4d rot_m, Vec3d move, Vec3d scale) @local
{
	if (!is_point)
	{
		return inverse ? mat4d_mul_transpose_dir(rot_m, v) : rot_m.mul_dir(v);
	}
	if (inverse)
	{
		Vec3d unrot = mat4d_mul_transpose_dir(rot_m, v - move);
		return { unrot.x / scale.x, unrot.y / scale.y, unrot.z / scale.z };
	}
	Vec3d scaled = { v.x * scale.x, v.y * scale.y, v.z * scale.z };
	return rot_m.mul_dir(scaled) + move;
}

fn Value? EvalCtx.eval_xform_vec_builtin(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	String name = e.call.callee;
	bool is_point = (name == "xform_point");
	Value input;
	defer input.free();
	bool has_input = false;
	Vec3d move = { 0, 0, 0 };
	Vec3d rot = { 0, 0, 0 };
	Vec3d scale = { 1, 1, 1 };
	bool inverse = false;
	sz pos = 0;

	if (piped != null)
	{
		input = piped.clone(self.ev.allocator);
		has_input = true;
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
					input.free();
					input = v;
					v = {};
					has_input = true;
				case 1:
					rot = self.expect_vec3(&v, arg.line, arg.col, name)!;
				case 2:
					if (is_point)
					{
						move = self.expect_vec3(&v, arg.line, arg.col, name)!;
					}
					else
					{
						self.set_error(arg.line, arg.col, "xform_dir() accepts at most 2 positional arguments (dir, rot)");
						return EVAL_ERROR~;
					}
				default:
					self.set_errorf(arg.line, arg.col, "Too many positional arguments for '%s'", name);
					return EVAL_ERROR~;
			}
			pos++;
		}
		else
		{
			switch (arg.name)
			{
				case "pt": case "p": case "dir": case "v":
					input.free();
					input = v;
					v = {};
					has_input = true;
				case "rot":
					rot = self.expect_vec3(&v, arg.line, arg.col, name)!;
				case "move": case "pos":
					if (!is_point)
					{
						self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, name);
						return EVAL_ERROR~;
					}
					move = self.expect_vec3(&v, arg.line, arg.col, name)!;
				case "scale":
					if (!is_point)
					{
						self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, name);
						return EVAL_ERROR~;
					}
					if (v.kind == NUMBER)
					{
						double s = self.expect_num(&v, arg.line, arg.col, name)!;
						scale = { s, s, s };
					}
					else
					{
						scale = self.expect_vec3(&v, arg.line, arg.col, name)!;
					}
				case "frame":
					self.read_frame_record(&v, arg.line, arg.col, &move, &rot, &scale)!;
				case "inverse":
					inverse = self.expect_bool(&v, arg.line, arg.col, name)!;
				default:
					self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, name);
					return EVAL_ERROR~;
			}
		}
	}

	if (!has_input)
	{
		self.set_errorf(e.line, e.col, "%s() requires a 3-tuple or list of 3-tuples", name);
		return EVAL_ERROR~;
	}
	if (is_point && inverse && (math::abs(scale.x) <= 1e-12 || math::abs(scale.y) <= 1e-12 || math::abs(scale.z) <= 1e-12))
	{
		self.set_error(e.line, e.col, "xform_point(inverse=true) cannot invert a zero scale component");
		return EVAL_ERROR~;
	}

	Mat4d rot_m = kmath::mat4d_rotate_euler_deg(rot);
	if (input.kind == LIST)
	{
		sz n = input.elems != null ? input.elems.len() : 0;
		Value out = val_seq(LIST, self.ev.allocator, n);
		if (input.elems != null)
		{
			foreach (&el : *input.elems)
			{
				Vec3d pt = self.expect_vec3(el, e.line, e.col, name)!;
				out.elems.push(val_vec3_tuple(apply_vec_xform(pt, is_point, inverse, rot_m, move, scale), self.ev.allocator));
			}
		}
		return out;
	}
	Vec3d pt = self.expect_vec3(&input, e.line, e.col, name)!;
	return val_vec3_tuple(apply_vec_xform(pt, is_point, inverse, rot_m, move, scale), self.ev.allocator);
}

