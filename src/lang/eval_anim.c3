<*
 Declarative animation DSL evaluator for `.kiln`.

 Implements `anim` definitions (both expression and `{ ... }` declarative block forms),
 node and material motion presets (`spin`, `orbit`, `bob`, `sway`, `pulse`, `scroll_uv`,
 `flipbook`, `fade`, `pulse_emissive`, `cycle_color`), `keyframe`, `combine`/`+`, `| anim(...)`
 attachment on meshes/groups/materials, and the scene-level `clip(...)` directive.
*>
module kiln::lang;

import std::collections::list;
import std::math;
import kiln::kmath;
import kiln::mesh;

const int MAX_ANIM_SUBDIV_STEPS @local = 4096;

// --- Shared enum, axis, and comparison helpers ---

fn bool anim_defs_equal(mesh::AnimDef* a, mesh::AnimDef* b) @private
{
	if (a.name != b.name
		|| a.duration != b.duration
		|| a.loop != b.loop
		|| a.space != b.space
		|| a.is_flipbook != b.is_flipbook
		|| a.flipbook_cols != b.flipbook_cols
		|| a.flipbook_rows != b.flipbook_rows
		|| a.tracks.len() != b.tracks.len())
	{
		return false;
	}
	foreach (i, &ta : a.tracks)
	{
		mesh::AnimTrackDef* tb = b.tracks.get_ref(i);
		if (ta.kind != tb.kind
			|| ta.interp != tb.interp
			|| ta.ease != tb.ease
			|| ta.keys.len() != tb.keys.len())
		{
			return false;
		}
		foreach (k, ka : ta.keys)
		{
			mesh::AnimKeyframe kb = tb.keys[k];
			if (ka.time != kb.time) return false;
			for (sz c = 0; c < 4; c++)
			{
				if (ka.value[c] != kb.value[c]
					|| ka.in_tangent[c] != kb.in_tangent[c]
					|| ka.out_tangent[c] != kb.out_tangent[c])
				{
					return false;
				}
			}
		}
	}
	return true;
}

fn mesh::AnimEase? parse_anim_ease_str(String s, sz line, sz col, EvalCtx* ctx) @local => @pool()
{
	switch (s.to_lower_tcopy())
	{
		case "linear":                       return LINEAR;
		case "smooth":                       return SMOOTH;
		case "in_out": case "inout": case "ease_in_out": return IN_OUT;
		case "in":     case "ease_in":       return IN;
		case "out":    case "ease_out":      return OUT;
		case "step":                         return STEP;
		default:
			ctx.set_errorf(line, col, "Unknown ease mode '%s' (expected 'linear', 'smooth', 'in_out', 'in', 'out', or 'step')", s);
			return EVAL_ERROR~;
	}
}

fn mesh::AnimEase? EvalCtx.parse_anim_ease_arg(&self, Program* prog, ExprId eid, sz line, sz col) => @pool()
{
	DString word;
	word.tinit(32);
	self.parse_enum_word_arg(prog, eid, line, col, "ease", &word)!;
	return parse_anim_ease_str(word.str_view(), line, col, self);
}

fn mesh::AnimEase? EvalCtx.parse_anim_ease_val(&self, Value* v, sz line, sz col)
{
	if (v.kind != STRING)
	{
		self.set_error(line, col, "ease must be a string ('linear', 'smooth', 'in_out', 'in', 'out', or 'step')");
		return EVAL_ERROR~;
	}
	return parse_anim_ease_str(v.str, line, col, self);
}

fn mesh::AnimInterp? parse_anim_interp_str(String s, sz line, sz col, EvalCtx* ctx) @local => @pool()
{
	switch (s.to_lower_tcopy())
	{
		case "linear":                                     return LINEAR;
		case "step":                                       return STEP;
		case "cubic": case "cubicspline": case "cubic_spline": return CUBICSPLINE;
		default:
			ctx.set_errorf(line, col, "Unknown interp mode '%s' (expected 'linear', 'step', or 'cubic')", s);
			return EVAL_ERROR~;
	}
}

fn mesh::AnimInterp? EvalCtx.parse_anim_interp_arg(&self, Program* prog, ExprId eid, sz line, sz col) => @pool()
{
	DString word;
	word.tinit(32);
	self.parse_enum_word_arg(prog, eid, line, col, "interp", &word)!;
	return parse_anim_interp_str(word.str_view(), line, col, self);
}

fn mesh::AnimInterp? EvalCtx.parse_anim_interp_val(&self, Value* v, sz line, sz col)
{
	if (v.kind != STRING)
	{
		self.set_error(line, col, "interp must be a string ('linear', 'step', or 'cubic')");
		return EVAL_ERROR~;
	}
	return parse_anim_interp_str(v.str, line, col, self);
}

fn mesh::AnimSpace? parse_anim_space_str(String s, sz line, sz col, EvalCtx* ctx) @local => @pool()
{
	switch (s.to_lower_tcopy())
	{
		case "relative": return RELATIVE;
		case "absolute": return ABSOLUTE;
		default:
			ctx.set_errorf(line, col, "Unknown space mode '%s' (expected 'relative' or 'absolute')", s);
			return EVAL_ERROR~;
	}
}

fn mesh::AnimSpace? EvalCtx.parse_anim_space_arg(&self, Program* prog, ExprId eid, sz line, sz col) => @pool()
{
	DString word;
	word.tinit(32);
	self.parse_enum_word_arg(prog, eid, line, col, "space", &word)!;
	return parse_anim_space_str(word.str_view(), line, col, self);
}

fn mesh::AnimSpace? EvalCtx.parse_anim_space_val(&self, Value* v, sz line, sz col)
{
	if (v.kind != STRING)
	{
		self.set_error(line, col, "space must be a string ('relative' or 'absolute')");
		return EVAL_ERROR~;
	}
	return parse_anim_space_str(v.str, line, col, self);
}

fn Vec3d? try_named_axis_vec(String s) @local => @pool()
{
	switch (s.to_lower_tcopy())
	{
		case "x": case "+x": return (Vec3d){ 1.0, 0.0, 0.0 };
		case "-x":           return (Vec3d){ -1.0, 0.0, 0.0 };
		case "y": case "+y": return (Vec3d){ 0.0, 1.0, 0.0 };
		case "-y":           return (Vec3d){ 0.0, -1.0, 0.0 };
		case "z": case "+z": return (Vec3d){ 0.0, 0.0, 1.0 };
		case "-z":           return (Vec3d){ 0.0, 0.0, -1.0 };
		default:             return EVAL_ERROR~;
	}
}

fn Vec3d? EvalCtx.parse_anim_axis_vec(&self, Program* prog, ExprId eid, sz line, sz col, String fn_name)
{
	Expr arg = *prog.expr(eid);
	if (arg.kind == IDENT && !self.has_bound_ident(arg.name))
	{
		if (try v = try_named_axis_vec(arg.name)) return v;
	}
	Value val = self.eval_expr(prog, eid)!;
	defer val.free();

	Vec3d raw;
	if (val.kind == STRING)
	{
		if (try v = try_named_axis_vec(val.str)) return v;
		self.set_errorf(line, col, "%s() axis must be x, y, z, or a non-zero 3-tuple (ax, ay, az)", fn_name);
		return EVAL_ERROR~;
	}
	else if (arg.kind == IDENT && val.kind != TUPLE && val.kind != LIST)
	{
		if (try v = try_named_axis_vec(arg.name)) return v;
	}

	raw = self.expect_vec3(&val, line, col, string::tformat("%s axis", fn_name))!;
	double len = raw.length();
	if (!kmath::is_finite_vec3d(raw) || len <= 1e-9)
	{
		self.set_errorf(line, col, "%s() axis vector cannot be zero", fn_name);
		return EVAL_ERROR~;
	}
	return raw / len;
}

// --- Quaternion, easing, and orbit frame math helpers ---

fn float[4] axis_angle_quat(Vec3d unit_axis, double rad) @local @inline
{
	double half = rad * 0.5;
	double s = math::sin(half);
	double c = math::cos(half);
	return {
		(float)(unit_axis.x * s),
		(float)(unit_axis.y * s),
		(float)(unit_axis.z * s),
		(float)c,
	};
}

fn float[4] axis_angle_quat_tangent(Vec3d unit_axis, double rad, double dtheta_dt) @local @inline
{
	double half = rad * 0.5;
	double s = math::sin(half);
	double c = math::cos(half);
	double scale = 0.5 * dtheta_dt;
	return {
		(float)(unit_axis.x * c * scale),
		(float)(unit_axis.y * c * scale),
		(float)(unit_axis.z * c * scale),
		(float)(-s * scale),
	};
}

fn void align_quat_pair(float[4]* val, float[4]* tan, float[4] prev_val, bool has_prev) @local @inline
{
	if (!has_prev) return;
	float dot = prev_val[0] * (*val)[0] + prev_val[1] * (*val)[1]
		+ prev_val[2] * (*val)[2] + prev_val[3] * (*val)[3];
	if (dot < 0.0f)
	{
		for (sz c = 0; c < 4; c++)
		{
			(*val)[c] = -(*val)[c];
			(*tan)[c] = -(*tan)[c];
		}
	}
}

fn void eval_ease_scalar(mesh::AnimEase ease, double u, double* out_f, double* out_df) @local
{
	double s = math::clamp(u, 0.0, 1.0);
	switch (ease)
	{
		case LINEAR:
		case STEP:
			*out_f = s;
			*out_df = 1.0;
		case SMOOTH:
		case IN_OUT:
			*out_f = s * s * (3.0 - 2.0 * s);
			*out_df = 6.0 * s * (1.0 - s);
		case IN:
			*out_f = s * s;
			*out_df = 2.0 * s;
		case OUT:
			*out_f = s * (2.0 - s);
			*out_df = 2.0 * (1.0 - s);
	}
}

fn Vec4d quat_from_y_to_axis(Vec3d unit_axis) @local
{
	Vec3d up = { 0.0, 1.0, 0.0 };
	double dot = up.dot(unit_axis);
	if (dot > 0.9999999) return kmath::quat_identity();
	if (dot < -0.9999999) return { 1.0, 0.0, 0.0, 0.0 };
	Vec3d c = up.cross(unit_axis);
	return kmath::quat_norm({ c.x, c.y, c.z, 1.0 + dot });
}

fn float[4] quat_from_basis(Vec3d right, Vec3d up, Vec3d fwd) @local
{
	double m00 = right.x;
	double m10 = right.y;
	double m20 = right.z;
	double m01 = up.x;
	double m11 = up.y;
	double m21 = up.z;
	double m02 = fwd.x;
	double m12 = fwd.y;
	double m22 = fwd.z;

	double trace = m00 + m11 + m22;
	double qw;
	double qx;
	double qy;
	double qz;
	if (trace > 0.0)
	{
		double s = 2.0 * math::sqrt(trace + 1.0);
		qw = 0.25 * s;
		qx = (m21 - m12) / s;
		qy = (m02 - m20) / s;
		qz = (m10 - m01) / s;
	}
	else if (m00 > m11 && m00 > m22)
	{
		double s = 2.0 * math::sqrt(1.0 + m00 - m11 - m22);
		qw = (m21 - m12) / s;
		qx = 0.25 * s;
		qy = (m01 + m10) / s;
		qz = (m02 + m20) / s;
	}
	else if (m11 > m22)
	{
		double s = 2.0 * math::sqrt(1.0 + m11 - m00 - m22);
		qw = (m02 - m20) / s;
		qx = (m01 + m10) / s;
		qy = 0.25 * s;
		qz = (m12 + m21) / s;
	}
	else
	{
		double s = 2.0 * math::sqrt(1.0 + m22 - m00 - m11);
		qw = (m10 - m01) / s;
		qx = (m02 + m20) / s;
		qy = (m12 + m21) / s;
		qz = 0.25 * s;
	}

	Vec4d q = kmath::quat_norm({ qx, qy, qz, qw });
	return { (float)q.x, (float)q.y, (float)q.z, (float)q.w };
}

fn mesh::AnimEase resolve_track_ease(mesh::AnimEase ease, bool has_interp, mesh::AnimInterp interp) @local @inline
{
	if (!has_interp) return ease;
	switch (interp)
	{
		case STEP:   return STEP;
		case LINEAR: return LINEAR;
		case CUBICSPLINE:
			if (ease == LINEAR || ease == STEP) return SMOOTH;
			return ease;
	}
}

// --- Track keyframe parsing & builders (shared by `keyframe()` and `anim { ... }`) ---

struct RawEulerKey @local
{
	float time;
	Vec3d deg;
}

fn void sort_raw_euler_keys(RawEulerKey[] keys) @local
{
	for (sz i = 1; i < keys.len; i++)
	{
		RawEulerKey cur = keys[i];
		sz j = i;
		while (j > 0 && keys[j - 1].time > cur.time)
		{
			keys[j] = keys[j - 1];
			j--;
		}
		keys[j] = cur;
	}
}

fn void? EvalCtx.populate_rot_track_from_val(
	&self,
	mesh::AnimTrackDef* tr,
	Value* keys_val,
	mesh::AnimEase eff_ease,
	sz line,
	sz col,
	String fn_name,
	bool cyclic = false) => @pool()
{
	if ((keys_val.kind != LIST && keys_val.kind != TUPLE) || keys_val.elems == null || keys_val.elems.len() == 0)
	{
		self.set_errorf(line, col, "%s() 'rot' track requires a non-empty list of (time, (rx, ry, rz)) keyframes", fn_name);
		return EVAL_ERROR~;
	}

	List {RawEulerKey} raw;
	raw.tinit(keys_val.elems.len());
	foreach (&item : *keys_val.elems)
	{
		if ((item.kind != TUPLE && item.kind != LIST) || item.elems == null || item.elems.len() != 2)
		{
			self.set_errorf(line, col, "%s() 'rot' keyframes must be (time, (rx, ry, rz)) 2-tuples", fn_name);
			return EVAL_ERROR~;
		}
		double t = self.expect_num(item.elems.get_ref(0), line, col, string::tformat("%s rot key time", fn_name))!;
		if (t < 0.0)
		{
			self.set_errorf(line, col, "%s() keyframe time must be >= 0", fn_name);
			return EVAL_ERROR~;
		}
		Vec3d deg = self.expect_vec3(item.elems.get_ref(1), line, col, string::tformat("%s rot Euler degrees", fn_name))!;
		raw.push({ .time = (float)t, .deg = deg });
	}
	sort_raw_euler_keys(raw.array_view());

	List {mesh::AnimKeyframe} qkeys;
	qkeys.tinit(raw.len() + 4);
	Vec4f first_q = mesh::euler_deg_to_quat({ (float)raw[0].deg.x, (float)raw[0].deg.y, (float)raw[0].deg.z });
	qkeys.push({ .time = raw[0].time, .value = { first_q.x, first_q.y, first_q.z, first_q.w } });

	for (sz i = 1; i < raw.len(); i++)
	{
		RawEulerKey a = raw[i - 1];
		RawEulerKey b = raw[i];
		if (eff_ease != STEP && b.time > a.time)
		{
			Vec3d de = b.deg - a.deg;
			double max_d = math::max(math::abs(de.x), math::max(math::abs(de.y), math::abs(de.z)));
			// Split Euler steps > 120 deg so large spins slerp smoothly without cancelling.
			if (max_d > 120.0)
			{
				sz steps = (sz)math::ceil(max_d / 120.0);
				if (steps > MAX_ANIM_SUBDIV_STEPS)
				{
					self.set_errorf(line, col, "%s() rotation delta exceeds maximum subdivision limit", fn_name);
					return EVAL_ERROR~;
				}
				for (sz k = 1; k < steps; k++)
				{
					double u = (double)k / (double)steps;
					float t_sub = (float)((double)a.time + ((double)b.time - (double)a.time) * u);
					Vec3d deg_sub = a.deg + de * u;
					Vec4f q_sub = mesh::euler_deg_to_quat({ (float)deg_sub.x, (float)deg_sub.y, (float)deg_sub.z });
					qkeys.push({ .time = t_sub, .value = { q_sub.x, q_sub.y, q_sub.z, q_sub.w } });
				}
			}
		}
		Vec4f qb = mesh::euler_deg_to_quat({ (float)b.deg.x, (float)b.deg.y, (float)b.deg.z });
		qkeys.push({ .time = b.time, .value = { qb.x, qb.y, qb.z, qb.w } });
	}

	mesh::build_eased_track(tr, qkeys.array_view(), eff_ease, is_rot: true, cyclic: cyclic);
}

fn void? EvalCtx.populate_scalar_or_vec_track_from_val(
	&self,
	mesh::AnimTrackDef* tr,
	mesh::AnimTargetKind kind,
	String field_name,
	Value* keys_val,
	mesh::AnimEase eff_ease,
	sz line,
	sz col,
	String fn_name,
	bool cyclic = false) => @pool()
{
	if ((keys_val.kind != LIST && keys_val.kind != TUPLE) || keys_val.elems == null || keys_val.elems.len() == 0)
	{
		self.set_errorf(line, col, "%s() '%s' track requires a non-empty list of (time, value) keyframes", fn_name, field_name);
		return EVAL_ERROR~;
	}

	List {mesh::AnimKeyframe} raw;
	raw.tinit(keys_val.elems.len());
	foreach (&item : *keys_val.elems)
	{
		if ((item.kind != TUPLE && item.kind != LIST) || item.elems == null || item.elems.len() != 2)
		{
			self.set_errorf(line, col, "%s() '%s' keyframes must be (time, value) 2-tuples", fn_name, field_name);
			return EVAL_ERROR~;
		}
		double t = self.expect_num(item.elems.get_ref(0), line, col, string::tformat("%s %s key time", fn_name, field_name))!;
		if (t < 0.0)
		{
			self.set_errorf(line, col, "%s() keyframe time must be >= 0", fn_name);
			return EVAL_ERROR~;
		}
		Value* kv = item.elems.get_ref(1);
		float[4] payload = {};
		switch (kind)
		{
			case NODE_TRANSLATION:
				Vec3d p = self.expect_vec3(kv, line, col, string::tformat("%s pos value", fn_name))!;
				payload = { (float)p.x, (float)p.y, (float)p.z, 0.0f };
			case NODE_SCALE:
				if (kv.kind == NUMBER)
				{
					float s = (float)self.expect_num(kv, line, col, string::tformat("%s scale value", fn_name))!;
					payload = { s, s, s, 0.0f };
				}
				else
				{
					Vec3d sv = self.expect_vec3(kv, line, col, string::tformat("%s scale value", fn_name))!;
					payload = { (float)sv.x, (float)sv.y, (float)sv.z, 0.0f };
				}
			case MAT_UV_OFFSET:
				Vec2d uv = self.expect_vec2(kv, line, col, string::tformat("%s uv_offset value", fn_name))!;
				payload = { (float)uv.x, (float)uv.y, 0.0f, 0.0f };
			case MAT_UV_SCALE:
				Vec2d sc = self.parse_vec2_or_scalar(kv, line, col, string::tformat("%s uv_scale value", fn_name))!;
				payload = { (float)sc.x, (float)sc.y, 0.0f, 0.0f };
			case MAT_UV_ROTATION:
				double deg = self.expect_num(kv, line, col, string::tformat("%s uv_rot degrees", fn_name))!;
				payload = { (float)kmath::deg_to_rad(deg), 0.0f, 0.0f, 0.0f };
			case MAT_ALPHA:
				double a = self.expect_num(kv, line, col, string::tformat("%s alpha value", fn_name))!;
				payload = { (float)math::clamp(a, 0.0, 1.0), 0.0f, 0.0f, 0.0f };
			case MAT_BASE_COLOR:
				Vec4f c = self.expect_color(kv, line, col, string::tformat("%s color value", fn_name))!;
				payload = { c.x, c.y, c.z, c.w };
			case MAT_EMISSIVE_STRENGTH:
				double s = self.expect_num(kv, line, col, string::tformat("%s emissive strength", fn_name))!;
				if (s < 0.0)
				{
					self.set_errorf(line, col, "%s() emissive strength must be >= 0", fn_name);
					return EVAL_ERROR~;
				}
				payload = { (float)s, 0.0f, 0.0f, 0.0f };
			case MAT_EMISSIVE_COLOR:
				Vec4f ec = self.expect_color(kv, line, col, string::tformat("%s emissive_color value", fn_name))!;
				payload = { ec.x, ec.y, ec.z, 0.0f };
			case NODE_ROTATION:
				unreachable();
		}
		raw.push({ .time = (float)t, .value = payload });
	}

	mesh::build_eased_track(tr, raw.array_view(), eff_ease, is_rot: false, cyclic: cyclic);
}

struct AnimTrackSpec @local
{
	String field_name;
	mesh::AnimTargetKind kind;
}

const AnimTrackSpec[10] ANIM_TRACK_SPECS @local = {
	{ "pos",            NODE_TRANSLATION },
	{ "rot",            NODE_ROTATION },
	{ "scale",          NODE_SCALE },
	{ "uv_offset",      MAT_UV_OFFSET },
	{ "uv_scale",       MAT_UV_SCALE },
	{ "uv_rot",         MAT_UV_ROTATION },
	{ "color",          MAT_BASE_COLOR },
	{ "alpha",          MAT_ALPHA },
	{ "emissive",       MAT_EMISSIVE_STRENGTH },
	{ "emissive_color", MAT_EMISSIVE_COLOR },
};

fn int find_anim_track_spec(String name) @local
{
	foreach (i, spec : ANIM_TRACK_SPECS)
	{
		if (spec.field_name == name) return (int)i;
	}
	return -1;
}

fn mesh::AnimDef? EvalCtx.build_anim_def_from_track_vals(
	&self,
	Value*[10] track_vals,
	double duration,
	bool loop,
	mesh::AnimEase ease,
	bool has_interp,
	mesh::AnimInterp interp,
	mesh::AnimSpace space,
	sz line,
	sz col,
	String fn_name)
{
	if (duration < 0.0)
	{
		self.set_errorf(line, col, "%s() duration must be >= 0", fn_name);
		return EVAL_ERROR~;
	}

	mesh::AnimDef def;
	def.init(self.ev.allocator, "", (float)duration, loop, space);
	defer catch def.free();

	mesh::AnimEase eff_ease = resolve_track_ease(ease, has_interp, interp);

	foreach (i, spec : ANIM_TRACK_SPECS)
	{
		Value* tv = track_vals[i];
		if (tv == null) continue;

		mesh::AnimTrackDef tr;
		tr.init(self.ev.allocator, spec.kind);
		defer catch tr.free();

		if (spec.kind == NODE_ROTATION)
		{
			self.populate_rot_track_from_val(&tr, tv, eff_ease, line, col, fn_name, cyclic: loop)!;
		}
		else
		{
			self.populate_scalar_or_vec_track_from_val(&tr, spec.kind, spec.field_name, tv, eff_ease, line, col, fn_name, cyclic: loop)!;
		}
		def.add_track(tr);
	}

	if (def.tracks.len() == 0)
	{
		self.set_errorf(line, col, "%s() must define at least one track (pos, rot, scale, uv_offset, uv_scale, uv_rot, color, alpha, emissive, or emissive_color)", fn_name);
		return EVAL_ERROR~;
	}
	return def;
}

// --- `anim` declaration statement ---

fn mesh::AnimDef? EvalCtx.eval_anim_block(&self, Program* prog, Expr block_expr, String anim_name)
{
	self.push_scope();
	defer self.pop_scope();
	sz scope_idx = self.ev.scopes.len() - 1;

	StmtId[] stmts = prog.block_stmt_slice(block_expr.block.stmt_start, block_expr.block.stmt_count);
	foreach (sid : stmts)
	{
		Stmt st = *prog.stmt(sid);
		switch (st.kind)
		{
			case ASSIGN:
				// Allow bare enum keywords like `ease = in_out` or `space = relative` inside declarative anim blocks.
				if ((st.assign.name == "ease" || st.assign.name == "interp" || st.assign.name == "space")
					&& prog.expr(st.assign.value).kind == IDENT
					&& !self.has_bound_ident(prog.expr(st.assign.value).name))
				{
					Value sv = val_str(prog.expr(st.assign.value).name, self.ev.allocator);
					var_map_set(self.ev.scopes.get_ref(scope_idx), st.assign.name, sv);
					continue;
				}
				Value v = self.eval_expr(prog, st.assign.value)!;
				var_map_set(self.ev.scopes.get_ref(scope_idx), st.assign.name, v);
			case UNPACK_ASSIGN:
				String[] names = prog.ident_name_slice(st.unpack_assign.name_start, st.unpack_assign.name_count);
				Value v = self.eval_expr(prog, st.unpack_assign.value)!;
				defer v.free();
				self.unpack_into_scope(self.ev.scopes.get_ref(scope_idx), names, &v, st.line, st.col)!;
			case EXPR:
				Value v = self.eval_expr(prog, st.expr.value)!;
				v.free();
			default:
				self.set_error(st.line, st.col, "Unsupported statement inside 'anim' block");
				return EVAL_ERROR~;
		}
	}

	if (block_expr.block.result != NO_EXPR)
	{
		Value res = self.eval_expr(prog, block_expr.block.result)!;
		defer res.free();
		if (res.kind != ANIM_DEF || res.anim_def == null)
		{
			self.set_errorf(block_expr.line, block_expr.col, "'anim %s' block must evaluate to an animation definition or end with track assignments", anim_name);
			return EVAL_ERROR~;
		}
		mesh::AnimDef out = *res.anim_def;
		alloc::free(res.allocator, res.anim_def);
		res = {};
		return out;
	}

	VarMap* frame = self.ev.scopes.get_ref(scope_idx);
	double duration = 0.0;
	bool loop = true;
	mesh::AnimEase ease = LINEAR;
	bool has_interp = false;
	mesh::AnimInterp interp = LINEAR;
	mesh::AnimSpace space = RELATIVE;

	if (try v = frame.get_ref("duration")) duration = self.expect_num(v, block_expr.line, block_expr.col, "anim duration")!;
	if (try v = frame.get_ref("loop"))     loop = self.expect_bool(v, block_expr.line, block_expr.col, "anim loop")!;
	if (try v = frame.get_ref("ease"))     ease = self.parse_anim_ease_val(v, block_expr.line, block_expr.col)!;
	if (try v = frame.get_ref("interp"))
	{
		interp = self.parse_anim_interp_val(v, block_expr.line, block_expr.col)!;
		has_interp = true;
	}
	if (try v = frame.get_ref("space"))    space = self.parse_anim_space_val(v, block_expr.line, block_expr.col)!;

	Value*[10] track_vals;
	foreach (i, spec : ANIM_TRACK_SPECS)
	{
		if (try v = frame.get_ref(spec.field_name)) track_vals[i] = v;
	}

	return self.build_anim_def_from_track_vals(
		track_vals, duration, loop, ease, has_interp, interp, space,
		block_expr.line, block_expr.col, string::tformat("anim %s", anim_name)
	);
}

fn ExprId unwrap_anim_pipe_calls(Program* prog, ExprId root, List {ExprId}* pipe_calls) @local
{
	ExprId cur_id = root;
	while (true)
	{
		Expr* cur = prog.expr(cur_id);
		if (cur.kind != PIPE) break;
		pipe_calls.push(cur.pipe.right);
		cur_id = cur.pipe.left;
	}
	return cur_id;
}

<*
 Evaluate a top-level `anim <name> = <expr>` or `anim <name> { ... }` declaration,
 stamping `def.name` and binding the resulting `ANIM_DEF` in `self.ev.vars`.

 @param [&inout] self : "Evaluator context"
 @param [&inout] prog : "Program arena owning `stmt`"
 @param stmt : "AST `ANIM` statement"
 @return? EVAL_ERROR
*>
fn void? EvalCtx.eval_anim_stmt(&self, Program* prog, Stmt stmt) => @pool()
{
	List {ExprId} pipe_calls;
	pipe_calls.tinit(4);
	ExprId root_id = unwrap_anim_pipe_calls(prog, stmt.anim.value, &pipe_calls);
	Expr root_expr = *prog.expr(root_id);

	Value cur;
	defer cur.free();
	if (root_expr.kind == BLOCK)
	{
		mesh::AnimDef base_def = self.eval_anim_block(prog, root_expr, stmt.anim.name)!;
		cur = val_anim_def(base_def, self.ev.allocator);
		foreach_r (rhs_id : pipe_calls)
		{
			Expr rhs = *prog.expr(rhs_id);
			if (rhs.kind != CALL)
			{
				self.set_error(rhs.line, rhs.col, "Right side of '|' must be a function call");
				return EVAL_ERROR~;
			}
			Value next = self.eval_call(prog, rhs, &cur)!;
			cur.free();
			cur = next;
		}
	}
	else
	{
		cur = self.eval_expr(prog, stmt.anim.value)!;
	}

	if (cur.kind != ANIM_DEF || cur.anim_def == null)
	{
		self.set_error(stmt.line, stmt.col, "'anim' declaration requires an animation definition or '{ ... }' block");
		return EVAL_ERROR~;
	}
	mesh::AnimDef def = *cur.anim_def;
	alloc::free(cur.allocator, cur.anim_def);
	cur = {};
	defer catch def.free();

	if (def.name.len > 0) alloc::free(def.allocator, def.name);
	def.name = stmt.anim.name.copy(def.allocator);
	var_map_set(&self.ev.vars, stmt.anim.name, val_anim_def(def, self.ev.allocator));
}

// --- Builtin dispatcher ---

<*
 Evaluate a declarative animation builtin call (`spin`, `orbit`, `bob`, `sway`, `pulse`,
 `scroll_uv`, `flipbook`, `fade`, `pulse_emissive`, `cycle_color`, `keyframe`, `combine`,
 `anim`, or `clip`).

 @param [&inout] self : "Evaluator context"
 @param [&inout] prog : "Program arena"
 @param e : "Call AST expression"
 @param [in] args : "Evaluated call argument slice"
 @param piped : "Optional piped target value (`null` when unpiped)"
 @return "Resulting runtime `Value`"
 @return? EVAL_ERROR
*>
fn Value? EvalCtx.eval_anim_builtin(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	String name = e.call.callee;
	if (name == "anim") return self.eval_anim_attach(prog, e, args, piped);
	if (name == "combine") return self.eval_anim_combine(prog, e, args, piped);

	if (piped != null)
	{
		self.set_errorf(e.line, e.col, "'%s' cannot receive a piped target", name);
		return EVAL_ERROR~;
	}

	switch (name)
	{
		case "clip":           return self.eval_anim_clip_directive(prog, e, args);
		case "spin":           return self.eval_anim_spin(prog, e, args);
		case "orbit":          return self.eval_anim_orbit(prog, e, args);
		case "bob":            return self.eval_anim_bob(prog, e, args);
		case "sway":           return self.eval_anim_sway(prog, e, args);
		case "pulse":          return self.eval_anim_pulse(prog, e, args);
		case "scroll_uv":      return self.eval_anim_scroll_uv(prog, e, args);
		case "flipbook":       return self.eval_anim_flipbook_preset(prog, e, args);
		case "fade":           return self.eval_anim_fade(prog, e, args);
		case "pulse_emissive": return self.eval_anim_pulse_emissive(prog, e, args);
		case "cycle_color":    return self.eval_anim_cycle_color(prog, e, args);
		case "keyframe":       return self.eval_anim_keyframe(prog, e, args);
		default:               return EVAL_ERROR~;
	}
}

// --- Node motion presets ---

fn Value? EvalCtx.eval_anim_spin(&self, Program* prog, Expr e, CallArg[] args)
{
	Vec3d unit_axis = { 0.0, 1.0, 0.0 };
	double duration = 2.0;
	double rpm = 0.0;
	double deg = 360.0;
	bool has_deg = false;
	bool loop = true;
	mesh::AnimEase ease = LINEAR;
	bool has_interp = false;
	mesh::AnimInterp interp = LINEAR;
	String[*] pos_names = { "axis", "duration", "rpm", "deg", "loop", "ease" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "spin")!;
		switch (key)
		{
			case "axis":
				unit_axis = self.parse_anim_axis_vec(prog, arg.value, arg.line, arg.col, "spin")!;
			case "ease":
				ease = self.parse_anim_ease_arg(prog, arg.value, arg.line, arg.col)!;
			case "interp":
				interp = self.parse_anim_interp_arg(prog, arg.value, arg.line, arg.col)!;
				has_interp = true;
			default:
				Value v = self.eval_expr(prog, arg.value)!;
				defer v.free();
				switch (key)
				{
					case "duration": case "dur":
						duration = self.expect_num(&v, arg.line, arg.col, "spin duration")!;
					case "rpm":
						rpm = self.expect_num(&v, arg.line, arg.col, "spin rpm")!;
					case "deg": case "angle":
						deg = self.expect_num(&v, arg.line, arg.col, "spin deg")!;
						has_deg = true;
					case "loop":
						loop = self.expect_bool(&v, arg.line, arg.col, "spin loop")!;
					default:
						self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'spin'", arg.name);
						return EVAL_ERROR~;
				}
		}
	}

	if (rpm != 0.0)
	{
		duration = 60.0 / math::abs(rpm);
		if (!has_deg && rpm < 0.0) deg = -deg;
	}
	if (duration <= 0.0)
	{
		self.set_error(e.line, e.col, "spin() duration must be > 0");
		return EVAL_ERROR~;
	}

	mesh::AnimInterp eff_interp = LINEAR;
	if (has_interp)
	{
		eff_interp = interp;
	}
	else if (ease == STEP)
	{
		eff_interp = STEP;
	}
	else if (ease != LINEAR)
	{
		eff_interp = CUBICSPLINE;
	}

	double total_rad = kmath::deg_to_rad(deg);
	sz steps;
	if (deg == 0.0)
	{
		steps = 1;
	}
	else if (eff_interp == CUBICSPLINE)
	{
		steps = math::max((sz)math::ceil(math::abs(deg) / 45.0), (sz)2);
	}
	else
	{
		steps = math::max((sz)math::ceil(math::abs(deg) / 90.0), (sz)1);
	}
	if (steps > MAX_ANIM_SUBDIV_STEPS)
	{
		self.set_error(e.line, e.col, "spin() angle exceeds maximum subdivision limit");
		return EVAL_ERROR~;
	}

	mesh::AnimTrackDef tr;
	tr.init(self.ev.allocator, NODE_ROTATION, eff_interp, ease);
	defer catch tr.free();

	float[4] prev_q = { 0.0f, 0.0f, 0.0f, 1.0f };
	bool has_prev = false;
	for (sz i = 0; i <= steps; i++)
	{
		double u = (double)i / (double)steps;
		float t = (float)(u * duration);
		if (eff_interp == CUBICSPLINE)
		{
			double f;
			double df;
			eval_ease_scalar(ease, u, &f, &df);
			double theta = total_rad * f;
			double dtheta_dt = (total_rad / duration) * df;
			float[4] q = axis_angle_quat(unit_axis, theta);
			float[4] dq = axis_angle_quat_tangent(unit_axis, theta, dtheta_dt);
			align_quat_pair(&q, &dq, prev_q, has_prev);
			prev_q = q;
			has_prev = true;
			tr.add_cubic_key(t, dq, q, dq);
		}
		else
		{
			double theta = total_rad * u;
			float[4] q = axis_angle_quat(unit_axis, theta);
			float[4] zero_tan = {};
			align_quat_pair(&q, &zero_tan, prev_q, has_prev);
			prev_q = q;
			has_prev = true;
			tr.add_key(t, q);
		}
	}

	mesh::AnimDef def;
	def.init(self.ev.allocator, "", (float)duration, loop, RELATIVE);
	def.add_track(tr);
	return val_anim_def(def, self.ev.allocator);
}

fn Value? EvalCtx.eval_anim_orbit(&self, Program* prog, Expr e, CallArg[] args)
{
	double radius = 1.0;
	double rx = 0.0;
	double rz = 0.0;
	bool has_rx = false;
	bool has_rz = false;
	Vec3d unit_axis = { 0.0, 1.0, 0.0 };
	double duration = 6.0;
	double deg = 360.0;
	double tilt = 0.0;
	bool face_tangent = false;
	bool loop = true;
	mesh::AnimInterp interp = CUBICSPLINE;
	int steps = 0;
	String[*] pos_names = { "radius", "duration", "axis" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "orbit")!;
		switch (key)
		{
			case "axis":
				unit_axis = self.parse_anim_axis_vec(prog, arg.value, arg.line, arg.col, "orbit")!;
			case "interp":
				interp = self.parse_anim_interp_arg(prog, arg.value, arg.line, arg.col)!;
			default:
				Value v = self.eval_expr(prog, arg.value)!;
				defer v.free();
				switch (key)
				{
					case "radius": case "r":
						radius = self.expect_num(&v, arg.line, arg.col, "orbit radius")!;
					case "rx":
						rx = self.expect_num(&v, arg.line, arg.col, "orbit rx")!;
						has_rx = true;
					case "rz":
						rz = self.expect_num(&v, arg.line, arg.col, "orbit rz")!;
						has_rz = true;
					case "duration": case "dur":
						duration = self.expect_num(&v, arg.line, arg.col, "orbit duration")!;
					case "deg": case "angle":
						deg = self.expect_num(&v, arg.line, arg.col, "orbit deg")!;
					case "tilt":
						tilt = self.expect_num(&v, arg.line, arg.col, "orbit tilt")!;
					case "face_tangent":
						face_tangent = self.expect_bool(&v, arg.line, arg.col, "orbit face_tangent")!;
					case "loop":
						loop = self.expect_bool(&v, arg.line, arg.col, "orbit loop")!;
					case "steps":
						steps = self.expect_int(&v, arg.line, arg.col, "orbit steps")!;
						if (steps <= 0 || steps > MAX_ANIM_SUBDIV_STEPS)
						{
							self.set_errorf(arg.line, arg.col, "orbit() steps must be in 1..%d", MAX_ANIM_SUBDIV_STEPS);
							return EVAL_ERROR~;
						}
					default:
						self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'orbit'", arg.name);
						return EVAL_ERROR~;
				}
		}
	}

	if (!has_rx) rx = radius;
	if (!has_rz) rz = radius;
	if (rx <= 0.0 || rz <= 0.0)
	{
		self.set_error(e.line, e.col, "orbit() radii (radius, rx, rz) must be > 0");
		return EVAL_ERROR~;
	}
	if (duration <= 0.0)
	{
		self.set_error(e.line, e.col, "orbit() duration must be > 0");
		return EVAL_ERROR~;
	}

	sz n_steps;
	if (steps > 0)
	{
		n_steps = (sz)steps;
	}
	else if (interp == CUBICSPLINE)
	{
		n_steps = math::max((sz)math::ceil(math::abs(deg) / 45.0), (sz)1);
	}
	else
	{
		n_steps = math::max((sz)math::ceil(24.0 * math::abs(deg) / 360.0), (sz)1);
	}
	if (n_steps > MAX_ANIM_SUBDIV_STEPS)
	{
		self.set_error(e.line, e.col, "orbit() sweep exceeds maximum subdivision limit");
		return EVAL_ERROR~;
	}

	Vec4d tilt_q = kmath::quat_from_euler_deg({ tilt, 0.0, 0.0 });
	Vec4d axis_q = quat_from_y_to_axis(unit_axis);
	Vec4d frame_q = kmath::quat_norm(kmath::quat_mul(axis_q, tilt_q));
	Vec3d frame_up = kmath::vec3d_safe_norm(kmath::quat_rotate_vec3d(frame_q, { 0.0, 1.0, 0.0 }));

	double total_rad = kmath::deg_to_rad(deg);
	double dtheta_dt = total_rad / duration;

	mesh::AnimTrackDef pos_tr;
	pos_tr.init(self.ev.allocator, NODE_TRANSLATION, interp, interp == CUBICSPLINE ? SMOOTH : (interp == STEP ? STEP : LINEAR));
	defer catch pos_tr.free();

	for (sz i = 0; i <= n_steps; i++)
	{
		double u = (double)i / (double)n_steps;
		double theta = total_rad * u;
		float t = (float)(u * duration);
		Vec3d p_local = { rx * math::cos(theta), 0.0, rz * math::sin(theta) };
		Vec3d p_world = kmath::quat_rotate_vec3d(frame_q, p_local);
		if (interp == CUBICSPLINE)
		{
			Vec3d v_local = { -rx * math::sin(theta) * dtheta_dt, 0.0, rz * math::cos(theta) * dtheta_dt };
			Vec3d v_world = kmath::quat_rotate_vec3d(frame_q, v_local);
			pos_tr.add_cubic_key(
				t,
				{ (float)v_world.x, (float)v_world.y, (float)v_world.z, 0.0f },
				{ (float)p_world.x, (float)p_world.y, (float)p_world.z, 0.0f },
				{ (float)v_world.x, (float)v_world.y, (float)v_world.z, 0.0f }
			);
		}
		else
		{
			pos_tr.add_key(t, { (float)p_world.x, (float)p_world.y, (float)p_world.z, 0.0f });
		}
	}

	mesh::AnimDef def;
	def.init(self.ev.allocator, "", (float)duration, loop, RELATIVE);
	defer catch def.free();
	def.add_track(pos_tr);

	if (face_tangent && math::abs(deg) > 1e-6)
	{
		mesh::AnimInterp rot_interp = interp == STEP ? STEP : LINEAR;
		sz rot_steps = math::max(n_steps, (sz)math::ceil(math::abs(deg) / 45.0));
		if (rot_steps > MAX_ANIM_SUBDIV_STEPS) rot_steps = MAX_ANIM_SUBDIV_STEPS;

		mesh::AnimTrackDef rot_tr;
		rot_tr.init(self.ev.allocator, NODE_ROTATION, rot_interp, rot_interp == STEP ? STEP : LINEAR);
		defer catch rot_tr.free();

		float[4] prev_q = { 0.0f, 0.0f, 0.0f, 1.0f };
		bool has_prev = false;
		for (sz i = 0; i <= rot_steps; i++)
		{
			double u = (double)i / (double)rot_steps;
			double theta = total_rad * u;
			float t = (float)(u * duration);
			Vec3d v_local = { -rx * math::sin(theta) * dtheta_dt, 0.0, rz * math::cos(theta) * dtheta_dt };
			Vec3d fwd = kmath::vec3d_safe_norm(kmath::quat_rotate_vec3d(frame_q, v_local));
			Vec3d right = kmath::vec3d_safe_norm(frame_up.cross(fwd));
			Vec3d true_up = kmath::vec3d_safe_norm(fwd.cross(right));
			float[4] q = quat_from_basis(right, true_up, fwd);
			float[4] zero_tan = {};
			align_quat_pair(&q, &zero_tan, prev_q, has_prev);
			prev_q = q;
			has_prev = true;
			rot_tr.add_key(t, q);
		}
		def.add_track(rot_tr);
	}

	return val_anim_def(def, self.ev.allocator);
}

fn Value? EvalCtx.eval_anim_bob(&self, Program* prog, Expr e, CallArg[] args)
{
	double amp = 0.2;
	Vec3d unit_axis = { 0.0, 1.0, 0.0 };
	double duration = 2.0;
	bool symmetric = true;
	bool loop = true;
	mesh::AnimEase ease = SMOOTH;
	bool has_interp = false;
	mesh::AnimInterp interp = CUBICSPLINE;
	String[*] pos_names = { "amp", "axis", "duration", "symmetric", "loop", "ease" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "bob")!;
		switch (key)
		{
			case "axis":
				unit_axis = self.parse_anim_axis_vec(prog, arg.value, arg.line, arg.col, "bob")!;
			case "ease":
				ease = self.parse_anim_ease_arg(prog, arg.value, arg.line, arg.col)!;
			case "interp":
				interp = self.parse_anim_interp_arg(prog, arg.value, arg.line, arg.col)!;
				has_interp = true;
			default:
				Value v = self.eval_expr(prog, arg.value)!;
				defer v.free();
				switch (key)
				{
					case "amp": case "amplitude":
						amp = self.expect_num(&v, arg.line, arg.col, "bob amp")!;
					case "duration": case "dur":
						duration = self.expect_num(&v, arg.line, arg.col, "bob duration")!;
					case "symmetric":
						symmetric = self.expect_bool(&v, arg.line, arg.col, "bob symmetric")!;
					case "loop":
						loop = self.expect_bool(&v, arg.line, arg.col, "bob loop")!;
					default:
						self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'bob'", arg.name);
						return EVAL_ERROR~;
				}
		}
	}

	if (duration <= 0.0)
	{
		self.set_error(e.line, e.col, "bob() duration must be > 0");
		return EVAL_ERROR~;
	}

	mesh::AnimTrackDef tr;
	tr.init(self.ev.allocator, NODE_TRANSLATION);
	defer catch tr.free();

	if (has_interp && interp == LINEAR)
	{
		tr.interp = LINEAR;
		tr.ease = LINEAR;
		const sz SAMPLES = 16;
		for (sz i = 0; i <= SAMPLES; i++)
		{
			double u = (double)i / (double)SAMPLES;
			double d = symmetric
				? amp * math::sin(2.0 * math::PI * u)
				: amp * 0.5 * (1.0 - math::cos(2.0 * math::PI * u));
			Vec3d p = unit_axis * d;
			tr.add_key((float)(u * duration), { (float)p.x, (float)p.y, (float)p.z, 0.0f });
		}
	}
	else if ((has_interp && interp == STEP) || (!has_interp && (ease == STEP || ease == LINEAR)))
	{
		mesh::AnimEase mode = has_interp ? STEP : ease;
		tr.interp = mode == STEP ? STEP : LINEAR;
		tr.ease = mode;
		if (symmetric)
		{
			float[4] zero = {};
			Vec3d pos_hi = unit_axis * amp;
			Vec3d pos_lo = unit_axis * (-amp);
			tr.add_key(0.0f, zero);
			tr.add_key((float)(0.25 * duration), { (float)pos_hi.x, (float)pos_hi.y, (float)pos_hi.z, 0.0f });
			tr.add_key((float)(0.5 * duration), zero);
			tr.add_key((float)(0.75 * duration), { (float)pos_lo.x, (float)pos_lo.y, (float)pos_lo.z, 0.0f });
			tr.add_key((float)duration, zero);
		}
		else
		{
			float[4] zero = {};
			Vec3d pos_hi = unit_axis * amp;
			tr.add_key(0.0f, zero);
			tr.add_key((float)(0.5 * duration), { (float)pos_hi.x, (float)pos_hi.y, (float)pos_hi.z, 0.0f });
			tr.add_key((float)duration, zero);
		}
	}
	else
	{
		mesh::AnimEase eff_ease = resolve_track_ease(ease, has_interp, interp);
		tr.interp = CUBICSPLINE;
		tr.ease = eff_ease;
		if (symmetric)
		{
			double omega = (2.0 * math::PI) / duration;
			for (sz i = 0; i <= 4; i++)
			{
				double u = (double)i * 0.25;
				double ang = 2.0 * math::PI * u;
				Vec3d p = unit_axis * (amp * math::sin(ang));
				Vec3d v = unit_axis * (amp * omega * math::cos(ang));
				float[4] pf = { (float)p.x, (float)p.y, (float)p.z, 0.0f };
				float[4] vf = { (float)v.x, (float)v.y, (float)v.z, 0.0f };
				tr.add_cubic_key((float)(u * duration), vf, pf, vf);
			}
		}
		else
		{
			Vec3d pos_hi = unit_axis * amp;
			mesh::AnimKeyframe[3] raw = {
				{ .time = 0.0f },
				{ .time = (float)(0.5 * duration), .value = { (float)pos_hi.x, (float)pos_hi.y, (float)pos_hi.z, 0.0f } },
				{ .time = (float)duration },
			};
			mesh::build_eased_track(&tr, raw[..], eff_ease, is_rot: false);
		}
	}

	mesh::AnimDef def;
	def.init(self.ev.allocator, "", (float)duration, loop, RELATIVE);
	def.add_track(tr);
	return val_anim_def(def, self.ev.allocator);
}

fn Value? EvalCtx.eval_anim_sway(&self, Program* prog, Expr e, CallArg[] args)
{
	double angle = 15.0;
	Vec3d unit_axis = { 0.0, 0.0, 1.0 };
	double duration = 3.0;
	bool loop = true;
	mesh::AnimEase ease = SMOOTH;
	bool has_interp = false;
	mesh::AnimInterp interp = CUBICSPLINE;
	String[*] pos_names = { "angle", "axis", "duration", "loop", "ease" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "sway")!;
		switch (key)
		{
			case "axis":
				unit_axis = self.parse_anim_axis_vec(prog, arg.value, arg.line, arg.col, "sway")!;
			case "ease":
				ease = self.parse_anim_ease_arg(prog, arg.value, arg.line, arg.col)!;
			case "interp":
				interp = self.parse_anim_interp_arg(prog, arg.value, arg.line, arg.col)!;
				has_interp = true;
			default:
				Value v = self.eval_expr(prog, arg.value)!;
				defer v.free();
				switch (key)
				{
					case "angle": case "deg": case "amp":
						angle = self.expect_num(&v, arg.line, arg.col, "sway angle")!;
					case "duration": case "dur":
						duration = self.expect_num(&v, arg.line, arg.col, "sway duration")!;
					case "loop":
						loop = self.expect_bool(&v, arg.line, arg.col, "sway loop")!;
					default:
						self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sway'", arg.name);
						return EVAL_ERROR~;
				}
		}
	}

	if (duration <= 0.0)
	{
		self.set_error(e.line, e.col, "sway() duration must be > 0");
		return EVAL_ERROR~;
	}

	double amp_rad = kmath::deg_to_rad(angle);
	mesh::AnimTrackDef tr;
	tr.init(self.ev.allocator, NODE_ROTATION);
	defer catch tr.free();

	if (has_interp && interp == LINEAR)
	{
		tr.interp = LINEAR;
		tr.ease = LINEAR;
		sz sub = math::max((sz)16, (sz)math::ceil(math::abs(angle) / 45.0) * 4);
		if (sub > MAX_ANIM_SUBDIV_STEPS) sub = MAX_ANIM_SUBDIV_STEPS;
		float[4] prev_q = { 0.0f, 0.0f, 0.0f, 1.0f };
		bool has_prev = false;
		for (sz i = 0; i <= sub; i++)
		{
			double u = (double)i / (double)sub;
			double theta = amp_rad * math::sin(2.0 * math::PI * u);
			float[4] q = axis_angle_quat(unit_axis, theta);
			float[4] zero_tan = {};
			align_quat_pair(&q, &zero_tan, prev_q, has_prev);
			prev_q = q;
			has_prev = true;
			tr.add_key((float)(u * duration), q);
		}
	}
	else if ((has_interp && interp == STEP) || (!has_interp && (ease == STEP || ease == LINEAR)))
	{
		mesh::AnimEase mode = has_interp ? STEP : ease;
		tr.interp = mode == STEP ? STEP : LINEAR;
		tr.ease = mode;
		sz q_steps = math::max((sz)1, (sz)math::ceil(math::abs(angle) / 90.0));
		if (q_steps * 4 > MAX_ANIM_SUBDIV_STEPS) q_steps = MAX_ANIM_SUBDIV_STEPS / 4;
		double[5] key_angles = { 0.0, amp_rad, 0.0, -amp_rad, 0.0 };
		float[4] prev_q = { 0.0f, 0.0f, 0.0f, 1.0f };
		bool has_prev = false;
		sz total = 4 * q_steps;
		for (sz i = 0; i <= total; i++)
		{
			sz seg = i < total ? (i / q_steps) : 3;
			double local_u = i < total ? ((double)(i % q_steps) / (double)q_steps) : 1.0;
			double theta = key_angles[seg] + (key_angles[seg + 1] - key_angles[seg]) * local_u;
			float[4] q = axis_angle_quat(unit_axis, theta);
			float[4] zero_tan = {};
			align_quat_pair(&q, &zero_tan, prev_q, has_prev);
			prev_q = q;
			has_prev = true;
			tr.add_key((float)(((double)i / (double)total) * duration), q);
		}
	}
	else
	{
		mesh::AnimEase eff_ease = resolve_track_ease(ease, has_interp, interp);
		tr.interp = CUBICSPLINE;
		tr.ease = eff_ease;
		sz q_steps = math::max((sz)1, (sz)math::ceil(math::abs(angle) / 90.0));
		if (q_steps * 4 > MAX_ANIM_SUBDIV_STEPS) q_steps = MAX_ANIM_SUBDIV_STEPS / 4;
		sz total = 4 * q_steps;
		double omega = (2.0 * math::PI) / duration;
		float[4] prev_q = { 0.0f, 0.0f, 0.0f, 1.0f };
		bool has_prev = false;
		for (sz i = 0; i <= total; i++)
		{
			double u = (double)i / (double)total;
			double ang = 2.0 * math::PI * u;
			double theta = amp_rad * math::sin(ang);
			double dtheta_dt = amp_rad * omega * math::cos(ang);
			float[4] q = axis_angle_quat(unit_axis, theta);
			float[4] dq = axis_angle_quat_tangent(unit_axis, theta, dtheta_dt);
			align_quat_pair(&q, &dq, prev_q, has_prev);
			prev_q = q;
			has_prev = true;
			tr.add_cubic_key((float)(u * duration), dq, q, dq);
		}
	}

	mesh::AnimDef def;
	def.init(self.ev.allocator, "", (float)duration, loop, RELATIVE);
	def.add_track(tr);
	return val_anim_def(def, self.ev.allocator);
}

fn float[4] parse_scale_val_to_arr(Value* v, sz line, sz col, String fn_name, EvalCtx* ctx, bool* ok_out) @local
{
	*ok_out = false;
	if (v.kind == NUMBER)
	{
		double s;
		if (try sv = ctx.expect_num(v, line, col, string::tformat("%s scale", fn_name)))
		{
			s = sv;
			*ok_out = true;
			return { (float)s, (float)s, (float)s, 0.0f };
		}
		return {};
	}
	if (try sv = ctx.expect_vec3(v, line, col, string::tformat("%s scale", fn_name)))
	{
		*ok_out = true;
		return { (float)sv.x, (float)sv.y, (float)sv.z, 0.0f };
	}
	return {};
}

fn Value? EvalCtx.eval_anim_pulse(&self, Program* prog, Expr e, CallArg[] args)
{
	float[4] min_s = { 0.9f, 0.9f, 0.9f, 0.0f };
	float[4] max_s = { 1.1f, 1.1f, 1.1f, 0.0f };
	double duration = 1.5;
	bool loop = true;
	mesh::AnimEase ease = SMOOTH;
	bool has_interp = false;
	mesh::AnimInterp interp = CUBICSPLINE;
	String[*] pos_names = { "min", "max", "duration", "loop", "ease" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "pulse")!;
		switch (key)
		{
			case "ease":
				ease = self.parse_anim_ease_arg(prog, arg.value, arg.line, arg.col)!;
			case "interp":
				interp = self.parse_anim_interp_arg(prog, arg.value, arg.line, arg.col)!;
				has_interp = true;
			default:
				Value v = self.eval_expr(prog, arg.value)!;
				defer v.free();
				switch (key)
				{
					case "min":
						bool ok;
						min_s = parse_scale_val_to_arr(&v, arg.line, arg.col, "pulse", self, &ok);
						if (!ok) return EVAL_ERROR~;
					case "max":
						bool ok;
						max_s = parse_scale_val_to_arr(&v, arg.line, arg.col, "pulse", self, &ok);
						if (!ok) return EVAL_ERROR~;
					case "duration": case "dur":
						duration = self.expect_num(&v, arg.line, arg.col, "pulse duration")!;
					case "loop":
						loop = self.expect_bool(&v, arg.line, arg.col, "pulse loop")!;
					default:
						self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'pulse'", arg.name);
						return EVAL_ERROR~;
				}
		}
	}

	if (duration <= 0.0)
	{
		self.set_error(e.line, e.col, "pulse() duration must be > 0");
		return EVAL_ERROR~;
	}

	mesh::AnimTrackDef tr;
	tr.init(self.ev.allocator, NODE_SCALE);
	defer catch tr.free();

	if (has_interp && interp == LINEAR)
	{
		tr.interp = LINEAR;
		tr.ease = LINEAR;
		const sz SAMPLES = 16;
		for (sz i = 0; i <= SAMPLES; i++)
		{
			double u = (double)i / (double)SAMPLES;
			float w = (float)(0.5 * (1.0 - math::cos(2.0 * math::PI * u)));
			float[4] val = {
				min_s[0] + (max_s[0] - min_s[0]) * w,
				min_s[1] + (max_s[1] - min_s[1]) * w,
				min_s[2] + (max_s[2] - min_s[2]) * w,
				0.0f,
			};
			tr.add_key((float)(u * duration), val);
		}
	}
	else
	{
		mesh::AnimEase eff_ease = resolve_track_ease(ease, has_interp, interp);
		mesh::AnimKeyframe[3] raw = {
			{ .time = 0.0f, .value = min_s },
			{ .time = (float)(0.5 * duration), .value = max_s },
			{ .time = (float)duration, .value = min_s },
		};
		mesh::build_eased_track(&tr, raw[..], eff_ease, is_rot: false);
	}

	mesh::AnimDef def;
	def.init(self.ev.allocator, "", (float)duration, loop, RELATIVE);
	def.add_track(tr);
	return val_anim_def(def, self.ev.allocator);
}

// --- Material & VFX presets ---

fn Value? EvalCtx.eval_anim_scroll_uv(&self, Program* prog, Expr e, CallArg[] args)
{
	Vec2d delta = { 0.0, -1.0 };
	Vec2d speed = { 0.0, 0.0 };
	bool has_delta = false;
	bool has_speed = false;
	double duration = 1.0;
	bool loop = true;
	String[*] pos_names = { "delta", "speed", "duration", "loop" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "scroll_uv")!;
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "delta":
				delta = self.expect_vec2(&v, arg.line, arg.col, "scroll_uv delta")!;
				has_delta = true;
			case "speed":
				speed = self.expect_vec2(&v, arg.line, arg.col, "scroll_uv speed")!;
				has_speed = true;
			case "duration": case "dur":
				duration = self.expect_num(&v, arg.line, arg.col, "scroll_uv duration")!;
			case "loop":
				loop = self.expect_bool(&v, arg.line, arg.col, "scroll_uv loop")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'scroll_uv'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (duration <= 0.0)
	{
		self.set_error(e.line, e.col, "scroll_uv() duration must be > 0");
		return EVAL_ERROR~;
	}
	if (has_delta && has_speed)
	{
		self.set_error(e.line, e.col, "scroll_uv() accepts either 'delta' or 'speed', not both");
		return EVAL_ERROR~;
	}
	if (has_speed)
	{
		delta = { speed.x * duration, speed.y * duration };
	}

	mesh::AnimTrackDef tr;
	tr.init(self.ev.allocator, MAT_UV_OFFSET, LINEAR, LINEAR);
	tr.add_key(0.0f, { 0.0f, 0.0f, 0.0f, 0.0f });
	tr.add_key((float)duration, { (float)delta.x, (float)delta.y, 0.0f, 0.0f });

	mesh::AnimDef def;
	def.init(self.ev.allocator, "", (float)duration, loop, RELATIVE);
	def.add_track(tr);
	return val_anim_def(def, self.ev.allocator);
}

fn Value? EvalCtx.eval_anim_flipbook_preset(&self, Program* prog, Expr e, CallArg[] args)
{
	double duration = 1.0;
	int cols = 0;
	int rows = 0;
	bool loop = true;
	String[*] pos_names = { "duration", "cols", "rows", "loop" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "flipbook")!;
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "duration": case "dur":
				duration = self.expect_num(&v, arg.line, arg.col, "flipbook duration")!;
			case "cols":
				cols = self.expect_int(&v, arg.line, arg.col, "flipbook cols")!;
			case "rows":
				rows = self.expect_int(&v, arg.line, arg.col, "flipbook rows")!;
			case "loop":
				loop = self.expect_bool(&v, arg.line, arg.col, "flipbook loop")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'flipbook'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (duration <= 0.0)
	{
		self.set_error(e.line, e.col, "flipbook() duration must be > 0");
		return EVAL_ERROR~;
	}
	bool both_zero = (cols == 0 && rows == 0);
	bool both_valid = (cols >= 1 && cols <= 64 && rows >= 1 && rows <= 64);
	if (!both_zero && !both_valid)
	{
		self.set_error(e.line, e.col, "flipbook() cols and rows must both be 0 (auto-infer) or in 1..64");
		return EVAL_ERROR~;
	}

	mesh::AnimDef def;
	def.init(self.ev.allocator, "", (float)duration, loop, RELATIVE);
	def.is_flipbook = true;
	def.flipbook_cols = cols;
	def.flipbook_rows = rows;
	return val_anim_def(def, self.ev.allocator);
}

fn Value? EvalCtx.eval_anim_fade(&self, Program* prog, Expr e, CallArg[] args)
{
	double from_a = 1.0;
	double to_a = 0.0;
	double duration = 1.0;
	double hold = 0.0;
	bool loop = false;
	mesh::AnimEase ease = LINEAR;
	bool has_interp = false;
	mesh::AnimInterp interp = LINEAR;
	String[*] pos_names = { "from", "to", "duration", "hold", "loop", "ease" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "fade")!;
		switch (key)
		{
			case "ease":
				ease = self.parse_anim_ease_arg(prog, arg.value, arg.line, arg.col)!;
			case "interp":
				interp = self.parse_anim_interp_arg(prog, arg.value, arg.line, arg.col)!;
				has_interp = true;
			default:
				Value v = self.eval_expr(prog, arg.value)!;
				defer v.free();
				switch (key)
				{
					case "from":
						from_a = self.expect_num(&v, arg.line, arg.col, "fade from")!;
					case "to":
						to_a = self.expect_num(&v, arg.line, arg.col, "fade to")!;
					case "duration": case "dur":
						duration = self.expect_num(&v, arg.line, arg.col, "fade duration")!;
					case "hold":
						hold = self.expect_num(&v, arg.line, arg.col, "fade hold")!;
					case "loop":
						loop = self.expect_bool(&v, arg.line, arg.col, "fade loop")!;
					default:
						self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'fade'", arg.name);
						return EVAL_ERROR~;
				}
		}
	}

	if (duration <= 0.0)
	{
		self.set_error(e.line, e.col, "fade() duration must be > 0");
		return EVAL_ERROR~;
	}
	if (hold < 0.0 || hold >= duration)
	{
		self.set_error(e.line, e.col, "fade() hold must be in [0, duration)");
		return EVAL_ERROR~;
	}

	float a0 = (float)math::clamp(from_a, 0.0, 1.0);
	float a1 = (float)math::clamp(to_a, 0.0, 1.0);
	mesh::AnimEase eff_ease = resolve_track_ease(ease, has_interp, interp);

	mesh::AnimTrackDef tr;
	tr.init(self.ev.allocator, MAT_ALPHA);
	defer catch tr.free();

	if (hold > 0.0)
	{
		mesh::AnimKeyframe[3] raw = {
			{ .time = 0.0f, .value = { a0, 0.0f, 0.0f, 0.0f } },
			{ .time = (float)hold, .value = { a0, 0.0f, 0.0f, 0.0f } },
			{ .time = (float)duration, .value = { a1, 0.0f, 0.0f, 0.0f } },
		};
		mesh::build_eased_track(&tr, raw[..], eff_ease, is_rot: false);
	}
	else
	{
		mesh::AnimKeyframe[2] raw = {
			{ .time = 0.0f, .value = { a0, 0.0f, 0.0f, 0.0f } },
			{ .time = (float)duration, .value = { a1, 0.0f, 0.0f, 0.0f } },
		};
		mesh::build_eased_track(&tr, raw[..], eff_ease, is_rot: false);
	}

	mesh::AnimDef def;
	def.init(self.ev.allocator, "", (float)duration, loop, RELATIVE);
	def.add_track(tr);
	return val_anim_def(def, self.ev.allocator);
}

fn Value? EvalCtx.eval_anim_pulse_emissive(&self, Program* prog, Expr e, CallArg[] args)
{
	double min_e = 1.0;
	double max_e = 4.0;
	double duration = 1.5;
	bool loop = true;
	mesh::AnimEase ease = SMOOTH;
	bool has_interp = false;
	mesh::AnimInterp interp = CUBICSPLINE;
	String[*] pos_names = { "min", "max", "duration", "loop", "ease" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "pulse_emissive")!;
		switch (key)
		{
			case "ease":
				ease = self.parse_anim_ease_arg(prog, arg.value, arg.line, arg.col)!;
			case "interp":
				interp = self.parse_anim_interp_arg(prog, arg.value, arg.line, arg.col)!;
				has_interp = true;
			default:
				Value v = self.eval_expr(prog, arg.value)!;
				defer v.free();
				switch (key)
				{
					case "min":
						min_e = self.expect_num(&v, arg.line, arg.col, "pulse_emissive min")!;
					case "max":
						max_e = self.expect_num(&v, arg.line, arg.col, "pulse_emissive max")!;
					case "duration": case "dur":
						duration = self.expect_num(&v, arg.line, arg.col, "pulse_emissive duration")!;
					case "loop":
						loop = self.expect_bool(&v, arg.line, arg.col, "pulse_emissive loop")!;
					default:
						self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'pulse_emissive'", arg.name);
						return EVAL_ERROR~;
				}
		}
	}

	if (min_e < 0.0 || max_e < 0.0)
	{
		self.set_error(e.line, e.col, "pulse_emissive() min and max must be >= 0");
		return EVAL_ERROR~;
	}
	if (duration <= 0.0)
	{
		self.set_error(e.line, e.col, "pulse_emissive() duration must be > 0");
		return EVAL_ERROR~;
	}

	mesh::AnimTrackDef tr;
	tr.init(self.ev.allocator, MAT_EMISSIVE_STRENGTH);
	defer catch tr.free();

	if (has_interp && interp == LINEAR)
	{
		tr.interp = LINEAR;
		tr.ease = LINEAR;
		const sz SAMPLES = 16;
		for (sz i = 0; i <= SAMPLES; i++)
		{
			double u = (double)i / (double)SAMPLES;
			double w = 0.5 * (1.0 - math::cos(2.0 * math::PI * u));
			float val = (float)(min_e + (max_e - min_e) * w);
			tr.add_key((float)(u * duration), { val, 0.0f, 0.0f, 0.0f });
		}
	}
	else
	{
		mesh::AnimEase eff_ease = resolve_track_ease(ease, has_interp, interp);
		mesh::AnimKeyframe[3] raw = {
			{ .time = 0.0f, .value = { (float)min_e, 0.0f, 0.0f, 0.0f } },
			{ .time = (float)(0.5 * duration), .value = { (float)max_e, 0.0f, 0.0f, 0.0f } },
			{ .time = (float)duration, .value = { (float)min_e, 0.0f, 0.0f, 0.0f } },
		};
		mesh::build_eased_track(&tr, raw[..], eff_ease, is_rot: false);
	}

	mesh::AnimDef def;
	def.init(self.ev.allocator, "", (float)duration, loop, RELATIVE);
	def.add_track(tr);
	return val_anim_def(def, self.ev.allocator);
}

fn Value? EvalCtx.eval_anim_cycle_color(&self, Program* prog, Expr e, CallArg[] args) => @pool()
{
	Value colors_val;
	defer colors_val.free();
	bool has_colors = false;
	double duration = 2.0;
	bool emissive = false;
	bool loop = true;
	mesh::AnimEase ease = LINEAR;
	bool has_interp = false;
	mesh::AnimInterp interp = LINEAR;
	String[*] pos_names = { "colors", "duration", "emissive", "loop", "ease" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "cycle_color")!;
		switch (key)
		{
			case "ease":
				ease = self.parse_anim_ease_arg(prog, arg.value, arg.line, arg.col)!;
			case "interp":
				interp = self.parse_anim_interp_arg(prog, arg.value, arg.line, arg.col)!;
				has_interp = true;
			default:
				Value v = self.eval_expr(prog, arg.value)!;
				defer v.free();
				switch (key)
				{
					case "colors":
						colors_val.free();
						colors_val = v;
						v = {};
						has_colors = true;
					case "duration": case "dur":
						duration = self.expect_num(&v, arg.line, arg.col, "cycle_color duration")!;
					case "emissive":
						emissive = self.expect_bool(&v, arg.line, arg.col, "cycle_color emissive")!;
					case "loop":
						loop = self.expect_bool(&v, arg.line, arg.col, "cycle_color loop")!;
					default:
						self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'cycle_color'", arg.name);
						return EVAL_ERROR~;
				}
		}
	}

	if (!has_colors || (colors_val.kind != LIST && colors_val.kind != TUPLE)
		|| colors_val.elems == null || colors_val.elems.len() < 2)
	{
		self.set_error(e.line, e.col, "cycle_color() requires a list of at least 2 colors");
		return EVAL_ERROR~;
	}
	if (duration <= 0.0)
	{
		self.set_error(e.line, e.col, "cycle_color() duration must be > 0");
		return EVAL_ERROR~;
	}

	sz n = colors_val.elems.len();
	List {mesh::AnimKeyframe} raw;
	raw.tinit(n);
	for (sz i = 0; i < n; i++)
	{
		Vec4f c = self.expect_color(colors_val.elems.get_ref(i), e.line, e.col, "cycle_color entry")!;
		float t = i + 1 == n ? (float)duration : (float)((double)i * duration / (double)(n - 1));
		float[4] payload = emissive ? (float[4]){ c.x, c.y, c.z, 0.0f } : (float[4]){ c.x, c.y, c.z, c.w };
		raw.push({ .time = t, .value = payload });
	}

	mesh::AnimTargetKind kind = emissive ? MAT_EMISSIVE_COLOR : MAT_BASE_COLOR;
	mesh::AnimEase eff_ease = resolve_track_ease(ease, has_interp, interp);
	mesh::AnimTrackDef tr;
	tr.init(self.ev.allocator, kind);
	defer catch tr.free();
	mesh::build_eased_track(&tr, raw.array_view(), eff_ease, is_rot: false);

	mesh::AnimDef def;
	def.init(self.ev.allocator, "", (float)duration, loop, RELATIVE);
	def.add_track(tr);
	return val_anim_def(def, self.ev.allocator);
}

// --- General keyframe builder & composition ---

fn Value? EvalCtx.eval_anim_keyframe(&self, Program* prog, Expr e, CallArg[] args)
{
	double duration = 0.0;
	bool loop = true;
	mesh::AnimEase ease = LINEAR;
	bool has_interp = false;
	mesh::AnimInterp interp = LINEAR;
	mesh::AnimSpace space = RELATIVE;
	Value[10] track_storage;
	defer
	{
		foreach (&tv : track_storage) tv.free();
	}
	Value*[10] track_ptrs;

	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			self.set_error(arg.line, arg.col, "keyframe() only accepts keyword arguments");
			return EVAL_ERROR~;
		}
		int spec_idx = find_anim_track_spec(arg.name);
		if (spec_idx >= 0)
		{
			Value v = self.eval_expr(prog, arg.value)!;
			track_storage[spec_idx].free();
			track_storage[spec_idx] = v;
			track_ptrs[spec_idx] = &track_storage[spec_idx];
			continue;
		}
		switch (arg.name)
		{
			case "ease":
				ease = self.parse_anim_ease_arg(prog, arg.value, arg.line, arg.col)!;
			case "interp":
				interp = self.parse_anim_interp_arg(prog, arg.value, arg.line, arg.col)!;
				has_interp = true;
			case "space":
				space = self.parse_anim_space_arg(prog, arg.value, arg.line, arg.col)!;
			case "duration": case "dur":
				Value v = self.eval_expr(prog, arg.value)!;
				defer v.free();
				duration = self.expect_num(&v, arg.line, arg.col, "keyframe duration")!;
			case "loop":
				Value v = self.eval_expr(prog, arg.value)!;
				defer v.free();
				loop = self.expect_bool(&v, arg.line, arg.col, "keyframe loop")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'keyframe'", arg.name);
				return EVAL_ERROR~;
		}
	}

	mesh::AnimDef def = self.build_anim_def_from_track_vals(
		track_ptrs, duration, loop, ease, has_interp, interp, space,
		e.line, e.col, "keyframe"
	)!;
	return val_anim_def(def, self.ev.allocator);
}

<*
 Merge multiple `ANIM_DEF` values into one combined `AnimDef`, rejecting duplicate track kinds
 or duplicate flipbooks.

 @param [&inout] self : "Evaluator context"
 @param [in] defs : "Array of `Value*` pointers (each must be `ANIM_DEF`)"
 @param line : "Source line for diagnostics"
 @param col : "Source column for diagnostics"
 @param op_name : "Caller label (`\"+\"` or `\"combine\"`) for diagnostics"
 @return "Combined `Value(ANIM_DEF)`"
 @return? EVAL_ERROR
*>
fn Value? EvalCtx.combine_anim_values(&self, Value*[] defs, sz line, sz col, String op_name)
{
	if (defs.len == 0)
	{
		self.set_errorf(line, col, "%s requires at least one animation", op_name);
		return EVAL_ERROR~;
	}

	mesh::AnimDef out;
	out.init(self.ev.allocator, "", 0.0f, false, RELATIVE);
	defer catch out.free();

	float max_dur = 0.0f;
	bool any_loop = false;
	bool seen_flipbook = false;
	bool has_space = false;

	foreach (dv : defs)
	{
		if (dv.kind != ANIM_DEF || dv.anim_def == null)
		{
			self.set_errorf(line, col, "%s expects animation definitions", op_name);
			return EVAL_ERROR~;
		}
		mesh::AnimDef* src = dv.anim_def;
		if (!has_space)
		{
			out.space = src.space;
			has_space = true;
		}

		if (src.is_flipbook)
		{
			if (seen_flipbook)
			{
				self.set_errorf(line, col, "%s: cannot combine multiple flipbook animations", op_name);
				return EVAL_ERROR~;
			}
			if (out.has_track_kind(MAT_UV_OFFSET))
			{
				self.set_errorf(line, col, "%s: cannot combine flipbook with a uv_offset track (both drive MAT_UV_OFFSET)", op_name);
				return EVAL_ERROR~;
			}
			out.is_flipbook = true;
			out.flipbook_cols = src.flipbook_cols;
			out.flipbook_rows = src.flipbook_rows;
			seen_flipbook = true;
		}

		foreach (&tr : src.tracks)
		{
			if (out.has_track_kind(tr.kind))
			{
				self.set_errorf(line, col, "%s: duplicate animation track kind (both animations drive the same property)", op_name);
				return EVAL_ERROR~;
			}
			if (seen_flipbook && tr.kind == MAT_UV_OFFSET)
			{
				self.set_errorf(line, col, "%s: cannot combine flipbook with a uv_offset track (both drive MAT_UV_OFFSET)", op_name);
				return EVAL_ERROR~;
			}
			out.add_track(tr.clone(self.ev.allocator));
		}

		float d = src.effective_duration();
		if (d > max_dur) max_dur = d;
		if (src.loop) any_loop = true;
	}

	out.duration = max_dur;
	out.loop = any_loop;
	return val_anim_def(out, self.ev.allocator);
}

fn Value? EvalCtx.eval_anim_combine(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	self.reject_kwargs(args, "combine")!;

	List {Value} owned_vals;
	owned_vals.tinit(args.len + 4);
	defer
	{
		foreach (&v : owned_vals) v.free();
	}

	if (piped != null)
	{
		if (piped.kind != ANIM_DEF)
		{
			self.set_error(e.line, e.col, "combine() piped input must be an animation definition");
			return EVAL_ERROR~;
		}
		owned_vals.push(piped.clone(self.ev.allocator));
	}

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		if (v.kind == LIST || v.kind == TUPLE)
		{
			defer v.free();
			if (v.elems != null)
			{
				foreach (&el : *v.elems)
				{
					if (el.kind != ANIM_DEF)
					{
						self.set_error(arg.line, arg.col, "combine() list elements must be animation definitions");
						return EVAL_ERROR~;
					}
					owned_vals.push(el.clone(self.ev.allocator));
				}
			}
		}
		else if (v.kind == ANIM_DEF)
		{
			owned_vals.push(v);
		}
		else
		{
			v.free();
			self.set_error(arg.line, arg.col, "combine() arguments must be animation definitions or lists of animations");
			return EVAL_ERROR~;
		}
	}

	if (owned_vals.len() == 0)
	{
		self.set_error(e.line, e.col, "combine() requires at least one animation");
		return EVAL_ERROR~;
	}

	List {Value*} ptrs;
	ptrs.tinit(owned_vals.len());
	foreach (&v : owned_vals) ptrs.push(v);
	return self.combine_anim_values(ptrs.array_view(), e.line, e.col, "combine()");
}

// --- Attachment `anim(...)` and scene `clip(...)` directive ---

fn Value? EvalCtx.apply_anim_binding(&self, Program* prog, Expr e, Value* target, CallArg[] rest)
{
	Value anim_val;
	defer anim_val.free();
	bool has_anim = false;
	String clip_str = "";
	bool has_clip = false;
	double phase = 0.0;
	double speed = 1.0;
	double delay = 0.0;
	bool has_pivot = false;
	PivotMode pivot_mode = ORIGIN;
	Vec3d pivot_custom = { 0, 0, 0 };
	bool has_space = false;
	mesh::AnimSpace space_override = RELATIVE;
	bool has_loop = false;
	bool loop_override = true;
	String joint_name = "";

	String[*] pos_names = { "anim", "clip", "phase", "speed", "delay" };
	sz pos = 0;

	if (target.kind == SKELETON)
	{
		if (rest.len > 0 && rest[0].name.len == 0)
		{
			Value jv = self.eval_expr(prog, rest[0].value)!;
			defer jv.free();
			if (jv.kind != STRING || jv.str.len == 0)
			{
				self.set_error(rest[0].line, rest[0].col, "anim() on a skeleton requires a joint name string");
				return EVAL_ERROR~;
			}
			joint_name = jv.str.tcopy();
			rest = rest[1..];
		}
	}

	foreach (arg : rest)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "anim")!;
		switch (key)
		{
			case "pivot":
				self.parse_pivot_arg(prog, arg.value, arg.line, arg.col, &pivot_mode, &pivot_custom)!;
				has_pivot = true;
			case "space":
				space_override = self.parse_anim_space_arg(prog, arg.value, arg.line, arg.col)!;
				has_space = true;
			default:
				Value v = self.eval_expr(prog, arg.value)!;
				defer v.free();
				switch (key)
				{
					case "joint":
						if (v.kind != STRING || v.str.len == 0)
						{
							self.set_error(arg.line, arg.col, "anim() joint must be a non-empty string");
							return EVAL_ERROR~;
						}
						joint_name = v.str.tcopy();
					case "anim": case "def": case "anim_def":
						if (v.kind != ANIM_DEF || v.anim_def == null)
						{
							self.set_error(arg.line, arg.col, "anim() animation argument must be an animation definition");
							return EVAL_ERROR~;
						}
						anim_val.free();
						anim_val = v;
						v = {};
						has_anim = true;
					case "clip":
						if (v.kind != STRING)
						{
							self.set_error(arg.line, arg.col, "anim() clip must be a string");
							return EVAL_ERROR~;
						}
						clip_str = v.str.tcopy();
						has_clip = true;
					case "phase":
						phase = self.expect_num(&v, arg.line, arg.col, "anim phase")!;
					case "speed":
						speed = self.expect_num(&v, arg.line, arg.col, "anim speed")!;
					case "delay":
						delay = self.expect_num(&v, arg.line, arg.col, "anim delay")!;
					case "loop":
						loop_override = self.expect_bool(&v, arg.line, arg.col, "anim loop")!;
						has_loop = true;
					default:
						self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'anim'", arg.name);
						return EVAL_ERROR~;
				}
		}
	}

	if (!has_anim)
	{
		self.set_error(e.line, e.col, "anim() requires an animation definition argument");
		return EVAL_ERROR~;
	}
	if (speed <= 0.0)
	{
		self.set_error(e.line, e.col, "anim() speed must be > 0");
		return EVAL_ERROR~;
	}
	if (delay < 0.0)
	{
		self.set_error(e.line, e.col, "anim() delay must be >= 0");
		return EVAL_ERROR~;
	}
	if (has_clip && clip_str.len == 0)
	{
		self.set_error(e.line, e.col, "anim() clip name cannot be empty");
		return EVAL_ERROR~;
	}

	mesh::AnimDef* def = anim_val.anim_def;
	if (def.tracks.len() == 0 && !def.is_flipbook)
	{
		self.set_error(e.line, e.col, "anim(): animation definition has no tracks");
		return EVAL_ERROR~;
	}

	bool has_node = def.has_node_tracks();
	bool has_mat = def.has_material_tracks();
	if (target.kind == MESH || target.kind == GROUP || target.kind == INSTANCES
		|| target.kind == LIGHT || target.kind == CAMERA || target.kind == SOCKET
		|| target.kind == SKELETON)
	{
		if (target.kind == SKELETON)
		{
			if (joint_name.len == 0)
			{
				self.set_error(e.line, e.col, "anim() on a skeleton requires a joint name (e.g. skel | anim('forearm_L', sway(...)))");
				return EVAL_ERROR~;
			}
			if (!@ok(target.skeleton.find_joint(joint_name)))
			{
				self.set_errorf(e.line, e.col, "anim() unknown joint '%s'", joint_name);
				return EVAL_ERROR~;
			}
		}
		if (!has_node)
		{
			self.set_error(e.line, e.col, "anim(): animation has only material tracks and cannot be attached to a scene node (attach it to a material instead)");
			return EVAL_ERROR~;
		}
		if (has_mat)
		{
			String msg = "animation attached to mesh also contains material tracks (prefer attaching material animations directly to the material)";
			if (target.kind == GROUP) msg = "animation attached to group contains material tracks that will be ignored (attach material animations to a material instead)";
			if (target.kind == INSTANCES) msg = "animation attached to instance set contains material tracks that will be ignored (attach material animations to a material instead)";
			if (target.kind == LIGHT) msg = "animation attached to light contains material tracks that will be ignored (attach material animations to a material instead)";
			if (target.kind == CAMERA) msg = "animation attached to camera contains material tracks that will be ignored (attach material animations to a material instead)";
			if (target.kind == SOCKET) msg = "animation attached to socket contains material tracks that will be ignored (attach material animations to a material instead)";
			self.res.warnings.push(string::format(self.ev.allocator, "%s", msg));
		}
	}
	else if (target.kind == MATERIAL)
	{
		if (!has_mat)
		{
			self.set_error(e.line, e.col, "anim(): animation has only node transform tracks and cannot be attached to a material");
			return EVAL_ERROR~;
		}
		if (has_node)
		{
			self.res.warnings.push(string::format(
				self.ev.allocator,
				"animation attached to material contains node transform tracks that will be ignored"
			));
		}
	}

	if (has_pivot)
	{
		if (target.kind != MESH)
		{
			self.set_error(e.line, e.col, "anim() 'pivot' option is only supported on mesh targets");
			return EVAL_ERROR~;
		}
		mesh::op_set_pivot(target.mesh, pivot_mode, pivot_custom);
		target.pivot_set = true;
	}

	double wrapped_phase = phase - math::floor(phase);
	if (wrapped_phase < 0.0 || wrapped_phase >= 1.0) wrapped_phase = 0.0;

	String resolved_clip = "default";
	if (has_clip)
	{
		resolved_clip = clip_str;
	}
	else if (self.ev.scene.default_clip.len > 0)
	{
		resolved_clip = self.ev.scene.default_clip;
	}
	else if (def.name.len > 0)
	{
		resolved_clip = def.name;
	}

	mesh::NodeAnimBinding binding;
	binding.init(
		self.ev.allocator,
		def.clone(self.ev.allocator),
		resolved_clip,
		(float)wrapped_phase,
		(float)speed,
		(float)delay
	);
	binding.implicit_clip = (!has_clip && self.ev.scene.default_clip.len == 0 && def.name.len == 0);
	binding.has_space_override = has_space;
	binding.space_override = space_override;
	binding.has_loop_override = has_loop;
	binding.loop_override = loop_override;
	defer catch binding.free();

	switch (target.kind)
	{
		case MESH:
			target.mesh.add_anim(binding);
			binding = {};
		case GROUP:
			target.group.add_anim(binding);
			binding = {};
		case INSTANCES:
			target.inst_set.add_anim(binding);
			binding = {};
		case LIGHT:
			target.light.add_anim(binding);
			binding = {};
		case CAMERA:
			target.camera.add_anim(binding);
			binding = {};
		case SOCKET:
			target.socket.add_anim(binding);
			binding = {};
		case SKELETON:
			if (catch err = target.skeleton.add_joint_anim(joint_name, binding))
			{
				self.set_errorf(e.line, e.col, "anim() unknown joint '%s'", joint_name);
				return EVAL_ERROR~;
			}
			binding = {};
		case MATERIAL:
			if (target.mat.name.len > 0 && @ok(self.ev.scene.find_material(target.mat.name)))
			{
				self.ev.scene.add_mat_anim(target.mat.name, binding);
				binding = {};
			}
			else
			{
				if (target.pending_mat_anims == null)
				{
					target.pending_mat_anims = alloc::new(self.ev.allocator, List {mesh::NodeAnimBinding});
					target.pending_mat_anims.init(self.ev.allocator, 2);
				}
				target.pending_mat_anims.push(binding);
				binding = {};
			}
		default:
			unreachable();
	}

	Value out = *target;
	*target = {};
	return out;
}

fn Value? EvalCtx.eval_anim_attach(&self, Program* prog, Expr e, CallArg[] args, Value* piped) => @pool()
{
	if (piped != null)
	{
		if (piped.kind != MESH && piped.kind != GROUP && piped.kind != MATERIAL && piped.kind != INSTANCES
			&& piped.kind != LIGHT && piped.kind != CAMERA && piped.kind != SOCKET
			&& piped.kind != SKELETON)
		{
			self.set_error(e.line, e.col, "anim() piped target must be a mesh, group, instance set, light, camera, socket, skeleton, or material");
			return EVAL_ERROR~;
		}
		Value target = *piped;
		*piped = {};
		defer target.free();
		return self.apply_anim_binding(prog, e, &target, args);
	}

	if (args.len < 2)
	{
		self.set_error(e.line, e.col, "anim() expects (target, anim_def, ...) or target | anim(anim_def, ...)");
		return EVAL_ERROR~;
	}
	if (args[0].name.len > 0 && args[0].name != "target")
	{
		self.set_error(args[0].line, args[0].col, "anim() first argument must be the target (mesh, group, instance set, skeleton, or material)");
		return EVAL_ERROR~;
	}

	Value target = self.eval_expr(prog, args[0].value)!;
	defer target.free();
	if (target.kind != MESH && target.kind != GROUP && target.kind != MATERIAL && target.kind != INSTANCES
		&& target.kind != LIGHT && target.kind != CAMERA && target.kind != SOCKET
		&& target.kind != SKELETON)
	{
		self.set_error(args[0].line, args[0].col, "anim() target must be a mesh, group, instance set, light, camera, socket, skeleton, or material");
		return EVAL_ERROR~;
	}
	return self.apply_anim_binding(prog, e, &target, args[1..]);
}

fn void value_adopt_implicit_clip(Value* v, String clip_name) @local
{
	if (v == null) return;
	switch (v.kind)
	{
		case MESH:
			if (v.mesh != null)
			{
				foreach (&b : v.mesh.anims) b.adopt_implicit_clip(clip_name);
			}
		case GROUP:
			if (v.group != null) v.group.adopt_implicit_clip(clip_name);
		case INSTANCES:
			if (v.inst_set != null) v.inst_set.adopt_implicit_clip(clip_name);
		case LIGHT:
			if (v.light != null) v.light.adopt_implicit_clip(clip_name);
		case CAMERA:
			if (v.camera != null) v.camera.adopt_implicit_clip(clip_name);
		case SOCKET:
			if (v.socket != null) v.socket.adopt_implicit_clip(clip_name);
		case SKELETON:
			if (v.skeleton != null) v.skeleton.adopt_implicit_clip(clip_name);
		case MATERIAL:
			if (v.pending_mat_anims != null)
			{
				foreach (&b : *v.pending_mat_anims) b.adopt_implicit_clip(clip_name);
			}
		case LIST:
		case TUPLE:
			if (v.elems != null)
			{
				foreach (&el : *v.elems) value_adopt_implicit_clip(el, clip_name);
			}
		case RECORD:
			if (v.fields != null)
			{
				foreach (&f : *v.fields) value_adopt_implicit_clip(&f.val, clip_name);
			}
		case NONE:
		case NUMBER:
		case BOOL:
		case STRING:
		case SDF:
		case FACE_SELECTOR:
		case EDGE_SELECTOR:
		case BOUNDARY_EDGE_SEL:
		case ANIM_DEF:
		case TRIM_SHEET:
		case LAMBDA:
			break;
	}
}

fn void var_map_adopt_implicit_clip(VarMap* map, String clip_name) @local
{
	if (map == null || map.is_empty()) return;
	map.@each_entry(; entry)
	{
		value_adopt_implicit_clip(&entry.value, clip_name);
	};
}

fn void EvalCtx.adopt_implicit_clip(&self, String clip_name)
{
	if (clip_name.len == 0) return;
	self.ev.scene.adopt_implicit_clip(clip_name);
	var_map_adopt_implicit_clip(&self.ev.vars, clip_name);
	foreach (&sc : self.ev.scopes)
	{
		var_map_adopt_implicit_clip(sc, clip_name);
	}
}

fn Value? EvalCtx.eval_anim_clip_directive(&self, Program* prog, Expr e, CallArg[] args) => @pool()
{
	if (args.len == 0) return self.arity_err(e, "clip", "1..4");

	String clip_name = "";
	bool has_name = false;
	bool is_clear = false;
	double duration = 0.0;
	bool has_duration = false;
	bool has_loop = false;
	bool loop = true;
	bool has_adopt_default = false;
	bool adopt_default = true;
	String[*] pos_names = { "name", "duration", "loop" };
	sz pos = 0;

	foreach (arg : args)
	{
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "clip")!;
		if (key == "name")
		{
			Expr name_e = *prog.expr(arg.value);
			if (name_e.kind == IDENT && name_e.name == "none" && !self.has_bound_ident("none"))
			{
				is_clear = true;
				has_name = true;
				continue;
			}
			Value v = self.eval_expr(prog, arg.value)!;
			defer v.free();
			if (v.kind != STRING)
			{
				self.set_error(arg.line, arg.col, "clip() name must be a string or 'none'");
				return EVAL_ERROR~;
			}
			clip_name = v.str.tcopy();
			is_clear = clip_name.len == 0;
			has_name = true;
			continue;
		}

		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		switch (key)
		{
			case "duration": case "dur":
				duration = self.expect_num(&v, arg.line, arg.col, "clip duration")!;
				has_duration = true;
			case "loop":
				loop = self.expect_bool(&v, arg.line, arg.col, "clip loop")!;
				has_loop = true;
			case "adopt_default":
				adopt_default = self.expect_bool(&v, arg.line, arg.col, "clip adopt_default")!;
				has_adopt_default = true;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'clip'", arg.name);
				return EVAL_ERROR~;
		}
	}

	if (!has_name)
	{
		self.set_error(e.line, e.col, "clip() requires a clip name");
		return EVAL_ERROR~;
	}
	if (duration < 0.0)
	{
		self.set_error(e.line, e.col, "clip() duration must be >= 0");
		return EVAL_ERROR~;
	}

	if (is_clear)
	{
		if (has_duration || has_loop || has_adopt_default)
		{
			self.set_error(e.line, e.col, "clip() cannot specify duration, loop, or adopt_default when clearing default clip");
			return EVAL_ERROR~;
		}
		self.ev.scene.set_default_clip("");
		return val_none();
	}

	self.ev.scene.set_default_clip(clip_name);
	if (adopt_default)
	{
		self.adopt_implicit_clip(clip_name);
	}
	if (duration > 0.0 || has_loop)
	{
		self.ev.scene.set_clip_config(clip_name, (float)duration, has_loop, loop);
	}
	return val_none();
}
