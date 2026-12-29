<*
 Material constructors, modifiers, color helpers, and Tex-Pipe procedural bridge for `.kiln`.

 Handles flat PBR materials (`pbr`, `preset`, `emissive`, `clearcoat`, etc.), mesh material
 assignment (`mat`, `color`), and compilation of procedural Tex-Pipe material graphs.
*>
module kiln::lang;

import std::collections::list;
import std::collections::map;
import std::math;
import kiln::kmath;
import kiln::mesh;
import kiln::tex;

struct MaterialPreset @local
{
	String name;
	Vec4f base_color;
	float metallic;
	float roughness;
}

const MaterialPreset[*] MATERIAL_PRESETS @local = {
	{ "rusted_steel",      { 0.45f, 0.24f, 0.14f, 1.0f }, 0.45f, 0.82f },
	{ "painted_metal",     { 0.26f, 0.36f, 0.44f, 1.0f }, 0.25f, 0.38f },
	{ "brushed_steel",     { 0.72f, 0.74f, 0.76f, 1.0f }, 0.92f, 0.32f },
	{ "weathered_copper",  { 0.36f, 0.56f, 0.50f, 1.0f }, 0.60f, 0.58f },
	{ "anodized_aluminum", { 0.68f, 0.70f, 0.73f, 1.0f }, 0.88f, 0.28f },
	{ "cast_iron",         { 0.20f, 0.21f, 0.22f, 1.0f }, 0.85f, 0.65f },
	{ "concrete",          { 0.58f, 0.57f, 0.55f, 1.0f }, 0.00f, 0.90f },
	{ "oak_wood",          { 0.55f, 0.36f, 0.20f, 1.0f }, 0.00f, 0.72f },
	{ "rubber_tire",       { 0.13f, 0.13f, 0.14f, 1.0f }, 0.00f, 0.85f },
	{ "stone_brick",       { 0.52f, 0.50f, 0.46f, 1.0f }, 0.00f, 0.88f },
	{ "fabric",            { 0.48f, 0.44f, 0.40f, 1.0f }, 0.00f, 0.92f },
	{ "stylized_paint",    { 0.74f, 0.46f, 0.28f, 1.0f }, 0.00f, 0.62f },
};

fn bool material_props_equal(MaterialDef a, MaterialDef b) @private
{
	return a.base_color == b.base_color
		&& a.metallic == b.metallic
		&& a.roughness == b.roughness
		&& a.emissive == b.emissive
		&& a.emissive_strength == b.emissive_strength
		&& a.double_sided == b.double_sided
		&& a.alpha_mode == b.alpha_mode
		&& a.effective_alpha_cutoff() == b.effective_alpha_cutoff()
		&& a.sheen_color == b.sheen_color
		&& a.sheen_roughness == b.sheen_roughness
		&& a.clearcoat == b.clearcoat
		&& a.clearcoat_roughness == b.clearcoat_roughness
		&& a.effective_ior() == b.effective_ior()
		&& a.unlit == b.unlit
		&& a.anisotropy == b.anisotropy
		&& a.anisotropy_rotation == b.anisotropy_rotation
		&& a.effective_specular() == b.effective_specular()
		&& a.effective_specular_color() == b.effective_specular_color()
		&& a.transmission == b.transmission
		&& a.thickness == b.thickness
		&& a.attenuation_distance == b.attenuation_distance
		&& a.effective_attenuation_color() == b.effective_attenuation_color()
		&& a.dispersion == b.dispersion
		&& a.has_world_uv == b.has_world_uv
		&& a.effective_world_uv() == b.effective_world_uv();
}

// --- Shared material override & pre-evaluated first-arg helpers ---

struct MaterialOverrideState @local
{
	bool had_sheen_before;
	bool had_cc_before;
	bool has_alpha_kw;
	float alpha_override;
	bool has_sheen_color_kw;
	bool has_sheen_rough_kw;
	bool has_cc_kw;
	bool has_cc_rough_kw;
}

fn MaterialOverrideState material_override_begin(MaterialDef* mat) @local
{
	return {
		.had_sheen_before = mat.sheen_color.x > 1e-4f || mat.sheen_color.y > 1e-4f || mat.sheen_color.z > 1e-4f,
		.had_cc_before = mat.clearcoat > 1e-4f,
		.alpha_override = 1.0f,
	};
}

fn void? EvalCtx.apply_material_override_kwarg(
	&self,
	MaterialDef* mat,
	MaterialOverrideState* st,
	String kw,
	Value* v,
	sz line,
	sz col,
	String callee)
{
	if (kw == "alpha")
	{
		st.alpha_override = (float)math::clamp(self.expect_num(v, line, col, "alpha")!, 0.0, 1.0);
		st.has_alpha_kw = true;
		return;
	}
	self.apply_material_kwarg(mat, kw, v, line, col, callee)!;
	switch (kw)
	{
		case "sheen": case "sheen_color":                   st.has_sheen_color_kw = true;
		case "sheen_rough": case "sheen_roughness":         st.has_sheen_rough_kw = true;
		case "clearcoat":                                   st.has_cc_kw = true;
		case "clearcoat_rough": case "clearcoat_roughness": st.has_cc_rough_kw = true;
		default:                                            break;
	}
}

fn void material_override_finish(MaterialDef* mat, MaterialOverrideState* st) @local
{
	if (st.has_alpha_kw) mat.base_color.w = st.alpha_override;
	if (st.has_sheen_color_kw && !st.has_sheen_rough_kw && !st.had_sheen_before && mat.sheen_roughness <= 1e-4f)
	{
		mat.sheen_roughness = 0.5f;
	}
	if (st.has_cc_kw && !st.has_cc_rough_kw && !st.had_cc_before)
	{
		mat.clearcoat_roughness = 0.08f;
	}
}

fn Value*? EvalCtx.eval_or_first_val(
	&self,
	Program* prog,
	sz idx,
	ExprId eid,
	Value* pre_first,
	Value* tmp_storage)
{
	if (idx == 0 && pre_first != null) return pre_first;
	*tmp_storage = self.eval_expr(prog, eid)!;
	return tmp_storage;
}

// --- Material keyword application & preset lookup ---

fn bool? EvalCtx.parse_world_uv_value(&self, Value* v, sz line, sz col, String kw, Vec2f* out_scale)
{
	if (v.kind == BOOL)
	{
		*out_scale = { 1.0f, 1.0f };
		return v.flag;
	}
	if (v.kind == NUMBER)
	{
		double s = self.expect_num(v, line, col, kw)!;
		float fs = (float)s;
		if (s <= 0.0 || !math::is_finite(fs) || fs <= 0.0f)
		{
			self.set_errorf(line, col, "%s scale must be finite and > 0 (or boolean)", kw);
			return EVAL_ERROR~;
		}
		*out_scale = { fs, fs };
		return true;
	}
	if (v.kind == TUPLE && v.elems != null && v.elems.len() == 2)
	{
		double u = self.expect_num(v.elems.get_ref(0), line, col, kw)!;
		double vv = self.expect_num(v.elems.get_ref(1), line, col, kw)!;
		float fu = (float)u;
		float fv = (float)vv;
		if (u <= 0.0 || vv <= 0.0 || !math::is_finite(fu) || !math::is_finite(fv) || fu <= 0.0f || fv <= 0.0f)
		{
			self.set_errorf(line, col, "%s scale must be finite and > 0 (or boolean)", kw);
			return EVAL_ERROR~;
		}
		*out_scale = { fu, fv };
		return true;
	}
	self.set_errorf(line, col, "%s must be a boolean, positive number, or positive 2-tuple (u, v)", kw);
	return EVAL_ERROR~;
}

fn void? EvalCtx.apply_material_kwarg(&self, MaterialDef* mat, String kw, Value* v, sz line, sz col, String callee)
{
	switch (kw)
	{
		case "color":
		case "base_color":
			mat.base_color = self.expect_color(v, line, col, kw)!;
		case "rough":
		case "roughness":
			double r = self.expect_num(v, line, col, kw)!;
			mat.roughness = (float)math::clamp(r, 0.0, 1.0);
		case "metal":
		case "metallic":
			double m = self.expect_num(v, line, col, kw)!;
			mat.metallic = (float)math::clamp(m, 0.0, 1.0);
		case "alpha":
			double a = self.expect_num(v, line, col, kw)!;
			mat.base_color.w = (float)math::clamp(a, 0.0, 1.0);
		case "emissive":
			Vec4f c = self.expect_color(v, line, col, "emissive")!;
			mat.emissive = { c.x, c.y, c.z };
		case "emissive_strength":
			double s = self.expect_num(v, line, col, "emissive_strength")!;
			if (s < 0.0)
			{
				self.set_error(line, col, "emissive_strength must be >= 0");
				return EVAL_ERROR~;
			}
			mat.emissive_strength = (float)s;
		case "double_sided":
			mat.double_sided = self.expect_bool(v, line, col, "double_sided")!;
		case "alpha_mode":
			if (v.kind != STRING)
			{
				self.set_error(line, col, "alpha_mode expects \"auto\", \"opaque\", \"mask\", or \"blend\"");
				return EVAL_ERROR~;
			}
			if (try am = mesh::parse_alpha_mode(v.str))
			{
				mat.alpha_mode = am;
			}
			else
			{
				self.set_errorf(line, col, "Unknown alpha_mode '%s' (expected \"auto\", \"opaque\", \"mask\", or \"blend\")", v.str);
				return EVAL_ERROR~;
			}
		case "alpha_cutoff":
			double ac = self.expect_num(v, line, col, "alpha_cutoff")!;
			mat.alpha_cutoff = (float)math::clamp(ac, 0.0, 1.0);
			mat.has_alpha_cutoff = true;
		case "sheen":
		case "sheen_color":
			Vec4f sc = self.expect_color(v, line, col, kw)!;
			mat.sheen_color = { sc.x, sc.y, sc.z };
		case "sheen_rough":
		case "sheen_roughness":
			double sr = self.expect_num(v, line, col, kw)!;
			mat.sheen_roughness = (float)math::clamp(sr, 0.0, 1.0);
		case "clearcoat":
			double cc = self.expect_num(v, line, col, "clearcoat")!;
			mat.clearcoat = (float)math::clamp(cc, 0.0, 1.0);
		case "clearcoat_rough":
		case "clearcoat_roughness":
			double ccr = self.expect_num(v, line, col, kw)!;
			mat.clearcoat_roughness = (float)math::clamp(ccr, 0.0, 1.0);
		case "ior":
			double ior_v = self.expect_num(v, line, col, "ior")!;
			if (ior_v < 1.0)
			{
				self.set_error(line, col, "ior must be >= 1.0");
				return EVAL_ERROR~;
			}
			mat.ior = (float)ior_v;
			mat.has_ior = true;
		case "unlit":
			mat.unlit = self.expect_bool(v, line, col, "unlit")!;
		case "anisotropy":
			double an = self.expect_num(v, line, col, "anisotropy")!;
			mat.anisotropy = (float)math::clamp(an, 0.0, 1.0);
		case "anisotropy_rot":
		case "anisotropy_rotation":
			double deg = self.expect_num(v, line, col, kw)!;
			mat.anisotropy_rotation = (float)kmath::deg_to_rad(deg);
		case "specular":
		case "specular_factor":
			double sf = self.expect_num(v, line, col, kw)!;
			if (!mat.has_specular)
			{
				mat.specular = 1.0f;
				mat.specular_color = { 1.0f, 1.0f, 1.0f };
				mat.has_specular = true;
			}
			mat.specular = (float)math::clamp(sf, 0.0, 1.0);
		case "specular_color":
			Vec4f spc = self.expect_color(v, line, col, "specular_color")!;
			if (!mat.has_specular)
			{
				mat.specular = 1.0f;
				mat.specular_color = { 1.0f, 1.0f, 1.0f };
				mat.has_specular = true;
			}
			mat.specular_color = { spc.x, spc.y, spc.z };
		case "transmission":
			double tr = self.expect_num(v, line, col, "transmission")!;
			mat.transmission = (float)math::clamp(tr, 0.0, 1.0);
		case "thickness":
			double th = self.expect_num(v, line, col, "thickness")!;
			if (!mat.has_volume)
			{
				mat.attenuation_color = { 1.0f, 1.0f, 1.0f };
				mat.has_volume = true;
			}
			mat.thickness = (float)math::max(0.0, th);
		case "attenuation_dist":
		case "attenuation_distance":
			double ad = self.expect_num(v, line, col, kw)!;
			if (ad <= 0.0)
			{
				self.set_error(line, col, "attenuation_distance must be > 0");
				return EVAL_ERROR~;
			}
			if (!mat.has_volume)
			{
				mat.attenuation_color = { 1.0f, 1.0f, 1.0f };
				mat.has_volume = true;
			}
			mat.attenuation_distance = (float)ad;
		case "attenuation_color":
			Vec4f ac = self.expect_color(v, line, col, "attenuation_color")!;
			mat.attenuation_color = { ac.x, ac.y, ac.z };
			mat.has_volume = true;
		case "dispersion":
			double disp = self.expect_num(v, line, col, "dispersion")!;
			if (disp < 0.0)
			{
				self.set_error(line, col, "dispersion must be >= 0");
				return EVAL_ERROR~;
			}
			mat.dispersion = (float)disp;
		case "world_uv":
		case "auto_uv":
			Vec2f wuv_scale = { 1.0f, 1.0f };
			mat.has_world_uv = self.parse_world_uv_value(v, line, col, kw, &wuv_scale)!;
			mat.world_uv = wuv_scale;
		default:
			self.set_errorf(line, col, "Unknown keyword argument '%s' for '%s'", kw, callee);
			return EVAL_ERROR~;
	}
}

fn MaterialDef? find_legacy_preset_def(String name) @local
{
	foreach (p : MATERIAL_PRESETS)
	{
		if (p.name == name)
		{
			return {
				.name = p.name,
				.base_color = p.base_color,
				.metallic = p.metallic,
				.roughness = p.roughness,
				.emissive = { 0, 0, 0 },
				.emissive_strength = 1.0f,
				.double_sided = false,
				.ior = 1.5f,
				.specular = 1.0f,
				.specular_color = { 1.0f, 1.0f, 1.0f },
				.attenuation_color = { 1.0f, 1.0f, 1.0f },
				.world_uv = { 1.0f, 1.0f },
			};
		}
	}
	return EVAL_ERROR~;
}

fn MaterialDef? find_preset_def(String name) @local
{
	if (try legacy = find_legacy_preset_def(name)) return legacy;

	tex::PresetKind kind = tex::parse_preset(name) ?? EVAL_ERROR~!;
	if (try legacy = find_legacy_preset_def(kind.id())) return legacy;

	tex::EvalCtx neutral = {
		.pos = { 0.37f, 0.5f, 0.29f },
		.bbox = { 0.5f, 0.5f, 0.5f },
		.normal = { 0.0f, 1.0f, 0.0f },
		.ao = 1.0f,
		.edge_wear = 0.0f,
		.cavity = 0.0f,
		.u = 0.5f,
		.v = 0.5f,
	};
	tex::PresetParams params = tex::default_preset_params(kind);
	tex::PbrSample s = tex::eval_preset(&neutral, &params);
	return {
		.name = kind.id(),
		.base_color = { s.albedo.x, s.albedo.y, s.albedo.z, s.alpha },
		.metallic = s.metallic,
		.roughness = s.roughness,
		.emissive = s.emissive,
		.emissive_strength = s.emissive_strength,
		.double_sided = false,
		.sheen_color = s.sheen_color,
		.sheen_roughness = s.sheen_roughness,
		.clearcoat = s.clearcoat,
		.clearcoat_roughness = s.clearcoat_roughness,
		.ior = 1.5f,
		.anisotropy = s.anisotropy,
		.anisotropy_rotation = s.anisotropy_rotation,
		.specular = s.has_specular ? s.specular : 1.0f,
		.specular_color = s.has_specular ? s.specular_color : (Vec3f){ 1.0f, 1.0f, 1.0f },
		.has_specular = s.has_specular,
		.transmission = s.transmission,
		.thickness = s.thickness,
		.attenuation_distance = 0.0f,
		.attenuation_color = { 1.0f, 1.0f, 1.0f },
		.has_volume = s.thickness > 1e-6f,
		.dispersion = 0.0f,
		.world_uv = { 1.0f, 1.0f },
	};
}

// --- Tex-Pipe procedural material compilation helpers ---

fn bool try_value_to_tex_binding(String name, Value* v, tex::TexBinding* out) @local
{
	switch (v.kind)
	{
		case BOOL:
			*out = {
				.name = name,
				.is_color = false,
				.scalar = v.flag ? 1.0f : 0.0f,
			};
			return true;

		case NUMBER:
			if (!math::is_finite(v.num)) return false;
			*out = {
				.name = name,
				.is_color = false,
				.scalar = (float)v.num,
			};
			return true;

		case STRING:
			if (try col = kmath::parse_hex_color(v.str))
			{
				*out = {
					.name = name,
					.is_color = true,
					.color = col,
				};
				return true;
			}
			*out = {
				.name = name,
				.is_string = true,
				.str_val = v.str,
			};
			return true;

		case TUPLE:
			if (v.elems == null) return false;
			sz n = v.elems.len();
			if (n < 2 || n > 4) return false;
			double[4] raw = { 0.0, 0.0, 0.0, 1.0 };
			double[4] ch = { 0.0, 0.0, 0.0, 1.0 };
			for (sz i = 0; i < n; i++)
			{
				Value* el = v.elems.get_ref(i);
				if (el.kind != NUMBER || !math::is_finite(el.num)) return false;
				raw[i] = el.num;
				ch[i] = math::clamp(el.num, 0.0, 1.0);
			}
			*out = {
				.name = name,
				.is_color = (n == 3 || n == 4),
				.color = { (float)ch[0], (float)ch[1], (float)ch[2], (float)ch[3] },
				.tuple_len = (uint)n,
				.raw_tuple = { (float)raw[0], (float)raw[1], (float)raw[2], (float)raw[3] },
			};
			return true;

		default:
			return false;
	}
}

fn tex::TexBinding[] EvalCtx.collect_tex_bindings(&self, Allocator allocator)
{
	List {tex::TexBinding} out;
	out.init(allocator);

	HashMap {String, bool} seen;
	seen.tinit();

	for (sz i = self.ev.scopes.len() - 1; i >= self.ev.scope_base; i--)
	{
		VarMap* frame = self.ev.scopes.get_ref(i);
		frame.@each_entry(; entry)
		{
			if (!seen.has_key(entry.key))
			{
				seen[entry.key] = true;
				tex::TexBinding binding;
				if (try_value_to_tex_binding(entry.key, &entry.value, &binding))
				{
					out.push(binding);
				}
			}
		};
	}

	self.ev.vars.@each_entry(; entry)
	{
		if (!seen.has_key(entry.key))
		{
			seen[entry.key] = true;
			tex::TexBinding binding;
			if (try_value_to_tex_binding(entry.key, &entry.value, &binding))
			{
				out.push(binding);
			}
		}
	};

	return out.array_view();
}

fn tex::TexMacroBinding[] EvalCtx.collect_tex_macros(&self, Allocator allocator)
{
	List {tex::TexMacroBinding} out;
	out.init(allocator);

	self.ev.macros.@each_entry(; entry)
	{
		MacroDef m = entry.value;
		if (m.prog_idx < self.ev.retained_programs.len())
		{
			out.push({
				.name = entry.key,
				.ast = self.ev.retained_programs.get_ref(m.prog_idx),
				.param_start = m.param_start,
				.param_count = m.param_count,
				.body = m.body,
			});
		}
	};

	return out.array_view();
}

fn tex::TexProgram* EvalCtx.matching_scene_tex_program(&self, MaterialDef* mat)
{
	if (mat.name.len == 0) return null;
	MatId? mid = self.ev.scene.find_material(mat.name);
	if (catch mid) return null;
	if (!material_props_equal(self.ev.scene.material_of(mid), *mat)) return null;
	return self.ev.tex_programs.get_ref(mid) ?? null;
}

fn tex::TexMaterialBinding[] EvalCtx.collect_tex_materials(&self, Allocator allocator)
{
	List {tex::TexMaterialBinding} out;
	out.init(allocator);

	HashMap {String, bool} seen;
	seen.tinit();

	// Match lexical lookup precedence: innermost scopes -> persistent vars -> scene materials.
	for (sz i = self.ev.scopes.len() - 1; i >= self.ev.scope_base; i--)
	{
		VarMap* frame = self.ev.scopes.get_ref(i);
		frame.@each_entry(; entry)
		{
			if (!seen.has_key(entry.key))
			{
				seen[entry.key] = true;
				if (entry.value.kind == MATERIAL)
				{
					out.push({
						.name = entry.key,
						.prog = self.matching_scene_tex_program(entry.value.mat),
						.flat = *entry.value.mat,
					});
				}
			}
		};
	}

	self.ev.vars.@each_entry(; entry)
	{
		if (!seen.has_key(entry.key))
		{
			seen[entry.key] = true;
			if (entry.value.kind == MATERIAL)
			{
				out.push({
					.name = entry.key,
					.prog = self.matching_scene_tex_program(entry.value.mat),
					.flat = *entry.value.mat,
				});
			}
		}
	};

	foreach (i, m : self.ev.scene.materials)
	{
		if (m.name.len == 0 || seen.has_key(m.name)) continue;
		seen[m.name] = true;
		tex::TexProgram* tp = self.ev.tex_programs.get_ref((mesh::MatId)i) ?? null;
		out.push({
			.name = m.name,
			.prog = tp,
			.flat = m,
		});
	}

	return out.array_view();
}

fn bool expr_starts_with_tex_base(
	Program* prog,
	ExprId id,
	tex::TexMaterialBinding[] materials = {},
	tex::TexMacroBinding[] macros = {}) @private
{
	Expr* cur = prog.expr(id);
	while (cur.kind == PIPE)
	{
		cur = prog.expr(cur.pipe.left);
	}
	if (cur.kind == BLOCK) return true;
	if (cur.kind == CALL)
	{
		if (cur.call.callee == "pbr" || cur.call.callee == "preset" || cur.call.callee == "mat_blend" || cur.call.callee == "load_mat")
		{
			return true;
		}
		foreach (&m : macros)
		{
			if (m.name == cur.call.callee) return true;
		}
		return false;
	}
	if (cur.kind == IDENT)
	{
		foreach (&mat : materials)
		{
			if (mat.name == cur.name) return true;
		}
	}
	return false;
}

fn bool expr_uses_tex_pipe_ops(Program* prog, ExprId id) @local
{
	Expr* cur = prog.expr(id);
	while (cur.kind == PIPE)
	{
		Expr* rhs = prog.expr(cur.pipe.right);
		if (rhs.kind == CALL)
		{
			switch (rhs.call.callee)
			{
				case "layer":
				case "coat":
				case "mat_blend":
				case "bump":
				case "stripe":
				case "weave":
				case "checker":
				case "bricks":
				case "hex":
				case "panel_lines":
				case "image":
				case "tex":
				case "tile":
				case "uv_transform":
					return true;
				case "emissive":
				case "alpha":
				case "sheen":
				case "anisotropy":
				case "specular":
				case "transmission":
				case "volume":
					CallArg[] rargs = prog.call_arg_slice(rhs.call.arg_start, rhs.call.arg_count);
					foreach (a : rargs)
					{
						if (a.name == "mask") return true;
					}
				case "clearcoat":
					CallArg[] rargs = prog.call_arg_slice(rhs.call.arg_start, rhs.call.arg_count);
					foreach (a : rargs)
					{
						if (a.name == "mask" || a.name == "bump" || a.name == "clearcoat_bump") return true;
					}
				default:
					break;
			}
		}
		cur = prog.expr(cur.pipe.left);
	}

	if (cur.kind != CALL) return false;
	if (cur.call.callee == "mat_blend" || cur.call.callee == "load_mat") return true;

	CallArg[] base_args = prog.call_arg_slice(cur.call.arg_start, cur.call.arg_count);
	if (cur.call.callee == "preset")
	{
		foreach (a : base_args)
		{
			switch (a.name)
			{
				case "rust":
				case "wear":
				case "grime":
				case "scratches":
				case "scale":
				case "seed":
				case "tileable":
				case "flipbook":
				case "flipbook_loop":
				case "uv_scale":
				case "uv_offset":
				case "uv_rot":
					return true;
				default:
					break;
			}
		}
	}
	else if (cur.call.callee == "pbr")
	{
		foreach (a : base_args)
		{
			switch (a.name)
			{
				case "height":
				case "bump":
				case "ao":
				case "seed":
				case "detail":
				case "detail_bump":
				case "clearcoat_bump":
				case "normal":
				case "normal_map":
				case "normal_flip_y":
				case "normal_strength":
				case "tileable":
				case "flipbook":
				case "flipbook_loop":
				case "uv_scale":
				case "uv_offset":
				case "uv_rot":
					return true;
				default:
					break;
			}
		}
	}
	return false;
}

fn MaterialDef material_def_from_tex_program(String name, tex::TexProgram* prog) @local
{
	tex::EvalCtx neutral = {
		.pos = { 0.37f, 0.5f, 0.29f },
		.bbox = { 0.5f, 0.5f, 0.5f },
		.normal = { 0.0f, 1.0f, 0.0f },
		.bent_normal = { 0.0f, 1.0f, 0.0f },
		.ao = 1.0f,
		.thickness = 1.0f,
		.edge_wear = 0.0f,
		.cavity = 0.0f,
		.u = 0.5f,
		.v = 0.5f,
	};
	tex::PbrSample s = prog.eval(&neutral);
	bool has_vol = s.thickness > 1e-6f || prog.has_attenuation;
	MaterialDef def = {
		.name = name,
		.base_color = { s.albedo.x, s.albedo.y, s.albedo.z, s.alpha },
		.metallic = s.metallic,
		.roughness = s.roughness,
		.emissive = s.emissive,
		.emissive_strength = s.emissive_strength,
		.double_sided = prog.double_sided,
		.alpha_mode = prog.alpha_mode,
		.alpha_cutoff = prog.has_alpha_cutoff ? math::clamp(prog.alpha_cutoff, 0.0f, 1.0f) : 0.5f,
		.has_alpha_cutoff = prog.has_alpha_cutoff,
		.sheen_color = s.sheen_color,
		.sheen_roughness = s.sheen_roughness,
		.clearcoat = s.clearcoat,
		.clearcoat_roughness = s.clearcoat_roughness,
		.ior = prog.has_ior ? prog.ior : 1.5f,
		.has_ior = prog.has_ior,
		.unlit = prog.unlit,
		.anisotropy = s.anisotropy,
		.anisotropy_rotation = s.anisotropy_rotation,
		.specular = s.has_specular ? s.specular : 1.0f,
		.specular_color = s.has_specular ? s.specular_color : (Vec3f){ 1.0f, 1.0f, 1.0f },
		.has_specular = s.has_specular,
		.transmission = s.transmission,
		.thickness = s.thickness,
		.attenuation_distance = prog.attenuation_distance,
		.attenuation_color = prog.has_attenuation ? prog.attenuation_color : (Vec3f){ 1.0f, 1.0f, 1.0f },
		.has_volume = has_vol,
		.dispersion = math::is_finite(prog.dispersion) ? math::max(0.0f, prog.dispersion) : 0.0f,
		.has_world_uv = prog.has_world_uv,
		.world_uv = (prog.world_uv.x > 0.0f && prog.world_uv.y > 0.0f) ? prog.world_uv : (Vec2f){ 1.0f, 1.0f },
	};

	// Keep unbaked display factors identical to flat presets for untuned single-layer `preset(...)`.
	if (prog.setup_ops.len() == 0 && prog.layers.len() == 1 && prog.layers[0].kind == BASE_PRESET)
	{
		tex::TexLayer* base = prog.layers.get_ref(0);
		bool untuned = !base.scale.valid && !base.param_b.valid && !base.param_c.valid
			&& !base.param_d.valid && !base.param_e.valid;
		if (untuned)
		{
			if (try legacy = find_legacy_preset_def(base.preset.kind.id()))
			{
				def.base_color = legacy.base_color;
				def.metallic = legacy.metallic;
				def.roughness = legacy.roughness;
				if (base.color_a.valid && !base.color_a.is_dynamic)
				{
					def.base_color = base.color_a.const_color;
				}
			}
		}
	}

	return def;
}

fn MatId EvalCtx.upsert_inline_tex_material(&self, tex::TexProgram tp) => @pool()
{
	// Reuse identical inline `__tex_mat_*` entries created across repeated imports or helper calls.
	// Named user materials are skipped because they can be redefined or animated by name.
	foreach (i, m : self.ev.scene.materials)
	{
		if (!m.name.starts_with("__tex_mat_")) continue;
		if (try existing = self.ev.tex_programs.get_ref((MatId)i))
		{
			if (existing.equals(&tp))
			{
				tp.free();
				return (MatId)i;
			}
		}
	}

	sz n = self.ev.scene.materials.len();
	String cname = string::tformat("__tex_mat_%d", n);
	while (self.ev.scene.mat_map.has_key(cname))
	{
		n++;
		cname = string::tformat("__tex_mat_%d", n);
	}
	MaterialDef def = material_def_from_tex_program(cname, &tp);
	MatId id = self.ev.scene.upsert_material(def);
	tex_map_set(&self.ev.tex_programs, id, tp);
	return id;
}

fn ExprId unwrap_trailing_anim_pipes(Program* prog, ExprId root, List {ExprId}* trailing_calls) @local
{
	ExprId cur_id = root;
	while (true)
	{
		Expr* cur = prog.expr(cur_id);
		if (cur.kind != PIPE) break;
		Expr* rhs = prog.expr(cur.pipe.right);
		if (rhs.kind != CALL || rhs.call.callee != "anim") break;
		trailing_calls.push(cur.pipe.right);
		cur_id = cur.pipe.left;
	}
	return cur_id;
}

fn void EvalCtx.flush_pending_mat_anims(&self, Value* mat_val, String mat_name)
{
	if (mat_val == null || mat_val.pending_mat_anims == null || mat_name.len == 0) return;
	foreach (&b : *mat_val.pending_mat_anims)
	{
		self.ev.scene.add_mat_anim(mat_name, b.clone(self.ev.allocator));
		b.free();
	}
	mat_val.pending_mat_anims.free();
	alloc::free(mat_val.allocator, mat_val.pending_mat_anims);
	mat_val.pending_mat_anims = null;
}

fn void? EvalCtx.apply_trailing_anim_pipes(
	&self,
	Program* prog,
	Value* mat_val,
	ExprId[] trailing_calls,
	String registered_name)
{
	foreach_r (call_eid : trailing_calls)
	{
		Expr call_e = *prog.expr(call_eid);
		Value next = self.eval_call(prog, call_e, mat_val)!;
		mat_val.free();
		*mat_val = next;
	}
	self.flush_pending_mat_anims(mat_val, registered_name);
}

fn void? EvalCtx.eval_material_stmt(&self, Program* prog, Stmt stmt) => @pool()
{
	tex::TexBinding[] bindings = self.collect_tex_bindings(tmem);
	tex::TexMacroBinding[] macros = self.collect_tex_macros(tmem);
	tex::TexMaterialBinding[] materials = self.collect_tex_materials(tmem);
	DString tex_err;
	tex_err.tinit();

	List {ExprId} trailing_anim_calls;
	trailing_anim_calls.tinit(4);
	ExprId core_expr = unwrap_trailing_anim_pipes(prog, stmt.material.value, &trailing_anim_calls);

	// Preserve all flat material fields (including `double_sided`) when aliasing a flat material variable directly (`material b = a`).
	bool preserve_flat_alias = false;
	Expr* root_e = prog.expr(core_expr);
	if (root_e.kind == IDENT && self.has_bound_ident(root_e.name))
	{
		foreach (&mat : materials)
		{
			if (mat.name == root_e.name && mat.prog == null)
			{
				preserve_flat_alias = true;
				break;
			}
		}
	}

	if (!preserve_flat_alias)
	{
		tex::TexProgram? compiled = tex::compile_tex_program(
			prog,
			core_expr,
			bindings,
			self.ev.allocator,
			&tex_err,
			self.ev.base_dir,
			self.ev.sandbox_root,
			macros,
			materials,
			&self.res.warnings,
			self.ev.allocator
		);
		if (try tp = compiled)
		{
			MaterialDef def = material_def_from_tex_program(stmt.material.name, &tp);
			MatId id = self.ev.scene.upsert_material(def);
			tex_map_set(&self.ev.tex_programs, id, tp);
			Value mat_val = val_mat(def, self.ev.allocator);
			defer mat_val.free();
			self.apply_trailing_anim_pipes(prog, &mat_val, trailing_anim_calls.array_view(), stmt.material.name)!;
			Value moved = mat_val;
			mat_val = {};
			var_map_set(&self.ev.vars, stmt.material.name, moved);
			return;
		}
	}

	if (expr_uses_tex_pipe_ops(prog, core_expr))
	{
		if (tex_err.len() > 0)
		{
			self.ev.err_buf.clear();
			self.ev.err_buf.append_string(tex_err.str_view());
		}
		else
		{
			self.set_error(stmt.line, stmt.col, "Failed to compile procedural Tex-Pipe material");
		}
		return EVAL_ERROR~;
	}

	Value? val = self.eval_expr(prog, core_expr);
	if (catch err = val)
	{
		if (expr_starts_with_tex_base(prog, core_expr, materials, macros) && tex_err.len() > 0)
		{
			self.ev.err_buf.clear();
			self.ev.err_buf.append_string(tex_err.str_view());
		}
		return err~;
	}
	defer val.free();

	if (val.kind != MATERIAL)
	{
		self.set_error(stmt.line, stmt.col, "'material' statement requires a material expression");
		return EVAL_ERROR~;
	}

	MaterialDef def = *val.mat;
	def.name = stmt.material.name;
	MatId id = self.ev.scene.upsert_material(def);
	tex_map_remove(&self.ev.tex_programs, id);
	self.flush_pending_mat_anims(&val, stmt.material.name);
	Value mat_val = val_mat(def, self.ev.allocator);
	defer mat_val.free();
	self.apply_trailing_anim_pipes(prog, &mat_val, trailing_anim_calls.array_view(), stmt.material.name)!;
	Value moved = mat_val;
	mat_val = {};
	var_map_set(&self.ev.vars, stmt.material.name, moved);
}

// --- Material constructors & focused modifier handlers ---

fn Value? EvalCtx.eval_mat_pbr(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	String name = e.call.callee;
	if (piped != null)
	{
		self.set_errorf(e.line, e.col, "'%s' cannot receive a piped target", name);
		return EVAL_ERROR~;
	}
	MaterialDef mat = {
		.name = {},
		.base_color = { 0.8f, 0.8f, 0.8f, 1.0f },
		.metallic = 0.0f,
		.roughness = 0.5f,
		.emissive = { 0, 0, 0 },
		.emissive_strength = 1.0f,
		.double_sided = false,
		.ior = 1.5f,
		.specular = 1.0f,
		.specular_color = { 1.0f, 1.0f, 1.0f },
		.attenuation_color = { 1.0f, 1.0f, 1.0f },
		.world_uv = { 1.0f, 1.0f },
	};
	MaterialOverrideState ov = material_override_begin(&mat);
	String[*] pos_names = { "color", "roughness", "metallic" };
	sz pos = 0;

	foreach (arg : args)
	{
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], name)!;
		self.apply_material_override_kwarg(&mat, &ov, key, &v, arg.line, arg.col, name)!;
	}
	material_override_finish(&mat, &ov);
	return val_mat(mat, self.ev.allocator);
}

fn Value? EvalCtx.eval_mat_preset(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	if (piped != null)
	{
		self.set_error(e.line, e.col, "'preset' cannot receive a piped target");
		return EVAL_ERROR~;
	}
	if (args.len == 0)
	{
		self.set_error(e.line, e.col, "preset() requires a preset name");
		return EVAL_ERROR~;
	}

	// Resolve preset name first so keyword overrides can appear in any order.
	sz name_idx = -1;
	foreach (i, arg : args)
	{
		if ((i == 0 && arg.name.len == 0) || arg.name == "name")
		{
			if (name_idx >= 0)
			{
				self.set_error(arg.line, arg.col, "Multiple values for preset() name");
				return EVAL_ERROR~;
			}
			name_idx = i;
		}
		else if (arg.name.len == 0)
		{
			self.set_error(arg.line, arg.col, "preset() accepts only 1 positional argument (name); pass overrides as keywords");
			return EVAL_ERROR~;
		}
	}
	if (name_idx < 0)
	{
		self.set_error(e.line, e.col, "preset() requires a preset name");
		return EVAL_ERROR~;
	}

	MaterialDef mat;
	{
		CallArg name_arg = args[name_idx];
		Value nv = self.eval_expr(prog, name_arg.value)!;
		defer nv.free();
		if (nv.kind != STRING)
		{
			self.set_error(name_arg.line, name_arg.col, "preset() name must be a string");
			return EVAL_ERROR~;
		}
		MaterialDef? found = find_preset_def(nv.str);
		if (catch found)
		{
			self.set_errorf(name_arg.line, name_arg.col, "Unknown material preset '%s'", nv.str);
			return EVAL_ERROR~;
		}
		mat = found;
	}

	MaterialOverrideState ov = material_override_begin(&mat);
	bool modified = false;
	foreach (i, arg : args)
	{
		if (i == name_idx) continue;
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		self.apply_material_override_kwarg(&mat, &ov, arg.name, &v, arg.line, arg.col, "preset")!;
		modified = true;
	}
	material_override_finish(&mat, &ov);
	if (modified) mat.name = {};
	return val_mat(mat, self.ev.allocator);
}

fn Value? EvalCtx.eval_mat_mod_emissive(&self, Program* prog, Expr e, MaterialDef mat, CallArg[] rest, Value* pre_first)
{
	bool has_color = false;
	bool has_strength = false;
	String[*] pos_names = { "color", "strength" };
	sz pos = 0;

	foreach (i, arg : rest)
	{
		Value tmp;
		defer tmp.free();
		Value* vp = self.eval_or_first_val(prog, i, arg.value, pre_first, &tmp)!;
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "emissive")!;
		switch (key)
		{
			case "color":
				self.apply_material_kwarg(&mat, "emissive", vp, arg.line, arg.col, "emissive")!;
				has_color = true;
			case "strength": case "emissive_strength":
				self.apply_material_kwarg(&mat, "emissive_strength", vp, arg.line, arg.col, "emissive")!;
				has_strength = true;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'emissive'", arg.name);
				return EVAL_ERROR~;
		}
	}
	if (!has_color && !has_strength)
	{
		self.set_error(e.line, e.col, "emissive() requires at least a color or strength");
		return EVAL_ERROR~;
	}
	return val_mat(mat, self.ev.allocator);
}

fn Value? EvalCtx.eval_mat_mod_sheen(&self, Program* prog, Expr e, MaterialDef mat, CallArg[] rest, Value* pre_first)
{
	bool had_sheen = mat.sheen_color.x > 1e-4f || mat.sheen_color.y > 1e-4f || mat.sheen_color.z > 1e-4f;
	bool has_color = false;
	bool has_rough = false;
	String[*] pos_names = { "color", "roughness" };
	sz pos = 0;

	foreach (i, arg : rest)
	{
		Value tmp;
		defer tmp.free();
		Value* vp = self.eval_or_first_val(prog, i, arg.value, pre_first, &tmp)!;
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "sheen")!;
		switch (key)
		{
			case "color": case "sheen_color":
				self.apply_material_kwarg(&mat, "sheen_color", vp, arg.line, arg.col, "sheen")!;
				has_color = true;
			case "rough": case "roughness": case "sheen_rough": case "sheen_roughness":
				self.apply_material_kwarg(&mat, "sheen_roughness", vp, arg.line, arg.col, "sheen")!;
				has_rough = true;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'sheen'", arg.name);
				return EVAL_ERROR~;
		}
	}
	if (!has_color && !has_rough)
	{
		self.set_error(e.line, e.col, "sheen() requires at least a color or roughness");
		return EVAL_ERROR~;
	}
	if (has_color && !has_rough && !had_sheen && mat.sheen_roughness <= 1e-4f)
	{
		mat.sheen_roughness = 0.5f;
	}
	return val_mat(mat, self.ev.allocator);
}

fn Value? EvalCtx.eval_mat_mod_clearcoat(&self, Program* prog, MaterialDef mat, CallArg[] rest, Value* pre_first)
{
	bool had_cc = mat.clearcoat > 1e-4f;
	bool has_factor = false;
	bool has_rough = false;
	String[*] pos_names = { "factor", "roughness" };
	sz pos = 0;

	foreach (i, arg : rest)
	{
		Value tmp;
		defer tmp.free();
		Value* vp = self.eval_or_first_val(prog, i, arg.value, pre_first, &tmp)!;
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "clearcoat")!;
		switch (key)
		{
			case "factor": case "clearcoat":
				self.apply_material_kwarg(&mat, "clearcoat", vp, arg.line, arg.col, "clearcoat")!;
				has_factor = true;
			case "rough": case "roughness": case "clearcoat_rough": case "clearcoat_roughness":
				self.apply_material_kwarg(&mat, "clearcoat_roughness", vp, arg.line, arg.col, "clearcoat")!;
				has_rough = true;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'clearcoat'", arg.name);
				return EVAL_ERROR~;
		}
	}
	if (!has_factor) mat.clearcoat = 1.0f;
	if (!has_rough && !had_cc) mat.clearcoat_roughness = 0.08f;
	return val_mat(mat, self.ev.allocator);
}

fn Value? EvalCtx.eval_mat_mod_single_kw(&self, Program* prog, Expr e, String name, MaterialDef mat, CallArg[] rest, Value* pre_first)
{
	bool has_val = false;
	sz pos = 0;

	foreach (i, arg : rest)
	{
		Value tmp;
		defer tmp.free();
		Value* vp = self.eval_or_first_val(prog, i, arg.value, pre_first, &tmp)!;
		if (arg.name.len == 0)
		{
			if (pos > 0 || has_val) return self.arity_err(e, name, "1");
			pos++;
		}
		else if (arg.name == "value" || arg.name == name)
		{
			if (has_val)
			{
				self.set_errorf(arg.line, arg.col, "Duplicate value argument for '%s'", name);
				return EVAL_ERROR~;
			}
		}
		else
		{
			self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for '%s'", arg.name, name);
			return EVAL_ERROR~;
		}
		self.apply_material_kwarg(&mat, name, vp, arg.line, arg.col, name)!;
		has_val = true;
	}
	if (!has_val) return self.arity_err(e, name, "1");
	return val_mat(mat, self.ev.allocator);
}

fn Value? EvalCtx.eval_mat_mod_unlit(&self, Program* prog, Expr e, MaterialDef mat, CallArg[] rest, Value* pre_first)
{
	bool has_val = false;
	bool flag = true;
	sz pos = 0;

	foreach (i, arg : rest)
	{
		Value tmp;
		defer tmp.free();
		Value* vp = self.eval_or_first_val(prog, i, arg.value, pre_first, &tmp)!;
		if (arg.name.len == 0)
		{
			if (pos > 0 || has_val) return self.arity_err(e, "unlit", "0 or 1");
			pos++;
		}
		else if (arg.name == "value" || arg.name == "unlit")
		{
			if (has_val)
			{
				self.set_error(arg.line, arg.col, "Duplicate value argument for 'unlit'");
				return EVAL_ERROR~;
			}
		}
		else
		{
			self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'unlit'", arg.name);
			return EVAL_ERROR~;
		}
		flag = self.expect_bool(vp, arg.line, arg.col, "unlit")!;
		has_val = true;
	}
	mat.unlit = flag;
	return val_mat(mat, self.ev.allocator);
}

fn Value? EvalCtx.eval_mat_mod_anisotropy(&self, Program* prog, MaterialDef mat, CallArg[] rest, Value* pre_first)
{
	bool has_strength = false;
	String[*] pos_names = { "strength", "rotation" };
	sz pos = 0;

	foreach (i, arg : rest)
	{
		Value tmp;
		defer tmp.free();
		Value* vp = self.eval_or_first_val(prog, i, arg.value, pre_first, &tmp)!;
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "anisotropy")!;
		switch (key)
		{
			case "strength": case "anisotropy":
				self.apply_material_kwarg(&mat, "anisotropy", vp, arg.line, arg.col, "anisotropy")!;
				has_strength = true;
			case "rot": case "rotation": case "anisotropy_rot": case "anisotropy_rotation":
				self.apply_material_kwarg(&mat, "anisotropy_rotation", vp, arg.line, arg.col, "anisotropy")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'anisotropy'", arg.name);
				return EVAL_ERROR~;
		}
	}
	if (!has_strength) mat.anisotropy = 0.6f;
	return val_mat(mat, self.ev.allocator);
}

fn Value? EvalCtx.eval_mat_mod_specular(&self, Program* prog, MaterialDef mat, CallArg[] rest, Value* pre_first)
{
	bool has_spec = false;
	bool has_ior = false;
	String[*] pos_names = { "factor", "color" };
	sz pos = 0;

	foreach (i, arg : rest)
	{
		Value tmp;
		defer tmp.free();
		Value* vp = self.eval_or_first_val(prog, i, arg.value, pre_first, &tmp)!;
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "specular")!;
		switch (key)
		{
			case "factor": case "specular": case "specular_factor":
				self.apply_material_kwarg(&mat, "specular", vp, arg.line, arg.col, "specular")!;
				has_spec = true;
			case "color": case "specular_color":
				self.apply_material_kwarg(&mat, "specular_color", vp, arg.line, arg.col, "specular")!;
				has_spec = true;
			case "ior":
				self.apply_material_kwarg(&mat, "ior", vp, arg.line, arg.col, "specular")!;
				has_ior = true;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'specular'", arg.name);
				return EVAL_ERROR~;
		}
	}
	if (!has_spec && !has_ior && !mat.has_specular)
	{
		mat.specular = 1.0f;
		mat.specular_color = { 1.0f, 1.0f, 1.0f };
		mat.has_specular = true;
	}
	return val_mat(mat, self.ev.allocator);
}

fn Value? EvalCtx.eval_mat_mod_transmission(&self, Program* prog, MaterialDef mat, CallArg[] rest, Value* pre_first)
{
	bool has_factor = false;
	String[*] pos_names = { "factor" };
	sz pos = 0;

	foreach (i, arg : rest)
	{
		Value tmp;
		defer tmp.free();
		Value* vp = self.eval_or_first_val(prog, i, arg.value, pre_first, &tmp)!;
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "transmission")!;
		switch (key)
		{
			case "factor": case "transmission":
				self.apply_material_kwarg(&mat, "transmission", vp, arg.line, arg.col, "transmission")!;
				has_factor = true;
			case "ior":
			case "thickness":
			case "attenuation_color":
			case "attenuation_dist":
			case "attenuation_distance":
			case "dispersion":
				self.apply_material_kwarg(&mat, key, vp, arg.line, arg.col, "transmission")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'transmission'", arg.name);
				return EVAL_ERROR~;
		}
	}
	if (!has_factor) mat.transmission = 1.0f;
	return val_mat(mat, self.ev.allocator);
}

fn Value? EvalCtx.eval_mat_mod_volume(&self, Program* prog, MaterialDef mat, CallArg[] rest, Value* pre_first)
{
	bool has_thickness = false;
	String[*] pos_names = { "thickness" };
	sz pos = 0;

	foreach (i, arg : rest)
	{
		Value tmp;
		defer tmp.free();
		Value* vp = self.eval_or_first_val(prog, i, arg.value, pre_first, &tmp)!;
		String key = self.resolve_arg_key(arg, &pos, pos_names[..], "volume")!;
		switch (key)
		{
			case "thickness":
				self.apply_material_kwarg(&mat, "thickness", vp, arg.line, arg.col, "volume")!;
				has_thickness = true;
			case "color": case "attenuation_color":
				self.apply_material_kwarg(&mat, "attenuation_color", vp, arg.line, arg.col, "volume")!;
			case "distance": case "attenuation_dist": case "attenuation_distance":
				self.apply_material_kwarg(&mat, "attenuation_distance", vp, arg.line, arg.col, "volume")!;
			case "dispersion":
				self.apply_material_kwarg(&mat, "dispersion", vp, arg.line, arg.col, "volume")!;
			default:
				self.set_errorf(arg.line, arg.col, "Unknown keyword argument '%s' for 'volume'", arg.name);
				return EVAL_ERROR~;
		}
	}
	if (!has_thickness)
	{
		if (!mat.has_volume)
		{
			mat.attenuation_color = { 1.0f, 1.0f, 1.0f };
			mat.has_volume = true;
		}
		mat.thickness = 0.1f;
	}
	return val_mat(mat, self.ev.allocator);
}

fn Value? EvalCtx.eval_mat_mod_simple(&self, Program* prog, Expr e, String name, MaterialDef mat, CallArg[] rest, Value* pre_first)
{
	self.reject_kwargs(rest, name)!;
	if (name == "double_sided")
	{
		if (rest.len == 0)
		{
			mat.double_sided = true;
			return val_mat(mat, self.ev.allocator);
		}
		if (rest.len != 1) return self.arity_err(e, name, "0 or 1");
		Value tmp;
		defer tmp.free();
		Value* vp = self.eval_or_first_val(prog, 0, rest[0].value, pre_first, &tmp)!;
		mat.double_sided = self.expect_bool(vp, rest[0].line, rest[0].col, "double_sided")!;
		return val_mat(mat, self.ev.allocator);
	}
	if (name == "alpha_mode")
	{
		if (rest.len != 1) return self.arity_err(e, name, "1");
		Value tmp;
		defer tmp.free();
		Value* vp = self.eval_or_first_val(prog, 0, rest[0].value, pre_first, &tmp)!;
		self.apply_material_kwarg(&mat, "alpha_mode", vp, rest[0].line, rest[0].col, name)!;
		return val_mat(mat, self.ev.allocator);
	}
	if (name == "alpha_cutoff")
	{
		if (rest.len != 1) return self.arity_err(e, name, "1");
		Value tmp;
		defer tmp.free();
		Value* vp = self.eval_or_first_val(prog, 0, rest[0].value, pre_first, &tmp)!;
		self.apply_material_kwarg(&mat, "alpha_cutoff", vp, rest[0].line, rest[0].col, name)!;
		return val_mat(mat, self.ev.allocator);
	}

	if (rest.len != 1) return self.arity_err(e, name, "1");
	Value tmp;
	defer tmp.free();
	Value* vp = self.eval_or_first_val(prog, 0, rest[0].value, pre_first, &tmp)!;
	double factor = math::clamp(self.expect_num(vp, rest[0].line, rest[0].col, name)!, 0.0, 1.0);
	switch (name)
	{
		case "rough":
		case "roughness": mat.roughness = (float)factor;
		case "metal":
		case "metallic":  mat.metallic = (float)factor;
		case "alpha":     mat.base_color.w = (float)factor;
		default:          break;
	}
	return val_mat(mat, self.ev.allocator);
}

fn Value? EvalCtx.eval_material_builtin(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	String name = e.call.callee;
	if (name == "pbr" || name == "material") return self.eval_mat_pbr(prog, e, args, piped);
	if (name == "preset") return self.eval_mat_preset(prog, e, args, piped);

	// Pipeable material modifiers: extract optional piped or leading material target once.
	MaterialDef mat = mesh::default_material();
	mat.name = {};
	Value first_val;
	defer first_val.free();
	Value* pre_first = null;
	CallArg[] rest = args;
	List {mesh::NodeAnimBinding}* pending_anims = null;

	if (piped != null)
	{
		if (piped.kind != MATERIAL)
		{
			self.set_errorf(e.line, e.col, "'%s' modifier requires a material target", name);
			return EVAL_ERROR~;
		}
		mat = *piped.mat;
		mat.name = {};
		pending_anims = piped.pending_mat_anims;
	}
	else if (args.len > 0 && args[0].name.len == 0)
	{
		first_val = self.eval_expr(prog, args[0].value)!;
		if (first_val.kind == MATERIAL)
		{
			mat = *first_val.mat;
			mat.name = {};
			pending_anims = first_val.pending_mat_anims;
			rest = args[1..];
		}
		else
		{
			pre_first = &first_val;
		}
	}

	Value out;
	switch (name)
	{
		case "emissive":     out = self.eval_mat_mod_emissive(prog, e, mat, rest, pre_first)!;
		case "sheen":        out = self.eval_mat_mod_sheen(prog, e, mat, rest, pre_first)!;
		case "clearcoat":    out = self.eval_mat_mod_clearcoat(prog, mat, rest, pre_first)!;
		case "ior":
		case "dispersion":   out = self.eval_mat_mod_single_kw(prog, e, name, mat, rest, pre_first)!;
		case "unlit":        out = self.eval_mat_mod_unlit(prog, e, mat, rest, pre_first)!;
		case "anisotropy":   out = self.eval_mat_mod_anisotropy(prog, mat, rest, pre_first)!;
		case "specular":     out = self.eval_mat_mod_specular(prog, mat, rest, pre_first)!;
		case "transmission": out = self.eval_mat_mod_transmission(prog, mat, rest, pre_first)!;
		case "volume":       out = self.eval_mat_mod_volume(prog, mat, rest, pre_first)!;
		default:             out = self.eval_mat_mod_simple(prog, e, name, mat, rest, pre_first)!;
	}
	if (pending_anims != null)
	{
		out.pending_mat_anims = clone_pending_mat_anims(pending_anims, self.ev.allocator);
	}
	return out;
}

// --- Inline material registration & color / mat operators ---

fn MatId EvalCtx.upsert_inline_material(&self, MaterialDef def) => @pool()
{
	MaterialDef copy = def;
	sz n = self.ev.scene.materials.len();
	String cname = string::tformat("__inline_%d", n);
	while (self.ev.scene.mat_map.has_key(cname))
	{
		n++;
		cname = string::tformat("__inline_%d", n);
	}
	copy.name = cname;
	return self.ev.scene.upsert_material(copy);
}

fn Vec4f? EvalCtx.parse_color_args(&self, Program* prog, CallArg[] args, Value* pre_first, sz line, sz col)
{
	self.reject_kwargs(args, "color")!;
	if (args.len == 1)
	{
		Value tmp;
		defer tmp.free();
		Value* vp = self.eval_or_first_val(prog, 0, args[0].value, pre_first, &tmp)!;
		return self.expect_color(vp, args[0].line, args[0].col, "color");
	}
	if (args.len == 3 || args.len == 4)
	{
		double[4] ch = { 0, 0, 0, 1 };
		for (sz i = 0; i < args.len; i++)
		{
			Value tmp;
			defer tmp.free();
			Value* vp = self.eval_or_first_val(prog, i, args[i].value, pre_first, &tmp)!;
			ch[i] = math::clamp(self.expect_num(vp, args[i].line, args[i].col, "color channel")!, 0.0, 1.0);
		}
		return { (float)ch[0], (float)ch[1], (float)ch[2], (float)ch[3] };
	}
	self.set_error(line, col, "color() expects '#hex', (r, g, b[, a]), or 3-4 numeric channels");
	return EVAL_ERROR~;
}

fn Vec4f? EvalCtx.parse_mesh_color_args(
	&self,
	Program* prog,
	CallArg[] args,
	sz line,
	sz col,
	FaceSelector* faces_out,
	bool* has_faces_out)
{
	*has_faces_out = false;
	CallArg[4] color_args;
	sz n_color = 0;

	foreach (arg : args)
	{
		if (arg.name == "faces")
		{
			*faces_out = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			*has_faces_out = true;
		}
		else if (arg.name.len > 0)
		{
			self.set_errorf(arg.line, arg.col, "'color' does not accept keyword argument '%s'", arg.name);
			return EVAL_ERROR~;
		}
		else
		{
			if (n_color >= 4)
			{
				self.set_error(arg.line, arg.col, "color() expects '#hex', (r, g, b[, a]), or 3-4 numeric channels");
				return EVAL_ERROR~;
			}
			color_args[n_color++] = arg;
		}
	}

	return self.parse_color_args(prog, color_args[:n_color], null, line, col);
}

fn Value? EvalCtx.apply_mesh_color(&self, Program* prog, Value* target, CallArg[] args, sz line, sz col)
{
	FaceSelector faces_sel;
	bool has_faces = false;
	Vec4f rgba = self.parse_mesh_color_args(prog, args, line, col, &faces_sel, &has_faces)!;
	MaterialDef def = mesh::default_material();
	def.base_color = rgba;
	MatId id = self.upsert_inline_material(def);
	Value out = *target;
	*target = {};
	if (has_faces)
	{
		mesh::op_set_faces_material(out.mesh, faces_sel, id);
	}
	else
	{
		out.mesh.set_material(id);
	}
	return out;
}

fn Value? EvalCtx.eval_color_builtin(&self, Program* prog, Expr e, CallArg[] args, Value* piped)
{
	if (piped != null)
	{
		if (piped.kind == MESH) return self.apply_mesh_color(prog, piped, args, e.line, e.col);
		if (piped.kind == MATERIAL)
		{
			Vec4f rgba = self.parse_color_args(prog, args, null, e.line, e.col)!;
			MaterialDef mat = *piped.mat;
			mat.name = {};
			mat.base_color = rgba;
			Value out = val_mat(mat, self.ev.allocator);
			out.pending_mat_anims = clone_pending_mat_anims(piped.pending_mat_anims, self.ev.allocator);
			return out;
		}
		self.set_error(e.line, e.col, "color() pipe target must be a mesh or material");
		return EVAL_ERROR~;
	}

	if (args.len == 0)
	{
		self.set_error(e.line, e.col, "color() expects '#hex', (r, g, b[, a]), or 3-4 numeric channels");
		return EVAL_ERROR~;
	}

	Value first;
	defer first.free();
	bool eval_first = (args[0].name.len == 0);
	if (eval_first) first = self.eval_expr(prog, args[0].value)!;

	if (eval_first && first.kind == MESH)
	{
		return self.apply_mesh_color(prog, &first, args[1..], e.line, e.col);
	}
	if (eval_first && first.kind == MATERIAL)
	{
		Vec4f rgba = self.parse_color_args(prog, args[1..], null, e.line, e.col)!;
		MaterialDef mat = *first.mat;
		mat.name = {};
		mat.base_color = rgba;
		Value out = val_mat(mat, self.ev.allocator);
		out.pending_mat_anims = clone_pending_mat_anims(first.pending_mat_anims, self.ev.allocator);
		return out;
	}

	Vec4f rgba = self.parse_color_args(prog, args, eval_first ? &first : null, e.line, e.col)!;
	MaterialDef mat = mesh::default_material();
	mat.name = {};
	mat.base_color = rgba;
	return val_mat(mat, self.ev.allocator);
}

fn bool? EvalCtx.try_compile_inline_tex_mat(
	&self,
	Program* prog,
	ExprId expr_id,
	sz line,
	sz col,
	MatId* out_id,
	DString* err_out) => @pool()
{
	tex::TexBinding[] bindings = self.collect_tex_bindings(tmem);
	tex::TexMacroBinding[] macros = self.collect_tex_macros(tmem);
	tex::TexMaterialBinding[] materials = self.collect_tex_materials(tmem);
	tex::TexProgram? compiled = tex::compile_tex_program(
		prog,
		expr_id,
		bindings,
		self.ev.allocator,
		err_out,
		self.ev.base_dir,
		self.ev.sandbox_root,
		macros,
		materials,
		&self.res.warnings,
		self.ev.allocator
	);
	if (try tp = compiled)
	{
		*out_id = self.upsert_inline_tex_material(tp);
		return true;
	}
	if (expr_uses_tex_pipe_ops(prog, expr_id))
	{
		if (err_out.len() > 0)
		{
			self.ev.err_buf.clear();
			self.ev.err_buf.append_string(err_out.str_view());
		}
		else
		{
			self.set_error(line, col, "Failed to compile inline procedural Tex-Pipe material");
		}
		return EVAL_ERROR~;
	}
	return false;
}

fn Value? EvalCtx.eval_op_mat(&self, Program* prog, Expr e, Value* target, CallArg[] args)
{
	if (args.len == 0)
	{
		self.set_error(e.line, e.col, "mat() requires a material, material name, or PBR keyword properties");
		return EVAL_ERROR~;
	}

	bool has_first_pos = false;
	ExprId first_pos_expr = NO_EXPR;
	sz first_pos_line = e.line;
	sz first_pos_col = e.col;
	bool has_overrides = false;
	bool has_faces = false;
	FaceSelector faces_sel;
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			if (pos > 0)
			{
				self.set_error(arg.line, arg.col, "mat() accepts at most 1 positional material/name argument");
				return EVAL_ERROR~;
			}
			first_pos_expr = arg.value;
			first_pos_line = arg.line;
			first_pos_col = arg.col;
			has_first_pos = true;
			pos++;
		}
		else if (arg.name == "faces")
		{
			faces_sel = self.parse_face_selector_arg(prog, arg.value, arg.line, arg.col)!;
			has_faces = true;
		}
		else
		{
			has_overrides = true;
		}
	}

	if (!has_first_pos && !has_overrides)
	{
		self.set_error(e.line, e.col, "mat() requires a material, material name, or PBR keyword properties");
		return EVAL_ERROR~;
	}

	// Inline procedural Tex-Pipe/graph expressions (e.g. `mat(preset(...) | hex(...))`, `mat({ ... })`, `mat(a | mat_blend(b))`).
	DString tex_err;
	tex_err.init(self.ev.allocator);
	defer tex_err.free();
	bool tried_tex = false;

	List {ExprId} trailing_anim_calls;
	trailing_anim_calls.init(self.ev.allocator);
	defer trailing_anim_calls.free();
	ExprId core_pos_expr = has_first_pos
		? unwrap_trailing_anim_pipes(prog, first_pos_expr, &trailing_anim_calls)
		: NO_EXPR;

	bool should_try_inline_tex = false;
	if (has_first_pos && !has_overrides && prog.expr(core_pos_expr).kind != IDENT)
	{
		@pool()
		{
			tex::TexMacroBinding[] macros = self.collect_tex_macros(tmem);
			tex::TexMaterialBinding[] materials = self.collect_tex_materials(tmem);
			should_try_inline_tex = expr_starts_with_tex_base(prog, core_pos_expr, materials, macros);
		};
	}

	if (should_try_inline_tex)
	{
		tried_tex = true;
		MatId tex_mat_id = 0;
		if (self.try_compile_inline_tex_mat(prog, core_pos_expr, first_pos_line, first_pos_col, &tex_mat_id, &tex_err)!)
		{
			if (trailing_anim_calls.len() > 0)
			{
				MaterialDef reg_def = self.ev.scene.material_of(tex_mat_id);
				Value reg_val = val_mat(reg_def, self.ev.allocator);
				defer reg_val.free();
				self.apply_trailing_anim_pipes(prog, &reg_val, trailing_anim_calls.array_view(), reg_def.name)!;
			}
			if (has_faces)
			{
				mesh::op_set_faces_material(target.mesh, faces_sel, tex_mat_id);
			}
			else
			{
				target.mesh.set_material(tex_mat_id);
			}
			Value out = *target;
			*target = {};
			return out;
		}
	}

	Value first_pos;
	defer first_pos.free();
	if (has_first_pos)
	{
		Value? eval_pos = self.eval_expr(prog, core_pos_expr);
		if (catch err = eval_pos)
		{
			if (tried_tex && tex_err.len() > 0)
			{
				self.ev.err_buf.clear();
				self.ev.err_buf.append_string(tex_err.str_view());
			}
			return err~;
		}
		first_pos = eval_pos;
	}

	MaterialDef mat = mesh::default_material();
	mat.name = {};
	String requested_name = "";
	bool reuse_existing = false;
	MatId existing_id = 0;

	if (has_first_pos)
	{
		if (first_pos.kind == MATERIAL)
		{
			mat = *first_pos.mat;
			requested_name = first_pos.mat.name;
			if (!has_overrides && requested_name.len > 0)
			{
				if (try found_id = self.ev.scene.find_material(requested_name))
				{
					if (material_props_equal(self.ev.scene.material_of(found_id), mat))
					{
						reuse_existing = true;
						existing_id = found_id;
					}
				}
			}
		}
		else if (first_pos.kind == STRING)
		{
			requested_name = first_pos.str;
			if (requested_name.len == 0)
			{
				self.set_error(e.line, e.col, "mat() material name cannot be empty");
				return EVAL_ERROR~;
			}
			if (try found_id = self.ev.scene.find_material(requested_name))
			{
				mat = self.ev.scene.material_of(found_id);
				if (!has_overrides)
				{
					reuse_existing = true;
					existing_id = found_id;
				}
			}
			else if (!has_overrides)
			{
				self.set_errorf(e.line, e.col, "Unknown material '%s'", requested_name);
				return EVAL_ERROR~;
			}
		}
		else
		{
			self.set_error(e.line, e.col, "mat() first argument must be a material or material name string");
			return EVAL_ERROR~;
		}
	}

	MaterialOverrideState ov = material_override_begin(&mat);
	foreach (arg : args)
	{
		if (arg.name.len == 0 || arg.name == "faces") continue;
		Value v = self.eval_expr(prog, arg.value)!;
		defer v.free();
		self.apply_material_override_kwarg(&mat, &ov, arg.name, &v, arg.line, arg.col, "mat")!;
	}
	material_override_finish(&mat, &ov);

	MatId mat_id;
	if (reuse_existing)
	{
		mat_id = existing_id;
	}
	else if (requested_name.len > 0 && !self.ev.scene.mat_map.has_key(requested_name))
	{
		mat.name = requested_name;
		mat_id = self.ev.scene.upsert_material(mat);
	}
	else
	{
		// Anonymous inline material or override of an existing scene material.
		mat_id = self.upsert_inline_material(mat);
	}

	if (has_first_pos && first_pos.kind == MATERIAL)
	{
		self.flush_pending_mat_anims(&first_pos, self.ev.scene.material_of(mat_id).name);
	}
	if (trailing_anim_calls.len() > 0)
	{
		MaterialDef reg_def = self.ev.scene.material_of(mat_id);
		Value reg_val = val_mat(reg_def, self.ev.allocator);
		defer reg_val.free();
		self.apply_trailing_anim_pipes(prog, &reg_val, trailing_anim_calls.array_view(), reg_def.name)!;
	}

	if (has_faces)
	{
		mesh::op_set_faces_material(target.mesh, faces_sel, mat_id);
	}
	else
	{
		target.mesh.set_material(mat_id);
	}
	Value out = *target;
	*target = {};
	return out;
}

fn MatId? EvalCtx.resolve_material_slot_arg(&self, Value* v, sz line, sz col, String op_name) => @pool()
{
	if (v.kind == NUMBER)
	{
		long idx = self.expect_long(v, line, col, string::tformat("%s material", op_name))!;
		if (idx < 0 || idx >= (long)self.ev.scene.materials.len())
		{
			self.set_errorf(line, col, "%s(): material slot %d out of range", op_name, idx);
			return EVAL_ERROR~;
		}
		return (MatId)idx;
	}
	if (v.kind == STRING)
	{
		if (v.str.len == 0 || v.str == "inherit") return (MatId)0;
		MatId? found = self.ev.scene.find_material(v.str);
		if (catch found)
		{
			self.set_errorf(line, col, "%s(): unknown material '%s'", op_name, v.str);
			return EVAL_ERROR~;
		}
		return found;
	}
	if (v.kind == MATERIAL)
	{
		String name = v.mat.name;
		MatId mat_id;
		if (name.len > 0)
		{
			if (try existing_id = self.ev.scene.find_material(name))
			{
				if (material_props_equal(self.ev.scene.material_of(existing_id), *v.mat))
				{
					self.flush_pending_mat_anims(v, self.ev.scene.material_of(existing_id).name);
					return existing_id;
				}
				mat_id = self.upsert_inline_material(*v.mat);
			}
			else
			{
				mat_id = self.ev.scene.upsert_material(*v.mat);
			}
		}
		else
		{
			mat_id = self.upsert_inline_material(*v.mat);
		}
		self.flush_pending_mat_anims(v, self.ev.scene.material_of(mat_id).name);
		return mat_id;
	}
	self.set_errorf(line, col, "%s() material must be a material, material name, or slot index", op_name);
	return EVAL_ERROR~;
}
