<*
 Material pipeline stage compilers, external program inlining, and `load_mat` assembly.

 Compiles PBR base/layer/blend/pattern/extension stages, pre-made texture pack loading,
 external `TexProgram` merging with register/descriptor relocation, and material pipe dispatch.
*>
module kiln::tex;

import std::collections::list;
import std::io::file;
import std::math;
import std::math::vector;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;

// --- External `TexProgram` merging / inlining ---

fn void relocate_expr_ref(TexExprRef* ref, uint code_base) @local @inline
{
	if (ref.valid && !ref.is_const)
	{
		ref.start += code_base;
	}
}

fn void relocate_color_val(TexColorVal* cv, uint code_base) @local @inline
{
	if (cv.valid && cv.is_dynamic)
	{
		relocate_expr_ref(&cv.expr, code_base);
	}
}

struct ExtRegUsage @local
{
	uint sregs;
	uint cregs;
	uint pregs;
	ushort mreg_mask;
}

struct ExtRelocBases @local
{
	uint code_base;
	uint sreg_base;
	uint creg_base;
	uint preg_base;
	int color_base;
	int grad_base;
	int curve_base;
	int img_base;
	int warp_base;
	int scatter_base;
	int decal_base;
	int pass_base;
	uint setup_base;
	int seed_bias;
}

fn ExtRegUsage scan_ext_reg_usage(TexProgram* ext) @local
{
	ExtRegUsage u;
	foreach (op : ext.code)
	{
		switch (op.op)
		{
			case LOAD_SREG:
			case STORE_SREG:
				if (op.target >= 0 && (uint)op.target + 1 > u.sregs) u.sregs = (uint)op.target + 1;
			case LOAD_CREG:
			case STORE_CREG:
				if (op.target >= 0 && (uint)op.target + 1 > u.cregs) u.cregs = (uint)op.target + 1;
			case EVAL_TILE_GRID:
			case EVAL_VORONOI:
			case EVAL_PLANKS:
			case EVAL_CRACKS:
			case EVAL_WOOD_GRAIN:
			case EVAL_UNEVEN_BRICKS:
			case EVAL_WEAVE_GRID:
			case EVAL_TILER:
			case EVAL_SPLATTER:
			case LOAD_PAT_FIELD:
				if (op.target >= 0 && (uint)op.target + 1 > u.pregs) u.pregs = (uint)op.target + 1;
			case EVAL_SCATTER:
				if (op.aux >= 0 && (uint)op.aux + 1 > u.pregs) u.pregs = (uint)op.aux + 1;
			default:
				break;
		}
	}
	foreach (&w : ext.warps)
	{
		if (w.kind == CELL_UV_SCALAR || w.kind == CELL_UV_COLOR || w.kind == CELL_UV_PATTERN)
		{
			if (w.pat_reg >= 0 && (uint)w.pat_reg + 1 > u.pregs) u.pregs = (uint)w.pat_reg + 1;
		}
	}

	u.mreg_mask = (ushort)(1u << (ext.output_mat_reg < (uint)TEX_VM_MREG_CAP ? ext.output_mat_reg : 0u));
	foreach (&l : ext.layers)
	{
		if (l.dst_mat_reg < (uint)TEX_VM_MREG_CAP) u.mreg_mask |= (ushort)(1u << l.dst_mat_reg);
		if (l.kind == MAT_COPY || l.kind == MAT_BLEND)
		{
			if (l.src_mat_reg < (uint)TEX_VM_MREG_CAP) u.mreg_mask |= (ushort)(1u << l.src_mat_reg);
		}
	}
	return u;
}

fn void TexCompiler.relocate_ext_code(&self, TexProgram* ext, ExtRelocBases b)
{
	foreach (raw_op : ext.code)
	{
		TexExprOp op = raw_op;
		switch (op.op)
		{
			case JUMP:
			case JUMP_IF_FALSE:
			case JUMP_IF_TRUE:
				op.target += (int)b.code_base;
			case LOAD_SREG:
			case STORE_SREG:
				op.target += (int)b.sreg_base;
			case LOAD_CREG:
			case STORE_CREG:
				op.target += (int)b.creg_base;
			case EVAL_TILE_GRID:
			case EVAL_VORONOI:
			case EVAL_PLANKS:
			case EVAL_CRACKS:
			case EVAL_WOOD_GRAIN:
			case EVAL_UNEVEN_BRICKS:
			case EVAL_WEAVE_GRID:
				if (op.target >= 0) op.target += (int)b.preg_base;
				int old_bias = op.aux >> 3;
				op.aux = ((old_bias + b.seed_bias) << 3) | (op.aux & 7);
			case EVAL_TILER:
			case EVAL_SPLATTER:
				if (op.target >= 0) op.target += (int)b.preg_base;
				int old_bias = op.aux >> 7;
				op.aux = ((old_bias + b.seed_bias) << 7) | (op.aux & 0x7F);
			case EVAL_SCATTER:
				op.target += b.scatter_base;
				if (op.aux >= 0) op.aux += (int)b.preg_base;
			case LOAD_PAT_FIELD:
				op.target += (int)b.preg_base;
			case NOISE_PERLIN:
			case NOISE_FBM:
			case NOISE_RIDGED:
			case NOISE_WARPED:
			case NOISE_WORLEY:
			case NOISE_WORLEY_EDGE:
			case NOISE_BRUSHED:
			case NOISE_SCRATCHES:
			case NOISE_FIBERS:
			case NOISE_DRIPS:
			case NOISE_CELL_ID:
			case NOISE_FBM_ANISO:
			case NOISE_HAMMERED:
			case NOISE_MICRO_PITTING:
			case NOISE_GRUNGE:
				op.aux += b.seed_bias;
			case PUSH_COLOR:
				op.target += b.color_base;
			case GRADIENT_MAP:
				op.target += b.grad_base;
			case FN_CURVE:
				op.target += b.curve_base;
			case SAMPLE_IMAGE_COLOR:
			case SAMPLE_IMAGE_GRAY:
				op.target += b.img_base;
			case EVAL_WARP:
				op.target += b.warp_base;
			case EVAL_DECAL:
				op.target += b.decal_base;
			case READ_BUF:
				op.target += b.pass_base;
			default:
				break;
		}
		self.prog.code.push(op);
	}
}

fn void TexCompiler.relocate_ext_descriptors(&self, TexProgram* ext, ExtRelocBases b, uint[] mreg_map)
{
	foreach (raw_w : ext.warps)
	{
		TexWarpDesc w = raw_w;
		relocate_expr_ref(&w.target, b.code_base);
		relocate_expr_ref(&w.field_a, b.code_base);
		relocate_expr_ref(&w.field_b, b.code_base);
		relocate_expr_ref(&w.field_c, b.code_base);
		relocate_expr_ref(&w.intensity, b.code_base);
		relocate_expr_ref(&w.rot_deg, b.code_base);
		relocate_expr_ref(&w.jitter_rot, b.code_base);
		relocate_expr_ref(&w.jitter_offset, b.code_base);
		relocate_expr_ref(&w.jitter_scale, b.code_base);
		relocate_expr_ref(&w.uv_scale, b.code_base);
		if (w.kind == CELL_UV_SCALAR || w.kind == CELL_UV_COLOR || w.kind == CELL_UV_PATTERN)
		{
			w.pat_reg += (int)b.preg_base;
			w.seed_bias += b.seed_bias;
		}
		self.prog.warps.push(w);
	}

	foreach (raw_sc : ext.scatters)
	{
		TexScatterDesc sc = raw_sc;
		relocate_expr_ref(&sc.stamp_expr, b.code_base);
		relocate_expr_ref(&sc.cols, b.code_base);
		relocate_expr_ref(&sc.rows, b.code_base);
		relocate_expr_ref(&sc.layers, b.code_base);
		relocate_expr_ref(&sc.density, b.code_base);
		relocate_expr_ref(&sc.scale, b.code_base);
		relocate_expr_ref(&sc.pos_jitter, b.code_base);
		relocate_expr_ref(&sc.rot_deg, b.code_base);
		relocate_expr_ref(&sc.rot_jitter, b.code_base);
		relocate_expr_ref(&sc.scale_jitter, b.code_base);
		relocate_expr_ref(&sc.vary, b.code_base);
		relocate_expr_ref(&sc.seed_off, b.code_base);
		sc.seed_bias += b.seed_bias;
		self.prog.scatters.push(sc);
	}

	foreach (raw_d : ext.decals)
	{
		TexDecalDesc d = raw_d;
		relocate_expr_ref(&d.target, b.code_base);
		relocate_expr_ref(&d.pos_x, b.code_base);
		relocate_expr_ref(&d.pos_y, b.code_base);
		relocate_expr_ref(&d.pos_z, b.code_base);
		relocate_expr_ref(&d.dir_x, b.code_base);
		relocate_expr_ref(&d.dir_y, b.code_base);
		relocate_expr_ref(&d.dir_z, b.code_base);
		relocate_expr_ref(&d.up_x, b.code_base);
		relocate_expr_ref(&d.up_y, b.code_base);
		relocate_expr_ref(&d.up_z, b.code_base);
		relocate_expr_ref(&d.size_x, b.code_base);
		relocate_expr_ref(&d.size_y, b.code_base);
		relocate_expr_ref(&d.depth, b.code_base);
		relocate_expr_ref(&d.mirror_x, b.code_base);
		relocate_expr_ref(&d.border_fade, b.code_base);
		relocate_expr_ref(&d.normal_falloff, b.code_base);
		if (d.kind == DECAL_IMAGE && d.image_idx >= 0) d.image_idx += b.img_base;
		if (d.height_img >= 0) d.height_img += b.img_base;
		if (d.normal_img >= 0) d.normal_img += b.img_base;
		self.prog.decals.push(d);
	}

	foreach (raw_p : ext.spatial_passes)
	{
		TexSpatialPass sp = raw_p;
		relocate_expr_ref(&sp.input_expr, b.code_base);
		relocate_expr_ref(&sp.fallback_expr, b.code_base);
		sp.setup_count += b.setup_base;
		self.prog.spatial_passes.push(sp);
	}

	foreach (raw_sr : ext.setup_ops)
	{
		TexExprRef sr = raw_sr;
		relocate_expr_ref(&sr, b.code_base);
		self.prog.setup_ops.push(sr);
	}

	foreach (raw_l : ext.layers)
	{
		TexLayer l = raw_l;
		l.dst_mat_reg = mreg_map[l.dst_mat_reg < (uint)TEX_VM_MREG_CAP ? l.dst_mat_reg : 0u];
		if (l.kind == MAT_COPY || l.kind == MAT_BLEND)
		{
			l.src_mat_reg = mreg_map[l.src_mat_reg < (uint)TEX_VM_MREG_CAP ? l.src_mat_reg : 0u];
		}
		if (l.kind == IMAGE) l.image_idx += (sz)b.img_base;
		if (l.kind == DECAL_PROJ) l.decal_idx += b.decal_base;
		relocate_color_val(&l.color_a, b.code_base);
		relocate_color_val(&l.color_b, b.code_base);
		relocate_expr_ref(&l.mask, b.code_base);
		relocate_expr_ref(&l.opacity, b.code_base);
		relocate_expr_ref(&l.height_contrast, b.code_base);
		relocate_expr_ref(&l.height_offset, b.code_base);
		relocate_expr_ref(&l.rough_a, b.code_base);
		relocate_expr_ref(&l.rough_b, b.code_base);
		relocate_expr_ref(&l.metal, b.code_base);
		relocate_expr_ref(&l.height, b.code_base);
		relocate_expr_ref(&l.bump, b.code_base);
		relocate_expr_ref(&l.detail_bump, b.code_base);
		relocate_expr_ref(&l.normal_strength, b.code_base);
		relocate_color_val(&l.normal_map, b.code_base);
		relocate_expr_ref(&l.alpha, b.code_base);
		relocate_expr_ref(&l.ao, b.code_base);
		relocate_expr_ref(&l.emissive_strength, b.code_base);
		relocate_color_val(&l.sheen_color, b.code_base);
		relocate_expr_ref(&l.sheen_rough, b.code_base);
		relocate_expr_ref(&l.clearcoat, b.code_base);
		relocate_expr_ref(&l.clearcoat_rough, b.code_base);
		relocate_expr_ref(&l.clearcoat_bump, b.code_base);
		relocate_expr_ref(&l.anisotropy, b.code_base);
		relocate_expr_ref(&l.anisotropy_rot, b.code_base);
		relocate_expr_ref(&l.specular, b.code_base);
		relocate_color_val(&l.specular_color, b.code_base);
		relocate_expr_ref(&l.transmission, b.code_base);
		relocate_expr_ref(&l.thickness, b.code_base);
		relocate_expr_ref(&l.scale, b.code_base);
		relocate_expr_ref(&l.param_a, b.code_base);
		relocate_expr_ref(&l.param_b, b.code_base);
		relocate_expr_ref(&l.param_c, b.code_base);
		relocate_expr_ref(&l.param_d, b.code_base);
		relocate_expr_ref(&l.param_e, b.code_base);
		relocate_expr_ref(&l.vary, b.code_base);
		relocate_expr_ref(&l.strength, b.code_base);
		relocate_expr_ref(&l.height_mid, b.code_base);
		relocate_expr_ref(&l.height_strength, b.code_base);
		relocate_expr_ref(&l.cavity_strength, b.code_base);
		self.prog.layers.push(l);
	}

	uint ext_out = ext.output_mat_reg < (uint)TEX_VM_MREG_CAP ? ext.output_mat_reg : 0u;
	if (mreg_map[ext_out] == 0u)
	{
		foreach (&raw_el : ext.export_layers)
		{
			TexExportLayerDesc el = *raw_el;
			el.name = raw_el.name.len > 0 ? raw_el.name.copy(self.prog.allocator) : "";
			el.mask_attribute = raw_el.mask_attribute.len > 0 ? raw_el.mask_attribute.copy(self.prog.allocator) : "";
			relocate_color_val(&el.color, b.code_base);
			relocate_expr_ref(&el.rough, b.code_base);
			relocate_expr_ref(&el.metal, b.code_base);
			relocate_expr_ref(&el.height, b.code_base);
			relocate_color_val(&el.normal_map, b.code_base);
			relocate_expr_ref(&el.normal_strength, b.code_base);
			relocate_color_val(&el.emissive, b.code_base);
			relocate_expr_ref(&el.emissive_strength, b.code_base);
			relocate_expr_ref(&el.detail, b.code_base);
			relocate_expr_ref(&el.mask, b.code_base);
			if (el.pack_albedo_img >= 0) el.pack_albedo_img += b.img_base;
			if (el.pack_normal_img >= 0) el.pack_normal_img += b.img_base;
			self.prog.export_layers.push(el);
		}
	}
}

fn void TexCompiler.merge_ext_program_metadata(&self, TexProgram* ext, uint dst_mreg, int img_base)
{
	if (ext.is_procedural) self.prog.is_procedural = true;
	if (ext.uses_thickness) self.prog.uses_thickness = true;
	if (ext.uses_seams) self.prog.uses_seams = true;
	if (ext.uses_detail_bump) self.prog.uses_detail_bump = true;
	if (ext.uses_normal_strength) self.prog.uses_normal_strength = true;
	if (ext.uses_normal_map) self.prog.uses_normal_map = true;
	if (ext.uses_uv_images) self.prog.uses_uv_images = true;
	if (ext.uses_sheen) self.prog.uses_sheen = true;
	if (ext.uses_clearcoat) self.prog.uses_clearcoat = true;
	if (ext.uses_clearcoat_bump) self.prog.uses_clearcoat_bump = true;
	if (ext.uses_anisotropy) self.prog.uses_anisotropy = true;
	if (ext.uses_specular) self.prog.uses_specular = true;
	if (ext.uses_transmission) self.prog.uses_transmission = true;
	if (ext.uses_volume) self.prog.uses_volume = true;

	if (!self.props_set.double_sided && ext.double_sided)
	{
		self.prog.double_sided = true;
		if (dst_mreg == 0u) self.props_set.double_sided = true;
	}
	if (!self.props_set.alpha_mode && ext.alpha_mode != AUTO)
	{
		self.prog.alpha_mode = ext.alpha_mode;
		if (dst_mreg == 0u) self.props_set.alpha_mode = true;
	}
	if (!self.props_set.alpha_cutoff && ext.has_alpha_cutoff)
	{
		self.prog.alpha_cutoff = ext.alpha_cutoff;
		self.prog.has_alpha_cutoff = true;
		if (dst_mreg == 0u) self.props_set.alpha_cutoff = true;
	}
	if (dst_mreg == 0u && self.prog.layers.len() == ext.layers.len() && ext.direct.enabled)
	{
		DirectTexDesc d = ext.direct;
		if (d.albedo_img >= 0) d.albedo_img += img_base;
		if (d.normal_img >= 0) d.normal_img += img_base;
		if (d.orm_img >= 0) d.orm_img += img_base;
		if (d.ao_img >= 0) d.ao_img += img_base;
		if (d.rough_img >= 0) d.rough_img += img_base;
		if (d.metal_img >= 0) d.metal_img += img_base;
		if (d.height_img >= 0) d.height_img += img_base;
		if (d.emissive_img >= 0) d.emissive_img += img_base;
		self.prog.direct = d;
		if (ext.tileable && !self.props_set.tileable) self.load_mat_implicit_tileable = true;
	}
	if (!self.props_set.attenuation && ext.has_attenuation)
	{
		self.prog.has_attenuation = true;
		self.prog.attenuation_distance = ext.attenuation_distance;
		self.prog.attenuation_color = ext.attenuation_color;
		if (dst_mreg == 0u) self.props_set.attenuation = true;
	}
	if (!self.props_set.dispersion && ext.dispersion > 1e-6f)
	{
		self.prog.dispersion = ext.dispersion;
		if (dst_mreg == 0u) self.props_set.dispersion = true;
	}
	if (!self.props_set.ior && ext.has_ior)
	{
		self.prog.has_ior = true;
		self.prog.ior = ext.ior;
		if (dst_mreg == 0u) self.props_set.ior = true;
	}
	if (!self.props_set.unlit && ext.unlit)
	{
		self.prog.unlit = true;
		if (dst_mreg == 0u) self.props_set.unlit = true;
	}
	if (!self.props_set.tileable && ext.tileable)
	{
		self.prog.tileable = true;
		if (dst_mreg == 0u) self.props_set.tileable = true;
	}
	if (!self.props_set.flipbook && (ext.flipbook_cols > 1 || ext.flipbook_rows > 1))
	{
		self.prog.flipbook_cols = ext.flipbook_cols;
		self.prog.flipbook_rows = ext.flipbook_rows;
		if (!self.props_set.flipbook_loop) self.prog.flipbook_loop = ext.flipbook_loop;
		if (dst_mreg == 0u)
		{
			self.props_set.flipbook = true;
			self.props_set.flipbook_loop = true;
		}
	}
	if (!self.props_set.uv_scale
		&& (ext.has_uv_scale
			|| ((ext.uv_scale.x != 0.0f || ext.uv_scale.y != 0.0f)
				&& (ext.uv_scale.x != 1.0f || ext.uv_scale.y != 1.0f))))
	{
		self.prog.uv_scale = ext.uv_scale;
		self.prog.has_uv_scale = ext.has_uv_scale;
		if (dst_mreg == 0u && ext.has_uv_scale) self.props_set.uv_scale = true;
	}
	if (!self.props_set.uv_offset && (ext.uv_offset.x != 0.0f || ext.uv_offset.y != 0.0f))
	{
		self.prog.uv_offset = ext.uv_offset;
		if (dst_mreg == 0u) self.props_set.uv_offset = true;
	}
	if (!self.props_set.uv_rot && ext.uv_rot != 0.0f)
	{
		self.prog.uv_rot = ext.uv_rot;
		if (dst_mreg == 0u) self.props_set.uv_rot = true;
	}
	if (!self.props_set.world_uv && ext.has_world_uv)
	{
		self.prog.has_world_uv = true;
		self.prog.world_uv = (ext.world_uv.x > 0.0f && ext.world_uv.y > 0.0f) ? ext.world_uv : (Vec2f){ 1.0f, 1.0f };
		if (dst_mreg == 0u) self.props_set.world_uv = true;
	}
	if (!self.props_set.ktx_hint && ext.ktx_hint != AUTO)
	{
		self.prog.ktx_hint = ext.ktx_hint;
		if (dst_mreg == 0u) self.props_set.ktx_hint = true;
	}
}

fn void? TexCompiler.inline_external_program(&self, lang::Expr* e, TexProgram* ext, uint dst_mreg)
{
	ExtRegUsage u = scan_ext_reg_usage(ext);
	if (self.next_sreg + u.sregs > (uint)TEX_VM_SREG_CAP)
	{
		self.fail(e, "Merging material exceeds scalar register limit (64)");
		return TEX_COMPILE_ERROR~;
	}
	if (self.next_creg + u.cregs > (uint)TEX_VM_CREG_CAP)
	{
		self.fail(e, "Merging material exceeds color register limit (16)");
		return TEX_COMPILE_ERROR~;
	}
	if (self.next_preg + u.pregs > (uint)TEX_VM_PREG_CAP)
	{
		self.fail(e, "Merging material exceeds pattern register limit (16)");
		return TEX_COMPILE_ERROR~;
	}

	uint[TEX_VM_MREG_CAP] mreg_map;
	uint[TEX_VM_MREG_CAP] temp_mregs;
	sz temp_mreg_count = 0;
	defer
	{
		for (sz i = 0; i < temp_mreg_count; i++) self.free_mreg(temp_mregs[i]);
	}

	uint ext_out = ext.output_mat_reg < (uint)TEX_VM_MREG_CAP ? ext.output_mat_reg : 0u;
	mreg_map[ext_out] = dst_mreg;
	for (uint r = 0; r < (uint)TEX_VM_MREG_CAP; r++)
	{
		if (r == ext_out) continue;
		if ((u.mreg_mask & (ushort)(1u << r)) != 0)
		{
			uint mapped = self.alloc_mreg(e)!;
			mreg_map[r] = mapped;
			temp_mregs[temp_mreg_count++] = mapped;
		}
	}

	ExtRelocBases bases = {
		.code_base = (uint)self.prog.code.len(),
		.sreg_base = self.next_sreg,
		.creg_base = self.next_creg,
		.preg_base = self.next_preg,
		.color_base = (int)self.prog.const_colors.len(),
		.grad_base = (int)self.prog.gradients.len(),
		.curve_base = (int)self.prog.curves.len(),
		.img_base = (int)self.prog.images.len(),
		.warp_base = (int)self.prog.warps.len(),
		.scatter_base = (int)self.prog.scatters.len(),
		.decal_base = (int)self.prog.decals.len(),
		.pass_base = (int)self.prog.spatial_passes.len(),
		.setup_base = (uint)self.prog.setup_ops.len(),
		.seed_bias = (int)(ext.seed - self.prog.seed),
	};
	self.next_sreg += u.sregs;
	self.next_creg += u.cregs;
	self.next_preg += u.pregs;

	if (ext.const_colors.len() > 0) self.prog.const_colors.push_all(ext.const_colors.array_view());
	if (ext.gradients.len() > 0) self.prog.gradients.push_all(ext.gradients.array_view());
	if (ext.curves.len() > 0) self.prog.curves.push_all(ext.curves.array_view());
	foreach (&img : ext.images) self.prog.images.push(img.clone(self.prog.allocator));

	self.relocate_ext_code(ext, bases);
	self.relocate_ext_descriptors(ext, bases, mreg_map[..]);
	self.merge_ext_program_metadata(ext, dst_mreg, bases.img_base);
}

// --- Flat scene material emission ---

fn void TexCompiler.emit_flat_material_into(&self, mesh::MaterialDef mat, uint dst_mreg)
{
	bool has_emit = (mat.emissive.x > 1e-6f || mat.emissive.y > 1e-6f || mat.emissive.z > 1e-6f)
		&& mat.emissive_strength > 1e-6f;
	TexLayer layer = {
		.kind = BASE_PBR,
		.dst_mat_reg = dst_mreg,
		.color_a = {
			.valid = true,
			.has_alpha = true,
			.const_color = mat.base_color,
		},
		.rough_a = const_scalar_ref(mat.roughness),
		.metal = const_scalar_ref(mat.metallic),
		.alpha = const_scalar_ref(mat.base_color.w),
	};
	if (has_emit)
	{
		layer.color_b = {
			.valid = true,
			.const_color = { mat.emissive.x, mat.emissive.y, mat.emissive.z, 1.0f },
		};
		layer.emissive_strength = const_scalar_ref(mat.emissive_strength);
	}
	bool has_sheen = mat.sheen_color.x > 1e-6f || mat.sheen_color.y > 1e-6f || mat.sheen_color.z > 1e-6f;
	if (has_sheen || mat.sheen_roughness > 1e-6f)
	{
		if (has_sheen)
		{
			layer.sheen_color = {
				.valid = true,
				.const_color = { mat.sheen_color.x, mat.sheen_color.y, mat.sheen_color.z, 1.0f },
			};
		}
		layer.sheen_rough = const_scalar_ref(mat.sheen_roughness);
		self.prog.uses_sheen = true;
	}
	bool has_cc = mat.clearcoat > 1e-6f;
	if (has_cc || mat.clearcoat_roughness > 1e-6f)
	{
		if (has_cc) layer.clearcoat = const_scalar_ref(mat.clearcoat);
		layer.clearcoat_rough = const_scalar_ref(mat.clearcoat_roughness);
		self.prog.uses_clearcoat = true;
	}
	if (!self.props_set.ior && mat.has_ior)
	{
		self.prog.has_ior = true;
		self.prog.ior = mat.ior;
		if (dst_mreg == 0u) self.props_set.ior = true;
	}
	if (!self.props_set.unlit && mat.unlit)
	{
		self.prog.unlit = true;
		if (dst_mreg == 0u) self.props_set.unlit = true;
	}
	if (!self.props_set.double_sided && mat.double_sided)
	{
		self.prog.double_sided = true;
		if (dst_mreg == 0u) self.props_set.double_sided = true;
	}
	if (!self.props_set.alpha_mode && mat.alpha_mode != AUTO)
	{
		self.prog.alpha_mode = mat.alpha_mode;
		if (dst_mreg == 0u) self.props_set.alpha_mode = true;
	}
	if (!self.props_set.alpha_cutoff && mat.has_alpha_cutoff)
	{
		self.prog.alpha_cutoff = mat.alpha_cutoff;
		self.prog.has_alpha_cutoff = true;
		if (dst_mreg == 0u) self.props_set.alpha_cutoff = true;
	}
	if (!self.props_set.world_uv && mat.has_world_uv)
	{
		self.prog.has_world_uv = true;
		self.prog.world_uv = mat.effective_world_uv();
		if (dst_mreg == 0u) self.props_set.world_uv = true;
	}
	bool has_aniso = mat.anisotropy > 1e-6f;
	if (has_aniso || math::abs(mat.anisotropy_rotation) > 1e-6f)
	{
		if (has_aniso) layer.anisotropy = const_scalar_ref(mat.anisotropy);
		if (math::abs(mat.anisotropy_rotation) > 1e-6f)
		{
			layer.anisotropy_rot = const_scalar_ref((float)kmath::rad_to_deg((double)mat.anisotropy_rotation));
		}
		self.prog.uses_anisotropy = true;
	}
	if (mat.has_specular)
	{
		layer.specular = const_scalar_ref(mat.specular);
		layer.specular_color = {
			.valid = true,
			.const_color = { mat.specular_color.x, mat.specular_color.y, mat.specular_color.z, 1.0f },
		};
		self.prog.uses_specular = true;
	}
	if (mat.transmission > 1e-6f)
	{
		layer.transmission = const_scalar_ref(mat.transmission);
		self.prog.uses_transmission = true;
	}
	if (mat.thickness > 1e-6f)
	{
		layer.thickness = const_scalar_ref(mat.thickness);
		self.prog.uses_volume = true;
	}
	bool has_att_dist = mat.attenuation_distance > 1e-6f;
	Vec3f eff_att = mat.effective_attenuation_color();
	bool has_att_col = mat.has_volume
		&& (math::abs(eff_att.x - 1.0f) > 1e-5f
			|| math::abs(eff_att.y - 1.0f) > 1e-5f
			|| math::abs(eff_att.z - 1.0f) > 1e-5f);
	if (has_att_dist || has_att_col)
	{
		self.prog.uses_volume = true;
		if (!self.props_set.attenuation)
		{
			self.prog.has_attenuation = true;
			self.prog.attenuation_distance = has_att_dist ? mat.attenuation_distance : 0.0f;
			self.prog.attenuation_color = eff_att;
			if (dst_mreg == 0u) self.props_set.attenuation = true;
		}
	}
	else if (mat.has_volume)
	{
		self.prog.uses_volume = true;
	}
	if (!self.props_set.dispersion && mat.dispersion > 1e-6f)
	{
		self.prog.dispersion = mat.dispersion;
		if (dst_mreg == 0u) self.props_set.dispersion = true;
	}
	self.prog.layers.push(layer);
}

// --- Constant stage argument parsers ---

fn bool? TexCompiler.compile_const_bool_arg(&self, lang::ExprId id, String what)
{
	TexExprRef r = self.compile_scalar(id)!;
	if (!r.is_const)
	{
		self.fail_fmt(self.ast.expr(id), "%s must be a constant boolean", what);
		return TEX_COMPILE_ERROR~;
	}
	return r.const_val != 0.0f;
}

fn Vec2f? TexCompiler.compile_const_vec2_arg(&self, lang::ExprId id, String what, bool allow_scalar, bool reject_zero)
{
	lang::Expr* e = self.ast.expr(id);
	TexExprRef[2] refs = self.compile_vec2_exprs(id, what, allow_scalar)!;
	if (!refs[0].is_const || !refs[1].is_const)
	{
		self.fail_fmt(e, "%s components must be constant numbers", what);
		return TEX_COMPILE_ERROR~;
	}
	Vec2f out = { refs[0].const_val, refs[1].const_val };
	if (!math::is_finite(out.x) || !math::is_finite(out.y))
	{
		self.fail_fmt(e, "%s must be finite numbers", what);
		return TEX_COMPILE_ERROR~;
	}
	if (reject_zero && (math::abs(out.x) <= 1e-6f || math::abs(out.y) <= 1e-6f))
	{
		self.fail_fmt(e, "%s components must be non-zero", what);
		return TEX_COMPILE_ERROR~;
	}
	return out;
}

fn bool? TexCompiler.compile_const_world_uv_arg(&self, lang::ExprId id, String what, Vec2f* out_scale)
{
	lang::Expr* e = self.ast.expr(id);
	if (e.kind == BOOL)
	{
		*out_scale = { 1.0f, 1.0f };
		return e.flag;
	}
	if (e.kind == IDENT)
	{
		if (try sym = self.find_sym(e.name))
		{
			if (sym.def_ast != null && sym.def_expr != lang::NO_EXPR
				&& (sym.kind == SYM_AST_REF || sym.kind == SYM_SCALAR))
			{
				TexScopeGuard g = self.enter_sym_scope(e, sym)!;
				defer self.leave_sym_scope(g);
				return self.compile_const_world_uv_arg(g.def_expr, what, out_scale);
			}
		}
	}
	TexExprRef[2] refs = self.compile_vec2_exprs(id, what, allow_scalar: true)!;
	if (!refs[0].is_const || !refs[1].is_const)
	{
		self.fail_fmt(e, "%s must be a constant boolean, positive number, or positive 2-tuple", what);
		return TEX_COMPILE_ERROR~;
	}
	Vec2f sc = { refs[0].const_val, refs[1].const_val };
	if (!math::is_finite(sc.x) || !math::is_finite(sc.y) || sc.x <= 0.0f || sc.y <= 0.0f)
	{
		self.fail_fmt(e, "%s scale must be finite and > 0 (or boolean)", what);
		return TEX_COMPILE_ERROR~;
	}
	*out_scale = sc;
	return true;
}

fn uint? TexCompiler.validate_flipbook_dim(&self, lang::Expr* e, float val, String what)
{
	if (!math::is_finite(val))
	{
		self.fail_fmt(e, "%s dimensions must be finite integers in 1..16", what);
		return TEX_COMPILE_ERROR~;
	}
	float rounded = math::floor(val + 0.5f);
	if (math::abs(val - rounded) > 1e-4f || rounded < 1.0f || rounded > 16.0f)
	{
		self.fail_fmt(e, "%s dimensions must be integers in 1..16", what);
		return TEX_COMPILE_ERROR~;
	}
	return (uint)rounded;
}

fn uint[2]? TexCompiler.compile_const_flipbook_arg(&self, lang::ExprId id, String what)
{
	lang::Expr* e = self.ast.expr(id);
	TexExprRef[2] refs = self.compile_vec2_exprs(id, what, allow_scalar: true)!;
	if (!refs[0].is_const || !refs[1].is_const)
	{
		self.fail_fmt(e, "%s dimensions must be constant integers in 1..16", what);
		return TEX_COMPILE_ERROR~;
	}
	uint cols = self.validate_flipbook_dim(e, refs[0].const_val, what)!;
	uint rows = self.validate_flipbook_dim(e, refs[1].const_val, what)!;
	if (cols * rows < 2)
	{
		self.fail_fmt(e, "%s grid must contain at least 2 frames (cols * rows >= 2)", what);
		return TEX_COMPILE_ERROR~;
	}
	return { cols, rows };
}

fn float? TexCompiler.compile_const_deg_arg(&self, lang::ExprId id, String what)
{
	TexExprRef r = self.compile_scalar(id)!;
	if (!r.is_const || !math::is_finite(r.const_val))
	{
		self.fail_fmt(self.ast.expr(id), "%s must be a constant angle in degrees", what);
		return TEX_COMPILE_ERROR~;
	}
	return (float)kmath::deg_to_rad((double)r.const_val);
}

fn float? TexCompiler.compile_const_ior_arg(&self, lang::ExprId id, String what)
{
	TexExprRef r = self.compile_scalar(id)!;
	if (!r.is_const || !math::is_finite(r.const_val) || r.const_val < 1.0f)
	{
		self.fail_fmt(self.ast.expr(id), "%s must be a constant finite number >= 1.0", what);
		return TEX_COMPILE_ERROR~;
	}
	return r.const_val;
}

fn float? TexCompiler.compile_const_pos_float_arg(&self, lang::ExprId id, String what)
{
	TexExprRef r = self.compile_scalar(id)!;
	if (!r.is_const || !math::is_finite(r.const_val) || r.const_val <= 0.0f)
	{
		self.fail_fmt(self.ast.expr(id), "%s must be a constant finite number > 0", what);
		return TEX_COMPILE_ERROR~;
	}
	return r.const_val;
}

fn float? TexCompiler.compile_const_nonneg_float_arg(&self, lang::ExprId id, String what)
{
	TexExprRef r = self.compile_scalar(id)!;
	if (!r.is_const || !math::is_finite(r.const_val) || r.const_val < 0.0f)
	{
		self.fail_fmt(self.ast.expr(id), "%s must be a constant finite number >= 0", what);
		return TEX_COMPILE_ERROR~;
	}
	return r.const_val;
}

fn float? TexCompiler.compile_const_float_arg(&self, lang::ExprId id, String what)
{
	TexExprRef r = self.compile_scalar(id)!;
	if (!r.is_const || !math::is_finite(r.const_val))
	{
		self.fail_fmt(self.ast.expr(id), "%s must be a constant finite number", what);
		return TEX_COMPILE_ERROR~;
	}
	return r.const_val;
}

fn Vec3f? TexCompiler.compile_const_color_arg(&self, lang::ExprId id, String what)
{
	TexColorVal cv = self.compile_color(id)!;
	if (cv.is_dynamic)
	{
		self.fail_fmt(self.ast.expr(id), "%s must be a constant color", what);
		return TEX_COMPILE_ERROR~;
	}
	return clamp_rgb({ cv.const_color.x, cv.const_color.y, cv.const_color.z });
}

// --- Shared stage argument helpers ---

fn bool? TexCompiler.try_compile_pbr_channel_arg(&self, TexLayer* layer, lang::CallArg arg, String stage_name)
{
	switch (arg.name)
	{
		case "color":
			layer.color_a = self.compile_color(arg.value)!;
		case "rough":
		case "roughness":
			layer.rough_a = self.compile_scalar(arg.value)!;
		case "metal":
		case "metallic":
			layer.metal = self.compile_scalar(arg.value)!;
		case "height":
			layer.height = self.compile_scalar(arg.value)!;
		case "bump":
			layer.bump = self.compile_scalar(arg.value)!;
		case "detail":
		case "detail_bump":
			layer.detail_bump = self.compile_scalar(arg.value)!;
			self.prog.uses_detail_bump = true;
			self.prog.is_procedural = true;
		case "normal_strength":
			layer.normal_strength = self.compile_scalar(arg.value)!;
			self.prog.uses_normal_strength = true;
		case "normal":
		case "normal_map":
			layer.normal_map = self.compile_color(arg.value)!;
			self.prog.uses_normal_map = true;
			self.prog.is_procedural = true;
		case "normal_flip_y":
			layer.normal_flip_y = self.compile_const_bool_arg(arg.value, stage_name)!;
		case "alpha":
			layer.alpha = self.compile_scalar(arg.value)!;
		case "ao":
			layer.ao = self.compile_scalar(arg.value)!;
		case "emissive":
			layer.color_b = self.compile_color(arg.value)!;
		case "emissive_strength":
			layer.emissive_strength = self.compile_scalar(arg.value)!;
		case "sheen":
		case "sheen_color":
			layer.sheen_color = self.compile_color(arg.value)!;
			self.prog.uses_sheen = true;
		case "sheen_rough":
		case "sheen_roughness":
			layer.sheen_rough = self.compile_scalar(arg.value)!;
			self.prog.uses_sheen = true;
		case "clearcoat":
			layer.clearcoat = self.compile_scalar(arg.value)!;
			self.prog.uses_clearcoat = true;
		case "clearcoat_rough":
		case "clearcoat_roughness":
			layer.clearcoat_rough = self.compile_scalar(arg.value)!;
			self.prog.uses_clearcoat = true;
		case "clearcoat_bump":
			layer.clearcoat_bump = self.compile_scalar(arg.value)!;
			self.prog.uses_clearcoat = true;
			self.prog.uses_clearcoat_bump = true;
			self.prog.is_procedural = true;
		case "anisotropy":
			layer.anisotropy = self.compile_scalar(arg.value)!;
			self.prog.uses_anisotropy = true;
		case "anisotropy_rot":
		case "anisotropy_rotation":
			layer.anisotropy_rot = self.compile_scalar(arg.value)!;
			self.prog.uses_anisotropy = true;
		case "specular":
		case "specular_factor":
			layer.specular = self.compile_scalar(arg.value)!;
			self.prog.uses_specular = true;
		case "specular_color":
			layer.specular_color = self.compile_color(arg.value)!;
			self.prog.uses_specular = true;
		case "transmission":
			layer.transmission = self.compile_scalar(arg.value)!;
			self.prog.uses_transmission = true;
		case "thickness":
			layer.thickness = self.compile_scalar(arg.value)!;
			self.prog.uses_volume = true;
		default:
			return false;
	}
	return true;
}

fn bool? TexCompiler.try_compile_blend_stage_arg(&self, TexLayer* layer, lang::CallArg arg, String stage_name)
{
	switch (arg.name)
	{
		case "mask":
			layer.mask = self.compile_scalar(arg.value)!;
		case "opacity":
			layer.opacity = self.compile_scalar(arg.value)!;
		case "blend":
			String bstr = self.resolve_string_arg(arg.value, stage_name)!;
			char[16] buf;
			String? lower = ascii_lower_buf(bstr, buf[..]);
			if (try key = lower)
			{
				if (key == "height") { layer.use_height_blend = true; return true; }
				if (key == "normal") { layer.use_height_blend = false; return true; }
			}
			self.fail_fmt2(
				self.ast.expr(arg.value),
				"Unknown %s(blend=...) mode '%s' (expected normal or height)",
				stage_name,
				bstr);
			return TEX_COMPILE_ERROR~;
		case "height_contrast":
			layer.height_contrast = self.compile_scalar(arg.value)!;
		case "height_offset":
			layer.height_offset = self.compile_scalar(arg.value)!;
		case "color_blend":
			String cb = self.resolve_string_arg(arg.value, "color_blend")!;
			layer.color_blend = self.parse_blend_mode(self.ast.expr(arg.value), cb)!;
		case "rough_blend":
			String rb = self.resolve_string_arg(arg.value, "rough_blend")!;
			layer.rough_blend = self.parse_blend_mode(self.ast.expr(arg.value), rb)!;
		case "height_blend":
			String hb = self.resolve_string_arg(arg.value, "height_blend")!;
			layer.height_blend = self.parse_height_blend_mode(self.ast.expr(arg.value), hb)!;
		default:
			return false;
	}
	return true;
}

fn lang::ExprId? TexCompiler.parse_single_stage_arg(
	&self,
	lang::Expr* e,
	lang::CallArg[] args,
	String stage_name,
	String kw_name,
	bool required,
	String missing_msg = "")
{
	lang::ExprId val_id = lang::NO_EXPR;
	foreach (i, arg : args)
	{
		if (arg.name.len == 0)
		{
			if (i > 0 || val_id != lang::NO_EXPR)
			{
				self.fail_fmt(
					e,
					required ? "%s() accepts 1 argument (value)" : "%s() accepts at most 1 argument (value)",
					stage_name);
				return TEX_COMPILE_ERROR~;
			}
			val_id = arg.value;
			continue;
		}
		if (arg.name == "value" || arg.name == kw_name)
		{
			if (val_id != lang::NO_EXPR)
			{
				self.fail_fmt(e, "%s() received duplicate value argument", stage_name);
				return TEX_COMPILE_ERROR~;
			}
			val_id = arg.value;
			continue;
		}
		self.fail_fmt2(e, "Unknown %s() argument '%s'", stage_name, arg.name);
		return TEX_COMPILE_ERROR~;
	}
	if (required && val_id == lang::NO_EXPR)
	{
		self.fail(e, missing_msg.len > 0 ? missing_msg : "Missing required value argument");
		return TEX_COMPILE_ERROR~;
	}
	return val_id;
}

fn void TexCompiler.warn_const_bump(&self, String stage_name, TexLayer* layer, bool has_mask_or_blend)
{
	if (self.warnings_out == null || has_mask_or_blend) return;
	if (!layer.bump.valid || !layer.bump.is_const) return;
	if (!math::is_finite(layer.bump.const_val) || layer.bump.const_val == 0.0f) return;

	if (layer.height.valid)
	{
		if (layer.bump.const_val > 0.0f)
		{
			self.pending_warnings.push(string::format(
				self.warn_alloc,
				"%s() has constant bump=%.4g alongside height=; constant bump adds a flat height offset with zero normal effect — use normal_strength=%.4g to scale height normal intensity",
				stage_name,
				(double)layer.bump.const_val,
				(double)layer.bump.const_val));
		}
		else
		{
			self.pending_warnings.push(string::format(
				self.warn_alloc,
				"%s() has constant bump=%.4g alongside height=; constant bump adds a flat height offset with zero normal effect — use normal_strength=<scale> (0..8) to scale height normal intensity",
				stage_name,
				(double)layer.bump.const_val));
		}
		return;
	}

	if (stage_name == "pbr")
	{
		self.pending_warnings.push(string::format(
			self.warn_alloc,
			"pbr() has constant bump=%.4g; constant bump adds a flat height offset with zero normal effect — pass a procedural expression to bump= or height=, or use normal_strength= to scale height normal intensity",
			(double)layer.bump.const_val));
	}
}

// --- Material stage compilers ---

fn void? TexCompiler.compile_pbr_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = BASE_PBR, .dst_mat_reg = dst_mreg };
	bool has_flipbook = false;
	sz pos = 0;

	foreach (arg : args)
	{
		String k = arg.name;
		if (k.len == 0)
		{
			switch (pos)
			{
				case 0: layer.color_a = self.compile_color(arg.value)!;
				case 1: layer.rough_a = self.compile_scalar(arg.value)!;
				case 2: layer.metal = self.compile_scalar(arg.value)!;
				default:
					self.fail(e, "pbr() accepts at most 3 positional arguments (color, rough, metal)");
					return TEX_COMPILE_ERROR~;
			}
			pos++;
			continue;
		}
		if (self.try_compile_pbr_channel_arg(&layer, arg, "pbr(normal_flip_y=...)")!) continue;
		switch (k)
		{
			case "base_color":
				layer.color_a = self.compile_color(arg.value)!;
			case "double_sided":
				bool ds = self.compile_const_bool_arg(arg.value, "pbr(double_sided=...)")!;
				self.set_prog_double_sided(dst_mreg, ds);
			case "alpha_mode":
				String am_str = self.resolve_string_arg(arg.value, "pbr(alpha_mode=...)")!;
				mesh::AlphaMode am = self.parse_alpha_mode(self.ast.expr(arg.value), am_str)!;
				self.set_prog_alpha_mode(dst_mreg, am);
			case "alpha_cutoff":
				float ac = self.compile_const_nonneg_float_arg(arg.value, "pbr(alpha_cutoff=...)")!;
				self.set_prog_alpha_cutoff(dst_mreg, math::clamp(ac, 0.0f, 1.0f));
			case "ior":
				float v = self.compile_const_ior_arg(arg.value, "pbr(ior=...)")!;
				self.set_prog_ior(dst_mreg, v);
			case "unlit":
				bool u = self.compile_const_bool_arg(arg.value, "pbr(unlit=...)")!;
				self.set_prog_unlit(dst_mreg, u);
			case "attenuation_color":
				Vec3f ac = self.compile_const_color_arg(arg.value, "pbr(attenuation_color=...)")!;
				self.set_prog_attenuation_color(dst_mreg, ac);
			case "attenuation_dist":
			case "attenuation_distance":
				float ad = self.compile_const_pos_float_arg(arg.value, "pbr(attenuation_distance=...)")!;
				self.set_prog_attenuation_distance(dst_mreg, ad);
			case "dispersion":
				float d = self.compile_const_nonneg_float_arg(arg.value, "pbr(dispersion=...)")!;
				self.set_prog_dispersion(dst_mreg, d);
			case "seed":
				TexExprRef sref = self.compile_scalar(arg.value)!;
				if (!sref.is_const)
				{
					self.fail(e, "pbr(seed=...) must be a constant number");
					return TEX_COMPILE_ERROR~;
				}
				self.set_prog_seed(dst_mreg, (uint)math::max(0.0f, sref.const_val));
			case "tileable":
				bool t = self.compile_const_bool_arg(arg.value, "pbr(tileable=...)")!;
				self.set_prog_tileable(dst_mreg, t);
			case "flipbook":
				uint[2] fb = self.compile_const_flipbook_arg(arg.value, "pbr(flipbook=...)")!;
				self.set_prog_flipbook(dst_mreg, fb[0], fb[1]);
				has_flipbook = true;
			case "flipbook_loop":
				bool fl = self.compile_const_bool_arg(arg.value, "pbr(flipbook_loop=...)")!;
				self.set_prog_flipbook_loop(dst_mreg, fl);
			case "uv_scale":
				Vec2f sc = self.compile_const_vec2_arg(arg.value, "pbr(uv_scale=...)", allow_scalar: true, reject_zero: true)!;
				self.set_prog_uv_scale(dst_mreg, sc, explicit: true);
			case "uv_offset":
				Vec2f off = self.compile_const_vec2_arg(arg.value, "pbr(uv_offset=...)", allow_scalar: false, reject_zero: false)!;
				self.set_prog_uv_offset(dst_mreg, off);
			case "uv_rot":
				float rot = self.compile_const_deg_arg(arg.value, "pbr(uv_rot=...)")!;
				self.set_prog_uv_rot(dst_mreg, rot);
			case "world_uv":
			case "auto_uv":
				Vec2f wuv = { 1.0f, 1.0f };
				String wwhat = k == "auto_uv" ? "pbr(auto_uv=...)" : "pbr(world_uv=...)";
				bool wuv_en = self.compile_const_world_uv_arg(arg.value, wwhat, &wuv)!;
				self.set_prog_world_uv(dst_mreg, wuv_en, wuv);
			case "ktx":
				String ktx_str = self.resolve_string_arg(arg.value, "pbr(ktx=...)")!;
				KtxHint hint = self.parse_ktx_hint(self.ast.expr(arg.value), ktx_str)!;
				self.set_prog_ktx_hint(dst_mreg, hint);
			default:
				self.fail_fmt(e, "Unknown pbr() argument '%s'", k);
				return TEX_COMPILE_ERROR~;
		}
	}

	if (has_flipbook && self.prog.flipbook_cols * self.prog.flipbook_rows > 1)
	{
		self.set_prog_tileable(dst_mreg, true);
		if (!self.props_set.uv_scale)
		{
			self.prog.uv_scale = {
				1.0f / (float)self.prog.flipbook_cols,
				1.0f / (float)self.prog.flipbook_rows,
			};
		}
	}
	self.warn_const_bump("pbr", &layer, false);
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_preset_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	String preset_name = "";
	bool has_name = false;

	foreach (i, arg : args)
	{
		if ((arg.name.len == 0 && i == 0) || arg.name == "name")
		{
			preset_name = self.resolve_string_arg(arg.value, "preset() name", allow_ident: true)!;
			has_name = true;
		}
	}

	if (!has_name)
	{
		self.fail(e, "preset() requires a preset name argument");
		return TEX_COMPILE_ERROR~;
	}

	PresetKind? kind = parse_preset(preset_name);
	if (catch kind)
	{
		self.fail_fmt(e, "Unknown smart material preset '%s'", preset_name);
		return TEX_COMPILE_ERROR~;
	}

	TexLayer layer = {
		.kind = BASE_PRESET,
		.dst_mat_reg = dst_mreg,
		.preset = default_preset_params(kind),
	};
	self.prog.is_procedural = true;
	self.prog.uses_detail_bump = true;
	if (kind.uses_sheen) self.prog.uses_sheen = true;
	if (kind.uses_clearcoat) self.prog.uses_clearcoat = true;
	if (kind.uses_clearcoat_bump) self.prog.uses_clearcoat_bump = true;
	if (kind.uses_anisotropy) self.prog.uses_anisotropy = true;

	foreach (i, arg : args)
	{
		String k = arg.name;
		if ((k.len == 0 && i == 0) || k == "name") continue;
		if (k.len == 0)
		{
			self.fail(e, "preset() takes keyword arguments after the preset name");
			return TEX_COMPILE_ERROR~;
		}
		switch (k)
		{
			case "color":
				layer.color_a = self.compile_color(arg.value)!;
				if (!layer.color_a.is_dynamic)
				{
					layer.preset.has_color = true;
					layer.preset.color = {
						layer.color_a.const_color.x,
						layer.color_a.const_color.y,
						layer.color_a.const_color.z,
					};
				}
			case "rust":
				layer.param_b = self.compile_scalar(arg.value)!;
				if (layer.param_b.is_const) layer.preset.rust = layer.param_b.const_val;
			case "wear":
				layer.param_c = self.compile_scalar(arg.value)!;
				if (layer.param_c.is_const) layer.preset.wear = layer.param_c.const_val;
			case "grime":
				layer.param_d = self.compile_scalar(arg.value)!;
				if (layer.param_d.is_const) layer.preset.grime = layer.param_d.const_val;
			case "scratches":
				layer.param_e = self.compile_scalar(arg.value)!;
				if (layer.param_e.is_const) layer.preset.scratches = layer.param_e.const_val;
			case "scale":
				layer.scale = self.compile_scalar(arg.value)!;
				if (layer.scale.is_const) layer.preset.scale = layer.scale.const_val;
			case "seed":
				TexExprRef sref = self.compile_scalar(arg.value)!;
				if (!sref.is_const)
				{
					self.fail(e, "preset(seed=...) must be a constant number");
					return TEX_COMPILE_ERROR~;
				}
				uint s_val = (uint)math::max(0.0f, sref.const_val);
				layer.preset.seed = s_val;
				self.set_prog_seed(dst_mreg, s_val);
			case "tileable":
				bool t = self.compile_const_bool_arg(arg.value, "preset(tileable=...)")!;
				self.set_prog_tileable(dst_mreg, t);
			case "uv_scale":
				Vec2f sc = self.compile_const_vec2_arg(arg.value, "preset(uv_scale=...)", allow_scalar: true, reject_zero: true)!;
				self.set_prog_uv_scale(dst_mreg, sc, explicit: true);
			case "uv_offset":
				Vec2f off = self.compile_const_vec2_arg(arg.value, "preset(uv_offset=...)", allow_scalar: false, reject_zero: false)!;
				self.set_prog_uv_offset(dst_mreg, off);
			case "uv_rot":
				float rot = self.compile_const_deg_arg(arg.value, "preset(uv_rot=...)")!;
				self.set_prog_uv_rot(dst_mreg, rot);
			case "world_uv":
			case "auto_uv":
				Vec2f wuv = { 1.0f, 1.0f };
				String wwhat = k == "auto_uv" ? "preset(auto_uv=...)" : "preset(world_uv=...)";
				bool wuv_en = self.compile_const_world_uv_arg(arg.value, wwhat, &wuv)!;
				self.set_prog_world_uv(dst_mreg, wuv_en, wuv);
			case "ktx":
				String ktx_str = self.resolve_string_arg(arg.value, "preset(ktx=...)")!;
				KtxHint hint = self.parse_ktx_hint(self.ast.expr(arg.value), ktx_str)!;
				self.set_prog_ktx_hint(dst_mreg, hint);
			default:
				self.fail_fmt(e, "Unknown preset() argument '%s'", k);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_layer_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = LAYER, .dst_mat_reg = dst_mreg };
	self.prog.is_procedural = true;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			self.fail(e, "layer()/coat() expects keyword arguments");
			return TEX_COMPILE_ERROR~;
		}
		if (self.try_compile_pbr_channel_arg(&layer, arg, "layer(normal_flip_y=...)")!) continue;
		if (self.try_compile_blend_stage_arg(&layer, arg, "layer")!) continue;
		self.fail_fmt(e, "Unknown layer() argument '%s'", arg.name);
		return TEX_COMPILE_ERROR~;
	}
	self.warn_const_bump("layer", &layer, layer.mask.valid || layer.opacity.valid || layer.use_height_blend);
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_mat_blend_stage(
	&self,
	lang::Expr* e,
	lang::CallArg[] args,
	bool is_piped,
	uint dst_mreg)
{
	lang::ExprId base_id = lang::NO_EXPR;
	lang::ExprId other_id = lang::NO_EXPR;
	TexLayer layer = { .kind = MAT_BLEND, .dst_mat_reg = dst_mreg };
	self.prog.is_procedural = true;

	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			if (!is_piped && pos == 0) { base_id = arg.value; pos++; continue; }
			if ((is_piped && pos == 0) || (!is_piped && pos == 1))
			{
				other_id = arg.value;
				pos++;
				continue;
			}
			self.fail(e, "Too many positional arguments to 'mat_blend'");
			return TEX_COMPILE_ERROR~;
		}
		if (arg.name == "base")
		{
			if (is_piped) { self.fail(e, "mat_blend() already received base material from pipe"); return TEX_COMPILE_ERROR~; }
			base_id = arg.value;
			continue;
		}
		if (arg.name == "other" || arg.name == "top")
		{
			other_id = arg.value;
			continue;
		}
		if (self.try_compile_blend_stage_arg(&layer, arg, "mat_blend")!) continue;
		self.fail_fmt(e, "Unknown mat_blend() argument '%s'", arg.name);
		return TEX_COMPILE_ERROR~;
	}

	if (!is_piped)
	{
		if (base_id == lang::NO_EXPR)
		{
			self.fail(e, "mat_blend() requires a base material");
			return TEX_COMPILE_ERROR~;
		}
		self.compile_material_into(base_id, dst_mreg)!;
	}
	if (dst_mreg == 0u) self.disable_direct_passthrough();

	if (other_id == lang::NO_EXPR)
	{
		self.fail(e, "mat_blend() requires an overlay material argument");
		return TEX_COMPILE_ERROR~;
	}

	// Reuse existing register directly when `other` is a local material symbol; otherwise compile into a temp register.
	uint src_mreg = 0;
	bool owns_src = true;
	lang::Expr* oe = self.ast.expr(other_id);
	if (oe.kind == IDENT)
	{
		if (try sym = self.find_sym(oe.name))
		{
			if (sym.kind == SYM_MATERIAL)
			{
				src_mreg = sym.reg;
				owns_src = false;
			}
		}
	}

	if (owns_src)
	{
		src_mreg = self.alloc_mreg(oe)!;
		defer self.free_mreg(src_mreg);
		self.compile_material_into(other_id, src_mreg)!;
		layer.src_mat_reg = src_mreg;
		self.prog.layers.push(layer);
		return;
	}

	layer.src_mat_reg = src_mreg;
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_bump_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = BUMP, .dst_mat_reg = dst_mreg };
	self.prog.is_procedural = true;
	foreach (i, arg : args)
	{
		if (arg.name.len == 0)
		{
			if (i == 0)
			{
				layer.bump = self.compile_scalar(arg.value)!;
				continue;
			}
			self.fail(e, "bump() accepts at most one positional argument (amount)");
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "amount":
			case "depth":
			case "strength":
				layer.bump = self.compile_scalar(arg.value)!;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown bump() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_stripe_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = {
		.kind = STRIPE,
		.dst_mat_reg = dst_mreg,
		.stripe_axis = BBOX_Y,
	};
	self.prog.is_procedural = true;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			self.fail(e, "stripe() expects keyword arguments");
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "axis":              layer.stripe_axis = self.compile_stripe_axis(arg.value)!;
			case "pos":               layer.param_a = self.compile_scalar(arg.value)!;
			case "width":             layer.param_b = self.compile_scalar(arg.value)!;
			case "soft":              layer.param_c = self.compile_scalar(arg.value)!;
			case "color":             layer.color_a = self.compile_color(arg.value)!;
			case "rough":
			case "roughness":         layer.rough_a = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":          layer.metal = self.compile_scalar(arg.value)!;
			case "bump":              layer.bump = self.compile_scalar(arg.value)!;
			case "emissive":          layer.color_b = self.compile_color(arg.value)!;
			case "emissive_strength": layer.emissive_strength = self.compile_scalar(arg.value)!;
			case "alpha":             layer.alpha = self.compile_scalar(arg.value)!;
			case "mask":              layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown stripe() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_weave_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = WEAVE, .dst_mat_reg = dst_mreg };
	self.prog.is_procedural = true;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			self.fail(e, "weave() expects keyword arguments");
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "scale":     layer.scale = self.compile_scalar(arg.value)!;
			case "color_a":   layer.color_a = self.compile_color(arg.value)!;
			case "color_b":   layer.color_b = self.compile_color(arg.value)!;
			case "rough_a":   layer.rough_a = self.compile_scalar(arg.value)!;
			case "rough_b":   layer.rough_b = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":  layer.metal = self.compile_scalar(arg.value)!;
			case "bump":      layer.bump = self.compile_scalar(arg.value)!;
			case "mask":      layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown weave() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_checker_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = CHECKER, .dst_mat_reg = dst_mreg };
	self.prog.is_procedural = true;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			self.fail(e, "checker() expects keyword arguments");
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "scale":     layer.scale = self.compile_scalar(arg.value)!;
			case "color_a":   layer.color_a = self.compile_color(arg.value)!;
			case "color_b":   layer.color_b = self.compile_color(arg.value)!;
			case "rough":
			case "roughness":
			case "rough_a":   layer.rough_a = self.compile_scalar(arg.value)!;
			case "rough_b":   layer.rough_b = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":  layer.metal = self.compile_scalar(arg.value)!;
			case "bump":      layer.bump = self.compile_scalar(arg.value)!;
			case "mask":      layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown checker() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_bricks_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = BRICKS, .dst_mat_reg = dst_mreg };
	self.prog.is_procedural = true;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			self.fail(e, "bricks() expects keyword arguments");
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "scale":        layer.scale = self.compile_scalar(arg.value)!;
			case "mortar":       layer.param_a = self.compile_scalar(arg.value)!;
			case "color":        layer.color_a = self.compile_color(arg.value)!;
			case "mortar_color": layer.color_b = self.compile_color(arg.value)!;
			case "rough":
			case "roughness":    layer.rough_a = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":     layer.metal = self.compile_scalar(arg.value)!;
			case "bump":         layer.bump = self.compile_scalar(arg.value)!;
			case "vary":         layer.vary = self.compile_scalar(arg.value)!;
			case "mask":         layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown bricks() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_hex_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = HEX, .dst_mat_reg = dst_mreg };
	self.prog.is_procedural = true;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			self.fail(e, "hex() expects keyword arguments");
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "scale":     layer.scale = self.compile_scalar(arg.value)!;
			case "gap":       layer.param_a = self.compile_scalar(arg.value)!;
			case "color":     layer.color_a = self.compile_color(arg.value)!;
			case "gap_color": layer.color_b = self.compile_color(arg.value)!;
			case "rough":
			case "roughness": layer.rough_a = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":  layer.metal = self.compile_scalar(arg.value)!;
			case "bump":      layer.bump = self.compile_scalar(arg.value)!;
			case "mask":      layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown hex() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_panel_lines_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = PANEL_LINES, .dst_mat_reg = dst_mreg };
	self.prog.is_procedural = true;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			self.fail(e, "panel_lines() expects keyword arguments");
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "scale":     layer.scale = self.compile_scalar(arg.value)!;
			case "width":     layer.param_a = self.compile_scalar(arg.value)!;
			case "depth":
			case "bump":      layer.bump = self.compile_scalar(arg.value)!;
			case "color":     layer.color_a = self.compile_color(arg.value)!;
			case "rough":
			case "roughness": layer.rough_a = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":  layer.metal = self.compile_scalar(arg.value)!;
			case "vary":      layer.vary = self.compile_scalar(arg.value)!;
			case "mask":      layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown panel_lines() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_emissive_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = EMISSIVE, .dst_mat_reg = dst_mreg };
	self.prog.is_procedural = true;
	foreach (i, arg : args)
	{
		if (arg.name.len == 0)
		{
			if (i == 0)
			{
				layer.color_a = self.compile_color(arg.value)!;
				continue;
			}
			self.fail(e, "emissive() accepts at most one positional argument (color)");
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "color":             layer.color_a = self.compile_color(arg.value)!;
			case "strength":
			case "emissive_strength": layer.emissive_strength = self.compile_scalar(arg.value)!;
			case "mask":              layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown emissive() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_alpha_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = ALPHA, .dst_mat_reg = dst_mreg };
	self.prog.is_procedural = true;
	foreach (i, arg : args)
	{
		if (arg.name.len == 0)
		{
			if (i == 0)
			{
				layer.alpha = self.compile_scalar(arg.value)!;
				continue;
			}
			self.fail(e, "alpha() accepts at most one positional argument (value)");
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "value": layer.alpha = self.compile_scalar(arg.value)!;
			case "mask":  layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown alpha() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_sheen_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = SHEEN, .dst_mat_reg = dst_mreg };
	self.prog.uses_sheen = true;
	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: layer.sheen_color = self.compile_color(arg.value)!;
				case 1: layer.sheen_rough = self.compile_scalar(arg.value)!;
				default:
					self.fail(e, "sheen() accepts at most 2 positional arguments (color, rough)");
					return TEX_COMPILE_ERROR~;
			}
			pos++;
			continue;
		}
		switch (arg.name)
		{
			case "color":
			case "sheen_color":
				layer.sheen_color = self.compile_color(arg.value)!;
			case "rough":
			case "roughness":
			case "sheen_rough":
			case "sheen_roughness":
				layer.sheen_rough = self.compile_scalar(arg.value)!;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown sheen() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	if (!layer.sheen_color.valid && !layer.sheen_rough.valid)
	{
		self.fail(e, "sheen() requires at least a color or roughness");
		return TEX_COMPILE_ERROR~;
	}
	if (layer.sheen_color.is_dynamic
		|| (layer.sheen_rough.valid && !layer.sheen_rough.is_const)
		|| (layer.mask.valid && !layer.mask.is_const))
	{
		self.prog.is_procedural = true;
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_clearcoat_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = CLEARCOAT, .dst_mat_reg = dst_mreg };
	self.prog.uses_clearcoat = true;
	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: layer.clearcoat = self.compile_scalar(arg.value)!;
				case 1: layer.clearcoat_rough = self.compile_scalar(arg.value)!;
				default:
					self.fail(e, "clearcoat() accepts at most 2 positional arguments (factor, rough)");
					return TEX_COMPILE_ERROR~;
			}
			pos++;
			continue;
		}
		switch (arg.name)
		{
			case "factor":
			case "clearcoat":
				layer.clearcoat = self.compile_scalar(arg.value)!;
			case "rough":
			case "roughness":
			case "clearcoat_rough":
			case "clearcoat_roughness":
				layer.clearcoat_rough = self.compile_scalar(arg.value)!;
			case "bump":
			case "clearcoat_bump":
				layer.clearcoat_bump = self.compile_scalar(arg.value)!;
				self.prog.uses_clearcoat_bump = true;
				self.prog.is_procedural = true;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown clearcoat() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	if ((layer.clearcoat.valid && !layer.clearcoat.is_const)
		|| (layer.clearcoat_rough.valid && !layer.clearcoat_rough.is_const)
		|| (layer.clearcoat_bump.valid && !layer.clearcoat_bump.is_const)
		|| (layer.mask.valid && !layer.mask.is_const))
	{
		self.prog.is_procedural = true;
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_ior_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	lang::ExprId val_id = self.parse_single_stage_arg(
		e, args, "ior", "ior", required: true, missing_msg: "ior() requires a value >= 1.0")!;
	float val = self.compile_const_ior_arg(val_id, "ior()")!;
	self.set_prog_ior(dst_mreg, val);
}

fn void? TexCompiler.compile_unlit_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	lang::ExprId val_id = self.parse_single_stage_arg(e, args, "unlit", "unlit", required: false)!;
	bool val = val_id != lang::NO_EXPR ? self.compile_const_bool_arg(val_id, "unlit()")! : true;
	self.set_prog_unlit(dst_mreg, val);
}

fn void? TexCompiler.compile_anisotropy_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = ANISOTROPY, .dst_mat_reg = dst_mreg };
	self.prog.uses_anisotropy = true;
	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: layer.anisotropy = self.compile_scalar(arg.value)!;
				case 1: layer.anisotropy_rot = self.compile_scalar(arg.value)!;
				default:
					self.fail(e, "anisotropy() accepts at most 2 positional arguments (strength, rot)");
					return TEX_COMPILE_ERROR~;
			}
			pos++;
			continue;
		}
		switch (arg.name)
		{
			case "strength":
			case "anisotropy":
				layer.anisotropy = self.compile_scalar(arg.value)!;
			case "rot":
			case "rotation":
			case "anisotropy_rot":
			case "anisotropy_rotation":
				layer.anisotropy_rot = self.compile_scalar(arg.value)!;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown anisotropy() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	if ((layer.anisotropy.valid && !layer.anisotropy.is_const)
		|| (layer.anisotropy_rot.valid && !layer.anisotropy_rot.is_const)
		|| (layer.mask.valid && !layer.mask.is_const))
	{
		self.prog.is_procedural = true;
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_specular_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = SPECULAR, .dst_mat_reg = dst_mreg };
	bool has_ior = false;
	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			switch (pos)
			{
				case 0: layer.specular = self.compile_scalar(arg.value)!;
				case 1: layer.specular_color = self.compile_color(arg.value)!;
				default:
					self.fail(e, "specular() accepts at most 2 positional arguments (factor, color)");
					return TEX_COMPILE_ERROR~;
			}
			pos++;
			continue;
		}
		switch (arg.name)
		{
			case "factor":
			case "specular":
			case "specular_factor":
				layer.specular = self.compile_scalar(arg.value)!;
			case "color":
			case "specular_color":
				layer.specular_color = self.compile_color(arg.value)!;
			case "ior":
				float v = self.compile_const_ior_arg(arg.value, "specular(ior=...)")!;
				self.set_prog_ior(dst_mreg, v);
				has_ior = true;
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown specular() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	if ((layer.specular.valid && !layer.specular.is_const)
		|| layer.specular_color.is_dynamic
		|| (layer.mask.valid && !layer.mask.is_const))
	{
		self.prog.is_procedural = true;
	}
	if (layer.specular.valid || layer.specular_color.valid || !has_ior)
	{
		self.prog.uses_specular = true;
		self.prog.layers.push(layer);
	}
}

fn void? TexCompiler.compile_transmission_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = TRANSMISSION, .dst_mat_reg = dst_mreg };
	self.prog.uses_transmission = true;
	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			if (pos > 0)
			{
				self.fail(e, "transmission() accepts at most 1 positional argument (factor)");
				return TEX_COMPILE_ERROR~;
			}
			layer.transmission = self.compile_scalar(arg.value)!;
			pos++;
			continue;
		}
		switch (arg.name)
		{
			case "factor":
			case "transmission":
				layer.transmission = self.compile_scalar(arg.value)!;
			case "ior":
				float v = self.compile_const_ior_arg(arg.value, "transmission(ior=...)")!;
				self.set_prog_ior(dst_mreg, v);
			case "thickness":
				layer.thickness = self.compile_scalar(arg.value)!;
				self.prog.uses_volume = true;
			case "attenuation_color":
				Vec3f ac = self.compile_const_color_arg(arg.value, "transmission(attenuation_color=...)")!;
				self.set_prog_attenuation_color(dst_mreg, ac);
			case "attenuation_dist":
			case "attenuation_distance":
				float ad = self.compile_const_pos_float_arg(arg.value, "transmission(attenuation_distance=...)")!;
				self.set_prog_attenuation_distance(dst_mreg, ad);
			case "dispersion":
				float d = self.compile_const_nonneg_float_arg(arg.value, "transmission(dispersion=...)")!;
				self.set_prog_dispersion(dst_mreg, d);
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown transmission() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	if ((layer.transmission.valid && !layer.transmission.is_const)
		|| (layer.thickness.valid && !layer.thickness.is_const)
		|| (layer.mask.valid && !layer.mask.is_const))
	{
		self.prog.is_procedural = true;
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_volume_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = VOLUME, .dst_mat_reg = dst_mreg };
	self.prog.uses_volume = true;
	sz pos = 0;
	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			if (pos > 0)
			{
				self.fail(e, "volume() accepts at most 1 positional argument (thickness)");
				return TEX_COMPILE_ERROR~;
			}
			layer.thickness = self.compile_scalar(arg.value)!;
			pos++;
			continue;
		}
		switch (arg.name)
		{
			case "thickness":
				layer.thickness = self.compile_scalar(arg.value)!;
			case "attenuation_color":
			case "color":
				Vec3f ac = self.compile_const_color_arg(arg.value, "volume(attenuation_color=...)")!;
				self.set_prog_attenuation_color(dst_mreg, ac);
			case "attenuation_dist":
			case "attenuation_distance":
			case "distance":
				float ad = self.compile_const_pos_float_arg(arg.value, "volume(attenuation_distance=...)")!;
				self.set_prog_attenuation_distance(dst_mreg, ad);
			case "dispersion":
				float d = self.compile_const_nonneg_float_arg(arg.value, "volume(dispersion=...)")!;
				self.set_prog_dispersion(dst_mreg, d);
			case "mask":
				layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown volume() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}
	if ((layer.thickness.valid && !layer.thickness.is_const)
		|| (layer.mask.valid && !layer.mask.is_const))
	{
		self.prog.is_procedural = true;
	}
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_dispersion_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	lang::ExprId val_id = self.parse_single_stage_arg(
		e, args, "dispersion", "dispersion", required: true, missing_msg: "dispersion() requires a value >= 0")!;
	float val = self.compile_const_nonneg_float_arg(val_id, "dispersion()")!;
	self.set_prog_dispersion(dst_mreg, val);
}

fn void? TexCompiler.compile_double_sided_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	lang::ExprId val_id = self.parse_single_stage_arg(e, args, "double_sided", "double_sided", required: false)!;
	bool val = val_id != lang::NO_EXPR ? self.compile_const_bool_arg(val_id, "double_sided()")! : true;
	self.set_prog_double_sided(dst_mreg, val);
}

fn void? TexCompiler.compile_alpha_mode_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	lang::ExprId val_id = self.parse_single_stage_arg(
		e, args, "alpha_mode", "mode", required: true, missing_msg: "alpha_mode() requires \"auto\", \"opaque\", \"mask\", or \"blend\"")!;
	String raw = self.resolve_string_arg(val_id, "alpha_mode()")!;
	mesh::AlphaMode mode = self.parse_alpha_mode(self.ast.expr(val_id), raw)!;
	self.set_prog_alpha_mode(dst_mreg, mode);
}

fn void? TexCompiler.compile_alpha_cutoff_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	lang::ExprId val_id = self.parse_single_stage_arg(
		e, args, "alpha_cutoff", "cutoff", required: true, missing_msg: "alpha_cutoff() requires a value in 0..1")!;
	float val = self.compile_const_nonneg_float_arg(val_id, "alpha_cutoff()")!;
	self.set_prog_alpha_cutoff(dst_mreg, math::clamp(val, 0.0f, 1.0f));
}

fn void? TexCompiler.compile_image_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = IMAGE, .dst_mat_reg = dst_mreg };
	String img_path = "";
	bool has_path = false;
	lang::Expr* path_expr = e;
	uint layer_idx = 0;

	foreach (i, arg : args)
	{
		String k = arg.name;
		if ((k.len == 0 && i == 0) || k == "path")
		{
			if (has_path)
			{
				self.fail(e, "image() received duplicate path argument");
				return TEX_COMPILE_ERROR~;
			}
			img_path = self.resolve_string_arg(arg.value, "image() path")!;
			path_expr = self.ast.expr(arg.value);
			has_path = true;
			continue;
		}
		if (k.len == 0)
		{
			self.fail(e, "image() takes keyword arguments after the texture path");
			return TEX_COMPILE_ERROR~;
		}
		switch (k)
		{
			case "scale":     layer.scale = self.compile_scalar(arg.value)!;
			case "strength":  layer.strength = self.compile_scalar(arg.value)!;
			case "rough":
			case "roughness": layer.rough_a = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":  layer.metal = self.compile_scalar(arg.value)!;
			case "bump":      layer.bump = self.compile_scalar(arg.value)!;
			case "mask":      layer.mask = self.compile_scalar(arg.value)!;
			case "mode":
				String mstr = self.resolve_string_arg(arg.value, "image() mode")!;
				ImageSampleMode imode = self.parse_image_mode(self.ast.expr(arg.value), mstr)!;
				layer.image_mode = (int)imode.ordinal;
			case "layer":
				layer_idx = self.compile_const_layer_arg(arg.value, "image()")!;
			default:
				self.fail_fmt(e, "Unknown image() argument '%s'", k);
				return TEX_COMPILE_ERROR~;
		}
	}

	if (!has_path)
	{
		self.fail(e, "image() requires a texture path argument");
		return TEX_COMPILE_ERROR~;
	}

	int img_idx = self.load_tex_image_cached(path_expr, img_path, layer_idx)!;
	layer.image_idx = (sz)img_idx;
	if (layer.image_mode == (int)ImageSampleMode.UV.ordinal) self.prog.uses_uv_images = true;
	self.prog.is_procedural = true;
	self.prog.layers.push(layer);
}

fn void? TexCompiler.compile_decal_proj_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	TexLayer layer = { .kind = DECAL_PROJ, .dst_mat_reg = dst_mreg };
	DecalProjArgs da = default_decal_proj_args();
	sz pos = 0;

	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			self.bind_decal_pos_arg(e, &da, pos, arg.value)!;
			pos++;
			continue;
		}
		if (self.try_bind_decal_common_arg(e, &da, arg, false)!) continue;
		switch (arg.name)
		{
			case "color":           layer.color_a = self.compile_color(arg.value)!;
			case "rough":
			case "roughness":       layer.rough_a = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":        layer.metal = self.compile_scalar(arg.value)!;
			case "bump":            layer.bump = self.compile_scalar(arg.value)!;
			case "height_map":
			case "depth_map":
			case "relief_map":      da.height_map_id = arg.value;
			case "mid":
			case "height_mid":      layer.height_mid = self.compile_scalar(arg.value)!;
			case "height_strength":
			case "relief":          layer.height_strength = self.compile_scalar(arg.value)!;
			case "cavity_strength": layer.cavity_strength = self.compile_scalar(arg.value)!;
			case "normal_map":      da.normal_map_id = arg.value;
			case "normal_strength":
				layer.normal_strength = self.compile_scalar(arg.value)!;
				self.prog.uses_normal_strength = true;
			case "normal_flip_y":
				layer.normal_flip_y = self.compile_const_bool_arg(arg.value, "decal_proj(normal_flip_y=...)")!;
			case "detail":
			case "detail_bump":
				layer.detail_bump = self.compile_scalar(arg.value)!;
				self.prog.uses_detail_bump = true;
			case "ao":              layer.ao = self.compile_scalar(arg.value)!;
			case "clearcoat":
				layer.clearcoat = self.compile_scalar(arg.value)!;
				self.prog.uses_clearcoat = true;
			case "clearcoat_rough":
			case "clearcoat_roughness":
				layer.clearcoat_rough = self.compile_scalar(arg.value)!;
				self.prog.uses_clearcoat = true;
			case "emissive":        layer.color_b = self.compile_color(arg.value)!;
			case "emissive_strength":
				layer.emissive_strength = self.compile_scalar(arg.value)!;
			case "opacity":         layer.opacity = self.compile_scalar(arg.value)!;
			case "mask":            layer.mask = self.compile_scalar(arg.value)!;
			default:
				self.fail_fmt(e, "Unknown decal_proj() stage argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}

	layer.decal_idx = self.compile_decal_desc(e, &da, EITHER)!;
	self.prog.is_procedural = true;
	self.prog.layers.push(layer);
}

// --- `load_mat(...)` pre-made PBR pack compiler ---

fn TexColorVal TexCompiler.emit_img_color_val(&self, int img_idx, ImageSampleMode mode, float scale, bool has_alpha)
{
	sz base = self.prog.code.len();
	self.prog.code.push({ .op = PUSH_CONST, .imm = scale });
	self.prog.code.push({ .op = SAMPLE_IMAGE_COLOR, .target = img_idx, .aux = (int)mode.ordinal });
	return {
		.valid = true,
		.is_dynamic = true,
		.has_alpha = has_alpha,
		.expr = {
			.valid = true,
			.is_const = false,
			.start = (uint)base,
			.len = 2,
		},
	};
}

fn TexExprRef TexCompiler.emit_img_scalar_ref(&self, int img_idx, ImageSampleMode mode, float scale, int chan)
{
	sz base = self.prog.code.len();
	self.prog.code.push({ .op = PUSH_CONST, .imm = scale });
	self.prog.code.push({ .op = SAMPLE_IMAGE_GRAY, .target = img_idx, .aux = ((int)mode.ordinal << 3) | (chan & 7) });
	return {
		.valid = true,
		.is_const = false,
		.start = (uint)base,
		.len = 2,
	};
}

struct LoadMatArgs @local
{
	lang::ExprId path_id;
	lang::ExprId albedo_id;
	lang::ExprId normal_id;
	lang::ExprId orm_id;
	lang::ExprId rough_id;
	lang::ExprId metal_id;
	lang::ExprId ao_id;
	lang::ExprId height_id;
	lang::ExprId emissive_id;
	ImageSampleMode sample_mode;
	uint default_layer;
	bool normal_flip_y;
	float normal_strength;
	bool has_normal_strength;
	float emissive_strength;
	float alpha_override;
	bool has_alpha_override;
	bool explicit_tileable;
	bool tileable_val;
	bool has_scale;
	Vec2f scale_val;
	bool has_uv_scale;
	Vec2f uv_scale_val;
	bool has_uv_offset;
	Vec2f uv_offset;
	bool has_uv_rot;
	float uv_rot;
	bool has_world_uv_arg;
	bool world_uv_enabled;
	Vec2f world_uv;
	bool has_double_sided;
	bool double_sided;
	bool has_alpha_mode;
	mesh::AlphaMode alpha_mode;
	bool has_alpha_cutoff;
	float alpha_cutoff;
	bool has_ior;
	float ior;
	bool has_unlit;
	bool unlit;
	bool has_ktx;
	KtxHint ktx_hint;
	bool has_tint;
	Vec3f tint_srgb;
	float bump_distance;
	float bump_strength;
}

struct LoadMatMaps @local
{
	int albedo_img;
	bool albedo_has_alpha;
	int normal_img;
	int orm_img;
	int ao_img;
	int ao_chan;
	int rough_img;
	int rough_chan;
	int metal_img;
	int metal_chan;
	int height_img;
	int height_chan;
	int emissive_img;
	float rough_factor;
	float metal_factor;
	float ao_factor;
	bool from_packed_layers;
}

fn LoadMatArgs? TexCompiler.parse_load_mat_args(&self, lang::Expr* e, lang::CallArg[] args)
{
	LoadMatArgs la = {
		.path_id = lang::NO_EXPR,
		.albedo_id = lang::NO_EXPR,
		.normal_id = lang::NO_EXPR,
		.orm_id = lang::NO_EXPR,
		.rough_id = lang::NO_EXPR,
		.metal_id = lang::NO_EXPR,
		.ao_id = lang::NO_EXPR,
		.height_id = lang::NO_EXPR,
		.emissive_id = lang::NO_EXPR,
		.sample_mode = UV, // pre-made PBR packs default to UV mode
		.normal_strength = 1.0f,
		.emissive_strength = 1.0f,
		.alpha_override = 1.0f,
		.tileable_val = true,
		.scale_val = { 1.0f, 1.0f },
		.uv_scale_val = { 1.0f, 1.0f },
		.world_uv = { 1.0f, 1.0f },
		.tint_srgb = { 1.0f, 1.0f, 1.0f },
		.bump_strength = 1.0f,
	};

	foreach (i, arg : args)
	{
		String k = arg.name;
		if (k.len == 0)
		{
			if (i == 0 && la.path_id == lang::NO_EXPR)
			{
				la.path_id = arg.value;
				continue;
			}
			self.fail(e, "load_mat() accepts at most one positional argument (path)");
			return TEX_COMPILE_ERROR~;
		}
		switch (k)
		{
			case "path":       la.path_id = arg.value;
			case "albedo":
			case "basecolor":  la.albedo_id = arg.value;
			case "tint":
				la.tint_srgb = self.compile_const_color_arg(arg.value, "load_mat(tint=...)")!;
				la.has_tint = true;
			case "color":
				String maybe_path;
				if (self.try_resolve_string_arg(arg.value, &maybe_path)
					&& !(maybe_path.len > 0 && maybe_path[0] == '#'))
				{
					la.albedo_id = arg.value;
				}
				else
				{
					la.tint_srgb = self.compile_const_color_arg(arg.value, "load_mat(color=...)")!;
					la.has_tint = true;
				}
			case "normal":
			case "normal_map": la.normal_id = arg.value;
			case "orm":        la.orm_id = arg.value;
			case "rough":
			case "roughness":  la.rough_id = arg.value;
			case "metal":
			case "metallic":   la.metal_id = arg.value;
			case "ao":
			case "occlusion":  la.ao_id = arg.value;
			case "height":     la.height_id = arg.value;
			case "bump_distance":
			case "height_scale":
				la.bump_distance = self.compile_const_nonneg_float_arg(arg.value, "load_mat(bump_distance=...)")!;
			case "bump_strength":
				la.bump_strength = self.compile_const_nonneg_float_arg(arg.value, "load_mat(bump_strength=...)")!;
			case "emissive":   la.emissive_id = arg.value;
			case "layer":
				la.default_layer = self.compile_const_layer_arg(arg.value, "load_mat()")!;
			case "mode":
				String mstr = self.resolve_string_arg(arg.value, "load_mat() mode")!;
				la.sample_mode = self.parse_image_mode(self.ast.expr(arg.value), mstr)!;
			case "scale":
				la.scale_val = self.compile_const_vec2_arg(arg.value, "load_mat(scale=...)", allow_scalar: true, reject_zero: true)!;
				la.has_scale = true;
			case "uv_scale":
				la.uv_scale_val = self.compile_const_vec2_arg(arg.value, "load_mat(uv_scale=...)", allow_scalar: true, reject_zero: true)!;
				la.has_uv_scale = true;
			case "uv_offset":
				la.uv_offset = self.compile_const_vec2_arg(arg.value, "load_mat(uv_offset=...)", allow_scalar: false, reject_zero: false)!;
				la.has_uv_offset = true;
			case "uv_rot":
				la.uv_rot = self.compile_const_deg_arg(arg.value, "load_mat(uv_rot=...)")!;
				la.has_uv_rot = true;
			case "world_uv":
			case "auto_uv":
				String wwhat = k == "auto_uv" ? "load_mat(auto_uv=...)" : "load_mat(world_uv=...)";
				la.world_uv_enabled = self.compile_const_world_uv_arg(arg.value, wwhat, &la.world_uv)!;
				la.has_world_uv_arg = true;
			case "tileable":
				la.tileable_val = self.compile_const_bool_arg(arg.value, "load_mat(tileable=...)")!;
				la.explicit_tileable = true;
			case "normal_flip_y":
				la.normal_flip_y = self.compile_const_bool_arg(arg.value, "load_mat(normal_flip_y=...)")!;
			case "normal_strength":
				TexExprRef nsr = self.compile_scalar(arg.value)!;
				if (!nsr.is_const || !math::is_finite(nsr.const_val) || nsr.const_val < 0.0f)
				{
					self.fail(self.ast.expr(arg.value), "load_mat(normal_strength=...) must be a constant number >= 0");
					return TEX_COMPILE_ERROR~;
				}
				la.normal_strength = math::clamp(nsr.const_val, 0.0f, 8.0f);
				la.has_normal_strength = true;
			case "emissive_strength":
				la.emissive_strength = self.compile_const_nonneg_float_arg(arg.value, "load_mat(emissive_strength=...)")!;
			case "alpha":
				TexExprRef ar = self.compile_scalar(arg.value)!;
				if (!ar.is_const || !math::is_finite(ar.const_val))
				{
					self.fail(self.ast.expr(arg.value), "load_mat(alpha=...) must be a constant number in 0..1");
					return TEX_COMPILE_ERROR~;
				}
				la.alpha_override = math::clamp(ar.const_val, 0.0f, 1.0f);
				la.has_alpha_override = true;
			case "double_sided":
				la.double_sided = self.compile_const_bool_arg(arg.value, "load_mat(double_sided=...)")!;
				la.has_double_sided = true;
			case "alpha_mode":
				String am_str = self.resolve_string_arg(arg.value, "load_mat(alpha_mode=...)")!;
				la.alpha_mode = self.parse_alpha_mode(self.ast.expr(arg.value), am_str)!;
				la.has_alpha_mode = true;
			case "alpha_cutoff":
				float ac = self.compile_const_nonneg_float_arg(arg.value, "load_mat(alpha_cutoff=...)")!;
				la.alpha_cutoff = math::clamp(ac, 0.0f, 1.0f);
				la.has_alpha_cutoff = true;
			case "ior":
				la.ior = self.compile_const_ior_arg(arg.value, "load_mat(ior=...)")!;
				la.has_ior = true;
			case "unlit":
				la.unlit = self.compile_const_bool_arg(arg.value, "load_mat(unlit=...)")!;
				la.has_unlit = true;
			case "ktx":
				String ktx_str = self.resolve_string_arg(arg.value, "load_mat(ktx=...)")!;
				la.ktx_hint = self.parse_ktx_hint(self.ast.expr(arg.value), ktx_str)!;
				la.has_ktx = true;
			default:
				self.fail_fmt(e, "Unknown load_mat() argument '%s'", k);
				return TEX_COMPILE_ERROR~;
		}
	}
	return la;
}

fn void? TexCompiler.load_mat_scalar_or_map(
	&self,
	lang::ExprId id,
	String label,
	float min_v,
	int* out_img,
	int* out_chan,
	float* out_factor,
	bool* out_override)
{
	if (id == lang::NO_EXPR) return;
	String p;
	if (self.try_resolve_string_arg(id, &p))
	{
		*out_img = self.load_tex_image_cached(self.ast.expr(id), p, 0)!;
		*out_chan = 0;
		return;
	}
	TexExprRef r = self.compile_scalar(id)!;
	if (!r.is_const || !math::is_finite(r.const_val))
	{
		self.fail_fmt(self.ast.expr(id), "%s must be a texture path or constant number", label);
		return TEX_COMPILE_ERROR~;
	}
	*out_factor = math::clamp(r.const_val, min_v, 1.0f);
	*out_img = -1;
	*out_override = true;
}

fn LoadMatMaps? TexCompiler.load_mat_resolve_maps(&self, lang::Expr* e, LoadMatArgs* la)
{
	LoadMatMaps m = {
		.albedo_img = -1,
		.albedo_has_alpha = true,
		.normal_img = -1,
		.orm_img = -1,
		.ao_img = -1,
		.rough_img = -1,
		.metal_img = -1,
		.height_img = -1,
		.emissive_img = -1,
		.rough_factor = 0.55f,
		.metal_factor = 0.0f,
		.ao_factor = 1.0f,
	};

	if (la.path_id != lang::NO_EXPR)
	{
		String raw_path = self.resolve_string_arg(la.path_id, "load_mat path")!;
		lang::Expr* pe = self.ast.expr(la.path_id);
		DString resolved;
		resolved.init(self.prog.allocator, 128);
		defer resolved.free();
		self.resolve_image_path(pe, raw_path, &resolved, allow_dir: true)!;
		String res_s = resolved.str_view();

		bool is_dir_path = false;
		$if env::WASM:
			is_dir_path = vfs_is_dir(res_s);
		$else
			is_dir_path = file::is_dir(res_s);
		$endif

		if (is_dir_path)
		{
			FolderPbrMaps fmaps = discover_folder_pbr_maps(res_s, self.prog.allocator);
			defer fmaps.free();
			if (fmaps.albedo.len == 0 && fmaps.normal.len == 0 && fmaps.orm.len == 0
				&& fmaps.rough.len == 0 && fmaps.metal.len == 0 && fmaps.ao.len == 0
				&& fmaps.height.len == 0 && fmaps.emissive.len == 0)
			{
				self.fail_fmt(pe, "No PBR texture maps found in directory '%s'", raw_path);
				return TEX_COMPILE_ERROR~;
			}
			if (fmaps.albedo.len > 0) m.albedo_img = self.load_tex_image_from_resolved(pe, fmaps.albedo, fmaps.albedo, 0)!;
			if (fmaps.normal.len > 0) m.normal_img = self.load_tex_image_from_resolved(pe, fmaps.normal, fmaps.normal, 0)!;
			if (fmaps.orm.len > 0) m.orm_img = self.load_tex_image_from_resolved(pe, fmaps.orm, fmaps.orm, 0)!;
			if (fmaps.rough.len > 0) m.rough_img = self.load_tex_image_from_resolved(pe, fmaps.rough, fmaps.rough, 0)!;
			if (fmaps.metal.len > 0) m.metal_img = self.load_tex_image_from_resolved(pe, fmaps.metal, fmaps.metal, 0)!;
			if (fmaps.ao.len > 0) m.ao_img = self.load_tex_image_from_resolved(pe, fmaps.ao, fmaps.ao, 0)!;
			if (fmaps.height.len > 0) m.height_img = self.load_tex_image_from_resolved(pe, fmaps.height, fmaps.height, 0)!;
			if (fmaps.emissive.len > 0) m.emissive_img = self.load_tex_image_from_resolved(pe, fmaps.emissive, fmaps.emissive, 0)!;
		}
		else
		{
			char[] raw_bytes;
			bool owns_raw = false;
			$if env::WASM:
				char[]? vfs_bytes = vfs_get(res_s);
				if (catch vfs_bytes)
				{
					self.fail_fmt(pe, "Cannot read image '%s' from browser VFS", raw_path);
					return TEX_COMPILE_ERROR~;
				}
				raw_bytes = vfs_bytes;
			$else
				char[]? loaded_bytes = file::load(self.prog.allocator, res_s);
				if (catch loaded_bytes)
				{
					self.fail_fmt(pe, "Cannot read image '%s'", raw_path);
					return TEX_COMPILE_ERROR~;
				}
				raw_bytes = loaded_bytes;
				owns_raw = true;
			$endif
			defer if (owns_raw) alloc::free(self.prog.allocator, raw_bytes);

			KtxLayerLayout klayout;
			if (is_ktx2_bytes(raw_bytes))
			{
				@pool()
				{
					if (try kv = read_ktx2_kv_string(raw_bytes, "three.layers", tmem))
					{
						klayout = parse_three_layers_layout(kv);
					}
				};
			}

			if (klayout.valid)
			{
				m.from_packed_layers = true;
				m.albedo_has_alpha = klayout.albedo_has_alpha;
				if (klayout.albedo.valid) m.albedo_img = self.load_tex_image_from_resolved(pe, raw_path, res_s, klayout.albedo.layer, raw_bytes)!;
				if (klayout.normal.valid) m.normal_img = self.load_tex_image_from_resolved(pe, raw_path, res_s, klayout.normal.layer, raw_bytes)!;
				if (klayout.orm.valid) m.orm_img = self.load_tex_image_from_resolved(pe, raw_path, res_s, klayout.orm.layer, raw_bytes)!;
				if (klayout.ao.valid)
				{
					m.ao_img = self.load_tex_image_from_resolved(pe, raw_path, res_s, klayout.ao.layer, raw_bytes)!;
					m.ao_chan = klayout.ao.chan;
				}
				if (klayout.rough.valid)
				{
					m.rough_img = self.load_tex_image_from_resolved(pe, raw_path, res_s, klayout.rough.layer, raw_bytes)!;
					m.rough_chan = klayout.rough.chan;
				}
				if (klayout.metal.valid)
				{
					m.metal_img = self.load_tex_image_from_resolved(pe, raw_path, res_s, klayout.metal.layer, raw_bytes)!;
					m.metal_chan = klayout.metal.chan;
				}
				if (klayout.height.valid)
				{
					m.height_img = self.load_tex_image_from_resolved(pe, raw_path, res_s, klayout.height.layer, raw_bytes)!;
					m.height_chan = klayout.height.chan;
				}
				if (klayout.emissive.valid) m.emissive_img = self.load_tex_image_from_resolved(pe, raw_path, res_s, klayout.emissive.layer, raw_bytes)!;
			}
			else
			{
				m.albedo_img = self.load_tex_image_from_resolved(pe, raw_path, res_s, la.default_layer, raw_bytes)!;
			}
		}
	}

	if (la.albedo_id != lang::NO_EXPR)
	{
		String p = self.resolve_string_arg(la.albedo_id, "load_mat albedo")!;
		m.albedo_img = self.load_tex_image_cached(self.ast.expr(la.albedo_id), p, 0)!;
		m.albedo_has_alpha = true;
	}
	if (la.normal_id != lang::NO_EXPR)
	{
		String p = self.resolve_string_arg(la.normal_id, "load_mat normal")!;
		m.normal_img = self.load_tex_image_cached(self.ast.expr(la.normal_id), p, 0)!;
	}
	if (la.orm_id != lang::NO_EXPR)
	{
		String p = self.resolve_string_arg(la.orm_id, "load_mat orm")!;
		m.orm_img = self.load_tex_image_cached(self.ast.expr(la.orm_id), p, 0)!;
	}

	bool rough_override = false;
	bool metal_override = false;
	bool ao_override = false;
	self.load_mat_scalar_or_map(la.rough_id, "load_mat(rough=...)", 0.02f, &m.rough_img, &m.rough_chan, &m.rough_factor, &rough_override)!;
	self.load_mat_scalar_or_map(la.metal_id, "load_mat(metal=...)", 0.0f, &m.metal_img, &m.metal_chan, &m.metal_factor, &metal_override)!;
	self.load_mat_scalar_or_map(la.ao_id, "load_mat(ao=...)", 0.0f, &m.ao_img, &m.ao_chan, &m.ao_factor, &ao_override)!;

	if (m.orm_img >= 0 && (rough_override || metal_override || ao_override))
	{
		// Split non-overridden channels out of the packed ORM map so scalar overrides take effect.
		if (m.ao_img < 0 && !ao_override) { m.ao_img = m.orm_img; m.ao_chan = 1; }
		if (m.rough_img < 0 && !rough_override) { m.rough_img = m.orm_img; m.rough_chan = 2; }
		if (m.metal_img < 0 && !metal_override) { m.metal_img = m.orm_img; m.metal_chan = 3; }
		m.orm_img = -1;
	}

	if (la.height_id != lang::NO_EXPR)
	{
		String p = self.resolve_string_arg(la.height_id, "load_mat height")!;
		m.height_img = self.load_tex_image_cached(self.ast.expr(la.height_id), p, 0)!;
		m.height_chan = 0;
	}
	if (la.emissive_id != lang::NO_EXPR)
	{
		String p = self.resolve_string_arg(la.emissive_id, "load_mat emissive")!;
		m.emissive_img = self.load_tex_image_cached(self.ast.expr(la.emissive_id), p, 0)!;
	}

	if (m.albedo_img < 0 && m.normal_img < 0 && m.orm_img < 0 && m.rough_img < 0
		&& m.metal_img < 0 && m.ao_img < 0 && m.height_img < 0 && m.emissive_img < 0)
	{
		self.fail(e, "load_mat() requires a path, directory, or at least one texture map (albedo, normal, orm, rough, metal, ao, height, emissive)");
		return TEX_COMPILE_ERROR~;
	}
	return m;
}

fn void TexCompiler.emit_load_mat_layer(&self, LoadMatArgs* la, LoadMatMaps* m, float vm_scale, uint dst_mreg)
{
	TexLayer layer = { .kind = BASE_PBR, .dst_mat_reg = dst_mreg };
	if (m.albedo_img >= 0)
	{
		if (la.has_tint)
		{
			sz base = self.prog.code.len();
			self.prog.code.push({ .op = PUSH_CONST, .imm = vm_scale });
			self.prog.code.push({ .op = SAMPLE_IMAGE_COLOR, .target = m.albedo_img, .aux = (int)la.sample_mode.ordinal });
			int cidx = (int)self.prog.const_colors.len();
			self.prog.const_colors.push({ la.tint_srgb.x, la.tint_srgb.y, la.tint_srgb.z, 1.0f });
			self.prog.code.push({ .op = PUSH_COLOR, .target = cidx });
			self.prog.code.push({ .op = PUSH_CONST, .imm = 1.0f });
			self.prog.code.push({ .op = BLEND_COLOR, .target = (int)TexBlendMode.MULTIPLY.ordinal });
			layer.color_a = {
				.valid = true,
				.is_dynamic = true,
				.has_alpha = m.albedo_has_alpha && !la.has_alpha_override,
				.expr = {
					.valid = true,
					.is_const = false,
					.start = (uint)base,
					.len = 5,
				},
			};
		}
		else
		{
			layer.color_a = self.emit_img_color_val(
				m.albedo_img, la.sample_mode, vm_scale, m.albedo_has_alpha && !la.has_alpha_override);
		}
	}
	else
	{
		layer.color_a = {
			.valid = true,
			.const_color = la.has_tint
				? (Vec4f){ la.tint_srgb.x, la.tint_srgb.y, la.tint_srgb.z, 1.0f }
				: (Vec4f){ 1.0f, 1.0f, 1.0f, 1.0f },
		};
	}

	if (la.has_alpha_override)
	{
		layer.alpha = const_scalar_ref(la.alpha_override);
	}
	else if (!m.albedo_has_alpha)
	{
		layer.alpha = const_scalar_ref(1.0f);
	}

	if (m.rough_img >= 0) { layer.rough_a = self.emit_img_scalar_ref(m.rough_img, la.sample_mode, vm_scale, m.rough_chan); }
	else if (m.orm_img >= 0) { layer.rough_a = self.emit_img_scalar_ref(m.orm_img, la.sample_mode, vm_scale, 2); }
	else { layer.rough_a = const_scalar_ref(m.rough_factor); }

	if (m.metal_img >= 0) { layer.metal = self.emit_img_scalar_ref(m.metal_img, la.sample_mode, vm_scale, m.metal_chan); }
	else if (m.orm_img >= 0) { layer.metal = self.emit_img_scalar_ref(m.orm_img, la.sample_mode, vm_scale, 3); }
	else { layer.metal = const_scalar_ref(m.metal_factor); }

	if (m.ao_img >= 0) { layer.ao = self.emit_img_scalar_ref(m.ao_img, la.sample_mode, vm_scale, m.ao_chan); }
	else if (m.orm_img >= 0) { layer.ao = self.emit_img_scalar_ref(m.orm_img, la.sample_mode, vm_scale, 1); }
	else { layer.ao = const_scalar_ref(m.ao_factor); }

	if (m.normal_img >= 0)
	{
		layer.normal_map = self.emit_img_color_val(m.normal_img, la.sample_mode, vm_scale, false);
		layer.normal_flip_y = la.normal_flip_y;
		self.prog.uses_normal_map = true;
	}
	if (la.has_normal_strength)
	{
		layer.normal_strength = const_scalar_ref(la.normal_strength);
		self.prog.uses_normal_strength = true;
	}
	if (m.height_img >= 0 && m.normal_img < 0)
	{
		// Only differentiate height into normals when no authored normal map is supplied.
		layer.height = self.emit_img_scalar_ref(m.height_img, la.sample_mode, vm_scale, m.height_chan);
	}
	if (m.emissive_img >= 0)
	{
		layer.color_b = self.emit_img_color_val(m.emissive_img, la.sample_mode, vm_scale, false);
		layer.emissive_strength = const_scalar_ref(la.emissive_strength);
	}

	self.prog.is_procedural = true;
	if (la.sample_mode == UV) self.prog.uses_uv_images = true;
	self.prog.layers.push(layer);
}

fn DirectTexDesc TexCompiler.build_load_mat_direct_desc(&self, LoadMatArgs* la, LoadMatMaps* m)
{
	DirectTexDesc d = default_direct_tex_desc();
	d.enabled = true;
	d.albedo_img = m.albedo_img;
	d.albedo_has_alpha = m.albedo_has_alpha;
	d.normal_img = m.normal_img;
	d.normal_flip_y = la.normal_flip_y;
	d.normal_strength = la.normal_strength;
	d.orm_img = m.orm_img;
	d.ao_img = m.ao_img;
	d.ao_chan = m.ao_chan;
	d.rough_img = m.rough_img;
	d.rough_chan = m.rough_chan;
	d.metal_img = m.metal_img;
	d.metal_chan = m.metal_chan;
	d.height_img = m.height_img;
	d.height_chan = m.height_chan;
	d.bump_distance = la.bump_distance;
	d.bump_strength = la.bump_strength;
	d.emissive_img = m.emissive_img;
	d.emissive_strength = la.emissive_strength;
	d.rough_factor = m.rough_factor;
	d.metal_factor = m.metal_factor;
	d.ao_factor = m.ao_factor;
	d.alpha_override = la.alpha_override;
	d.has_alpha_override = la.has_alpha_override;
	d.has_tint = la.has_tint;
	d.tint_srgb = la.tint_srgb;

	if (m.albedo_img >= 0 && !m.from_packed_layers && !la.has_alpha_override)
	{
		d.albedo_passthrough = self.prog.images[(sz)m.albedo_img].raw_ktx2.len > 0;
	}
	if (m.normal_img >= 0 && !m.from_packed_layers && !la.normal_flip_y)
	{
		d.normal_passthrough = self.prog.images[(sz)m.normal_img].raw_ktx2.len > 0;
	}
	if (m.orm_img >= 0 && !m.from_packed_layers && m.ao_img < 0 && m.rough_img < 0 && m.metal_img < 0)
	{
		d.orm_passthrough = self.prog.images[(sz)m.orm_img].raw_ktx2.len > 0;
	}
	if (m.emissive_img >= 0 && !m.from_packed_layers)
	{
		d.emissive_passthrough = self.prog.images[(sz)m.emissive_img].raw_ktx2.len > 0;
	}
	if (m.height_img >= 0 && !m.from_packed_layers && m.height_chan == 0)
	{
		d.height_passthrough = self.prog.images[(sz)m.height_img].raw_ktx2.len > 0;
	}
	return d;
}

fn void? TexCompiler.compile_load_mat_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	LoadMatArgs la = self.parse_load_mat_args(e, args)!;
	LoadMatMaps maps = self.load_mat_resolve_maps(e, &la)!;

	// Triplanar mode bakes `scale` into 3D VM sampling; only UV mode maps `scale` to `uv_scale`
	// so scale is never double-applied via `KHR_texture_transform`.
	float vm_scale = (la.sample_mode == TRIPLANAR && la.has_scale) ? la.scale_val.x : 1.0f;
	if (la.has_uv_scale)
	{
		self.set_prog_uv_scale(dst_mreg, la.uv_scale_val, explicit: true);
	}
	else if (la.sample_mode == UV && la.has_scale)
	{
		self.set_prog_uv_scale(dst_mreg, la.scale_val, explicit: true);
	}
	if (la.has_uv_offset) self.set_prog_uv_offset(dst_mreg, la.uv_offset);
	if (la.has_uv_rot) self.set_prog_uv_rot(dst_mreg, la.uv_rot);
	if (la.has_world_uv_arg) self.set_prog_world_uv(dst_mreg, la.world_uv_enabled, la.world_uv);
	if (la.has_double_sided) self.set_prog_double_sided(dst_mreg, la.double_sided);
	if (la.has_alpha_mode) self.set_prog_alpha_mode(dst_mreg, la.alpha_mode);
	if (la.has_alpha_cutoff) self.set_prog_alpha_cutoff(dst_mreg, la.alpha_cutoff);
	if (la.has_ior) self.set_prog_ior(dst_mreg, la.ior);
	if (la.has_unlit) self.set_prog_unlit(dst_mreg, la.unlit);
	if (la.has_ktx) self.set_prog_ktx_hint(dst_mreg, la.ktx_hint);

	self.emit_load_mat_layer(&la, &maps, vm_scale, dst_mreg);

	if (la.explicit_tileable)
	{
		self.set_prog_tileable(dst_mreg, la.tileable_val);
	}
	else if (la.sample_mode == UV && dst_mreg == 0u && !self.props_set.tileable)
	{
		self.prog.tileable = true;
		self.load_mat_implicit_tileable = true;
	}

	if (la.sample_mode == UV && dst_mreg == 0u && self.prog.tileable)
	{
		self.prog.direct = self.build_load_mat_direct_desc(&la, &maps);
	}
}

// --- Tiling & pipeline dispatch ---

fn void? TexCompiler.compile_tile_stage(&self, lang::Expr* e, lang::CallArg[] args, bool is_tile_stage, uint dst_mreg)
{
	String stage_name = is_tile_stage ? "tile()" : "uv_transform()";
	bool seamless_set = false;
	bool seamless_val = true;

	foreach (i, arg : args)
	{
		if (arg.name.len == 0)
		{
			if (i == 0)
			{
				Vec2f sc = self.compile_const_vec2_arg(arg.value, stage_name, allow_scalar: true, reject_zero: true)!;
				self.set_prog_uv_scale(dst_mreg, sc, explicit: true);
				continue;
			}
			self.fail_fmt(e, "%s accepts at most one positional argument (scale)", stage_name);
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "scale":
			case "uv_scale":
				Vec2f sc = self.compile_const_vec2_arg(arg.value, "scale", allow_scalar: true, reject_zero: true)!;
				self.set_prog_uv_scale(dst_mreg, sc, explicit: true);
			case "offset":
			case "uv_offset":
				Vec2f off = self.compile_const_vec2_arg(arg.value, "offset", allow_scalar: false, reject_zero: false)!;
				self.set_prog_uv_offset(dst_mreg, off);
			case "rot":
			case "uv_rot":
			case "rotation":
				float rot = self.compile_const_deg_arg(arg.value, "rot")!;
				self.set_prog_uv_rot(dst_mreg, rot);
			case "seamless":
			case "tileable":
				seamless_val = self.compile_const_bool_arg(arg.value, arg.name)!;
				seamless_set = true;
			case "world_uv":
			case "auto_uv":
				Vec2f wuv = { 1.0f, 1.0f };
				String wwhat = arg.name == "auto_uv"
					? (is_tile_stage ? "tile(auto_uv=...)" : "uv_transform(auto_uv=...)")
					: (is_tile_stage ? "tile(world_uv=...)" : "uv_transform(world_uv=...)");
				bool wuv_en = self.compile_const_world_uv_arg(arg.value, wwhat, &wuv)!;
				self.set_prog_world_uv(dst_mreg, wuv_en, wuv);
			default:
				self.fail_fmt(e, is_tile_stage ? "Unknown tile() argument '%s'" : "Unknown uv_transform() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}

	if (is_tile_stage || seamless_set)
	{
		self.set_prog_tileable(dst_mreg, seamless_val);
	}
}

fn ExportLayerBlend? TexCompiler.parse_export_blend_arg(&self, lang::ExprId id)
{
	String raw = self.resolve_string_arg(id, "overlay(blend=...)")!;
	switch (raw)
	{
		case "mix":
		case "normal":     return MIX;
		case "multiply":   return MULTIPLY;
		case "add":        return ADD;
		case "subtract":   return SUBTRACT;
		case "screen":     return SCREEN;
		case "overlay":    return OVERLAY;
		case "soft_light": return SOFT_LIGHT;
		case "difference": return DIFFERENCE;
		case "darken":     return DARKEN;
		case "lighten":    return LIGHTEN;
		default:
			self.fail_fmt(
				self.ast.expr(id),
				"Unknown overlay(blend='%s'); expected mix, multiply, add, subtract, screen, overlay, soft_light, difference, darken, or lighten",
				raw
			);
			return TEX_COMPILE_ERROR~;
	}
}

fn ExportLayerMaskSource? TexCompiler.parse_export_mask_source_arg(&self, lang::ExprId id)
{
	String raw = self.resolve_string_arg(id, "overlay(mask_source=...)")!;
	switch (raw)
	{
		case "none":         return NONE;
		case "texture":      return TEXTURE;
		case "vertex_color": return VERTEX_COLOR;
		default:
			self.fail_fmt(
				self.ast.expr(id),
				"Unknown overlay(mask_source='%s'); expected none, texture, or vertex_color",
				raw
			);
			return TEX_COMPILE_ERROR~;
	}
}

fn bool parse_vcolor_mask_shorthand(String raw, ExportLayerMaskChannel* out_ch, String* out_attr) @local
{
	char ch;
	if (raw.len == 8 && raw[:7] == "vcolor.")
	{
		*out_attr = "";
		ch = raw[7];
	}
	else if (raw.len == 9 && raw[:8] == "vcolor0.")
	{
		*out_attr = "COLOR_0";
		ch = raw[8];
	}
	else if (raw.len == 9 && raw[:8] == "vcolor1.")
	{
		*out_attr = "COLOR_1";
		ch = raw[8];
	}
	else
	{
		return false;
	}
	switch (ch)
	{
		case 'r': case 'R': *out_ch = R; return true;
		case 'g': case 'G': *out_ch = G; return true;
		case 'b': case 'B': *out_ch = B; return true;
		case 'a': case 'A': *out_ch = A; return true;
		default: return false;
	}
}

fn ExportLayerMaskChannel? TexCompiler.parse_export_mask_channel_arg(&self, lang::ExprId id)
{
	String raw = self.resolve_string_arg(id, "overlay(mask_channel=...)")!;
	switch (raw)
	{
		case "r": case "R": return R;
		case "g": case "G": return G;
		case "b": case "B": return B;
		case "a": case "A": return A;
		default:
			self.fail_fmt(
				self.ast.expr(id),
				"Unknown overlay(mask_channel='%s'); expected r, g, b, or a",
				raw
			);
			return TEX_COMPILE_ERROR~;
	}
}

fn void? TexCompiler.compile_overlay_stage(&self, lang::Expr* e, lang::CallArg[] args, uint dst_mreg)
{
	if (dst_mreg != 0u)
	{
		self.fail(e, "overlay() can only be piped onto the primary material output");
		return TEX_COMPILE_ERROR~;
	}

	TexExportLayerDesc desc = {
		.enabled = true,
		.blend_mode = MIX,
		.opacity = 1.0f,
		.tint_srgb = { 1.0f, 1.0f, 1.0f },
		.bump_strength = 1.0f,
		.mask_source = NONE,
		.mask_channel = R,
		.uv_scale = { 1.0f, 1.0f },
		.mask_uv_scale = { 1.0f, 1.0f },
		.detail_uv_scale = { 1.0f, 1.0f },
		.pack_albedo_img = -1,
		.pack_normal_img = -1,
	};
	defer (catch err)
	{
		if (desc.name.len > 0) desc.name.free(self.prog.allocator);
		if (desc.mask_attribute.len > 0) desc.mask_attribute.free(self.prog.allocator);
	}
	bool explicit_mask_source = false;
	bool explicit_detail_strength = false;

	foreach (arg : args)
	{
		if (arg.name.len == 0)
		{
			self.fail(e, "overlay() expects keyword arguments");
			return TEX_COMPILE_ERROR~;
		}
		switch (arg.name)
		{
			case "name":
				String s = self.resolve_string_arg(arg.value, "overlay(name=...)")!;
				if (desc.name.len > 0) desc.name.free(self.prog.allocator);
				desc.name = s.len > 0 ? s.copy(self.prog.allocator) : "";
			case "enabled":
				desc.enabled = self.compile_const_bool_arg(arg.value, "overlay(enabled=...)")!;
			case "blend":
				desc.blend_mode = self.parse_export_blend_arg(arg.value)!;
			case "opacity":
				float op = self.compile_const_nonneg_float_arg(arg.value, "overlay(opacity=...)")!;
				desc.opacity = math::clamp(op, 0.0f, 1.0f);
			case "color":
				desc.color = self.compile_color(arg.value)!;
			case "tint":
				desc.tint_srgb = self.compile_const_color_arg(arg.value, "overlay(tint=...)")!;
				desc.has_tint = true;
			case "rough":
			case "roughness":
				desc.rough = self.compile_scalar(arg.value)!;
			case "metal":
			case "metallic":
				desc.metal = self.compile_scalar(arg.value)!;
			case "height":
				desc.height = self.compile_scalar(arg.value)!;
			case "normal":
			case "normal_map":
				desc.normal_map = self.compile_color(arg.value)!;
			case "normal_flip_y":
				desc.normal_flip_y = self.compile_const_bool_arg(arg.value, "overlay(normal_flip_y=...)")!;
			case "normal_strength":
				desc.normal_strength = self.compile_scalar(arg.value)!;
			case "bump_distance":
				desc.bump_distance = self.compile_const_nonneg_float_arg(arg.value, "overlay(bump_distance=...)")!;
			case "bump_strength":
				desc.bump_strength = self.compile_const_nonneg_float_arg(arg.value, "overlay(bump_strength=...)")!;
			case "height_blend":
				float hb = self.compile_const_nonneg_float_arg(arg.value, "overlay(height_blend=...)")!;
				desc.height_blend = math::clamp(hb, 0.0f, 1.0f);
			case "height_offset":
				desc.height_offset = self.compile_const_float_arg(arg.value, "overlay(height_offset=...)")!;
			case "detail":
				desc.detail = self.compile_scalar(arg.value)!;
			case "detail_strength":
				float ds = self.compile_const_nonneg_float_arg(arg.value, "overlay(detail_strength=...)")!;
				desc.detail_strength = math::clamp(ds, 0.0f, 1.0f);
				explicit_detail_strength = true;
			case "detail_scale":
			case "detail_uv_scale":
				desc.detail_uv_scale = self.compile_const_vec2_arg(arg.value, "overlay(detail_uv_scale=...)", allow_scalar: true, reject_zero: true)!;
				desc.has_detail_uv_transform = true;
			case "detail_offset":
			case "detail_uv_offset":
				desc.detail_uv_offset = self.compile_const_vec2_arg(arg.value, "overlay(detail_uv_offset=...)", allow_scalar: false, reject_zero: false)!;
				desc.has_detail_uv_transform = true;
			case "emissive":
				desc.emissive = self.compile_color(arg.value)!;
			case "emissive_strength":
				desc.emissive_strength = self.compile_scalar(arg.value)!;
			case "mask":
				String mask_str;
				ExportLayerMaskChannel vcol_ch;
				String vcol_attr;
				if (self.try_resolve_string_arg(arg.value, &mask_str)
					&& parse_vcolor_mask_shorthand(mask_str, &vcol_ch, &vcol_attr))
				{
					desc.mask_source = VERTEX_COLOR;
					desc.mask_channel = vcol_ch;
					if (vcol_attr.len > 0)
					{
						if (desc.mask_attribute.len > 0) desc.mask_attribute.free(self.prog.allocator);
						desc.mask_attribute = vcol_attr.copy(self.prog.allocator);
					}
					explicit_mask_source = true;
				}
				else
				{
					desc.mask = self.compile_scalar(arg.value)!;
					if (!explicit_mask_source) desc.mask_source = TEXTURE;
				}
			case "mask_source":
				desc.mask_source = self.parse_export_mask_source_arg(arg.value)!;
				explicit_mask_source = true;
			case "mask_channel":
				desc.mask_channel = self.parse_export_mask_channel_arg(arg.value)!;
			case "mask_invert":
				desc.mask_invert = self.compile_const_bool_arg(arg.value, "overlay(mask_invert=...)")!;
			case "mask_attribute":
				String attr = self.resolve_string_arg(arg.value, "overlay(mask_attribute=...)")!;
				if (desc.mask_attribute.len > 0) desc.mask_attribute.free(self.prog.allocator);
				desc.mask_attribute = attr.len > 0 ? attr.copy(self.prog.allocator) : "";
			case "scale":
			case "uv_scale":
				desc.uv_scale = self.compile_const_vec2_arg(arg.value, "overlay(uv_scale=...)", allow_scalar: true, reject_zero: true)!;
				desc.has_uv_transform = true;
			case "offset":
			case "uv_offset":
				desc.uv_offset = self.compile_const_vec2_arg(arg.value, "overlay(uv_offset=...)", allow_scalar: false, reject_zero: false)!;
				desc.has_uv_transform = true;
			case "mask_scale":
			case "mask_uv_scale":
				desc.mask_uv_scale = self.compile_const_vec2_arg(arg.value, "overlay(mask_uv_scale=...)", allow_scalar: true, reject_zero: true)!;
				desc.has_mask_uv_transform = true;
			case "mask_offset":
			case "mask_uv_offset":
				desc.mask_uv_offset = self.compile_const_vec2_arg(arg.value, "overlay(mask_uv_offset=...)", allow_scalar: false, reject_zero: false)!;
				desc.has_mask_uv_transform = true;
			case "res":
				float r = self.compile_const_pos_float_arg(arg.value, "overlay(res=...)")!;
				uint ru = (uint)math::round(r);
				if (ru < 4 || ru > 4096)
				{
					self.fail(self.ast.expr(arg.value), "overlay(res=...) must be in [4, 4096]");
					return TEX_COMPILE_ERROR~;
				}
				desc.res_override = ru;
			case "tileable":
				desc.tileable = self.compile_const_bool_arg(arg.value, "overlay(tileable=...)")!;
				desc.explicit_tileable = true;
			case "pack":
				LoadMatArgs la = {
					.path_id = arg.value,
					.albedo_id = lang::NO_EXPR,
					.normal_id = lang::NO_EXPR,
					.orm_id = lang::NO_EXPR,
					.rough_id = lang::NO_EXPR,
					.metal_id = lang::NO_EXPR,
					.ao_id = lang::NO_EXPR,
					.height_id = lang::NO_EXPR,
					.emissive_id = lang::NO_EXPR,
					.sample_mode = UV,
					.normal_strength = 1.0f,
					.emissive_strength = 1.0f,
					.bump_strength = 1.0f,
					.tint_srgb = { 1.0f, 1.0f, 1.0f },
				};
				LoadMatMaps maps = self.load_mat_resolve_maps(e, &la)!;
				desc.has_pack = true;
				desc.pack_albedo_img = maps.albedo_img;
				desc.pack_normal_img = maps.normal_img;
				desc.pack_albedo_passthrough = maps.albedo_img >= 0 && !maps.from_packed_layers
					&& self.prog.images[(sz)maps.albedo_img].raw_ktx2.len > 0;
				desc.pack_normal_passthrough = maps.normal_img >= 0 && !maps.from_packed_layers
					&& self.prog.images[(sz)maps.normal_img].raw_ktx2.len > 0;
			default:
				self.fail_fmt(e, "Unknown overlay() argument '%s'", arg.name);
				return TEX_COMPILE_ERROR~;
		}
	}

	if (desc.detail.valid && !explicit_detail_strength) desc.detail_strength = 0.5f;
	if (desc.has_pack && desc.normal_flip_y) desc.pack_normal_passthrough = false;
	self.prog.export_layers.push(desc);
}

fn void? TexCompiler.compile_piped_material_stage(&self, lang::ExprId stage_id, uint dst_mreg)
{
	lang::Expr* e = self.ast.expr(stage_id);
	if (e.kind != CALL)
	{
		self.fail(e, "Each stage in a Tex-Pipe material must be a function call");
		return TEX_COMPILE_ERROR~;
	}
	lang::CallArg[] args = self.ast.call_arg_slice(e.call.arg_start, e.call.arg_count);
	String callee = e.call.callee;

	switch (callee)
	{
		case "ior":
			self.compile_ior_stage(e, args, dst_mreg)!;
			return;
		case "unlit":
			self.compile_unlit_stage(e, args, dst_mreg)!;
			return;
		case "dispersion":
			self.compile_dispersion_stage(e, args, dst_mreg)!;
			return;
		case "double_sided":
			self.compile_double_sided_stage(e, args, dst_mreg)!;
			return;
		case "alpha_mode":
			self.compile_alpha_mode_stage(e, args, dst_mreg)!;
			return;
		case "alpha_cutoff":
			self.compile_alpha_cutoff_stage(e, args, dst_mreg)!;
			return;
		case "tile":
			self.compile_tile_stage(e, args, is_tile_stage: true, dst_mreg: dst_mreg)!;
			return;
		case "uv_transform":
			self.compile_tile_stage(e, args, is_tile_stage: false, dst_mreg: dst_mreg)!;
			return;
		case "overlay":
			self.compile_overlay_stage(e, args, dst_mreg)!;
			return;
		default:
			break;
	}

	// Any surface-modifying stage piped onto `load_mat` switches from direct passthrough to procedural baking.
	if (dst_mreg == 0u) self.disable_direct_passthrough();

	switch (callee)
	{
		case "layer":
		case "coat":
			self.compile_layer_stage(e, args, dst_mreg)!;
		case "mat_blend":
			self.compile_mat_blend_stage(e, args, is_piped: true, dst_mreg: dst_mreg)!;
		case "bump":
			self.compile_bump_stage(e, args, dst_mreg)!;
		case "stripe":
			self.compile_stripe_stage(e, args, dst_mreg)!;
		case "weave":
			self.compile_weave_stage(e, args, dst_mreg)!;
		case "checker":
			self.compile_checker_stage(e, args, dst_mreg)!;
		case "bricks":
			self.compile_bricks_stage(e, args, dst_mreg)!;
		case "hex":
			self.compile_hex_stage(e, args, dst_mreg)!;
		case "panel_lines":
			self.compile_panel_lines_stage(e, args, dst_mreg)!;
		case "emissive":
			self.compile_emissive_stage(e, args, dst_mreg)!;
		case "alpha":
			self.compile_alpha_stage(e, args, dst_mreg)!;
		case "sheen":
			self.compile_sheen_stage(e, args, dst_mreg)!;
		case "clearcoat":
			self.compile_clearcoat_stage(e, args, dst_mreg)!;
		case "anisotropy":
			self.compile_anisotropy_stage(e, args, dst_mreg)!;
		case "specular":
			self.compile_specular_stage(e, args, dst_mreg)!;
		case "transmission":
			self.compile_transmission_stage(e, args, dst_mreg)!;
		case "volume":
			self.compile_volume_stage(e, args, dst_mreg)!;
		case "image":
		case "tex":
			self.compile_image_stage(e, args, dst_mreg)!;
		case "decal_proj":
			self.compile_decal_proj_stage(e, args, dst_mreg)!;
		default:
			if (try m = self.find_macro(callee))
			{
				// Copy current `dst_mreg` into an isolated temp register so the macro can read its
				// piped input multiple times without aliasing `dst_mreg`.
				uint in_mreg = self.alloc_mreg(e)!;
				defer self.free_mreg(in_mreg);
				self.prog.layers.push({
					.kind = MAT_COPY,
					.dst_mat_reg = in_mreg,
					.src_mat_reg = dst_mreg,
				});
				self.expand_macro_as_material(e, m, args, has_piped_mreg: true, piped_mreg: in_mreg, dst_mreg: dst_mreg)!;
				return;
			}
			self.fail_fmt(e, "Unknown Tex-Pipe stage '%s'", callee);
			return TEX_COMPILE_ERROR~;
	}
}

fn void collect_pipe_stages(lang::Program* ast, lang::ExprId id, List {lang::ExprId}* out) @local
{
	lang::Expr* e = ast.expr(id);
	if (e.kind == PIPE)
	{
		collect_pipe_stages(ast, e.pipe.left, out);
		collect_pipe_stages(ast, e.pipe.right, out);
		return;
	}
	out.push(id);
}

fn void? TexCompiler.compile_material_into(&self, lang::ExprId id, uint dst_mreg)
{
	lang::Expr* e = self.ast.expr(id);
	switch (e.kind)
	{
		case BLOCK:
			sz saved_syms = self.syms.len();
			sz saved_limit = self.sym_limit;
			defer self.pop_block_syms(saved_syms, saved_limit);
			self.compile_block_stmts(e)!;
			self.compile_material_into(e.block.result, dst_mreg)!;

		case ASSEMBLE:
			sz saved_syms = self.syms.len();
			sz saved_limit = self.sym_limit;
			defer self.pop_block_syms(saved_syms, saved_limit);
			lang::StmtId[] stmts = self.ast.block_stmt_slice(e.assemble.stmt_start, e.assemble.stmt_count);
			lang::ExprId res_id = lang::NO_EXPR;
			foreach (i, sid : stmts)
			{
				lang::Stmt st = *self.ast.stmt(sid);
				if (st.kind == ASSIGN)
				{
					self.bind_local_assign(st.assign.name, st.assign.value)!;
					if (i + 1 == stmts.len && st.assign.name == "out" && res_id == lang::NO_EXPR)
					{
						res_id = st.assign.value;
					}
				}
				else if (st.kind == EXPR)
				{
					if (res_id != lang::NO_EXPR)
					{
						self.fail(e, "Material block must contain a single result expression");
						return TEX_COMPILE_ERROR~;
					}
					res_id = st.expr.value;
				}
				else
				{
					self.fail_at(st.line, st.col, "Unsupported statement inside material block");
					return TEX_COMPILE_ERROR~;
				}
			}
			if (res_id == lang::NO_EXPR)
			{
				self.fail(e, "Material block must end with a result expression");
				return TEX_COMPILE_ERROR~;
			}
			self.compile_material_into(res_id, dst_mreg)!;

		case PIPE:
			List {lang::ExprId} stages;
			stages.init(self.prog.allocator);
			defer stages.free();
			collect_pipe_stages(self.ast, id, &stages);
			self.compile_material_into(stages[0], dst_mreg)!;
			for (sz i = 1; i < stages.len(); i++)
			{
				self.compile_piped_material_stage(stages[i], dst_mreg)!;
			}

		case IDENT:
			if (try sym = self.find_sym(e.name))
			{
				if (sym.kind == SYM_MATERIAL)
				{
					if (sym.reg != dst_mreg)
					{
						self.prog.layers.push({
							.kind = MAT_COPY,
							.dst_mat_reg = dst_mreg,
							.src_mat_reg = sym.reg,
						});
					}
					return;
				}
				if (sym.kind == SYM_AST_REF && sym.def_ast != null && sym.def_expr != lang::NO_EXPR)
				{
					TexScopeGuard g = self.enter_sym_scope(e, sym)!;
					defer self.leave_sym_scope(g);
					self.compile_material_into(g.def_expr, dst_mreg)!;
					return;
				}
				self.fail_fmt(e, "Variable '%s' is not a material", e.name);
				return TEX_COMPILE_ERROR~;
			}
			if (try ext = self.find_material(e.name))
			{
				if (ext.prog != null)
				{
					self.inline_external_program(e, ext.prog, dst_mreg)!;
				}
				else
				{
					self.emit_flat_material_into(ext.flat, dst_mreg);
				}
				return;
			}
			self.fail_fmt(e, "Unknown material '%s'", e.name);
			return TEX_COMPILE_ERROR~;

		case CALL:
			lang::CallArg[] args = self.ast.call_arg_slice(e.call.arg_start, e.call.arg_count);
			switch (e.call.callee)
			{
				case "pbr":
				case "material":
					self.compile_pbr_stage(e, args, dst_mreg)!;
				case "preset":
					self.compile_preset_stage(e, args, dst_mreg)!;
				case "load_mat":
					self.compile_load_mat_stage(e, args, dst_mreg)!;
				case "mat_blend":
					self.compile_mat_blend_stage(e, args, is_piped: false, dst_mreg: dst_mreg)!;
				default:
					if (try m = self.find_macro(e.call.callee))
					{
						self.expand_macro_as_material(e, m, args, has_piped_mreg: false, piped_mreg: 0, dst_mreg: dst_mreg)!;
						return;
					}
					self.fail_fmt(e, "Tex-Pipe material must start with pbr(), preset(), load_mat(), mat_blend(), or a material, got '%s'", e.call.callee);
					return TEX_COMPILE_ERROR~;
			}

		default:
			self.fail(e, "Material expression must evaluate to a material (pbr, preset, block, or material reference)");
			return TEX_COMPILE_ERROR~;
	}
}
