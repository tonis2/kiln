<*
 Trim-sheet data model (`TrimSheet`, `TrimRegion`, `TrimMapOpts`) and per-face /
 island-aware trim-sheet UV mapping engine (`op_uv_trim`).
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::sort;
import kiln::kmath;

<* Returned when a trim-sheet definition or UV mapping operation receives invalid parameters. *>
excuse INVALID_TRIM_ARGS;

<* Returned when a requested region name does not exist in a trim sheet. *>
excuse TRIM_REGION_NOT_FOUND;

<* Layout behavior for a region inside a normalized `[0, 1]^2` trim sheet. *>
enum TrimRegionKind : char
{
	STRIP_U,
	STRIP_V,
	RECT,
}

<* Projection strategy used by `op_uv_trim` to build local metric coordinates. *>
enum TrimProj : char
{
	AUTO,
	FACE,
	BOX,
	PLANAR,
	CYLINDRICAL,
	COLUMN,
	EXISTING,
}

<* Region fitting mode used by `op_uv_trim` when mapping local coordinates into trim bounds. *>
enum TrimFit : char
{
	AUTO,
	STRETCH,
	CONTAIN,
	COVER,
	METER,
	SQUARE,
}

const double TRIM_FULL_SPAN_EPS @local = 1e-6;
const double TRIM_MIN_SPAN @local = 1e-6;
const double TRIM_PLANAR_COS_15 @local = 0.9659258262890683; // cos(15 deg)
const double TRIM_CYL_NORMAL_DOT @local = 0.35;
const double TRIM_CYL_CAP_DOT @local = 0.75;
const double TRIM_CYL_AREA_RATIO @local = 0.45;
const sz TRIM_CYL_MIN_NORMAL_DIRS @local = 6;

<*
 Parse a case-insensitive trim region kind name (`strip_u`, `strip_v`, or `rect`).

 @param [in] name : "Region kind name"

 @return "Parsed region kind"
 @return? INVALID_TRIM_ARGS
*>
fn TrimRegionKind? parse_trim_region_kind(String name) => @pool()
{
	switch (name.to_lower_tcopy())
	{
		case "strip_u":
		case "strip-u":   return STRIP_U;
		case "strip_v":
		case "strip-v":   return STRIP_V;
		case "rect":
		case "rectangle": return RECT;
		default:          return INVALID_TRIM_ARGS~;
	}
}

<*
 Parse a case-insensitive trim projection mode name (`auto`, `face`, `box`, `planar`,
 `cylindrical`/`cyl`/`cylinder`, `column`/`columns`/`stave`/`staves`, or `existing`/`uv`).

 @param [in] name : "Projection mode name"

 @return "Parsed trim projection mode"
 @return? INVALID_TRIM_ARGS
*>
fn TrimProj? parse_trim_proj(String name) => @pool()
{
	switch (name.to_lower_tcopy())
	{
		case "auto":        return AUTO;
		case "face":        return FACE;
		case "box":         return BOX;
		case "planar":      return PLANAR;
		case "cylindrical":
		case "cyl":
		case "cylinder":    return CYLINDRICAL;
		case "column":
		case "columns":
		case "stave":
		case "staves":      return COLUMN;
		case "existing":
		case "uv":          return EXISTING;
		default:            return INVALID_TRIM_ARGS~;
	}
}

<*
 Parse a case-insensitive trim fitting mode name (`auto`, `stretch`, `contain`, `cover`,
 `meter`/`meters`/`tile`, or `square`/`proportional`/`aspect`).

 @param [in] name : "Fitting mode name"

 @return "Parsed trim fit mode"
 @return? INVALID_TRIM_ARGS
*>
fn TrimFit? parse_trim_fit(String name) => @pool()
{
	switch (name.to_lower_tcopy())
	{
		case "auto":    return AUTO;
		case "stretch": return STRETCH;
		case "contain": return CONTAIN;
		case "cover":   return COVER;
		case "meter":
		case "meters":
		case "tile":         return METER;
		case "square":
		case "proportional":
		case "aspect":       return SQUARE;
		default:             return INVALID_TRIM_ARGS~;
	}
}

<* One named strip or rectangular sub-region within a normalized `[0, 1]^2` trim sheet. *>
struct TrimRegion
{
	String name;         // owned by `TrimSheet.allocator` when stored in a `TrimSheet`
	TrimRegionKind kind; // strip orientation or bounded rectangle
	double u0;           // minimum U in `[0, 1]` (`u0 < u1`)
	double v0;           // minimum V in `[0, 1]` (`v0 < v1`)
	double u1;           // maximum U in `[0, 1]`
	double v1;           // maximum V in `[0, 1]`
	double pad_u;        // UV inset along U (`< 0` inherits sheet `pad_px / tex_w`; `0` = explicit no pad)
	double pad_v;        // UV inset along V (`< 0` inherits sheet `pad_px / tex_h`; `0` = explicit no pad)
	double meters;       // physical meters per UV tile (`<= 0` inherits sheet `meters`)
}

<* Owning trim-sheet definition holding texture metadata, material, and named regions. *>
struct TrimSheet
{
	Allocator allocator;       // owner of `material.name`, region names, and `regions`
	bool has_material;         // true when `material` holds a valid material definition
	MaterialDef material;      // optional material (`material.name` owned by `allocator`)
	double tex_w;              // texture width in pixels (`> 0` for `pad_px` conversion)
	double tex_h;              // texture height in pixels (`> 0` for `pad_px` conversion)
	double meters;             // default physical meters per UV tile (`> 0` when set)
	double pad_px;             // default inset padding in pixels (`>= 0`)
	double pad_u_uv;           // default inset padding along U in UV units (used when `has_pad_uv` is true)
	double pad_v_uv;           // default inset padding along V in UV units (used when `has_pad_uv` is true)
	bool has_pad_uv;           // true when `pad_u_uv`/`pad_v_uv` override `pad_px`
	int grid_cols;             // optional uniform grid column count (`>= 0`)
	int grid_rows;             // optional uniform grid row count (`>= 0`)
	List {TrimRegion} regions; // named trim regions owned by `allocator`
}

<* Options controlling `op_uv_trim` projection and fitting into a trim region. *>
struct TrimMapOpts
{
	TrimRegion region;    // target normalized region (resolved via `effective_region` if from a sheet)
	TrimProj proj;        // local metric projection mode (default `AUTO`)
	TrimFit fit;          // region fitting mode (default `AUTO`)
	Axis axis;            // principal axis for `PLANAR` and `CYLINDRICAL` (default `Y`)
	double tile;          // repeat multiplier for metric/strip modes (`> 0`, finite)
	double rot_deg;       // CCW rotation in local `(lu, lv)` space before fitting (degrees, finite)
	bool flip_u;          // mirror mapped U coordinate
	bool flip_v;          // mirror mapped V coordinate
	Vec2d offset;         // additive UV offset `(du, dv)` (cross-axis ignored on strips to prevent bleed)
	double align;         // cross-axis alignment anchor in `[0, 1]` for `RECT` `CONTAIN`/`COVER` (`0.5` = center)
	bool align_long_edge; // align primary axis along longest edge / PCA principal axis
	double sheet_aspect;  // sheet width / height ratio (`> 0`, finite)
}

<*
 Build default `TrimMapOpts` targeting `region` with `tile = 1.0`, `align = 0.5`,
 `align_long_edge = true`, and `sheet_aspect = 1.0`.

 @param region : "Target trim region"

 @return "Initialized mapping options"
*>
fn TrimMapOpts default_trim_map_opts(TrimRegion region)
{
	return {
		.region = region,
		.proj = AUTO,
		.fit = AUTO,
		.axis = Y,
		.tile = 1.0,
		.rot_deg = 0.0,
		.flip_u = false,
		.flip_v = false,
		.offset = { 0.0, 0.0 },
		.align = 0.5,
		.align_long_edge = true,
		.sheet_aspect = 1.0,
	};
}

<*
 Initialize an empty `TrimSheet` owned by `allocator`.

 @param [&out] self : "Trim sheet to initialize"
 @param [&inout] allocator : "Owner allocator for material name and regions"
*>
fn void TrimSheet.init(&self, Allocator allocator = mem)
{
	*self = {};
	self.allocator = allocator;
	self.regions.init(allocator);
}

<*
 Release all memory owned by `self`. Safe to call repeatedly.

 @param [&inout] self : "Trim sheet to release"
*>
fn void TrimSheet.free(&self)
{
	if (self.allocator == null) return;
	if (self.material.name.len > 0) alloc::free(self.allocator, self.material.name);
	foreach (&r : self.regions)
	{
		if (r.name.len > 0) alloc::free(self.allocator, r.name);
	}
	self.regions.free();
	self.material = {};
	self.has_material = false;
	self.allocator = null;
}

<*
 Deep-copy `self` into a new `TrimSheet` owned by `allocator`.

 @param [&in] self : "Source trim sheet"
 @param [&inout] allocator : "Allocator owning the clone"

 @return "Cloned trim sheet"
*>
fn TrimSheet TrimSheet.clone(&self, Allocator allocator = mem)
{
	TrimSheet copy;
	copy.init(allocator);
	copy.tex_w = self.tex_w;
	copy.tex_h = self.tex_h;
	copy.meters = self.meters;
	copy.pad_px = self.pad_px;
	copy.pad_u_uv = self.pad_u_uv;
	copy.pad_v_uv = self.pad_v_uv;
	copy.has_pad_uv = self.has_pad_uv;
	copy.grid_cols = self.grid_cols;
	copy.grid_rows = self.grid_rows;
	if (self.has_material)
	{
		copy.has_material = true;
		copy.material = self.material;
		copy.material.name = self.material.name.len > 0 ? self.material.name.copy(allocator) : "";
	}
	copy.regions.reserve(self.regions.len());
	foreach (r : self.regions)
	{
		TrimRegion dr = r;
		dr.name = r.name.len > 0 ? r.name.copy(allocator) : "";
		copy.regions.push(dr);
	}
	return copy;
}

<*
 Assign or replace the sheet's material definition, copying `def.name` into `self.allocator`.

 @param [&inout] self : "Target trim sheet"
 @param def : "Material definition to copy"
 @require self.allocator != null : "TrimSheet not initialized"
*>
fn void TrimSheet.set_material(&self, MaterialDef def)
{
	if (self.material.name.len > 0) alloc::free(self.allocator, self.material.name);
	MaterialDef stored = def;
	stored.name = def.name.len > 0 ? def.name.copy(self.allocator) : "";
	self.material = stored;
	self.has_material = true;
}

<*
 Insert or replace a region in `self`, copying `region.name` into `self.allocator`.

 @param [&inout] self : "Target trim sheet"
 @param region : "Region definition (`name` is copied; matching non-empty name replaces in place)"
 @require self.allocator != null : "TrimSheet not initialized"
*>
fn void TrimSheet.add_region(&self, TrimRegion region)
{
	if (region.name.len > 0)
	{
		foreach (&existing : self.regions)
		{
			if (existing.name == region.name)
			{
				String keep_name = existing.name;
				*existing = region;
				existing.name = keep_name;
				return;
			}
		}
	}
	TrimRegion stored = region;
	stored.name = region.name.len > 0 ? region.name.copy(self.allocator) : "";
	self.regions.push(stored);
}

<*
 Look up a trim region by exact name.

 @param [&in] self : "Trim sheet to search"
 @param [in] name : "Region name"

 @return "Matching region (borrows `name` from `self`)"
 @return? TRIM_REGION_NOT_FOUND
*>
fn TrimRegion? TrimSheet.find_region(&self, String name)
{
	foreach (r : self.regions)
	{
		if (r.name == name) return r;
	}
	return TRIM_REGION_NOT_FOUND~;
}

fn void clamp_padded_span(double a0, double a1, double pad, double* out0, double* out1) @local
{
	double span = a1 - a0;
	double p = math::max(pad, 0.0);
	if (span <= TRIM_MIN_SPAN)
	{
		*out0 = a0;
		*out1 = a1;
		return;
	}
	double max_pad = (span - TRIM_MIN_SPAN) * 0.5;
	if (p > max_pad) p = max_pad;
	*out0 = a0 + p;
	*out1 = a1 - p;
}

<*
 Compute effective padded UV bounds `[eu0, eu1] x [ev0, ev1]` for `r`.

 Full-span `STRIP_U` leaves U unpadded (`[0, 1]`) and full-span `STRIP_V` leaves V
 unpadded (`[0, 1]`) so seamless tiling never samples border padding. Padding is clamped
 so each axis keeps at least `1e-6` span (or its original span if already narrower).

 @param r : "Trim region with resolved UV padding (`pad_u`, `pad_v`)"
 @param [&out] out_u0 : "Effective minimum U"
 @param [&out] out_v0 : "Effective minimum V"
 @param [&out] out_u1 : "Effective maximum U"
 @param [&out] out_v1 : "Effective maximum V"
*>
fn void compute_effective_trim_bounds(
	TrimRegion r,
	double* out_u0,
	double* out_v0,
	double* out_u1,
	double* out_v1)
{
	double pu = r.pad_u > 0.0 ? r.pad_u : 0.0;
	double pv = r.pad_v > 0.0 ? r.pad_v : 0.0;
	switch (r.kind)
	{
		case STRIP_U:
			if (r.u0 <= TRIM_FULL_SPAN_EPS && r.u1 >= 1.0 - TRIM_FULL_SPAN_EPS)
			{
				*out_u0 = 0.0;
				*out_u1 = 1.0;
			}
			else
			{
				clamp_padded_span(r.u0, r.u1, pu, out_u0, out_u1);
			}
			clamp_padded_span(r.v0, r.v1, pv, out_v0, out_v1);
		case STRIP_V:
			clamp_padded_span(r.u0, r.u1, pu, out_u0, out_u1);
			if (r.v0 <= TRIM_FULL_SPAN_EPS && r.v1 >= 1.0 - TRIM_FULL_SPAN_EPS)
			{
				*out_v0 = 0.0;
				*out_v1 = 1.0;
			}
			else
			{
				clamp_padded_span(r.v0, r.v1, pv, out_v0, out_v1);
			}
		case RECT:
			clamp_padded_span(r.u0, r.u1, pu, out_u0, out_u1);
			clamp_padded_span(r.v0, r.v1, pv, out_v0, out_v1);
	}
}

<*
 Resolve inherited padding and metric scale from `self` and apply full-span strip
 padding rules, returning a region with `pad_u = pad_v = 0` so bounds are idempotent.

 @param [&in] self : "Trim sheet supplying fallback `pad_px`, `tex_w`, `tex_h`, and `meters`"
 @param r : "Raw region (e.g. from `find_region`)"

 @return "Resolved region (borrows `r.name`)"
*>
fn TrimRegion TrimSheet.effective_region(&self, TrimRegion r)
{
	TrimRegion out = r;
	if (out.pad_u < 0.0)
	{
		out.pad_u = self.has_pad_uv
			? self.pad_u_uv
			: ((self.tex_w > 0.0 && self.pad_px > 0.0) ? (self.pad_px / self.tex_w) : 0.0);
	}
	if (out.pad_v < 0.0)
	{
		out.pad_v = self.has_pad_uv
			? self.pad_v_uv
			: ((self.tex_h > 0.0 && self.pad_px > 0.0) ? (self.pad_px / self.tex_h) : 0.0);
	}
	if (out.meters <= 0.0)
	{
		out.meters = self.meters > 0.0 ? self.meters : 1.0;
	}

	double eu0;
	double ev0;
	double eu1;
	double ev1;
	compute_effective_trim_bounds(out, &eu0, &ev0, &eu1, &ev1);
	out.u0 = eu0;
	out.v0 = ev0;
	out.u1 = eu1;
	out.v1 = ev1;
	out.pad_u = 0.0;
	out.pad_v = 0.0;
	return out;
}

fn void trim_horiz_basis(Vec3d n, Vec3d* out_u, Vec3d* out_v) @local
{
	if (math::abs(n.y) >= 0.999)
	{
		*out_u = { 1.0, 0.0, 0.0 };
		*out_v = n.y >= 0.0 ? (Vec3d){ 0.0, 0.0, -1.0 } : (Vec3d){ 0.0, 0.0, 1.0 };
	}
	else
	{
		*out_u = kmath::vec3d_safe_norm(((Vec3d){ 0.0, 1.0, 0.0 }).cross(n));
		*out_v = kmath::vec3d_safe_norm(n.cross(*out_u));
	}
}

fn void trim_canonicalize_frame(Vec3d n, bool swap_uv, Vec3d* t_u, Vec3d* t_v) @local
{
	// Keep vertical faces upright without breaking right-handedness (t_u x t_v = +n).
	if (math::abs(n.y) < 0.999)
	{
		if (t_v.y < -1e-6 || (math::abs(t_v.y) <= 1e-6 && t_u.y < -1e-6))
		{
			*t_u = -*t_u;
			*t_v = -*t_v;
		}
	}
	if (swap_uv)
	{
		Vec3d orig_u = *t_u;
		Vec3d orig_v = *t_v;
		// Preserve right-handed orientation while placing the primary axis along +V.
		*t_u = -orig_v;
		*t_v = orig_u;
	}
}

fn void trim_face_basis(
	PolyMesh* m,
	sz fi,
	Vec3d n,
	bool align_long_edge,
	bool swap_uv,
	Vec3d* out_u,
	Vec3d* out_v) @local
{
	Vec3d t_u;
	Vec3d t_v;
	bool found_edge = false;
	if (align_long_edge)
	{
		Face f = m.faces[fi];
		double best_sq = 1e-20;
		Vec3d best_dir = { 0.0, 0.0, 0.0 };
		for (sz ci = 0; ci < f.count; ci++)
		{
			Vec3d p0 = m.verts[(sz)m.face_verts[f.start + ci]];
			Vec3d p1 = m.verts[(sz)m.face_verts[f.start + (ci + 1) % f.count]];
			Vec3d e = p1 - p0;
			Vec3d e_tan = e - n * e.dot(n);
			double len_sq = e_tan.dot(e_tan);
			if (len_sq > best_sq)
			{
				best_sq = len_sq;
				best_dir = e_tan;
				found_edge = true;
			}
		}
		if (found_edge)
		{
			t_u = kmath::vec3d_safe_norm(best_dir);
			t_v = kmath::vec3d_safe_norm(n.cross(t_u));
		}
	}
	if (!found_edge)
	{
		trim_horiz_basis(n, &t_u, &t_v);
	}
	trim_canonicalize_frame(n, swap_uv, &t_u, &t_v);
	*out_u = t_u;
	*out_v = t_v;
}

fn void trim_cyl_basis(Axis axis, Vec3d* out_r0, Vec3d* out_r1, Vec3d* out_ax) @local
{
	switch (axis)
	{
		case X:
			*out_r0 = { 0.0, -1.0, 0.0 };
			*out_r1 = { 0.0, 0.0, -1.0 };
			*out_ax = { 1.0, 0.0, 0.0 };
		case Y:
			*out_r0 = { 1.0, 0.0, 0.0 };
			*out_r1 = { 0.0, 0.0, -1.0 };
			*out_ax = { 0.0, 1.0, 0.0 };
		case Z:
			*out_r0 = { 1.0, 0.0, 0.0 };
			*out_r1 = { 0.0, 1.0, 0.0 };
			*out_ax = { 0.0, 0.0, 1.0 };
	}
}

fn void trim_angle_gap_stats(
	PolyMesh* m,
	sz[] faces,
	Vec3d center,
	Vec3d e_r0,
	Vec3d e_r1,
	sz[] vert_stamp,
	sz* io_stamp,
	List {double}* angles,
	double* out_gap_mid,
	double* out_span = null) @local
{
	*io_stamp += 1;
	sz stamp_id = *io_stamp;
	angles.clear();
	sz vert_count = m.verts.len();
	foreach (fi : faces)
	{
		Face f = m.faces[fi];
		for (sz ci = 0; ci < f.count; ci++)
		{
			uint vi = m.face_verts[f.start + ci];
			if ((sz)vi >= vert_count || vert_stamp[vi] == stamp_id) continue;
			vert_stamp[vi] = stamp_id;
			Vec3d d = m.verts[(sz)vi] - center;
			double rx = d.dot(e_r0);
			double ry = d.dot(e_r1);
			if (rx * rx + ry * ry <= 1e-20) continue;
			double theta = math::atan2(ry, rx);
			if (theta < 0.0) theta += 2.0 * math::PI;
			angles.push(theta);
		}
	}

	sz n = angles.len();
	if (n < 2)
	{
		if (out_span != null) *out_span = 0.0;
		*out_gap_mid = 0.0;
		return;
	}

	double[] s = angles.array_view();
	sort::quicksort(s);

	double max_gap = 0.0;
	double gap_mid = 0.0;
	for (sz i = 0; i < n; i++)
	{
		double a0 = s[i];
		double a1 = (i + 1 < n) ? s[i + 1] : (s[0] + 2.0 * math::PI);
		double gap = a1 - a0;
		if (gap > max_gap)
		{
			max_gap = gap;
			gap_mid = a0 + 0.5 * gap;
			if (gap_mid >= 2.0 * math::PI) gap_mid -= 2.0 * math::PI;
		}
	}
	if (out_span != null) *out_span = 2.0 * math::PI - max_gap;
	*out_gap_mid = gap_mid;
}

fn Vec3d trim_faces_aabb_center(PolyMesh* m, sz[] faces) @local
{
	Aabb3d box;
	foreach (fi : faces)
	{
		Face f = m.faces[fi];
		for (sz ci = 0; ci < f.count; ci++)
		{
			box.expand(m.verts[(sz)m.face_verts[f.start + ci]]);
		}
	}
	return box.center();
}

fn void trim_map_unit(
	PolyMesh* m,
	sz[] slots,
	double[] lu,
	double[] lv,
	double eu0,
	double ev0,
	double eu1,
	double ev1,
	TrimMapOpts opts,
	double align) @local
{
	sz n = slots.len;
	if (n == 0) return;

	bool do_rot = opts.rot_deg != 0.0;
	Vec2d cs = do_rot ? uv_rot_sincos_deg(opts.rot_deg) : (Vec2d){ 1.0, 0.0 };

	double min_u = double::max;
	double max_u = -double::max;
	double min_v = double::max;
	double max_v = -double::max;
	for (sz i = 0; i < n; i++)
	{
		double x = lu[i];
		double y = lv[i];
		if (do_rot)
		{
			double rx = x * cs.x - y * cs.y;
			double ry = x * cs.y + y * cs.x;
			x = rx;
			y = ry;
			lu[i] = x;
			lv[i] = y;
		}
		if (x < min_u) min_u = x;
		if (x > max_u) max_u = x;
		if (y < min_v) min_v = y;
		if (y > max_v) max_v = y;
	}

	double span_u = max_u - min_u;
	double span_v = max_v - min_v;
	double reg_w = eu1 - eu0;
	double reg_h = ev1 - ev0;
	TrimFit eff_fit = opts.fit == AUTO ? (opts.region.kind == RECT ? STRETCH : METER) : opts.fit;
	double eff_meters = opts.region.meters > 0.0 ? opts.region.meters : 1.0;

	switch (opts.region.kind)
	{
		case STRIP_U:
			double u_density = (span_v > 1e-9 ? (reg_h / span_v) / opts.sheet_aspect : 1.0) * opts.tile;
			for (sz i = 0; i < n; i++)
			{
				double du = opts.flip_u ? (max_u - lu[i]) : (lu[i] - min_u);
				double norm_v = span_v > 1e-9 ? (lv[i] - min_v) / span_v : 0.5;
				double u;
				switch (eff_fit)
				{
					case AUTO:
					case METER:
						u = (du / eff_meters) * opts.tile + opts.offset.x;
					case STRETCH:
						double norm_u = span_u > 1e-9 ? du / span_u : 0.5;
						u = eu0 + norm_u * reg_w + opts.offset.x;
					case CONTAIN:
					case COVER:
					case SQUARE:
						u = eu0 + du * u_density + opts.offset.x;
				}
				double v = ev0 + norm_v * reg_h;
				if (opts.flip_v) v = ev0 + ev1 - v;
				m.uvs[slots[i]] = { (float)u, (float)v };
			}

		case STRIP_V:
			double v_density = (span_u > 1e-9 ? (reg_w / span_u) * opts.sheet_aspect : 1.0) * opts.tile;
			for (sz i = 0; i < n; i++)
			{
				double dv = opts.flip_v ? (max_v - lv[i]) : (lv[i] - min_v);
				double norm_u = span_u > 1e-9 ? (lu[i] - min_u) / span_u : 0.5;
				double u = eu0 + norm_u * reg_w;
				if (opts.flip_u) u = eu0 + eu1 - u;
				double v;
				switch (eff_fit)
				{
					case AUTO:
					case METER:
						v = (dv / eff_meters) * opts.tile + opts.offset.y;
					case STRETCH:
						double norm_v = span_v > 1e-9 ? dv / span_v : 0.5;
						v = ev0 + norm_v * reg_h + opts.offset.y;
					case CONTAIN:
					case COVER:
					case SQUARE:
						v = ev0 + dv * v_density + opts.offset.y;
				}
				m.uvs[slots[i]] = { (float)u, (float)v };
			}

		case RECT:
			if (eff_fit == METER)
			{
				for (sz i = 0; i < n; i++)
				{
					double du = opts.flip_u ? (max_u - lu[i]) : (lu[i] - min_u);
					double dv = opts.flip_v ? (max_v - lv[i]) : (lv[i] - min_v);
					double u = eu0 + (du / eff_meters) * opts.tile + opts.offset.x;
					double v = ev0 + (dv / eff_meters) * opts.tile + opts.offset.y;
					m.uvs[slots[i]] = { (float)u, (float)v };
				}
				return;
			}

			double u0_fit = eu0;
			double v0_fit = ev0;
			double uv_w = reg_w;
			double uv_h = reg_h;
			if (eff_fit == CONTAIN || eff_fit == COVER || eff_fit == SQUARE)
			{
				// Inscribe the unit's metric aspect inside the rect so texels stay square without neighbor bleed.
				double metric_aspect = (span_u <= 1e-9 && span_v <= 1e-9)
					? 1.0
					: (span_u / math::max(span_v, 1e-9));
				double rect_aspect = (reg_w * opts.sheet_aspect) / math::max(reg_h, 1e-9);
				if (metric_aspect > rect_aspect)
				{
					uv_w = reg_w;
					uv_h = reg_h * (rect_aspect / metric_aspect);
					v0_fit = ev0 + (reg_h - uv_h) * align;
				}
				else
				{
					uv_h = reg_h;
					uv_w = reg_w * (metric_aspect / rect_aspect);
					u0_fit = eu0 + (reg_w - uv_w) * align;
				}
			}

			for (sz i = 0; i < n; i++)
			{
				double norm_u = span_u > 1e-9 ? (lu[i] - min_u) / span_u : 0.5;
				double norm_v = span_v > 1e-9 ? (lv[i] - min_v) / span_v : 0.5;
				double u = math::clamp(u0_fit + norm_u * uv_w + opts.offset.x, eu0, eu1);
				double v = math::clamp(v0_fit + norm_v * uv_h + opts.offset.y, ev0, ev1);
				if (opts.flip_u) u = eu0 + eu1 - u;
				if (opts.flip_v) v = ev0 + ev1 - v;
				m.uvs[slots[i]] = { (float)u, (float)v };
			}
	}
}

fn void trim_push_face_basis(
	PolyMesh* m,
	sz fi,
	Vec3d t_u,
	Vec3d t_v,
	List {sz}* slots,
	List {double}* lu,
	List {double}* lv) @local
{
	Face f = m.faces[fi];
	for (sz ci = 0; ci < f.count; ci++)
	{
		sz slot = f.start + ci;
		Vec3d p = m.verts[(sz)m.face_verts[slot]];
		slots.push(slot);
		lu.push(p.dot(t_u));
		lv.push(p.dot(t_v));
	}
}

fn void trim_push_face_box(
	PolyMesh* m,
	sz fi,
	List {sz}* slots,
	List {double}* lu,
	List {double}* lv) @local
{
	Face f = m.faces[fi];
	Vec3d n = m.face_normal(fi);
	double ax = math::abs(n.x);
	double ay = math::abs(n.y);
	double az = math::abs(n.z);
	for (sz ci = 0; ci < f.count; ci++)
	{
		sz slot = f.start + ci;
		Vec3d p = m.verts[(sz)m.face_verts[slot]];
		double u;
		double v;
		if (ax >= ay && ax >= az)
		{
			u = n.x >= 0.0 ? -p.z : p.z;
			v = p.y;
		}
		else if (ay >= az)
		{
			u = p.x;
			v = n.y >= 0.0 ? -p.z : p.z;
		}
		else
		{
			u = n.z >= 0.0 ? p.x : -p.x;
			v = p.y;
		}
		slots.push(slot);
		lu.push(u);
		lv.push(v);
	}
}

fn void trim_project_cyl_faces(
	PolyMesh* m,
	sz[] faces,
	Axis axis,
	bool swap_uv,
	sz[] vert_stamp,
	sz* io_stamp,
	List {double}* angles,
	List {sz}* slots,
	List {double}* lu,
	List {double}* lv) @local
{
	slots.clear();
	lu.clear();
	lv.clear();
	if (faces.len == 0) return;

	Vec3d e_r0;
	Vec3d e_r1;
	Vec3d e_ax;
	trim_cyl_basis(axis, &e_r0, &e_r1, &e_ax);

	Vec3d center = trim_faces_aabb_center(m, faces);
	double max_r = 1e-6;
	double h_min = double::max;
	double h_max = -double::max;
	foreach (fi : faces)
	{
		Face f = m.faces[fi];
		for (sz ci = 0; ci < f.count; ci++)
		{
			Vec3d d = m.verts[(sz)m.face_verts[f.start + ci]] - center;
			double rx = d.dot(e_r0);
			double ry = d.dot(e_r1);
			double h = d.dot(e_ax);
			double r = math::sqrt(rx * rx + ry * ry);
			if (r > max_r) max_r = r;
			if (h < h_min) h_min = h;
			if (h > h_max) h_max = h;
		}
	}
	double h_mid = 0.5 * (h_min + h_max);
	double circ = 2.0 * math::PI * max_r;

	double gap_mid;
	trim_angle_gap_stats(m, faces, center, e_r0, e_r1, vert_stamp, io_stamp, angles, &gap_mid);

	List {double} face_u;
	face_u.tinit(32);
	List {double} face_h;
	face_h.tinit(32);
	List {double} face_rx;
	face_rx.tinit(32);
	List {double} face_ry;
	face_ry.tinit(32);
	List {bool} face_axial;
	face_axial.tinit(32);

	foreach (fi : faces)
	{
		Face f = m.faces[fi];
		face_u.clear();
		face_h.clear();
		face_rx.clear();
		face_ry.clear();
		face_axial.clear();

		double u_min = double::max;
		double u_max = -double::max;
		sz non_axial = 0;

		for (sz ci = 0; ci < f.count; ci++)
		{
			Vec3d d = m.verts[(sz)m.face_verts[f.start + ci]] - center;
			double rx = d.dot(e_r0);
			double ry = d.dot(e_r1);
			double h = d.dot(e_ax);
			bool axial = (rx * rx + ry * ry) <= 1e-20;
			double u = 0.0;
			if (!axial)
			{
				double theta = math::atan2(ry, rx);
				if (theta < 0.0) theta += 2.0 * math::PI;
				// Place the largest empty angular gap at u = 0/1 so open arcs never split at the seam.
				theta -= gap_mid;
				if (theta < 0.0) theta += 2.0 * math::PI;
				u = theta / (2.0 * math::PI);
			}

			face_rx.push(rx);
			face_ry.push(ry);
			face_h.push(h);
			face_axial.push(axial);
			face_u.push(u);

			if (!axial)
			{
				if (u < u_min) u_min = u;
				if (u > u_max) u_max = u;
				non_axial++;
			}
		}

		if (non_axial == 0)
		{
			for (sz ci = 0; ci < f.count; ci++)
			{
				double mu = 0.0;
				double mv = face_h[ci];
				slots.push(f.start + ci);
				lu.push(swap_uv ? mv : mu);
				lv.push(swap_uv ? mu : mv);
			}
			continue;
		}

		if (u_max - u_min > 0.5)
		{
			u_min = double::max;
			u_max = -double::max;
			for (sz ci = 0; ci < f.count; ci++)
			{
				if (face_axial[ci]) continue;
				if (face_u[ci] < 0.5) face_u[ci] += 1.0;
				if (face_u[ci] < u_min) u_min = face_u[ci];
				if (face_u[ci] > u_max) u_max = face_u[ci];
			}
		}

		if (u_max - u_min > 0.5)
		{
			double sign_v = m.face_normal(fi).dot(e_ax) >= 0.0 ? 1.0 : -1.0;
			for (sz ci = 0; ci < f.count; ci++)
			{
				double mu = math::PI * max_r + face_rx[ci];
				double mv = h_mid + sign_v * face_ry[ci];
				slots.push(f.start + ci);
				lu.push(swap_uv ? mv : mu);
				lv.push(swap_uv ? mu : mv);
			}
			continue;
		}

		double u_mean = 0.0;
		for (sz ci = 0; ci < f.count; ci++)
		{
			if (!face_axial[ci]) u_mean += face_u[ci];
		}
		u_mean /= (double)non_axial;

		for (sz ci = 0; ci < f.count; ci++)
		{
			double mu = (face_axial[ci] ? u_mean : face_u[ci]) * circ;
			double mv = face_h[ci];
			slots.push(f.start + ci);
			lu.push(swap_uv ? mv : mu);
			lv.push(swap_uv ? mu : mv);
		}
	}
}

struct ColEdgeNode @local
{
	sz sf;
	sz next;
}

fn void trim_map_columns(
	PolyMesh* m,
	sz[] active_faces,
	double eu0,
	double ev0,
	double eu1,
	double ev1,
	TrimMapOpts opts,
	double align,
	bool swap_uv,
	List {sz}* slots,
	List {double}* lu,
	List {double}* lv) @local
{
	if (active_faces.len == 0) return;

	Vec3d e_r0;
	Vec3d e_r1;
	Vec3d e_ax;
	trim_cyl_basis(opts.axis, &e_r0, &e_r1, &e_ax);
	Vec3d center = trim_faces_aabb_center(m, active_faces);

	List {sz} side_faces;
	side_faces.tinit(active_faces.len);
	List {sz} cap_faces;
	cap_faces.tinit(16);
	foreach (fi : active_faces)
	{
		if (math::abs(m.face_normal(fi).dot(e_ax)) >= TRIM_CYL_CAP_DOT)
		{
			cap_faces.push(fi);
		}
		else
		{
			side_faces.push(fi);
		}
	}

	foreach (fi : cap_faces)
	{
		Vec3d n = m.face_normal(fi);
		Vec3d cu;
		Vec3d cv;
		trim_face_basis(m, fi, n, opts.align_long_edge, swap_uv, &cu, &cv);
		slots.clear();
		lu.clear();
		lv.clear();
		trim_push_face_basis(m, fi, cu, cv, slots, lu, lv);
		trim_map_unit(m, slots.array_view(), lu.array_view(), lv.array_view(), eu0, ev0, eu1, ev1, opts, align);
	}

	sz ns = side_faces.len();
	if (ns == 0) return;

	Vec3d[] r_dir = alloc::new_array(tmem, Vec3d, ns);
	Vec3d[] n_rad = alloc::new_array(tmem, Vec3d, ns);
	HashMap {ulong, sz} edge_head;
	edge_head.tinit(ns * 4 + 16);
	List {ColEdgeNode} edge_nodes;
	edge_nodes.tinit(ns * 4 + 16);

	for (sz si = 0; si < ns; si++)
	{
		sz fi = side_faces[si];
		Face f = m.faces[fi];
		Vec3d centroid = { 0.0, 0.0, 0.0 };
		for (sz ci = 0; ci < f.count; ci++) centroid += m.verts[(sz)m.face_verts[f.start + ci]];
		centroid /= (double)f.count;

		Vec3d fn_val = m.face_normal(fi);
		Vec3d nr_vec = fn_val - e_ax * fn_val.dot(e_ax);
		n_rad[si] = nr_vec.dot(nr_vec) > 1e-18 ? kmath::vec3d_safe_norm(nr_vec) : (Vec3d){ 0.0, 0.0, 0.0 };

		Vec3d dc = centroid - center;
		Vec3d rv = dc - e_ax * dc.dot(e_ax);
		if (rv.dot(rv) <= 1e-18) rv = nr_vec;
		r_dir[si] = rv.dot(rv) > 1e-18 ? kmath::vec3d_safe_norm(rv) : (Vec3d){ 0.0, 0.0, 0.0 };

		for (sz ci = 0; ci < f.count; ci++)
		{
			uint va = m.face_verts[f.start + ci];
			uint vb = m.face_verts[f.start + (ci + 1) % f.count];
			if (va == vb) continue;
			Vec3d ev = m.verts[(sz)vb] - m.verts[(sz)va];
			double elen = ev.length();
			if (elen <= 1e-12 || math::abs(ev.dot(e_ax)) / elen >= 0.5) continue;

			ulong key = undirected_edge_key(va, vb);
			sz prev = -1;
			if (try h = edge_head[key]) prev = h;
			edge_head[key] = edge_nodes.len();
			edge_nodes.push({ .sf = si, .next = prev });
		}
	}

	bool[] visited = alloc::new_array(tmem, bool, ns);
	List {sz} queue;
	queue.tinit(16);
	List {double} h_vals;
	h_vals.tinit(64);
	List {double} theta_vals;
	theta_vals.tinit(64);

	for (sz seed = 0; seed < ns; seed++)
	{
		if (visited[seed]) continue;
		visited[seed] = true;
		queue.clear();
		queue.push(seed);

		for (sz qh = 0; qh < queue.len(); qh++)
		{
			sz sa = queue[qh];
			Face fa = m.faces[side_faces[sa]];
			for (sz ci = 0; ci < fa.count; ci++)
			{
				uint va = m.face_verts[fa.start + ci];
				uint vb = m.face_verts[fa.start + (ci + 1) % fa.count];
				if (va == vb) continue;
				Vec3d ev = m.verts[(sz)vb] - m.verts[(sz)va];
				double elen = ev.length();
				if (elen <= 1e-12 || math::abs(ev.dot(e_ax)) / elen >= 0.5) continue;

				ulong key = undirected_edge_key(va, vb);
				sz head = -1;
				if (try h = edge_head[key]) head = h;
				for (sz ni = head; ni >= 0; ni = edge_nodes[ni].next)
				{
					sz sb = edge_nodes[ni].sf;
					if (visited[sb]) continue;
					if (r_dir[sa].dot(r_dir[sb]) <= 0.5) continue;
					// Keep outer and inner walls of hollow rims separate when normals oppose radially.
					if (n_rad[sa].dot(n_rad[sa]) > 0.25 && n_rad[sb].dot(n_rad[sb]) > 0.25
						&& n_rad[sa].dot(n_rad[sb]) <= 0.5)
					{
						continue;
					}
					visited[sb] = true;
					queue.push(sb);
				}
			}
		}

		Vec3d r_sum = { 0.0, 0.0, 0.0 };
		Vec3d nr_sum = { 0.0, 0.0, 0.0 };
		foreach (si : queue)
		{
			r_sum += r_dir[si];
			nr_sum += n_rad[si];
		}
		Vec3d r_ref = r_sum.dot(r_sum) > 1e-12
			? kmath::vec3d_safe_norm(r_sum)
			: (nr_sum.dot(nr_sum) > 1e-12 ? kmath::vec3d_safe_norm(nr_sum) : e_r0);
		Vec3d t_ref = kmath::vec3d_safe_norm(e_ax.cross(r_ref));

		slots.clear();
		h_vals.clear();
		theta_vals.clear();
		double min_theta = double::max;
		double max_theta = -double::max;
		double r_acc = 0.0;
		sz r_cnt = 0;

		foreach (si : queue)
		{
			Face f = m.faces[side_faces[si]];
			for (sz ci = 0; ci < f.count; ci++)
			{
				sz slot = f.start + ci;
				Vec3d d = m.verts[(sz)m.face_verts[slot]] - center;
				double h = d.dot(e_ax);
				double rx = d.dot(r_ref);
				double rt = d.dot(t_ref);
				double r_perp = math::sqrt(rx * rx + rt * rt);
				double dtheta = r_perp > 1e-12 ? math::atan2(rt, rx) : 0.0;
				if (r_perp > 1e-12)
				{
					r_acc += r_perp;
					r_cnt++;
				}
				if (dtheta < min_theta) min_theta = dtheta;
				if (dtheta > max_theta) max_theta = dtheta;
				slots.push(slot);
				h_vals.push(h);
				theta_vals.push(dtheta);
			}
		}

		double theta_span = max_theta - min_theta;
		double mean_r = r_cnt > 0 ? r_acc / (double)r_cnt : 0.0;
		double col_width = (theta_span > 1e-9 && mean_r > 1e-9) ? (mean_r * theta_span) : 1.0;

		lu.clear();
		lv.clear();
		for (sz i = 0; i < slots.len(); i++)
		{
			double w_coord = theta_span > 1e-9
				? ((theta_vals[i] - min_theta) / theta_span) * col_width
				: 0.0;
			double h_coord = h_vals[i];
			lu.push(swap_uv ? w_coord : h_coord);
			lv.push(swap_uv ? h_coord : w_coord);
		}
		trim_map_unit(m, slots.array_view(), lu.array_view(), lv.array_view(), eu0, ev0, eu1, ev1, opts, align);
	}
}

fn bool trim_try_planar_pca(
	PolyMesh* m,
	sz[] island,
	bool align_long_edge,
	bool swap_uv,
	sz[] vert_stamp,
	sz* io_stamp,
	Vec3d* out_u,
	Vec3d* out_v) @local
{
	Vec3d mean_n = { 0.0, 0.0, 0.0 };
	foreach (fi : island)
	{
		double area = m.face_area(fi);
		if (area <= 1e-12) continue;
		mean_n += m.face_normal(fi) * area;
	}
	if (mean_n.dot(mean_n) <= 1e-12) return false;
	mean_n = kmath::vec3d_safe_norm(mean_n);

	foreach (fi : island)
	{
		if (m.face_area(fi) <= 1e-12) continue;
		if (m.face_normal(fi).dot(mean_n) <= TRIM_PLANAR_COS_15) return false;
	}

	Vec3d b0;
	Vec3d b1;
	trim_horiz_basis(mean_n, &b0, &b1);
	Vec3d t_u = b0;
	Vec3d t_v = b1;

	if (align_long_edge)
	{
		sz vert_count = m.verts.len();
		Vec3d pos_sum = { 0.0, 0.0, 0.0 };
		sz unique_verts = 0;
		*io_stamp += 1;
		sz stamp_pos = *io_stamp;
		foreach (fi : island)
		{
			Face f = m.faces[fi];
			for (sz ci = 0; ci < f.count; ci++)
			{
				uint vi = m.face_verts[f.start + ci];
				if ((sz)vi >= vert_count || vert_stamp[vi] == stamp_pos) continue;
				vert_stamp[vi] = stamp_pos;
				pos_sum += m.verts[(sz)vi];
				unique_verts++;
			}
		}

		if (unique_verts >= 2)
		{
			Vec3d center = pos_sum / (double)unique_verts;
			double cxx = 0.0;
			double cxy = 0.0;
			double cyy = 0.0;
			*io_stamp += 1;
			sz stamp_cov = *io_stamp;
			foreach (fi : island)
			{
				Face f = m.faces[fi];
				for (sz ci = 0; ci < f.count; ci++)
				{
					uint vi = m.face_verts[f.start + ci];
					if ((sz)vi >= vert_count || vert_stamp[vi] == stamp_cov) continue;
					vert_stamp[vi] = stamp_cov;
					Vec3d d = m.verts[(sz)vi] - center;
					double x = d.dot(b0);
					double y = d.dot(b1);
					cxx += x * x;
					cxy += x * y;
					cyy += y * y;
				}
			}

			double trace = cxx + cyy;
			double diff = cxx - cyy;
			// Keep horizontal basis for isotropic shapes (squares/circles) to avoid diagonal noise.
			if (trace > 1e-18 && (diff * diff + 4.0 * cxy * cxy) >= 1e-12 * trace * trace)
			{
				double theta = 0.5 * math::atan2(2.0 * cxy, diff);
				t_u = kmath::vec3d_safe_norm(b0 * math::cos(theta) + b1 * math::sin(theta));
				t_v = kmath::vec3d_safe_norm(mean_n.cross(t_u));
			}
		}
	}

	trim_canonicalize_frame(mean_n, swap_uv, &t_u, &t_v);
	*out_u = t_u;
	*out_v = t_v;
	return true;
}

fn bool trim_detect_cyl_axis(
	PolyMesh* m,
	sz[] island,
	sz[] vert_stamp,
	sz* io_stamp,
	List {double}* angles,
	Axis* out_axis) @local
{
	double total_area = 0.0;
	foreach (fi : island) total_area += m.face_area(fi);
	if (total_area <= 1e-12) return false;

	Vec3d center = trim_faces_aabb_center(m, island);
	Axis[3] axes = { X, Y, Z };
	bool found = false;
	double best_ratio = 0.0;
	double best_span = 0.0;

	foreach (ax : axes)
	{
		Vec3d e_r0;
		Vec3d e_r1;
		Vec3d e_ax;
		trim_cyl_basis(ax, &e_r0, &e_r1, &e_ax);

		double cyl_area = 0.0;
		Vec2d[TRIM_CYL_MIN_NORMAL_DIRS] seen_norms;
		sz unique_norms = 0;
		foreach (fi : island)
		{
			double area = m.face_area(fi);
			if (area <= 1e-12) continue;
			Vec3d n = m.face_normal(fi);
			if (math::abs(n.dot(e_ax)) < TRIM_CYL_NORMAL_DOT)
			{
				cyl_area += area;
				if (unique_norms < TRIM_CYL_MIN_NORMAL_DIRS)
				{
					double nr0 = n.dot(e_r0);
					double nr1 = n.dot(e_r1);
					double nlen = math::sqrt(nr0 * nr0 + nr1 * nr1);
					if (nlen > 1e-6)
					{
						Vec2d nd = { nr0 / nlen, nr1 / nlen };
						bool dup = false;
						for (sz ni = 0; ni < unique_norms; ni++)
						{
							if (nd.x * seen_norms[ni].x + nd.y * seen_norms[ni].y > 0.996)
							{
								dup = true;
								break;
							}
						}
						if (!dup) seen_norms[unique_norms++] = nd;
					}
				}
			}
		}
		if (unique_norms < TRIM_CYL_MIN_NORMAL_DIRS) continue;
		double ratio = cyl_area / total_area;
		if (ratio < TRIM_CYL_AREA_RATIO) continue;

		double span;
		double gap_mid;
		trim_angle_gap_stats(m, island, center, e_r0, e_r1, vert_stamp, io_stamp, angles, &gap_mid, &span);
		if (span <= math::HALF_PI) continue;

		if (!found || ratio > best_ratio + 1e-6 || (math::abs(ratio - best_ratio) <= 1e-6 && span > best_span))
		{
			found = true;
			best_ratio = ratio;
			best_span = span;
			*out_axis = ax;
		}
	}
	return found;
}

<*
 Project and fit active faces of `m` onto a trim-sheet region defined by `opts.region`.

 Effective bounds come from `compute_effective_trim_bounds(opts.region, ...)` (call
 `TrimSheet.effective_region` first to resolve inherited sheet padding and meters).
 When `opts.region.kind` is `STRIP_U` or `STRIP_V`, the cross-axis is locked strictly
 inside the padded region bounds and cross-axis `offset` is ignored to prevent bleed.
 On `RECT`, `CONTAIN` and `COVER` both inscribe the unit's metric aspect inside the
 padded rectangle (positioned by `align`) and clamp after `offset` so neighboring trim
 regions never bleed; `STRETCH` clamps similarly; `METER` scales directly in meters
 from the region origin without clamping.

 @param [&inout] m : "Target mesh whose `uvs` buffer will be updated"
 @param opts : "Trim projection, fitting, orientation, and region options"
 @param [in] sel : "Optional face selector; `null` or `ALL` maps every face"

 @return? INVALID_TRIM_ARGS, UV_MISSING
*>
fn void? op_uv_trim(PolyMesh* m, TrimMapOpts opts, FaceSelector* sel = null) => @pool()
{
	TrimRegion r = opts.region;
	if (!math::is_finite(r.u0) || !math::is_finite(r.v0)
		|| !math::is_finite(r.u1) || !math::is_finite(r.v1)
		|| !math::is_finite(r.pad_u) || !math::is_finite(r.pad_v)
		|| !math::is_finite(r.meters)
		|| !math::is_finite(opts.tile) || opts.tile <= 0.0
		|| !math::is_finite(opts.rot_deg)
		|| !math::is_finite(opts.offset.x) || !math::is_finite(opts.offset.y)
		|| !math::is_finite(opts.align)
		|| !math::is_finite(opts.sheet_aspect) || opts.sheet_aspect <= 0.0)
	{
		return INVALID_TRIM_ARGS~;
	}
	if (r.u0 < 0.0 || r.u1 > 1.0 || r.u0 >= r.u1) return INVALID_TRIM_ARGS~;
	if (r.v0 < 0.0 || r.v1 > 1.0 || r.v0 >= r.v1) return INVALID_TRIM_ARGS~;

	sz face_count = m.faces.len();
	sz vert_count = m.verts.len();
	sz total_corners = m.face_verts.len();
	if (face_count == 0 || vert_count == 0 || total_corners == 0) return;

	sz active_count = 0;
	bool[] active = uv_resolve_active_faces(m, sel, tmem, &active_count);
	if (active_count == 0) return;

	bool has_sel = sel != null && sel.kind != ALL;
	if (opts.proj == EXISTING)
	{
		if (!m.has_uvs()) return UV_MISSING~;
	}
	else if (!m.has_uvs())
	{
		if (has_sel)
		{
			m.fill_box_uvs_range(0, 1.0);
		}
		else
		{
			m.uvs.clear();
			m.uvs.reserve(total_corners);
			for (sz i = 0; i < total_corners; i++) m.uvs.push({ 0.0f, 0.0f });
		}
	}

	double eu0;
	double ev0;
	double eu1;
	double ev1;
	compute_effective_trim_bounds(r, &eu0, &ev0, &eu1, &ev1);

	double align = math::clamp(opts.align, 0.0, 1.0);
	bool swap_uv = r.kind == STRIP_V;

	List {sz} slots;
	slots.tinit(64);
	List {double} lu;
	lu.tinit(64);
	List {double} lv;
	lv.tinit(64);
	List {double} angles;
	angles.tinit(64);
	sz[] vert_stamp = alloc::new_array(tmem, sz, vert_count);
	sz stamp_id = 0;

	switch (opts.proj)
	{
		case FACE:
			for (sz fi = 0; fi < face_count; fi++)
			{
				if (!active[fi]) continue;
				Vec3d n = m.face_normal(fi);
				Vec3d t_u;
				Vec3d t_v;
				trim_face_basis(m, fi, n, opts.align_long_edge, swap_uv, &t_u, &t_v);
				slots.clear();
				lu.clear();
				lv.clear();
				trim_push_face_basis(m, fi, t_u, t_v, &slots, &lu, &lv);
				trim_map_unit(m, slots.array_view(), lu.array_view(), lv.array_view(), eu0, ev0, eu1, ev1, opts, align);
			}

		case BOX:
			for (sz fi = 0; fi < face_count; fi++)
			{
				if (!active[fi]) continue;
				slots.clear();
				lu.clear();
				lv.clear();
				trim_push_face_box(m, fi, &slots, &lu, &lv);
				trim_map_unit(m, slots.array_view(), lu.array_view(), lv.array_view(), eu0, ev0, eu1, ev1, opts, align);
			}

		case PLANAR:
			Vec3d e_u;
			Vec3d e_v;
			switch (opts.axis)
			{
				case X:
					e_u = { 0.0, 0.0, -1.0 };
					e_v = { 0.0, 1.0, 0.0 };
				case Y:
					e_u = { 1.0, 0.0, 0.0 };
					e_v = { 0.0, 0.0, -1.0 };
				case Z:
					e_u = { 1.0, 0.0, 0.0 };
					e_v = { 0.0, 1.0, 0.0 };
			}
			for (sz fi = 0; fi < face_count; fi++)
			{
				if (!active[fi]) continue;
				trim_push_face_basis(m, fi, e_u, e_v, &slots, &lu, &lv);
			}
			trim_map_unit(m, slots.array_view(), lu.array_view(), lv.array_view(), eu0, ev0, eu1, ev1, opts, align);

		case CYLINDRICAL:
			List {sz} active_faces;
			active_faces.tinit(active_count);
			for (sz fi = 0; fi < face_count; fi++)
			{
				if (active[fi]) active_faces.push(fi);
			}
			trim_project_cyl_faces(
				m, active_faces.array_view(), opts.axis, swap_uv,
				vert_stamp, &stamp_id, &angles, &slots, &lu, &lv);
			trim_map_unit(m, slots.array_view(), lu.array_view(), lv.array_view(), eu0, ev0, eu1, ev1, opts, align);

		case COLUMN:
			List {sz} active_faces;
			active_faces.tinit(active_count);
			for (sz fi = 0; fi < face_count; fi++)
			{
				if (active[fi]) active_faces.push(fi);
			}
			trim_map_columns(
				m, active_faces.array_view(), eu0, ev0, eu1, ev1,
				opts, align, swap_uv, &slots, &lu, &lv);

		case EXISTING:
			List {sz} island_faces;
			island_faces.tinit(active_count);
			List {sz} island_offsets;
			island_offsets.tinit(active_count + 1);
			uv_collect_islands(m, active, &island_faces, &island_offsets);
			sz n_islands = island_offsets.len() - 1;
			for (sz ii = 0; ii < n_islands; ii++)
			{
				sz s = island_offsets[ii];
				sz len = island_offsets[ii + 1] - s;
				sz[] island = island_faces.array_view()[s : len];
				slots.clear();
				lu.clear();
				lv.clear();
				foreach (fi : island)
				{
					Face f = m.faces[fi];
					for (sz ci = 0; ci < f.count; ci++)
					{
						sz slot = f.start + ci;
						Vec2f uv = m.uvs[slot];
						slots.push(slot);
						lu.push((double)uv.x);
						lv.push((double)uv.y);
					}
				}
				trim_map_unit(m, slots.array_view(), lu.array_view(), lv.array_view(), eu0, ev0, eu1, ev1, opts, align);
			}

		case AUTO:
			List {sz} island_faces;
			island_faces.tinit(active_count);
			List {sz} island_offsets;
			island_offsets.tinit(active_count + 1);
			uv_collect_islands(m, active, &island_faces, &island_offsets);
			List {sz} barrel_faces;
			barrel_faces.tinit(active_count);
			List {sz} cap_faces;
			cap_faces.tinit(16);

			sz n_islands = island_offsets.len() - 1;
			for (sz ii = 0; ii < n_islands; ii++)
			{
				sz s = island_offsets[ii];
				sz len = island_offsets[ii + 1] - s;
				sz[] island = island_faces.array_view()[s : len];

				Vec3d t_u;
				Vec3d t_v;
				if (trim_try_planar_pca(m, island, opts.align_long_edge, swap_uv, vert_stamp, &stamp_id, &t_u, &t_v))
				{
					slots.clear();
					lu.clear();
					lv.clear();
					foreach (fi : island)
					{
						trim_push_face_basis(m, fi, t_u, t_v, &slots, &lu, &lv);
					}
					trim_map_unit(m, slots.array_view(), lu.array_view(), lv.array_view(), eu0, ev0, eu1, ev1, opts, align);
					continue;
				}

				Axis cyl_axis;
				if (trim_detect_cyl_axis(m, island, vert_stamp, &stamp_id, &angles, &cyl_axis))
				{
					Vec3d e_r0;
					Vec3d e_r1;
					Vec3d e_ax;
					trim_cyl_basis(cyl_axis, &e_r0, &e_r1, &e_ax);
					barrel_faces.clear();
					cap_faces.clear();
					foreach (fi : island)
					{
						if (math::abs(m.face_normal(fi).dot(e_ax)) >= TRIM_CYL_CAP_DOT)
						{
							cap_faces.push(fi);
						}
						else
						{
							barrel_faces.push(fi);
						}
					}

					if (barrel_faces.len() > 0)
					{
						trim_project_cyl_faces(
							m, barrel_faces.array_view(), cyl_axis, swap_uv,
							vert_stamp, &stamp_id, &angles, &slots, &lu, &lv);
						trim_map_unit(m, slots.array_view(), lu.array_view(), lv.array_view(), eu0, ev0, eu1, ev1, opts, align);
					}

					foreach (fi : cap_faces)
					{
						Vec3d n = m.face_normal(fi);
						Vec3d cu;
						Vec3d cv;
						trim_face_basis(m, fi, n, opts.align_long_edge, swap_uv, &cu, &cv);
						slots.clear();
						lu.clear();
						lv.clear();
						trim_push_face_basis(m, fi, cu, cv, &slots, &lu, &lv);
						trim_map_unit(m, slots.array_view(), lu.array_view(), lv.array_view(), eu0, ev0, eu1, ev1, opts, align);
					}
					continue;
				}

				// Fallback: per-face tangent frame projection.
				foreach (fi : island)
				{
					Vec3d n = m.face_normal(fi);
					Vec3d fu;
					Vec3d fv;
					trim_face_basis(m, fi, n, opts.align_long_edge, swap_uv, &fu, &fv);
					slots.clear();
					lu.clear();
					lv.clear();
					trim_push_face_basis(m, fi, fu, fv, &slots, &lu, &lv);
					trim_map_unit(m, slots.array_view(), lu.array_view(), lv.array_view(), eu0, ev0, eu1, ev1, opts, align);
				}
			}
	}

	m.uvs_auto = false;
}
