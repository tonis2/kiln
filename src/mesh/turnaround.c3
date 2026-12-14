<*
 Deterministic 2D orthographic turnaround analyzer and mesh silhouette fitter.

 Extracts foreground masks from RGBA8 front/side turnaround images (supporting both
 transparent-alpha cutouts and solid studio backdrops), isolates central body profiles
 by stripping outstretched T-pose/A-pose arms, detects standing anatomical landmarks,
 recommends calibrated `humanoid_base(...)` parameters, formats `.kiln` code snippets,
 and fits `PolyMesh` silhouettes via `op_silhouette` in `TARGET` mode.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::io::file;
import std::math;
import std::math::vector;
import std::sort;
import kiln::kmath;
import kiln::tex;

<* Returned when turnaround image dimensions, buffer length, file decode, or height arguments are invalid. *>
excuse INVALID_TURNAROUND_IMAGE;

<* Returned when foreground mask extraction yields zero foreground pixels. *>
excuse TURNAROUND_EMPTY_MASK;

<* Returned when a named joint landmark is absent from `TurnaroundAnalysis.joints`. *>
excuse TURNAROUND_JOINT_NOT_FOUND;

<* Number of longitudinal stations sampled along full-body and torso turnaround profiles. *>
const sz TURNAROUND_PROFILE_SAMPLES = 65;

<* Number of proximal-to-distal stations sampled along single-leg and single-arm diameter profiles. *>
const sz TURNAROUND_LIMB_SAMPLES = 33;

<* Number of anatomical body joint landmarks populated in `TurnaroundAnalysis.joints`. *>
const sz JOINT_LANDMARK_COUNT = 10;

<* Measured anatomical joint or cross-section landmark in meters and normalized standing height. *>
struct JointLandmark
{
	String name;        // canonical landmark name (`shoulder`, `chest`, `waist`, `hip`, `mid_thigh`, `knee`, `calf`, `ankle`, `elbow`, `wrist`)
	double height_frac; // normalized height fraction `[0, 1]` from sole to crown
	double height_m;    // elevation above sole in meters
	double width_m;     // front-view width or horizontal span in meters
	double depth_m;     // side-view depth in meters (`0.0` when `has_side == false`)
}

<* Value-copyable POD turnaround measurements, landmarks, and calibrated `humanoid_base` suggestions. *>
struct TurnaroundAnalysis
{
	double height_m;                                     // target standing height in meters
	double px_per_meter;                                 // front-image vertical scale (`fg_height_px / height_m`)
	double crotch_t;                                     // normalized `[0, 1]` height where two legs merge into pelvis
	double waist_t;                                      // normalized `[0, 1]` height of narrowest torso waist
	double armpit_t;                                     // normalized `[0, 1]` height where arms diverge from ribcage
	double shoulder_t;                                   // normalized `[0, 1]` height of clavicle/acromion top
	double neck_t;                                       // normalized `[0, 1]` height of narrowest neck constriction
	double head_scale;                                   // `humanoid_base` head scale matching `(1 - neck_t) * height_m`
	double head_w_ratio;                                 // `head_w` aspect multiplier relative to standard `~0.72` W/H ratio
	double head_d_ratio;                                 // `head_d` aspect multiplier (`1.0` when `has_side == false`)
	double shoulder_w_m;                                 // deltoid-to-deltoid torso shoulder width in meters
	double waist_w_m;                                    // waist width in meters
	double hip_w_m;                                      // maximum hip/pelvis width in meters
	double torso_len_ratio;                              // torso height fraction relative to standard `0.33`
	double leg_len_ratio;                                // leg height fraction relative to standard `0.48`
	double arm_len_ratio;                                // single-arm reach relative to standard `0.38 * height_m`
	double limb_thick_ratio;                             // average single-leg/arm girth relative to standard adult
	double hand_scale_ratio;                             // hand size multiplier estimated from wrist-to-tip span
	double foot_scale_ratio;                             // foot size multiplier from side foot length or front ankle
	bool has_side;                                       // true when a valid orthographic side image was analyzed
	double[TURNAROUND_PROFILE_SAMPLES] full_body_w;      // central body width in meters from sole (`0`) to crown (`1`)
	double[TURNAROUND_PROFILE_SAMPLES] torso_w;          // torso width in meters from `crotch_t` to `shoulder_t`
	double[TURNAROUND_PROFILE_SAMPLES] torso_d;          // torso depth in meters from `crotch_t` to `shoulder_t`
	double[TURNAROUND_PROFILE_SAMPLES] torso_cz;         // side-view centerline Z shift in meters relative to plumb line
	double[TURNAROUND_LIMB_SAMPLES] leg_diam_m;          // single-leg X width in meters from hip (`0`) to ankle (`1`)
	double[TURNAROUND_LIMB_SAMPLES] leg_cx_m;            // single-leg horizontal distance from centerline (`>= 0`, m) from crotch (`0`) to ankle (`1`)
	double[TURNAROUND_LIMB_SAMPLES] leg_depth_m;         // single-leg side-view depth in meters from crotch (`0`) to ankle (`1`)
	double[TURNAROUND_LIMB_SAMPLES] arm_diam_m;          // single-arm vertical diameter in meters from shoulder (`0`) to wrist (`1`)
	double[TURNAROUND_LIMB_SAMPLES] arm_cy_m;            // outstretched arm vertical height in meters from sole (`0 .. height_m`), shoulder (`0`) to wrist (`1`)
	JointLandmark[JOINT_LANDMARK_COUNT] joints;          // anatomical joint metrics (`shoulder`, `chest`, `waist`, `hip`, `mid_thigh`, `knee`, `calf`, `ankle`, `elbow`, `wrist`)
}

<*
 Look up a measured body joint landmark by canonical name (`"shoulder"`, `"chest"`, `"waist"`,
 `"hip"`, `"mid_thigh"`, `"knee"`, `"calf"`, `"ankle"`, `"elbow"`, or `"wrist"`).

 @param [&in] self : "Turnaround analysis to query"
 @param name : "Canonical joint landmark name"

 @return "Matching `JointLandmark`"
 @return? TURNAROUND_JOINT_NOT_FOUND
*>
fn JointLandmark? TurnaroundAnalysis.find_joint(&self, String name)
{
	foreach (j : self.joints)
	{
		if (j.name == name) return j;
	}
	return TURNAROUND_JOINT_NOT_FOUND~;
}

struct ScanRun @local
{
	int x0;
	int x1;
}

struct ScanRow @local
{
	sz start;
	sz count;
}

struct RowTable @local
{
	ScanRow[] rows;
	List {ScanRun} runs;
	uint y_top;
	uint y_bot;
}

struct SideProfileData @local
{
	double[TURNAROUND_PROFILE_SAMPLES] body_d;
	double[TURNAROUND_PROFILE_SAMPLES] body_cz;
	double head_d_m;
	double foot_len_m;
}

fn int cmp_double_asc(double a, double b) @local
{
	if (a < b) return -1;
	if (a > b) return 1;
	return 0;
}

fn double median_of_slice(double[] vals) @local
{
	if (vals.len == 0) return 0.0;
	double[] copy = alloc::new_array(tmem, double, vals.len);
	copy[..] = vals[..];
	sort::quicksort(copy, &cmp_double_asc);
	sz mid = copy.len / 2;
	if (copy.len % 2 == 1) return copy[mid];
	return 0.5 * (copy[mid - 1] + copy[mid]);
}

fn char median_from_hist(uint[256]* hist, sz count) @local
{
	sz target = (count + 1) / 2;
	sz acc = 0;
	for (sz i = 0; i < 256; i++)
	{
		acc += (sz)(*hist)[i];
		if (acc >= target) return (char)i;
	}
	return 255;
}

// Fill enclosed interior background holes (e.g. dark pupils/brows/shadows matching a dark backdrop)
// by flood-filling only background pixels connected to the image perimeter.
fn sz fill_interior_mask_holes(bool[] mask, uint w, uint h) @local
{
	sz px_count = (sz)w * (sz)h;
	if (px_count == 0) return 0;

	bool[] ext_bg = alloc::new_array(mem, bool, px_count);
	defer alloc::free(mem, ext_bg);
	uint[] queue = alloc::new_array(mem, uint, px_count);
	defer alloc::free(mem, queue);

	sz q_head = 0;
	sz q_tail = 0;

	for (uint x = 0; x < w; x++)
	{
		sz top_idx = (sz)x;
		if (!mask[top_idx] && !ext_bg[top_idx])
		{
			ext_bg[top_idx] = true;
			queue[q_tail++] = (uint)top_idx;
		}
		if (h > 1)
		{
			sz bot_idx = (sz)(h - 1) * (sz)w + (sz)x;
			if (!mask[bot_idx] && !ext_bg[bot_idx])
			{
				ext_bg[bot_idx] = true;
				queue[q_tail++] = (uint)bot_idx;
			}
		}
	}
	for (uint y = 1; y + 1 < h; y++)
	{
		sz l_idx = (sz)y * (sz)w;
		if (!mask[l_idx] && !ext_bg[l_idx])
		{
			ext_bg[l_idx] = true;
			queue[q_tail++] = (uint)l_idx;
		}
		if (w > 1)
		{
			sz r_idx = l_idx + (sz)(w - 1);
			if (!mask[r_idx] && !ext_bg[r_idx])
			{
				ext_bg[r_idx] = true;
				queue[q_tail++] = (uint)r_idx;
			}
		}
	}

	while (q_head < q_tail)
	{
		uint idx = queue[q_head++];
		uint x = idx % w;
		uint y = idx / w;
		if (x > 0)
		{
			uint n = idx - 1;
			if (!mask[n] && !ext_bg[n]) { ext_bg[n] = true; queue[q_tail++] = n; }
		}
		if (x + 1 < w)
		{
			uint n = idx + 1;
			if (!mask[n] && !ext_bg[n]) { ext_bg[n] = true; queue[q_tail++] = n; }
		}
		if (y > 0)
		{
			uint n = idx - w;
			if (!mask[n] && !ext_bg[n]) { ext_bg[n] = true; queue[q_tail++] = n; }
		}
		if (y + 1 < h)
		{
			uint n = idx + w;
			if (!mask[n] && !ext_bg[n]) { ext_bg[n] = true; queue[q_tail++] = n; }
		}
	}

	sz fg_count = 0;
	for (sz i = 0; i < px_count; i++)
	{
		bool fg = !ext_bg[i];
		mask[i] = fg;
		if (fg) fg_count++;
	}
	return fg_count;
}

fn sz extract_foreground_mask_into(
	char[] rgba,
	uint w,
	uint h,
	bool[] out_mask,
	bool[] raw_buf) @local
{
	uint[256] hist_a;
	uint[256] hist_r;
	uint[256] hist_g;
	uint[256] hist_b;
	sz border_count = 0;

	for (uint y = 0; y < h; y++)
	{
		bool row_border = (y < 2 || y + 2 >= h);
		for (uint x = 0; x < w; x++)
		{
			if (!row_border && x >= 2 && x + 2 < w) continue;
			sz o = ((sz)y * (sz)w + (sz)x) * 4;
			hist_r[rgba[o + 0]]++;
			hist_g[rgba[o + 1]]++;
			hist_b[rgba[o + 2]]++;
			hist_a[rgba[o + 3]]++;
			border_count++;
		}
	}

	char med_a = median_from_hist(&hist_a, border_count);
	sz px_count = (sz)w * (sz)h;

	if (med_a < 200)
	{
		for (sz i = 0; i < px_count; i++)
		{
			raw_buf[i] = rgba[i * 4 + 3] >= 128;
		}
	}
	else
	{
		int bg_r = (int)median_from_hist(&hist_r, border_count);
		int bg_g = (int)median_from_hist(&hist_g, border_count);
		int bg_b = (int)median_from_hist(&hist_b, border_count);
		for (sz i = 0; i < px_count; i++)
		{
			sz o = i * 4;
			if (rgba[o + 3] < 128)
			{
				raw_buf[i] = false;
				continue;
			}
			int dr = (int)rgba[o + 0] - bg_r;
			int dg = (int)rgba[o + 1] - bg_g;
			int db = (int)rgba[o + 2] - bg_b;
			int ad_r = dr < 0 ? -dr : dr;
			int ad_g = dg < 0 ? -dg : dg;
			int ad_b = db < 0 ? -db : db;
			int max_diff = math::max(ad_r, math::max(ad_g, ad_b));
			int dist2 = dr * dr + dg * dg + db * db;
			raw_buf[i] = (max_diff > 22) || (dist2 > 28 * 28);
		}
	}

	// 3x3 majority despeckle prevents 1px compression noise from shifting bounds.
	sz fg_count = 0;
	if (w < 3 || h < 3)
	{
		for (sz i = 0; i < px_count; i++)
		{
			out_mask[i] = raw_buf[i];
			if (raw_buf[i]) fg_count++;
		}
		return fg_count;
	}

	for (uint y = 0; y < h; y++)
	{
		int y0 = y > 0 ? (int)y - 1 : 0;
		int y1 = y + 1 < h ? (int)y + 1 : (int)h - 1;
		for (uint x = 0; x < w; x++)
		{
			int x0 = x > 0 ? (int)x - 1 : 0;
			int x1 = x + 1 < w ? (int)x + 1 : (int)w - 1;
			int hits = 0;
			for (int ny = y0; ny <= y1; ny++)
			{
				sz row_off = (sz)ny * (sz)w;
				for (int nx = x0; nx <= x1; nx++)
				{
					if (raw_buf[row_off + (sz)nx]) hits++;
				}
			}
			bool fg = hits >= 5;
			out_mask[(sz)y * (sz)w + (sz)x] = fg;
			if (fg) fg_count++;
		}
	}

	if (med_a >= 200 && fg_count > 0)
	{
		fg_count = fill_interior_mask_holes(out_mask, w, h);
	}

	return fg_count;
}

<*
 Extract a despeckled foreground silhouette mask from an RGBA8 buffer.

 Uses alpha (`>= 128`) when border median alpha is below `200`, and otherwise measures
 the 2px border median backdrop RGB (`max(|dc|) > 22` or Euclidean distance `> 28`),
 followed by a 3x3 majority despeckle pass.

 @param [in] rgba : "Pixel buffer (`w * h * 4` bytes)"
 @param w : "Image width in pixels"
 @param h : "Image height in pixels"
 @param [&inout] allocator : "Owner allocator for the returned mask slice"

 @return "Boolean mask (`w * h` entries, true = foreground)"
 @return? INVALID_TURNAROUND_IMAGE, TURNAROUND_EMPTY_MASK
*>
fn bool[]? extract_foreground_mask(
	char[] rgba,
	uint w,
	uint h,
	Allocator allocator = tmem)
{
	if (w == 0 || h == 0) return INVALID_TURNAROUND_IMAGE~;
	ulong req_bytes = (ulong)w * (ulong)h * 4ul;
	if (req_bytes > (ulong)sz::max || (sz)req_bytes > rgba.len) return INVALID_TURNAROUND_IMAGE~;

	sz px_count = (sz)w * (sz)h;
	bool[] out_mask = alloc::new_array(allocator, bool, px_count);
	defer catch alloc::free(allocator, out_mask);

	bool[] raw_buf = alloc::new_array(mem, bool, px_count);
	defer alloc::free(mem, raw_buf);

	sz fg_count = extract_foreground_mask_into(rgba, w, h, out_mask, raw_buf);
	if (fg_count == 0) return TURNAROUND_EMPTY_MASK~;

	return out_mask;
}

fn RowTable? build_row_table(bool[] mask, uint w, uint h) @local
{
	uint y_top = h;
	uint y_bot = 0;
	for (uint y = 0; y < h; y++)
	{
		sz row_off = (sz)y * (sz)w;
		bool has_fg = false;
		for (uint x = 0; x < w; x++)
		{
			if (mask[row_off + (sz)x])
			{
				has_fg = true;
				break;
			}
		}
		if (has_fg)
		{
			if (y < y_top) y_top = y;
			if (y > y_bot) y_bot = y;
		}
	}

	if (y_top >= h || y_bot <= y_top) return TURNAROUND_EMPTY_MASK~;

	uint span_y = y_bot - y_top + 1;
	// Bridge tiny sub-antialiased pinholes while preserving leg and arm-to-torso gaps.
	int hole_limit = math::max(2, math::min((int)(w / 256), math::max(2, (int)(span_y / 200))));

	ScanRow[] rows = alloc::new_array(tmem, ScanRow, (sz)span_y);
	List {ScanRun} runs;
	runs.tinit((sz)span_y * 2 + 16);

	for (uint y = y_top; y <= y_bot; y++)
	{
		sz row_off = (sz)y * (sz)w;
		sz start = runs.len();
		uint x = 0;
		while (x < w)
		{
			while (x < w && !mask[row_off + (sz)x]) x++;
			if (x >= w) break;
			int rx0 = (int)x;
			while (x < w && mask[row_off + (sz)x]) x++;
			int rx1 = (int)x - 1;

			if (runs.len() > start)
			{
				ScanRun* prev = runs.get_ref(runs.len() - 1);
				int gap = rx0 - prev.x1 - 1;
				if (gap < hole_limit)
				{
					prev.x1 = rx1;
					continue;
				}
			}
			runs.push({ .x0 = rx0, .x1 = rx1 });
		}
		rows[(sz)(y - y_top)] = { .start = start, .count = runs.len() - start };
	}

	return {
		.rows = rows,
		.runs = runs,
		.y_top = y_top,
		.y_bot = y_bot,
	};
}

fn uint t_to_row(RowTable* rt, double t) @local @inline
{
	double tc = math::clamp(t, 0.0, 1.0);
	int y = (int)rt.y_bot - (int)math::round(tc * (double)(rt.y_bot - rt.y_top));
	return (uint)math::clamp(y, (int)rt.y_top, (int)rt.y_bot);
}

fn double row_to_t(RowTable* rt, uint y) @local @inline
{
	if (rt.y_bot <= rt.y_top) return 0.5;
	return math::clamp((double)(rt.y_bot - y) / (double)(rt.y_bot - rt.y_top), 0.0, 1.0);
}

fn ScanRun[] row_runs(RowTable* rt, uint y) @local @inline
{
	if (y < rt.y_top || y > rt.y_bot) return {};
	ScanRow sr = rt.rows[(sz)(y - rt.y_top)];
	if (sr.count == 0) return {};
	return rt.runs.array_view()[sr.start : sr.count];
}

fn bool find_central_run(RowTable* rt, uint y, double x_center, ScanRun* out_run) @local
{
	ScanRun[] runs = row_runs(rt, y);
	if (runs.len == 0) return false;

	bool found = false;
	double best_dist = double::max;
	foreach (r : runs)
	{
		if ((double)r.x0 - 1.5 <= x_center && (double)r.x1 + 1.5 >= x_center)
		{
			double mid = 0.5 * (double)(r.x0 + r.x1);
			double d = math::abs(mid - x_center);
			if (!found || d < best_dist)
			{
				best_dist = d;
				*out_run = r;
				found = true;
			}
		}
	}
	return found;
}

fn bool find_nearest_run(RowTable* rt, uint y, double x_center, double max_offset, ScanRun* out_run) @local
{
	if (find_central_run(rt, y, x_center, out_run)) return true;

	ScanRun[] runs = row_runs(rt, y);
	bool found = false;
	double best_dist = max_offset;
	foreach (r : runs)
	{
		double mid = 0.5 * (double)(r.x0 + r.x1);
		double d = math::abs(mid - x_center);
		if (d <= best_dist)
		{
			best_dist = d;
			*out_run = r;
			found = true;
		}
	}
	return found;
}

fn double estimate_front_x_center(RowTable* rt, bool[] mask, uint w) @local
{
	sz total_fg = 0;
	uint[] col_counts = alloc::new_array(tmem, uint, (sz)w);
	for (uint y = rt.y_top; y <= rt.y_bot; y++)
	{
		sz row_off = (sz)y * (sz)w;
		for (uint x = 0; x < w; x++)
		{
			if (mask[row_off + (sz)x])
			{
				col_counts[x]++;
				total_fg++;
			}
		}
	}

	sz half = (total_fg + 1) / 2;
	sz acc = 0;
	double x_med = 0.5 * (double)(w - 1);
	for (uint x = 0; x < w; x++)
	{
		acc += (sz)col_counts[x];
		if (acc >= half)
		{
			x_med = (double)x;
			break;
		}
	}

	// Refine against torso & head central runs so asymmetric hand props don't skew symmetry center.
	List {double} mids;
	mids.tinit(128);
	for (uint y = rt.y_top; y <= rt.y_bot; y++)
	{
		double t = row_to_t(rt, y);
		if (!((t >= 0.48 && t <= 0.68) || (t >= 0.84 && t <= 0.96))) continue;
		ScanRun r;
		if (find_central_run(rt, y, x_med, &r))
		{
			mids.push(0.5 * (double)(r.x0 + r.x1));
		}
	}
	return mids.len() > 0 ? median_of_slice(mids.array_view()) : x_med;
}

// Find the innermost pair of leg runs straddling `x_center` within `max_leg_offset`.
fn bool find_leg_pair(
	RowTable* rt,
	uint y,
	double x_center,
	double max_leg_offset,
	int min_leg_px,
	ScanRun* out_left,
	ScanRun* out_right) @local
{
	ScanRun[] runs = row_runs(rt, y);
	if (runs.len < 2) return false;

	bool has_l = false;
	bool has_r = false;
	ScanRun best_l;
	ScanRun best_r;
	double dist_l = double::max;
	double dist_r = double::max;

	foreach (r : runs)
	{
		int rw = r.x1 - r.x0 + 1;
		if (rw < min_leg_px) continue;
		double mid = 0.5 * (double)(r.x0 + r.x1);
		if (math::abs(mid - x_center) > max_leg_offset) continue;

		if (mid < x_center && (double)r.x1 < x_center + 0.5)
		{
			double d = x_center - mid;
			if (!has_l || d < dist_l)
			{
				dist_l = d;
				best_l = r;
				has_l = true;
			}
		}
		else if (mid >= x_center && (double)r.x0 > x_center - 0.5)
		{
			double d = mid - x_center;
			if (!has_r || d < dist_r)
			{
				dist_r = d;
				best_r = r;
				has_r = true;
			}
		}
	}

	if (!has_l || !has_r) return false;
	if (best_r.x0 - best_l.x1 - 1 < 1) return false;
	*out_left = best_l;
	*out_right = best_r;
	return true;
}

fn double detect_crotch_t(RowTable* rt, double x_center) @local
{
	double fg_h = (double)(rt.y_bot - rt.y_top + 1);
	double max_leg_off = 0.25 * fg_h;
	int min_leg_px = math::max(2, (int)(fg_h / 200.0));
	int confirm_rows = math::max(2, (int)(fg_h / 160.0));

	uint y_hi = t_to_row(rt, 0.62);
	uint y_lo = t_to_row(rt, 0.12);
	if (y_hi >= y_lo) return 0.44;

	bool saw_pelvis = false;
	int split_streak = 0;
	uint first_split_y = y_hi;

	// Scan downward from torso into thighs so touching knees/ankles never trigger early.
	for (uint y = y_hi; y <= y_lo; y++)
	{
		ScanRun rl;
		ScanRun rr;
		if (find_leg_pair(rt, y, x_center, max_leg_off, min_leg_px, &rl, &rr))
		{
			if (!saw_pelvis) continue;
			if (split_streak == 0) first_split_y = y;
			split_streak++;
			if (split_streak >= confirm_rows)
			{
				uint crotch_y = first_split_y > y_hi ? first_split_y - 1 : first_split_y;
				return math::clamp(row_to_t(rt, crotch_y), 0.15, 0.62);
			}
		}
		else
		{
			split_streak = 0;
			ScanRun rc;
			if (find_central_run(rt, y, x_center, &rc) && (rc.x1 - rc.x0 + 1) >= min_leg_px * 2)
			{
				saw_pelvis = true;
			}
		}
	}

	return 0.44;
}

fn double detect_neck_t(RowTable* rt, double x_center, double* out_head_w_px) @local
{
	double fg_h = (double)(rt.y_bot - rt.y_top + 1);
	uint y_top_head = t_to_row(rt, 0.98);
	uint y_bot_search = t_to_row(rt, 0.64);
	sz n = (sz)(y_bot_search - y_top_head + 1);
	if (n < 4)
	{
		*out_head_w_px = 0.14 * fg_h;
		return 0.85;
	}

	// Refine local head center so slight body sway doesn't miss the neck run.
	List {double} head_mids;
	head_mids.tinit(64);
	for (uint y = t_to_row(rt, 0.96); y <= t_to_row(rt, 0.84); y++)
	{
		ScanRun r;
		if (find_nearest_run(rt, y, x_center, 0.18 * fg_h, &r))
		{
			head_mids.push(0.5 * (double)(r.x0 + r.x1));
		}
	}
	double x_head = head_mids.len() > 0 ? median_of_slice(head_mids.array_view()) : x_center;

	double[] raw_w = alloc::new_array(tmem, double, n);
	bool[] valid = alloc::new_array(tmem, bool, n);
	for (sz i = 0; i < n; i++)
	{
		uint y = y_top_head + (uint)i;
		ScanRun r;
		if (find_nearest_run(rt, y, x_head, 0.12 * fg_h, &r))
		{
			raw_w[i] = (double)(r.x1 - r.x0 + 1);
			valid[i] = true;
		}
	}

	double[] smooth_w = alloc::new_array(tmem, double, n);
	for (sz i = 0; i < n; i++)
	{
		if (!valid[i]) continue;
		double sum = 0.0;
		int cnt = 0;
		sz a = i > 0 ? i - 1 : 0;
		sz b = i + 1 < n ? i + 1 : n - 1;
		for (sz k = a; k <= b; k++)
		{
			if (valid[k])
			{
				sum += raw_w[k];
				cnt++;
			}
		}
		smooth_w[i] = cnt > 0 ? sum / (double)cnt : raw_w[i];
	}

	// Locate top-down cranium/face bulge peak, stopping once width narrows toward chin/neck.
	sz peak_idx = 0;
	double peak_w = -1.0;
	for (sz i = 0; i < n; i++)
	{
		double t = row_to_t(rt, y_top_head + (uint)i);
		if (t > 0.975 || !valid[i]) continue;
		if (t < 0.72) break;
		if (smooth_w[i] > peak_w)
		{
			peak_w = smooth_w[i];
			peak_idx = i;
		}
		else if (peak_w > 0.0 && smooth_w[i] < peak_w * 0.80 && t < 0.94)
		{
			break;
		}
	}
	if (peak_w <= 0.0)
	{
		peak_w = 0.14 * fg_h;
		peak_idx = 0;
	}

	double min_w = double::max;
	sz min_idx = peak_idx;
	for (sz i = peak_idx; i < n; i++)
	{
		uint y = y_top_head + (uint)i;
		double t = row_to_t(rt, y);
		if (t < 0.65) break;
		if (!valid[i]) continue;
		double w_cur = smooth_w[i];
		if (w_cur < min_w)
		{
			min_w = w_cur;
			min_idx = i;
		}
		// Stop once width clearly expands back into trapezius/shoulders below the neck pinch.
		if (w_cur > min_w * 1.45 && row_to_t(rt, y_top_head + (uint)min_idx) > t + 0.015)
		{
			break;
		}
	}

	double neck_t = math::clamp(row_to_t(rt, y_top_head + (uint)min_idx), 0.65, 0.93);

	double max_head_w = 0.0;
	double head_low_t = neck_t + 0.25 * (1.0 - neck_t);
	for (sz i = 0; i < n; i++)
	{
		double t = row_to_t(rt, y_top_head + (uint)i);
		if (t < head_low_t || t > 0.96 || !valid[i]) continue;
		if (raw_w[i] > max_head_w) max_head_w = raw_w[i];
	}
	*out_head_w_px = max_head_w > 0.0 ? max_head_w : peak_w;
	return neck_t;
}

// Find continuous vertical foreground run [vy0, vy1] containing (or overlapping) the arm band at column x.
fn bool vertical_run_through_band(
	bool[] mask,
	uint w,
	uint h,
	uint x,
	uint band_y_top,
	uint band_y_bot,
	uint* out_vy0,
	uint* out_vy1) @local
{
	uint seed_y = h;
	uint mid_y = (band_y_top + band_y_bot) / 2;
	int best_d = int::max;
	for (uint y = band_y_top; y <= band_y_bot; y++)
	{
		if (mask[(sz)y * (sz)w + (sz)x])
		{
			int d = (int)y - (int)mid_y;
			if (d < 0) d = -d;
			if (d < best_d)
			{
				best_d = d;
				seed_y = y;
			}
		}
	}
	if (seed_y >= h) return false;

	uint vy0 = seed_y;
	while (vy0 > 0 && mask[(sz)(vy0 - 1) * (sz)w + (sz)x]) vy0--;
	uint vy1 = seed_y;
	while (vy1 + 1 < h && mask[(sz)(vy1 + 1) * (sz)w + (sz)x]) vy1++;

	*out_vy0 = vy0;
	*out_vy1 = vy1;
	return true;
}

// Measure outstretched arm diameter and vertical centerline profiles along X from shoulder root to tip.
fn bool measure_arm_profile(
	RowTable* rt,
	bool[] mask,
	uint w,
	uint h,
	double x_center,
	double shoulder_w_px,
	uint armpit_y,
	uint shoulder_y,
	uint crotch_y,
	double px_per_meter,
	double* out_arm_span_m,
	double* out_hand_scale_ratio,
	double* out_horiz_half_m,
	double* out_arm_end_u,
	double[TURNAROUND_LIMB_SAMPLES]* out_arm_diam_m,
	double[TURNAROUND_LIMB_SAMPLES]* out_arm_cy_m) @local
{
	double fg_h = (double)(rt.y_bot - rt.y_top + 1);
	double height_m = fg_h / px_per_meter;
	double y_span_px = math::max((double)(rt.y_bot - rt.y_top), 1.0);
	int x_sh_r = (int)math::ceil(x_center + 0.5 * shoulder_w_px);
	int x_sh_l = (int)math::floor(x_center - 0.5 * shoulder_w_px);
	x_sh_r = math::clamp(x_sh_r, 0, (int)w - 1);
	x_sh_l = math::clamp(x_sh_l, 0, (int)w - 1);

	int min_arm_x = (int)w;
	int max_arm_x = -1;
	for (uint y = shoulder_y; y <= crotch_y; y++)
	{
		foreach (r : row_runs(rt, y))
		{
			if (r.x0 < min_arm_x) min_arm_x = r.x0;
			if (r.x1 > max_arm_x) max_arm_x = r.x1;
		}
	}

	double total_span_px = max_arm_x >= min_arm_x ? (double)(max_arm_x - min_arm_x + 1) : shoulder_w_px;
	double reach_r = (double)(max_arm_x - x_sh_r);
	double reach_l = (double)(x_sh_l - min_arm_x);
	double max_dx = math::max(reach_r, reach_l);

	if (max_dx < 4.0)
	{
		// Arms tucked / missing outstretched silhouette: fall back to clean adult baseline.
		*out_arm_span_m = 0.38 * height_m;
		*out_hand_scale_ratio = 1.0;
		*out_horiz_half_m = 0.0;
		*out_arm_end_u = 0.0;
		double sh_cy_m = 0.5 * (row_to_t(rt, shoulder_y) + row_to_t(rt, armpit_y)) * height_m;
		for (sz k = 0; k < TURNAROUND_LIMB_SAMPLES; k++)
		{
			double u = (double)k / (double)(TURNAROUND_LIMB_SAMPLES - 1);
			(*out_arm_diam_m)[k] = (0.072 - 0.040 * u) * height_m;
			(*out_arm_cy_m)[k] = sh_cy_m;
		}
		return false;
	}

	const sz ARM_COLS = 65;
	double[ARM_COLS] raw_thick;
	double[ARM_COLS] raw_cy_px;
	bool[ARM_COLS] has_cy;
	double[ARM_COLS] y_track_r;
	double[ARM_COLS] y_track_l;
	bool[ARM_COLS] has_r;
	bool[ARM_COLS] has_l;
	bool[ARM_COLS] multi_run_distal;

	double y_cur_r = 0.5 * (double)(shoulder_y + armpit_y);
	double y_cur_l = y_cur_r;
	double search_r = math::max(8.0, 0.14 * fg_h);

	for (sz s = 0; s < ARM_COLS; s++)
	{
		double u = (double)s / (double)(ARM_COLS - 1);
		double sum_th = 0.0;
		int cnt = 0;

		for (int side = 0; side < 2; side++)
		{
			double reach = side == 0 ? reach_r : reach_l;
			if (reach < 4.0) continue;
			int x = side == 0
				? x_sh_r + 1 + (int)math::round(u * math::max(1.0, reach - 1.0))
				: x_sh_l - 1 - (int)math::round(u * math::max(1.0, reach - 1.0));
			if (x < 0 || x >= (int)w) continue;

			double y_cur = side == 0 ? y_cur_r : y_cur_l;
			uint sy0 = (uint)math::clamp((int)math::floor(y_cur - search_r), (int)rt.y_top, (int)rt.y_bot);
			uint sy1 = (uint)math::clamp((int)math::ceil(y_cur + search_r), (int)rt.y_top, (int)rt.y_bot);

			// Scan vertical runs in [sy0..sy1] near y_cur.
			int run_count = 0;
			double best_cy = y_cur;
			double best_dist = double::max;
			double best_th = 0.0;

			uint yy = sy0;
			while (yy <= sy1)
			{
				while (yy <= sy1 && !mask[(sz)yy * (sz)w + (sz)x]) yy++;
				if (yy > sy1) break;
				uint ry0 = yy;
				while (ry0 > rt.y_top && mask[(sz)(ry0 - 1) * (sz)w + (sz)x]) ry0--;
				while (yy + 1 < h && mask[(sz)(yy + 1) * (sz)w + (sz)x]) yy++;
				uint ry1 = yy;
				yy++;

				// Skip columns that run down into torso/legs (> 0.25 * fg_h).
				double th = (double)(ry1 - ry0 + 1);
				if (th > 0.26 * fg_h) continue;

				run_count++;
				double cy = 0.5 * (double)(ry0 + ry1);
				double d = math::abs(cy - y_cur);
				if (d < best_dist)
				{
					best_dist = d;
					best_cy = cy;
					best_th = th;
				}
			}

			if (run_count > 0)
			{
				if (run_count >= 2 && u > 0.70) multi_run_distal[s] = true;
				if (side == 0)
				{
					y_cur_r = best_cy;
					y_track_r[s] = best_cy;
					has_r[s] = true;
				}
				else
				{
					y_cur_l = best_cy;
					y_track_l[s] = best_cy;
					has_l[s] = true;
				}
				sum_th += best_th;
				cnt++;
			}
		}
		raw_thick[s] = cnt > 0 ? sum_th / (double)cnt : 0.0;
		if (has_r[s] && has_l[s])
		{
			raw_cy_px[s] = 0.5 * (y_track_r[s] + y_track_l[s]);
			has_cy[s] = true;
		}
		else if (has_r[s])
		{
			raw_cy_px[s] = y_track_r[s];
			has_cy[s] = true;
		}
		else if (has_l[s])
		{
			raw_cy_px[s] = y_track_l[s];
			has_cy[s] = true;
		}
	}

	// Fill any isolated missing sample via linear neighbor interpolation.
	for (sz s = 0; s < ARM_COLS; s++)
	{
		if (raw_thick[s] <= 0.0)
		{
			sz prev = s;
			while (prev > 0 && raw_thick[prev] <= 0.0) prev--;
			sz next = s;
			while (next + 1 < ARM_COLS && raw_thick[next] <= 0.0) next++;
			if (raw_thick[prev] > 0.0 && raw_thick[next] > 0.0)
			{
				double f = next > prev ? (double)(s - prev) / (double)(next - prev) : 0.0;
				raw_thick[s] = raw_thick[prev] + (raw_thick[next] - raw_thick[prev]) * f;
			}
			else
			{
				raw_thick[s] = raw_thick[prev] > 0.0 ? raw_thick[prev] : raw_thick[next];
			}
		}

		if (!has_cy[s])
		{
			sz prev = s;
			while (prev > 0 && !has_cy[prev]) prev--;
			sz next = s;
			while (next + 1 < ARM_COLS && !has_cy[next]) next++;
			if (has_cy[prev] && has_cy[next])
			{
				double f = next > prev ? (double)(s - prev) / (double)(next - prev) : 0.0;
				raw_cy_px[s] = raw_cy_px[prev] + (raw_cy_px[next] - raw_cy_px[prev]) * f;
			}
			else if (has_cy[prev] || has_cy[next])
			{
				raw_cy_px[s] = has_cy[prev] ? raw_cy_px[prev] : raw_cy_px[next];
			}
			else
			{
				raw_cy_px[s] = 0.5 * (double)(shoulder_y + armpit_y);
			}
		}
	}

	// Convert vertical scanline thickness to perpendicular arm thickness along slope dy/dx.
	double[ARM_COLS] perp_thick;
	double dy_tip_sum = 0.0;
	int dy_tip_cnt = 0;
	for (sz s = 0; s < ARM_COLS; s++)
	{
		sz a = s > 3 ? s - 3 : 0;
		sz b = s + 3 < ARM_COLS ? s + 3 : ARM_COLS - 1;
		double slope_sum = 0.0;
		int slope_cnt = 0;
		if (has_r[a] && has_r[b] && b > a)
		{
			double dx = (double)(b - a) / (double)(ARM_COLS - 1) * math::max(1.0, reach_r);
			slope_sum += math::abs(y_track_r[b] - y_track_r[a]) / dx;
			slope_cnt++;
		}
		if (has_l[a] && has_l[b] && b > a)
		{
			double dx = (double)(b - a) / (double)(ARM_COLS - 1) * math::max(1.0, reach_l);
			slope_sum += math::abs(y_track_l[b] - y_track_l[a]) / dx;
			slope_cnt++;
		}
		double slope = slope_cnt > 0 ? slope_sum / (double)slope_cnt : 0.0;
		perp_thick[s] = raw_thick[s] / math::sqrt(1.0 + slope * slope);
	}

	if (has_r[ARM_COLS - 1] && has_r[0])
	{
		dy_tip_sum += math::abs(y_track_r[ARM_COLS - 1] - y_track_r[0]);
		dy_tip_cnt++;
	}
	if (has_l[ARM_COLS - 1] && has_l[0])
	{
		dy_tip_sum += math::abs(y_track_l[ARM_COLS - 1] - y_track_l[0]);
		dy_tip_cnt++;
	}
	double avg_dy = dy_tip_cnt > 0 ? dy_tip_sum / (double)dy_tip_cnt : 0.0;
	double horiz_half = math::max(0.0, 0.5 * (total_span_px - shoulder_w_px));
	double reach_px = avg_dy > 0.12 * horiz_half ? math::sqrt(horiz_half * horiz_half + avg_dy * avg_dy) : horiz_half;
	double reach_m = reach_px / px_per_meter;
	*out_arm_span_m = reach_m;

	// Detect wrist pinch vs hand/palm flare in distal 60..86% of reach.
	sz w_lo = (sz)math::round(0.60 * (double)(ARM_COLS - 1));
	sz w_hi = (sz)math::round(0.86 * (double)(ARM_COLS - 1));
	sz wrist_idx = w_lo;
	double wrist_th = double::max;
	for (sz s = w_lo; s <= w_hi; s++)
	{
		if (perp_thick[s] > 0.0 && perp_thick[s] < wrist_th)
		{
			wrist_th = perp_thick[s];
			wrist_idx = s;
		}
	}

	bool has_hand_flare = false;
	for (sz s = wrist_idx + 1; s < ARM_COLS - 2; s++)
	{
		if (multi_run_distal[s] || perp_thick[s] > wrist_th * 1.12)
		{
			has_hand_flare = true;
			break;
		}
	}

	double arm_end_u = has_hand_flare ? (double)wrist_idx / (double)(ARM_COLS - 1) : 0.96;
	*out_horiz_half_m = horiz_half / px_per_meter;
	*out_arm_end_u = arm_end_u;
	if (has_hand_flare)
	{
		double hand_len_m = (1.0 - arm_end_u) * reach_m;
		double std_hand_m = 0.1044 * height_m;
		*out_hand_scale_ratio = math::clamp(hand_len_m / math::max(std_hand_m, 1e-4), 0.4, 2.0);
	}
	else
	{
		*out_hand_scale_ratio = math::clamp(reach_m / math::max(0.38 * height_m, 1e-4), 0.5, 1.8);
	}

	for (sz k = 0; k < TURNAROUND_LIMB_SAMPLES; k++)
	{
		double u = arm_end_u * ((double)k / (double)(TURNAROUND_LIMB_SAMPLES - 1));
		double fidx = u * (double)(ARM_COLS - 1);
		sz i0 = (sz)math::floor(fidx);
		if (i0 >= ARM_COLS - 1) i0 = ARM_COLS - 2;
		double a = fidx - (double)i0;
		double th_px = perp_thick[i0] + (perp_thick[i0 + 1] - perp_thick[i0]) * a;
		double cy_px = raw_cy_px[i0] + (raw_cy_px[i0 + 1] - raw_cy_px[i0]) * a;
		double t_y = math::clamp(((double)rt.y_bot - cy_px) / y_span_px, 0.0, 1.0);
		(*out_arm_diam_m)[k] = math::max(th_px / px_per_meter, 1e-3);
		(*out_arm_cy_m)[k] = t_y * height_m;
	}
	return true;
}

fn double sample_profile_slice(double[] prof, double t) @local @inline
{
	if (prof.len == 0) return 0.0;
	if (prof.len == 1) return prof[0];
	double tc = math::clamp(t, 0.0, 1.0);
	double fidx = tc * (double)(prof.len - 1);
	sz k0 = (sz)math::floor(fidx);
	if (k0 >= prof.len - 1) k0 = prof.len - 2;
	double a = fidx - (double)k0;
	return prof[k0] + (prof[k0 + 1] - prof[k0]) * a;
}

fn double sample_profile_65(double[TURNAROUND_PROFILE_SAMPLES]* prof, double t) @local @inline
{
	return sample_profile_slice((*prof)[..], t);
}

fn SideProfileData? analyze_side_image(
	char[] side_rgba,
	uint side_w,
	uint side_h,
	double height_m,
	double crotch_t,
	double neck_t) @local
{
	bool[] side_mask = extract_foreground_mask(side_rgba, side_w, side_h, tmem)!;
	RowTable srt = build_row_table(side_mask, side_w, side_h)!;

	double side_fg_h = (double)(srt.y_bot - srt.y_top + 1);
	double side_ppm = side_fg_h / height_m;

	sz row_n = (sz)(srt.y_bot - srt.y_top + 1);
	int[] span_x0 = alloc::new_array(tmem, int, row_n);
	int[] span_x1 = alloc::new_array(tmem, int, row_n);
	int bridge_dist = math::max(4, (int)(0.05 * side_fg_h));

	for (sz i = 0; i < row_n; i++)
	{
		uint y = srt.y_top + (uint)i;
		ScanRun[] runs = row_runs(&srt, y);
		if (runs.len == 0)
		{
			span_x0[i] = 0;
			span_x1[i] = -1;
			continue;
		}
		sz best_idx = 0;
		int best_w = -1;
		foreach (ri, r : runs)
		{
			int rw = r.x1 - r.x0 + 1;
			if (rw > best_w)
			{
				best_w = rw;
				best_idx = ri;
			}
		}
		int x0 = runs[best_idx].x0;
		int x1 = runs[best_idx].x1;
		for (sz ri = best_idx; ri > 0; ri--)
		{
			if (x0 - runs[ri - 1].x1 <= bridge_dist)
			{
				x0 = runs[ri - 1].x0;
			}
			else
			{
				break;
			}
		}
		for (sz ri = best_idx + 1; ri < runs.len; ri++)
		{
			if (runs[ri].x0 - x1 <= bridge_dist)
			{
				x1 = runs[ri].x1;
			}
			else
			{
				break;
			}
		}
		span_x0[i] = x0;
		span_x1[i] = x1;
	}

	// Determine facing direction from ankle vs foot protrusion (toes stick out forward).
	List {double} ankle_mids;
	ankle_mids.tinit(32);
	int foot_min_x = (int)side_w;
	int foot_max_x = -1;
	for (sz i = 0; i < row_n; i++)
	{
		double t = row_to_t(&srt, srt.y_top + (uint)i);
		if (span_x1[i] < span_x0[i]) continue;
		if (t >= 0.06 && t <= 0.12) ankle_mids.push(0.5 * (double)(span_x0[i] + span_x1[i]));
		if (t >= 0.0 && t <= 0.045)
		{
			if (span_x0[i] < foot_min_x) foot_min_x = span_x0[i];
			if (span_x1[i] > foot_max_x) foot_max_x = span_x1[i];
		}
	}

	double ankle_cx = ankle_mids.len() > 0 ? median_of_slice(ankle_mids.array_view()) : 0.5 * (double)(side_w - 1);
	double facing_sign = 1.0;
	if (foot_max_x >= foot_min_x)
	{
		double toes_right = (double)foot_max_x - ankle_cx;
		double toes_left = ankle_cx - (double)foot_min_x;
		if (math::abs(toes_right - toes_left) > 2.0)
		{
			facing_sign = toes_right > toes_left ? 1.0 : -1.0;
		}
	}

	List {double} pelvis_mids;
	pelvis_mids.tinit(32);
	for (sz i = 0; i < row_n; i++)
	{
		double t = row_to_t(&srt, srt.y_top + (uint)i);
		if (span_x1[i] < span_x0[i]) continue;
		if (t >= crotch_t && t <= math::min(1.0, crotch_t + 0.04))
		{
			pelvis_mids.push(0.5 * (double)(span_x0[i] + span_x1[i]));
		}
	}
	double pelvis_cx = pelvis_mids.len() > 0 ? median_of_slice(pelvis_mids.array_view()) : ankle_cx;
	double ref_x = 0.5 * (ankle_cx + pelvis_cx);

	SideProfileData out;
	double head_low_t = neck_t + 0.25 * (1.0 - neck_t);
	double max_head_d_px = 0.0;
	double max_foot_d_px = 0.0;

	for (sz i = 0; i < row_n; i++)
	{
		if (span_x1[i] < span_x0[i]) continue;
		double t = row_to_t(&srt, srt.y_top + (uint)i);
		double d_px = (double)(span_x1[i] - span_x0[i] + 1);
		if (t >= head_low_t && t <= 0.96 && d_px > max_head_d_px) max_head_d_px = d_px;
		if (t >= 0.0 && t <= 0.045 && d_px > max_foot_d_px) max_foot_d_px = d_px;
	}

	for (sz k = 0; k < TURNAROUND_PROFILE_SAMPLES; k++)
	{
		double t = (double)k / (double)(TURNAROUND_PROFILE_SAMPLES - 1);
		uint y = t_to_row(&srt, t);
		sz idx = (sz)(y - srt.y_top);
		int x0 = span_x0[idx];
		int x1 = span_x1[idx];
		if (x1 < x0)
		{
			out.body_d[k] = k > 0 ? out.body_d[k - 1] : 0.05;
			out.body_cz[k] = k > 0 ? out.body_cz[k - 1] : 0.0;
		}
		else
		{
			out.body_d[k] = (double)(x1 - x0 + 1) / side_ppm;
			out.body_cz[k] = facing_sign * (0.5 * (double)(x0 + x1) - ref_x) / side_ppm;
		}
	}

	out.head_d_m = max_head_d_px / side_ppm;
	out.foot_len_m = max_foot_d_px / side_ppm;
	return out;
}

struct TorsoMetrics @local
{
	double hip_t;
	double waist_t;
	double armpit_t;
	double shoulder_t;
	double waist_w_m;
	double hip_w_m;
	double shoulder_w_m;
	double shoulder_w_px;
	double hip_px;
	double w_below_armpit_px;
	uint armpit_y;
	uint shoulder_y;
}

fn TorsoMetrics analyze_torso_metrics(
	RowTable* rt,
	bool[] mask,
	uint w,
	uint h,
	double x_center,
	double crotch_t,
	double neck_t,
	double px_per_meter) @local
{
	double fg_h = (double)(rt.y_bot - rt.y_top + 1);
	double lower_lo_t = crotch_t + 0.04 * (neck_t - crotch_t);
	double lower_hi_t = crotch_t + 0.52 * (neck_t - crotch_t);

	List {double} lower_ws;
	lower_ws.tinit(128);
	for (uint y = t_to_row(rt, lower_hi_t); y <= t_to_row(rt, lower_lo_t); y++)
	{
		ScanRun rc;
		if (find_central_run(rt, y, x_center, &rc)) lower_ws.push((double)(rc.x1 - rc.x0 + 1));
	}
	double median_lower_px = lower_ws.len() > 0 ? median_of_slice(lower_ws.array_view()) : 0.14 * fg_h;
	double arm_jump_px = 1.45 * median_lower_px;

	uint y_torso_top = t_to_row(rt, neck_t - 0.01);
	uint y_torso_mid = t_to_row(rt, crotch_t + 0.25 * (neck_t - crotch_t));
	bool found_arm_band = false;
	uint armpit_y = y_torso_top;
	uint shoulder_y = y_torso_top;

	for (uint y = y_torso_mid; y >= y_torso_top; y--)
	{
		ScanRun rc;
		double rw = find_central_run(rt, y, x_center, &rc) ? (double)(rc.x1 - rc.x0 + 1) : 0.0;
		if (rw > arm_jump_px)
		{
			if (!found_arm_band)
			{
				found_arm_band = true;
				armpit_y = y;
			}
			shoulder_y = y;
		}
		if (y == 0) break;
	}

	double armpit_t = found_arm_band && shoulder_y < armpit_y
		? row_to_t(rt, armpit_y) : crotch_t + 0.72 * (neck_t - crotch_t);
	double shoulder_t = found_arm_band && shoulder_y < armpit_y
		? row_to_t(rt, shoulder_y) : crotch_t + 0.88 * (neck_t - crotch_t);
	armpit_t = math::clamp(armpit_t, crotch_t + 0.10, neck_t - 0.03);
	shoulder_t = math::clamp(shoulder_t, armpit_t + 0.02, neck_t - 0.01);
	armpit_y = t_to_row(rt, armpit_t);
	shoulder_y = t_to_row(rt, shoulder_t);

	uint y_waist_lo = t_to_row(rt, crotch_t + 0.08 * (armpit_t - crotch_t));
	uint y_waist_hi = t_to_row(rt, armpit_t - 0.04 * (armpit_t - crotch_t));
	if (y_waist_hi > y_waist_lo) y_waist_hi = y_waist_lo;
	uint waist_y = (y_waist_lo + y_waist_hi) / 2;
	double waist_px = double::max;
	for (uint y = y_waist_hi; y <= y_waist_lo; y++)
	{
		ScanRun rc;
		if (find_central_run(rt, y, x_center, &rc))
		{
			double rw = (double)(rc.x1 - rc.x0 + 1);
			if (rw < waist_px)
			{
				waist_px = rw;
				waist_y = y;
			}
		}
	}
	if (waist_px >= double::max * 0.5) waist_px = median_lower_px;
	double waist_t = math::clamp(row_to_t(rt, waist_y), crotch_t + 0.03, armpit_t - 0.02);

	uint y_crotch = t_to_row(rt, crotch_t);
	double hip_px = 0.0;
	uint hip_y = t_to_row(rt, crotch_t + 0.30 * (waist_t - crotch_t));
	for (uint y = y_crotch; y >= waist_y; y--)
	{
		ScanRun rc;
		if (find_central_run(rt, y, x_center, &rc))
		{
			double rw = (double)(rc.x1 - rc.x0 + 1);
			if (rw > hip_px + 0.5)
			{
				hip_px = rw;
				hip_y = y;
			}
		}
		if (y == 0) break;
	}
	if (hip_px <= 0.0) hip_px = median_lower_px;
	double hip_t = math::clamp(row_to_t(rt, hip_y), crotch_t + 0.01, waist_t - 0.01);

	double w_below_armpit_px = median_lower_px;
	List {double} upper_ws;
	upper_ws.tinit(32);
	for (uint y = t_to_row(rt, armpit_t - 0.005); y <= t_to_row(rt, math::max(waist_t, armpit_t - 0.035)); y++)
	{
		ScanRun rc;
		if (find_central_run(rt, y, x_center, &rc)) upper_ws.push((double)(rc.x1 - rc.x0 + 1));
	}
	if (upper_ws.len() > 0) w_below_armpit_px = median_of_slice(upper_ws.array_view());

	// Estimate outer arm vertical thickness across full arm reach [shoulder_y .. y_crotch] to separate torso from arm.
	int full_min_x = (int)w;
	int full_max_x = -1;
	for (uint y = shoulder_y; y <= y_crotch; y++)
	{
		foreach (r : row_runs(rt, y))
		{
			if (r.x0 < full_min_x) full_min_x = r.x0;
			if (r.x1 > full_max_x) full_max_x = r.x1;
		}
	}
	double full_span_px = full_max_x >= full_min_x ? (double)(full_max_x - full_min_x + 1) : w_below_armpit_px * 2.0;

	double arm_ref_thick_px = 0.05 * fg_h;
	List {double} arm_ths;
	arm_ths.tinit(64);
	int x_c = (int)math::round(x_center);
	int x_probe_lo = (int)math::round(math::max(0.55 * w_below_armpit_px, 0.22 * full_span_px));
	int x_probe_hi = (int)math::round(0.45 * full_span_px);
	for (int dx = x_probe_lo; dx <= x_probe_hi; dx += 2)
	{
		for (int sign = -1; sign <= 1; sign += 2)
		{
			int x = x_c + sign * dx;
			if (x < 0 || x >= (int)w) continue;
			uint vy0;
			uint vy1;
			if (vertical_run_through_band(mask, w, h, (uint)x, shoulder_y, y_crotch, &vy0, &vy1))
			{
				double th = (double)(vy1 - vy0 + 1);
				if (th < 0.20 * fg_h) arm_ths.push(th);
			}
		}
	}
	if (arm_ths.len() > 0) arm_ref_thick_px = median_of_slice(arm_ths.array_view());

	double torso_thick_thresh = math::max(arm_ref_thick_px * 1.75, (double)(armpit_y - shoulder_y + 1) * 1.35);
	int col_r = x_c;
	while (col_r + 1 < (int)w)
	{
		uint vy0;
		uint vy1;
		if (!vertical_run_through_band(mask, w, h, (uint)(col_r + 1), shoulder_y, armpit_y, &vy0, &vy1)) break;
		if ((double)(vy1 - vy0 + 1) <= torso_thick_thresh) break;
		col_r++;
	}
	int col_l = x_c;
	while (col_l > 0)
	{
		uint vy0;
		uint vy1;
		if (!vertical_run_through_band(mask, w, h, (uint)(col_l - 1), shoulder_y, armpit_y, &vy0, &vy1)) break;
		if ((double)(vy1 - vy0 + 1) <= torso_thick_thresh) break;
		col_l--;
	}
	double w_col_drop_px = col_r >= col_l ? (double)(col_r - col_l + 1) : w_below_armpit_px;

	double t_slope_lo = math::max(waist_t, armpit_t - 0.055);
	double t_slope_hi = math::max(t_slope_lo + 0.01, armpit_t - 0.008);
	ScanRun r_slo;
	ScanRun r_shi;
	double w_slo = find_central_run(rt, t_to_row(rt, t_slope_lo), x_center, &r_slo)
		? (double)(r_slo.x1 - r_slo.x0 + 1) : w_below_armpit_px;
	double w_shi = find_central_run(rt, t_to_row(rt, t_slope_hi), x_center, &r_shi)
		? (double)(r_shi.x1 - r_shi.x0 + 1) : w_below_armpit_px;
	double rib_slope = math::clamp((w_shi - w_slo) / math::max(t_slope_hi - t_slope_lo, 0.01), -0.3 * fg_h, 1.5 * fg_h);
	double w_extrap_px = w_below_armpit_px + 0.80 * rib_slope * (shoulder_t - armpit_t);

	double shoulder_w_px = math::clamp(
		math::max(w_col_drop_px, w_extrap_px),
		w_below_armpit_px * 0.90,
		w_below_armpit_px * 1.28);
	if (!found_arm_band)
	{
		ScanRun r_sh;
		if (find_central_run(rt, shoulder_y, x_center, &r_sh)) shoulder_w_px = (double)(r_sh.x1 - r_sh.x0 + 1);
	}

	return {
		.hip_t = hip_t,
		.waist_t = waist_t,
		.armpit_t = armpit_t,
		.shoulder_t = shoulder_t,
		.waist_w_m = waist_px / px_per_meter,
		.hip_w_m = hip_px / px_per_meter,
		.shoulder_w_m = shoulder_w_px / px_per_meter,
		.shoulder_w_px = shoulder_w_px,
		.hip_px = hip_px,
		.w_below_armpit_px = w_below_armpit_px,
		.armpit_y = armpit_y,
		.shoulder_y = shoulder_y,
	};
}

fn double measure_leg_diam_profile(
	RowTable* rt,
	double x_center,
	double crotch_t,
	double hip_px,
	double px_per_meter,
	double* out_leg_prox_t,
	double* out_ankle_t,
	double[TURNAROUND_LIMB_SAMPLES]* out_leg_diam_m,
	double[TURNAROUND_LIMB_SAMPLES]* out_leg_cx_m) @local
{
	double fg_h = (double)(rt.y_bot - rt.y_top + 1);
	double leg_prox_t = math::max(0.08, crotch_t - 0.012);
	double ankle_t = math::min(0.06, leg_prox_t * 0.4);
	*out_leg_prox_t = leg_prox_t;
	*out_ankle_t = ankle_t;

	double max_leg_off = math::max(hip_px * 0.90, 0.20 * fg_h);
	int min_leg_px = math::max(2, (int)(fg_h / 240.0));
	double leg_sum_m = 0.0;
	bool[TURNAROUND_LIMB_SAMPLES] has_cx;

	for (sz k = 0; k < TURNAROUND_LIMB_SAMPLES; k++)
	{
		double u = (double)k / (double)(TURNAROUND_LIMB_SAMPLES - 1);
		uint y = t_to_row(rt, leg_prox_t * (1.0 - u) + ankle_t * u);
		ScanRun rl;
		ScanRun rr;
		double d_m = 0.0;
		double cx_m = 0.0;
		if (find_leg_pair(rt, y, x_center, max_leg_off, min_leg_px, &rl, &rr))
		{
			d_m = 0.5 * (double)((rl.x1 - rl.x0 + 1) + (rr.x1 - rr.x0 + 1)) / px_per_meter;
			double mid_l = 0.5 * (double)(rl.x0 + rl.x1);
			double mid_r = 0.5 * (double)(rr.x0 + rr.x1);
			cx_m = math::max(0.5 * (mid_r - mid_l) / px_per_meter, 0.0);
			has_cx[k] = true;
		}
		else
		{
			ScanRun rc;
			if (find_central_run(rt, y, x_center, &rc))
			{
				d_m = 0.5 * (double)(rc.x1 - rc.x0 + 1) / px_per_meter;
				cx_m = 0.5 * math::max(d_m, 1e-3);
				has_cx[k] = true;
			}
			else if (k > 0)
			{
				d_m = (*out_leg_diam_m)[k - 1];
			}
		}
		(*out_leg_diam_m)[k] = math::max(d_m, 1e-3);
		(*out_leg_cx_m)[k] = cx_m;
		leg_sum_m += (*out_leg_diam_m)[k];
	}

	for (sz k = 0; k < TURNAROUND_LIMB_SAMPLES; k++)
	{
		if (has_cx[k]) continue;
		sz prev = k;
		while (prev > 0 && !has_cx[prev]) prev--;
		sz next = k;
		while (next + 1 < TURNAROUND_LIMB_SAMPLES && !has_cx[next]) next++;
		if (has_cx[prev] && has_cx[next])
		{
			double f = next > prev ? (double)(k - prev) / (double)(next - prev) : 0.0;
			(*out_leg_cx_m)[k] = (*out_leg_cx_m)[prev] + ((*out_leg_cx_m)[next] - (*out_leg_cx_m)[prev]) * f;
		}
		else if (has_cx[prev] || has_cx[next])
		{
			(*out_leg_cx_m)[k] = has_cx[prev] ? (*out_leg_cx_m)[prev] : (*out_leg_cx_m)[next];
		}
		else
		{
			(*out_leg_cx_m)[k] = 0.5 * (*out_leg_diam_m)[k];
		}
	}

	return leg_sum_m / (double)TURNAROUND_LIMB_SAMPLES;
}

fn void build_full_body_width_profile(
	RowTable* rt,
	double x_center,
	double crotch_t,
	TorsoMetrics* tm,
	double px_per_meter,
	double[TURNAROUND_PROFILE_SAMPLES]* out_full_body_w) @local
{
	double fg_h = (double)(rt.y_bot - rt.y_top + 1);
	double max_leg_off = math::max(tm.hip_px * 0.90, 0.20 * fg_h);
	int min_leg_px = math::max(2, (int)(fg_h / 240.0));
	double w_armpit_m = tm.w_below_armpit_px / px_per_meter;

	for (sz k = 0; k < TURNAROUND_PROFILE_SAMPLES; k++)
	{
		double t = (double)k / (double)(TURNAROUND_PROFILE_SAMPLES - 1);
		uint y = t_to_row(rt, t);
		double w_m = 0.0;

		if (t < crotch_t)
		{
			ScanRun rl;
			ScanRun rr;
			if (find_leg_pair(rt, y, x_center, max_leg_off, min_leg_px, &rl, &rr))
			{
				w_m = (double)(rr.x1 - rl.x0 + 1) / px_per_meter;
			}
			else
			{
				ScanRun rc;
				if (find_nearest_run(rt, y, x_center, max_leg_off, &rc)) w_m = (double)(rc.x1 - rc.x0 + 1) / px_per_meter;
			}
		}
		else if (t < tm.armpit_t)
		{
			ScanRun rc;
			if (find_central_run(rt, y, x_center, &rc)) w_m = (double)(rc.x1 - rc.x0 + 1) / px_per_meter;
		}
		else if (t <= tm.shoulder_t)
		{
			double u = (t - tm.armpit_t) / math::max(tm.shoulder_t - tm.armpit_t, 1e-5);
			double interp = w_armpit_m + (tm.shoulder_w_m - w_armpit_m) * u;
			ScanRun rc;
			w_m = find_central_run(rt, y, x_center, &rc)
				? math::min((double)(rc.x1 - rc.x0 + 1) / px_per_meter, interp) : interp;
		}
		else
		{
			ScanRun rc;
			if (find_nearest_run(rt, y, x_center, 0.15 * fg_h, &rc)) w_m = (double)(rc.x1 - rc.x0 + 1) / px_per_meter;
		}

		if (w_m <= 0.0 && k > 0) w_m = (*out_full_body_w)[k - 1];
		(*out_full_body_w)[k] = math::max(w_m, 1e-3);
	}
}

fn tex::TexImage? load_turnaround_image(String path, Allocator allocator) @local => @pool()
{
	if (path.len == 0) return INVALID_TURNAROUND_IMAGE~;
	char[]? raw = file::load(tmem, path);
	if (catch raw) return INVALID_TURNAROUND_IMAGE~;
	return tex::decode_tex_image_bytes(raw, 0, allocator) ?? INVALID_TURNAROUND_IMAGE~!;
}

fn JointLandmark make_joint_landmark(
	String name,
	double frac,
	double width_m,
	double height_m,
	bool has_side,
	SideProfileData* side_data,
	double custom_h_m = -1.0) @local @inline
{
	double f = math::clamp(frac, 0.0, 1.0);
	double h = custom_h_m >= 0.0 ? custom_h_m : f * height_m;
	double d = has_side ? math::max(sample_profile_65(&side_data.body_d, f), 1e-3) : 0.0;
	return {
		.name = name,
		.height_frac = f,
		.height_m = h,
		.width_m = math::max(width_m, 1e-3),
		.depth_m = d,
	};
}

fn JointLandmark[JOINT_LANDMARK_COUNT] build_joint_landmarks(
	double height_m,
	double crotch_t,
	TorsoMetrics* tm,
	double leg_prox_t,
	double ankle_t,
	double[TURNAROUND_LIMB_SAMPLES]* leg_diam_m,
	double[TURNAROUND_PROFILE_SAMPLES]* full_body_w,
	bool has_arms,
	double arm_horiz_half_m,
	double arm_end_u,
	double[TURNAROUND_LIMB_SAMPLES]* arm_diam_m,
	double[TURNAROUND_LIMB_SAMPLES]* arm_cy_m,
	bool has_side,
	SideProfileData* side_data) @local
{
	double leg_span_t = math::max(leg_prox_t - ankle_t, 1e-4);

	sz ankle_k = TURNAROUND_LIMB_SAMPLES - 1;
	double ankle_w = (*leg_diam_m)[ankle_k];
	for (sz k = 29; k < TURNAROUND_LIMB_SAMPLES; k++)
	{
		if ((*leg_diam_m)[k] < ankle_w - 1e-4)
		{
			ankle_w = (*leg_diam_m)[k];
			ankle_k = k;
		}
	}
	double ankle_u = (double)ankle_k / (double)(TURNAROUND_LIMB_SAMPLES - 1);

	sz calf_k = 22;
	double calf_min = double::max;
	double calf_max = -double::max;
	sz calf_max_k = calf_k;
	for (sz k = 18; k <= 26; k++)
	{
		double w = (*leg_diam_m)[k];
		if (w < calf_min) calf_min = w;
		if (w > calf_max)
		{
			calf_max = w;
			calf_max_k = k;
		}
	}
	if (calf_max - calf_min > 1e-4) calf_k = calf_max_k;
	double calf_u = math::min((double)calf_k / (double)(TURNAROUND_LIMB_SAMPLES - 1), ankle_u - 0.06);

	sz knee_k_lo = 10;
	sz knee_k_hi = (sz)math::min(17.0, math::floor((calf_u - 0.06) * (double)(TURNAROUND_LIMB_SAMPLES - 1)));
	if (knee_k_hi < knee_k_lo) knee_k_hi = knee_k_lo;
	sz knee_k = 14;
	double knee_min = double::max;
	double knee_max = -double::max;
	sz knee_min_k = knee_k;
	for (sz k = knee_k_lo; k <= knee_k_hi; k++)
	{
		double w = (*leg_diam_m)[k];
		if (w > knee_max) knee_max = w;
		if (w < knee_min)
		{
			knee_min = w;
			knee_min_k = k;
		}
	}
	double knee_u = (knee_max - knee_min > 1e-4)
		? (double)knee_min_k / (double)(TURNAROUND_LIMB_SAMPLES - 1)
		: math::min(0.45, calf_u - 0.06);

	double ankle_j_t = leg_prox_t - ankle_u * leg_span_t;
	double calf_j_t = leg_prox_t - calf_u * leg_span_t;
	double knee_j_t = leg_prox_t - knee_u * leg_span_t;
	double mid_thigh_t = 0.5 * (knee_j_t + crotch_t);
	double mid_thigh_u = math::clamp((leg_prox_t - mid_thigh_t) / leg_span_t, 0.0, 1.0);

	double chest_t = math::clamp(
		tm.waist_t + 0.70 * (tm.armpit_t - tm.waist_t),
		tm.waist_t + 0.01,
		tm.shoulder_t - 0.01);
	double chest_w = sample_profile_65(full_body_w, chest_t);

	double elbow_frac;
	double elbow_h_m;
	double elbow_w_m;
	double wrist_frac;
	double wrist_h_m;
	double wrist_w_m;
	if (has_arms)
	{
		sz elbow_k = 16;
		double elbow_min = double::max;
		double elbow_max = -double::max;
		sz elbow_min_k = elbow_k;
		for (sz k = 12; k <= 20; k++)
		{
			double d = (*arm_diam_m)[k];
			if (d > elbow_max) elbow_max = d;
			if (d < elbow_min)
			{
				elbow_min = d;
				elbow_min_k = k;
			}
		}
		if (elbow_max - elbow_min > 1e-4) elbow_k = elbow_min_k;
		double elbow_u_limb = (double)elbow_k / (double)(TURNAROUND_LIMB_SAMPLES - 1);

		elbow_h_m = (*arm_cy_m)[elbow_k];
		elbow_frac = elbow_h_m / height_m;
		elbow_w_m = tm.shoulder_w_m + 2.0 * (elbow_u_limb * arm_end_u) * arm_horiz_half_m;
		wrist_h_m = (*arm_cy_m)[TURNAROUND_LIMB_SAMPLES - 1];
		wrist_frac = wrist_h_m / height_m;
		wrist_w_m = tm.shoulder_w_m + 2.0 * arm_end_u * arm_horiz_half_m;
	}
	else
	{
		elbow_frac = math::clamp(tm.waist_t + 0.15 * (tm.armpit_t - tm.waist_t), tm.waist_t, tm.shoulder_t);
		elbow_h_m = elbow_frac * height_m;
		elbow_w_m = sample_profile_65(full_body_w, elbow_frac);
		wrist_frac = math::clamp(crotch_t + 0.15 * (tm.waist_t - crotch_t), crotch_t, tm.waist_t);
		wrist_h_m = wrist_frac * height_m;
		wrist_w_m = sample_profile_65(full_body_w, wrist_frac);
	}

	return {
		make_joint_landmark("shoulder",  tm.shoulder_t, tm.shoulder_w_m, height_m, has_side, side_data),
		make_joint_landmark("chest",     chest_t,       chest_w,         height_m, has_side, side_data),
		make_joint_landmark("waist",     tm.waist_t,    tm.waist_w_m,    height_m, has_side, side_data),
		make_joint_landmark("hip",       tm.hip_t,      tm.hip_w_m,      height_m, has_side, side_data),
		make_joint_landmark("mid_thigh", mid_thigh_t,   sample_profile_slice((*leg_diam_m)[..], mid_thigh_u), height_m, has_side, side_data),
		make_joint_landmark("knee",      knee_j_t,      sample_profile_slice((*leg_diam_m)[..], knee_u),      height_m, has_side, side_data),
		make_joint_landmark("calf",      calf_j_t,      sample_profile_slice((*leg_diam_m)[..], calf_u),      height_m, has_side, side_data),
		make_joint_landmark("ankle",     ankle_j_t,     sample_profile_slice((*leg_diam_m)[..], ankle_u),     height_m, has_side, side_data),
		make_joint_landmark("elbow",     elbow_frac,    elbow_w_m,       height_m, has_side, side_data, elbow_h_m),
		make_joint_landmark("wrist",     wrist_frac,    wrist_w_m,       height_m, has_side, side_data, wrist_h_m),
	};
}

struct TurnaroundTraceExtra @local
{
	SideProfileData side_data;
	bool has_arms;
	double head_w_m;
	double head_d_m;
}

fn TurnaroundAnalysis? analyze_turnaround_core(
	char[] front_rgba,
	uint front_w,
	uint front_h,
	char[] side_rgba,
	uint side_w,
	uint side_h,
	double height_m,
	TurnaroundTraceExtra* out_extra) @local => @pool()
{
	if (!math::is_finite(height_m) || height_m <= 0.01 || height_m > 100.0)
	{
		return INVALID_TURNAROUND_IMAGE~;
	}

	bool has_side_arg = side_rgba.len > 0 || side_w > 0 || side_h > 0;
	if (has_side_arg)
	{
		if (side_w == 0 || side_h == 0) return INVALID_TURNAROUND_IMAGE~;
		ulong sreq = (ulong)side_w * (ulong)side_h * 4ul;
		if (sreq > (ulong)sz::max || (sz)sreq > side_rgba.len) return INVALID_TURNAROUND_IMAGE~;
	}

	bool[] front_mask = extract_foreground_mask(front_rgba, front_w, front_h, tmem)!;
	RowTable rt = build_row_table(front_mask, front_w, front_h)!;

	double fg_h = (double)(rt.y_bot - rt.y_top + 1);
	double px_per_meter = fg_h / height_m;
	double x_center = estimate_front_x_center(&rt, front_mask, front_w);

	double crotch_t = detect_crotch_t(&rt, x_center);
	double head_w_px = 0.0;
	double neck_t = detect_neck_t(&rt, x_center, &head_w_px);
	if (crotch_t >= neck_t - 0.14) crotch_t = math::max(0.15, neck_t - 0.30);

	TorsoMetrics tm = analyze_torso_metrics(&rt, front_mask, front_w, front_h, x_center, crotch_t, neck_t, px_per_meter);

	double[TURNAROUND_LIMB_SAMPLES] leg_diam_m;
	double[TURNAROUND_LIMB_SAMPLES] leg_cx_m;
	double leg_prox_t = 0.42;
	double ankle_t = 0.06;
	double mean_leg_m = measure_leg_diam_profile(
		&rt, x_center, crotch_t, tm.hip_px, px_per_meter,
		&leg_prox_t, &ankle_t, &leg_diam_m, &leg_cx_m);

	double[TURNAROUND_LIMB_SAMPLES] arm_diam_m;
	double[TURNAROUND_LIMB_SAMPLES] arm_cy_m;
	double arm_reach_m = 0.0;
	double hand_scale_ratio = 1.0;
	double arm_horiz_half_m = 0.0;
	double arm_end_u = 0.0;
	bool has_arms = measure_arm_profile(
		&rt, front_mask, front_w, front_h, x_center, tm.shoulder_w_px,
		tm.armpit_y, tm.shoulder_y, t_to_row(&rt, crotch_t), px_per_meter,
		&arm_reach_m, &hand_scale_ratio, &arm_horiz_half_m, &arm_end_u, &arm_diam_m, &arm_cy_m);

	double arm_sum_m = 0.0;
	foreach (v : arm_diam_m) arm_sum_m += v;

	double[TURNAROUND_PROFILE_SAMPLES] full_body_w;
	build_full_body_width_profile(&rt, x_center, crotch_t, &tm, px_per_meter, &full_body_w);

	SideProfileData side_data;
	if (has_side_arg)
	{
		side_data = analyze_side_image(side_rgba, side_w, side_h, height_m, crotch_t, neck_t)!;
	}

	double[TURNAROUND_LIMB_SAMPLES] leg_depth_m;
	for (sz k = 0; k < TURNAROUND_LIMB_SAMPLES; k++)
	{
		double u = (double)k / (double)(TURNAROUND_LIMB_SAMPLES - 1);
		double t_leg = leg_prox_t * (1.0 - u) + ankle_t * u;
		leg_depth_m[k] = has_side_arg
			? math::max(sample_profile_65(&side_data.body_d, t_leg), 1e-3)
			: math::max(1.08 * leg_diam_m[k], 1e-3);
	}

	double[TURNAROUND_PROFILE_SAMPLES] torso_w;
	double[TURNAROUND_PROFILE_SAMPLES] torso_d;
	double[TURNAROUND_PROFILE_SAMPLES] torso_cz;
	for (sz k = 0; k < TURNAROUND_PROFILE_SAMPLES; k++)
	{
		double u = (double)k / (double)(TURNAROUND_PROFILE_SAMPLES - 1);
		double t = crotch_t + u * (tm.shoulder_t - crotch_t);
		torso_w[k] = sample_profile_65(&full_body_w, t);
		torso_d[k] = has_side_arg ? sample_profile_65(&side_data.body_d, t) : 0.68 * torso_w[k];
		torso_cz[k] = has_side_arg ? sample_profile_65(&side_data.body_cz, t) : 0.0;
	}

	double head_h_m = math::max((1.0 - neck_t) * height_m, 1e-4);
	double head_w_m = head_w_px / px_per_meter;
	double head_scale = math::clamp((1.0 - neck_t) * 1.80 / 0.24, 0.3, 3.0);
	double head_w_ratio = math::clamp((head_w_m / head_h_m) / 0.72, 0.4, 2.5);
	double head_d_ratio = has_side_arg
		? math::clamp((side_data.head_d_m / head_h_m) / 0.96, 0.4, 2.5) : 1.0;

	double torso_len_ratio = math::clamp((tm.shoulder_t - crotch_t) / 0.33, 0.3, 2.5);
	double leg_len_ratio = math::clamp(crotch_t / 0.48, 0.3, 2.5);
	double arm_len_ratio = math::clamp(arm_reach_m / (0.38 * height_m), 0.3, 2.5);

	double mean_arm_m = arm_sum_m / (double)TURNAROUND_LIMB_SAMPLES;
	double leg_thick_r = mean_leg_m / (0.064 * height_m);
	double arm_thick_r = mean_arm_m / (0.048 * height_m);
	double limb_thick_ratio = math::clamp(0.5 * (leg_thick_r + arm_thick_r), 0.3, 2.5);

	double foot_scale_ratio;
	if (has_side_arg && side_data.foot_len_m > 0.0)
	{
		foot_scale_ratio = math::clamp(side_data.foot_len_m / (0.139 * height_m), 0.4, 2.0);
	}
	else
	{
		double front_foot_w = 0.5 * sample_profile_65(&full_body_w, 0.02);
		foot_scale_ratio = math::clamp(0.5 * (front_foot_w / (0.047 * height_m) + limb_thick_ratio), 0.4, 2.0);
	}

	JointLandmark[JOINT_LANDMARK_COUNT] joints = build_joint_landmarks(
		height_m, crotch_t, &tm, leg_prox_t, ankle_t, &leg_diam_m, &full_body_w,
		has_arms, arm_horiz_half_m, arm_end_u, &arm_diam_m, &arm_cy_m,
		has_side_arg, &side_data);

	if (out_extra != null)
	{
		*out_extra = {
			.side_data = side_data,
			.has_arms = has_arms,
			.head_w_m = head_w_m,
			.head_d_m = has_side_arg ? side_data.head_d_m : head_w_m,
		};
	}

	return {
		.height_m = height_m,
		.px_per_meter = px_per_meter,
		.crotch_t = crotch_t,
		.waist_t = tm.waist_t,
		.armpit_t = tm.armpit_t,
		.shoulder_t = tm.shoulder_t,
		.neck_t = neck_t,
		.head_scale = head_scale,
		.head_w_ratio = head_w_ratio,
		.head_d_ratio = head_d_ratio,
		.shoulder_w_m = tm.shoulder_w_m,
		.waist_w_m = tm.waist_w_m,
		.hip_w_m = tm.hip_w_m,
		.torso_len_ratio = torso_len_ratio,
		.leg_len_ratio = leg_len_ratio,
		.arm_len_ratio = arm_len_ratio,
		.limb_thick_ratio = limb_thick_ratio,
		.hand_scale_ratio = hand_scale_ratio,
		.foot_scale_ratio = foot_scale_ratio,
		.has_side = has_side_arg,
		.full_body_w = full_body_w,
		.torso_w = torso_w,
		.torso_d = torso_d,
		.torso_cz = torso_cz,
		.leg_diam_m = leg_diam_m,
		.leg_cx_m = leg_cx_m,
		.leg_depth_m = leg_depth_m,
		.arm_diam_m = arm_diam_m,
		.arm_cy_m = arm_cy_m,
		.joints = joints,
	};
}

<*
 Analyze an orthographic front (and optional side) RGBA8 character turnaround image.

 Automatically detects foreground silhouettes on transparent or solid studio backgrounds,
 isolates central body widths by stripping outstretched T-pose/A-pose arms, detects vertical
 anatomical landmarks (`crotch_t`, `waist_t`, `armpit_t`, `shoulder_t`, `neck_t`), and derives
 calibrated `humanoid_base(...)` ratios and 65-station torso/body profiles.

 @param [in] front_rgba : "Front turnaround RGBA8 pixel buffer (`front_w * front_h * 4` bytes)"
 @param front_w : "Front image width in pixels"
 @param front_h : "Front image height in pixels"
 @param [in] side_rgba : "Optional side turnaround RGBA8 buffer (empty when unavailable)"
 @param side_w : "Side image width in pixels (`0` when no side image)"
 @param side_h : "Side image height in pixels (`0` when no side image)"
 @param height_m : "Target standing character height in meters (`> 0.01`)"

 @return "Value-copyable `TurnaroundAnalysis` struct"
 @return? INVALID_TURNAROUND_IMAGE, TURNAROUND_EMPTY_MASK
*>
fn TurnaroundAnalysis? analyze_turnaround_rgba(
	char[] front_rgba,
	uint front_w,
	uint front_h,
	char[] side_rgba = {},
	uint side_w = 0,
	uint side_h = 0,
	double height_m = 1.60)
{
	return analyze_turnaround_core(front_rgba, front_w, front_h, side_rgba, side_w, side_h, height_m, null);
}

<*
 Load and analyze PNG/JPEG/KTX2 turnaround image files from disk.

 @param front_path : "Path to front orthographic turnaround image"
 @param side_path : "Optional path to side orthographic turnaround image (`""` to omit)"
 @param height_m : "Target standing character height in meters (`> 0.01`)"

 @return "Value-copyable `TurnaroundAnalysis` struct"
 @return? INVALID_TURNAROUND_IMAGE, TURNAROUND_EMPTY_MASK
*>
fn TurnaroundAnalysis? analyze_turnaround_files(
	String front_path,
	String side_path = "",
	double height_m = 1.60)
{
	tex::TexImage front_img = load_turnaround_image(front_path, mem)!;
	defer front_img.free();

	if (side_path.len == 0)
	{
		return analyze_turnaround_rgba(front_img.rgba, front_img.width, front_img.height, {}, 0, 0, height_m);
	}

	tex::TexImage side_img = load_turnaround_image(side_path, mem)!;
	defer side_img.free();

	return analyze_turnaround_rgba(
		front_img.rgba, front_img.width, front_img.height,
		side_img.rgba, side_img.width, side_img.height,
		height_m);
}

<*
 Format a human-readable turnaround measurement report with copy-pasteable `.kiln` DSL code.

 Includes landmark height percentages, measured widths/depths in meters, calibrated
 `humanoid_base(...)` call, and an 8-knot `silhouette(by_tag("pelvis|abdomen|chest"), ..., mode="target")`.

 @param [&in] a : "Completed turnaround analysis"
 @param [&inout] allocator : "Owner allocator for the returned report string"

 @return "Owned formatted report string; caller frees"
*>
fn String format_turnaround_report(TurnaroundAnalysis* a, Allocator allocator = mem)
{
	DString out;
	out.init(allocator, 1024);
	defer out.free();

	double h_safe = math::max(a.height_m, 1e-4);
	double s_to_180 = 1.80 / h_safe;
	double sh_param = math::clamp(a.shoulder_w_m * s_to_180, 0.05, 2.5);
	double wa_param = math::clamp(a.waist_w_m * s_to_180, 0.05, 2.5);
	double hp_param = math::clamp(a.hip_w_m * s_to_180, 0.05, 2.5);
	double spine_arch = a.has_side ? 0.0 : 0.35;

	out.appendf("=== Turnaround Analysis (height = %.3f m, scale = %.1f px/m, side = %s) ===\n",
		a.height_m, a.px_per_meter, a.has_side ? "yes" : "no");
	out.appendf("Landmarks [0..1] (%% height / meters from sole):\n");
	out.appendf("  crotch   : %5.1f%%  (%.3f m)\n", a.crotch_t * 100.0, a.crotch_t * a.height_m);
	out.appendf("  waist    : %5.1f%%  (%.3f m)\n", a.waist_t * 100.0, a.waist_t * a.height_m);
	out.appendf("  armpit   : %5.1f%%  (%.3f m)\n", a.armpit_t * 100.0, a.armpit_t * a.height_m);
	out.appendf("  shoulder : %5.1f%%  (%.3f m)\n", a.shoulder_t * 100.0, a.shoulder_t * a.height_m);
	out.appendf("  neck     : %5.1f%%  (%.3f m)\n", a.neck_t * 100.0, a.neck_t * a.height_m);
	out.appendf("Measured Dimensions & Ratios:\n");
	out.appendf("  shoulder_w = %.3f m, waist_w = %.3f m, hip_w = %.3f m\n",
		a.shoulder_w_m, a.waist_w_m, a.hip_w_m);
	out.appendf("  head_scale = %.3f, head_w = %.3f, head_d = %.3f\n",
		a.head_scale, a.head_w_ratio, a.head_d_ratio);
	out.appendf("  torso_len = %.3f, leg_len = %.3f, arm_len = %.3f, limb_thick = %.3f\n",
		a.torso_len_ratio, a.leg_len_ratio, a.arm_len_ratio, a.limb_thick_ratio);
	out.appendf("  hand_scale = %.3f, foot_scale = %.3f\n",
		a.hand_scale_ratio, a.foot_scale_ratio);
	out.append_string("joints:\n");
	foreach (j : a.joints)
	{
		if (j.name.len == 0) continue;
		out.appendf("  %-9s : y=%.3fm (%5.1f%%), w=%.3fm, d=%.3fm\n",
			j.name, j.height_m, j.height_frac * 100.0, j.width_m, j.depth_m);
	}
	out.append_char('\n');

	out.append_string("# Copy-pasteable .kiln starter\n");
	out.append_string("body = humanoid_base(\n");
	out.appendf("  height=%.3f,\n", a.height_m);
	out.appendf("  head_scale=%.3f,\n", a.head_scale);
	out.appendf("  head_w=%.3f,\n", a.head_w_ratio);
	out.appendf("  head_d=%.3f,\n", a.head_d_ratio);
	out.appendf("  shoulder_w=%.3f,\n", sh_param);
	out.appendf("  waist_w=%.3f,\n", wa_param);
	out.appendf("  hip_w=%.3f,\n", hp_param);
	out.appendf("  torso_len=%.3f,\n", a.torso_len_ratio);
	out.appendf("  leg_len=%.3f,\n", a.leg_len_ratio);
	out.appendf("  arm_len=%.3f,\n", a.arm_len_ratio);
	out.appendf("  limb_thick=%.3f,\n", a.limb_thick_ratio);
	out.appendf("  spine_arch=%.2f,\n", spine_arch);
	out.append_string("  pose=\"tpose\"\n");
	out.append_string(")\n");
	out.append_string("  | silhouette(\n");
	out.append_string("      by_tag(\"pelvis|abdomen|chest\"),\n");
	out.append_string("      [\n");

	for (sz i = 0; i < 8; i++)
	{
		double t = (double)i / 7.0;
		double w = math::max(sample_profile_65(&a.torso_w, t), 0.005);
		double d = math::max(sample_profile_65(&a.torso_d, t), 0.005);
		double cz = sample_profile_65(&a.torso_cz, t);
		String comma = i + 1 < 8 ? "," : "";
		out.appendf("        (%.3f, %.3f, %.3f, 0.000, %.3f)%s\n", t, w, d, cz, comma);
	}

	out.append_string("      ],\n");
	out.append_string("      mode=\"target\"\n");
	out.append_string("    )\n");

	return out.copy_str(allocator);
}

fn double turn_smoothstep(double edge0, double edge1, double x) @local @inline
{
	double denom = edge1 - edge0;
	if (math::abs(denom) < 1e-12) return x >= edge1 ? 1.0 : 0.0;
	double t = math::clamp((x - edge0) / denom, 0.0, 1.0);
	return t * t * (3.0 - 2.0 * t);
}

// Measure region Y cross-section spans matching `op_silhouette`'s 129-slice & end-sliver filtering.
fn void measure_mesh_y_slices(
	PolyMesh* m,
	FaceSelector sel,
	sz out_knots,
	double[] out_span_x,
	double[] out_span_z,
	double[] out_cz) @local => @pool()
{
	const sz SLICE_N = 129;
	List {sz} sel_faces = select_faces(m, sel, tmem);
	Aabb3d reg_box;
	bool[] is_sel_vert = alloc::new_array(tmem, bool, m.verts.len());
	foreach (fi : sel_faces)
	{
		foreach (vi : m.face_indices(fi))
		{
			is_sel_vert[vi] = true;
			reg_box.expand(m.verts[vi]);
		}
	}

	double y_min = reg_box.min.y;
	double span_y = math::max(reg_box.max.y - y_min, 1e-6);

	double[] min_x = alloc::new_array(tmem, double, SLICE_N);
	double[] max_x = alloc::new_array(tmem, double, SLICE_N);
	double[] min_z = alloc::new_array(tmem, double, SLICE_N);
	double[] max_z = alloc::new_array(tmem, double, SLICE_N);
	bool[] has_hit = alloc::new_array(tmem, bool, SLICE_N);
	int[] hit_cnt = alloc::new_array(tmem, int, SLICE_N);
	for (sz k = 0; k < SLICE_N; k++)
	{
		min_x[k] = double::max;
		max_x[k] = -double::max;
		min_z[k] = double::max;
		max_z[k] = -double::max;
	}

	for (sz vi = 0; vi < m.verts.len(); vi++)
	{
		if (!is_sel_vert[vi]) continue;
		Vec3d v = m.verts[vi];
		double tv = math::clamp((v.y - y_min) / span_y, 0.0, 1.0);
		sz k = (sz)math::round(tv * (double)(SLICE_N - 1));
		double sk = (double)k / (double)(SLICE_N - 1);
		if (math::abs(tv - sk) <= 1e-6)
		{
			has_hit[k] = true;
			hit_cnt[k]++;
			if (v.x < min_x[k]) min_x[k] = v.x;
			if (v.x > max_x[k]) max_x[k] = v.x;
			if (v.z < min_z[k]) min_z[k] = v.z;
			if (v.z > max_z[k]) max_z[k] = v.z;
		}
	}

	foreach (fi : sel_faces)
	{
		uint[] loop = m.face_indices(fi);
		if (loop.len < 2) continue;
		for (sz i = 0; i < loop.len; i++)
		{
			Vec3d va = m.verts[loop[i]];
			Vec3d vb = m.verts[loop[(i + 1) % loop.len]];
			double ta = (va.y - y_min) / span_y;
			double tb = (vb.y - y_min) / span_y;
			if (math::abs(tb - ta) <= 1e-9) continue;

			double t_lo = math::min(ta, tb);
			double t_hi = math::max(ta, tb);
			sz k0 = (sz)math::max((long)math::ceil((t_lo - 1e-9) * (double)(SLICE_N - 1)), (long)0);
			sz k1 = (sz)math::min((long)math::floor((t_hi + 1e-9) * (double)(SLICE_N - 1)), (long)(SLICE_N - 1));

			for (sz k = k0; k <= k1; k++)
			{
				double sk = (double)k / (double)(SLICE_N - 1);
				double a = math::clamp((sk - ta) / (tb - ta), 0.0, 1.0);
				double px = va.x + (vb.x - va.x) * a;
				double pz = va.z + (vb.z - va.z) * a;
				has_hit[k] = true;
				hit_cnt[k]++;
				if (px < min_x[k]) min_x[k] = px;
				if (px > max_x[k]) max_x[k] = px;
				if (pz < min_z[k]) min_z[k] = pz;
				if (pz > max_z[k]) max_z[k] = pz;
			}
		}
	}

	double floor_sx = math::max(reg_box.size().x * 0.08, 1e-4);
	double floor_sz = math::max(reg_box.size().z * 0.08, 1e-4);
	double[] span_x = alloc::new_array(tmem, double, SLICE_N);
	double[] span_z = alloc::new_array(tmem, double, SLICE_N);
	double[] cz = alloc::new_array(tmem, double, SLICE_N);
	bool[] valid_hit = alloc::new_array(tmem, bool, SLICE_N);
	sz valid_cnt = 0;

	for (sz k = 0; k < SLICE_N; k++)
	{
		if (has_hit[k])
		{
			double sx_k = max_x[k] - min_x[k];
			double sz_k = max_z[k] - min_z[k];
			span_x[k] = sx_k;
			span_z[k] = sz_k;
			cz[k] = 0.5 * (min_z[k] + max_z[k]);
			if (hit_cnt[k] >= 4 && sx_k >= floor_sx && sz_k >= floor_sz)
			{
				valid_hit[k] = true;
				valid_cnt++;
			}
		}
	}

	if (valid_cnt > 0)
	{
		if (sel.kind != ALL)
		{
			double sum_x = 0.0;
			double sum_z = 0.0;
			sz mid_n = 0;
			for (sz k = 16; k + 16 < SLICE_N; k++)
			{
				if (valid_hit[k])
				{
					sum_x += span_x[k];
					sum_z += span_z[k];
					mid_n++;
				}
			}
			if (mid_n > 0)
			{
				double ref_x = (sum_x / (double)mid_n) * 0.48;
				double ref_z = (sum_z / (double)mid_n) * 0.48;
				sz kept_n = 0;
				for (sz k = 0; k < SLICE_N; k++)
				{
					if (!valid_hit[k]) continue;
					bool near_end = (k < 18 || k + 18 >= SLICE_N);
					if (near_end && (span_x[k] < ref_x || span_z[k] < ref_z))
					{
						valid_hit[k] = false;
					}
					else
					{
						kept_n++;
					}
				}
				if (kept_n == 0)
				{
					for (sz k = 0; k < SLICE_N; k++)
					{
						valid_hit[k] = has_hit[k] && hit_cnt[k] >= 4 && span_x[k] >= floor_sx && span_z[k] >= floor_sz;
					}
				}
			}
		}
		has_hit[..] = valid_hit[..];
	}

	for (sz k = 0; k < SLICE_N; k++)
	{
		if (has_hit[k])
		{
			span_x[k] = math::max(span_x[k], 1e-4);
			span_z[k] = math::max(span_z[k], 1e-4);
		}
	}

	for (sz k = 0; k < SLICE_N; k++)
	{
		if (has_hit[k]) continue;
		sz prev = k;
		while (prev > 0 && !has_hit[prev]) prev--;
		sz next = k;
		while (next + 1 < SLICE_N && !has_hit[next]) next++;
		if (has_hit[prev] && has_hit[next])
		{
			double u = next > prev ? (double)(k - prev) / (double)(next - prev) : 0.0;
			span_x[k] = span_x[prev] + (span_x[next] - span_x[prev]) * u;
			span_z[k] = span_z[prev] + (span_z[next] - span_z[prev]) * u;
			cz[k] = cz[prev] + (cz[next] - cz[prev]) * u;
		}
		else if (has_hit[prev] || has_hit[next])
		{
			sz src_k = has_hit[prev] ? prev : next;
			span_x[k] = span_x[src_k];
			span_z[k] = span_z[src_k];
			cz[k] = cz[src_k];
		}
		else
		{
			span_x[k] = math::max(reg_box.size().x, 1e-4);
			span_z[k] = math::max(reg_box.size().z, 1e-4);
			cz[k] = reg_box.center().z;
		}
	}

	for (sz k = 0; k < out_knots; k++)
	{
		double t = out_knots > 1 ? (double)k / (double)(out_knots - 1) : 0.0;
		out_span_x[k] = sample_profile_slice(span_x, t);
		out_span_z[k] = sample_profile_slice(span_z, t);
		out_cz[k] = sample_profile_slice(cz, t);
	}
}

<*
 Fit a mesh region's X/Z cross-section silhouette to front (and optional side) RGBA8 turnarounds.

 Scales the turnaround analysis to `m.aabb().size().y`, maps the selected faces' Y band
 `[sel_y_min .. sel_y_max]` onto `full_body_w` (with outstretched arms stripped) and side depth/Z
 centerline (or proportional X/Z aspect scaling when `side_rgba` is empty), builds 17 control
 knots, and applies `op_silhouette(..., Axis.Y, SilhouetteMode.TARGET, feather, subdivs)`.
 When `pin_ends` is true and `sel.kind != ALL`, smoothly rolls off the outer 12% ends toward
 the mesh's own cross-sections so shoulder/hip/neck socket seams have zero steps.

 @param [&in] m : "Source mesh"
 @param sel : "Face selector targeting the region to fit (e.g. `pelvis|abdomen|chest` or `ALL`)"
 @param [in] front_rgba : "Front turnaround RGBA8 buffer"
 @param front_w : "Front image width in pixels"
 @param front_h : "Front image height in pixels"
 @param [in] side_rgba : "Optional side turnaround RGBA8 buffer"
 @param side_w : "Side image width in pixels (`0` when no side image)"
 @param side_h : "Side image height in pixels (`0` when no side image)"
 @param feather : "Boundary feather distance in meters (`[0.0, 0.5]`)"
 @param subdivs : "Linear subdivision passes applied before fitting (`0..3`)"
 @param [&inout] allocator : "Owner allocator for the returned mesh"
 @param pin_ends : "Pin `t = 0` and `t = 1` ends smoothly over 12% of the span when `sel.kind != ALL`"

 @return "Owned fitted mesh preserving watertight 2-manifold topology, tags, UVs, and materials"
 @return? INVALID_SILHOUETTE_ARGS, INVALID_TURNAROUND_IMAGE, TURNAROUND_EMPTY_MASK
*>
fn PolyMesh? op_fit_silhouette_rgba(
	PolyMesh* m,
	FaceSelector sel,
	char[] front_rgba,
	uint front_w,
	uint front_h,
	char[] side_rgba = {},
	uint side_w = 0,
	uint side_h = 0,
	double feather = 0.04,
	int subdivs = 0,
	Allocator allocator = mem,
	bool pin_ends = false) => @pool()
{
	if (m.verts.len() == 0 || m.faces.len() == 0
		|| !math::is_finite(feather) || feather < 0.0 || feather > 0.5
		|| subdivs < 0 || subdivs > MAX_SILHOUETTE_SUBDIVS)
	{
		return INVALID_SILHOUETTE_ARGS~;
	}

	Aabb3d full_box = m.aabb();
	if (!full_box.valid || full_box.size().y <= 1e-6) return INVALID_SILHOUETTE_ARGS~;

	Aabb3d sel_box = region_aabb(m, sel);
	if (!sel_box.valid || sel_box.size().y <= 1e-6) return INVALID_SILHOUETTE_ARGS~;

	TurnaroundTraceExtra extra;
	TurnaroundAnalysis a = analyze_turnaround_core(
		front_rgba, front_w, front_h,
		side_rgba, side_w, side_h,
		full_box.size().y, &extra)!;

	const sz FIT_KNOTS = 17;
	double[FIT_KNOTS] cur_wx;
	double[FIT_KNOTS] cur_wz;
	double[FIT_KNOTS] cur_cz;
	measure_mesh_y_slices(m, sel, FIT_KNOTS, cur_wx[..], cur_wz[..], cur_cz[..]);

	double char_y_min = full_box.min.y;
	double char_h = full_box.size().y;
	double sel_y_min = sel_box.min.y;
	double sel_h = sel_box.size().y;

	SilhouettePoint[FIT_KNOTS] knots;
	for (sz k = 0; k < FIT_KNOTS; k++)
	{
		double t_knot = (double)k / (double)(FIT_KNOTS - 1);
		double y_m = sel_y_min + t_knot * sel_h;
		double t_body = math::clamp((y_m - char_y_min) / char_h, 0.0, 1.0);

		double w1 = math::max(sample_profile_65(&a.full_body_w, t_body), 0.004);
		double w2;
		double shift2;
		if (a.has_side)
		{
			w2 = math::max(sample_profile_65(&extra.side_data.body_d, t_body), 0.004);
			shift2 = sample_profile_65(&extra.side_data.body_cz, t_body) - cur_cz[k];
		}
		else
		{
			// Scale Z depth proportionally to front X width change so cross-section stays natural.
			double ratio = math::clamp(w1 / math::max(cur_wx[k], 1e-4), 0.35, 2.5);
			w2 = math::max(cur_wz[k] * ratio, 0.004);
			shift2 = 0.0;
		}

		if (pin_ends && sel.kind != ALL)
		{
			double dist_end = math::min(t_knot, 1.0 - t_knot);
			double pin_w = turn_smoothstep(0.0, 0.12, dist_end);
			w1 = math::max(cur_wx[k] + (w1 - cur_wx[k]) * pin_w, 0.004);
			w2 = math::max(cur_wz[k] + (w2 - cur_wz[k]) * pin_w, 0.004);
			shift2 *= pin_w;
		}

		knots[k] = {
			.t = t_knot,
			.w1 = w1,
			.w2 = w2,
			.shift1 = 0.0,
			.shift2 = shift2,
		};
	}

	return op_silhouette(m, knots[..], Axis.Y, SilhouetteMode.TARGET, sel, feather, subdivs, allocator);
}

<*
 Load PNG/JPEG/KTX2 turnaround image files and fit a mesh region's X/Z silhouette to match.

 @param [&in] m : "Source mesh"
 @param sel : "Face selector targeting the region to fit (e.g. `pelvis|abdomen|chest` or `ALL`)"
 @param front_path : "Path to front orthographic turnaround image"
 @param side_path : "Optional path to side orthographic turnaround image (`""` to omit)"
 @param feather : "Boundary feather distance in meters (`[0.0, 0.5]`)"
 @param subdivs : "Linear subdivision passes applied before fitting (`0..3`)"
 @param [&inout] allocator : "Owner allocator for the returned mesh"
 @param pin_ends : "Pin `t = 0` and `t = 1` ends smoothly over 12% of the span when `sel.kind != ALL`"

 @return "Owned fitted mesh preserving watertight 2-manifold topology, tags, UVs, and materials"
 @return? INVALID_SILHOUETTE_ARGS, INVALID_TURNAROUND_IMAGE, TURNAROUND_EMPTY_MASK
*>
fn PolyMesh? op_fit_silhouette_files(
	PolyMesh* m,
	FaceSelector sel,
	String front_path,
	String side_path = "",
	double feather = 0.04,
	int subdivs = 0,
	Allocator allocator = mem,
	bool pin_ends = false)
{
	if (m.verts.len() == 0 || m.faces.len() == 0) return INVALID_SILHOUETTE_ARGS~;
	Allocator dec_alloc = allocator == tmem ? mem : allocator;

	tex::TexImage front_img = load_turnaround_image(front_path, dec_alloc)!;
	defer front_img.free();

	if (side_path.len == 0)
	{
		return op_fit_silhouette_rgba(
			m, sel,
			front_img.rgba, front_img.width, front_img.height,
			{}, 0, 0, feather, subdivs, allocator, pin_ends);
	}

	tex::TexImage side_img = load_turnaround_image(side_path, dec_alloc)!;
	defer side_img.free();

	return op_fit_silhouette_rgba(
		m, sel,
		front_img.rgba, front_img.width, front_img.height,
		side_img.rgba, side_img.width, side_img.height,
		feather, subdivs, allocator, pin_ends);
}

struct TurnCsrGraph @local
{
	sz[] adj_off;
	uint[] adj;
	double[] adj_len;
	uint[] deg;
	bool[] is_boundary;
}

struct TurnHeapNode @local
{
	double dist;
	uint vert;
}

fn ulong turn_edge_key(uint a, uint b) @local @inline
{
	uint lo = a < b ? a : b;
	uint hi = a < b ? b : a;
	return ((ulong)lo << 32) | (ulong)hi;
}

fn void turn_heap_push(List {TurnHeapNode}* heap, TurnHeapNode node) @local
{
	sz idx = heap.len();
	heap.push(node);
	while (idx > 0)
	{
		sz parent = (idx - 1) / 2;
		if ((*heap)[parent].dist <= (*heap)[idx].dist) break;
		TurnHeapNode tmp = (*heap)[parent];
		(*heap)[parent] = (*heap)[idx];
		(*heap)[idx] = tmp;
		idx = parent;
	}
}

fn TurnHeapNode turn_heap_pop(List {TurnHeapNode}* heap) @local
{
	TurnHeapNode top = (*heap)[0];
	sz last = heap.len() - 1;
	(*heap)[0] = (*heap)[last];
	(void)heap.pop();
	sz idx = 0;
	while (true)
	{
		sz left = idx * 2 + 1;
		sz right = left + 1;
		sz smallest = idx;
		if (left < last && (*heap)[left].dist < (*heap)[smallest].dist) smallest = left;
		if (right < last && (*heap)[right].dist < (*heap)[smallest].dist) smallest = right;
		if (smallest == idx) break;
		TurnHeapNode tmp = (*heap)[idx];
		(*heap)[idx] = (*heap)[smallest];
		(*heap)[smallest] = tmp;
		idx = smallest;
	}
	return top;
}

// Build flat 1-ring CSR adjacency graph and boundary vertex flags in `tmem`.
fn TurnCsrGraph turn_build_csr_graph(PolyMesh* m) @local
{
	sz nv = m.verts.len();
	HashMap {ulong, uint} edge_counts;
	edge_counts.tinit(m.face_verts.len() + 16);
	List {uint[2]} unique_edges;
	unique_edges.tinit(m.face_verts.len() / 2 + 16);

	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		uint[] loop = m.face_indices(fi);
		if (loop.len < 2) continue;
		for (sz k = 0; k < loop.len; k++)
		{
			uint v0 = loop[k];
			uint v1 = loop[(k + 1) % loop.len];
			if (v0 == v1) continue;
			uint lo = v0 < v1 ? v0 : v1;
			uint hi = v0 < v1 ? v1 : v0;
			ulong key = turn_edge_key(lo, hi);
			if (try c = edge_counts[key])
			{
				edge_counts[key] = c + 1;
			}
			else
			{
				edge_counts[key] = 1;
				unique_edges.push({ lo, hi });
			}
		}
	}

	bool[] is_boundary = alloc::new_array(tmem, bool, nv);
	uint[] deg = alloc::new_array(tmem, uint, nv);
	foreach (e : unique_edges)
	{
		if ((edge_counts[turn_edge_key(e[0], e[1])] ?? 0) == 1)
		{
			is_boundary[e[0]] = true;
			is_boundary[e[1]] = true;
		}
		deg[e[0]]++;
		deg[e[1]]++;
	}

	sz[] adj_off = alloc::new_array(tmem, sz, nv + 1);
	sz[] adj_cur = alloc::new_array(tmem, sz, nv);
	for (sz vi = 0; vi < nv; vi++)
	{
		adj_off[vi + 1] = adj_off[vi] + (sz)deg[vi];
		adj_cur[vi] = adj_off[vi];
	}

	uint[] adj = alloc::new_array(tmem, uint, adj_off[nv]);
	double[] adj_len = alloc::new_array(tmem, double, adj_off[nv]);
	foreach (e : unique_edges)
	{
		uint a = e[0];
		uint b = e[1];
		Vec3d d = m.verts[b] - m.verts[a];
		double len = math::sqrt(d.dot(d));
		sz ia = adj_cur[a]++;
		sz ib = adj_cur[b]++;
		adj[ia] = b;
		adj_len[ia] = len;
		adj[ib] = a;
		adj_len[ib] = len;
	}

	return {
		.adj_off = adj_off,
		.adj = adj,
		.adj_len = adj_len,
		.deg = deg,
		.is_boundary = is_boundary,
	};
}

fn void turn_compute_feather_weights(
	PolyMesh* m,
	bool[] is_sel_vert,
	double feather,
	double[] out_weights) @local => @pool()
{
	sz nv = m.verts.len();
	bool any_unsel = false;
	for (sz vi = 0; vi < nv; vi++)
	{
		if (is_sel_vert[vi])
		{
			out_weights[vi] = 1.0;
		}
		else
		{
			out_weights[vi] = 0.0;
			any_unsel = true;
		}
	}
	if (!any_unsel || feather <= 1e-9) return;

	TurnCsrGraph g = turn_build_csr_graph(m);
	double[] dist = alloc::new_array(tmem, double, nv);
	List {TurnHeapNode} heap;
	heap.tinit(nv / 4 + 16);

	for (sz vi = 0; vi < nv; vi++)
	{
		if (is_sel_vert[vi])
		{
			dist[vi] = 0.0;
			bool touches_unsel = false;
			for (sz j = g.adj_off[vi]; j < g.adj_off[vi + 1]; j++)
			{
				if (!is_sel_vert[g.adj[j]])
				{
					touches_unsel = true;
					break;
				}
			}
			if (touches_unsel) turn_heap_push(&heap, { .dist = 0.0, .vert = (uint)vi });
		}
		else
		{
			dist[vi] = double::max;
		}
	}

	while (heap.len() > 0)
	{
		TurnHeapNode cur = turn_heap_pop(&heap);
		if (cur.dist > dist[cur.vert]) continue;
		for (sz j = g.adj_off[cur.vert]; j < g.adj_off[cur.vert + 1]; j++)
		{
			uint nb = g.adj[j];
			if (is_sel_vert[nb]) continue;
			double nd = cur.dist + g.adj_len[j];
			if (nd < feather && nd < dist[nb])
			{
				dist[nb] = nd;
				turn_heap_push(&heap, { .dist = nd, .vert = nb });
			}
		}
	}

	for (sz vi = 0; vi < nv; vi++)
	{
		if (!is_sel_vert[vi] && dist[vi] < feather)
		{
			out_weights[vi] = 1.0 - turn_smoothstep(0.0, feather, dist[vi]);
		}
	}
}

fn void turn_taubin_smooth_inplace(
	PolyMesh* m,
	double[] weights,
	int iters,
	double lambda_v,
	double mu_v,
	bool mirror_x) @local => @pool()
{
	sz nv = m.verts.len();
	if (nv == 0 || m.faces.len() == 0 || iters <= 0) return;

	TurnCsrGraph g = turn_build_csr_graph(m);
	bool[] is_x0 = alloc::new_array(tmem, bool, nv);
	if (mirror_x)
	{
		for (sz vi = 0; vi < nv; vi++)
		{
			if (math::abs(m.verts[vi].x) <= 1e-7) is_x0[vi] = true;
		}
	}

	Vec3d[] cur = alloc::new_array(tmem, Vec3d, nv);
	Vec3d[] nxt = alloc::new_array(tmem, Vec3d, nv);
	cur[..] = m.verts.array_view()[..];

	double[2] factors = { lambda_v, mu_v };
	for (int it = 0; it < iters; it++)
	{
		foreach (f : factors)
		{
			for (sz vi = 0; vi < nv; vi++)
			{
				double w = weights[vi];
				uint d = g.deg[vi];
				if (w <= 0.0 || g.is_boundary[vi] || d == 0)
				{
					nxt[vi] = cur[vi];
					continue;
				}
				Vec3d nb_sum = { 0.0, 0.0, 0.0 };
				for (sz j = g.adj_off[vi]; j < g.adj_off[vi + 1]; j++)
				{
					nb_sum += cur[g.adj[j]];
				}
				Vec3d lap = nb_sum / (double)d - cur[vi];
				Vec3d p = cur[vi] + lap * (f * w);
				if (mirror_x && is_x0[vi]) p.x = 0.0;
				nxt[vi] = p;
			}
			Vec3d[] tmp = cur;
			cur = nxt;
			nxt = tmp;
		}
	}

	m.verts.array_view()[..] = cur[..];
}

fn uint turn_uf_find(uint[] parent, uint x) @local
{
	uint root = x;
	while (parent[root] != root) root = parent[root];
	while (parent[x] != root)
	{
		uint next = parent[x];
		parent[x] = root;
		x = next;
	}
	return root;
}

fn bool turn_jacobi_axis(double[3][3] cov, Vec3d* out_axis) @local
{
	double[3][3] a = cov;
	double[3][3] v = {
		{ 1.0, 0.0, 0.0 },
		{ 0.0, 1.0, 0.0 },
		{ 0.0, 0.0, 1.0 },
	};
	const int[3] PAIR_P = { 0, 0, 1 };
	const int[3] PAIR_Q = { 1, 2, 2 };

	for (int sweep = 0; sweep < 20; sweep++)
	{
		for (int pair = 0; pair < 3; pair++)
		{
			int p = PAIR_P[pair];
			int q = PAIR_Q[pair];
			double g = a[p][q];
			if (math::abs(g) <= 1e-24) continue;
			double tau = (a[q][q] - a[p][p]) / (2.0 * g);
			double t = tau >= 0.0
				? 1.0 / (tau + math::sqrt(1.0 + tau * tau))
				: -1.0 / (-tau + math::sqrt(1.0 + tau * tau));
			double c = 1.0 / math::sqrt(1.0 + t * t);
			double s = t * c;
			a[p][p] -= t * g;
			a[q][q] += t * g;
			a[p][q] = 0.0;
			a[q][p] = 0.0;
			for (int r = 0; r < 3; r++)
			{
				if (r == p || r == q) continue;
				double arp = a[r][p];
				double arq = a[r][q];
				a[r][p] = c * arp - s * arq;
				a[p][r] = a[r][p];
				a[r][q] = s * arp + c * arq;
				a[q][r] = a[r][q];
			}
			for (int r = 0; r < 3; r++)
			{
				double vrp = v[r][p];
				double vrq = v[r][q];
				v[r][p] = c * vrp - s * vrq;
				v[r][q] = s * vrp + c * vrq;
			}
		}
	}

	int best = 0;
	if (a[1][1] > a[best][best]) best = 1;
	if (a[2][2] > a[best][best]) best = 2;
	if (a[best][best] <= 1e-18) return false;
	Vec3d axis = kmath::vec3d_safe_norm({ v[0][best], v[1][best], v[2][best] });
	if (axis.dot(axis) <= 0.5) return false;
	*out_axis = axis;
	return true;
}

fn Vec3d turn_eval_limb_center(Vec3d[] centers, int cid, sz center_n, double sk) @local @inline
{
	double fidx_c = sk * (double)(center_n - 1);
	sz kc0 = (sz)math::floor(fidx_c);
	if (kc0 >= center_n - 1) kc0 = center_n - 2;
	double ac = fidx_c - (double)kc0;
	sz base = (sz)cid * center_n;
	return centers[base + kc0] + (centers[base + kc0 + 1] - centers[base + kc0]) * ac;
}

// Measure average proximal-to-distal cross-section diameters matching `op_limb_profile(..., mode = TARGET)`.
fn bool turn_measure_limb_diameters(
	PolyMesh* m,
	FaceSelector sel,
	sz out_knots,
	double[] out_up,
	double[] out_fwd) @local => @pool()
{
	List {sz} sel_faces = select_faces(m, sel, tmem);
	if (sel_faces.len() == 0) return false;

	sz nv = m.verts.len();
	bool[] is_sel_vert = alloc::new_array(tmem, bool, nv);
	uint[] uf_parent = alloc::new_array(tmem, uint, nv);
	for (sz vi = 0; vi < nv; vi++) uf_parent[vi] = (uint)vi;

	foreach (fi : sel_faces)
	{
		uint[] loop = m.face_indices(fi);
		if (loop.len == 0) continue;
		uint r0 = turn_uf_find(uf_parent, loop[0]);
		is_sel_vert[loop[0]] = true;
		for (sz k = 1; k < loop.len; k++)
		{
			is_sel_vert[loop[k]] = true;
			uint rk = turn_uf_find(uf_parent, loop[k]);
			if (rk != r0) uf_parent[rk] = r0;
		}
	}

	int[] vert_comp = alloc::new_array(tmem, int, nv);
	foreach (&vc : vert_comp) *vc = -1;
	HashMap {uint, int} root_to_comp;
	root_to_comp.tinit(16);
	int comp_count = 0;

	for (sz vi = 0; vi < nv; vi++)
	{
		if (!is_sel_vert[vi]) continue;
		uint root = turn_uf_find(uf_parent, (uint)vi);
		if (try cid = root_to_comp[root])
		{
			vert_comp[vi] = cid;
		}
		else
		{
			int cid = comp_count++;
			root_to_comp[root] = cid;
			vert_comp[vi] = cid;
		}
	}
	if (comp_count == 0) return false;

	Vec3d[] means = alloc::new_array(tmem, Vec3d, comp_count);
	sz[] vcounts = alloc::new_array(tmem, sz, comp_count);
	for (sz vi = 0; vi < nv; vi++)
	{
		int cid = vert_comp[vi];
		if (cid < 0) continue;
		means[cid] += m.verts[vi];
		vcounts[cid]++;
	}
	for (int cid = 0; cid < comp_count; cid++)
	{
		if (vcounts[cid] == 0) return false;
		means[cid] /= (double)vcounts[cid];
	}

	double[3][3][] covs = alloc::new_array(tmem, double[3][3], comp_count);
	for (sz vi = 0; vi < nv; vi++)
	{
		int cid = vert_comp[vi];
		if (cid < 0) continue;
		Vec3d d = m.verts[vi] - means[cid];
		covs[cid][0][0] += d.x * d.x;
		covs[cid][0][1] += d.x * d.y;
		covs[cid][0][2] += d.x * d.z;
		covs[cid][1][1] += d.y * d.y;
		covs[cid][1][2] += d.y * d.z;
		covs[cid][2][2] += d.z * d.z;
	}

	Vec3d[] d_limb = alloc::new_array(tmem, Vec3d, comp_count);
	Vec3d[] u_up = alloc::new_array(tmem, Vec3d, comp_count);
	Vec3d[] u_fwd = alloc::new_array(tmem, Vec3d, comp_count);
	double[] s_min = alloc::new_array(tmem, double, comp_count);
	double[] span = alloc::new_array(tmem, double, comp_count);

	for (int cid = 0; cid < comp_count; cid++)
	{
		covs[cid][1][0] = covs[cid][0][1];
		covs[cid][2][0] = covs[cid][0][2];
		covs[cid][2][1] = covs[cid][1][2];

		Vec3d dl;
		if (!turn_jacobi_axis(covs[cid], &dl)) return false;
		Vec3d mu = means[cid];
		bool is_arm = math::abs(dl.x) > 0.45;
		if (is_arm)
		{
			if (mu.x >= 0.0 ? (dl.x < 0.0) : (dl.x > 0.0)) dl = -dl;
		}
		else if (dl.y > 0.0)
		{
			dl = -dl;
		}

		Vec3d uf;
		Vec3d uu;
		if (math::abs(dl.z) < 0.9)
		{
			uf = kmath::vec3d_safe_norm((Vec3d){ 0.0, 0.0, 1.0 } - dl * dl.z);
			uu = kmath::vec3d_safe_norm(uf.cross(dl));
			if (is_arm)
			{
				if (uu.y < 0.0) uu = -uu;
			}
			else
			{
				if (mu.x >= 0.0 ? (uu.x < 0.0) : (uu.x > 0.0)) uu = -uu;
			}
		}
		else
		{
			uu = kmath::vec3d_safe_norm((Vec3d){ 0.0, 1.0, 0.0 } - dl * dl.y);
			uf = kmath::vec3d_safe_norm(dl.cross(uu));
		}

		d_limb[cid] = dl;
		u_up[cid] = uu;
		u_fwd[cid] = uf;
		s_min[cid] = double::max;
		span[cid] = -double::max;
	}

	for (sz vi = 0; vi < nv; vi++)
	{
		int cid = vert_comp[vi];
		if (cid < 0) continue;
		double s = m.verts[vi].dot(d_limb[cid]);
		if (s < s_min[cid]) s_min[cid] = s;
		if (s > span[cid]) span[cid] = s;
	}
	for (int cid = 0; cid < comp_count; cid++)
	{
		span[cid] -= s_min[cid];
		if (span[cid] <= 1e-6) return false;
	}

	const sz CENTER_N = 17;
	double[] slice_wsum = alloc::new_array(tmem, double, (sz)comp_count * CENTER_N);
	Vec3d[] slice_psum = alloc::new_array(tmem, Vec3d, (sz)comp_count * CENTER_N);
	const double INV_2SIG2 = 1.0 / (2.0 * 0.075 * 0.075);

	for (sz vi = 0; vi < nv; vi++)
	{
		int cid = vert_comp[vi];
		if (cid < 0) continue;
		Vec3d v = m.verts[vi];
		double tv = (v.dot(d_limb[cid]) - s_min[cid]) / span[cid];
		sz base = (sz)cid * CENTER_N;
		for (sz k = 0; k < CENTER_N; k++)
		{
			double dt = tv - (double)k / (double)(CENTER_N - 1);
			double w = math::exp(-(dt * dt) * INV_2SIG2);
			slice_wsum[base + k] += w;
			slice_psum[base + k] += v * w;
		}
	}

	Vec3d[] centers = alloc::new_array(tmem, Vec3d, (sz)comp_count * CENTER_N);
	for (int cid = 0; cid < comp_count; cid++)
	{
		sz base = (sz)cid * CENTER_N;
		for (sz k = 0; k < CENTER_N; k++)
		{
			double ws = slice_wsum[base + k];
			centers[base + k] = ws > 1e-30 ? slice_psum[base + k] / ws : means[cid];
		}
	}

	const sz SPAN_N = 65;
	sz n_tot = (sz)comp_count * SPAN_N;
	double[] min_u = alloc::new_array(tmem, double, n_tot);
	double[] max_u = alloc::new_array(tmem, double, n_tot);
	double[] min_f = alloc::new_array(tmem, double, n_tot);
	double[] max_f = alloc::new_array(tmem, double, n_tot);
	int[] hit_cnt = alloc::new_array(tmem, int, n_tot);
	for (sz i = 0; i < n_tot; i++)
	{
		min_u[i] = double::max;
		max_u[i] = -double::max;
		min_f[i] = double::max;
		max_f[i] = -double::max;
	}

	for (sz vi = 0; vi < nv; vi++)
	{
		int cid = vert_comp[vi];
		if (cid < 0) continue;
		Vec3d v = m.verts[vi];
		double tv = math::clamp((v.dot(d_limb[cid]) - s_min[cid]) / span[cid], 0.0, 1.0);
		sz k = (sz)math::round(tv * (double)(SPAN_N - 1));
		double sk = (double)k / (double)(SPAN_N - 1);
		if (math::abs(tv - sk) <= 1e-5)
		{
			Vec3d cen = turn_eval_limb_center(centers, cid, CENTER_N, sk);
			Vec3d rel = v - cen;
			double pu = rel.dot(u_up[cid]);
			double pf = rel.dot(u_fwd[cid]);
			sz idx = (sz)cid * SPAN_N + k;
			hit_cnt[idx]++;
			if (pu < min_u[idx]) min_u[idx] = pu;
			if (pu > max_u[idx]) max_u[idx] = pu;
			if (pf < min_f[idx]) min_f[idx] = pf;
			if (pf > max_f[idx]) max_f[idx] = pf;
		}
	}

	foreach (fi : sel_faces)
	{
		uint[] loop = m.face_indices(fi);
		if (loop.len < 2) continue;
		int cid = vert_comp[loop[0]];
		if (cid < 0) continue;
		for (sz i = 0; i < loop.len; i++)
		{
			Vec3d va = m.verts[loop[i]];
			Vec3d vb = m.verts[loop[(i + 1) % loop.len]];
			double ta = (va.dot(d_limb[cid]) - s_min[cid]) / span[cid];
			double tb = (vb.dot(d_limb[cid]) - s_min[cid]) / span[cid];
			if (math::abs(tb - ta) <= 1e-9) continue;

			double t_lo = math::min(ta, tb);
			double t_hi = math::max(ta, tb);
			sz k0 = (sz)math::max((long)math::ceil((t_lo - 1e-9) * (double)(SPAN_N - 1)), (long)0);
			sz k1 = (sz)math::min((long)math::floor((t_hi + 1e-9) * (double)(SPAN_N - 1)), (long)(SPAN_N - 1));

			for (sz k = k0; k <= k1; k++)
			{
				double sk = (double)k / (double)(SPAN_N - 1);
				double alpha = math::clamp((sk - ta) / (tb - ta), 0.0, 1.0);
				Vec3d v_hit = va + (vb - va) * alpha;
				Vec3d cen = turn_eval_limb_center(centers, cid, CENTER_N, sk);
				Vec3d rel = v_hit - cen;
				double pu = rel.dot(u_up[cid]);
				double pf = rel.dot(u_fwd[cid]);
				sz idx = (sz)cid * SPAN_N + k;
				hit_cnt[idx]++;
				if (pu < min_u[idx]) min_u[idx] = pu;
				if (pu > max_u[idx]) max_u[idx] = pu;
				if (pf < min_f[idx]) min_f[idx] = pf;
				if (pf > max_f[idx]) max_f[idx] = pf;
			}
		}
	}

	double[] acc_up = alloc::new_array(tmem, double, out_knots);
	double[] acc_fwd = alloc::new_array(tmem, double, out_knots);
	double[] sp_up = alloc::new_array(tmem, double, SPAN_N);
	double[] sp_fwd = alloc::new_array(tmem, double, SPAN_N);
	bool[] has_hit = alloc::new_array(tmem, bool, SPAN_N);

	for (int cid = 0; cid < comp_count; cid++)
	{
		sz base = (sz)cid * SPAN_N;
		double sum_u = 0.0;
		double sum_f = 0.0;
		sz valid_n = 0;
		for (sz k = 0; k < SPAN_N; k++)
		{
			has_hit[k] = false;
			sz idx = base + k;
			if (hit_cnt[idx] >= 4)
			{
				double su = max_u[idx] - min_u[idx];
				double sf = max_f[idx] - min_f[idx];
				if (su > 1e-4 && sf > 1e-4)
				{
					sp_up[k] = su;
					sp_fwd[k] = sf;
					has_hit[k] = true;
					if (k >= 3 && k + 3 < SPAN_N)
					{
						sum_u += su;
						sum_f += sf;
						valid_n++;
					}
				}
			}
		}
		if (valid_n == 0)
		{
			for (sz k = 0; k < SPAN_N; k++)
			{
				sz idx = base + k;
				if (hit_cnt[idx] >= 2 && max_u[idx] - min_u[idx] > 1e-4 && max_f[idx] - min_f[idx] > 1e-4)
				{
					sp_up[k] = max_u[idx] - min_u[idx];
					sp_fwd[k] = max_f[idx] - min_f[idx];
					has_hit[k] = true;
					sum_u += sp_up[k];
					sum_f += sp_fwd[k];
					valid_n++;
				}
			}
		}
		if (valid_n == 0)
		{
			for (sz k = 0; k < out_knots; k++)
			{
				acc_up[k] += 0.06;
				acc_fwd[k] += 0.06;
			}
			continue;
		}
		double ref_u = sum_u / (double)valid_n;
		double ref_f = sum_f / (double)valid_n;
		for (sz k = 0; k < SPAN_N; k++)
		{
			if (has_hit[k] && (sp_up[k] < ref_u * 0.16 || sp_fwd[k] < ref_f * 0.16)) has_hit[k] = false;
		}
		for (sz k = 0; k < SPAN_N; k++)
		{
			if (has_hit[k]) continue;
			sz prev = k;
			while (prev > 0 && !has_hit[prev]) prev--;
			sz next = k;
			while (next + 1 < SPAN_N && !has_hit[next]) next++;
			if (has_hit[prev] && has_hit[next])
			{
				double u = next > prev ? (double)(k - prev) / (double)(next - prev) : 0.0;
				sp_up[k] = sp_up[prev] + (sp_up[next] - sp_up[prev]) * u;
				sp_fwd[k] = sp_fwd[prev] + (sp_fwd[next] - sp_fwd[prev]) * u;
			}
			else
			{
				sz src_k = has_hit[prev] ? prev : next;
				sp_up[k] = has_hit[src_k] ? sp_up[src_k] : ref_u;
				sp_fwd[k] = has_hit[src_k] ? sp_fwd[src_k] : ref_f;
			}
		}
		for (sz k = 0; k < out_knots; k++)
		{
			double tk = out_knots > 1 ? (double)k / (double)(out_knots - 1) : 0.0;
			acc_up[k] += sample_profile_slice(sp_up, tk);
			acc_fwd[k] += sample_profile_slice(sp_fwd, tk);
		}
	}

	for (sz k = 0; k < out_knots; k++)
	{
		out_up[k] = acc_up[k] / (double)comp_count;
		out_fwd[k] = acc_fwd[k] / (double)comp_count;
	}
	return true;
}

fn void mark_selector_verts(PolyMesh* m, FaceSelector sel, bool[] out_mask) @local => @pool()
{
	List {sz} faces = select_faces(m, sel, tmem);
	foreach (fi : faces)
	{
		foreach (vi : m.face_indices(fi)) out_mask[vi] = true;
	}
}

fn PolyMesh? trace_stage_torso(
	PolyMesh* cur,
	TurnaroundAnalysis* a,
	double strength,
	Allocator allocator) @local => @pool()
{
	FaceSelector? sel_opt = make_tag_selector("pelvis|abdomen|chest");
	if (catch sel_opt) return cur.clone(allocator);
	FaceSelector sel_torso = sel_opt;

	Aabb3d full_box = cur.aabb();
	Aabb3d sel_box = region_aabb(cur, sel_torso);
	if (!full_box.valid || !sel_box.valid || sel_box.size().y <= 1e-6) return cur.clone(allocator);

	const sz KNOTS = 17;
	double[KNOTS] cur_wx;
	double[KNOTS] cur_wz;
	double[KNOTS] cur_cz;
	measure_mesh_y_slices(cur, sel_torso, KNOTS, cur_wx[..], cur_wz[..], cur_cz[..]);

	double char_y_min = full_box.min.y;
	double char_h = math::max(full_box.size().y, 1e-6);
	double sel_y_min = sel_box.min.y;
	double sel_h = sel_box.size().y;

	double sel_t_min = (sel_y_min - char_y_min) / char_h;
	double sel_t_max = (sel_box.max.y - char_y_min) / char_h;
	double torso_span_t = math::max(a.shoulder_t - a.crotch_t, 0.05);
	double overlap = math::min(sel_t_max, a.shoulder_t) - math::max(sel_t_min, a.crotch_t);
	bool use_body_t = overlap > 0.5 * torso_span_t;

	SilhouettePoint[KNOTS] knots;
	for (sz k = 0; k < KNOTS; k++)
	{
		double t_knot = (double)k / (double)(KNOTS - 1);
		double y_m = sel_y_min + t_knot * sel_h;
		double t_body = math::clamp((y_m - char_y_min) / char_h, 0.0, 1.0);
		double u_torso = use_body_t
			? math::clamp((t_body - a.crotch_t) / torso_span_t, 0.0, 1.0)
			: math::clamp(t_knot / 0.94, 0.0, 1.0);

		double ref_w = math::max(sample_profile_65(&a.torso_w, u_torso), 0.004);
		ref_w = math::clamp(ref_w, cur_wx[k] * 0.55, cur_wx[k] * 1.85);

		double ref_d;
		double ref_shift2;
		if (a.has_side)
		{
			ref_d = math::max(sample_profile_65(&a.torso_d, u_torso), 0.004);
			ref_d = math::clamp(ref_d, cur_wz[k] * 0.55, cur_wz[k] * 1.85);
			ref_shift2 = math::clamp(sample_profile_65(&a.torso_cz, u_torso) - cur_cz[k], -0.12 * char_h, 0.12 * char_h);
		}
		else
		{
			double ratio = math::clamp(ref_w / math::max(cur_wx[k], 1e-4), 0.55, 1.85);
			ref_d = math::max(cur_wz[k] * ratio, 0.004);
			ref_shift2 = 0.0;
		}

		double w1 = math::max(cur_wx[k] + (ref_w - cur_wx[k]) * strength, 0.004);
		double w2 = math::max(cur_wz[k] + (ref_d - cur_wz[k]) * strength, 0.004);
		double shift2 = ref_shift2 * strength;

		// Pin outer 12% ends smoothly toward the mesh's own cross-sections to avoid neck/hip steps.
		double pin_w = turn_smoothstep(0.0, 0.12, math::min(t_knot, 1.0 - t_knot));
		w1 = math::max(cur_wx[k] + (w1 - cur_wx[k]) * pin_w, 0.004);
		w2 = math::max(cur_wz[k] + (w2 - cur_wz[k]) * pin_w, 0.004);
		shift2 *= pin_w;

		knots[k] = {
			.t = t_knot,
			.w1 = w1,
			.w2 = w2,
			.shift1 = 0.0,
			.shift2 = shift2,
		};
	}

	return op_silhouette(cur, knots[..], Axis.Y, SilhouetteMode.TARGET, sel_torso, feather: 0.075, subdivs: 0, allocator: allocator);
}

fn PolyMesh? trace_stage_legs(
	PolyMesh* cur,
	TurnaroundAnalysis* a,
	double char_h,
	double strength,
	Allocator allocator) @local => @pool()
{
	FaceSelector? sel_legs_opt = make_tag_selector("thigh|shin");
	if (catch sel_legs_opt) return cur.clone(allocator);
	FaceSelector sel_legs = sel_legs_opt;

	const sz KNOTS = 17;
	double[KNOTS] cur_up;
	double[KNOTS] cur_fwd;
	if (!turn_measure_limb_diameters(cur, sel_legs, KNOTS, cur_up[..], cur_fwd[..]))
	{
		return cur.clone(allocator);
	}

	LimbProfilePoint[KNOTS] lknots;
	for (sz k = 0; k < KNOTS; k++)
	{
		double t_k = (double)k / (double)(KNOTS - 1);
		double ref_up = sample_profile_slice(a.leg_diam_m[..], t_k);
		double ref_fwd = sample_profile_slice(a.leg_depth_m[..], t_k);
		double raw_up = cur_up[k] + (ref_up - cur_up[k]) * strength;
		double raw_fwd = cur_fwd[k] + (ref_fwd - cur_fwd[k]) * strength;
		lknots[k] = {
			.t = t_k,
			.r_up = math::max(math::clamp(raw_up, cur_up[k] * 0.65, cur_up[k] * 1.65), 0.005),
			.r_fwd = math::max(math::clamp(raw_fwd, cur_fwd[k] * 0.65, cur_fwd[k] * 1.65), 0.005),
			.bow_up = 0.0,
			.bow_fwd = 0.0,
		};
	}

	PolyMesh out = op_limb_profile(
		cur, lknots[..], sel_legs,
		mirror_x: true, feather: 0.05, subdivs: 0,
		allocator: allocator, mode: SilhouetteMode.TARGET)!;
	defer catch out.free();

	sz nv = out.verts.len();
	bool[] is_leg_vert = alloc::new_array(tmem, bool, nv);
	bool[] is_foot_vert = alloc::new_array(tmem, bool, nv);
	mark_selector_verts(&out, sel_legs, is_leg_vert);
	if (try sel_foot = make_tag_selector("foot"))
	{
		mark_selector_verts(&out, sel_foot, is_foot_vert);
	}

	double y_hip = -double::max;
	double y_ank = double::max;
	double min_medial_foot_x = double::max;
	for (sz vi = 0; vi < nv; vi++)
	{
		Vec3d v = out.verts[vi];
		if (is_leg_vert[vi])
		{
			if (v.y > y_hip) y_hip = v.y;
			if (v.y < y_ank) y_ank = v.y;
		}
		if (is_foot_vert[vi] && math::abs(v.x) > 1e-5)
		{
			double ax = math::abs(v.x);
			if (ax < min_medial_foot_x) min_medial_foot_x = ax;
		}
	}
	if (y_hip <= y_ank + 1e-5) return out;
	double span_y = y_hip - y_ank;

	// Measure current single-leg medial X centerline cleanly across thigh and shin.
	double[KNOTS] wsum;
	double[KNOTS] xsum;
	const double INV_2SIG2 = 1.0 / (2.0 * 0.045 * 0.045);
	for (sz vi = 0; vi < nv; vi++)
	{
		if (!is_leg_vert[vi]) continue;
		Vec3d v = out.verts[vi];
		double tv = math::clamp((y_hip - v.y) / span_y, 0.0, 1.0);
		double ax = math::abs(v.x);
		for (sz k = 0; k < KNOTS; k++)
		{
			double dt = tv - (double)k / (double)(KNOTS - 1);
			double w = math::exp(-(dt * dt) * INV_2SIG2);
			wsum[k] += w;
			xsum[k] += ax * w;
		}
	}

	double[KNOTS] dx_knots;
	double[KNOTS] min_ax_band;
	for (sz k = 0; k < KNOTS; k++) min_ax_band[k] = double::max;
	for (sz vi = 0; vi < nv; vi++)
	{
		if (!is_leg_vert[vi]) continue;
		Vec3d v = out.verts[vi];
		double tv = math::clamp((y_hip - v.y) / span_y, 0.0, 1.0);
		sz k = (sz)math::round(tv * (double)(KNOTS - 1));
		double ax = math::abs(v.x);
		if (ax > 1e-5 && ax < min_ax_band[k]) min_ax_band[k] = ax;
	}

	for (sz k = 0; k < KNOTS; k++)
	{
		double t_k = (double)k / (double)(KNOTS - 1);
		double cur_cx = wsum[k] > 1e-20 ? xsum[k] / wsum[k] : 0.08;
		double ref_cx = sample_profile_slice(a.leg_cx_m[..], t_k);
		double raw_dx = math::clamp((ref_cx - cur_cx) * strength, -0.14 * char_h, 0.14 * char_h);
		double ramp = turn_smoothstep(0.03, 0.55, t_k);
		double dx = raw_dx * ramp;
		if (dx < 0.0)
		{
			double min_ax = min_ax_band[k] < double::max * 0.5 ? min_ax_band[k] : cur_cx * 0.5;
			if (k >= KNOTS - 2 && min_medial_foot_x < double::max * 0.5)
			{
				min_ax = math::min(min_ax, min_medial_foot_x);
			}
			double min_dx = -(math::max(0.0, min_ax - 0.004));
			if (dx < min_dx) dx = min_dx;
		}
		dx_knots[k] = dx;
	}

	double dx_ankle = dx_knots[KNOTS - 1];
	for (sz vi = 0; vi < nv; vi++)
	{
		Vec3d v = out.verts[vi];
		if (math::abs(v.x) <= 1e-7) continue;
		double sign = v.x >= 0.0 ? 1.0 : -1.0;
		if (is_foot_vert[vi] && !is_leg_vert[vi])
		{
			out.verts[vi].x = v.x + sign * dx_ankle;
		}
		else if (is_leg_vert[vi])
		{
			double tv = math::clamp((y_hip - v.y) / span_y, 0.0, 1.0);
			double dx = is_foot_vert[vi] ? dx_ankle : sample_profile_slice(dx_knots[..], tv);
			out.verts[vi].x = v.x + sign * dx;
		}
	}

	return out;
}

fn PolyMesh? trace_stage_arms(
	PolyMesh* cur,
	TurnaroundAnalysis* a,
	double char_h,
	double strength,
	Allocator allocator) @local => @pool()
{
	FaceSelector? sel_arms_opt = make_tag_selector("upper_arm|forearm");
	if (catch sel_arms_opt) return cur.clone(allocator);
	FaceSelector sel_arms = sel_arms_opt;

	const sz KNOTS = 17;
	double[KNOTS] cur_up;
	double[KNOTS] cur_fwd;
	if (!turn_measure_limb_diameters(cur, sel_arms, KNOTS, cur_up[..], cur_fwd[..]))
	{
		return cur.clone(allocator);
	}

	LimbProfilePoint[KNOTS] aknots;
	for (sz k = 0; k < KNOTS; k++)
	{
		double t_k = (double)k / (double)(KNOTS - 1);
		double ref_up = sample_profile_slice(a.arm_diam_m[..], t_k);
		double raw_up = cur_up[k] + (ref_up - cur_up[k]) * strength;
		double r_up = math::max(math::clamp(raw_up, cur_up[k] * 0.70, cur_up[k] * 1.55), 0.005);
		double scale_u = r_up / math::max(cur_up[k], 1e-4);
		double r_fwd = math::max(cur_fwd[k] * scale_u, 0.005);
		aknots[k] = {
			.t = t_k,
			.r_up = r_up,
			.r_fwd = r_fwd,
			.bow_up = 0.0,
			.bow_fwd = 0.0,
		};
	}

	PolyMesh out = op_limb_profile(
		cur, aknots[..], sel_arms,
		mirror_x: true, feather: 0.055, subdivs: 0,
		allocator: allocator, mode: SilhouetteMode.TARGET)!;
	defer catch out.free();

	sz nv = out.verts.len();
	bool[] is_arm_vert = alloc::new_array(tmem, bool, nv);
	bool[] is_hand_vert = alloc::new_array(tmem, bool, nv);
	mark_selector_verts(&out, sel_arms, is_arm_vert);
	if (try sel_hand = make_tag_selector("wrist|palm|thumb|index|middle|ring|pinky"))
	{
		mark_selector_verts(&out, sel_hand, is_hand_vert);
	}

	double x_sh = double::max;
	double x_wr_max = 0.0;
	double seam_sum = 0.0;
	sz seam_cnt = 0;
	for (sz vi = 0; vi < nv; vi++)
	{
		if (!is_arm_vert[vi]) continue;
		double ax = math::abs(out.verts[vi].x);
		if (ax < x_sh) x_sh = ax;
		if (ax > x_wr_max) x_wr_max = ax;
		if (is_hand_vert[vi])
		{
			seam_sum += ax;
			seam_cnt++;
		}
	}
	double x_wr = seam_cnt > 0 ? seam_sum / (double)seam_cnt : x_wr_max;
	if (x_wr <= x_sh + 1e-5) return out;
	double span_x = x_wr - x_sh;

	double[KNOTS] wsum;
	double[KNOTS] ysum;
	const double INV_2SIG2 = 1.0 / (2.0 * 0.05 * 0.05);
	for (sz vi = 0; vi < nv; vi++)
	{
		if (!is_arm_vert[vi]) continue;
		Vec3d v = out.verts[vi];
		double tv = math::clamp((math::abs(v.x) - x_sh) / span_x, 0.0, 1.0);
		for (sz k = 0; k < KNOTS; k++)
		{
			double dt = tv - (double)k / (double)(KNOTS - 1);
			double w = math::exp(-(dt * dt) * INV_2SIG2);
			wsum[k] += w;
			ysum[k] += v.y * w;
		}
	}

	double[KNOTS] dy_knots;
	for (sz k = 0; k < KNOTS; k++)
	{
		double t_k = (double)k / (double)(KNOTS - 1);
		double cur_cy = wsum[k] > 1e-20 ? ysum[k] / wsum[k] : a.arm_cy_m[0];
		double ref_cy = sample_profile_slice(a.arm_cy_m[..], t_k);
		double raw_dy = math::clamp((ref_cy - cur_cy) * strength, -0.09 * char_h, 0.09 * char_h);
		dy_knots[k] = raw_dy * turn_smoothstep(0.05, 0.65, t_k);
	}

	double dy_wrist = dy_knots[KNOTS - 1];
	for (sz vi = 0; vi < nv; vi++)
	{
		if (is_hand_vert[vi])
		{
			out.verts[vi].y += dy_wrist;
		}
		else if (is_arm_vert[vi])
		{
			double tv = math::clamp((math::abs(out.verts[vi].x) - x_sh) / span_x, 0.0, 1.0);
			out.verts[vi].y += sample_profile_slice(dy_knots[..], tv);
		}
	}

	return out;
}

fn void trace_stage_head_inplace(
	PolyMesh* cur,
	TurnaroundAnalysis* a,
	TurnaroundTraceExtra* extra,
	double strength) @local => @pool()
{
	FaceSelector? sel_skin_opt = make_tag_selector("face|scalp|ears|brows|eyelids|nose|lips");
	FaceSelector? sel_skull_opt = make_tag_selector("face|scalp|brows|eyelids|nose|lips");
	if (catch sel_skin_opt) return;
	if (catch sel_skull_opt) return;

	Aabb3d skull_box = region_aabb(cur, sel_skull_opt);
	if (!skull_box.valid || skull_box.size().x <= 1e-4 || skull_box.size().z <= 1e-4) return;

	double cur_hw = skull_box.size().x;
	double cur_hd = skull_box.size().z;
	double ref_hw = extra.head_w_m > 1e-4 ? extra.head_w_m : cur_hw;
	double raw_sx = math::clamp(ref_hw / cur_hw, 0.82, 1.22);
	double scale_x = math::clamp(1.0 + (raw_sx - 1.0) * strength, 0.82, 1.22);

	double scale_z = scale_x;
	if (a.has_side && extra.head_d_m > 1e-4)
	{
		double raw_sz = math::clamp(extra.head_d_m / cur_hd, 0.82, 1.22);
		scale_z = math::clamp(1.0 + (raw_sz - 1.0) * strength, 0.82, 1.22);
	}
	if (math::abs(scale_x - 1.0) <= 1e-6 && math::abs(scale_z - 1.0) <= 1e-6) return;

	sz nv = cur.verts.len();
	bool[] is_skin_vert = alloc::new_array(tmem, bool, nv);
	mark_selector_verts(cur, sel_skin_opt, is_skin_vert);

	double[] weights = alloc::new_array(tmem, double, nv);
	turn_compute_feather_weights(cur, is_skin_vert, 0.04, weights);

	double head_cz = skull_box.center().z;
	for (sz vi = 0; vi < nv; vi++)
	{
		double w = weights[vi];
		if (w <= 0.0) continue;
		Vec3d orig = cur.verts[vi];
		Vec3d target = { orig.x * scale_x, orig.y, head_cz + (orig.z - head_cz) * scale_z };
		cur.verts[vi] = orig + (target - orig) * w;
		if (math::abs(orig.x) <= 1e-7) cur.verts[vi].x = 0.0;
	}

	// Transform 3D eyeballs separately around each socket center with uniform sphere scaling
	// capped at `min(1, scale_x, scale_z)` so eyeballs stay strictly inside eyelid/cheek clearances.
	if (try sel_eyes = make_tag_selector("eye_*"))
	{
		bool[] is_eye_vert = alloc::new_array(tmem, bool, nv);
		mark_selector_verts(cur, sel_eyes, is_eye_vert);
		double s_eye = math::min(1.0, math::min(scale_x, scale_z));

		for (int side = 0; side < 2; side++)
		{
			Aabb3d ebox;
			for (sz vi = 0; vi < nv; vi++)
			{
				if (!is_eye_vert[vi]) continue;
				if (side == 0 ? cur.verts[vi].x >= 0.0 : cur.verts[vi].x < 0.0)
				{
					ebox.expand(cur.verts[vi]);
				}
			}
			if (!ebox.valid) continue;
			Vec3d ec = ebox.center();
			Vec3d ec_new = { ec.x * scale_x, ec.y, head_cz + (ec.z - head_cz) * scale_z };
			for (sz vi = 0; vi < nv; vi++)
			{
				if (!is_eye_vert[vi]) continue;
				if (side == 0 ? cur.verts[vi].x >= 0.0 : cur.verts[vi].x < 0.0)
				{
					cur.verts[vi] = ec_new + (cur.verts[vi] - ec) * s_eye;
				}
			}
		}
	}
}

fn void trace_stage_fair_and_ground(
	PolyMesh* cur,
	double orig_min_y,
	int smooth_iters,
	bool has_anatomy) @local => @pool()
{
	if (smooth_iters > 0)
	{
		sz nv = cur.verts.len();
		double[] weights = alloc::new_array(tmem, double, nv);
		if (has_anatomy)
		{
			bool[] is_smooth = alloc::new_array(tmem, bool, nv);
			bool[] is_frozen = alloc::new_array(tmem, bool, nv);
			if (try sel_sm = make_tag_selector("pelvis|abdomen|chest|neck|upper_arm|forearm|thigh|shin"))
			{
				mark_selector_verts(cur, sel_sm, is_smooth);
			}
			if (try sel_fr = make_tag_selector("face|eyelids|lips|brows|nose|ears|eye_*|palm|thumb|index|middle|ring|pinky|foot|scalp|wrist"))
			{
				mark_selector_verts(cur, sel_fr, is_frozen);
			}
			for (sz vi = 0; vi < nv; vi++)
			{
				if (is_smooth[vi] && !is_frozen[vi]) weights[vi] = 1.0;
			}
		}
		else
		{
			foreach (&w : weights) *w = 1.0;
		}
		turn_taubin_smooth_inplace(cur, weights, smooth_iters, 0.42, -0.44, true);
	}
	op_ground(cur, orig_min_y);
}

<*
 Whole-body smooth turnaround tracer conforming torso, bilateral legs/feet, bilateral arms/hands,
 and head aspect ratios of `m` to orthographic front (and optional side) RGBA8 turnaround sheets.

 Uses endpoint-pinned torso fitting, clamped bilateral limb profiling and centerline X/Y alignment,
 uniform orbital-socket eyeball preservation, and volume-preserving Taubin junction fairing
 (`lambda = 0.42`, `mu = -0.44`) while freezing delicate facial/hand/foot feature regions.
 Untagged meshes fall back gracefully to whole-body `op_fit_silhouette_rgba` plus Taubin smoothing.

 @param [&in] m : "Source mesh (e.g. `humanoid_base`)"
 @param [in] front_rgba : "Front turnaround RGBA8 buffer"
 @param front_w : "Front image width in pixels"
 @param front_h : "Front image height in pixels"
 @param [in] side_rgba : "Optional side turnaround RGBA8 buffer"
 @param side_w : "Side image width in pixels (`0` when no side image)"
 @param side_h : "Side image height in pixels (`0` when no side image)"
 @param strength : "Trace blend strength in `[0.0, 1.5]` (`0.0` returns an exact clone)"
 @param smooth_iters : "Taubin junction fairing passes in `0..12`"
 @param [&inout] allocator : "Owner allocator for the returned mesh"

 @return "Owned traced mesh preserving watertight 2-manifold topology, tags, UVs, and materials"
 @return? INVALID_SILHOUETTE_ARGS, INVALID_TURNAROUND_IMAGE, TURNAROUND_EMPTY_MASK
*>
fn PolyMesh? op_trace_turnaround_rgba(
	PolyMesh* m,
	char[] front_rgba,
	uint front_w,
	uint front_h,
	char[] side_rgba = {},
	uint side_w = 0,
	uint side_h = 0,
	double strength = 1.0,
	int smooth_iters = 2,
	Allocator allocator = mem) => @pool()
{
	if (m.verts.len() == 0 || m.faces.len() == 0
		|| !math::is_finite(strength) || strength < 0.0 || strength > 1.5
		|| smooth_iters < 0 || smooth_iters > 12)
	{
		return INVALID_SILHOUETTE_ARGS~;
	}

	Aabb3d full_box = m.aabb();
	if (!full_box.valid || full_box.size().y <= 1e-6) return INVALID_SILHOUETTE_ARGS~;

	if (strength == 0.0) return m.clone(allocator);

	TurnaroundTraceExtra extra;
	TurnaroundAnalysis a = analyze_turnaround_core(
		front_rgba, front_w, front_h,
		side_rgba, side_w, side_h,
		full_box.size().y, &extra)!;

	bool has_anatomy = (m.find_region("pelvis") != 0 && m.find_region("chest") != 0);
	if (!has_anatomy)
	{
		PolyMesh fitted = op_fit_silhouette_rgba(
			m, { .kind = ALL },
			front_rgba, front_w, front_h,
			side_rgba, side_w, side_h,
			feather: 0.04, subdivs: 0, allocator: allocator)!;
		defer catch fitted.free();
		if (math::abs(strength - 1.0) > 1e-9 && fitted.verts.len() == m.verts.len())
		{
			for (sz vi = 0; vi < fitted.verts.len(); vi++)
			{
				Vec3d orig = m.verts[vi];
				fitted.verts[vi] = orig + (fitted.verts[vi] - orig) * strength;
			}
		}
		trace_stage_fair_and_ground(&fitted, full_box.min.y, smooth_iters, false);
		return fitted;
	}

	double char_h = full_box.size().y;

	// Stage A: Endpoint-pinned torso silhouette (`pelvis|abdomen|chest`).
	PolyMesh stage_a = trace_stage_torso(m, &a, strength, allocator)!;
	defer stage_a.free();

	// Stage B: Bilateral leg girth + centerline X alignment + rigid foot carry.
	PolyMesh stage_b = trace_stage_legs(&stage_a, &a, char_h, strength, allocator)!;
	defer stage_b.free();

	// Stage C: Bilateral arm thickness + gentle Y alignment + rigid hand carry.
	PolyMesh out = extra.has_arms
		? trace_stage_arms(&stage_b, &a, char_h, strength, allocator)!
		: stage_b.clone(allocator);
	defer catch out.free();

	// Stage D: Gentle head aspect X/Z fit with orbital-socket eyeball preservation.
	trace_stage_head_inplace(&out, &a, &extra, strength);

	// Stage E: Volume-preserving Taubin junction fairing + sole re-grounding.
	trace_stage_fair_and_ground(&out, full_box.min.y, smooth_iters, true);

	return out;
}

<*
 Load PNG/JPEG/KTX2 turnaround image files and smoothly trace a whole body mesh to match.

 @param [&in] m : "Source mesh (e.g. `humanoid_base`)"
 @param front_path : "Path to front orthographic turnaround image"
 @param side_path : "Optional path to side orthographic turnaround image (`""` to omit)"
 @param strength : "Trace blend strength in `[0.0, 1.5]` (`0.0` returns an exact clone)"
 @param smooth_iters : "Taubin junction fairing passes in `0..12`"
 @param [&inout] allocator : "Owner allocator for the returned mesh"

 @return "Owned traced mesh preserving watertight 2-manifold topology, tags, UVs, and materials"
 @return? INVALID_SILHOUETTE_ARGS, INVALID_TURNAROUND_IMAGE, TURNAROUND_EMPTY_MASK
*>
fn PolyMesh? op_trace_turnaround_files(
	PolyMesh* m,
	String front_path,
	String side_path = "",
	double strength = 1.0,
	int smooth_iters = 2,
	Allocator allocator = mem)
{
	if (m.verts.len() == 0 || m.faces.len() == 0
		|| !math::is_finite(strength) || strength < 0.0 || strength > 1.5
		|| smooth_iters < 0 || smooth_iters > 12)
	{
		return INVALID_SILHOUETTE_ARGS~;
	}
	if (strength == 0.0)
	{
		Aabb3d box = m.aabb();
		if (!box.valid || box.size().y <= 1e-6) return INVALID_SILHOUETTE_ARGS~;
		return m.clone(allocator);
	}

	Allocator dec_alloc = allocator == tmem ? mem : allocator;

	tex::TexImage front_img = load_turnaround_image(front_path, dec_alloc)!;
	defer front_img.free();

	if (side_path.len == 0)
	{
		return op_trace_turnaround_rgba(
			m,
			front_img.rgba, front_img.width, front_img.height,
			{}, 0, 0, strength, smooth_iters, allocator);
	}

	tex::TexImage side_img = load_turnaround_image(side_path, dec_alloc)!;
	defer side_img.free();

	return op_trace_turnaround_rgba(
		m,
		front_img.rgba, front_img.width, front_img.height,
		side_img.rgba, side_img.width, side_img.height,
		strength, smooth_iters, allocator);
}
