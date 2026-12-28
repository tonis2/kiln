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

struct LegPair @local
{
	ScanRun left;
	ScanRun right;
}

struct VertRun @local
{
	uint y0;
	uint y1;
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
		for (uint x = 0; x < w; x++)
		{
			if (mask[row_off + (sz)x])
			{
				if (y < y_top) y_top = y;
				if (y > y_bot) y_bot = y;
				break;
			}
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

fn ScanRun? find_central_run(RowTable* rt, uint y, double x_center) @local
{
	ScanRun[] runs = row_runs(rt, y);
	if (runs.len == 0) return NOT_FOUND~;

	bool found = false;
	ScanRun best;
	double best_dist = double::max;
	foreach (r : runs)
	{
		if ((double)r.x0 - 1.5 > x_center || (double)r.x1 + 1.5 < x_center) continue;
		double mid = 0.5 * (double)(r.x0 + r.x1);
		double d = math::abs(mid - x_center);
		if (!found || d < best_dist)
		{
			best_dist = d;
			best = r;
			found = true;
		}
	}
	if (!found) return NOT_FOUND~;
	return best;
}

fn ScanRun? find_nearest_run(RowTable* rt, uint y, double x_center, double max_offset) @local
{
	if (try central = find_central_run(rt, y, x_center)) return central;

	ScanRun[] runs = row_runs(rt, y);
	bool found = false;
	ScanRun best;
	double best_dist = max_offset;
	foreach (r : runs)
	{
		double mid = 0.5 * (double)(r.x0 + r.x1);
		double d = math::abs(mid - x_center);
		if (d <= best_dist)
		{
			best_dist = d;
			best = r;
			found = true;
		}
	}
	if (!found) return NOT_FOUND~;
	return best;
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
		if (try r = find_central_run(rt, y, x_med))
		{
			mids.push(0.5 * (double)(r.x0 + r.x1));
		}
	}
	return mids.len() > 0 ? median_of_slice(mids.array_view()) : x_med;
}

// Find the innermost pair of leg runs straddling `x_center` within `max_leg_offset`.
fn LegPair? find_leg_pair(
	RowTable* rt,
	uint y,
	double x_center,
	double max_leg_offset,
	int min_leg_px) @local
{
	ScanRun[] runs = row_runs(rt, y);
	if (runs.len < 2) return NOT_FOUND~;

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

	if (!has_l || !has_r) return NOT_FOUND~;
	if (best_r.x0 - best_l.x1 - 1 < 1) return NOT_FOUND~;
	return { .left = best_l, .right = best_r };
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
		if (@ok(find_leg_pair(rt, y, x_center, max_leg_off, min_leg_px)))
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
			if (try rc = find_central_run(rt, y, x_center))
			{
				if ((rc.x1 - rc.x0 + 1) >= min_leg_px * 2) saw_pelvis = true;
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
		if (try r = find_nearest_run(rt, y, x_center, 0.18 * fg_h))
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
		if (try r = find_nearest_run(rt, y, x_head, 0.12 * fg_h))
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

// Find continuous vertical foreground run [y0, y1] containing (or overlapping) the arm band at column x.
fn VertRun? vertical_run_through_band(
	bool[] mask,
	uint w,
	uint h,
	uint x,
	uint band_y_top,
	uint band_y_bot) @local
{
	uint seed_y = h;
	uint mid_y = (band_y_top + band_y_bot) / 2;
	int best_d = int::max;
	for (uint y = band_y_top; y <= band_y_bot; y++)
	{
		if (!mask[(sz)y * (sz)w + (sz)x]) continue;
		int d = (int)y - (int)mid_y;
		if (d < 0) d = -d;
		if (d < best_d)
		{
			best_d = d;
			seed_y = y;
		}
	}
	if (seed_y >= h) return NOT_FOUND~;

	uint vy0 = seed_y;
	while (vy0 > 0 && mask[(sz)(vy0 - 1) * (sz)w + (sz)x]) vy0--;
	uint vy1 = seed_y;
	while (vy1 + 1 < h && mask[(sz)(vy1 + 1) * (sz)w + (sz)x]) vy1++;

	return { .y0 = vy0, .y1 = vy1 };
}

const sz ARM_PROFILE_COLS @local = 65;

fn void fill_missing_arm_samples(
	double[ARM_PROFILE_COLS]* raw_thick,
	double[ARM_PROFILE_COLS]* raw_cy_px,
	bool[ARM_PROFILE_COLS]* has_cy,
	double fallback_cy_px) @local
{
	for (sz s = 0; s < ARM_PROFILE_COLS; s++)
	{
		if ((*raw_thick)[s] <= 0.0)
		{
			sz prev = s;
			while (prev > 0 && (*raw_thick)[prev] <= 0.0) prev--;
			sz next = s;
			while (next + 1 < ARM_PROFILE_COLS && (*raw_thick)[next] <= 0.0) next++;
			if ((*raw_thick)[prev] > 0.0 && (*raw_thick)[next] > 0.0)
			{
				double f = next > prev ? (double)(s - prev) / (double)(next - prev) : 0.0;
				(*raw_thick)[s] = (*raw_thick)[prev] + ((*raw_thick)[next] - (*raw_thick)[prev]) * f;
			}
			else
			{
				(*raw_thick)[s] = (*raw_thick)[prev] > 0.0 ? (*raw_thick)[prev] : (*raw_thick)[next];
			}
		}

		if (!(*has_cy)[s])
		{
			sz prev = s;
			while (prev > 0 && !(*has_cy)[prev]) prev--;
			sz next = s;
			while (next + 1 < ARM_PROFILE_COLS && !(*has_cy)[next]) next++;
			if ((*has_cy)[prev] && (*has_cy)[next])
			{
				double f = next > prev ? (double)(s - prev) / (double)(next - prev) : 0.0;
				(*raw_cy_px)[s] = (*raw_cy_px)[prev] + ((*raw_cy_px)[next] - (*raw_cy_px)[prev]) * f;
			}
			else if ((*has_cy)[prev] || (*has_cy)[next])
			{
				(*raw_cy_px)[s] = (*has_cy)[prev] ? (*raw_cy_px)[prev] : (*raw_cy_px)[next];
			}
			else
			{
				(*raw_cy_px)[s] = fallback_cy_px;
			}
		}
	}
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
	int min_arm_x,
	int max_arm_x,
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
	int x_sh_r = math::clamp((int)math::ceil(x_center + 0.5 * shoulder_w_px), 0, (int)w - 1);
	int x_sh_l = math::clamp((int)math::floor(x_center - 0.5 * shoulder_w_px), 0, (int)w - 1);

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

	double[ARM_PROFILE_COLS] raw_thick;
	double[ARM_PROFILE_COLS] raw_cy_px;
	bool[ARM_PROFILE_COLS] has_cy;
	double[ARM_PROFILE_COLS] y_track_r;
	double[ARM_PROFILE_COLS] y_track_l;
	bool[ARM_PROFILE_COLS] has_r;
	bool[ARM_PROFILE_COLS] has_l;
	bool[ARM_PROFILE_COLS] multi_run_distal;

	double y_cur_r = 0.5 * (double)(shoulder_y + armpit_y);
	double y_cur_l = y_cur_r;
	double search_r = math::max(8.0, 0.14 * fg_h);

	for (sz s = 0; s < ARM_PROFILE_COLS; s++)
	{
		double u = (double)s / (double)(ARM_PROFILE_COLS - 1);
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

			if (run_count == 0) continue;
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

	fill_missing_arm_samples(&raw_thick, &raw_cy_px, &has_cy, 0.5 * (double)(shoulder_y + armpit_y));

	// Convert vertical scanline thickness to perpendicular arm thickness along slope dy/dx.
	double[ARM_PROFILE_COLS] perp_thick;
	double dy_tip_sum = 0.0;
	int dy_tip_cnt = 0;
	for (sz s = 0; s < ARM_PROFILE_COLS; s++)
	{
		sz a = s > 3 ? s - 3 : 0;
		sz b = s + 3 < ARM_PROFILE_COLS ? s + 3 : ARM_PROFILE_COLS - 1;
		double slope_sum = 0.0;
		int slope_cnt = 0;
		if (has_r[a] && has_r[b] && b > a)
		{
			double dx = (double)(b - a) / (double)(ARM_PROFILE_COLS - 1) * math::max(1.0, reach_r);
			slope_sum += math::abs(y_track_r[b] - y_track_r[a]) / dx;
			slope_cnt++;
		}
		if (has_l[a] && has_l[b] && b > a)
		{
			double dx = (double)(b - a) / (double)(ARM_PROFILE_COLS - 1) * math::max(1.0, reach_l);
			slope_sum += math::abs(y_track_l[b] - y_track_l[a]) / dx;
			slope_cnt++;
		}
		double slope = slope_cnt > 0 ? slope_sum / (double)slope_cnt : 0.0;
		perp_thick[s] = raw_thick[s] / math::sqrt(1.0 + slope * slope);
	}

	if (has_r[ARM_PROFILE_COLS - 1] && has_r[0])
	{
		dy_tip_sum += math::abs(y_track_r[ARM_PROFILE_COLS - 1] - y_track_r[0]);
		dy_tip_cnt++;
	}
	if (has_l[ARM_PROFILE_COLS - 1] && has_l[0])
	{
		dy_tip_sum += math::abs(y_track_l[ARM_PROFILE_COLS - 1] - y_track_l[0]);
		dy_tip_cnt++;
	}
	double avg_dy = dy_tip_cnt > 0 ? dy_tip_sum / (double)dy_tip_cnt : 0.0;
	double horiz_half = math::max(0.0, 0.5 * (total_span_px - shoulder_w_px));
	double reach_px = avg_dy > 0.12 * horiz_half ? math::sqrt(horiz_half * horiz_half + avg_dy * avg_dy) : horiz_half;
	double reach_m = reach_px / px_per_meter;
	*out_arm_span_m = reach_m;

	// Detect wrist pinch vs hand/palm flare in distal 60..86% of reach.
	sz w_lo = (sz)math::round(0.60 * (double)(ARM_PROFILE_COLS - 1));
	sz w_hi = (sz)math::round(0.86 * (double)(ARM_PROFILE_COLS - 1));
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
	for (sz s = wrist_idx + 1; s < ARM_PROFILE_COLS - 2; s++)
	{
		if (multi_run_distal[s] || perp_thick[s] > wrist_th * 1.12)
		{
			has_hand_flare = true;
			break;
		}
	}

	double arm_end_u = has_hand_flare ? (double)wrist_idx / (double)(ARM_PROFILE_COLS - 1) : 0.96;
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
		double fidx = u * (double)(ARM_PROFILE_COLS - 1);
		sz i0 = (sz)math::floor(fidx);
		if (i0 >= ARM_PROFILE_COLS - 1) i0 = ARM_PROFILE_COLS - 2;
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
	int arm_band_min_x;
	int arm_band_max_x;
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
		if (try rc = find_central_run(rt, y, x_center)) lower_ws.push((double)(rc.x1 - rc.x0 + 1));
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
		double rw = 0.0;
		if (try rc = find_central_run(rt, y, x_center)) rw = (double)(rc.x1 - rc.x0 + 1);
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
		if (try rc = find_central_run(rt, y, x_center))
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
		if (try rc = find_central_run(rt, y, x_center))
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
		if (try rc = find_central_run(rt, y, x_center)) upper_ws.push((double)(rc.x1 - rc.x0 + 1));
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
			if (try vr = vertical_run_through_band(mask, w, h, (uint)x, shoulder_y, y_crotch))
			{
				double th = (double)(vr.y1 - vr.y0 + 1);
				if (th < 0.20 * fg_h) arm_ths.push(th);
			}
		}
	}
	if (arm_ths.len() > 0) arm_ref_thick_px = median_of_slice(arm_ths.array_view());

	double torso_thick_thresh = math::max(arm_ref_thick_px * 1.75, (double)(armpit_y - shoulder_y + 1) * 1.35);
	int col_r = x_c;
	while (col_r + 1 < (int)w)
	{
		VertRun? vr = vertical_run_through_band(mask, w, h, (uint)(col_r + 1), shoulder_y, armpit_y);
		if (catch vr) break;
		if ((double)(vr.y1 - vr.y0 + 1) <= torso_thick_thresh) break;
		col_r++;
	}
	int col_l = x_c;
	while (col_l > 0)
	{
		VertRun? vr = vertical_run_through_band(mask, w, h, (uint)(col_l - 1), shoulder_y, armpit_y);
		if (catch vr) break;
		if ((double)(vr.y1 - vr.y0 + 1) <= torso_thick_thresh) break;
		col_l--;
	}
	double w_col_drop_px = col_r >= col_l ? (double)(col_r - col_l + 1) : w_below_armpit_px;

	double t_slope_lo = math::max(waist_t, armpit_t - 0.055);
	double t_slope_hi = math::max(t_slope_lo + 0.01, armpit_t - 0.008);
	double w_slo = w_below_armpit_px;
	if (try r_slo = find_central_run(rt, t_to_row(rt, t_slope_lo), x_center)) w_slo = (double)(r_slo.x1 - r_slo.x0 + 1);
	double w_shi = w_below_armpit_px;
	if (try r_shi = find_central_run(rt, t_to_row(rt, t_slope_hi), x_center)) w_shi = (double)(r_shi.x1 - r_shi.x0 + 1);
	double rib_slope = math::clamp((w_shi - w_slo) / math::max(t_slope_hi - t_slope_lo, 0.01), -0.3 * fg_h, 1.5 * fg_h);
	double w_extrap_px = w_below_armpit_px + 0.80 * rib_slope * (shoulder_t - armpit_t);

	double shoulder_w_px = math::clamp(
		math::max(w_col_drop_px, w_extrap_px),
		w_below_armpit_px * 0.90,
		w_below_armpit_px * 1.28);
	if (!found_arm_band)
	{
		if (try r_sh = find_central_run(rt, shoulder_y, x_center)) shoulder_w_px = (double)(r_sh.x1 - r_sh.x0 + 1);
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
		.arm_band_min_x = full_min_x,
		.arm_band_max_x = full_max_x,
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
		double d_m = 0.0;
		double cx_m = 0.0;
		if (try lp = find_leg_pair(rt, y, x_center, max_leg_off, min_leg_px))
		{
			d_m = 0.5 * (double)((lp.left.x1 - lp.left.x0 + 1) + (lp.right.x1 - lp.right.x0 + 1)) / px_per_meter;
			double mid_l = 0.5 * (double)(lp.left.x0 + lp.left.x1);
			double mid_r = 0.5 * (double)(lp.right.x0 + lp.right.x1);
			cx_m = math::max(0.5 * (mid_r - mid_l) / px_per_meter, 0.0);
			has_cx[k] = true;
		}
		else if (try rc = find_central_run(rt, y, x_center))
		{
			d_m = 0.5 * (double)(rc.x1 - rc.x0 + 1) / px_per_meter;
			cx_m = 0.5 * math::max(d_m, 1e-3);
			has_cx[k] = true;
		}
		else if (k > 0)
		{
			d_m = (*out_leg_diam_m)[k - 1];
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
			if (try lp = find_leg_pair(rt, y, x_center, max_leg_off, min_leg_px))
			{
				w_m = (double)(lp.right.x1 - lp.left.x0 + 1) / px_per_meter;
			}
			else if (try rc = find_nearest_run(rt, y, x_center, max_leg_off))
			{
				w_m = (double)(rc.x1 - rc.x0 + 1) / px_per_meter;
			}
		}
		else if (t < tm.armpit_t)
		{
			if (try rc = find_central_run(rt, y, x_center)) w_m = (double)(rc.x1 - rc.x0 + 1) / px_per_meter;
		}
		else if (t <= tm.shoulder_t)
		{
			double u = (t - tm.armpit_t) / math::max(tm.shoulder_t - tm.armpit_t, 1e-5);
			double interp = w_armpit_m + (tm.shoulder_w_m - w_armpit_m) * u;
			if (try rc = find_central_run(rt, y, x_center))
			{
				w_m = math::min((double)(rc.x1 - rc.x0 + 1) / px_per_meter, interp);
			}
			else
			{
				w_m = interp;
			}
		}
		else
		{
			if (try rc = find_nearest_run(rt, y, x_center, 0.15 * fg_h)) w_m = (double)(rc.x1 - rc.x0 + 1) / px_per_meter;
		}

		if (w_m <= 0.0 && k > 0) w_m = (*out_full_body_w)[k - 1];
		(*out_full_body_w)[k] = math::max(w_m, 1e-3);
	}
}

fn tex::TexImage? load_turnaround_image(String path, Allocator allocator) @local => @pool()
{
	$if env::WASM:
		return INVALID_TURNAROUND_IMAGE~;
	$else
		if (path.len == 0) return INVALID_TURNAROUND_IMAGE~;
		char[]? raw = file::load(tmem, path);
		if (catch raw) return INVALID_TURNAROUND_IMAGE~;
		return tex::decode_tex_image_bytes(raw, 0, allocator) ?? INVALID_TURNAROUND_IMAGE~!;
	$endif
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

fn sz limb_station_idx(double frac) @local @inline
{
	return (sz)math::clamp(
		(long)math::round(frac * (double)(TURNAROUND_LIMB_SAMPLES - 1)),
		(long)0,
		(long)(TURNAROUND_LIMB_SAMPLES - 1));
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
	for (sz k = limb_station_idx(0.90625); k < TURNAROUND_LIMB_SAMPLES; k++)
	{
		if ((*leg_diam_m)[k] < ankle_w - 1e-4)
		{
			ankle_w = (*leg_diam_m)[k];
			ankle_k = k;
		}
	}
	double ankle_u = (double)ankle_k / (double)(TURNAROUND_LIMB_SAMPLES - 1);

	sz calf_k = limb_station_idx(0.6875);
	sz calf_k_lo = limb_station_idx(0.5625);
	sz calf_k_hi = limb_station_idx(0.8125);
	double calf_min = double::max;
	double calf_max = -double::max;
	sz calf_max_k = calf_k;
	for (sz k = calf_k_lo; k <= calf_k_hi; k++)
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

	sz knee_k_lo = limb_station_idx(0.3125);
	sz knee_k_hi = math::min(
		limb_station_idx(0.53125),
		(sz)math::max((long)math::floor((calf_u - 0.06) * (double)(TURNAROUND_LIMB_SAMPLES - 1)), (long)0));
	if (knee_k_hi < knee_k_lo) knee_k_hi = knee_k_lo;
	sz knee_k = limb_station_idx(0.4375);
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
		sz elbow_k = limb_station_idx(0.50);
		sz elbow_k_lo = limb_station_idx(0.375);
		sz elbow_k_hi = limb_station_idx(0.625);
		double elbow_min = double::max;
		double elbow_max = -double::max;
		sz elbow_min_k = elbow_k;
		for (sz k = elbow_k_lo; k <= elbow_k_hi; k++)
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
		tm.armpit_y, tm.shoulder_y, tm.arm_band_min_x, tm.arm_band_max_x, px_per_meter,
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
	out.init(mem, 1024);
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

// Measure region Y cross-section spans using `silhouette.c3`'s shared 129-slice analyzer.
fn void measure_mesh_y_slices(
	PolyMesh* m,
	FaceSelector sel,
	sz out_knots,
	double[] out_span_x,
	double[] out_span_z,
	double[] out_cz) @local => @pool()
{
	List {sz} sel_faces = select_faces(m, sel, tmem);
	Aabb3d reg_box;
	bool[] is_sel_vert = alloc::new_array(tmem, bool, m.verts.len());
	foreach (fi : sel_faces)
	{
		foreach (vi : m.face_indices(fi))
		{
			is_sel_vert[vi] = true;
			reg_box.expand(m.verts[(sz)vi]);
		}
	}

	AxisSliceProfile slices = measure_axis_slices(
		m, sel_faces.array_view(), is_sel_vert, reg_box, Axis.Y, Axis.X, Axis.Z, sel.kind != ALL);
	for (sz k = 0; k < out_knots; k++)
	{
		double t = out_knots > 1 ? (double)k / (double)(out_knots - 1) : 0.0;
		out_span_x[k] = sample_profile_slice(slices.span1, t);
		out_span_z[k] = sample_profile_slice(slices.span2, t);
		out_cz[k] = sample_profile_slice(slices.c2, t);
	}
}

fn PolyMesh? fit_silhouette_with_analysis(
	PolyMesh* m,
	FaceSelector sel,
	Aabb3d full_box,
	Aabb3d sel_box,
	TurnaroundAnalysis* a,
	TurnaroundTraceExtra* extra,
	double feather,
	int subdivs,
	Allocator allocator,
	bool pin_ends) @local
{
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
			double pin_w = kmath::smoothstep_d(0.0, 0.12, dist_end);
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

	return fit_silhouette_with_analysis(
		m, sel, full_box, sel_box, &a, &extra, feather, subdivs, allocator, pin_ends);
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

	tex::TexImage front_img = load_turnaround_image(front_path, mem)!;
	defer front_img.free();

	if (side_path.len == 0)
	{
		return op_fit_silhouette_rgba(
			m, sel,
			front_img.rgba, front_img.width, front_img.height,
			{}, 0, 0, feather, subdivs, allocator, pin_ends);
	}

	tex::TexImage side_img = load_turnaround_image(side_path, mem)!;
	defer side_img.free();

	return op_fit_silhouette_rgba(
		m, sel,
		front_img.rgba, front_img.width, front_img.height,
		side_img.rgba, side_img.width, side_img.height,
		feather, subdivs, allocator, pin_ends);
}

// Measure average proximal-to-distal cross-section diameters using `silhouette.c3`'s shared limb analyzer.
fn bool turn_measure_limb_diameters(
	PolyMesh* m,
	FaceSelector sel,
	sz out_knots,
	double[] out_up,
	double[] out_fwd) @local => @pool()
{
	List {sz} sel_faces = select_faces(m, sel, tmem);
	if (sel_faces.len() == 0) return false;

	LimbAnalysis? la_opt = analyze_limb_components(m, sel_faces.array_view(), true);
	if (catch la_opt) return false;
	LimbAnalysis la = la_opt;

	sz comp_count = la.comps.len;
	double[] span_up = alloc::new_array(tmem, double, comp_count * LIMB_SPAN_SAMPLES);
	double[] span_fwd = alloc::new_array(tmem, double, comp_count * LIMB_SPAN_SAMPLES);
	double[] floor_up = alloc::new_array(tmem, double, comp_count);
	double[] floor_fwd = alloc::new_array(tmem, double, comp_count);
	measure_limb_target_spans(
		m, sel_faces.array_view(), la.vert_comp, la.comps, span_up, span_fwd, floor_up, floor_fwd);

	for (sz k = 0; k < out_knots; k++)
	{
		out_up[k] = 0.0;
		out_fwd[k] = 0.0;
	}
	for (sz cid = 0; cid < comp_count; cid++)
	{
		sz base = cid * LIMB_SPAN_SAMPLES;
		double[] comp_up = span_up[base:LIMB_SPAN_SAMPLES];
		double[] comp_fwd = span_fwd[base:LIMB_SPAN_SAMPLES];
		for (sz k = 0; k < out_knots; k++)
		{
			double tk = out_knots > 1 ? (double)k / (double)(out_knots - 1) : 0.0;
			out_up[k] += sample_profile_slice(comp_up, tk);
			out_fwd[k] += sample_profile_slice(comp_fwd, tk);
		}
	}
	for (sz k = 0; k < out_knots; k++)
	{
		out_up[k] /= (double)comp_count;
		out_fwd[k] /= (double)comp_count;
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
		double pin_w = kmath::smoothstep_d(0.0, 0.12, math::min(t_knot, 1.0 - t_knot));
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
		double ramp = kmath::smoothstep_d(0.03, 0.55, t_k);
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
	double char_y_min,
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
			ysum[k] += (v.y - char_y_min) * w;
		}
	}

	double[KNOTS] dy_knots;
	for (sz k = 0; k < KNOTS; k++)
	{
		double t_k = (double)k / (double)(KNOTS - 1);
		double cur_cy = wsum[k] > 1e-20 ? ysum[k] / wsum[k] : a.arm_cy_m[0];
		double ref_cy = sample_profile_slice(a.arm_cy_m[..], t_k);
		double raw_dy = math::clamp((ref_cy - cur_cy) * strength, -0.09 * char_h, 0.09 * char_h);
		dy_knots[k] = raw_dy * kmath::smoothstep_d(0.05, 0.65, t_k);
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
	compute_feather_weights(cur, is_skin_vert, 0.04, weights);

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
	if (smooth_iters > 0 && cur.verts.len() > 0 && cur.faces.len() > 0)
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

		SculptAdjacency adj = sculpt_build_adjacency(cur);
		bool[] is_x0 = alloc::new_array(tmem, bool, nv);
		for (sz vi = 0; vi < nv; vi++)
		{
			if (math::abs(cur.verts[vi].x) <= 1e-7) is_x0[vi] = true;
		}
		sculpt_taubin_passes(cur.verts.array_view(), &adj, weights, 1.0, smooth_iters, true, is_x0, 0.42, -0.44);
	}
	op_ground(cur, orig_min_y);
}

<*
 Whole-body smooth turnaround tracer conforming torso, bilateral legs/feet, bilateral arms/hands,
 and head aspect ratios of `m` to orthographic front (and optional side) RGBA8 turnaround sheets.

 Uses endpoint-pinned torso fitting, clamped bilateral limb profiling and centerline X/Y alignment,
 uniform orbital-socket eyeball preservation, and volume-preserving Taubin junction fairing
 while freezing delicate facial/hand/foot feature regions.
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

	bool has_anatomy = (m.has_region_tag("pelvis") && m.has_region_tag("chest"));
	if (!has_anatomy)
	{
		PolyMesh fitted = fit_silhouette_with_analysis(
			m, { .kind = ALL }, full_box, full_box, &a, &extra, 0.04, 0, allocator, false)!;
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

	// Stage A & B intermediates live on `mem` so caller `allocator` only receives the final mesh.
	PolyMesh stage_a = trace_stage_torso(m, &a, strength, mem)!;
	defer stage_a.free();

	PolyMesh stage_b = trace_stage_legs(&stage_a, &a, char_h, strength, mem)!;
	defer stage_b.free();

	// Stage C: Bilateral arm thickness + gentle Y alignment + rigid hand carry.
	PolyMesh out = extra.has_arms
		? trace_stage_arms(&stage_b, &a, full_box.min.y, char_h, strength, allocator)!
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

	tex::TexImage front_img = load_turnaround_image(front_path, mem)!;
	defer front_img.free();

	if (side_path.len == 0)
	{
		return op_trace_turnaround_rgba(
			m,
			front_img.rgba, front_img.width, front_img.height,
			{}, 0, 0, strength, smooth_iters, allocator);
	}

	tex::TexImage side_img = load_turnaround_image(side_path, mem)!;
	defer side_img.free();

	return op_trace_turnaround_rgba(
		m,
		front_img.rgba, front_img.width, front_img.height,
		side_img.rgba, side_img.width, side_img.height,
		strength, smooth_iters, allocator);
}
