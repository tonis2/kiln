module kiln_turnaround_test_helpers;

import std::collections::list;
import std::core::test;
import std::math;
import std::math::vector;
import image;
import image::png;
import kiln::kmath;
import kiln::mesh;

struct SynthMannequinSpec
{
	uint w;
	uint h;
	double px_per_m;
	double height_m;
	double crotch_t;
	double waist_t;
	double armpit_t;
	double shoulder_t;
	double neck_t;
	double hip_w;
	double waist_w;
	double armpit_torso_w;
	double shoulder_w;
	double head_w;
	double neck_w;
	double total_span;
	double side_hip_d;
	double side_waist_d;
	double side_chest_d;
	double side_head_d;
	double side_waist_cz;
	double side_chest_cz;
	bool dark_bg;
	bool mirror_side_x;
}

fn SynthMannequinSpec default_jrpg_spec()
{
	return {
		.w = 512,
		.h = 512,
		.px_per_m = 300.0,
		.height_m = 1.56,
		.crotch_t = 0.44,
		.waist_t = 0.57,
		.armpit_t = 0.71,
		.shoulder_t = 0.77,
		.neck_t = 0.80,
		.hip_w = 0.275,
		.waist_w = 0.220,
		.armpit_torso_w = 0.280,
		.shoulder_w = 0.300,
		.head_w = 0.220,
		.neck_w = 0.088,
		.total_span = 1.380,
		.side_hip_d = 0.200,
		.side_waist_d = 0.150,
		.side_chest_d = 0.205,
		.side_head_d = 0.225,
		.side_waist_cz = 0.025,
		.side_chest_cz = 0.008,
		.dark_bg = false,
		.mirror_side_x = false,
	};
}

fn double lerp_d(double a, double b, double u) @inline
{
	double uc = math::clamp(u, 0.0, 1.0);
	return a + (b - a) * uc;
}

fn double expected_torso_w(SynthMannequinSpec* s, double t)
{
	if (t < s.waist_t)
	{
		double peak_hip_t = s.crotch_t + 0.30 * (s.waist_t - s.crotch_t);
		if (t <= peak_hip_t)
		{
			double u = (t - s.crotch_t) / math::max(peak_hip_t - s.crotch_t, 1e-4);
			return lerp_d(s.hip_w * 0.94, s.hip_w, u);
		}
		double u = (t - peak_hip_t) / math::max(s.waist_t - peak_hip_t, 1e-4);
		double sm = u * u * (3.0 - 2.0 * u);
		return lerp_d(s.hip_w, s.waist_w, sm);
	}
	if (t <= s.armpit_t)
	{
		double u = (t - s.waist_t) / math::max(s.armpit_t - s.waist_t, 1e-4);
		return lerp_d(s.waist_w, s.armpit_torso_w, u);
	}
	if (t <= s.shoulder_t)
	{
		double u = (t - s.armpit_t) / math::max(s.shoulder_t - s.armpit_t, 1e-4);
		return lerp_d(s.armpit_torso_w, s.shoulder_w, u);
	}
	double u = (t - s.shoulder_t) / math::max(s.neck_t - s.shoulder_t, 1e-4);
	return lerp_d(s.shoulder_w, s.neck_w, u);
}

fn double expected_leg_diam(double u_hip_to_ank)
{
	// u = 0 at hip/crotch, u = 1 at ankle
	if (u_hip_to_ank < 0.45)
	{
		return lerp_d(0.112, 0.074, u_hip_to_ank / 0.45);
	}
	if (u_hip_to_ank < 0.68)
	{
		return lerp_d(0.074, 0.088, (u_hip_to_ank - 0.45) / 0.23);
	}
	return lerp_d(0.088, 0.050, (u_hip_to_ank - 0.68) / 0.32);
}

fn double expected_arm_diam(double u_sh_to_tip)
{
	// Deltoid (0.0) -> elbow (0.38) -> forearm (0.52) -> wrist (0.74) -> palm flare (0.84) -> tip (1.0)
	if (u_sh_to_tip < 0.38) return lerp_d(0.086, 0.056, u_sh_to_tip / 0.38);
	if (u_sh_to_tip < 0.52) return lerp_d(0.056, 0.068, (u_sh_to_tip - 0.38) / 0.14);
	if (u_sh_to_tip < 0.74) return lerp_d(0.068, 0.044, (u_sh_to_tip - 0.52) / 0.22);
	if (u_sh_to_tip < 0.84) return lerp_d(0.044, 0.070, (u_sh_to_tip - 0.74) / 0.10);
	return lerp_d(0.070, 0.016, (u_sh_to_tip - 0.84) / 0.16);
}

fn void put_px(char[] buf, uint w, uint h, int x, int y, char r, char g, char b, char a)
{
	if (x < 0 || y < 0 || x >= (int)w || y >= (int)h) return;
	sz o = ((sz)y * (sz)w + (sz)x) * 4;
	buf[o + 0] = r;
	buf[o + 1] = g;
	buf[o + 2] = b;
	buf[o + 3] = a;
}

fn void fill_bg(char[] buf, SynthMannequinSpec* s)
{
	sz n = (sz)s.w * (sz)s.h;
	for (sz i = 0; i < n; i++)
	{
		sz o = i * 4;
		if (s.dark_bg)
		{
			char j = (char)((i % 5) - 2);
			buf[o + 0] = (char)(42 + j);
			buf[o + 1] = (char)(44 + j);
			buf[o + 2] = (char)(48 + j);
			buf[o + 3] = 255;
		}
		else
		{
			buf[o + 0] = 0;
			buf[o + 1] = 0;
			buf[o + 2] = 0;
			buf[o + 3] = 0;
		}
	}
}

fn char[] make_front_tpose_rgba(SynthMannequinSpec* s, Allocator allocator)
{
	char[] buf = alloc::new_array(allocator, char, (sz)s.w * (sz)s.h * 4);
	fill_bg(buf, s);

	int fg_h = (int)math::round(s.height_m * s.px_per_m);
	int y_top = ((int)s.h - fg_h) / 2;
	int y_bot = y_top + fg_h - 1;
	double x_c = 0.5 * (double)(s.w - 1);

	for (int y = y_top; y <= y_bot; y++)
	{
		double t = (double)(y_bot - y) / (double)(y_bot - y_top);
		for (int x = 0; x < (int)s.w; x++)
		{
			double xm = ((double)x - x_c) / s.px_per_m;
			double ax = math::abs(xm);
			bool hit = false;

			if (t < s.crotch_t)
			{
				if (t <= 0.04)
				{
					// Grounded feet spanning x = +/- (0.045 .. 0.115)
					double foot_cx = 0.082;
					double foot_hw = 0.034;
					if (math::abs(ax - foot_cx) <= foot_hw) hit = true;
				}
				else
				{
					double leg_prox = s.crotch_t - 0.012;
					double ankle_t = 0.06;
					double u = math::clamp((leg_prox - t) / math::max(leg_prox - ankle_t, 1e-4), 0.0, 1.0);
					double leg_r = 0.5 * expected_leg_diam(u);
					double leg_cx = 0.070 + 0.008 * (1.0 - u);
					if (math::abs(ax - leg_cx) <= leg_r) hit = true;
					// Smooth crotch web near top 1% below crotch_t.
					if (t >= s.crotch_t - 0.004 && ax <= leg_cx) hit = true;
				}
			}
			else if (t <= s.neck_t)
			{
				double hw = 0.5 * expected_torso_w(s, t);
				if (ax <= hw) hit = true;

				// Outstretched T-pose arms in [armpit_t .. shoulder_t].
				if (t >= s.armpit_t && t <= s.shoulder_t)
				{
					double sh_half = 0.5 * s.shoulder_w;
					double tip_half = 0.5 * s.total_span;
					if (ax >= sh_half && ax <= tip_half)
					{
						double u = (ax - sh_half) / math::max(tip_half - sh_half, 1e-4);
						double arm_r = 0.5 * expected_arm_diam(u);
						double arm_mid_t = 0.5 * (s.armpit_t + s.shoulder_t);
						double dy_m = math::abs(t - arm_mid_t) * s.height_m;
						if (dy_m <= arm_r) hit = true;
					}
				}
			}
			else
			{
				// Head oval from neck_t to 1.0, overlapping neck cylinder at [neck_t .. neck_t + 0.015].
				double u = (t - s.neck_t) / math::max(1.0 - s.neck_t, 1e-4);
				double yn = u * 2.0 - 1.0;
				double oval_r = 0.5 * s.head_w * math::sqrt(math::max(0.0, 1.0 - yn * yn));
				double r_head = u < 0.08 ? math::max(oval_r, 0.5 * s.neck_w) : oval_r;
				if (ax <= r_head) hit = true;
			}

			if (hit) put_px(buf, s.w, s.h, x, y, 212, 178, 158, 255);
		}
	}

	// Inject isolated 1px noise speck to verify 3x3 majority despeckle ignores speckles.
	put_px(buf, s.w, s.h, 5, 5, 255, 255, 255, 255);
	put_px(buf, s.w, s.h, (int)s.w - 6, (int)s.h - 6, 255, 255, 255, 255);

	return buf;
}

fn char[] make_side_profile_rgba(SynthMannequinSpec* s, Allocator allocator)
{
	char[] buf = alloc::new_array(allocator, char, (sz)s.w * (sz)s.h * 4);
	fill_bg(buf, s);

	int fg_h = (int)math::round(s.height_m * s.px_per_m);
	int y_top = ((int)s.h - fg_h) / 2;
	int y_bot = y_top + fg_h - 1;
	double x_c = 0.5 * (double)(s.w - 1);
	double face_dir = s.mirror_side_x ? -1.0 : 1.0;

	for (int y = y_top; y <= y_bot; y++)
	{
		double t = (double)(y_bot - y) / (double)(y_bot - y_top);
		double cz_m = 0.0;
		double d_m = 0.08;

		if (t <= 0.04)
		{
			// Side foot: heel at -0.05 m, toes at +0.16 m (total 0.21 m)
			cz_m = 0.055;
			d_m = 0.210;
		}
		else if (t < s.crotch_t)
		{
			double u = (t - 0.04) / math::max(s.crotch_t - 0.04, 1e-4);
			cz_m = lerp_d(0.0, -0.005, u);
			d_m = lerp_d(0.058, 0.135, u);
		}
		else if (t <= s.waist_t)
		{
			double u = (t - s.crotch_t) / math::max(s.waist_t - s.crotch_t, 1e-4);
			double sm = u * u * (3.0 - 2.0 * u);
			cz_m = lerp_d(-0.005, s.side_waist_cz, sm);
			d_m = lerp_d(s.side_hip_d, s.side_waist_d, sm);
		}
		else if (t <= s.armpit_t)
		{
			double u = (t - s.waist_t) / math::max(s.armpit_t - s.waist_t, 1e-4);
			double sm = u * u * (3.0 - 2.0 * u);
			cz_m = lerp_d(s.side_waist_cz, s.side_chest_cz, sm);
			d_m = lerp_d(s.side_waist_d, s.side_chest_d, sm);
		}
		else if (t <= s.neck_t)
		{
			double u = (t - s.armpit_t) / math::max(s.neck_t - s.armpit_t, 1e-4);
			cz_m = lerp_d(s.side_chest_cz, -0.004, u);
			d_m = lerp_d(s.side_chest_d, s.neck_w * 1.05, u);
		}
		else
		{
			double u = (t - s.neck_t) / math::max(1.0 - s.neck_t, 1e-4);
			double yn = u * 2.0 - 1.0;
			double oval_d = s.side_head_d * math::sqrt(math::max(0.0, 1.0 - yn * yn));
			d_m = u < 0.08 ? math::max(oval_d, s.neck_w * 1.05) : oval_d;
			cz_m = 0.010;
		}

		double z0 = cz_m * face_dir - 0.5 * d_m;
		double z1 = cz_m * face_dir + 0.5 * d_m;
		int px0 = (int)math::round(x_c + z0 * s.px_per_m);
		int px1 = (int)math::round(x_c + z1 * s.px_per_m);
		for (int x = px0; x <= px1; x++)
		{
			put_px(buf, s.w, s.h, x, y, 212, 178, 158, 255);
		}
	}

	return buf;
}

// Synthesize an A-pose front silhouette with angled arms + disconnected long hair locks by the neck.
fn char[] make_apose_with_hair_rgba(uint w, uint h, Allocator allocator)
{
	SynthMannequinSpec s = default_jrpg_spec();
	s.w = w;
	s.h = h;
	s.px_per_m = 260.0;
	s.height_m = 1.65;
	s.crotch_t = 0.46;
	s.waist_t = 0.60;
	s.armpit_t = 0.72;
	s.shoulder_t = 0.79;
	s.neck_t = 0.85;
	s.armpit_torso_w = 0.33;
	s.shoulder_w = 0.36;
	s.waist_w = 0.24;
	s.hip_w = 0.30;
	s.head_w = 0.18;

	char[] buf = alloc::new_array(allocator, char, (sz)w * (sz)h * 4);
	fill_bg(buf, &s);

	int fg_h = (int)math::round(s.height_m * s.px_per_m);
	int y_top = ((int)h - fg_h) / 2;
	int y_bot = y_top + fg_h - 1;
	double x_c = 0.5 * (double)(w - 1);

	for (int y = y_top; y <= y_bot; y++)
	{
		double t = (double)(y_bot - y) / (double)(y_bot - y_top);
		double ym = t * s.height_m;
		for (int x = 0; x < (int)w; x++)
		{
			double xm = ((double)x - x_c) / s.px_per_m;
			double ax = math::abs(xm);
			bool hit = false;

			if (t < s.crotch_t)
			{
				double leg_r = 0.048;
				double leg_cx = 0.085;
				if (math::abs(ax - leg_cx) <= leg_r) hit = true;
			}
			else if (t <= s.neck_t)
			{
				double hw = 0.5 * expected_torso_w(&s, t);
				if (ax <= hw) hit = true;
			}
			else
			{
				double u = (t - s.neck_t) / math::max(1.0 - s.neck_t, 1e-4);
				double yn = u * 2.0 - 1.0;
				double oval_r = 0.5 * s.head_w * math::sqrt(math::max(0.0, 1.0 - yn * yn));
				if (ax <= math::max(oval_r, 0.045)) hit = true;
			}

			// A-pose arms welded at shoulder root (0.152, 0.76 * H) and sloping downward 35 degrees.
			double sh_y = 0.76 * s.height_m;
			double sh_x = 0.5 * s.shoulder_w - 0.028;
			double arm_ang = kmath::deg_to_rad(35.0);
			Vec2d dir = { math::cos(arm_ang), -math::sin(arm_ang) };
			Vec2d p = { ax - sh_x, ym - sh_y };
			double proj = p.x * dir.x + p.y * dir.y;
			if (proj >= 0.0 && proj <= 0.58)
			{
				Vec2d perp = p - dir * proj;
				double d2 = perp.x * perp.x + perp.y * perp.y;
				if (d2 <= 0.032 * 0.032) hit = true;
			}

			// Disconnected long hair locks flanking the neck [0.78 .. 0.90] with 6px gap.
			if (t >= 0.78 && t <= 0.90 && ax >= 0.085 && ax <= 0.115)
			{
				hit = true;
			}

			if (hit) put_px(buf, w, h, x, y, 200, 180, 170, 255);
		}
	}

	return buf;
}

// Measure exact edge-intersection X span, Z span, and Z center of `sel` at height `y_target`.
fn void measure_mesh_cross_section_at_y(
	PolyMesh* m,
	FaceSelector sel,
	double y_target,
	double* out_wx,
	double* out_wz,
	double* out_cz) => @pool()
{
	List {sz} faces = mesh::select_faces(m, sel, tmem);
	double min_x = double::max;
	double max_x = -double::max;
	double min_z = double::max;
	double max_z = -double::max;
	sz hits = 0;

	foreach (fi : faces)
	{
		uint[] loop = m.face_indices(fi);
		for (sz i = 0; i < loop.len; i++)
		{
			Vec3d va = m.verts[loop[i]];
			Vec3d vb = m.verts[loop[(i + 1) % loop.len]];
			if ((va.y <= y_target && vb.y >= y_target) || (vb.y <= y_target && va.y >= y_target))
			{
				double dy = vb.y - va.y;
				double a = math::abs(dy) > 1e-12 ? math::clamp((y_target - va.y) / dy, 0.0, 1.0) : 0.5;
				double px = va.x + (vb.x - va.x) * a;
				double pz = va.z + (vb.z - va.z) * a;
				if (px < min_x) min_x = px;
				if (px > max_x) max_x = px;
				if (pz < min_z) min_z = pz;
				if (pz > max_z) max_z = pz;
				hits++;
			}
		}
	}

	test::gt(hits, (sz)0);
	*out_wx = max_x - min_x;
	*out_wz = max_z - min_z;
	*out_cz = 0.5 * (min_z + max_z);
}

fn char[] make_custom_tpose_rgba(
	SynthMannequinSpec* s,
	double leg_cx_top,
	double leg_cx_ank,
	double leg_scale,
	double arm_scale,
	double arm_mid_t,
	Allocator allocator)
{
	char[] buf = alloc::new_array(allocator, char, (sz)s.w * (sz)s.h * 4);
	fill_bg(buf, s);

	int fg_h = (int)math::round(s.height_m * s.px_per_m);
	int y_top = ((int)s.h - fg_h) / 2;
	int y_bot = y_top + fg_h - 1;
	double x_c = 0.5 * (double)(s.w - 1);

	for (int y = y_top; y <= y_bot; y++)
	{
		double t = (double)(y_bot - y) / (double)(y_bot - y_top);
		for (int x = 0; x < (int)s.w; x++)
		{
			double xm = ((double)x - x_c) / s.px_per_m;
			double ax = math::abs(xm);
			bool hit = false;

			if (t < s.crotch_t)
			{
				if (t <= 0.04)
				{
					double foot_hw = 0.032 * math::sqrt(leg_scale);
					if (math::abs(ax - leg_cx_ank) <= foot_hw) hit = true;
				}
				else
				{
					double leg_prox = s.crotch_t - 0.012;
					double ankle_t = 0.06;
					double u = math::clamp((leg_prox - t) / math::max(leg_prox - ankle_t, 1e-4), 0.0, 1.0);
					double leg_r = 0.5 * expected_leg_diam(u) * leg_scale;
					double leg_cx = leg_cx_top + (leg_cx_ank - leg_cx_top) * u;
					if (math::abs(ax - leg_cx) <= leg_r) hit = true;
					if (t >= s.crotch_t - 0.004 && ax <= leg_cx) hit = true;
				}
			}
			else if (t <= s.neck_t)
			{
				double hw = 0.5 * expected_torso_w(s, t);
				if (ax <= hw) hit = true;

				if (t >= s.armpit_t && t <= s.shoulder_t)
				{
					double sh_half = 0.5 * s.shoulder_w;
					double tip_half = 0.5 * s.total_span;
					if (ax >= sh_half && ax <= tip_half)
					{
						double u = (ax - sh_half) / math::max(tip_half - sh_half, 1e-4);
						double arm_r = 0.5 * expected_arm_diam(u) * arm_scale;
						double dy_m = math::abs(t - arm_mid_t) * s.height_m;
						if (dy_m <= arm_r) hit = true;
					}
				}
			}
			else
			{
				double u = (t - s.neck_t) / math::max(1.0 - s.neck_t, 1e-4);
				double yn = u * 2.0 - 1.0;
				double oval_r = 0.5 * s.head_w * math::sqrt(math::max(0.0, 1.0 - yn * yn));
				double r_head = u < 0.08 ? math::max(oval_r, 0.5 * s.neck_w) : oval_r;
				if (ax <= r_head) hit = true;
			}

			if (hit) put_px(buf, s.w, s.h, x, y, 212, 178, 158, 255);
		}
	}
	return buf;
}

fn void measure_selector_x_span(PolyMesh* m, FaceSelector sel, bool right_side, double* out_cx, double* out_span_x) => @pool()
{
	List {sz} faces = mesh::select_faces(m, sel, tmem);
	Aabb3d box;
	foreach (fi : faces)
	{
		foreach (vi : m.face_indices(fi))
		{
			Vec3d v = m.verts[vi];
			if (right_side ? v.x > 0.0 : v.x < 0.0) box.expand(v);
		}
	}
	test::eq(box.valid, true);
	*out_cx = box.center().x;
	*out_span_x = box.size().x;
}

fn void measure_limb_y_extent_at_x(PolyMesh* m, FaceSelector sel, double x_min, double x_max, double* out_cy, double* out_dy) => @pool()
{
	List {sz} faces = mesh::select_faces(m, sel, tmem);
	double min_y = double::max;
	double max_y = -double::max;
	sz hits = 0;
	foreach (fi : faces)
	{
		foreach (vi : m.face_indices(fi))
		{
			Vec3d v = m.verts[vi];
			if (v.x >= x_min && v.x <= x_max)
			{
				if (v.y < min_y) min_y = v.y;
				if (v.y > max_y) max_y = v.y;
				hits++;
			}
		}
	}
	test::gt(hits, (sz)0);
	*out_cy = 0.5 * (min_y + max_y);
	*out_dy = max_y - min_y;
}

fn void assert_right_eyeball_inside_socket(PolyMesh* base, PolyMesh* traced) => @pool()
{
	List {sz} eye_faces = mesh::select_faces(traced, mesh::make_tag_selector("eye_*")!!, tmem);
	List {sz} lid_faces = mesh::select_faces(traced, mesh::make_tag_selector("eyelids")!!, tmem);
	List {sz} face_faces = mesh::select_faces(traced, mesh::make_tag_selector("face")!!, tmem);
	test::gt(eye_faces.len(), (sz)0);
	test::gt(lid_faces.len(), (sz)0);

	Aabb3d base_eye_box;
	foreach (fi : mesh::select_faces(base, mesh::make_tag_selector("eye_*")!!, tmem))
	{
		foreach (vi : base.face_indices(fi))
		{
			Vec3d v = base.verts[vi];
			if (v.x > 0.0) base_eye_box.expand(v);
		}
	}
	Aabb3d eye_box;
	foreach (fi : eye_faces)
	{
		foreach (vi : traced.face_indices(fi))
		{
			Vec3d v = traced.verts[vi];
			if (v.x > 0.0) eye_box.expand(v);
		}
	}
	test::eq(base_eye_box.valid, true);
	test::eq(eye_box.valid, true);
	Vec3d eye_c = eye_box.center();
	Vec3d base_sz = base_eye_box.size();
	Vec3d eye_sz = eye_box.size();
	double r_ball = 0.5 * math::max(eye_sz.x, math::max(eye_sz.y, eye_sz.z));

	// Eyeball preserves its exact uniform aspect ratio (never stretched non-uniformly by head X/Z scaling).
	test::eq_approx(eye_sz.x / eye_sz.y, base_sz.x / base_sz.y, delta: 1e-6);
	test::eq_approx(eye_sz.z / eye_sz.y, base_sz.z / base_sz.y, delta: 1e-6);

	Aabb3d lid_box;
	double min_lid_dist = double::max;
	foreach (fi : lid_faces)
	{
		foreach (vi : traced.face_indices(fi))
		{
			Vec3d v = traced.verts[vi];
			if (v.x <= 0.0) continue;
			lid_box.expand(v);
			Vec3d d = v - eye_c;
			double dist = math::sqrt(d.dot(d));
			if (dist < min_lid_dist) min_lid_dist = dist;
		}
	}
	test::eq(lid_box.valid, true);
	test::gt(min_lid_dist, r_ball * 1.00);

	Vec3d lid_c = lid_box.center();
	test::lt(math::abs(eye_c.x - lid_c.x), 0.008);
	test::lt(math::abs(eye_c.y - lid_c.y), 0.008);

	double min_face_dist = double::max;
	foreach (fi : face_faces)
	{
		foreach (vi : traced.face_indices(fi))
		{
			Vec3d v = traced.verts[vi];
			if (v.x <= 0.0) continue;
			Vec3d d = v - eye_c;
			double dist = math::sqrt(d.dot(d));
			if (dist < min_face_dist) min_face_dist = dist;
		}
	}
	test::gt(min_face_dist, r_ball * 1.02);
}

fn void assert_joints_monotonic_and_valid(TurnaroundAnalysis* a)
{
	String[10] names = {
		"shoulder", "chest", "waist", "hip", "mid_thigh",
		"knee", "calf", "ankle", "elbow", "wrist",
	};
	foreach (i, name : names)
	{
		test::eq(a.joints[i].name, name);
		JointLandmark j = a.find_joint(name)!!;
		test::eq(j.name, name);
		test::gt(j.height_frac, 0.0);
		test::lt(j.height_frac, 1.0);
		test::eq_approx(j.height_m, j.height_frac * a.height_m, delta: 1e-9);
		test::gt(j.width_m, 0.0);
		if (a.has_side)
		{
			test::gt(j.depth_m, 0.0);
		}
		else
		{
			test::eq_approx(j.depth_m, 0.0, delta: 1e-12);
		}
	}
	test::@error(a.find_joint("nonexistent"), mesh::TURNAROUND_JOINT_NOT_FOUND);

	JointLandmark ankle = a.find_joint("ankle")!!;
	JointLandmark calf = a.find_joint("calf")!!;
	JointLandmark knee = a.find_joint("knee")!!;
	JointLandmark thigh = a.find_joint("mid_thigh")!!;
	JointLandmark hip = a.find_joint("hip")!!;
	JointLandmark waist = a.find_joint("waist")!!;
	JointLandmark chest = a.find_joint("chest")!!;
	JointLandmark shoulder = a.find_joint("shoulder")!!;

	test::lt(ankle.height_m, calf.height_m);
	test::lt(calf.height_m, knee.height_m);
	test::lt(knee.height_m, thigh.height_m);
	test::lt(thigh.height_m, hip.height_m);
	test::lt(hip.height_m, waist.height_m);
	test::lt(waist.height_m, chest.height_m);
	test::lt(chest.height_m, shoulder.height_m);

	test::lt(ankle.height_frac, calf.height_frac);
	test::lt(calf.height_frac, knee.height_frac);
	test::lt(knee.height_frac, thigh.height_frac);
	test::lt(thigh.height_frac, hip.height_frac);
	test::lt(hip.height_frac, waist.height_frac);
	test::lt(waist.height_frac, chest.height_frac);
	test::lt(chest.height_frac, shoulder.height_frac);
}

module kiln::turnaround_test @test;

import std::collections::list;
import std::core::mem::allocators;
import std::core::test;
import std::io::file;
import std::math;
import image;
import image::png;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln_turnaround_test_helpers;

fn void test_turnaround_jrpg_tpose_alpha_and_dark_backdrop()
{
	for (int variant = 0; variant < 2; variant++)
	{
		SynthMannequinSpec spec = kiln_turnaround_test_helpers::default_jrpg_spec();
		spec.dark_bg = (variant == 1);

		char[] front = kiln_turnaround_test_helpers::make_front_tpose_rgba(&spec, mem);
		defer alloc::free(mem, front);
		char[] side = kiln_turnaround_test_helpers::make_side_profile_rgba(&spec, mem);
		defer alloc::free(mem, side);

		TurnaroundAnalysis a = mesh::analyze_turnaround_rgba(
			front, spec.w, spec.h,
			side, spec.w, spec.h,
			spec.height_m)!!;

		test::eq(a.has_side, true);
		test::eq_approx(a.height_m, spec.height_m, delta: 1e-6);
		test::lt(math::abs(a.px_per_meter - spec.px_per_m), 4.0);
		test::eq_approx(a.crotch_t, spec.crotch_t, delta: 0.015);
		test::eq_approx(a.neck_t, spec.neck_t, delta: 0.015);
		test::eq_approx(a.waist_t, spec.waist_t, delta: 0.025);
		test::eq_approx(a.head_scale, 1.50, delta: 0.12);

		// Confirm outstretched 1.38m T-pose arms do NOT inflate torso widths.
		test::eq_approx(a.shoulder_w_m, spec.shoulder_w, delta: 0.018);
		test::eq_approx(a.waist_w_m, spec.waist_w, delta: 0.010);
		test::eq_approx(a.hip_w_m, spec.hip_w, delta: 0.014);
		test::eq_approx(a.arm_len_ratio, ((spec.total_span - spec.shoulder_w) * 0.5) / (0.38 * spec.height_m), delta: 0.06);

		foreach (tw : a.torso_w)
		{
			test::lt(tw, 0.33);
			test::gt(tw, 0.18);
		}
		foreach (fw : a.full_body_w)
		{
			test::lt(fw, 0.34);
		}

		// Verify single-leg diameter and single-arm vertical diameter profiles.
		test::eq_approx(a.leg_diam_m[0], 0.112, delta: 0.012);
		test::eq_approx(a.leg_diam_m[32], 0.050, delta: 0.010);
		test::eq_approx(a.leg_cx_m[0], 0.078, delta: 0.008);
		test::eq_approx(a.leg_cx_m[32], 0.070, delta: 0.008);
		test::eq_approx(a.leg_depth_m[0], 0.132, delta: 0.012);
		test::eq_approx(a.leg_depth_m[32], 0.062, delta: 0.010);
		test::eq_approx(a.arm_diam_m[0], 0.086, delta: 0.015);
		test::eq_approx(a.arm_diam_m[32], 0.044, delta: 0.010);
		double expected_arm_y = 0.5 * (spec.armpit_t + spec.shoulder_t) * spec.height_m;
		test::eq_approx(a.arm_cy_m[0], expected_arm_y, delta: 0.015);
		test::eq_approx(a.arm_cy_m[16], expected_arm_y, delta: 0.015);
		test::eq_approx(a.arm_cy_m[32], expected_arm_y, delta: 0.015);

		// Verify side-view waist depth & forward S-curve Z shift.
		double u_waist = (spec.waist_t - a.crotch_t) / (a.shoulder_t - a.crotch_t);
		sz kw = (sz)math::clamp(math::round(u_waist * (double)(mesh::TURNAROUND_PROFILE_SAMPLES - 1)), 0.0, (double)(mesh::TURNAROUND_PROFILE_SAMPLES - 1));
		test::eq_approx(a.torso_d[kw], spec.side_waist_d, delta: 0.012);
		test::eq_approx(a.torso_cz[kw], spec.side_waist_cz, delta: 0.012);
	}
}

fn void test_turnaround_side_facing_left_and_apose_with_hair()
{
	// Horizontally mirrored side image (character facing -X) still produces positive +Z forward shift.
	SynthMannequinSpec spec = kiln_turnaround_test_helpers::default_jrpg_spec();
	spec.mirror_side_x = true;
	char[] front = kiln_turnaround_test_helpers::make_front_tpose_rgba(&spec, mem);
	defer alloc::free(mem, front);
	char[] side = kiln_turnaround_test_helpers::make_side_profile_rgba(&spec, mem);
	defer alloc::free(mem, side);

	TurnaroundAnalysis a = mesh::analyze_turnaround_rgba(front, spec.w, spec.h, side, spec.w, spec.h, spec.height_m)!!;
	double u_waist = (spec.waist_t - a.crotch_t) / (a.shoulder_t - a.crotch_t);
	sz kw = (sz)math::clamp(math::round(u_waist * (double)(mesh::TURNAROUND_PROFILE_SAMPLES - 1)), 0.0, (double)(mesh::TURNAROUND_PROFILE_SAMPLES - 1));
	test::eq_approx(a.torso_cz[kw], spec.side_waist_cz, delta: 0.012);

	// A-pose with 35-deg arms and disconnected neck-side hair locks isolates central torso & neck cleanly.
	char[] apose = kiln_turnaround_test_helpers::make_apose_with_hair_rgba(512, 512, mem);
	defer alloc::free(mem, apose);
	TurnaroundAnalysis ap = mesh::analyze_turnaround_rgba(apose, 512, 512, {}, 0, 0, 1.65)!!;
	test::eq(ap.has_side, false);
	test::eq_approx(ap.crotch_t, 0.46, delta: 0.02);
	test::eq_approx(ap.neck_t, 0.85, delta: 0.02);
	test::eq_approx(ap.waist_w_m, 0.24, delta: 0.015);
	test::eq_approx(ap.shoulder_w_m, 0.36, delta: 0.025);
	test::eq_approx(ap.head_d_ratio, 1.0, delta: 1e-9);

	// 8-head realistic adult T-pose (height=1.80m, neck_t=0.867, shoulder=0.42m, waist=0.28m, hip=0.32m).
	SynthMannequinSpec adult = {
		.w = 512,
		.h = 512,
		.px_per_m = 260.0,
		.height_m = 1.80,
		.crotch_t = 0.47,
		.waist_t = 0.62,
		.armpit_t = 0.75,
		.shoulder_t = 0.80,
		.neck_t = 0.867,
		.hip_w = 0.320,
		.waist_w = 0.280,
		.armpit_torso_w = 0.390,
		.shoulder_w = 0.420,
		.head_w = 0.172,
		.neck_w = 0.105,
		.total_span = 1.780,
		.side_hip_d = 0.220,
		.side_waist_d = 0.190,
		.side_chest_d = 0.240,
		.side_head_d = 0.220,
		.side_waist_cz = 0.015,
		.side_chest_cz = 0.005,
		.dark_bg = true,
		.mirror_side_x = false,
	};
	char[] af = kiln_turnaround_test_helpers::make_front_tpose_rgba(&adult, mem);
	defer alloc::free(mem, af);
	TurnaroundAnalysis aa = mesh::analyze_turnaround_rgba(af, adult.w, adult.h, {}, 0, 0, adult.height_m)!!;
	test::eq_approx(aa.crotch_t, 0.47, delta: 0.02);
	test::eq_approx(aa.neck_t, 0.867, delta: 0.02);
	test::eq_approx(aa.head_scale, 1.00, delta: 0.12);
	test::eq_approx(aa.torso_len_ratio, 1.00, delta: 0.10);
	test::eq_approx(aa.leg_len_ratio, 0.98, delta: 0.06);
	test::eq_approx(aa.shoulder_w_m, 0.42, delta: 0.025);
	test::eq_approx(aa.waist_w_m, 0.28, delta: 0.012);
	test::eq_approx(aa.arm_len_ratio, 1.00, delta: 0.08);
}

fn void test_turnaround_fit_silhouette_humanoid_torso()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		SynthMannequinSpec spec = kiln_turnaround_test_helpers::default_jrpg_spec();
		char[] front = kiln_turnaround_test_helpers::make_front_tpose_rgba(&spec, &tracker);
		defer alloc::free(&tracker, front);
		char[] side = kiln_turnaround_test_helpers::make_side_profile_rgba(&spec, &tracker);
		defer alloc::free(&tracker, side);

		HumanoidBaseParams hp = mesh::default_humanoid_base_params();
		hp.height = spec.height_m;
		hp.head_scale = 1.50;
		hp.pose = TPOSE;
		hp.subdivs = 1;
		// Start with much broader adult torso (0.42 shoulders, 0.28 waist) to verify fitting reshapes it.
		hp.shoulder_w = 0.42;
		hp.waist_w = 0.28;
		hp.hip_w = 0.34;

		PolyMesh base = mesh::build_humanoid_base(hp, &tracker)!!;
		defer base.free();

		FaceSelector sel_torso = mesh::make_tag_selector("pelvis|abdomen|chest")!!;
		PolyMesh fitted = mesh::op_fit_silhouette_rgba(
			&base, sel_torso,
			front, spec.w, spec.h,
			side, spec.w, spec.h,
			feather: 0.04, subdivs: 0, allocator: &tracker)!!;
		defer fitted.free();

		MeshInvariants inv = mesh::check_invariants(&fitted);
		test::eq(inv.ok, true);
		test::eq(inv.watertight, true);
		test::eq(inv.non_manifold_edges, (sz)0);
		test::eq(inv.consistent_winding, true);
		test::eq(inv.nan_verts, (sz)0);
		test::eq(inv.degenerate_faces, (sz)0);

		double full_h = base.aabb().size().y;
		double y_waist = spec.waist_t * full_h;
		double y_chest = 0.67 * full_h;

		double waist_wx;
		double waist_wz;
		double waist_cz;
		kiln_turnaround_test_helpers::measure_mesh_cross_section_at_y(
			&fitted, sel_torso, y_waist, &waist_wx, &waist_wz, &waist_cz);
		test::lt(math::abs(waist_wx - spec.waist_w), 0.006);
		test::lt(math::abs(waist_wz - spec.side_waist_d), 0.006);
		test::lt(math::abs(waist_cz - spec.side_waist_cz), 0.006);

		double chest_wx;
		double chest_wz;
		double chest_cz;
		double target_chest_wx = kiln_turnaround_test_helpers::expected_torso_w(&spec, 0.67);
		kiln_turnaround_test_helpers::measure_mesh_cross_section_at_y(
			&fitted, sel_torso, y_chest, &chest_wx, &chest_wz, &chest_cz);
		test::lt(math::abs(chest_wx - target_chest_wx), 0.006);

		// Front-only fitting scales Z naturally instead of squashing Z, and stays watertight 2-manifold.
		PolyMesh fitted_front = mesh::op_fit_silhouette_rgba(
			&base, sel_torso,
			front, spec.w, spec.h,
			{}, 0, 0,
			feather: 0.04, subdivs: 0, allocator: &tracker)!!;
		defer fitted_front.free();
		test::eq(mesh::check_invariants(&fitted_front).ok, true);

		double f_wx;
		double f_wz;
		double f_cz;
		kiln_turnaround_test_helpers::measure_mesh_cross_section_at_y(
			&fitted_front, sel_torso, y_waist, &f_wx, &f_wz, &f_cz);
		test::lt(math::abs(f_wx - spec.waist_w), 0.006);
		test::gt(f_wz, 0.12);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_turnaround_report_dsl_files_and_errors()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		SynthMannequinSpec spec = kiln_turnaround_test_helpers::default_jrpg_spec();
		spec.dark_bg = true;
		char[] front = kiln_turnaround_test_helpers::make_front_tpose_rgba(&spec, &tracker);
		defer alloc::free(&tracker, front);
		char[] side = kiln_turnaround_test_helpers::make_side_profile_rgba(&spec, &tracker);
		defer alloc::free(&tracker, side);

		String front_path = "/tmp/kiln_turnaround_test_front.png";
		String side_path = "/tmp/kiln_turnaround_test_side.png";
		image::Image fimg = { .width = spec.w, .height = spec.h, .bit_depth = 8, .format = RGBA, .pixels = front };
		image::Image simg = { .width = spec.w, .height = spec.h, .bit_depth = 8, .format = RGBA, .pixels = side };
		image::png::save_file(&fimg, front_path)!!;
		image::png::save_file(&simg, side_path)!!;
		defer (void)file::delete(front_path);
		defer (void)file::delete(side_path);

		TurnaroundAnalysis fa = mesh::analyze_turnaround_files(front_path, side_path, spec.height_m)!!;
		test::eq(fa.has_side, true);
		test::eq_approx(fa.waist_w_m, spec.waist_w, delta: 0.010);
		test::eq_approx(fa.shoulder_w_m, spec.shoulder_w, delta: 0.018);

		String report = mesh::format_turnaround_report(&fa, &tracker);
		defer alloc::free(&tracker, report);
		test::gt(report.len, (sz)100);
		test::eq(report.contains("humanoid_base("), true);
		test::eq(report.contains("by_tag(\"pelvis|abdomen|chest\")"), true);
		test::eq(report.contains("mode=\"target\""), true);

		// Verify the generated .kiln snippet from the report evaluates cleanly in Evaluator.
		sz code_idx = report.index_of("body = humanoid_base(")!!;
		String dsl_code = report[code_idx..];
		Evaluator ev;
		ev.init(&tracker);
		defer ev.free();
		EvalResult res = ev.eval(dsl_code);
		defer res.free();
		assert(res.ok, "Generated .kiln report snippet failed eval: %s", res.error);
		ScenePart* body = ev.scene.find_part("body")!!;
		test::eq(mesh::check_invariants(&body.mesh).ok, true);

		PolyMesh fitted = mesh::op_fit_silhouette_files(
			&body.mesh,
			mesh::make_tag_selector("pelvis|abdomen|chest")!!,
			front_path, side_path,
			0.04, 0, &tracker)!!;
		defer fitted.free();
		test::eq(mesh::check_invariants(&fitted).ok, true);

		// Error cases.
		char[64] tiny;
		test::@error(mesh::analyze_turnaround_rgba(tiny[..], 4, 4, {}, 0, 0, 1.6), mesh::TURNAROUND_EMPTY_MASK);
		test::@error(mesh::analyze_turnaround_rgba(tiny[..], 10, 10, {}, 0, 0, 1.6), mesh::INVALID_TURNAROUND_IMAGE);
		test::@error(mesh::analyze_turnaround_rgba(front, spec.w, spec.h, {}, 0, 0, -1.0), mesh::INVALID_TURNAROUND_IMAGE);
		test::@error(mesh::analyze_turnaround_files("/tmp/kiln_missing_turnaround_999.png"), mesh::INVALID_TURNAROUND_IMAGE);
		test::@error(
			mesh::op_fit_silhouette_rgba(&body.mesh, mesh::make_tag_selector("missing_tag")!!, front, spec.w, spec.h),
			mesh::INVALID_SILHOUETTE_ARGS);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_turnaround_limb_centerlines_and_pin_ends()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		// Verify A-pose arm Y slope and front-only leg depth fallback + wide-stance leg_cx_m.
		char[] apose = kiln_turnaround_test_helpers::make_apose_with_hair_rgba(512, 512, &tracker);
		defer alloc::free(&tracker, apose);
		TurnaroundAnalysis ap = mesh::analyze_turnaround_rgba(apose, 512, 512, {}, 0, 0, 1.65)!!;
		test::gt(ap.arm_cy_m[0], ap.arm_cy_m[16]);
		test::gt(ap.arm_cy_m[16], ap.arm_cy_m[32]);
		test::gt(ap.arm_cy_m[0] - ap.arm_cy_m[32], 0.14);
		test::eq_approx(ap.leg_cx_m[16], 0.085, delta: 0.010);
		test::eq_approx(ap.leg_depth_m[16], ap.leg_diam_m[16] * 1.08, delta: 1e-4);

		// Verify pin_ends=true keeps pelvis bottom and chest top boundary rings smoothly welded with zero step.
		SynthMannequinSpec spec = kiln_turnaround_test_helpers::default_jrpg_spec();
		char[] front = kiln_turnaround_test_helpers::make_front_tpose_rgba(&spec, &tracker);
		defer alloc::free(&tracker, front);
		char[] side = kiln_turnaround_test_helpers::make_side_profile_rgba(&spec, &tracker);
		defer alloc::free(&tracker, side);

		HumanoidBaseParams hp = mesh::default_humanoid_base_params();
		hp.height = spec.height_m;
		hp.head_scale = 1.50;
		hp.pose = TPOSE;
		hp.subdivs = 1;
		hp.shoulder_w = 0.44;
		hp.waist_w = 0.30;
		hp.hip_w = 0.36;

		PolyMesh base = mesh::build_humanoid_base(hp, &tracker)!!;
		defer base.free();

		FaceSelector sel_torso = mesh::make_tag_selector("pelvis|abdomen|chest")!!;
		PolyMesh unpinned = mesh::op_fit_silhouette_rgba(
			&base, sel_torso,
			front, spec.w, spec.h,
			side, spec.w, spec.h,
			feather: 0.04, subdivs: 0, allocator: &tracker, pin_ends: false)!!;
		defer unpinned.free();

		PolyMesh pinned = mesh::op_fit_silhouette_rgba(
			&base, sel_torso,
			front, spec.w, spec.h,
			side, spec.w, spec.h,
			feather: 0.04, subdivs: 0, allocator: &tracker, pin_ends: true)!!;
		defer pinned.free();

		MeshInvariants inv = mesh::check_invariants(&pinned);
		test::eq(inv.ok, true);
		test::eq(inv.watertight, true);
		test::eq(inv.boundary_edges, (sz)0);
		test::eq(inv.non_manifold_edges, (sz)0);
		test::eq(inv.consistent_winding, true);

		Aabb3d torso_box = mesh::region_aabb(&base, sel_torso);
		List {sz} torso_faces = mesh::select_faces(&base, sel_torso, &tracker);
		defer torso_faces.free();
		bool[] in_torso = alloc::new_array(&tracker, bool, base.verts.len());
		defer alloc::free(&tracker, in_torso);
		foreach (fi : torso_faces)
		{
			foreach (vi : base.face_indices(fi)) in_torso[vi] = true;
		}

		double max_pin_bot_jump = 0.0;
		double max_pin_top_jump = 0.0;
		double max_unpin_top_jump = 0.0;
		for (sz vi = 0; vi < base.verts.len(); vi++)
		{
			if (!in_torso[vi]) continue;
			Vec3d b = base.verts[vi];
			Vec3d p_disp = pinned.verts[vi] - b;
			Vec3d u_disp = unpinned.verts[vi] - b;
			double d_pin = math::sqrt(p_disp.dot(p_disp));
			double d_unpin = math::sqrt(u_disp.dot(u_disp));
			if (b.y <= torso_box.min.y + 1e-7 && d_pin > max_pin_bot_jump) max_pin_bot_jump = d_pin;
			if (b.y >= torso_box.max.y - 1e-7)
			{
				if (d_pin > max_pin_top_jump) max_pin_top_jump = d_pin;
				if (d_unpin > max_unpin_top_jump) max_unpin_top_jump = d_unpin;
			}
		}
		test::lt(max_pin_bot_jump, 1e-7);
		test::lt(max_pin_top_jump, 1e-7);
		test::gt(max_unpin_top_jump, 0.01);

		// Interior waist still fits the target accurately when pin_ends=true.
		double waist_wx;
		double waist_wz;
		double waist_cz;
		kiln_turnaround_test_helpers::measure_mesh_cross_section_at_y(
			&pinned, sel_torso, spec.waist_t * base.aabb().size().y, &waist_wx, &waist_wz, &waist_cz);
		test::lt(math::abs(waist_wx - spec.waist_w), 0.008);
		test::lt(math::abs(waist_wz - spec.side_waist_d), 0.008);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_turnaround_trace_whole_body_and_eyeballs()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		SynthMannequinSpec spec = kiln_turnaround_test_helpers::default_jrpg_spec();
		spec.height_m = 1.60;
		spec.waist_w = 0.200;
		spec.hip_w = 0.295;
		spec.shoulder_w = 0.340;
		spec.armpit_t = 0.725;
		spec.shoulder_t = 0.785;
		spec.neck_t = 0.815;
		spec.head_w = 0.210;
		spec.side_head_d = 0.215;

		double target_leg_cx_top = 0.088;
		double target_leg_cx_ank = 0.125;
		double target_leg_scale = 0.85;
		double target_arm_scale = 0.85;
		double target_arm_mid_t = 0.755;

		char[] front = kiln_turnaround_test_helpers::make_custom_tpose_rgba(
			&spec, target_leg_cx_top, target_leg_cx_ank, target_leg_scale, target_arm_scale, target_arm_mid_t, &tracker);
		defer alloc::free(&tracker, front);
		char[] side = kiln_turnaround_test_helpers::make_side_profile_rgba(&spec, &tracker);
		defer alloc::free(&tracker, side);

		TurnaroundAnalysis ref_a = mesh::analyze_turnaround_rgba(
			front, spec.w, spec.h,
			side, spec.w, spec.h,
			spec.height_m)!!;
		test::eq_approx(ref_a.leg_cx_m[32], target_leg_cx_ank, delta: 0.010);

		HumanoidBaseParams hp = mesh::default_humanoid_base_params();
		hp.height = spec.height_m;
		hp.head_scale = 1.40;
		hp.pose = TPOSE;
		hp.subdivs = 1;
		hp.shoulder_w = 0.44;
		hp.waist_w = 0.31;
		hp.hip_w = 0.36;
		hp.limb_thick = 1.25;
		hp.hip_spacing = 0.82;
		hp.head.include_eyes = true;
		hp.head.head_w = 0.88;
		hp.head.head_d = 0.88;

		PolyMesh base = mesh::build_humanoid_base(hp, &tracker)!!;
		defer base.free();

		PolyMesh traced = mesh::op_trace_turnaround_rgba(
			&base, front, spec.w, spec.h,
			side, spec.w, spec.h,
			strength: 1.0, smooth_iters: 2, allocator: &tracker)!!;
		defer traced.free();

		MeshInvariants inv = mesh::check_invariants(&traced);
		test::eq(inv.ok, true);
		test::eq(inv.watertight, true);
		test::eq(inv.boundary_edges, (sz)0);
		test::eq(inv.non_manifold_edges, (sz)0);
		test::eq(inv.consistent_winding, true);
		test::eq(inv.nan_verts, (sz)0);
		test::eq(inv.degenerate_faces, (sz)0);
		test::gt(inv.volume, 0.0);

		// Grounding and X=0 symmetry preserved.
		Aabb3d base_box = base.aabb();
		Aabb3d traced_box = traced.aabb();
		test::eq_approx(traced_box.min.y, base_box.min.y, delta: 1e-6);
		test::eq_approx(traced_box.min.x + traced_box.max.x, 0.0, delta: 1e-5);

		// Eyeballs stay spherical and centered inside orbital sockets with zero cheek/lid poke-through.
		kiln_turnaround_test_helpers::assert_right_eyeball_inside_socket(&base, &traced);

		// Torso waist moves closer to target width/depth/S-curve shift.
		FaceSelector sel_torso = mesh::make_tag_selector("pelvis|abdomen|chest")!!;
		double y_waist = spec.waist_t * spec.height_m;
		double bw_x;
		double bw_z;
		double bw_cz;
		double tw_x;
		double tw_z;
		double tw_cz;
		kiln_turnaround_test_helpers::measure_mesh_cross_section_at_y(&base, sel_torso, y_waist, &bw_x, &bw_z, &bw_cz);
		kiln_turnaround_test_helpers::measure_mesh_cross_section_at_y(&traced, sel_torso, y_waist, &tw_x, &tw_z, &tw_cz);
		test::lt(math::abs(tw_x - spec.waist_w), math::abs(bw_x - spec.waist_w) * 0.35);
		test::lt(math::abs(tw_z - spec.side_waist_d), 0.014);
		test::lt(math::abs(tw_cz - spec.side_waist_cz), 0.012);

		// Leg thickness & ankle/foot X stance move closer to target without shearing the foot.
		FaceSelector sel_shin = mesh::make_tag_selector("shin")!!;
		FaceSelector sel_foot = mesh::make_tag_selector("foot")!!;
		double b_calf_wx;
		double b_calf_wz;
		double b_calf_cz;
		double t_calf_wx;
		double t_calf_wz;
		double t_calf_cz;
		// Select right leg only around mid-calf height (`~0.20 * H`).
		double y_calf = 0.20 * spec.height_m;
		kiln_turnaround_test_helpers::measure_mesh_cross_section_at_y(&base, sel_shin, y_calf, &b_calf_wx, &b_calf_wz, &b_calf_cz);
		kiln_turnaround_test_helpers::measure_mesh_cross_section_at_y(&traced, sel_shin, y_calf, &t_calf_wx, &t_calf_wz, &t_calf_cz);
		double b_foot_cx;
		double b_foot_sx;
		double t_foot_cx;
		double t_foot_sx;
		kiln_turnaround_test_helpers::measure_selector_x_span(&base, sel_foot, true, &b_foot_cx, &b_foot_sx);
		kiln_turnaround_test_helpers::measure_selector_x_span(&traced, sel_foot, true, &t_foot_cx, &t_foot_sx);
		test::lt(math::abs(t_foot_cx - ref_a.leg_cx_m[32]), math::abs(b_foot_cx - ref_a.leg_cx_m[32]) * 0.4);
		test::lt(t_calf_wz, b_calf_wz);
		test::lt(math::abs(t_foot_sx - b_foot_sx), 0.010);

		// Arm thickness and Y height move closer to target.
		FaceSelector sel_arm = mesh::make_tag_selector("upper_arm|forearm")!!;
		FaceSelector sel_hand = mesh::make_tag_selector("wrist|palm")!!;
		double b_arm_cy;
		double b_arm_dy;
		double t_arm_cy;
		double t_arm_dy;
		kiln_turnaround_test_helpers::measure_limb_y_extent_at_x(&base, sel_arm, 0.42, 0.62, &b_arm_cy, &b_arm_dy);
		kiln_turnaround_test_helpers::measure_limb_y_extent_at_x(&traced, sel_arm, 0.42, 0.62, &t_arm_cy, &t_arm_dy);
		test::lt(t_arm_dy, b_arm_dy);
		test::lt(math::abs(t_arm_cy - ref_a.arm_cy_m[24]), math::abs(b_arm_cy - ref_a.arm_cy_m[24]) * 0.45);
		Aabb3d b_hand_box = mesh::region_aabb(&base, sel_hand);
		Aabb3d t_hand_box = mesh::region_aabb(&traced, sel_hand);
		test::lt(math::abs(t_hand_box.center().y - ref_a.arm_cy_m[32]), math::abs(b_hand_box.center().y - ref_a.arm_cy_m[32]) * 0.35);

		// Head width expands gently toward wider reference skull.
		FaceSelector sel_head = mesh::make_tag_selector("face|scalp")!!;
		Aabb3d b_hbox = mesh::region_aabb(&base, sel_head);
		Aabb3d t_hbox = mesh::region_aabb(&traced, sel_head);
		test::gt(t_hbox.size().x, b_hbox.size().x * 1.05);

		// Front-only trace, strength=0.0 clone, file wrapper, untagged fallback, and error validation.
		PolyMesh traced_front = mesh::op_trace_turnaround_rgba(
			&base, front, spec.w, spec.h, {}, 0, 0, strength: 1.0, smooth_iters: 2, allocator: &tracker)!!;
		defer traced_front.free();
		test::eq(mesh::check_invariants(&traced_front).ok, true);
		kiln_turnaround_test_helpers::assert_right_eyeball_inside_socket(&base, &traced_front);

		PolyMesh cloned = mesh::op_trace_turnaround_rgba(
			&base, front, spec.w, spec.h, side, spec.w, spec.h, strength: 0.0, smooth_iters: 2, allocator: &tracker)!!;
		defer cloned.free();
		test::eq(cloned.verts.len(), base.verts.len());
		test::eq_approx(cloned.verts[0].x, base.verts[0].x, delta: 1e-12);
		test::eq_approx(cloned.verts[0].y, base.verts[0].y, delta: 1e-12);

		String front_path = "/tmp/kiln_trace_test_front.png";
		String side_path = "/tmp/kiln_trace_test_side.png";
		image::Image fimg = { .width = spec.w, .height = spec.h, .bit_depth = 8, .format = RGBA, .pixels = front };
		image::Image simg = { .width = spec.w, .height = spec.h, .bit_depth = 8, .format = RGBA, .pixels = side };
		image::png::save_file(&fimg, front_path)!!;
		image::png::save_file(&simg, side_path)!!;
		defer (void)file::delete(front_path);
		defer (void)file::delete(side_path);

		PolyMesh file_traced = mesh::op_trace_turnaround_files(&base, front_path, side_path, 0.85, 2, &tracker)!!;
		defer file_traced.free();
		test::eq(mesh::check_invariants(&file_traced).ok, true);

		// Shrinking head width & depth (`scale_x < 1`, `scale_z < 1`) must also keep eyeballs cleanly inside sockets.
		SynthMannequinSpec narrow_spec = spec;
		narrow_spec.head_w = 0.145;
		narrow_spec.side_head_d = 0.145;
		char[] narrow_front = kiln_turnaround_test_helpers::make_custom_tpose_rgba(
			&narrow_spec, 0.075, 0.068, 0.78, 0.80, 0.74, &tracker);
		defer alloc::free(&tracker, narrow_front);
		char[] narrow_side = kiln_turnaround_test_helpers::make_side_profile_rgba(&narrow_spec, &tracker);
		defer alloc::free(&tracker, narrow_side);

		HumanoidBaseParams wide_head_hp = hp;
		wide_head_hp.head.head_w = 1.25;
		wide_head_hp.head.head_d = 1.25;
		PolyMesh wide_head_base = mesh::build_humanoid_base(wide_head_hp, &tracker)!!;
		defer wide_head_base.free();
		PolyMesh narrow_traced = mesh::op_trace_turnaround_rgba(
			&wide_head_base, narrow_front, narrow_spec.w, narrow_spec.h,
			narrow_side, narrow_spec.w, narrow_spec.h,
			strength: 1.0, smooth_iters: 2, allocator: &tracker)!!;
		defer narrow_traced.free();
		test::eq(mesh::check_invariants(&narrow_traced).ok, true);
		kiln_turnaround_test_helpers::assert_right_eyeball_inside_socket(&wide_head_base, &narrow_traced);
		test::lt(mesh::region_aabb(&narrow_traced, sel_head).size().x, mesh::region_aabb(&wide_head_base, sel_head).size().x * 0.92);

		// A-pose mesh, subdivs=0, strength=1.35, smooth_iters=4, and include_eyes=false stay watertight 2-manifold.
		HumanoidBaseParams apose_hp = hp;
		apose_hp.pose = APOSE;
		apose_hp.subdivs = 0;
		apose_hp.head.include_eyes = false;
		PolyMesh apose_base = mesh::build_humanoid_base(apose_hp, &tracker)!!;
		defer apose_base.free();
		char[] apose_front = kiln_turnaround_test_helpers::make_apose_with_hair_rgba(512, 512, &tracker);
		defer alloc::free(&tracker, apose_front);
		PolyMesh apose_traced = mesh::op_trace_turnaround_rgba(
			&apose_base, apose_front, 512, 512, {}, 0, 0,
			strength: 1.35, smooth_iters: 4, allocator: &tracker)!!;
		defer apose_traced.free();
		MeshInvariants ap_inv = mesh::check_invariants(&apose_traced);
		test::eq(ap_inv.ok, true);
		test::eq(ap_inv.watertight, true);
		test::eq(ap_inv.non_manifold_edges, (sz)0);
		test::eq(ap_inv.consistent_winding, true);

		// Untagged mesh fallback path.
		PolyMesh box_src = mesh::prim_box(0.4, 1.6, 0.3, &tracker)!!;
		defer box_src.free();
		mesh::op_ground(&box_src, 0.0);
		PolyMesh box_sub = mesh::op_subdivide_linear(&box_src, 2, &tracker)!!;
		defer box_sub.free();
		PolyMesh box_traced = mesh::op_trace_turnaround_rgba(
			&box_sub, front, spec.w, spec.h, {}, 0, 0, strength: 1.0, smooth_iters: 1, allocator: &tracker)!!;
		defer box_traced.free();
		test::eq(mesh::check_invariants(&box_traced).ok, true);

		test::@error(mesh::op_trace_turnaround_rgba(&base, front, spec.w, spec.h, {}, 0, 0, -0.1, 2), mesh::INVALID_SILHOUETTE_ARGS);
		test::@error(mesh::op_trace_turnaround_rgba(&base, front, spec.w, spec.h, {}, 0, 0, 1.6, 2), mesh::INVALID_SILHOUETTE_ARGS);
		test::@error(mesh::op_trace_turnaround_rgba(&base, front, spec.w, spec.h, {}, 0, 0, 1.0, -1), mesh::INVALID_SILHOUETTE_ARGS);
		test::@error(mesh::op_trace_turnaround_rgba(&base, front, spec.w, spec.h, {}, 0, 0, 1.0, 13), mesh::INVALID_SILHOUETTE_ARGS);
		test::@error(mesh::op_trace_turnaround_files(&base, "/tmp/kiln_missing_trace_999.png"), mesh::INVALID_TURNAROUND_IMAGE);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_turnaround_joint_landmarks_and_report()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		// 1. T-pose front + side turnaround populates ordered joint heights, widths, depths, and report section.
		SynthMannequinSpec spec = kiln_turnaround_test_helpers::default_jrpg_spec();
		char[] front = kiln_turnaround_test_helpers::make_front_tpose_rgba(&spec, &tracker);
		defer alloc::free(&tracker, front);
		char[] side = kiln_turnaround_test_helpers::make_side_profile_rgba(&spec, &tracker);
		defer alloc::free(&tracker, side);

		TurnaroundAnalysis a = mesh::analyze_turnaround_rgba(
			front, spec.w, spec.h, side, spec.w, spec.h, spec.height_m)!!;
		kiln_turnaround_test_helpers::assert_joints_monotonic_and_valid(&a);

		JointLandmark ankle = a.find_joint("ankle")!!;
		JointLandmark calf = a.find_joint("calf")!!;
		JointLandmark knee = a.find_joint("knee")!!;
		JointLandmark thigh = a.find_joint("mid_thigh")!!;
		JointLandmark waist = a.find_joint("waist")!!;
		JointLandmark chest = a.find_joint("chest")!!;
		JointLandmark shoulder = a.find_joint("shoulder")!!;
		JointLandmark elbow = a.find_joint("elbow")!!;
		JointLandmark wrist = a.find_joint("wrist")!!;

		test::gt(calf.width_m, ankle.width_m);
		test::gt(calf.width_m, knee.width_m);
		test::gt(thigh.width_m, knee.width_m);
		test::gt(chest.width_m, waist.width_m);
		test::lt(shoulder.width_m, elbow.width_m);
		test::lt(elbow.width_m, wrist.width_m);
		test::lt(wrist.width_m, spec.total_span);

		double expected_arm_y = 0.5 * (spec.armpit_t + spec.shoulder_t) * spec.height_m;
		test::eq_approx(elbow.height_m, expected_arm_y, delta: 0.015);
		test::eq_approx(wrist.height_m, expected_arm_y, delta: 0.015);

		String report = mesh::format_turnaround_report(&a, &tracker);
		defer alloc::free(&tracker, report);
		test::eq(report.contains("joints:"), true);
		foreach (j : a.joints) test::eq(report.contains(j.name), true);
		sz joints_idx = report.index_of("joints:")!!;
		sz dsl_idx = report.index_of("body = humanoid_base(")!!;
		test::lt(joints_idx, dsl_idx);

		// 2. Front-only A-pose turnaround: zero depths, sloped arm heights (elbow > wrist), wider wrist span.
		char[] apose = kiln_turnaround_test_helpers::make_apose_with_hair_rgba(512, 512, &tracker);
		defer alloc::free(&tracker, apose);
		TurnaroundAnalysis ap = mesh::analyze_turnaround_rgba(apose, 512, 512, {}, 0, 0, 1.65)!!;
		kiln_turnaround_test_helpers::assert_joints_monotonic_and_valid(&ap);

		JointLandmark ap_elbow = ap.find_joint("elbow")!!;
		JointLandmark ap_wrist = ap.find_joint("wrist")!!;
		test::gt(ap_elbow.height_m, ap_wrist.height_m);
		test::lt(ap_elbow.width_m, ap_wrist.width_m);

		String ap_report = mesh::format_turnaround_report(&ap, &tracker);
		defer alloc::free(&tracker, ap_report);
		test::eq(ap_report.contains("joints:"), true);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
