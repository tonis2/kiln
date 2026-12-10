module kiln_noise_test @test;

import std::core::test;
import std::io;
import std::math;
import kiln::kmath;
import kiln::tex;

fn void test_noise_ranges_and_determinism()
{
	float min_fbm = 10.0f;
	float max_fbm = -10.0f;
	float min_ridge = 10.0f;
	float max_ridge = -10.0f;
	float min_warp = 10.0f;
	float max_warp = -10.0f;

	for (int i = 0; i < 200; i++)
	{
		Vec3f p = { (float)i * 0.137f, (float)i * 0.271f - 3.2f, (float)i * 0.089f + 1.5f };
		float p01 = kmath::perlin3_01(p, 7);
		test::ge(p01, 0.0f);
		test::le(p01, 1.0f);
		test::eq(p01, kmath::perlin3_01(p, 7));

		float f = kmath::fbm3(p, 4, 11);
		float r = kmath::ridged3(p, 3, 13);
		float w = kmath::warped_fbm3(p, 0.6f, 3, 19);
		Vec2f c = kmath::worley3(p, 23);
		float ce = kmath::worley_edge3(p, 23);
		float b = kmath::brushed3(p, { 4.0f, 32.0f, 32.0f }, 29);
		float s = kmath::scratches3(p, 8.0f, 31);

		test::ge(f, 0.0f); test::le(f, 1.0f);
		test::ge(r, 0.0f); test::le(r, 1.0f);
		test::ge(w, 0.0f); test::le(w, 1.0f);
		test::ge(c.x, 0.0f); test::le(c.x, 1.0f);
		test::ge(c.y, 0.0f); test::le(c.y, 1.0f);
		test::ge(ce, 0.0f); test::le(ce, 1.0f);
		test::ge(b, 0.0f); test::le(b, 1.0f);
		test::ge(s, 0.0f); test::le(s, 1.0f);

		if (f < min_fbm) min_fbm = f;
		if (f > max_fbm) max_fbm = f;
		if (r < min_ridge) min_ridge = r;
		if (r > max_ridge) max_ridge = r;
		if (w < min_warp) min_warp = w;
		if (w > max_warp) max_warp = w;
	}

	// Ensure non-constant spatial variation.
	test::gt(max_fbm - min_fbm, 0.2f);
	test::gt(max_ridge - min_ridge, 0.2f);
	test::gt(max_warp - min_warp, 0.2f);
}

fn void test_smoothstep_ascending_and_descending()
{
	test::eq_approx(kmath::smoothstep_f(0.2f, 0.8f, 0.0f), 0.0, delta: 1e-6);
	test::eq_approx(kmath::smoothstep_f(0.2f, 0.8f, 0.5f), 0.5, delta: 1e-6);
	test::eq_approx(kmath::smoothstep_f(0.2f, 0.8f, 1.0f), 1.0, delta: 1e-6);
	// Descending ramp (like ground grime smoothstep(0.22, 0.0, by)).
	test::eq_approx(kmath::smoothstep_f(0.22f, 0.0f, 0.0f), 1.0, delta: 1e-6);
	test::eq_approx(kmath::smoothstep_f(0.22f, 0.0f, 0.22f), 0.0, delta: 1e-6);
	test::eq_approx(kmath::smoothstep_f(0.22f, 0.0f, 0.11f), 0.5, delta: 1e-6);
}

fn void test_baked_maps_init_and_free()
{
	BakedMaps maps;
	maps.init(16, 16, mem);
	defer maps.free();
	test::eq(maps.position.len, 256);
	test::eq_approx(maps.ao[0], 1.0, delta: 1e-6);
	test::eq_approx(maps.normal[0].y, 1.0, delta: 1e-6);
	test::eq_approx(maps.tangent[0].w, 1.0, delta: 1e-6);
}

fn void test_pbr_micro_noise_ranges_determinism_and_seeds()
{
	Vec3f[6] extreme_pts = {
		{ 0.0f, 0.0f, 0.0f },
		{ -1234.5f, 567.8f, -890.1f },
		{ 4200.3f, -3100.7f, 2500.9f },
		{ -0.0001f, -0.0001f, -0.0001f },
		{ 99.999f, -100.001f, 50.5f },
		{ -777.25f, -333.75f, 888.125f },
	};

	foreach (p : extreme_pts)
	{
		float fa = kmath::fbm_aniso3(p, { 3.0f, 18.0f, 18.0f }, 5, 11);
		float hm = kmath::hammered3(p, 24.0f, 1.0f, 17);
		Vec4f wg = kmath::wood_grain3(p, 18.0f, 140.0f, 0.45f, 0.25f, 23);
		float mp = kmath::micro_pitting3(p, 65.0f, 0.45f, 29);
		float gs = kmath::grunge_stains3(p, 8.0f, 37);

		assert(math::is_finite(fa)); test::ge(fa, 0.0f); test::le(fa, 1.0f);
		assert(math::is_finite(hm)); test::ge(hm, 0.0f); test::le(hm, 1.0f);
		assert(math::is_finite(wg.x)); test::ge(wg.x, 0.0f); test::le(wg.x, 1.0f);
		assert(math::is_finite(wg.y)); test::ge(wg.y, 0.0f); test::le(wg.y, 1.0f);
		assert(math::is_finite(wg.z)); test::ge(wg.z, 0.0f); test::le(wg.z, 1.0f);
		assert(math::is_finite(wg.w)); test::ge(wg.w, 0.0f); test::le(wg.w, 1.0f);
		assert(math::is_finite(mp)); test::ge(mp, 0.0f); test::le(mp, 1.0f);
		assert(math::is_finite(gs)); test::ge(gs, 0.0f); test::le(gs, 1.0f);

		// Bit-exact determinism.
		test::eq(fa, kmath::fbm_aniso3(p, { 3.0f, 18.0f, 18.0f }, 5, 11));
		test::eq(hm, kmath::hammered3(p, 24.0f, 1.0f, 17));
		Vec4f wg2 = kmath::wood_grain3(p, 18.0f, 140.0f, 0.45f, 0.25f, 23);
		test::eq(wg.x, wg2.x);
		test::eq(wg.y, wg2.y);
		test::eq(wg.z, wg2.z);
		test::eq(wg.w, wg2.w);
		test::eq(mp, kmath::micro_pitting3(p, 65.0f, 0.45f, 29));
		test::eq(gs, kmath::grunge_stains3(p, 8.0f, 37));
	}

	// Out-of-range parameters clamp safely without NaN.
	Vec3f q = { 0.41f, -0.73f, 1.19f };
	float fa_lo = kmath::fbm_aniso3(q, { 4.0f, 4.0f, 4.0f }, -3, 5);
	float fa_hi = kmath::fbm_aniso3(q, { 4.0f, 4.0f, 4.0f }, 99, 5);
	test::eq(fa_lo, kmath::fbm_aniso3(q, { 4.0f, 4.0f, 4.0f }, 1, 5));
	test::eq(fa_hi, kmath::fbm_aniso3(q, { 4.0f, 4.0f, 4.0f }, 8, 5));
	test::eq(kmath::hammered3(q, 24.0f, -1.0f, 5), 1.0f);
	test::eq(kmath::micro_pitting3(q, 65.0f, -0.5f, 5), 0.0f);

	// Distinct seeds produce distinct outputs for all 5 functions.
	float diff_fa = 0.0f;
	float diff_hm = 0.0f;
	float diff_wg = 0.0f;
	float diff_mp = 0.0f;
	float diff_gs = 0.0f;
	for (int i = 0; i < 400; i++)
	{
		Vec3f p = { (float)i * 0.023f - 4.1f, (float)i * 0.017f - 2.3f, (float)i * 0.031f + 0.7f };
		diff_fa += math::abs(kmath::fbm_aniso3(p, { 4.0f, 24.0f, 24.0f }, 5, 1) - kmath::fbm_aniso3(p, { 4.0f, 24.0f, 24.0f }, 5, 919));
		diff_hm += math::abs(kmath::hammered3(p, 24.0f, 1.0f, 1) - kmath::hammered3(p, 24.0f, 1.0f, 919));
		Vec4f w1 = kmath::wood_grain3(p, 18.0f, 140.0f, 0.45f, 0.35f, 1);
		Vec4f w2 = kmath::wood_grain3(p, 18.0f, 140.0f, 0.45f, 0.35f, 919);
		diff_wg += math::abs(w1.x - w2.x) + math::abs(w1.y - w2.y) + math::abs(w1.z - w2.z);
		diff_mp += math::abs(kmath::micro_pitting3(p, 65.0f, 0.6f, 1) - kmath::micro_pitting3(p, 65.0f, 0.6f, 919));
		diff_gs += math::abs(kmath::grunge_stains3(p, 8.0f, 1) - kmath::grunge_stains3(p, 8.0f, 919));
	}
	test::gt(diff_fa, 1.0f);
	test::gt(diff_hm, 1.0f);
	test::gt(diff_wg, 5.0f);
	test::gt(diff_mp, 1.0f);
	test::gt(diff_gs, 5.0f);
}

fn void test_fbm_aniso3_stretch_and_octaves()
{
	Vec3f scale = { 2.0f, 32.0f, 32.0f };
	float step = 0.015f;
	float dx_sum = 0.0f;
	float dy_sum = 0.0f;
	float dz_sum = 0.0f;
	int samples = 200;

	for (int i = 0; i < samples; i++)
	{
		Vec3f p = { (float)i * 0.071f - 3.5f, (float)i * 0.053f + 1.2f, (float)i * 0.037f - 0.8f };
		float base = kmath::fbm_aniso3(p, scale, 5, 42);
		test::ge(base, 0.0f);
		test::le(base, 1.0f);
		dx_sum += math::abs(kmath::fbm_aniso3(p + (Vec3f){ step, 0.0f, 0.0f }, scale, 5, 42) - base);
		dy_sum += math::abs(kmath::fbm_aniso3(p + (Vec3f){ 0.0f, step, 0.0f }, scale, 5, 42) - base);
		dz_sum += math::abs(kmath::fbm_aniso3(p + (Vec3f){ 0.0f, 0.0f, step }, scale, 5, 42) - base);
	}
	// Low-scale X axis stretches much longer than high-scale Y and Z axes.
	test::gt(dy_sum, dx_sum * 4.0f);
	test::gt(dz_sum, dx_sum * 4.0f);

	// More octaves inject substantially higher fine-scale detail variance.
	float fine_step = 0.008f;
	float var1 = 0.0f;
	float var6 = 0.0f;
	Vec3f iso_scale = { 4.0f, 4.0f, 4.0f };
	for (int i = 0; i < 256; i++)
	{
		Vec3f p = { (float)i * fine_step, 0.37f, -0.61f };
		Vec3f pn = { (float)(i + 1) * fine_step, 0.37f, -0.61f };
		float d1 = kmath::fbm_aniso3(pn, iso_scale, 1, 77) - kmath::fbm_aniso3(p, iso_scale, 1, 77);
		float d6 = kmath::fbm_aniso3(pn, iso_scale, 6, 77) - kmath::fbm_aniso3(p, iso_scale, 6, 77);
		var1 += d1 * d1;
		var6 += d6 * d6;
	}
	test::gt(var6, var1 * 2.0f);
}

fn void test_hammered3_continuity_variance_and_depth()
{
	float min_v = 10.0f;
	float max_v = -10.0f;
	float max_jump = 0.0f;
	float max_kink = 0.0f;
	float eps = 1e-4f;

	// Dense scan explicitly crossing many integer cell boundaries in X, Y, and Z.
	for (int i = 0; i < 600; i++)
	{
		float t = (float)i * 0.0017f - 0.5f;
		Vec3f p = { t, t * 0.73f + 0.125f, -t * 0.41f + 0.333f };
		float hm = kmath::hammered3(p, 24.0f, 1.0f, 101);
		assert(math::is_finite(hm));
		test::ge(hm, 0.0f);
		test::le(hm, 1.0f);
		if (hm < min_v) min_v = hm;
		if (hm > max_v) max_v = hm;

		// Check C1 continuity along X across cell walls (exact integer boundaries included).
		float hm_prev = kmath::hammered3(p - (Vec3f){ eps, 0.0f, 0.0f }, 24.0f, 1.0f, 101);
		float hm_next = kmath::hammered3(p + (Vec3f){ eps, 0.0f, 0.0f }, 24.0f, 1.0f, 101);
		float jump = math::abs(hm_next - hm);
		float second_diff = math::abs(hm_next - 2.0f * hm + hm_prev);
		if (jump > max_jump) max_jump = jump;
		if (second_diff > max_kink) max_kink = second_diff;
	}

	// Also probe exact Worley cell boundary crossings q.x = k for integer k.
	for (int k = -5; k <= 5; k++)
	{
		float bx = (float)k / 24.0f;
		Vec3f p = { bx, 0.137f, -0.291f };
		float left = kmath::hammered3(p - (Vec3f){ eps, 0.0f, 0.0f }, 24.0f, 1.0f, 101);
		float mid = kmath::hammered3(p, 24.0f, 1.0f, 101);
		float right = kmath::hammered3(p + (Vec3f){ eps, 0.0f, 0.0f }, 24.0f, 1.0f, 101);
		test::lt(math::abs(right - left), 0.04f);
		test::lt(math::abs(right - 2.0f * mid + left), 0.005f);
	}

	// Genuine dimple variance and smooth C1 transitions.
	test::gt(max_v - min_v, 0.35f);
	test::lt(max_jump, 0.03f);
	test::lt(max_kink, 0.005f);

	// Depth controls depression magnitude around raised rim 1.0.
	float dep_low = 0.0f;
	float dep_mid = 0.0f;
	float dep_high = 0.0f;
	for (int i = 0; i < 120; i++)
	{
		Vec3f p = { (float)i * 0.013f, (float)i * 0.009f - 0.4f, (float)i * 0.011f + 0.2f };
		test::eq(kmath::hammered3(p, 24.0f, 0.0f, 101), 1.0f);
		dep_low += 1.0f - kmath::hammered3(p, 24.0f, 0.4f, 101);
		dep_mid += 1.0f - kmath::hammered3(p, 24.0f, 1.0f, 101);
		dep_high += 1.0f - kmath::hammered3(p, 24.0f, 1.7f, 101);
	}
	test::gt(dep_mid, dep_low * 1.5f);
	test::gt(dep_high, dep_mid * 1.2f);
}

fn void test_wood_grain3_rings_anisotropy_and_splits()
{
	float min_tone = 10.0f;
	float max_tone = -10.0f;
	float min_h = 10.0f;
	float max_h = -10.0f;
	float max_pores = -10.0f;
	float max_split_off = -10.0f;
	float max_split_on = -10.0f;
	int split_low_count = 0;
	int total = 600;

	for (int i = 0; i < total; i++)
	{
		float fx = (float)(i % 30) * 0.011f - 0.15f;
		float fz = (float)(i / 30) * 0.045f - 0.4f;
		Vec3f p = { fx, 0.08f, fz };

		Vec4f w = kmath::wood_grain3(p, 18.0f, 140.0f, 0.45f, 0.65f, 55);
		assert(math::is_finite(w.x) && math::is_finite(w.y) && math::is_finite(w.z) && math::is_finite(w.w));
		test::ge(w.x, 0.0f); test::le(w.x, 1.0f);
		test::ge(w.y, 0.0f); test::le(w.y, 1.0f);
		test::ge(w.z, 0.0f); test::le(w.z, 1.0f);
		test::ge(w.w, 0.0f); test::le(w.w, 1.0f);

		if (w.x < min_tone) min_tone = w.x;
		if (w.x > max_tone) max_tone = w.x;
		if (w.y < min_h) min_h = w.y;
		if (w.y > max_h) max_h = w.y;
		if (w.z > max_pores) max_pores = w.z;
		if (w.w > max_split_on) max_split_on = w.w;
		if (w.w < 0.05f) split_low_count++;

		Vec4f w_nosplit = kmath::wood_grain3(p, 18.0f, 140.0f, 0.45f, 0.0f, 55);
		if (w_nosplit.w > max_split_off) max_split_off = w_nosplit.w;
	}

	// Distinct earlywood/latewood rings, relief, open pores, and sparse splits.
	test::lt(min_tone, 0.25f);
	test::gt(max_tone, 0.75f);
	test::gt(max_h - min_h, 0.35f);
	test::gt(max_pores, 0.55f);
	test::eq(max_split_off, 0.0f);
	test::gt(max_split_on, 0.15f);
	test::gt(split_low_count, (total * 7) / 10);

	// Grain runs along Z: variation perpendicular to grain (X) is much sharper than along Z.
	float ring_step = 0.008f;
	float pore_step = 0.0015f;
	float dx_tone = 0.0f;
	float dz_tone = 0.0f;
	float dx_pore = 0.0f;
	float dz_pore = 0.0f;
	float dx_h = 0.0f;
	float dz_h = 0.0f;
	for (int i = 0; i < 200; i++)
	{
		Vec3f p = { (float)i * 0.019f - 1.5f, 0.12f, (float)i * 0.029f - 2.0f };
		Vec4f base = kmath::wood_grain3(p, 18.0f, 140.0f, 0.45f, 0.25f, 55);
		Vec4f px_r = kmath::wood_grain3(p + (Vec3f){ ring_step, 0.0f, 0.0f }, 18.0f, 140.0f, 0.45f, 0.25f, 55);
		Vec4f pz_r = kmath::wood_grain3(p + (Vec3f){ 0.0f, 0.0f, ring_step }, 18.0f, 140.0f, 0.45f, 0.25f, 55);
		Vec4f px_p = kmath::wood_grain3(p + (Vec3f){ pore_step, 0.0f, 0.0f }, 18.0f, 140.0f, 0.45f, 0.25f, 55);
		Vec4f pz_p = kmath::wood_grain3(p + (Vec3f){ 0.0f, 0.0f, pore_step }, 18.0f, 140.0f, 0.45f, 0.25f, 55);
		dx_tone += math::abs(px_r.x - base.x);
		dz_tone += math::abs(pz_r.x - base.x);
		dx_pore += math::abs(px_p.z - base.z);
		dz_pore += math::abs(pz_p.z - base.z);
		dx_h += math::abs(px_p.y - base.y);
		dz_h += math::abs(pz_p.y - base.y);
	}
	test::gt(dx_tone, dz_tone * 3.0f);
	test::gt(dx_pore, dz_pore * 4.0f);
	test::gt(dx_h, dz_h * 3.0f);
}

fn void test_micro_pitting3_sparsity_peaks_and_density()
{
	int total = 3000;
	int near_zero = 0;
	int strong_peaks = 0;
	int cov_low = 0;
	int cov_high = 0;
	float max_pit = 0.0f;

	for (int i = 0; i < total; i++)
	{
		float x = (float)(i % 60) * 0.0043f - 0.12f;
		float y = (float)((i / 60) % 50) * 0.0047f - 0.10f;
		float z = (float)(i / 300) * 0.017f + 0.05f;
		Vec3f p = { x, y, z };

		float pit = kmath::micro_pitting3(p, 65.0f, 0.45f, 83);
		assert(math::is_finite(pit));
		test::ge(pit, 0.0f);
		test::le(pit, 1.0f);
		if (pit < 0.05f) near_zero++;
		if (pit > 0.5f) strong_peaks++;
		if (pit > max_pit) max_pit = pit;

		float lo = kmath::micro_pitting3(p, 65.0f, 0.10f, 83);
		float hi = kmath::micro_pitting3(p, 65.0f, 0.80f, 83);
		if (lo > 0.15f) cov_low++;
		if (hi > 0.15f) cov_high++;
	}

	// Mostly smooth unpitted metal with sharp localized pit peaks.
	test::gt(near_zero, (total * 8) / 10);
	test::gt(strong_peaks, 5);
	test::gt(max_pit, 0.75f);
	// Higher density produces substantially more pit coverage.
	test::gt(cov_high, cov_low * 2);
}

fn void test_grunge_stains3_dynamic_range()
{
	float min_g = 10.0f;
	float max_g = -10.0f;
	float max_step_delta = 0.0f;

	for (int i = 0; i < 2000; i++)
	{
		float x = (float)(i % 50) * 0.037f - 0.9f;
		float y = (float)(i / 50) * 0.041f - 0.8f;
		float z = (float)(i % 13) * 0.053f + 0.2f;
		Vec3f p = { x, y, z };

		float g = kmath::grunge_stains3(p, 8.0f, 127);
		assert(math::is_finite(g));
		test::ge(g, 0.0f);
		test::le(g, 1.0f);
		if (g < min_g) min_g = g;
		if (g > max_g) max_g = g;

		if (i < 200)
		{
			float gn = kmath::grunge_stains3(p + (Vec3f){ 1e-4f, 0.0f, 0.0f }, 8.0f, 127);
			float d = math::abs(gn - g);
			if (d > max_step_delta) max_step_delta = d;
		}
	}

	// Rich Substance-style dynamic range reaching clean lows and dark stain highs.
	test::lt(min_g, 0.12f);
	test::gt(max_g, 0.88f);
	test::lt(max_step_delta, 0.05f);
}

fn void test_periodic_lattice_helpers()
{
	test::eq(kmath::wrap_period_i(0, 4), 0);
	test::eq(kmath::wrap_period_i(3, 4), 3);
	test::eq(kmath::wrap_period_i(4, 4), 0);
	test::eq(kmath::wrap_period_i(9, 4), 1);
	test::eq(kmath::wrap_period_i(-1, 4), 3);
	test::eq(kmath::wrap_period_i(-4, 4), 0);
	test::eq(kmath::wrap_period_i(-9, 4), 3);
	test::eq(kmath::wrap_period_i(-7, 1), 0);

	test::eq(kmath::snap_period(0.0f), 1);
	test::eq(kmath::snap_period(0.3f), 1);
	test::eq(kmath::snap_period(1.4f), 1);
	test::eq(kmath::snap_period(1.6f), 2);
	test::eq(kmath::snap_period(-7.6f), 8);
	test::eq(kmath::snap_period(24.0f), 24);
	test::eq(kmath::snap_period(1e9f), 65536);
}

fn void test_tile_noises_exact_periodic_wrap_and_continuity()
{
	const int N = 64;
	const float H = 0.001f;
	const float H_MICRO = 0.00001f;
	const float EPS = 1e-4f;

	float max_err_perlin = 0.0f;
	float max_err_perlin01 = 0.0f;
	float max_err_fbm = 0.0f;
	float max_err_ridged = 0.0f;
	float max_err_warped = 0.0f;
	float max_err_aniso = 0.0f;
	float max_err_brushed = 0.0f;
	float max_err_scratches = 0.0f;
	float max_err_worley = 0.0f;
	float max_err_worley_edge = 0.0f;
	float max_err_worley_cell = 0.0f;
	float max_err_hammered = 0.0f;
	float max_err_wood = 0.0f;
	float max_err_pitting = 0.0f;
	float max_err_grunge = 0.0f;
	float max_err_drips = 0.0f;

	float max_err_shifted = 0.0f;
	float max_d2_perlin = 0.0f;
	float max_d2_fbm = 0.0f;
	float max_d2_warped = 0.0f;
	float max_d2_aniso = 0.0f;
	float max_d2_brushed = 0.0f;
	float max_d2_hammered = 0.0f;

	float max_step_ridged = 0.0f;
	float max_step_scratches_tiny = 0.0f;
	float max_step_worley = 0.0f;
	float max_step_worley_edge = 0.0f;
	float max_step_worley_edge_tiny = 0.0f;
	float max_step_worley_cell_f = 0.0f;
	float max_step_wood = 0.0f;
	float max_step_pitting = 0.0f;
	float max_step_grunge = 0.0f;
	float max_step_drips = 0.0f;

	for (int i = 0; i < N; i++)
	{
		float t = ((float)i + 0.37f) / (float)N;
		// Test both X-wrap (0, 0, t) vs (1, 0, t) and Z-wrap (t, 0, 0) vs (t, 0, 1).
		for (int axis = 0; axis < 2; axis++)
		{
			Vec3f p0 = axis == 0 ? (Vec3f){ 0.0f, 0.0f, t } : (Vec3f){ t, 0.0f, 0.0f };
			Vec3f p1 = axis == 0 ? (Vec3f){ 1.0f, 0.0f, t } : (Vec3f){ t, 0.0f, 1.0f };
			Vec3f pm = axis == 0 ? (Vec3f){ 1.0f - H, 0.0f, t } : (Vec3f){ t, 0.0f, 1.0f - H };
			Vec3f pp = axis == 0 ? (Vec3f){ H, 0.0f, t } : (Vec3f){ t, 0.0f, H };
			Vec3f pm4 = axis == 0 ? (Vec3f){ 1.0f - 0.0001f, 0.0f, t } : (Vec3f){ t, 0.0f, 1.0f - 0.0001f };
			Vec3f pp4 = axis == 0 ? (Vec3f){ 0.0001f, 0.0f, t } : (Vec3f){ t, 0.0f, 0.0001f };
			Vec3f pmt = axis == 0 ? (Vec3f){ 1.0f - H_MICRO, 0.0f, t } : (Vec3f){ t, 0.0f, 1.0f - H_MICRO };
			Vec3f ppt = axis == 0 ? (Vec3f){ H_MICRO, 0.0f, t } : (Vec3f){ t, 0.0f, H_MICRO };
			Vec3f ps = axis == 0 ? (Vec3f){ 3.0f, 0.0f, t - 2.0f } : (Vec3f){ t + 2.0f, 0.0f, -3.0f };

			// 1. perlin3_tile (non-integer scale 6.4f tests snapping)
			float v0 = kmath::perlin3_tile(p0, 6.4f, 11u);
			float v1 = kmath::perlin3_tile(p1, 6.4f, 11u);
			float vm = kmath::perlin3_tile(pm, 6.4f, 11u);
			float vp = kmath::perlin3_tile(pp, 6.4f, 11u);
			float vs = kmath::perlin3_tile(ps, 6.4f, 11u);
			test::ge(v0, -1.0f); test::le(v0, 1.0f);
			float e = math::abs(v0 - v1);
			if (e > max_err_perlin) max_err_perlin = e;
			float es = math::abs(v0 - vs);
			if (es > max_err_shifted) max_err_shifted = es;
			float d2 = math::abs(vp - 2.0f * v0 + vm);
			if (d2 > max_d2_perlin) max_d2_perlin = d2;

			// 2. perlin3_01_tile
			v0 = kmath::perlin3_01_tile(p0, 7.6f, 13u);
			v1 = kmath::perlin3_01_tile(p1, 7.6f, 13u);
			test::ge(v0, 0.0f); test::le(v0, 1.0f);
			e = math::abs(v0 - v1);
			if (e > max_err_perlin01) max_err_perlin01 = e;

			// 3. fbm3_tile
			v0 = kmath::fbm3_tile(p0, 5.7f, 5, 17u);
			v1 = kmath::fbm3_tile(p1, 5.7f, 5, 17u);
			vm = kmath::fbm3_tile(pm, 5.7f, 5, 17u);
			vp = kmath::fbm3_tile(pp, 5.7f, 5, 17u);
			vs = kmath::fbm3_tile(ps, 5.7f, 5, 17u);
			test::ge(v0, 0.0f); test::le(v0, 1.0f);
			e = math::abs(v0 - v1);
			if (e > max_err_fbm) max_err_fbm = e;
			es = math::abs(v0 - vs);
			if (es > max_err_shifted) max_err_shifted = es;
			d2 = math::abs(vp - 2.0f * v0 + vm);
			if (d2 > max_d2_fbm) max_d2_fbm = d2;

			// 4. ridged3_tile
			v0 = kmath::ridged3_tile(p0, 5.3f, 4, 19u);
			v1 = kmath::ridged3_tile(p1, 5.3f, 4, 19u);
			vm = kmath::ridged3_tile(pm, 5.3f, 4, 19u);
			vp = kmath::ridged3_tile(pp, 5.3f, 4, 19u);
			test::ge(v0, 0.0f); test::le(v0, 1.0f);
			e = math::abs(v0 - v1);
			if (e > max_err_ridged) max_err_ridged = e;
			float st = math::abs(vp - vm);
			if (st > max_step_ridged) max_step_ridged = st;

			// 5. warped_fbm3_tile
			v0 = kmath::warped_fbm3_tile(p0, 6.0f, 0.65f, 23u);
			v1 = kmath::warped_fbm3_tile(p1, 6.0f, 0.65f, 23u);
			vm = kmath::warped_fbm3_tile(pm, 6.0f, 0.65f, 23u);
			vp = kmath::warped_fbm3_tile(pp, 6.0f, 0.65f, 23u);
			test::ge(v0, 0.0f); test::le(v0, 1.0f);
			e = math::abs(v0 - v1);
			if (e > max_err_warped) max_err_warped = e;
			d2 = math::abs(vp - 2.0f * v0 + vm);
			if (d2 > max_d2_warped) max_d2_warped = d2;

			// 6. fbm_aniso3_tile
			Vec3f aniso_sc = { 3.4f, 16.0f, 18.6f };
			v0 = kmath::fbm_aniso3_tile(p0, aniso_sc, 5, 29u);
			v1 = kmath::fbm_aniso3_tile(p1, aniso_sc, 5, 29u);
			vm = kmath::fbm_aniso3_tile(pm, aniso_sc, 5, 29u);
			vp = kmath::fbm_aniso3_tile(pp, aniso_sc, 5, 29u);
			test::ge(v0, 0.0f); test::le(v0, 1.0f);
			e = math::abs(v0 - v1);
			if (e > max_err_aniso) max_err_aniso = e;
			d2 = math::abs(vp - 2.0f * v0 + vm);
			if (d2 > max_d2_aniso) max_d2_aniso = d2;

			// 7. brushed3_tile
			Vec3f brush_sc = { 4.0f, 24.0f, 24.0f };
			v0 = kmath::brushed3_tile(p0, brush_sc, 31u);
			v1 = kmath::brushed3_tile(p1, brush_sc, 31u);
			vm = kmath::brushed3_tile(pm, brush_sc, 31u);
			vp = kmath::brushed3_tile(pp, brush_sc, 31u);
			test::ge(v0, 0.0f); test::le(v0, 1.0f);
			e = math::abs(v0 - v1);
			if (e > max_err_brushed) max_err_brushed = e;
			d2 = math::abs(vp - 2.0f * v0 + vm);
			if (d2 > max_d2_brushed) max_d2_brushed = d2;

			// 8. scratches3_tile (sub-texel micro-hairlines: verify 0.99999 -> 0.00001 continuity)
			v0 = kmath::scratches3_tile(p0, 12.0f, 37u);
			v1 = kmath::scratches3_tile(p1, 12.0f, 37u);
			vm = kmath::scratches3_tile(pmt, 12.0f, 37u);
			vp = kmath::scratches3_tile(ppt, 12.0f, 37u);
			test::ge(v0, 0.0f); test::le(v0, 1.0f);
			e = math::abs(v0 - v1);
			if (e > max_err_scratches) max_err_scratches = e;
			st = math::abs(vp - vm);
			if (st > max_step_scratches_tiny) max_step_scratches_tiny = st;

			// 9. worley3_tile
			Vec2f w0 = kmath::worley3_tile(p0, 7.0f, 41u);
			Vec2f w1 = kmath::worley3_tile(p1, 7.0f, 41u);
			Vec2f wm = kmath::worley3_tile(pm, 7.0f, 41u);
			Vec2f wp = kmath::worley3_tile(pp, 7.0f, 41u);
			test::ge(w0.x, 0.0f); test::le(w0.x, 1.0f);
			test::ge(w0.y, 0.0f); test::le(w0.y, 1.0f);
			e = math::max(math::abs(w0.x - w1.x), math::abs(w0.y - w1.y));
			if (e > max_err_worley) max_err_worley = e;
			st = math::max(math::abs(wp.x - wm.x), math::abs(wp.y - wm.y));
			if (st > max_step_worley) max_step_worley = st;

			// 10. worley_edge3_tile
			v0 = kmath::worley_edge3_tile(p0, 7.0f, 41u);
			v1 = kmath::worley_edge3_tile(p1, 7.0f, 41u);
			vm = kmath::worley_edge3_tile(pm, 7.0f, 41u);
			vp = kmath::worley_edge3_tile(pp, 7.0f, 41u);
			test::ge(v0, 0.0f); test::le(v0, 1.0f);
			e = math::abs(v0 - v1);
			if (e > max_err_worley_edge) max_err_worley_edge = e;
			st = math::abs(vp - vm);
			if (st > max_step_worley_edge) max_step_worley_edge = st;
			float st4 = math::abs(kmath::worley_edge3_tile(pp4, 7.0f, 41u) - kmath::worley_edge3_tile(pm4, 7.0f, 41u));
			if (st4 > max_step_worley_edge_tiny) max_step_worley_edge_tiny = st4;

			// 11. worley_cell3_tile
			Vec2f wc0 = kmath::worley_cell3_tile(p0, 7.0f, 43u);
			Vec2f wc1 = kmath::worley_cell3_tile(p1, 7.0f, 43u);
			Vec2f wcm = kmath::worley_cell3_tile(pm, 7.0f, 43u);
			Vec2f wcp = kmath::worley_cell3_tile(pp, 7.0f, 43u);
			test::ge(wc0.x, 0.0f); test::le(wc0.x, 1.0f);
			test::ge(wc0.y, 0.0f); test::le(wc0.y, 1.0f);
			e = math::max(math::abs(wc0.x - wc1.x), math::abs(wc0.y - wc1.y));
			if (e > max_err_worley_cell) max_err_worley_cell = e;
			st = math::abs(wcp.x - wcm.x);
			if (st > max_step_worley_cell_f) max_step_worley_cell_f = st;

			// 12. hammered3_tile
			v0 = kmath::hammered3_tile(p0, 16.0f, 1.0f, 47u);
			v1 = kmath::hammered3_tile(p1, 16.0f, 1.0f, 47u);
			vm = kmath::hammered3_tile(pm, 16.0f, 1.0f, 47u);
			vp = kmath::hammered3_tile(pp, 16.0f, 1.0f, 47u);
			test::ge(v0, 0.0f); test::le(v0, 1.0f);
			e = math::abs(v0 - v1);
			if (e > max_err_hammered) max_err_hammered = e;
			d2 = math::abs(vp - 2.0f * v0 + vm);
			if (d2 > max_d2_hammered) max_d2_hammered = d2;

			// 13. wood_grain3_tile
			Vec4f wg0 = kmath::wood_grain3_tile(p0, 18.0f, 140.0f, 0.45f, 0.35f, 53u);
			Vec4f wg1 = kmath::wood_grain3_tile(p1, 18.0f, 140.0f, 0.45f, 0.35f, 53u);
			Vec4f wgm = kmath::wood_grain3_tile(pm, 18.0f, 140.0f, 0.45f, 0.35f, 53u);
			Vec4f wgp = kmath::wood_grain3_tile(pp, 18.0f, 140.0f, 0.45f, 0.35f, 53u);
			test::ge(wg0.x, 0.0f); test::le(wg0.x, 1.0f);
			test::ge(wg0.y, 0.0f); test::le(wg0.y, 1.0f);
			test::ge(wg0.z, 0.0f); test::le(wg0.z, 1.0f);
			test::ge(wg0.w, 0.0f); test::le(wg0.w, 1.0f);
			e = math::max(
				math::max(math::abs(wg0.x - wg1.x), math::abs(wg0.y - wg1.y)),
				math::max(math::abs(wg0.z - wg1.z), math::abs(wg0.w - wg1.w))
			);
			if (e > max_err_wood) max_err_wood = e;
			// Compare tone & height step across wrap boundary.
			st = math::max(math::abs(wgp.x - wgm.x), math::abs(wgp.y - wgm.y));
			if (st > max_step_wood) max_step_wood = st;

			// 14. micro_pitting3_tile (fine pits at 2.15*scale: check 0.9999 -> 0.0001 continuity)
			v0 = kmath::micro_pitting3_tile(p0, 40.0f, 0.55f, 59u);
			v1 = kmath::micro_pitting3_tile(p1, 40.0f, 0.55f, 59u);
			vm = kmath::micro_pitting3_tile(pm4, 40.0f, 0.55f, 59u);
			vp = kmath::micro_pitting3_tile(pp4, 40.0f, 0.55f, 59u);
			test::ge(v0, 0.0f); test::le(v0, 1.0f);
			e = math::abs(v0 - v1);
			if (e > max_err_pitting) max_err_pitting = e;
			st = math::abs(vp - vm);
			if (st > max_step_pitting) max_step_pitting = st;

			// 15. grunge_stains3_tile
			v0 = kmath::grunge_stains3_tile(p0, 8.0f, 61u);
			v1 = kmath::grunge_stains3_tile(p1, 8.0f, 61u);
			vm = kmath::grunge_stains3_tile(pm, 8.0f, 61u);
			vp = kmath::grunge_stains3_tile(pp, 8.0f, 61u);
			test::ge(v0, 0.0f); test::le(v0, 1.0f);
			e = math::abs(v0 - v1);
			if (e > max_err_grunge) max_err_grunge = e;
			st = math::abs(vp - vm);
			if (st > max_step_grunge) max_step_grunge = st;

			// 16. drips3_tile
			v0 = kmath::drips3_tile(p0, 6.0f, 1.2f, 67u);
			v1 = kmath::drips3_tile(p1, 6.0f, 1.2f, 67u);
			vm = kmath::drips3_tile(pm, 6.0f, 1.2f, 67u);
			vp = kmath::drips3_tile(pp, 6.0f, 1.2f, 67u);
			test::ge(v0, 0.0f); test::le(v0, 1.0f);
			e = math::abs(v0 - v1);
			if (e > max_err_drips) max_err_drips = e;
			st = math::abs(vp - vm);
			if (st > max_step_drips) max_step_drips = st;
		}
	}

	io::printfn(
		"noise *_tile max wrap errs: perlin=%.2e perlin01=%.2e fbm=%.2e ridged=%.2e warped=%.2e aniso=%.2e brushed=%.2e scratches=%.2e",
		max_err_perlin, max_err_perlin01, max_err_fbm, max_err_ridged, max_err_warped, max_err_aniso, max_err_brushed, max_err_scratches
	);
	io::printfn(
		"noise *_tile max wrap errs: worley=%.2e edge=%.2e cell=%.2e hammered=%.2e wood=%.2e pit=%.2e grunge=%.2e drips=%.2e",
		max_err_worley, max_err_worley_edge, max_err_worley_cell, max_err_hammered, max_err_wood, max_err_pitting, max_err_grunge, max_err_drips
	);
	io::printfn(
		"noise *_tile C1 d2 across 0.999->0.001: perlin=%.2e fbm=%.2e warped=%.2e aniso=%.2e brushed=%.2e hammered=%.2e | shifted=%.2e edge_1e-4=%.2e pit_1e-4=%.2e scratches_1e-5=%.2e",
		max_d2_perlin, max_d2_fbm, max_d2_warped, max_d2_aniso, max_d2_brushed, max_d2_hammered,
		max_err_shifted, max_step_worley_edge_tiny, max_step_pitting, max_step_scratches_tiny
	);

	// Exact boundary equality (< 1e-4) across both U and V for all 16 *_tile noises.
	test::lt(max_err_shifted, EPS);
	test::lt(max_err_perlin, EPS);
	test::lt(max_err_perlin01, EPS);
	test::lt(max_err_fbm, EPS);
	test::lt(max_err_ridged, EPS);
	test::lt(max_err_warped, EPS);
	test::lt(max_err_aniso, EPS);
	test::lt(max_err_brushed, EPS);
	test::lt(max_err_scratches, EPS);
	test::lt(max_err_worley, EPS);
	test::lt(max_err_worley_edge, EPS);
	test::lt(max_err_worley_cell, EPS);
	test::lt(max_err_hammered, EPS);
	test::lt(max_err_wood, EPS);
	test::lt(max_err_pitting, EPS);
	test::lt(max_err_grunge, EPS);
	test::lt(max_err_drips, EPS);

	// Smooth C1 derivative continuity (tiny second difference) across wrap boundary.
	test::lt(max_d2_perlin, 1e-3f);
	test::lt(max_d2_fbm, 5e-3f);
	test::lt(max_d2_warped, 1e-2f);
	test::lt(max_d2_aniso, 2e-2f);
	test::lt(max_d2_brushed, 2e-2f);
	test::lt(max_d2_hammered, 2e-2f);

	// Lipschitz small-step continuity across wrap boundary for sharp/cellular noises.
	test::lt(max_step_ridged, 0.20f);
	test::lt(max_step_scratches_tiny, 0.10f);
	test::lt(max_step_worley, 0.05f);
	test::lt(max_step_worley_edge, 0.32f);
	test::lt(max_step_worley_edge_tiny, 0.04f);
	test::lt(max_step_worley_cell_f, 0.05f);
	test::lt(max_step_wood, 0.35f);
	test::lt(max_step_pitting, 0.15f);
	test::lt(max_step_grunge, 0.25f);
	test::lt(max_step_drips, 0.25f);
}

fn void test_tile_noises_quality_anisotropy_and_edge_cases()
{
	// Scale = 1 (minimum period) and huge scale / extreme octaves stay finite and strictly periodic.
	Vec3f p0 = { 0.0f, 0.0f, 0.41f };
	Vec3f p1 = { 1.0f, 0.0f, 0.41f };
	test::lt(math::abs(kmath::perlin3_tile(p0, 1.0f, 3u) - kmath::perlin3_tile(p1, 1.0f, 3u)), 1e-5f);
	test::lt(math::abs(kmath::fbm3_tile(p0, 10000.0f, 99, 3u) - kmath::fbm3_tile(p1, 10000.0f, 99, 3u)), 1e-5f);
	test::lt(math::abs(kmath::ridged3_tile(p0, 10000.0f, -5, 3u) - kmath::ridged3_tile(p1, 10000.0f, -5, 3u)), 1e-5f);
	test::lt(math::abs(kmath::worley3_tile(p0, 1.0f, 3u).x - kmath::worley3_tile(p1, 1.0f, 3u).x), 1e-5f);
	test::lt(math::abs(kmath::worley_cell3_tile(p0, 1.0f, 3u).y - kmath::worley_cell3_tile(p1, 1.0f, 3u).y), 1e-5f);
	test::eq(kmath::hammered3_tile({ 0.3f, 0.0f, 0.7f }, 16.0f, 0.0f, 5u), 1.0f);
	test::eq(kmath::micro_pitting3_tile({ 0.3f, 0.0f, 0.7f }, 40.0f, 0.0f, 5u), 0.0f);

	// Periodic wood_grain3_tile: rings, anisotropy along Z, natural fine pores (mostly clean), sparse splits.
	float min_tone = 10.0f;
	float max_tone = -10.0f;
	float min_h = 10.0f;
	float max_h = -10.0f;
	float max_pores = 0.0f;
	float pore_sum = 0.0f;
	float max_split_off = 0.0f;
	float max_split_on = 0.0f;
	int split_low = 0;

	float min_grunge = 10.0f;
	float max_grunge = -10.0f;
	float max_scratch = 0.0f;
	int scratch_low = 0;
	float max_pit = 0.0f;
	int pit_low = 0;
	float min_ham = 10.0f;
	float max_ham = -10.0f;
	float max_drip = 0.0f;

	const int GRID = 48;
	const int TOTAL = GRID * GRID;
	for (int iz = 0; iz < GRID; iz++)
	{
		for (int ix = 0; ix < GRID; ix++)
		{
			Vec3f p = { ((float)ix + 0.5f) / (float)GRID, 0.0f, ((float)iz + 0.5f) / (float)GRID };
			Vec4f wg = kmath::wood_grain3_tile(p, 18.0f, 140.0f, 0.45f, 0.55f, 55u);
			if (wg.x < min_tone) min_tone = wg.x;
			if (wg.x > max_tone) max_tone = wg.x;
			if (wg.y < min_h) min_h = wg.y;
			if (wg.y > max_h) max_h = wg.y;
			if (wg.z > max_pores) max_pores = wg.z;
			pore_sum += wg.z;
			if (wg.w > max_split_on) max_split_on = wg.w;
			if (wg.w < 0.05f) split_low++;
			Vec4f wg_off = kmath::wood_grain3_tile(p, 18.0f, 140.0f, 0.45f, 0.0f, 55u);
			if (wg_off.w > max_split_off) max_split_off = wg_off.w;

			float gs = kmath::grunge_stains3_tile(p, 8.0f, 71u);
			if (gs < min_grunge) min_grunge = gs;
			if (gs > max_grunge) max_grunge = gs;

			float sc = kmath::scratches3_tile(p, 12.0f, 73u);
			if (sc > max_scratch) max_scratch = sc;
			if (sc < 0.10f) scratch_low++;

			float mp = kmath::micro_pitting3_tile(p, 32.0f, 0.55f, 79u);
			if (mp > max_pit) max_pit = mp;
			if (mp < 0.05f) pit_low++;

			float hm = kmath::hammered3_tile(p, 16.0f, 1.0f, 83u);
			if (hm < min_ham) min_ham = hm;
			if (hm > max_ham) max_ham = hm;

			float dr = kmath::drips3_tile(p, 8.0f, 1.2f, 89u);
			if (dr > max_drip) max_drip = dr;
		}
	}

	test::lt(min_tone, 0.25f);
	test::gt(max_tone, 0.75f);
	test::gt(max_h - min_h, 0.30f);
	test::gt(max_pores, 0.45f);
	// Fine natural pores: mean pore occupancy stays subtle (< 0.28), not wide ink stripes.
	test::lt(pore_sum / (float)TOTAL, 0.28f);
	test::eq(max_split_off, 0.0f);
	test::gt(max_split_on, 0.10f);
	test::gt(split_low, (TOTAL * 8) / 10);

	test::lt(min_grunge, 0.15f);
	test::gt(max_grunge, 0.85f);
	test::gt(max_scratch, 0.30f);
	test::gt(scratch_low, (TOTAL * 7) / 10);
	test::gt(max_pit, 0.65f);
	test::gt(pit_low, (TOTAL * 7) / 10);
	test::gt(max_ham - min_ham, 0.35f);
	test::gt(max_drip, 0.45f);

	// Anisotropy checks: wood_grain3_tile and drips3_tile vary much faster across X than along Z;
	// brushed3_tile with { 4, 32, 32 } varies much faster across Z than along X.
	float dx_wood = 0.0f;
	float dz_wood = 0.0f;
	float dx_drip = 0.0f;
	float dz_drip = 0.0f;
	float dx_brush = 0.0f;
	float dz_brush = 0.0f;
	float step = 0.005f;
	for (int i = 0; i < 160; i++)
	{
		Vec3f p = { ((float)i * 0.037f), 0.0f, ((float)i * 0.053f) };
		Vec4f wb = kmath::wood_grain3_tile(p, 18.0f, 140.0f, 0.45f, 0.25f, 55u);
		Vec4f wx = kmath::wood_grain3_tile(p + (Vec3f){ step, 0.0f, 0.0f }, 18.0f, 140.0f, 0.45f, 0.25f, 55u);
		Vec4f wz = kmath::wood_grain3_tile(p + (Vec3f){ 0.0f, 0.0f, step }, 18.0f, 140.0f, 0.45f, 0.25f, 55u);
		dx_wood += math::abs(wx.x - wb.x);
		dz_wood += math::abs(wz.x - wb.x);

		float db = kmath::drips3_tile(p, 8.0f, 1.5f, 89u);
		dx_drip += math::abs(kmath::drips3_tile(p + (Vec3f){ step, 0.0f, 0.0f }, 8.0f, 1.5f, 89u) - db);
		dz_drip += math::abs(kmath::drips3_tile(p + (Vec3f){ 0.0f, 0.0f, step }, 8.0f, 1.5f, 89u) - db);

		Vec3f bsc = { 4.0f, 32.0f, 32.0f };
		float bb = kmath::brushed3_tile(p, bsc, 31u);
		dx_brush += math::abs(kmath::brushed3_tile(p + (Vec3f){ step, 0.0f, 0.0f }, bsc, 31u) - bb);
		dz_brush += math::abs(kmath::brushed3_tile(p + (Vec3f){ 0.0f, 0.0f, step }, bsc, 31u) - bb);
	}
	test::gt(dx_wood, dz_wood * 3.0f);
	test::gt(dx_drip, dz_drip * 2.5f);
	test::gt(dz_brush, dx_brush * 3.0f);
}

fn void test_scratches3_ex_and_tile_ranges_contrast_and_determinism()
{
	// Default wrappers match explicit _ex defaults bit-for-bit.
	Vec3f[4] probe_pts = {
		{ 0.125f, 0.25f, 0.375f },
		{ -123.4f, 56.7f, -89.1f },
		{ 420.5f, -310.25f, 250.75f },
		{ 0.0f, 0.0f, 0.0f },
	};
	foreach (p : probe_pts)
	{
		test::eq(
			kmath::scratches3(p, 12.0f, 7u),
			kmath::scratches3_ex(p, 12.0f, 4, 0.55f, 0.055f, 0.18f, 0.0f, 1.0f, 7u)
		);
		test::eq(
			kmath::scratches3_tile(p, 12.0f, 7u),
			kmath::scratches3_tile_ex(p, 12.0f, 4, 0.55f, 0.055f, 0.18f, 0.0f, 1.0f, 7u)
		);
	}

	// Out-of-range parameters clamp safely and remain finite in [0, 1].
	Vec3f q = { 0.31f, -0.47f, 0.83f };
	float s_lo = kmath::scratches3_ex(q, -5.0f, -3, 0.0f, 0.0f, -1.0f, 30.0f, -2.0f, 11u);
	float s_hi = kmath::scratches3_ex(q, 12.0f, 99, 5.0f, 5.0f, 5.0f, 30.0f, 5.0f, 11u);
	float st_lo = kmath::scratches3_tile_ex(q, 0.0f, 0, -1.0f, -1.0f, -1.0f, 45.0f, -1.0f, 11u);
	float st_hi = kmath::scratches3_tile_ex(q, 12.0f, 20, 4.0f, 4.0f, 4.0f, 45.0f, 4.0f, 11u);
	assert(math::is_finite(s_lo) && math::is_finite(s_hi));
	assert(math::is_finite(st_lo) && math::is_finite(st_hi));
	test::ge(s_lo, 0.0f); test::le(s_lo, 1.0f);
	test::ge(s_hi, 0.0f); test::le(s_hi, 1.0f);
	test::ge(st_lo, 0.0f); test::le(st_lo, 1.0f);
	test::ge(st_hi, 0.0f); test::le(st_hi, 1.0f);
	test::eq(s_lo, kmath::scratches3_ex(q, 12.0f, 1, 0.05f, 0.004f, 0.0f, 30.0f, 0.0f, 11u));
	test::eq(s_hi, kmath::scratches3_ex(q, 12.0f, 6, 0.90f, 0.35f, 1.0f, 30.0f, 1.0f, 11u));
	test::eq(st_lo, kmath::scratches3_tile_ex(q, 12.0f, 1, 0.05f, 0.004f, 0.0f, 45.0f, 0.0f, 11u));
	test::eq(st_hi, kmath::scratches3_tile_ex(q, 12.0f, 6, 0.90f, 0.35f, 1.0f, 45.0f, 1.0f, 11u));

	// Sparse high-contrast strokes: mostly near-zero background with bright cores > 0.5, deterministic, seed-distinct.
	const int GRID = 64;
	const int TOTAL = GRID * GRID;
	int bg_3d = 0;
	int bg_tile = 0;
	int bright_3d = 0;
	int bright_tile = 0;
	float max_3d = 0.0f;
	float max_tile = 0.0f;
	float diff_3d = 0.0f;
	float diff_tile = 0.0f;

	for (int iz = 0; iz < GRID; iz++)
	{
		for (int ix = 0; ix < GRID; ix++)
		{
			Vec3f p = { ((float)ix + 0.5f) / (float)GRID, 0.17f, ((float)iz + 0.5f) / (float)GRID };
			float v3 = kmath::scratches3_ex(p, 12.0f, 4, 0.55f, 0.055f, 0.18f, 0.0f, 1.0f, 19u);
			float vt = kmath::scratches3_tile_ex(p, 12.0f, 4, 0.55f, 0.055f, 0.18f, 0.0f, 1.0f, 19u);
			assert(math::is_finite(v3) && math::is_finite(vt));
			test::ge(v3, 0.0f); test::le(v3, 1.0f);
			test::ge(vt, 0.0f); test::le(vt, 1.0f);

			// Bit-exact determinism on repeat evaluation.
			test::eq(v3, kmath::scratches3_ex(p, 12.0f, 4, 0.55f, 0.055f, 0.18f, 0.0f, 1.0f, 19u));
			test::eq(vt, kmath::scratches3_tile_ex(p, 12.0f, 4, 0.55f, 0.055f, 0.18f, 0.0f, 1.0f, 19u));

			if (v3 < 0.05f) bg_3d++;
			if (vt < 0.05f) bg_tile++;
			if (v3 > 0.50f) bright_3d++;
			if (vt > 0.50f) bright_tile++;
			if (v3 > max_3d) max_3d = v3;
			if (vt > max_tile) max_tile = vt;

			diff_3d += math::abs(v3 - kmath::scratches3_ex(p, 12.0f, 4, 0.55f, 0.055f, 0.18f, 0.0f, 1.0f, 991u));
			diff_tile += math::abs(vt - kmath::scratches3_tile_ex(p, 12.0f, 4, 0.55f, 0.055f, 0.18f, 0.0f, 1.0f, 991u));
		}
	}

	io::printfn(
		"scratches3_ex stats: bg=%.1f%% bright(>0.5)=%d max=%.3f | tile: bg=%.1f%% bright(>0.5)=%d max=%.3f",
		100.0f * (float)bg_3d / (float)TOTAL, bright_3d, max_3d,
		100.0f * (float)bg_tile / (float)TOTAL, bright_tile, max_tile
	);

	test::gt(bg_3d, (TOTAL * 6) / 10);
	test::gt(bg_tile, (TOTAL * 7) / 10);
	test::gt(bright_3d, 20);
	test::gt(bright_tile, 20);
	test::gt(max_3d, 0.70f);
	test::gt(max_tile, 0.70f);
	test::gt(diff_3d, 20.0f);
	test::gt(diff_tile, 20.0f);

	// Verify 3D orthogonal faces (XY front wall and YZ side wall) also carry crisp high-contrast strokes.
	float max_xy = 0.0f;
	float max_yz = 0.0f;
	int bg_xy = 0;
	int bg_yz = 0;
	for (int iy = 0; iy < 32; iy++)
	{
		for (int ix = 0; ix < 32; ix++)
		{
			float a = ((float)ix + 0.5f) / 32.0f;
			float b = ((float)iy + 0.5f) / 32.0f;
			float vxy = kmath::scratches3_ex({ a, b, 0.23f }, 12.0f, 4, 0.55f, 0.055f, 0.18f, 0.0f, 1.0f, 19u);
			float vyz = kmath::scratches3_ex({ 0.23f, a, b }, 12.0f, 4, 0.55f, 0.055f, 0.18f, 0.0f, 1.0f, 19u);
			if (vxy > max_xy) max_xy = vxy;
			if (vyz > max_yz) max_yz = vyz;
			if (vxy < 0.05f) bg_xy++;
			if (vyz < 0.05f) bg_yz++;
		}
	}
	test::gt(max_xy, 0.50f);
	test::gt(max_yz, 0.50f);
	test::gt(bg_xy, 500);
	test::gt(bg_yz, 500);
}

fn void test_scratches3_tile_ex_exact_periodicity_and_boundary_continuity()
{
	float[4] scales = { 1.3f, 5.7f, 12.4f, 23.6f };
	int[3] layer_counts = { 1, 3, 6 };
	float[3] angles = { 0.0f, 37.0f, 90.0f };
	float[3] jitters = { 0.0f, 0.4f, 1.0f };

	float max_err = 0.0f;
	for (int si = 0; si < 4; si++)
	{
		float sc = scales[si];
		int layers = layer_counts[si % 3];
		float ang = angles[si % 3];
		float jit = jitters[si % 3];
		uint seed = 31u + (uint)si * 17u;

		// Dyadic grid points have exact float32 representation for both u and u + 1.0f.
		for (int iz = 0; iz < 32; iz++)
		{
			float v = (float)iz / 32.0f;
			for (int ix = 0; ix < 32; ix++)
			{
				float u = (float)ix / 32.0f;
				float base = kmath::scratches3_tile_ex({ u, 0.25f, v }, sc, layers, 0.65f, 0.08f, 0.35f, ang, jit, seed);
				float wrap_x = kmath::scratches3_tile_ex({ u + 1.0f, 0.25f, v }, sc, layers, 0.65f, 0.08f, 0.35f, ang, jit, seed);
				float wrap_z = kmath::scratches3_tile_ex({ u, 0.25f, v + 1.0f }, sc, layers, 0.65f, 0.08f, 0.35f, ang, jit, seed);
				float wrap_neg = kmath::scratches3_tile_ex({ u - 2.0f, 0.25f, v + 3.0f }, sc, layers, 0.65f, 0.08f, 0.35f, ang, jit, seed);
				float ex = math::abs(base - wrap_x);
				float ez = math::abs(base - wrap_z);
				float en = math::abs(base - wrap_neg);
				if (ex > max_err) max_err = ex;
				if (ez > max_err) max_err = ez;
				if (en > max_err) max_err = en;
				test::eq(base, wrap_x);
				test::eq(base, wrap_z);
				test::eq(base, wrap_neg);
			}
		}
	}

	// Worst-case wide/long/wavy strokes remain continuous across integer cell walls (no 3x3 popping).
	float eps = 1e-4f;
	float max_cell_step = 0.0f;
	for (int k = 0; k < 24; k++)
	{
		float u = (float)k / 12.0f;
		for (int m = 0; m < 16; m++)
		{
			float v = ((float)m + 0.31f) / 16.0f;
			float a = kmath::scratches3_tile_ex({ u - eps, 0.0f, v }, 12.0f, 4, 0.90f, 0.35f, 1.0f, 25.0f, 1.0f, 43u);
			float b = kmath::scratches3_tile_ex({ u + eps, 0.0f, v }, 12.0f, 4, 0.90f, 0.35f, 1.0f, 25.0f, 1.0f, 43u);
			float step = math::abs(b - a);
			if (step > max_cell_step) max_cell_step = step;
		}
	}
	io::printfn("scratches3_tile_ex max_wrap_err=%.2e max_cell_wall_step=%.2e", max_err, max_cell_step);
	test::eq(max_err, 0.0f);
	test::lt(max_cell_step, 0.12f);
}

fn void test_scratches_and_fibers_directional_alignment()
{
	// With angle_jitter == 0: angle_deg = 0 aligns strokes horizontally along X (dz >> dx),
	// while angle_deg = 90 aligns strokes vertically along Z (dx >> dz).
	float step = 0.002f;
	float sc_dx_0 = 0.0f;
	float sc_dz_0 = 0.0f;
	float sc_dx_90 = 0.0f;
	float sc_dz_90 = 0.0f;
	float sct_dx_0 = 0.0f;
	float sct_dz_0 = 0.0f;
	float sct_dx_90 = 0.0f;
	float sct_dz_90 = 0.0f;
	float fb_dx_0 = 0.0f;
	float fb_dz_0 = 0.0f;
	float fb_dx_90 = 0.0f;
	float fb_dz_90 = 0.0f;
	float fbt_dx_0 = 0.0f;
	float fbt_dz_0 = 0.0f;
	float fbt_dx_90 = 0.0f;
	float fbt_dz_90 = 0.0f;

	for (int iz = 0; iz < 24; iz++)
	{
		for (int ix = 0; ix < 24; ix++)
		{
			Vec3f p = { ((float)ix + 0.37f) / 24.0f, 0.13f, ((float)iz + 0.61f) / 24.0f };
			Vec3f px = p + (Vec3f){ step, 0.0f, 0.0f };
			Vec3f pz = p + (Vec3f){ 0.0f, 0.0f, step };

			float s0 = kmath::scratches3_ex(p, 12.0f, 4, 0.70f, 0.06f, 0.05f, 0.0f, 0.0f, 53u);
			sc_dx_0 += math::abs(kmath::scratches3_ex(px, 12.0f, 4, 0.70f, 0.06f, 0.05f, 0.0f, 0.0f, 53u) - s0);
			sc_dz_0 += math::abs(kmath::scratches3_ex(pz, 12.0f, 4, 0.70f, 0.06f, 0.05f, 0.0f, 0.0f, 53u) - s0);

			float s90 = kmath::scratches3_ex(p, 12.0f, 4, 0.70f, 0.06f, 0.05f, 90.0f, 0.0f, 53u);
			sc_dx_90 += math::abs(kmath::scratches3_ex(px, 12.0f, 4, 0.70f, 0.06f, 0.05f, 90.0f, 0.0f, 53u) - s90);
			sc_dz_90 += math::abs(kmath::scratches3_ex(pz, 12.0f, 4, 0.70f, 0.06f, 0.05f, 90.0f, 0.0f, 53u) - s90);

			float st0 = kmath::scratches3_tile_ex(p, 12.0f, 4, 0.70f, 0.06f, 0.05f, 0.0f, 0.0f, 53u);
			sct_dx_0 += math::abs(kmath::scratches3_tile_ex(px, 12.0f, 4, 0.70f, 0.06f, 0.05f, 0.0f, 0.0f, 53u) - st0);
			sct_dz_0 += math::abs(kmath::scratches3_tile_ex(pz, 12.0f, 4, 0.70f, 0.06f, 0.05f, 0.0f, 0.0f, 53u) - st0);

			float st90 = kmath::scratches3_tile_ex(p, 12.0f, 4, 0.70f, 0.06f, 0.05f, 90.0f, 0.0f, 53u);
			sct_dx_90 += math::abs(kmath::scratches3_tile_ex(px, 12.0f, 4, 0.70f, 0.06f, 0.05f, 90.0f, 0.0f, 53u) - st90);
			sct_dz_90 += math::abs(kmath::scratches3_tile_ex(pz, 12.0f, 4, 0.70f, 0.06f, 0.05f, 90.0f, 0.0f, 53u) - st90);

			float f0 = kmath::fibers3(p, 20.0f, 0.70f, 0.07f, 0.05f, 0.0f, 0.0f, 59u);
			fb_dx_0 += math::abs(kmath::fibers3(px, 20.0f, 0.70f, 0.07f, 0.05f, 0.0f, 0.0f, 59u) - f0);
			fb_dz_0 += math::abs(kmath::fibers3(pz, 20.0f, 0.70f, 0.07f, 0.05f, 0.0f, 0.0f, 59u) - f0);

			float f90 = kmath::fibers3(p, 20.0f, 0.70f, 0.07f, 0.05f, 90.0f, 0.0f, 59u);
			fb_dx_90 += math::abs(kmath::fibers3(px, 20.0f, 0.70f, 0.07f, 0.05f, 90.0f, 0.0f, 59u) - f90);
			fb_dz_90 += math::abs(kmath::fibers3(pz, 20.0f, 0.70f, 0.07f, 0.05f, 90.0f, 0.0f, 59u) - f90);

			float ft0 = kmath::fibers3_tile(p, 20.0f, 0.70f, 0.07f, 0.05f, 0.0f, 0.0f, 59u);
			fbt_dx_0 += math::abs(kmath::fibers3_tile(px, 20.0f, 0.70f, 0.07f, 0.05f, 0.0f, 0.0f, 59u) - ft0);
			fbt_dz_0 += math::abs(kmath::fibers3_tile(pz, 20.0f, 0.70f, 0.07f, 0.05f, 0.0f, 0.0f, 59u) - ft0);

			float ft90 = kmath::fibers3_tile(p, 20.0f, 0.70f, 0.07f, 0.05f, 90.0f, 0.0f, 59u);
			fbt_dx_90 += math::abs(kmath::fibers3_tile(px, 20.0f, 0.70f, 0.07f, 0.05f, 90.0f, 0.0f, 59u) - ft90);
			fbt_dz_90 += math::abs(kmath::fibers3_tile(pz, 20.0f, 0.70f, 0.07f, 0.05f, 90.0f, 0.0f, 59u) - ft90);
		}
	}

	io::printfn(
		"directional ratios: sc0(dz/dx)=%.2f sc90(dx/dz)=%.2f | sct0=%.2f sct90=%.2f | fb0=%.2f fb90=%.2f | fbt0=%.2f fbt90=%.2f",
		sc_dz_0 / sc_dx_0, sc_dx_90 / sc_dz_90,
		sct_dz_0 / sct_dx_0, sct_dx_90 / sct_dz_90,
		fb_dz_0 / fb_dx_0, fb_dx_90 / fb_dz_90,
		fbt_dz_0 / fbt_dx_0, fbt_dx_90 / fbt_dz_90
	);

	test::gt(sc_dz_0, sc_dx_0 * 3.0f);
	test::gt(sc_dx_90, sc_dz_90 * 3.0f);
	test::gt(sct_dz_0, sct_dx_0 * 4.0f);
	test::gt(sct_dx_90, sct_dz_90 * 4.0f);
	test::gt(fb_dz_0, fb_dx_0 * 3.0f);
	test::gt(fb_dx_90, fb_dz_90 * 3.0f);
	test::gt(fbt_dz_0, fbt_dx_0 * 4.0f);
	test::gt(fbt_dx_90, fbt_dz_90 * 4.0f);
}

fn void test_fibers3_and_tile_range_contrast_determinism_and_periodicity()
{
	const int GRID = 64;
	const int TOTAL = GRID * GRID;
	float min_3d = 10.0f;
	float max_3d = -10.0f;
	float sum_3d = 0.0f;
	float min_tile = 10.0f;
	float max_tile = -10.0f;
	float sum_tile = 0.0f;
	float diff_3d = 0.0f;
	float diff_tile = 0.0f;
	float scratch_sum = 0.0f;

	for (int iz = 0; iz < GRID; iz++)
	{
		for (int ix = 0; ix < GRID; ix++)
		{
			Vec3f p = { ((float)ix + 0.5f) / (float)GRID, 0.21f, ((float)iz + 0.5f) / (float)GRID };
			float f3 = kmath::fibers3(p, 28.0f, 0.65f, 0.08f, 0.25f, 0.0f, 0.35f, 71u);
			float ft = kmath::fibers3_tile(p, 28.0f, 0.65f, 0.08f, 0.25f, 0.0f, 0.35f, 71u);
			assert(math::is_finite(f3) && math::is_finite(ft));
			test::ge(f3, 0.0f); test::le(f3, 1.0f);
			test::ge(ft, 0.0f); test::le(ft, 1.0f);

			// Bit-exact determinism.
			test::eq(f3, kmath::fibers3(p, 28.0f, 0.65f, 0.08f, 0.25f, 0.0f, 0.35f, 71u));
			test::eq(ft, kmath::fibers3_tile(p, 28.0f, 0.65f, 0.08f, 0.25f, 0.0f, 0.35f, 71u));

			if (f3 < min_3d) min_3d = f3;
			if (f3 > max_3d) max_3d = f3;
			sum_3d += f3;
			if (ft < min_tile) min_tile = ft;
			if (ft > max_tile) max_tile = ft;
			sum_tile += ft;

			diff_3d += math::abs(f3 - kmath::fibers3(p, 28.0f, 0.65f, 0.08f, 0.25f, 0.0f, 0.35f, 773u));
			diff_tile += math::abs(ft - kmath::fibers3_tile(p, 28.0f, 0.65f, 0.08f, 0.25f, 0.0f, 0.35f, 773u));
			scratch_sum += kmath::scratches3_tile(p, 12.0f, 71u);
		}
	}

	float mean_3d = sum_3d / (float)TOTAL;
	float mean_tile = sum_tile / (float)TOTAL;
	float mean_scratch = scratch_sum / (float)TOTAL;
	io::printfn(
		"fibers3 stats: min=%.3f mean=%.3f max=%.3f | tile: min=%.3f mean=%.3f max=%.3f | scratch_tile mean=%.3f",
		min_3d, mean_3d, max_3d, min_tile, mean_tile, max_tile, mean_scratch
	);

	// Rich organic fiber mat contrast and denser coverage than sparse scratches.
	test::lt(min_3d, 0.05f);
	test::gt(max_3d, 0.70f);
	test::lt(min_tile, 0.05f);
	test::gt(max_tile, 0.70f);
	test::gt(mean_tile, mean_scratch * 3.0f);
	test::gt(diff_3d, 40.0f);
	test::gt(diff_tile, 40.0f);

	// Exact 0.00e+00 periodicity for fibers3_tile across fractional scales + small-step continuity across wrap border.
	float[4] scales = { 1.4f, 9.6f, 28.3f, 45.7f };
	float max_err = 0.0f;
	float max_border_step = 0.0f;
	const float H_MICRO = 0.00001f;

	for (int si = 0; si < 4; si++)
	{
		float sc = scales[si];
		uint seed = 83u + (uint)si * 19u;
		for (int iz = 0; iz < 32; iz++)
		{
			float v = (float)iz / 32.0f;
			for (int ix = 0; ix < 32; ix++)
			{
				float u = (float)ix / 32.0f;
				float base = kmath::fibers3_tile({ u, 0.0f, v }, sc, 0.65f, 0.08f, 0.25f, 15.0f, 0.35f, seed);
				float wrap_x = kmath::fibers3_tile({ u + 1.0f, 0.0f, v }, sc, 0.65f, 0.08f, 0.25f, 15.0f, 0.35f, seed);
				float wrap_z = kmath::fibers3_tile({ u, 0.0f, v + 1.0f }, sc, 0.65f, 0.08f, 0.25f, 15.0f, 0.35f, seed);
				float ex = math::abs(base - wrap_x);
				float ez = math::abs(base - wrap_z);
				if (ex > max_err) max_err = ex;
				if (ez > max_err) max_err = ez;
				test::eq(base, wrap_x);
				test::eq(base, wrap_z);
			}
		}
	}

	for (int i = 0; i < 64; i++)
	{
		float t = ((float)i + 0.37f) / 64.0f;
		float xm = kmath::fibers3_tile({ 1.0f - H_MICRO, 0.0f, t }, 28.0f, 0.65f, 0.08f, 0.25f, 0.0f, 0.35f, 97u);
		float xp = kmath::fibers3_tile({ H_MICRO, 0.0f, t }, 28.0f, 0.65f, 0.08f, 0.25f, 0.0f, 0.35f, 97u);
		float zm = kmath::fibers3_tile({ t, 0.0f, 1.0f - H_MICRO }, 28.0f, 0.65f, 0.08f, 0.25f, 0.0f, 0.35f, 97u);
		float zp = kmath::fibers3_tile({ t, 0.0f, H_MICRO }, 28.0f, 0.65f, 0.08f, 0.25f, 0.0f, 0.35f, 97u);
		float step_x = math::abs(xp - xm);
		float step_z = math::abs(zp - zm);
		if (step_x > max_border_step) max_border_step = step_x;
		if (step_z > max_border_step) max_border_step = step_z;
	}

	io::printfn("fibers3_tile max_wrap_err=%.2e max_border_step_1e-5=%.2e", max_err, max_border_step);
	test::eq(max_err, 0.0f);
	test::lt(max_border_step, 0.10f);

	// Out-of-range clamping for fibers3 / fibers3_tile stays finite and matches clamped bounds.
	Vec3f q = { 0.37f, -0.51f, 0.69f };
	float f_lo = kmath::fibers3(q, -2.0f, -1.0f, -1.0f, -1.0f, 20.0f, -1.0f, 13u);
	float f_hi = kmath::fibers3(q, 28.0f, 4.0f, 4.0f, 4.0f, 20.0f, 4.0f, 13u);
	float ft_lo = kmath::fibers3_tile(q, 0.0f, 0.0f, 0.0f, -2.0f, 20.0f, -2.0f, 13u);
	float ft_hi = kmath::fibers3_tile(q, 28.0f, 5.0f, 5.0f, 5.0f, 20.0f, 5.0f, 13u);
	assert(math::is_finite(f_lo) && math::is_finite(f_hi));
	assert(math::is_finite(ft_lo) && math::is_finite(ft_hi));
	test::eq(f_lo, kmath::fibers3(q, 28.0f, 0.05f, 0.004f, 0.0f, 20.0f, 0.0f, 13u));
	test::eq(f_hi, kmath::fibers3(q, 28.0f, 0.90f, 0.35f, 1.0f, 20.0f, 1.0f, 13u));
	test::eq(ft_lo, kmath::fibers3_tile(q, 28.0f, 0.05f, 0.004f, 0.0f, 20.0f, 0.0f, 13u));
	test::eq(ft_hi, kmath::fibers3_tile(q, 28.0f, 0.90f, 0.35f, 1.0f, 20.0f, 1.0f, 13u));
}
