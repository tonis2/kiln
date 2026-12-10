module kiln_noise_test @test;

import std::core::test;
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
