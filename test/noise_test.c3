module kiln_noise_test @test;

import std::core::test;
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
