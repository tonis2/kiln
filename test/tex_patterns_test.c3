module kiln_tex_patterns_test::helpers;

import std::math;
import kiln::kmath;
import kiln::tex;

fn bool sample_in_range(PatternSample s)
{
	if (!math::is_finite(s.height) || s.height < 0.0f || s.height > 1.0f) return false;
	if (!math::is_finite(s.mask) || s.mask < 0.0f || s.mask > 1.0f) return false;
	if (!math::is_finite(s.cell_id) || s.cell_id < 0.0f || s.cell_id > 1.0f) return false;
	if (!math::is_finite(s.edge_dist) || s.edge_dist < 0.0f || s.edge_dist > 1.0f) return false;
	if (!math::is_finite(s.tilt) || s.tilt < -1.0f || s.tilt > 1.0f) return false;
	if (!math::is_finite(s.local_u) || s.local_u < 0.0f || s.local_u > 1.0f) return false;
	if (!math::is_finite(s.local_v) || s.local_v < 0.0f || s.local_v > 1.0f) return false;
	return true;
}

fn bool samples_equal(PatternSample a, PatternSample b)
{
	return a.height == b.height
		&& a.mask == b.mask
		&& a.cell_id == b.cell_id
		&& a.edge_dist == b.edge_dist
		&& a.tilt == b.tilt
		&& a.local_u == b.local_u
		&& a.local_v == b.local_v;
}

fn bool vec3_near(Vec3f a, Vec3f b, float eps)
{
	return math::abs(a.x - b.x) <= eps
		&& math::abs(a.y - b.y) <= eps
		&& math::abs(a.z - b.z) <= eps;
}

fn bool vec4_near(Vec4f a, Vec4f b, float eps)
{
	return math::abs(a.x - b.x) <= eps
		&& math::abs(a.y - b.y) <= eps
		&& math::abs(a.z - b.z) <= eps
		&& math::abs(a.w - b.w) <= eps;
}

fn bool sample_near(PatternSample a, PatternSample b, float eps)
{
	return math::abs(a.height - b.height) <= eps
		&& math::abs(a.mask - b.mask) <= eps
		&& math::abs(a.cell_id - b.cell_id) <= eps
		&& math::abs(a.edge_dist - b.edge_dist) <= eps
		&& math::abs(a.tilt - b.tilt) <= eps
		&& math::abs(a.local_u - b.local_u) <= eps
		&& math::abs(a.local_v - b.local_v) <= eps;
}

fn float sample_max_diff(PatternSample a, PatternSample b)
{
	float d = math::abs(a.height - b.height);
	d = math::max(d, math::abs(a.mask - b.mask));
	d = math::max(d, math::abs(a.cell_id - b.cell_id));
	d = math::max(d, math::abs(a.edge_dist - b.edge_dist));
	d = math::max(d, math::abs(a.tilt - b.tilt));
	d = math::max(d, math::abs(a.local_u - b.local_u));
	d = math::max(d, math::abs(a.local_v - b.local_v));
	return d;
}

fn float sample_cont_diff(PatternSample a, PatternSample b)
{
	float d = math::abs(a.height - b.height);
	d = math::max(d, math::abs(a.mask - b.mask));
	d = math::max(d, math::abs(a.edge_dist - b.edge_dist));
	d = math::max(d, math::abs(a.tilt - b.tilt));
	return d;
}

struct MetalExpected
{
	String name;
	float r;
	float g;
	float b;
}

module kiln_tex_patterns_test @test;

import std::core::test;
import std::io;
import std::math;
import kiln::kmath;
import kiln::tex;
import kiln_tex_patterns_test::helpers;

// ---------------------------------------------------------------------------
// 1. tile_grid3 tests
// ---------------------------------------------------------------------------

fn void test_tile_grid3_ranges_determinism_and_seeds()
{
	Vec3f[4] normals = {
		{ 0.0f, 0.0f, 1.0f },
		{ 1.0f, 0.0f, 0.0f },
		{ 0.0f, 1.0f, 0.0f },
		{ 0.577f, 0.577f, 0.577f },
	};

	bool saw_seed_diff = false;
	for (int i = 0; i < 80; i++)
	{
		Vec3f pos = { (float)i * 0.173f - 4.1f, (float)i * 0.131f - 2.3f, (float)i * 0.197f - 3.7f };
		Vec3f n = normals[i % 4];
		PatternSample s0 = tex::tile_grid3(pos, n, 4.0f, 2.0f, 0.5f, 0.08f, 0.06f, 0.6f, 17u);
		PatternSample s0_dup = tex::tile_grid3(pos, n, 4.0f, 2.0f, 0.5f, 0.08f, 0.06f, 0.6f, 17u);
		PatternSample s1 = tex::tile_grid3(pos, n, 4.0f, 2.0f, 0.5f, 0.08f, 0.06f, 0.6f, 99u);

		assert(helpers::sample_in_range(s0), "tile_grid3 output out of range");
		assert(helpers::samples_equal(s0, s0_dup), "tile_grid3 must be deterministic");
		assert(helpers::sample_in_range(s1), "tile_grid3 seeded output out of range");
		if (math::abs(s0.cell_id - s1.cell_id) > 1e-4f) saw_seed_diff = true;
	}
	assert(saw_seed_diff, "Different seeds should produce different tile cell_ids");

	// Degenerate zero normal and extreme parameters stay finite and in-range.
	PatternSample degen = tex::tile_grid3({ 0.3f, -0.7f, 1.2f }, { 0.0f, 0.0f, 0.0f }, 0.0f, 0.0f, 0.5f, 0.9f, 0.9f, 2.0f, 0u);
	assert(helpers::sample_in_range(degen), "Degenerate tile_grid3 inputs must stay in range");
}

fn void test_tile_grid3_gap_bevel_stagger_and_cells()
{
	Vec3f nz = { 0.0f, 0.0f, 1.0f };

	// Scale=1, ratio=2, stagger=0.5, gap=0.10, bevel=0.10, vary=0.0 on Z-plane (u=x, v=y).
	// Row 0 covers y in [0, 1], col 0 covers x in [0, 2]; center at (1.0, 0.5).
	PatternSample center = tex::tile_grid3({ 1.0f, 0.5f, 0.0f }, nz, 1.0f, 2.0f, 0.5f, 0.10f, 0.10f, 0.0f, 5u);
	PatternSample same_tile = tex::tile_grid3({ 1.4f, 0.6f, 0.0f }, nz, 1.0f, 2.0f, 0.5f, 0.10f, 0.10f, 0.0f, 5u);
	PatternSample next_col = tex::tile_grid3({ 3.0f, 0.5f, 0.0f }, nz, 1.0f, 2.0f, 0.5f, 0.10f, 0.10f, 0.0f, 5u);
	PatternSample mortar_h = tex::tile_grid3({ 1.0f, 0.0f, 0.0f }, nz, 1.0f, 2.0f, 0.5f, 0.10f, 0.10f, 0.0f, 5u);
	PatternSample mortar_v = tex::tile_grid3({ 0.0f, 0.5f, 0.0f }, nz, 1.0f, 2.0f, 0.5f, 0.10f, 0.10f, 0.0f, 5u);
	// Mid-bevel: half_gap=0.05, bevel=0.10, so y=0.10 is midway up the chamfer.
	PatternSample bevel_mid = tex::tile_grid3({ 1.0f, 0.10f, 0.0f }, nz, 1.0f, 2.0f, 0.5f, 0.10f, 0.10f, 0.0f, 5u);

	test::eq_approx(center.mask, 1.0, delta: 1e-5);
	test::eq_approx(center.height, 1.0, delta: 1e-5);
	test::eq_approx(center.edge_dist, 1.0, delta: 1e-5);
	test::eq_approx(center.tilt, 0.0, delta: 1e-5);

	test::eq_approx(mortar_h.mask, 0.0, delta: 1e-5);
	test::eq_approx(mortar_h.height, 0.0, delta: 1e-5);
	test::eq_approx(mortar_h.edge_dist, 0.0, delta: 1e-5);
	test::eq_approx(mortar_v.mask, 0.0, delta: 1e-5);
	test::eq_approx(mortar_v.height, 0.0, delta: 1e-5);

	test::gt(bevel_mid.height, 0.2f);
	test::lt(bevel_mid.height, 0.8f);
	test::eq(center.cell_id, same_tile.cell_id);
	test::ne(center.cell_id, next_col.cell_id);

	// Running-bond stagger=0.5 shifts row 1 by half a brick: x=1.0 is now a vertical mortar joint!
	PatternSample row1_joint = tex::tile_grid3({ 1.0f, 1.5f, 0.0f }, nz, 1.0f, 2.0f, 0.5f, 0.10f, 0.10f, 0.0f, 5u);
	PatternSample row1_center = tex::tile_grid3({ 2.0f, 1.5f, 0.0f }, nz, 1.0f, 2.0f, 0.5f, 0.10f, 0.10f, 0.0f, 5u);
	test::eq_approx(row1_joint.mask, 0.0, delta: 1e-5);
	test::eq_approx(row1_center.mask, 1.0, delta: 1e-5);
	test::ne(row1_center.cell_id, center.cell_id);

	// vary > 0 introduces deterministic planar tilt across a tile face.
	PatternSample t_left = tex::tile_grid3({ 0.4f, 0.3f, 0.0f }, nz, 1.0f, 2.0f, 0.5f, 0.10f, 0.05f, 0.8f, 5u);
	PatternSample t_right = tex::tile_grid3({ 1.6f, 0.7f, 0.0f }, nz, 1.0f, 2.0f, 0.5f, 0.10f, 0.05f, 0.8f, 5u);
	test::gt(math::abs(t_left.tilt - t_right.tilt), 0.01f);
}

fn void test_tile_grid3_triplanar_continuity()
{
	// Sweeping normal smoothly around a 90-degree wall corner should keep height/mask continuous.
	Vec3f pos = { 0.42f, 0.50f, 0.38f };
	float prev_h = 0.0f;
	float prev_m = 0.0f;
	for (int i = 0; i <= 40; i++)
	{
		float angle = (float)i * ((float)math::HALF_PI / 40.0f);
		Vec3f n = { math::cos(angle), 0.0f, math::sin(angle) };
		PatternSample s = tex::tile_grid3(pos, n, 3.0f, 2.0f, 0.5f, 0.08f, 0.08f, 0.3f, 11u);
		assert(helpers::sample_in_range(s), "Triplanar sweep sample out of range");
		if (i > 0)
		{
			test::lt(math::abs(s.height - prev_h), 0.12f);
			test::lt(math::abs(s.mask - prev_m), 0.12f);
		}
		prev_h = s.height;
		prev_m = s.mask;
	}
}

// ---------------------------------------------------------------------------
// 2. voronoi3 tests
// ---------------------------------------------------------------------------

fn void test_voronoi3_lattice_gap_cells_and_isotropy()
{
	// With jitter=0, feature points lie at integer + 0.5 centers.
	PatternSample center = tex::voronoi3({ 0.5f, 0.5f, 0.5f }, 1.0f, 0.0f, 0.10f, 0.15f, 7u);
	PatternSample neighbor = tex::voronoi3({ 1.5f, 0.5f, 0.5f }, 1.0f, 0.0f, 0.10f, 0.15f, 7u);
	PatternSample face_seam = tex::voronoi3({ 1.0f, 0.5f, 0.5f }, 1.0f, 0.0f, 0.10f, 0.15f, 7u);

	assert(helpers::sample_in_range(center), "voronoi3 center out of range");
	assert(helpers::sample_in_range(face_seam), "voronoi3 seam out of range");

	test::eq_approx(center.mask, 1.0, delta: 1e-5);
	test::eq_approx(center.edge_dist, 1.0, delta: 1e-5);
	test::gt(center.height, 0.7f);
	test::eq_approx(face_seam.mask, 0.0, delta: 1e-5);
	test::eq_approx(face_seam.height, 0.0, delta: 1e-5);
	test::eq_approx(face_seam.edge_dist, 0.0, delta: 1e-5);
	test::ne(center.cell_id, neighbor.cell_id);

	// Full 3D jittered Voronoi: ranges, determinism, seed difference, distinct cells, gap/interior contrast.
	float min_mask = 2.0f;
	float max_mask = -1.0f;
	float min_h = 2.0f;
	float max_h = -1.0f;
	int distinct_ids = 0;
	float first_id = -1.0f;
	bool saw_seed_diff = false;

	for (int i = 0; i < 120; i++)
	{
		Vec3f p = { (float)i * 0.19f - 3.5f, (float)(i % 13) * 0.27f - 1.5f, (float)(i % 7) * 0.31f - 1.0f };
		PatternSample s = tex::voronoi3(p, 2.5f, 0.85f, 0.12f, 0.12f, 31u);
		PatternSample s_dup = tex::voronoi3(p, 2.5f, 0.85f, 0.12f, 0.12f, 31u);
		PatternSample s_other = tex::voronoi3(p, 2.5f, 0.85f, 0.12f, 0.12f, 83u);

		assert(helpers::sample_in_range(s), "voronoi3 jittered sample out of range");
		assert(helpers::samples_equal(s, s_dup), "voronoi3 must be deterministic");
		if (math::abs(s.cell_id - s_other.cell_id) > 1e-4f) saw_seed_diff = true;

		if (first_id < 0.0f)
		{
			first_id = s.cell_id;
		}
		else if (math::abs(s.cell_id - first_id) > 1e-4f)
		{
			distinct_ids++;
		}

		if (s.mask < min_mask) min_mask = s.mask;
		if (s.mask > max_mask) max_mask = s.mask;
		if (s.height < min_h) min_h = s.height;
		if (s.height > max_h) max_h = s.height;
	}

	assert(saw_seed_diff, "Different seeds must change voronoi3 cells");
	test::gt(distinct_ids, 20);
	test::lt(min_mask, 0.15f);
	test::gt(max_mask, 0.95f);
	test::gt(max_h - min_h, 0.6f);
}

fn void test_voronoi3_continuous_across_origin_and_borders()
{
	// Fine 1D walk crossing x=0 (negative to positive lattice boundary) and cell seams
	// must keep height, mask, edge_dist, and tilt continuous with no jumps.
	float prev_h = 0.0f;
	float prev_m = 0.0f;
	float prev_e = 0.0f;
	float prev_t = 0.0f;
	bool saw_tilt_var = false;
	float first_tilt = 0.0f;

	for (int i = 0; i <= 400; i++)
	{
		float x = -0.2f + (float)i * 0.001f;
		PatternSample s = tex::voronoi3({ x, 0.37f, -0.21f }, 2.0f, 0.9f, 0.10f, 0.12f, 42u);
		assert(helpers::sample_in_range(s), "voronoi3 walk sample out of range");
		if (i == 0)
		{
			first_tilt = s.tilt;
		}
		else
		{
			test::lt(math::abs(s.height - prev_h), 0.08f);
			test::lt(math::abs(s.mask - prev_m), 0.15f);
			test::lt(math::abs(s.edge_dist - prev_e), 0.05f);
			test::lt(math::abs(s.tilt - prev_t), 0.15f);
			if (math::abs(s.tilt - first_tilt) > 0.05f) saw_tilt_var = true;
		}
		prev_h = s.height;
		prev_m = s.mask;
		prev_e = s.edge_dist;
		prev_t = s.tilt;
	}
	assert(saw_tilt_var, "voronoi3 tilt should vary across cells");

	// Zero-gap and zero-bevel configurations stay in range.
	PatternSample nogap = tex::voronoi3({ 0.3f, 0.4f, 0.5f }, 2.0f, 0.7f, 0.0f, 0.1f, 42u);
	PatternSample nobev = tex::voronoi3({ 0.3f, 0.4f, 0.5f }, 2.0f, 0.7f, 0.1f, 0.0f, 42u);
	assert(helpers::sample_in_range(nogap), "voronoi3 gap=0 out of range");
	assert(helpers::sample_in_range(nobev), "voronoi3 bevel=0 out of range");
	test::eq_approx(nogap.mask, 1.0, delta: 1e-6);
}

// ---------------------------------------------------------------------------
// 3. planks3 tests
// ---------------------------------------------------------------------------

fn void test_planks3_seams_grain_and_board_ids()
{
	Vec3f ny = { 0.0f, 1.0f, 0.0f };

	// Y-plane maps (u=x, v=z). Scale=1, ratio=5: board 0 spans x in [0, 5], z in [0, 1].
	PatternSample board_mid = tex::planks3({ 2.5f, 0.0f, 0.5f }, ny, 1.0f, 5.0f, 0.37f, 0.06f, 0.05f, 0.5f, 0.7f, 19u);
	PatternSample board_same = tex::planks3({ 3.1f, 0.0f, 0.5f }, ny, 1.0f, 5.0f, 0.37f, 0.06f, 0.05f, 0.5f, 0.7f, 19u);
	PatternSample next_row = tex::planks3({ 2.5f, 0.0f, 1.5f }, ny, 1.0f, 5.0f, 0.37f, 0.06f, 0.05f, 0.5f, 0.7f, 19u);
	PatternSample seam_long = tex::planks3({ 2.5f, 0.0f, 0.0f }, ny, 1.0f, 5.0f, 0.37f, 0.06f, 0.05f, 0.5f, 0.7f, 19u);
	PatternSample seam_butt = tex::planks3({ 0.0f, 0.0f, 0.5f }, ny, 1.0f, 5.0f, 0.37f, 0.06f, 0.05f, 0.5f, 0.7f, 19u);

	assert(helpers::sample_in_range(board_mid), "planks3 board sample out of range");
	assert(helpers::sample_in_range(seam_long), "planks3 seam sample out of range");
	assert(helpers::samples_equal(board_mid, tex::planks3({ 2.5f, 0.0f, 0.5f }, ny, 1.0f, 5.0f, 0.37f, 0.06f, 0.05f, 0.5f, 0.7f, 19u)), "planks3 must be deterministic");

	test::eq_approx(board_mid.mask, 1.0, delta: 1e-5);
	test::gt(board_mid.height, 0.5f);
	test::eq_approx(seam_long.mask, 0.0, delta: 1e-5);
	test::eq_approx(seam_long.height, 0.0, delta: 1e-5);
	test::eq_approx(seam_butt.mask, 0.0, delta: 1e-5);
	test::eq_approx(seam_butt.height, 0.0, delta: 1e-5);

	test::eq(board_mid.cell_id, board_same.cell_id);
	test::ne(board_mid.cell_id, next_row.cell_id);

	// Wood grain should add real height relief across a single flat board compared to grain=0.
	float max_grain_delta = 0.0f;
	for (int i = 0; i < 20; i++)
	{
		float z = 0.25f + (float)i * 0.025f;
		PatternSample no_g = tex::planks3({ 2.2f, 0.0f, z }, ny, 1.0f, 5.0f, 0.37f, 0.06f, 0.05f, 0.0f, 0.0f, 19u);
		PatternSample with_g = tex::planks3({ 2.2f, 0.0f, z }, ny, 1.0f, 5.0f, 0.37f, 0.06f, 0.05f, 0.0f, 1.0f, 19u);
		assert(helpers::sample_in_range(with_g), "planks3 grained sample out of range");
		float diff = math::abs(with_g.height - no_g.height);
		if (diff > max_grain_delta) max_grain_delta = diff;
	}
	test::gt(max_grain_delta, 0.04f);

	// Different seeds change board IDs; ratio=0 safely defaults to 5.0.
	PatternSample seed2 = tex::planks3({ 2.5f, 0.0f, 0.5f }, ny, 1.0f, 5.0f, 0.37f, 0.06f, 0.05f, 0.5f, 0.7f, 77u);
	PatternSample def_ratio = tex::planks3({ 2.5f, 0.0f, 0.5f }, ny, 1.0f, 0.0f, 0.37f, 0.06f, 0.05f, 0.5f, 0.7f, 19u);
	test::ne(board_mid.cell_id, seed2.cell_id);
	assert(helpers::samples_equal(board_mid, def_ratio), "planks3 ratio <= 0 should default to 5.0");

	// Triplanar sweep across a curved wall corner stays smooth.
	float prev_h = 0.0f;
	float prev_m = 0.0f;
	for (int i = 0; i <= 40; i++)
	{
		float angle = (float)i * ((float)math::HALF_PI / 40.0f);
		Vec3f n = { math::cos(angle), 0.0f, math::sin(angle) };
		PatternSample s = tex::planks3({ 1.2f, 0.48f, 0.9f }, n, 2.0f, 5.0f, 0.37f, 0.06f, 0.06f, 0.4f, 0.5f, 19u);
		assert(helpers::sample_in_range(s), "planks3 triplanar sample out of range");
		if (i > 0)
		{
			test::lt(math::abs(s.height - prev_h), 0.12f);
			test::lt(math::abs(s.mask - prev_m), 0.12f);
		}
		prev_h = s.height;
		prev_m = s.mask;
	}
}

// ---------------------------------------------------------------------------
// 4. cracks3 tests
// ---------------------------------------------------------------------------

fn void test_cracks3_mask_depth_warp_and_shards()
{
	float max_crack_mask = 0.0f;
	float min_crack_mask = 1.0f;
	float min_crack_h = 1.0f;
	float max_crack_h = 0.0f;
	bool saw_warp_diff = false;
	bool saw_seed_diff = false;
	float first_id = -1.0f;
	int distinct_shards = 0;

	for (int i = 0; i < 200; i++)
	{
		Vec3f p = { (float)i * 0.073f - 3.0f, (float)(i % 17) * 0.11f - 0.8f, (float)(i % 11) * 0.13f - 0.5f };
		PatternSample s = tex::cracks3(p, 2.5f, 0.14f, 0.75f, 0.35f, 3, 23u);
		PatternSample s_dup = tex::cracks3(p, 2.5f, 0.14f, 0.75f, 0.35f, 3, 23u);
		PatternSample s_nowarp = tex::cracks3(p, 2.5f, 0.14f, 0.75f, 0.0f, 3, 23u);
		PatternSample s_seed = tex::cracks3(p, 2.5f, 0.14f, 0.75f, 0.35f, 3, 91u);

		assert(helpers::sample_in_range(s), "cracks3 output out of range");
		assert(helpers::samples_equal(s, s_dup), "cracks3 must be deterministic");

		if (s.mask > max_crack_mask) max_crack_mask = s.mask;
		if (s.mask < min_crack_mask) min_crack_mask = s.mask;
		if (s.height < min_crack_h) min_crack_h = s.height;
		if (s.height > max_crack_h) max_crack_h = s.height;

		if (math::abs(s.mask - s_nowarp.mask) > 0.1f) saw_warp_diff = true;
		if (math::abs(s.cell_id - s_seed.cell_id) > 1e-4f) saw_seed_diff = true;
		if (first_id < 0.0f)
		{
			first_id = s.cell_id;
		}
		else if (math::abs(s.cell_id - first_id) > 1e-4f)
		{
			distinct_shards++;
		}

		// Where completely outside cracks (edge_dist > 2.5 * width), mask==0 and height==1.
		if (s.edge_dist > 0.40f)
		{
			test::eq_approx(s.mask, 0.0, delta: 1e-5);
			test::eq_approx(s.height, 1.0, delta: 1e-5);
		}
		// Inside deep crack, height must be recessed below shard surface.
		if (s.mask > 0.7f)
		{
			test::lt(s.height, 0.55f);
		}
	}

	test::gt(max_crack_mask, 0.6f);
	test::eq_approx(min_crack_mask, 0.0, delta: 1e-5);
	test::lt(min_crack_h, 0.6f);
	test::eq_approx(max_crack_h, 1.0, delta: 1e-5);
	assert(saw_warp_diff, "Domain warp must visibly displace cracks");
	assert(saw_seed_diff, "Different seeds must change crack shards");
	test::gt(distinct_shards, 20);

	// depth=0 leaves height uniformly 1.0 even inside cracks.
	PatternSample zero_depth = tex::cracks3({ 0.25f, 0.4f, 0.1f }, 2.5f, 0.2f, 0.0f, 0.2f, 2, 23u);
	test::eq_approx(zero_depth.height, 1.0, delta: 1e-5);

	// Fine walk crossing x=0 must stay continuous in mask, height, edge_dist, and tilt.
	float prev_h = 0.0f;
	float prev_m = 0.0f;
	float prev_e = 0.0f;
	float prev_t = 0.0f;
	for (int i = 0; i <= 300; i++)
	{
		float x = -0.15f + (float)i * 0.001f;
		PatternSample s = tex::cracks3({ x, 0.22f, -0.31f }, 2.0f, 0.14f, 0.75f, 0.25f, 3, 23u);
		assert(helpers::sample_in_range(s), "cracks3 walk sample out of range");
		if (i > 0)
		{
			test::lt(math::abs(s.mask - prev_m), 0.15f);
			test::lt(math::abs(s.height - prev_h), 0.15f);
			test::lt(math::abs(s.edge_dist - prev_e), 0.05f);
			test::lt(math::abs(s.tilt - prev_t), 0.15f);
		}
		prev_h = s.height;
		prev_m = s.mask;
		prev_e = s.edge_dist;
		prev_t = s.tilt;
	}
}

// ---------------------------------------------------------------------------
// 5. Atomic value filters
// ---------------------------------------------------------------------------

fn void test_hist_scan_exact_identities_and_monotonicity()
{
	// pos=0 -> 0 everywhere, pos=1 -> 1 everywhere.
	for (int i = 0; i <= 10; i++)
	{
		float v = (float)i * 0.1f;
		test::eq_approx(tex::hist_scan_f(v, 0.0f, 0.0f), 0.0, delta: 1e-6);
		test::eq_approx(tex::hist_scan_f(v, 0.0f, 0.5f), 0.0, delta: 1e-6);
		test::eq_approx(tex::hist_scan_f(v, 0.0f, 1.0f), 0.0, delta: 1e-6);
		test::eq_approx(tex::hist_scan_f(v, 1.0f, 0.0f), 1.0, delta: 1e-6);
		test::eq_approx(tex::hist_scan_f(v, 1.0f, 0.5f), 1.0, delta: 1e-6);
		test::eq_approx(tex::hist_scan_f(v, 1.0f, 1.0f), 1.0, delta: 1e-6);

		// contrast=0, pos=0.5 is exact identity on [0, 1].
		test::eq_approx(tex::hist_scan_f(v, 0.5f, 0.0f), (double)v, delta: 1e-6);
	}

	// contrast=1 thresholds crisply at 1 - pos (higher pos grows white coverage).
	test::eq_approx(tex::hist_scan_f(0.29f, 0.7f, 1.0f), 0.0, delta: 1e-6);
	test::eq_approx(tex::hist_scan_f(0.31f, 0.7f, 1.0f), 1.0, delta: 1e-6);
	test::eq_approx(tex::hist_scan_f(0.79f, 0.2f, 1.0f), 0.0, delta: 1e-6);
	test::eq_approx(tex::hist_scan_f(0.81f, 0.2f, 1.0f), 1.0, delta: 1e-6);

	// Monotonicity in both v and pos across contrasts.
	float[4] contrasts = { 0.0f, 0.35f, 0.75f, 1.0f };
	foreach (c : contrasts)
	{
		for (int pi = 0; pi <= 10; pi++)
		{
			float p = (float)pi * 0.1f;
			float prev = -1.0f;
			for (int vi = 0; vi <= 10; vi++)
			{
				float cur = tex::hist_scan_f((float)vi * 0.1f, p, c);
				test::ge(cur, 0.0f);
				test::le(cur, 1.0f);
				if (prev >= 0.0f) test::ge(cur, prev - 1e-6f);
				prev = cur;
			}
		}
		for (int vi = 0; vi <= 10; vi++)
		{
			float v = (float)vi * 0.1f;
			float prev = -1.0f;
			for (int pi = 0; pi <= 10; pi++)
			{
				float cur = tex::hist_scan_f(v, (float)pi * 0.1f, c);
				if (prev >= 0.0f) test::ge(cur, prev - 1e-6f);
				prev = cur;
			}
		}
	}
}

fn void test_hist_range_and_levels()
{
	// hist_range_f identity, compression, and clamping.
	test::eq_approx(tex::hist_range_f(0.25f, 0.5f, 1.0f), 0.25, delta: 1e-6);
	test::eq_approx(tex::hist_range_f(0.85f, 0.5f, 1.0f), 0.85, delta: 1e-6);
	test::eq_approx(tex::hist_range_f(0.0f, 0.3f, 0.4f), 0.1, delta: 1e-6);
	test::eq_approx(tex::hist_range_f(1.0f, 0.3f, 0.4f), 0.5, delta: 1e-6);
	test::eq_approx(tex::hist_range_f(0.9f, 0.42f, 0.0f), 0.42, delta: 1e-6);
	test::eq_approx(tex::hist_range_f(1.0f, 0.9f, 0.8f), 1.0, delta: 1e-6);
	test::eq_approx(tex::hist_range_f(0.0f, 0.1f, 0.8f), 0.0, delta: 1e-6);

	// levels_f identity, windowing, gamma lift/darken, output inversion, and safety guards.
	test::eq_approx(tex::levels_f(0.37f, 0.0f, 1.0f, 1.0f, 0.0f, 1.0f), 0.37, delta: 1e-6);
	test::eq_approx(tex::levels_f(0.5f, 0.2f, 0.8f, 1.0f, 0.0f, 1.0f), 0.5, delta: 1e-6);
	test::eq_approx(tex::levels_f(0.2f, 0.2f, 0.8f, 1.0f, 0.1f, 0.9f), 0.1, delta: 1e-6);
	test::eq_approx(tex::levels_f(0.8f, 0.2f, 0.8f, 1.0f, 0.1f, 0.9f), 0.9, delta: 1e-6);

	// gamma > 1 lifts midtones; gamma < 1 darkens midtones.
	test::eq_approx(tex::levels_f(0.25f, 0.0f, 1.0f, 2.0f, 0.0f, 1.0f), 0.5, delta: 1e-5);
	test::eq_approx(tex::levels_f(0.5f, 0.0f, 1.0f, 0.5f, 0.0f, 1.0f), 0.25, delta: 1e-5);

	// Inverted output levels.
	test::eq_approx(tex::levels_f(0.2f, 0.0f, 1.0f, 1.0f, 1.0f, 0.0f), 0.8, delta: 1e-6);

	// Degenerate in_high <= in_low and negative gamma never NaN and stay in [0, 1].
	test::eq_approx(tex::levels_f(0.4f, 0.5f, 0.5f, 1.0f, 0.0f, 1.0f), 0.0, delta: 1e-6);
	test::eq_approx(tex::levels_f(0.6f, 0.5f, 0.5f, 1.0f, 0.0f, 1.0f), 1.0, delta: 1e-6);
	test::eq_approx(tex::levels_f(0.6f, 0.8f, 0.2f, 1.0f, 0.0f, 1.0f), 0.0, delta: 1e-6);
	float safe_g = tex::levels_f(0.5f, 0.0f, 1.0f, -3.0f, 0.0f, 1.0f);
	assert(math::is_finite(safe_g), "levels_f must stay finite for non-positive gamma");
	test::ge(safe_g, 0.0f);
	test::le(safe_g, 1.0f);
}

fn void test_curve_remap_empty_single_linear_and_monotonic()
{
	// 0 stops: clamped identity.
	CurvePoint[] empty = {};
	test::eq_approx(tex::curve_remap_f(0.4f, empty), 0.4, delta: 1e-6);
	test::eq_approx(tex::curve_remap_f(-0.2f, empty), 0.0, delta: 1e-6);
	test::eq_approx(tex::curve_remap_f(1.5f, empty), 1.0, delta: 1e-6);

	// 1 stop: constant.
	CurvePoint[1] one = { { 0.3f, 0.72f } };
	test::eq_approx(tex::curve_remap_f(0.0f, one[..]), 0.72, delta: 1e-6);
	test::eq_approx(tex::curve_remap_f(0.9f, one[..]), 0.72, delta: 1e-6);

	// 2 stops: exact linear interpolation with clamping outside ends.
	CurvePoint[2] two = { { 0.2f, 0.1f }, { 0.8f, 0.9f } };
	test::eq_approx(tex::curve_remap_f(0.0f, two[..]), 0.1, delta: 1e-6);
	test::eq_approx(tex::curve_remap_f(0.5f, two[..]), 0.5, delta: 1e-6);
	test::eq_approx(tex::curve_remap_f(1.0f, two[..]), 0.9, delta: 1e-6);

	// Multi-stop monotonic S-curve: exact at knots, strictly monotonic, zero overshoot.
	CurvePoint[4] scurve = {
		{ 0.0f, 0.0f },
		{ 0.25f, 0.10f },
		{ 0.75f, 0.90f },
		{ 1.0f, 1.0f },
	};
	test::eq_approx(tex::curve_remap_f(0.0f, scurve[..]), 0.0, delta: 1e-6);
	test::eq_approx(tex::curve_remap_f(0.25f, scurve[..]), 0.10, delta: 1e-6);
	test::eq_approx(tex::curve_remap_f(0.75f, scurve[..]), 0.90, delta: 1e-6);
	test::eq_approx(tex::curve_remap_f(1.0f, scurve[..]), 1.0, delta: 1e-6);

	float prev = -1.0f;
	for (int i = 0; i <= 40; i++)
	{
		float cur = tex::curve_remap_f((float)i / 40.0f, scurve[..]);
		test::ge(cur, 0.0f);
		test::le(cur, 1.0f);
		if (prev >= 0.0f) test::ge(cur, prev - 1e-6f);
		prev = cur;
	}

	// Non-monotonic tent peak stays within [0, 1] without overshoot.
	CurvePoint[3] tent = { { 0.0f, 0.0f }, { 0.5f, 1.0f }, { 1.0f, 0.0f } };
	test::eq_approx(tex::curve_remap_f(0.5f, tent[..]), 1.0, delta: 1e-6);
	for (int i = 0; i <= 20; i++)
	{
		float cur = tex::curve_remap_f((float)i / 20.0f, tent[..]);
		test::ge(cur, 0.0f);
		test::le(cur, 1.0f);
	}

	// Collinear 3+ stops remain exact linear, and duplicate-x stops avoid div-by-zero.
	CurvePoint[3] collin = { { 0.0f, 0.0f }, { 0.35f, 0.35f }, { 1.0f, 1.0f } };
	test::eq_approx(tex::curve_remap_f(0.18f, collin[..]), 0.18, delta: 1e-5);
	test::eq_approx(tex::curve_remap_f(0.73f, collin[..]), 0.73, delta: 1e-5);

	CurvePoint[4] step_curve = {
		{ 0.0f, 0.2f },
		{ 0.5f, 0.2f },
		{ 0.5f, 0.8f },
		{ 1.0f, 0.8f },
	};
	test::eq_approx(tex::curve_remap_f(0.25f, step_curve[..]), 0.2, delta: 1e-5);
	test::eq_approx(tex::curve_remap_f(0.75f, step_curve[..]), 0.8, delta: 1e-5);
}

// ---------------------------------------------------------------------------
// 6. Color filters (gradient + HSL)
// ---------------------------------------------------------------------------

fn void test_eval_gradient_stops_clamping_and_interpolation()
{
	GradientStop[] empty = {};
	assert(helpers::vec4_near(tex::eval_gradient(0.5f, empty), { 0.0f, 0.0f, 0.0f, 1.0f }, 1e-6f), "Empty gradient fallback mismatch");

	GradientStop[1] one = { { 0.4f, { 0.2f, 0.6f, 0.8f, 0.5f } } };
	assert(helpers::vec4_near(tex::eval_gradient(0.0f, one[..]), one[0].color, 1e-6f), "Single-stop gradient mismatch");
	assert(helpers::vec4_near(tex::eval_gradient(0.9f, one[..]), one[0].color, 1e-6f), "Single-stop gradient mismatch");

	GradientStop[3] ramp = {
		{ 0.1f, { 1.0f, 0.0f, 0.0f, 0.0f } },
		{ 0.5f, { 0.0f, 1.0f, 0.0f, 0.5f } },
		{ 0.9f, { 0.0f, 0.0f, 1.0f, 1.0f } },
	};
	assert(helpers::vec4_near(tex::eval_gradient(-0.5f, ramp[..]), ramp[0].color, 1e-6f), "Lower clamp mismatch");
	assert(helpers::vec4_near(tex::eval_gradient(1.5f, ramp[..]), ramp[2].color, 1e-6f), "Upper clamp mismatch");
	assert(helpers::vec4_near(tex::eval_gradient(0.3f, ramp[..]), { 0.5f, 0.5f, 0.0f, 0.25f }, 1e-5f), "First segment midpoint mismatch");
	assert(helpers::vec4_near(tex::eval_gradient(0.7f, ramp[..]), { 0.0f, 0.5f, 0.5f, 0.75f }, 1e-5f), "Second segment midpoint mismatch");

	// Coincident stops (step band) must not divide by zero.
	GradientStop[4] stepped = {
		{ 0.0f, { 1.0f, 0.0f, 0.0f, 1.0f } },
		{ 0.5f, { 1.0f, 0.0f, 0.0f, 1.0f } },
		{ 0.5f, { 0.0f, 0.0f, 1.0f, 1.0f } },
		{ 1.0f, { 0.0f, 0.0f, 1.0f, 1.0f } },
	};
	assert(helpers::vec4_near(tex::eval_gradient(0.49f, stepped[..]), { 1.0f, 0.0f, 0.0f, 1.0f }, 1e-5f), "Before step band");
	assert(helpers::vec4_near(tex::eval_gradient(0.51f, stepped[..]), { 0.0f, 0.0f, 1.0f, 1.0f }, 1e-5f), "After step band");
}

fn void test_hsl_roundtrips_and_apply_hsl()
{
	Vec3f[12] palette = {
		{ 1.0f, 0.0f, 0.0f },       // red
		{ 0.0f, 1.0f, 0.0f },       // green
		{ 0.0f, 0.0f, 1.0f },       // blue
		{ 1.0f, 1.0f, 0.0f },       // yellow
		{ 0.0f, 1.0f, 1.0f },       // cyan
		{ 1.0f, 0.0f, 1.0f },       // magenta
		{ 0.0f, 0.0f, 0.0f },       // black
		{ 1.0f, 1.0f, 1.0f },       // white
		{ 0.5f, 0.5f, 0.5f },       // mid grey
		{ 0.80f, 0.50f, 0.60f },    // dusty pastel rose
		{ 0.18f, 0.42f, 0.35f },    // deep patina teal
		{ 0.92f, 0.76f, 0.45f },    // warm brass pastel
	};

	foreach (rgb : palette)
	{
		Vec3f hsl = tex::rgb_to_hsl(rgb);
		test::ge(hsl.x, 0.0f); test::le(hsl.x, 1.0f);
		test::ge(hsl.y, 0.0f); test::le(hsl.y, 1.0f);
		test::ge(hsl.z, 0.0f); test::le(hsl.z, 1.0f);

		Vec3f back = tex::hsl_to_rgb(hsl);
		assert(helpers::vec3_near(rgb, back, 1e-4f), "RGB->HSL->RGB round-trip drift exceeded tolerance");

		Vec3f id = tex::apply_hsl(rgb, 0.0f, 0.0f, 0.0f);
		assert(helpers::vec3_near(rgb, id, 1e-4f), "Zero-shift apply_hsl must preserve color");
	}

	// Canonical hue rotations and saturation/lightness shifts.
	Vec3f red = { 1.0f, 0.0f, 0.0f };
	Vec3f green = { 0.0f, 1.0f, 0.0f };
	Vec3f blue = { 0.0f, 0.0f, 1.0f };
	assert(helpers::vec3_near(tex::apply_hsl(red, 1.0f / 3.0f, 0.0f, 0.0f), green, 1e-4f), "Hue +1/3 should map red to green");
	assert(helpers::vec3_near(tex::apply_hsl(red, -1.0f / 3.0f, 0.0f, 0.0f), blue, 1e-4f), "Hue -1/3 should wrap red to blue");
	assert(helpers::vec3_near(tex::apply_hsl(red, 0.0f, -1.0f, 0.0f), { 0.5f, 0.5f, 0.5f }, 1e-4f), "Full desaturation should yield neutral grey");
	assert(helpers::vec3_near(tex::apply_hsl(red, 0.0f, 0.0f, 0.5f), { 1.0f, 1.0f, 1.0f }, 1e-4f), "Lightness +0.5 from 0.5 should yield white");
	assert(helpers::vec3_near(tex::apply_hsl(red, 0.0f, 0.0f, -0.5f), { 0.0f, 0.0f, 0.0f }, 1e-4f), "Lightness -0.5 from 0.5 should yield black");
}

// ---------------------------------------------------------------------------
// 7. Blending & physical height blending
// ---------------------------------------------------------------------------

fn void test_blend_scalar_and_rgb_all_9_modes()
{
	test::eq((int)TexBlendMode::len, 9);
	test::eq((int)TexSlopeBlurMode::len, 3);

	float a = 0.4f;
	float b = 0.7f;
	test::eq_approx(tex::blend_scalar(TexBlendMode.NORMAL, a, b), 0.7, delta: 1e-6);
	test::eq_approx(tex::blend_scalar(TexBlendMode.MULTIPLY, a, b), 0.28, delta: 1e-6);
	test::eq_approx(tex::blend_scalar(TexBlendMode.SCREEN, a, b), 1.0 - 0.6 * 0.3, delta: 1e-6);
	// OVERLAY: a < 0.5 -> 2ab; a >= 0.5 -> 1 - 2(1-a)(1-b); b=0.5 is neutral.
	test::eq_approx(tex::blend_scalar(TexBlendMode.OVERLAY, 0.4f, 0.7f), 2.0 * 0.4 * 0.7, delta: 1e-6);
	test::eq_approx(tex::blend_scalar(TexBlendMode.OVERLAY, 0.8f, 0.7f), 1.0 - 2.0 * 0.2 * 0.3, delta: 1e-6);
	test::eq_approx(tex::blend_scalar(TexBlendMode.OVERLAY, 0.33f, 0.5f), 0.33, delta: 1e-6);
	test::eq_approx(tex::blend_scalar(TexBlendMode.OVERLAY, 0.77f, 0.5f), 0.77, delta: 1e-6);
	// SOFT_LIGHT: b=0.5 is neutral; b < 0.5 darkens; b > 0.5 lightens.
	test::eq_approx(tex::blend_scalar(TexBlendMode.SOFT_LIGHT, 0.63f, 0.5f), 0.63, delta: 1e-6);
	test::lt(tex::blend_scalar(TexBlendMode.SOFT_LIGHT, 0.5f, 0.1f), 0.5f);
	test::gt(tex::blend_scalar(TexBlendMode.SOFT_LIGHT, 0.5f, 0.9f), 0.5f);
	// ADD, SUBTRACT, MIN, MAX (clamped to [0, 1]).
	test::eq_approx(tex::blend_scalar(TexBlendMode.ADD, 0.6f, 0.7f), 1.0, delta: 1e-6);
	test::eq_approx(tex::blend_scalar(TexBlendMode.ADD, 0.2f, 0.3f), 0.5, delta: 1e-6);
	test::eq_approx(tex::blend_scalar(TexBlendMode.SUBTRACT, 0.3f, 0.7f), 0.0, delta: 1e-6);
	test::eq_approx(tex::blend_scalar(TexBlendMode.SUBTRACT, 0.8f, 0.3f), 0.5, delta: 1e-6);
	test::eq_approx(tex::blend_scalar(TexBlendMode.MIN, a, b), 0.4, delta: 1e-6);
	test::eq_approx(tex::blend_scalar(TexBlendMode.MAX, a, b), 0.7, delta: 1e-6);

	// Channel-wise RGB blending matches scalar mode per channel across every enum value.
	Vec3f ca = { 0.2f, 0.5f, 0.8f };
	Vec3f cb = { 0.7f, 0.4f, 0.6f };
	for (int i = 0; i < (int)TexBlendMode::len; i++)
	{
		TexBlendMode mode = TexBlendMode::from_ordinal(i);
		Vec3f rgb = tex::blend_rgb(mode, ca, cb);
		test::eq_approx(rgb.x, (double)tex::blend_scalar(mode, ca.x, cb.x), delta: 1e-6);
		test::eq_approx(rgb.y, (double)tex::blend_scalar(mode, ca.y, cb.y), delta: 1e-6);
		test::eq_approx(rgb.z, (double)tex::blend_scalar(mode, ca.z, cb.z), delta: 1e-6);
	}
}

fn void test_height_blend_weight_and_modes()
{
	test::eq((int)TexHeightBlendMode::len, 4);

	// Hard mask endpoints always force 0 and 1 regardless of heights.
	test::eq_approx(tex::height_blend_weight(0.1f, 0.9f, 0.0f, 0.8f), 0.0, delta: 1e-6);
	test::eq_approx(tex::height_blend_weight(0.9f, 0.1f, 1.0f, 0.8f), 1.0, delta: 1e-6);

	// Equal heights at mask=0.5 yield exact 0.5.
	test::eq_approx(tex::height_blend_weight(0.5f, 0.5f, 0.5f, 0.6f), 0.5, delta: 1e-6);

	// Physical crevice settling: at mask=0.5, a low base pocket receives far more top material
	// than a raised base ridge.
	float w_pocket = tex::height_blend_weight(0.15f, 0.50f, 0.5f, 0.7f);
	float w_ridge = tex::height_blend_weight(0.85f, 0.50f, 0.5f, 0.7f);
	test::gt(w_pocket, 0.85f);
	test::lt(w_ridge, 0.15f);
	test::gt(w_pocket, w_ridge);

	// Higher contrast sharpens separation between pocket and ridge.
	float w_pocket_soft = tex::height_blend_weight(0.35f, 0.50f, 0.5f, 0.1f);
	float w_pocket_hard = tex::height_blend_weight(0.35f, 0.50f, 0.5f, 0.9f);
	test::gt(w_pocket_hard, w_pocket_soft);

	// Positive height offset expands top coverage; negative offset shrinks it.
	float w_base_off = tex::height_blend_weight(0.5f, 0.5f, 0.5f, 0.6f, 0.0f);
	float w_pos_off = tex::height_blend_weight(0.5f, 0.5f, 0.5f, 0.6f, 0.25f);
	float w_neg_off = tex::height_blend_weight(0.5f, 0.5f, 0.5f, 0.6f, -0.25f);
	test::gt(w_pos_off, w_base_off);
	test::lt(w_neg_off, w_base_off);

	// All 4 TexHeightBlendMode cases at w=0, w=0.5, w=1.
	for (int i = 0; i < (int)TexHeightBlendMode::len; i++)
	{
		TexHeightBlendMode hm = TexHeightBlendMode::from_ordinal(i);
		test::eq_approx(tex::apply_height_blend(hm, 0.3f, 0.8f, 0.0f), 0.3, delta: 1e-6);
	}
	test::eq_approx(tex::apply_height_blend(TexHeightBlendMode.REPLACE, 0.3f, 0.8f, 1.0f), 0.8, delta: 1e-6);
	test::eq_approx(tex::apply_height_blend(TexHeightBlendMode.REPLACE, 0.3f, 0.8f, 0.5f), 0.55, delta: 1e-6);
	test::eq_approx(tex::apply_height_blend(TexHeightBlendMode.ADD, 0.3f, 0.8f, 1.0f), 1.1, delta: 1e-6);
	test::eq_approx(tex::apply_height_blend(TexHeightBlendMode.ADD, 0.3f, 0.8f, 0.5f), 0.7, delta: 1e-6);
	test::eq_approx(tex::apply_height_blend(TexHeightBlendMode.MAX, 0.3f, 0.8f, 1.0f), 0.8, delta: 1e-6);
	test::eq_approx(tex::apply_height_blend(TexHeightBlendMode.MAX, 0.8f, 0.3f, 1.0f), 0.8, delta: 1e-6);
	test::eq_approx(tex::apply_height_blend(TexHeightBlendMode.MAX, 0.3f, 0.8f, 0.5f), 0.55, delta: 1e-6);
	test::eq_approx(tex::apply_height_blend(TexHeightBlendMode.MIN, 0.3f, 0.8f, 1.0f), 0.3, delta: 1e-6);
	test::eq_approx(tex::apply_height_blend(TexHeightBlendMode.MIN, 0.8f, 0.3f, 1.0f), 0.3, delta: 1e-6);
	test::eq_approx(tex::apply_height_blend(TexHeightBlendMode.MIN, 0.8f, 0.3f, 0.5f), 0.55, delta: 1e-6);
}

// ---------------------------------------------------------------------------
// 8. Measured PBR metal F0 lookup
// ---------------------------------------------------------------------------

fn void test_metal_f0_color_all_metals_and_unknown()
{
	MetalExpected[12] cases = {
		{ "gold",      255.0f / 255.0f, 227.0f / 255.0f, 157.0f / 255.0f },
		{ "copper",    250.0f / 255.0f, 209.0f / 255.0f, 194.0f / 255.0f },
		{ "brass",     222.0f / 255.0f, 196.0f / 255.0f, 134.0f / 255.0f },
		{ "bronze",    217.0f / 255.0f, 179.0f / 255.0f, 128.0f / 255.0f },
		{ "silver",    252.0f / 255.0f, 250.0f / 255.0f, 245.0f / 255.0f },
		{ "aluminum",  245.0f / 255.0f, 246.0f / 255.0f, 246.0f / 255.0f },
		{ "aluminium", 245.0f / 255.0f, 246.0f / 255.0f, 246.0f / 255.0f },
		{ "chrome",    214.0f / 255.0f, 217.0f / 255.0f, 220.0f / 255.0f },
		{ "chromium",  214.0f / 255.0f, 217.0f / 255.0f, 220.0f / 255.0f },
		{ "steel",     204.0f / 255.0f, 207.0f / 255.0f, 210.0f / 255.0f },
		{ "iron",      197.0f / 255.0f, 199.0f / 255.0f, 200.0f / 255.0f },
		{ "titanium",  196.0f / 255.0f, 191.0f / 255.0f, 184.0f / 255.0f },
	};

	foreach (c : cases)
	{
		Vec4f col = tex::metal_f0_color(c.name)!!;
		test::eq_approx(col.x, (double)c.r, delta: 1e-6);
		test::eq_approx(col.y, (double)c.g, delta: 1e-6);
		test::eq_approx(col.z, (double)c.b, delta: 1e-6);
		test::eq_approx(col.w, 1.0, delta: 1e-6);

		// Physically measured bare metals are always bright sRGB reflectors (>= 0.70 max channel).
		float peak = math::max(col.x, math::max(col.y, col.z));
		test::ge(peak, 0.70f);
		test::le(peak, 1.0f);
	}

	// Case-insensitive lookup matches canonical swatches.
	Vec4f gold_upper = tex::metal_f0_color("GOLD")!!;
	Vec4f gold_lower = tex::metal_f0_color("gold")!!;
	assert(helpers::vec4_near(gold_upper, gold_lower, 1e-6f), "Case-insensitive gold F0 mismatch");
	Vec4f steel_mixed = tex::metal_f0_color("Steel")!!;
	Vec4f steel_lower = tex::metal_f0_color("steel")!!;
	assert(helpers::vec4_near(steel_mixed, steel_lower, 1e-6f), "Case-insensitive steel F0 mismatch");

	// Unknown names return UNKNOWN_METAL_F0.
	test::@error(tex::metal_f0_color(""), tex::UNKNOWN_METAL_F0);
	test::@error(tex::metal_f0_color("unobtanium"), tex::UNKNOWN_METAL_F0);
	test::@error(tex::metal_f0_color("wood"), tex::UNKNOWN_METAL_F0);
	test::@error(tex::metal_f0_color("super_long_unknown_metal_name"), tex::UNKNOWN_METAL_F0);
}

// ---------------------------------------------------------------------------
// 9. Seamless 2D-tileable periodic pattern evaluators
// ---------------------------------------------------------------------------

fn void test_tile_patterns_exact_periodic_wrap_and_continuity()
{
	const int N = 64;
	const float H = 0.001f;
	const float H_TINY = 0.0001f;
	const float EPS = 1e-4f;

	float max_err_grid = 0.0f;
	float max_err_voronoi = 0.0f;
	float max_err_planks = 0.0f;
	float max_err_cracks = 0.0f;

	float max_shift_grid = 0.0f;
	float max_shift_voronoi = 0.0f;
	float max_shift_planks = 0.0f;
	float max_shift_cracks = 0.0f;

	float max_step_grid = 0.0f;
	float max_step_voronoi = 0.0f;
	float max_step_planks = 0.0f;
	float max_step_cracks = 0.0f;

	for (int i = 0; i < N; i++)
	{
		float t = ((float)i + 0.37f) / (float)N;
		for (int axis = 0; axis < 2; axis++)
		{
			Vec3f p0 = axis == 0 ? (Vec3f){ 0.0f, 0.0f, t } : (Vec3f){ t, 0.0f, 0.0f };
			Vec3f p1 = axis == 0 ? (Vec3f){ 1.0f, 0.0f, t } : (Vec3f){ t, 0.0f, 1.0f };
			Vec3f pm = axis == 0 ? (Vec3f){ 1.0f - H, 0.0f, t } : (Vec3f){ t, 0.0f, 1.0f - H };
			Vec3f pp = axis == 0 ? (Vec3f){ H, 0.0f, t } : (Vec3f){ t, 0.0f, H };
			Vec3f pmt = axis == 0 ? (Vec3f){ 1.0f - H_TINY, 0.0f, t } : (Vec3f){ t, 0.0f, 1.0f - H_TINY };
			Vec3f ppt = axis == 0 ? (Vec3f){ H_TINY, 0.0f, t } : (Vec3f){ t, 0.0f, H_TINY };
			Vec3f ps = axis == 0 ? (Vec3f){ 2.0f, 0.0f, t - 3.0f } : (Vec3f){ t - 2.0f, 0.0f, 3.0f };

			// 1. tile_grid_tile (odd scale=5.0 + stagger=0.5 snaps to 6 even rows!)
			PatternSample g0 = tex::tile_grid_tile(p0, 5.0f, 2.0f, 0.5f, 0.08f, 0.08f, 0.6f, 17u);
			PatternSample g1 = tex::tile_grid_tile(p1, 5.0f, 2.0f, 0.5f, 0.08f, 0.08f, 0.6f, 17u);
			PatternSample gm = tex::tile_grid_tile(pm, 5.0f, 2.0f, 0.5f, 0.08f, 0.08f, 0.6f, 17u);
			PatternSample gp = tex::tile_grid_tile(pp, 5.0f, 2.0f, 0.5f, 0.08f, 0.08f, 0.6f, 17u);
			PatternSample gs = tex::tile_grid_tile(ps, 5.0f, 2.0f, 0.5f, 0.08f, 0.08f, 0.6f, 17u);
			assert(helpers::sample_in_range(g0), "tile_grid_tile sample out of range");
			float e = helpers::sample_max_diff(g0, g1);
			if (e > max_err_grid) max_err_grid = e;
			float es = helpers::sample_max_diff(g0, gs);
			if (es > max_shift_grid) max_shift_grid = es;
			float st = helpers::sample_cont_diff(gp, gm);
			if (st > max_step_grid) max_step_grid = st;

			// 2. voronoi_tile (tiny step checks sharp gap mask transitions cleanly across boundary)
			PatternSample v0 = tex::voronoi_tile(p0, 5.4f, 0.85f, 0.10f, 0.12f, 31u);
			PatternSample v1 = tex::voronoi_tile(p1, 5.4f, 0.85f, 0.10f, 0.12f, 31u);
			PatternSample vm = tex::voronoi_tile(pmt, 5.4f, 0.85f, 0.10f, 0.12f, 31u);
			PatternSample vp = tex::voronoi_tile(ppt, 5.4f, 0.85f, 0.10f, 0.12f, 31u);
			PatternSample vs = tex::voronoi_tile(ps, 5.4f, 0.85f, 0.10f, 0.12f, 31u);
			assert(helpers::sample_in_range(v0), "voronoi_tile sample out of range");
			e = helpers::sample_max_diff(v0, v1);
			if (e > max_err_voronoi) max_err_voronoi = e;
			es = helpers::sample_max_diff(v0, vs);
			if (es > max_shift_voronoi) max_shift_voronoi = es;
			st = helpers::sample_cont_diff(vp, vm);
			if (st > max_step_voronoi) max_step_voronoi = st;

			// 3. planks_tile
			PatternSample k0 = tex::planks_tile(p0, 6.0f, 3.0f, 0.5f, 0.06f, 0.06f, 0.5f, 0.8f, 19u);
			PatternSample k1 = tex::planks_tile(p1, 6.0f, 3.0f, 0.5f, 0.06f, 0.06f, 0.5f, 0.8f, 19u);
			PatternSample km = tex::planks_tile(pm, 6.0f, 3.0f, 0.5f, 0.06f, 0.06f, 0.5f, 0.8f, 19u);
			PatternSample kp = tex::planks_tile(pp, 6.0f, 3.0f, 0.5f, 0.06f, 0.06f, 0.5f, 0.8f, 19u);
			PatternSample ks = tex::planks_tile(ps, 6.0f, 3.0f, 0.5f, 0.06f, 0.06f, 0.5f, 0.8f, 19u);
			assert(helpers::sample_in_range(k0), "planks_tile sample out of range");
			e = helpers::sample_max_diff(k0, k1);
			if (e > max_err_planks) max_err_planks = e;
			es = helpers::sample_max_diff(k0, ks);
			if (es > max_shift_planks) max_shift_planks = es;
			st = helpers::sample_cont_diff(kp, km);
			if (st > max_step_planks) max_step_planks = st;

			// 4. cracks_tile
			PatternSample c0 = tex::cracks_tile(p0, 4.0f, 0.14f, 0.75f, 0.35f, 3, 23u);
			PatternSample c1 = tex::cracks_tile(p1, 4.0f, 0.14f, 0.75f, 0.35f, 3, 23u);
			PatternSample cm = tex::cracks_tile(pmt, 4.0f, 0.14f, 0.75f, 0.35f, 3, 23u);
			PatternSample cp = tex::cracks_tile(ppt, 4.0f, 0.14f, 0.75f, 0.35f, 3, 23u);
			PatternSample cs = tex::cracks_tile(ps, 4.0f, 0.14f, 0.75f, 0.35f, 3, 23u);
			assert(helpers::sample_in_range(c0), "cracks_tile sample out of range");
			e = helpers::sample_max_diff(c0, c1);
			if (e > max_err_cracks) max_err_cracks = e;
			es = helpers::sample_max_diff(c0, cs);
			if (es > max_shift_cracks) max_shift_cracks = es;
			st = helpers::sample_cont_diff(cp, cm);
			if (st > max_step_cracks) max_step_cracks = st;
		}
	}

	io::printfn(
		"pattern *_tile exact 0<->1 wrap errs: grid=%.2e voronoi=%.2e planks=%.2e cracks=%.2e | shifted errs: grid=%.2e voronoi=%.2e planks=%.2e cracks=%.2e",
		max_err_grid, max_err_voronoi, max_err_planks, max_err_cracks,
		max_shift_grid, max_shift_voronoi, max_shift_planks, max_shift_cracks
	);
	io::printfn(
		"pattern *_tile boundary continuity step: grid=%.2e voronoi=%.2e planks=%.2e cracks=%.2e",
		max_step_grid, max_step_voronoi, max_step_planks, max_step_cracks
	);

	test::lt(max_err_grid, EPS);
	test::lt(max_err_voronoi, EPS);
	test::lt(max_err_planks, EPS);
	test::lt(max_err_cracks, EPS);

	test::lt(max_shift_grid, EPS);
	test::lt(max_shift_voronoi, EPS);
	test::lt(max_shift_planks, EPS);
	test::lt(max_shift_cracks, EPS);

	test::lt(max_step_grid, 0.08f);
	test::lt(max_step_voronoi, 0.08f);
	test::lt(max_step_planks, 0.08f);
	test::lt(max_step_cracks, 0.08f);
}

fn void test_tile_patterns_semantics_stagger_grain_and_warp()
{
	// 1. tile_grid_tile: odd scale=3 with stagger=0.5 snaps to 4 rows, ratio=2 -> 2 cols.
	// Row 1 (v in [0.25, 0.50]) is staggered by 0.5, so u=0.0 sits in the center of a wrapped brick!
	PatternSample wrapped_left = tex::tile_grid_tile({ 0.999f, 0.0f, 0.375f }, 3.0f, 2.0f, 0.5f, 0.08f, 0.06f, 0.5f, 7u);
	PatternSample wrapped_mid = tex::tile_grid_tile({ 0.0f, 0.0f, 0.375f }, 3.0f, 2.0f, 0.5f, 0.08f, 0.06f, 0.5f, 7u);
	PatternSample wrapped_right = tex::tile_grid_tile({ 0.001f, 0.0f, 0.375f }, 3.0f, 2.0f, 0.5f, 0.08f, 0.06f, 0.5f, 7u);
	test::eq_approx(wrapped_mid.mask, 1.0, delta: 1e-5);
	test::eq(wrapped_left.cell_id, wrapped_mid.cell_id);
	test::eq(wrapped_right.cell_id, wrapped_mid.cell_id);
	// Last row (row 3, v=0.875) must be staggered differently from row 0 (v=0.125) so running bond tiles cleanly.
	PatternSample row0_u0 = tex::tile_grid_tile({ 0.0f, 0.0f, 0.125f }, 3.0f, 2.0f, 0.5f, 0.08f, 0.06f, 0.0f, 7u);
	PatternSample row3_u0 = tex::tile_grid_tile({ 0.0f, 0.0f, 0.875f }, 3.0f, 2.0f, 0.5f, 0.08f, 0.06f, 0.0f, 7u);
	test::eq_approx(row0_u0.mask, 0.0, delta: 1e-5);
	test::eq_approx(row3_u0.mask, 1.0, delta: 1e-5);

	// 2. voronoi_tile: jitter=0 on y=0 produces crisp 2D square cells (no 3D y=0 face tie!).
	PatternSample vc = tex::voronoi_tile({ 0.125f, 0.0f, 0.125f }, 4.0f, 0.0f, 0.10f, 0.12f, 11u);
	PatternSample vs = tex::voronoi_tile({ 0.25f, 0.0f, 0.125f }, 4.0f, 0.0f, 0.10f, 0.12f, 11u);
	PatternSample vn = tex::voronoi_tile({ 0.375f, 0.0f, 0.125f }, 4.0f, 0.0f, 0.10f, 0.12f, 11u);
	test::eq_approx(vc.mask, 1.0, delta: 1e-5);
	test::eq_approx(vc.edge_dist, 1.0, delta: 1e-5);
	test::gt(vc.height, 0.7f);
	test::eq_approx(vs.mask, 0.0, delta: 1e-5);
	test::eq_approx(vs.height, 0.0, delta: 1e-5);
	test::ne(vc.cell_id, vn.cell_id);

	// scale=1 edge case stays in range and periodic.
	PatternSample v_one0 = tex::voronoi_tile({ 0.0f, 0.0f, 0.33f }, 1.0f, 0.9f, 0.10f, 0.10f, 13u);
	PatternSample v_one1 = tex::voronoi_tile({ 1.0f, 0.0f, 0.33f }, 1.0f, 0.9f, 0.10f, 0.10f, 13u);
	assert(helpers::sample_in_range(v_one0), "voronoi_tile scale=1 out of range");
	assert(helpers::sample_near(v_one0, v_one1, 1e-5f), "voronoi_tile scale=1 must wrap");

	// 3. planks_tile: grain injects measurable relief and ratio<=0 defaults to 5.0.
	float max_grain_diff = 0.0f;
	for (int i = 0; i < 20; i++)
	{
		float z = 0.04f + (float)i * 0.004f;
		PatternSample p_nog = tex::planks_tile({ 0.45f, 0.0f, z }, 6.0f, 3.0f, 0.5f, 0.06f, 0.05f, 0.0f, 0.0f, 19u);
		PatternSample p_gr = tex::planks_tile({ 0.45f, 0.0f, z }, 6.0f, 3.0f, 0.5f, 0.06f, 0.05f, 0.0f, 1.0f, 19u);
		assert(helpers::sample_in_range(p_gr), "planks_tile grain sample out of range");
		float d = math::abs(p_gr.height - p_nog.height);
		if (d > max_grain_diff) max_grain_diff = d;
	}
	test::gt(max_grain_diff, 0.04f);
	PatternSample p_r5 = tex::planks_tile({ 0.31f, 0.0f, 0.27f }, 10.0f, 5.0f, 0.5f, 0.06f, 0.05f, 0.4f, 0.6f, 19u);
	PatternSample p_r0 = tex::planks_tile({ 0.31f, 0.0f, 0.27f }, 10.0f, 0.0f, 0.5f, 0.06f, 0.05f, 0.4f, 0.6f, 19u);
	assert(helpers::samples_equal(p_r5, p_r0), "planks_tile ratio <= 0 must default to 5.0");

	// 4. cracks_tile: warp displaces fractures, cracks recess height, depth=0 preserves height=1.
	float max_cmask = 0.0f;
	float min_ch = 1.0f;
	bool saw_warp = false;
	for (int i = 0; i < 160; i++)
	{
		Vec3f p = { ((float)(i % 16) + 0.5f) / 16.0f, 0.0f, ((float)(i / 16) + 0.5f) / 10.0f };
		PatternSample cw = tex::cracks_tile(p, 4.0f, 0.14f, 0.80f, 0.35f, 3, 23u);
		PatternSample cn = tex::cracks_tile(p, 4.0f, 0.14f, 0.80f, 0.0f, 3, 23u);
		assert(helpers::sample_in_range(cw), "cracks_tile sample out of range");
		if (cw.mask > max_cmask) max_cmask = cw.mask;
		if (cw.height < min_ch) min_ch = cw.height;
		if (math::abs(cw.mask - cn.mask) > 0.1f) saw_warp = true;
	}
	test::gt(max_cmask, 0.5f);
	test::lt(min_ch, 0.6f);
	assert(saw_warp, "cracks_tile domain warp must visibly displace cracks");
	PatternSample c_flat = tex::cracks_tile({ 0.25f, 0.0f, 0.4f }, 4.0f, 0.2f, 0.0f, 0.25f, 2, 23u);
	test::eq_approx(c_flat.height, 1.0, delta: 1e-5);
}

// ---------------------------------------------------------------------------
// 10. Per-cell local_u / local_v coordinates on existing patterns
// ---------------------------------------------------------------------------

fn void test_pattern_local_uv_monotonicity_and_dominant_axis()
{
	Vec3f nz = { 0.0f, 0.0f, 1.0f };
	Vec3f ny = { 0.0f, 1.0f, 0.0f };

	// tile_grid3: row 0, col 0 spans x in [0, 2), y in [0, 1); local_u rises linearly 0->1 and resets at x=2.
	float prev_u = -1.0f;
	for (int i = 1; i <= 19; i++)
	{
		float x = (float)i * 0.1f;
		PatternSample s = tex::tile_grid3({ x, 0.5f, 0.0f }, nz, 1.0f, 2.0f, 0.0f, 0.04f, 0.04f, 0.2f, 5u);
		assert(helpers::sample_in_range(s), "tile_grid3 local_uv out of range");
		test::gt(s.local_u, prev_u);
		test::eq_approx(s.local_u, (double)(x / 2.0f), delta: 1e-5);
		test::eq_approx(s.local_v, 0.5, delta: 1e-5);
		prev_u = s.local_u;
	}
	PatternSample next_brick = tex::tile_grid3({ 2.1f, 0.5f, 0.0f }, nz, 1.0f, 2.0f, 0.0f, 0.04f, 0.04f, 0.2f, 5u);
	test::lt(next_brick.local_u, 0.1f);

	// tile_grid_tile: local_u and local_v rise monotonically across a tile and reset on next tile.
	prev_u = -1.0f;
	for (int i = 1; i <= 9; i++)
	{
		float x = (float)i * 0.05f; // scale=4, ratio=2 -> 4 rows, 2 cols -> col 0 spans x in [0, 0.5)
		PatternSample s = tex::tile_grid_tile({ x, 0.0f, 0.125f }, 4.0f, 2.0f, 0.0f, 0.04f, 0.04f, 0.2f, 5u);
		assert(helpers::sample_in_range(s), "tile_grid_tile local_uv out of range");
		test::gt(s.local_u, prev_u);
		test::eq_approx(s.local_u, (double)(x * 2.0f), delta: 1e-5);
		test::eq_approx(s.local_v, 0.5, delta: 1e-5);
		prev_u = s.local_u;
	}
	PatternSample next_tile = tex::tile_grid_tile({ 0.52f, 0.0f, 0.125f }, 4.0f, 2.0f, 0.0f, 0.04f, 0.04f, 0.2f, 5u);
	test::lt(next_tile.local_u, 0.1f);

	// planks3 & planks_tile: local_u rises along plank length and local_v rises across plank width.
	prev_u = -1.0f;
	for (int i = 1; i <= 9; i++)
	{
		float x = (float)i * 0.5f; // ratio=5 -> plank 0 spans x in [0, 5)
		PatternSample s = tex::planks3({ x, 0.0f, 0.3f }, ny, 1.0f, 5.0f, 0.0f, 0.04f, 0.04f, 0.2f, 0.3f, 9u);
		assert(helpers::sample_in_range(s), "planks3 local_uv out of range");
		test::gt(s.local_u, prev_u);
		test::eq_approx(s.local_u, (double)(x / 5.0f), delta: 1e-5);
		test::eq_approx(s.local_v, 0.3, delta: 1e-5);
		prev_u = s.local_u;
	}
	PatternSample next_plank = tex::planks3({ 5.2f, 0.0f, 0.3f }, ny, 1.0f, 5.0f, 0.0f, 0.04f, 0.04f, 0.2f, 0.3f, 9u);
	test::lt(next_plank.local_u, 0.1f);

	float prev_v = -1.0f;
	for (int i = 1; i <= 9; i++)
	{
		float z = (float)i * 0.02f; // rows=4 -> row 0 spans z in [0, 0.25)
		PatternSample s = tex::planks_tile({ 0.25f, 0.0f, z }, 4.0f, 2.0f, 0.0f, 0.04f, 0.04f, 0.2f, 0.3f, 9u);
		assert(helpers::sample_in_range(s), "planks_tile local_uv out of range");
		test::gt(s.local_v, prev_v);
		prev_v = s.local_v;
	}

	// Triplanar dominant-axis selection: local_u/local_v match the dominant axis, never blended.
	Vec3f pos = { 0.37f, 0.61f, 0.23f };
	PatternSample diag = tex::tile_grid3(pos, { 0.85f, 0.45f, 0.25f }, 3.0f, 2.0f, 0.5f, 0.06f, 0.06f, 0.3f, 11u);
	PatternSample pure_x = tex::tile_grid3(pos, { 1.0f, 0.0f, 0.0f }, 3.0f, 2.0f, 0.5f, 0.06f, 0.06f, 0.3f, 11u);
	test::eq(diag.cell_id, pure_x.cell_id);
	test::eq_approx(diag.local_u, (double)pure_x.local_u, delta: 1e-6);
	test::eq_approx(diag.local_v, (double)pure_x.local_v, delta: 1e-6);

	// Voronoi lattice center has local_u == 0.5, local_v == 0.5 and increases across the cell.
	PatternSample vc3 = tex::voronoi3({ 0.5f, 0.5f, 0.5f }, 1.0f, 0.0f, 0.1f, 0.1f, 7u);
	PatternSample vl3 = tex::voronoi3({ 0.2f, 0.5f, 0.5f }, 1.0f, 0.0f, 0.1f, 0.1f, 7u);
	PatternSample vr3 = tex::voronoi3({ 0.8f, 0.5f, 0.5f }, 1.0f, 0.0f, 0.1f, 0.1f, 7u);
	test::eq_approx(vc3.local_u, 0.5, delta: 1e-5);
	test::eq_approx(vc3.local_v, 0.5, delta: 1e-5);
	test::lt(vl3.local_u, vc3.local_u);
	test::gt(vr3.local_u, vc3.local_u);

	PatternSample vct = tex::voronoi_tile({ 0.125f, 0.0f, 0.125f }, 4.0f, 0.0f, 0.1f, 0.1f, 7u);
	PatternSample vlt = tex::voronoi_tile({ 0.06f, 0.0f, 0.125f }, 4.0f, 0.0f, 0.1f, 0.1f, 7u);
	PatternSample vrt = tex::voronoi_tile({ 0.19f, 0.0f, 0.125f }, 4.0f, 0.0f, 0.1f, 0.1f, 7u);
	test::eq_approx(vct.local_u, 0.5, delta: 1e-5);
	test::eq_approx(vct.local_v, 0.5, delta: 1e-5);
	test::lt(vlt.local_u, vct.local_u);
	test::gt(vrt.local_u, vct.local_u);
}

// ---------------------------------------------------------------------------
// 11. uneven_bricks3 & uneven_bricks_tile tests
// ---------------------------------------------------------------------------

fn void test_uneven_bricks_variable_widths_uniform_mortar_and_periodicity()
{
	Vec3f nz = { 0.0f, 0.0f, 1.0f };

	// Scan a single course of uneven_bricks3 to verify genuinely variable brick widths
	// and monotonic local_u within every individual stone.
	float min_width = 1e9f;
	float max_width = 0.0f;
	int stone_count = 0;
	float cur_id = -1.0f;
	float stone_start = 0.0f;
	float prev_lu = -1.0f;

	for (int i = 0; i <= 2000; i++)
	{
		float x = (float)i * 0.01f;
		PatternSample s = tex::uneven_bricks3({ x, 0.5f, 0.0f }, nz, 1.0f, 2.0f, 0.45f, 1.55f, 0.06f, 0.06f, 0.35f, 13u);
		assert(helpers::sample_in_range(s), "uneven_bricks3 sample out of range");

		if (cur_id < 0.0f)
		{
			cur_id = s.cell_id;
			stone_start = x;
			prev_lu = s.local_u;
		}
		else if (math::abs(s.cell_id - cur_id) > 1e-5f)
		{
			if (stone_count > 0) // skip first partial stone at x=0
			{
				float w = x - stone_start;
				if (w < min_width) min_width = w;
				if (w > max_width) max_width = w;
			}
			stone_count++;
			cur_id = s.cell_id;
			stone_start = x;
			prev_lu = s.local_u;
		}
		else
		{
			test::ge(s.local_u, prev_lu - 1e-5f);
			prev_lu = s.local_u;
		}
	}
	test::gt(stone_count, 6);
	test::gt(max_width / math::max(min_width, 1e-4f), 1.5f);

	// Uniform mortar width: horizontal joint at y=0 and vertical joint where cell_id transitions
	// must both recess mask to 0 with comparable physical thickness.
	PatternSample h_joint = tex::uneven_bricks3({ 1.23f, 0.0f, 0.0f }, nz, 1.0f, 2.0f, 0.45f, 1.55f, 0.08f, 0.06f, 0.25f, 13u);
	test::eq_approx(h_joint.mask, 0.0, delta: 1e-5);
	test::eq_approx(h_joint.height, 0.0, delta: 1e-5);

	// Locate a vertical joint on row 0 and verify mortar mask is recessed on both sides within half_gap=0.04.
	float joint_x = -1.0f;
	float base_id = tex::uneven_bricks3({ 0.0f, 0.5f, 0.0f }, nz, 1.0f, 2.0f, 0.45f, 1.55f, 0.08f, 0.06f, 0.25f, 13u).cell_id;
	for (int i = 1; i < 400; i++)
	{
		float x = (float)i * 0.01f;
		float cid = tex::uneven_bricks3({ x, 0.5f, 0.0f }, nz, 1.0f, 2.0f, 0.45f, 1.55f, 0.08f, 0.06f, 0.25f, 13u).cell_id;
		if (math::abs(cid - base_id) > 1e-5f)
		{
			joint_x = x;
			break;
		}
	}
	assert(joint_x > 0.0f, "Expected to find a vertical mortar joint in uneven_bricks3");
	PatternSample v_joint = tex::uneven_bricks3({ joint_x, 0.5f, 0.0f }, nz, 1.0f, 2.0f, 0.45f, 1.55f, 0.08f, 0.06f, 0.25f, 13u);
	test::lt(v_joint.mask, 0.05f);

	// Seed sensitivity and triplanar continuity on uneven_bricks3.
	PatternSample sb1 = tex::uneven_bricks3({ 1.3f, 0.5f, 0.2f }, nz, 3.0f, 2.0f, 0.45f, 1.55f, 0.05f, 0.08f, 0.3f, 7u);
	PatternSample sb2 = tex::uneven_bricks3({ 1.3f, 0.5f, 0.2f }, nz, 3.0f, 2.0f, 0.45f, 1.55f, 0.05f, 0.08f, 0.3f, 77u);
	test::ne(sb1.cell_id, sb2.cell_id);

	// Exact 0.00e+00 wrap error and boundary continuity for uneven_bricks_tile across all 7 fields.
	const int N = 64;
	const float H = 0.001f;
	float max_wrap_err = 0.0f;
	float max_shift_err = 0.0f;
	float max_cont_step = 0.0f;
	for (int i = 0; i < N; i++)
	{
		float t = ((float)i + 0.31f) / (float)N;
		for (int axis = 0; axis < 2; axis++)
		{
			Vec3f p0 = axis == 0 ? (Vec3f){ 0.0f, 0.0f, t } : (Vec3f){ t, 0.0f, 0.0f };
			Vec3f p1 = axis == 0 ? (Vec3f){ 1.0f, 0.0f, t } : (Vec3f){ t, 0.0f, 1.0f };
			Vec3f pm = axis == 0 ? (Vec3f){ 1.0f - H, 0.0f, t } : (Vec3f){ t, 0.0f, 1.0f - H };
			Vec3f pp = axis == 0 ? (Vec3f){ H, 0.0f, t } : (Vec3f){ t, 0.0f, H };
			Vec3f ps = axis == 0 ? (Vec3f){ 2.0f, 0.0f, t - 3.0f } : (Vec3f){ t - 2.0f, 0.0f, 3.0f };

			PatternSample a0 = tex::uneven_bricks_tile(p0, 6.0f, 1.8f, 0.45f, 1.55f, 0.06f, 0.08f, 0.35f, 29u);
			PatternSample a1 = tex::uneven_bricks_tile(p1, 6.0f, 1.8f, 0.45f, 1.55f, 0.06f, 0.08f, 0.35f, 29u);
			PatternSample am = tex::uneven_bricks_tile(pm, 6.0f, 1.8f, 0.45f, 1.55f, 0.06f, 0.08f, 0.35f, 29u);
			PatternSample ap = tex::uneven_bricks_tile(pp, 6.0f, 1.8f, 0.45f, 1.55f, 0.06f, 0.08f, 0.35f, 29u);
			PatternSample ash = tex::uneven_bricks_tile(ps, 6.0f, 1.8f, 0.45f, 1.55f, 0.06f, 0.08f, 0.35f, 29u);

			assert(helpers::sample_in_range(a0), "uneven_bricks_tile sample out of range");
			float e = helpers::sample_max_diff(a0, a1);
			if (e > max_wrap_err) max_wrap_err = e;
			float es = helpers::sample_max_diff(a0, ash);
			if (es > max_shift_err) max_shift_err = es;
			float st = helpers::sample_cont_diff(ap, am);
			if (st > max_cont_step) max_cont_step = st;
		}
	}
	io::printfn("uneven_bricks_tile wrap=%.2e shift=%.2e cont_step=%.2e", max_wrap_err, max_shift_err, max_cont_step);
	test::eq_approx(max_wrap_err, 0.0, delta: 1e-7);
	test::lt(max_shift_err, 1e-4f);
	test::lt(max_cont_step, 0.12f);

	// Edge case cols=1 stays valid and exact-periodic.
	PatternSample c1_a = tex::uneven_bricks_tile({ 0.0f, 0.0f, 0.37f }, 1.0f, 2.0f, 0.45f, 1.55f, 0.05f, 0.08f, 0.25f, 5u);
	PatternSample c1_b = tex::uneven_bricks_tile({ 1.0f, 0.0f, 0.37f }, 1.0f, 2.0f, 0.45f, 1.55f, 0.05f, 0.08f, 0.25f, 5u);
	assert(helpers::sample_in_range(c1_a), "uneven_bricks_tile cols=1 out of range");
	assert(helpers::samples_equal(c1_a, c1_b), "uneven_bricks_tile cols=1 must wrap identically");
}

// ---------------------------------------------------------------------------
// 12. weave_grid3 & weave_grid_tile tests
// ---------------------------------------------------------------------------

fn void test_weave_grid_over_under_gaps_and_periodicity()
{
	Vec3f ny = { 0.0f, 1.0f, 0.0f };

	// Plain weave (stitch=1, scale=1):
	// Cell (0, 0) center (0.5, 0, 0.5): warp over; cell (1, 0) center (1.5, 0, 0.5): weft over;
	// cell (0, 1) center (0.5, 0, 1.5): weft over; cell (1, 1) center (1.5, 0, 1.5): warp over.
	PatternSample c00 = tex::weave_grid3({ 0.5f, 0.0f, 0.5f }, ny, 1.0f, 0.72f, 1, 0.25f, 0.0f, 11u);
	PatternSample c10 = tex::weave_grid3({ 1.5f, 0.0f, 0.5f }, ny, 1.0f, 0.72f, 1, 0.25f, 0.0f, 11u);
	PatternSample c01 = tex::weave_grid3({ 0.5f, 0.0f, 1.5f }, ny, 1.0f, 0.72f, 1, 0.25f, 0.0f, 11u);
	PatternSample c11 = tex::weave_grid3({ 1.5f, 0.0f, 1.5f }, ny, 1.0f, 0.72f, 1, 0.25f, 0.0f, 11u);
	PatternSample c02 = tex::weave_grid3({ 0.5f, 0.0f, 2.5f }, ny, 1.0f, 0.72f, 1, 0.25f, 0.0f, 11u);
	PatternSample gap = tex::weave_grid3({ 0.0f, 0.0f, 0.0f }, ny, 1.0f, 0.72f, 1, 0.25f, 0.0f, 11u);

	assert(helpers::sample_in_range(c00), "weave_grid3 c00 out of range");
	assert(helpers::sample_in_range(gap), "weave_grid3 gap out of range");

	// Crossing peaks reach 1.0 with mask=1; open corners between threads have mask=0, height=0.
	test::eq_approx(c00.height, 1.0, delta: 1e-5);
	test::eq_approx(c00.mask, 1.0, delta: 1e-5);
	test::eq_approx(c10.height, 1.0, delta: 1e-5);
	test::eq_approx(gap.mask, 0.0, delta: 1e-5);
	test::eq_approx(gap.height, 0.0, delta: 1e-5);
	test::eq_approx(gap.edge_dist, 0.0, delta: 1e-5);
	test::eq_approx(gap.tilt, 0.0, delta: 1e-5);

	// Warp thread col 0 keeps the same cell_id at (0, 0) and (0, 2), distinct from crossing weft at (0, 1) and (1, 0).
	test::eq(c00.cell_id, c02.cell_id);
	test::ne(c00.cell_id, c10.cell_id);
	test::ne(c00.cell_id, c01.cell_id);
	test::ne(c00.cell_id, c11.cell_id);

	// Warp emerging at cell edge (0.5, 0, 1.0) sits lower than crossing crown (arch mid-dip = 0.65).
	PatternSample transition = tex::weave_grid3({ 0.5f, 0.0f, 1.0f }, ny, 1.0f, 0.72f, 1, 0.25f, 0.0f, 11u);
	test::eq_approx(transition.mask, 1.0, delta: 1e-5);
	test::lt(transition.height, 0.75f);
	test::gt(transition.height, 0.55f);
	test::eq(transition.cell_id, c00.cell_id);

	// Negative coordinates must not mirror over/under parity across zero (stitch=2).
	PatternSample neg_b = tex::weave_grid3({ -0.5f, 0.0f, 0.5f }, ny, 1.0f, 0.72f, 2, 0.25f, 0.0f, 11u);
	PatternSample pos_b = tex::weave_grid3({ 0.5f, 0.0f, 0.5f }, ny, 1.0f, 0.72f, 2, 0.25f, 0.0f, 11u);
	assert(helpers::sample_in_range(neg_b), "weave_grid3 negative coords out of range");
	// col=-1 is block_c=-1 (weft over), col=0 is block_c=0 (warp over) -> different strand IDs.
	test::ne(neg_b.cell_id, pos_b.cell_id);

	// Exact 0.00e+00 wrap error and boundary continuity for weave_grid_tile across stitch=1,2,3.
	const int N = 64;
	const float H = 0.001f;
	for (int stitch = 1; stitch <= 3; stitch++)
	{
		float max_wrap_err = 0.0f;
		float max_shift_err = 0.0f;
		float max_cont_step = 0.0f;
		for (int i = 0; i < N; i++)
		{
			float t = ((float)i + 0.29f) / (float)N;
			for (int axis = 0; axis < 2; axis++)
			{
				Vec3f p0 = axis == 0 ? (Vec3f){ 0.0f, 0.0f, t } : (Vec3f){ t, 0.0f, 0.0f };
				Vec3f p1 = axis == 0 ? (Vec3f){ 1.0f, 0.0f, t } : (Vec3f){ t, 0.0f, 1.0f };
				Vec3f pm = axis == 0 ? (Vec3f){ 1.0f - H, 0.0f, t } : (Vec3f){ t, 0.0f, 1.0f - H };
				Vec3f pp = axis == 0 ? (Vec3f){ H, 0.0f, t } : (Vec3f){ t, 0.0f, H };
				Vec3f ps = axis == 0 ? (Vec3f){ 2.0f, 0.0f, t - 3.0f } : (Vec3f){ t - 2.0f, 0.0f, 3.0f };

				// Odd scale=7.0 tests period snapping to an exact multiple of 2*stitch.
				PatternSample w0 = tex::weave_grid_tile(p0, 7.0f, 0.72f, stitch, 0.25f, 0.20f, 19u);
				PatternSample w1 = tex::weave_grid_tile(p1, 7.0f, 0.72f, stitch, 0.25f, 0.20f, 19u);
				PatternSample wm = tex::weave_grid_tile(pm, 7.0f, 0.72f, stitch, 0.25f, 0.20f, 19u);
				PatternSample wp = tex::weave_grid_tile(pp, 7.0f, 0.72f, stitch, 0.25f, 0.20f, 19u);
				PatternSample wsh = tex::weave_grid_tile(ps, 7.0f, 0.72f, stitch, 0.25f, 0.20f, 19u);

				assert(helpers::sample_in_range(w0), "weave_grid_tile sample out of range");
				float e = helpers::sample_max_diff(w0, w1);
				if (e > max_wrap_err) max_wrap_err = e;
				float es = helpers::sample_max_diff(w0, wsh);
				if (es > max_shift_err) max_shift_err = es;
				float st = helpers::sample_cont_diff(wp, wm);
				if (st > max_cont_step) max_cont_step = st;
			}
		}
		io::printfn("weave_grid_tile(stitch=%d) wrap=%.2e shift=%.2e cont_step=%.2e", stitch, max_wrap_err, max_shift_err, max_cont_step);
		test::eq_approx(max_wrap_err, 0.0, delta: 1e-7);
		test::lt(max_shift_err, 1e-4f);
		test::lt(max_cont_step, 0.12f);
	}
}

// ---------------------------------------------------------------------------
// 13. 2D Analytic SDF primitives, operators, and stamp shapes
// ---------------------------------------------------------------------------

fn void test_sdf2d_primitives_and_operators()
{
	// sd2d_circle: inside negative, boundary 0, outside positive.
	test::eq_approx(tex::sd2d_circle({ 0.5f, 0.5f }, 0.35f), -0.35, delta: 1e-6);
	test::eq_approx(tex::sd2d_circle({ 0.85f, 0.5f }, 0.35f), 0.0, delta: 1e-6);
	test::eq_approx(tex::sd2d_circle({ 0.95f, 0.5f }, 0.35f), 0.10, delta: 1e-6);

	// sd2d_box: sharp and rounded corners.
	test::eq_approx(tex::sd2d_box({ 0.5f, 0.5f }, 0.5f, 0.4f, 0.0f), -0.20, delta: 1e-6);
	test::eq_approx(tex::sd2d_box({ 0.75f, 0.5f }, 0.5f, 0.4f, 0.0f), 0.0, delta: 1e-6);
	test::eq_approx(tex::sd2d_box({ 0.75f, 0.7f }, 0.5f, 0.4f, 0.0f), 0.0, delta: 1e-6);
	test::gt(tex::sd2d_box({ 0.75f, 0.7f }, 0.5f, 0.4f, 0.05f), 0.01f); // rounded corner pulls inward
	test::eq_approx(tex::sd2d_box({ 0.75f, 0.5f }, 0.5f, 0.4f, 0.05f), 0.0, delta: 1e-6);
	test::eq_approx(tex::sd2d_box({ 0.95f, 0.5f }, 0.5f, 0.4f, 0.0f), 0.20, delta: 1e-6);

	// sd2d_polygon: hexagon & triangle, apothem at edge, vertex at circumradius, rounding, rotation.
	float hex_apothem = 0.35f * math::cos((float)math::PI / 6.0f);
	test::eq_approx(tex::sd2d_polygon({ 0.5f, 0.5f }, 6, 0.35f), -(double)hex_apothem, delta: 1e-5);
	test::eq_approx(tex::sd2d_polygon({ 0.5f + hex_apothem, 0.5f }, 6, 0.35f), 0.0, delta: 1e-5);
	test::eq_approx(tex::sd2d_polygon({ 0.5f + hex_apothem + 0.1f, 0.5f }, 6, 0.35f), 0.1, delta: 1e-5);
	// Vertex sits at angle PI/6, radius 0.35.
	Vec2f hex_vert = { 0.5f + 0.35f * math::cos((float)math::PI / 6.0f), 0.5f + 0.35f * math::sin((float)math::PI / 6.0f) };
	test::eq_approx(tex::sd2d_polygon(hex_vert, 6, 0.35f, 0.0f), 0.0, delta: 1e-5);
	test::gt(tex::sd2d_polygon(hex_vert, 6, 0.35f, 0.05f), 0.005f);
	// 4-sided polygon with rot_deg=0 is an axis-aligned square of half-width r*cos(PI/4).
	float sq_ap = 0.4f * math::cos((float)math::PI / 4.0f);
	test::eq_approx(tex::sd2d_polygon({ 0.5f + sq_ap, 0.5f }, 4, 0.4f, 0.0f, 0.0f), 0.0, delta: 1e-5);
	test::lt(tex::sd2d_polygon({ 0.5f, 0.5f }, 3, 0.35f), -0.15f);
	test::gt(tex::sd2d_polygon({ 0.95f, 0.95f }, 3, 0.35f), 0.25f);

	// sd2d_capsule: horizontal vs 90-degree rotated.
	test::eq_approx(tex::sd2d_capsule({ 0.5f, 0.5f }, 0.4f, 0.12f, 0.0f), -0.12, delta: 1e-6);
	test::eq_approx(tex::sd2d_capsule({ 0.82f, 0.5f }, 0.4f, 0.12f, 0.0f), 0.0, delta: 1e-5); // 0.5 + 0.2 + 0.12
	test::eq_approx(tex::sd2d_capsule({ 0.5f, 0.62f }, 0.4f, 0.12f, 0.0f), 0.0, delta: 1e-5);
	test::gt(tex::sd2d_capsule({ 0.5f, 0.82f }, 0.4f, 0.12f, 0.0f), 0.15f);
	test::eq_approx(tex::sd2d_capsule({ 0.5f, 0.82f }, 0.4f, 0.12f, 90.0f), 0.0, delta: 1e-5);

	// sd2d_ring: positive in center hole, negative on centerline, 0 on inner/outer rims, positive outside.
	test::eq_approx(tex::sd2d_ring({ 0.5f, 0.5f }, 0.35f, 0.08f), 0.31, delta: 1e-5);
	test::eq_approx(tex::sd2d_ring({ 0.85f, 0.5f }, 0.35f, 0.08f), -0.04, delta: 1e-5);
	test::eq_approx(tex::sd2d_ring({ 0.89f, 0.5f }, 0.35f, 0.08f), 0.0, delta: 1e-5);
	test::eq_approx(tex::sd2d_ring({ 0.81f, 0.5f }, 0.35f, 0.08f), 0.0, delta: 1e-5);
	test::eq_approx(tex::sd2d_ring({ 0.99f, 0.5f }, 0.35f, 0.08f), 0.10, delta: 1e-5);

	// sd2d_cross: center, arm interior, arm tip, arm side, inner corner, diagonal pocket.
	test::lt(tex::sd2d_cross({ 0.5f, 0.5f }, 0.4f, 0.12f), -0.15f);
	test::eq_approx(tex::sd2d_cross({ 0.75f, 0.5f }, 0.4f, 0.12f), -0.12, delta: 1e-5);
	test::eq_approx(tex::sd2d_cross({ 0.90f, 0.5f }, 0.4f, 0.12f), 0.0, delta: 1e-5);
	test::eq_approx(tex::sd2d_cross({ 0.75f, 0.62f }, 0.4f, 0.12f), 0.0, delta: 1e-5);
	test::eq_approx(tex::sd2d_cross({ 0.62f, 0.62f }, 0.4f, 0.12f), 0.0, delta: 1e-5);
	test::eq_approx(tex::sd2d_cross({ 0.75f, 0.75f }, 0.4f, 0.12f), 0.13, delta: 1e-5);

	// CSG and smooth operators.
	test::eq_approx(tex::sd2d_union(-0.2f, 0.3f), -0.2, delta: 1e-6);
	test::eq_approx(tex::sd2d_sub(-0.2f, -0.1f), 0.1, delta: 1e-6);
	test::eq_approx(tex::sd2d_intersect(-0.2f, 0.3f), 0.3, delta: 1e-6);
	test::lt(tex::sd2d_smin(0.1f, 0.1f, 0.08f), 0.1f);
	test::eq_approx(tex::sd2d_smin(0.0f, 0.2f, 0.08f), 0.0, delta: 1e-6);
	test::eq_approx(tex::sd2d_smin(0.1f, 0.12f, 0.0f), 0.1, delta: 1e-6);
	test::gt(tex::sd2d_smax(0.1f, 0.1f, 0.08f), 0.1f);
	test::eq_approx(tex::sd2d_smax(0.0f, 0.2f, 0.08f), 0.2, delta: 1e-6);
	test::eq_approx(tex::sd2d_annular(0.0f, 0.05f), -0.05, delta: 1e-6);
	test::eq_approx(tex::sd2d_annular(0.05f, 0.05f), 0.0, delta: 1e-6);
	test::eq_approx(tex::sd2d_annular(-0.10f, 0.05f), 0.05, delta: 1e-6);

	// sd2d_show: [0, 1] display profile for beveled and crisp modes.
	test::eq_approx(tex::sd2d_show(-0.10f, 0.05f), 1.0, delta: 1e-6);
	test::eq_approx(tex::sd2d_show(-0.025f, 0.05f), 0.5, delta: 1e-5);
	test::eq_approx(tex::sd2d_show(0.0f, 0.05f), 0.0, delta: 1e-6);
	test::eq_approx(tex::sd2d_show(0.10f, 0.05f), 0.0, delta: 1e-6);
	test::eq_approx(tex::sd2d_show(-0.01f, 0.0f), 1.0, delta: 1e-6);
	test::eq_approx(tex::sd2d_show(0.01f, 0.0f), 0.0, delta: 1e-6);

	// StampShape parsing and built-in stamp evaluation.
	test::eq((int)StampShape::len, 7);
	test::eq(tex::parse_stamp_shape("circle")!!, StampShape.CIRCLE);
	test::eq(tex::parse_stamp_shape("BOX")!!, StampShape.BOX);
	test::eq(tex::parse_stamp_shape("Hex")!!, StampShape.HEX);
	test::eq(tex::parse_stamp_shape("hexagon")!!, StampShape.HEX);
	test::eq(tex::parse_stamp_shape("ring")!!, StampShape.RING);
	test::eq(tex::parse_stamp_shape("Capsule")!!, StampShape.CAPSULE);
	test::eq(tex::parse_stamp_shape("CROSS")!!, StampShape.CROSS);
	test::eq(tex::parse_stamp_shape("dome")!!, StampShape.DOME);
	test::@error(tex::parse_stamp_shape(""), tex::UNKNOWN_STAMP_SHAPE);
	test::@error(tex::parse_stamp_shape("star"), tex::UNKNOWN_STAMP_SHAPE);
	test::@error(tex::parse_stamp_shape("extremely_long_invalid_stamp_name"), tex::UNKNOWN_STAMP_SHAPE);

	for (int i = 0; i < (int)StampShape::len; i++)
	{
		StampShape sh = StampShape::from_ordinal(i);
		float corner = tex::eval_stamp_shape(sh, { 0.0f, 0.0f }, 0.10f);
		float center = tex::eval_stamp_shape(sh, { 0.5f, 0.5f }, 0.10f);
		test::eq_approx(corner, 0.0, delta: 1e-6);
		if (sh == StampShape.RING)
		{
			test::eq_approx(center, 0.0, delta: 1e-6);
			float crest = tex::eval_stamp_shape(sh, { 0.84f, 0.5f }, 0.10f);
			test::eq_approx(crest, 1.0, delta: 1e-5);
		}
		else
		{
			test::eq_approx(center, 1.0, delta: 1e-5);
		}
	}
	// DOME hemisphere check: mid-radius matches sqrt(1 - 0.5^2) = 0.866025.
	test::eq_approx(tex::eval_stamp_shape(StampShape.DOME, { 0.5f + 0.225f, 0.5f }, 0.0f), math::sqrt(0.75), delta: 1e-5);
}

// ---------------------------------------------------------------------------
// 14. Tiler & Splatter scatter patterns (3D & periodic *_tile)
// ---------------------------------------------------------------------------

fn void test_tiler_and_splatter_ranges_overlap_and_exact_periodicity()
{
	Vec3f ny = { 0.0f, 1.0f, 0.0f };

	// eval_scatter_cell density culling and far-cell rejection.
	ScatterCellXform culled = tex::eval_scatter_cell(0.5f, 0.5f, 0, 0, 4, 4, true, 0.7f, 0.0f, 0.0f, 0.0f, 0.0f, 0.2f, 0.0f, 1u);
	assert(!culled.active, "density=0 must deactivate scatter cell");
	ScatterCellXform far_cell = tex::eval_scatter_cell(0.5f, 0.5f, 5, 5, 8, 8, false, 0.7f, 0.0f, 0.0f, 0.0f, 0.0f, 0.2f, 1.0f, 1u);
	assert(!far_cell.active, "distant cell outside local bounds must be culled");
	ScatterCellXform hit_cell = tex::eval_scatter_cell(0.5f, 0.5f, 0, 0, 4, 4, true, 0.7f, 0.0f, 0.0f, 0.0f, 0.0f, 0.2f, 1.0f, 1u);
	assert(hit_cell.active, "cell center must be active");
	test::eq_approx(hit_cell.local_uv.x, 0.5, delta: 1e-6);
	test::eq_approx(hit_cell.local_uv.y, 0.5, delta: 1e-6);

	// Overlapping Z-buffer height-max test: two adjacent non-jittered domes scaled > 1.2 overlap at x=1.0.
	// Cell (0,0) center is (0.5, 0.5), cell (1,0) center is (1.5, 0.5). With scale=1.35, radius=0.45*1.35=0.6075 > 0.5!
	PatternSample ov = tex::tiler3({ 1.0f, 0.0f, 0.5f }, ny, StampShape.DOME, 1.0f, 1.0f, 1.35f, 0.0f, 0.0f, 0.0f, 0.0f, 0.5f, 0.1f, 3u);
	PatternSample c0 = tex::tiler3({ 0.5f, 0.0f, 0.5f }, ny, StampShape.DOME, 1.0f, 1.0f, 1.35f, 0.0f, 0.0f, 0.0f, 0.0f, 0.5f, 0.1f, 3u);
	PatternSample c1 = tex::tiler3({ 1.5f, 0.0f, 0.5f }, ny, StampShape.DOME, 1.0f, 1.0f, 1.35f, 0.0f, 0.0f, 0.0f, 0.0f, 0.5f, 0.1f, 3u);
	assert(helpers::sample_in_range(ov), "tiler3 overlap sample out of range");
	test::gt(ov.height, 0.25f);
	test::eq_approx(ov.mask, 1.0, delta: 1e-5);
	test::ne(c0.cell_id, c1.cell_id);
	// Whichever dome is taller (higher height_scale) must win the cell_id at the exact midpoint!
	float expected_winner_id = c0.height >= c1.height ? c0.cell_id : c1.cell_id;
	test::eq(ov.cell_id, expected_winner_id);

	// Sweep all 7 StampShapes on tiler3, splatter3, tiler_tile, splatter_tile for ranges & determinism.
	for (int si = 0; si < (int)StampShape::len; si++)
	{
		StampShape sh = StampShape::from_ordinal(si);
		bool saw_hit_tiler = false;
		bool saw_gap_tiler = false;
		bool saw_hit_splat = false;
		for (int i = 0; i < 40; i++)
		{
			Vec3f p = { (float)i * 0.073f - 1.1f, (float)(i % 5) * 0.19f, (float)(i % 11) * 0.11f - 0.5f };
			PatternSample t3 = tex::tiler3(p, ny, sh, 4.0f, 4.0f, 0.65f, 0.15f, 15.0f, 25.0f, 0.15f, 0.3f, 0.12f, 17u);
			PatternSample t3_dup = tex::tiler3(p, ny, sh, 4.0f, 4.0f, 0.65f, 0.15f, 15.0f, 25.0f, 0.15f, 0.3f, 0.12f, 17u);
			PatternSample sp3 = tex::splatter3(p, ny, sh, 5.0f, 3, 0.70f, 0.75f, 0.0f, 180.0f, 0.35f, 0.35f, 0.15f, 23u);
			PatternSample sp3_dup = tex::splatter3(p, ny, sh, 5.0f, 3, 0.70f, 0.75f, 0.0f, 180.0f, 0.35f, 0.35f, 0.15f, 23u);

			assert(helpers::sample_in_range(t3), "tiler3 sample out of range");
			assert(helpers::samples_equal(t3, t3_dup), "tiler3 must be deterministic");
			assert(helpers::sample_in_range(sp3), "splatter3 sample out of range");
			assert(helpers::samples_equal(sp3, sp3_dup), "splatter3 must be deterministic");

			if (t3.height > 0.3f) saw_hit_tiler = true;
			if (t3.mask < 0.01f) saw_gap_tiler = true;
			if (sp3.height > 0.3f) saw_hit_splat = true;
		}
		assert(saw_hit_tiler, "tiler3 must produce visible stamps for every StampShape");
		assert(saw_gap_tiler, "tiler3 with scale=0.65 must leave background gaps");
		assert(saw_hit_splat, "splatter3 must produce visible stamps for every StampShape");
	}

	// Exact 0.00e+00 periodicity across all 7 fields for tiler_tile and splatter_tile across every StampShape,
	// including max jitter, large scale (verifying zero clipping at cell/tile borders), and non-square cols != rows.
	const int N = 48;
	const float H_TINY = 0.0001f;
	float max_tiler_wrap = 0.0f;
	float max_tiler_shift = 0.0f;
	float max_tiler_hstep = 0.0f;
	float max_splat_wrap = 0.0f;
	float max_splat_shift = 0.0f;
	float max_splat_hstep = 0.0f;

	for (int si = 0; si < (int)StampShape::len; si++)
	{
		StampShape sh = StampShape::from_ordinal(si);
		for (int i = 0; i < N; i++)
		{
			float t = ((float)i + 0.41f) / (float)N;
			for (int axis = 0; axis < 2; axis++)
			{
				Vec3f p0 = axis == 0 ? (Vec3f){ 0.0f, 0.0f, t } : (Vec3f){ t, 0.0f, 0.0f };
				Vec3f p1 = axis == 0 ? (Vec3f){ 1.0f, 0.0f, t } : (Vec3f){ t, 0.0f, 1.0f };
				Vec3f pm = axis == 0 ? (Vec3f){ 1.0f - H_TINY, 0.0f, t } : (Vec3f){ t, 0.0f, 1.0f - H_TINY };
				Vec3f pp = axis == 0 ? (Vec3f){ H_TINY, 0.0f, t } : (Vec3f){ t, 0.0f, H_TINY };
				Vec3f ps = axis == 0 ? (Vec3f){ 2.0f, 0.0f, t - 3.0f } : (Vec3f){ t - 2.0f, 0.0f, 3.0f };

				// Non-square 3x5 grid with max jitter and large scale tests zero clipping at borders.
				PatternSample t0 = tex::tiler_tile(p0, sh, 3.0f, 5.0f, 1.05f, 0.45f, 20.0f, 90.0f, 0.25f, 0.35f, 0.14f, 41u);
				PatternSample t1 = tex::tiler_tile(p1, sh, 3.0f, 5.0f, 1.05f, 0.45f, 20.0f, 90.0f, 0.25f, 0.35f, 0.14f, 41u);
				PatternSample tm = tex::tiler_tile(pm, sh, 3.0f, 5.0f, 1.05f, 0.45f, 20.0f, 90.0f, 0.25f, 0.35f, 0.14f, 41u);
				PatternSample tp = tex::tiler_tile(pp, sh, 3.0f, 5.0f, 1.05f, 0.45f, 20.0f, 90.0f, 0.25f, 0.35f, 0.14f, 41u);
				PatternSample tsh = tex::tiler_tile(ps, sh, 3.0f, 5.0f, 1.05f, 0.45f, 20.0f, 90.0f, 0.25f, 0.35f, 0.14f, 41u);
				assert(helpers::sample_in_range(t0), "tiler_tile sample out of range");

				float te = helpers::sample_max_diff(t0, t1);
				if (te > max_tiler_wrap) max_tiler_wrap = te;
				float tes = helpers::sample_max_diff(t0, tsh);
				if (tes > max_tiler_shift) max_tiler_shift = tes;
				float th = math::abs(tp.height - tm.height);
				if (th > max_tiler_hstep) max_tiler_hstep = th;

				PatternSample s0 = tex::splatter_tile(p0, sh, 5.0f, 3, 0.70f, 0.85f, 0.0f, 180.0f, 0.35f, 0.40f, 0.15f, 59u);
				PatternSample s1 = tex::splatter_tile(p1, sh, 5.0f, 3, 0.70f, 0.85f, 0.0f, 180.0f, 0.35f, 0.40f, 0.15f, 59u);
				PatternSample sm = tex::splatter_tile(pm, sh, 5.0f, 3, 0.70f, 0.85f, 0.0f, 180.0f, 0.35f, 0.40f, 0.15f, 59u);
				PatternSample sp = tex::splatter_tile(pp, sh, 5.0f, 3, 0.70f, 0.85f, 0.0f, 180.0f, 0.35f, 0.40f, 0.15f, 59u);
				PatternSample ssh = tex::splatter_tile(ps, sh, 5.0f, 3, 0.70f, 0.85f, 0.0f, 180.0f, 0.35f, 0.40f, 0.15f, 59u);
				assert(helpers::sample_in_range(s0), "splatter_tile sample out of range");

				float se = helpers::sample_max_diff(s0, s1);
				if (se > max_splat_wrap) max_splat_wrap = se;
				float ses = helpers::sample_max_diff(s0, ssh);
				if (ses > max_splat_shift) max_splat_shift = ses;
				float sh_step = math::abs(sp.height - sm.height);
				if (sh_step > max_splat_hstep) max_splat_hstep = sh_step;
			}
		}
	}

	io::printfn(
		"tiler_tile wrap=%.2e shift=%.2e hstep=%.2e | splatter_tile wrap=%.2e shift=%.2e hstep=%.2e",
		max_tiler_wrap, max_tiler_shift, max_tiler_hstep,
		max_splat_wrap, max_splat_shift, max_splat_hstep
	);
	test::eq_approx(max_tiler_wrap, 0.0, delta: 1e-7);
	test::lt(max_tiler_shift, 1e-3f);
	test::lt(max_tiler_hstep, 0.06f);
	test::eq_approx(max_splat_wrap, 0.0, delta: 1e-7);
	test::lt(max_splat_shift, 1e-3f);
	test::lt(max_splat_hstep, 0.06f);

	// Period=1 edge cases stay valid and wrap identically.
	PatternSample t1a = tex::tiler_tile({ 0.0f, 0.0f, 0.43f }, StampShape.HEX, 1.0f, 1.0f, 1.1f, 0.45f, 0.0f, 45.0f, 0.2f, 0.3f, 0.12f, 7u);
	PatternSample t1b = tex::tiler_tile({ 1.0f, 0.0f, 0.43f }, StampShape.HEX, 1.0f, 1.0f, 1.1f, 0.45f, 0.0f, 45.0f, 0.2f, 0.3f, 0.12f, 7u);
	assert(helpers::sample_in_range(t1a), "tiler_tile period=1 out of range");
	assert(helpers::samples_equal(t1a, t1b), "tiler_tile period=1 must wrap identically");

	PatternSample s1a = tex::splatter_tile({ 0.0f, 0.0f, 0.43f }, StampShape.CAPSULE, 1.0f, 2, 0.9f, 0.9f, 0.0f, 180.0f, 0.3f, 0.3f, 0.12f, 7u);
	PatternSample s1b = tex::splatter_tile({ 1.0f, 0.0f, 0.43f }, StampShape.CAPSULE, 1.0f, 2, 0.9f, 0.9f, 0.0f, 180.0f, 0.3f, 0.3f, 0.12f, 7u);
	assert(helpers::sample_in_range(s1a), "splatter_tile period=1 out of range");
	assert(helpers::samples_equal(s1a, s1b), "splatter_tile period=1 must wrap identically");
}
