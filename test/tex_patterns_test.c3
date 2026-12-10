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
	return true;
}

fn bool samples_equal(PatternSample a, PatternSample b)
{
	return a.height == b.height
		&& a.mask == b.mask
		&& a.cell_id == b.cell_id
		&& a.edge_dist == b.edge_dist
		&& a.tilt == b.tilt;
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

module kiln_tex_patterns_test @test;

import std::core::test;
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
