module kiln_predicates_test @test;

import std::core::test;
import kiln::kmath;

fn void test_orient2d_basic_and_near_collinear()
{
	// Standard CCW, CW, collinear.
	test::gt(kmath::orient2d({ 0, 0 }, { 1, 0 }, { 0, 1 }), 0.0);
	test::lt(kmath::orient2d({ 0, 0 }, { 0, 1 }, { 1, 0 }), 0.0);
	test::eq(kmath::orient2d({ 0, 0 }, { 1, 1 }, { 2, 2 }), 0.0);

	// Adversarial near-collinear case: 2^-52 is 1 ULP at 1.0, exact det is +2^-104 > 0
	// (naive double evaluates (a-c)x(b-c) = 0.25 - 0.25 = 0.0).
	double eps = 2.220446049250313e-16;
	Vec2d a = { 0.5, 0.5 };
	Vec2d b = { 0.5 + eps, 0.5 + eps };
	Vec2d c = { 1.0, 1.0 + eps };
	// Exact: (a-c) x (b-c) = (-0.5)(-0.5) - (-0.5 - eps)(-0.5 + eps) = 0.25 - (0.25 - eps^2) = +eps^2 > 0!
	test::gt(kmath::orient2d(a, b, c), 0.0);
	test::lt(kmath::orient2d(b, a, c), 0.0);
}

fn void test_orient3d_basic_and_coplanar()
{
	Vec3d a = { 0, 0, 0 };
	Vec3d b = { 1, 0, 0 };
	Vec3d c = { 0, 1, 0 };

	// Normal of (a,b,c) is +Z; d at z=-1 is on negative side -> orient3d > 0.
	test::gt(kmath::orient3d(a, b, c, { 0, 0, -1 }), 0.0);
	// d at z=+1 is on positive normal side -> orient3d < 0.
	test::lt(kmath::orient3d(a, b, c, { 0, 0, 1 }), 0.0);
	// Strictly coplanar -> exact 0.
	test::eq(kmath::orient3d(a, b, c, { 0.3, 0.4, 0.0 }), 0.0);

	// Near-coplanar exact sign check.
	double tiny = 1e-14;
	test::lt(kmath::orient3d({ 1e6, 0, 0 }, { 1e6 + 1, 0, 0 }, { 1e6, 1, 0 }, { 1e6 + 0.5, 0.5, tiny }), 0.0);
	test::gt(kmath::orient3d({ 1e6, 0, 0 }, { 1e6 + 1, 0, 0 }, { 1e6, 1, 0 }, { 1e6 + 0.5, 0.5, -tiny }), 0.0);
}

fn void test_incircle2d_basic_and_cocircular()
{
	Vec2d a = { 1, 0 };
	Vec2d b = { 0, 1 };
	Vec2d c = { -1, 0 };

	// Origin is strictly inside unit circle -> > 0.
	test::gt(kmath::incircle2d(a, b, c, { 0, 0 }), 0.0);
	// (0, -1) lies exactly on unit circle -> == 0.
	test::eq(kmath::incircle2d(a, b, c, { 0, -1 }), 0.0);
	// (0, -2) lies outside -> < 0.
	test::lt(kmath::incircle2d(a, b, c, { 0, -2 }), 0.0);

	// Tiny perturbation inside vs outside the circle.
	test::gt(kmath::incircle2d(a, b, c, { 0, -1.0 + 1e-15 }), 0.0);
	test::lt(kmath::incircle2d(a, b, c, { 0, -1.0 - 1e-15 }), 0.0);
}
