<*
 Exact-sign adaptive geometric predicates (`orient2d`, `orient3d`, `incircle2d`).

 Uses fast IEEE-754 double evaluation with Shewchuk-style error bounds, falling back to
 exact non-overlapping floating-point expansion arithmetic only when a determinant lies
 near zero. Eliminates sign-flip degeneracy bugs in 2D CDT and 3D manifold CSG.
*>
module kiln::kmath;

import std::math;

// IEEE-754 double machine epsilon = 2^-53 and Veltkamp split constant = 2^27 + 1.
const double PRED_EPS = 1.1102230246251565e-16;
const double PRED_SPLITTER = 134217729.0;

// Shewchuk Stage-A fast-filter error constants.
const double CCWERRBOUND_A = (3.0 + 16.0 * PRED_EPS) * PRED_EPS;
const double O3DERRBOUND_A = (7.0 + 56.0 * PRED_EPS) * PRED_EPS;
const double ICCERRBOUND_A = (10.0 + 96.0 * PRED_EPS) * PRED_EPS;

struct TwoVal @private
{
	double hi;
	double lo;
}

// Exact sum `a + b = hi + lo` (Knuth's TwoSum, no magnitude ordering required).
fn TwoVal two_sum(double a, double b) @private @inline
{
	double x = a + b;
	double b_virt = x - a;
	double a_virt = x - b_virt;
	double b_round = b - b_virt;
	double a_round = a - a_virt;
	return { x, a_round + b_round };
}

// Exact difference `a - b = hi + lo`.
fn TwoVal two_diff(double a, double b) @private @inline
{
	double x = a - b;
	double b_virt = a - x;
	double a_virt = x + b_virt;
	double b_round = b_virt - b;
	double a_round = a - a_virt;
	return { x, a_round + b_round };
}

// Veltkamp split of `a` into exact 26-bit halves `hi + lo`.
fn TwoVal split_f64(double a) @private @inline
{
	double c = PRED_SPLITTER * a;
	double a_big = c - a;
	double a_hi = c - a_big;
	return { a_hi, a - a_hi };
}

// Exact product `a * b = hi + lo` (Dekker's TwoProduct without FMA assumptions).
fn TwoVal two_prod(double a, double b) @private @inline
{
	double x = a * b;
	TwoVal sa = split_f64(a);
	TwoVal sb = split_f64(b);
	double err1 = x - (sa.hi * sb.hi);
	double err2 = err1 - (sa.lo * sb.hi);
	double err3 = err2 - (sa.hi * sb.lo);
	return { x, (sa.lo * sb.lo) - err3 };
}

// Add scalar `b` to non-overlapping expansion `e`, writing zero-eliminated result to `h`.
fn sz grow_expansion_zeroelim(double[] e, double b, double[] h) @private
{
	double q = b;
	sz h_idx = 0;
	foreach (en : e)
	{
		TwoVal s = two_sum(q, en);
		q = s.hi;
		if (s.lo != 0.0)
		{
			h[h_idx++] = s.lo;
		}
	}
	if (q != 0.0 || h_idx == 0)
	{
		h[h_idx++] = q;
	}
	return h_idx;
}

// Sum two non-overlapping expansions `e` and `f` into `h` (zero-eliminated).
fn sz expansion_sum_zeroelim(double[] e, double[] f, double[] h) @private
{
	double[1024] cur;
	sz n = e.len;
	for (sz i = 0; i < n; i++) cur[i] = e[i];
	foreach (fv : f)
	{
		n = grow_expansion_zeroelim(cur[:n], fv, cur[..]);
	}
	for (sz i = 0; i < n; i++) h[i] = cur[i];
	return n;
}

// Multiply non-overlapping expansion `e` by scalar `b` into `h` (zero-eliminated).
fn sz scale_expansion_zeroelim(double[] e, double b, double[] h) @private
{
	if (b == 0.0 || e.len == 0)
	{
		h[0] = 0.0;
		return 1;
	}
	double[1024] acc;
	sz acc_len = 0;
	foreach (en : e)
	{
		TwoVal p = two_prod(en, b);
		if (p.lo != 0.0) acc_len = grow_expansion_zeroelim(acc[:acc_len], p.lo, acc[..]);
		if (p.hi != 0.0) acc_len = grow_expansion_zeroelim(acc[:acc_len], p.hi, acc[..]);
	}
	if (acc_len == 0)
	{
		h[0] = 0.0;
		return 1;
	}
	for (sz i = 0; i < acc_len; i++) h[i] = acc[i];
	return acc_len;
}

// Exact sign-preserving estimate of a non-overlapping expansion (most significant term decides sign).
fn double expansion_estimate(double[] e) @private @inline
{
	double sum = 0.0;
	foreach (v : e) sum += v;
	return sum;
}

// Exact determinant of `(a - c) x (b - c)` using non-overlapping expansions.
fn double orient2d_exact(Vec2d a, Vec2d b, Vec2d c) @private
{
	TwoVal acx = two_diff(a.x, c.x);
	TwoVal bcx = two_diff(b.x, c.x);
	TwoVal acy = two_diff(a.y, c.y);
	TwoVal bcy = two_diff(b.y, c.y);

	double[32] axby;
	sz n1 = 0;
	double[4] t1 = { acx.lo, acx.hi, 0, 0 };
	double[8] p1;
	sz pn1 = scale_expansion_zeroelim(t1[:2], bcy.lo, p1[..]);
	double[8] p2;
	sz pn2 = scale_expansion_zeroelim(t1[:2], bcy.hi, p2[..]);
	n1 = expansion_sum_zeroelim(p1[:pn1], p2[:pn2], axby[..]);

	double[32] bxay;
	double[4] t2 = { bcx.lo, bcx.hi, 0, 0 };
	double[8] p3;
	sz pn3 = scale_expansion_zeroelim(t2[:2], -acy.lo, p3[..]);
	double[8] p4;
	sz pn4 = scale_expansion_zeroelim(t2[:2], -acy.hi, p4[..]);
	sz n2 = expansion_sum_zeroelim(p3[:pn3], p4[:pn4], bxay[..]);

	double[64] total;
	sz nt = expansion_sum_zeroelim(axby[:n1], bxay[:n2], total[..]);
	double est = expansion_estimate(total[:nt]);
	return est != 0.0 ? est : total[nt - 1];
}

fn sz exact_det2_from_twovals(TwoVal u1, TwoVal u2, TwoVal v1, TwoVal v2, double[] out) @private
{
	double[2] e_u1 = { u1.lo, u1.hi };
	double[2] e_u2 = { u2.lo, u2.hi };
	double[8] m1;
	sz n1 = scale_expansion_zeroelim(e_u1[..], v2.lo, m1[..]);
	double[8] m2;
	sz n2 = scale_expansion_zeroelim(e_u1[..], v2.hi, m2[..]);
	double[16] pos;
	sz npos = expansion_sum_zeroelim(m1[:n1], m2[:n2], pos[..]);

	double[8] m3;
	sz n3 = scale_expansion_zeroelim(e_u2[..], -v1.lo, m3[..]);
	double[8] m4;
	sz n4 = scale_expansion_zeroelim(e_u2[..], -v1.hi, m4[..]);
	double[16] neg;
	sz nneg = expansion_sum_zeroelim(m3[:n3], m4[:n4], neg[..]);

	return expansion_sum_zeroelim(pos[:npos], neg[:nneg], out);
}

fn sz scale_expansion_by_twoval(double[] e, TwoVal b, double[] out) @private
{
	double[256] p1;
	sz n1 = scale_expansion_zeroelim(e, b.lo, p1[..]);
	double[256] p2;
	sz n2 = scale_expansion_zeroelim(e, b.hi, p2[..]);
	return expansion_sum_zeroelim(p1[:n1], p2[:n2], out);
}

fn double orient3d_exact(Vec3d a, Vec3d b, Vec3d c, Vec3d d) @private
{
	TwoVal adx = two_diff(a.x, d.x);
	TwoVal bdx = two_diff(b.x, d.x);
	TwoVal cdx = two_diff(c.x, d.x);
	TwoVal ady = two_diff(a.y, d.y);
	TwoVal bdy = two_diff(b.y, d.y);
	TwoVal cdy = two_diff(c.y, d.y);
	TwoVal adz = two_diff(a.z, d.z);
	TwoVal bdz = two_diff(b.z, d.z);
	TwoVal cdz = two_diff(c.z, d.z);

	double[32] bc_xy;
	sz n_bc = exact_det2_from_twovals(bdx, bdy, cdx, cdy, bc_xy[..]);
	double[256] term_a;
	sz n_a = scale_expansion_by_twoval(bc_xy[:n_bc], adz, term_a[..]);

	double[32] ca_xy;
	sz n_ca = exact_det2_from_twovals(cdx, cdy, adx, ady, ca_xy[..]);
	double[256] term_b;
	sz n_b = scale_expansion_by_twoval(ca_xy[:n_ca], bdz, term_b[..]);

	double[32] ab_xy;
	sz n_ab = exact_det2_from_twovals(adx, ady, bdx, bdy, ab_xy[..]);
	double[256] term_c;
	sz n_c = scale_expansion_by_twoval(ab_xy[:n_ab], cdz, term_c[..]);

	double[512] ab_sum;
	sz n_absum = expansion_sum_zeroelim(term_a[:n_a], term_b[:n_b], ab_sum[..]);
	double[1024] total;
	sz nt = expansion_sum_zeroelim(ab_sum[:n_absum], term_c[:n_c], total[..]);
	double est = expansion_estimate(total[:nt]);
	return est != 0.0 ? est : total[nt - 1];
}

fn sz exact_sq_len_2d(TwoVal dx, TwoVal dy, double[] out) @private
{
	double[2] ex = { dx.lo, dx.hi };
	double[2] ey = { dy.lo, dy.hi };
	double[32] xx;
	sz nx = scale_expansion_by_twoval(ex[..], dx, xx[..]);
	double[32] yy;
	sz ny = scale_expansion_by_twoval(ey[..], dy, yy[..]);
	return expansion_sum_zeroelim(xx[:nx], yy[:ny], out);
}

fn sz multiply_expansions(double[] e, double[] f, double[] out) @private
{
	double[1024] acc;
	sz acc_len = 0;
	foreach (fv : f)
	{
		if (fv == 0.0) continue;
		double[512] scaled;
		sz ns = scale_expansion_zeroelim(e, fv, scaled[..]);
		acc_len = expansion_sum_zeroelim(acc[:acc_len], scaled[:ns], acc[..]);
	}
	if (acc_len == 0)
	{
		out[0] = 0.0;
		return 1;
	}
	for (sz i = 0; i < acc_len; i++) out[i] = acc[i];
	return acc_len;
}

fn double incircle2d_exact(Vec2d a, Vec2d b, Vec2d c, Vec2d d) @private
{
	TwoVal adx = two_diff(a.x, d.x);
	TwoVal ady = two_diff(a.y, d.y);
	TwoVal bdx = two_diff(b.x, d.x);
	TwoVal bdy = two_diff(b.y, d.y);
	TwoVal cdx = two_diff(c.x, d.x);
	TwoVal cdy = two_diff(c.y, d.y);

	double[32] bc;
	sz n_bc = exact_det2_from_twovals(bdx, bdy, cdx, cdy, bc[..]);
	double[32] ca;
	sz n_ca = exact_det2_from_twovals(cdx, cdy, adx, ady, ca[..]);
	double[32] ab;
	sz n_ab = exact_det2_from_twovals(adx, ady, bdx, bdy, ab[..]);

	double[64] alift;
	sz n_al = exact_sq_len_2d(adx, ady, alift[..]);
	double[64] blift;
	sz n_bl = exact_sq_len_2d(bdx, bdy, blift[..]);
	double[64] clift;
	sz n_cl = exact_sq_len_2d(cdx, cdy, clift[..]);

	double[512] ta;
	sz n_ta = multiply_expansions(bc[:n_bc], alift[:n_al], ta[..]);
	double[512] tb;
	sz n_tb = multiply_expansions(ca[:n_ca], blift[:n_bl], tb[..]);
	double[512] tc;
	sz n_tc = multiply_expansions(ab[:n_ab], clift[:n_cl], tc[..]);

	double[1024] sum_ab;
	sz n_sab = expansion_sum_zeroelim(ta[:n_ta], tb[:n_tb], sum_ab[..]);
	double[1024] total;
	sz nt = expansion_sum_zeroelim(sum_ab[:n_sab], tc[:n_tc], total[..]);
	double est = expansion_estimate(total[:nt]);
	return est != 0.0 ? est : total[nt - 1];
}

<*
 Exact-sign 2D orientation predicate.
 Positive when `(a, b, c)` is counter-clockwise, negative when clockwise, zero when collinear.

 @param a : "First 2D point"
 @param b : "Second 2D point"
 @param c : "Third 2D point"
 @return "Exact-sign determinant `(a - c) x (b - c)`"
*>
fn double orient2d(Vec2d a, Vec2d b, Vec2d c)
{
	double det_left = (a.x - c.x) * (b.y - c.y);
	double det_right = (a.y - c.y) * (b.x - c.x);
	double det = det_left - det_right;

	double det_sum = 0.0;
	if (det_left > 0.0)
	{
		if (det_right <= 0.0) return det;
		det_sum = det_left + det_right;
	}
	else if (det_left < 0.0)
	{
		if (det_right >= 0.0) return det;
		det_sum = -det_left - det_right;
	}
	else
	{
		return det;
	}

	double errbound = CCWERRBOUND_A * det_sum;
	if (det >= errbound || -det >= errbound) return det;
	return orient2d_exact(a, b, c);
}

<*
 Exact-sign 3D orientation predicate.
 Positive when `d` lies below the oriented plane `(a, b, c)` (i.e. `dot((a - d) x (b - d), (c - d)) > 0`,
 meaning `(a, b, c)` appears CCW when viewed from `d` looking from the negative normal side,
 or equivalently `dot(cross(b - a, c - a), d - a) < 0`). Zero when all four points are coplanar.

 @param a : "First plane point"
 @param b : "Second plane point"
 @param c : "Third plane point"
 @param d : "Query point"
 @return "Exact-sign determinant `det([a - d, b - d, c - d])`"
*>
fn double orient3d(Vec3d a, Vec3d b, Vec3d c, Vec3d d)
{
	double adx = a.x - d.x;
	double bdx = b.x - d.x;
	double cdx = c.x - d.x;
	double ady = a.y - d.y;
	double bdy = b.y - d.y;
	double cdy = c.y - d.y;
	double adz = a.z - d.z;
	double bdz = b.z - d.z;
	double cdz = c.z - d.z;

	double bdxcdy = bdx * cdy;
	double cdxbdy = cdx * bdy;
	double cdxady = cdx * ady;
	double adxcdy = adx * cdy;
	double adxbdy = adx * bdy;
	double bdxady = bdx * ady;

	double det = adz * (bdxcdy - cdxbdy)
		+ bdz * (cdxady - adxcdy)
		+ cdz * (adxbdy - bdxady);

	double permanent = (math::abs(bdxcdy) + math::abs(cdxbdy)) * math::abs(adz)
		+ (math::abs(cdxady) + math::abs(adxcdy)) * math::abs(bdz)
		+ (math::abs(adxbdy) + math::abs(bdxady)) * math::abs(cdz);
	double errbound = O3DERRBOUND_A * permanent;
	if (det > errbound || -det > errbound) return det;
	return orient3d_exact(a, b, c, d);
}

<*
 Exact-sign 2D incircle predicate for a CCW triangle `(a, b, c)`.
 Positive when `d` lies strictly inside the circumcircle of `(a, b, c)`, zero when cocircular,
 negative when outside.

 @param a : "First CCW triangle vertex"
 @param b : "Second CCW triangle vertex"
 @param c : "Third CCW triangle vertex"
 @param d : "Query point"
 @return "Exact-sign incircle determinant"
*>
fn double incircle2d(Vec2d a, Vec2d b, Vec2d c, Vec2d d)
{
	double adx = a.x - d.x;
	double bdx = b.x - d.x;
	double cdx = c.x - d.x;
	double ady = a.y - d.y;
	double bdy = b.y - d.y;
	double cdy = c.y - d.y;

	double bdxcdy = bdx * cdy;
	double cdxbdy = cdx * bdy;
	double alift = adx * adx + ady * ady;

	double cdxady = cdx * ady;
	double adxcdy = adx * cdy;
	double blift = bdx * bdx + bdy * bdy;

	double adxbdy = adx * bdy;
	double bdxady = bdx * ady;
	double clift = cdx * cdx + cdy * cdy;

	double det = alift * (bdxcdy - cdxbdy)
		+ blift * (cdxady - adxcdy)
		+ clift * (adxbdy - bdxady);

	double permanent = (math::abs(bdxcdy) + math::abs(cdxbdy)) * alift
		+ (math::abs(cdxady) + math::abs(adxcdy)) * blift
		+ (math::abs(adxbdy) + math::abs(bdxady)) * clift;
	double errbound = ICCERRBOUND_A * permanent;
	if (det > errbound || -det > errbound) return det;
	return incircle2d_exact(a, b, c, d);
}

<*
 Convert a predicate determinant to `-1`, `0`, or `+1`.
 @param val : "Determinant returned by a predicate"
 @return "-1, 0, or 1"
*>
fn int pred_sign(double val) @inline
{
	if (val > 0.0) return 1;
	if (val < 0.0) return -1;
	return 0;
}
