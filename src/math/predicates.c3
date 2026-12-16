<*
 Exact-sign adaptive geometric predicates (`orient2d`, `orient3d`, `incircle2d`).

 Uses fast IEEE-754 double evaluation with Shewchuk-style error bounds, falling back to
 exact non-overlapping floating-point expansion arithmetic only when a determinant lies
 near zero. Eliminates sign-flip degeneracy bugs in 2D CDT and 3D manifold CSG.
*>
module kiln::kmath;

import std::math;

// IEEE-754 double machine epsilon = 2^-53 and Veltkamp split constant = 2^27 + 1.
const double PRED_EPS @local = 1.1102230246251565e-16;
const double PRED_SPLITTER @local = 134217729.0;

// Shewchuk Stage-A fast-filter error constants.
const double CCWERRBOUND_A @local = (3.0 + 16.0 * PRED_EPS) * PRED_EPS;
const double O3DERRBOUND_A @local = (7.0 + 56.0 * PRED_EPS) * PRED_EPS;
const double ICCERRBOUND_A @local = (10.0 + 96.0 * PRED_EPS) * PRED_EPS;

// A compressed IEEE-754 double expansion spans at most ~42 non-overlapping components.
const sz EXP_COMPRESSED_CAP @local = 48;
const sz EXP_SCRATCH_CAP @local = 128;

struct TwoVal @local
{
	double hi;
	double lo;
}

// Exact sum `a + b = hi + lo` (Knuth's TwoSum, no magnitude ordering required).
fn TwoVal two_sum(double a, double b) @local @inline
{
	double x = a + b;
	double b_virt = x - a;
	double a_virt = x - b_virt;
	double b_round = b - b_virt;
	double a_round = a - a_virt;
	return { x, a_round + b_round };
}

// Exact difference `a - b = hi + lo`.
fn TwoVal two_diff(double a, double b) @local @inline
{
	double x = a - b;
	double b_virt = a - x;
	double a_virt = x + b_virt;
	double b_round = b_virt - b;
	double a_round = a - a_virt;
	return { x, a_round + b_round };
}

// Veltkamp split of `a` into exact 26-bit halves `hi + lo`.
fn TwoVal split_f64(double a) @local @inline
{
	double c = PRED_SPLITTER * a;
	double a_big = c - a;
	double a_hi = c - a_big;
	return { a_hi, a - a_hi };
}

// Exact product `a * b = hi + lo` (Dekker's TwoProduct without FMA assumptions).
fn TwoVal two_prod(double a, double b) @local @inline
{
	double x = a * b;
	TwoVal sa = split_f64(a);
	TwoVal sb = split_f64(b);
	double err1 = x - (sa.hi * sb.hi);
	double err2 = err1 - (sa.lo * sb.hi);
	double err3 = err2 - (sa.hi * sb.lo);
	return { x, (sa.lo * sb.lo) - err3 };
}

fn sz clamped_exp_cap(sz raw) @local @inline
{
	if (raw < 1) return 1;
	return raw < EXP_COMPRESSED_CAP ? raw : EXP_COMPRESSED_CAP;
}

// Exact sign-preserving estimate of a non-overlapping expansion (most significant term decides sign).
fn double expansion_estimate(double[] e) @local @inline
{
	double sum = 0.0;
	foreach (v : e) sum += v;
	return sum;
}

<*
 Shewchuk top-down / bottom-up expansion compression pass (safe when `e` and `h` alias).
 Bounds finite double expansions to `<= EXP_COMPRESSED_CAP` terms while preserving exact sum and sign.

 @require h.len >= e.len && h.len >= 1 : "Output buffer too small for compress_expansion"
*>
fn sz compress_expansion(double[] e, double[] h) @local
{
	if (e.len == 0)
	{
		h[0] = 0.0;
		return 1;
	}
	if (e.len == 1)
	{
		h[0] = e[0];
		return 1;
	}
	foreach (v : e)
	{
		if (!math::is_finite(v))
		{
			h[0] = expansion_estimate(e);
			return 1;
		}
	}

	sz bottom = e.len - 1;
	double q_acc = e[bottom];
	for (sz i = e.len - 2; i >= 0; i--)
	{
		TwoVal s = two_sum(q_acc, e[i]);
		if (!math::is_finite(s.hi))
		{
			h[0] = s.hi;
			return 1;
		}
		if (s.lo != 0.0)
		{
			h[bottom--] = s.hi;
			q_acc = s.lo;
		}
		else
		{
			q_acc = s.hi;
		}
	}

	sz top = 0;
	for (sz i = bottom + 1; i < e.len; i++)
	{
		TwoVal s = two_sum(h[i], q_acc);
		if (!math::is_finite(s.hi))
		{
			h[0] = s.hi;
			return 1;
		}
		if (s.lo != 0.0)
		{
			h[top++] = s.lo;
		}
		q_acc = s.hi;
	}
	if (q_acc != 0.0 || top == 0)
	{
		h[top++] = q_acc;
	}
	return top;
}

<*
 Add scalar `b` to non-overlapping expansion `e`, writing zero-eliminated result to `h`.

 @require h.len >= e.len + 1 : "Output buffer too small for grow_expansion"
*>
fn sz grow_expansion_zeroelim(double[] e, double b, double[] h) @local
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

<*
 Sum two non-overlapping expansions `e` and `f` into `h` (zero-eliminated and compressed).

 @require e.len <= EXP_SCRATCH_CAP : "Left expansion exceeds scratch capacity"
 @require h.len >= clamped_exp_cap(e.len + f.len) : "Output buffer too small for expansion sum"
*>
fn sz expansion_sum_zeroelim(double[] e, double[] f, double[] h) @local
{
	double[EXP_SCRATCH_CAP] cur;
	sz n = e.len;
	for (sz i = 0; i < n; i++) cur[i] = e[i];
	foreach (fv : f)
	{
		if (fv == 0.0) continue;
		if (n >= EXP_SCRATCH_CAP)
		{
			n = compress_expansion(cur[:n], cur[..]);
		}
		n = grow_expansion_zeroelim(cur[:n], fv, cur[..]);
	}
	n = compress_expansion(cur[:n], cur[..]);
	assert(n <= h.len, "Compressed expansion sum exceeds output buffer");
	for (sz i = 0; i < n; i++) h[i] = cur[i];
	return n;
}

<*
 Multiply non-overlapping expansion `e` by scalar `b` into `h` (zero-eliminated and compressed).

 @require h.len >= clamped_exp_cap(e.len * 2) : "Output buffer too small for scaled expansion"
*>
fn sz scale_expansion_zeroelim(double[] e, double b, double[] h) @local
{
	if (b == 0.0 || e.len == 0)
	{
		h[0] = 0.0;
		return 1;
	}
	double[EXP_SCRATCH_CAP] acc;
	sz acc_len = 0;
	foreach (en : e)
	{
		TwoVal p = two_prod(en, b);
		if (p.lo != 0.0)
		{
			if (acc_len >= EXP_SCRATCH_CAP) acc_len = compress_expansion(acc[:acc_len], acc[..]);
			acc_len = grow_expansion_zeroelim(acc[:acc_len], p.lo, acc[..]);
		}
		if (p.hi != 0.0)
		{
			if (acc_len >= EXP_SCRATCH_CAP) acc_len = compress_expansion(acc[:acc_len], acc[..]);
			acc_len = grow_expansion_zeroelim(acc[:acc_len], p.hi, acc[..]);
		}
	}
	if (acc_len == 0)
	{
		h[0] = 0.0;
		return 1;
	}
	acc_len = compress_expansion(acc[:acc_len], acc[..]);
	assert(acc_len <= h.len, "Compressed scaled expansion exceeds output buffer");
	for (sz i = 0; i < acc_len; i++) h[i] = acc[i];
	return acc_len;
}

<*
 Multiply expansion `e` by a two-component value `b` into `out`.

 @require out.len >= clamped_exp_cap(e.len * 4) : "Output buffer too small for TwoVal scaling"
*>
fn sz scale_expansion_by_twoval(double[] e, TwoVal b, double[] out) @local
{
	double[EXP_COMPRESSED_CAP] p1;
	sz n1 = scale_expansion_zeroelim(e, b.lo, p1[..]);
	double[EXP_COMPRESSED_CAP] p2;
	sz n2 = scale_expansion_zeroelim(e, b.hi, p2[..]);
	return expansion_sum_zeroelim(p1[:n1], p2[:n2], out);
}

<*
 Exact 2x2 determinant `u1 * v2 - u2 * v1` of two-component values into `out`.

 @require out.len >= 16 : "Output buffer too small for 2x2 exact determinant"
*>
fn sz exact_det2_from_twovals(TwoVal u1, TwoVal u2, TwoVal v1, TwoVal v2, double[] out) @local
{
	double[2] e_u1 = { u1.lo, u1.hi };
	double[2] e_u2 = { u2.lo, u2.hi };
	double[8] pos;
	sz npos = scale_expansion_by_twoval(e_u1[..], v2, pos[..]);
	double[8] neg;
	sz nneg = scale_expansion_by_twoval(e_u2[..], (TwoVal){ -v1.hi, -v1.lo }, neg[..]);
	return expansion_sum_zeroelim(pos[:npos], neg[:nneg], out);
}

// Exact determinant of `(a - c) x (b - c)` using non-overlapping expansions.
fn double orient2d_exact(Vec2d a, Vec2d b, Vec2d c) @local
{
	TwoVal acx = two_diff(a.x, c.x);
	TwoVal bcx = two_diff(b.x, c.x);
	TwoVal acy = two_diff(a.y, c.y);
	TwoVal bcy = two_diff(b.y, c.y);

	double[16] total;
	sz nt = exact_det2_from_twovals(acx, acy, bcx, bcy, total[..]);
	double est = expansion_estimate(total[:nt]);
	return est != 0.0 ? est : total[nt - 1];
}

fn double orient3d_exact(Vec3d a, Vec3d b, Vec3d c, Vec3d d) @local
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

	double[16] bc_xy;
	sz n_bc = exact_det2_from_twovals(bdx, bdy, cdx, cdy, bc_xy[..]);
	double[EXP_COMPRESSED_CAP] term_a;
	sz n_a = scale_expansion_by_twoval(bc_xy[:n_bc], adz, term_a[..]);

	double[16] ca_xy;
	sz n_ca = exact_det2_from_twovals(cdx, cdy, adx, ady, ca_xy[..]);
	double[EXP_COMPRESSED_CAP] term_b;
	sz n_b = scale_expansion_by_twoval(ca_xy[:n_ca], bdz, term_b[..]);

	double[16] ab_xy;
	sz n_ab = exact_det2_from_twovals(adx, ady, bdx, bdy, ab_xy[..]);
	double[EXP_COMPRESSED_CAP] term_c;
	sz n_c = scale_expansion_by_twoval(ab_xy[:n_ab], cdz, term_c[..]);

	double[EXP_COMPRESSED_CAP] ab_sum;
	sz n_absum = expansion_sum_zeroelim(term_a[:n_a], term_b[:n_b], ab_sum[..]);
	double[EXP_COMPRESSED_CAP] total;
	sz nt = expansion_sum_zeroelim(ab_sum[:n_absum], term_c[:n_c], total[..]);
	double est = expansion_estimate(total[:nt]);
	return est != 0.0 ? est : total[nt - 1];
}

<*
 Exact squared length `dx^2 + dy^2` of a 2D two-component displacement vector into `out`.

 @require out.len >= 16 : "Output buffer too small for exact 2D squared length"
*>
fn sz exact_sq_len_2d(TwoVal dx, TwoVal dy, double[] out) @local
{
	double[2] ex = { dx.lo, dx.hi };
	double[2] ey = { dy.lo, dy.hi };
	double[8] xx;
	sz nx = scale_expansion_by_twoval(ex[..], dx, xx[..]);
	double[8] yy;
	sz ny = scale_expansion_by_twoval(ey[..], dy, yy[..]);
	return expansion_sum_zeroelim(xx[:nx], yy[:ny], out);
}

<*
 Multiply two compressed non-overlapping expansions `e` and `f` into `out`.

 @require out.len >= EXP_COMPRESSED_CAP : "Output buffer too small for expansion product"
*>
fn sz multiply_expansions(double[] e, double[] f, double[] out) @local
{
	double[EXP_COMPRESSED_CAP] acc;
	sz acc_len = 0;
	foreach (fv : f)
	{
		if (fv == 0.0) continue;
		double[EXP_COMPRESSED_CAP] scaled;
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

fn double incircle2d_exact(Vec2d a, Vec2d b, Vec2d c, Vec2d d) @local
{
	TwoVal adx = two_diff(a.x, d.x);
	TwoVal ady = two_diff(a.y, d.y);
	TwoVal bdx = two_diff(b.x, d.x);
	TwoVal bdy = two_diff(b.y, d.y);
	TwoVal cdx = two_diff(c.x, d.x);
	TwoVal cdy = two_diff(c.y, d.y);

	double[16] bc;
	sz n_bc = exact_det2_from_twovals(bdx, bdy, cdx, cdy, bc[..]);
	double[16] ca;
	sz n_ca = exact_det2_from_twovals(cdx, cdy, adx, ady, ca[..]);
	double[16] ab;
	sz n_ab = exact_det2_from_twovals(adx, ady, bdx, bdy, ab[..]);

	double[16] alift;
	sz n_al = exact_sq_len_2d(adx, ady, alift[..]);
	double[16] blift;
	sz n_bl = exact_sq_len_2d(bdx, bdy, blift[..]);
	double[16] clift;
	sz n_cl = exact_sq_len_2d(cdx, cdy, clift[..]);

	double[EXP_COMPRESSED_CAP] ta;
	sz n_ta = multiply_expansions(bc[:n_bc], alift[:n_al], ta[..]);
	double[EXP_COMPRESSED_CAP] tb;
	sz n_tb = multiply_expansions(ca[:n_ca], blift[:n_bl], tb[..]);
	double[EXP_COMPRESSED_CAP] tc;
	sz n_tc = multiply_expansions(ab[:n_ab], clift[:n_cl], tc[..]);

	double[EXP_COMPRESSED_CAP] sum_ab;
	sz n_sab = expansion_sum_zeroelim(ta[:n_ta], tb[:n_tb], sum_ab[..]);
	double[EXP_COMPRESSED_CAP] total;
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
	if (det > errbound || -det > errbound) return det;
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
