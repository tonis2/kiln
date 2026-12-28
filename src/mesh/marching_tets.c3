<*
 Shared narrow-band Kuhn 6-tetrahedra Marching Tetrahedra extractor and guarded
 tangent-relaxation surface projection core for `kiln::mesh` (`sdf.c3`, `remesh.c3`).
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import std::sort;
import kiln::kmath;

<* Returned by `mt_extract_surface` when active voxel or emitted triangle budgets are exceeded. *>
excuse MT_LIMIT_EXCEEDED @private;

const int MT_MACRO_BLOCK_SIZE @local = 16;
const int MT_CACHE_X_MASK @local = 31;
const int MT_CACHE_Y_MASK @local = 31;
const int MT_CACHE_Z_MASK @local = 15;
const sz MT_CACHE_SIZE @local = 32 * 32 * 16;
const double MT_MIN_SAFE_COS @local = 0.3;

// Kuhn 6-tetrahedra decomposition of unit cube corners `dx | (dy << 1) | (dz << 2)`.
// Every tet has positive orientation (`det > 0`) and opposite cube faces share identical diagonals.
const char[4][6] MT_KUHN_TETS @local = {
	{ 0, 1, 3, 7 },
	{ 0, 1, 7, 5 },
	{ 0, 2, 7, 3 },
	{ 0, 2, 6, 7 },
	{ 0, 4, 5, 7 },
	{ 0, 4, 7, 6 },
};

// Local endpoint indices (0..3) for each of the 6 edges of a tetrahedron.
const char[2][6] MT_TET_EDGE_CORNERS @local = {
	{ 0, 1 }, // 0: e01
	{ 0, 2 }, // 1: e02
	{ 0, 3 }, // 2: e03
	{ 1, 2 }, // 3: e12
	{ 1, 3 }, // 4: e13
	{ 2, 3 }, // 5: e23
};

// Triangle count (0, 1, or 2) emitted for each 4-bit inside mask (`d <= iso`).
const char[16] MT_TET_TRI_COUNT @local = {
	0, 1, 1, 2, 1, 2, 2, 1,
	1, 2, 2, 1, 2, 1, 1, 0,
};

// Outward CCW edge triples (up to 2 triangles = 6 edge indices) per inside mask for a positive tet.
const char[6][16] MT_TET_TRI_EDGES @local = {
	{ 0, 0, 0, 0, 0, 0 }, // 0
	{ 0, 1, 2, 0, 0, 0 }, // 1: v0 inside
	{ 0, 4, 3, 0, 0, 0 }, // 2: v1 inside
	{ 1, 2, 4, 1, 4, 3 }, // 3: v0, v1 inside
	{ 1, 3, 5, 0, 0, 0 }, // 4: v2 inside
	{ 0, 3, 5, 0, 5, 2 }, // 5: v0, v2 inside
	{ 0, 4, 5, 0, 5, 1 }, // 6: v1, v2 inside
	{ 2, 4, 5, 0, 0, 0 }, // 7: v3 outside
	{ 2, 5, 4, 0, 0, 0 }, // 8: v3 inside
	{ 0, 5, 4, 0, 1, 5 }, // 9: v0, v3 inside
	{ 0, 5, 3, 0, 2, 5 }, // 10: v1, v3 inside
	{ 1, 5, 3, 0, 0, 0 }, // 11: v2 outside
	{ 1, 4, 2, 1, 3, 4 }, // 12: v2, v3 inside
	{ 0, 3, 4, 0, 0, 0 }, // 13: v1 outside
	{ 0, 2, 1, 0, 0, 0 }, // 14: v0 outside
	{ 0, 0, 0, 0, 0, 0 }, // 15
};

<* Scalar distance field sampled and conservatively culled by `mt_extract_surface`. *>
interface MtField @private
{
	fn double eval(Vec3d pt);
	fn bool can_cull_sphere(Vec3d center, double half_diag);
}

<* Surface projection callback used by `mt_relax_project_verts`. *>
interface MtProjector @private
{
	fn Vec3d prepare_normal(Vec3d p, Vec3d mesh_n);
	fn Vec3d? project_primary(Vec3d p_smooth, Vec3d mesh_n);
	fn Vec3d? project_fallback(Vec3d p, Vec3d mesh_n);
}

<* Narrow-band grid layout and budget parameters for Marching Tetrahedra extraction. *>
struct MtGridConfig @private
{
	Vec3d origin;          // world-space position of corner (0, 0, 0)
	double h;              // uniform voxel cell size in meters
	double iso;            // target isosurface threshold
	double t_min;          // minimum edge interpolation clamp so cut triangles avoid degeneracy
	int nx;                // grid cells along X
	int ny;                // grid cells along Y
	int nz;                // grid cells along Z
	bool sub_cull_2x2;     // when true, sub-cull empty 2x2x2 octants inside each 4x4x4 block
	MatId material;        // material id assigned to every emitted triangle
	sz max_active_voxels;  // safety cap on active cells marched
	sz max_tris;           // safety cap on total emitted triangles
}

<* Scratch vertex -> incident triangle linked list in `tmem` for guarded surface relaxation. *>
struct MtTriFan @private
{
	sz[] vert_tri_head;
	sz[] corner_next;
	sz[] corner_tri;
}

// Fixed-size 3D-tiled direct-mapped corner cache (`256 KB` in tmem) shared across adjacent
// active blocks without allocating a dense `nx * ny * nz` grid. Stores `cid + 1` so zeroed
// slots never collide with corner `0`.
struct MtCornerSlot @local
{
	uint cid_plus_one;
	double d;
}

struct MtRunContext @local
{
	MtField field;
	MtGridConfig cfg;
	int stride_y;
	int stride_z;
}

fn double mt_corner_cache_eval(
	MtRunContext* ctx,
	MtCornerSlot[] cache,
	int gx, int gy, int gz,
	uint cid) @local @inline
{
	int slot = (gx & MT_CACHE_X_MASK)
		| ((gy & MT_CACHE_Y_MASK) << 5)
		| ((gz & MT_CACHE_Z_MASK) << 10);
	MtCornerSlot* entry = &cache[slot];
	uint tag = cid + 1;
	if (entry.cid_plus_one == tag) return entry.d;
	Vec3d pt = {
		ctx.cfg.origin.x + (double)gx * ctx.cfg.h,
		ctx.cfg.origin.y + (double)gy * ctx.cfg.h,
		ctx.cfg.origin.z + (double)gz * ctx.cfg.h,
	};
	double dv = ctx.field.eval(pt);
	entry.cid_plus_one = tag;
	entry.d = dv;
	return dv;
}

fn bool mt_block_can_cull(MtRunContext* ctx, int x0, int y0, int z0, int x1, int y1, int z1) @local @inline
{
	double h = ctx.cfg.h;
	Vec3d blk_center = {
		ctx.cfg.origin.x + (double)(x0 + x1) * 0.5 * h,
		ctx.cfg.origin.y + (double)(y0 + y1) * 0.5 * h,
		ctx.cfg.origin.z + (double)(z0 + z1) * 0.5 * h,
	};
	double bdx = (double)(x1 - x0) * h;
	double bdy = (double)(y1 - y0) * h;
	double bdz = (double)(z1 - z0) * h;
	double half_diag = 0.5 * math::sqrt(bdx * bdx + bdy * bdy + bdz * bdz);
	return ctx.field.can_cull_sphere(blk_center, half_diag);
}

fn ulong mt_pack_block_key(int bx, int by, int bz) @local @inline
{
	return ((ulong)(uint)bz << 32) | ((ulong)(uint)by << 16) | (ulong)(uint)bx;
}

// Hierarchically cull coarse blocks (`16 -> 8 -> 4`) and collect surviving `4x4x4` block keys.
fn void mt_collect_active_blocks(
	MtRunContext* ctx,
	List {ulong}* out_blocks,
	int x0, int y0, int z0,
	int x1, int y1, int z1,
	int block_size) @local
{
	if (mt_block_can_cull(ctx, x0, y0, z0, x1, y1, z1)) return;

	int sx = x1 - x0;
	int sy = y1 - y0;
	int sz_c = z1 - z0;
	while (block_size > 4)
	{
		int half = block_size / 2;
		if (sx > half || sy > half || sz_c > half) break;
		block_size = half;
	}

	if (block_size <= 4)
	{
		out_blocks.push(mt_pack_block_key(x0, y0, z0));
		return;
	}

	int sub = block_size / 2;
	for (int bz = z0; bz < z1; bz += sub)
	{
		int bz1 = math::min(bz + sub, z1);
		for (int by = y0; by < y1; by += sub)
		{
			int by1 = math::min(by + sub, y1);
			for (int bx = x0; bx < x1; bx += sub)
			{
				int bx1 = math::min(bx + sub, x1);
				mt_collect_active_blocks(ctx, out_blocks, bx, by, bz, bx1, by1, bz1, sub);
			}
		}
	}
}

// Fetch or emit the welded zero-crossing vertex on grid edge `(c0, c1)`.
fn uint mt_get_or_add_edge_vert(
	PolyMesh* mesh,
	HashMap {ulong, uint}* edge_verts,
	uint c0, Vec3d p0, double d0,
	uint c1, Vec3d p1, double d1,
	double iso,
	double t_min) @local
{
	ulong key = undirected_edge_key(c0, c1);
	if (try existing = (*edge_verts)[key]) return existing;

	// Always interpolate from lower corner id to higher for deterministic bit-exact placement.
	Vec3d a_p = p0;
	Vec3d b_p = p1;
	double a_d = d0;
	double b_d = d1;
	if (c1 < c0)
	{
		a_p = p1;
		b_p = p0;
		a_d = d1;
		b_d = d0;
	}

	double denom = b_d - a_d;
	double t = math::abs(denom) > 1e-18 ? (iso - a_d) / denom : 0.5;
	t = math::clamp(t, t_min, 1.0 - t_min);
	uint vid = mesh.add_vert(a_p + (b_p - a_p) * t);
	(*edge_verts)[key] = vid;
	return vid;
}

fn void? mt_march_cell_tets(
	MtRunContext* ctx,
	PolyMesh* out,
	HashMap {ulong, uint}* edge_verts,
	Vec3d[8]* cp,
	double[8]* cd,
	uint[8]* cid) @local
{
	for (int ti = 0; ti < 6; ti++)
	{
		char[4] tc = MT_KUHN_TETS[ti];
		uint tmask = 0;
		for (int v = 0; v < 4; v++)
		{
			if ((*cd)[tc[v]] <= ctx.cfg.iso) tmask |= (1u << v);
		}
		int tri_n = (int)MT_TET_TRI_COUNT[tmask];
		if (tri_n == 0) continue;

		if (out.faces.len() + (sz)tri_n > ctx.cfg.max_tris) return MT_LIMIT_EXCEEDED~;

		char[6] edges = MT_TET_TRI_EDGES[tmask];
		for (int k = 0; k < tri_n; k++)
		{
			uint[3] tri_v;
			for (int m = 0; m < 3; m++)
			{
				char e = edges[k * 3 + m];
				int c0 = tc[MT_TET_EDGE_CORNERS[e][0]];
				int c1 = tc[MT_TET_EDGE_CORNERS[e][1]];
				tri_v[m] = mt_get_or_add_edge_vert(
					out, edge_verts,
					(*cid)[c0], (*cp)[c0], (*cd)[c0],
					(*cid)[c1], (*cp)[c1], (*cd)[c1],
					ctx.cfg.iso, ctx.cfg.t_min);
			}
			out.add_face(tri_v[..], ctx.cfg.material);
		}
	}
}

fn void mt_eval_octant_corners(
	MtRunContext* ctx,
	MtCornerSlot[] cache,
	double[125]* block_d,
	char[125]* block_has,
	int bx, int by, int bz,
	int lx0, int lx1,
	int ly0, int ly1,
	int lz0, int lz1,
	int b_sy, int b_sz,
	bool* any_in,
	bool* any_out) @local
{
	for (int lz = lz0; lz <= lz1; lz++)
	{
		int gz = bz + lz;
		int gz_off = gz * ctx.stride_z;
		int bz_off = lz * b_sz;
		for (int ly = ly0; ly <= ly1; ly++)
		{
			int gy = by + ly;
			int gyz_off = gy * ctx.stride_y + gz_off;
			int byz_off = ly * b_sy + bz_off;
			for (int lx = lx0; lx <= lx1; lx++)
			{
				int bi = lx + byz_off;
				if ((*block_has)[bi] != 0) continue;
				int gx = bx + lx;
				uint cid = (uint)(gx + gyz_off);
				double dv = mt_corner_cache_eval(ctx, cache, gx, gy, gz, cid);
				(*block_d)[bi] = dv;
				(*block_has)[bi] = 1;
				if (dv <= ctx.cfg.iso) { *any_in = true; } else { *any_out = true; }
			}
		}
	}
}

// March one active `4x4x4` block in canonical local `(lz, ly, lx)` raster order.
fn void? mt_march_block_4x4x4(
	MtRunContext* ctx,
	MtCornerSlot[] cache,
	PolyMesh* out,
	HashMap {ulong, uint}* edge_verts,
	sz* active_voxels,
	int bx, int by, int bz,
	int sx_c, int sy_c, int sz_c) @local
{
	uint oct_mask = 0xFF;
	if (ctx.cfg.sub_cull_2x2 && (sx_c > 2 || sy_c > 2 || sz_c > 2))
	{
		oct_mask = 0;
		for (int oz = 0; oz < 2; oz++)
		{
			int z0 = bz + oz * 2;
			if (z0 >= bz + sz_c) continue;
			int z1 = math::min(z0 + 2, bz + sz_c);
			for (int oy = 0; oy < 2; oy++)
			{
				int y0 = by + oy * 2;
				if (y0 >= by + sy_c) continue;
				int y1 = math::min(y0 + 2, by + sy_c);
				for (int ox = 0; ox < 2; ox++)
				{
					int x0 = bx + ox * 2;
					if (x0 >= bx + sx_c) continue;
					int x1 = math::min(x0 + 2, bx + sx_c);
					if (!mt_block_can_cull(ctx, x0, y0, z0, x1, y1, z1))
					{
						oct_mask |= (1u << (ox | (oy << 1) | (oz << 2)));
						*active_voxels += (sz)(x1 - x0) * (sz)(y1 - y0) * (sz)(z1 - z0);
					}
				}
			}
		}
		if (oct_mask == 0) return;
	}
	else
	{
		*active_voxels += (sz)sx_c * (sz)sy_c * (sz)sz_c;
	}
	if (*active_voxels > ctx.cfg.max_active_voxels) return MT_LIMIT_EXCEEDED~;

	int cx_n = sx_c + 1;
	int cy_n = sy_c + 1;
	int b_sy = cx_n;
	int b_sz = cx_n * cy_n;

	double[125] block_d @noinit;
	char[125] block_has;
	bool any_in = false;
	bool any_out = false;

	if (oct_mask == 0xFF)
	{
		mt_eval_octant_corners(
			ctx, cache, &block_d, &block_has,
			bx, by, bz, 0, sx_c, 0, sy_c, 0, sz_c, b_sy, b_sz, &any_in, &any_out);
	}
	else
	{
		for (int oz = 0; oz < 2; oz++)
		{
			int lz0 = oz * 2;
			if (lz0 >= sz_c) continue;
			int lz1 = math::min(lz0 + 2, sz_c);
			for (int oy = 0; oy < 2; oy++)
			{
				int ly0 = oy * 2;
				if (ly0 >= sy_c) continue;
				int ly1 = math::min(ly0 + 2, sy_c);
				for (int ox = 0; ox < 2; ox++)
				{
					int lx0 = ox * 2;
					if (lx0 >= sx_c) continue;
					if ((oct_mask & (1u << (ox | (oy << 1) | (oz << 2)))) == 0) continue;
					int lx1 = math::min(lx0 + 2, sx_c);
					mt_eval_octant_corners(
						ctx, cache, &block_d, &block_has,
						bx, by, bz, lx0, lx1, ly0, ly1, lz0, lz1, b_sy, b_sz, &any_in, &any_out);
				}
			}
		}
	}

	if (!any_in || !any_out) return;

	double h = ctx.cfg.h;
	for (int lz = 0; lz < sz_c; lz++)
	{
		int gz = bz + lz;
		double z0 = ctx.cfg.origin.z + (double)gz * h;
		double z1 = ctx.cfg.origin.z + (double)(gz + 1) * h;
		int oz_bit = lz >= 2 ? 4 : 0;
		for (int ly = 0; ly < sy_c; ly++)
		{
			int gy = by + ly;
			double y0 = ctx.cfg.origin.y + (double)gy * h;
			double y1 = ctx.cfg.origin.y + (double)(gy + 1) * h;
			int oyz_bit = oz_bit | (ly >= 2 ? 2 : 0);
			for (int lx = 0; lx < sx_c; lx++)
			{
				int oct_bit = oyz_bit | (lx >= 2 ? 1 : 0);
				if ((oct_mask & (1u << oct_bit)) == 0) continue;

				int base_b = lx + ly * b_sy + lz * b_sz;
				double[8] cd = {
					block_d[base_b],
					block_d[base_b + 1],
					block_d[base_b + b_sy],
					block_d[base_b + 1 + b_sy],
					block_d[base_b + b_sz],
					block_d[base_b + 1 + b_sz],
					block_d[base_b + b_sy + b_sz],
					block_d[base_b + 1 + b_sy + b_sz],
				};

				uint cell_mask = 0;
				for (int c = 0; c < 8; c++)
				{
					if (cd[c] <= ctx.cfg.iso) cell_mask |= (1u << c);
				}
				if (cell_mask == 0 || cell_mask == 255) continue;

				int gx = bx + lx;
				double x0 = ctx.cfg.origin.x + (double)gx * h;
				double x1 = ctx.cfg.origin.x + (double)(gx + 1) * h;
				Vec3d[8] cp = {
					{ x0, y0, z0 },
					{ x1, y0, z0 },
					{ x0, y1, z0 },
					{ x1, y1, z0 },
					{ x0, y0, z1 },
					{ x1, y0, z1 },
					{ x0, y1, z1 },
					{ x1, y1, z1 },
				};

				uint base_g = (uint)(gx + gy * ctx.stride_y + gz * ctx.stride_z);
				uint[8] cid = {
					base_g,
					base_g + 1,
					base_g + (uint)ctx.stride_y,
					base_g + 1 + (uint)ctx.stride_y,
					base_g + (uint)ctx.stride_z,
					base_g + 1 + (uint)ctx.stride_z,
					base_g + (uint)ctx.stride_y + (uint)ctx.stride_z,
					base_g + 1 + (uint)ctx.stride_y + (uint)ctx.stride_z,
				};

				mt_march_cell_tets(ctx, out, edge_verts, &cp, &cd, &cid)!;
			}
		}
	}
}

<*
 Run hierarchical narrow-band block-sparse Kuhn Marching Tetrahedra on `field` into `out`.
 Must be called inside an active `@pool()`.

 @param field : "Scalar field and conservative sphere-culling callback"
 @param cfg : "Grid origin, voxel size, dimensions, iso-level, material, and budgets"
 @param [&inout] out : "Initialized destination `PolyMesh` receiving welded vertices and triangles"
 @require cfg.h > 0.0 : "Voxel size must be positive"
 @require cfg.nx > 0 && cfg.ny > 0 && cfg.nz > 0 : "Grid dimensions must be positive"

 @return? MT_LIMIT_EXCEEDED
*>
fn void? mt_extract_surface(MtField field, MtGridConfig cfg, PolyMesh* out) @private
{
	MtRunContext ctx = {
		.field = field,
		.cfg = cfg,
		.stride_y = cfg.nx + 1,
		.stride_z = (cfg.nx + 1) * (cfg.ny + 1),
	};

	MtCornerSlot[] corner_cache = alloc::new_array(tmem, MtCornerSlot, MT_CACHE_SIZE);
	HashMap {ulong, uint} edge_verts;
	edge_verts.tinit((sz)(cfg.nx + cfg.ny + cfg.nz) * 64 + 256);

	List {ulong} slab_blocks;
	slab_blocks.tinit(256);

	sz active_voxels = 0;
	for (int mz = 0; mz < cfg.nz; mz += MT_MACRO_BLOCK_SIZE)
	{
		int mz1 = math::min(mz + MT_MACRO_BLOCK_SIZE, cfg.nz);
		slab_blocks.clear();
		for (int my = 0; my < cfg.ny; my += MT_MACRO_BLOCK_SIZE)
		{
			int my1 = math::min(my + MT_MACRO_BLOCK_SIZE, cfg.ny);
			for (int mx = 0; mx < cfg.nx; mx += MT_MACRO_BLOCK_SIZE)
			{
				int mx1 = math::min(mx + MT_MACRO_BLOCK_SIZE, cfg.nx);
				mt_collect_active_blocks(&ctx, &slab_blocks, mx, my, mz, mx1, my1, mz1, MT_MACRO_BLOCK_SIZE);
			}
		}
		if (slab_blocks.len() == 0) continue;
		// Sort each slab's active blocks into canonical `(bz, by, bx)` raster order for deterministic mesh output.
		sort::quicksort(slab_blocks.array_view());
		foreach (key : slab_blocks)
		{
			int bx = (int)(key & 0xFFFF);
			int by = (int)((key >> 16) & 0xFFFF);
			int bz = (int)((key >> 32) & 0xFFFF);
			int sx_c = math::min(4, cfg.nx - bx);
			int sy_c = math::min(4, cfg.ny - by);
			int sz_c = math::min(4, cfg.nz - bz);
			mt_march_block_4x4x4(
				&ctx, corner_cache, out, &edge_verts, &active_voxels,
				bx, by, bz, sx_c, sy_c, sz_c)!;
		}
	}
}

<*
 Build a vertex -> incident triangle linked list in `tmem` for a triangulated `PolyMesh`.
 Must be called inside an active `@pool()`.

 @param [&in] mesh : "Triangulated mesh"

 @return "Scratch incident-triangle fan adjacency"
*>
fn MtTriFan mt_build_tri_fan(PolyMesh* mesh) @private
{
	sz n_verts = mesh.verts.len();
	sz n_faces = mesh.faces.len();
	sz[] vert_tri_head = alloc::new_array(tmem, sz, n_verts);
	foreach (&hd : vert_tri_head) *hd = -1;
	sz[] corner_next = alloc::new_array(tmem, sz, mesh.face_verts.len());
	sz[] corner_tri = alloc::new_array(tmem, sz, mesh.face_verts.len());

	for (sz fi = 0; fi < n_faces; fi++)
	{
		Face f = mesh.faces[fi];
		for (sz k = 0; k < f.count; k++)
		{
			sz slot = f.start + k;
			uint vi = mesh.face_verts[slot];
			corner_next[slot] = vert_tri_head[vi];
			corner_tri[slot] = fi;
			vert_tri_head[vi] = slot;
		}
	}

	return {
		.vert_tri_head = vert_tri_head,
		.corner_next = corner_next,
		.corner_tri = corner_tri,
	};
}

<*
 Verify every triangle incident to `vi` remains non-degenerate and unflipped when `vi` moves to `cand`.

 @param [&in] mesh : "Triangulated mesh"
 @param vi : "Candidate vertex index"
 @param cand : "Proposed new position"
 @param [&in] fan : "Prebuilt incident-triangle fan adjacency"

 @return "True when moving `vi` to `cand` preserves area floor and normal orientation"
*>
fn bool mt_vertex_move_is_safe(PolyMesh* mesh, uint vi, Vec3d cand, MtTriFan* fan) @private
{
	if (!kmath::is_finite_vec3d(cand)) return false;

	Vec3d old_pos = mesh.verts[(sz)vi];
	sz cur = fan.vert_tri_head[vi];
	while (cur >= 0)
	{
		sz fi = fan.corner_tri[cur];
		sz base = mesh.faces[fi].start;
		uint i0 = mesh.face_verts[base];
		uint i1 = mesh.face_verts[base + 1];
		uint i2 = mesh.face_verts[base + 2];

		Vec3d o0 = i0 == vi ? old_pos : mesh.verts[(sz)i0];
		Vec3d o1 = i1 == vi ? old_pos : mesh.verts[(sz)i1];
		Vec3d o2 = i2 == vi ? old_pos : mesh.verts[(sz)i2];
		Vec3d old_cross = (o1 - o0).cross(o2 - o0);
		double old_len_sq = old_cross.dot(old_cross);
		if (old_len_sq <= 0.0) return false;
		double old_len = math::sqrt(old_len_sq);
		double old_area = 0.5 * old_len;

		Vec3d n0 = i0 == vi ? cand : mesh.verts[(sz)i0];
		Vec3d n1 = i1 == vi ? cand : mesh.verts[(sz)i1];
		Vec3d n2 = i2 == vi ? cand : mesh.verts[(sz)i2];
		Vec3d new_cross = (n1 - n0).cross(n2 - n0);
		double new_len_sq = new_cross.dot(new_cross);
		if (new_len_sq <= 0.0) return false;
		double new_len = math::sqrt(new_len_sq);
		double new_area = 0.5 * new_len;

		double area_floor = math::max(MIN_FACE_AREA * 2.0, old_area * 0.1);
		if (new_area <= area_floor) return false;

		double cos_angle = old_cross.dot(new_cross) / (old_len * new_len);
		if (cos_angle <= MT_MIN_SAFE_COS) return false;

		cur = fan.corner_next[cur];
	}
	return true;
}

fn Vec3d mt_clamp_disp(Vec3d orig, Vec3d cand, double max_disp) @local @inline
{
	Vec3d delta = cand - orig;
	double dist = math::sqrt(delta.dot(delta));
	if (dist > max_disp) return orig + delta * (max_disp / dist);
	return cand;
}

<*
 Run guarded Gauss-Seidel tangential Laplacian relaxation and surface projection on `mesh`.
 Must be called inside an active `@pool()`.

 @param [&inout] mesh : "Triangulated mesh to relax and project in place"
 @param h : "Extraction voxel size in meters (`max_disp = 0.45 * h`)"
 @param iters : "Number of relaxation + projection passes"
 @param pin_x0 : "When true, pin vertices originally on `|x| <= 1e-7` to `x = 0`"
 @param projector : "Per-vertex tangent-normal and primary/fallback projection callback"
 @require h > 0.0 : "Voxel size must be positive"
*>
fn void mt_relax_project_verts(
	PolyMesh* mesh,
	double h,
	int iters,
	bool pin_x0,
	MtProjector projector) @private
{
	sz n_verts = mesh.verts.len();
	sz n_faces = mesh.faces.len();
	if (n_verts == 0 || n_faces == 0 || iters <= 0) return;

	Vec3d[] orig_pos = alloc::new_array(tmem, Vec3d, n_verts);
	orig_pos[..] = mesh.verts.array_view()[..];

	MtTriFan fan = mt_build_tri_fan(mesh);
	double max_disp = 0.45 * h;

	for (int iter = 0; iter < iters; iter++)
	{
		for (sz vi = 0; vi < n_verts; vi++)
		{
			sz cur = fan.vert_tri_head[vi];
			if (cur < 0) continue;

			Vec3d p = mesh.verts[vi];
			Vec3d sum = { 0.0, 0.0, 0.0 };
			Vec3d norm_acc = { 0.0, 0.0, 0.0 };
			int count = 0;
			while (cur >= 0)
			{
				sz fi = fan.corner_tri[cur];
				sz base = mesh.faces[fi].start;
				uint i0 = mesh.face_verts[base];
				uint i1 = mesh.face_verts[base + 1];
				uint i2 = mesh.face_verts[base + 2];
				norm_acc += (mesh.verts[(sz)i1] - mesh.verts[(sz)i0]).cross(mesh.verts[(sz)i2] - mesh.verts[(sz)i0]);
				for (sz k = 0; k < 3; k++)
				{
					uint u = mesh.face_verts[base + k];
					if (u != (uint)vi)
					{
						sum += mesh.verts[(sz)u];
						count++;
					}
				}
				cur = fan.corner_next[cur];
			}

			Vec3d mesh_n = kmath::vec3d_safe_norm(norm_acc);
			Vec3d tang_n = projector.prepare_normal(p, mesh_n);
			Vec3d p_smooth = p;
			if (count > 0)
			{
				Vec3d lap = sum / (double)count - p;
				Vec3d tang = tang_n.dot(tang_n) > 0.5 ? (lap - tang_n * lap.dot(tang_n)) : lap;
				p_smooth = p + tang * 0.25;
			}

			if (try cand = projector.project_primary(p_smooth, mesh_n))
			{
				if (pin_x0 && math::abs(orig_pos[vi].x) <= 1e-7) cand.x = 0.0;
				cand = mt_clamp_disp(orig_pos[vi], cand, max_disp);
				if (mt_vertex_move_is_safe(mesh, (uint)vi, cand, &fan))
				{
					mesh.verts[vi] = cand;
					continue;
				}
			}

			if (try fb = projector.project_fallback(p, mesh_n))
			{
				if (pin_x0 && math::abs(orig_pos[vi].x) <= 1e-7) fb.x = 0.0;
				fb = mt_clamp_disp(orig_pos[vi], fb, max_disp);
				if (mt_vertex_move_is_safe(mesh, (uint)vi, fb, &fan))
				{
					mesh.verts[vi] = fb;
				}
			}
		}
	}
}
