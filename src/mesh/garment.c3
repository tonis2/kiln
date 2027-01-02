<*
 Surface-conforming garment/armor shell extraction (`op_extract`) and target-surface
 projection (`op_shrinkwrap`) for `PolyMesh`.
*>
module kiln::mesh;

import std::collections::list;
import std::collections::map;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned when `op_extract` or `op_shrinkwrap` receives invalid or out-of-range arguments. *>
excuse INVALID_GARMENT_ARGS;

<* Returned when `op_extract` selects zero valid faces from the source mesh. *>
excuse GARMENT_EMPTY_SELECTION;

<* Maximum boundary-loop Laplacian relaxation iterations allowed by `op_extract`. *>
const int MAX_GARMENT_BORDER_SMOOTH = 16;

<* Maximum tangential relaxation passes allowed by `op_shrinkwrap_ex`. *>
const int MAX_SHRINKWRAP_RELAX_ITERS = 16;

<* Minimum solid shell wall thickness in meters when `ExtractParams.solid` is true. *>
const double MIN_GARMENT_THICKNESS = 1e-5;

const double GARMENT_SYM_EPS @local = 1e-7;
const double GARMENT_SMOOTH_LAMBDA @local = 0.45;
const sz GARMENT_BVH_LEAF_MAX @local = 4;
const int GARMENT_BVH_MAX_DEPTH @local = 60;

<* Parameters controlling surface-conforming garment and armor shell extraction. *>
struct ExtractParams
{
	FaceSelector faces;  // body faces to extract (e.g. `make_tag_selector("chest|abdomen")`)
	double offset;       // outward normal displacement in meters (`>= -1.0`, default `0.006`)
	double thickness;    // shell wall thickness in meters (`>= 1e-5` when `solid`, `>= 0` otherwise)
	int border_smooth;   // tangential boundary-loop Laplacian relaxation passes (`0..16`, default `2`)
	double flare;        // extra outward normal offset smoothly decayed from open boundary loops (`0.0` default)
	bool solid;          // true = watertight 2-manifold closed shell; false = single open surface
}

<* Surface projection strategy for `op_shrinkwrap` and `op_shrinkwrap_ex`. *>
enum ShrinkwrapMode : char
{
	NEAREST_SURFACE, // closest point on any triangle of `target`, offset along smooth surface normal
	PROJECT_NORMAL,  // bidirectional ray cast along `src` vertex normal (`+-n`), falling back to `NEAREST_SURFACE`
}

<* Parameters controlling surface-conforming shrinkwrap projection (`op_shrinkwrap_ex`). *>
struct ShrinkwrapParams
{
	double offset;        // clearance offset along target smooth surface normal in meters (default `0.0`)
	ShrinkwrapMode mode;  // projection strategy (`NEAREST_SURFACE` or `PROJECT_NORMAL`)
	double strength;      // interpolation factor in `[0.0, 1.0]` between original and wrapped positions (default `1.0`)
	FaceSelector faces;   // face selector choosing which vertices of `src` move (default `ALL`)
	double feather;       // metric boundary feather width in meters across `faces` boundary (`>= 0.0`, default `0.0`)
	double max_dist;      // maximum target search distance in meters (`<= 0.0` unlimited)
	double max_angle_deg; // maximum allowed angle between source and target normals in degrees (`<= 0.0` unlimited)
	int relax_iters;      // tangential relaxation + re-projection passes (`0..16`, default `0`)
}

<* Default shrinkwrap parameters (`offset = 0.0`, `NEAREST_SURFACE`, `strength = 1.0`, `faces = ALL`). *>
const ShrinkwrapParams DEFAULT_SHRINKWRAP_PARAMS = {
	.offset = 0.0,
	.mode = NEAREST_SURFACE,
	.strength = 1.0,
	.faces = { .kind = ALL },
	.feather = 0.0,
	.max_dist = 0.0,
	.max_angle_deg = 0.0,
	.relax_iters = 0,
};

<*
 Return `ShrinkwrapParams` pre-populated with default shrinkwrap settings
 (`offset = 0.0`, `NEAREST_SURFACE`, `strength = 1.0`, `faces = ALL`).

 @return "Default shrinkwrap parameters"
*>
fn ShrinkwrapParams default_shrinkwrap_params() => DEFAULT_SHRINKWRAP_PARAMS;

<*
 Construct `ExtractParams` with standard character-clothing defaults
 (`offset=0.006`, `thickness=0.004`, `border_smooth=2`, `flare=0.0`, `solid=true`).

 @param faces : "Face selector identifying body faces to extract"

 @return "Default extraction parameters"
*>
fn ExtractParams default_extract_params(FaceSelector faces = { .kind = ALL })
{
	return {
		.faces = faces,
		.offset = 0.006,
		.thickness = 0.004,
		.border_smooth = 2,
		.flare = 0.0,
		.solid = true,
	};
}

struct GarmentBoundaryEdge @local
{
	uint from;
	uint to;
	sz src_face;
}

struct GarmentPatch @local
{
	List {Vec3d} base_pos;
	List {Vec3d} norms;
	List {bool} orig_x0;
	List {uint} src_vert;
	List {uint} fverts;
	List {sz} fstart;
	List {sz} fcount;
	List {sz} src_face;
	List {GarmentBoundaryEdge} boundary_edges;
	uint[] bnd_prev;
	uint[] bnd_next;
	uint[] bnd_in_deg;
	uint[] bnd_out_deg;
}

struct PatchCornerGraph @local
{
	sz[] vert_head;
	sz[] next_at_vert;
	sz[] src_face;
	uint[] src_vert;
	uint[] prev_vert;
	uint[] next_vert;
	HashMap {ulong, sz} out_he_corner;
	sz[] patch_vert;
}

struct ShrinkTri @local
{
	Vec3d p0;
	Vec3d p1;
	Vec3d p2;
	Vec3d n0;
	Vec3d n1;
	Vec3d n2;
	Vec3d face_n;
	Vec3d centroid;
	Aabb3d box;
}

struct ShrinkBvhNode @local
{
	Aabb3d box;
	sz left;
	sz right;
	sz start;
	sz count;
}

struct ShrinkTargetBvh @local
{
	ShrinkTri[] tris;
	ShrinkBvhNode[] nodes;
	sz[] order;
}

struct ShrinkHit @local
{
	Vec3d point;
	Vec3d normal;
}

fn void garment_sanitize_normals(Vec3d[] verts, Vec3d[] vnorms) @local
{
	for (sz vi = 0; vi < vnorms.len; vi++)
	{
		Vec3d n = kmath::vec3d_safe_norm(vnorms[vi]);
		if (n.dot(n) <= 0.5)
		{
			n = { 0, 1, 0 };
		}
		else if (math::abs(verts[vi].x) < GARMENT_SYM_EPS && math::abs(n.x) < 1e-12)
		{
			// Eliminate 1e-16 accumulation noise on true X=0 symmetry seams without disturbing shifted meshes.
			n.x = 0.0;
			n = kmath::vec3d_safe_norm(n);
		}
		vnorms[vi] = n;
	}
}

fn void shrink_compute_normals_from(PolyMesh* m, Vec3d[] verts, Vec3d[] vnorms) @local
{
	sz nf = m.faces.len();
	foreach (&vn : vnorms) *vn = { 0, 0, 0 };

	for (sz fi = 0; fi < nf; fi++)
	{
		uint[] loop = m.face_indices(fi);
		if (loop.len < 3) continue;

		Vec3d area_vec = { 0, 0, 0 };
		for (sz i = 0; i < loop.len; i++)
		{
			Vec3d a = verts[loop[i]];
			Vec3d b = verts[loop[(i + 1) % loop.len]];
			area_vec.x += (a.y - b.y) * (a.z + b.z);
			area_vec.y += (a.z - b.z) * (a.x + b.x);
			area_vec.z += (a.x - b.x) * (a.y + b.y);
		}
		if (area_vec.dot(area_vec) <= 1e-30) continue;
		foreach (vi : loop) vnorms[vi] += area_vec;
	}

	garment_sanitize_normals(verts, vnorms);
}

// Compute smooth area-weighted vertex normals across every face of `m`.
// Must be called inside an active `@pool()`.
fn Vec3d[] garment_compute_vertex_normals(PolyMesh* m) @local
{
	Vec3d[] vnorms = alloc::new_array(tmem, Vec3d, m.verts.len());
	compute_smooth_vertex_normals(m, vnorms);
	garment_sanitize_normals(m.verts.array_view(), vnorms);
	return vnorms;
}

// --- Garment Shell Extraction ---

fn bool garment_valid_extract_params(ExtractParams p) @local @inline
{
	if (!math::is_finite(p.offset) || p.offset < -1.0) return false;
	if (!math::is_finite(p.thickness) || p.thickness < 0.0) return false;
	if (p.solid && p.thickness < MIN_GARMENT_THICKNESS) return false;
	if (p.border_smooth < 0 || p.border_smooth > MAX_GARMENT_BORDER_SMOOTH) return false;
	if (!math::is_finite(p.flare) || p.flare < -1.0) return false;
	return true;
}

fn void garment_enqueue_fan_neighbors(
	PatchCornerGraph* g,
	sz cur,
	sz vi,
	sz pvid,
	List {sz}* fan_queue) @local
{
	uint u = g.src_vert[cur];
	uint next_v = g.next_vert[cur];
	uint prev_v = g.prev_vert[cur];

	// Cross outgoing edge `(u -> next_v)` via its twin `(next_v -> u)` in the adjacent face.
	if (next_v != u)
	{
		if (try twin_at_nb = g.out_he_corner[directed_edge_key(next_v, u)])
		{
			sz adj_fi = g.src_face[twin_at_nb];
			for (sz cand = g.vert_head[vi]; cand >= 0; cand = g.next_at_vert[cand])
			{
				if (g.patch_vert[cand] >= 0) continue;
				if (g.src_face[cand] != adj_fi || g.prev_vert[cand] != next_v) continue;
				g.patch_vert[cand] = pvid;
				fan_queue.push(cand);
			}
		}
	}

	// Cross incoming edge `(prev_v -> u)` via its twin `(u -> prev_v)` outgoing from `u`.
	if (prev_v != u)
	{
		if (try twin_at_u = g.out_he_corner[directed_edge_key(u, prev_v)])
		{
			if (g.patch_vert[twin_at_u] < 0)
			{
				g.patch_vert[twin_at_u] = pvid;
				fan_queue.push(twin_at_u);
			}
		}
	}
}

// Build compact patch vertices split per connected face fan at bowtie vertices so every
// boundary vertex has degree 2 and solid rim stitching never forms 4-face non-manifold edges.
fn GarmentPatch garment_build_patch(PolyMesh* src, sz[] sel_faces, Vec3d[] src_norms) @local
{
	GarmentPatch patch;
	patch.base_pos.tinit(src.verts.len());
	patch.norms.tinit(src.verts.len());
	patch.orig_x0.tinit(src.verts.len());
	patch.src_vert.tinit(src.verts.len());
	patch.fverts.tinit(sel_faces.len * 4);
	patch.fstart.tinit(sel_faces.len);
	patch.fcount.tinit(sel_faces.len);
	patch.src_face.tinit(sel_faces.len);

	sz total_corners = 0;
	foreach (fi : sel_faces) total_corners += src.faces[fi].count;

	sz nv_src = src.verts.len();
	PatchCornerGraph g;
	g.vert_head = alloc::new_array(tmem, sz, nv_src);
	foreach (&h : g.vert_head) *h = -1;
	g.next_at_vert = alloc::new_array(tmem, sz, total_corners);
	g.src_face = alloc::new_array(tmem, sz, total_corners);
	g.src_vert = alloc::new_array(tmem, uint, total_corners);
	g.prev_vert = alloc::new_array(tmem, uint, total_corners);
	g.next_vert = alloc::new_array(tmem, uint, total_corners);
	g.out_he_corner.tinit(total_corners * 2 + 16);
	g.patch_vert = alloc::new_array(tmem, sz, total_corners);
	foreach (&p : g.patch_vert) *p = -1;

	sz ci = 0;
	foreach (fi : sel_faces)
	{
		uint[] loop = src.face_indices(fi);
		sz k = loop.len;
		for (sz i = 0; i < k; i++)
		{
			uint v_prev = loop[(i + k - 1) % k];
			uint v_cur = loop[i];
			uint v_next = loop[(i + 1) % k];

			g.src_face[ci] = fi;
			g.src_vert[ci] = v_cur;
			g.prev_vert[ci] = v_prev;
			g.next_vert[ci] = v_next;
			g.next_at_vert[ci] = g.vert_head[v_cur];
			g.vert_head[v_cur] = ci;

			if (v_cur != v_next)
			{
				ulong key = directed_edge_key(v_cur, v_next);
				if (!g.out_he_corner.has_key(key)) g.out_he_corner[key] = ci;
			}
			ci++;
		}
	}

	List {sz} fan_queue;
	fan_queue.tinit(16);

	for (sz vi = 0; vi < nv_src; vi++)
	{
		for (sz seed = g.vert_head[vi]; seed >= 0; seed = g.next_at_vert[seed])
		{
			if (g.patch_vert[seed] >= 0) continue;

			sz pvid = patch.base_pos.len();
			Vec3d p = src.verts[vi];
			patch.base_pos.push(p);
			patch.norms.push(src_norms[vi]);
			patch.orig_x0.push(math::abs(p.x) < GARMENT_SYM_EPS);
			patch.src_vert.push((uint)vi);

			g.patch_vert[seed] = pvid;
			fan_queue.clear();
			fan_queue.push(seed);

			for (sz q_head = 0; q_head < fan_queue.len(); q_head++)
			{
				garment_enqueue_fan_neighbors(&g, fan_queue[q_head], vi, pvid, &fan_queue);
			}
		}
	}

	sz c_offset = 0;
	foreach (fi : sel_faces)
	{
		sz k = src.faces[fi].count;
		sz start = patch.fverts.len();
		for (sz i = 0; i < k; i++)
		{
			patch.fverts.push((uint)g.patch_vert[c_offset + i]);
		}
		patch.fstart.push(start);
		patch.fcount.push(k);
		patch.src_face.push(fi);
		c_offset += k;
	}

	// Collect directed boundary half-edges and boundary vertex neighbor links.
	sz p_vcount = patch.base_pos.len();
	sz p_fcount = patch.src_face.len();
	HashMap {ulong, bool} patch_he;
	patch_he.tinit(patch.fverts.len() + 16);
	for (sz pfi = 0; pfi < p_fcount; pfi++)
	{
		uint[] loop = patch.fverts.array_view()[patch.fstart[pfi]:patch.fcount[pfi]];
		for (sz i = 0; i < loop.len; i++)
		{
			uint a = loop[i];
			uint b = loop[(i + 1) % loop.len];
			if (a != b) patch_he[directed_edge_key(a, b)] = true;
		}
	}

	patch.boundary_edges.tinit(p_vcount + 16);
	patch.bnd_prev = alloc::new_array(tmem, uint, p_vcount);
	patch.bnd_next = alloc::new_array(tmem, uint, p_vcount);
	patch.bnd_in_deg = alloc::new_array(tmem, uint, p_vcount);
	patch.bnd_out_deg = alloc::new_array(tmem, uint, p_vcount);

	for (sz pfi = 0; pfi < p_fcount; pfi++)
	{
		uint[] loop = patch.fverts.array_view()[patch.fstart[pfi]:patch.fcount[pfi]];
		sz sfi = patch.src_face[pfi];
		for (sz i = 0; i < loop.len; i++)
		{
			uint a = loop[i];
			uint b = loop[(i + 1) % loop.len];
			if (a == b || patch_he.has_key(directed_edge_key(b, a))) continue;
			patch.boundary_edges.push({ .from = a, .to = b, .src_face = sfi });
			patch.bnd_next[a] = b;
			patch.bnd_prev[b] = a;
			patch.bnd_out_deg[a]++;
			patch.bnd_in_deg[b]++;
		}
	}

	return patch;
}

// Simultaneous Jacobi tangential Laplacian smoothing keeps bilateral X-symmetry exact.
fn void garment_smooth_patch_border(GarmentPatch* patch, int border_smooth) @local
{
	if (border_smooth <= 0 || patch.boundary_edges.len() == 0) return;

	sz p_vcount = patch.base_pos.len();
	Vec3d[] next_pos = alloc::new_array(tmem, Vec3d, p_vcount);
	for (int iter = 0; iter < border_smooth; iter++)
	{
		for (sz vi = 0; vi < p_vcount; vi++) next_pos[vi] = patch.base_pos[vi];

		for (sz vi = 0; vi < p_vcount; vi++)
		{
			if (patch.bnd_in_deg[vi] != 1 || patch.bnd_out_deg[vi] != 1) continue;
			uint b0 = patch.bnd_prev[vi];
			uint b1 = patch.bnd_next[vi];
			if (b0 == b1 || b0 == (uint)vi || b1 == (uint)vi) continue;

			Vec3d mid = (patch.base_pos[(sz)b0] + patch.base_pos[(sz)b1]) * 0.5;
			Vec3d delta = mid - patch.base_pos[vi];
			Vec3d n = patch.norms[vi];
			Vec3d tangent_delta = delta - n * delta.dot(n);
			Vec3d p_new = patch.base_pos[vi] + tangent_delta * GARMENT_SMOOTH_LAMBDA;
			if (patch.orig_x0[vi] && math::abs(p_new.x) < GARMENT_SYM_EPS) p_new.x = 0.0;
			next_pos[vi] = p_new;
		}

		for (sz vi = 0; vi < p_vcount; vi++) patch.base_pos[vi] = next_pos[vi];
	}
}

// Compute 2-ring BFS decay from open boundary vertices for hem/cuff flare.
fn double[] garment_compute_flare_weights(GarmentPatch* patch, double flare) @local
{
	sz p_vcount = patch.base_pos.len();
	double[] flare_w = alloc::new_array(tmem, double, p_vcount);
	if (flare == 0.0 || patch.boundary_edges.len() == 0) return flare_w;

	int[] ring_dist = alloc::new_array(tmem, int, p_vcount);
	foreach (&rd : ring_dist) *rd = 2;
	foreach (be : patch.boundary_edges)
	{
		ring_dist[be.from] = 0;
		ring_dist[be.to] = 0;
	}

	sz p_fcount = patch.src_face.len();
	for (sz pfi = 0; pfi < p_fcount; pfi++)
	{
		uint[] loop = patch.fverts.array_view()[patch.fstart[pfi]:patch.fcount[pfi]];
		for (sz i = 0; i < loop.len; i++)
		{
			uint u = loop[i];
			uint v = loop[(i + 1) % loop.len];
			if (ring_dist[u] == 0 && ring_dist[v] > 1) ring_dist[v] = 1;
			if (ring_dist[v] == 0 && ring_dist[u] > 1) ring_dist[u] = 1;
		}
	}

	for (sz vi = 0; vi < p_vcount; vi++)
	{
		if (ring_dist[vi] == 0) { flare_w[vi] = 1.0; }
		else if (ring_dist[vi] == 1) { flare_w[vi] = 0.5; }
	}
	return flare_w;
}

fn void garment_copy_creases(
	PolyMesh* src,
	PolyMesh* out,
	GarmentPatch* patch,
	uint inner_offset) @local
{
	if (src.edge_creases.len() == 0) return;
	sz p_fcount = patch.src_face.len();
	for (sz pfi = 0; pfi < p_fcount; pfi++)
	{
		uint[] p_loop = patch.fverts.array_view()[patch.fstart[pfi]:patch.fcount[pfi]];
		uint[] s_loop = src.face_indices(patch.src_face[pfi]);
		if (p_loop.len != s_loop.len) continue;
		for (sz i = 0; i < p_loop.len; i++)
		{
			sz next = (i + 1) % p_loop.len;
			double w = src.edge_crease(s_loop[i], s_loop[next]);
			if (w <= 0.0) continue;
			uint pa = p_loop[i];
			uint pb = p_loop[next];
			out.set_edge_crease(pa, pb, w);
			if (inner_offset > 0)
			{
				out.set_edge_crease(inner_offset + pa, inner_offset + pb, w);
			}
		}
	}
}

fn PolyMesh garment_emit_open_shell(
	PolyMesh* src,
	GarmentPatch* patch,
	double[] flare_w,
	ExtractParams params,
	Allocator allocator) @local
{
	sz p_vcount = patch.base_pos.len();
	sz p_fcount = patch.src_face.len();

	PolyMesh out;
	out.init_like(src, allocator);
	out.verts.reserve(p_vcount);
	out.faces.reserve(p_fcount);
	out.face_verts.reserve(patch.fverts.len());

	bool has_vcol = src.vcolors.len() == src.verts.len() && src.vcolors.len() > 0;
	if (has_vcol) out.vcolors.reserve(p_vcount);
	bool has_vmask = src.has_vmasks();
	if (has_vmask) out.vmasks.reserve(p_vcount);
	bool has_skin = src.has_skin();
	if (has_skin)
	{
		out.set_skin_skeleton(src.skin_skeleton);
		out.skin.reserve(p_vcount);
	}

	for (sz vi = 0; vi < p_vcount; vi++)
	{
		double off = params.offset + flare_w[vi] * params.flare;
		Vec3d p = patch.base_pos[vi] + patch.norms[vi] * off;
		if (patch.orig_x0[vi] && math::abs(p.x) < GARMENT_SYM_EPS) p.x = 0.0;
		out.add_vert(p);
		if (has_vcol) out.vcolors.push(src.vcolors[(sz)patch.src_vert[vi]]);
		if (has_vmask) out.vmasks.push(src.vmasks[(sz)patch.src_vert[vi]]);
		if (has_skin) out.skin.push(src.skin[(sz)patch.src_vert[vi]]);
	}

	bool has_uv = src.uvs.len() == src.face_verts.len() && src.uvs.len() > 0;
	if (has_uv) out.uvs.reserve(patch.fverts.len());

	for (sz pfi = 0; pfi < p_fcount; pfi++)
	{
		uint[] loop = patch.fverts.array_view()[patch.fstart[pfi]:patch.fcount[pfi]];
		Face sf = src.faces[patch.src_face[pfi]];
		out.add_face(loop, sf.material, sf.smooth_mode, sf.smooth_angle_deg, sf.uv_weight, sf.region_id);
		if (has_uv)
		{
			for (sz i = 0; i < sf.count; i++) out.uvs.push(src.uvs[sf.start + i]);
		}
	}
	garment_copy_creases(src, &out, patch, 0);
	return out;
}

fn PolyMesh garment_emit_solid_shell(
	PolyMesh* src,
	GarmentPatch* patch,
	double[] flare_w,
	ExtractParams params,
	Allocator allocator) @local
{
	sz p_vcount = patch.base_pos.len();
	sz p_fcount = patch.src_face.len();
	sz rim_count = patch.boundary_edges.len();

	PolyMesh out;
	out.init_like(src, allocator);
	out.verts.reserve(p_vcount * 2);
	out.faces.reserve(p_fcount * 2 + rim_count);
	out.face_verts.reserve(patch.fverts.len() * 2 + rim_count * 4);

	bool has_vcol = src.vcolors.len() == src.verts.len() && src.vcolors.len() > 0;
	if (has_vcol) out.vcolors.reserve(p_vcount * 2);
	bool has_vmask = src.has_vmasks();
	if (has_vmask) out.vmasks.reserve(p_vcount * 2);
	bool has_skin = src.has_skin();
	if (has_skin)
	{
		out.set_skin_skeleton(src.skin_skeleton);
		out.skin.reserve(p_vcount * 2);
	}

	for (sz vi = 0; vi < p_vcount; vi++)
	{
		double outer_off = params.offset + params.thickness + flare_w[vi] * params.flare;
		Vec3d p_out = patch.base_pos[vi] + patch.norms[vi] * outer_off;
		if (patch.orig_x0[vi] && math::abs(p_out.x) < GARMENT_SYM_EPS) p_out.x = 0.0;
		out.add_vert(p_out);
		if (has_vcol) out.vcolors.push(src.vcolors[(sz)patch.src_vert[vi]]);
		if (has_vmask) out.vmasks.push(src.vmasks[(sz)patch.src_vert[vi]]);
		if (has_skin) out.skin.push(src.skin[(sz)patch.src_vert[vi]]);
	}
	for (sz vi = 0; vi < p_vcount; vi++)
	{
		double inner_off = params.offset + flare_w[vi] * params.flare;
		Vec3d p_in = patch.base_pos[vi] + patch.norms[vi] * inner_off;
		if (patch.orig_x0[vi] && math::abs(p_in.x) < GARMENT_SYM_EPS) p_in.x = 0.0;
		out.add_vert(p_in);
		if (has_vcol) out.vcolors.push(src.vcolors[(sz)patch.src_vert[vi]]);
		if (has_vmask) out.vmasks.push(src.vmasks[(sz)patch.src_vert[vi]]);
		if (has_skin) out.skin.push(src.skin[(sz)patch.src_vert[vi]]);
	}

	List {uint} rev_loop;
	rev_loop.tinit(16);
	uint inner_base = (uint)p_vcount;

	for (sz pfi = 0; pfi < p_fcount; pfi++)
	{
		uint[] loop = patch.fverts.array_view()[patch.fstart[pfi]:patch.fcount[pfi]];
		Face sf = src.faces[patch.src_face[pfi]];

		out.add_face(loop, sf.material, sf.smooth_mode, sf.smooth_angle_deg, sf.uv_weight, sf.region_id);

		rev_loop.clear();
		for (sz k = loop.len; k > 0; k--) rev_loop.push(inner_base + loop[k - 1]);
		out.add_face(rev_loop.array_view(), sf.material, sf.smooth_mode, sf.smooth_angle_deg, sf.uv_weight, sf.region_id);
	}

	// Stitch outer boundary edge `(a -> b)` and inner reversed edge `(b_in -> a_in)` with `{ b_out, a_out, a_in, b_in }`.
	foreach (be : patch.boundary_edges)
	{
		Face sf = src.faces[be.src_face];
		uint a_out = be.from;
		uint b_out = be.to;
		uint a_in = inner_base + be.from;
		uint b_in = inner_base + be.to;
		out.add_face({ b_out, a_out, a_in, b_in }, sf.material, sf.smooth_mode, sf.smooth_angle_deg, sf.uv_weight, sf.region_id);
	}

	garment_copy_creases(src, &out, patch, inner_base);
	return out;
}

<*
 Extract a surface-conforming garment or armor shell from faces of `src` matching `params.faces`.

 Displaces vertices along smooth area-weighted normals of the full source body so boundary rims
 never crack or splay, optionally relaxes jagged selection borders tangentially along the surface,
 optionally flares open hems/cuffs, and builds either a watertight 2-manifold closed shell (`solid=true`)
 or a single open surface (`solid=false`).

 @param [&in] src : "Source character/body mesh"
 @param params : "Extraction selector, offset, wall thickness, border smoothing, flare, and solidity"
 @param [&inout] allocator : "Allocator for the returned garment mesh"

 @return "Owned extracted garment mesh preserving materials, smoothing, pivot, and region tags"
 @return? INVALID_GARMENT_ARGS, GARMENT_EMPTY_SELECTION
*>
fn PolyMesh? op_extract(PolyMesh* src, ExtractParams params, Allocator allocator = mem) => @pool()
{
	if (!garment_valid_extract_params(params)) return INVALID_GARMENT_ARGS~;
	if (src.verts.len() == 0 || src.faces.len() == 0) return GARMENT_EMPTY_SELECTION~;

	List {sz} raw_sel = select_faces(src, params.faces, tmem);
	List {sz} sel_faces;
	sel_faces.tinit(raw_sel.len());
	foreach (fi : raw_sel)
	{
		if (src.faces[fi].count >= 3) sel_faces.push(fi);
	}
	if (sel_faces.len() == 0) return GARMENT_EMPTY_SELECTION~;

	Vec3d[] src_norms = garment_compute_vertex_normals(src);
	GarmentPatch patch = garment_build_patch(src, sel_faces.array_view(), src_norms);
	garment_smooth_patch_border(&patch, params.border_smooth);
	double[] flare_w = garment_compute_flare_weights(&patch, params.flare);

	if (!params.solid) return garment_emit_open_shell(src, &patch, flare_w, params, allocator);
	return garment_emit_solid_shell(src, &patch, flare_w, params, allocator);
}

// --- Shrinkwrap ---

fn bool shrink_ray_hits_aabb(Vec3d orig, Vec3d dir, Aabb3d box, double max_abs_t) @local @inline
{
	double tmin = -max_abs_t;
	double tmax = max_abs_t;
	double pad = 1e-9;

	for (int k = 0; k < 3; k++)
	{
		double bmin = box.min[k] - pad;
		double bmax = box.max[k] + pad;
		if (math::abs(dir[k]) <= 1e-15)
		{
			if (orig[k] < bmin || orig[k] > bmax) return false;
			continue;
		}
		double inv = 1.0 / dir[k];
		double t0 = (bmin - orig[k]) * inv;
		double t1 = (bmax - orig[k]) * inv;
		if (t0 > t1) @swap(t0, t1);
		if (t0 > tmin) tmin = t0;
		if (t1 < tmax) tmax = t1;
		if (tmin > tmax) return false;
	}
	return true;
}

fn sz shrink_bvh_build_node(
	List {ShrinkBvhNode}* nodes,
	ShrinkTri[] tris,
	sz[] order,
	sz start,
	sz count,
	int depth) @local
{
	Aabb3d box;
	Aabb3d cbox;
	for (sz i = 0; i < count; i++)
	{
		ShrinkTri* t = &tris[order[start + i]];
		box.merge(t.box);
		cbox.expand(t.centroid);
	}

	sz idx = nodes.len();
	nodes.push({
		.box = box,
		.left = -1,
		.right = -1,
		.start = start,
		.count = count,
	});
	if (count <= GARMENT_BVH_LEAF_MAX || depth >= GARMENT_BVH_MAX_DEPTH) return idx;

	Vec3d ext = cbox.size();
	int axis = 0;
	if (ext.y > ext.x && ext.y >= ext.z)
	{
		axis = 1;
	}
	else if (ext.z > ext.x && ext.z > ext.y)
	{
		axis = 2;
	}

	double split = 0.5 * (cbox.min[axis] + cbox.max[axis]);
	sz mid = start;
	sz end = start + count;
	for (sz i = start; i < end; i++)
	{
		if (tris[order[i]].centroid[axis] < split)
		{
			@swap(order[mid], order[i]);
			mid++;
		}
	}

	// Fall back to balanced partitioning when midpoint split is heavily skewed so depth stays bounded.
	sz left_count = mid - start;
	sz min_side = count / 8;
	if (left_count == 0 || left_count == count
		|| (min_side > 0 && (left_count < min_side || left_count > count - min_side)))
	{
		left_count = count / 2;
	}

	sz left = shrink_bvh_build_node(nodes, tris, order, start, left_count, depth + 1);
	sz right = shrink_bvh_build_node(nodes, tris, order, start + left_count, count - left_count, depth + 1);

	ShrinkBvhNode* node = nodes.get_ref(idx);
	node.left = left;
	node.right = right;
	node.count = 0;
	return idx;
}

fn ShrinkTargetBvh? shrink_build_target_bvh(PolyMesh* target) @local
{
	Vec3d[] target_norms = garment_compute_vertex_normals(target);

	sz max_face_tris = 0;
	foreach (f : target.faces)
	{
		if (f.count >= 3 && f.count - 2 > max_face_tris) max_face_tris = f.count - 2;
	}
	if (max_face_tris == 0) return INVALID_GARMENT_ARGS~;

	sz[3][] face_tris = alloc::new_array(tmem, sz[3], max_face_tris);
	Vec3d[] t_verts = target.verts.array_view();

	List {ShrinkTri} tris;
	tris.tinit(target.tri_count() + 8);

	for (sz fi = 0; fi < target.faces.len(); fi++)
	{
		uint[] loop = target.face_indices(fi);
		if (loop.len < 3) continue;
		sz n_tris = triangulate_face_corners(t_verts, loop, { 0, 0, 0 }, face_tris);
		for (sz ti = 0; ti < n_tris; ti++)
		{
			sz[3] idx = face_tris[ti];
			uint i0 = loop[idx[0]];
			uint i1 = loop[idx[1]];
			uint i2 = loop[idx[2]];
			if (i0 == i1 || i1 == i2 || i2 == i0) continue;

			Vec3d p0 = t_verts[i0];
			Vec3d p1 = t_verts[i1];
			Vec3d p2 = t_verts[i2];
			Vec3d face_n = kmath::vec3d_safe_norm((p1 - p0).cross(p2 - p0));
			if (face_n.dot(face_n) <= 0.5) continue;

			Aabb3d box;
			box.expand(p0);
			box.expand(p1);
			box.expand(p2);

			tris.push({
				.p0 = p0,
				.p1 = p1,
				.p2 = p2,
				.n0 = target_norms[i0],
				.n1 = target_norms[i1],
				.n2 = target_norms[i2],
				.face_n = face_n,
				.centroid = (p0 + p1 + p2) * (1.0 / 3.0),
				.box = box,
			});
		}
	}

	if (tris.len() == 0) return INVALID_GARMENT_ARGS~;

	sz[] order = alloc::new_array(tmem, sz, tris.len());
	for (sz i = 0; i < tris.len(); i++) order[i] = i;

	List {ShrinkBvhNode} bvh;
	bvh.tinit(tris.len() * 2 + 2);
	(void)shrink_bvh_build_node(&bvh, tris.array_view(), order, 0, tris.len(), 0);

	return {
		.tris = tris.array_view(),
		.nodes = bvh.array_view(),
		.order = order,
	};
}

fn Vec3d shrink_interp_normal(ShrinkTri* tri, double u, double v, double w) @local @inline
{
	Vec3d sn = tri.n0 * u + tri.n1 * v + tri.n2 * w;
	Vec3d unit = kmath::vec3d_safe_norm(sn);
	return unit.dot(unit) > 0.5 ? unit : tri.face_n;
}

fn ShrinkHit? shrink_nearest_surface_guarded(
	Vec3d p,
	Vec3d src_norm,
	double max_dist,
	double min_cos,
	ShrinkTargetBvh* target_bvh) @local
{
	ShrinkTri[] tris = target_bvh.tris;
	ShrinkBvhNode[] bvh = target_bvh.nodes;
	sz[] order = target_bvh.order;

	double best_d2 = max_dist > 0.0 ? (max_dist * max_dist) : double::max;
	ShrinkHit best;
	bool found = false;

	sz[128] stack;
	sz sp = 0;
	stack[sp++] = 0;

	while (sp > 0)
	{
		ShrinkBvhNode node = bvh[stack[--sp]];
		if (node.box.point_dist_sq(p) > best_d2) continue;

		if (node.count > 0)
		{
			for (sz i = 0; i < node.count; i++)
			{
				ShrinkTri* tri = &tris[order[node.start + i]];
				if (tri.box.point_dist_sq(p) > best_d2) continue;

				ClosestTriHit th = kmath::closest_point_tri(p, tri.p0, tri.p1, tri.p2);
				if (th.dist_sq > best_d2) continue;
				Vec3d hn = shrink_interp_normal(tri, th.bary.x, th.bary.y, th.bary.z);
				if (min_cos > -1.5 && hn.dot(src_norm) < min_cos - 1e-9) continue;
				if (found && th.dist_sq >= best_d2) continue;

				best_d2 = th.dist_sq;
				best = { .point = th.point, .normal = hn };
				found = true;
			}
			continue;
		}

		double dl = bvh[node.left].box.point_dist_sq(p);
		double dr = bvh[node.right].box.point_dist_sq(p);
		// Push farther child first so the closer child pops first and tightens `best_d2`.
		if (dl < dr)
		{
			if (dr <= best_d2 && sp < stack.len) stack[sp++] = node.right;
			if (dl <= best_d2 && sp < stack.len) stack[sp++] = node.left;
		}
		else
		{
			if (dl <= best_d2 && sp < stack.len) stack[sp++] = node.left;
			if (dr <= best_d2 && sp < stack.len) stack[sp++] = node.right;
		}
	}

	if (!found) return NOT_FOUND~;
	return best;
}

fn ShrinkHit? shrink_project_ray_guarded(
	Vec3d orig,
	Vec3d dir,
	Vec3d src_norm,
	double max_dist,
	double min_cos,
	ShrinkTargetBvh* target_bvh) @local
{
	if (dir.dot(dir) <= 0.5) return NOT_FOUND~;

	ShrinkTri[] tris = target_bvh.tris;
	ShrinkBvhNode[] bvh = target_bvh.nodes;
	sz[] order = target_bvh.order;

	double best_abs_t = max_dist > 0.0 ? max_dist : double::max;
	ShrinkHit best;
	bool found = false;

	sz[128] stack;
	sz sp = 0;
	stack[sp++] = 0;

	while (sp > 0)
	{
		ShrinkBvhNode node = bvh[stack[--sp]];
		if (!shrink_ray_hits_aabb(orig, dir, node.box, best_abs_t)) continue;

		if (node.count == 0)
		{
			if (sp < stack.len) stack[sp++] = node.right;
			if (sp < stack.len) stack[sp++] = node.left;
			continue;
		}

		for (sz i = 0; i < node.count; i++)
		{
			ShrinkTri* tri = &tris[order[node.start + i]];
			if (!shrink_ray_hits_aabb(orig, dir, tri.box, best_abs_t)) continue;

			Vec3d e1 = tri.p1 - tri.p0;
			Vec3d e2 = tri.p2 - tri.p0;
			Vec3d pvec = dir.cross(e2);
			double det = e1.dot(pvec);
			double det_scale = math::sqrt(e1.dot(e1) * e2.dot(e2));
			if (math::abs(det) <= 1e-12 * det_scale) continue;

			double inv_det = 1.0 / det;
			Vec3d tvec = orig - tri.p0;
			double u = tvec.dot(pvec) * inv_det;
			if (u < -1e-7 || u > 1.0 + 1e-7) continue;

			Vec3d qvec = tvec.cross(e1);
			double v = dir.dot(qvec) * inv_det;
			if (v < -1e-7 || (u + v) > 1.0 + 1e-7) continue;

			double t = e2.dot(qvec) * inv_det;
			double abs_t = math::abs(t);
			if (abs_t > best_abs_t) continue;
			if (found && abs_t >= best_abs_t) continue;

			double uc = math::clamp(u, 0.0, 1.0);
			double vc = math::clamp(v, 0.0, 1.0);
			if (uc + vc > 1.0)
			{
				double s = 1.0 / (uc + vc);
				uc *= s;
				vc *= s;
			}
			double wc = 1.0 - uc - vc;
			Vec3d hn = shrink_interp_normal(tri, wc, uc, vc);
			if (min_cos > -1.5 && hn.dot(src_norm) < min_cos - 1e-9) continue;

			best_abs_t = abs_t;
			best = {
				.point = tri.p0 * wc + tri.p1 * uc + tri.p2 * vc,
				.normal = hn,
			};
			found = true;
		}
	}

	if (!found) return NOT_FOUND~;
	return best;
}

fn sz? garment_find_nearest_mirror_vert(
	Vec3d[] verts,
	Vec3d mp,
	double inv_eps,
	double eps_sq,
	HashMap {ulong, sz}* cell_head,
	sz[] vert_next) @local
{
	long cx = (long)math::floor(mp.x * inv_eps);
	long cy = (long)math::floor(mp.y * inv_eps);
	long cz = (long)math::floor(mp.z * inv_eps);

	sz best_j = -1;
	double best_d2 = eps_sq;
	for (long dx = -1; dx <= 1; dx++)
	{
		for (long dy = -1; dy <= 1; dy++)
		{
			for (long dz = -1; dz <= 1; dz++)
			{
				ulong key = cell_hash_key(cx + dx, cy + dy, cz + dz);
				for (sz cur = cell_head.get(key) ?? -1; cur >= 0; cur = vert_next[cur])
				{
					Vec3d d = verts[cur] - mp;
					double d2 = d.dot(d);
					if (d2 <= best_d2)
					{
						best_d2 = d2;
						best_j = cur;
					}
				}
			}
		}
	}
	if (best_j < 0) return NOT_FOUND~;
	return best_j;
}

// Check in O(N) via spatial hash whether every vertex of `m` has an X-mirror twin within `eps`.
// When `out_twin` is non-empty, populates `out_twin[i]` with the `+X` twin index for `x < -eps`.
// Must be called inside an active `@pool()`.
fn bool garment_find_x_symmetry_twins(PolyMesh* m, double eps, sz[] out_twin) @local
{
	sz nv = m.verts.len();
	if (nv == 0) return false;
	foreach (&tw : out_twin) *tw = -1;

	double inv_eps = 1.0 / eps;
	double eps_sq = eps * eps;
	HashMap {ulong, sz} cell_head;
	cell_head.tinit(nv * 2 + 16);
	sz[] vert_next = alloc::new_array(tmem, sz, nv);
	Vec3d[] verts = m.verts.array_view();

	for (sz i = 0; i < nv; i++)
	{
		Vec3d p = verts[i];
		ulong key = cell_hash_key(
			(long)math::floor(p.x * inv_eps),
			(long)math::floor(p.y * inv_eps),
			(long)math::floor(p.z * inv_eps));
		vert_next[i] = cell_head[key] ?? -1;
		cell_head[key] = i;
	}

	for (sz i = 0; i < nv; i++)
	{
		Vec3d p = verts[i];
		if (math::abs(p.x) <= eps) continue;
		Vec3d mp = { -p.x, p.y, p.z };
		sz? best_j = garment_find_nearest_mirror_vert(verts, mp, inv_eps, eps_sq, &cell_head, vert_next);
		if (catch best_j) return false;
		if (out_twin.len == nv && p.x < -eps) out_twin[i] = best_j;
	}

	return true;
}

fn bool garment_weights_x_symmetric(double[] vert_w, sz[] src_twin) @local
{
	for (sz vi = 0; vi < src_twin.len; vi++)
	{
		sz twin = src_twin[vi];
		if (twin >= 0 && math::abs(vert_w[vi] - vert_w[twin]) > 1e-9) return false;
	}
	return true;
}

fn bool shrinkwrap_params_valid(ShrinkwrapParams p) @local @inline
{
	int mode_ord = (int)p.mode.ordinal;
	if (mode_ord < 0 || mode_ord >= (int)ShrinkwrapMode::len) return false;
	if (!math::is_finite(p.offset)) return false;
	if (!math::is_finite(p.strength) || p.strength < 0.0 || p.strength > 1.0) return false;
	if (!math::is_finite(p.feather) || p.feather < 0.0) return false;
	if (!math::is_finite(p.max_dist)) return false;
	if (!math::is_finite(p.max_angle_deg) || p.max_angle_deg > 180.0) return false;
	if (p.relax_iters < 0 || p.relax_iters > MAX_SHRINKWRAP_RELAX_ITERS) return false;
	return true;
}

fn Vec3d shrink_project_single_vert(
	Vec3d p,
	Vec3d src_norm,
	ShrinkwrapMode mode,
	double offset,
	double max_dist,
	double min_cos,
	ShrinkTargetBvh* target_bvh) @local
{
	if (mode == PROJECT_NORMAL)
	{
		if (try hit = shrink_project_ray_guarded(p, src_norm, src_norm, max_dist, min_cos, target_bvh))
		{
			return hit.point + hit.normal * offset;
		}
	}
	if (try hit = shrink_nearest_surface_guarded(p, src_norm, max_dist, min_cos, target_bvh))
	{
		return hit.point + hit.normal * offset;
	}
	return p;
}

fn void shrink_project_verts(
	PolyMesh* src,
	Vec3d[] query_pos,
	Vec3d[] query_norms,
	double[] vert_w,
	sz[] src_twin,
	bool sym_active,
	ShrinkwrapMode mode,
	double offset,
	double max_dist,
	double min_cos,
	ShrinkTargetBvh* target_bvh,
	Vec3d[] out_pos) @local
{
	sz src_nv = src.verts.len();
	bool has_norms = query_norms.len == src_nv;
	for (sz vi = 0; vi < src_nv; vi++)
	{
		if (vert_w[vi] <= 0.0) continue;
		sz twin = sym_active ? src_twin[vi] : -1;
		bool mirror_x = twin >= 0;
		Vec3d q_p = mirror_x ? query_pos[twin] : query_pos[vi];
		Vec3d q_n = has_norms ? (mirror_x ? query_norms[twin] : query_norms[vi]) : (Vec3d){ 0, 1, 0 };
		Vec3d target_p = shrink_project_single_vert(q_p, q_n, mode, offset, max_dist, min_cos, target_bvh);
		if (mirror_x) target_p.x = -target_p.x;
		if (sym_active && math::abs(src.verts[vi].x) < GARMENT_SYM_EPS) target_p.x = 0.0;
		out_pos[vi] = target_p;
	}
}

fn void shrink_relax_passes(
	PolyMesh* src,
	Vec3d[] cur_pos,
	double[] vert_w,
	sz[] src_twin,
	bool sym_active,
	ShrinkwrapParams params,
	double min_cos,
	ShrinkTargetBvh* target_bvh) @local
{
	sz src_nv = src.verts.len();
	SculptAdjacency adj_data = sculpt_build_adjacency(src);
	Vec3d[] cur_norms = alloc::new_array(tmem, Vec3d, src_nv);
	Vec3d[] relaxed = alloc::new_array(tmem, Vec3d, src_nv);
	double relax_max_dist = params.max_dist > 0.0
		? math::max(params.max_dist, math::abs(params.offset) * 1.25 + 1e-4)
		: 0.0;

	for (int iter = 0; iter < params.relax_iters; iter++)
	{
		shrink_compute_normals_from(src, cur_pos, cur_norms);

		for (sz vi = 0; vi < src_nv; vi++)
		{
			double w = vert_w[vi];
			uint d = adj_data.deg[vi];
			if (w <= 0.0 || adj_data.is_boundary[vi] || d == 0)
			{
				relaxed[vi] = cur_pos[vi];
				continue;
			}
			Vec3d nb_sum = { 0, 0, 0 };
			sz start = adj_data.adj_off[vi];
			sz end = adj_data.adj_off[vi + 1];
			for (sz j = start; j < end; j++) nb_sum += cur_pos[adj_data.adj[j]];
			Vec3d lap = nb_sum / (double)d - cur_pos[vi];
			Vec3d n = cur_norms[vi];
			Vec3d tang = n.dot(n) > 0.5 ? (lap - n * lap.dot(n)) : lap;
			Vec3d rp = cur_pos[vi] + tang * (0.45 * w);
			if (sym_active && math::abs(src.verts[vi].x) < GARMENT_SYM_EPS) rp.x = 0.0;
			relaxed[vi] = rp;
		}

		if (sym_active)
		{
			for (sz vi = 0; vi < src_nv; vi++)
			{
				sz twin = src_twin[vi];
				if (twin >= 0)
				{
					relaxed[vi] = { -relaxed[twin].x, relaxed[twin].y, relaxed[twin].z };
				}
			}
		}

		shrink_compute_normals_from(src, relaxed, cur_norms);
		shrink_project_verts(
			src, relaxed, cur_norms, vert_w, src_twin, sym_active,
			NEAREST_SURFACE, params.offset, relax_max_dist, min_cos, target_bvh, cur_pos);
	}
}

fn bool garment_target_is_x_symmetric(PolyMesh* target, ShrinkTargetBvh* target_bvh) @local
{
	if (garment_find_x_symmetry_twins(target, GARMENT_SYM_EPS, {})) return true;

	Aabb3d box = target.aabb();
	if (!box.valid) return false;
	double diag = box.diagonal();
	if (diag <= 1e-12) return false;
	if (math::abs(box.min.x + box.max.x) > math::max(0.005, diag * 0.01)) return false;

	// Check surface-level X symmetry for voxel-remeshed / Marching-Tetrahedra targets
	// whose cube diagonals differ across X=0 while the underlying surface is symmetric.
	sz nv = target.verts.len();
	sz stride = nv > 128 ? nv / 128 : 1;
	double sym_tol = math::min(0.008, diag * 0.008);
	for (sz i = 0; i < nv; i += stride)
	{
		Vec3d v = target.verts[i];
		if (math::abs(v.x) <= sym_tol) continue;
		Vec3d mv = { -v.x, v.y, v.z };
		if (!@ok(shrink_nearest_surface_guarded(mv, { 0, 1, 0 }, sym_tol, -2.0, target_bvh)))
		{
			return false;
		}
	}
	return true;
}

<*
 Conform `src` (or vertices belonging to `faces`) onto the surface of `target` with
 boundary feathering, distance/angle guards, and optional tangential relaxation.

 Builds an AABB-BVH over triangulated `target` faces with barycentric smooth vertex normals.
 When `max_dist > 0` or `max_angle_deg > 0`, candidate hits violating the distance or
 normal-angle bounds are filtered inside the BVH search so limbs do not snap across narrow
 anatomical gaps (armpits, groin, fingers). When `relax_iters > 0`, alternates tangential
 Laplacian relaxation and target re-projection so low-poly quad cages slide smoothly over
 sculpted muscle volumes without bunching.

 @param [&in] src : "Source mesh to shrinkwrap"
 @param [&in] target : "Target surface mesh"
 @param params : "Shrinkwrap mode, offset, strength, face mask, feathering, guards, and relaxation"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned shrinkwrapped mesh preserving topology, materials, smoothing, UVs, pivot, and region tags"
 @return? INVALID_GARMENT_ARGS
*>
fn PolyMesh? op_shrinkwrap_ex(
	PolyMesh* src,
	PolyMesh* target,
	ShrinkwrapParams params = DEFAULT_SHRINKWRAP_PARAMS,
	Allocator allocator = mem) => @pool()
{
	if (!shrinkwrap_params_valid(params)) return INVALID_GARMENT_ARGS~;
	if (src.verts.len() == 0 || src.faces.len() == 0
		|| target.verts.len() == 0 || target.faces.len() == 0)
	{
		return INVALID_GARMENT_ARGS~;
	}

	sz src_nv = src.verts.len();
	double[] vert_w = alloc::new_array(tmem, double, src_nv);
	if (!sculpt_compute_feathered_weights(src, params.faces, params.feather, false, true, null, vert_w)
		|| params.strength == 0.0)
	{
		return src.clone(allocator);
	}

	ShrinkTargetBvh target_bvh = shrink_build_target_bvh(target)!;

	bool need_src_norms = params.mode == PROJECT_NORMAL || params.max_angle_deg > 0.0 || params.relax_iters > 0;
	Vec3d[] src_norms = need_src_norms ? garment_compute_vertex_normals(src) : {};
	double min_cos = params.max_angle_deg > 0.0
		? math::cos(kmath::deg_to_rad(params.max_angle_deg))
		: -2.0;

	// When both meshes and the selection weights are X-symmetric, evaluate each `-X` vertex via
	// its canonical `+X` twin and reflect back so exact geometric ties break identically.
	sz[] src_twin = alloc::new_array(tmem, sz, src_nv);
	bool sym_active = garment_find_x_symmetry_twins(src, GARMENT_SYM_EPS, src_twin)
		&& garment_weights_x_symmetric(vert_w, src_twin)
		&& garment_target_is_x_symmetric(target, &target_bvh);

	Vec3d[] cur_pos = alloc::new_array(tmem, Vec3d, src_nv);
	cur_pos[..] = src.verts.array_view()[..];
	shrink_project_verts(
		src, src.verts.array_view(), src_norms, vert_w, src_twin, sym_active,
		params.mode, params.offset, params.max_dist, min_cos, &target_bvh, cur_pos);

	if (params.relax_iters > 0)
	{
		shrink_relax_passes(src, cur_pos, vert_w, src_twin, sym_active, params, min_cos, &target_bvh);
	}

	PolyMesh out = src.clone(allocator);
	for (sz vi = 0; vi < src_nv; vi++)
	{
		double eff_w = params.strength * vert_w[vi];
		if (eff_w <= 0.0) continue;
		Vec3d p = src.verts[vi];
		Vec3d moved = p + (cur_pos[vi] - p) * eff_w;
		if (sym_active && math::abs(p.x) < GARMENT_SYM_EPS) moved.x = 0.0;
		out.verts[vi] = moved;
	}

	return out;
}

<*
 Conform `src` (or vertices belonging to `faces`) onto the surface of `target` with clearance `offset`.

 Builds an AABB-BVH over triangulated `target` faces with barycentric smooth vertex normals so
 wrapped garments avoid faceted creases. `NEAREST_SURFACE` snaps to the closest point on `target`;
 `PROJECT_NORMAL` casts a bidirectional ray along each `src` vertex normal and falls back to
 `NEAREST_SURFACE` if the ray misses.

 @param [&in] src : "Source mesh to shrinkwrap"
 @param [&in] target : "Target surface mesh"
 @param offset : "Clearance offset along target's smooth surface normal in meters"
 @param mode : "Projection mode (`NEAREST_SURFACE` or `PROJECT_NORMAL`)"
 @param faces : "Face selector choosing which vertices of `src` move"
 @param blend : "Interpolation factor in `[0.0, 1.0]` between original and wrapped positions"
 @param [&inout] allocator : "Allocator for the returned mesh"

 @return "Owned shrinkwrapped mesh preserving topology, materials, smoothing, UVs, pivot, and region tags"
 @return? INVALID_GARMENT_ARGS
*>
fn PolyMesh? op_shrinkwrap(
	PolyMesh* src,
	PolyMesh* target,
	double offset = 0.004,
	ShrinkwrapMode mode = NEAREST_SURFACE,
	FaceSelector faces = { .kind = ALL },
	double blend = 1.0,
	Allocator allocator = mem)
{
	return op_shrinkwrap_ex(src, target, {
		.offset = offset,
		.mode = mode,
		.strength = blend,
		.faces = faces,
		.feather = 0.0,
		.max_dist = 0.0,
		.max_angle_deg = 0.0,
		.relax_iters = 0,
	}, allocator);
}
