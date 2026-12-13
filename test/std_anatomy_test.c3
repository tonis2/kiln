<* Helpers for `std/anatomy.kiln` and low-poly character/creature showcase verification tests. *>
module kiln_std_anatomy_test_helpers;

import std::core::test;
import std::io::file;
import std::math;
import image;
import image::png;
import gltf;
import kiln::glb;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;

<* Packed 2D float UV read back from exported glTF buffers. *>
struct AnatomyUv2
{
	float u; // horizontal UV coordinate
	float v; // vertical UV coordinate
}

<* Spread metrics collected across a synthesized PBR texture set. *>
struct AtlasTextureMetrics
{
	int albedo_range;    // max - min luma across all texels (0..255)
	int ao_range;        // max - min ambient occlusion across all texels (0..255)
	int rough_range;     // max - min roughness across all texels (0..255)
	sz inverted_normals; // count of texels with normal Z < 128
}

<*
 Assert that `m` satisfies all closed watertight 2-manifold invariants with positive volume.

 @param [&in] m : "Mesh to audit"
 @param [in] label : "Diagnostic label for failure messages"

 @return "Computed mesh invariants"
*>
fn MeshInvariants assert_watertight_manifold(PolyMesh* m, String label)
{
	MeshInvariants inv = mesh::check_invariants(m);
	assert(inv.ok, "%s failed mesh invariants", label);
	test::eq(inv.watertight, true);
	test::eq(inv.consistent_winding, true);
	test::eq(inv.boundary_edges, (sz)0);
	test::eq(inv.non_manifold_edges, (sz)0);
	test::eq(inv.nan_verts, (sz)0);
	test::eq(inv.degenerate_faces, (sz)0);
	test::gt(inv.volume, 0.0);
	test::gt(inv.tris, (sz)0);
	return inv;
}

<*
 Assert vertex-for-vertex bilateral X-symmetry across `X = 0` within `tol` meters.

 @param [&in] m : "Mesh to verify"
 @param [in] label : "Diagnostic label for failure messages"
 @param tol : "Maximum allowed Euclidean mismatch between a vertex and its X-mirrored partner"
*>
fn void assert_x_symmetric(PolyMesh* m, String label, double tol = 1e-5)
{
	double tol_sq = tol * tol;
	sz n = m.verts.len();
	for (sz i = 0; i < n; i++)
	{
		Vec3d v = m.verts[i];
		Vec3d target = { -v.x, v.y, v.z };
		bool matched = false;
		for (sz j = 0; j < n; j++)
		{
			if ((m.verts[j] - target).length_sq() <= tol_sq)
			{
				matched = true;
				break;
			}
		}
		assert(matched, "%s vertex %d (%.5f, %.5f, %.5f) has no X-mirrored partner", label, i, v.x, v.y, v.z);
	}
}

<*
 Measure the ratio of area-weighted linear UV texel density on high-priority faces
 (`uv_weight >= min_head_weight`) versus standard-weight body faces (`uv_weight <= 1.05`).

 @param [&in] m : "Unwrapped mesh with per-corner UVs and per-face `uv_weight`"
 @param min_head_weight : "Minimum `uv_weight` classifying head/face priority polygons"

 @return "Linear UV density ratio (`sqrt(head_uv/head_3d) / sqrt(body_uv/body_3d)`)"
*>
fn double measure_head_vs_body_uv_density_ratio(PolyMesh* m, float min_head_weight = 2.0f)
{
	double head_uv = 0.0;
	double head_3d = 0.0;
	double body_uv = 0.0;
	double body_3d = 0.0;

	for (sz fi = 0; fi < m.faces.len(); fi++)
	{
		Face f = m.faces[fi];
		if (f.count < 3) continue;
		float w = m.face_uv_weight(fi);
		double a3 = 0.0;
		double au = 0.0;
		uint i0 = m.face_verts[f.start];
		Vec3d p0 = m.verts[i0];
		Vec2f u0 = m.uvs[f.start];
		for (sz k = 1; k + 1 < f.count; k++)
		{
			Vec3d p1 = m.verts[m.face_verts[f.start + k]];
			Vec3d p2 = m.verts[m.face_verts[f.start + k + 1]];
			a3 += 0.5 * (p1 - p0).cross(p2 - p0).length();

			Vec2f u1 = m.uvs[f.start + k];
			Vec2f u2 = m.uvs[f.start + k + 1];
			double cross_uv = (double)(u1.x - u0.x) * (double)(u2.y - u0.y)
				- (double)(u2.x - u0.x) * (double)(u1.y - u0.y);
			au += 0.5 * math::abs(cross_uv);
		}
		if (w >= min_head_weight)
		{
			head_3d += a3;
			head_uv += au;
		}
		else if (w <= 1.05f)
		{
			body_3d += a3;
			body_uv += au;
		}
	}

	if (head_3d <= 1e-12 || body_3d <= 1e-12 || body_uv <= 1e-12) return 0.0;
	return math::sqrt(head_uv / head_3d) / math::sqrt(body_uv / body_3d);
}

<*
 Locate a named part in `scene` and fail the test if missing.

 @param [&in] scene : "Scene to search"
 @param [in] name : "Part name to find"

 @return "Borrowed pointer to the matching `ScenePart`"
*>
fn ScenePart* require_part(mesh::Scene* scene, String name)
{
	foreach (&part : scene.parts)
	{
		if (part.name == name) return part;
	}
	unreachable("Expected part '%s' in scene", name);
}

<*
 Find a glTF node by exact name inside `doc`.

 @param [&in] doc : "Loaded glTF document"
 @param [in] name : "Node name to locate"

 @return "Borrowed pointer to matching node, or `null` if absent"
*>
fn gltf::Node* find_gltf_node(gltf::Gltf* doc, String name)
{
	foreach (&n : doc.nodes)
	{
		if (n.name == name) return n;
	}
	return null;
}

<*
 Count total triangles referenced by glTF mesh `mesh_idx`.

 @param [&in] doc : "Loaded glTF document"
 @param mesh_idx : "Mesh index from a glTF node"

 @return "Triangle count across all primitives of the mesh"
*>
fn sz gltf_mesh_tris(gltf::Gltf* doc, int mesh_idx)
{
	if (mesh_idx < 0 || (sz)mesh_idx >= doc.meshes.len()) return 0;
	sz total = 0;
	gltf::Mesh* m = doc.meshes.get_ref((sz)mesh_idx);
	foreach (&p : m.primitives)
	{
		if (try idx_acc = p.attributes["indices"])
		{
			total += (sz)doc.accessors[idx_acc].count / 3;
		}
		else if (try pos_acc = p.attributes["POSITION"])
		{
			total += (sz)doc.accessors[pos_acc].count / 3;
		}
	}
	return total;
}

<*
 Measure albedo, roughness, and normal variation across a baked PBR texture atlas.

 @param [&in] btex : "Synthesized PBR texture atlas"

 @return "Channel spread and normal validity counts"
*>
fn AtlasTextureMetrics measure_atlas_textures(BakedPbrTextures* btex)
{
	AtlasTextureMetrics out;
	int a_min = 255;
	int a_max = 0;
	int ao_min = 255;
	int ao_max = 0;
	int r_min = 255;
	int r_max = 0;
	sz count = (sz)btex.width * (sz)btex.height;
	for (sz i = 0; i < count; i++)
	{
		int luma = ((int)btex.albedo_rgba[i * 4 + 0] * 54
			+ (int)btex.albedo_rgba[i * 4 + 1] * 183
			+ (int)btex.albedo_rgba[i * 4 + 2] * 19) >> 8;
		if (luma < a_min) a_min = luma;
		if (luma > a_max) a_max = luma;

		int ao_v = (int)btex.orm_rgb[i * 3 + 0];
		if (ao_v < ao_min) ao_min = ao_v;
		if (ao_v > ao_max) ao_max = ao_v;

		int rough = (int)btex.orm_rgb[i * 3 + 1];
		if (rough < r_min) r_min = rough;
		if (rough > r_max) r_max = rough;

		int nz = (int)btex.normal_rgb[i * 3 + 2];
		if (nz < 128) out.inverted_normals++;
	}
	if (count > 0)
	{
		out.albedo_range = a_max - a_min;
		out.ao_range = ao_max - ao_min;
		out.rough_range = r_max - r_min;
	}
	return out;
}

<* Write an 8-bit grayscale relief PNG (bright raised dome at center over mid-gray background). *>
fn void write_relief_png(String path, uint w = 32, uint h = 32)
{
	char[] px = alloc::new_array(mem, char, (sz)w * (sz)h * 4);
	defer alloc::free(mem, px);

	for (uint y = 0; y < h; y++)
	{
		double v = 1.0 - ((double)y + 0.5) / (double)h;
		for (uint x = 0; x < w; x++)
		{
			double u = ((double)x + 0.5) / (double)w;
			double dx = (u - 0.5) / 0.30;
			double dy = (v - 0.5) / 0.30;
			double r2 = dx * dx + dy * dy;
			double hval = 0.5;
			if (r2 < 1.0)
			{
				double t = 1.0 - r2;
				hval += 0.45 * t * t;
			}
			char c = (char)math::clamp((int)math::round(hval * 255.0), 0, 255);
			sz o = ((sz)y * (sz)w + (sz)x) * 4;
			px[o + 0] = c;
			px[o + 1] = c;
			px[o + 2] = c;
			px[o + 3] = 255;
		}
	}

	image::Image img = {
		.width = w,
		.height = h,
		.bit_depth = 8,
		.format = RGBA,
		.pixels = px,
	};
	image::png::save_file(&img, path)!!;
}

<*
 Evaluate a showcase character/creature `.kiln` script, verify topology, per-part shading,
 head UV texel boost, assembly lint, single-atlas PBR bake with 3 LODs (`lod_ratio = 0.45`),
 and `.glb` round-trip via `gltf::open`.

 @param [in] script_path : "Path to the `.kiln` example relative to repo root"
 @param [in] part_name : "Expected single grounded part name in the example"
 @param [in] tmp_glb : "Temporary `.glb` export path (deleted before return)"
 @param min_lod0_tris : "Minimum expected LOD0 triangle count"
 @param max_lod0_tris : "Maximum expected LOD0 triangle count"
*>
fn void verify_character_example_pipeline(
	String script_path,
	String part_name,
	String tmp_glb,
	sz min_lod0_tris,
	sz max_lod0_tris)
{
	defer (void)file::delete(tmp_glb);

	char[] raw = file::load(mem, script_path)!!;
	defer alloc::free(mem, raw);

	Evaluator ev;
	ev.init(mem);
	defer ev.free();
	ev.set_base_dir("examples");

	EvalResult res = ev.eval((String)raw);
	defer res.free();
	assert(res.ok, "%s eval failed: %s", script_path, res.error);
	test::eq(res.warnings.len(), (sz)0);

	// 1. Watertight 2-manifold invariants, grounded bounds, and mixed flat+smooth shading.
	sz visible_parts = 0;
	foreach (&part : ev.scene.parts)
	{
		if (part.hidden) continue;
		visible_parts++;
		MeshInvariants inv = assert_watertight_manifold(&part.mesh, part.name);
		test::le(math::abs(inv.bounds.min.y), 0.002);
		test::ge(inv.tris, min_lod0_tris);
		test::le(inv.tris, max_lod0_tris);
	}
	test::eq(visible_parts, (sz)1);
	ScenePart* main_part = require_part(&ev.scene, part_name);

	sz flat_faces = 0;
	sz smooth_faces = 0;
	foreach (f : main_part.mesh.faces)
	{
		if (f.smooth_mode == FLAT) flat_faces++;
		if (f.smooth_mode == SMOOTH) smooth_faces++;
	}
	test::gt(flat_faces, (sz)0);
	test::gt(smooth_faces, (sz)0);

	// 2. Assembly lint must emit zero errors and zero floating parts.
	SceneLintReport rep = mesh::lint_scene(&ev.scene);
	defer rep.free();
	test::eq(rep.total_parts, (sz)1);
	foreach (&iss : rep.issues)
	{
		assert(iss.severity != "error", "%s lint error '%s': %s", script_path, iss.code, iss.message);
		assert(iss.code != "floating", "%s floating part '%s': %s", script_path, iss.part, iss.message);
	}

	// 3. Single-atlas PBR bake + 3 LODs with `lod_ratio = 0.45`.
	tex::BakedScene baked = tex::bake_scene(
		&ev.scene,
		&ev.tex_programs,
		{
			.bake = { .res = 128, .ao_samples = 8 },
			.single_atlas = true,
			.lods = 3,
			.lod_ratio = 0.45,
		},
		null,
		mem
	)!!;
	defer baked.free();

	test::eq(baked.single_atlas, true);
	test::eq(baked.parts.len(), (sz)1);
	tex::BakedPart* bp = baked.parts.get_ref(0);
	test::eq(bp.mat_ids.len(), (sz)1);
	test::eq(bp.textures.len(), (sz)1);
	test::eq(bp.lods.len(), (sz)2);

	// Head UV texel boost must remain >= 2.2x relative linear density versus standard body faces.
	PolyMesh unwrapped = main_part.mesh.clone(mem);
	defer unwrapped.free();
	mesh::op_uv_unwrap(&unwrapped)!!;
	double uv_boost = measure_head_vs_body_uv_density_ratio(&unwrapped, 2.0f);
	test::ge(uv_boost, 2.2);

	AtlasTextureMetrics metrics = measure_atlas_textures(bp.textures.get_ref(0));
	test::gt(metrics.albedo_range, 30);
	test::gt(metrics.ao_range, 10);
	test::gt(metrics.rough_range, 10);
	test::eq(metrics.inverted_normals, (sz)0);

	// 4. Export `.glb` and validate full glTF round-trip, LOD budgets, UVs, and tangents.
	GlbExportStats st = glb::export_glb(
		&ev.scene,
		tmp_glb,
		{ .baked = &baked, .lods = 3, .lod_ratio = 0.45 }
	)!!;
	test::eq(st.nodes, (sz)3);
	test::eq(st.meshes, (sz)3);
	test::eq(st.materials, (sz)1);
	test::gt(st.bytes, (sz)2048);

	GltfStream gs = gltf::open(tmp_glb)!!;
	defer gs.close();
	gs.load_all_buffers()!!;
	test::eq(gs.gltf.materials.len(), (sz)1);
	test::eq(gs.gltf.meshes.len(), (sz)3);
	test::gt(gs.gltf.images.len(), (sz)0);

	@pool()
	{
		String lod0_name = string::tformat("%s_LOD0", part_name);
		String lod1_name = string::tformat("%s_LOD1", part_name);
		String lod2_name = string::tformat("%s_LOD2", part_name);

		gltf::Node* n0 = find_gltf_node(&gs.gltf, lod0_name);
		gltf::Node* n1 = find_gltf_node(&gs.gltf, lod1_name);
		gltf::Node* n2 = find_gltf_node(&gs.gltf, lod2_name);
		assert(n0 != null && n1 != null && n2 != null, "Expected %s_LOD0..2", part_name);

		sz t0 = gltf_mesh_tris(&gs.gltf, n0.mesh);
		sz t1 = gltf_mesh_tris(&gs.gltf, n1.mesh);
		sz t2 = gltf_mesh_tris(&gs.gltf, n2.mesh);
		test::ge(t0, min_lod0_tris);
		test::le(t0, max_lod0_tris);
		test::le(t1, (sz)(t0 * 50 / 100));
		test::le(t2, (sz)(t0 * 28 / 100));
		test::gt(t2, (sz)0);
	};

	foreach (&m : gs.gltf.meshes)
	{
		test::eq(m.primitives.len(), (sz)1);
		gltf::Primitive* prim = m.primitives.get_ref(0);
		gltf::Accessor uv_acc = gs.gltf.accessors[prim.attributes["TEXCOORD_0"]!!];
		gltf::Accessor tan_acc = gs.gltf.accessors[prim.attributes["TANGENT"]!!];
		test::eq(uv_acc.type, gltf::AccessorType.VEC2);
		test::eq(tan_acc.type, gltf::AccessorType.VEC4);
		test::eq(tan_acc.count, uv_acc.count);

		for (sz vi = 0; vi < (sz)uv_acc.count; vi++)
		{
			AnatomyUv2 uv = gs.@cast_buffer(uv_acc, vi, AnatomyUv2);
			test::eq(math::is_finite(uv.u), true);
			test::eq(math::is_finite(uv.v), true);
			test::ge(uv.u, -1e-4f);
			test::le(uv.u, 1.0001f);
			test::ge(uv.v, -1e-4f);
			test::le(uv.v, 1.0001f);
		}
	}
}

<* Verification test suite for unified polygonal `std/anatomy.kiln` and character showcase assets. *>
module kiln::std_anatomy_test @test;

import std::core::mem::allocators;
import std::core::test;
import std::io::file;
import std::math;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;
import kiln_std_anatomy_test_helpers;

fn void test_stylized_head_and_headgear_symmetry_and_invariants()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"import \"std/anatomy.kiln\"\n"
		"h_human   = stylized_head(scale=1.0, jaw_w=1.0, brow=0.4, nose_len=1.0, ear_style=\"human\")\n"
		"h_pointed = stylized_head(scale=1.0, jaw_w=0.9, brow=0.3, nose_len=1.0, ear_style=\"pointed\")\n"
		"h_goblin  = stylized_head(scale=1.0, jaw_w=1.1, brow=1.2, nose_len=1.45, ear_style=\"goblin\")\n"
		"m_short   = hair_short(scale=1.0)\n"
		"m_bob     = hair_bob(scale=1.0)\n"
		"m_hood    = hair_hood(scale=1.0)\n"
		"m_helm    = iron_helmet(scale=1.0, nasal=true)\n"
		"m_helm_nn = iron_helmet(scale=1.0, nasal=false)\n";

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "head & headgear eval failed: %s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	String[8] names = {
		"h_human", "h_pointed", "h_goblin",
		"m_short", "m_bob", "m_hood", "m_helm", "m_helm_nn",
	};
	foreach (name : names)
	{
		PolyMesh* m = &kiln_std_anatomy_test_helpers::require_part(&ev.scene, name).mesh;
		(void)kiln_std_anatomy_test_helpers::assert_watertight_manifold(m, name);
		kiln_std_anatomy_test_helpers::assert_x_symmetric(m, name);
	}

	PolyMesh* ph = &kiln_std_anatomy_test_helpers::require_part(&ev.scene, "h_human").mesh;
	foreach (i, f : ph.faces)
	{
		test::le(math::abs(ph.face_uv_weight(i) - 3.5f), 1e-4f);
		test::eq(f.smooth_mode, FaceSmoothMode.SMOOTH);
	}
	PolyMesh* pshort = &kiln_std_anatomy_test_helpers::require_part(&ev.scene, "m_short").mesh;
	foreach (f : pshort.faces)
	{
		test::eq(f.smooth_mode, FaceSmoothMode.FLAT);
	}

	MeshInvariants ih = mesh::check_invariants(ph);
	MeshInvariants ip = mesh::check_invariants(&kiln_std_anatomy_test_helpers::require_part(&ev.scene, "h_pointed").mesh);
	MeshInvariants ig = mesh::check_invariants(&kiln_std_anatomy_test_helpers::require_part(&ev.scene, "h_goblin").mesh);
	test::gt((ip.bounds.max.x - ip.bounds.min.x), (ih.bounds.max.x - ih.bounds.min.x) + 0.08);
	test::gt((ig.bounds.max.x - ig.bounds.min.x), (ip.bounds.max.x - ip.bounds.min.x) + 0.12);
	test::gt(ig.bounds.max.z, ih.bounds.max.z);
}

fn void test_humanoid_body_poses_modular_parts_and_symmetry()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"import \"std/anatomy.kiln\"\n"
		"man_t     = humanoid_body(height=1.80, pose=\"tpose\")\n"
		"man_a     = humanoid_body(height=1.80, pose=\"apose\")\n"
		"goblin    = humanoid_body(height=1.10, head_scale=1.28, shoulder_w=0.40, waist_w=0.26, pose=\"apose\", ear_style=\"goblin\", bare_feet=true)\n"
		"torso     = humanoid_torso(height=1.80)\n"
		"arms      = humanoid_arms(height=1.80, pose=\"apose\")\n"
		"legs      = humanoid_legs(height=1.80)\n"
		"boot      = lp_boot(h=0.36, foot_len=0.25, cuff=true)\n"
		"belt_sym  = lp_belt(buckle=true, pouch=false)\n"
		"belt_p    = lp_belt(buckle=true, pouch=true)\n";

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "humanoid_body eval failed: %s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	String[8] sym_names = { "man_t", "man_a", "goblin", "torso", "arms", "legs", "boot", "belt_sym" };
	foreach (name : sym_names)
	{
		PolyMesh* m = &kiln_std_anatomy_test_helpers::require_part(&ev.scene, name).mesh;
		(void)kiln_std_anatomy_test_helpers::assert_watertight_manifold(m, name);
		kiln_std_anatomy_test_helpers::assert_x_symmetric(m, name);
	}
	(void)kiln_std_anatomy_test_helpers::assert_watertight_manifold(
		&kiln_std_anatomy_test_helpers::require_part(&ev.scene, "belt_p").mesh, "belt_p");

	// Grounded full bodies and boots sit strictly at y = 0.
	String[5] grounded_names = { "man_t", "man_a", "goblin", "legs", "boot" };
	foreach (name : grounded_names)
	{
		MeshInvariants inv = mesh::check_invariants(&kiln_std_anatomy_test_helpers::require_part(&ev.scene, name).mesh);
		test::le(math::abs(inv.bounds.min.y), 1e-4);
	}

	MeshInvariants inv_t = mesh::check_invariants(&kiln_std_anatomy_test_helpers::require_part(&ev.scene, "man_t").mesh);
	MeshInvariants inv_a = mesh::check_invariants(&kiln_std_anatomy_test_helpers::require_part(&ev.scene, "man_a").mesh);
	MeshInvariants inv_g = mesh::check_invariants(&kiln_std_anatomy_test_helpers::require_part(&ev.scene, "goblin").mesh);
	test::gt(inv_t.bounds.max.y, 1.72);
	test::lt(inv_t.bounds.max.y, 1.84);
	test::gt(inv_g.bounds.max.y, 1.05);
	test::lt(inv_g.bounds.max.y, 1.18);
	test::gt((inv_t.bounds.max.x - inv_t.bounds.min.x), (inv_a.bounds.max.x - inv_a.bounds.min.x) + 0.15);
}

fn void test_quadruped_body_variants_and_symmetry()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"import \"std/anatomy.kiln\"\n"
		"wolf = quadruped_body(shoulder_h=0.80, length=1.30, chest_d=1.08, muzzle_len=1.04, ear_h=0.145, tail_len=0.52)\n"
		"boar = quadruped_body(shoulder_h=0.68, length=1.15, chest_d=1.35, muzzle_len=0.75, ear_h=0.10, tail_len=0.14)\n";

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "quadruped_body eval failed: %s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	PolyMesh* mw = &kiln_std_anatomy_test_helpers::require_part(&ev.scene, "wolf").mesh;
	PolyMesh* mb = &kiln_std_anatomy_test_helpers::require_part(&ev.scene, "boar").mesh;
	MeshInvariants iw = kiln_std_anatomy_test_helpers::assert_watertight_manifold(mw, "wolf");
	MeshInvariants ib = kiln_std_anatomy_test_helpers::assert_watertight_manifold(mb, "boar");
	kiln_std_anatomy_test_helpers::assert_x_symmetric(mw, "wolf");
	kiln_std_anatomy_test_helpers::assert_x_symmetric(mb, "boar");

	test::le(math::abs(iw.bounds.min.y), 1e-4);
	test::le(math::abs(ib.bounds.min.y), 1e-4);
	test::gt((iw.bounds.max.z - iw.bounds.min.z), (iw.bounds.max.x - iw.bounds.min.x) * 3.5);
	test::gt((iw.bounds.max.z - iw.bounds.min.z), (ib.bounds.max.z - ib.bounds.min.z));
}

fn void test_decimate_symmetric_on_character_meshes()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"import \"std/anatomy.kiln\"\n"
		"hero_lod = humanoid_body(height=1.80, pose=\"apose\") | decimate(target_tris=900, symmetric=true)\n"
		"wolf_lod = quadruped_body(shoulder_h=0.80, length=1.30) | decimate(target_tris=600, symmetric=true)\n";

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "symmetric decimate eval failed: %s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	PolyMesh* mh = &kiln_std_anatomy_test_helpers::require_part(&ev.scene, "hero_lod").mesh;
	PolyMesh* mw = &kiln_std_anatomy_test_helpers::require_part(&ev.scene, "wolf_lod").mesh;
	MeshInvariants ih = kiln_std_anatomy_test_helpers::assert_watertight_manifold(mh, "hero_lod");
	MeshInvariants iw = kiln_std_anatomy_test_helpers::assert_watertight_manifold(mw, "wolf_lod");
	kiln_std_anatomy_test_helpers::assert_x_symmetric(mh, "hero_lod");
	kiln_std_anatomy_test_helpers::assert_x_symmetric(mw, "wolf_lod");
	test::le(ih.tris, (sz)960);
	test::le(iw.tris, (sz)660);
}

fn void test_example_villager_pipeline_atlas_and_lods()
{
	kiln_std_anatomy_test_helpers::verify_character_example_pipeline(
		"examples/villager.kiln",
		"villager",
		"/tmp/kiln_anatomy_villager_lods.glb",
		20000,
		34000
	);
}

fn void test_character_humanoid_fitted_gloves_and_stamp_relief()
{
	String depth_png = "/tmp/kiln_std_anatomy_relief_depth.png";
	kiln_std_anatomy_test_helpers::write_relief_png(depth_png, 32, 32);
	defer (void)file::delete(depth_png);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"import \"std/anatomy.kiln\"\n"
			"import \"std/characters.kiln\"\n"
			"material stamped_armor = painted_leather(color=\"#554032\")\n"
			"  | stamp_relief(\n"
			"      \"/tmp/kiln_std_anatomy_relief_depth.png\",\n"
			"      depth_map=\"/tmp/kiln_std_anatomy_relief_depth.png\",\n"
			"      pos=(0, 1.24, 0.13), dir=(0, 0, 1), size=(0.18, 0.18),\n"
			"      height_strength=0.14, cavity_strength=0.35\n"
			"    )\n"
			"_base = character_humanoid(\n"
			"  height=1.76, build=0.25, ear_style=\"pointed\",\n"
			"  tunic=true, trousers=true, boots=true, gloves=true\n"
			")\n"
			"_hair = fitted_hair_short(_base) | mat(painted_hair())\n"
			"hero = merge([_base, _hair]) | ground()\n"
			"gauntlets = humanoid_base() | fitted_gloves(cuff_forearm=true) | mat(stamped_armor)\n"
			"breastplate = humanoid_base() | fitted_garment(region=\"chest\")\n"
			"  | displace_proj(\n"
			"      \"/tmp/kiln_std_anatomy_relief_depth.png\",\n"
			"      pos=(0, 1.28, 0.14), dir=(0, 0, 1), size=(0.18, 0.18),\n"
			"      depth=0.012, subdivs=1\n"
			"    )\n"
			"  | mat(stamped_armor)\n";

		EvalResult res = ev.eval(script);
		defer res.free();
		assert(res.ok, "character_humanoid/stamp_relief eval failed: %s", res.error);
		test::eq(res.warnings.len(), (sz)0);

		PolyMesh* m_hero = &kiln_std_anatomy_test_helpers::require_part(&ev.scene, "hero").mesh;
		MeshInvariants ih = kiln_std_anatomy_test_helpers::assert_watertight_manifold(m_hero, "hero");
		test::le(math::abs(ih.bounds.min.y), 1e-4);
		test::gt(ih.tris, (sz)15000);

		PolyMesh* m_gaunt = &kiln_std_anatomy_test_helpers::require_part(&ev.scene, "gauntlets").mesh;
		(void)kiln_std_anatomy_test_helpers::assert_watertight_manifold(m_gaunt, "gauntlets");
		kiln_std_anatomy_test_helpers::assert_x_symmetric(m_gaunt, "gauntlets");

		PolyMesh* m_plate = &kiln_std_anatomy_test_helpers::require_part(&ev.scene, "breastplate").mesh;
		(void)kiln_std_anatomy_test_helpers::assert_watertight_manifold(m_plate, "breastplate");

		tex::BakedScene baked = tex::bake_scene(
			&ev.scene,
			&ev.tex_programs,
			{
				.bake = { .res = 64, .ao_samples = 4 },
				.single_atlas = true,
			},
			null,
			&tracker
		)!!;
		defer baked.free();
		test::eq(baked.parts.len(), (sz)3);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_anatomy_eval_and_single_atlas_bake_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"import \"std/anatomy.kiln\"\n"
			"import \"std/characters.kiln\"\n"
			"_hs = humanoid_head_scale(height=1.80)\n"
			"_hy = humanoid_head_y(height=1.80)\n"
			"material skin = painted_skin() | paint_face(eye_pos=(0.038 * _hs, _hy + 0.008 * _hs, 0.008 + 0.098 * _hs), eye_radius=0.019 * _hs)\n"
			"material cloth = painted_cloth(color=\"#455f44\", trim_y=0.742, trim_h=0.032)\n"
			"material hair = painted_hair()\n"
			"material leather = painted_leather()\n"
			"_body = humanoid_body(height=1.80, pose=\"apose\", skin_mat=skin, cloth_mat=cloth, trouser_mat=cloth, boot_mat=leather)\n"
			"_hair = hair_short(scale=_hs) | move(0, _hy, 0.008) | mat(hair)\n"
			"_belt = lp_belt(y=1.00, rx=0.145, rz=0.112, buckle=true, pouch=true, strap_mat=leather, buckle_mat=leather)\n"
			"hero = merge([_body, _hair, _belt]) | ground()\n";

		EvalResult res = ev.eval(script);
		defer res.free();
		assert(res.ok, "leak test eval failed: %s", res.error);
		test::eq(res.warnings.len(), (sz)0);

		tex::BakedScene baked = tex::bake_scene(
			&ev.scene,
			&ev.tex_programs,
			{
				.bake = { .res = 64, .ao_samples = 4 },
				.single_atlas = true,
				.lods = 3,
				.lod_ratio = 0.45,
			},
			null,
			&tracker
		)!!;
		defer baked.free();

		test::eq(baked.parts.len(), (sz)1);
		test::eq(baked.parts[0].lods.len(), (sz)2);
		test::eq(baked.parts[0].textures.len(), (sz)1);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
