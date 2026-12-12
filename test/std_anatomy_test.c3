<* Helpers for `std/anatomy.kiln` and character/creature showcase verification tests. *>
module kiln_std_anatomy_test_helpers;

import std::core::test;
import std::io::file;
import std::math;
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
	int rough_range;     // max - min roughness across all texels (0..255)
	sz non_flat_normals; // count of texels whose XY normal deviates from neutral 128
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

		int rough = (int)btex.orm_rgb[i * 3 + 1];
		if (rough < r_min) r_min = rough;
		if (rough > r_max) r_max = rough;

		int nx = (int)btex.normal_rgb[i * 3 + 0];
		int ny = (int)btex.normal_rgb[i * 3 + 1];
		int nz = (int)btex.normal_rgb[i * 3 + 2];
		if (math::abs(nx - 128) > 2 || math::abs(ny - 128) > 2) out.non_flat_normals++;
		if (nz < 128) out.inverted_normals++;
	}
	if (count > 0)
	{
		out.albedo_range = a_max - a_min;
		out.rough_range = r_max - r_min;
	}
	return out;
}

<*
 Evaluate an example `.kiln` script, check topology/lint invariants, bake a single PBR atlas
 with 3 LODs (`lod_ratio = 0.40`), export `.glb`, and verify the glTF round-trip.

 @param [in] script_path : "Path to the `.kiln` example relative to repo root"
 @param [in] part_name : "Expected single grounded part name in the example"
 @param [in] tmp_glb : "Temporary `.glb` export path (deleted before return)"
*>
fn void verify_character_example_pipeline(String script_path, String part_name, String tmp_glb)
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

	// 1. Watertight 2-manifold invariants and grounded bounds on every visible part.
	sz visible_parts = 0;
	foreach (&part : ev.scene.parts)
	{
		if (part.hidden) continue;
		visible_parts++;
		MeshInvariants inv = assert_watertight_manifold(&part.mesh, part.name);
		test::le(math::abs(inv.bounds.min.y), 0.005);
	}
	test::eq(visible_parts, (sz)1);
	(void)require_part(&ev.scene, part_name);

	// 2. Assembly lint must emit zero errors and zero floating parts.
	SceneLintReport rep = mesh::lint_scene(&ev.scene);
	defer rep.free();
	test::eq(rep.total_parts, (sz)1);
	foreach (&iss : rep.issues)
	{
		assert(iss.severity != "error", "%s lint error '%s': %s", script_path, iss.code, iss.message);
		assert(iss.code != "floating", "%s floating part '%s': %s", script_path, iss.part, iss.message);
	}

	// 3. Single-atlas PBR bake + 3 LODs with `lod_ratio = 0.40`.
	tex::BakedScene baked = tex::bake_scene(
		&ev.scene,
		&ev.tex_programs,
		{
			.bake = { .res = 128, .ao_samples = 8 },
			.single_atlas = true,
			.lods = 3,
			.lod_ratio = 0.40,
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

	AtlasTextureMetrics metrics = measure_atlas_textures(bp.textures.get_ref(0));
	test::gt(metrics.albedo_range, 30);
	test::gt(metrics.rough_range, 10);
	test::gt(metrics.non_flat_normals, (sz)200);
	test::eq(metrics.inverted_normals, (sz)0);

	// 4. Export `.glb` and validate full glTF round-trip, LOD budgets, UVs, and tangents.
	GlbExportStats st = glb::export_glb(
		&ev.scene,
		tmp_glb,
		{ .baked = &baked, .lods = 3, .lod_ratio = 0.40 }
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
		test::ge(t0, (sz)2000);
		test::le(t1, (sz)(t0 * 45 / 100));
		test::le(t2, (sz)(t0 * 25 / 100));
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

<* Verification test suite for `std/anatomy.kiln` and the villager & wolf showcase examples. *>
module kiln::std_anatomy_test @test;

import std::core::mem::allocators;
import std::core::test;
import std::math;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;
import kiln_std_anatomy_test_helpers;

fn void test_humanoid_body_poses_and_scaling()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"import \"std/anatomy.kiln\"\n"
		"man_t  = humanoid_body(height=1.80, pose=\"tpose\") | sdf_mesh(res=42)\n"
		"man_a  = humanoid_body(height=1.80, pose=\"apose\") | sdf_mesh(res=42)\n"
		"goblin = humanoid_body(height=1.05, head_scale=1.35, shoulder_w=0.52, waist_w=0.38, pose=\"tpose\", ear_style=\"goblin\") | sdf_mesh(res=42)\n";

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "humanoid_body eval failed: %s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	MeshInvariants inv_t = kiln_std_anatomy_test_helpers::assert_watertight_manifold(
		&kiln_std_anatomy_test_helpers::require_part(&ev.scene, "man_t").mesh, "man_t");
	MeshInvariants inv_a = kiln_std_anatomy_test_helpers::assert_watertight_manifold(
		&kiln_std_anatomy_test_helpers::require_part(&ev.scene, "man_a").mesh, "man_a");
	MeshInvariants inv_g = kiln_std_anatomy_test_helpers::assert_watertight_manifold(
		&kiln_std_anatomy_test_helpers::require_part(&ev.scene, "goblin").mesh, "goblin");

	// All full bodies rest grounded on y = 0 and stay bilaterally symmetric across X = 0.
	test::le(math::abs(inv_t.bounds.min.y), 0.012);
	test::le(math::abs(inv_a.bounds.min.y), 0.012);
	test::le(math::abs(inv_g.bounds.min.y), 0.012);
	test::le(math::abs(inv_t.bounds.min.x + inv_t.bounds.max.x), 0.025);
	test::le(math::abs(inv_a.bounds.min.x + inv_a.bounds.max.x), 0.025);
	test::le(math::abs(inv_g.bounds.min.x + inv_g.bounds.max.x), 0.025);

	// Proportions: ~1.80 m human, shorter ~1.05..1.16 m stout goblin, and wider T-pose wingspan than A-pose.
	test::gt(inv_t.bounds.max.y, 1.72);
	test::lt(inv_t.bounds.max.y, 1.86);
	test::gt(inv_g.bounds.max.y, 0.98);
	test::lt(inv_g.bounds.max.y, 1.20);
	double span_t = inv_t.bounds.max.x - inv_t.bounds.min.x;
	double span_a = inv_a.bounds.max.x - inv_a.bounds.min.x;
	test::gt(span_t, span_a + 0.15);
}

fn void test_stylized_head_ear_styles()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"import \"std/anatomy.kiln\"\n"
		"h_human   = stylized_head(scale=1.0, jaw_w=1.0, brow=0.4, nose_len=1.0, ear_style=\"human\") | sdf_mesh(res=34)\n"
		"h_pointed = stylized_head(scale=1.0, jaw_w=0.9, brow=0.3, nose_len=1.0, ear_style=\"pointed\") | sdf_mesh(res=34)\n"
		"h_goblin  = stylized_head(scale=1.0, jaw_w=1.1, brow=1.1, nose_len=1.4, ear_style=\"goblin\") | sdf_mesh(res=34)\n";

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "stylized_head eval failed: %s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	MeshInvariants ih = kiln_std_anatomy_test_helpers::assert_watertight_manifold(
		&kiln_std_anatomy_test_helpers::require_part(&ev.scene, "h_human").mesh, "h_human");
	MeshInvariants ip = kiln_std_anatomy_test_helpers::assert_watertight_manifold(
		&kiln_std_anatomy_test_helpers::require_part(&ev.scene, "h_pointed").mesh, "h_pointed");
	MeshInvariants ig = kiln_std_anatomy_test_helpers::assert_watertight_manifold(
		&kiln_std_anatomy_test_helpers::require_part(&ev.scene, "h_goblin").mesh, "h_goblin");

	double wx_human = ih.bounds.max.x - ih.bounds.min.x;
	double wx_pointed = ip.bounds.max.x - ip.bounds.min.x;
	double wx_goblin = ig.bounds.max.x - ig.bounds.min.x;
	test::gt(wx_pointed, wx_human + 0.05);
	test::gt(wx_goblin, wx_pointed + 0.10);
	test::gt(ig.bounds.max.z, ih.bounds.max.z);
}

fn void test_quadruped_body_variants()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"import \"std/anatomy.kiln\"\n"
		"wolf = quadruped_body(shoulder_h=0.80, length=1.30, chest_d=1.0, muzzle_len=1.0, ear_h=0.18, tail_len=0.50) | sdf_mesh(res=42)\n"
		"boar = quadruped_body(shoulder_h=0.68, length=1.15, chest_d=1.35, muzzle_len=0.75, ear_h=0.10, tail_len=0.12) | sdf_mesh(res=40)\n";

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "quadruped_body eval failed: %s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	MeshInvariants iw = kiln_std_anatomy_test_helpers::assert_watertight_manifold(
		&kiln_std_anatomy_test_helpers::require_part(&ev.scene, "wolf").mesh, "wolf");
	MeshInvariants ib = kiln_std_anatomy_test_helpers::assert_watertight_manifold(
		&kiln_std_anatomy_test_helpers::require_part(&ev.scene, "boar").mesh, "boar");

	// Grounded paws at y = 0, bilateral symmetry, and elongated snout-to-tail Z extent.
	test::le(math::abs(iw.bounds.min.y), 0.012);
	test::le(math::abs(ib.bounds.min.y), 0.012);
	test::le(math::abs(iw.bounds.min.x + iw.bounds.max.x), 0.025);
	test::le(math::abs(ib.bounds.min.x + ib.bounds.max.x), 0.025);

	double w_len_z = iw.bounds.max.z - iw.bounds.min.z;
	double w_wid_x = iw.bounds.max.x - iw.bounds.min.x;
	test::gt(w_len_z, w_wid_x * 3.0);
	test::gt(iw.bounds.max.z - iw.bounds.min.z, ib.bounds.max.z - ib.bounds.min.z);
}

fn void test_wardrobe_helpers_watertight_and_zero_poke_through()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"import \"std/anatomy.kiln\"\n"
		"_b = humanoid_body(height=1.80, pose=\"tpose\")\n"
		"body       = _b | sdf_mesh(voxel_size=0.012)\n"
		"tunic      = _b | garment_tunic() | sdf_mesh(voxel_size=0.0085)\n"
		"boots      = _b | garment_boots() | sdf_mesh(voxel_size=0.0085)\n"
		"pauldron_r = _b | garment_pauldron(side=1) | sdf_mesh(voxel_size=0.0085)\n"
		"pauldron_l = _b | garment_pauldron(side=-1) | sdf_mesh(voxel_size=0.0085)\n"
		"pauldrons  = garment_pauldron(_b, side=0) | sdf_mesh(voxel_size=0.0085)\n"
		"hood       = _b | garment_hood() | sdf_mesh(voxel_size=0.0085)\n"
		"belt_b     = rope_belt(buckle=true) | sdf_mesh(voxel_size=0.008)\n"
		"belt_plain = rope_belt(buckle=false) | sdf_mesh(voxel_size=0.008)\n";

	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "wardrobe helpers eval failed: %s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	String[9] names = {
		"body", "tunic", "boots",
		"pauldron_r", "pauldron_l", "pauldrons",
		"hood", "belt_b", "belt_plain",
	};
	foreach (name : names)
	{
		(void)kiln_std_anatomy_test_helpers::assert_watertight_manifold(
			&kiln_std_anatomy_test_helpers::require_part(&ev.scene, name).mesh,
			name
		);
	}

	// Verify side=1 stays strictly on +X, side=-1 on -X, and side=0 mirrors across X = 0.
	MeshInvariants inv_pr = mesh::check_invariants(&kiln_std_anatomy_test_helpers::require_part(&ev.scene, "pauldron_r").mesh);
	MeshInvariants inv_pl = mesh::check_invariants(&kiln_std_anatomy_test_helpers::require_part(&ev.scene, "pauldron_l").mesh);
	MeshInvariants inv_p0 = mesh::check_invariants(&kiln_std_anatomy_test_helpers::require_part(&ev.scene, "pauldrons").mesh);
	test::gt(inv_pr.bounds.min.x, 0.0);
	test::lt(inv_pl.bounds.max.x, 0.0);
	test::lt(inv_p0.bounds.min.x, -0.15);
	test::gt(inv_p0.bounds.max.x, 0.15);

	// Exact triangle-level BVH check: zero skin poke-through (no INTERSECTING pair between body and any garment).
	SceneLintReport rep = mesh::lint_scene(&ev.scene);
	defer rep.free();
	foreach (&rel : rep.relations)
	{
		bool involves_body = rel.part_a == "body" || rel.part_b == "body";
		if (!involves_body) continue;
		String other = rel.part_a == "body" ? rel.part_b : rel.part_a;
		if (other == "tunic" || other == "boots" || other == "pauldron_r"
			|| other == "pauldron_l" || other == "pauldrons" || other == "hood")
		{
			assert(
				rel.kind != INTERSECTING,
				"Garment '%s' poked through 'body' (penetration=%.5f)",
				other,
				rel.penetration
			);
		}
	}
}

fn void test_example_villager_pipeline_atlas_and_lods()
{
	kiln_std_anatomy_test_helpers::verify_character_example_pipeline(
		"examples/villager.kiln",
		"villager",
		"/tmp/kiln_anatomy_villager_lods.glb"
	);
}

fn void test_example_wolf_pipeline_atlas_and_lods()
{
	kiln_std_anatomy_test_helpers::verify_character_example_pipeline(
		"examples/wolf.kiln",
		"wolf",
		"/tmp/kiln_anatomy_wolf_lods.glb"
	);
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
			"material skin = smart_skin() | paint_eye(pos=(0.04, 1.64, 0.095), radius=0.02)\n"
			"material cloth = smart_cloth(color=\"#435c47\", weave_scale=40)\n"
			"_b = humanoid_body(height=1.78, pose=\"apose\")\n"
			"_m_body = _b | sdf_mesh(res=28) | decimate(target_tris=420, focus=[((0, 1.64, 0), 0.22, 4.0)]) | mat(skin)\n"
			"_m_tunic = _b | garment_tunic() | sdf_mesh(voxel_size=0.011) | decimate(target_tris=240) | mat(cloth)\n"
			"_m_belt = rope_belt() | sdf_mesh(res=24) | decimate(target_tris=120) | mat(cloth)\n"
			"hero = merge([_m_body, _m_tunic, _m_belt]) | ground()\n";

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
				.lod_ratio = 0.40,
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
