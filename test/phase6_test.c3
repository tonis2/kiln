<*
 Phase 6 final regression tests covering all showcase `.kiln` examples (manifold invariants
 and assembly lint), progressive MCP `spec` token budgets, and merged/collider `.glb` export
 round-trips via `gltf::open`.
*>
module kiln::phase6_test @test;

import std::core::test;
import std::io::file;
import gltf;
import kiln::glb;
import kiln::lang;
import kiln::mesh;

<*
 Count whitespace-delimited words in `text`.

 @param [in] text : "UTF-8 text to count words in"

 @return "Number of whitespace-separated words"
*>
macro sz p6_count_words(String text)
{
	sz count = 0;
	bool in_word = false;
	foreach (ch : text)
	{
		bool ws = ch == ' ' || ch == '\t' || ch == '\n' || ch == '\r';
		if (ws)
		{
			in_word = false;
		}
		else if (!in_word)
		{
			count++;
			in_word = true;
		}
	}
	return count;
}

<*
 Load and evaluate a `.kiln` script file into `ev`, asserting clean success.

 @param [&inout] ev : "Evaluator initialized by the caller"
 @param [in] script_path : "Path to `.kiln` script relative to repository root"
*>
macro void p6_eval_example(Evaluator* ev, String script_path)
{
	char[] raw = file::load(mem, script_path)!!;
	defer alloc::free(mem, raw);

	ev.set_base_dir("examples");
	EvalResult res = ev.eval((String)raw);
	defer res.free();
	assert(res.ok, "%s: %s", script_path, res.error);
	test::eq(res.warnings.len(), (sz)0);
}

fn void test_all_examples_evaluate_clean_and_manifold()
{
	String[11] examples = {
		"examples/airlock.kiln",
		"examples/arched_pavilion.kiln",
		"examples/diving_helmet.kiln",
		"examples/flange.kiln",
		"examples/golem.kiln",
		"examples/pillar.kiln",
		"examples/storm_lantern.kiln",
		"examples/temple.kiln",
		"examples/torii.kiln",
		"examples/treasure_chest.kiln",
		"examples/villager.kiln",
	};

	foreach (script_path : examples)
	{
		Evaluator ev;
		ev.init(mem);
		defer ev.free();

		p6_eval_example(&ev, script_path);

		sz visible_parts = 0;
		foreach (&part : ev.scene.parts)
		{
			if (part.hidden) continue;
			visible_parts++;
			MeshInvariants inv = mesh::check_invariants(&part.mesh);
			assert(inv.ok, "%s part '%s' failed mesh invariants", script_path, part.name);
			test::eq(inv.watertight, true);
			test::eq(inv.consistent_winding, true);
			test::eq(inv.boundary_edges, (sz)0);
			test::eq(inv.non_manifold_edges, (sz)0);
			test::eq(inv.nan_verts, (sz)0);
			test::eq(inv.degenerate_faces, (sz)0);
			test::gt(inv.volume, 0.0);
		}
		test::gt(visible_parts, (sz)0);

		SceneLintReport rep = mesh::lint_scene(&ev.scene);
		defer rep.free();
		test::eq(rep.total_parts, visible_parts);
		foreach (&iss : rep.issues)
		{
			assert(
				iss.severity != "error",
				"%s emitted lint error '%s' on '%s': %s",
				script_path,
				iss.code,
				iss.part,
				iss.message
			);
			assert(
				iss.code != "floating",
				"%s emitted floating part '%s': %s",
				script_path,
				iss.part,
				iss.message
			);
		}
	}
}

fn void test_spec_topics_progressive_token_budgets()
{
	String[13] topics = {
		"core",
		"modeling",
		"booleans",
		"sculpt",
		"selectors",
		"curves",
		"deform",
		"materials",
		"tex_nodes",
		"presets",
		"uv",
		"expressions",
		"mcp",
	};

	String fallback = lang::get_spec("__nonexistent_topic__");
	test::gt(fallback.len, (sz)0);

	// Default empty topic resolves to `core`; documented aliases match their canonical topics.
	test::eq(lang::get_spec(""), lang::get_spec("core"));
	test::eq(lang::get_spec("csg"), lang::get_spec("booleans"));
	test::eq(lang::get_spec("sdf"), lang::get_spec("sculpt"));
	test::eq(lang::get_spec("decimate"), lang::get_spec("sculpt"));
	test::eq(lang::get_spec("nodes"), lang::get_spec("tex_nodes"));
	test::eq(lang::get_spec("tex_graph"), lang::get_spec("tex_nodes"));
	test::eq(lang::get_spec("graph"), lang::get_spec("tex_nodes"));
	test::lt(lang::get_spec("tex_nodes").len, (sz)3200);

	sz total_bytes = 0;
	foreach (topic : topics)
	{
		String doc = lang::get_spec(topic);
		test::gt(doc.len, (sz)0);
		test::ne(doc, fallback);
		test::lt(doc.len, (sz)3500);

		sz words = p6_count_words(doc);
		test::gt(words, (sz)50);
		test::lt(words, (sz)450);

		total_bytes += doc.len;
	}
	test::lt(total_bytes, (sz)25000);
}

fn void test_glb_merged_and_collider_export_all_examples()
{
	// 1. `examples/treasure_chest.kiln`: merged single-mesh export with BOX implicit collider.
	{
		Evaluator ev;
		ev.init(mem);
		defer ev.free();
		p6_eval_example(&ev, "examples/treasure_chest.kiln");

		String path = "/tmp/kiln_p6_chest_merged_box.glb";
		defer (void)file::delete(path);

		GlbExportStats stats = glb::export_glb(
			&ev.scene,
			path,
			{ .merge_all = true, .collider_mode = BOX }
		)!!;
		test::eq(stats.nodes, (sz)1);
		test::eq(stats.meshes, (sz)1);
		test::eq(stats.colliders, (sz)1);
		test::gt(stats.materials, (sz)1);
		test::gt(stats.triangles, (sz)0);
		test::gt(stats.bytes, (sz)1024);

		GltfStream s = gltf::open(path)!!;
		defer s.close();
		s.load_all_buffers()!!;
		test::eq(s.gltf.meshes.len(), (sz)1);
		test::gt(s.gltf.meshes[0].primitives.len(), (sz)1);
		test::eq(s.gltf.materials.len(), stats.materials);
		test::eq(s.gltf.colliders.len(), (sz)1);
		test::eq(s.gltf.shapes.len(), (sz)1);
		test::eq(s.gltf.shapes[0].type, gltf::ShapeType.BOX);
	}

	// 2. `examples/flange.kiln`: CSG hub exported with QuickHull CONVEX and exact MESH colliders.
	{
		Evaluator ev;
		ev.init(mem);
		defer ev.free();
		p6_eval_example(&ev, "examples/flange.kiln");

		String path_hull = "/tmp/kiln_p6_flange_convex.glb";
		defer (void)file::delete(path_hull);

		GlbExportStats stats = glb::export_glb(
			&ev.scene,
			path_hull,
			{ .collider_mode = CONVEX }
		)!!;
		test::eq(stats.nodes, (sz)1);
		test::eq(stats.meshes, (sz)1);
		test::ge(stats.materials, (sz)2);
		test::eq(stats.colliders, (sz)1);
		test::eq(stats.collider_meshes, (sz)1);
		test::gt(stats.bytes, (sz)1024);

		GltfStream s = gltf::open(path_hull)!!;
		defer s.close();
		s.load_all_buffers()!!;
		test::eq(s.gltf.materials.len(), stats.materials);
		test::eq(s.gltf.colliders.len(), (sz)1);
		test::eq(s.gltf.meshes.len(), (sz)2);
		test::eq(s.gltf.colliders[0].convex_hull, true);
		test::eq(s.gltf.colliders[0].has_mesh(), true);
		test::eq(s.gltf.colliders[0].has_shape(), false);

		String path_mesh = "/tmp/kiln_p6_flange_mesh.glb";
		defer (void)file::delete(path_mesh);
		GlbExportStats st_mesh = glb::export_glb(&ev.scene, path_mesh, { .collider_mode = MESH })!!;
		test::eq(st_mesh.colliders, (sz)1);
		test::eq(st_mesh.collider_meshes, (sz)0);
	}

	// 3. `examples/storm_lantern.kiln` (merged + CONVEX) and `examples/pillar.kiln` (multi-part + BOX).
	{
		Evaluator ev;
		ev.init(mem);
		defer ev.free();
		p6_eval_example(&ev, "examples/storm_lantern.kiln");

		String path = "/tmp/kiln_p6_lantern_merged_convex.glb";
		defer (void)file::delete(path);

		GlbExportStats stats = glb::export_glb(
			&ev.scene,
			path,
			{ .merge_all = true, .collider_mode = CONVEX }
		)!!;
		test::eq(stats.nodes, (sz)1);
		test::eq(stats.colliders, (sz)1);
		test::eq(stats.collider_meshes, (sz)1);

		GltfStream s = gltf::open(path)!!;
		defer s.close();
		s.load_all_buffers()!!;
		test::eq(s.gltf.colliders.len(), (sz)1);
		test::eq(s.gltf.colliders[0].convex_hull, true);
		test::gt(s.gltf.materials.len(), (sz)1);
	}

	{
		Evaluator ev;
		ev.init(mem);
		defer ev.free();
		p6_eval_example(&ev, "examples/pillar.kiln");

		String path = "/tmp/kiln_p6_pillar_box.glb";
		defer (void)file::delete(path);

		GlbExportStats stats = glb::export_glb(
			&ev.scene,
			path,
			{ .collider_mode = BOX }
		)!!;
		test::eq(stats.nodes, (sz)4);
		test::eq(stats.colliders, (sz)4);

		GltfStream s = gltf::open(path)!!;
		defer s.close();
		s.load_all_buffers()!!;
		test::eq(s.gltf.colliders.len(), (sz)4);
		test::ge(s.gltf.shapes.len(), (sz)1);
		test::ge(s.gltf.materials.len(), (sz)3);
	}
}
