<*
 End-to-end verification tests for Issue #3 modeling ergonomics, UV preservation,
 empty meshes, macro axis forwarding, world_uv scaling, CWD-independent std/ imports,
 new base primitives, and std/arch + std/hardware helpers.
*>
module kiln_issue3_ergonomics_helpers;

import std::collections::list;
import std::core::test;
import std::math;
import gltf;
import kiln::kmath;
import kiln::mesh;

<*
 Verify `m` carries complete finite automatic UVs (`has_uvs() && uvs_auto`).
 @param [&in] m : "Mesh to inspect"
 @param [in] label : "Assertion context label"
*>
fn void assert_valid_auto_uvs(PolyMesh* m, String label)
{
	assert(!m.is_empty(), "%s: expected non-empty mesh", label);
	assert(m.has_uvs(), "%s: expected has_uvs() == true", label);
	assert(m.uvs_auto, "%s: expected uvs_auto == true", label);
	foreach (uv : m.uvs)
	{
		assert(math::is_finite(uv.x) && math::is_finite(uv.y), "%s: non-finite UV", label);
	}
}

<*
 Verify `m` carries complete finite UVs (`has_uvs()`).
 @param [&in] m : "Mesh to inspect"
 @param [in] label : "Assertion context label"
*>
fn void assert_finite_uvs(PolyMesh* m, String label)
{
	assert(!m.is_empty(), "%s: expected non-empty mesh", label);
	assert(m.has_uvs(), "%s: expected has_uvs() == true", label);
	foreach (uv : m.uvs)
	{
		assert(math::is_finite(uv.x) && math::is_finite(uv.y), "%s: non-finite UV", label);
	}
}

<*
 Return true if `rep` contains an issue for `part` with `code`.
 @param [&in] rep : "Lint report"
 @param [in] part : "Part name"
 @param [in] code : "Issue code"
 @return "True when matching issue is present"
*>
fn bool has_lint_issue(SceneLintReport* rep, String part, String code)
{
	foreach (&iss : rep.issues)
	{
		if (iss.part == part && iss.code == code) return true;
	}
	return false;
}

<*
 Find a glTF mesh by exact name, or null if absent.
 @param [&in] doc : "Parsed glTF metadata"
 @param [in] name : "Mesh name"
 @return "Borrowed mesh pointer or null"
*>
fn gltf::Mesh* find_gltf_mesh(gltf::Gltf* doc, String name)
{
	foreach (&m : doc.meshes)
	{
		if (m.name == name) return m;
	}
	return null;
}

<*
 Measure min/max UV span of `TEXCOORD_0` on `prim` and assert all coordinates are finite.
 @param [&inout] stream : "Open glTF stream with buffers loaded"
 @param prim : "glTF primitive"
 @param [&out] out_span_u : "U extent (max_u - min_u)"
 @param [&out] out_span_v : "V extent (max_v - min_v)"
*>
fn void measure_prim_uv_span(
	gltf::GltfStream* stream,
	gltf::Primitive prim,
	float* out_span_u,
	float* out_span_v)
{
	assert(@ok(prim.attributes.get("TEXCOORD_0")), "Primitive missing TEXCOORD_0");
	float min_u = 1e30f;
	float max_u = -1e30f;
	float min_v = 1e30f;
	float max_v = -1e30f;
	sz count = 0;
	stream.@each_texcoord(prim, 0; Vec2 uv, sz _i)
	{
		assert(math::is_finite(uv.x) && math::is_finite(uv.y), "Non-finite TEXCOORD_0 in GLB");
		if (uv.x < min_u) min_u = uv.x;
		if (uv.x > max_u) max_u = uv.x;
		if (uv.y < min_v) min_v = uv.y;
		if (uv.y > max_v) max_v = uv.y;
		count++;
	};
	assert(count > 0, "Expected non-zero TEXCOORD_0 count");
	*out_span_u = max_u - min_u;
	*out_span_v = max_v - min_v;
}

<*
 Verify named scene part is watertight, manifold, finite, positively tri-populated, and carries valid UVs.
 @param [&inout] scene : "Evaluated scene"
 @param [in] name : "Scene part name"
 @param [in] label : "Assertion context label"
*>
fn void assert_watertight_part(mesh::Scene* scene, String name, String label)
{
	mesh::ScenePart* sp = scene.find_part(name)!!;
	assert_finite_uvs(&sp.mesh, label);
	MeshInvariants inv = mesh::check_invariants(&sp.mesh);
	assert(inv.ok, "%s (%s): inv.ok false", label, name);
	assert(inv.watertight, "%s (%s): not watertight (boundary=%d, non_manifold=%d)",
		label, name, inv.boundary_edges, inv.non_manifold_edges);
	assert(inv.consistent_winding, "%s (%s): inconsistent winding", label, name);
	test::gt(inv.tris, (sz)0);
}

module kiln_issue3_ergonomics_test @test;

import std::collections::list;
import std::core::mem;
import std::core::mem::allocators;
import std::core::test;
import std::io::file;
import std::io::path;
import std::math;
import gltf;
import kiln::glb;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;
import kiln_issue3_ergonomics_helpers;

fn void test_issue3_merge_preserves_uvs_and_default_prim_uvs()
{
	String out_merged_a = "/tmp/kiln_issue3_merge_uv_ab.glb";
	String out_merged_b = "/tmp/kiln_issue3_merge_uv_ba.glb";
	defer (void)file::delete(out_merged_a);
	defer (void)file::delete(out_merged_b);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		// 1. Every existing primitive emits valid finite automatic UVs.
		{
			PolyMesh p_box = mesh::prim_box(1.0, 2.0, 3.0, &tracker)!!;
			defer p_box.free();
			kiln_issue3_ergonomics_helpers::assert_valid_auto_uvs(&p_box, "prim_box");

			PolyMesh p_sph = mesh::prim_sphere(0.8, 12, 8, &tracker)!!;
			defer p_sph.free();
			kiln_issue3_ergonomics_helpers::assert_valid_auto_uvs(&p_sph, "prim_sphere");

			PolyMesh p_ico = mesh::prim_icosphere(0.8, 1, &tracker)!!;
			defer p_ico.free();
			kiln_issue3_ergonomics_helpers::assert_valid_auto_uvs(&p_ico, "prim_icosphere");

			PolyMesh p_cyl = mesh::prim_cyl(0.5, 1.5, 12, Y, &tracker)!!;
			defer p_cyl.free();
			kiln_issue3_ergonomics_helpers::assert_valid_auto_uvs(&p_cyl, "prim_cyl");

			PolyMesh p_cone = mesh::prim_cone(0.6, 0.2, 1.2, 12, Y, &tracker)!!;
			defer p_cone.free();
			kiln_issue3_ergonomics_helpers::assert_valid_auto_uvs(&p_cone, "prim_cone");

			PolyMesh p_torus = mesh::prim_torus(1.0, 0.25, 16, 8, Y, &tracker)!!;
			defer p_torus.free();
			kiln_issue3_ergonomics_helpers::assert_valid_auto_uvs(&p_torus, "prim_torus");

			PolyMesh p_cap = mesh::prim_capsule(0.3, 1.0, 12, 4, Y, &tracker)!!;
			defer p_cap.free();
			kiln_issue3_ergonomics_helpers::assert_valid_auto_uvs(&p_cap, "prim_capsule");

			PolyMesh p_plane = mesh::prim_plane(2.0, 3.0, 2, 2, &tracker)!!;
			defer p_plane.free();
			kiln_issue3_ergonomics_helpers::assert_valid_auto_uvs(&p_plane, "prim_plane");
		}

		// 2. Solid builders (extrude2d, lathe, loft, sweep, tube) emit automatic UVs via .kiln eval.
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			String builder_script =
				"b_ext = extrude2d([(-0.5,-0.5), (0.5,-0.5), (0.5,0.5), (-0.5,0.5)], 1.2)\n"
				"b_lathe = lathe([(0.0, 0.0), (0.5, 0.0), (0.3, 1.0), (0.0, 1.0)], segs=12)\n"
				"b_loft = loft([(0.0, [(-0.4,-0.4), (0.4,-0.4), (0.4,0.4), (-0.4,0.4)]), "
				"(1.0, [(-0.2,-0.2), (0.2,-0.2), (0.2,0.2), (-0.2,0.2)])])\n"
				"b_sweep = sweep([(-0.1,-0.1), (0.1,-0.1), (0.1,0.1), (-0.1,0.1)], [(0,0,0), (0,1,0), (1,2,0)])\n"
				"b_tube = tube([((0,0,0), 0.15), ((0,1,0), 0.12), ((0.5,1.5,0), 0.08)], segs=8)\n";

			lang::EvalResult res = ev.eval(builder_script);
			assert(res.ok, "Builder UV eval failed: %s", res.error);
			res.free();

			String[*] bnames = { "b_ext", "b_lathe", "b_loft", "b_sweep", "b_tube" };
			foreach (bn : bnames)
			{
				mesh::ScenePart* sp = ev.scene.find_part(bn)!!;
				kiln_issue3_ergonomics_helpers::assert_valid_auto_uvs(&sp.mesh, bn);
			}
		}

		// 3. op_merge preserves explicit custom UVs when mixed with UV-less meshes in either order.
		{
			PolyMesh a = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
			defer a.free();
			foreach (i, &uv : a.uvs)
			{
				*uv = { 0.125f + (float)(i % 4) * 0.25f, 0.375f + (float)(i / 4) * 0.05f };
			}
			a.uvs_auto = false;

			PolyMesh b = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
			defer b.free();
			mesh::op_move(&b, 3.0, 0.0, 0.0);
			b.uvs.clear();
			b.uvs_auto = false;

			// (a) explicit-UV mesh + UV-less mesh
			PolyMesh m_ab = mesh::op_merge({ a, b }, &tracker);
			defer m_ab.free();
			test::eq(m_ab.has_uvs(), true);
			test::eq(m_ab.uvs_auto, false);
			test::eq(m_ab.uvs.len(), a.face_verts.len() + b.face_verts.len());
			for (sz i = 0; i < a.uvs.len(); i++)
			{
				test::eq_approx(m_ab.uvs[i].x, a.uvs[i].x, delta: 1e-6);
				test::eq_approx(m_ab.uvs[i].y, a.uvs[i].y, delta: 1e-6);
			}
			for (sz i = a.uvs.len(); i < m_ab.uvs.len(); i++)
			{
				assert(math::is_finite(m_ab.uvs[i].x) && math::is_finite(m_ab.uvs[i].y),
					"Expected finite backfilled UV in merged AB");
			}

			// (b) UV-less mesh + explicit-UV mesh
			PolyMesh m_ba = mesh::op_merge({ b, a }, &tracker);
			defer m_ba.free();
			test::eq(m_ba.has_uvs(), true);
			test::eq(m_ba.uvs_auto, false);
			test::eq(m_ba.uvs.len(), b.face_verts.len() + a.face_verts.len());
			for (sz i = 0; i < b.face_verts.len(); i++)
			{
				assert(math::is_finite(m_ba.uvs[i].x) && math::is_finite(m_ba.uvs[i].y),
					"Expected finite backfilled UV in merged BA");
			}
			for (sz i = 0; i < a.uvs.len(); i++)
			{
				Vec2f got = m_ba.uvs[b.face_verts.len() + i];
				test::eq_approx(got.x, a.uvs[i].x, delta: 1e-6);
				test::eq_approx(got.y, a.uvs[i].y, delta: 1e-6);
			}
		}

		// 4. --merge GLB export preserves TEXCOORD_0 when mixing UV-bearing and UV-less parts (both orders).
		{
			for (int order = 0; order < 2; order++)
			{
				lang::Evaluator ev;
				ev.init(&tracker);
				defer ev.free();

				lang::EvalResult res = ev.eval(
					"part_uv = box(1, 1, 1)\n"
					"part_nouv = box(1, 1, 1) | move(2, 0, 0)\n"
				);
				assert(res.ok, "Merge GLB eval failed: %s", res.error);
				res.free();

				String clear_name = order == 0 ? "part_nouv" : "part_uv";
				mesh::ScenePart* sp = ev.scene.find_part(clear_name)!!;
				sp.mesh.uvs.clear();
				sp.mesh.uvs_auto = false;

				String glb_path = order == 0 ? out_merged_a : out_merged_b;
				GlbExportStats st = glb::export_glb(&ev.scene, glb_path, { .merge_all = true })!!;
				test::gt(st.bytes, (sz)0);

				char[] raw = file::load(&tracker, glb_path)!!;
				defer alloc::free(&tracker, raw);
				GltfStream stream = gltf::open_bytes(raw, "merged.glb", &tracker)!!;
				defer stream.close();
				stream.load_all_buffers()!!;

				test::eq(stream.gltf.meshes.len(), (sz)1);
				foreach (&prim : stream.gltf.meshes[0].primitives)
				{
					assert(@ok(prim.attributes.get("TEXCOORD_0")), "Merged GLB primitive missing TEXCOORD_0");
					float su;
					float sv;
					kiln_issue3_ergonomics_helpers::measure_prim_uv_span(&stream, *prim, &su, &sv);
					test::gt(su, 0.5f);
					test::gt(sv, 0.5f);
				}
			}
		}

		// 5. Non-tileable procedural baking (smart_rust & ao shader) still auto-unwraps default-UV box(1) into [0, 1]^2.
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			lang::EvalResult res = ev.eval(
				"import \"std/materials.kiln\"\n"
				"material m_rust = pbr(color=\"#7c848c\", rough=0.30, metal=0.92) | smart_rust(amount=0.5, seed=1)\n"
				"material m_ao = pbr(color=\"#aaaaaa\", rough=0.80) | layer(color=\"#222222\", rough=0.90, mask=1.0 - ao)\n"
				"p_rust = box(1, 1, 1) | mat(m_rust)\n"
				"p_ao = box(1, 1, 1) | move(2.0, 0, 0) | mat(m_ao)\n"
			);
			assert(res.ok, "Non-tileable bake eval failed: %s", res.error);
			res.free();

			// Before baking, box(1) has uvs_auto == true and metric UVs in [-0.5, +0.5].
			test::eq(ev.scene.find_part("p_rust")!!.mesh.uvs_auto, true);
			test::eq(ev.scene.find_part("p_ao")!!.mesh.uvs_auto, true);

			tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
				.bake = { .res = 32, .ao_samples = 4, .threads = 1 },
				.synth = { .threads = 1 },
			}, null, &tracker)!!;
			defer baked.free();

			String[2] pnames = { "p_rust", "p_ao" };
			foreach (pname : pnames)
			{
				tex::BakedPart* bp = baked.find_part(pname)!!;
				test::gt(bp.tri.uvs.len(), (sz)0);
				test::eq(bp.tri.uvs.len(), bp.tri.positions.len());
				foreach (uv : bp.tri.uvs)
				{
					assert(math::is_finite(uv.x) && math::is_finite(uv.y), "Non-finite baked UV");
					test::ge(uv.x, -1e-4f);
					test::le(uv.x, 1.0001f);
					test::ge(uv.y, -1e-4f);
					test::le(uv.y, 1.0001f);
				}
			}
		}

		// 6. lint_scene: no false uv_overlap on 4m default box; missing_uvs when world_uv part has cleared UVs.
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			lang::EvalResult res = ev.eval(
				"material wuv_mat = pbr(color=\"#aa5544\", rough=0.8, world_uv=true)\n"
				"big = box(4, 3, 4) | ground()\n"
				"stripped = box(1, 1, 1) | move(5, 0, 0) | ground() | mat(wuv_mat)\n"
			);
			assert(res.ok, "Lint UV eval failed: %s", res.error);
			res.free();

			mesh::ScenePart* stripped = ev.scene.find_part("stripped")!!;
			stripped.mesh.uvs.clear();
			stripped.mesh.uvs_auto = false;

			SceneLintReport rep = mesh::lint_scene(&ev.scene, mesh::default_lint_options(), &tracker);
			defer rep.free();

			test::eq(kiln_issue3_ergonomics_helpers::has_lint_issue(&rep, "big", "uv_overlap"), false);
			test::eq(kiln_issue3_ergonomics_helpers::has_lint_issue(&rep, "stripped", "missing_uvs"), true);
		}
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_issue3_empty_mesh_and_macro_axis_forwarding()
{
	String out_empty_glb = "/tmp/kiln_issue3_empty_scene.glb";
	defer (void)file::delete(out_empty_glb);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		// 1. empty() through transforms, modifiers, merge, CSG booleans, conditional macro, lint, and GLB export.
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			String script =
				"e_pipe = empty() | move(1,2,3) | rot(10,20,30) | scale(2) | align(y, min, 0) "
				"| ground() | center() | pivot(center) | mirror(x) | mat(color=\"#ff0000\") "
				"| bevel(all, 0.05) | subsurf(1)\n"
				"m_be = merge(box(1), empty())\n"
				"m_eb = merge(empty(), box(1))\n"
				"b_add1 = box(1) | add(empty())\n"
				"b_add2 = empty() | add(box(1))\n"
				"b_cut1 = box(1) | cut(empty())\n"
				"b_cut2 = empty() | cut(box(1))\n"
				"b_int1 = box(1) | intersect(empty())\n"
				"b_int2 = empty() | intersect(box(1))\n"
				"def opt_hood(w, hood=false) = box(w, 1, 1) | merge((hood ? (box(w, 0.2, 0.4) | move(0, 0.6, 0.5)) : empty()))\n"
				"hood_off = opt_hood(2.0)\n"
				"hood_on = opt_hood(2.0, hood=true)\n";

			lang::EvalResult res = ev.eval(script);
			assert(res.ok, "Empty mesh ops eval failed: %s", res.error);
			test::eq(res.warnings.len(), (sz)0);
			res.free();

			test::eq(ev.scene.find_part("e_pipe")!!.mesh.is_empty(), true);
			test::eq(ev.scene.find_part("b_cut2")!!.mesh.is_empty(), true);
			test::eq(ev.scene.find_part("b_int1")!!.mesh.is_empty(), true);
			test::eq(ev.scene.find_part("b_int2")!!.mesh.is_empty(), true);

			String[*] box_names = { "m_be", "m_eb", "b_add1", "b_add2", "b_cut1" };
			foreach (bn : box_names)
			{
				mesh::PolyMesh* m = &ev.scene.find_part(bn)!!.mesh;
				test::eq(m.faces.len(), (sz)6);
				kiln_issue3_ergonomics_helpers::assert_finite_uvs(m, bn);
				MeshInvariants inv = mesh::check_invariants(m);
				assert(inv.ok, "%s: expected valid box invariants", bn);
				test::eq_approx(inv.volume, 1.0, delta: 1e-9);
			}

			mesh::PolyMesh* m_off = &ev.scene.find_part("hood_off")!!.mesh;
			mesh::PolyMesh* m_on = &ev.scene.find_part("hood_on")!!.mesh;
			test::eq(m_off.faces.len(), (sz)6);
			test::eq(m_on.faces.len(), (sz)12);
			test::eq_approx(mesh::check_invariants(m_off).volume, 2.0, delta: 1e-9);
			test::eq_approx(mesh::check_invariants(m_on).volume, 2.16, delta: 1e-9);
		}

		// 2. Scene with a real part + an empty() part exports cleanly (real part only) and lints with 0 issues.
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			lang::EvalResult res = ev.eval(
				"real_box = box(1, 1, 1) | ground()\n"
				"empty_part = empty()\n"
			);
			assert(res.ok, "Empty scene export eval failed: %s", res.error);
			res.free();

			SceneLintReport rep = mesh::lint_scene(&ev.scene, mesh::default_lint_options(), &tracker);
			defer rep.free();
			test::eq(rep.issues.len(), (sz)0);

			GlbExportStats st = glb::export_glb(&ev.scene, out_empty_glb)!!;
			test::eq(st.nodes, (sz)1);
			test::eq(st.meshes, (sz)1);

			GltfStream stream = gltf::open(out_empty_glb, &tracker)!!;
			defer stream.close();
			test::eq(stream.gltf.nodes.len(), (sz)1);
			test::eq(stream.gltf.meshes.len(), (sz)1);
			test::eq(stream.gltf.meshes[0].name, "real_box");
		}

		// 3. Macro axis forwarding (default, bare ident, string, 2-level nested, and negative anim axis).
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			String script =
				"def my_cyl(r, h, axis=y) = cyl(r, h, segs=12, axis=axis)\n"
				"def outer(r, h, axis=z) = my_cyl(r, h, axis=axis)\n"
				"c_y = my_cyl(0.2, 2.0)\n"
				"c_x = my_cyl(0.2, 2.0, axis=x)\n"
				"c_z = my_cyl(0.2, 2.0, axis=\"z\")\n"
				"c_outer = outer(0.2, 2.0, axis=x)\n"
				"def my_spin(axis=-y) = spin(axis=axis, duration=2.0)\n"
				"spin_neg = box(1.0, 0.2, 0.2) | pivot(center) | anim(my_spin())\n"
				"spin_pos = box(1.0, 0.2, 0.2) | pivot(center) | anim(my_spin(axis=\"y\"))\n";

			lang::EvalResult res = ev.eval(script);
			assert(res.ok, "Axis forwarding eval failed: %s", res.error);
			res.free();

			Vec3d ext_y = mesh::check_invariants(&ev.scene.find_part("c_y")!!.mesh).bounds.size();
			Vec3d ext_x = mesh::check_invariants(&ev.scene.find_part("c_x")!!.mesh).bounds.size();
			Vec3d ext_z = mesh::check_invariants(&ev.scene.find_part("c_z")!!.mesh).bounds.size();
			Vec3d ext_outer = mesh::check_invariants(&ev.scene.find_part("c_outer")!!.mesh).bounds.size();

			test::gt(ext_y.y, ext_y.x);
			test::eq_approx(ext_y.y, 2.0, delta: 1e-6);
			test::gt(ext_x.x, ext_x.y);
			test::eq_approx(ext_x.x, 2.0, delta: 1e-6);
			test::gt(ext_z.z, ext_z.y);
			test::eq_approx(ext_z.z, 2.0, delta: 1e-6);
			test::gt(ext_outer.x, ext_outer.y);
			test::eq_approx(ext_outer.x, 2.0, delta: 1e-6);

			test::eq(ev.scene.animations.len(), (sz)1);
			mesh::AnimClip* clip = ev.scene.animations.get_ref(0);
			Vec4f q_neg = clip.sample_node("spin_neg", 0.5f).rotation;
			Vec4f q_pos = clip.sample_node("spin_pos", 0.5f).rotation;
			Vec4f q_want_neg = mesh::euler_deg_to_quat({ 0, -90, 0 });
			Vec4f q_want_pos = mesh::euler_deg_to_quat({ 0, 90, 0 });
			test::eq_approx(math::abs(q_neg.dot(q_want_neg)), 1.0f, delta: 1e-4f);
			test::eq_approx(math::abs(q_pos.dot(q_want_pos)), 1.0f, delta: 1e-4f);
			test::lt(math::abs(q_neg.dot(q_pos)), 0.1f);
		}
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_issue3_material_world_uv_and_cwd_independent_std_import()
{
	String out_wuv = "/tmp/kiln_issue3_world_uv.glb";
	String out_grp = "/tmp/kiln_issue3_world_uv_group.glb";
	defer (void)file::delete(out_wuv);
	defer (void)file::delete(out_grp);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		// 1. Per-material world_uv and auto_uv scale final world meters in unbaked GLB.
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			lang::EvalResult res = ev.eval(
				"material brick = pbr(color=\"#aa5544\", rough=0.8, world_uv=10.0)\n"
				"b_brick = box(2, 2, 2) | scale(0.1) | mat(brick)\n"
			);
			assert(res.ok, "world_uv eval failed: %s", res.error);
			res.free();

			GlbExportStats st = glb::export_glb(&ev.scene, out_wuv)!!;
			test::gt(st.bytes, (sz)0);

			GltfStream stream = gltf::open(out_wuv, &tracker)!!;
			defer stream.close();
			stream.load_all_buffers()!!;

			gltf::Mesh* gm_brick = kiln_issue3_ergonomics_helpers::find_gltf_mesh(&stream.gltf, "b_brick");
			assert(gm_brick != null, "Expected b_brick in GLB");

			float bu;
			float bv;
			kiln_issue3_ergonomics_helpers::measure_prim_uv_span(&stream, gm_brick.primitives[0], &bu, &bv);
			test::eq_approx(bu, 2.0f, delta: 1e-4f);
			test::eq_approx(bv, 2.0f, delta: 1e-4f);
		}
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			lang::EvalResult res = ev.eval(
				"material tile2 = pbr(color=\"#557799\", rough=0.6, auto_uv=(4.0, 2.0))\n"
				"b_tile2 = box(2, 2, 2) | scale(0.1) | mat(tile2)\n"
			);
			assert(res.ok, "auto_uv eval failed: %s", res.error);
			res.free();

			GlbExportStats st = glb::export_glb(&ev.scene, out_wuv)!!;
			test::gt(st.bytes, (sz)0);

			GltfStream stream = gltf::open(out_wuv, &tracker)!!;
			defer stream.close();
			stream.load_all_buffers()!!;

			gltf::Mesh* gm_tile2 = kiln_issue3_ergonomics_helpers::find_gltf_mesh(&stream.gltf, "b_tile2");
			assert(gm_tile2 != null, "Expected b_tile2 in GLB");

			float tu;
			float tv;
			kiln_issue3_ergonomics_helpers::measure_prim_uv_span(&stream, gm_tile2.primitives[0], &tu, &tv);
			test::eq_approx(tu, 0.8f, delta: 1e-4f);
			test::eq_approx(tv, 0.4f, delta: 1e-4f);
		}

		// 2. Scaled group(...) | scale(0.1) with world_uv=5.0 AND procedural tileable world_uv=5.0 via bake_scene.
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			lang::EvalResult res = ev.eval(
				"material wuv_grp = pbr(color=\"#aa5544\", rough=0.8, world_uv=5.0)\n"
				"_leaf = box(2, 2, 2) | mat(wuv_grp)\n"
				"scaled_grp = group(leaf=_leaf) | scale(0.1)\n"
			);
			assert(res.ok, "Scaled group world_uv eval failed: %s", res.error);
			res.free();

			GlbExportStats st = glb::export_glb(&ev.scene, out_grp)!!;
			test::gt(st.bytes, (sz)0);

			GltfStream stream = gltf::open(out_grp, &tracker)!!;
			defer stream.close();
			stream.load_all_buffers()!!;

			gltf::Mesh* gm_leaf = kiln_issue3_ergonomics_helpers::find_gltf_mesh(&stream.gltf, "leaf");
			assert(gm_leaf != null, "Expected group child leaf mesh in GLB");
			float lu;
			float lv;
			kiln_issue3_ergonomics_helpers::measure_prim_uv_span(&stream, gm_leaf.primitives[0], &lu, &lv);
			test::eq_approx(lu, 1.0f, delta: 1e-4f);
			test::eq_approx(lv, 1.0f, delta: 1e-4f);

			tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
				.bake = { .res = 32, .disable_ao = true, .threads = 1 },
				.synth = { .threads = 1 },
				.skip_flat_materials = true,
			}, null, &tracker)!!;
			defer baked.free();

			tex::BakedGroup* bg = baked.find_group("scaled_grp")!!;
			test::eq(bg.children.len(), (sz)1);
			sz leaf_idx = bg.children[0].part_idx;
			tex::BakedPart* bp_leaf = baked.parts.get_ref(leaf_idx);
			float gmin_u = 1e30f;
			float gmax_u = -1e30f;
			float gmin_v = 1e30f;
			float gmax_v = -1e30f;
			foreach (uv : bp_leaf.tri.uvs)
			{
				if (uv.x < gmin_u) gmin_u = uv.x;
				if (uv.x > gmax_u) gmax_u = uv.x;
				if (uv.y < gmin_v) gmin_v = uv.y;
				if (uv.y > gmax_v) gmax_v = uv.y;
			}
			test::eq_approx((double)(gmax_u - gmin_u), 1.0, delta: 1e-4);
			test::eq_approx((double)(gmax_v - gmin_v), 1.0, delta: 1e-4);
		}
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();

			lang::EvalResult res = ev.eval(
				"material wuv_proc = pbr("
				"color=fbm(4, 2) | gradient([(0.0, \"#334455\"), (1.0, \"#aaccee\")]), "
				"rough=0.6, tileable=true, world_uv=5.0)\n"
				"proc_box = box(2, 2, 2) | scale(0.1) | mat(wuv_proc)\n"
			);
			assert(res.ok, "Procedural tileable world_uv eval failed: %s", res.error);
			res.free();

			tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, {
				.bake = { .res = 32, .disable_ao = true, .threads = 1 },
				.synth = { .threads = 1 },
				.skip_flat_materials = true,
			}, null, &tracker)!!;
			defer baked.free();

			tex::BakedPart* bp_proc = baked.find_part("proc_box")!!;
			float pmin_u = 1e30f;
			float pmax_u = -1e30f;
			float pmin_v = 1e30f;
			float pmax_v = -1e30f;
			foreach (uv : bp_proc.tri.uvs)
			{
				if (uv.x < pmin_u) pmin_u = uv.x;
				if (uv.x > pmax_u) pmax_u = uv.x;
				if (uv.y < pmin_v) pmin_v = uv.y;
				if (uv.y > pmax_v) pmax_v = uv.y;
			}
			test::eq_approx((double)(pmax_u - pmin_u), 1.0, delta: 1e-4);
			test::eq_approx((double)(pmax_v - pmin_v), 1.0, delta: 1e-4);
		}

		// 3. CWD-independent std/ import resolution via exe_dir.
		{
			lang::Evaluator ev;
			ev.init(&tracker);
			defer ev.free();
			assert(ev.exe_dir.len > 0, "Expected Evaluator.init() to auto-populate exe_dir");

			ev.set_base_dir("/tmp");
			lang::EvalResult res_base = ev.eval(
				"import \"std/arch.kiln\"\n"
				"p = plank()\n"
			);
			assert(res_base.ok, "std/ import with base_dir=/tmp failed: %s", res_base.error);
			res_base.free();
			test::gt(ev.scene.find_part("p")!!.mesh.faces.len(), (sz)0);

			String orig_cwd = ((String)path::tcwd()!!).copy(&tracker);
			defer alloc::free(&tracker, orig_cwd);
			if (file::is_dir("std"))
			{
				path::chdir("/tmp")!!;
				defer (void)path::chdir(orig_cwd);

				lang::Evaluator ev_syn;
				ev_syn.init(&tracker);
				defer ev_syn.free();
				ev_syn.set_base_dir("/tmp");
				@pool()
				{
					ev_syn.set_exe_dir(string::tformat("%s/build/release", orig_cwd));
				};

				lang::EvalResult res_syn = ev_syn.eval(
					"import \"std/arch.kiln\"\n"
					"p2 = plank()\n"
				);
				assert(res_syn.ok, "std/ import via synthetic exe_dir from /tmp CWD failed: %s", res_syn.error);
				res_syn.free();
				test::gt(ev_syn.scene.find_part("p2")!!.mesh.faces.len(), (sz)0);
			}
		}
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_issue3_new_base_primitives_and_torus_arc()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"t_full = torus(1.0, 0.2, segs=32, minor_segs=8, arc=360)\n"
			"t_180  = torus(1.0, 0.2, segs=16, minor_segs=8, arc=180)\n"
			"t_90   = torus(1.0, 0.2, segs=12, minor_segs=8, arc=90, phase=45)\n"
			"a_def  = arch(r=0.8, width=0.25, depth=0.4, segs=16)\n"
			"a_120  = arch(r=0.8, width=0.25, depth=0.4, segs=12, arc=120)\n"
			"a_x    = arch(r=0.8, width=0.25, depth=0.4, segs=12, axis=x)\n"
			"a_y    = arch(r=0.8, width=0.25, depth=0.4, segs=12, axis=y)\n"
			"w1     = wedge(2.0, 1.0, 3.0)\n"
			"p3     = prism(0.5, 2.0, sides=3)\n"
			"p6x    = prism(0.5, 2.0, sides=6, axis=x)\n"
			"g1     = gable(span=4.0, rise=2.0, thick=0.5)\n"
			"bm_diag = beam_between((0, 0, 0), (3, 4, 0), 0.1, 0.2)\n"
			"bm_vert = beam_between((0, 0, 0), (0, 2, 0), 0.1, 0.1)\n"
			"bm_ext  = beam_between((0, 0, 0), (0, 2, 0), 0.1, 0.1, extend=0.1)\n"
			"bm_rnd  = beam_between((0, 0, 0), (2, 0, 0), 0.2, 0.2, round=true)\n"
			"bm_s12  = beam_between((0, 0, 0), (0, 2, 0), 0.2, 0.2, segs=12)\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "Base primitives eval failed: %s", res.error);
		res.free();

		String[*] all_parts = {
			"t_full", "t_180", "t_90",
			"a_def", "a_120", "a_x", "a_y",
			"w1", "p3", "p6x", "g1",
			"bm_diag", "bm_vert", "bm_ext", "bm_rnd", "bm_s12",
		};
		foreach (pname : all_parts)
		{
			kiln_issue3_ergonomics_helpers::assert_watertight_part(&ev.scene, pname, "base_prim");
		}

		// Torus arc volume and genus checks.
		MeshInvariants inv_full = mesh::check_invariants(&ev.scene.find_part("t_full")!!.mesh);
		MeshInvariants inv_180 = mesh::check_invariants(&ev.scene.find_part("t_180")!!.mesh);
		MeshInvariants inv_90 = mesh::check_invariants(&ev.scene.find_part("t_90")!!.mesh);
		test::gt(inv_180.volume, 0.0);
		test::eq_approx(inv_180.volume, inv_full.volume * 0.5, delta: 1e-6);
		test::eq(inv_180.genus, 0);
		test::eq(inv_90.genus, 0);
		test::gt(inv_90.volume, 0.0);

		// Arch bounds along canonical Z axis: springing at y = 0, crown at y = r + width = 1.05.
		MeshInvariants inv_arch = mesh::check_invariants(&ev.scene.find_part("a_def")!!.mesh);
		test::eq_approx(inv_arch.bounds.min.y, 0.0, delta: 1e-9);
		test::eq_approx(inv_arch.bounds.max.y, 1.05, delta: 1e-9);

		// Wedge exact volume: 0.5 * 2 * 1 * 3 = 3.0.
		MeshInvariants inv_wedge = mesh::check_invariants(&ev.scene.find_part("w1")!!.mesh);
		test::eq_approx(inv_wedge.volume, 3.0, delta: 1e-9);

		// Prism flat-shaded in prim_prism() and axis orientation via .kiln eval.
		{
			PolyMesh raw_p3 = mesh::prim_prism(0.5, 2.0, 3, Y, &tracker)!!;
			defer raw_p3.free();
			test::eq(raw_p3.smooth_shading, false);

			PolyMesh raw_p6x = mesh::prim_prism(0.5, 2.0, 6, X, &tracker)!!;
			defer raw_p6x.free();
			test::eq(raw_p6x.smooth_shading, false);
		}
		mesh::PolyMesh* m_p3 = &ev.scene.find_part("p3")!!.mesh;
		mesh::PolyMesh* m_p6x = &ev.scene.find_part("p6x")!!.mesh;
		test::eq(m_p3.faces.len(), (sz)5);
		test::eq(m_p6x.faces.len(), (sz)8);
		test::eq_approx(mesh::check_invariants(m_p6x).bounds.size().x, 2.0, delta: 1e-9);

		// Gable base at y = 0, ridge at y = 2.0, exact volume 0.5 * 4 * 2 * 0.5 = 2.0.
		MeshInvariants inv_gable = mesh::check_invariants(&ev.scene.find_part("g1")!!.mesh);
		test::eq_approx(inv_gable.bounds.min.y, 0.0, delta: 1e-9);
		test::eq_approx(inv_gable.bounds.max.y, 2.0, delta: 1e-9);
		test::eq_approx(inv_gable.volume, 2.0, delta: 1e-9);

		// beam_between exact volumes, vertical gimbal-lock safety, extend, and cylindrical segs.
		MeshInvariants inv_bdiag = mesh::check_invariants(&ev.scene.find_part("bm_diag")!!.mesh);
		test::eq_approx(inv_bdiag.volume, 0.1, delta: 1e-9);
		MeshInvariants inv_bvert = mesh::check_invariants(&ev.scene.find_part("bm_vert")!!.mesh);
		test::eq_approx(inv_bvert.volume, 0.02, delta: 1e-9);
		test::eq_approx(inv_bvert.bounds.size().y, 2.0, delta: 1e-9);
		MeshInvariants inv_bext = mesh::check_invariants(&ev.scene.find_part("bm_ext")!!.mesh);
		test::eq_approx(inv_bext.bounds.size().y, 2.2, delta: 1e-9);
		test::eq_approx(inv_bext.volume, 0.022, delta: 1e-9);
		test::eq(ev.scene.find_part("bm_rnd")!!.mesh.faces.len(), (sz)14);
		test::eq(ev.scene.find_part("bm_s12")!!.mesh.faces.len(), (sz)14);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_issue3_std_arch_and_hardware_helpers()
{
	String out_std_glb = "/tmp/kiln_issue3_std_helpers.glb";
	defer (void)file::delete(out_std_glb);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"import \"std/arch.kiln\"\n"
			"import \"std/hardware.kiln\"\n"
			"p_roof_gable    = roof_gable()                       | move(-15, 0, 0)\n"
			"p_roof_hip      = roof_hip()                         | move(-10, 0, 0)\n"
			"p_roof_pyramid  = roof_pyramid()                     | move(-5, 0, 0)\n"
			"p_shingle       = shingle_slope()                    | move(0, 0, 0)\n"
			"p_dormer        = dormer()                           | move(5, 0, 0)\n"
			"p_chimney1      = chimney()                          | move(10, 0, 0)\n"
			"p_chimney2      = chimney(flues=2)                   | move(12, 0, 0)\n"
			"p_hood_on       = porch_hood()                       | move(15, 0, 0)\n"
			"p_hood_off      = porch_hood(brackets=false)         | move(18, 0, 0)\n"
			"p_frame_rect    = frame_rect()                       | move(-15, 0, 8)\n"
			"p_ht_x          = half_timber_bay(brace=\"x\")         | move(-12, 0, 8)\n"
			"p_ht_k          = half_timber_bay(brace=\"k\")         | move(-9, 0, 8)\n"
			"p_ht_slash      = half_timber_bay(brace=\"slash\")     | move(-6, 0, 8)\n"
			"p_ht_backslash  = half_timber_bay(brace=\"backslash\") | move(-3, 0, 8)\n"
			"p_ht_studs      = half_timber_bay(brace=\"studs\")     | move(0, 0, 8)\n"
			"p_ht_none       = half_timber_bay(brace=\"none\")      | move(3, 0, 8)\n"
			"p_fence_picket  = fence(style=\"picket\")              | move(7, 0, 8)\n"
			"p_fence_rail    = fence(style=\"rail\")                | move(11, 0, 8)\n"
			"p_wall_flat     = stone_wall(steps=0)                | move(15, 0, 8)\n"
			"p_wall_step     = stone_wall(steps=3)                | move(19, 0, 8)\n"
			"p_strata        = strata_slab()                      | move(0, 0, 16)\n"
			"p_gear_bore     = gear(axis=x, bore_r=0.05)          | move(-4, 1, -6)\n"
			"p_gear_solid    = gear(bore_r=0)                     | move(-2, 1, -6)\n"
			"p_ticks         = radial_ticks()                     | move(0, 1, -6)\n"
			"p_clock         = clock_dial()                       | move(2, 1, -6)\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "std/arch & std/hardware eval failed: %s", res.error);
		res.free();

		String[*] parts = {
			"p_roof_gable", "p_roof_hip", "p_roof_pyramid", "p_shingle",
			"p_dormer", "p_chimney1", "p_chimney2", "p_hood_on", "p_hood_off",
			"p_frame_rect", "p_ht_x", "p_ht_k", "p_ht_slash", "p_ht_backslash",
			"p_ht_studs", "p_ht_none", "p_fence_picket", "p_fence_rail",
			"p_wall_flat", "p_wall_step", "p_strata",
			"p_gear_bore", "p_gear_solid", "p_ticks", "p_clock",
		};
		foreach (pname : parts)
		{
			kiln_issue3_ergonomics_helpers::assert_watertight_part(&ev.scene, pname, "std_helper");
		}

		GlbExportStats st = glb::export_glb(&ev.scene, out_std_glb)!!;
		test::gt(st.bytes, (sz)0);
		test::eq(st.meshes, (sz)parts.len);

		GltfStream stream = gltf::open(out_std_glb, &tracker)!!;
		defer stream.close();
		test::eq(stream.gltf.meshes.len(), (sz)parts.len);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_issue4_clock_dial_region_tags()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"import \"std/hardware.kiln\"\n"
			"material m_bezel = pbr(color=\"#d4a84f\", rough=0.25, metal=0.95)\n"
			"material m_face  = pbr(color=\"#f0ead8\", rough=0.75)\n"
			"material m_ticks = pbr(color=\"#222222\", rough=0.50)\n"
			"material m_hands = pbr(color=\"#111111\", rough=0.35, metal=0.80)\n"
			"material m_pin   = pbr(color=\"#aa3322\", rough=0.30, metal=0.90)\n"
			"clock = clock_dial()\n"
			"  | mat(m_bezel, faces=by_tag(\"bezel\"))\n"
			"  | mat(m_face, faces=by_tag(\"dial_face\"))\n"
			"  | mat(m_ticks, faces=by_tag(\"ticks\"))\n"
			"  | mat(m_hands, faces=by_tag(\"hands\"))\n"
			"  | mat(m_pin, faces=by_tag(\"pin\"))\n";

		lang::EvalResult res = ev.eval(script);
		assert(res.ok, "clock_dial region tags eval failed: %s", res.error);
		test::eq(res.warnings.len(), (sz)0);
		res.free();

		kiln_issue3_ergonomics_helpers::assert_watertight_part(&ev.scene, "clock", "clock_dial_tags");

		mesh::PolyMesh* m = &ev.scene.find_part("clock")!!.mesh;
		mesh::MatId id_bezel = ev.scene.find_material("m_bezel")!!;
		mesh::MatId id_face = ev.scene.find_material("m_face")!!;
		mesh::MatId id_ticks = ev.scene.find_material("m_ticks")!!;
		mesh::MatId id_hands = ev.scene.find_material("m_hands")!!;
		mesh::MatId id_pin = ev.scene.find_material("m_pin")!!;

		sz c_bezel = 0;
		sz c_face = 0;
		sz c_ticks = 0;
		sz c_hands = 0;
		sz c_pin = 0;
		sz c_other = 0;
		foreach (&f : m.faces)
		{
			if (f.material == id_bezel) { c_bezel++; }
			else if (f.material == id_face) { c_face++; }
			else if (f.material == id_ticks) { c_ticks++; }
			else if (f.material == id_hands) { c_hands++; }
			else if (f.material == id_pin) { c_pin++; }
			else { c_other++; }
		}
		test::eq(c_face, (sz)1);
		test::gt(c_bezel, (sz)0);
		test::eq(c_ticks, (sz)(12 * 6));
		test::eq(c_hands, (sz)(2 * 6));
		test::gt(c_pin, (sz)0);
		test::eq(c_other, (sz)0);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
