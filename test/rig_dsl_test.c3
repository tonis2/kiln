module kiln_rig_dsl_test @test;

import gltf;
import image;
import kiln::glb;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::preview;
import kiln::server;
import kiln::tex;
import rig;
import std::core::test;
import std::io::file;
import std::math;

macro bool @contains_str(String haystack, String needle)
{
	return @ok(haystack.index_of(needle));
}

fn void test_rig_skeleton_sort_mirror_and_validation()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	// Out-of-order parent references plus _L -> _R mirroring and skin_tree 4/5-tuple compatibility.
	String script =
		"rig = skeleton([\n"
		"  (\"forearm_L\", (0.5, 1.0, 0.0), \"upper_arm_L\"),\n"
		"  (\"upper_arm_L\", (0.2, 1.0, 0.0), 0.05, \"hips\", \"arm\"),\n"
		"  (\"hips\", (0.0, 0.9, 0.0), \"\")\n"
		"], mirror_x=true, limits=\"auto\")\n";

	EvalResult res = ev.eval(script);
	defer res.free();
	test::@check(res.ok, res.error);

	SceneNamedSkeleton* nsk = ev.scene.find_skeleton("rig")!!;
	test::eq(nsk.skeleton.joints.len(), (sz)5);

	// Verify topological order (every parent index strictly precedes its child).
	foreach (i, &j : nsk.skeleton.joints)
	{
		if (j.parent >= 0) test::lt((sz)j.parent, i);
	}

	sz idx_arm_r = nsk.skeleton.find_joint("upper_arm_R")!!;
	sz idx_farm_r = nsk.skeleton.find_joint("forearm_R")!!;
	sz idx_hips = nsk.skeleton.find_joint("hips")!!;
	test::eq_approx(nsk.skeleton.joints[idx_arm_r].position.x, -0.2, delta: 1e-5);
	test::eq_approx(nsk.skeleton.joints[idx_farm_r].position.x, -0.5, delta: 1e-5);
	test::eq(nsk.skeleton.joints[idx_arm_r].parent, (int)idx_hips);
	test::eq(nsk.skeleton.joints[idx_farm_r].parent, (int)idx_arm_r);
	test::@check(nsk.skeleton.has_constrained_limits());

	// Cycles and unknown parents must fail cleanly.
	EvalResult cyc = ev.eval("bad_cyc = skeleton([(\"a\", (0,0,0), \"b\"), (\"b\", (0,1,0), \"a\")])");
	defer cyc.free();
	test::@check(!cyc.ok);

	EvalResult unk = ev.eval("bad_unk = skeleton([(\"a\", (0,0,0), \"missing\")])");
	defer unk.free();
	test::@check(!unk.ok);
}

fn void test_rig_skin_geodesic_pin_seam_and_transfer()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"rig = skeleton([\n"
		"  (\"hips\", (0.0, 0.90, 0.0), \"\"),\n"
		"  (\"leg_L\", (0.14, 0.45, 0.0), \"hips\"),\n"
		"  (\"foot_L\", (0.14, 0.05, 0.0), \"leg_L\"),\n"
		"  (\"leg_R\", (-0.14, 0.45, 0.0), \"hips\"),\n"
		"  (\"foot_R\", (-0.14, 0.05, 0.0), \"leg_R\"),\n"
		"  (\"head\", (0.0, 1.30, 0.0), \"hips\")\n"
		"])\n"
		"_leg_l = box(0.18, 0.80, 0.18) | move((0.14, 0.40, 0.0)) | tag(\"leg_tag_l\")\n"
		"_leg_r = box(0.18, 0.80, 0.18) | move((-0.14, 0.40, 0.0)) | tag(\"leg_tag_r\")\n"
		"_pelvis = box(0.46, 0.20, 0.20) | move((0.0, 0.90, 0.0))\n"
		"_eye = sphere(0.06, segs=8, rings=6) | move((0.04, 1.28, 0.10)) | tag(\"eye_iris\")\n"
		"_raw_body = merge([_leg_l, _leg_r, _pelvis, _eye])\n"
		"body = _raw_body | skin(rig, mode=\"geodesic\", voxel_res=24, pin=[(\"eye*\", \"head\")])\n"
		"_geo_body = _raw_body | skin(rig, mode=\"geometric\")\n"
		"boot = _leg_l | scale((1.05, 1.0, 1.05)) | move((-0.007, 0.0, 0.0)) | transfer_weights(body, smooth=1)\n";

	EvalResult res = ev.eval(script);
	defer res.free();
	test::@check(res.ok, res.error);

	ScenePart* body = ev.scene.find_part("body")!!;
	ScenePart* boot = ev.scene.find_part("boot")!!;
	SceneNamedSkeleton* nsk = ev.scene.find_skeleton("rig")!!;
	test::@check(body.mesh.has_skin());
	test::@check(boot.mesh.has_skin());
	test::eq(body.mesh.skin_skeleton, "rig");
	test::eq(boot.mesh.skin_skeleton, "rig");

	sz j_head = nsk.skeleton.find_joint("head")!!;
	sz j_leg_l = nsk.skeleton.find_joint("leg_L")!!;
	sz j_foot_l = nsk.skeleton.find_joint("foot_L")!!;
	sz j_leg_r = nsk.skeleton.find_joint("leg_R")!!;
	sz j_foot_r = nsk.skeleton.find_joint("foot_R")!!;

	// Verify pinned eye vertices ride head 100%, and left lower leg has zero right-leg bleed.
	sz checked_eye = 0;
	sz checked_left_low = 0;
	foreach (fi, f : body.mesh.faces)
	{
		String rname = body.mesh.region_name(f.region_id);
		if (rname == "eye_iris")
		{
			for (sz k = 0; k < f.count; k++)
			{
				SkinInfluence inf = body.mesh.skin[body.mesh.face_verts[f.start + k]];
				float head_w = 0.0f;
				for (sz s = 0; s < 4; s++)
				{
					if ((sz)inf.joints[s] == j_head) head_w += inf.weights[s];
				}
				test::eq_approx((double)head_w, 1.0, delta: 1e-4);
				checked_eye++;
			}
		}
		if (rname == "leg_tag_l")
		{
			for (sz k = 0; k < f.count; k++)
			{
				uint vi = body.mesh.face_verts[f.start + k];
				if (body.mesh.verts[vi].y < 0.30)
				{
					SkinInfluence inf = body.mesh.skin[vi];
					float right_w = 0.0f;
					float left_w = 0.0f;
					for (sz s = 0; s < 4; s++)
					{
						if ((sz)inf.joints[s] == j_leg_r || (sz)inf.joints[s] == j_foot_r) right_w += inf.weights[s];
						if ((sz)inf.joints[s] == j_leg_l || (sz)inf.joints[s] == j_foot_l) left_w += inf.weights[s];
					}
					test::lt((double)right_w, 1e-4);
					test::gt((double)left_w, 0.5);
					checked_left_low++;
				}
			}
		}
	}
	test::gt(checked_eye, (sz)0);
	test::gt(checked_left_low, (sz)0);

	// Verify seam splits in triangulate() carry identical SkinInfluence for shared source verts.
	mesh::TriMesh tri = body.mesh.triangulate(mem);
	defer tri.free();
	test::@check(tri.has_skin());
	foreach (i, inf : tri.skin)
	{
		float sum = inf.weights[0] + inf.weights[1] + inf.weights[2] + inf.weights[3];
		test::eq_approx((double)sum, 1.0, delta: 1e-4);
		Vec3f p = tri.positions[i];
		for (sz j = i + 1; j < tri.positions.len(); j++)
		{
			if ((tri.positions[j] - p).length_sq() < 1e-10f)
			{
				SkinInfluence other = tri.skin[j];
				for (sz s = 0; s < 4; s++)
				{
					test::eq(inf.joints[s], other.joints[s]);
					test::eq_approx((double)inf.weights[s], (double)other.weights[s], delta: 1e-6);
				}
				break;
			}
		}
	}

	// Verify transferred boot weights are normalized.
	foreach (inf : boot.mesh.skin)
	{
		float sum = inf.weights[0] + inf.weights[1] + inf.weights[2] + inf.weights[3];
		test::eq_approx((double)sum, 1.0, delta: 1e-4);
	}
}

fn void test_rig_humanoid_skeleton_and_glb_roundtrip()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"material skin_mat = pbr(color=\"#e0b598\", rough=0.72)\n"
		"material vest_mat = pbr(color=\"#2e5468\", rough=0.84)\n"
		"_body = humanoid_base(height=1.60, pose=\"tpose\", muscle_tone=0.0, subdivs=0)\n"
		"rig = humanoid_skeleton(_body, fingers=false, limits=\"auto\")\n"
		"  | joint_limits(\"forearm_L\", x=(-5, 130), lock_z=0, mirror_x=true)\n"
		"  | anim(\"forearm_L\", sway(axis=x, angle=25, duration=1.0), clip=\"wave\")\n"
		"body = _body | skin(rig, mode=\"geodesic\", voxel_res=24, pin=[(\"eye*\", \"head\")]) | mat(skin_mat)\n"
		"vest = _body | extract(by_tag(\"chest\"), offset=0.01, thickness=0.004, solid=true) | transfer_weights(body, smooth=1) | mat(vest_mat)\n";

	EvalResult res = ev.eval(script);
	defer res.free();
	test::@check(res.ok, res.error);

	SceneNamedSkeleton* nsk = ev.scene.find_skeleton("rig")!!;
	test::@check(nsk.skeleton.joints.len() >= 15);
	test::@check(@ok(nsk.skeleton.find_joint("upper_arm_L")));
	test::@check(@ok(nsk.skeleton.find_joint("upper_arm_R")));
	test::@check(nsk.skeleton.has_constrained_limits());

	// Verify lint reports zero errors on a clean rigged character.
	mesh::SceneLintReport clean_lint = mesh::lint_scene(&ev.scene, mesh::default_lint_options(), mem);
	defer clean_lint.free();
	foreach (&iss : clean_lint.issues)
	{
		test::@check(iss.severity != "error", iss.message);
	}

	// Verify inspect JSON & compact include skeleton metadata.
	String json = server::format_inspect_json(&ev.scene, "", true, mem);
	defer mem::free(json);
	test::@check(@contains_str(json, `"skinned":true`));
	test::@check(@contains_str(json, `"skin_skeleton":"rig"`));
	test::@check(@contains_str(json, `"skeletons":[`));
	test::@check(@contains_str(json, `"forearm_L"`));

	String compact = server::format_inspect_compact(&ev.scene, {}, true, mem);
	defer mem::free(compact);
	test::@check(@contains_str(compact, "skin=rig"));
	test::@check(@contains_str(compact, "skel rig"));

	// Export unbaked + quantized (skinned meshes must stay unquantized with identity TRS).
	String glb_path = "/tmp/kiln_rig_roundtrip.glb";
	defer (void)file::delete(glb_path);
	glb::GlbExportStats stats = glb::export_glb(&ev.scene, glb_path, { .quantize = true, .lods = 2 })!!;
	test::eq(stats.skins, (sz)1);
	test::eq(stats.joints, nsk.skeleton.joints.len());

	GltfStream stream = gltf::open(glb_path)!!;
	defer stream.close();
	stream.load_all_buffers()!!;

	test::eq(stream.gltf.skins.len(), (sz)1);
	test::gt(stream.gltf.physics_joints.len(), (sz)0);
	test::gt(stream.gltf.animations.len(), (sz)0);

	gltf::Skin skin = stream.gltf.skins[0];
	test::eq(skin.joints.len(), nsk.skeleton.joints.len());
	gltf::Accessor ibm_acc = stream.gltf.accessors[skin.inverseBindAccessor];
	test::eq(ibm_acc.count, (uint)nsk.skeleton.joints.len());

	sz skinned_nodes = 0;
	foreach (&node : stream.gltf.nodes)
	{
		if (node.skin < 0) continue;
		test::eq(node.skin, 0);
		test::eq_approx((double)node.translation.x, 0.0, delta: 1e-6);
		test::eq_approx((double)node.translation.y, 0.0, delta: 1e-6);
		test::eq_approx((double)node.translation.z, 0.0, delta: 1e-6);
		test::eq_approx((double)node.scale.x, 1.0, delta: 1e-6);
		test::eq_approx((double)node.scale.y, 1.0, delta: 1e-6);
		test::eq_approx((double)node.scale.z, 1.0, delta: 1e-6);
		skinned_nodes++;

		gltf::Mesh gmesh = stream.gltf.meshes[node.mesh];
		foreach (&prim : gmesh.primitives)
		{
			gltf::Accessor j_acc = stream.gltf.accessors[prim.attributes["JOINTS_0"]!!];
			gltf::Accessor w_acc = stream.gltf.accessors[prim.attributes["WEIGHTS_0"]!!];
			test::eq(j_acc.count, w_acc.count);
			test::gt(w_acc.count, 0u);
			// Verify weights sum to 1.0 on sampled vertices.
			for (sz vi = 0; vi < (sz)w_acc.count; vi++)
			{
				Vec4 w = stream.read_vec4(w_acc, vi);
				test::eq_approx((double)(w.x + w.y + w.z + w.w), 1.0, delta: 1e-3);
			}
		}
	}
	// Expect body_LOD0, body_LOD1, vest_LOD0, vest_LOD1 all sharing skin 0.
	test::eq(skinned_nodes, (sz)4);

	// Verify animation targets forearm_L joint node with unit quaternions.
	gltf::Node forearm_node = stream.gltf.find_node("forearm_L")!!;
	bool found_forearm_ch = false;
	foreach (&anim : stream.gltf.animations)
	{
		foreach (&ch : anim.channels)
		{
			if (ch.target.node == forearm_node.index && ch.target.path == gltf::AnimationProperty.ROTATION)
			{
				found_forearm_ch = true;
				gltf::AnimationSampler samp = anim.samplers[ch.sampler];
				gltf::Accessor out_acc = stream.gltf.accessors[samp.output];
				test::gt(out_acc.count, 0u);
				bool is_cubic = samp.interpolation == gltf::Interpolation.CUBICSPLINE;
				sz stride = is_cubic ? 3 : 1;
				sz offset = is_cubic ? 1 : 0;
				for (sz ki = offset; ki < (sz)out_acc.count; ki += stride)
				{
					Vec4 q = stream.read_vec4(out_acc, ki);
					double qlen = math::sqrt((double)(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w));
					test::eq_approx(qlen, 1.0, delta: 1e-3);
				}
			}
		}
	}
	test::@check(found_forearm_ch);

	// Also verify baked PBR export keeps skinning intact.
	tex::SceneBakeOptions bopts = { .bake = { .res = 64 }, .lods = 2 };
	tex::BakedScene baked = tex::bake_scene(&ev.scene, &ev.tex_programs, bopts, &ev.bake_cache, mem)!!;
	defer baked.free();
	String baked_path = "/tmp/kiln_rig_baked.glb";
	defer (void)file::delete(baked_path);
	glb::GlbExportStats bstats = glb::export_glb(&ev.scene, baked_path, { .baked = &baked, .lods = 2 })!!;
	test::eq(bstats.skins, (sz)1);
	GltfStream bstream = gltf::open(baked_path)!!;
	defer bstream.close();
	test::eq(bstream.gltf.skins.len(), (sz)1);
	test::gt(bstream.gltf.physics_joints.len(), (sz)0);
}

fn void test_rig_preview_lbs_and_weight_channel()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String rest_script =
		"rig = skeleton([\n"
		"  (\"root\", (0.0, 0.0, 0.0), \"\"),\n"
		"  (\"mid\", (0.0, 0.5, 0.0), \"root\"),\n"
		"  (\"tip\", (0.0, 1.0, 0.0), \"mid\")\n"
		"])\n"
		"arm = cyl(0.10, 1.0, segs=12) | move((0.0, 0.5, 0.0)) | skin(rig, mode=\"geometric\")\n";
	EvalResult r1 = ev.eval(rest_script);
	defer r1.free();
	test::@check(r1.ok, r1.error);

	image::Image img_rest = preview::render_scene_image(&ev.scene, { .view = FRONT, .width = 128, .height = 128, .channel = SHADED }, mem)!!;
	defer img_rest.free();

	EvalResult r2 = ev.eval("rig = rig | pose(\"mid\", rot=(0, 0, 75), clamp=false)");
	defer r2.free();
	test::@check(r2.ok, r2.error);

	image::Image img_posed = preview::render_scene_image(&ev.scene, { .view = FRONT, .width = 128, .height = 128, .channel = SHADED }, mem)!!;
	defer img_posed.free();

	sz diff_pixels = 0;
	for (sz i = 0; i < img_rest.pixels.len; i += 3)
	{
		if (math::abs((int)img_rest.pixels[i] - (int)img_posed.pixels[i]) > 8
			|| math::abs((int)img_rest.pixels[i + 1] - (int)img_posed.pixels[i + 1]) > 8
			|| math::abs((int)img_rest.pixels[i + 2] - (int)img_posed.pixels[i + 2]) > 8)
		{
			diff_pixels++;
		}
	}
	test::gt(diff_pixels, (sz)50);

	// Verify WEIGHTS channel and show_skeleton overlay render cleanly and differ from SHADED.
	test::eq(preview::parse_channel("weights")!!, preview::PreviewChannel.WEIGHTS);
	image::Image img_w = preview::render_scene_image(&ev.scene, { .view = FRONT, .width = 128, .height = 128, .channel = WEIGHTS, .show_skeleton = true }, mem)!!;
	defer img_w.free();
	sz w_diff = 0;
	for (sz i = 0; i < img_w.pixels.len; i += 3)
	{
		if (math::abs((int)img_w.pixels[i] - (int)img_posed.pixels[i]) > 8
			|| math::abs((int)img_w.pixels[i + 1] - (int)img_posed.pixels[i + 1]) > 8
			|| math::abs((int)img_w.pixels[i + 2] - (int)img_posed.pixels[i + 2]) > 8)
		{
			w_diff++;
		}
	}
	test::gt(w_diff, (sz)50);
}

fn void test_rig_lint_diagnostics()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"rig = skeleton([\n"
		"  (\"hips\", (0.0, 0.5, 0.0), \"\"),\n"
		"  (\"far_bone\", (5.0, 0.5, 0.0), \"hips\")\n"
		"])\n"
		"hero = box(0.4, 1.0, 0.4) | move((0.0, 0.5, 0.0)) | skin(rig, mode=\"geometric\")\n"
		"prop = box(0.2, 0.2, 0.2) | move((0.5, 0.1, 0.0))\n";
	EvalResult res = ev.eval(script);
	defer res.free();
	test::@check(res.ok, res.error);

	mesh::SceneLintReport r1 = mesh::lint_scene(&ev.scene, mesh::default_lint_options(), mem);
	defer r1.free();
	bool saw_outside = false;
	bool saw_sibling = false;
	foreach (&iss : r1.issues)
	{
		if (iss.code == "SKIN_JOINT_OUTSIDE_BOUNDS") saw_outside = true;
		if (iss.code == "SKIN_UNSKINNED_SIBLING" && iss.part == "prop") saw_sibling = true;
	}
	test::@check(saw_outside);
	test::@check(saw_sibling);

	// Remove skeleton -> SKIN_MISSING_SKELETON error must trigger.
	test::@check(ev.scene.remove_skeleton("rig"));
	mesh::SceneLintReport r2 = mesh::lint_scene(&ev.scene, mesh::default_lint_options(), mem);
	defer r2.free();
	bool saw_missing = false;
	foreach (&iss : r2.issues)
	{
		if (iss.code == "SKIN_MISSING_SKELETON" && iss.severity == "error") saw_missing = true;
	}
	test::@check(saw_missing);
}

fn void test_rig_spec_topic_and_budget()
{
	String doc = lang::get_spec("rig");
	String fallback = lang::get_spec("__nonexistent_topic__");
	test::ne(doc, fallback);
	test::eq(doc, lang::get_spec("rigging"));
	test::eq(doc, lang::get_spec("skin"));
	test::eq(doc, lang::get_spec("skeleton"));
	test::lt(doc.len, (sz)3500);

	sz words = 0;
	bool in_word = false;
	foreach (ch : doc)
	{
		bool ws = ch == ' ' || ch == '\t' || ch == '\n' || ch == '\r';
		if (!ws && !in_word)
		{
			words++;
			in_word = true;
		}
		else if (ws)
		{
			in_word = false;
		}
	}
	test::gt(words, (sz)50);
	test::lt(words, (sz)450);

	test::@check(@contains_str(doc, "skeleton("));
	test::@check(@contains_str(doc, "humanoid_skeleton("));
	test::@check(@contains_str(doc, "joint_limits("));
	test::@check(@contains_str(doc, "pose("));
	test::@check(@contains_str(doc, "skin("));
	test::@check(@contains_str(doc, "transfer_weights("));
	test::@check(@contains_str(lang::get_spec("core"), "rig"));
	test::@check(@contains_str(fallback, "rig"));
}
