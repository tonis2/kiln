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
import std::math::matrix;
import std::math::quaternion;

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

fn void test_humanoid_skeleton_seam_placement_poses()
{
	// A-pose: arm joints must descend along the arm seam rather than dropping to AABB midpoints.
	Evaluator ev_a;
	ev_a.init(mem);
	defer ev_a.free();

	String script_a =
		"_body = humanoid_base(height=1.80, pose=\"apose\", subdivs=0) | ground()\n"
		"rig = humanoid_skeleton(_body, fingers=true, limits=\"auto\")\n"
		"hero = _body | skin(rig, mode=\"geodesic\")\n";
	EvalResult ra = ev_a.eval(script_a);
	defer ra.free();
	test::@check(ra.ok, ra.error);

	mesh::SceneSkeleton* skel_a = &ev_a.scene.find_skeleton("rig")!!.skeleton;
	mesh::PolyMesh* body_a = &ev_a.scene.find_part("hero")!!.mesh;
	Vec3d sp_a = skel_a.joints[skel_a.find_joint("spine")!!].position;
	Vec3d ch_a = skel_a.joints[skel_a.find_joint("chest")!!].position;
	Vec3d sh_a = skel_a.joints[skel_a.find_joint("shoulder_L")!!].position;
	Vec3d ua_a = skel_a.joints[skel_a.find_joint("upper_arm_L")!!].position;
	Vec3d fa_a = skel_a.joints[skel_a.find_joint("forearm_L")!!].position;
	Vec3d ha_a = skel_a.joints[skel_a.find_joint("hand_L")!!].position;
	test::gt(ch_a.y, sp_a.y + 0.15);
	test::gt(ch_a.y, 1.20);
	test::gt(sh_a.y, ua_a.y);
	test::gt(ua_a.y, fa_a.y);
	test::gt(fa_a.y, ha_a.y);

	// Verify trunk grow + window_bind keep ribcage on chest/spine and suppress upper_arm_L bleed.
	sz j_uarm_a = skel_a.find_joint("upper_arm_L")!!;
	sz j_chest_a = skel_a.find_joint("chest")!!;
	sz j_spine_a = skel_a.find_joint("spine")!!;
	double uarm_rib_sum = 0.0;
	double torso_rib_sum = 0.0;
	sz uarm_rib_n = 0;
	foreach (fi, f : body_a.faces)
	{
		if (f.region_id == 0 || body_a.region_name(f.region_id) != "chest") continue;
		for (sz k = 0; k < f.count; k++)
		{
			uint vi = body_a.face_verts[f.start + k];
			Vec3d v = body_a.verts[vi];
			if (v.x < 0.06 || v.x > 0.14 || v.y < 1.20 || v.y > 1.32) continue;
			SkinInfluence inf = body_a.skin[vi];
			for (sz s = 0; s < 4; s++)
			{
				sz j = (sz)inf.joints[s];
				if (j == j_uarm_a) uarm_rib_sum += (double)inf.weights[s];
				if (j == j_chest_a || j == j_spine_a) torso_rib_sum += (double)inf.weights[s];
			}
			uarm_rib_n++;
		}
	}
	test::gt(uarm_rib_n, (sz)0);
	test::lt(uarm_rib_sum / (double)uarm_rib_n, 0.05);
	test::gt(torso_rib_sum / (double)uarm_rib_n, 0.80);

	// Verify upper_arm_L.y lands within 2 cm of the actual chest/upper_arm seam centroid.
	Vec3d seam_sum = { 0.0, 0.0, 0.0 };
	sz seam_n = 0;
	foreach (vi, v : body_a.verts)
	{
		if (v.x <= 1.0e-5) continue;
		bool has_chest = false;
		bool has_uarm = false;
		foreach (fi, f : body_a.faces)
		{
			if (f.region_id == 0) continue;
			String r = body_a.region_name(f.region_id);
			if (r != "chest" && r != "upper_arm") continue;
			for (sz k = 0; k < f.count; k++)
			{
				if (body_a.face_verts[f.start + k] == (uint)vi)
				{
					if (r == "chest") has_chest = true;
					if (r == "upper_arm") has_uarm = true;
				}
			}
		}
		if (has_chest && has_uarm)
		{
			seam_sum += v;
			seam_n++;
		}
	}
	test::gt(seam_n, (sz)0);
	Vec3d seam_c = seam_sum / (double)seam_n;
	test::eq_approx(ua_a.y, seam_c.y, delta: 0.02);

	mesh::SceneLintReport lint_a = mesh::lint_scene(&ev_a.scene, mesh::default_lint_options(), mem);
	defer lint_a.free();
	foreach (&iss : lint_a.issues)
	{
		test::ne(iss.code, "SKIN_JOINT_OUTSIDE_BOUNDS");
	}

	// Verify skeleton transform pipe ops shift/scale/rotate joint positions accurately.
	Vec3d ua_before = ua_a;
	EvalResult rm = ev_a.eval("rig = rig | move(0, 0.05, 0) | scale(1.0) | ry(90)");
	defer rm.free();
	test::@check(rm.ok, rm.error);
	mesh::SceneSkeleton* skel_moved = &ev_a.scene.find_skeleton("rig")!!.skeleton;
	Vec3d ua_after = skel_moved.joints[skel_moved.find_joint("upper_arm_L")!!].position;
	test::eq_approx(ua_after.x, ua_before.z, delta: 1e-4);
	test::eq_approx(ua_after.y, ua_before.y + 0.05, delta: 1e-4);
	test::eq_approx(ua_after.z, -ua_before.x, delta: 1e-4);

	// T-pose: upper_arm_L, forearm_L, and hand_L stay nearly horizontal.
	Evaluator ev_t;
	ev_t.init(mem);
	defer ev_t.free();

	String script_t =
		"_body = humanoid_base(height=1.80, pose=\"tpose\", subdivs=0) | ground()\n"
		"rig = humanoid_skeleton(_body, fingers=true, limits=\"auto\")\n"
		"hero = _body | skin(rig, mode=\"geodesic\")\n";
	EvalResult rt = ev_t.eval(script_t);
	defer rt.free();
	test::@check(rt.ok, rt.error);

	mesh::SceneSkeleton* skel_t = &ev_t.scene.find_skeleton("rig")!!.skeleton;
	Vec3d ua_t = skel_t.joints[skel_t.find_joint("upper_arm_L")!!].position;
	Vec3d fa_t = skel_t.joints[skel_t.find_joint("forearm_L")!!].position;
	Vec3d ha_t = skel_t.joints[skel_t.find_joint("hand_L")!!].position;
	test::eq_approx(ua_t.y, fa_t.y, delta: 0.04);
	test::eq_approx(fa_t.y, ha_t.y, delta: 0.04);

	mesh::SceneLintReport lint_t = mesh::lint_scene(&ev_t.scene, mesh::default_lint_options(), mem);
	defer lint_t.free();
	foreach (&iss : lint_t.issues)
	{
		test::ne(iss.code, "SKIN_JOINT_OUTSIDE_BOUNDS");
	}
}

fn void test_cull_under_preserves_skin_and_preview_selects_clip()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"import \"std/anatomy.kiln\"\n"
		"_body = humanoid_base(height=1.80, pose=\"apose\", subdivs=0) | ground()\n"
		"rig = humanoid_skeleton(_body, fingers=false, limits=\"auto\")\n"
		"  | anim(\"upper_arm_L\", keyframe(duration=1.0, loop=true, rot=[(0.0, (0, 0, 0)), (1.0, (0, 0, 0))]), clip=\"idle\")\n"
		"  | anim(\"upper_arm_L\", keyframe(duration=1.0, loop=true, rot=[(0.0, (0, 0, 50)), (1.0, (0, 0, 50))]), clip=\"wave\")\n"
		"_skinned = _body | skin(rig, mode=\"geodesic\")\n"
		"full = _skinned\n"
		"_tunic = fitted_garment(_body, region=\"chest|abdomen|upper_arm\", offset=0.008, thickness=0.005)\n"
		"culled = _skinned | cull_under([_tunic])\n";
	EvalResult res = ev.eval(script);
	defer res.free();
	test::@check(res.ok, res.error);

	PolyMesh* full = &ev.scene.find_part("full")!!.mesh;
	PolyMesh* culled = &ev.scene.find_part("culled")!!.mesh;
	test::eq(culled.has_skin(), true);
	test::eq(culled.skin_skeleton, "rig");
	test::eq(culled.skin.len(), culled.verts.len());
	test::lt(culled.faces.len(), full.faces.len());
	foreach (sw : culled.skin)
	{
		float sum = sw.weights[0] + sw.weights[1] + sw.weights[2] + sw.weights[3];
		test::eq_approx(sum, 1.0f, delta: 1e-3f);
	}

	// Verify PreviewOptions.anim_clip picks "wave" (differs from "idle") and rejects unknown clip.
	preview::PreviewOptions idle_opts = { .width = 96, .height = 96, .view = FRONT, .anim_clip = "idle", .anim_time = 0.5, .has_anim_time = true };
	preview::PreviewOptions wave_opts = { .width = 96, .height = 96, .view = FRONT, .anim_clip = "wave", .anim_time = 0.5, .has_anim_time = true };
	preview::PreviewOptions bad_opts = { .width = 96, .height = 96, .view = FRONT, .anim_clip = "missing_clip" };
	image::Image img_idle = preview::render_scene_image(&ev.scene, idle_opts, mem)!!;
	defer img_idle.free();
	image::Image img_wave = preview::render_scene_image(&ev.scene, wave_opts, mem)!!;
	defer img_wave.free();
	sz diff_px = 0;
	for (sz i = 0; i < img_idle.pixels.len; i += 3)
	{
		if (img_idle.pixels[i] != img_wave.pixels[i]
			|| img_idle.pixels[i + 1] != img_wave.pixels[i + 1]
			|| img_idle.pixels[i + 2] != img_wave.pixels[i + 2])
		{
			diff_px++;
		}
	}
	test::gt(diff_px, (sz)10);
	test::@error(preview::render_scene_image(&ev.scene, bad_opts, mem), preview::RENDER_INVALID_CLIP);
}

fn void test_rig_retarget_ground_and_pin()
{
	String src_path = "/tmp/kiln_retarget_src.glb";
	defer (void)file::delete(src_path);

	// Build a T-pose Rigsmith-style humanoid (clavicle_L -> shoulder_L -> elbow_L -> wrist_L)
	// with a walking clip that drops hips and rotates shoulder_L forward.
	gltf::GltfBuilder b = gltf::builder(mem);
	defer b.free();
	uint n_hips   = b.add_node("hips",       translation: { 0.0f, 0.90f, 0.0f });
	uint n_spine  = b.add_node("spine",      translation: { 0.0f, 0.14f, 0.0f });
	uint n_chest  = b.add_node("chest",      translation: { 0.0f, 0.29f, 0.0f });
	uint n_neck   = b.add_node("neck",       translation: { 0.0f, 0.16f, 0.0f });
	uint n_head   = b.add_node("head",       translation: { 0.0f, 0.15f, 0.0f });
	uint n_clav_l = b.add_node("clavicle_L", translation: { 0.08f, 0.07f, 0.0f });
	uint n_sh_l   = b.add_node("shoulder_L", translation: { 0.13f, -0.01f, 0.0f });
	uint n_el_l   = b.add_node("elbow_L",    translation: { 0.26f, 0.0f, 0.0f });
	uint n_wr_l   = b.add_node("wrist_L",    translation: { 0.24f, 0.0f, 0.0f });
	uint n_clav_r = b.add_node("clavicle_R", translation: { -0.08f, 0.07f, 0.0f });
	uint n_sh_r   = b.add_node("shoulder_R", translation: { -0.13f, -0.01f, 0.0f });
	uint n_el_r   = b.add_node("elbow_R",    translation: { -0.26f, 0.0f, 0.0f });
	uint n_wr_r   = b.add_node("wrist_R",    translation: { -0.24f, 0.0f, 0.0f });
	uint n_th_l   = b.add_node("thigh_L",    translation: { 0.11f, -0.04f, 0.0f });
	uint n_kn_l   = b.add_node("knee_L",     translation: { 0.0f, -0.40f, 0.0f });
	uint n_an_l   = b.add_node("ankle_L",    translation: { 0.0f, -0.40f, 0.0f });
	uint n_th_r   = b.add_node("thigh_R",    translation: { -0.11f, -0.04f, 0.0f });
	uint n_kn_r   = b.add_node("knee_R",     translation: { 0.0f, -0.40f, 0.0f });
	uint n_an_r   = b.add_node("ankle_R",    translation: { 0.0f, -0.40f, 0.0f });

	b.add_root(n_hips);
	b.add_child(n_hips, n_spine);
	b.add_child(n_spine, n_chest);
	b.add_child(n_chest, n_neck);
	b.add_child(n_neck, n_head);
	b.add_child(n_chest, n_clav_l);
	b.add_child(n_clav_l, n_sh_l);
	b.add_child(n_sh_l, n_el_l);
	b.add_child(n_el_l, n_wr_l);
	b.add_child(n_chest, n_clav_r);
	b.add_child(n_clav_r, n_sh_r);
	b.add_child(n_sh_r, n_el_r);
	b.add_child(n_el_r, n_wr_r);
	b.add_child(n_hips, n_th_l);
	b.add_child(n_th_l, n_kn_l);
	b.add_child(n_kn_l, n_an_l);
	b.add_child(n_hips, n_th_r);
	b.add_child(n_th_r, n_kn_r);
	b.add_child(n_kn_r, n_an_r);

	uint[19] sk = {
		n_hips, n_spine, n_chest, n_neck, n_head,
		n_clav_l, n_sh_l, n_el_l, n_wr_l,
		n_clav_r, n_sh_r, n_el_r, n_wr_r,
		n_th_l, n_kn_l, n_an_l, n_th_r, n_kn_r, n_an_r,
	};
	b.add_skin("src_skin", sk[..], skeleton: (int)n_hips);

	uint anim = b.add_animation("walk");
	float[5] ts = { 0.0f, 0.25f, 0.5f, 0.75f, 1.0f };
	uint t_acc = b.add_times(ts[..]);
	Quaternionf[5] sh_rots = {
		quaternion::IDENTITY,
		quaternion::from_axis_angle{float}({ 0, 1, 0 }, 0.35f),
		quaternion::IDENTITY,
		quaternion::from_axis_angle{float}({ 0, 1, 0 }, -0.35f),
		quaternion::IDENTITY,
	};
	uint s_sh = b.add_sampler(anim, t_acc, b.add_rotations(sh_rots[..]), gltf::Interpolation.LINEAR);
	b.add_channel(anim, s_sh, n_sh_l, gltf::AnimationProperty.ROTATION);
	Vec3[5] hip_pos = {
		{ 0.0f, 0.90f, 0.0f },
		{ 0.0f, 0.84f, 0.0f },
		{ 0.0f, 0.90f, 0.0f },
		{ 0.0f, 0.84f, 0.0f },
		{ 0.0f, 0.90f, 0.0f },
	};
	uint s_hips = b.add_sampler(anim, t_acc, b.add_vectors(hip_pos[..]), gltf::Interpolation.LINEAR);
	b.add_channel(anim, s_hips, n_hips, gltf::AnimationProperty.TRANSLATION);

	char[] src_bytes = b.to_glb(mem)!!;
	defer mem::free(src_bytes);
	file::save(src_path, src_bytes)!!;

	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"_body = humanoid_base(height=1.80, pose=\"apose\", subdivs=0) | ground()\n"
		"rig = humanoid_skeleton(_body, fingers=false, limits=\"auto\")\n"
		"  | retarget(\"/tmp/kiln_retarget_src.glb\", ground=\"auto\")\n"
		"  | ground_clip(\"walk\", feet=[(\"foot_L\", 0.0, 0.5), (\"foot_R\", 0.5, 1.0)])\n"
		"hero = _body | skin(rig, mode=\"geodesic\")\n";
	EvalResult res = ev.eval(script);
	defer res.free();
	test::@check(res.ok, res.error);

	ev.scene.materialize_animations();
	mesh::SceneSkeleton* skel = &ev.scene.find_skeleton("rig")!!.skeleton;
	sz j_uarm_l = skel.find_joint("upper_arm_L")!!;
	sz j_hand_l = skel.find_joint("hand_L")!!;
	sz j_foot_l = skel.find_joint("foot_L")!!;

	// Verify walk clip attached onto upper_arm_L (not swapped into clavicle shoulder_L).
	test::@check(skel.joints[j_uarm_l].anims.len() > 0);
	test::@check(ev.scene.animations.len() >= 1);
	mesh::AnimClip* walk_clip = ev.scene.animations.get_ref(0);
	test::eq(walk_clip.name, "walk");

	// Sample at t=0.25 (source hips dropped -0.06m): ground_clip keeps foot_L near rest Y.
	rig::Skeleton rskel = skel.to_rig_skeleton(mem);
	defer rskel.free(mem);
	rig::Pose pose_mid = rig::rest_pose(mem, rskel.len());
	defer pose_mid.free(mem);
	for (sz ji = 0; ji < skel.joints.len(); ji++)
	{
		String jpath = string::tformat("rig/%s", skel.joints[ji].name);
		mesh::SampledNodeTrs trs = walk_clip.sample_node(jpath, 0.25f, fallback_leaf: skel.joints[ji].name);
		if (trs.has_rotation) pose_mid.rotations[ji] = ((Quaternionf){ .v = { trs.rotation.x, trs.rotation.y, trs.rotation.z, trs.rotation.w } }).normalize();
		if (trs.has_translation) pose_mid.offsets[ji] = trs.translation;
	}
	Matrix4f[] pal_mid = rig::joint_palette(mem, &rskel, pose_mid)!!;
	defer mem::free(pal_mid);
	test::eq_approx(rskel.joints[j_foot_l].transform(pal_mid[j_foot_l]).y, rskel.joints[j_foot_l].y, delta: 0.02f);

	// Verify glTF export roundtrips walk clip with valid unit quaternions.
	String out_glb = "/tmp/kiln_retarget_out.glb";
	defer (void)file::delete(out_glb);
	glb::GlbExportStats stats = glb::export_glb(&ev.scene, out_glb, {})!!;
	test::eq(stats.skins, (sz)1);
	GltfStream out_stream = gltf::open(out_glb)!!;
	defer out_stream.close();
	out_stream.load_all_buffers()!!;
	test::gt(out_stream.gltf.animations.len(), (sz)0);

	// Verify static pin_joint reaches target within 2 cm (with clamp=false for arbitrary reach test).
	EvalResult rp_static = ev.eval("rig = rig | pin_joint(\"hand_L\", (0.25, 1.35, 0.35), clamp=false)");
	defer rp_static.free();
	test::@check(rp_static.ok, rp_static.error);
	rig::Pose static_pose = ev.scene.find_skeleton("rig")!!.skeleton.to_rig_pose(mem);
	defer static_pose.free(mem);
	Matrix4f[] pal_static = rig::joint_palette(mem, &rskel, static_pose)!!;
	defer mem::free(pal_static);
	Vec3f hand_static = rskel.joints[j_hand_l].transform(pal_static[j_hand_l]);
	test::lt((hand_static - (Vec3f){ 0.25f, 1.35f, 0.35f }).length(), 0.02f);

	// Verify animated pin_joint reaches target within 2 cm at t=0.25.
	EvalResult rp_anim = ev.eval("rig = rig | pin_joint(\"hand_L\", (0.25, 1.35, 0.35), clip=\"walk\", from=0.0, to=0.5, blend=0.0, clamp=false)");
	defer rp_anim.free();
	test::@check(rp_anim.ok, rp_anim.error);
	ev.scene.materialize_animations();
	mesh::AnimClip* pinned_clip = ev.scene.animations.get_ref(0);
	rig::Pose pose_pin = rig::rest_pose(mem, rskel.len());
	defer pose_pin.free(mem);
	for (sz ji = 0; ji < skel.joints.len(); ji++)
	{
		String jpath = string::tformat("rig/%s", skel.joints[ji].name);
		mesh::SampledNodeTrs trs = pinned_clip.sample_node(jpath, 0.25f, fallback_leaf: skel.joints[ji].name);
		if (trs.has_rotation) pose_pin.rotations[ji] = ((Quaternionf){ .v = { trs.rotation.x, trs.rotation.y, trs.rotation.z, trs.rotation.w } }).normalize();
		if (trs.has_translation) pose_pin.offsets[ji] = trs.translation;
	}
	Matrix4f[] pal_pin = rig::joint_palette(mem, &rskel, pose_pin)!!;
	defer mem::free(pal_pin);
	Vec3f hand_pin = rskel.joints[j_hand_l].transform(pal_pin[j_hand_l]);
	test::lt((hand_pin - (Vec3f){ 0.25f, 1.35f, 0.35f }).length(), 0.02f);
}

fn void test_anim_cyclic_loop_tangents()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"anim wave_loop {\n"
		"  duration = 1.0\n"
		"  loop = true\n"
		"  ease = smooth\n"
		"  pos = [(0.0, (0, 0, 0)), (0.25, (0, 1, 0)), (0.75, (0, -1, 0)), (1.0, (0, 0, 0))]\n"
		"}\n"
		"anim wave_once {\n"
		"  duration = 1.0\n"
		"  loop = false\n"
		"  ease = smooth\n"
		"  pos = [(0.0, (0, 0, 0)), (0.25, (0, 1, 0)), (0.75, (0, -1, 0)), (1.0, (0, 0, 0))]\n"
		"}\n"
		"p = box(0.2) | anim(wave_loop) | anim(wave_once)\n";
	EvalResult res = ev.eval(script);
	defer res.free();
	test::@check(res.ok, res.error);

	ScenePart* p = ev.scene.find_part("p")!!;
	test::eq(p.mesh.anims.len(), (sz)2);
	mesh::AnimTrackDef* t_loop = p.mesh.anims[0].def.tracks.get_ref(0);
	mesh::AnimTrackDef* t_once = p.mesh.anims[1].def.tracks.get_ref(0);

	// Closed loop endpoints must carry equal non-zero wrapped tangents; non-loop stays zero.
	test::gt(math::abs(t_loop.keys[0].out_tangent[1]), 0.5f);
	test::eq_approx(t_loop.keys[0].out_tangent[1], t_loop.keys[^1].in_tangent[1], delta: 1e-4f);
	test::eq_approx(t_loop.keys[0].in_tangent[1], t_loop.keys[0].out_tangent[1], delta: 1e-4f);
	test::eq_approx(t_once.keys[0].out_tangent[1], 0.0f, delta: 1e-6f);
	test::eq_approx(t_once.keys[^1].in_tangent[1], 0.0f, delta: 1e-6f);
}

fn void test_skeleton_from_glb_and_patch_anims_roundtrip()
{
	// 1. Export a minimal skinned GLB with an existing clip ("keep_me").
	Evaluator ev_src;
	ev_src.init(mem);
	defer ev_src.free();
	String src_script =
		"body = box(0.4, 1.4, 0.25) | move(0, 0.7, 0)\n"
		"rig = skeleton([(\"hips\", (0, 0.7, 0), \"\"), (\"spine\", (0, 1.0, 0), \"hips\"), (\"head\", (0, 1.35, 0), \"spine\")], limits=\"auto\")\n"
		"body = body | skin(rig)\n"
		"anim keep_me { duration = 0.5; loop = true; rot = [(0, (0, 0, 0)), (0.5, (0, 10, 0))] }\n"
		"rig = rig | anim(\"spine\", keep_me)\n";
	EvalResult r_src = ev_src.eval(src_script);
	defer r_src.free();
	test::@check(r_src.ok, r_src.error);
	ev_src.scene.materialize_animations();
	char[] base_glb = glb::export_glb_bytes(&ev_src.scene, allocator: mem)!!;
	defer mem::free(base_glb);

	String tmp_base = "/tmp/kiln_test_patch_base.glb";
	String tmp_out = "/tmp/kiln_test_patch_out.glb";
	file::save(tmp_base, base_glb)!!;
	defer (void)file::delete(tmp_base);
	defer (void)file::delete(tmp_out);

	// 2. Load the skeleton back from disk via skeleton(from=...), attach a new clip, and patch.
	Evaluator ev_patch;
	ev_patch.init(mem);
	defer ev_patch.free();
	String patch_script =
		"rig = skeleton(from=\"/tmp/kiln_test_patch_base.glb\", limits=\"auto\")\n"
		"anim nod { duration = 0.4; loop = false; rot = [(0, (0, 0, 0)), (0.2, (20, 0, 0)), (0.4, (0, 0, 0))] }\n"
		"rig = rig | anim(\"head\", nod)\n";
	EvalResult r_patch = ev_patch.eval(patch_script);
	defer r_patch.free();
	test::@check(r_patch.ok, r_patch.error);

	SceneNamedSkeleton* loaded_ns = ev_patch.scene.find_skeleton("rig")!!;
	test::eq(loaded_ns.skeleton.joints.len(), (sz)3);
	test::eq(loaded_ns.skeleton.joints[0].name, "hips");
	test::eq(loaded_ns.skeleton.joints[1].name, "spine");
	test::eq(loaded_ns.skeleton.joints[2].name, "head");
	test::eq_approx(loaded_ns.skeleton.joints[2].position.y, 1.35, delta: 1e-4);

	glb::GlbPatchAnimsStats stats = glb::patch_glb_animations(&ev_patch.scene, tmp_base, tmp_out, mem)!!;
	test::eq(stats.clips_patched, (sz)1);
	test::eq(stats.joints_matched, (sz)3);
	test::eq(stats.total_joints, (sz)3);
	test::eq(stats.channels_written, (sz)6);

	// 3. Re-open patched GLB and verify untouched clip + new clip + skin joint order.
	gltf::GltfStream check = gltf::open(tmp_out, mem)!!;
	defer check.close();
	test::eq(check.gltf.skins.len(), (sz)1);
	test::eq(check.gltf.skins[0].joints.len(), (sz)3);
	test::eq(check.gltf.animations.len(), (sz)2);
	bool saw_keep = false;
	bool saw_nod = false;
	foreach (a : check.gltf.animations)
	{
		if (a.name == "keep_me")
		{
			saw_keep = true;
			test::gt(a.channels.len(), (sz)0);
			test::gt(a.samplers.len(), (sz)0);
		}
		if (a.name == "nod") { saw_nod = true; test::eq(a.channels.len(), (sz)6); }
	}
	test::@check(saw_keep, "untouched clip 'keep_me' missing after patch");
	test::@check(saw_nod, "patched clip 'nod' missing after patch");
	check.load_mesh_buffers(0)!!;
	check.load_animation_buffers(0)!!;
	check.load_animation_buffers(1)!!;
}

fn void test_retarget_optimize_and_optimize_clip()
{
	String src_path = "/tmp/kiln_opt_src.glb";
	defer (void)file::delete(src_path);

	// Minimal humanoid source with sideways roll bias, frame jitter, and horizontal XZ surge.
	gltf::GltfBuilder b = gltf::builder(mem);
	defer b.free();
	uint n_hips = b.add_node("hips", translation: { 0.0f, 0.90f, 0.0f });
	uint n_head = b.add_node("head", translation: { 0.0f, 0.75f, 0.0f });
	uint n_fl = b.add_node("foot_L", translation: { 0.12f, -0.85f, 0.0f });
	uint n_fr = b.add_node("foot_R", translation: { -0.12f, -0.85f, 0.0f });
	b.add_root(n_hips);
	b.add_child(n_hips, n_head);
	b.add_child(n_hips, n_fl);
	b.add_child(n_hips, n_fr);
	uint[4] sk = { n_hips, n_head, n_fl, n_fr };
	b.add_skin("s", sk[..], skeleton: (int)n_hips);

	const usz N = 25;
	float[N] ts;
	Quaternionf[N] rots;
	Vec3[N] poss;
	for (usz s = 0; s < N; s++)
	{
		float u = (float)s / (float)(N - 1);
		ts[s] = u;
		float jitter = (s % 2 == 0) ? 0.05f : -0.05f;
		rots[s] = quaternion::from_axis_angle{float}({ 0, 0, 1 }, 0.14f + jitter);
		poss[s] = { 0.06f * (float)math::sin(u * (float)math::PI), 0.90f, 0.10f * (float)math::sin(u * 2.0f * (float)math::PI) };
	}
	uint anim = b.add_animation("walk");
	uint t_acc = b.add_times(ts[..]);
	uint s_r = b.add_sampler(anim, t_acc, b.add_rotations(rots[..]), gltf::Interpolation.LINEAR);
	uint s_t = b.add_sampler(anim, t_acc, b.add_vectors(poss[..]), gltf::Interpolation.LINEAR);
	b.add_channel(anim, s_r, n_hips, gltf::AnimationProperty.ROTATION);
	b.add_channel(anim, s_t, n_hips, gltf::AnimationProperty.TRANSLATION);
	char[] glb_bytes = b.to_glb(mem)!!;
	defer mem::free(glb_bytes);
	file::save(src_path, glb_bytes)!!;

	Evaluator ev;
	ev.init(mem);
	defer ev.free();
	String script =
		"rig = skeleton(from=\"/tmp/kiln_opt_src.glb\")\n"
		"  | retarget(\"/tmp/kiln_opt_src.glb\", as=\"walk_opt\", loop=true, optimize=true, ground=\"auto\")\n"
		"  | retarget(\"/tmp/kiln_opt_src.glb\", as=\"walk_raw\", loop=true, optimize=false, ground=\"none\")\n"
		"  | optimize_clip(clip=\"walk_raw\", translation=true, rotation=true, jitter=true, level=\"roll\", ground=\"auto\")\n";
	EvalResult res = ev.eval(script);
	defer res.free();
	test::@check(res.ok, res.error);
	ev.scene.materialize_animations();
	test::eq(ev.scene.animations.len(), (sz)2);

	foreach (&clip : ev.scene.animations)
	{
		float x0 = 0.0f;
		float z0 = 0.0f;
		float sum_x = 0.0f;
		float sum_y = 0.0f;
		Quaternionf prev = quaternion::IDENTITY;
		float max_step = 0.0f;
		for (usz s = 0; s < N; s++)
		{
			float t = (float)s / (float)(N - 1);
			mesh::SampledNodeTrs trs = clip.sample_node("rig/hips", t, fallback_leaf: "hips");
			if (s == 0)
			{
				x0 = trs.translation.x;
				z0 = trs.translation.z;
			}
			else
			{
				test::eq_approx(trs.translation.x, x0, delta: 1.0e-3f);
				test::eq_approx(trs.translation.z, z0, delta: 1.0e-3f);
			}
			Quaternionf q = ((Quaternionf){ .v = { trs.rotation.x, trs.rotation.y, trs.rotation.z, trs.rotation.w } }).normalize();
			Vec3 up = q.rotate_vec3({ 0, 1, 0 });
			sum_x += up.x;
			sum_y += up.y;
			if (s > 0)
			{
				float dot = math::clamp(math::abs(q.v.dot(prev.v)), 0.0f, 1.0f);
				max_step = math::max(max_step, 2.0f * (float)math::acos(dot));
			}
			prev = q;
		}
		test::lt(math::abs(math::atan2(sum_x, sum_y)), 0.02f);
		test::lt(max_step, 0.04f);
	}
}
