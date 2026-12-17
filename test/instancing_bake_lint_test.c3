module inst_bake_lint_helpers;

import std::collections::map;
import std::io::path;
import ktx::basis;
import kiln::lang;
import kiln::mesh;
import kiln::tex;

fn void remove_tree_quiet(String dir_path) => @pool()
{
	if (try p = path::new(tmem, dir_path))
	{
		if (path::exists(p)) (void)path::rmtree(p);
	}
}

fn char[] make_test_ktx2(Allocator allocator, uint width, uint height, char r, char g, char b, char a, bool srgb)
{
	sz count = (sz)width * (sz)height;
	char[] rgba = alloc::new_array(allocator, char, count * 4);
	defer alloc::free(allocator, rgba);
	for (sz i = 0; i < count; i++)
	{
		rgba[i * 4 + 0] = r;
		rgba[i * 4 + 1] = g;
		rgba[i * 4 + 2] = b;
		rgba[i * 4 + 3] = a;
	}
	char[][1] imgs = { rgba };
	return basis::encode(
		allocator,
		basis::UASTC_4X4,
		imgs[..],
		width,
		height,
		D2,
		{ .quality = 90, .effort = 2, .srgb = srgb, .mipmaps = false })!!;
}

fn tex::TexProgram compile_test_shader(String src, Allocator allocator)
{
	DString err;
	err.init(allocator);
	defer err.free();

	lang::Program ast = lang::parse_program(src, allocator, &err)!!;
	defer ast.free();
	lang::Stmt* stmt = ast.stmt(ast.top_stmts[0]);
	return tex::compile_tex_program(&ast, stmt.material.value, {}, allocator, &err)!!;
}

fn bool has_lint_issue(SceneLintReport* rep, String part, String code)
{
	foreach (&iss : rep.issues)
	{
		if (iss.part == part && iss.code == code) return true;
	}
	return false;
}

module inst_bake_lint_test @test;

import std::collections::map;
import std::core::mem;
import std::core::mem::allocators;
import std::core::test;
import std::io::file;
import std::io::path;
import std::math;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;
import inst_bake_lint_helpers;

fn void test_bake_instanced_only_dedup_cache_lods_and_maps_io()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	String out_dir = "/tmp/kiln_w2b_inst_maps";
	inst_bake_lint_helpers::remove_tree_quiet(out_dir);
	defer inst_bake_lint_helpers::remove_tree_quiet(out_dir);

	mem::@scoped(&tracker)
	{
		mesh::Scene scene;
		scene.init(&tracker);
		defer scene.free();

		MatId crate_mat = scene.upsert_material({
			.name = "crate_proc",
			.base_color = { 0.4f, 0.5f, 0.6f, 1.0f },
			.roughness = 0.5f,
		});
		HashMap {MatId, tex::TexProgram} shaders;
		shaders.init(&tracker);
		defer
		{
			shaders.@each_entry(; e) { e.value.free(); };
			shaders.free();
		}
		shaders[crate_mat] = inst_bake_lint_helpers::compile_test_shader(
			"material crate_proc = pbr(color=\"#4c5c42\", rough=0.45) | layer(color=\"#b8c0c8\", mask=edge_wear)\n",
			&tracker
		);

		PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
		defer box.free();
		box.set_material(crate_mat);
		ProtoId pid = scene.intern_mesh_prototype(&box, "crate");

		SceneInstanceSet set;
		set.init(&tracker, pid);
		for (sz i = 0; i < 500; i++)
		{
			InstanceTransform tr = mesh::instance_transform_identity();
			tr.translation = { (double)i * 2.0, 0.5, 0.0 };
			set.transforms.push(tr);
		}
		scene.set_instance_set("crates", set);

		tex::BakeCache cache;
		cache.init(&tracker);
		defer cache.free();

		tex::SceneBakeOptions opts = {
			.bake = { .res = 64, .ao_samples = 8 },
			.lods = 3,
		};
		tex::BakedScene baked = tex::bake_scene(&scene, &shaders, opts, &cache, &tracker)!!;
		defer baked.free();

		test::eq(baked.prototypes.len(), (sz)1);
		test::eq(baked.instances.len(), (sz)1);
		test::eq(baked.parts.len(), (sz)1);
		test::eq(baked.part_map.len(), (sz)0);
		test::eq(baked.instance_map["crates"]!!, (sz)0);
		test::eq(cache.misses, (sz)1);
		test::eq(cache.hits, (sz)0);

		tex::BakedPrototype* bproto = baked.find_prototype_by_id(pid)!!;
		test::eq(bproto.kind, mesh::ProtoKind.MESH);
		test::eq(bproto.name, "crate");
		test::eq(bproto.leaves.len(), (sz)1);
		test::eq(bproto.leaves[0].name, "");
		test::eq(bproto.leaves[0].part_idx, (sz)0);

		tex::BakedPart* bpart = baked.parts.get_ref(0);
		test::eq(bpart.is_proto_leaf, true);
		test::eq(bpart.is_group_child, false);
		test::eq(bpart.lods.len(), (sz)2);
		test::eq(bpart.textures.len(), (sz)1);

		tex::BakedInstanceSet* binst = baked.find_instance_set("crates")!!;
		test::eq(binst.proto_idx, (sz)0);
		test::eq(binst.transforms.len(), (sz)500);
		test::eq(binst.is_group_child, false);

		tex::write_baked_scene_maps(&baked, out_dir, &scene)!!;
		test::eq(file::exists("/tmp/kiln_w2b_inst_maps/albedo.png"), true);
		test::eq(file::exists("/tmp/kiln_w2b_inst_maps/orm.png"), true);
		test::eq(file::exists("/tmp/kiln_w2b_inst_maps/normal.png"), true);

		// Moving/adding instances must reuse the prototype's cached self-AO geometry maps.
		SceneNamedInstanceSet* mut_set = scene.find_instance_set("crates")!!;
		mut_set.inst.transforms[0].translation = { 42.0, 10.0, -7.0 };
		mut_set.inst.transforms.push(mesh::instance_transform_identity());

		tex::BakedScene baked2 = tex::bake_scene(&scene, &shaders, opts, &cache, &tracker)!!;
		defer baked2.free();
		test::eq(cache.misses, (sz)1);
		test::eq(cache.hits, (sz)1);
		test::eq(baked2.find_instance_set("crates")!!.transforms.len(), (sz)501);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_bake_prototype_self_ao_isolation_and_cull_skip()
{
	// 1. Isolated scene with just a single box part at origin.
	mesh::Scene iso;
	iso.init(mem);
	defer iso.free();

	MatId mat_iso = iso.upsert_material({ .name = "stone", .base_color = { 0.8f, 0.8f, 0.8f, 1.0f }, .roughness = 0.8f });
	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0, mem)!!;
	box.set_material(mat_iso);
	iso.set_part("crate", box.clone(mem));

	tex::SceneBakeOptions opts = {
		.bake = { .res = 64, .ao_samples = 16 },
		.cull_hidden = true,
	};
	tex::BakedScene b_iso = tex::bake_scene(&iso, null, opts, null, mem)!!;
	defer b_iso.free();

	// 2. Mixed scene: a giant enclosing blocker box + floor touching (0,0,0) AND an instanced crate
	//    using the same mesh prototype placed far away at x=50.
	mesh::Scene mixed;
	mixed.init(mem);
	defer mixed.free();

	MatId mat_mix = mixed.upsert_material({ .name = "stone", .base_color = { 0.8f, 0.8f, 0.8f, 1.0f }, .roughness = 0.8f });
	PolyMesh blocker = mesh::prim_box(4.0, 4.0, 4.0, mem)!!;
	blocker.set_material(mat_mix);
	mixed.set_part("blocker", blocker);

	// Flush contact box matching the prototype at origin to verify `--cull-hidden` does not delete prototype faces.
	PolyMesh flush_peer = mesh::prim_box(1.0, 1.0, 1.0, mem)!!;
	mesh::op_move(&flush_peer, 1.0, 0.0, 0.0);
	flush_peer.set_material(mat_mix);
	mixed.set_part("flush_peer", flush_peer);

	box.set_material(mat_mix);
	ProtoId pid = mixed.intern_mesh_prototype(&box, "crate");
	box.free();

	SceneInstanceSet set;
	set.init(mem, pid);
	InstanceTransform tr = mesh::instance_transform_identity();
	tr.translation = { 50.0, 0.0, 0.0 };
	set.transforms.push(tr);
	mixed.set_instance_set("crates", set);

	tex::BakedScene b_mix = tex::bake_scene(&mixed, null, opts, null, mem)!!;
	defer b_mix.free();

	tex::BakedPart* iso_part = b_iso.find_part("crate")!!;
	tex::BakedPrototype* mix_proto = b_mix.find_prototype_by_id(pid)!!;
	tex::BakedPart* mix_part = b_mix.parts.get_ref(mix_proto.leaves[0].part_idx);

	// Prototype kept all 12 triangles (not culled by flush_peer) and matched self-AO ORM texels exactly.
	test::eq(mix_part.tri.indices.len(), iso_part.tri.indices.len());
	test::eq(mix_part.textures[0].orm_rgb.len, iso_part.textures[0].orm_rgb.len);
	test::eq(mix_part.textures[0].orm_rgb == iso_part.textures[0].orm_rgb, true);
}

fn void test_bake_group_prototype_local_space_world_uv_and_lazy_dedup()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		mesh::Scene scene;
		scene.init(&tracker);
		defer scene.free();

		MatId wuv_mat = scene.upsert_material({
			.name = "planks",
			.base_color = { 0.6f, 0.4f, 0.2f, 1.0f },
			.roughness = 0.7f,
			.has_world_uv = true,
			.world_uv = { 2.0f, 2.0f },
		});
		MatId tile_mat = scene.upsert_material({
			.name = "metal_tile",
			.base_color = { 0.3f, 0.3f, 0.35f, 1.0f },
			.roughness = 0.4f,
		});

		HashMap {MatId, tex::TexProgram} shaders;
		shaders.init(&tracker);
		defer
		{
			shaders.@each_entry(; e) { e.value.free(); };
			shaders.free();
		}
		shaders[wuv_mat] = inst_bake_lint_helpers::compile_test_shader(
			"material planks = pbr(color=\"#886644\", rough=0.7, tileable=true)\n",
			&tracker
		);
		shaders[tile_mat] = inst_bake_lint_helpers::compile_test_shader(
			"material metal_tile = pbr(color=\"#404850\", rough=0.35, metal=0.9, tileable=true)\n",
			&tracker
		);

		// Build a GROUP prototype with non-identity root TRS, nested subgroup, non-zero leaf pivot,
		// and a nested INSTANCES leaf inside the group prototype.
		PolyMesh base = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
		defer base.free();
		base.set_material(wuv_mat);
		base.pivot = { 0.0, -0.5, 0.0 };

		PolyMesh cap = mesh::prim_box(0.5, 0.5, 0.5, &tracker)!!;
		defer cap.free();
		cap.set_material(tile_mat);
		cap.pivot = { 0.25, 0.0, 0.0 };

		PolyMesh rivet = mesh::prim_box(0.1, 0.1, 0.1, &tracker)!!;
		defer rivet.free();
		rivet.set_material(tile_mat);
		ProtoId rivet_pid = scene.intern_mesh_prototype(&rivet, "rivet");

		SceneGroup proto_grp;
		proto_grp.init(&tracker);
		defer proto_grp.free();
		proto_grp.move(0.0, 2.0, 0.0);
		proto_grp.add_mesh("base", base.clone(&tracker));

		SceneGroup sub;
		sub.init(&tracker);
		sub.move(0.0, 1.0, 0.0);
		sub.add_mesh("cap", cap.clone(&tracker));
		SceneInstanceSet rivets;
		rivets.init(&tracker, rivet_pid);
		InstanceTransform rtr = mesh::instance_transform_identity();
		rtr.translation = { 0.5, 0.0, 0.0 };
		rivets.transforms.push(rtr);
		sub.add_instances("rivet", rivets);
		proto_grp.add_group("top", sub);

		ProtoId gpid = scene.intern_group_prototype(&proto_grp, "totem");

		// Also intern an unused prototype and a hidden-only prototype to prove lazy baking.
		PolyMesh unused = mesh::prim_box(2.0, 2.0, 2.0, &tracker)!!;
		defer unused.free();
		ProtoId hidden_pid = scene.intern_mesh_prototype(&unused, "hidden_only");
		(void)scene.intern_mesh_prototype(&unused, "completely_unused");

		SceneInstanceSet hidden_set;
		hidden_set.init(&tracker, hidden_pid);
		hidden_set.transforms.push(mesh::instance_transform_identity());
		scene.set_instance_set("hidden_props", hidden_set, hidden: true);

		// Reference `gpid` from BOTH a root SceneNamedInstanceSet and a GroupChildKind::INSTANCES.
		SceneInstanceSet root_totems;
		root_totems.init(&tracker, gpid);
		root_totems.transforms.push(mesh::instance_transform_identity());
		scene.set_instance_set("totems_root", root_totems);

		SceneGroup holder;
		holder.init(&tracker);
		holder.move(10.0, 0.0, 0.0);
		SceneInstanceSet grp_totems;
		grp_totems.init(&tracker, gpid);
		grp_totems.transforms.push(mesh::instance_transform_identity());
		holder.add_instances("totems_child", grp_totems);
		scene.set_group("town", holder);

		tex::BakedScene baked = tex::bake_scene(&scene, &shaders, { .bake = { .res = 64, .ao_samples = 4 } }, null, &tracker)!!;
		defer baked.free();

		// Only `gpid` was baked (NOT `rivet_pid` separately, NOT `hidden_pid`, NOT `completely_unused`).
		test::eq(baked.prototypes.len(), (sz)1);
		test::eq(baked.instances.len(), (sz)2);
		test::eq(baked.instance_map.len(), (sz)1);
		test::eq(baked.shared_materials.has_key(tile_mat), true);

		tex::BakedPrototype* bp_grp = baked.find_prototype_by_id(gpid)!!;
		test::eq(bp_grp.kind, mesh::ProtoKind.GROUP);
		test::eq(bp_grp.leaves.len(), (sz)3);
		test::eq(bp_grp.leaves[0].name, "base");
		test::eq(bp_grp.leaves[1].name, "top/cap");
		test::eq(bp_grp.leaves[2].name, "top/rivet");

		// All leaves sit directly in prototype group space with zero pivot.
		tex::BakedPart* p_base = baked.parts.get_ref(bp_grp.leaves[0].part_idx);
		tex::BakedPart* p_cap = baked.parts.get_ref(bp_grp.leaves[1].part_idx);
		tex::BakedPart* p_rivet = baked.parts.get_ref(bp_grp.leaves[2].part_idx);
		test::eq(p_base.is_proto_leaf, true);
		test::eq(p_cap.is_proto_leaf, true);
		test::eq(p_rivet.is_proto_leaf, true);
		test::eq_approx(p_base.pivot.y, 0.0, delta: 1e-12);
		test::eq_approx(p_cap.pivot.x, 0.0, delta: 1e-12);
		test::eq_approx(p_rivet.pivot.y, 0.0, delta: 1e-12);

		// `base` was moved +2.0 Y; `top/cap` was moved +3.0 Y; `top/rivet` was moved (0.5, 3.0, 0.0).
		double base_min_y = 1e9;
		foreach (pos : p_base.tri.positions) if ((double)pos.y < base_min_y) base_min_y = (double)pos.y;
		test::eq_approx(base_min_y, 1.5, delta: 1e-5);
		double cap_min_y = 1e9;
		foreach (pos : p_cap.tri.positions) if ((double)pos.y < cap_min_y) cap_min_y = (double)pos.y;
		test::eq_approx(cap_min_y, 2.75, delta: 1e-5);
		double rivet_cx = 0.0;
		foreach (pos : p_rivet.tri.positions) rivet_cx += (double)pos.x;
		rivet_cx /= (double)p_rivet.tri.positions.len();
		test::eq_approx(rivet_cx, 0.5, delta: 1e-5);

		// World UV scale 2.0 on `base` produced UV span >= 2.0 (box 1m -> 2.0 UV).
		float min_u = 1e9f;
		float max_u = -1e9f;
		foreach (uv : p_base.tri.uvs)
		{
			if (uv.x < min_u) min_u = uv.x;
			if (uv.x > max_u) max_u = uv.x;
		}
		test::eq_approx((double)(max_u - min_u), 2.0, delta: 1e-3);

		// Group child points to the shared `BakedPrototype` and has `is_group_child = true`.
		tex::BakedGroup* bg = baked.find_group("town")!!;
		test::eq(bg.children.len(), (sz)1);
		test::eq(bg.children[0].kind, mesh::GroupChildKind.INSTANCES);
		test::eq(bg.children[0].part_idx, (sz)-1);
		test::ge(bg.children[0].inst_idx, (sz)0);
		tex::BakedInstanceSet* grp_inst = baked.instances.get_ref(bg.children[0].inst_idx);
		test::eq(grp_inst.is_group_child, true);
		test::eq(grp_inst.node_path, "town/totems_child");
		test::eq(grp_inst.proto_idx, (sz)0);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_bake_merge_all_part_name_and_atlas_guard()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		// 1. Instanced-only scene with `merge_all: true` must NOT fail with BAKE_EMPTY_SCENE.
		mesh::Scene inst_only;
		inst_only.init(&tracker);
		defer inst_only.free();

		PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
		defer box.free();
		ProtoId pid = inst_only.intern_mesh_prototype(&box, "pillar");

		SceneInstanceSet s1;
		s1.init(&tracker, pid);
		s1.transforms.push(mesh::instance_transform_identity());
		inst_only.set_instance_set("pillars", s1);

		tex::BakedScene b_inst_merge = tex::bake_scene(
			&inst_only, null, { .bake = { .res = 32, .ao_samples = 0 }, .merge_all = true }, null, &tracker)!!;
		defer b_inst_merge.free();
		test::eq(b_inst_merge.merged, false);
		test::eq(b_inst_merge.prototypes.len(), (sz)1);
		test::eq(b_inst_merge.instances.len(), (sz)1);
		test::eq(b_inst_merge.parts.len(), (sz)1);

		// 2. Mixed scene with `merge_all: true` merges non-instanced parts and preserves instances
		//    (including GroupChildKind::INSTANCES with ancestor group transform composed).
		mesh::Scene mixed;
		mixed.init(&tracker);
		defer mixed.free();

		PolyMesh floor = mesh::prim_box(4.0, 0.2, 4.0, &tracker)!!;
		mixed.set_part("floor", floor);
		ProtoId mpid = mixed.intern_mesh_prototype(&box, "crate");

		SceneInstanceSet root_set;
		root_set.init(&tracker, mpid);
		root_set.transforms.push(mesh::instance_transform_identity());
		mixed.set_instance_set("crates", root_set);

		SceneGroup grp;
		grp.init(&tracker);
		grp.move(5.0, 0.0, 0.0);
		grp.rot(0.0, 90.0, 0.0);
		grp.apply_scale(2.0, 2.0, 2.0)!!;
		grp.add_mesh("wall", box.clone(&tracker));
		SceneInstanceSet grp_set;
		grp_set.init(&tracker, mpid);
		grp_set.move(0.0, 2.0, 1.0);
		grp_set.rot(0.0, 45.0, 0.0);
		grp_set.transforms.push(mesh::instance_transform_identity());
		grp.add_instances("torches", grp_set);
		Mat4d expected_torches_xform = grp.local_matrix().mul(grp.children[1].inst.local_matrix());
		mixed.set_group("town", grp);

		tex::BakedScene b_mixed = tex::bake_scene(
			&mixed, null, { .bake = { .res = 32, .ao_samples = 0 }, .merge_all = true }, null, &tracker)!!;
		defer b_mixed.free();
		test::eq(b_mixed.merged, true);
		test::eq(b_mixed.find_part("merged")!!.is_proto_leaf, false);
		test::eq(b_mixed.prototypes.len(), (sz)1);
		test::eq(b_mixed.instances.len(), (sz)2);
		tex::BakedInstanceSet* flat_torches = b_mixed.find_instance_set("town/torches")!!;
		test::eq(flat_torches.is_group_child, false);
		Mat4d actual_torches_xform = kmath::mat4d_from_trs(
			flat_torches.translation, flat_torches.rotation, flat_torches.scale);
		Vec3d probe_pt = { 1.0, 2.0, -3.0 };
		Vec3d exp_p = expected_torches_xform.mul_point(probe_pt);
		Vec3d act_p = actual_torches_xform.mul_point(probe_pt);
		test::eq_approx(act_p.x, exp_p.x, delta: 1e-6);
		test::eq_approx(act_p.y, exp_p.y, delta: 1e-6);
		test::eq_approx(act_p.z, exp_p.z, delta: 1e-6);

		// Empty instance set targeted by `part_name` returns BAKE_EMPTY_SCENE cleanly with zero leaks.
		SceneInstanceSet empty_set;
		empty_set.init(&tracker, mpid);
		mixed.set_instance_set("empty_insts", empty_set);
		test::@error(
			tex::bake_scene(&mixed, null, { .bake = { .res = 32 }, .part_name = "empty_insts" }, null, &tracker),
			tex::BAKE_EMPTY_SCENE
		);

		// 3. `single_atlas: true` on scene with root parts + instances skips scene-wide `shared_atlas`.
		mesh::Scene multi;
		multi.init(&tracker);
		defer multi.free();
		multi.set_part("p1", box.clone(&tracker));
		multi.set_part("p2", box.clone(&tracker));
		ProtoId p_multi = multi.intern_mesh_prototype(&box, "inst_box");
		SceneInstanceSet mset;
		mset.init(&tracker, p_multi);
		mset.transforms.push(mesh::instance_transform_identity());
		multi.set_instance_set("insts", mset);

		tex::BakedScene b_atlas = tex::bake_scene(
			&multi, null, { .bake = { .res = 32, .ao_samples = 0 }, .single_atlas = true }, null, &tracker)!!;
		defer b_atlas.free();
		test::eq(b_atlas.has_shared_atlas, false);
		test::eq(b_atlas.prototypes.len(), (sz)1);
		test::eq(b_atlas.instances.len(), (sz)1);

		// 4. `part_name` targeting a root SceneNamedInstanceSet isolates that instance set & prototype.
		tex::BakedScene b_target = tex::bake_scene(
			&multi, null, { .bake = { .res = 32, .ao_samples = 0 }, .part_name = "insts" }, null, &tracker)!!;
		defer b_target.free();
		test::eq(b_target.parts.len(), (sz)1);
		test::eq(b_target.parts[0].is_proto_leaf, true);
		test::eq(b_target.prototypes.len(), (sz)1);
		test::eq(b_target.instances.len(), (sz)1);
		test::eq(b_target.find_instance_set("insts")!!.name, "insts");

		// Targeting missing name still returns BAKE_PART_NOT_FOUND.
		test::@error(
			tex::bake_scene(&multi, null, { .bake = { .res = 32 }, .part_name = "missing" }, null, &tracker),
			tex::BAKE_PART_NOT_FOUND
		);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_direct_ktx2_instanced_scene_pipeline()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	String dir = "/tmp/kiln_w2b_ktx_inst";
	inst_bake_lint_helpers::remove_tree_quiet(dir);
	defer inst_bake_lint_helpers::remove_tree_quiet(dir);
	path::mkdir(dir, recursive: true)!!;

	mem::@scoped(&tracker)
	{
		char[] ktx_alb = inst_bake_lint_helpers::make_test_ktx2(&tracker, 8, 8, 180, 120, 80, 255, true);
		defer alloc::free(&tracker, ktx_alb);
		char[] ktx_nrm = inst_bake_lint_helpers::make_test_ktx2(&tracker, 8, 8, 128, 128, 255, 255, false);
		defer alloc::free(&tracker, ktx_nrm);
		char[] ktx_orm = inst_bake_lint_helpers::make_test_ktx2(&tracker, 8, 8, 255, 160, 0, 255, false);
		defer alloc::free(&tracker, ktx_orm);
		path::mkdir("/tmp/kiln_w2b_ktx_inst/brick", recursive: true)!!;
		file::save("/tmp/kiln_w2b_ktx_inst/brick/basecolor.ktx2", ktx_alb)!!;
		file::save("/tmp/kiln_w2b_ktx_inst/brick/normal.ktx2", ktx_nrm)!!;
		file::save("/tmp/kiln_w2b_ktx_inst/brick/orm.ktx2", ktx_orm)!!;

		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();
		ev.set_base_dir(dir);
		lang::EvalResult ev_res = ev.eval("material m_brick = load_mat(\"brick\")\n");
		defer ev_res.free();
		assert(ev_res.ok, "%s", ev_res.error);

		MatId mid = ev.scene.find_material("m_brick")!!;
		PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
		defer box.free();
		box.set_material(mid);
		ProtoId pid = ev.scene.intern_mesh_prototype(&box, "brick_block");

		SceneInstanceSet root_inst;
		root_inst.init(&tracker, pid);
		root_inst.transforms.push(mesh::instance_transform_identity());
		ev.scene.set_instance_set("walls", root_inst);

		// Instanced-only scene with direct KTX2 must trigger `scene_has_direct_textures`!
		test::eq(tex::scene_has_direct_textures(&ev.scene, &ev.tex_programs), true);
		test::eq(tex::scene_has_direct_textures(&ev.scene, &ev.tex_programs, "walls"), true);
		test::eq(tex::scene_has_direct_textures(&ev.scene, &ev.tex_programs, "other"), false);

		// `build_direct_scene` on instanced-only scene (normal, part_name, and merge_all).
		tex::BakedScene d_norm = tex::build_direct_scene(&ev.scene, &ev.tex_programs, { .lods = 2 }, &tracker)!!;
		defer d_norm.free();
		test::eq(d_norm.prototypes.len(), (sz)1);
		test::eq(d_norm.instances.len(), (sz)1);
		test::eq(d_norm.parts.len(), (sz)1);
		test::eq(d_norm.parts[0].is_proto_leaf, true);
		test::eq(d_norm.parts[0].lods.len(), (sz)1);
		test::eq(d_norm.find_shared_texture(mid)!!.raw_albedo_ktx2 == ktx_alb, true);

		tex::BakedScene d_part = tex::build_direct_scene(
			&ev.scene, &ev.tex_programs, { .part_name = "walls" }, &tracker)!!;
		defer d_part.free();
		test::eq(d_part.instances.len(), (sz)1);

		tex::BakedScene d_merge = tex::build_direct_scene(
			&ev.scene, &ev.tex_programs, { .merge_all = true }, &tracker)!!;
		defer d_merge.free();
		test::eq(d_merge.merged, false);
		test::eq(d_merge.instances.len(), (sz)1);

		// Group-child INSTANCES using direct KTX2 must also be detected and built.
		SceneGroup grp;
		grp.init(&tracker);
		SceneInstanceSet ginst;
		ginst.init(&tracker, pid);
		ginst.transforms.push(mesh::instance_transform_identity());
		grp.add_instances("parapet", ginst);
		ev.scene.set_group("keep", grp);
		(void)ev.scene.remove_instance_set("walls");

		test::eq(tex::scene_has_direct_textures(&ev.scene, &ev.tex_programs), true);
		test::eq(tex::scene_has_direct_textures(&ev.scene, &ev.tex_programs, "keep"), true);
		tex::BakedScene d_grp = tex::build_direct_scene(
			&ev.scene, &ev.tex_programs, { .part_name = "keep" }, &tracker)!!;
		defer d_grp.free();
		tex::BakedGroup* bg = d_grp.find_group("keep")!!;
		test::eq(bg.children.len(), (sz)1);
		test::eq(bg.children[0].kind, mesh::GroupChildKind.INSTANCES);
		test::eq(d_grp.instances[bg.children[0].inst_idx].is_group_child, true);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_lint_instancing_dedup_filtering_and_group_proto()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	mem::@scoped(&tracker)
	{
		mesh::Scene scene;
		scene.init(&tracker);
		defer scene.free();

		// World ground floor at (0,0,0): must NOT falsely intersect prototype at local (0,0,0).
		PolyMesh floor = mesh::prim_box(10.0, 0.2, 10.0, &tracker)!!;
		mesh::op_ground(&floor);
		scene.set_part("floor", floor);

		// Non-watertight prototype shared across 500 instances across two sets -> linted ONCE!
		PolyMesh sheet = mesh::prim_plane(1.0, 1.0, allocator: &tracker)!!;
		defer sheet.free();
		ProtoId bad_pid = scene.intern_mesh_prototype(&sheet, "panel");

		SceneInstanceSet s1;
		s1.init(&tracker, bad_pid);
		for (sz i = 0; i < 300; i++) s1.transforms.push(mesh::instance_transform_identity());
		scene.set_instance_set("panels_a", s1);

		SceneInstanceSet s2;
		s2.init(&tracker, bad_pid);
		for (sz i = 0; i < 200; i++) s2.transforms.push(mesh::instance_transform_identity());
		scene.set_instance_set("panels_b", s2);

		// Unused & hidden broken prototype must NOT be linted.
		ProtoId unref_pid = scene.intern_mesh_prototype(&sheet, "unused_sheet");
		SceneInstanceSet hidden_s;
		hidden_s.init(&tracker, unref_pid);
		hidden_s.transforms.push(mesh::instance_transform_identity());
		scene.set_instance_set("hidden_panels", hidden_s, hidden: true);

		SceneLintReport rep = mesh::lint_scene(&scene, mesh::default_lint_options(), &tracker);
		defer rep.free();

		// Only 2 parts linted (`floor` + 1 deduplicated `panel` prototype), 0 false intersections!
		test::eq(rep.total_parts, (sz)2);
		test::eq(rep.relations.len(), (sz)0);
		sz nw_count = 0;
		foreach (&iss : rep.issues)
		{
			if (iss.code == "non_watertight") nw_count++;
		}
		test::eq(nw_count, (sz)1);

		// Filtering by second root instance set `panels_b` must return non-empty report targeting `panels_b`.
		LintOptions only_b = mesh::default_lint_options();
		only_b.part_name = "panels_b";
		SceneLintReport rep_b = mesh::lint_scene(&scene, only_b, &tracker);
		defer rep_b.free();
		test::eq(inst_bake_lint_helpers::has_lint_issue(&rep_b, "panels_b", "non_watertight"), true);

		// GROUP prototype with internal intersecting leaves inside a visible SceneGroup.
		PolyMesh leg = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
		defer leg.free();
		mesh::op_ground(&leg);
		PolyMesh top = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
		defer top.free();
		mesh::op_ground(&top);
		mesh::op_move(&top, 0.0, 0.8, 0.0); // overlaps `leg` by 0.2m

		SceneGroup gproto;
		gproto.init(&tracker);
		defer gproto.free();
		gproto.add_mesh("leg", leg.clone(&tracker));
		gproto.add_mesh("top", top.clone(&tracker));
		ProtoId gp_id = scene.intern_group_prototype(&gproto, "stool");

		SceneGroup room;
		room.init(&tracker);
		SceneInstanceSet stools;
		stools.init(&tracker, gp_id);
		for (sz i = 0; i < 50; i++) stools.transforms.push(mesh::instance_transform_identity());
		room.add_instances("stools", stools);
		scene.set_group("room", room);

		LintOptions only_room = mesh::default_lint_options();
		only_room.part_name = "room";
		SceneLintReport rep_room = mesh::lint_scene(&scene, only_room, &tracker);
		defer rep_room.free();

		sz inter_cnt = 0;
		foreach (&iss : rep_room.issues)
		{
			if (iss.code == "intersecting") inter_cnt++;
		}
		test::eq(inter_cnt, (sz)1);
		test::eq(inst_bake_lint_helpers::has_lint_issue(&rep_room, "room/stools/leg", "intersecting"), true);

		// Empty/hidden-only instanced scene exercises early exit of `lint_scene` without leaks.
		mesh::Scene empty_sc;
		empty_sc.init(&tracker);
		defer empty_sc.free();
		ProtoId ep = empty_sc.intern_mesh_prototype(&leg, "ep");
		SceneInstanceSet hset;
		hset.init(&tracker, ep);
		hset.transforms.push(mesh::instance_transform_identity());
		empty_sc.set_instance_set("hidden_only", hset, hidden: true);
		SceneLintReport rep_empty = mesh::lint_scene(&empty_sc, mesh::default_lint_options(), &tracker);
		defer rep_empty.free();
		test::eq(rep_empty.total_parts, (sz)0);
	};

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
