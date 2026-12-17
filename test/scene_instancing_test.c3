module kiln_scene_instancing_test @test;

import std::core::mem;
import std::core::mem::allocators;
import std::core::test;
import std::math;
import kiln::kmath;
import kiln::mesh;

fn void test_instance_transform_and_set_trs()
{
	InstanceTransform ident = mesh::instance_transform_identity();
	test::eq_approx(ident.translation.x, 0.0, delta: 1e-12);
	test::eq_approx(ident.translation.y, 0.0, delta: 1e-12);
	test::eq_approx(ident.translation.z, 0.0, delta: 1e-12);
	test::eq_approx(ident.rotation.w, 1.0, delta: 1e-12);
	test::eq_approx(ident.scale.x, 1.0, delta: 1e-12);
	test::eq_approx(ident.scale.y, 1.0, delta: 1e-12);
	test::eq_approx(ident.scale.z, 1.0, delta: 1e-12);
	test::eq(ident.has_color, false);
	test::eq_approx(ident.color.x, 1.0f, delta: 1e-6f);
	test::eq_approx(ident.color.w, 1.0f, delta: 1e-6f);
	test::eq(ident.local_matrix().is_identity(), true);

	InstanceTransform tr = {
		.translation = { 2.0, 3.0, 4.0 },
		.rotation = kmath::quat_from_euler_deg({ 0.0, 90.0, 0.0 }),
		.scale = { 2.0, 1.0, 1.0 },
		.has_color = true,
		.color = { 0.25f, 0.5f, 0.75f, 1.0f },
	};
	Vec3d pt = tr.local_matrix().mul_point({ 1.0, 0.0, 0.0 });
	test::eq_approx(pt.x, 2.0, delta: 1e-9);
	test::eq_approx(pt.y, 3.0, delta: 1e-9);
	test::eq_approx(pt.z, 2.0, delta: 1e-9);

	SceneInstanceSet set;
	set.init(mem, 7);
	defer set.free();
	test::eq(set.proto_id, (ProtoId)7);
	set.move(1.0, 0.0, 0.0);
	set.rot(0.0, 90.0, 0.0);
	set.apply_scale(2.0, 3.0, 4.0)!!;
	test::eq_approx(set.translation.x, 0.0, delta: 1e-9);
	test::eq_approx(set.translation.z, -4.0, delta: 1e-9);
	test::eq_approx(set.scale.x, 2.0, delta: 1e-9);
	test::eq_approx(set.scale.y, 3.0, delta: 1e-9);
	test::eq_approx(set.scale.z, 4.0, delta: 1e-9);
	test::@error(set.apply_scale(0.0, 1.0, 1.0), mesh::INVALID_OP_ARGS);
	test::@error(set.apply_scale(1.0, double::nan, 1.0), mesh::INVALID_OP_ARGS);
	test::@error(set.apply_scale(1.0, 1.0, double::inf), mesh::INVALID_OP_ARGS);
}

fn void test_prototype_interning_mesh_dedup_and_divergence()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	test::@error(scene.find_prototype(mesh::INVALID_PROTO), mesh::PART_NOT_FOUND);
	test::@error(scene.find_prototype(0), mesh::PART_NOT_FOUND);

	PolyMesh a = mesh::prim_box(1.0, 2.0, 1.0, mem)!!;
	defer a.free();
	a.set_region_tag("body");
	a.set_edge_crease(0, 1, 0.8);
	a.set_edge_crease(2, 3, 0.5);
	a.extras.set("lod", "0");

	PolyMesh b = mesh::prim_box(1.0, 2.0, 1.0, mem)!!;
	defer b.free();
	b.set_region_tag("body");
	// Opposite insertion order of creases must still hash identically and deduplicate.
	b.set_edge_crease(2, 3, 0.5);
	b.set_edge_crease(0, 1, 0.8);
	b.extras.set("lod", "0");
	// Signed -0.0 in vertex coordinate must match +0.0.
	b.verts.push({ -0.0, 0.0, 0.0 });
	a.verts.push({ 0.0, 0.0, 0.0 });

	ProtoId id_a = scene.intern_mesh_prototype(&a, "crate_a");
	ProtoId id_b = scene.intern_mesh_prototype(&b, "crate_b");
	test::eq(id_a, (ProtoId)0);
	test::eq(id_b, id_a);
	test::eq(scene.prototypes.len(), (sz)1);

	ScenePrototype* found = scene.find_prototype(id_a)!!;
	test::eq(found.kind, ProtoKind.MESH);
	test::eq(found.name, "crate_a");

	// Diverge smooth_shading -> new prototype.
	PolyMesh c = b.clone(mem);
	defer c.free();
	c.smooth_shading = !c.smooth_shading;
	ProtoId id_c = scene.intern_mesh_prototype(&c, "crate_flat");
	test::ne(id_c, id_a);

	// Diverge uvs_auto -> new prototype.
	PolyMesh d = b.clone(mem);
	defer d.free();
	d.uvs_auto = !d.uvs_auto;
	ProtoId id_d = scene.intern_mesh_prototype(&d);
	test::ne(id_d, id_a);
	test::ne(id_d, id_c);

	// Diverge face material -> new prototype.
	PolyMesh e = b.clone(mem);
	defer e.free();
	e.set_material(2);
	ProtoId id_e = scene.intern_mesh_prototype(&e);
	test::ne(id_e, id_a);

	// Diverge collider -> new prototype.
	PolyMesh f = b.clone(mem);
	defer f.free();
	f.collider = BOX;
	ProtoId id_f = scene.intern_mesh_prototype(&f);
	test::ne(id_f, id_a);

	// Diverge edge crease weight -> new prototype.
	PolyMesh g = b.clone(mem);
	defer g.free();
	g.set_edge_crease(0, 1, 0.9);
	ProtoId id_g = scene.intern_mesh_prototype(&g);
	test::ne(id_g, id_a);

	// Diverge extras -> new prototype.
	PolyMesh h = b.clone(mem);
	defer h.free();
	h.extras.set("lod", "1");
	ProtoId id_h = scene.intern_mesh_prototype(&h);
	test::ne(id_h, id_a);

	// Diverge pivot -> new prototype.
	PolyMesh p = b.clone(mem);
	defer p.free();
	p.pivot = { 0.0, -1.0, 0.0 };
	ProtoId id_p = scene.intern_mesh_prototype(&p);
	test::ne(id_p, id_a);

	// Diverge face.smooth_mode, face.uv_weight, region_names, uvs, and anims -> each new prototype.
	PolyMesh sm_face = b.clone(mem);
	defer sm_face.free();
	sm_face.faces[0].smooth_mode = FLAT;
	test::ne(scene.intern_mesh_prototype(&sm_face), id_a);

	PolyMesh uv_wt = b.clone(mem);
	defer uv_wt.free();
	uv_wt.set_uv_weight(2.0f, { 0 });
	test::ne(scene.intern_mesh_prototype(&uv_wt), id_a);

	PolyMesh reg = b.clone(mem);
	defer reg.free();
	reg.set_region_tag("top", { 0 });
	test::ne(scene.intern_mesh_prototype(&reg), id_a);

	PolyMesh uv_mod = b.clone(mem);
	defer uv_mod.free();
	uv_mod.uvs[0] = { 9.0f, 9.0f };
	test::ne(scene.intern_mesh_prototype(&uv_mod), id_a);

	AnimTrackDef tr_m;
	tr_m.init(mem, NODE_TRANSLATION);
	tr_m.add_key(0.0f, { 0.0f, 0.0f, 0.0f, 0.0f });
	AnimDef def_m;
	def_m.init(mem, "m_anim", duration: 1.0f);
	def_m.add_track(tr_m);
	NodeAnimBinding bind_m;
	bind_m.init(mem, def_m);
	PolyMesh anim_m = b.clone(mem);
	defer anim_m.free();
	anim_m.add_anim(bind_m);
	test::ne(scene.intern_mesh_prototype(&anim_m), id_a);

	test::eq(scene.prototypes.len(), (sz)13);
}

fn void test_prototype_interning_group_dedup_and_divergence()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	PolyMesh leaf = mesh::prim_box(1.0, 1.0, 1.0, mem)!!;
	defer leaf.free();
	ProtoId leaf_pid = scene.intern_mesh_prototype(&leaf, "leaf");

	SceneGroup g1;
	g1.init(mem);
	defer g1.free();
	g1.move(1.0, 2.0, 3.0);
	g1.extras.set("kind", "assembly");
	g1.add_mesh("trunk", leaf.clone(mem));
	SceneInstanceSet sub_inst;
	sub_inst.init(mem, leaf_pid);
	sub_inst.transforms.push(mesh::instance_transform_identity());
	g1.add_instances("leaves", sub_inst);

	SceneGroup g2 = g1.clone(mem);
	defer g2.free();

	ProtoId gid1 = scene.intern_group_prototype(&g1, "tree_a");
	ProtoId gid2 = scene.intern_group_prototype(&g2, "tree_b");
	test::eq(gid1, gid2);
	test::eq(scene.find_prototype(gid1)!!.kind, ProtoKind.GROUP);

	SceneGroup g3 = g1.clone(mem);
	defer g3.free();
	g3.move(0.5, 0.0, 0.0);
	ProtoId gid3 = scene.intern_group_prototype(&g3, "tree_shifted");
	test::ne(gid3, gid1);
}

fn void test_scene_instance_set_crud_visibility_aabb_and_clone()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	PolyMesh box = mesh::prim_box(2.0, 2.0, 2.0, mem)!!; // [-1, 1]^3
	defer box.free();
	ProtoId pid = scene.intern_mesh_prototype(&box, "unit2");

	SceneInstanceSet inst;
	inst.init(mem, pid);
	inst.move(10.0, 0.0, 0.0);
	for (sz i = 0; i < 1000; i++)
	{
		InstanceTransform tr = mesh::instance_transform_identity();
		tr.translation = { (double)i * 0.5, 0.0, 0.0 };
		inst.transforms.push(tr);
	}
	scene.set_instance_set("posts", inst);
	test::eq(scene.has_item("posts"), true);
	test::eq(scene.has_visible_geometry(), true);
	test::eq(scene.last_part, "posts");
	test::eq(scene.find_instance_set("posts")!!.inst.transforms.len(), (sz)1000);
	test::@error(scene.find_instance_set("missing"), mesh::INSTANCE_NOT_FOUND);

	// Expected X range: 10 + [-1, 999 * 0.5 + 1] = [9.0, 510.5]; Y, Z: [-1, 1].
	Aabb3d box_aabb = scene.aabb();
	test::eq(box_aabb.valid, true);
	test::eq_approx(box_aabb.min.x, 9.0, delta: 1e-9);
	test::eq_approx(box_aabb.max.x, 510.5, delta: 1e-9);
	test::eq_approx(box_aabb.min.y, -1.0, delta: 1e-9);
	test::eq_approx(box_aabb.max.y, 1.0, delta: 1e-9);

	// Hiding instance set updates visibility & bounds.
	test::eq(scene.set_hidden("posts", true), true);
	test::eq(scene.has_visible_geometry(), false);
	test::eq(scene.aabb().valid, false);
	test::eq(scene.set_hidden("posts", false), true);
	test::eq(scene.has_visible_geometry(), true);

	// Add a group containing GroupChildKind::INSTANCES.
	SceneGroup grp;
	grp.init(mem);
	grp.move(0.0, 5.0, 0.0);
	SceneInstanceSet child_inst;
	child_inst.init(mem, pid);
	InstanceTransform tr_top = mesh::instance_transform_identity();
	tr_top.translation = { 0.0, 1.0, 0.0 };
	child_inst.transforms.push(tr_top);
	grp.add_instances("cap", child_inst);
	scene.set_group("tower", grp);

	Aabb3d with_grp = scene.aabb();
	test::eq_approx(with_grp.max.y, 7.0, delta: 1e-9);

	// Clone preserves prototypes 1:1 and isolates instances & groups.
	Scene snap = scene.clone(mem);
	defer snap.free();
	test::eq(snap.prototypes.len(), scene.prototypes.len());
	test::eq(snap.find_instance_set("posts")!!.inst.proto_id, pid);
	test::eq(snap.find_group("tower")!!.group.has_geometry(&snap), true);

	// Mutual exclusion: set_part / set_group / set_instance_set replace same-named items.
	scene.set_part("posts", box.clone(mem));
	test::@error(scene.find_instance_set("posts"), mesh::INSTANCE_NOT_FOUND);
	test::eq(scene.find_part("posts")!!.name, "posts");

	SceneInstanceSet repl;
	repl.init(mem, pid);
	repl.transforms.push(mesh::instance_transform_identity());
	scene.set_instance_set("posts", repl);
	test::@error(scene.find_part("posts"), mesh::PART_NOT_FOUND);
	test::eq(scene.find_instance_set("posts")!!.inst.transforms.len(), (sz)1);

	SceneGroup repl_grp;
	repl_grp.init(mem);
	scene.set_group("posts", repl_grp);
	test::@error(scene.find_instance_set("posts"), mesh::INSTANCE_NOT_FOUND);

	// Snap remained untouched.
	test::eq(snap.find_instance_set("posts")!!.inst.transforms.len(), (sz)1000);
	test::eq(snap.remove_instance_set("posts"), true);
	test::eq(snap.remove_instance_set("posts"), false);
}

fn void test_instance_set_animations_materialize()
{
	Scene scene;
	scene.init(mem);
	defer scene.free();

	PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0, mem)!!;
	defer box.free();
	ProtoId pid = scene.intern_mesh_prototype(&box, "unit");

	AnimTrackDef tr_root;
	tr_root.init(mem, NODE_TRANSLATION);
	tr_root.add_key(0.0f, { 0.0f, 0.0f, 0.0f, 0.0f });
	tr_root.add_key(1.0f, { 0.0f, 2.0f, 0.0f, 0.0f });
	AnimDef def_root;
	def_root.init(mem, "hover", duration: 1.0f, loop: true, space: RELATIVE);
	def_root.add_track(tr_root);
	NodeAnimBinding bind_root;
	bind_root.init(mem, def_root);

	SceneInstanceSet root_set;
	root_set.init(mem, pid);
	root_set.move(3.0, 4.0, 5.0);
	root_set.transforms.push(mesh::instance_transform_identity());
	root_set.add_anim(bind_root);
	scene.set_instance_set("floaters", root_set);

	AnimTrackDef tr_child;
	tr_child.init(mem, NODE_TRANSLATION);
	tr_child.add_key(0.0f, { 0.0f, 0.0f, 0.0f, 0.0f });
	tr_child.add_key(1.0f, { 1.0f, 0.0f, 0.0f, 0.0f });
	AnimDef def_child;
	def_child.init(mem, "hover", duration: 1.0f, loop: true, space: RELATIVE);
	def_child.add_track(tr_child);
	NodeAnimBinding bind_child;
	bind_child.init(mem, def_child);

	SceneGroup grp;
	grp.init(mem);
	SceneInstanceSet child_set;
	child_set.init(mem, pid);
	child_set.move(0.0, 1.0, 0.0);
	child_set.transforms.push(mesh::instance_transform_identity());
	child_set.add_anim(bind_child);
	grp.add_instances("child_inst", child_set);
	scene.set_group("rig", grp);

	test::eq(scene.has_any_bindings(), true);
	test::eq(scene.has_node_animation_at("floaters", "floaters"), true);
	test::eq(scene.has_node_animation_at("rig/child_inst", "child_inst"), true);
	test::eq(scene.find_group("rig")!!.group.has_any_animations(), true);

	scene.materialize_animations();
	AnimClip* clip = scene.find_animation("hover")!!;
	test::eq(clip.channels.len(), (sz)2);

	SampledNodeTrs s_root = clip.sample_node("floaters", 0.5f);
	test::eq(s_root.has_translation, true);
	test::eq_approx(s_root.translation.x, 3.0f, delta: 1e-5f);
	test::eq_approx(s_root.translation.y, 5.0f, delta: 1e-5f);
	test::eq_approx(s_root.translation.z, 5.0f, delta: 1e-5f);

	SampledNodeTrs s_child = clip.sample_node("rig/child_inst", 0.5f);
	test::eq(s_child.has_translation, true);
	test::eq_approx(s_child.translation.x, 0.5f, delta: 1e-5f);
	test::eq_approx(s_child.translation.y, 1.0f, delta: 1e-5f);
}

fn void test_scene_instancing_zero_leaks_tracking_allocator()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		Scene scene;
		scene.init(&tracker);
		defer scene.free();

		PolyMesh box = mesh::prim_box(1.0, 1.0, 1.0, &tracker)!!;
		defer box.free();
		box.set_edge_crease(0, 1, 0.75);
		box.extras.set("tag", `"prop"`);

		ProtoId pid1 = scene.intern_mesh_prototype(&box, "box_a");
		ProtoId pid2 = scene.intern_mesh_prototype(&box, "box_b");
		test::eq(pid1, pid2);

		SceneGroup proto_grp;
		proto_grp.init(&tracker);
		defer proto_grp.free();
		proto_grp.add_mesh("part", box.clone(&tracker));
		ProtoId gpid = scene.intern_group_prototype(&proto_grp, "grp_proto");

		SceneInstanceSet s1;
		s1.init(&tracker, pid1);
		s1.extras.set("inst", "true");
		s1.transforms.push(mesh::instance_transform_identity());
		scene.set_instance_set("boxes", s1);

		SceneInstanceSet s2;
		s2.init(&tracker, gpid);
		s2.transforms.push(mesh::instance_transform_identity());
		SceneGroup holder;
		holder.init(&tracker);
		holder.add_instances("nested", s2);
		scene.set_group("holder", holder);

		AnimTrackDef tr;
		tr.init(&tracker, NODE_ROTATION);
		tr.add_key(0.0f, { 0.0f, 0.0f, 0.0f, 1.0f });
		tr.add_key(1.0f, { 0.0f, 1.0f, 0.0f, 0.0f });
		AnimDef def;
		def.init(&tracker, "spin", duration: 1.0f, loop: true);
		def.add_track(tr);
		NodeAnimBinding bind;
		bind.init(&tracker, def);
		scene.find_instance_set("boxes")!!.inst.add_anim(bind);

		scene.materialize_animations();
		Aabb3d bounds = scene.aabb();
		test::eq(bounds.valid, true);

		Scene cloned = scene.clone(&tracker);
		defer cloned.free();
		test::eq(cloned.remove_instance_set("boxes"), true);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
