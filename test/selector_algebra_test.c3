module kiln::selector_algebra_helpers;

import std::collections::list;
import std::core::test;

fn void assert_same_face_set(List {sz}* a, List {sz}* b)
{
	test::eq(a.len(), b.len());
	for (sz i = 0; i < a.len(); i++)
	{
		if (i > 0) test::lt((*a)[i - 1], (*a)[i]);
		test::eq((*a)[i], (*b)[i]);
	}
}

<* Tests for compound `FaceSelector` boolean algebra (`&`, `+`, `-`, `!`) across kernel, DSL, and character pipelines. *>
module kiln::selector_algebra_test @test;

import std::collections::list;
import std::core::mem::allocators;
import std::core::test;
import std::math;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::selector_algebra_helpers;

fn void test_kernel_rpn_set_laws_and_copy_independence()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		PolyMesh box = mesh::prim_box(2.0, 2.0, 2.0, &tracker)!!;
		defer box.free();

		FaceSelector a = { .kind = TOP };
		FaceSelector b = { .kind = FRONT };
		FaceSelector c = { .kind = RIGHT };
		FaceSelector all_sel = { .kind = ALL };

		FaceSelector not_a = mesh::face_sel_not(a)!!;
		FaceSelector not_b = mesh::face_sel_not(b)!!;
		FaceSelector a_or_b = mesh::face_sel_or(a, b)!!;
		FaceSelector a_and_b = mesh::face_sel_and(a, b)!!;
		FaceSelector a_sub_b = mesh::face_sel_sub(a, b)!!;

		// Value-copy independence check.
		FaceSelector a_or_b_copy = a_or_b;
		FaceSelector a_or_b_plus_c = mesh::face_sel_or(a_or_b_copy, c)!!;
		test::eq(mesh::face_selectors_equal(a_or_b, a_or_b_copy), true);
		test::eq(mesh::face_selectors_equal(a_or_b, a_or_b_plus_c), false);

		// De Morgan 1: !(A + B) == (!A) & (!B)
		FaceSelector dm1_l = mesh::face_sel_not(a_or_b)!!;
		FaceSelector dm1_r = mesh::face_sel_and(not_a, not_b)!!;
		List {sz} f_dm1_l = mesh::select_faces(&box, dm1_l, &tracker);
		defer f_dm1_l.free();
		List {sz} f_dm1_r = mesh::select_faces(&box, dm1_r, &tracker);
		defer f_dm1_r.free();
		kiln::selector_algebra_helpers::assert_same_face_set(&f_dm1_l, &f_dm1_r);
		test::eq(f_dm1_l.len(), (sz)4);

		// De Morgan 2: !(A & B) == (!A) + (!B)
		FaceSelector dm2_l = mesh::face_sel_not(a_and_b)!!;
		FaceSelector dm2_r = mesh::face_sel_or(not_a, not_b)!!;
		List {sz} f_dm2_l = mesh::select_faces(&box, dm2_l, &tracker);
		defer f_dm2_l.free();
		List {sz} f_dm2_r = mesh::select_faces(&box, dm2_r, &tracker);
		defer f_dm2_r.free();
		kiln::selector_algebra_helpers::assert_same_face_set(&f_dm2_l, &f_dm2_r);
		test::eq(f_dm2_l.len(), (sz)6);

		// A + !A == all
		FaceSelector taut = mesh::face_sel_or(a, not_a)!!;
		List {sz} f_taut = mesh::select_faces(&box, taut, &tracker);
		defer f_taut.free();
		List {sz} f_all = mesh::select_faces(&box, all_sel, &tracker);
		defer f_all.free();
		kiln::selector_algebra_helpers::assert_same_face_set(&f_taut, &f_all);

		// A & !A == empty
		FaceSelector contra = mesh::face_sel_and(a, not_a)!!;
		List {sz} f_contra = mesh::select_faces(&box, contra, &tracker);
		defer f_contra.free();
		test::eq(f_contra.len(), (sz)0);

		// A - B == A & !B, and (A + B) - B == A - B
		FaceSelector a_and_not_b = mesh::face_sel_and(a, not_b)!!;
		FaceSelector ab_sub_b = mesh::face_sel_sub(a_or_b, b)!!;
		List {sz} f_sub = mesh::select_faces(&box, a_sub_b, &tracker);
		defer f_sub.free();
		List {sz} f_and_not = mesh::select_faces(&box, a_and_not_b, &tracker);
		defer f_and_not.free();
		List {sz} f_ab_sub = mesh::select_faces(&box, ab_sub_b, &tracker);
		defer f_ab_sub.free();
		selector_algebra_helpers::assert_same_face_set(&f_sub, &f_and_not);
		selector_algebra_helpers::assert_same_face_set(&f_sub, &f_ab_sub);
		test::eq(f_sub.len(), (sz)1);

		// Test tmem allocation path inside active `@pool()` as well.
		@pool()
		{
			List {sz} t_sub = mesh::select_faces(&box, a_sub_b, tmem);
			test::eq(t_sub.len(), (sz)1);
			test::eq(t_sub[0], f_sub[0]);
		};
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_kernel_rpn_set_laws_on_humanoid_and_capacity()
{
	PolyMesh body = mesh::build_humanoid_base()!!;
	defer body.free();

	FaceSelector a = mesh::make_tag_selector("chest|abdomen")!!;
	FaceSelector b = { .kind = FRONT };
	FaceSelector c = { .kind = RIGHT };
	FaceSelector all_sel = { .kind = ALL };

	FaceSelector not_a = mesh::face_sel_not(a)!!;
	FaceSelector not_b = mesh::face_sel_not(b)!!;
	FaceSelector a_or_b = mesh::face_sel_or(a, b)!!;
	FaceSelector a_and_b = mesh::face_sel_and(a, b)!!;

	// De Morgan on complex anatomical mesh with tags + normals.
	{
		List {sz} l1 = mesh::select_faces(&body, mesh::face_sel_not(a_or_b)!!);
		defer l1.free();
		List {sz} r1 = mesh::select_faces(&body, mesh::face_sel_and(not_a, not_b)!!);
		defer r1.free();
		kiln::selector_algebra_helpers::assert_same_face_set(&l1, &r1);

		List {sz} l2 = mesh::select_faces(&body, mesh::face_sel_not(a_and_b)!!);
		defer l2.free();
		List {sz} r2 = mesh::select_faces(&body, mesh::face_sel_or(not_a, not_b)!!);
		defer r2.free();
		kiln::selector_algebra_helpers::assert_same_face_set(&l2, &r2);

		List {sz} l_taut = mesh::select_faces(&body, mesh::face_sel_or(a, not_a)!!);
		defer l_taut.free();
		List {sz} l_all = mesh::select_faces(&body, all_sel);
		defer l_all.free();
		kiln::selector_algebra_helpers::assert_same_face_set(&l_taut, &l_all);

		List {sz} l_empty = mesh::select_faces(&body, mesh::face_sel_and(a, not_a)!!);
		defer l_empty.free();
		test::eq(l_empty.len(), (sz)0);

		FaceSelector sub1 = mesh::face_sel_sub(a, c)!!;
		FaceSelector sub2 = mesh::face_sel_and(a, mesh::face_sel_not(c)!!)!!;
		FaceSelector sub3 = mesh::face_sel_sub(mesh::face_sel_or(a, c)!!, c)!!;
		List {sz} f1 = mesh::select_faces(&body, sub1);
		defer f1.free();
		List {sz} f2 = mesh::select_faces(&body, sub2);
		defer f2.free();
		List {sz} f3 = mesh::select_faces(&body, sub3);
		defer f3.free();
		kiln::selector_algebra_helpers::assert_same_face_set(&f1, &f2);
		kiln::selector_algebra_helpers::assert_same_face_set(&f1, &f3);
		test::gt(f1.len(), (sz)0);
		test::lt(f1.len(), mesh::select_faces(&body, a, tmem).len());
	}

	// Capacity boundary: exactly MAX_FACE_SEL_ATOMS (16) leaves succeeds; 17th fails with SELECTOR_TOO_COMPLEX.
	FaceSelector chain = { .kind = TOP };
	for (sz i = 1; i < mesh::MAX_FACE_SEL_ATOMS; i++)
	{
		chain = mesh::face_sel_or(chain, { .kind = FRONT })!!;
	}
	test::eq(chain.atom_count, (char)mesh::MAX_FACE_SEL_ATOMS);
	test::@error(mesh::face_sel_or(chain, { .kind = BACK }), mesh::SELECTOR_TOO_COMPLEX);
	test::@error(mesh::face_sel_and(chain, { .kind = BACK }), mesh::SELECTOR_TOO_COMPLEX);
	test::@error(mesh::face_sel_sub(chain, { .kind = BACK }), mesh::SELECTOR_TOO_COMPLEX);

	// Tag pool boundary: exceeding MAX_FACE_SEL_TAG_POOL (256) fails cleanly.
	char[100] big_buf;
	foreach (&ch : big_buf) *ch = 'x';
	String big_tag = (String)big_buf[..];
	FaceSelector t1 = mesh::make_tag_selector(big_tag)!!;
	FaceSelector t12 = mesh::face_sel_or(t1, t1)!!; // 200 bytes
	test::@error(mesh::face_sel_or(t12, t1), mesh::SELECTOR_TOO_COMPLEX);
}

fn void test_dsl_precedence_coercion_equality_and_errors()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
`a = top
b = sides
c = front
d = bottom

prec_a = !a & b + c - d
prec_b = (((!a) & b) + c) - d
eq_prec = (prec_a == prec_b)
ne_diff = (prec_a != (a + b))
eq_same = ((top + front) == (top + front))
ne_op   = ((top & front) != (top + front))
ne_tag  = (by_tag("chest") + by_tag("abdomen")) != (by_tag("chest") + by_tag("pelvis"))

paren_sel = (top + bottom) & !front
not_kw_sel = not front & sides
fn_and = sel_and(by_tag("chest"), not front, sides)
fn_or  = sel_or(top, bottom, front)
fn_sub = sel_sub(all, front)
fn_not = sel_not(front)

eq_not = (not front) == fn_not
eq_sub = (all - front) == fn_sub
eq_or  = (top + bottom + front) == fn_or

coerce_list = by_tag("chest") + ["abdomen"]
coerce_str  = front & "tag:chest"
coerce_lhs_list = ["chest"] + by_tag("abdomen")
bool_still_works = true && false
bool_or_works = true || false
`;
		EvalResult res = ev.eval(script);
		defer res.free();
		assert(res.ok, "DSL selector algebra failed: %s", res.error);

		test::eq(ev.vars.get_ref("eq_prec")!!.flag, true);
		test::eq(ev.vars.get_ref("ne_diff")!!.flag, true);
		test::eq(ev.vars.get_ref("eq_same")!!.flag, true);
		test::eq(ev.vars.get_ref("ne_op")!!.flag, true);
		test::eq(ev.vars.get_ref("ne_tag")!!.flag, true);
		test::eq(ev.vars.get_ref("eq_not")!!.flag, true);
		test::eq(ev.vars.get_ref("eq_sub")!!.flag, true);
		test::eq(ev.vars.get_ref("eq_or")!!.flag, true);
		test::eq(ev.vars.get_ref("bool_still_works")!!.flag, false);
		test::eq(ev.vars.get_ref("bool_or_works")!!.flag, true);

		// Verify compound selectors behave identically when evaluated against a tagged box.
		PolyMesh tagged_box = mesh::prim_box(1.0, 1.0, 1.0)!!;
		defer tagged_box.free();
		mesh::op_set_faces_tag(&tagged_box, { .kind = TOP }, "chest");
		mesh::op_set_faces_tag(&tagged_box, { .kind = FRONT }, "chest");
		mesh::op_set_faces_tag(&tagged_box, { .kind = BOTTOM }, "abdomen");

		FaceSelector cl = *ev.vars.get_ref("coerce_list")!!.face_sel;
		FaceSelector cl_lhs = *ev.vars.get_ref("coerce_lhs_list")!!.face_sel;
		FaceSelector cs = *ev.vars.get_ref("coerce_str")!!.face_sel;
		FaceSelector ps = *ev.vars.get_ref("paren_sel")!!.face_sel;
		FaceSelector nks = *ev.vars.get_ref("not_kw_sel")!!.face_sel;

		test::eq(mesh::select_faces(&tagged_box, cl, tmem).len(), (sz)3);
		test::eq(mesh::select_faces(&tagged_box, cl_lhs, tmem).len(), (sz)3);
		test::eq(mesh::select_faces(&tagged_box, cs, tmem).len(), (sz)1);
		test::eq(mesh::select_faces(&tagged_box, ps, tmem).len(), (sz)2);
		test::eq(mesh::select_faces(&tagged_box, nks, tmem).len(), (sz)3);

		// Non-selector `&` errors cleanly.
		EvalResult bad_num = ev.eval("x = 1 & 2");
		defer bad_num.free();
		test::eq(bad_num.ok, false);
		test::eq(bad_num.error.contains("'&' requires face selectors"), true);

		EvalResult bad_bool = ev.eval("x = true & false");
		defer bad_bool.free();
		test::eq(bad_bool.ok, false);
		test::eq(bad_bool.error.contains("'&' requires face selectors"), true);

		// Shader `&` inside material block fails cleanly with shader compile error.
		EvalResult bad_shader = ev.eval(
`material m {
  out = pbr("#ffffff", rough = (by & 0.5))
}`
		);
		defer bad_shader.free();
		test::eq(bad_shader.ok, false);
		test::eq(bad_shader.error.contains("material shaders"), true);

		// Complexity overflow in DSL reports clean error.
		EvalResult too_deep = ev.eval(
`s = top + front + back + left + right + sides + top + bottom + front + back + left + right + sides + top + bottom + front + back`
		);
		defer too_deep.free();
		test::eq(too_deep.ok, false);
		test::eq(too_deep.error.contains("maximum complexity"), true);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_character_pipeline_and_mesh_ops_with_compound_selectors()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`material skin = color("#d6a587") | roughness(0.55)
material vest_mat = color("#334455") | roughness(0.6)
material trim_mat = color("#cc9933") | metallic(0.8)

body = humanoid_base(height=1.75, include_eyes=true, subdivs=1) | mat(skin)

# Open-front vest: subtract center front slit box from chest
vest = body | extract(by_tag("chest") - by_box((-0.05, 0.8, 0.0), (0.05, 1.5, 0.4)), offset=0.010, thickness=0.005, border_smooth=3) | mat(vest_mat)
full_chest = body | extract(by_tag("chest"), offset=0.010, thickness=0.005, border_smooth=3)

# Right vs left chest flank centers via directional intersection
chest_r = body | region_center(by_tag("chest") & right)
chest_l = body | region_center(by_tag("chest") & left)

# Right vs left iris centers via box half-space intersection
iris_r = body | region_center(by_tag("eye_iris") & by_box((0.0, 1.0, 0.0), (0.3, 2.0, 0.5)))
iris_l = body | region_center(by_tag("eye_iris") & by_box((-0.3, 1.0, 0.0), (0.0, 2.0, 0.5)))

# Also test mat/tag/extrude/inset/silhouette/uv_weight/shell/by_mat/by_normal with compound selectors
tagged_box = box(1.0)
  | tag("band", faces=sides & !front)
  | mat(trim_mat, faces=by_tag("band") + top)
  | uv_weight(2.0, faces=by_mat(trim_mat) & by_normal((0, 1, 0), 20))

crate = box(1.0)
  | tag("band", faces=sides & !front)
  | mat(trim_mat, faces=by_tag("band") + top)
  | extrude(top & !front, 0.2)
  | inset(front + back, 0.1, depth=-0.05)

shelled_box = box(1.0) | shell(0.1, open=top + bottom)

shaped_col = cyl(0.25, 1.2, segs=16)
  | silhouette(sides & !back, [(0.0, 1.0), (0.5, 1.3), (1.0, 1.0)])
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "Character pipeline script failed: %s", res.error);

	// Watertight 2-manifold open-front vest with fewer faces than full chest extraction.
	PolyMesh* vest = &ev.scene.find_part("vest")!!.mesh;
	PolyMesh* full_chest = &ev.scene.find_part("full_chest")!!.mesh;
	MeshInvariants vest_inv = mesh::check_invariants(vest);
	test::eq(vest_inv.ok, true);
	test::eq(vest_inv.watertight, true);
	test::eq(vest_inv.non_manifold_edges, (sz)0);
	test::gt(vest.faces.len(), (sz)0);
	test::lt(vest.faces.len(), full_chest.faces.len());

	// Symmetric chest flanks and iris centers.
	Value* cr = ev.vars.get_ref("chest_r")!!;
	Value* cl = ev.vars.get_ref("chest_l")!!;
	test::gt(cr.elems.get_ref(0).num, 0.05);
	test::lt(cl.elems.get_ref(0).num, -0.05);
	test::eq_approx(cr.elems.get_ref(0).num, -cl.elems.get_ref(0).num, delta: 1e-5);
	test::eq_approx(cr.elems.get_ref(1).num, cl.elems.get_ref(1).num, delta: 1e-5);
	test::eq_approx(cr.elems.get_ref(2).num, cl.elems.get_ref(2).num, delta: 1e-5);

	Value* ir = ev.vars.get_ref("iris_r")!!;
	Value* il = ev.vars.get_ref("iris_l")!!;
	test::gt(ir.elems.get_ref(0).num, 0.01);
	test::lt(il.elems.get_ref(0).num, -0.01);
	test::eq_approx(ir.elems.get_ref(0).num, -il.elems.get_ref(0).num, delta: 1e-5);
	test::eq_approx(ir.elems.get_ref(1).num, il.elems.get_ref(1).num, delta: 1e-5);
	test::eq_approx(ir.elems.get_ref(2).num, il.elems.get_ref(2).num, delta: 1e-5);

	// Verify per-face tags, materials, and UV weights applied by compound selectors.
	PolyMesh* tbox = &ev.scene.find_part("tagged_box")!!.mesh;
	MatId trim_id = ev.scene.find_material("trim_mat")!!;
	sz band_count = 0;
	sz trim_count = 0;
	sz weighted_count = 0;
	for (sz fi = 0; fi < tbox.faces.len(); fi++)
	{
		if (tbox.faces[fi].region_id != 0 && tbox.region_name(tbox.faces[fi].region_id) == "band") band_count++;
		if (tbox.faces[fi].material == trim_id) trim_count++;
		if (tbox.face_uv_weight(fi) > 1.5f) weighted_count++;
	}
	test::eq(band_count, (sz)3);     // back, left, right
	test::eq(trim_count, (sz)4);     // back, left, right, top
	test::eq(weighted_count, (sz)1); // top only

	// Compound face selector passed to bevel() fails cleanly (only `all` coerces to edge selector).
	EvalResult bad_bevel = ev.eval("bad = box(1) | bevel(top & front, 0.05)");
	defer bad_bevel.free();
	test::eq(bad_bevel.ok, false);
	test::eq(bad_bevel.error.contains("edge selector"), true);

	// Shelled, extruded/inset crate, and silhouette meshes remain valid watertight solids.
	PolyMesh* shelled = &ev.scene.find_part("shelled_box")!!.mesh;
	MeshInvariants sh_inv = mesh::check_invariants(shelled);
	test::eq(sh_inv.ok, true);
	test::eq(sh_inv.watertight, true);
	test::eq(sh_inv.genus, 1);

	PolyMesh* crate = &ev.scene.find_part("crate")!!.mesh;
	MeshInvariants crate_inv = mesh::check_invariants(crate);
	test::eq(crate_inv.ok, true);
	test::eq(crate_inv.watertight, true);
	test::gt(crate.faces.len(), (sz)6);

	PolyMesh* col = &ev.scene.find_part("shaped_col")!!.mesh;
	MeshInvariants col_inv = mesh::check_invariants(col);
	test::eq(col_inv.ok, true);
	test::eq(col_inv.watertight, true);
}
