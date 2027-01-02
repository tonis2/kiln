module kiln_eval_test @test;

import std::core::test;
import std::core::mem::allocators;
import std::math;
import kiln::kmath;
import kiln::mesh;
import kiln::lang;
import kiln::sandbox;

fn void test_full_multipart_prop_script()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String clean_script =
`# Multi-part industrial lantern crate prop
w = 1.0
h = 0.6
d = 0.8

material crate_wood = preset("oak_wood")
material trim_steel = preset("painted_metal", color="#2f3b48")
material lamp_glow = pbr(color="#fff4d6", rough=0.2, metal=0.0)
  | emissive("#ffcc66", strength=3.0)

def corner_post(r=0.04, ph=h) =
  cyl(r, ph, segs=12, axis=y)
  | mat(trim_steel)

# Temporary helper mesh must NOT enter scene.parts
_guide = box(w, h, d) | ground()

body = box(w, h, d)
  | ground()
  | mat(crate_wood)

# Lid stacked directly on top of body with a tiny gap
lid = box(w + 0.04, 0.08, d + 0.04)
  | on(body, gap=0.01)
  | mat(crate_wood)

# Mirror one corner leg across X then Z
_leg_proto = box(0.1, 0.1, 0.1)
  | align(x, min, 0.35)
  | align(y, max, body.min.y)
  | align(z, min, 0.25)
  | mat(trim_steel)
legs = _leg_proto | mirror(x) | mirror(z)

# Linear array of slats across lid
slats = box(0.08, 0.02, d)
  | on("lid")
  | align(x, min, -0.4)
  | array(5, 0.2, 0, 0)
  | mat(trim_steel)

# Radial ring of decorative studs around a lantern cap
lantern_base = torus(0.14, 0.03, major_segs=16, minor_segs=8, axis=y)
  | on(lid)
  | mat(trim_steel)
lantern_bulb = sphere(0.10, segs=16, rings=10)
  | on(lantern_base)
  | mat(lamp_glow)
studs = box(0.02, 0.02, 0.02)
  | radial(6, r=0.14, axis=y)
  | align(y, min, lid.max.y)
  | mat(trim_steel)

# List comprehension with macro default + merge()
_corners = [(-0.46, -0.36), (0.46, -0.36), (-0.46, 0.36), (0.46, 0.36)]
posts = [
  corner_post() | align(y, min, body.min.y) | move(c.x, 0, c.y)
  for c in _corners
] | merge()

top_y = body.max.y
lid_top = lid.max.y
`;
	EvalResult res = ev.eval(clean_script);
	defer res.free();

	test::eq(res.ok, true);
	test::eq(res.error.len, 0);
	test::eq(res.warnings.len(), 0);

	// `_guide` and `_leg_proto` must NOT be in scene.parts.
	test::@error(ev.scene.find_part("_guide"), mesh::PART_NOT_FOUND);
	test::@error(ev.scene.find_part("_leg_proto"), mesh::PART_NOT_FOUND);
	test::eq(ev.scene.parts.len(), 8);
	test::eq(res.modified_parts.len(), 8);

	// Check body grounded at y = 0..0.6
	ScenePart* body = ev.scene.find_part("body")!!;
	Aabb3d body_bb = body.mesh.aabb();
	test::eq_approx(body_bb.min.y, 0.0, delta: 1e-6);
	test::eq_approx(body_bb.max.y, 0.6, delta: 1e-6);
	test::eq(mesh::check_invariants(&body.mesh).ok, true);

	// Check lid sits on body + 0.01 gap -> y in [0.61, 0.69]
	ScenePart* lid = ev.scene.find_part("lid")!!;
	Aabb3d lid_bb = lid.mesh.aabb();
	test::eq_approx(lid_bb.min.y, 0.61, delta: 1e-6);
	test::eq_approx(lid_bb.max.y, 0.69, delta: 1e-6);
	test::eq(mesh::check_invariants(&lid.mesh).ok, true);

	// Check body.max.y and lid.max.y scalar bindings
	test::eq_approx(ev.vars["top_y"]!!.num, 0.6, delta: 1e-6);
	test::eq_approx(ev.vars["lid_top"]!!.num, 0.69, delta: 1e-6);

	// Check legs mirrored into 4 disjoint boxes (4 * 6 = 24 faces)
	ScenePart* legs = ev.scene.find_part("legs")!!;
	test::eq(legs.mesh.faces.len(), 24);
	test::eq(mesh::check_invariants(&legs.mesh).ok, true);

	// Check slats array (5 boxes = 30 faces) resting on lid.max.y
	ScenePart* slats = ev.scene.find_part("slats")!!;
	test::eq(slats.mesh.faces.len(), 30);
	test::eq_approx(slats.mesh.aabb().min.y, 0.69, delta: 1e-6);

	// Check studs radial (6 boxes = 36 faces)
	ScenePart* studs = ev.scene.find_part("studs")!!;
	test::eq(studs.mesh.faces.len(), 36);
	test::eq(mesh::check_invariants(&studs.mesh).ok, true);

	// Check posts merged from 4 cylinders
	ScenePart* posts = ev.scene.find_part("posts")!!;
	test::eq(mesh::check_invariants(&posts.mesh).ok, true);

	// Check lantern_base genus-1 torus and emissive bulb material
	ScenePart* lbase = ev.scene.find_part("lantern_base")!!;
	MeshInvariants lbase_inv = mesh::check_invariants(&lbase.mesh);
	test::eq(lbase_inv.ok, true);
	test::eq(lbase_inv.genus, 1);

	MatId glow_id = ev.scene.find_material("lamp_glow")!!;
	MaterialDef glow_mat = ev.scene.material_of(glow_id);
	test::eq_approx(glow_mat.emissive_strength, 3.0, delta: 1e-5);
	test::gt(glow_mat.emissive.x, 0.9f);
}

fn void test_stateful_multiturn_macros_and_vars()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	// Turn 1: define scalar `w`, material, and `def` macro referencing `w` as default
	EvalResult r1 = ev.eval(
`w = 2.0
material steel = preset("brushed_steel")
def pillar(r=0.25, h=w) = cyl(r, h, segs=16) | ground() | mat(steel)
`);
	defer r1.free();
	test::eq(r1.ok, true);
	test::eq(ev.scene.parts.len(), 0);

	// Turn 2: call macro defined in Turn 1 (AST must stay alive in retained_programs!)
	EvalResult r2 = ev.eval(
`p1 = pillar()
p2 = pillar(r=0.5, h=w * 1.5) | move(3, 0, 0)
`);
	defer r2.free();
	test::eq(r2.ok, true);
	test::eq(r2.modified_parts.len(), 2);

	Aabb3d bb1 = ev.scene.find_part("p1")!!.mesh.aabb();
	test::eq_approx(bb1.min.y, 0.0, delta: 1e-6);
	test::eq_approx(bb1.max.y, 2.0, delta: 1e-6);

	Aabb3d bb2 = ev.scene.find_part("p2")!!.mesh.aabb();
	test::eq_approx(bb2.max.y, 3.0, delta: 1e-6);
	test::eq_approx(bb2.center().x, 3.0, delta: 1e-6);

	// Turn 3: mutate `w` and reuse macro + reference `p1` from scene
	EvalResult r3 = ev.eval(
`w = 0.5
cap = pillar(r=0.2) | on(p1)
`);
	defer r3.free();
	test::eq(r3.ok, true);

	Aabb3d cap_bb = ev.scene.find_part("cap")!!.mesh.aabb();
	test::eq_approx(cap_bb.min.y, 2.0, delta: 1e-6);
	test::eq_approx(cap_bb.max.y, 2.5, delta: 1e-6);
}

fn void test_transactional_rollback_on_syntax_and_runtime_errors()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult r0 = ev.eval(
`base_h = 1.0
def make_box(s=1.0) = box(s)
base = make_box(base_h) | ground()
`);
	defer r0.free();
	test::eq(r0.ok, true);
	test::eq(ev.scene.parts.len(), 1);
	sz undo_before = ev.undo_stack.len();

	// 1. Syntax error: must fail with line:col and leave state & undo stack untouched
	EvalResult r_syn = ev.eval("bad = box(1, 2, ");
	defer r_syn.free();
	test::eq(r_syn.ok, false);
	test::gt(r_syn.error.len, 0);
	test::eq(ev.scene.parts.len(), 1);
	test::eq(ev.undo_stack.len(), undo_before);

	// 2. Runtime error mid-script after mutating vars, macros, materials, and scene parts
	EvalResult r_rt = ev.eval(
`base_h = 99.0
material rogue = pbr(color="#ff0000")
def make_box(s=1.0) = box(s * 10)
extra = box(2, 2, 2) | mat(rogue)
base = box(5, 5, 5)
boom = 1 / 0
`);
	defer r_rt.free();
	test::eq(r_rt.ok, false);
	test::eq(r_rt.modified_parts.len(), 0);
	test::eq(r_rt.warnings.len(), 0);
	// Verify line 6 is reported in error
	test::eq(r_rt.error.starts_with("6:"), true);

	// State must be 100% restored to post-r0 state!
	test::eq(ev.scene.parts.len(), 1);
	test::@error(ev.scene.find_part("extra"), mesh::PART_NOT_FOUND);
	test::@error(ev.scene.find_material("rogue"), mesh::MATERIAL_NOT_FOUND);
	test::eq_approx(ev.vars["base_h"]!!.num, 1.0, delta: 1e-9);
	test::eq_approx(ev.scene.find_part("base")!!.mesh.aabb().size().x, 1.0, delta: 1e-6);
	test::eq(ev.undo_stack.len(), undo_before);

	// Original `make_box` macro must still produce 1x1x1, NOT 10x10x10
	EvalResult r_check = ev.eval("check = make_box(1.0)");
	defer r_check.free();
	test::eq(r_check.ok, true);
	test::eq_approx(ev.scene.find_part("check")!!.mesh.aabb().size().x, 1.0, delta: 1e-6);
}

fn void test_checkpoint_rollback_undo_del_reset()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	test::@error(ev.undo(), lang::EVAL_NOTHING_TO_UNDO);
	test::@error(ev.rollback("missing"), lang::EVAL_CHECKPOINT_NOT_FOUND);

	EvalResult r1 = ev.eval("a = box(1, 1, 1); k = 10");
	defer r1.free();
	test::eq(r1.ok, true);

	ev.checkpoint("v1")!!;

	EvalResult r2 = ev.eval("b = box(2, 2, 2); k = 20");
	defer r2.free();
	test::eq(r2.ok, true);
	test::eq(ev.scene.parts.len(), 2);
	test::eq_approx(ev.vars["k"]!!.num, 20.0, delta: 1e-9);

	// Direct C3 undo reverts r2
	ev.undo()!!;
	test::eq(ev.scene.parts.len(), 1);
	test::@error(ev.scene.find_part("b"), mesh::PART_NOT_FOUND);
	test::eq_approx(ev.vars["k"]!!.num, 10.0, delta: 1e-9);

	// Add c, save checkpoint inside script, add d, delete a, then rollback via script
	EvalResult r3 = ev.eval(
`c = sphere(0.5)
checkpoint("v2")
d = box(0.3)
del("a")
`);
	defer r3.free();
	test::eq(r3.ok, true);
	test::@error(ev.scene.find_part("a"), mesh::PART_NOT_FOUND);
	test::eq(ev.scene.parts.len(), 2); // c and d

	EvalResult r4 = ev.eval(`rollback("v2")`);
	defer r4.free();
	test::eq(r4.ok, true);
	// At v2, scene had a and c (not d)
	test::eq(ev.scene.parts.len(), 2);
	test::eq(ev.scene.find_part("a")!!.name, "a");
	test::eq(ev.scene.find_part("c")!!.name, "c");
	test::@error(ev.scene.find_part("d"), mesh::PART_NOT_FOUND);

	// Script-level `undo()` undoes the rollback (back to c and d)
	EvalResult r5 = ev.eval("undo()");
	defer r5.free();
	test::eq(r5.ok, true);
	test::@error(ev.scene.find_part("a"), mesh::PART_NOT_FOUND);
	test::eq(ev.scene.find_part("d")!!.name, "d");

	// Direct rollback to v1
	ev.rollback("v1")!!;
	test::eq(ev.scene.parts.len(), 1);
	test::eq(ev.scene.find_part("a")!!.name, "a");
	test::eq_approx(ev.vars["k"]!!.num, 10.0, delta: 1e-9);

	// Reset clears everything cleanly
	ev.reset();
	test::eq(ev.scene.parts.len(), 0);
	test::eq(ev.vars.len(), 0);
	test::@error(ev.undo(), lang::EVAL_NOTHING_TO_UNDO);
	test::@error(ev.rollback("v1"), lang::EVAL_CHECKPOINT_NOT_FOUND);
}

fn void test_expressions_math_and_scoping()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult res = ev.eval(
`# Floored Python-style modulo
m1 = 7 % 3
m2 = -1 % 4
m3 = 1 % -4

# Comparisons, boolean short-circuiting (must not divide by zero!)
b1 = false && (1 / 0 == 0)
b2 = true || (1 / 0 == 0)
b3 = !false && (3 < 4) && (4 <= 4) && (5 > 4) && (5 >= 5) && (2 != 3) && (2 == 2)
t1 = true ? 42 : (1 / 0)
t2 = false ? (1 / 0) : -7

# Tuple field access & indexing (including negative index)
v = (10, 20, 30, 40)
vx = v.x
vy = v.y
vz = v.z
vw = v.w
cr = v.r
ca = v.a
xs = [100, 200, 300]
x_last = xs[-1]
x_first = xs[0]
n_xs = len(xs)
n_str = len("kiln")

# List comprehension with filter and lexical scope isolation
outer_i = 999
evens = [outer_i * 2 for outer_i in range(0, 10, 2) if outer_i != 4]
r_neg = range(5, 0, -2)

# Math built-ins
c_pi = pi
c_tau = tau
f_abs = abs(-3.5)
f_sqrt = sqrt(9)
f_sin = sin(rad(90))
f_cos = cos(rad(180))
f_tan = tan(0)
f_asin = deg(asin(1))
f_acos = deg(acos(0))
f_atan = deg(atan(1))
f_atan2 = deg(atan2(1, 1))
f_floor = floor(2.9)
f_ceil = ceil(2.1)
f_round = round(2.6)
f_min = min(5, 2, 8)
f_max = max(5, 2, 8)
f_clamp = clamp(15, 0, 10)
f_pow = pow(2, 5)
f_lerp = lerp(10, 20, 0.25)
f_mix = mix(10, 20, 0.75)
f_step0 = step(0.5, 0.2)
f_step1 = step(0.5, 0.8)
f_smooth = smoothstep(0, 1, 0.5)
f_rand1 = rand(7, seed=42)
f_rand2 = rand(7, 42)
f_rand3 = rand(8, seed=42)

# Align using bare min/max alongside math min/max in same expression
box_a = box(2, 2, 2) | align(y, min, min(1, 5)) | align(x, max, max(2, 4))
`);
	defer res.free();
	test::eq(res.ok, true);

	test::eq_approx(ev.vars["m1"]!!.num, 1.0, delta: 1e-9);
	test::eq_approx(ev.vars["m2"]!!.num, 3.0, delta: 1e-9);
	test::eq_approx(ev.vars["m3"]!!.num, -3.0, delta: 1e-9);

	test::eq(ev.vars["b1"]!!.flag, false);
	test::eq(ev.vars["b2"]!!.flag, true);
	test::eq(ev.vars["b3"]!!.flag, true);
	test::eq_approx(ev.vars["t1"]!!.num, 42.0, delta: 1e-9);
	test::eq_approx(ev.vars["t2"]!!.num, -7.0, delta: 1e-9);

	test::eq_approx(ev.vars["vx"]!!.num, 10.0, delta: 1e-9);
	test::eq_approx(ev.vars["vy"]!!.num, 20.0, delta: 1e-9);
	test::eq_approx(ev.vars["vz"]!!.num, 30.0, delta: 1e-9);
	test::eq_approx(ev.vars["vw"]!!.num, 40.0, delta: 1e-9);
	test::eq_approx(ev.vars["cr"]!!.num, 10.0, delta: 1e-9);
	test::eq_approx(ev.vars["ca"]!!.num, 40.0, delta: 1e-9);
	test::eq_approx(ev.vars["x_last"]!!.num, 300.0, delta: 1e-9);
	test::eq_approx(ev.vars["x_first"]!!.num, 100.0, delta: 1e-9);
	test::eq_approx(ev.vars["n_xs"]!!.num, 3.0, delta: 1e-9);
	test::eq_approx(ev.vars["n_str"]!!.num, 4.0, delta: 1e-9);

	// Comprehension variable must NOT overwrite outer_i
	test::eq_approx(ev.vars["outer_i"]!!.num, 999.0, delta: 1e-9);
	Value* evens = ev.vars.get_ref("evens")!!;
	test::eq(evens.elems.len(), 4); // [0, 4, 12, 16]
	test::eq_approx(evens.elems.get_ref(0).num, 0.0, delta: 1e-9);
	test::eq_approx(evens.elems.get_ref(1).num, 4.0, delta: 1e-9);
	test::eq_approx(evens.elems.get_ref(2).num, 12.0, delta: 1e-9);
	test::eq_approx(evens.elems.get_ref(3).num, 16.0, delta: 1e-9);

	Value* r_neg = ev.vars.get_ref("r_neg")!!;
	test::eq(r_neg.elems.len(), 3); // [5, 3, 1]
	test::eq_approx(r_neg.elems.get_ref(0).num, 5.0, delta: 1e-9);
	test::eq_approx(r_neg.elems.get_ref(2).num, 1.0, delta: 1e-9);

	test::eq_approx(ev.vars["c_pi"]!!.num, math::PI, delta: 1e-12);
	test::eq_approx(ev.vars["c_tau"]!!.num, math::TAU, delta: 1e-12);
	test::eq_approx(ev.vars["f_abs"]!!.num, 3.5, delta: 1e-9);
	test::eq_approx(ev.vars["f_sqrt"]!!.num, 3.0, delta: 1e-9);
	test::eq_approx(ev.vars["f_sin"]!!.num, 1.0, delta: 1e-9);
	test::eq_approx(ev.vars["f_cos"]!!.num, -1.0, delta: 1e-9);
	test::eq_approx(ev.vars["f_tan"]!!.num, 0.0, delta: 1e-9);
	test::eq_approx(ev.vars["f_asin"]!!.num, 90.0, delta: 1e-9);
	test::eq_approx(ev.vars["f_acos"]!!.num, 90.0, delta: 1e-9);
	test::eq_approx(ev.vars["f_atan"]!!.num, 45.0, delta: 1e-9);
	test::eq_approx(ev.vars["f_atan2"]!!.num, 45.0, delta: 1e-9);
	test::eq_approx(ev.vars["f_floor"]!!.num, 2.0, delta: 1e-9);
	test::eq_approx(ev.vars["f_ceil"]!!.num, 3.0, delta: 1e-9);
	test::eq_approx(ev.vars["f_round"]!!.num, 3.0, delta: 1e-9);
	test::eq_approx(ev.vars["f_min"]!!.num, 2.0, delta: 1e-9);
	test::eq_approx(ev.vars["f_max"]!!.num, 8.0, delta: 1e-9);
	test::eq_approx(ev.vars["f_clamp"]!!.num, 10.0, delta: 1e-9);
	test::eq_approx(ev.vars["f_pow"]!!.num, 32.0, delta: 1e-9);
	test::eq_approx(ev.vars["f_lerp"]!!.num, 12.5, delta: 1e-9);
	test::eq_approx(ev.vars["f_mix"]!!.num, 17.5, delta: 1e-9);
	test::eq_approx(ev.vars["f_step0"]!!.num, 0.0, delta: 1e-9);
	test::eq_approx(ev.vars["f_step1"]!!.num, 1.0, delta: 1e-9);
	test::eq_approx(ev.vars["f_smooth"]!!.num, 0.5, delta: 1e-9);
	test::eq(ev.vars["f_rand1"]!!.num, ev.vars["f_rand2"]!!.num);
	test::ne(ev.vars["f_rand1"]!!.num, ev.vars["f_rand3"]!!.num);

	Aabb3d box_bb = ev.scene.find_part("box_a")!!.mesh.aabb();
	test::eq_approx(box_bb.min.y, 1.0, delta: 1e-6);
	test::eq_approx(box_bb.max.x, 4.0, delta: 1e-6);
}

fn void test_primitives_materials_defaults_and_warnings()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult res = ev.eval(
`# Verify all 12 presets resolve cleanly
material p01 = preset("rusted_steel")
material p02 = preset("painted_metal")
material p03 = preset("brushed_steel")
material p04 = preset("weathered_copper")
material p05 = preset("anodized_aluminum")
material p06 = preset("cast_iron")
material p07 = preset("concrete")
material p08 = preset("oak_wood")
material p09 = preset("rubber_tire")
material p10 = preset("stone_brick")
material p11 = preset("fabric")
material p12 = preset("stylized_paint", color="#cc4422")

# Scene defaults
flat()
pivot("base")

# Inherits flat + base pivot
m_def = box(2, 4, 2) | move(0, 3, 0) | mat(p01)

# Overrides smooth + custom pivot and inline material override without clobbering p01
m_ovr = icosphere(0.5, subdiv=1) | smooth(45) | pivot((1, 2, 3)) | mat(p01, roughness=0.1)

# Pointed cone (2-arg), frustum cone (3-arg), capsule, color() helper, direct op call
c_pt = cone(0.5, 1.0, axis=x) | color("#00ff88")
c_fr = cone(0.5, 0.2, 1.0, segs=12, axis=z) | color(0.2, 0.4, 0.8)
cap = capsule(0.25, 0.5, segs=12, rings=4, axis=y)
scaled = scale(move(box(1), (1, 0, 0)), 2) | center(x=true, y=true, z=true)

# Open plane triggers a non-watertight warning while still succeeding
sheet = plane(4, 4, segs_x=2, segs_z=2)
`);
	defer res.free();
	test::eq(res.ok, true);
	test::eq(res.warnings.len(), 1); // Only `sheet` is non-watertight

	// Check scene defaults applied to m_def
	ScenePart* m_def = ev.scene.find_part("m_def")!!;
	test::eq(m_def.mesh.smooth_shading, false);
	test::eq_approx(m_def.mesh.pivot.x, 0.0, delta: 1e-6);
	test::eq_approx(m_def.mesh.pivot.y, 1.0, delta: 1e-6); // base of box centered at y=3 with h=4
	test::eq_approx(m_def.mesh.pivot.z, 0.0, delta: 1e-6);

	// Check explicit overrides preserved on m_ovr
	ScenePart* m_ovr = ev.scene.find_part("m_ovr")!!;
	test::eq(m_ovr.mesh.smooth_shading, true);
	test::eq_approx(m_ovr.mesh.smooth_angle_deg, 45.0, delta: 1e-5);
	test::eq_approx(m_ovr.mesh.pivot.x, 1.0, delta: 1e-6);
	test::eq_approx(m_ovr.mesh.pivot.y, 2.0, delta: 1e-6);
	test::eq_approx(m_ovr.mesh.pivot.z, 3.0, delta: 1e-6);

	// Verify p01 was NOT mutated by `mat(p01, roughness=0.1)`
	MatId p01_id = ev.scene.find_material("p01")!!;
	test::eq_approx(ev.scene.material_of(p01_id).roughness, 0.82, delta: 1e-5);
	MatId ovr_mat_id = m_ovr.mesh.faces[0].material;
	test::ne(ovr_mat_id, p01_id);
	test::eq_approx(ev.scene.material_of(ovr_mat_id).roughness, 0.1, delta: 1e-5);

	// Check pointed cone, frustum cone, capsule, and centered scaled box
	test::eq(mesh::check_invariants(&ev.scene.find_part("c_pt")!!.mesh).ok, true);
	test::eq(mesh::check_invariants(&ev.scene.find_part("c_fr")!!.mesh).ok, true);
	test::eq(mesh::check_invariants(&ev.scene.find_part("cap")!!.mesh).ok, true);
	Aabb3d sc_bb = ev.scene.find_part("scaled")!!.mesh.aabb();
	test::eq_approx(sc_bb.size().x, 2.0, delta: 1e-6);
	test::eq_approx(sc_bb.center().x, 0.0, delta: 1e-6);
}

fn void test_recursion_depth_guard()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	// Valid recursion within depth limit
	EvalResult r_ok = ev.eval(
`def fact(n) = n <= 1 ? 1 : n * fact(n - 1)
f5 = fact(5)
`);
	defer r_ok.free();
	test::eq(r_ok.ok, true);
	test::eq_approx(ev.vars["f5"]!!.num, 120.0, delta: 1e-9);

	// Infinite recursion hits MAX_CALL_DEPTH cleanly and rolls back
	EvalResult r_inf = ev.eval(
`def loop(n) = loop(n + 1)
x = loop(0)
`);
	defer r_inf.free();
	test::eq(r_inf.ok, false);
	test::gt(r_inf.error.len, 0);
	test::eq(ev.vars.has_key("x"), false);
}

fn void test_tracking_allocator_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		EvalResult r1 = ev.eval(
`material wood = color("#8b5a2b") | roughness(0.75)
material lamp = pbr(color="#fff", rough=0.3) | emissive("#fa0", strength=2.5)
def leg(h=0.5) = box(0.08, h, 0.08) | ground() | mat(wood)
_tmp = sphere(0.2)
table = box(1.2, 0.06, 0.8) | move(0, 0.5, 0) | mat(wood)
legs = [leg() | move(p.x, 0, p.y) for p in [(-0.5, -0.3), (0.5, -0.3), (-0.5, 0.3), (0.5, 0.3)]] | merge()
`);
		r1.free();

		ev.checkpoint("base")!!;

		EvalResult r2 = ev.eval(
`shade = cone(0.25, 0.1, 0.2) | on(table) | mat(lamp)
ornaments = box(0.04) | radial(4, r=0.2) | on(shade) | array(2, step=(0, 0.05, 0))
`);
		r2.free();

		// Trigger both syntax and runtime error rollbacks
		EvalResult r_bad1 = ev.eval("broken = (1 + 2");
		test::eq(r_bad1.ok, false);
		r_bad1.free();

		EvalResult r_bad2 = ev.eval("extra = box(1)\nfail = 1 / 0");
		test::eq(r_bad2.ok, false);
		r_bad2.free();

		// Rollback, undo, delete, reset, and re-eval
		ev.rollback("base")!!;
		ev.undo()!!;
		EvalResult r_del = ev.eval(`del("shade")`);
		test::eq(r_del.ok, true);
		r_del.free();

		ev.reset();

		EvalResult r_after = ev.eval(
`material paint = color("#336699") | roughness(0.4)
sel_n = by_normal((0, 1, 0), 30)
sel_b = by_box((-1, 0, -1), (1, 1, 1))
sel_t = top
final_box = box(1) | mirror(x) | mat(paint) | mat(color="#aa4422", faces=sel_n) | mat(color="#228844", faces=sel_b)
sel_m = by_mat(paint)
final_box = final_box | mat(color="#336699", metallic=0.5, faces=sel_m)
same_sel = sel_n == by_normal((0, 1, 0), 30)
`);
		test::eq(r_after.ok, true);
		r_after.free();
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_transforms_aliases_nested_comps_and_piped_defs()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult res = ev.eval(
`def lift(m, dy=1.0) = m | move(0, dy, 0)
def make_pair(m) = [m, m | move(2, 0, 0)] | union_parts()

# Rotate 90 deg around Y maps +X extent onto -Z
rotated = box(4, 1, 1) | rot(0, 90, 0) | lift(dy=2.0)
rot_tup = box(4, 1, 1) | rot((0, 90, 0))
mir_scaled = box(1, 2, 3) | scale(-1, 2, 1)

# Aliases: pattern_linear, pattern_radial, union_parts, preset kwarg order
material m_rev = preset(color="#112233", name="oak_wood")
lin = box(0.2) | pattern_linear(3, step=(0.5, 0, 0)) | mat(m_rev)
rad = box(0.2) | pattern_radial(4, r=1.0, axis=z)
paired = box(0.5) | make_pair()

# Nested list comprehensions
grid = [[i * 10 + j for j in range(3)] for i in range(2)]
g12 = grid[1][2]
`);
	defer res.free();
	test::eq(res.ok, true);
	test::eq(res.warnings.len(), 0);

	// Rotated 4x1x1 box around Y -> size is 1x1x4, lifted by +2
	Aabb3d rbb = ev.scene.find_part("rotated")!!.mesh.aabb();
	test::eq_approx(rbb.size().x, 1.0, delta: 1e-6);
	test::eq_approx(rbb.size().z, 4.0, delta: 1e-6);
	test::eq_approx(rbb.center().y, 2.0, delta: 1e-6);

	Aabb3d rtbb = ev.scene.find_part("rot_tup")!!.mesh.aabb();
	test::eq_approx(rtbb.size().z, 4.0, delta: 1e-6);

	// Negative scale preserves outward winding and watertight invariants
	MeshInvariants minv = mesh::check_invariants(&ev.scene.find_part("mir_scaled")!!.mesh);
	test::eq(minv.ok, true);
	test::eq_approx(minv.volume, 12.0, delta: 1e-6);

	test::eq(ev.scene.find_part("lin")!!.mesh.faces.len(), 18);
	test::eq(ev.scene.find_part("rad")!!.mesh.faces.len(), 24);
	test::eq(ev.scene.find_part("paired")!!.mesh.faces.len(), 12);
	test::eq_approx(ev.vars["g12"]!!.num, 12.0, delta: 1e-9);
}

fn void test_error_diagnostics_and_undo_cap()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	// Various runtime error conditions must all fail cleanly with line:col messages
	String[*] bad_cases = {
		"a = 1 % 0",
		"a = 1e308 * 10",
		"a = pow(-1, 0.5)",
		"a = sqrt(-4)",
		"a = asin(2)",
		"a = [1, 2][5]",
		"a = unknown_var",
		"a = unknown_fn(1)",
		"a = box(w=1, w=2)",
		`a = box(1) | color("not-hex")`,
		`del("nonexistent")`,
		"a = box(-1, 1, 1)",
		"a = range(0, 10, 0)",
	};

	foreach (src : bad_cases)
	{
		EvalResult r = ev.eval(src);
		test::eq(r.ok, false);
		test::eq(r.error.starts_with("1:"), true);
		r.free();
	}

	// Undo followed by an error in the SAME eval must roll back the undo too!
	EvalResult r_init = ev.eval("p = box(1)");
	test::eq(r_init.ok, true);
	r_init.free();

	EvalResult r_ufail = ev.eval("undo()\nbad = 1 / 0");
	test::eq(r_ufail.ok, false);
	r_ufail.free();
	// `p` must still exist AND undo stack must still have the pre-r_init snapshot!
	test::eq(ev.scene.find_part("p")!!.name, "p");
	ev.undo()!!;
	test::eq(ev.scene.parts.len(), 0);

	// Verify undo stack cap at MAX_UNDO_DEPTH (64)
	for (int i = 0; i < 70; i++)
	{
		EvalResult step = ev.eval("x = 1");
		test::eq(step.ok, true);
		step.free();
	}
	test::eq(ev.undo_stack.len(), lang::MAX_UNDO_DEPTH);
	for (sz i = 0; i < lang::MAX_UNDO_DEPTH; i++)
	{
		ev.undo()!!;
	}
	test::@error(ev.undo(), lang::EVAL_NOTHING_TO_UNDO);
}

fn void test_nested_list_comprehensions()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		EvalResult res = ev.eval(
`pairs = [x * 10 + y for x in [1, 2] for y in [3, 4, 5]]
triples = [a * 100 + b * 10 + c for a in range(2) for b in range(2) for c in range(2)]
tri = [i * 10 + j for i in range(4) for j in range(i)]
guarded = [y for x in [0, 2] if x != 0 for y in [10 / x, 20 / x]]
filtered = [
  x * 10 + y
  for x in range(4) if x > 0
  for y in range(4) if y != x if (x + y) % 2 == 0
]
empty_outer = [x + y for x in [] for y in [1, 2]]
empty_inner = [x + y for x in [1, 2] for y in []]
x = 99
shadow = [x for x in [1, 2] for x in [x * 10, x * 10 + 1]]
grid_mesh = [box(0.1) | move(gx, gy, 0) for gx in [-1, 1] for gy in [0, 1]] | merge()
`);
		defer res.free();
		test::eq(res.ok, true);

		Value pairs = ev.vars["pairs"]!!;
		double[*] want_pairs = { 13, 14, 15, 23, 24, 25 };
		test::eq(pairs.elems.len(), (sz)want_pairs.len);
		foreach (i, w : want_pairs) test::eq_approx((*pairs.elems)[i].num, w, delta: 1e-9);

		Value triples = ev.vars["triples"]!!;
		double[*] want_triples = { 0, 1, 10, 11, 100, 101, 110, 111 };
		test::eq(triples.elems.len(), (sz)want_triples.len);
		foreach (i, w : want_triples) test::eq_approx((*triples.elems)[i].num, w, delta: 1e-9);

		Value tri = ev.vars["tri"]!!;
		double[*] want_tri = { 10, 20, 21, 30, 31, 32 };
		test::eq(tri.elems.len(), (sz)want_tri.len);
		foreach (i, w : want_tri) test::eq_approx((*tri.elems)[i].num, w, delta: 1e-9);

		Value guarded = ev.vars["guarded"]!!;
		test::eq(guarded.elems.len(), (sz)2);
		test::eq_approx((*guarded.elems)[0].num, 5.0, delta: 1e-9);
		test::eq_approx((*guarded.elems)[1].num, 10.0, delta: 1e-9);

		Value filtered = ev.vars["filtered"]!!;
		double[*] want_filtered = { 13, 20, 31 };
		test::eq(filtered.elems.len(), (sz)want_filtered.len);
		foreach (i, w : want_filtered) test::eq_approx((*filtered.elems)[i].num, w, delta: 1e-9);

		test::eq(ev.vars["empty_outer"]!!.elems.len(), (sz)0);
		test::eq(ev.vars["empty_inner"]!!.elems.len(), (sz)0);

		Value shadow = ev.vars["shadow"]!!;
		double[*] want_shadow = { 10, 11, 20, 21 };
		test::eq(shadow.elems.len(), (sz)want_shadow.len);
		foreach (i, w : want_shadow) test::eq_approx((*shadow.elems)[i].num, w, delta: 1e-9);
		test::eq_approx(ev.vars["x"]!!.num, 99.0, delta: 1e-9);

		test::eq(ev.scene.find_part("grid_mesh")!!.mesh.faces.len(), (sz)24);

		// Non-iterable inner clause points at the offending inner 'for' line
		EvalResult r_bad_iter = ev.eval("bad = [\n  x + y\n  for x in [1, 2]\n  for y in 42\n]");
		test::eq(r_bad_iter.ok, false);
		test::eq(r_bad_iter.error.starts_with("4:"), true);
		test::eq(r_bad_iter.error.contains("iterable"), true);
		r_bad_iter.free();

		// Mid-loop failure after allocating meshes rolls back cleanly without leaking
		EvalResult r_mid = ev.eval("bad_m = [box(1 / (x - y)) for x in [1, 2] for y in [0, 1]]");
		test::eq(r_mid.ok, false);
		r_mid.free();

		// Safety cap prevents runaway Cartesian products
		EvalResult r_cap = ev.eval("too_big = [0 for i in range(300) for j in range(300)]");
		test::eq(r_cap.ok, false);
		test::eq(r_cap.error.contains("maximum length"), true);
		r_cap.free();

		// Rollback preserved prior state intact
		test::eq_approx(ev.vars["x"]!!.num, 99.0, delta: 1e-9);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

fn void test_lowpoly_sphere_and_icosphere_rings_scaling()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult res = ev.eval(`
ground = box(20, 0.2, 20) | ground()
s3 = sphere(0.12, segs=3) | ground() | move(1, 0, 0)
s4 = sphere(0.12, segs=4) | ground() | move(2, 0, 0)
s6 = sphere(0.12, segs=6) | ground() | move(3, 0, 0)
s4_explicit = sphere(0.12, segs=4, rings=16) | ground() | move(4, 0, 0)
ico0 = icosphere(0.12, subdiv=0) | ground() | move(5, 0, 0)
ico1 = icosphere(0.12, subdiv=1) | ground() | move(6, 0, 0)
cap6 = capsule(0.1, 0.2, segs=6) | ground() | move(7, 0, 0)
`);
	defer res.free();
	test::eq(res.ok, true);

	test::eq(ev.scene.find_part("s3")!!.mesh.tri_count(), (sz)6);
	test::eq(ev.scene.find_part("s4")!!.mesh.tri_count(), (sz)8);
	test::eq(ev.scene.find_part("s6")!!.mesh.tri_count(), (sz)36);
	test::eq(ev.scene.find_part("s4_explicit")!!.mesh.tri_count(), (sz)120);
	test::eq(ev.scene.find_part("ico0")!!.mesh.tri_count(), (sz)20);
	test::eq(ev.scene.find_part("ico1")!!.mesh.tri_count(), (sz)80);
	test::eq(ev.scene.find_part("cap6")!!.mesh.tri_count(), (sz)48);

	// Low-poly small props (`s4`, `s6`, `ico0`) should not trigger `dense_detail` lint.
	mesh::SceneLintReport rep = mesh::lint_scene(&ev.scene);
	defer rep.free();
	foreach (&iss : rep.issues)
	{
		if (iss.code == "dense_detail")
		{
			test::ne(iss.part, "s3");
			test::ne(iss.part, "s4");
			test::ne(iss.part, "s6");
			test::ne(iss.part, "ico0");
		}
	}
}

fn void test_mirror_axis_typo_error_hints()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String[4] bad_calls = {
		`a = box(1) | move(1, 0, 0) | mirror_x()`,
		`a = mirror_x(box(1))`,
		`a = box(1) | mirror_y()`,
		`a = box(1) | mirror_z()`,
	};
	String[4] want_hints = {
		"did you mean mirror(axis=x)?",
		"did you mean mirror(axis=x)?",
		"did you mean mirror(axis=y)?",
		"did you mean mirror(axis=z)?",
	};

	foreach (i, src : bad_calls)
	{
		EvalResult r = ev.eval(src);
		test::eq(r.ok, false);
		test::eq(r.error.contains(want_hints[i]), true);
		r.free();
	}
}

fn void test_sandbox_path_dirname_posix_and_windows()
{
	test::eq(sandbox::path_dirname("/tmp/kiln_test_trim_dedup_a.kiln"), "/tmp");
	test::eq(sandbox::path_dirname("/a.kiln"), "/");
	test::eq(sandbox::path_dirname("/"), "/");
	test::eq(sandbox::path_dirname("/tmp/"), "/");
	test::eq(sandbox::path_dirname("/tmp/sub/a.kiln"), "/tmp/sub");
	test::eq(sandbox::path_dirname("//a.kiln"), "/");
	test::eq(sandbox::path_dirname("///a.kiln"), "/");

	test::eq(sandbox::path_dirname(`\tmp\kiln_test_trim_dedup_a.kiln`), `\tmp`);
	test::eq(sandbox::path_dirname(`\a.kiln`), `\`);
	test::eq(sandbox::path_dirname(`\`), `\`);
	test::eq(sandbox::path_dirname(`\tmp\`), `\`);
	test::eq(sandbox::path_dirname(`\tmp\sub\a.kiln`), `\tmp\sub`);

	test::eq(sandbox::path_dirname(`C:\tmp\a.kiln`), `C:\tmp`);
	test::eq(sandbox::path_dirname("C:/tmp/a.kiln"), "C:/tmp");
	test::eq(sandbox::path_dirname(`C:\a.kiln`), `C:\`);
	test::eq(sandbox::path_dirname("C:/a.kiln"), "C:/");
	test::eq(sandbox::path_dirname(`C:\`), `C:\`);
	test::eq(sandbox::path_dirname("C:"), "C:");
	test::eq(sandbox::path_dirname("C:a.kiln"), "C:");
	test::eq(sandbox::path_dirname(`C:dir\a.kiln`), `C:dir`);
	test::eq(sandbox::path_dirname(`C:\\a.kiln`), `C:\`);

	test::eq(sandbox::path_dirname(`\\server\share\a.kiln`), `\\server\share`);
	test::eq(sandbox::path_dirname(`\\server\share\dir\a.kiln`), `\\server\share\dir`);
	test::eq(sandbox::path_dirname(`\\server\share\`), `\\server\share`);
	test::eq(sandbox::path_dirname(`\\server\share`), `\\server\share`);

	test::eq(sandbox::path_dirname("a.kiln"), ".");
	test::eq(sandbox::path_dirname(""), ".");
	test::eq(sandbox::path_dirname("dir/a.kiln"), "dir");
	test::eq(sandbox::path_dirname(`dir\a.kiln`), "dir");
	test::eq(sandbox::path_dirname("dir/"), ".");
	test::eq(sandbox::path_dirname("a/b/"), "a");
	test::eq(sandbox::path_dirname("a/b///c.kiln"), "a/b");
}
