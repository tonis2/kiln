module kiln_phase2_test @test;

import std::core::mem::allocators;
import std::core::test;
import std::io::file;
import std::math;
import kiln::glb;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;

macro void assert_all_parts_watertight(Evaluator* ev, sz expected_parts)
{
	test::eq(ev.scene.parts.len(), expected_parts);
	foreach (&part : ev.scene.parts)
	{
		MeshInvariants inv = mesh::check_invariants(&part.mesh);
		assert(inv.ok, "Expected watertight manifold solid part");
		test::eq(inv.watertight, true);
		test::eq(inv.consistent_winding, true);
		test::eq(inv.non_manifold_edges, 0);
		test::eq(inv.nan_verts, 0);
		test::gt(inv.volume, 0.0);
	}
}

macro sz count_faces_with_mat(PolyMesh* m, MatId mat_id)
{
	sz count = 0;
	foreach (f : m.faces)
	{
		if (f.material == mat_id) count++;
	}
	return count;
}

// 1. Medieval Sword: 2D-lofted tapered blade + beveled crossguard + bulged grip + lathed pommel.
fn void test_asset_medieval_sword()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult res = ev.eval(
`material steel = preset("brushed_steel")
material brass = pbr("#c59b3e", rough=0.32, metal=0.92)
material leather = pbr("#4a2d1b", rough=0.82, metal=0.0)

def diamond(w, t) = [(w, 0), (0, t), (-w, 0), (0, -t)]

blade = loft([
  (0.00, diamond(0.032, 0.008)),
  (0.55, diamond(0.026, 0.007)),
  (0.80, diamond(0.012, 0.004)),
  (0.90, diamond(0.002, 0.001)),
], axis=y)
  | mat(steel)

crossguard = box(0.24, 0.028, 0.036)
  | bevel(all, 0.006, segs=2)
  | move(0, -0.014, 0)
  | mat(brass)

grip = cyl(0.016, 0.19, segs=16)
  | bulge(amount=0.22, subdivs=2)
  | move(0, -0.123, 0)
  | mat(leather)

pommel = lathe([
  (0.000, -0.280),
  (0.022, -0.268),
  (0.028, -0.246),
  (0.018, -0.218),
  (0.000, -0.218),
], segs=18)
  | mat(brass)
`);
	defer res.free();

	assert(res.ok, "%s", res.error);
	test::eq(res.warnings.len(), 0);
	assert_all_parts_watertight(&ev, 4);

	Aabb3d blade_bb = ev.scene.find_part("blade")!!.mesh.aabb();
	test::eq_approx(blade_bb.min.y, 0.0, delta: 1e-6);
	test::eq_approx(blade_bb.max.y, 0.90, delta: 1e-6);

	// Bulged grip is wider than base 0.032m diameter.
	Aabb3d grip_bb = ev.scene.find_part("grip")!!.mesh.aabb();
	test::gt(grip_bb.size().x, 0.036);
}

// 2. Stylized Vehicle Body: subsurf cage + bisect flat undercarriage + per-face glass windshield + wheel hubs.
fn void test_asset_stylized_vehicle()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult res = ev.eval(
`material body_paint = preset("stylized_paint", color="#d94230")
material glass = pbr("#88c8ff", rough=0.08, metal=0.1, alpha=0.5)
material tire = preset("rubber_tire")
material alloy = preset("anodized_aluminum")

chassis = box(1.8, 0.7, 3.6)
  | inset(top, 0.25, depth=0.35)
  | subsurf(levels=2)
  | bisect(normal=(0, 1, 0), offset=-0.15, clear_inner=true, cap=true)
  | ground()
  | mat(body_paint)
  | mat(glass, faces=front)

_tire = cyl(0.32, 0.22, segs=20, axis=x)
  | bevel(sharp, 0.025, segs=2)
  | move(0.95, 0.32, 1.15)
  | mat(tire)
wheels = _tire | mirror(x) | mirror(z)

_hub = cyl(0.18, 0.24, segs=16, axis=x)
  | bevel(sharp, 0.01)
  | move(0.95, 0.32, 1.15)
  | mat(alloy)
hubs = _hub | mirror(x) | mirror(z)
`);
	defer res.free();

	assert(res.ok, "%s", res.error);
	test::eq(res.warnings.len(), 0);
	assert_all_parts_watertight(&ev, 3);

	ScenePart* chassis = ev.scene.find_part("chassis")!!;
	test::eq_approx(chassis.mesh.aabb().min.y, 0.0, delta: 1e-6);

	MatId paint_id = ev.scene.find_material("body_paint")!!;
	MatId glass_id = ev.scene.find_material("glass")!!;
	test::gt(count_faces_with_mat(&chassis.mesh, paint_id), 0);
	test::gt(count_faces_with_mat(&chassis.mesh, glass_id), 0);
}

// 3. Arched Stone Doorway Wall: extrude2d with arched hole (genus == 1) + beveled cornice + side pilasters.
fn void test_asset_arched_doorway_wall()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult res = ev.eval(
`material stone = preset("stone_brick")
material trim_stone = preset("concrete")

_outer = [(-1.6, 0.0), (1.6, 0.0), (1.6, 2.8), (-1.6, 2.8)]
_arch = [(0.55 * cos(rad(a)), 1.55 + 0.55 * sin(rad(a))) for a in range(0, 181, 15)]
_door_hole = [(-0.55, 0.08), (0.55, 0.08)] + _arch

wall = extrude2d(_outer, -0.2, 0.2, holes=[_door_hole], axis=z)
  | mat(stone)

cornice = box(3.5, 0.22, 0.56)
  | bevel(outer_rim, 0.04, segs=2)
  | on(wall)
  | mat(trim_stone)

pilasters = box(0.28, 2.8, 0.50)
  | bevel(vertical, 0.03)
  | ground()
  | move(1.48, 0, 0)
  | mirror(x)
  | mat(trim_stone)
`);
	defer res.free();

	assert(res.ok, "%s", res.error);
	test::eq(res.warnings.len(), 0);
	assert_all_parts_watertight(&ev, 3);

	ScenePart* wall = ev.scene.find_part("wall")!!;
	MeshInvariants wall_inv = mesh::check_invariants(&wall.mesh);
	test::eq(wall_inv.genus, 1);

	Aabb3d cornice_bb = ev.scene.find_part("cornice")!!.mesh.aabb();
	test::eq_approx(cornice_bb.min.y, 2.8, delta: 1e-6);
}

// 4. Oak Barrel: bulged hollowed barrel + genus-1 lathed & beveled iron hoops.
fn void test_asset_oak_barrel()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult res = ev.eval(
`material oak = preset("oak_wood")
material iron = preset("cast_iron")

barrel = cyl(0.32, 0.90, segs=24)
  | bulge(amount=0.22, subdivs=2)
  | shell(0.035)
  | ground()
  | mat(oak)

def hoop(r, y) =
  lathe([(r, y - 0.018), (r + 0.014, y - 0.018), (r + 0.014, y + 0.018), (r, y + 0.018), (r, y - 0.018)], segs=24)
  | bevel(sharp, 0.003)
  | mat(iron)

hoops = [
  hoop(0.335, 0.12),
  hoop(0.382, 0.34),
  hoop(0.382, 0.56),
  hoop(0.335, 0.78),
] | merge()
`);
	defer res.free();

	assert(res.ok, "%s", res.error);
	test::eq(res.warnings.len(), 0);
	assert_all_parts_watertight(&ev, 2);

	Aabb3d barrel_bb = ev.scene.find_part("barrel")!!.mesh.aabb();
	test::eq_approx(barrel_bb.min.y, 0.0, delta: 1e-6);
	test::eq_approx(barrel_bb.max.y, 0.90, delta: 1e-6);
	test::gt(barrel_bb.size().x, 0.72);
}

// 5. Beveled Sci-Fi Crate: filleted box with recessed inset top + shelled lid + handles + latches.
fn void test_asset_scifi_crate()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult res = ev.eval(
`material hull = preset("painted_metal", color="#3a4c5e")
material trim = preset("cast_iron")
material glow = pbr("#44eeff", rough=0.2) | emissive("#44eeff", strength=2.5)

crate_body = box(1.0, 0.6, 0.8)
  | bevel(all, 0.045, segs=2)
  | inset(top, 0.06, depth=-0.03)
  | ground()
  | mat(hull)

lid = box(0.96, 0.12, 0.76)
  | bevel(top_rim, 0.025, segs=2)
  | shell(0.025, open=bottom)
  | on(crate_body, gap=0.005)
  | mat(hull)

handles = box(0.04, 0.10, 0.22)
  | bevel(all, 0.008)
  | move(0.51, 0.34, 0)
  | mirror(x)
  | mat(trim)

latches = [
  box(0.08, 0.12, 0.04)
    | bevel(sharp, 0.006)
    | move(x, 0.56, 0.41)
    | mat(trim)
    | mat(glow, faces=front)
  for x in [-0.30, 0.30]
] | merge()
`);
	defer res.free();

	assert(res.ok, "%s", res.error);
	test::eq(res.warnings.len(), 0);
	assert_all_parts_watertight(&ev, 4);

	ScenePart* latches = ev.scene.find_part("latches")!!;
	MatId glow_id = ev.scene.find_material("glow")!!;
	test::gt(count_faces_with_mat(&latches.mesh, glow_id), 0);
}

// 6. Wooden Chair: beveled seat + curved bezier-swept backrest + tapered legs.
fn void test_asset_wooden_chair()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult res = ev.eval(
`material wood = preset("oak_wood")

seat = box(0.46, 0.045, 0.44)
  | bevel(all, 0.012, segs=2)
  | move(0, 0.45, 0)
  | mat(wood)

_rail_prof = [(-0.016, -0.014), (0.016, -0.014), (0.016, 0.014), (-0.016, 0.014)]
_arch = bezier([
  (-0.20, 0.46, -0.19),
  (-0.22, 0.94, -0.25),
  ( 0.00, 1.02, -0.28),
  ( 0.22, 0.94, -0.25),
  ( 0.20, 0.46, -0.19),
], segs=24)

backrest = sweep(_rail_prof, _arch) | mat(wood)

legs = box(0.042, 0.44, 0.042)
  | taper(axis=y, factor=1.35, subdivs=1)
  | bevel(vertical, 0.004)
  | ground()
  | move(0.18, 0, 0.17)
  | mirror(x)
  | mirror(z)
  | mat(wood)
`);
	defer res.free();

	assert(res.ok, "%s", res.error);
	test::eq(res.warnings.len(), 0);
	assert_all_parts_watertight(&ev, 3);

	Aabb3d back_bb = ev.scene.find_part("backrest")!!.mesh.aabb();
	test::gt(back_bb.max.y, 0.85);
}

// 7. Organic Tree: spline-swept trunk & branch with scale_end + displaced bark + subsurf foliage canopy.
fn void test_asset_organic_tree()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult res = ev.eval(
`material bark = pbr("#5a3e28", rough=0.92, metal=0.0)
material leaves = pbr("#3c7a34", rough=0.78, metal=0.0)

_oct = [(0.22 * cos(rad(a)), 0.22 * sin(rad(a))) for a in range(0, 360, 45)]
_trunk_path = spline([
  (0.0, 0.0, 0.0),
  (0.08, 0.8, 0.04),
  (-0.05, 1.6, -0.03),
  (0.02, 2.3, 0.01),
], segs=16)

trunk = sweep(_oct, _trunk_path, scale_end=0.45)
  | displace(amp=0.015, scale=3.5, octaves=3, seed=42, subdivs=1)
  | mat(bark)

_branch_prof = [(0.09 * cos(rad(a)), 0.09 * sin(rad(a))) for a in range(0, 360, 45)]
_branch_path = spline([
  (0.0, 1.4, 0.0),
  (0.45, 1.85, 0.15),
  (0.90, 2.15, 0.30),
], segs=12)

branch = sweep(_branch_prof, _branch_path, scale_end=0.35)
  | displace(amp=0.008, scale=4.0, octaves=2, seed=99)
  | mat(bark)

canopy = icosphere(0.75, subdiv=1)
  | scale(1.2, 0.85, 1.1)
  | displace(amp=0.09, scale=2.2, octaves=3, seed=7)
  | subsurf(levels=1)
  | move(0, 2.55, 0)
  | mat(leaves)
`);
	defer res.free();

	assert(res.ok, "%s", res.error);
	test::eq(res.warnings.len(), 0);
	assert_all_parts_watertight(&ev, 3);
}

// 8. Knight Helmet: bisected & shelled dome + beveled rim + lathed visor + swept crest.
fn void test_asset_knight_helmet()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	EvalResult res = ev.eval(
`material armor = preset("brushed_steel")
material plume = pbr("#b82424", rough=0.75, metal=0.0)

helm = sphere(0.16, segs=20, rings=12)
  | bisect(normal=(0, 1, 0), offset=-0.04, clear_inner=true, cap=true)
  | shell(0.012, open=bottom)
  | bevel(sharp, 0.002)
  | mat(armor)

visor = lathe([
  (0.165, -0.03),
  (0.178, -0.02),
  (0.178,  0.04),
  (0.165,  0.05),
  (0.165, -0.03),
], segs=16, angle=140, axis=y)
  | rot(0, 20, 0)
  | mat(armor)

_crest_prof = [(0.0, -0.014), (0.012, 0.0), (0.0, 0.022), (-0.012, 0.0)]
_crest_path = bezier([
  (0.0, 0.155, -0.14),
  (0.0, 0.235, -0.02),
  (0.0, 0.190,  0.13),
], segs=14)
crest = sweep(_crest_prof, _crest_path, scale_end=0.55) | mat(plume)
`);
	defer res.free();

	assert(res.ok, "%s", res.error);
	test::eq(res.warnings.len(), 0);
	assert_all_parts_watertight(&ev, 3);
}

// 9. `.glb` round-trip inside `.kiln`: export beveled part, load() in fresh Evaluator, scale + bevel.
fn void test_glb_roundtrip_inside_kiln()
{
	String path = "/tmp/kiln_phase2_load.glb";
	defer (void)file::delete(path);

	Evaluator ev1;
	ev1.init(mem);
	defer ev1.free();

	EvalResult r1 = ev1.eval(
`material cobalt = pbr("#2d6cdf", rough=0.35, metal=0.8)
block = box(1.0, 0.8, 0.6)
  | bevel(all, 0.06, segs=2)
  | mat(cobalt)
`);
	defer r1.free();
	assert(r1.ok, "%s", r1.error);
	assert_all_parts_watertight(&ev1, 1);

	GlbExportStats stats = glb::export_glb(&ev1.scene, path)!!;
	test::gt(stats.triangles, 0);
	test::gt(stats.bytes, 0);

	Evaluator ev2;
	ev2.init(mem);
	defer ev2.free();

	EvalResult r2 = ev2.eval(
`reloaded = load("/tmp/kiln_phase2_load.glb")
  | scale(1.2)
  | bevel(sharp, 0.01)
`);
	defer r2.free();
	assert(r2.ok, "%s", r2.error);
	test::eq(r2.warnings.len(), 0);
	assert_all_parts_watertight(&ev2, 1);

	Aabb3d bb = ev2.scene.find_part("reloaded")!!.mesh.aabb();
	test::eq_approx(bb.size().x, 1.2, delta: 1e-2);
	test::eq_approx(bb.size().y, 0.96, delta: 1e-2);
	test::eq_approx(bb.size().z, 0.72, delta: 1e-2);
	test::eq(@ok(ev2.scene.find_material("cobalt")), true);
}

// 10. Selectors, per-face mat/color, lattice/curve/twist/bend, shorthands, error rollback, and zero-leak check.
fn void test_selectors_deformers_and_zero_leaks()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		EvalResult res = ev.eval(
`material base_mat = preset("concrete")
material accent = pbr("#ee5533", rough=0.3, metal=0.6)
material stripe = pbr("#33cc88", rough=0.4, metal=0.1)

# Per-face mat(), color(), by_normal(), by_box(), by_mat(), extrude(), extrude_faces(), inset()
sel_box = box(1.0, 1.0, 1.0)
  | mat(base_mat)
  | mat(accent, faces=by_normal((0, 1, 0), angle=20))
  | mat(stripe, faces=by_box((-0.6, -0.6, 0.4), (0.6, 0.6, 0.6)))
  | extrude(by_mat(accent), d=0.25)
  | extrude_faces(by_normal(0, 0, -1, angle=25), 0.15)
  | color("#2255ff", faces=left)

# Direct (non-piped) calls + sharp(deg) + "sharp:45" + w= / amt= aliases
beveled_direct = inset(bevel(box(1.0), sharp(45), w=0.05, segs=2), top, amt=0.08, depth=-0.02)
beveled_str = box(1.0) | bevel("sharp:45", 0.04)

# Deformers: lattice, curve, twist, bend, subdivide
lat_mesh = box(1.0, 1.0, 1.0)
  | deform("lattice", corners=[
      (-0.6, -0.5, -0.5), ( 0.6, -0.5, -0.5),
      (-0.4,  0.5, -0.5), ( 0.4,  0.5, -0.5),
      (-0.6, -0.5,  0.5), ( 0.6, -0.5,  0.5),
      (-0.4,  0.5,  0.5), ( 0.4,  0.5,  0.5),
    ], subdivs=1)

_curve_pts = spline([(0, 0, 0), (0.3, 0.8, 0.1), (-0.2, 1.6, 0.3)], segs=12)
curved = box(0.2, 1.6, 0.2) | deform("curve", path=_curve_pts, axis=y, subdivs=2)

twisted = box(0.4, 1.2, 0.4) | deform("twist", axis=y, angle=90, subdivs=2) | twist(30, subdivs=1)
bent = box(0.3, 1.4, 0.3) | deform("bend", axis=y, dir=x, angle=60, subdivs=2)
bent_x = box(1.2, 0.25, 0.25) | bend(axis=x, angle=45, subdivs=1)
sub_lin = box(1.0) | subdivide(2)

# solidify on open plane + closed shell variants (open_top=false, open="none")
slab = plane(1.2, 0.8, segs_x=2, segs_z=2) | solidify(0.08)
hollow_closed_1 = box(1.0) | shell(0.05, open_top=false)
hollow_closed_2 = box(1.0) | shell(0.05, open="none")

# extrude2d 2-arg height shorthand + closed 3D loft + closed twisted sweep
hex = [(0.5 * cos(rad(a)), 0.5 * sin(rad(a))) for a in range(0, 360, 60)]
prism_short = extrude2d(hex, 0.4)

_loop_path = spline([(1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), (0.0, 0.0, -1.0)], segs=24, closed=true)
_ring_prof = [(-0.08, -0.05), (0.08, -0.05), (0.08, 0.05), (-0.08, 0.05)]
ring_sweep = sweep(_ring_prof, _loop_path, twist=180, closed=true)

def ring3d(cx, cz, r, nx, nz) = [
  (cx + nx * r * cos(rad(a)), r * sin(rad(a)), cz + nz * r * cos(rad(a)))
  for a in range(0, 360, 60)
]
loft_ring = loft([
  ring3d( 0.8,  0.0, 0.15,  1.0,  0.0),
  ring3d( 0.0,  0.8, 0.15,  0.0,  1.0),
  ring3d(-0.8,  0.0, 0.15, -1.0,  0.0),
  ring3d( 0.0, -0.8, 0.15,  0.0, -1.0),
], closed_caps=false, closed_loop=true)
`);
		assert(res.ok, "%s", res.error);
		test::eq(res.warnings.len(), 0);
		assert_all_parts_watertight(&ev, 15);

		// Verify sel_box extrusion extended +Y by 0.25 (max.y == 0.75) and -Z by 0.15 (min.z == -0.65).
		ScenePart* sb = ev.scene.find_part("sel_box")!!;
		Aabb3d sb_bb = sb.mesh.aabb();
		test::eq_approx(sb_bb.max.y, 0.75, delta: 1e-6);
		test::eq_approx(sb_bb.min.z, -0.65, delta: 1e-6);

		MatId accent_id = ev.scene.find_material("accent")!!;
		MatId stripe_id = ev.scene.find_material("stripe")!!;
		test::gt(count_faces_with_mat(&sb.mesh, accent_id), 0);
		test::gt(count_faces_with_mat(&sb.mesh, stripe_id), 0);

		// Verify prism_short height is 0.4 along Y.
		Aabb3d pr_bb = ev.scene.find_part("prism_short")!!.mesh.aabb();
		test::eq_approx(pr_bb.min.y, 0.0, delta: 1e-6);
		test::eq_approx(pr_bb.max.y, 0.4, delta: 1e-6);

		// Verify genus-1 closed sweep & 3D closed loft.
		test::eq(mesh::check_invariants(&ev.scene.find_part("ring_sweep")!!.mesh).genus, 1);
		test::eq(mesh::check_invariants(&ev.scene.find_part("loft_ring")!!.mesh).genus, 1);

		res.free();

		// Trigger Phase 2 error paths to verify atomic rollback & zero leaks on failure.
		String[*] bad_phase2 = {
			"x = box(1) | bevel(sharp, -0.1)",
			"x = box(1) | inset(top, 0)",
			"x = box(1) | shell(-0.05)",
			"x = box(1) | subsurf(levels=9)",
			`x = box(1) | deform("unknown_deformer")`,
			`x = box(1) | deform("lattice", corners=[(0, 0, 0)])`,
			`x = box(1) | mat(faces=top)`,
			`x = load("/tmp/definitely_missing_kiln_file.glb")`,
			"x = by_normal((0, 0, 0))",
			"x = by_box((1, 1, 1), (0, 0, 0))",
			`x = by_mat("does_not_exist")`,
		};
		foreach (bad_src : bad_phase2)
		{
			EvalResult bad = ev.eval(bad_src);
			test::eq(bad.ok, false);
			test::gt(bad.error.len, 0);
			bad.free();
		}

		// Scene part count must remain untouched after every rolled-back error.
		test::eq(ev.scene.parts.len(), 15);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), 0);
}

// Verify new Phase 2 progressive spec topics in `src/lang/spec.c3`.
fn void test_phase2_spec_topics()
{
	String core = lang::get_spec("core");
	test::eq(core.contains("selectors"), true);
	test::eq(core.contains("curves"), true);
	test::eq(core.contains("deform"), true);

	String modeling = lang::get_spec("modeling");
	test::eq(modeling.contains("load("), true);
	test::eq(modeling.contains("shell("), true);
	test::eq(modeling.contains("bisect("), true);
	test::eq(modeling.contains("subsurf("), true);

	String selectors = lang::get_spec("selectors");
	test::eq(selectors.contains("by_normal"), true);
	test::eq(selectors.contains("by_box"), true);
	test::eq(selectors.contains("by_mat"), true);
	test::eq(selectors.contains("outer_rim"), true);

	String curves = lang::get_spec("curves");
	test::eq(curves.contains("bezier("), true);
	test::eq(curves.contains("spline("), true);
	test::eq(curves.contains("extrude2d("), true);
	test::eq(curves.contains("lathe("), true);
	test::eq(curves.contains("loft("), true);
	test::eq(curves.contains("sweep("), true);
	test::eq(curves.contains("load("), true);

	String deform = lang::get_spec("deform");
	test::eq(deform.contains("subsurf("), true);
	test::eq(deform.contains("lattice"), true);
	test::eq(deform.contains("displace("), true);
}
