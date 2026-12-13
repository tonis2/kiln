<* Helpers for character DSL integration tests. *>
module kiln_character_dsl_test_helpers;

import std::core::test;
import std::io::file;
import std::math;
import std::math::vector;
import image;
import image::png;
import kiln::kmath;
import kiln::mesh;

<* Write an RGBA relief PNG with a bright peak at center and darker background. *>
fn void write_center_bump_png(String path, uint w = 32, uint h = 32)
{
	char[] px = alloc::new_array(mem, char, (sz)w * (sz)h * 4);
	defer alloc::free(mem, px);

	for (uint y = 0; y < h; y++)
	{
		double v = 1.0 - ((double)y + 0.5) / (double)h;
		for (uint x = 0; x < w; x++)
		{
			double u = ((double)x + 0.5) / (double)w;
			double dx = (u - 0.5) / 0.28;
			double dy = (v - 0.5) / 0.28;
			double r2 = dx * dx + dy * dy;
			double hval = 0.5;
			if (r2 < 1.0)
			{
				double t = 1.0 - r2;
				hval += 0.48 * t * t;
			}
			char c = (char)math::clamp((int)math::round(hval * 255.0), 0, 255);
			sz o = ((sz)y * (sz)w + (sz)x) * 4;
			px[o + 0] = c;
			px[o + 1] = c;
			px[o + 2] = c;
			px[o + 3] = 255;
		}
	}

	image::Image img = {
		.width = w,
		.height = h,
		.bit_depth = 8,
		.format = RGBA,
		.pixels = px,
	};
	image::png::save_file(&img, path)!!;
}

<* Return the maximum Z coordinate across all vertices in `m`. *>
fn double max_z_coord(PolyMesh* m)
{
	double best = -double::max;
	foreach (v : m.verts)
	{
		if (v.z > best) best = v.z;
	}
	return best;
}

<* Return the minimum vertex-to-origin distance in `m`. *>
fn double min_radial_dist(PolyMesh* m, Vec3d center)
{
	double best = double::max;
	foreach (v : m.verts)
	{
		Vec3d d = v - center;
		double r = math::sqrt(d.dot(d));
		if (r < best) best = r;
	}
	return best;
}

<* Count faces carrying the named region tag pattern. *>
fn sz count_tagged_faces(PolyMesh* m, String pattern)
{
	@pool()
	{
		FaceSelector sel = mesh::make_tag_selector(pattern)!!;
		return mesh::select_faces(m, sel, tmem).len();
	};
}

<* End-to-end tests for character/anatomy/sculpt/garment `.kiln` DSL builtins and specs. *>
module kiln::character_dsl_test @test;

import std::core::mem::allocators;
import std::core::test;
import std::io::file;
import std::io::path;
import std::math;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;
import kiln_character_dsl_test_helpers;

fn void test_character_dsl_tag_by_tag_extract_and_shrinkwrap()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`material body_mat = color("#c89878")
material armor_mat = color("#445566") | metallic(0.8) | roughness(0.35)
material trim_mat = color("#aa3322")

# Tag regions via pipeable tag() and alias region(), plus list/wildcard selectors
body = box(0.4, 0.8, 0.25)
  | subdivide(2)
  | tag("chest", faces=by_box((-0.5, 0.0, -0.5), (0.5, 0.5, 0.5)))
  | region("abdomen", faces=by_box((-0.5, -0.5, -0.5), (0.5, 0.0, 0.5)))
  | tag("finger_index", faces=by_box((0.15, 0.35, -0.2), (0.3, 0.5, 0.2)))
  | mat(body_mat)
  | mat(trim_mat, faces=by_tag("finger*"))
  | mat(armor_mat, faces=by_region(["chest", "abdomen"]))

# Direct tag() call + clearing tags with ""
cleared_tag = tag(box(0.2) | tag("tmp"), "")
cleared_hit = cleared_tag | mat(trim_mat, faces=by_tag("tmp"))

# Extract watertight chest/abdomen cuirass using by_tag list, and open cape using region=
cuirass = body
  | extract(by_tag(["chest", "abdomen"]), 0.008, 0.005, border_smooth=2, flare=0.002)
  | mat(armor_mat)

chest_plate = body
  | extract(region="chest", offset=0.01, thickness=0.004)
  | mat(armor_mat)

# Shrinkwrap against mesh value (nearest) and scene part name string (normal)
wrapped_mesh = sphere(0.32, segs=16, rings=12)
  | shrinkwrap(body, offset=0.005, mode="nearest")

wrapped_part = box(0.45, 0.85, 0.30)
  | subdivide(2)
  | shrinkwrap("body", offset=0.004, mode="normal", blend=0.85)
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "tag/extract/shrinkwrap script failed: %s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	// Open garment extraction (solid=false) produces an open boundary surface.
	EvalResult open_res = ev.eval(`open_wrap = body | extract(faces="tag:chest", offset=0.006, solid=false)`);
	defer open_res.free();
	assert(open_res.ok, "open extract failed: %s", open_res.error);

	ScenePart* body = ev.scene.find_part("body")!!;
	test::eq(mesh::check_invariants(&body.mesh).ok, true);
	test::gt(kiln_character_dsl_test_helpers::count_tagged_faces(&body.mesh, "chest"), (sz)0);
	test::gt(kiln_character_dsl_test_helpers::count_tagged_faces(&body.mesh, "abdomen"), (sz)0);
	test::gt(kiln_character_dsl_test_helpers::count_tagged_faces(&body.mesh, "finger*"), (sz)0);
	test::gt(kiln_character_dsl_test_helpers::count_tagged_faces(&body.mesh, "chest|abdomen"), (sz)0);

	// Clearing tag removes "tmp" matches so `mat(..., faces=by_tag("tmp"))` leaves slot 0 untouched.
	ScenePart* cleared = ev.scene.find_part("cleared_hit")!!;
	test::eq(kiln_character_dsl_test_helpers::count_tagged_faces(&cleared.mesh, "tmp"), (sz)0);
	foreach (f : cleared.mesh.faces) test::eq(f.material, (MatId)0);

	// Solid extracted garments are watertight 2-manifold shells larger than the underlying body faces.
	ScenePart* cuirass = ev.scene.find_part("cuirass")!!;
	MeshInvariants inv_c = mesh::check_invariants(&cuirass.mesh);
	test::eq(inv_c.ok, true);
	test::eq(inv_c.watertight, true);
	test::eq(inv_c.consistent_winding, true);
	test::eq(inv_c.non_manifold_edges, (sz)0);

	ScenePart* plate = ev.scene.find_part("chest_plate")!!;
	MeshInvariants inv_p = mesh::check_invariants(&plate.mesh);
	test::eq(inv_p.ok, true);
	test::eq(inv_p.watertight, true);

	ScenePart* open_wrap = ev.scene.find_part("open_wrap")!!;
	test::gt(open_wrap.mesh.faces.len(), (sz)0);
	test::gt(mesh::check_invariants(&open_wrap.mesh).boundary_edges, (sz)0);

	ScenePart* w_mesh = ev.scene.find_part("wrapped_mesh")!!;
	test::eq(mesh::check_invariants(&w_mesh.mesh).ok, true);
	test::eq(mesh::check_invariants(&w_mesh.mesh).watertight, true);

	ScenePart* w_part = ev.scene.find_part("wrapped_part")!!;
	test::eq(mesh::check_invariants(&w_part.mesh).ok, true);
	test::eq(mesh::check_invariants(&w_part.mesh).watertight, true);

	// Error paths reject bad selectors, empty extractions, and unknown target parts.
	String[*] bad_cases = {
		`bad = by_tag("")`,
		`bad = by_tag([])`,
		`bad = by_tag([123])`,
		`bad = box(1) | extract(region="no_such_tag")`,
		`bad = box(1) | extract(thickness=0.0, solid=true)`,
		`bad = box(1) | shrinkwrap("no_such_part")`,
		`bad = box(1) | shrinkwrap(box(1), mode="diagonal")`,
		`bad = box(1) | shrinkwrap(box(1), blend=1.5)`,
	};
	foreach (bad : bad_cases)
	{
		EvalResult br = ev.eval(bad);
		test::eq(br.ok, false);
		test::gt(br.error.len, (sz)0);
		br.free();
	}
}

fn void test_character_dsl_skin_tree_branching_hand()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`material skin = color("#d9a98b") | roughness(0.55)
material thumb_mat = color("#e68a6a") | roughness(0.45)

# 5-finger branching hand using named parent strings + subdivs=1 + wildcard by_tag("thumb*")
hand = skin_tree([
  ("wrist",   ( 0.00, 0.00,  0.00), (0.032, 0.020, 0.025), -1, "wrist"),
  ("palm",    ( 0.00, 0.05,  0.00), (0.044, 0.018, 0.030), "wrist"),
  ("thumb1",  ( 0.045, 0.06, 0.015), 0.013, "palm"),
  ("thumb2",  ( 0.072, 0.09, 0.022), 0.010, "thumb1"),
  ("index1",  ( 0.030, 0.11, 0.000), 0.011, "palm", "finger_index"),
  ("index2",  ( 0.033, 0.16, 0.000), 0.008, "index1", "finger_index"),
  ("middle1", ( 0.010, 0.115, 0.000), 0.011, "palm", "finger_middle"),
  ("middle2", ( 0.011, 0.172, 0.000), 0.008, "middle1", "finger_middle"),
  ("ring1",   (-0.012, 0.112, 0.000), 0.010, "palm", "finger_ring"),
  ("ring2",   (-0.014, 0.164, 0.000), 0.0075, "ring1", "finger_ring"),
  ("pinky1",  (-0.032, 0.102, 0.000), 0.009, "palm", "finger_pinky"),
  ("pinky2",  (-0.036, 0.144, 0.000), 0.0068, "pinky1", "finger_pinky")
], subdivs=1, segs=1, uv_weight=1.5)
  | mat(skin)
  | mat(thumb_mat, faces=by_tag("thumb*"))

# Also test auto-chained 2-tuples and non-topological parent name ordering
twig = skin_tree([
  ("tip",  (0.0, 0.4, 0.0), 0.04, "root", "", 15.0),
  ("root", (0.0, 0.0, 0.0), 0.08, "")
], limb_segments=2)

chain = skin_tree([((0, 0, 0), 0.05), ((0, 0.25, 0), 0.04), ((0.15, 0.45, 0), 0.03)])
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "skin_tree script failed: %s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	ScenePart* hand = ev.scene.find_part("hand")!!;
	MeshInvariants inv_h = mesh::check_invariants(&hand.mesh);
	test::eq(inv_h.ok, true);
	test::eq(inv_h.watertight, true);
	test::eq(inv_h.consistent_winding, true);
	test::eq(inv_h.genus, 0);
	test::gt(inv_h.faces, (sz)100);

	// 4-tuple thumb nodes automatically received tags "thumb1"/"thumb2" matching `by_tag("thumb*")`.
	sz thumb_faces = kiln_character_dsl_test_helpers::count_tagged_faces(&hand.mesh, "thumb*");
	test::gt(thumb_faces, (sz)0);
	MatId thumb_id = ev.scene.find_material("thumb_mat")!!;
	sz thumb_colored = 0;
	foreach (f : hand.mesh.faces)
	{
		if (f.material == thumb_id) thumb_colored++;
	}
	test::eq(thumb_colored, thumb_faces);

	ScenePart* twig = ev.scene.find_part("twig")!!;
	test::eq(mesh::check_invariants(&twig.mesh).ok, true);
	test::eq(mesh::check_invariants(&twig.mesh).watertight, true);

	ScenePart* chain = ev.scene.find_part("chain")!!;
	test::eq(mesh::check_invariants(&chain.mesh).ok, true);
	test::eq(mesh::check_invariants(&chain.mesh).watertight, true);

	// Invalid skin_tree topologies and options fail cleanly.
	String[*] bad_trees = {
		`bad = skin_tree([])`,
		`bad = skin_tree([("a", (0,0,0), 0.1, "missing_parent")])`,
		`bad = skin_tree([("a", (0,0,0), 0.1), ("a", (0,0.5,0), 0.1, "a")])`,
		`bad = skin_tree([("a", (0,0,0), 0.1, "b"), ("b", (0,0.5,0), 0.1, "a")])`,
		`bad = skin_tree([((0,0,0), 0.1)], subdivs=4)`,
		`bad = skin_tree([((0,0,0), 0.1)], limb_segments=10)`,
	};
	foreach (bad : bad_trees)
	{
		EvalResult br = ev.eval(bad);
		test::eq(br.ok, false);
		test::gt(br.error.len, (sz)0);
		br.free();
	}
}

fn void test_character_dsl_anatomy_bases_and_error_handling()
{
	Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
`material skin = color("#d6a587") | roughness(0.55)
material metal = color("#667788") | metallic(0.85)

head = head_base(1.05, jaw_w=1.1, brow=0.5, eye_tilt=4.0, nose_len=1.1, lip_fullness=1.2, ear_style="pointed", include_eyes=true, subdivs=1)
  | mat(skin)
  | move(0, 1.5, 0)

hand_l = hand_base(side="left", curl=0.6, spread=0.2, thumb_curl=0.3, finger_len=1.05, thick=1.0, subdivs=1)
  | mat(skin)

hero = humanoid_base(
  height=1.75,
  build=0.35,
  feminine=0.2,
  head_scale=1.05,
  shoulder_w=0.44,
  waist_w=0.27,
  hip_w=0.33,
  limb_thick=1.1,
  pose="relaxed",
  hand_curl=0.3,
  hand_spread=0.15,
  thumb_curl=0.2,
  ear_style="pointed",
  jaw_w=1.15,
  brow=0.6,
  nose_len=1.1,
  include_eyes=true,
  subdivs=1
)
  | mat(skin)
  | sculpt_inflate(at=(0, 1.55, 0.1), amount=0.005, radius=0.05)

cap = head | extract(top, 0.005, 0.004) | mat(metal)
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "anatomy_base DSL script failed: %s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	String[4] part_names = { "head", "hand_l", "hero", "cap" };
	foreach (name : part_names)
	{
		ScenePart* p = ev.scene.find_part(name)!!;
		MeshInvariants inv = mesh::check_invariants(&p.mesh);
		test::eq(inv.ok, true);
		test::eq(inv.watertight, true);
		test::gt(p.mesh.verts.len(), (sz)0);
		test::gt(p.mesh.faces.len(), (sz)0);
	}

	// Bad kwargs, invalid enums, and out-of-range scales/heights fail cleanly.
	String[*] bad_cases = {
		`bad = head_base(ear_style="alien")`,
		`bad = head_base(scale=-0.5)`,
		`bad = head_base(unknown_kw=1.0)`,
		`bad = hand_base(side="middle")`,
		`bad = hand_base(side=2)`,
		`bad = hand_base(scale=0.0)`,
		`bad = humanoid_base(height=-1.0)`,
		`bad = humanoid_base(pose="flying")`,
		`bad = humanoid_base(bogus=1)`,
		`bad = box(1) | head_base()`,
	};
	foreach (bad : bad_cases)
	{
		EvalResult br = ev.eval(bad);
		test::eq(br.ok, false);
		test::gt(br.error.len, (sz)0);
		br.free();
	}
}

fn void test_character_dsl_displace_proj_sandbox_and_decal_bake()
{
	String sub_dir = "/tmp/kiln_char_dsl_sandbox";
	(void)path::mkdir(sub_dir, recursive: true);
	String inner_name = "kiln_char_dsl_bump.png";
	String inner_png = "/tmp/kiln_char_dsl_sandbox/kiln_char_dsl_bump.png";
	String outer_png = "/tmp/kiln_char_dsl_outside.png";
	kiln_character_dsl_test_helpers::write_center_bump_png(inner_png);
	kiln_character_dsl_test_helpers::write_center_bump_png(outer_png);
	defer (void)file::delete(inner_png);
	defer (void)file::delete(outer_png);
	defer (void)path::rmdir(sub_dir);

	Evaluator ev;
	ev.init(mem);
	defer ev.free();
	ev.set_sandbox_root(sub_dir);
	ev.set_base_dir(sub_dir);

	// Sandbox blocks traversal and outside paths while permitting relative paths inside sandbox_root/base_dir.
	String[*] bad_paths = {
		`bad = box(1) | displace_proj("../kiln_char_dsl_outside.png")`,
		`bad = box(1) | displace_proj("/tmp/kiln_char_dsl_outside.png")`,
		`bad = box(1) | displace_proj("/tmp/kiln_char_dsl_sandbox/kiln_char_dsl_bump.png")`,
		`bad = box(1) | displace_proj("")`,
		`bad = box(1) | displace_proj("missing.png")`,
	};
	foreach (bad : bad_paths)
	{
		EvalResult br = ev.eval(bad);
		test::eq(br.ok, false);
		test::gt(br.error.len, (sz)0);
		br.free();
	}

	// Valid relative displacement + matching decal_proj with relief/cavity/border_fade/normal_falloff.
	String script =
`material plaque_mat {
  pbr(color="#7a6855", rough=0.65, metal=0.1)
    | decal_proj(
        "kiln_char_dsl_bump.png",
        pos=(0, 0, 0.5), dir=(0, 0, 1), up=(0, 1, 0),
        size=(0.8, 0.8), depth=0.15,
        height_map="kiln_char_dsl_bump.png",
        normal_map="kiln_char_dsl_bump.png",
        height_strength=0.4, cavity_strength=0.3,
        border_fade=0.15, normal_falloff=0.3
      )
}

plaque = box(1.0, 1.0, 1.0)
  | displace_proj(
      "kiln_char_dsl_bump.png",
      pos=(0, 0, 0.5), dir=(0, 0, 1), up=(0, 1, 0),
      size=0.8, depth=0.06, reach=0.2, mid=0.5, blur=1,
      normal_falloff=0.3, border_fade=0.15, mode="dir",
      mirror_x=false, subdivs=3
    )
  | mat(plaque_mat)

# Also verify literal zero overrides (mid=0.0, blur=0, normal_falloff=0.0, border_fade=0.0) and mode="normal"
sphere_disp = icosphere(0.5, 2)
  | displace_proj(
      "kiln_char_dsl_bump.png",
      pos=(0, 0, 0.5), size=(0.8, 0.8), depth=0.03,
      mid=0.0, blur=0, normal_falloff=0.0, border_fade=0.0,
      mode="normal", mirror=true
    )
`;
	EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "displace_proj/decal_proj script failed: %s", res.error);
	test::eq(res.warnings.len(), (sz)0);

	ScenePart* plaque = ev.scene.find_part("plaque")!!;
	MeshInvariants inv_p = mesh::check_invariants(&plaque.mesh);
	test::eq(inv_p.ok, true);
	test::eq(inv_p.watertight, true);
	test::gt(kiln_character_dsl_test_helpers::max_z_coord(&plaque.mesh), 0.515);

	ScenePart* sdisp = ev.scene.find_part("sphere_disp")!!;
	test::eq(mesh::check_invariants(&sdisp.mesh).ok, true);
	test::eq(mesh::check_invariants(&sdisp.mesh).watertight, true);

	// Bake the plaque scene cleanly with decal_proj height_map/normal_map/border_fade/normal_falloff.
	BakedScene baked = tex::bake_scene(
		&ev.scene,
		&ev.tex_programs,
		{ .bake = { .res = 64, .ao_samples = 4 } },
		null,
		mem
	)!!;
	defer baked.free();
	test::ge(baked.parts.len(), (sz)1);
	test::gt(baked.parts[0].textures.len(), (sz)0);
}

fn void test_character_dsl_sculpt_brushes_and_zero_leaks()
{
	String png_path = "/tmp/kiln_char_dsl_leak_bump.png";
	kiln_character_dsl_test_helpers::write_center_bump_png(png_path, 16, 16);
	defer (void)file::delete(png_path);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
`material clay = color("#b57d63") | roughness(0.65)
material trim = color("#334455") | metallic(0.8)

# Sculpt grab, inflate, crease(spline(...)), and smooth on subdivided icosphere
bust = icosphere(0.5, 2)
  | tag("front_face", faces=front)
  | sculpt_grab(at=(0.0, 0.0, 0.5), delta=(0.0, 0.0, 0.04), radius=0.18, subdivs=1)
  | sculpt_inflate(at=(0.18, 0.15, 0.42), amount=0.025, radius=0.12, mirror_x=true)
  | sculpt_crease(
      spline([(-0.15, -0.10, 0.46), (0.0, -0.14, 0.48), (0.15, -0.10, 0.46)], segs=12),
      depth=0.015, radius=0.04, pinch=0.4, faces=by_tag("front_face")
    )
  | sculpt_smooth(at=(0.0, 0.0, 0.5), radius=0.25, strength=0.4, iters=2, mirror_x=true)
  | mat(clay)

# Also exercise tag/by_tag/extract/shrinkwrap/skin_tree/anatomy bases/displace_proj under TrackingAllocator
rig = skin_tree([("root", (0,0,0), 0.1), ("branch", (0,0.4,0), 0.06, "root")], subdivs=1)
  | mat(trim, faces=by_tag("branch"))
shell_a = box(0.4) | tag("top_cap", faces=top) | extract(region="top_cap", offset=0.005, thickness=0.004)
wrapped = sphere(0.35, segs=12, rings=8) | shrinkwrap("shell_a")
hd = head_base(ear_style="goblin") | move(0, 1, 0)
hn = hand_base(side=-1)
hm = humanoid_base(pose="tpose")
disp = box(0.8) | displace_proj("/tmp/kiln_char_dsl_leak_bump.png", pos=(0,0,0.4), size=0.6, depth=0.02, subdivs=2)
`;
		EvalResult res = ev.eval(script);
		assert(res.ok, "sculpt brushes script failed: %s", res.error);
		test::eq(res.warnings.len(), (sz)0);
		res.free();

		ScenePart* bust = ev.scene.find_part("bust")!!;
		MeshInvariants inv = mesh::check_invariants(&bust.mesh);
		test::eq(inv.ok, true);
		test::eq(inv.watertight, true);
		test::eq(inv.consistent_winding, true);
		test::gt(kiln_character_dsl_test_helpers::max_z_coord(&bust.mesh), 0.52);
		test::lt(kiln_character_dsl_test_helpers::min_radial_dist(&bust.mesh, { 0, -0.14, 0 }), 0.495);

		// Invalid sculpt brush and new builtin arguments roll back cleanly with zero leaks.
		String[*] bad_sculpts = {
			`bad = box(1) | sculpt_grab(at=(0,0,0), delta=(0,0,0.1), radius=0)`,
			`bad = box(1) | sculpt_inflate(at=(0,0,0), amount=0.1, radius=-0.1)`,
			`bad = box(1) | sculpt_crease([(0,0,0)], depth=0.01)`,
			`bad = box(1) | sculpt_smooth(strength=1.5)`,
			`bad = box(1) | sculpt_smooth(iters=100)`,
			`bad = skin_tree([("a", (0,0,0), 0.1, "missing")])`,
			`bad = box(1) | displace_proj("/tmp/kiln_no_such_file_leak.png")`,
		};
		foreach (bad : bad_sculpts)
		{
			EvalResult br = ev.eval(bad);
			test::eq(br.ok, false);
			test::gt(br.error.len, (sz)0);
			br.free();
		}
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
