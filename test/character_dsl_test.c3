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

<* Write a synthetic front T-pose turnaround PNG with a slim torso waist and wide arms. *>
fn void write_slim_turnaround_front_png(String path, uint w = 256, uint h = 256)
{
	char[] px = alloc::new_array(mem, char, (sz)w * (sz)h * 4);
	defer alloc::free(mem, px);

	double height_m = 1.56;
	double px_per_m = 140.0;
	double y_bot = 0.5 * (double)h + 0.5 * height_m * px_per_m;
	double cx = 0.5 * (double)w;

	for (uint y = 0; y < h; y++)
	{
		double t = (y_bot - ((double)y + 0.5)) / (height_m * px_per_m);
		for (uint x = 0; x < w; x++)
		{
			double xm = ((double)x + 0.5 - cx) / px_per_m;
			bool fg = false;
			if (t >= 0.0 && t <= 1.0)
			{
				if (t < 0.44)
				{
					// Two separate legs
					double leg_cx = 0.068;
					fg = math::abs(math::abs(xm) - leg_cx) <= 0.044;
				}
				else if (t < 0.78)
				{
					// Torso: hip (0.25m) -> narrow waist at t=0.58 (0.19m) -> chest (0.26m)
					double half_w;
					if (t < 0.58)
					{
						double u = (t - 0.44) / 0.14;
						half_w = 0.5 * (0.25 - 0.06 * u);
					}
					else
					{
						double u = (t - 0.58) / 0.20;
						half_w = 0.5 * (0.19 + 0.07 * u);
					}
					if (math::abs(xm) <= half_w) fg = true;
					// T-pose arms in upper chest band
					if (t >= 0.70 && t <= 0.77 && math::abs(xm) <= 0.65) fg = true;
				}
				else if (t < 0.82)
				{
					fg = math::abs(xm) <= 0.042;
				}
				else
				{
					double u = (t - 0.82) / 0.18;
					double r = math::sqrt(math::max(1.0 - (2.0 * u - 1.0) * (2.0 * u - 1.0), 0.0));
					fg = math::abs(xm) <= 0.11 * r;
				}
			}
			sz o = ((sz)y * (sz)w + (sz)x) * 4;
			if (fg)
			{
				px[o + 0] = 200;
				px[o + 1] = 200;
				px[o + 2] = 210;
				px[o + 3] = 255;
			}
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

<* Write a synthetic side T-pose turnaround PNG matching `write_slim_turnaround_front_png`. *>
fn void write_slim_turnaround_side_png(String path, uint w = 256, uint h = 256)
{
	char[] px = alloc::new_array(mem, char, (sz)w * (sz)h * 4);
	defer alloc::free(mem, px);

	double height_m = 1.56;
	double px_per_m = 140.0;
	double y_bot = 0.5 * (double)h + 0.5 * height_m * px_per_m;
	double cx = 0.5 * (double)w;

	for (uint y = 0; y < h; y++)
	{
		double t = (y_bot - ((double)y + 0.5)) / (height_m * px_per_m);
		for (uint x = 0; x < w; x++)
		{
			double zm = ((double)x + 0.5 - cx) / px_per_m;
			bool fg = false;
			if (t >= 0.0 && t <= 1.0)
			{
				if (t < 0.04)
				{
					fg = zm >= -0.05 && zm <= 0.15;
				}
				else if (t < 0.44)
				{
					fg = math::abs(zm) <= 0.046;
				}
				else if (t < 0.78)
				{
					double half_d;
					double cz = 0.0;
					if (t < 0.58)
					{
						double u = (t - 0.44) / 0.14;
						half_d = 0.5 * (0.20 - 0.06 * u);
						cz = 0.015 * u;
					}
					else
					{
						double u = (t - 0.58) / 0.20;
						half_d = 0.5 * (0.14 + 0.06 * u);
						cz = 0.015 * (1.0 - 0.5 * u);
					}
					fg = math::abs(zm - cz) <= half_d;
				}
				else if (t < 0.82)
				{
					fg = math::abs(zm) <= 0.042;
				}
				else
				{
					double u = (t - 0.82) / 0.18;
					double r = math::sqrt(math::max(1.0 - (2.0 * u - 1.0) * (2.0 * u - 1.0), 0.0));
					fg = math::abs(zm - 0.008) <= 0.105 * r;
				}
			}
			sz o = ((sz)y * (sz)w + (sz)x) * 4;
			if (fg)
			{
				px[o + 0] = 200;
				px[o + 1] = 200;
				px[o + 2] = 210;
				px[o + 3] = 255;
			}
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

<* Measure X and Z span of torso vertices in `[y_center - half_h, y_center + half_h]`. *>
fn void band_xz_span(PolyMesh* m, double y_center, double half_h, double* out_wx, double* out_wz)
{
	double min_x = double::max;
	double max_x = -double::max;
	double min_z = double::max;
	double max_z = -double::max;
	foreach (v : m.verts)
	{
		if (math::abs(v.y - y_center) > half_h) continue;
		if (v.x < min_x) min_x = v.x;
		if (v.x > max_x) max_x = v.x;
		if (v.z < min_z) min_z = v.z;
		if (v.z > max_z) max_z = v.z;
	}
	*out_wx = max_x - min_x;
	*out_wz = max_z - min_z;
}

<* Measure Y and Z span of arm vertices in `[x_center - half_w, x_center + half_w]` with `y > 1.0`. *>
fn void band_arm_yz_span(PolyMesh* m, double x_center, double half_w, double* out_wy, double* out_wz)
{
	double min_y = double::max;
	double max_y = -double::max;
	double min_z = double::max;
	double max_z = -double::max;
	foreach (v : m.verts)
	{
		if (v.y <= 1.0 || math::abs(v.x - x_center) > half_w) continue;
		if (v.y < min_y) min_y = v.y;
		if (v.y > max_y) max_y = v.y;
		if (v.z < min_z) min_z = v.z;
		if (v.z > max_z) max_z = v.z;
	}
	*out_wy = max_y - min_y;
	*out_wz = max_z - min_z;
}

<* End-to-end tests for character/anatomy/sculpt/garment `.kiln` DSL builtins and specs. *>
module kiln::character_dsl_test @test;

import std::collections::list;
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

fn void test_character_dsl_anime_proportions_silhouette_limb_ffd_and_region_queries()
{
	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
`import "std/anatomy.kiln"

material skin = color("#f0c6b0") | roughness(0.5)

base = humanoid_base(
  height=1.54,
  head_scale=1.42,
  style="anime",
  head_w=1.08,
  head_h=0.84,
  torso_len=0.85,
  leg_len=0.88,
  arm_len=0.86,
  eye_size=1.45,
  eye_height=1.35,
  iris_size=1.35,
  chin_taper=0.7,
  pose="tpose"
)

# Verify remaining new head_base/humanoid_base/character_humanoid kwargs too
stylized_head_test = head_base(
  style="stylized", head_w=1.05, head_h=0.92, head_d=0.95,
  anime=0.55, eye_h=1.25, iris_size=1.20, chin_taper=0.4
)
arched_body = humanoid_base(neck_len=1.15, spine_arch=0.65, pose="apose")
chibi_char = character_humanoid(
  height=1.40, style="anime", head_scale=1.45,
  head_w=1.10, head_h=0.86, head_d=0.96,
  torso_len=0.85, leg_len=0.85, arm_len=0.85, neck_len=0.90, spine_arch=0.30,
  eye_size=1.45, eye_height=1.35, iris_size=1.35, chin_taper=0.65
)

# Pipe humanoid_base into silhouette (target mode), limb_profile, and mirrored FFD on "face"
body = base
  | silhouette(
      by_tag("pelvis|abdomen|chest"),
      [
        (0.00, 0.24, 0.18),
        (0.42, (0.15, 0.12, -0.015)),
        (0.78, 0.26, 0.19, 0.012),
        (1.00, 0.18, 0.14, 0.0, 0.0)
      ],
      mode="target"
    )
  | limb_profile(
      "upper_arm|forearm",
      [
        (0.00, 1.0),
        (0.20, (1.26, 1.20)),
        (0.50, 0.78, 0.80),
        (0.76, 1.18, 1.14, -0.006),
        (1.00, 0.86, 0.88, 0.0, 0.0)
      ]
    )
  | ffd(
      (3, 4, 3),
      [
        ((2, 1, 1), (0.038, 0.0, 0.018)),
        ((2, 2, 1), (0.038, 0.0, 0.018)),
        ((2, 2, 2), (0.032, 0.0, 0.020)),
        (1, 0, 2, 0.030, -0.022, 0.014)
      ],
      faces="face",
      mirror_x=true
    )
  | mat(skin)

# Also exercise direct calls, 1-arg curve silhouette, 1-arg edits FFD, scalar grid FFD, and piped/direct region_* queries
cyl_shaped = silhouette(cyl(0.2, 1.0, segs=16), [(0.0, 1.2), (0.5, (0.7, 0.8)), (1.0, 1.1, 1.1)], axis=y, mode="scale")
limb_kw = base | limb_profile([(0.0, 1.0), (0.5, (0.85, 0.90)), (1.0, 1.05, 1.05, 0.0, 0.0)], faces="thigh|shin")
box_ffd = box(0.4) | subdivide(2) | ffd([((2, 2, 2), (0.04, 0.02, 0.03))], mirror=true)
box_ffd_n = ffd(box(0.4) | subdivide(2), 3, [((1, 2, 1), (0.0, 0.05, 0.0))])

ab_size = region_size(body, "abdomen")
ab_size_piped = body | region_size("abdomen")
torso_list_size = region_size(body, ["chest", "abdomen"])
ab_min = region_min(body, by_tag("abdomen"))
ab_max = body | region_max(["abdomen"])
wrist_center = region_center(body, "wrist")
wrist_center_piped = body | region_center(by_tag("wrist"))
chest_normal = region_normal(body, "chest")
chest_normal_piped = body | region_normal("chest")
top_normal = box(1.0) | region_normal(top)
base_face_min = region_min(base, "face")
body_face_min = region_min(body, "face")
base_face_max = region_max(base, "face")
body_face_max = region_max(body, "face")
`;
		EvalResult res = ev.eval(script);
		defer res.free();
		assert(res.ok, "anime/silhouette/limb_profile/ffd/region script failed: %s", res.error);
		test::eq(res.warnings.len(), (sz)0);

		String[9] part_names = {
			"base", "stylized_head_test", "arched_body", "chibi_char", "body",
			"cyl_shaped", "limb_kw", "box_ffd", "box_ffd_n",
		};
		foreach (pname : part_names)
		{
			ScenePart* sp = ev.scene.find_part(pname)!!;
			MeshInvariants inv = mesh::check_invariants(&sp.mesh);
			test::eq(inv.ok, true);
			test::eq(inv.watertight, true);
			test::eq(inv.consistent_winding, true);
			test::eq(inv.non_manifold_edges, (sz)0);
		}

		// Verify region_size / region_min / region_max on body abdomen reflect silhouette(mode="target").
		Value* ab_size = ev.vars.get_ref("ab_size")!!;
		Value* ab_size_p = ev.vars.get_ref("ab_size_piped")!!;
		Value* torso_ls = ev.vars.get_ref("torso_list_size")!!;
		Value* ab_min = ev.vars.get_ref("ab_min")!!;
		Value* ab_max = ev.vars.get_ref("ab_max")!!;
		double sx = ab_size.elems.get_ref(0).num;
		double sy = ab_size.elems.get_ref(1).num;
		double sz_val = ab_size.elems.get_ref(2).num;
		test::gt(sx, 0.14);
		test::lt(sx, 0.27);
		test::gt(sy, 0.10);
		test::lt(sy, 0.35);
		test::gt(sz_val, 0.10);
		test::lt(sz_val, 0.22);
		test::gt(torso_ls.elems.get_ref(1).num, sy);
		for (sz k = 0; k < 3; k++)
		{
			test::eq_approx(ab_size_p.elems.get_ref(k).num, ab_size.elems.get_ref(k).num, delta: 1e-12);
			test::eq_approx(
				ab_max.elems.get_ref(k).num - ab_min.elems.get_ref(k).num,
				ab_size.elems.get_ref(k).num,
				delta: 1e-9
			);
		}

		// Verify region_center(body, "wrist"): X-symmetric (~0) and elevated near shoulder level for 1.54m T-pose.
		Value* wc = ev.vars.get_ref("wrist_center")!!;
		Value* wc_p = ev.vars.get_ref("wrist_center_piped")!!;
		test::eq_approx(wc.elems.get_ref(0).num, 0.0, delta: 1e-6);
		test::gt(wc.elems.get_ref(1).num, 0.90);
		test::lt(wc.elems.get_ref(1).num, 1.35);
		test::lt(math::abs(wc.elems.get_ref(2).num), 0.12);
		for (sz k = 0; k < 3; k++)
		{
			test::eq_approx(wc_p.elems.get_ref(k).num, wc.elems.get_ref(k).num, delta: 1e-12);
		}

		// Verify region_normal(body, "chest") is a finite X-symmetric unit vector, and box top normal is (0, 1, 0).
		Value* cn = ev.vars.get_ref("chest_normal")!!;
		Value* cn_p = ev.vars.get_ref("chest_normal_piped")!!;
		double cnx = cn.elems.get_ref(0).num;
		double cny = cn.elems.get_ref(1).num;
		double cnz = cn.elems.get_ref(2).num;
		test::eq_approx(cnx, 0.0, delta: 1e-6);
		test::eq_approx(math::sqrt(cnx * cnx + cny * cny + cnz * cnz), 1.0, delta: 1e-9);
		for (sz k = 0; k < 3; k++)
		{
			test::eq_approx(cn_p.elems.get_ref(k).num, cn.elems.get_ref(k).num, delta: 1e-12);
		}

		Value* tn = ev.vars.get_ref("top_normal")!!;
		test::eq_approx(tn.elems.get_ref(0).num, 0.0, delta: 1e-9);
		test::eq_approx(tn.elems.get_ref(1).num, 1.0, delta: 1e-9);
		test::eq_approx(tn.elems.get_ref(2).num, 0.0, delta: 1e-9);

		// Verify FFD on "face" with mirror_x=true puffed cheeks outward & dropped chin symmetrically.
		Value* bf_min = ev.vars.get_ref("base_face_min")!!;
		Value* af_min = ev.vars.get_ref("body_face_min")!!;
		Value* bf_max = ev.vars.get_ref("base_face_max")!!;
		Value* af_max = ev.vars.get_ref("body_face_max")!!;
		test::lt(af_min.elems.get_ref(0).num, bf_min.elems.get_ref(0).num - 0.002);
		test::gt(af_max.elems.get_ref(0).num, bf_max.elems.get_ref(0).num + 0.002);
		test::lt(af_min.elems.get_ref(1).num, bf_min.elems.get_ref(1).num - 0.002);

		// Verify invalid parameters and empty selections roll back cleanly with zero leaks.
		String[*] bad_cases = {
			`bad = head_base(style="manga")`,
			`bad = humanoid_base(torso_len=0.05)`,
			`bad = box(1) | silhouette([(0.0, 1.0)])`,
			`bad = box(1) | silhouette([(0.0, 1.0), (1.0, 1.2)], mode="stretch")`,
			`bad = box(1) | silhouette("missing_tag", [(0.0, 1.0), (1.0, 1.2)])`,
			`bad = box(1) | limb_profile([(0.0, 0.01), (1.0, 1.0)])`,
			`bad = box(1) | limb_profile("missing_tag", [(0.0, 1.0), (1.0, 1.2)])`,
			`bad = box(1) | ffd((1, 3, 3), [((0, 0, 0), (0.01, 0, 0))])`,
			`bad = box(1) | ffd((3, 3, 3), [((3, 0, 0), (0.01, 0, 0))])`,
			`bad = box(1) | ffd([((0, 0, 0), (0.01, 0, 0))], faces="missing_tag")`,
			`bad = region_size(body, "no_such_region")`,
			`bad = body | region_center("")`,
			`bad = box(1) | region_normal(all)`,
		};
		foreach (bad : bad_cases)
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

fn void test_character_dsl_wave1_archetypes_surface_curves_hair_cull_and_fit()
{
	String front_png = "/tmp/kiln_char_dsl_wave1_front.png";
	kiln_character_dsl_test_helpers::write_slim_turnaround_front_png(front_png);
	defer (void)file::delete(front_png);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script = string::tformat(
`import "std/anatomy.kiln"

material hair_mat = color("#3b2820") | roughness(0.6)
material strap_mat = color("#6a4228") | roughness(0.55)
material armor_mat = color("#334455") | roughness(0.45)

# 1. Archetypes (adult vs jrpg + explicit overrides) and vertical face sliders
adult = humanoid_base(archetype="adult")
jrpg = humanoid_base(archetype="jrpg")
jrpg_custom = humanoid_base(
  archetype="jrpg",
  height=1.50,
  hand_scale=1.50,
  foot_scale=1.40,
  wrist_thick=1.20,
  ankle_thick=1.18,
  hip_spacing=0.84,
  shoulder_slope=0.35,
  eye_y=0.15,
  nose_y=-0.10,
  mouth_y=-0.20
)
head_shifted = head_base(eye_y=0.2, nose_y=-0.1, mouth_y=-0.2)
char_jrpg = character_humanoid(archetype="jrpg")
char_adult = character_humanoid(archetype="adult")

# 2. limb_profile(..., mode="target") in .kiln
limb_target = adult
  | limb_profile(
      by_tag("upper_arm|forearm"),
      [(0.0, 0.095, 0.095), (0.5, 0.075, 0.075), (1.0, 0.055, 0.052)],
      mode="target"
    )

# 3. project_curve (piped & direct on part name) piped into tube() / sweep()
strap_pts = jrpg | project_curve([(0.08, 0.92, 0.14), (0.0, 1.08, 0.16), (-0.09, 1.24, -0.10)], offset=0.005)
strap_tube = tube([(p, (0.010, 0.004)) for p in strap_pts], segs=6) | mat(strap_mat)

belt_pts = project_curve("jrpg", [(0.0, 0.80, 0.16), (0.16, 0.80, 0.0), (0.0, 0.80, -0.16), (-0.16, 0.80, 0.0)], offset=0.005, closed=true)
belt_sweep = sweep([(-0.004, -0.014), (0.004, -0.014), (0.004, 0.014), (-0.004, 0.014)], belt_pts, closed=true) | mat(strap_mat)

# 4. hair_lock (piped + direct) and hair_anime_bob(body) on JRPG & Chibi
lock = jrpg | hair_lock(root=(0.045, 1.48, 0.065), tip_dir=(0.05, -1.0, 0.08), len=0.20, mirror_x=true) | mat(hair_mat)
lock_direct = hair_lock("jrpg", (0.0, 1.50, 0.08), len=0.14, curl=0.25)
bob = hair_anime_bob(jrpg) | mat(hair_mat)
bob_parted = hair_anime_bob(humanoid_base(archetype="chibi"), part_x=0.015, len=0.16, volume=1.1)

# 5. cull_under reducing body faces underneath garments while staying watertight 2-manifold
vest = adult | extract(by_tag("chest|abdomen"), offset=0.006, thickness=0.005, border_smooth=3) | mat(armor_mat)
trousers = adult | extract(by_tag("pelvis|thigh|shin"), offset=0.005, thickness=0.004, border_smooth=3) | mat(armor_mat)
culled = adult | cull_under([vest, trousers], max_depth=0.045, keep_rim=1)
culled_single = cull_under(adult, "vest")

# 6. fit_silhouette reshaping torso cleanly from temporary front PNG
fitted = adult | fit_silhouette(by_tag("pelvis|abdomen|chest"), "%s")
fitted_direct = fit_silhouette(adult, "%s", faces="pelvis|abdomen|chest")
`, front_png, front_png);
		EvalResult res = ev.eval(script);
		defer res.free();
		assert(res.ok, "wave1 character DSL script failed: %s", res.error);
		test::eq(res.warnings.len(), (sz)0);

		String[*] parts = {
			"adult", "jrpg", "jrpg_custom", "head_shifted", "char_jrpg", "char_adult",
			"limb_target", "strap_tube", "belt_sweep",
			"lock", "lock_direct", "bob", "bob_parted",
			"culled", "culled_single", "fitted", "fitted_direct"
		};
		foreach (pname : parts)
		{
			ScenePart* sp = ev.scene.find_part(pname)!!;
			MeshInvariants inv = mesh::check_invariants(&sp.mesh);
			test::eq(inv.ok, true);
			test::eq(inv.watertight, true);
			test::eq(inv.consistent_winding, true);
			test::eq(inv.non_manifold_edges, (sz)0);
		}

		// Verify `jrpg` vs `adult` & `jrpg_custom` overrides.
		PolyMesh* m_adult = &ev.scene.find_part("adult")!!.mesh;
		PolyMesh* m_jrpg = &ev.scene.find_part("jrpg")!!.mesh;
		PolyMesh* m_jcust = &ev.scene.find_part("jrpg_custom")!!.mesh;
		test::eq_approx(m_adult.aabb().size().y, 1.80, delta: 0.01);
		test::eq_approx(m_jrpg.aabb().size().y, 1.56, delta: 0.01);
		test::eq_approx(m_jcust.aabb().size().y, 1.50, delta: 0.01);

		// Hand scale override `1.50` at `height=1.50` gives larger relative hand depth than `jrpg` (`1.38` at `1.56`).
		double jrpg_palm_z = mesh::region_aabb(m_jrpg, mesh::make_tag_selector("palm|middle")!!).size().z / 1.56;
		double cust_palm_z = mesh::region_aabb(m_jcust, mesh::make_tag_selector("palm|middle")!!).size().z / 1.50;
		test::gt(cust_palm_z, jrpg_palm_z * 1.05);

		// `character_humanoid(archetype="jrpg")` must not be clobbered by adult 1.80 height.
		PolyMesh* m_c_jrpg = &ev.scene.find_part("char_jrpg")!!.mesh;
		PolyMesh* m_c_adult = &ev.scene.find_part("char_adult")!!.mesh;
		test::eq_approx(m_c_jrpg.aabb().size().y, 1.56, delta: 0.01);
		test::eq_approx(m_c_adult.aabb().size().y, 1.80, delta: 0.01);

		// Verify `project_curve` returned a 3-tuple list of >= 16 points.
		Value* spts = ev.vars.get_ref("strap_pts")!!;
		test::eq(spts.kind, ValueKind.LIST);
		test::ge(spts.elems.len(), (sz)16);

		// Verify `hair_anime_bob` tags all faces `"hair"`.
		PolyMesh* m_bob = &ev.scene.find_part("bob")!!.mesh;
		test::eq(kiln_character_dsl_test_helpers::count_tagged_faces(m_bob, "hair"), m_bob.faces.len());

		// Verify `cull_under` significantly reduced hidden torso/leg skin faces while preserving watertight topology.
		PolyMesh* m_culled = &ev.scene.find_part("culled")!!.mesh;
		test::lt(m_culled.faces.len(), m_adult.faces.len() - 800);
		test::lt(
			kiln_character_dsl_test_helpers::count_tagged_faces(m_culled, "abdomen|thigh|shin"),
			kiln_character_dsl_test_helpers::count_tagged_faces(m_adult, "abdomen|thigh|shin") / 2
		);

		// Verify `fit_silhouette` slimmed the adult torso waist toward the synthetic 0.19m PNG waist.
		PolyMesh* m_fitted = &ev.scene.find_part("fitted")!!.mesh;
		double adult_ab_w = mesh::region_aabb(m_adult, mesh::make_tag_selector("abdomen")!!).size().x;
		double fitted_ab_w = mesh::region_aabb(m_fitted, mesh::make_tag_selector("abdomen")!!).size().x;
		test::lt(fitted_ab_w, adult_ab_w - 0.04);

		// Error cases roll back cleanly with zero leaks.
		@pool()
		{
			String bad_tag_fit = string::tformat(`bad = adult | fit_silhouette("missing_tag", "%s")`, front_png);
			String[*] bad_cases = {
				`bad = humanoid_base(archetype="centaur")`,
				`bad = head_base(eye_y=5.0)`,
				`bad = adult | limb_profile("upper_arm", [(0, 1.0), (1, 1.0)], mode="stretch")`,
				`bad = adult | limb_profile("upper_arm", [(0, 0.002), (1, 0.05)], mode="target")`,
				`bad = project_curve("missing_part", [(0,0,0), (0,1,0)])`,
				`bad = adult | project_curve([(0,0,0)])`,
				`bad = adult | hair_lock()`,
				`bad = adult | hair_lock((0,1,0), segs=2)`,
				`bad = adult | cull_under()`,
				`bad = adult | cull_under(["missing_part"])`,
				`bad = adult | cull_under([vest], max_depth=-0.1)`,
				`bad = adult | fit_silhouette("/tmp/kiln_missing_turnaround_xyz.png")`,
				bad_tag_fit,
			};
			foreach (bad : bad_cases)
			{
				EvalResult br = ev.eval(bad);
				test::eq(br.ok, false);
				test::gt(br.error.len, (sz)0);
				br.free();
			}
		};

		// Sandbox blocks escaping fit_silhouette paths.
		ev.set_sandbox_root("/tmp/kiln_fit_sb_unused");
		EvalResult sb_err = ev.eval(`bad = adult | fit_silhouette("../kiln_char_dsl_wave1_front.png")`);
		test::eq(sb_err.ok, false);
		test::gt(sb_err.error.len, (sz)0);
		sb_err.free();
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}

fn void test_character_dsl_smooth_base_loop_cut_shape_ring_and_trace_turnaround()
{
	String front_png = "/tmp/kiln_char_dsl_wave2_front.png";
	String side_png = "/tmp/kiln_char_dsl_wave2_side.png";
	kiln_character_dsl_test_helpers::write_slim_turnaround_front_png(front_png);
	kiln_character_dsl_test_helpers::write_slim_turnaround_side_png(side_png);
	defer (void)file::delete(front_png);
	defer (void)file::delete(side_png);

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script = string::tformat(
`import "std/anatomy.kiln"

# 1. Smooth neutral anatomy (muscle_tone=0.0) and smooth_base helper + character_humanoid forwarding
neutral = humanoid_base(height=1.80, pose="tpose", muscle_tone=0.0)
muscular = humanoid_base(height=1.80, pose="tpose", muscle_tone=0.95)
sb = smooth_base(height=1.50, pose="tpose")
sb_equiv = humanoid_base(height=1.50, pose="tpose", style="anime", head_scale=1.0, muscle_tone=0.0, subdivs=1)
char_smooth = character_humanoid(height=1.50, pose="tpose", muscle_tone=0.0)
auto_tone = humanoid_base(archetype="jrpg", muscle_tone="auto")

# 2. Blender Ctrl+R loop_cut (vertical torso, mirrored X-axis forearms, string dir, direct call, tagged shins)
waist_cut = neutral | loop_cut(at=(0.0, 0.95, 0.0), dir=y, cuts=3, smooth=true)
arm_cut = neutral | loop_cut(at=(0.45, 1.38, 0.0), dir=(1, 0, 0), cuts=2, mirror_x=true)
shin_cut = loop_cut(neutral, (0.11, 0.30, 0.0), "y", 2, slide=0.15, mirror_x=true, faces=by_tag("shin"))

# 3. Proportional ring shaping (shape_ring): slim waist + mirrored forearm & calf shaping
slim_waist = waist_cut | shape_ring(at=(0.0, 1.05, 0.0), scale=(0.88, 0.90), radius=0.14, smooth=2)
thick_arms = arm_cut | shape_ring(at=(0.45, 1.38, 0.0), scale=1.15, axis="auto", radius=0.10, smooth=2, mirror_x=true)
calf_shift = shape_ring(shin_cut, (0.11, 0.30, 0.0), (1.12, 1.14), 0.12, shift=(0.0, 0.0, -0.008), axis=auto, mirror_x=true, faces="shin")

# 4. fit_silhouette(..., pin_ends=true) vs unpinned + whole-body trace_turnaround
wide_tpose = humanoid_base(height=1.56, pose="tpose", shoulder_w=0.44, waist_w=0.31, hip_w=0.36, limb_thick=1.22, muscle_tone=0.0)
fit_unpinned = wide_tpose | fit_silhouette(by_tag("pelvis|abdomen|chest"), "%s", side="%s", pin_ends=false)
fit_pinned = wide_tpose | fit_silhouette(by_tag("pelvis|abdomen|chest"), "%s", side="%s", pin_ends=true)
traced = wide_tpose | trace_turnaround("%s", side="%s", strength=1.0, smooth=2)
traced_direct = trace_turnaround(wide_tpose, "%s")
traced_zero = wide_tpose | trace_turnaround("%s", strength=0.0)
`, front_png, side_png, front_png, side_png, front_png, side_png, front_png, front_png);

		EvalResult res = ev.eval(script);
		defer res.free();
		assert(res.ok, "wave2 character DSL script failed: %s", res.error);
		test::eq(res.warnings.len(), (sz)0);

		String[*] parts = {
			"neutral", "muscular", "sb", "sb_equiv", "char_smooth", "auto_tone",
			"waist_cut", "arm_cut", "shin_cut",
			"slim_waist", "thick_arms", "calf_shift",
			"wide_tpose", "fit_unpinned", "fit_pinned",
			"traced", "traced_direct", "traced_zero"
		};
		foreach (pname : parts)
		{
			ScenePart* sp = ev.scene.find_part(pname)!!;
			MeshInvariants inv = mesh::check_invariants(&sp.mesh);
			test::eq(inv.ok, true);
			test::eq(inv.watertight, true);
			test::eq(inv.consistent_winding, true);
			test::eq(inv.non_manifold_edges, (sz)0);
			test::eq(inv.nan_verts, (sz)0);
			test::eq(inv.degenerate_faces, (sz)0);
			test::gt(inv.volume, 0.0);
		}

		// Verify smooth_base(height=1.50) matches humanoid_base(muscle_tone=0.0) and character_humanoid(muscle_tone=0.0).
		PolyMesh* m_sb = &ev.scene.find_part("sb")!!.mesh;
		PolyMesh* m_sb_eq = &ev.scene.find_part("sb_equiv")!!.mesh;
		PolyMesh* m_char = &ev.scene.find_part("char_smooth")!!.mesh;
		test::eq_approx(m_sb.aabb().size().y, 1.50, delta: 0.01);
		test::eq_approx(m_char.aabb().size().y, 1.50, delta: 0.01);
		test::eq(m_sb.verts.len(), m_sb_eq.verts.len());
		test::eq(m_sb.faces.len(), m_sb_eq.faces.len());

		// muscle_tone=0.0 vs muscle_tone=0.95 changes limb/torso musculature noticeably.
		PolyMesh* m_neutral = &ev.scene.find_part("neutral")!!.mesh;
		PolyMesh* m_muscular = &ev.scene.find_part("muscular")!!.mesh;
		double diff_sum = 0.0;
		for (sz vi = 0; vi < m_neutral.verts.len(); vi++)
		{
			Vec3d d = m_muscular.verts[vi] - m_neutral.verts[vi];
			diff_sum += d.dot(d);
		}
		test::gt(diff_sum, 0.005);

		// Verify loop_cut added rings and preserved X symmetry.
		PolyMesh* m_waist = &ev.scene.find_part("waist_cut")!!.mesh;
		PolyMesh* m_arm = &ev.scene.find_part("arm_cut")!!.mesh;
		PolyMesh* m_shin = &ev.scene.find_part("shin_cut")!!.mesh;
		test::gt(m_waist.faces.len(), m_neutral.faces.len() + 20);
		test::gt(m_arm.faces.len(), m_neutral.faces.len() + 20);
		test::gt(m_shin.faces.len(), m_neutral.faces.len() + 10);
		Aabb3d arm_box = m_arm.aabb();
		test::eq_approx(arm_box.min.x + arm_box.max.x, 0.0, delta: 1e-6);

		// Verify shape_ring slimmed waist and thickened mirrored arms symmetrically.
		PolyMesh* m_slim = &ev.scene.find_part("slim_waist")!!.mesh;
		double wb_x;
		double wb_z;
		double wa_x;
		double wa_z;
		kiln_character_dsl_test_helpers::band_xz_span(m_waist, 1.05, 0.03, &wb_x, &wb_z);
		kiln_character_dsl_test_helpers::band_xz_span(m_slim, 1.05, 0.03, &wa_x, &wa_z);
		test::lt(wa_x, wb_x * 0.92);
		test::lt(wa_z, wb_z * 0.93);

		PolyMesh* m_tarms = &ev.scene.find_part("thick_arms")!!.mesh;
		double ab_y;
		double ab_z;
		double aa_y;
		double aa_z;
		double aa_ly;
		double aa_lz;
		kiln_character_dsl_test_helpers::band_arm_yz_span(m_arm, 0.45, 0.03, &ab_y, &ab_z);
		kiln_character_dsl_test_helpers::band_arm_yz_span(m_tarms, 0.45, 0.03, &aa_y, &aa_z);
		kiln_character_dsl_test_helpers::band_arm_yz_span(m_tarms, -0.45, 0.03, &aa_ly, &aa_lz);
		test::gt(aa_y, ab_y * 1.10);
		test::gt(aa_z, ab_z * 1.10);
		test::eq_approx(aa_ly, aa_y, delta: 1e-6);
		test::eq_approx(aa_lz, aa_z, delta: 1e-6);
		test::eq_approx(m_tarms.aabb().min.x + m_tarms.aabb().max.x, 0.0, delta: 1e-6);

		PolyMesh* m_calf = &ev.scene.find_part("calf_shift")!!.mesh;
		Aabb3d shin_b0 = mesh::region_aabb(m_shin, mesh::make_tag_selector("shin")!!);
		Aabb3d shin_b1 = mesh::region_aabb(m_calf, mesh::make_tag_selector("shin")!!);
		test::lt(shin_b1.min.z, shin_b0.min.z - 0.004);
		test::eq_approx(m_calf.aabb().min.x + m_calf.aabb().max.x, 0.0, delta: 1e-6);

		// Verify fit_silhouette(pin_ends=true) keeps chest top & pelvis bottom pinned while slimming abdomen.
		PolyMesh* m_wide = &ev.scene.find_part("wide_tpose")!!.mesh;
		PolyMesh* m_unpin = &ev.scene.find_part("fit_unpinned")!!.mesh;
		PolyMesh* m_pin = &ev.scene.find_part("fit_pinned")!!.mesh;
		FaceSelector torso_sel = mesh::make_tag_selector("pelvis|abdomen|chest")!!;
		Aabb3d tbox = mesh::region_aabb(m_wide, torso_sel);
		List {sz} tfaces = mesh::select_faces(m_wide, torso_sel, &tracker);
		defer tfaces.free();
		double max_pin_end_jump = 0.0;
		double max_unpin_end_jump = 0.0;
		foreach (fi : tfaces)
		{
			foreach (vi : m_wide.face_indices(fi))
			{
				Vec3d p0 = m_wide.verts[vi];
				if (p0.y <= tbox.min.y + 1e-7 || p0.y >= tbox.max.y - 1e-7)
				{
					Vec3d dp = m_pin.verts[vi] - p0;
					Vec3d du = m_unpin.verts[vi] - p0;
					double jp = math::sqrt(dp.dot(dp));
					double ju = math::sqrt(du.dot(du));
					if (jp > max_pin_end_jump) max_pin_end_jump = jp;
					if (ju > max_unpin_end_jump) max_unpin_end_jump = ju;
				}
			}
		}
		test::lt(max_pin_end_jump, 1e-7);
		test::gt(max_unpin_end_jump, 0.005);
		test::lt(
			mesh::region_aabb(m_pin, mesh::make_tag_selector("abdomen")!!).size().x,
			mesh::region_aabb(m_wide, mesh::make_tag_selector("abdomen")!!).size().x - 0.04
		);

		// Verify trace_turnaround slimmed torso/limbs toward PNG, kept eyeballs intact, and strength=0.0 cloned exactly.
		PolyMesh* m_traced = &ev.scene.find_part("traced")!!.mesh;
		PolyMesh* m_tzero = &ev.scene.find_part("traced_zero")!!.mesh;
		test::eq(m_tzero.verts.len(), m_wide.verts.len());
		test::eq(m_tzero.faces.len(), m_wide.faces.len());
		test::eq_approx(m_traced.aabb().min.y, m_wide.aabb().min.y, delta: 1e-6);
		test::eq_approx(m_traced.aabb().min.x + m_traced.aabb().max.x, 0.0, delta: 1e-5);
		test::lt(
			mesh::region_aabb(m_traced, mesh::make_tag_selector("abdomen")!!).size().x,
			mesh::region_aabb(m_wide, mesh::make_tag_selector("abdomen")!!).size().x - 0.04
		);
		test::lt(
			mesh::region_aabb(m_traced, mesh::make_tag_selector("abdomen")!!).size().z,
			mesh::region_aabb(m_wide, mesh::make_tag_selector("abdomen")!!).size().z - 0.02
		);
		test::gt(kiln_character_dsl_test_helpers::count_tagged_faces(m_traced, "eye_iris"), (sz)0);

		// Error rollback cases (invalid bounds, missing args, unknown kwargs, non-quads, bad images).
		@pool()
		{
			String bad_pin = string::tformat(`bad = wide_tpose | fit_silhouette("abdomen", "%s", pin_ends=123)`, front_png);
			String bad_trace_str = string::tformat(`bad = wide_tpose | trace_turnaround("%s", strength=1.8)`, front_png);
			String bad_trace_sm = string::tformat(`bad = wide_tpose | trace_turnaround("%s", smooth=13)`, front_png);
			String bad_trace_kw = string::tformat(`bad = wide_tpose | trace_turnaround("%s", bogus=1)`, front_png);
			String[*] bad_cases = {
				`bad = humanoid_base(muscle_tone=-0.1)`,
				`bad = humanoid_base(muscle_tone=1.2)`,
				`bad = neutral | loop_cut()`,
				`bad = neutral | loop_cut(at=(0,0.95,0), dir=(0,0,0))`,
				`bad = neutral | loop_cut(at=(0,0.95,0), dir="diag")`,
				`bad = neutral | loop_cut(at=(0,0.95,0), cuts=0)`,
				`bad = neutral | loop_cut(at=(0,0.95,0), cuts=99)`,
				`bad = neutral | loop_cut(at=(0,0.95,0), slide=0.95)`,
				`bad = neutral | loop_cut(at=(0,0.95,0), faces="missing_tag")`,
				`bad = icosphere(0.5, 1) | loop_cut(at=(0.5,0,0))`,
				`bad = neutral | loop_cut(at=(0,0.95,0), bogus=1)`,
				`bad = neutral | shape_ring()`,
				`bad = neutral | shape_ring(at=(0,1.0,0), scale=0.05)`,
				`bad = neutral | shape_ring(at=(0,1.0,0), scale=(1.0, 4.5))`,
				`bad = neutral | shape_ring(at=(0,1.0,0), radius=0.0)`,
				`bad = neutral | shape_ring(at=(0,1.0,0), radius=2.5)`,
				`bad = neutral | shape_ring(at=(0,1.0,0), smooth=-1)`,
				`bad = neutral | shape_ring(at=(0,1.0,0), smooth=17)`,
				`bad = neutral | shape_ring(at=(0,1.0,0), axis="diag")`,
				`bad = neutral | shape_ring(at=(0,1.0,0), faces="missing_tag")`,
				`bad = neutral | shape_ring((0,1,0), 1.0, 0.1, 99)`,
				`bad = neutral | shape_ring(at=(0,1.0,0), bogus=1)`,
				bad_pin,
				`bad = wide_tpose | trace_turnaround()`,
				`bad = wide_tpose | trace_turnaround("")`,
				`bad = wide_tpose | trace_turnaround(123)`,
				`bad = wide_tpose | trace_turnaround("/tmp/kiln_missing_trace_dsl_999.png")`,
				bad_trace_str,
				bad_trace_sm,
				bad_trace_kw,
			};
			foreach (bad : bad_cases)
			{
				EvalResult br = ev.eval(bad);
				test::eq(br.ok, false);
				test::gt(br.error.len, (sz)0);
				br.free();
			}
		};

		// Sandbox blocks escaping trace_turnaround front & side paths.
		ev.set_sandbox_root("/tmp/kiln_trace_sb_unused");
		@pool()
		{
			String bad_sb_front = `bad = wide_tpose | trace_turnaround("../kiln_char_dsl_wave2_front.png")`;
			String bad_sb_side = string::tformat(`bad = wide_tpose | trace_turnaround("%s", side="../kiln_char_dsl_wave2_side.png")`, front_png);
			String[2] sb_cases = { bad_sb_front, bad_sb_side };
			foreach (bad : sb_cases)
			{
				EvalResult sb_err = ev.eval(bad);
				test::eq(sb_err.ok, false);
				test::gt(sb_err.error.len, (sz)0);
				sb_err.free();
			}
		};
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
