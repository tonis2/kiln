<* Helpers for character painting, spatial masks, projected decals, and `std/characters.kiln` tests. *>
module kiln_tex_character_test_helpers;

import std::math;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;

<* Return the root `ExprId` of the first `MATERIAL` statement in `ast`. *>
fn lang::ExprId first_material_expr(lang::Program* ast)
{
	foreach (sid : ast.top_stmts)
	{
		lang::Stmt st = *ast.stmt(sid);
		if (st.kind == MATERIAL) return st.material.value;
	}
	unreachable("No material statement in test script");
}

<* Verify every PBR sample field is finite and within valid physical bounds. *>
fn bool pbr_valid(PbrSample s)
{
	if (!math::is_finite(s.height) || !math::is_finite(s.detail_bump)) return false;
	if (!math::is_finite(s.albedo.x) || s.albedo.x < 0.0f || s.albedo.x > 1.0f) return false;
	if (!math::is_finite(s.albedo.y) || s.albedo.y < 0.0f || s.albedo.y > 1.0f) return false;
	if (!math::is_finite(s.albedo.z) || s.albedo.z < 0.0f || s.albedo.z > 1.0f) return false;
	if (!math::is_finite(s.alpha) || s.alpha < 0.0f || s.alpha > 1.0f) return false;
	if (!math::is_finite(s.roughness) || s.roughness < 0.02f || s.roughness > 1.0f) return false;
	if (!math::is_finite(s.metallic) || s.metallic < 0.0f || s.metallic > 1.0f) return false;
	if (!math::is_finite(s.ao) || s.ao < 0.0f || s.ao > 1.0f) return false;
	if (!math::is_finite(s.clearcoat) || s.clearcoat < 0.0f || s.clearcoat > 1.0f) return false;
	if (!math::is_finite(s.clearcoat_roughness) || s.clearcoat_roughness < 0.0f || s.clearcoat_roughness > 1.0f) return false;
	return true;
}

<* Build an unwrapped sphere head `BakedMaps` centered at `center` with radius `radius`. *>
fn BakedMaps make_baked_head_maps(Vec3d center, double radius, uint res, Allocator allocator = mem)
{
	PolyMesh head = mesh::prim_sphere(radius, 24, 16)!!;
	defer head.free();
	mesh::op_move(&head, center.x, center.y, center.z);
	mesh::op_uv_unwrap(&head, 50.0, 0.02)!!;
	TriMesh tri = head.triangulate(mem);
	defer tri.free();
	return tex::bake_geometry_maps(
		&head,
		&tri,
		null,
		{ .res = res, .ao_samples = 8, .threads = 2 },
		allocator)!!;
}

<* Verification test suite for 3D spatial masks, `decal_proj`, and `std/characters.kiln`. *>
module kiln_tex_character_test @test;

import std::core::mem::allocators;
import std::io::file;
import std::math;
import image;
import image::png;
import kiln::kmath;
import kiln::lang;
import kiln::mesh;
import kiln::tex;
import kiln_tex_character_test_helpers;

fn void test_mask_ellipsoid_center_falloff_rot_mirror_and_scalar_radii()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"cheek_c = (0.05, 1.52, 0.08)\n"
		"material m_sharp {\n"
		"    m = mask_ellipsoid(center=(0.1, 0.2, 0.3), radii=(0.2, 0.1, 0.05), soft=0.0)\n"
		"    pbr(color=\"#888\", height=m)\n"
		"}\n"
		"material m_soft {\n"
		"    m = mask_ellipsoid((0.0, 0.0, 0.0), 0.2, (0, 0, 0), 0.40, false)\n"
		"    pbr(color=\"#888\", height=m)\n"
		"}\n"
		"material m_rot {\n"
		"    m = mask_ellipsoid(center=(0, 1.0, 0), radii=(0.3, 0.1, 0.1), rot=(0, 0, 90), soft=0.0)\n"
		"    pbr(color=\"#888\", height=m)\n"
		"}\n"
		"material m_rot3d {\n"
		"    m = mask_ellipsoid(center=(0, 0, 0), radii=(0.4, 0.1, 0.1), rot=(20, 35, 45), soft=0.0)\n"
		"    pbr(color=\"#888\", height=m)\n"
		"}\n"
		"material m_mirror {\n"
		"    m = mask_ellipsoid(center=cheek_c, radii=(0.04, 0.03, 0.04), soft=0.35, mirror_x=true)\n"
		"    pbr(color=\"#888\", height=m)\n"
		"}\n";

	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	// 1. Sharp boundary: center = 1, inside = 1, outside = 0.
	TexProgram* p_sharp = ev.tex_programs.get_ref(ev.scene.mat_map["m_sharp"]!!)!!;
	EvalCtx c_center = { .pos = { 0.1f, 0.2f, 0.3f }, .normal = { 0, 1, 0 } };
	EvalCtx c_in = { .pos = { 0.28f, 0.2f, 0.3f }, .normal = { 0, 1, 0 } };
	EvalCtx c_out = { .pos = { 0.31f, 0.2f, 0.3f }, .normal = { 0, 1, 0 } };
	EvalCtx c_out_z = { .pos = { 0.1f, 0.2f, 0.36f }, .normal = { 0, 1, 0 } };
	test::eq_approx(p_sharp.eval(&c_center).height, 1.0, delta: 1e-5);
	test::eq_approx(p_sharp.eval(&c_in).height, 1.0, delta: 1e-5);
	test::eq_approx(p_sharp.eval(&c_out).height, 0.0, delta: 1e-5);
	test::eq_approx(p_sharp.eval(&c_out_z).height, 0.0, delta: 1e-5);

	// 2. Scalar radii broadcast + smooth falloff over [1 - soft, 1] = [0.6, 1.0].
	TexProgram* p_soft = ev.tex_programs.get_ref(ev.scene.mat_map["m_soft"]!!)!!;
	EvalCtx s0 = { .pos = { 0.0f, 0.0f, 0.0f } };
	EvalCtx s_inner = { .pos = { 0.11f, 0.0f, 0.0f } }; // d = 0.55 <= 0.60
	EvalCtx s_mid = { .pos = { 0.16f, 0.0f, 0.0f } };   // d = 0.80 -> t = 0.5 -> 0.5
	EvalCtx s_edge = { .pos = { 0.20f, 0.0f, 0.0f } };  // d = 1.00 -> 0.0
	EvalCtx s_far = { .pos = { 0.35f, 0.0f, 0.0f } };
	test::eq_approx(p_soft.eval(&s0).height, 1.0, delta: 1e-5);
	test::eq_approx(p_soft.eval(&s_inner).height, 1.0, delta: 1e-5);
	test::eq_approx(p_soft.eval(&s_mid).height, 0.5, delta: 1e-3);
	test::eq_approx(p_soft.eval(&s_edge).height, 0.0, delta: 1e-5);
	test::eq_approx(p_soft.eval(&s_far).height, 0.0, delta: 1e-5);

	// 3. Z-rotation by 90 deg rotates long X axis (0.3) onto +Y.
	TexProgram* p_rot = ev.tex_programs.get_ref(ev.scene.mat_map["m_rot"]!!)!!;
	EvalCtx r_along_y = { .pos = { 0.0f, 1.25f, 0.0f } };
	EvalCtx r_along_x = { .pos = { 0.25f, 1.0f, 0.0f } };
	test::eq_approx(p_rot.eval(&r_along_y).height, 1.0, delta: 1e-5);
	test::eq_approx(p_rot.eval(&r_along_x).height, 0.0, delta: 1e-5);

	// 4. General 3-axis Euler rotation matches `kmath::mat4d_rotate_euler_deg`.
	TexProgram* p_rot3 = ev.tex_programs.get_ref(ev.scene.mat_map["m_rot3d"]!!)!!;
	Mat4d rot_m = kmath::mat4d_rotate_euler_deg({ 20.0, 35.0, 45.0 });
	Vec3d world_tip_in = rot_m.mul_dir({ 0.35, 0.0, 0.0 });
	Vec3d world_side_out = rot_m.mul_dir({ 0.0, 0.25, 0.0 });
	EvalCtx r3_in = { .pos = kmath::vec3d_to_f(world_tip_in) };
	EvalCtx r3_out = { .pos = kmath::vec3d_to_f(world_side_out) };
	test::eq_approx(p_rot3.eval(&r3_in).height, 1.0, delta: 1e-5);
	test::eq_approx(p_rot3.eval(&r3_out).height, 0.0, delta: 1e-5);

	// 5. Unclamped top-level script tuple (`y = 1.52 > 1.0`) + `mirror_x = true`.
	TexProgram* p_mir = ev.tex_programs.get_ref(ev.scene.mat_map["m_mirror"]!!)!!;
	EvalCtx m_pos_x = { .pos = { 0.05f, 1.52f, 0.08f } };
	EvalCtx m_neg_x = { .pos = { -0.05f, 1.52f, 0.08f } };
	EvalCtx m_pos_fall = { .pos = { 0.082f, 1.52f, 0.08f } };
	EvalCtx m_neg_fall = { .pos = { -0.082f, 1.52f, 0.08f } };
	EvalCtx m_miss = { .pos = { 0.0f, 1.52f, 0.08f } };
	test::eq_approx(p_mir.eval(&m_pos_x).height, 1.0, delta: 1e-5);
	test::eq_approx(p_mir.eval(&m_neg_x).height, 1.0, delta: 1e-5);
	float fp = p_mir.eval(&m_pos_fall).height;
	float fn_v = p_mir.eval(&m_neg_fall).height;
	test::gt(fp, 0.05f);
	test::lt(fp, 0.95f);
	test::eq_approx(fp, fn_v, delta: 1e-5);
	test::eq_approx(p_mir.eval(&m_miss).height, 0.0, delta: 1e-5);
}

fn void test_mask_capsule_segment_soft_mirror_and_degenerate()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"material cap_sharp {\n"
		"    m = mask_capsule(a=(0, 0, 0), b=(0, 1.0, 0), r=0.1, soft=0.0)\n"
		"    pbr(color=\"#888\", height=m)\n"
		"}\n"
		"material cap_soft {\n"
		"    m = mask_capsule((0.2, 0.0, 0.0), (0.2, 0.5, 0.0), 0.1, 0.5, true)\n"
		"    pbr(color=\"#888\", height=m)\n"
		"}\n"
		"material cap_degen {\n"
		"    m = mask_capsule(a=(0, 0.5, 0), b=(0, 0.5, 0), r=0.2, soft=0.0)\n"
		"    pbr(color=\"#888\", height=m)\n"
		"}\n";

	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	TexProgram* p_sharp = ev.tex_programs.get_ref(ev.scene.mat_map["cap_sharp"]!!)!!;
	EvalCtx on_a = { .pos = { 0.0f, 0.0f, 0.0f } };
	EvalCtx on_mid = { .pos = { 0.0f, 0.5f, 0.0f } };
	EvalCtx on_b = { .pos = { 0.0f, 1.0f, 0.0f } };
	EvalCtx in_cap = { .pos = { 0.0f, 1.08f, 0.0f } };
	EvalCtx out_cap = { .pos = { 0.0f, 1.12f, 0.0f } };
	EvalCtx out_lat = { .pos = { 0.12f, 0.5f, 0.0f } };
	test::eq_approx(p_sharp.eval(&on_a).height, 1.0, delta: 1e-5);
	test::eq_approx(p_sharp.eval(&on_mid).height, 1.0, delta: 1e-5);
	test::eq_approx(p_sharp.eval(&on_b).height, 1.0, delta: 1e-5);
	test::eq_approx(p_sharp.eval(&in_cap).height, 1.0, delta: 1e-5);
	test::eq_approx(p_sharp.eval(&out_cap).height, 0.0, delta: 1e-5);
	test::eq_approx(p_sharp.eval(&out_lat).height, 0.0, delta: 1e-5);

	// Soft boundary + mirror_x = true.
	TexProgram* p_soft = ev.tex_programs.get_ref(ev.scene.mat_map["cap_soft"]!!)!!;
	EvalCtx mir_pos = { .pos = { 0.275f, 0.25f, 0.0f } };  // d = 0.75 -> mid falloff [0.5, 1.0] -> 0.5
	EvalCtx mir_neg = { .pos = { -0.275f, 0.25f, 0.0f } };
	EvalCtx mir_center_neg = { .pos = { -0.20f, 0.25f, 0.0f } };
	test::eq_approx(p_soft.eval(&mir_center_neg).height, 1.0, delta: 1e-5);
	test::eq_approx(p_soft.eval(&mir_pos).height, 0.5, delta: 1e-3);
	test::eq_approx(p_soft.eval(&mir_neg).height, 0.5, delta: 1e-3);

	// Degenerate zero-length segment acts as sphere without NaN.
	TexProgram* p_deg = ev.tex_programs.get_ref(ev.scene.mat_map["cap_degen"]!!)!!;
	EvalCtx deg_in = { .pos = { 0.15f, 0.5f, 0.0f } };
	EvalCtx deg_out = { .pos = { 0.25f, 0.5f, 0.0f } };
	test::eq_approx(p_deg.eval(&deg_in).height, 1.0, delta: 1e-5);
	test::eq_approx(p_deg.eval(&deg_out).height, 0.0, delta: 1e-5);
}

fn void test_decal_proj_sdf2d_front_back_depth_bounds_and_mirror()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"material d_direct {\n"
		"    m = decal_proj(sd_circle(r=0.35, cx=0.5, cy=0.5) | sd_show(bevel=0.05), pos=(0, 1.0, 0.5), dir=(0, 0, 1), up=(0, 1, 0), size=(0.2, 0.2), depth=0.10)\n"
		"    pbr(color=\"#888\", height=m)\n"
		"}\n"
		"material d_piped {\n"
		"    m = (sd_circle(r=0.35, cx=0.5, cy=0.5) | sd_show(bevel=0.05)) | decal_proj(pos=(0, 1.0, 0.5), dir=(0, 0, 1), size=0.2, depth=0.10)\n"
		"    pbr(color=\"#888\", height=m)\n"
		"}\n"
		"material d_upper {\n"
		"    m = decal_proj(sd_circle(r=0.15, cx=0.5, cy=0.75) | sd_show(bevel=0.02), pos=(0, 1.0, 0.5), dir=(0, 0, 1), up=(0, 1, 0), size=(0.2, 0.2), depth=0.15)\n"
		"    pbr(color=\"#888\", height=m)\n"
		"}\n"
		"material d_mirror {\n"
		"    m = decal_proj(sd_capsule(len=0.3, r=0.12, cx=0.5, cy=0.5) | sd_show(bevel=0.02), pos=(0.1, 1.0, 0.4), dir=(0.3, 0, 0.95), up=(0, 1, 0), size=(0.2, 0.2), depth=0.2, mirror_x=true)\n"
		"    pbr(color=\"#888\", height=m)\n"
		"}\n"
		"material d_parallel_up {\n"
		"    m = decal_proj(sd_circle(r=0.35) | sd_show(bevel=0.02), pos=(0, 1.0, 0), dir=(0, 1, 0), up=(0, 1, 0), size=(0.2, 0.2), depth=0.1)\n"
		"    pbr(color=\"#888\", height=m)\n"
		"}\n";

	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	TexProgram* p_dir = ev.tex_programs.get_ref(ev.scene.mat_map["d_direct"]!!)!!;
	TexProgram* p_pip = ev.tex_programs.get_ref(ev.scene.mat_map["d_piped"]!!)!!;

	// Front face center hits at full strength; piped matches direct identically.
	EvalCtx c_front = { .pos = { 0.0f, 1.0f, 0.5f }, .normal = { 0, 0, 1 } };
	test::eq_approx(p_dir.eval(&c_front).height, 1.0, delta: 1e-4);
	test::eq_approx(p_pip.eval(&c_front).height, 1.0, delta: 1e-4);

	// Strictly 0 outside UV bounds.
	EvalCtx c_oob = { .pos = { 0.15f, 1.0f, 0.5f }, .normal = { 0, 0, 1 } };
	test::eq_approx(p_dir.eval(&c_oob).height, 0.0, delta: 1e-6);

	// Strictly 0 on back face (dot(N, dir) <= 0) even directly at `pos`.
	EvalCtx c_back = { .pos = { 0.0f, 1.0f, 0.5f }, .normal = { 0, 0, -1 } };
	EvalCtx c_perp = { .pos = { 0.0f, 1.0f, 0.5f }, .normal = { 1, 0, 0 } };
	test::eq_approx(p_dir.eval(&c_back).height, 0.0, delta: 1e-6);
	test::eq_approx(p_dir.eval(&c_perp).height, 0.0, delta: 1e-6);

	// Depth fade: full within 0.75 * depth (0.075), partial between 0.075 and 0.10, strictly 0 at >= 0.10.
	EvalCtx c_d_in = { .pos = { 0.0f, 1.0f, 0.55f }, .normal = { 0, 0, 1 } };
	EvalCtx c_d_mid = { .pos = { 0.0f, 1.0f, 0.5875f }, .normal = { 0, 0, 1 } };
	EvalCtx c_d_out = { .pos = { 0.0f, 1.0f, 0.61f }, .normal = { 0, 0, 1 } };
	test::eq_approx(p_dir.eval(&c_d_in).height, 1.0, delta: 1e-4);
	float dm = p_dir.eval(&c_d_mid).height;
	test::gt(dm, 0.1f);
	test::lt(dm, 0.9f);
	test::eq_approx(p_dir.eval(&c_d_out).height, 0.0, delta: 1e-6);

	// Verify V orientation: cy = 0.75 hits +ortho_up (+Y) and misses -ortho_up (-Y).
	TexProgram* p_up = ev.tex_programs.get_ref(ev.scene.mat_map["d_upper"]!!)!!;
	EvalCtx c_top = { .pos = { 0.0f, 1.05f, 0.5f }, .normal = { 0, 0, 1 } };
	EvalCtx c_bot = { .pos = { 0.0f, 0.95f, 0.5f }, .normal = { 0, 0, 1 } };
	test::eq_approx(p_up.eval(&c_top).height, 1.0, delta: 1e-4);
	test::eq_approx(p_up.eval(&c_bot).height, 0.0, delta: 1e-6);

	// Symmetric mirror_x with angled dir=(0.3, 0, 0.95) mirrors both position and normal cleanly.
	TexProgram* p_mir = ev.tex_programs.get_ref(ev.scene.mat_map["d_mirror"]!!)!!;
	EvalCtx m_right = { .pos = { 0.10f, 1.0f, 0.40f }, .normal = { 0.3f, 0.0f, 0.95f } };
	EvalCtx m_left = { .pos = { -0.10f, 1.0f, 0.40f }, .normal = { -0.3f, 0.0f, 0.95f } };
	EvalCtx m_back_left = { .pos = { -0.10f, 1.0f, 0.40f }, .normal = { 0.3f, 0.0f, -0.95f } };
	test::eq_approx(p_mir.eval(&m_right).height, 1.0, delta: 1e-4);
	test::eq_approx(p_mir.eval(&m_left).height, 1.0, delta: 1e-4);
	test::eq_approx(p_mir.eval(&m_back_left).height, 0.0, delta: 1e-6);

	// Parallel up/dir safely falls back to a valid orthonormal basis without NaN.
	TexProgram* p_par = ev.tex_programs.get_ref(ev.scene.mat_map["d_parallel_up"]!!)!!;
	EvalCtx c_top_face = { .pos = { 0.0f, 1.0f, 0.0f }, .normal = { 0, 1, 0 } };
	test::eq_approx(p_par.eval(&c_top_face).height, 1.0, delta: 1e-4);
}

fn void test_decal_proj_png_orientation_rgba_expr_and_sandbox()
{
	String png_path = "/tmp/kiln_tex_char_decal_test.png";
	defer (void)file::delete(png_path);

	// 4x4 RGBA test chart:
	//   Top-left (y<2, x<2):     RED    (240,  20,  20, 255)
	//   Top-right (y<2, x>=2):   GREEN  ( 20, 235,  20, 255)
	//   Bottom-left (y>=2, x<2): BLUE   ( 20,  20, 240, 255)
	//   Bottom-right (y>=2,x>=2):YELLOW (240, 230,  20, 128)
	char[4 * 4 * 4] px;
	for (uint y = 0; y < 4; y++)
	{
		for (uint x = 0; x < 4; x++)
		{
			sz o = ((sz)y * 4 + (sz)x) * 4;
			if (y < 2 && x < 2)      { px[o + 0] = 240; px[o + 1] =  20; px[o + 2] =  20; px[o + 3] = 255; }
			else if (y < 2 && x >= 2){ px[o + 0] =  20; px[o + 1] = 235; px[o + 2] =  20; px[o + 3] = 255; }
			else if (y >= 2 && x < 2){ px[o + 0] =  20; px[o + 1] =  20; px[o + 2] = 240; px[o + 3] = 255; }
			else                     { px[o + 0] = 240; px[o + 1] = 230; px[o + 2] =  20; px[o + 3] = 128; }
		}
	}
	image::Image img = { .width = 4, .height = 4, .bit_depth = 8, .format = RGBA, .pixels = px[..] };
	image::png::save_file(&img, png_path)!!;

	DString err;
	err.init(mem);
	defer err.free();

	String src =
		"material decal_img_graph {\n"
		"    d = decal_proj(\"/tmp/kiln_tex_char_decal_test.png\", pos=(0, 1.0, 0.5), dir=(0, 0, 1), up=(0, 1, 0), size=(0.4, 0.4), depth=0.15)\n"
		"    pbr(color=rgb(d.r, d.g, d.b), alpha=d.a)\n"
		"}\n";
	lang::Program ast = lang::parse_program(src, mem, &err)!!;
	defer ast.free();
	TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_character_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
	defer prog.free();
	test::eq(prog.images.len(), (sz)1);
	test::eq(prog.uses_uv_images, false);

	// Looking at the front face (+Z) from +Z with +Y up:
	//   (-X, +Y) = top-left (RED), (+X, +Y) = top-right (GREEN),
	//   (-X, -Y) = bottom-left (BLUE), (+X, -Y) = bottom-right (YELLOW, a ~ 0.5).
	EvalCtx tl = { .pos = { -0.15f, 1.15f, 0.5f }, .normal = { 0, 0, 1 } };
	EvalCtx tr = { .pos = {  0.15f, 1.15f, 0.5f }, .normal = { 0, 0, 1 } };
	EvalCtx bl = { .pos = { -0.15f, 0.85f, 0.5f }, .normal = { 0, 0, 1 } };
	EvalCtx br = { .pos = {  0.15f, 0.85f, 0.5f }, .normal = { 0, 0, 1 } };
	// Far left edge near u = 0.02 should clamp cleanly to RED without wrapping GREEN from u = 1.
	EvalCtx far_left = { .pos = { -0.195f, 1.15f, 0.5f }, .normal = { 0, 0, 1 } };
	EvalCtx back = { .pos = { -0.15f, 1.15f, 0.5f }, .normal = { 0, 0, -1 } };
	EvalCtx oob = { .pos = { 0.30f, 1.0f, 0.5f }, .normal = { 0, 0, 1 } };

	PbrSample stl = prog.eval(&tl);
	PbrSample str = prog.eval(&tr);
	PbrSample sbl = prog.eval(&bl);
	PbrSample sbr = prog.eval(&br);
	PbrSample sfl = prog.eval(&far_left);
	PbrSample sbk = prog.eval(&back);
	PbrSample sob = prog.eval(&oob);

	test::gt(stl.albedo.x, 0.85f);
	test::lt(stl.albedo.y, 0.15f);
	test::eq_approx(stl.alpha, 1.0, delta: 0.02);

	test::gt(str.albedo.y, 0.85f);
	test::lt(str.albedo.x, 0.15f);
	test::eq_approx(str.alpha, 1.0, delta: 0.02);

	test::gt(sbl.albedo.z, 0.85f);
	test::lt(sbl.albedo.x, 0.15f);
	test::eq_approx(sbl.alpha, 1.0, delta: 0.02);

	test::gt(sbr.albedo.x, 0.85f);
	test::gt(sbr.albedo.y, 0.80f);
	test::lt(sbr.albedo.z, 0.15f);
	test::eq_approx(sbr.alpha, 0.50, delta: 0.03);

	// Clamped sampling near u=0 stays RED (no GREEN bleed from right edge).
	test::gt(sfl.albedo.x, 0.85f);
	test::lt(sfl.albedo.y, 0.15f);

	// Back face and out-of-bounds strictly return transparent (0,0,0,0).
	test::eq_approx(sbk.alpha, 0.0, delta: 1e-6);
	test::eq_approx(sob.alpha, 0.0, delta: 1e-6);

	// RGBA Tex-Graph expression decal: preserves RGB and modulates alpha by w.
	String rgba_src =
		"material decal_rgba_expr {\n"
		"    d = decal_proj(\n"
		"        {\n"
		"            m = sd_circle(r=0.30, cx=0.5, cy=0.5) | sd_show(bevel=0.02)\n"
		"            rgba(0.2, 0.8, 0.4, m * 0.75)\n"
		"        },\n"
		"        pos=(0, 1.0, 0.5), dir=(0, 0, 1), size=(0.2, 0.2), depth=0.10\n"
		"    )\n"
		"    pbr(color=rgb(d.r, d.g, d.b), alpha=d.a)\n"
		"}\n";
	lang::Program rast = lang::parse_program(rgba_src, mem, &err)!!;
	defer rast.free();
	TexProgram rprog = tex::compile_tex_program(&rast, kiln_tex_character_test_helpers::first_material_expr(&rast), {}, mem, &err)!!;
	defer rprog.free();

	EvalCtx rc_in = { .pos = { 0.0f, 1.0f, 0.5f }, .normal = { 0, 0, 1 } };
	EvalCtx rc_out_circ = { .pos = { 0.09f, 1.0f, 0.5f }, .normal = { 0, 0, 1 } };
	EvalCtx rc_back = { .pos = { 0.0f, 1.0f, 0.5f }, .normal = { 0, 0, -1 } };
	PbrSample sr_in = rprog.eval(&rc_in);
	PbrSample sr_oc = rprog.eval(&rc_out_circ);
	PbrSample sr_bk = rprog.eval(&rc_back);
	test::eq_approx(sr_in.albedo.x, 0.2, delta: 0.02);
	test::eq_approx(sr_in.albedo.y, 0.8, delta: 0.02);
	test::eq_approx(sr_in.albedo.z, 0.4, delta: 0.02);
	test::eq_approx(sr_in.alpha, 0.75, delta: 0.02);
	test::eq_approx(sr_oc.alpha, 0.0, delta: 0.02);
	test::eq_approx(sr_bk.alpha, 0.0, delta: 1e-6);

	// Sandbox enforcement for decal_proj image paths.
	String bad_src = "material s { pbr(\"#888\") | decal_proj(\"../kiln_tex_char_decal_test.png\", pos=(0,0,0)) }";
	lang::Program bast = lang::parse_program(bad_src, mem, &err)!!;
	defer bast.free();
	TexProgram? bres = tex::compile_tex_program(
		&bast, kiln_tex_character_test_helpers::first_material_expr(&bast), {}, mem, &err, "/tmp", "/tmp");
	test::@error(bres, tex::TEX_COMPILE_ERROR);
	test::gt(err.len(), (sz)0);
}

fn void test_decal_proj_tex_pipe_stage_and_relocation()
{
	String png_path = "/tmp/kiln_tex_char_stage_test.png";
	defer (void)file::delete(png_path);

	// Solid cyan 4x4 PNG with alpha = 255.
	char[4 * 4 * 4] px;
	for (sz i = 0; i < 16; i++)
	{
		px[i * 4 + 0] = 20;
		px[i * 4 + 1] = 220;
		px[i * 4 + 2] = 230;
		px[i * 4 + 3] = 255;
	}
	image::Image img = { .width = 4, .height = 4, .bit_depth = 8, .format = RGBA, .pixels = px[..] };
	image::png::save_file(&img, png_path)!!;

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"material base_with_decals {\n"
		"    pbr(color=\"#808080\", rough=0.80, metal=0.0, height=0.50)\n"
		"      | decal_proj(\"/tmp/kiln_tex_char_stage_test.png\", pos=(0.2, 1.0, 0.5), dir=(0, 0, 1), size=(0.16, 0.16), depth=0.1, rough=0.20, metal=0.85, bump=0.10, opacity=0.8)\n"
		"      | decal_proj(sd_circle(r=0.35) | sd_show(bevel=0.02), pos=(-0.2, 1.0, 0.5), dir=(0, 0, 1), size=(0.16, 0.16), depth=0.1, color=\"#e03020\", rough=0.30, metal=0.50, bump=-0.08)\n"
		"}\n"
		"material blended_reuse {\n"
		"    mat_blend(base_with_decals, pbr(color=\"#ffffff\", rough=0.90), mask=0.0)\n"
		"}\n";

	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	TexProgram* p_stage = ev.tex_programs.get_ref(ev.scene.mat_map["base_with_decals"]!!)!!;
	TexProgram* p_reuse = ev.tex_programs.get_ref(ev.scene.mat_map["blended_reuse"]!!)!!;
	TexProgram cloned = p_stage.clone(mem);
	defer cloned.free();

	EvalCtx hit_img = { .pos = { 0.20f, 1.0f, 0.5f }, .normal = { 0, 0, 1 } };
	EvalCtx hit_sdf = { .pos = { -0.20f, 1.0f, 0.5f }, .normal = { 0, 0, 1 } };
	EvalCtx hit_miss = { .pos = { 0.0f, 1.0f, 0.5f }, .normal = { 0, 0, 1 } };
	EvalCtx hit_back = { .pos = { 0.20f, 1.0f, 0.5f }, .normal = { 0, 0, -1 } };

	// Image decal stage composites cyan at opacity=0.8, keeps opaque alpha=1.0, applies rough/metal/bump.
	PbrSample si = p_stage.eval(&hit_img);
	test::lt(si.albedo.x, 0.25f);
	test::gt(si.albedo.y, 0.75f);
	test::gt(si.albedo.z, 0.78f);
	test::eq_approx(si.alpha, 1.0, delta: 1e-5);
	test::eq_approx(si.roughness, 0.80f * 0.2f + 0.20f * 0.8f, delta: 0.02);
	test::eq_approx(si.metallic, 0.85f * 0.8f, delta: 0.02);
	test::eq_approx(si.height, 0.50f + 0.10f * 0.8f, delta: 0.01);

	// Scalar mask decal stage composites red + rough/metal/bump.
	PbrSample ss = p_stage.eval(&hit_sdf);
	test::gt(ss.albedo.x, 0.80f);
	test::lt(ss.albedo.y, 0.25f);
	test::eq_approx(ss.roughness, 0.30, delta: 0.02);
	test::eq_approx(ss.metallic, 0.50, delta: 0.02);
	test::eq_approx(ss.height, 0.42, delta: 0.01);

	// Untouched base outside decal and on back face.
	PbrSample sm = p_stage.eval(&hit_miss);
	PbrSample sb = p_stage.eval(&hit_back);
	test::eq_approx(sm.albedo.x, 0.502, delta: 0.02);
	test::eq_approx(sm.roughness, 0.80, delta: 0.01);
	test::eq_approx(sb.albedo.x, 0.502, delta: 0.02);
	test::eq_approx(sb.metallic, 0.0, delta: 1e-5);

	// Clone and external `mat_blend` relocation match original identically.
	PbrSample si_clone = cloned.eval(&hit_img);
	PbrSample si_reuse = p_reuse.eval(&hit_img);
	PbrSample ss_reuse = p_reuse.eval(&hit_sdf);
	test::eq_approx(si_clone.albedo.y, si.albedo.y, delta: 1e-5);
	test::eq_approx(si_reuse.albedo.y, si.albedo.y, delta: 1e-5);
	test::eq_approx(ss_reuse.albedo.x, ss.albedo.x, delta: 1e-5);
}

fn void test_std_characters_macros_and_baked_head_pbr()
{
	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	String script =
		"import \"std/characters.kiln\"\n"
		"material m_skin_def = smart_skin()\n"
		"material m_fur_def = smart_fur()\n"
		"material m_cloth_def = smart_cloth()\n"
		"material m_eye_def = smart_skin() | paint_eye()\n"
		"material m_skin = smart_skin(seed=2)\n"
		"material m_fur = smart_fur(dorsal=\"#5c3e28\", belly=\"#dccaa8\", transition=0.50, rough=0.84, scale=26, seed=3)\n"
		"material m_cloth = smart_cloth(color=\"#3f5a44\", weave_scale=20, wear=0.40, rough=0.86, seed=5)\n"
		"material m_head {\n"
		"    smart_skin(base=\"#d6a584\", blush=\"#c86b5e\", shadow=\"#7a4b3e\", rough=0.78, seed=2)\n"
		"      | paint_eye(pos=(0.04, 1.56, 0.09), radius=0.022, iris_color=\"#2e8b48\", brow_color=\"#241812\", sclera_color=\"#f0ece2\", pupil_ratio=0.45, mirror_x=true, dir=(0, 0, 1))\n"
		"}\n";

	lang::EvalResult res = ev.eval(script);
	defer res.free();
	assert(res.ok, "%s", res.error);

	TexProgram* p_skin_def = ev.tex_programs.get_ref(ev.scene.mat_map["m_skin_def"]!!)!!;
	TexProgram* p_fur_def = ev.tex_programs.get_ref(ev.scene.mat_map["m_fur_def"]!!)!!;
	TexProgram* p_cloth_def = ev.tex_programs.get_ref(ev.scene.mat_map["m_cloth_def"]!!)!!;
	TexProgram* p_eye_def = ev.tex_programs.get_ref(ev.scene.mat_map["m_eye_def"]!!)!!;
	EvalCtx def_probe = { .pos = { 0.04f, 1.56f, 0.09f }, .bbox = { 0.5f, 0.6f, 0.5f }, .normal = { 0, 0, 1 }, .bent_normal = { 0, 0.5f, 0.85f }, .ao = 0.85f };
	assert(kiln_tex_character_test_helpers::pbr_valid(p_skin_def.eval(&def_probe)));
	assert(kiln_tex_character_test_helpers::pbr_valid(p_fur_def.eval(&def_probe)));
	assert(kiln_tex_character_test_helpers::pbr_valid(p_cloth_def.eval(&def_probe)));
	assert(kiln_tex_character_test_helpers::pbr_valid(p_eye_def.eval(&def_probe)));

	TexProgram* p_skin = ev.tex_programs.get_ref(ev.scene.mat_map["m_skin"]!!)!!;
	TexProgram* p_fur = ev.tex_programs.get_ref(ev.scene.mat_map["m_fur"]!!)!!;
	TexProgram* p_cloth = ev.tex_programs.get_ref(ev.scene.mat_map["m_cloth"]!!)!!;
	TexProgram* p_head = ev.tex_programs.get_ref(ev.scene.mat_map["m_head"]!!)!!;

	// 1. smart_skin: warm shadow in cavities, warm blush on convexities, non-plastic matte roughness.
	EvalCtx skin_flat = { .pos = { 0.0f, 1.5f, 0.1f }, .normal = { 0, 0, 1 }, .bent_normal = { 0, 0.7f, 0.7f }, .ao = 1.0f, .cavity = 0.0f, .curvature = 0.0f };
	EvalCtx skin_crev = { .pos = { 0.0f, 1.5f, 0.1f }, .normal = { 0, 0, 1 }, .bent_normal = { 0, -0.4f, 0.9f }, .ao = 0.15f, .cavity = 0.90f, .curvature = -0.5f };
	EvalCtx skin_conv = { .pos = { 0.0f, 1.5f, 0.1f }, .normal = { 0, 0, 1 }, .bent_normal = { 0, 0.7f, 0.7f }, .ao = 1.0f, .cavity = 0.0f, .curvature = 0.90f, .edge_wear = 0.85f };
	PbrSample sf = p_skin.eval(&skin_flat);
	PbrSample sc = p_skin.eval(&skin_crev);
	PbrSample sv = p_skin.eval(&skin_conv);
	assert(kiln_tex_character_test_helpers::pbr_valid(sf));
	assert(kiln_tex_character_test_helpers::pbr_valid(sc));
	assert(kiln_tex_character_test_helpers::pbr_valid(sv));
	test::eq_approx(sf.metallic, 0.0, delta: 1e-5);
	test::gt(sf.roughness, 0.60f);
	float luma_flat = sf.albedo.x * 0.2126f + sf.albedo.y * 0.7152f + sf.albedo.z * 0.0722f;
	float luma_crev = sc.albedo.x * 0.2126f + sc.albedo.y * 0.7152f + sc.albedo.z * 0.0722f;
	test::lt(luma_crev, luma_flat - 0.05f);
	// Convex blush shifts redness ratio higher than flat skin.
	test::gt(sv.albedo.x - sv.albedo.y, sf.albedo.x - sf.albedo.y + 0.01f);

	// 2. smart_fur: dorsal top is darker than belly underside.
	EvalCtx fur_top = { .pos = { 0.1f, 0.9f, 0.1f }, .bbox = { 0.5f, 0.92f, 0.5f }, .normal = { 0, 1, 0 }, .bent_normal = { 0, 1, 0 }, .ao = 1.0f };
	EvalCtx fur_bot = { .pos = { 0.1f, 0.1f, 0.1f }, .bbox = { 0.5f, 0.08f, 0.5f }, .normal = { 0, -1, 0 }, .bent_normal = { 0, -1, 0 }, .ao = 1.0f };
	PbrSample sft = p_fur.eval(&fur_top);
	PbrSample sfb = p_fur.eval(&fur_bot);
	assert(kiln_tex_character_test_helpers::pbr_valid(sft));
	assert(kiln_tex_character_test_helpers::pbr_valid(sfb));
	float fur_luma_top = sft.albedo.x * 0.2126f + sft.albedo.y * 0.7152f + sft.albedo.z * 0.0722f;
	float fur_luma_bot = sfb.albedo.x * 0.2126f + sfb.albedo.y * 0.7152f + sfb.albedo.z * 0.0722f;
	test::gt(fur_luma_bot, fur_luma_top + 0.15f);

	// 3. smart_cloth: edge wear brightens convex edges while cavities darken creases.
	EvalCtx cloth_flat = { .pos = { 0.2f, 0.5f, 0.2f }, .normal = { 0, 0, 1 }, .bent_normal = { 0, 0.4f, 0.9f }, .ao = 1.0f, .cavity = 0.0f, .curvature = 0.0f };
	EvalCtx cloth_edge = { .pos = { 0.2f, 0.5f, 0.2f }, .normal = { 0, 0, 1 }, .bent_normal = { 0, 0.4f, 0.9f }, .ao = 1.0f, .cavity = 0.0f, .curvature = 0.95f, .edge_wear = 0.95f };
	EvalCtx cloth_crev = { .pos = { 0.2f, 0.5f, 0.2f }, .normal = { 0, 0, 1 }, .bent_normal = { 0, 0.4f, 0.9f }, .ao = 0.15f, .cavity = 0.90f, .curvature = -0.4f };
	PbrSample clf = p_cloth.eval(&cloth_flat);
	PbrSample cle = p_cloth.eval(&cloth_edge);
	PbrSample clc = p_cloth.eval(&cloth_crev);
	assert(kiln_tex_character_test_helpers::pbr_valid(clf));
	assert(kiln_tex_character_test_helpers::pbr_valid(cle));
	assert(kiln_tex_character_test_helpers::pbr_valid(clc));
	float cl_luma_f = clf.albedo.x * 0.2126f + clf.albedo.y * 0.7152f + clf.albedo.z * 0.0722f;
	float cl_luma_e = cle.albedo.x * 0.2126f + cle.albedo.y * 0.7152f + cle.albedo.z * 0.0722f;
	float cl_luma_c = clc.albedo.x * 0.2126f + clc.albedo.y * 0.7152f + clc.albedo.z * 0.0722f;
	test::gt(cl_luma_e, cl_luma_f + 0.02f);
	test::lt(cl_luma_c, cl_luma_f - 0.04f);

	// 4. paint_eye pointwise probes: pupil at center, green iris ring, bright sclera, dark brow above,
	//    symmetric on -X, and strictly absent on the back of the head.
	float box_sz = 0.022f * 2.8f;
	EvalCtx eye_pupil_r = { .pos = { 0.04f, 1.56f, 0.09f }, .normal = { 0.35f, 0.0f, 0.93f }, .ao = 1.0f };
	EvalCtx eye_pupil_l = { .pos = { -0.04f, 1.56f, 0.09f }, .normal = { -0.35f, 0.0f, 0.93f }, .ao = 1.0f };
	EvalCtx eye_iris_r = { .pos = { 0.04f - 0.11f * box_sz, 1.56f, 0.09f }, .normal = { 0.3f, 0.0f, 0.95f }, .ao = 1.0f };
	EvalCtx eye_sclera_r = { .pos = { 0.04f - 0.25f * box_sz, 1.56f, 0.09f }, .normal = { 0.2f, 0.0f, 0.98f }, .ao = 1.0f };
	EvalCtx eye_catch_r = { .pos = { 0.04f + 0.06f * box_sz, 1.56f + 0.06f * box_sz, 0.09f }, .normal = { 0.35f, 0.0f, 0.93f }, .ao = 1.0f };
	EvalCtx eye_brow_r = { .pos = { 0.04f, 1.56f + 0.31f * box_sz, 0.09f }, .normal = { 0.35f, 0.1f, 0.93f }, .ao = 1.0f };
	EvalCtx head_back = { .pos = { 0.04f, 1.56f, -0.09f }, .normal = { 0.35f, 0.0f, -0.93f }, .ao = 1.0f };

	PbrSample sp_r = p_head.eval(&eye_pupil_r);
	PbrSample sp_l = p_head.eval(&eye_pupil_l);
	PbrSample si_r = p_head.eval(&eye_iris_r);
	PbrSample ss_r = p_head.eval(&eye_sclera_r);
	PbrSample sc_r = p_head.eval(&eye_catch_r);
	PbrSample sb_r = p_head.eval(&eye_brow_r);
	PbrSample sh_b = p_head.eval(&head_back);
	PbrSample sh_b_skin = p_skin.eval(&head_back);

	assert(kiln_tex_character_test_helpers::pbr_valid(sp_r));
	assert(kiln_tex_character_test_helpers::pbr_valid(si_r));
	assert(kiln_tex_character_test_helpers::pbr_valid(ss_r));
	// Pupil is very dark and glossy with clearcoat on both eyes.
	test::lt(sp_r.albedo.x, 0.12f);
	test::lt(sp_r.albedo.y, 0.12f);
	test::lt(sp_l.albedo.x, 0.12f);
	test::lt(sp_r.roughness, 0.15f);
	test::gt(sp_r.clearcoat, 0.70f);
	// Iris is distinctly green (#2e8b48).
	test::gt(si_r.albedo.y, si_r.albedo.x + 0.20f);
	test::gt(si_r.albedo.y, si_r.albedo.z + 0.12f);
	// Sclera is bright neutral off-white.
	test::gt(ss_r.albedo.x, 0.80f);
	test::gt(ss_r.albedo.y, 0.80f);
	test::gt(ss_r.albedo.z, 0.78f);
	// Catchlight speck is crisp pure white.
	test::gt(sc_r.albedo.x, 0.95f);
	test::gt(sc_r.albedo.y, 0.95f);
	test::gt(sc_r.albedo.z, 0.95f);
	// Brow is dark matte above the eye.
	test::lt(sb_r.albedo.x, 0.25f);
	test::gt(sb_r.roughness, 0.65f);
	// Back of head is strictly untouched skin (no eye bleed!).
	test::eq_approx(sh_b.albedo.x, sh_b_skin.albedo.x, delta: 1e-4);
	test::eq_approx(sh_b.albedo.y, sh_b_skin.albedo.y, delta: 1e-4);
	test::eq_approx(sh_b.albedo.z, sh_b_skin.albedo.z, delta: 1e-4);

	// 5. Full PBR texture bake on an unwrapped sphere head (128x128).
	BakedMaps head_maps = kiln_tex_character_test_helpers::make_baked_head_maps({ 0.0, 1.56, 0.0 }, 0.10, 128, mem);
	defer head_maps.free();

	BakedPbrTextures head_tex = tex::synthesize_pbr(&head_maps, p_head, { .bump_strength = 2.0f, .threads = 2 }, mem);
	defer head_tex.free();
	BakedPbrTextures fur_tex = tex::synthesize_pbr(&head_maps, p_fur, { .bump_strength = 2.0f, .threads = 2 }, mem);
	defer fur_tex.free();
	BakedPbrTextures cloth_tex = tex::synthesize_pbr(&head_maps, p_cloth, { .bump_strength = 2.0f, .threads = 2 }, mem);
	defer cloth_tex.free();

	// Verify baked head atlas has painted eye pixels on BOTH +X and -X front faces, and zero on back face.
	sz right_pupil_px = 0;
	sz left_pupil_px = 0;
	sz iris_green_px = 0;
	sz sclera_bright_px = 0;
	sz back_dark_px = 0;
	sz back_checked = 0;
	sz non_flat_head_nrm = 0;
	sz count = (sz)head_maps.width * (sz)head_maps.height;
	for (sz i = 0; i < count; i++)
	{
		if (!head_maps.valid[i]) continue;
		Vec3f p = head_maps.position[i];
		Vec3f n = head_maps.normal[i];
		int r = (int)head_tex.albedo_rgba[i * 4 + 0];
		int g = (int)head_tex.albedo_rgba[i * 4 + 1];
		int b = (int)head_tex.albedo_rgba[i * 4 + 2];
		int nx = (int)head_tex.normal_rgb[i * 3 + 0];
		int ny = (int)head_tex.normal_rgb[i * 3 + 1];
		if (math::abs(nx - 128) > 2 || math::abs(ny - 128) > 2) non_flat_head_nrm++;

		float dx_r = p.x - 0.04f;
		float dx_l = p.x + 0.04f;
		float dy = p.y - 1.56f;
		if (n.z > 0.3f && p.z > 0.0f)
		{
			float dr = math::sqrt(dx_r * dx_r + dy * dy);
			float dl = math::sqrt(dx_l * dx_l + dy * dy);
			if (dr < 0.025f && r < 40 && g < 40 && b < 45) right_pupil_px++;
			if (dl < 0.025f && r < 40 && g < 40 && b < 45) left_pupil_px++;
			if ((dr < 0.025f || dl < 0.025f) && g > r + 40 && g > b + 20) iris_green_px++;
			if ((dr < 0.025f || dl < 0.025f) && r > 205 && g > 200 && b > 195) sclera_bright_px++;
		}
		else if (n.z < -0.3f && p.z < 0.0f)
		{
			float dr = math::sqrt(dx_r * dx_r + dy * dy);
			float dl = math::sqrt(dx_l * dx_l + dy * dy);
			if (dr < 0.025f || dl < 0.025f)
			{
				back_checked++;
				if (r < 60 && g < 60 && b < 60) back_dark_px++;
			}
		}
	}

	test::gt(right_pupil_px, (sz)0);
	test::gt(left_pupil_px, (sz)0);
	test::gt(iris_green_px, (sz)0);
	test::gt(sclera_bright_px, (sz)0);
	test::gt(back_checked, (sz)0);
	test::eq(back_dark_px, (sz)0);
	test::gt(non_flat_head_nrm, (sz)100);

	// Verify fur and cloth bakes produce non-uniform albedo and normal variation.
	int fur_min = 255;
	int fur_max = 0;
	int cloth_min = 255;
	int cloth_max = 0;
	sz fur_nrm = 0;
	sz cloth_nrm = 0;
	for (sz i = 0; i < count; i++)
	{
		if (!head_maps.valid[i]) continue;
		int fl = ((int)fur_tex.albedo_rgba[i * 4 + 0] * 54 + (int)fur_tex.albedo_rgba[i * 4 + 1] * 183 + (int)fur_tex.albedo_rgba[i * 4 + 2] * 19) >> 8;
		int cl = ((int)cloth_tex.albedo_rgba[i * 4 + 0] * 54 + (int)cloth_tex.albedo_rgba[i * 4 + 1] * 183 + (int)cloth_tex.albedo_rgba[i * 4 + 2] * 19) >> 8;
		if (fl < fur_min) fur_min = fl;
		if (fl > fur_max) fur_max = fl;
		if (cl < cloth_min) cloth_min = cl;
		if (cl > cloth_max) cloth_max = cl;
		if (math::abs((int)fur_tex.normal_rgb[i * 3 + 0] - 128) > 2 || math::abs((int)fur_tex.normal_rgb[i * 3 + 1] - 128) > 2) fur_nrm++;
		if (math::abs((int)cloth_tex.normal_rgb[i * 3 + 0] - 128) > 2 || math::abs((int)cloth_tex.normal_rgb[i * 3 + 1] - 128) > 2) cloth_nrm++;
	}
	test::gt(fur_max - fur_min, 35);
	test::gt(cloth_max - cloth_min, 15);
	test::gt(fur_nrm, (sz)200);
	test::gt(cloth_nrm, (sz)200);
}

fn void test_decal_proj_uv_scoping_rgba_stage_and_compile_errors()
{
	DString err;
	err.init(mem);
	defer err.free();

	// 1. Verify `u` and `v` inside `decal_proj` read projected `(u, v)` without clobbering outer `ctx.u / ctx.v`,
	//    and RGBA expressions work directly as Tex-Pipe `| decal_proj(...)` stages.
	String src =
		"material uv_scope {\n"
		"    du = decal_proj(u, pos=(0, 1.0, 0.5), dir=(0, 0, 1), size=(0.4, 0.4), depth=0.1)\n"
		"    dv = decal_proj(v, pos=(0, 1.0, 0.5), dir=(0, 0, 1), size=(0.4, 0.4), depth=0.1)\n"
		"    pbr(color=rgb(du, dv, u), rough=clamp(v, 0.05, 0.95))\n"
		"      | decal_proj(\n"
		"          {\n"
		"              m = sd_circle(r=0.35, cx=0.5, cy=0.5) | sd_show(bevel=0.02)\n"
		"              rgba(0.1, 0.9, 0.2, m * 0.5)\n"
		"          },\n"
		"          pos=(0, 2.0, 0.5), dir=(0, 0, 1), size=(0.2, 0.2), depth=0.1\n"
		"        )\n"
		"}\n";
	lang::Program ast = lang::parse_program(src, mem, &err)!!;
	defer ast.free();
	TexProgram prog = tex::compile_tex_program(&ast, kiln_tex_character_test_helpers::first_material_expr(&ast), {}, mem, &err)!!;
	defer prog.free();

	// At (+0.1, 1.1, 0.5), rel = (+0.1, +0.1, 0) / 0.4 + 0.5 -> projected (u, v) = (0.75, 0.75).
	// Outer ctx.u = 0.2, ctx.v = 0.3 must remain unchanged.
	EvalCtx c_uv = { .pos = { 0.1f, 1.1f, 0.5f }, .normal = { 0, 0, 1 }, .u = 0.2f, .v = 0.3f };
	PbrSample s_uv = prog.eval(&c_uv);
	test::eq_approx(s_uv.albedo.x, 0.75, delta: 1e-4);
	test::eq_approx(s_uv.albedo.y, 0.75, delta: 1e-4);
	test::eq_approx(s_uv.albedo.z, 0.20, delta: 1e-4);
	test::eq_approx(s_uv.roughness, 0.30, delta: 1e-4);

	// RGBA stage hit at (0, 2.0, 0.5) composites green at 50% opacity while keeping opaque alpha = 1.0.
	EvalCtx c_rgba = { .pos = { 0.0f, 2.0f, 0.5f }, .normal = { 0, 0, 1 }, .u = 0.0f, .v = 0.5f };
	PbrSample s_rgba = prog.eval(&c_rgba);
	test::eq_approx(s_rgba.albedo.x, 0.05, delta: 0.02);
	test::eq_approx(s_rgba.albedo.y, 0.45, delta: 0.02);
	test::eq_approx(s_rgba.albedo.z, 0.10, delta: 0.02);
	test::eq_approx(s_rgba.alpha, 1.0, delta: 1e-5);

	// 2. Compile-time type & argument diagnostics.
	String[4] bad_cases = {
		"material b1 { pbr(\"#888\", height=decal_proj(\"missing.png\")) }",
		"material b2 { pbr(color=decal_proj(sd_circle(0.3) | sd_show(0.02))) }",
		"material b3 { pbr(\"#888\", height=mask_ellipsoid(bogus=1)) }",
		"material b4 { pbr(\"#888\", height=mask_capsule(a=(0, 0))) }",
	};
	foreach (bsrc : bad_cases)
	{
		lang::Program bast = lang::parse_program(bsrc, mem, &err)!!;
		defer bast.free();
		TexProgram? bres = tex::compile_tex_program(&bast, kiln_tex_character_test_helpers::first_material_expr(&bast), {}, mem, &err);
		test::@error(bres, tex::TEX_COMPILE_ERROR);
		test::gt(err.len(), (sz)0);
	}
}

fn void test_character_masks_decals_and_stdlib_zero_leaks()
{
	String png_path = "/tmp/kiln_tex_char_leak_test.png";
	defer (void)file::delete(png_path);
	char[4 * 4 * 4] px;
	for (sz i = 0; i < px.len; i++) px[i] = 200;
	image::Image img = { .width = 4, .height = 4, .bit_depth = 8, .format = RGBA, .pixels = px[..] };
	image::png::save_file(&img, png_path)!!;

	TrackingAllocator tracker;
	tracker.init(mem);
	defer tracker.free();

	{
		lang::Evaluator ev;
		ev.init(&tracker);
		defer ev.free();

		String script =
			"import \"std/characters.kiln\"\n"
			"eye_c = (0.04, 1.56, 0.09)\n"
			"material head {\n"
			"    blush_m = mask_ellipsoid(center=(0.045, 1.53, 0.085), radii=(0.025, 0.018, 0.025), rot=(0, 10, -5), soft=0.45, mirror_x=true)\n"
			"    scar_m = mask_capsule(a=(0.02, 1.50, 0.09), b=(0.06, 1.54, 0.08), r=0.008, soft=0.35)\n"
			"    smart_skin()\n"
			"      | layer(color=\"#c85c52\", rough=0.72, mask=blush_m, opacity=0.35)\n"
			"      | layer(color=\"#8a453c\", rough=0.84, bump=-0.02, mask=scar_m)\n"
			"      | paint_eye(pos=eye_c, radius=0.022, iris_color=\"#3a6b48\", mirror_x=true)\n"
			"      | decal_proj(\"/tmp/kiln_tex_char_leak_test.png\", pos=(0, 1.61, 0.095), dir=(0, 0, 1), size=(0.03, 0.03), depth=0.05)\n"
			"}\n"
			"material fur_m = smart_fur()\n"
			"material cloth_m = smart_cloth()\n"
			"material combo { mat_blend(head, fur_m, mask=0.25) }\n";

		lang::EvalResult res = ev.eval(script);
		defer res.free();
		assert(res.ok, "%s", res.error);

		TexProgram* p = ev.tex_programs.get_ref(ev.scene.mat_map["combo"]!!)!!;
		TexProgram copy = p.clone(&tracker);
		defer copy.free();

		EvalCtx probe = { .pos = { 0.04f, 1.56f, 0.09f }, .normal = { 0, 0, 1 }, .ao = 0.9f };
		PbrSample s0 = p.eval(&probe);
		PbrSample s1 = copy.eval(&probe);
		test::eq_approx(s0.albedo.x, s1.albedo.x, delta: 1e-6);
		test::eq_approx(s0.albedo.y, s1.albedo.y, delta: 1e-6);
		test::eq_approx(s0.albedo.z, s1.albedo.z, delta: 1e-6);
	}

	test::eq(tracker.has_leaks(), false);
	test::eq(tracker.allocated(), (sz)0);
}
