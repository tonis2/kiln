<*
 Parametric all-quad 3D anatomical base meshes (`head_base`, `hand_base`, `humanoid_base`)
 with concentric facial edge loops, 3D eyeballs, articulated 5-finger hands, semantic morphs,
 UV priority weights, and named anatomical `RegionId` face tags.
*>
module kiln::mesh;

import std::collections::list;
import std::math;
import std::math::vector;
import kiln::kmath;

<* Returned when an anatomical base-mesh generator receives invalid or out-of-range parameters. *>
excuse INVALID_ANATOMY_ARGS;

<* Sculpted ear silhouette style for `HeadBaseParams` and `HumanoidBaseParams`. *>
enum EarStyle : char
{
	HUMAN,
	POINTED,
	GOBLIN,
}

<* Rest arm posture for `HumanoidBaseParams`. *>
enum HumanoidPose : char
{
	APOSE,
	TPOSE,
	RELAXED,
}

<*
 Parse an `EarStyle` name (case-insensitive: `"human"`, `"pointed"` / `"elf"`, `"goblin"`).

 @param name : "Ear style identifier"

 @return "Parsed `EarStyle`"
 @return? INVALID_ANATOMY_ARGS
*>
fn EarStyle? parse_ear_style(String name) => @pool()
{
	String lower = name.to_lower_tcopy();
	switch (lower)
	{
		case "human":   return HUMAN;
		case "pointed":
		case "elf":     return POINTED;
		case "goblin":  return GOBLIN;
		default:        return INVALID_ANATOMY_ARGS~;
	}
}

<*
 Parse a `HumanoidPose` name (case-insensitive: `"apose"`, `"tpose"`, `"relaxed"`).

 @param name : "Pose identifier"

 @return "Parsed `HumanoidPose`"
 @return? INVALID_ANATOMY_ARGS
*>
fn HumanoidPose? parse_humanoid_pose(String name) => @pool()
{
	String lower = name.to_lower_tcopy();
	switch (lower)
	{
		case "apose":
		case "a_pose":  return APOSE;
		case "tpose":
		case "t_pose":  return TPOSE;
		case "relaxed":
		case "natural": return RELAXED;
		default:        return INVALID_ANATOMY_ARGS~;
	}
}

<* Semantic morph and subdivision parameters for `build_head_base`. *>
struct HeadBaseParams
{
	double scale;        // overall head scale (`1.0` = ~0.24 m adult head height)
	double jaw_w;        // mandible/jaw width multiplier (`0.6 .. 1.6`, default `1.0`)
	double chin;         // chin prominence/length (`-1.0 .. 1.0`, default `0.0`)
	double cheekbones;   // zygomatic cheekbone prominence (`-1.0 .. 1.0`, default `0.0`)
	double brow;         // supraorbital brow ridge overhang (`-0.5 .. 1.5`, default `0.35`)
	double eye_size;     // orbital aperture & eyeball scale (`0.5 .. 1.8`, default `1.0`)
	double eye_spacing;  // interpupillary spacing multiplier (`0.7 .. 1.4`, default `1.0`)
	double eye_tilt;     // canthal tilt in degrees (`-25 .. 25`, default `2.0`)
	double eye_depth;    // orbital recess depth offset (`-1.0 .. 1.0`, default `0.0`)
	double nose_len;     // nasal bridge & tip projection (`0.4 .. 1.8`, default `1.0`)
	double nose_w;       // alar nostril wing width (`0.5 .. 1.8`, default `1.0`)
	double nose_bridge;  // dorsal bridge height/arch (`-1.0 .. 1.0`, default `0.0`)
	double lip_fullness; // 3D upper/lower lip volume (`0.3 .. 2.0`, default `1.0`)
	double mouth_w;      // oral commissure width (`0.5 .. 1.6`, default `1.0`)
	EarStyle ear_style;  // `"human"`, `"pointed"`, or `"goblin"`
	double ear_scale;    // ear pinna size multiplier (`0.4 .. 2.2`, default `1.0`)
	double cranium;      // upper skull vault volume (`0.7 .. 1.5`, default `1.0`)
	double neck_thick;   // neck cylinder radius multiplier (`0.6 .. 1.6`, default `1.0`)
	bool include_eyes;   // true = emit 3D eyeball spheres (`"eye_sclera"`, `"eye_iris"`, `"eye_pupil"`)
	bool open_neck;      // internal flag used when welding onto `humanoid_base` torso collar
	int subdivs;         // Catmull-Clark levels (`0..2`, default `1`)
}

<* Articulation, proportion, and subdivision parameters for `build_hand_base`. *>
struct HandBaseParams
{
	double scale;        // hand scale (`1.0` = ~0.185 m wrist-to-middle-tip adult hand)
	int side;            // `+1` = right (`+X` outward, thumb `+Z`), `-1` = left (`-X` mirrored)
	double curl;         // finger flexion (`0.0` = straight open, `1.0` = closed fist, default `0.22`)
	double spread;       // inter-finger splay (`-0.2 .. 1.0`, default `0.15`)
	double thumb_curl;   // opposable thumb flexion (`0.0 .. 1.0`, default `0.18`)
	double finger_len;   // phalanx length multiplier (`0.6 .. 1.6`, default `1.0`)
	double thick;        // palm & digit girth multiplier (`0.6 .. 1.7`, default `1.0`)
	int subdivs;         // Catmull-Clark levels (`0..2`, default `1`)
}

<* Full-body and facial morph parameters for `build_humanoid_base`. *>
struct HumanoidBaseParams
{
	double height;         // total standing height from `y = 0` soles to crown in meters (default `1.80`)
	double build;          // athletic/muscularity morph (`-1.0` slim .. `+1.0` muscular, default `0.0`)
	double heavy;          // soft-tissue bulk/weight morph (`0.0 .. 1.0`, default `0.0`)
	double feminine;       // feminine proportion blend (`0.0 .. 1.0`: narrower shoulders, higher waist cinch, fuller chest/hips)
	double head_scale;     // head-to-body proportion multiplier (`0.6 .. 2.0`, default `1.0`)
	double shoulder_w;     // biacromial shoulder breadth at `height = 1.80` (default `0.42`)
	double waist_w;        // waist breadth at `height = 1.80` (default `0.28`)
	double hip_w;          // pelvic/hip breadth at `height = 1.80` (default `0.32`)
	double limb_thick;     // arm and leg girth multiplier (`0.6 .. 1.8`, default `1.0`)
	HumanoidPose pose;     // `APOSE` (~36 deg), `TPOSE` (~2 deg), or `RELAXED` (~58 deg)
	double hand_curl;      // finger curl on both hands (`0.0 .. 1.0`, default `0.22`)
	double hand_spread;    // finger splay on both hands (`-0.2 .. 1.0`, default `0.15`)
	double thumb_curl;     // thumb curl on both hands (`0.0 .. 1.0`, default `0.18`)
	HeadBaseParams head;   // facial morphs (`jaw_w`, `brow`, `nose_len`, `lip_fullness`, `ear_style`, `include_eyes`, etc.)
	int subdivs;           // Catmull-Clark levels across welded body + head + hands (`0..2`, default `1`)
}

<*
 Return `HeadBaseParams` populated with balanced adult stylized-realistic defaults.

 @return "Default head parameters"
*>
fn HeadBaseParams default_head_base_params()
{
	return {
		.scale = 1.0,
		.jaw_w = 1.0,
		.chin = 0.0,
		.cheekbones = 0.0,
		.brow = 0.35,
		.eye_size = 1.0,
		.eye_spacing = 1.0,
		.eye_tilt = 2.0,
		.eye_depth = 0.0,
		.nose_len = 1.0,
		.nose_w = 1.0,
		.nose_bridge = 0.0,
		.lip_fullness = 1.0,
		.mouth_w = 1.0,
		.ear_style = HUMAN,
		.ear_scale = 1.0,
		.cranium = 1.0,
		.neck_thick = 1.0,
		.include_eyes = true,
		.open_neck = false,
		.subdivs = 1,
	};
}

<*
 Return `HandBaseParams` populated with natural relaxed right-hand defaults.

 @return "Default hand parameters"
*>
fn HandBaseParams default_hand_base_params()
{
	return {
		.scale = 1.0,
		.side = 1,
		.curl = 0.22,
		.spread = 0.15,
		.thumb_curl = 0.18,
		.finger_len = 1.0,
		.thick = 1.0,
		.subdivs = 1,
	};
}

<*
 Return `HumanoidBaseParams` populated with 1.80 m A-pose adult defaults.

 @return "Default humanoid parameters"
*>
fn HumanoidBaseParams default_humanoid_base_params()
{
	return {
		.height = 1.80,
		.build = 0.0,
		.heavy = 0.0,
		.feminine = 0.0,
		.head_scale = 1.0,
		.shoulder_w = 0.42,
		.waist_w = 0.28,
		.hip_w = 0.32,
		.limb_thick = 1.0,
		.pose = APOSE,
		.hand_curl = 0.22,
		.hand_spread = 0.15,
		.thumb_curl = 0.18,
		.head = default_head_base_params(),
		.subdivs = 1,
	};
}

<*
 Check that `v` is finite and strictly inside `[lo, hi]`.
*>
fn bool valid_range(double v, double lo, double hi) @local @inline
{
	return math::is_finite(v) && v >= lo && v <= hi;
}

<*
 Check that `v` is a finite positive multiplier strictly above `0.1`.
*>
fn bool valid_mult(double v, double max_val = 4.0) @local @inline
{
	return math::is_finite(v) && v > 0.1 && v <= max_val;
}

fn bool? validate_head_params(HeadBaseParams p) @local
{
	if (!math::is_finite(p.scale) || p.scale <= 0.0) return INVALID_ANATOMY_ARGS~;
	if (p.subdivs < 0 || p.subdivs > 2) return INVALID_ANATOMY_ARGS~;
	if (!valid_mult(p.jaw_w) || !valid_mult(p.eye_size) || !valid_mult(p.eye_spacing)
		|| !valid_mult(p.nose_len) || !valid_mult(p.nose_w) || !valid_mult(p.lip_fullness)
		|| !valid_mult(p.mouth_w) || !valid_mult(p.ear_scale) || !valid_mult(p.cranium)
		|| !valid_mult(p.neck_thick))
	{
		return INVALID_ANATOMY_ARGS~;
	}
	if (!valid_range(p.chin, -2.0, 2.0)
		|| !valid_range(p.cheekbones, -2.0, 2.0)
		|| !valid_range(p.brow, -2.0, 3.0)
		|| !valid_range(p.eye_tilt, -45.0, 45.0)
		|| !valid_range(p.eye_depth, -2.0, 2.0)
		|| !valid_range(p.nose_bridge, -2.0, 2.0))
	{
		return INVALID_ANATOMY_ARGS~;
	}
	return true;
}

fn bool? validate_hand_params(HandBaseParams p) @local
{
	if (!math::is_finite(p.scale) || p.scale <= 0.0) return INVALID_ANATOMY_ARGS~;
	if (p.side != 1 && p.side != -1) return INVALID_ANATOMY_ARGS~;
	if (p.subdivs < 0 || p.subdivs > 2) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.curl, -0.2, 1.2)
		|| !valid_range(p.spread, -0.5, 1.2)
		|| !valid_range(p.thumb_curl, -0.2, 1.2)
		|| !valid_range(p.finger_len, 0.4, 2.0)
		|| !valid_range(p.thick, 0.4, 2.2))
	{
		return INVALID_ANATOMY_ARGS~;
	}
	return true;
}

fn bool? validate_humanoid_params(HumanoidBaseParams p) @local
{
	if (!valid_range(p.height, 0.30, 10.0)) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.build, -1.5, 1.5)) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.heavy, -0.2, 1.5)) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.feminine, 0.0, 1.0)) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.head_scale, 0.3, 3.0)) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.shoulder_w, 0.05, 2.5)) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.waist_w, 0.05, 2.5)) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.hip_w, 0.05, 2.5)) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.limb_thick, 0.3, 2.5)) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.hand_curl, -0.2, 1.2)) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.hand_spread, -0.5, 1.2)) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.thumb_curl, -0.2, 1.2)) return INVALID_ANATOMY_ARGS~;
	if (p.subdivs < 0 || p.subdivs > 2) return INVALID_ANATOMY_ARGS~;
	validate_head_params(p.head)!;
	return true;
}

// Emits single-sided or exact X=0 mirrored all-quad geometry with zero weld tolerances.
struct SymMeshBuilder @local
{
	PolyMesh* out;
	bool mirrored;
	List {uint} mirror_of;
}

fn void SymMeshBuilder.tinit(&self, PolyMesh* out, bool mirrored, sz reserve_verts = 256)
{
	self.out = out;
	self.mirrored = mirrored;
	self.mirror_of.tinit(mirrored ? reserve_verts : 0);
}

fn uint SymMeshBuilder.add_mid(&self, Vec3d p)
{
	uint id = self.out.add_vert({ 0.0, p.y, p.z });
	if (self.mirrored)
	{
		while (self.mirror_of.len() <= (sz)id) self.mirror_of.push(0);
		self.mirror_of[(sz)id] = id;
	}
	return id;
}

fn uint SymMeshBuilder.add_side(&self, Vec3d p)
{
	uint id_r = self.out.add_vert(p);
	if (self.mirrored)
	{
		uint id_l = self.out.add_vert({ -p.x, p.y, p.z });
		while (self.mirror_of.len() <= (sz)id_l) self.mirror_of.push(0);
		self.mirror_of[(sz)id_r] = id_l;
		self.mirror_of[(sz)id_l] = id_r;
	}
	return id_r;
}

fn void SymMeshBuilder.add_quad(&self, uint a, uint b, uint c, uint d, float uv_weight, RegionId reg)
{
	self.out.add_face({ a, b, c, d }, 0, INHERIT, 0.0f, uv_weight, reg);
	if (self.mirrored)
	{
		uint ma = self.mirror_of[(sz)a];
		uint mb = self.mirror_of[(sz)b];
		uint mc = self.mirror_of[(sz)c];
		uint md = self.mirror_of[(sz)d];
		self.out.add_face({ ma, md, mc, mb }, 0, INHERIT, 0.0f, uv_weight, reg);
	}
}

// Connect two 4-vertex rings whose vertices both wind CCW looking opposite to extrusion direction.
fn void SymMeshBuilder.bridge_ring4(&self, uint[4] a, uint[4] b, float uv_weight, RegionId reg)
{
	for (sz i = 0; i < 4; i++)
	{
		sz j = (i + 1) % 4;
		self.add_quad(a[i], a[j], b[j], b[i], uv_weight, reg);
	}
}

// Connect two 8-vertex rings whose vertices wind CCW looking from outside along extrusion direction (`+X`).
fn void SymMeshBuilder.bridge_ring8(&self, uint[8] a, uint[8] b, float uv_weight, RegionId reg)
{
	for (sz i = 0; i < 8; i++)
	{
		sz j = (i + 1) % 8;
		self.add_quad(a[i], b[i], b[j], a[j], uv_weight, reg);
	}
}

// Emit a 1-to-3 quad fan from single edge `(a0, a1)` to 3 edges `(b0, b1, b2, b3)` on top (+Y) or flipped bottom.
fn void emit_quad_1to3(
	SymMeshBuilder* b,
	uint a0,
	uint a1,
	uint[4] dst,
	Vec3d m1_pos,
	Vec3d m2_pos,
	bool flip,
	float uv_w,
	RegionId reg) @local
{
	uint m1 = b.add_side(m1_pos);
	uint m2 = b.add_side(m2_pos);
	if (!flip)
	{
		b.add_quad(a0, dst[0], dst[1], m1, uv_w, reg);
		b.add_quad(m1, dst[1], dst[2], m2, uv_w, reg);
		b.add_quad(m2, dst[2], dst[3], a1, uv_w, reg);
		b.add_quad(a0, m1, m2, a1, uv_w, reg);
	}
	else
	{
		b.add_quad(a0, m1, dst[1], dst[0], uv_w, reg);
		b.add_quad(m1, m2, dst[2], dst[1], uv_w, reg);
		b.add_quad(m2, a1, dst[3], dst[2], uv_w, reg);
		b.add_quad(a0, a1, m2, m1, uv_w, reg);
	}
}

fn Vec3d rotate_about_axis(Vec3d v, Vec3d axis_unit, double rad) @local
{
	double c = math::cos(rad);
	double s = math::sin(rad);
	return v * c + axis_unit.cross(v) * s + axis_unit * (axis_unit.dot(v) * (1.0 - c));
}

// Emit an articulated 5-finger right hand into `b` using `xform` (wrist local origin at (0,0,0), +X distal, +Y dorsal, +Z thumb).
// Returns the 8-vertex wrist collar ring `{ t0, t1, t2, t3, b3, b2, b1, b0 }` when `out_wrist != null`.
fn void emit_right_hand(
	SymMeshBuilder* b,
	HandBaseParams p,
	Mat4d xform,
	bool close_wrist,
	float uv_w,
	uint[8]* out_wrist) @local
{
	double s = p.scale;
	double th = p.thick;
	double fl = p.finger_len;

	RegionId r_wrist = b.out.intern_region("wrist");
	RegionId r_palm = b.out.intern_region("palm");
	RegionId r_thumb = b.out.intern_region("thumb");
	RegionId[4] r_fingers = {
		b.out.intern_region("index"),
		b.out.intern_region("middle"),
		b.out.intern_region("ring"),
		b.out.intern_region("pinky"),
	};

	// Ring W0 (x = 0.000): 8-vertex oval wrist base.
	double[4] w0_z = { 0.028 * s * th, 0.010 * s * th, -0.010 * s * th, -0.028 * s * th };
	double[4] w0_y = { 0.009 * s * th, 0.016 * s * th,  0.016 * s * th,  0.009 * s * th };
	uint[4] tw0;
	uint[4] bw0;
	for (sz i = 0; i < 4; i++)
	{
		tw0[i] = b.add_side(xform.mul_point({ 0.0,  w0_y[i], w0_z[i] }));
		bw0[i] = b.add_side(xform.mul_point({ 0.0, -w0_y[i], w0_z[i] }));
	}
	if (out_wrist != null)
	{
		*out_wrist = { tw0[0], tw0[1], tw0[2], tw0[3], bw0[3], bw0[2], bw0[1], bw0[0] };
	}
	if (close_wrist)
	{
		for (sz i = 0; i < 3; i++)
		{
			b.add_quad(tw0[i], tw0[i + 1], bw0[i + 1], bw0[i], uv_w, r_wrist);
		}
	}

	// Ring W1 (carpal heel / thumb base start): 4 top + 4 bottom.
	double[4] w1_x = { 0.018 * s, 0.019 * s, 0.019 * s, 0.018 * s };
	double[4] w1_z = { 0.033 * s * th, 0.011 * s, -0.011 * s, -0.030 * s * th };
	double[4] w1_yt = { 0.0085 * s * th, 0.0155 * s * th, 0.0150 * s * th, 0.008 * s * th };
	double[4] w1_yb = { -0.0090 * s * th, -0.0155 * s * th, -0.0150 * s * th, -0.0085 * s * th };
	uint[4] tw1;
	uint[4] bw1;
	for (sz i = 0; i < 4; i++)
	{
		tw1[i] = b.add_side(xform.mul_point({ w1_x[i], w1_yt[i], w1_z[i] }));
		bw1[i] = b.add_side(xform.mul_point({ w1_x[i], w1_yb[i], w1_z[i] }));
	}

	uint[8] ring_w0 = { tw0[0], tw0[1], tw0[2], tw0[3], bw0[3], bw0[2], bw0[1], bw0[0] };
	uint[8] ring_w1 = { tw1[0], tw1[1], tw1[2], tw1[3], bw1[3], bw1[2], bw1[1], bw1[0] };
	b.bridge_ring8(ring_w0, ring_w1, uv_w, r_wrist);

	// Ring P1 (mid-palm / distal thumb socket): 6 top + 6 bottom (expands 3 -> 5 across Z) with subtle palm arch.
	double[6] p1_x = { 0.046 * s, 0.054 * s, 0.056 * s, 0.055 * s, 0.052 * s, 0.049 * s };
	double[6] p1_z = { 0.042 * s, 0.025 * s, 0.008 * s, -0.009 * s, -0.025 * s, -0.038 * s };
	double[6] p1_yt = { 0.0105 * s * th, 0.0155 * s * th, 0.0168 * s * th, 0.0162 * s * th, 0.0140 * s * th, 0.0085 * s * th };
	double[6] p1_yb = { -0.0105 * s * th, -0.0175 * s * th, -0.0110 * s * th, -0.0110 * s * th, -0.0150 * s * th, -0.0095 * s * th };
	Vec3d[6] p1_top_pos;
	Vec3d[6] p1_bot_pos;
	uint[6] tp1;
	uint[6] bp1;
	for (sz i = 0; i < 6; i++)
	{
		p1_top_pos[i] = { p1_x[i], p1_yt[i], p1_z[i] };
		p1_bot_pos[i] = { p1_x[i], p1_yb[i], p1_z[i] };
		tp1[i] = b.add_side(xform.mul_point(p1_top_pos[i]));
		bp1[i] = b.add_side(xform.mul_point(p1_bot_pos[i]));
	}

	// Connect W1 (3 edges) -> P1 (5 edges) on top and bottom.
	b.add_quad(tw1[0], tp1[0], tp1[1], tw1[1], uv_w, r_palm);
	emit_quad_1to3(
		b, tw1[1], tw1[2], { tp1[1], tp1[2], tp1[3], tp1[4] },
		xform.mul_point({ 0.036 * s, 0.0155 * s * th,  0.005 * s }),
		xform.mul_point({ 0.036 * s, 0.0150 * s * th, -0.005 * s }),
		false, uv_w, r_palm);
	b.add_quad(tw1[2], tp1[4], tp1[5], tw1[3], uv_w, r_palm);

	b.add_quad(bw1[0], bw1[1], bp1[1], bp1[0], uv_w, r_palm);
	emit_quad_1to3(
		b, bw1[1], bw1[2], { bp1[1], bp1[2], bp1[3], bp1[4] },
		xform.mul_point({ 0.036 * s, -0.0125 * s * th,  0.005 * s }),
		xform.mul_point({ 0.036 * s, -0.0120 * s * th, -0.005 * s }),
		true, uv_w, r_palm);
	b.add_quad(bw1[2], bw1[3], bp1[5], bp1[4], uv_w, r_palm);

	// Keep -Z side quad between W1 and P1; omit +Z side quad so the thumb attaches there seamlessly.
	b.add_quad(tw1[3], tp1[5], bp1[5], bw1[3], uv_w, r_palm);

	// Ring P2 (MCP knuckle ridge): 8 top + 8 bottom (expands 5 -> 7 across Z: 4 finger sockets + 3 webs).
	double[8] p2_x = { 0.087 * s, 0.085 * s, 0.091 * s, 0.089 * s, 0.087 * s, 0.084 * s, 0.079 * s, 0.076 * s };
	double[8] p2_z = { 0.041 * s, 0.0235 * s, 0.0175 * s, -0.0020 * s, -0.0080 * s, -0.0265 * s, -0.0320 * s, -0.0460 * s };
	double[8] p2_yt = { 0.0105 * s * th, 0.0128 * s * th, 0.0140 * s * th, 0.0144 * s * th, 0.0134 * s * th, 0.0118 * s * th, 0.0106 * s * th, 0.0076 * s * th };
	double[8] p2_yb = { -0.0100 * s * th, -0.0115 * s * th, -0.0124 * s * th, -0.0124 * s * th, -0.0118 * s * th, -0.0108 * s * th, -0.0098 * s * th, -0.0078 * s * th };
	uint[8] tp2;
	uint[8] bp2;
	for (sz i = 0; i < 8; i++)
	{
		tp2[i] = b.add_side(xform.mul_point({ p2_x[i], p2_yt[i], p2_z[i] }));
		bp2[i] = b.add_side(xform.mul_point({ p2_x[i], p2_yb[i], p2_z[i] }));
	}

	b.add_quad(tp1[0], tp2[0], tp2[1], tp1[1], uv_w, r_palm);
	b.add_quad(tp1[1], tp2[1], tp2[2], tp1[2], uv_w, r_palm);
	emit_quad_1to3(
		b, tp1[2], tp1[3], { tp2[2], tp2[3], tp2[4], tp2[5] },
		xform.mul_point({ 0.072 * s, 0.0138 * s * th,  0.003 * s }),
		xform.mul_point({ 0.072 * s, 0.0135 * s * th, -0.006 * s }),
		false, uv_w, r_palm);
	b.add_quad(tp1[3], tp2[5], tp2[6], tp1[4], uv_w, r_palm);
	b.add_quad(tp1[4], tp2[6], tp2[7], tp1[5], uv_w, r_palm);

	b.add_quad(bp1[0], bp1[1], bp2[1], bp2[0], uv_w, r_palm);
	b.add_quad(bp1[1], bp1[2], bp2[2], bp2[1], uv_w, r_palm);
	emit_quad_1to3(
		b, bp1[2], bp1[3], { bp2[2], bp2[3], bp2[4], bp2[5] },
		xform.mul_point({ 0.072 * s, -0.0110 * s * th,  0.003 * s }),
		xform.mul_point({ 0.072 * s, -0.0110 * s * th, -0.006 * s }),
		true, uv_w, r_palm);
	b.add_quad(bp1[3], bp1[4], bp2[6], bp2[5], uv_w, r_palm);
	b.add_quad(bp1[4], bp1[5], bp2[7], bp2[6], uv_w, r_palm);

	// Emit +Z and -Z sides of P1 -> P2, plus 3 inter-digital web quads on the knuckle ridge.
	b.add_quad(tp1[0], bp1[0], bp2[0], tp2[0], uv_w, r_palm);
	b.add_quad(tp1[5], tp2[7], bp2[7], bp1[5], uv_w, r_palm);
	for (sz w = 0; w < 3; w++)
	{
		sz k = 1 + w * 2;
		b.add_quad(tp2[k], bp2[k], bp2[k + 1], tp2[k + 1], uv_w, r_palm);
	}

	// Emit the 4 fingers (Index, Middle, Ring, Pinky) out of sockets k = 0, 2, 4, 6.
	double[3][4] phal_lens = {
		{ 0.040, 0.026, 0.022 }, // index
		{ 0.044, 0.029, 0.023 }, // middle (total 0.092 + 0.096 = 0.188m)
		{ 0.041, 0.027, 0.022 }, // ring
		{ 0.032, 0.021, 0.018 }, // pinky
	};
	double[4] finger_rad_z = { 0.0086, 0.0090, 0.0084, 0.0072 };
	double[4] finger_rad_y = { 0.0088, 0.0092, 0.0086, 0.0075 };
	double[4] spread_deg = { 12.0, 1.5, -8.0, -19.0 };
	double[4] rest_splay_deg = { 2.0, 0.0, -1.5, -4.0 };
	double[4] curl_cascade = { 0.90, 1.00, 1.08, 1.16 };

	double spread_eff = p.spread >= 0.0 ? p.spread : p.spread * 0.35;

	for (sz fi = 0; fi < 4; fi++)
	{
		sz k = fi * 2;
		uint[4] prev_ring = { tp2[k], bp2[k], bp2[k + 1], tp2[k + 1] };

		double kx = 0.5 * (p2_x[k] + p2_x[k + 1]);
		double kz = 0.5 * (p2_z[k] + p2_z[k + 1]);
		double ky = 0.25 * (p2_yt[k] + p2_yt[k + 1] + p2_yb[k] + p2_yb[k + 1]);
		Vec3d cursor = { kx, ky, kz };

		double yaw_deg = spread_deg[fi] * spread_eff + rest_splay_deg[fi];
		if (p.curl > 0.0) yaw_deg -= (double)kz / (0.04 * s) * (4.0 * p.curl);
		double yaw = kmath::deg_to_rad(yaw_deg);
		Vec3d dir_flat = { math::cos(yaw), 0.0, math::sin(yaw) };
		Vec3d side_z = { -math::sin(yaw), 0.0, math::cos(yaw) };
		Vec3d up_y = { 0.0, 1.0, 0.0 };

		double cf = math::clamp(p.curl * curl_cascade[fi], -0.25, 1.15);
		double[4] cum_pitch = {
			kmath::deg_to_rad(34.0 * cf),
			kmath::deg_to_rad(68.0 * cf),
			kmath::deg_to_rad(138.0 * cf),
			kmath::deg_to_rad(192.0 * cf),
		};

		double rz = finger_rad_z[fi] * s * th;
		double ry = finger_rad_y[fi] * s * th;
		double l0 = phal_lens[fi][0] * s * fl;
		double l1 = phal_lens[fi][1] * s * fl;
		double l2 = phal_lens[fi][2] * s * fl;

		// Stations: MCP collar (0.008), PIP, DIP, tip pad (72% distal), dome end (28% distal).
		double[5] seg_step = { 0.008 * s * fl, math::max(0.004 * s, l0 - 0.008 * s * fl), l1, l2 * 0.72, l2 * 0.28 };
		double[5] seg_pitch = { cum_pitch[0], cum_pitch[0], cum_pitch[1], cum_pitch[2], cum_pitch[3] };
		double[5] seg_scale = { 1.02, 0.96, 0.89, 0.82, 0.56 };

		for (sz st = 0; st < 5; st++)
		{
			double cp = math::cos(seg_pitch[st]);
			double sp = math::sin(seg_pitch[st]);
			Vec3d fwd = dir_flat * cp - up_y * sp;
			Vec3d n_up = up_y * cp + dir_flat * sp;
			cursor += fwd * seg_step[st];

			double rsz = rz * seg_scale[st];
			double rsy = ry * seg_scale[st];
			uint[4] cur_ring = {
				b.add_side(xform.mul_point(cursor + n_up * rsy + side_z * rsz)),
				b.add_side(xform.mul_point(cursor - n_up * rsy + side_z * rsz)),
				b.add_side(xform.mul_point(cursor - n_up * rsy - side_z * rsz)),
				b.add_side(xform.mul_point(cursor + n_up * rsy - side_z * rsz)),
			};
			b.bridge_ring4(prev_ring, cur_ring, uv_w, r_fingers[fi]);
			prev_ring = cur_ring;
		}
		b.add_quad(prev_ring[0], prev_ring[1], prev_ring[2], prev_ring[3], uv_w, r_fingers[fi]);
	}

	// Emit opposable Thumb out of the +Z palm socket between W1 and P1 with smooth thenar collar.
	uint[4] thumb_prev = { tw1[0], bw1[0], bp1[0], tp1[0] };
	Vec3d th_cursor = { 0.5 * (w1_x[0] + p1_x[0]) + 0.004 * s, -0.002 * s * th, 0.5 * (w1_z[0] + p1_z[0]) + 0.002 * s };

	// Base direction angles forward (+Z) and distally (+X) along natural resting opposition.
	Vec3d th_base_dir = kmath::vec3d_safe_norm({ 0.66, -0.22, 0.72 });
	Vec3d flex_axis = kmath::vec3d_safe_norm({ 0.48, 0.76, -0.44 });
	double th_roll_full = kmath::deg_to_rad(28.0);

	double[5] th_steps = { 0.010 * s * fl, 0.016 * s * fl, 0.023 * s * fl, 0.017 * s * fl, 0.009 * s * fl };
	double[5] th_angles = {
		kmath::deg_to_rad(2.0 + 10.0 * p.thumb_curl),
		kmath::deg_to_rad(8.0 + 22.0 * p.thumb_curl),
		kmath::deg_to_rad(14.0 + 38.0 * p.thumb_curl),
		kmath::deg_to_rad(18.0 + 68.0 * p.thumb_curl),
		kmath::deg_to_rad(20.0 + 82.0 * p.thumb_curl),
	};
	double[5] th_roll_frac = { 0.25, 0.60, 0.90, 1.0, 1.0 };
	double[5] th_rx = { 0.0136 * s * th, 0.0114 * s * th, 0.0100 * s * th, 0.0086 * s * th, 0.0056 * s * th };
	double[5] th_ry = { 0.0108 * s * th, 0.0106 * s * th, 0.0094 * s * th, 0.0080 * s * th, 0.0052 * s * th };

	for (sz st = 0; st < 5; st++)
	{
		Vec3d fwd = rotate_about_axis(th_base_dir, flex_axis, th_angles[st]);
		Vec3d n_side0 = kmath::vec3d_safe_norm(((Vec3d){ 0.0, 1.0, 0.0 }).cross(fwd));
		Vec3d n_up0 = kmath::vec3d_safe_norm(fwd.cross(n_side0));
		Vec3d n_up = rotate_about_axis(n_up0, fwd, -th_roll_full * th_roll_frac[st]);
		Vec3d n_side = kmath::vec3d_safe_norm(n_up.cross(fwd));

		th_cursor += fwd * th_steps[st];
		double rx = th_rx[st];
		double ry = th_ry[st];
		uint[4] cur_ring = {
			b.add_side(xform.mul_point(th_cursor + n_up * ry - n_side * rx)),
			b.add_side(xform.mul_point(th_cursor - n_up * ry - n_side * rx)),
			b.add_side(xform.mul_point(th_cursor - n_up * ry + n_side * rx)),
			b.add_side(xform.mul_point(th_cursor + n_up * ry + n_side * rx)),
		};
		b.bridge_ring4(thumb_prev, cur_ring, uv_w, r_thumb);
		thumb_prev = cur_ring;
	}
	b.add_quad(thumb_prev[0], thumb_prev[1], thumb_prev[2], thumb_prev[3], uv_w, r_thumb);
}

// Emit one all-quad 3D eyeball (mirrored symmetrically across X=0 by `b`) with concentric pupil/iris/sclera tags.
fn void emit_eyeballs_sym(SymMeshBuilder* b, Vec3d center_r, double r_eye) @local
{
	RegionId r_pupil = b.out.intern_region("eye_pupil");
	RegionId r_iris = b.out.intern_region("eye_iris");
	RegionId r_sclera = b.out.intern_region("eye_sclera");

	const double PUPIL_DEG = 9.5;
	const double IRIS_MID_DEG = 16.5;
	const double IRIS_OUT_DEG = 22.8;

	// Build 16-sided polar ring helper.
	double[16] cos_t;
	double[16] sin_t;
	for (int k = 0; k < 16; k++)
	{
		double th = kmath::deg_to_rad(-135.0 + 22.5 * (double)k);
		cos_t[k] = math::cos(th);
		sin_t[k] = math::sin(th);
	}

	// Front 4x4 pupil cap (5x5 grid mapped inside 0..10.5 deg).
	uint[5][5] fcap;
	for (int iy = 0; iy < 5; iy++)
	{
		for (int ix = 0; ix < 5; ix++)
		{
			bool on_border = (ix == 0 || ix == 4 || iy == 0 || iy == 4);
			Vec3d p_loc;
			if (on_border)
			{
				int pk;
				if (iy == 0) { pk = ix; }
				else if (ix == 4) { pk = 4 + iy; }
				else if (iy == 4) { pk = 8 + (4 - ix); }
				else { pk = 12 + (4 - iy); }
				double phi = kmath::deg_to_rad(PUPIL_DEG);
				double sp = math::sin(phi);
				p_loc = { r_eye * sp * cos_t[pk], r_eye * sp * sin_t[pk], r_eye * math::cos(phi) };
			}
			else
			{
				double gx = (double)(ix - 2) * 0.5;
				double gy = (double)(iy - 2) * 0.5;
				double rad = math::sqrt(gx * gx + gy * gy);
				double phi = kmath::deg_to_rad(rad * 7.2);
				double sp = math::sin(phi);
				double cx = rad > 1e-9 ? gx / rad : 0.0;
				double cy = rad > 1e-9 ? gy / rad : 0.0;
				p_loc = { r_eye * sp * cx, r_eye * sp * cy, r_eye * math::cos(phi) };
			}
			fcap[iy][ix] = b.add_side(center_r + p_loc);
		}
	}
	for (int iy = 0; iy < 4; iy++)
	{
		for (int ix = 0; ix < 4; ix++)
		{
			b.add_quad(fcap[iy][ix], fcap[iy][ix + 1], fcap[iy + 1][ix + 1], fcap[iy + 1][ix], 3.5f, r_pupil);
		}
	}

	uint[16] prev_ring;
	for (int ix = 0; ix < 4; ix++) prev_ring[ix] = fcap[0][ix];
	for (int iy = 0; iy < 4; iy++) prev_ring[4 + iy] = fcap[iy][4];
	for (int ix = 0; ix < 4; ix++) prev_ring[8 + ix] = fcap[4][4 - ix];
	for (int iy = 0; iy < 4; iy++) prev_ring[12 + iy] = fcap[4 - iy][0];

	double[8] ring_degs = { IRIS_MID_DEG, IRIS_OUT_DEG, 42.0, 68.0, 96.0, 126.0, 152.0, 169.0 };
	double[8] ring_rad_mult = { 0.992, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0 };
	RegionId[8] ring_regs = { r_iris, r_iris, r_sclera, r_sclera, r_sclera, r_sclera, r_sclera, r_sclera };

	for (sz ri = 0; ri < 8; ri++)
	{
		double phi = kmath::deg_to_rad(ring_degs[ri]);
		double rad = r_eye * ring_rad_mult[ri];
		double sp = math::sin(phi);
		double cp = math::cos(phi);
		uint[16] cur_ring;
		for (int k = 0; k < 16; k++)
		{
			cur_ring[k] = b.add_side(center_r + (Vec3d){ rad * sp * cos_t[k], rad * sp * sin_t[k], rad * cp });
		}
		for (int k = 0; k < 16; k++)
		{
			int kn = (k + 1) % 16;
			b.add_quad(prev_ring[k], cur_ring[k], cur_ring[kn], prev_ring[kn], 3.5f, ring_regs[ri]);
		}
		prev_ring = cur_ring;
	}

	// Back 4x4 sclera pole cap (shares outer 16-ring `prev_ring` with opposite winding).
	uint[5][5] bcap;
	for (int ix = 0; ix < 4; ix++) bcap[0][ix] = prev_ring[ix];
	for (int iy = 0; iy < 4; iy++) bcap[iy][4] = prev_ring[4 + iy];
	for (int ix = 0; ix < 4; ix++) bcap[4][4 - ix] = prev_ring[8 + ix];
	for (int iy = 0; iy < 4; iy++) bcap[4 - iy][0] = prev_ring[12 + iy];
	for (int iy = 1; iy <= 3; iy++)
	{
		for (int ix = 1; ix <= 3; ix++)
		{
			double gx = (double)(ix - 2) * 0.5;
			double gy = (double)(iy - 2) * 0.5;
			double rad = math::sqrt(gx * gx + gy * gy);
			double phi = kmath::deg_to_rad(180.0 - rad * 7.2);
			double sp = math::sin(phi);
			double cx = rad > 1e-9 ? gx / rad : 0.0;
			double cy = rad > 1e-9 ? gy / rad : 0.0;
			bcap[iy][ix] = b.add_side(center_r + (Vec3d){ r_eye * sp * cx, r_eye * sp * cy, r_eye * math::cos(phi) });
		}
	}
	for (int iy = 0; iy < 4; iy++)
	{
		for (int ix = 0; ix < 4; ix++)
		{
			b.add_quad(bcap[iy][ix], bcap[iy + 1][ix], bcap[iy + 1][ix + 1], bcap[iy][ix + 1], 3.5f, r_sclera);
		}
	}
}

// Emit 8-quad pure-quad half-cap on X=0 symmetry plane for `col 0..9` (`cap_up == true` for +Y crown, false for -Y neck).
fn void emit_half_cap_9(
	SymMeshBuilder* b,
	uint[10] ring,
	Vec3d[10] ring_pos,
	bool cap_up,
	float uv_w,
	RegionId reg) @local
{
	double z_f = ring_pos[0].z;
	double z_b = ring_pos[9].z;
	double y_f = ring_pos[0].y;
	double y_b = ring_pos[9].y;
	double dome = cap_up ? 0.007 * math::max(0.01, z_f - z_b) / 0.06 : 0.0;

	uint[6] c;
	c[0] = ring[0];
	c[5] = ring[9];
	for (sz i = 1; i <= 4; i++)
	{
		double t = (double)i / 5.0;
		double z = z_f + (z_b - z_f) * t;
		double y = y_f + (y_b - y_f) * t + dome * math::sin(t * math::PI);
		c[i] = b.add_mid({ 0.0, y, z });
	}

	double ym1 = y_f + (y_b - y_f) * 0.40 + dome * 0.80;
	double ym2 = y_f + (y_b - y_f) * 0.60 + dome * 0.80;
	uint m1 = b.add_side({ ring_pos[4].x * 0.48, 0.5 * (ym1 + ring_pos[4].y), 0.5 * (ring_pos[4].z + (z_f + (z_b - z_f) * 0.40)) });
	uint m2 = b.add_side({ ring_pos[5].x * 0.48, 0.5 * (ym2 + ring_pos[5].y), 0.5 * (ring_pos[5].z + (z_f + (z_b - z_f) * 0.60)) });

	uint[4][8] quads = {
		{ c[0], ring[1], ring[2], c[1] },
		{ c[1], ring[2], ring[3], c[2] },
		{ c[2], ring[3], ring[4], m1   },
		{ m1,   ring[4], ring[5], m2   },
		{ m2,   ring[5], ring[6], c[3] },
		{ c[2], m1,      m2,      c[3] },
		{ c[3], ring[6], ring[7], c[4] },
		{ c[4], ring[7], ring[8], c[5] },
	};

	foreach (q : quads)
	{
		if (cap_up)
		{
			b.add_quad(q[0], q[1], q[2], q[3], uv_w, reg);
		}
		else
		{
			b.add_quad(q[0], q[3], q[2], q[1], uv_w, reg);
		}
	}
}

// Compute unscaled local half-head vertex position at `(r, c)` (`r = 0..13`, `c = 0..9`).
fn Vec3d head_grid_pos(HeadBaseParams p, int r, int c, bool open_neck, double* out_eye_cx, double* out_eye_cy, double* out_eye_cz, double* out_r_eye) @local
{
	double jw = p.jaw_w;
	double ch = p.chin;
	double cb = p.cheekbones;
	double br = p.brow;
	double es = p.eye_size;
	double esp = p.eye_spacing;
	double ed = p.eye_depth;
	double nl = p.nose_len;
	double nw = p.nose_w;
	double nb = p.nose_bridge;
	double mw = p.mouth_w;
	double cr = p.cranium;
	double nt = p.neck_thick;

	double r_eye = 0.0152 * math::clamp(es, 0.4, 1.8);
	double x_eye = math::max(0.0325 * esp, 0.015 + r_eye * 1.15);
	double y_eye = 0.0050;
	double z_eye = 0.0725 - 0.0065 * ed;
	*out_eye_cx = x_eye;
	*out_eye_cy = y_eye;
	*out_eye_cz = z_eye;
	*out_r_eye = r_eye;

	double x_ear_f = 0.074;
	double x_ear_b = 0.076;

	double theta = (double)c * (math::PI / 9.0);
	double st = math::sin(theta);
	double ct = math::cos(theta);

	switch (r)
	{
		case 0:
			double y0 = open_neck ? -0.174 : -0.184;
			double rx0 = 0.052 * nt;
			double rz0 = ct >= 0.0 ? 0.050 * nt : 0.056 * nt;
			return { c == 0 || c == 9 ? 0.0 : rx0 * st, y0, -0.016 + rz0 * ct };
		case 1:
			double rx1 = 0.046 * nt;
			double rz1 = ct >= 0.0 ? 0.044 * nt : 0.050 * nt;
			return { c == 0 || c == 9 ? 0.0 : rx1 * st, -0.136, -0.015 + rz1 * ct };
		case 2:
			double[10] xs2 = { 0.0, 0.015 * nt, 0.028 * nt, 0.038 * nt, 0.044 * nt, 0.046 * nt, 0.044 * nt, 0.036 * nt, 0.020 * nt, 0.0 };
			double[10] ys2 = { -0.102, -0.102, -0.100, -0.097, -0.093, -0.088, -0.085, -0.083, -0.082, -0.082 };
			double[10] zs2 = { 0.034 * nt, 0.032 * nt, 0.026 * nt, 0.016 * nt, 0.000, -0.018, -0.038, -0.054 * nt, -0.068 * nt, -0.074 * nt };
			return { xs2[c], ys2[c], zs2[c] };
		case 3:
			double[10] xs3 = { 0.0, 0.015 * jw, 0.029 * jw, 0.042 * jw, 0.055 * jw, 0.058, 0.054 * cr, 0.046 * cr, 0.026 * cr, 0.0 };
			double[10] ys3 = { -0.100 - 0.005 * ch, -0.099 - 0.005 * ch, -0.095 - 0.004 * ch, -0.089, -0.078, -0.069, -0.064, -0.060, -0.057, -0.056 };
			double[10] zs3 = { 0.077 + 0.008 * ch, 0.073 + 0.007 * ch, 0.065 + 0.005 * ch, 0.050, 0.014, -0.018, -0.042, -0.066 * cr, -0.084 * cr, -0.092 * cr };
			return { xs3[c], ys3[c], zs3[c] };
		case 4:
			double[10] xs4 = { 0.0, 0.017 * jw, 0.033 * jw, 0.047 * jw, 0.063 * jw, 0.065, 0.062 * cr, 0.054 * cr, 0.030 * cr, 0.0 };
			double[10] ys4 = { -0.088 - 0.005 * ch, -0.086 - 0.005 * ch, -0.082 - 0.003 * ch, -0.076, -0.064, -0.054, -0.046, -0.041, -0.038, -0.036 };
			double[10] zs4 = { 0.091 + 0.010 * ch, 0.088 + 0.009 * ch, 0.078 + 0.006 * ch, 0.062, 0.018, -0.016, -0.046, -0.074 * cr, -0.094 * cr, -0.102 * cr };
			return { xs4[c], ys4[c], zs4[c] };
		case 5:
			double xm1 = 0.0115 * mw;
			double xm2 = math::min(0.036, 0.0235 * mw);
			double x3_5 = math::max(0.044 * jw, xm2 + 0.012);
			double[10] xs5 = { 0.0, xm1, xm2, x3_5, 0.066 * jw, 0.072, 0.071 * cr, 0.062 * cr, 0.034 * cr, 0.0 };
			double[10] ys5 = { -0.065, -0.064, -0.061, -0.056, -0.050, -0.042, -0.035, -0.030, -0.026, -0.024 };
			double[10] zs5 = { 0.089 + 0.004 * ch, 0.087 + 0.003 * ch, 0.082, 0.071, 0.030, -0.010, -0.044, -0.078 * cr, -0.100 * cr, -0.108 * cr };
			return { xs5[c], ys5[c], zs5[c] };
		case 6:
			double xs6_1 = 0.0078 * nw;
			double xs6_2 = math::max(0.0170 * nw, math::min(0.036, 0.023 * mw));
			double xs6_3 = math::max(0.043 + 0.005 * cb, xs6_2 + 0.012);
			double[10] xs6 = { 0.0, xs6_1, xs6_2, xs6_3, 0.066 + 0.009 * cb, x_ear_f, x_ear_b, 0.068 * cr, 0.038 * cr, 0.0 };
			double[10] ys6 = { -0.027, -0.026, -0.025, -0.024, -0.023, -0.023, -0.023, -0.016, -0.010, -0.007 };
			double[10] zs6 = { 0.095 + 0.003 * nl, 0.092, 0.086, 0.079 + 0.007 * cb, 0.047 + 0.006 * cb, 0.008, -0.020, -0.072 * cr, -0.102 * cr, -0.112 * cr };
			return { xs6[c], ys6[c], zs6[c] };
		case 7:
			double x7_2 = math::max(0.0160 * nw, math::min(0.0170 * esp, x_eye - r_eye * 1.04));
			double x7_4 = math::max(0.056 * esp + 0.005 * cb, x_eye + r_eye * 1.25);
			double y7_eye = math::min(-0.012, y_eye - r_eye * 1.08);
			double[10] xs7 = { 0.0, 0.0086 * nw, x7_2, x_eye, x7_4, x_ear_f + 0.001, x_ear_b + 0.002, 0.071 * cr, 0.040 * cr, 0.0 };
			double[10] ys7 = { -0.016, -0.017, -0.018, y7_eye, y7_eye + 0.002, -0.003, -0.003, 0.003, 0.008, 0.010 };
			double[10] zs7 = { 0.102 + 0.014 * nl, 0.096 + 0.009 * nl, 0.088 + 0.002 * nl, 0.081 + 0.006 * cb, 0.068 + 0.007 * cb, 0.008, -0.022, -0.072 * cr, -0.104 * cr, -0.114 * cr };
			return { xs7[c], ys7[c], zs7[c] };
		case 8:
			double x8_2 = math::max(0.0115, math::min(0.0155 * esp, x_eye - r_eye * 1.06));
			double x8_4 = math::max(0.055 * esp, x_eye + r_eye * 1.25);
			double[10] xs8 = { 0.0, 0.0068 * nw, x8_2, x_eye, x8_4, x_ear_f + 0.002, x_ear_b + 0.002, 0.073 * cr, 0.041 * cr, 0.0 };
			double[10] ys8 = { 0.0055, 0.0050, y_eye, y_eye, y_eye + 0.001, 0.014, 0.014, 0.020, 0.024, 0.025 };
			double[10] zs8 = { 0.095 + 0.007 * nl + 0.006 * nb, 0.087 + 0.003 * nl + 0.003 * nb, 0.083 - 0.004 * ed, 0.079, 0.068 - 0.004 * ed, 0.008, -0.024, -0.072 * cr, -0.104 * cr, -0.114 * cr };
			return { xs8[c], ys8[c], zs8[c] };
		case 9:
			double x9_2 = math::max(0.013, math::min(0.0175 * esp, x_eye - r_eye * 0.96));
			double x9_4 = math::max(0.054 * esp, x_eye + r_eye * 1.22);
			double y9_eye = math::max(0.0235, y_eye + r_eye * 1.22);
			double[10] xs9 = { 0.0, 0.0095, x9_2, x_eye, x9_4, 0.072 * cr, 0.075 * cr, 0.071 * cr, 0.040 * cr, 0.0 };
			double[10] ys9 = { 0.0220, 0.0232, y9_eye - 0.0005, y9_eye + 0.0018, y9_eye - 0.001, 0.028, 0.031, 0.036, 0.040, 0.042 };
			double[10] zs9 = { 0.096 + 0.008 * br, 0.095 + 0.008 * br, 0.093 + 0.008 * br, 0.091 + 0.007 * br, 0.078 + 0.005 * br, 0.024, -0.022, -0.070 * cr, -0.100 * cr, -0.109 * cr };
			return { xs9[c], ys9[c], zs9[c] };
		case 10:
			// Upper brow-arch boundary (~9mm tall sculpted eyebrow strip over c=2..3).
			double x10_2 = math::max(0.014, math::min(0.0185 * esp, x_eye - r_eye * 0.92));
			double[10] xs10 = { 0.0, 0.011, x10_2, x_eye, 0.054 * esp, 0.070 * cr, 0.073 * cr, 0.068 * cr, 0.039 * cr, 0.0 };
			double[10] ys10 = { 0.0315, 0.0325, 0.0330, 0.0340, 0.0320, 0.037, 0.040, 0.044, 0.048, 0.049 };
			double[10] zs10 = { 0.094 + 0.005 * br, 0.093 + 0.005 * br, 0.091 + 0.005 * br, 0.088 + 0.004 * br, 0.075 + 0.003 * br, 0.022, -0.022, -0.068 * cr, -0.098 * cr, -0.107 * cr };
			return { xs10[c], ys10[c], zs10[c] };
		case 11:
			// Mid-forehead hairline with classic Loomis width taper (never bulbous).
			double[10] xs11 = { 0.0, 0.014 * cr, 0.027 * cr, 0.043 * cr, 0.059 * cr, 0.069 * cr, 0.071 * cr, 0.064 * cr, 0.036 * cr, 0.0 };
			double[10] ys11 = { 0.055, 0.055, 0.055, 0.056, 0.056, 0.057, 0.059, 0.062, 0.064, 0.065 };
			double[10] zs11 = { 0.087, 0.085, 0.081, 0.073, 0.058, 0.020, -0.022, -0.065 * cr, -0.092 * cr, -0.101 * cr };
			return { xs11[c], ys11[c], zs11[c] };
		case 12:
			double rx12 = 0.056 * cr;
			double rz12 = ct >= 0.0 ? 0.066 * cr : 0.076 * cr;
			return { c == 0 || c == 9 ? 0.0 : rx12 * st, 0.081, -0.006 + rz12 * ct };
		case 13:
		default:
			double rx13 = 0.032 * cr;
			double rz13 = ct >= 0.0 ? 0.035 * cr : 0.043 * cr;
			return { c == 0 || c == 9 ? 0.0 : rx13 * st, 0.097, -0.006 + rz13 * ct };
	}
}

// Emit symmetric all-quad head (and optional 3D eyeballs) into `b`.
// When `existing_neck != null`, welds directly onto `existing_neck[0..9]` (`X=0` front to `X=0` back).
fn void emit_head_sym(
	SymMeshBuilder* b,
	HeadBaseParams p,
	Vec3d origin,
	double scale_eff,
	bool open_neck,
	uint[10]* existing_neck) @local
{
	double s = scale_eff;
	RegionId r_neck = b.out.intern_region("neck");
	RegionId r_face = b.out.intern_region("face");
	RegionId r_brows = b.out.intern_region("brows");
	RegionId r_scalp = b.out.intern_region("scalp");
	RegionId r_nose = b.out.intern_region("nose");
	RegionId r_lips = b.out.intern_region("lips");
	RegionId r_lids = b.out.intern_region("eyelids");
	RegionId r_ears = b.out.intern_region("ears");

	const float UV_FACE = 3.5f;
	const float UV_HEAD = 2.0f;

	uint[10][14] grid;
	Vec3d[10][14] gpos;
	double eye_cx = 0.0;
	double eye_cy = 0.0;
	double eye_cz = 0.0;
	double r_eye = 0.015;

	for (int r = 0; r < 14; r++)
	{
		for (int c = 0; c < 10; c++)
		{
			Vec3d lp = head_grid_pos(p, r, c, open_neck, &eye_cx, &eye_cy, &eye_cz, &r_eye);
			Vec3d wp = origin + lp * s;
			gpos[r][c] = wp;

			if (r == 0 && existing_neck != null)
			{
				grid[0][c] = (*existing_neck)[c];
				continue;
			}
			// Skip center vertex of the 2x2 eye socket (r=8, c=3) so no orphaned vertex is added.
			if (r == 8 && c == 3) continue;

			if (c == 0 || c == 9)
			{
				grid[r][c] = b.add_mid(wp);
			}
			else
			{
				grid[r][c] = b.add_side(wp);
			}
		}
	}

	// Emit base surface quads outside the 4 surgery zones (mouth, nostril, eye socket, ear).
	for (int r = 0; r < 13; r++)
	{
		for (int c = 0; c < 9; c++)
		{
			if (r == 5 && (c == 0 || c == 1)) continue;
			if (r == 6 && c == 1) continue;
			if ((r == 7 || r == 8) && (c == 2 || c == 3)) continue;
			if ((r == 6 || r == 7) && c == 5) continue;

			RegionId reg = r_face;
			float uvw = UV_FACE;
			if (r < 2)
			{
				reg = r_neck;
				uvw = UV_HEAD;
			}
			else if (r >= 11 || (r == 10 && c >= 4) || (r >= 8 && c >= 5) || (r >= 5 && c >= 6) || (r >= 3 && c >= 7))
			{
				reg = r_scalp;
				uvw = UV_HEAD;
			}
			else if (r == 9 && (c == 2 || c == 3))
			{
				reg = r_brows;
				uvw = UV_FACE;
			}
			else if ((r == 6 || r == 7 || r == 8) && c == 0)
			{
				reg = r_nose;
				uvw = UV_FACE;
			}
			else if (r == 7 && c == 1)
			{
				reg = r_nose;
				uvw = UV_FACE;
			}

			b.add_quad(grid[r][c], grid[r][c + 1], grid[r + 1][c + 1], grid[r + 1][c], uvw, reg);
		}
	}

	emit_half_cap_9(b, grid[13], gpos[13], true, UV_HEAD, r_scalp);
	if (!open_neck)
	{
		emit_half_cap_9(b, grid[0], gpos[0], false, UV_HEAD, r_neck);
	}

	// --- Surgery 1: Integrated Nostril Wing & Subtle Nostril Pocket (r=6, c=1) ---
	{
		Vec3d p0 = gpos[6][1];
		Vec3d p1 = gpos[6][2];
		Vec3d p2 = gpos[7][2];
		Vec3d p3 = gpos[7][1];
		Vec3d cen = (p0 + p1 + p2 + p3) * 0.25;
		Vec3d push_in = (Vec3d){ 0.0, 0.0020, -0.0018 } * s;
		Vec3d ala_out = (Vec3d){ 0.0012, 0.0005, 0.0010 } * s;
		uint q0 = b.add_side(cen + (p0 - cen) * 0.40 + push_in);
		uint q1 = b.add_side(cen + (p1 - cen) * 0.40 + ala_out);
		uint q2 = b.add_side(cen + (p2 - cen) * 0.40 + ala_out);
		uint q3 = b.add_side(cen + (p3 - cen) * 0.40 + push_in);

		uint o0 = grid[6][1];
		uint o1 = grid[6][2];
		uint o2 = grid[7][2];
		uint o3 = grid[7][1];
		b.add_quad(o0, o1, q1, q0, UV_FACE, r_nose);
		b.add_quad(o1, o2, q2, q1, UV_FACE, r_nose);
		b.add_quad(o2, o3, q3, q2, UV_FACE, r_nose);
		b.add_quad(o3, o0, q0, q3, UV_FACE, r_nose);
		b.add_quad(q0, q1, q2, q3, UV_FACE, r_nose);
	}

	// --- Surgery 2: Concentric 3D Mouth & Lips with Cupid's Bow & Closed Seam (r=5..6, c=0..2) ---
	{
		double mw = p.mouth_w;
		double lf = p.lip_fullness;
		double d_lip = 0.0038 * (lf - 1.0);
		double d_low = 0.0018 * (lf - 1.0);

		uint[6] m_outer = { grid[5][0], grid[5][1], grid[5][2], grid[6][2], grid[6][1], grid[6][0] };

		Vec3d[6] v_ring1 = {
			{ 0.0,         -0.0550 - d_low, 0.0918 },
			{ 0.0095 * mw, -0.0536 - d_low, 0.0890 },
			{ 0.0205 * mw, -0.0472,         0.0825 },
			{ 0.0205 * mw, -0.0462,         0.0825 },
			{ 0.0085 * mw, -0.0412,         0.0928 },
			{ 0.0,         -0.0424,         0.0940 },
		};
		Vec3d[6] v_ring2 = {
			{ 0.0,         -0.0496 - d_low * 0.45, 0.0965 + d_lip },
			{ 0.0085 * mw, -0.0490 - d_low * 0.35, 0.0932 + d_lip * 0.80 },
			{ 0.0190 * mw, -0.0468,                0.0835 },
			{ 0.0190 * mw, -0.0464,                0.0835 },
			{ 0.0080 * mw, -0.0445,                0.0958 + d_lip * 0.80 },
			{ 0.0,         -0.0454,                0.0972 + d_lip * 0.90 },
		};
		Vec3d[6] v_ring3 = {
			{ 0.0,         -0.0468, 0.0940 },
			{ 0.0080 * mw, -0.0468, 0.0912 },
			{ 0.0180 * mw, -0.0466, 0.0830 },
			{ 0.0180 * mw, -0.0465, 0.0830 },
			{ 0.0080 * mw, -0.0464, 0.0914 },
			{ 0.0,         -0.0464, 0.0942 },
		};

		uint[6] r1;
		uint[6] r2;
		uint[6] r3;
		for (sz k = 0; k < 6; k++)
		{
			Vec3d p1 = origin + v_ring1[k] * s;
			Vec3d p2 = origin + v_ring2[k] * s;
			Vec3d p3 = origin + v_ring3[k] * s;
			if (k == 0 || k == 5)
			{
				r1[k] = b.add_mid(p1);
				r2[k] = b.add_mid(p2);
				r3[k] = b.add_mid(p3);
			}
			else
			{
				r1[k] = b.add_side(p1);
				r2[k] = b.add_side(p2);
				r3[k] = b.add_side(p3);
			}
		}

		for (sz k = 0; k < 5; k++)
		{
			b.add_quad(m_outer[k], m_outer[k + 1], r1[k + 1], r1[k], UV_FACE, r_face);
			b.add_quad(r1[k], r1[k + 1], r2[k + 1], r2[k], UV_FACE, r_lips);
			b.add_quad(r2[k], r2[k + 1], r3[k + 1], r3[k], UV_FACE, r_lips);
		}
		b.add_quad(r3[0], r3[1], r3[4], r3[5], UV_FACE, r_lips);
		b.add_quad(r3[1], r3[2], r3[3], r3[4], UV_FACE, r_lips);
	}

	// --- Surgery 3: Orbital Eye Socket & 3D Eyelids (r=7..9, c=2..4) ---
	{
		uint[8] o_rim = {
			grid[7][2], grid[7][3], grid[7][4], grid[8][4],
			grid[9][4], grid[9][3], grid[9][2], grid[8][2],
		};
		Vec3d[8] o_pos = {
			gpos[7][2], gpos[7][3], gpos[7][4], gpos[8][4],
			gpos[9][4], gpos[9][3], gpos[9][2], gpos[8][2],
		};

		double tilt = kmath::deg_to_rad(p.eye_tilt);
		double ct_e = math::cos(tilt);
		double st_e = math::sin(tilt);
		double r_shell = r_eye * 1.045;
		double rx_lid = r_eye * 1.00;
		double ry_up = r_eye * 0.36;
		double ry_dn = r_eye * 0.27;

		Vec3d[8] l2_pos;
		Vec3d[8] l3_pos;
		Vec3d[8] l4_pos;
		uint[8] l1;
		uint[8] l2;
		uint[8] l3;
		uint[8] l4;

		for (int k = 0; k < 8; k++)
		{
			double ang = kmath::deg_to_rad(-135.0 + 45.0 * (double)k);
			double ca = math::cos(ang);
			double sa = math::sin(ang);
			double u0 = rx_lid * ca;
			// Taper diagonal eye corners so medial/lateral canthi form crisp almonds rather than octagons.
			double almond_taper = 0.45 + 0.55 * math::abs(sa);
			double v0 = (sa >= 0.0 ? ry_up : ry_dn) * sa * almond_taper;
			double du = u0 * ct_e - v0 * st_e;
			double dv = u0 * st_e + v0 * ct_e;
			double d2 = du * du + dv * dv;
			double dz = d2 < r_shell * r_shell ? math::sqrt(r_shell * r_shell - d2) : 0.0;

			Vec3d lid_loc = { eye_cx + du, eye_cy + dv, eye_cz + dz };
			l2_pos[k] = origin + lid_loc * s;
			l3_pos[k] = origin + (Vec3d){ eye_cx + du * 0.91, eye_cy + dv * 0.89, eye_cz + r_eye * 0.26 } * s;
			l4_pos[k] = origin + (Vec3d){ eye_cx + du * 0.72, eye_cy + dv * 0.68, eye_cz - r_eye * 0.65 } * s;

			Vec3d fold_pos = o_pos[k] * 0.28 + l2_pos[k] * 0.72;
			if (k >= 4 && k <= 6) fold_pos.z += 0.0020 * s;
			l1[k] = b.add_side(fold_pos);
			l2[k] = b.add_side(l2_pos[k]);
			l3[k] = b.add_side(l3_pos[k]);
			l4[k] = b.add_side(l4_pos[k]);
		}

		for (int k = 0; k < 8; k++)
		{
			int kn = (k + 1) % 8;
			b.add_quad(o_rim[k], o_rim[kn], l1[kn], l1[k], UV_FACE, r_face);
			b.add_quad(l1[k], l1[kn], l2[kn], l2[k], UV_FACE, r_lids);
			b.add_quad(l2[k], l2[kn], l3[kn], l3[k], UV_FACE, r_lids);
			b.add_quad(l3[k], l3[kn], l4[kn], l4[k], UV_FACE, r_lids);
		}
		b.add_quad(l4[0], l4[1], l4[2], l4[3], UV_FACE, r_lids);
		b.add_quad(l4[0], l4[3], l4[4], l4[7], UV_FACE, r_lids);
		b.add_quad(l4[4], l4[5], l4[6], l4[7], UV_FACE, r_lids);

		if (p.include_eyes)
		{
			emit_eyeballs_sym(b, origin + (Vec3d){ eye_cx, eye_cy, eye_cz } * s, r_eye * s);
		}
	}

	// --- Surgery 4: 3D Ear Pinna (`HUMAN`, `POINTED`, `GOBLIN`) (r=6..8, c=5..6) ---
	{
		uint[6] e_base = {
			grid[6][5], grid[6][6], grid[7][6],
			grid[8][6], grid[8][5], grid[7][5],
		};
		Vec3d[6] e_pos = {
			gpos[6][5], gpos[6][6], gpos[7][6],
			gpos[8][6], gpos[8][5], gpos[7][5],
		};
		Vec3d ear_c = (e_pos[0] + e_pos[1] + e_pos[2] + e_pos[3] + e_pos[4] + e_pos[5]) / 6.0;
		double es_ear = p.ear_scale;

		double ext_x = 0.0;
		double ext_y = 0.0;
		double ext_z = 0.0;
		if (p.ear_style == POINTED)
		{
			ext_x = 0.044 * es_ear * s;
			ext_y = 0.025 * es_ear * s;
			ext_z = -0.042 * es_ear * s;
		}
		else if (p.ear_style == GOBLIN)
		{
			ext_x = 0.112 * es_ear * s;
			ext_y = 0.036 * es_ear * s;
			ext_z = -0.062 * es_ear * s;
		}

		Vec3d[6] root_off = {
			{ 0.003, -0.004, -0.002 },
			{ 0.006, -0.005, -0.005 },
			{ 0.010,  0.001, -0.009 },
			{ 0.008,  0.007, -0.008 },
			{ 0.003,  0.006,  0.001 },
			{ 0.002,  0.000,  0.002 },
		};
		Vec3d[6] rim_off = {
			{ 0.007, -0.009, -0.004 },
			{ 0.010, -0.009, -0.008 },
			{ 0.019,  0.003, -0.015 },
			{ 0.017,  0.014, -0.013 },
			{ 0.007,  0.012,  0.002 },
			{ 0.004,  0.000,  0.004 },
		};

		uint[6] eroot;
		uint[6] erim;
		uint[6] econcha;
		for (int k = 0; k < 6; k++)
		{
			Vec3d p_root = e_pos[k] + root_off[k] * (es_ear * s);
			Vec3d p_rim = e_pos[k] + rim_off[k] * (es_ear * s);
			if (k == 2 || k == 3)
			{
				p_root += (Vec3d){ ext_x * 0.35, ext_y * 0.35, ext_z * 0.35 };
				p_rim += (Vec3d){ ext_x, ext_y, ext_z };
				if (p.ear_style != HUMAN)
				{
					p_rim.y = (k == 2) ? p_rim.y + 0.007 * es_ear * s : p_rim.y - 0.005 * es_ear * s;
				}
			}

			Vec3d concha_target = ear_c + (p_rim - ear_c) * 0.44 - (Vec3d){ 0.0045 * es_ear * s, 0.0, 0.0 };
			if (p.ear_style != HUMAN && (k == 2 || k == 3))
			{
				concha_target = ear_c + (p_root - ear_c) * 0.56 - (Vec3d){ 0.003 * es_ear * s, 0.0, 0.0 };
			}

			eroot[k] = b.add_side(p_root);
			erim[k] = b.add_side(p_rim);
			econcha[k] = b.add_side(concha_target);
		}

		for (int k = 0; k < 6; k++)
		{
			int kn = (k + 1) % 6;
			b.add_quad(e_base[k], e_base[kn], eroot[kn], eroot[k], UV_HEAD, r_ears);
			b.add_quad(eroot[k], eroot[kn], erim[kn], erim[k], UV_HEAD, r_ears);
			b.add_quad(erim[k], erim[kn], econcha[kn], econcha[k], UV_HEAD, r_ears);
		}
		b.add_quad(econcha[0], econcha[1], econcha[2], econcha[3], UV_HEAD, r_ears);
		b.add_quad(econcha[0], econcha[3], econcha[4], econcha[5], UV_HEAD, r_ears);
	}
}

// Emit an articulated 8-sided leg + arched foot grounded near y=0 from the 8-vert pelvis thigh socket.
fn void emit_humanoid_leg_sym(
	SymMeshBuilder* b,
	HumanoidBaseParams p,
	uint[8] thigh_socket,
	double s,
	double hip_x,
	double limb_scale,
	double fem,
	double heavy) @local
{
	RegionId r_thigh = b.out.intern_region("thigh");
	RegionId r_shin = b.out.intern_region("shin");
	RegionId r_foot = b.out.intern_region("foot");

	double lt = limb_scale;
	double r_th_u = (0.088 + 0.014 * heavy) * s * lt;
	double r_th_m = (0.073 + 0.011 * heavy) * s * lt;
	double r_knee = (0.053 + 0.006 * heavy) * s * lt;
	double r_calf = (0.060 + 0.009 * heavy) * s * lt;
	double r_shin_l = (0.043 + 0.005 * heavy) * s * lt;
	double r_ank = (0.036 + 0.004 * heavy) * s * lt;

	double[6] ys = { 0.710 * s, 0.595 * s, 0.505 * s, 0.475 * s, 0.355 * s, 0.195 * s };
	double[6] cxs = { hip_x, hip_x - 0.003 * s, hip_x - 0.006 * s, hip_x - 0.007 * s, hip_x - 0.008 * s, hip_x - 0.010 * s };
	double[6] czs = { 0.002 * s, 0.008 * s, 0.009 * s, 0.005 * s, -0.012 * s, -0.008 * s };
	double[6] rxs = { r_th_u * 0.96, r_th_m, r_knee, r_knee * 0.96, r_calf, r_shin_l };
	double[6] rzs = { r_th_u * 1.08, r_th_m * 1.07, r_knee * 1.06, r_knee * 1.02, r_calf * 1.12, r_shin_l * 1.05 };
	RegionId[6] regs = { r_thigh, r_thigh, r_thigh, r_shin, r_shin, r_shin };

	double[8] ang_deg = { 135.0, -135.0, -108.0, -72.0, -45.0, 45.0, 72.0, 108.0 };

	uint[8] prev = thigh_socket;
	for (sz st = 0; st < 6; st++)
	{
		uint[8] ring;
		double cx = cxs[st];
		for (int k = 0; k < 8; k++)
		{
			double a = kmath::deg_to_rad(ang_deg[k]);
			Vec3d pos = { cx + rxs[st] * math::cos(a), ys[st], czs[st] + rzs[st] * math::sin(a) };
			ring[k] = b.add_side(pos);
		}
		for (int k = 0; k < 8; k++)
		{
			int kn = (k + 1) % 8;
			b.add_quad(prev[k], prev[kn], ring[kn], ring[k], 1.0f, regs[st]);
		}
		prev = ring;
	}

	double ank_x = hip_x - 0.011 * s;
	double ank_y = 0.082 * s;
	double ank_z = -0.006 * s;
	uint[8] ankle;
	for (int k = 0; k < 8; k++)
	{
		double a = kmath::deg_to_rad(ang_deg[k]);
		ankle[k] = b.add_side({ ank_x + r_ank * math::cos(a), ank_y, ank_z + r_ank * 1.12 * math::sin(a) });
	}
	for (int k = 0; k < 8; k++)
	{
		int kn = (k + 1) % 8;
		b.add_quad(prev[k], prev[kn], ankle[kn], ankle[k], 1.0f, r_shin);
	}

	// Sculpted all-quad foot (6 Z-stations x 4 top + 4 bottom = 8 verts per station).
	double fw = s * (0.94 + 0.06 * lt) * (1.0 - 0.06 * fem);
	double[6] fz = { -0.066 * s, -0.040 * s, 0.026 * s, 0.088 * s, 0.146 * s, 0.184 * s };
	double[4][6] fx = {
		{ -0.026, -0.009, 0.009, 0.026 },
		{ -0.032, -0.011, 0.011, 0.032 },
		{ -0.034, -0.012, 0.012, 0.034 },
		{ -0.036, -0.013, 0.013, 0.038 },
		{ -0.040, -0.014, 0.014, 0.044 },
		{ -0.028, -0.010, 0.010, 0.024 },
	};
	double[4][6] fyt = {
		{ 0.034, 0.046, 0.046, 0.034 },
		{ 0.056, 0.064, 0.064, 0.056 },
		{ 0.058, 0.068, 0.068, 0.054 },
		{ 0.038, 0.046, 0.043, 0.034 },
		{ 0.024, 0.029, 0.027, 0.021 },
		{ 0.015, 0.019, 0.018, 0.014 },
	};
	double[4][6] fyb = {
		{ 0.004, 0.000, 0.000, 0.004 },
		{ 0.000, 0.000, 0.000, 0.000 },
		{ 0.006, 0.002, 0.000, 0.000 },
		{ 0.008, 0.003, 0.000, 0.000 },
		{ 0.000, 0.000, 0.000, 0.000 },
		{ 0.003, 0.001, 0.001, 0.004 },
	};

	uint[4][6] ftop;
	uint[4][6] fbot;
	for (sz st = 0; st < 6; st++)
	{
		for (sz col = 0; col < 4; col++)
		{
			double px = ank_x + fx[st][col] * fw;
			double pz = fz[st] + (st == 5 && col <= 1 ? 0.006 * s : 0.0);
			ftop[st][col] = b.add_side({ px, fyt[st][col] * s, pz });
			fbot[st][col] = b.add_side({ px, fyb[st][col] * s, pz });
		}
	}

	uint[8] foot_sock = {
		ftop[2][0], ftop[1][0], ftop[1][1], ftop[1][2],
		ftop[1][3], ftop[2][3], ftop[2][2], ftop[2][1],
	};
	for (int k = 0; k < 8; k++)
	{
		int kn = (k + 1) % 8;
		b.add_quad(ankle[k], ankle[kn], foot_sock[kn], foot_sock[k], 1.0f, r_foot);
	}

	for (sz st = 0; st < 5; st++)
	{
		for (sz col = 0; col < 3; col++)
		{
			if (st != 1)
			{
				b.add_quad(ftop[st][col], ftop[st + 1][col], ftop[st + 1][col + 1], ftop[st][col + 1], 1.0f, r_foot);
			}
			b.add_quad(fbot[st][col], fbot[st][col + 1], fbot[st + 1][col + 1], fbot[st + 1][col], 1.0f, r_foot);
		}
		b.add_quad(fbot[st][0], fbot[st + 1][0], ftop[st + 1][0], ftop[st][0], 1.0f, r_foot);
		b.add_quad(fbot[st][3], ftop[st][3], ftop[st + 1][3], fbot[st + 1][3], 1.0f, r_foot);
	}

	for (sz col = 0; col < 3; col++)
	{
		b.add_quad(ftop[0][col], ftop[0][col + 1], fbot[0][col + 1], fbot[0][col], 1.0f, r_foot);
		b.add_quad(ftop[5][col], fbot[5][col], fbot[5][col + 1], ftop[5][col + 1], 1.0f, r_foot);
	}
}

// Emit an articulated 8-sided arm + welded 5-finger hand from the torso's 8-vert shoulder socket.
fn void emit_humanoid_arm_sym(
	SymMeshBuilder* b,
	HumanoidBaseParams p,
	uint[8] sh_sock,
	Vec3d sh_center,
	double s,
	double sh_x,
	double limb_scale,
	double build_v,
	double heavy) @local
{
	RegionId r_uarm = b.out.intern_region("upper_arm");
	RegionId r_farm = b.out.intern_region("forearm");

	double pose_deg = 36.0;
	switch (p.pose)
	{
		case APOSE:   pose_deg = 36.0;
		case TPOSE:   pose_deg = 2.0;
		case RELAXED: pose_deg = 58.0;
	}
	double elbow_fwd_deg = p.pose == RELAXED ? 10.0 : 6.0;
	double ang = kmath::deg_to_rad(pose_deg);
	double efwd = kmath::deg_to_rad(elbow_fwd_deg);

	Vec3d u_dir = { math::cos(ang), -math::sin(ang), 0.0 };
	Vec3d u_z = { 0.0, 0.0, 1.0 };
	Vec3d u_y = u_z.cross(u_dir);

	Vec3d f_dir = kmath::vec3d_safe_norm(u_dir * math::cos(efwd) + u_z * math::sin(efwd));
	Vec3d f_z = kmath::vec3d_safe_norm(u_dir * -math::sin(efwd) + u_z * math::cos(efwd));
	Vec3d f_y = kmath::vec3d_safe_norm(f_z.cross(f_dir));

	double lt = limb_scale;
	double u_len = 0.275 * s;
	double f_len = 0.245 * s;
	Vec3d p_elbow = sh_center + u_dir * u_len;
	Vec3d p_wrist = p_elbow + f_dir * f_len;

	double rad_delt = (0.064 + 0.011 * build_v + 0.008 * heavy) * s * lt;
	double rad_bic = (0.051 + 0.009 * build_v + 0.008 * heavy) * s * lt;
	double rad_elb = (0.042 + 0.004 * build_v + 0.006 * heavy) * s * lt;
	double rad_farm = (0.045 + 0.006 * build_v + 0.006 * heavy) * s * lt;

	double[8] l_y = { 0.56, 1.00, 1.00, 0.56, -0.56, -1.00, -1.00, -0.56 };
	double[8] l_z = { 1.00, 0.35, -0.35, -1.00, -1.00, -0.35, 0.35, 1.00 };

	Vec3d[6] arm_pts = {
		sh_center + u_dir * (0.044 * s) + u_y * (0.012 * s),
		sh_center + u_dir * (0.158 * s),
		p_elbow - u_dir * (0.018 * s),
		p_elbow + f_dir * (0.018 * s),
		p_elbow + f_dir * (f_len * 0.42),
		p_elbow + f_dir * (f_len * 0.78),
	};
	double[6] arm_ry = { rad_delt, rad_bic, rad_elb, rad_elb * 0.98, rad_farm * 0.90, rad_farm * 0.66 };
	double[6] arm_rz = { rad_delt * 0.96, rad_bic * 0.94, rad_elb * 0.95, rad_elb * 0.96, rad_farm, rad_farm * 0.78 };
	RegionId[6] arm_regs = { r_uarm, r_uarm, r_uarm, r_farm, r_farm, r_farm };

	uint[8] prev = sh_sock;
	for (sz st = 0; st < 6; st++)
	{
		Vec3d ay = st < 3 ? u_y : f_y;
		Vec3d az = st < 3 ? u_z : f_z;
		uint[8] ring;
		for (int k = 0; k < 8; k++)
		{
			ring[k] = b.add_side(arm_pts[st] + ay * (arm_ry[st] * l_y[k]) + az * (arm_rz[st] * l_z[k]));
		}
		for (int k = 0; k < 8; k++)
		{
			int kn = (k + 1) % 8;
			b.add_quad(prev[k], ring[k], ring[kn], prev[kn], 1.0f, arm_regs[st]);
		}
		prev = ring;
	}

	Mat4d hand_xf = kmath::mat4d_identity();
	hand_xf.m[0] = f_dir.x;
	hand_xf.m[1] = f_dir.y;
	hand_xf.m[2] = f_dir.z;
	hand_xf.m[4] = f_y.x;
	hand_xf.m[5] = f_y.y;
	hand_xf.m[6] = f_y.z;
	hand_xf.m[8] = f_z.x;
	hand_xf.m[9] = f_z.y;
	hand_xf.m[10] = f_z.z;
	hand_xf.m[12] = p_wrist.x;
	hand_xf.m[13] = p_wrist.y;
	hand_xf.m[14] = p_wrist.z;

	HandBaseParams hp = {
		.scale = s * (0.96 + 0.04 * lt),
		.side = 1,
		.curl = p.hand_curl,
		.spread = p.hand_spread,
		.thumb_curl = p.thumb_curl,
		.finger_len = 1.0,
		.thick = math::clamp(0.92 + 0.08 * lt, 0.6, 1.7),
		.subdivs = 0,
	};
	uint[8] hand_wrist;
	emit_right_hand(b, hp, hand_xf, false, 2.0f, &hand_wrist);

	for (int k = 0; k < 8; k++)
	{
		int kn = (k + 1) % 8;
		b.add_quad(prev[k], hand_wrist[k], hand_wrist[kn], prev[kn], 1.0f, r_farm);
	}
}

// Emit full seamless humanoid body + hands + head into `b`.
fn void emit_humanoid_sym(SymMeshBuilder* b, HumanoidBaseParams p) @local
{
	double s = p.height / 1.80;
	double fem = p.feminine;
	double bld = p.build;
	double hvy = math::max(0.0, p.heavy);
	double lt = p.limb_thick * math::clamp(1.0 + 0.16 * bld + 0.18 * hvy, 0.55, 1.9);

	double sh_eff = p.shoulder_w * s * (1.0 - 0.12 * fem + 0.10 * bld + 0.05 * hvy);
	double wa_eff = p.waist_w * s * (1.0 - 0.14 * fem + 0.04 * bld + 0.28 * hvy);
	double hip_eff = p.hip_w * s * (1.0 + 0.12 * fem + 0.04 * bld + 0.22 * hvy);

	double head_eff = s * p.head_scale * p.head.scale * 1.078;
	HeadBaseParams h_eff = p.head;
	h_eff.jaw_w = math::clamp(h_eff.jaw_w * (1.0 - 0.08 * fem), 0.3, 2.5);
	h_eff.brow = math::clamp(h_eff.brow - 0.18 * fem, -1.0, 2.5);

	RegionId r_pelvis = b.out.intern_region("pelvis");
	RegionId r_abdomen = b.out.intern_region("abdomen");
	RegionId r_chest = b.out.intern_region("chest");

	double waist_y = (1.075 + 0.032 * fem) * s;
	double[8] row_y = {
		0.800 * s,
		0.895 * s,
		0.975 * s,
		waist_y,
		1.195 * s,
		1.325 * s,
		1.445 * s,
		1.482 * s,
	};

	double rx_neck = 0.052 * h_eff.neck_thick * head_eff;
	double rz_neck_f = 0.050 * h_eff.neck_thick * head_eff;
	double rz_neck_b = 0.056 * h_eff.neck_thick * head_eff;
	double z_neck_c = -0.016 * head_eff;

	double[8] row_rx = {
		hip_eff * 0.52,
		hip_eff * 0.54,
		hip_eff * 0.46,
		wa_eff * 0.46,
		sh_eff * 0.365,
		sh_eff * 0.415,
		sh_eff * 0.430,
		rx_neck,
	};
	double[8] row_rzf = {
		(0.084 + 0.025 * hvy) * s,
		(0.104 + 0.032 * hvy) * s,
		(0.104 + 0.035 * hvy) * s,
		(0.094 + 0.042 * hvy) * s,
		(0.114 + 0.025 * hvy + 0.010 * bld) * s,
		(0.126 + 0.022 * hvy + 0.014 * bld + 0.024 * fem) * s,
		(0.084 + 0.010 * hvy) * s,
		rz_neck_f,
	};
	double[8] row_rzb = {
		(0.104 + 0.022 * hvy + 0.018 * fem) * s,
		(0.120 + 0.026 * hvy + 0.020 * fem) * s,
		(0.104 + 0.024 * hvy) * s,
		(0.094 + 0.024 * hvy) * s,
		(0.110 + 0.020 * hvy + 0.012 * bld) * s,
		(0.120 + 0.020 * hvy + 0.015 * bld) * s,
		(0.094 + 0.012 * hvy) * s,
		rz_neck_b,
	};
	double[8] row_zc = { -0.012 * s, -0.010 * s, -0.002 * s, 0.004 * s, 0.006 * s, 0.002 * s, -0.010 * s, z_neck_c };

	uint[10][8] torso;
	Vec3d[10][8] tpos;

	for (int r = 0; r < 8; r++)
	{
		for (int c = 0; c < 10; c++)
		{
			Vec3d pos;
			if (r == 0)
			{
				double z_pub = 0.042 * s + 0.015 * hvy * s;
				double z_sac = -0.046 * s - 0.014 * hvy * s;
				double x_med = 0.022 * s;
				double[10] x0 = {
					0.0, x_med, 0.056 * s, 0.115 * s, hip_eff * 0.48,
					hip_eff * 0.48, 0.125 * s, 0.068 * s, x_med, 0.0,
				};
				double[10] y0 = {
					0.805 * s, 0.785 * s, 0.785 * s, 0.790 * s, 0.795 * s,
					0.795 * s, 0.785 * s, 0.782 * s, 0.782 * s, 0.805 * s,
				};
				double[10] z0 = {
					z_pub, z_pub * 0.92, row_rzf[0] * 0.82, row_rzf[0] * 0.68, 0.030 * s,
					-0.036 * s, -row_rzb[0] * 0.74, -row_rzb[0] * 0.86, z_sac * 0.92, z_sac,
				};
				pos = { x0[c], y0[c], z0[c] };
			}
			else if (r == 7)
			{
				double theta = (double)c * (math::PI / 9.0);
				double st = math::sin(theta);
				double ct = math::cos(theta);
				double rz = ct >= 0.0 ? rz_neck_f : rz_neck_b;
				pos = { c == 0 || c == 9 ? 0.0 : rx_neck * st, row_y[7], z_neck_c + rz * ct };
			}
			else
			{
				double theta = (double)c * (math::PI / 9.0);
				double st = math::sin(theta);
				double ct = math::cos(theta);
				double rz = ct >= 0.0 ? row_rzf[r] : row_rzb[r];
				double y_cur = row_y[r];

				if (r == 6 && c >= 3 && c <= 6)
				{
					y_cur -= 0.006 * s;
				}
				if (r == 5 && (c == 1 || c == 2))
				{
					rz += (0.016 * fem + 0.010 * bld) * s;
				}
				pos = { c == 0 || c == 9 ? 0.0 : row_rx[r] * st, y_cur, row_zc[r] + rz * ct };
			}

			tpos[r][c] = pos;
			torso[r][c] = (c == 0 || c == 9) ? b.add_mid(pos) : b.add_side(pos);
		}
	}

	b.add_quad(torso[0][0], torso[0][9], torso[0][8], torso[0][1], 1.0f, r_pelvis);

	for (int r = 0; r < 7; r++)
	{
		RegionId reg = r_chest;
		if (r <= 1) { reg = r_pelvis; }
		else if (r <= 3) { reg = r_abdomen; }

		for (int c = 0; c < 9; c++)
		{
			if (r == 5 && (c == 3 || c == 4 || c == 5)) continue;
			b.add_quad(torso[r][c], torso[r][c + 1], torso[r + 1][c + 1], torso[r + 1][c], 1.0f, reg);
		}
	}

	uint[8] thigh_sock = {
		torso[0][1], torso[0][8], torso[0][7], torso[0][6],
		torso[0][5], torso[0][4], torso[0][3], torso[0][2],
	};
	double hip_cx = math::max(0.089 * s, hip_eff * 0.275);
	emit_humanoid_leg_sym(b, p, thigh_sock, s, hip_cx, lt, fem, hvy);

	uint[8] sh_sock = {
		torso[6][3], torso[6][4], torso[6][5], torso[6][6],
		torso[5][6], torso[5][5], torso[5][4], torso[5][3],
	};
	Vec3d sh_cen = (tpos[5][4] + tpos[5][5] + tpos[6][4] + tpos[6][5]) * 0.25;
	emit_humanoid_arm_sym(b, p, sh_sock, sh_cen, s, sh_eff * 0.44, lt, bld, hvy);

	Vec3d head_origin = { 0.0, row_y[7] + 0.174 * head_eff, 0.0 };
	emit_head_sym(b, h_eff, head_origin, head_eff, true, &torso[7]);
}

<*
 Build a watertight 2-manifold 3D head mesh with recessed eye sockets, eyelids, optional 3D eyeballs,
 concentric mouth/lip loops, integrated nose & nostrils, sculpted ears, neck, UV weights, and region tags.

 @param params : "Head morph and subdivision parameters"
 @param [&inout] allocator : "Owner allocator for the returned `PolyMesh`"

 @return "Watertight 2-manifold head `PolyMesh`"
 @return? INVALID_ANATOMY_ARGS
*>
fn PolyMesh? build_head_base(HeadBaseParams params = default_head_base_params(), Allocator allocator = mem) => @pool()
{
	validate_head_params(params)!;

	PolyMesh mesh;
	mesh.init(allocator);
	defer (catch err) mesh.free();

	SymMeshBuilder b;
	b.tinit(&mesh, true, 512);
	emit_head_sym(&b, params, { 0.0, 0.0, 0.0 }, params.scale, params.open_neck, null);
	mesh.set_smooth(68.0f);

	if (params.subdivs > 0)
	{
		PolyMesh sub = op_subsurf(&mesh, levels: params.subdivs, crease: false, allocator: allocator) ?? INVALID_ANATOMY_ARGS~!;
		mesh.free();
		return sub;
	}
	return mesh;
}

<*
 Build a watertight 2-manifold articulated 5-finger hand mesh (`wrist`, `palm`, `thumb`, `index`, `middle`, `ring`, `pinky`).

 @param params : "Hand proportion, curl/spread pose, handedness, and subdivision parameters"
 @param [&inout] allocator : "Owner allocator for the returned `PolyMesh`"

 @return "Watertight 2-manifold 5-finger hand `PolyMesh`"
 @return? INVALID_ANATOMY_ARGS
*>
fn PolyMesh? build_hand_base(HandBaseParams params = default_hand_base_params(), Allocator allocator = mem) => @pool()
{
	validate_hand_params(params)!;

	PolyMesh mesh;
	mesh.init(allocator);
	defer (catch err) mesh.free();

	SymMeshBuilder b;
	b.tinit(&mesh, false, 256);
	emit_right_hand(&b, params, kmath::mat4d_identity(), true, 2.0f, null);
	if (params.side == -1)
	{
		mesh.transform(kmath::mat4d_scale({ -1.0, 1.0, 1.0 }));
	}
	mesh.set_smooth(68.0f);

	if (params.subdivs > 0)
	{
		PolyMesh sub = op_subsurf(&mesh, levels: params.subdivs, crease: false, allocator: allocator) ?? INVALID_ANATOMY_ARGS~!;
		mesh.free();
		return sub;
	}
	return mesh;
}

<*
 Build a seamless watertight 2-manifold full humanoid character mesh grounded at `y = 0` with welded
 3D facial topology, optional 3D eyeballs, articulated 5-finger hands, anatomical feet, UV weights, and region tags.

 @param params : "Body and facial morph, pose, and subdivision parameters"
 @param [&inout] allocator : "Owner allocator for the returned `PolyMesh`"

 @return "Watertight 2-manifold full character `PolyMesh`"
 @return? INVALID_ANATOMY_ARGS
*>
fn PolyMesh? build_humanoid_base(HumanoidBaseParams params = default_humanoid_base_params(), Allocator allocator = mem) => @pool()
{
	validate_humanoid_params(params)!;

	PolyMesh mesh;
	mesh.init(allocator);
	defer (catch err) mesh.free();

	SymMeshBuilder b;
	b.tinit(&mesh, true, 1024);
	emit_humanoid_sym(&b, params);
	mesh.set_smooth(68.0f);

	if (params.subdivs > 0)
	{
		PolyMesh sub = op_subsurf(&mesh, levels: params.subdivs, crease: false, allocator: allocator) ?? INVALID_ANATOMY_ARGS~!;
		mesh.free();
		op_ground(&sub, 0.0);
		return sub;
	}

	op_ground(&mesh, 0.0);
	return mesh;
}
