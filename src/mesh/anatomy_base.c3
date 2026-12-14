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

<* Facial style preset for `HeadBaseParams` and `HumanoidBaseParams`. *>
enum HeadStyle : char
{
	REALISTIC,
	STYLIZED,
	ANIME,
}

<* Whole-body stylized and realistic proportion presets for `HumanoidBaseParams`. *>
enum HumanoidArchetype : char
{
	ADULT,
	TEEN,
	JRPG,
	CHIBI,
	HEROIC,
	BRUTE,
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

<*
 Parse a `HeadStyle` name (case-insensitive: `"realistic"` / `"western"`, `"stylized"` / `"rpg"`, `"anime"` / `"jrpg"` / `"chibi"`).

 @param name : "Facial style identifier"

 @return "Parsed `HeadStyle`"
 @return? INVALID_ANATOMY_ARGS
*>
fn HeadStyle? parse_head_style(String name) => @pool()
{
	String lower = name.to_lower_tcopy();
	switch (lower)
	{
		case "realistic":
		case "western":   return REALISTIC;
		case "stylized":
		case "rpg":       return STYLIZED;
		case "anime":
		case "jrpg":
		case "chibi":     return ANIME;
		default:          return INVALID_ANATOMY_ARGS~;
	}
}

<*
 Parse a `HumanoidArchetype` name (case-insensitive: `"adult"` / `"default"` / `"realistic"`,
 `"teen"` / `"youth"`, `"jrpg"` / `"anime"`, `"chibi"`, `"heroic"`, `"brute"` / `"heavy"`).

 @param name : "Archetype identifier"

 @return "Parsed `HumanoidArchetype`"
 @return? INVALID_ANATOMY_ARGS
*>
fn HumanoidArchetype? parse_humanoid_archetype(String name) => @pool()
{
	String lower = name.to_lower_tcopy();
	switch (lower)
	{
		case "adult":
		case "default":
		case "realistic": return ADULT;
		case "teen":
		case "youth":     return TEEN;
		case "jrpg":
		case "anime":     return JRPG;
		case "chibi":     return CHIBI;
		case "heroic":    return HEROIC;
		case "brute":
		case "heavy":     return BRUTE;
		default:          return INVALID_ANATOMY_ARGS~;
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
	HeadStyle style;     // `REALISTIC` (default), `STYLIZED` (`anime >= 0.45`), or `ANIME` (`anime >= 1.0`)
	double head_w;       // skull/face width aspect multiplier (`0.5 .. 1.8`, default `1.0`)
	double head_h;       // skull/face vertical height aspect multiplier (`0.5 .. 1.8`, default `1.0`)
	double head_d;       // skull/face depth aspect multiplier (`0.5 .. 1.8`, default `1.0`)
	double anime;        // continuous stylized/JRPG facial blend (`0.0 .. 1.0`, default `0.0`)
	double eye_height;   // vertical palpebral aperture multiplier (`0.4 .. 2.4`, default `1.0`)
	double iris_size;    // 3D eyeball iris & pupil angular radius multiplier (`0.4 .. 2.2`, default `1.0`)
	double chin_taper;   // mandible/chin V-taper (`-1.0` square/broad .. `+1.0` delicate anime V-chin, default `0.0`)
	double eye_y;        // vertical orbital & eyeball offset (`-1.0 .. 1.0`, default `0.0`)
	double nose_y;       // vertical nasal bridge/tip/alar offset (`-1.0 .. 1.0`, default `0.0`)
	double mouth_y;      // vertical mouth/lip loop offset (`-1.0 .. 1.0`, default `0.0`)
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
	double torso_len;      // torso height proportion weight (`0.4 .. 2.0`, default `1.0`)
	double leg_len;        // leg height proportion weight (`0.4 .. 2.0`, default `1.0`)
	double arm_len;        // arm length multiplier (`0.4 .. 2.0`, default `1.0`)
	double neck_len;       // neck height multiplier (`0.3 .. 2.0`, default `1.0`)
	double spine_arch;     // S-curve spinal posture (`-0.5 .. 1.5`, default `0.35`)
	HumanoidArchetype archetype; // proportion preset tag (`ADULT` default)
	double hand_scale;     // bilateral 5-finger hand scale (`0.5 .. 2.2`, default `1.0`)
	double foot_scale;     // bilateral foot length/width/height scale (`0.5 .. 2.2`, default `1.0`)
	double wrist_thick;    // distal forearm/wrist girth multiplier (`0.5 .. 2.0`, default `1.0`)
	double ankle_thick;    // distal shin/ankle girth multiplier (`0.5 .. 2.0`, default `1.0`)
	double hip_spacing;    // bilateral thigh-root socket separation (`0.55 .. 1.45`, default `1.0`)
	double shoulder_slope; // acromion clavicle drop & deltoid shelf softening (`-0.5 .. 1.0`, default `0.0`)
	double muscle_tone;    // limb & torso muscular definition (`0.0` smooth clay .. `1.0` athletic peaks, default `0.35`)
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
		.style = REALISTIC,
		.head_w = 1.0,
		.head_h = 1.0,
		.head_d = 1.0,
		.anime = 0.0,
		.eye_height = 1.0,
		.iris_size = 1.0,
		.chin_taper = 0.0,
		.eye_y = 0.0,
		.nose_y = 0.0,
		.mouth_y = 0.0,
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
		.torso_len = 1.0,
		.leg_len = 1.0,
		.arm_len = 1.0,
		.neck_len = 1.0,
		.spine_arch = 0.35,
		.archetype = ADULT,
		.hand_scale = 1.0,
		.foot_scale = 1.0,
		.wrist_thick = 1.0,
		.ankle_thick = 1.0,
		.hip_spacing = 1.0,
		.shoulder_slope = 0.0,
		.muscle_tone = 0.35,
	};
}

<*
 Return `HumanoidBaseParams` initialized with full-body and facial proportions for `arch`.

 @param arch : "Target proportion archetype"

 @return "Preset `HumanoidBaseParams` for `arch`"
*>
fn HumanoidBaseParams humanoid_base_for_archetype(HumanoidArchetype arch)
{
	HumanoidBaseParams p = default_humanoid_base_params();
	p.archetype = arch;
	switch (arch)
	{
		case ADULT:
			return p;
		case TEEN:
			p.height = 1.65;
			p.head_scale = 1.14;
			p.head.style = STYLIZED;
			p.shoulder_w = 0.35;
			p.shoulder_slope = 0.22;
			p.waist_w = 0.24;
			p.hip_w = 0.28;
			p.hip_spacing = 0.88;
			p.hand_scale = 1.12;
			p.foot_scale = 1.10;
			p.muscle_tone = 0.22;
			return p;
		case JRPG:
			p.height = 1.56;
			p.head_scale = 1.36;
			p.head.style = ANIME;
			p.head.head_w = 1.04;
			p.head.head_h = 0.90;
			p.head.head_d = 0.86;
			p.head.chin_taper = 0.55;
			p.head.jaw_w = 0.90;
			p.head.eye_size = 1.42;
			p.head.eye_height = 1.35;
			p.head.iris_size = 1.30;
			p.head.eye_spacing = 1.10;
			p.head.mouth_y = -0.25;
			p.head.nose_y = -0.15;
			p.head.nose_len = 0.76;
			p.shoulder_w = 0.31;
			p.shoulder_slope = 0.38;
			p.waist_w = 0.225;
			p.hip_w = 0.255;
			p.hip_spacing = 0.80;
			p.torso_len = 0.88;
			p.leg_len = 0.94;
			p.arm_len = 0.95;
			p.hand_scale = 1.38;
			p.foot_scale = 1.34;
			p.wrist_thick = 1.24;
			p.ankle_thick = 1.22;
			p.muscle_tone = 0.10;
			return p;
		case CHIBI:
			p.height = 1.15;
			p.head_scale = 1.75;
			p.head.style = ANIME;
			p.head.head_w = 1.10;
			p.head.head_h = 0.88;
			p.head.head_d = 0.85;
			p.head.chin_taper = 0.60;
			p.head.eye_size = 1.55;
			p.head.eye_height = 1.45;
			p.head.iris_size = 1.40;
			p.shoulder_w = 0.23;
			p.shoulder_slope = 0.45;
			p.waist_w = 0.20;
			p.hip_w = 0.22;
			p.hip_spacing = 0.78;
			p.torso_len = 0.78;
			p.leg_len = 0.76;
			p.arm_len = 0.82;
			p.hand_scale = 1.48;
			p.foot_scale = 1.42;
			p.wrist_thick = 1.35;
			p.ankle_thick = 1.35;
			p.muscle_tone = 0.10;
			return p;
		case HEROIC:
			p.height = 1.88;
			p.head_scale = 0.96;
			p.head.style = STYLIZED;
			p.build = 0.65;
			p.shoulder_w = 0.48;
			p.waist_w = 0.29;
			p.hip_w = 0.33;
			p.limb_thick = 1.16;
			p.hand_scale = 1.18;
			p.foot_scale = 1.15;
			p.wrist_thick = 1.15;
			p.ankle_thick = 1.12;
			p.muscle_tone = 0.75;
			return p;
		case BRUTE:
			p.height = 1.95;
			p.head_scale = 0.88;
			p.head.style = STYLIZED;
			p.build = 0.90;
			p.heavy = 0.45;
			p.shoulder_w = 0.56;
			p.waist_w = 0.38;
			p.hip_w = 0.38;
			p.torso_len = 1.14;
			p.leg_len = 0.86;
			p.arm_len = 1.08;
			p.limb_thick = 1.35;
			p.hand_scale = 1.35;
			p.foot_scale = 1.25;
			p.wrist_thick = 1.30;
			p.ankle_thick = 1.25;
			p.muscle_tone = 0.95;
			return p;
	}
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
		|| !valid_range(p.nose_bridge, -2.0, 2.0)
		|| !valid_range(p.head_w, 0.4, 2.5)
		|| !valid_range(p.head_h, 0.4, 2.5)
		|| !valid_range(p.head_d, 0.4, 2.5)
		|| !valid_range(p.anime, 0.0, 1.0)
		|| !valid_range(p.eye_height, 0.3, 3.0)
		|| !valid_range(p.iris_size, 0.3, 3.0)
		|| !valid_range(p.chin_taper, -1.5, 1.5)
		|| !valid_range(p.eye_y, -1.5, 1.5)
		|| !valid_range(p.nose_y, -1.5, 1.5)
		|| !valid_range(p.mouth_y, -1.5, 1.5))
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
	if (!valid_range(p.torso_len, 0.3, 2.5)) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.leg_len, 0.3, 2.5)) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.arm_len, 0.3, 2.5)) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.neck_len, 0.2, 2.5)) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.spine_arch, -1.0, 2.0)) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.hand_scale, 0.3, 2.8)) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.foot_scale, 0.3, 2.8)) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.wrist_thick, 0.3, 2.5)) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.ankle_thick, 0.3, 2.5)) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.hip_spacing, 0.4, 1.8)) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.shoulder_slope, -0.8, 1.3)) return INVALID_ANATOMY_ARGS~;
	if (!valid_range(p.muscle_tone, 0.0, 1.0)) return INVALID_ANATOMY_ARGS~;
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

// Connect two matching rings whose vertices wind CCW looking along extrusion direction.
fn void SymMeshBuilder.bridge_ring(&self, uint[] a, uint[] b, float uv_weight, RegionId reg)
{
	sz n = a.len;
	for (sz i = 0; i < n; i++)
	{
		sz j = (i + 1) % n;
		self.add_quad(a[i], b[i], b[j], a[j], uv_weight, reg);
	}
}

// Connect two matching rings whose vertices wind CCW looking opposite to extrusion direction.
fn void SymMeshBuilder.bridge_ring_opp(&self, uint[] a, uint[] b, float uv_weight, RegionId reg)
{
	sz n = a.len;
	for (sz i = 0; i < n; i++)
	{
		sz j = (i + 1) % n;
		self.add_quad(a[i], a[j], b[j], b[i], uv_weight, reg);
	}
}

// Emit a single quad straddling X = 0 without mirroring.
fn void SymMeshBuilder.add_center_quad(&self, uint a, uint b, uint c, uint d, float uv_weight, RegionId reg)
{
	self.out.add_face({ a, b, c, d }, 0, INHERIT, 0.0f, uv_weight, reg);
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
// Returns the 12-vertex wrist collar ring `{ tw0[0..5], bw0[5..0] }` when `out_wrist != null`.
fn void emit_right_hand(
	SymMeshBuilder* b,
	HandBaseParams p,
	Mat4d xform,
	bool close_wrist,
	float uv_w,
	uint[12]* out_wrist,
	double wrist_ry_target = -1.0,
	double wrist_rz_target = -1.0) @local
{
	double s = p.scale;
	double th = p.thick;
	double fl = p.finger_len;
	double w0_y_scale = wrist_ry_target > 0.0 ? math::clamp(wrist_ry_target / (0.016 * s * th), 0.45, 2.4) : 1.0;
	double w0_z_scale = wrist_rz_target > 0.0 ? math::clamp(wrist_rz_target / (0.028 * s * th), 0.45, 2.4) : 1.0;
	double w1_y_scale = 0.45 * w0_y_scale + 0.55;
	double w1_z_scale = 0.45 * w0_z_scale + 0.55;

	RegionId r_wrist = b.out.intern_region("wrist");
	RegionId r_palm = b.out.intern_region("palm");
	RegionId r_thumb = b.out.intern_region("thumb");
	RegionId[4] r_fingers = {
		b.out.intern_region("index"),
		b.out.intern_region("middle"),
		b.out.intern_region("ring"),
		b.out.intern_region("pinky"),
	};

	// Ring W0 (x = 0.000): 12-vertex flat-oval wrist collar aligned at 15 + 30*k deg.
	uint[6] tw0;
	uint[6] bw0;
	for (sz i = 0; i < 6; i++)
	{
		double ka = kmath::deg_to_rad(15.0 + 30.0 * (double)i);
		double wz = 0.028 * s * th * w0_z_scale * math::cos(ka);
		double wy = 0.016 * s * th * w0_y_scale * math::sin(ka);
		tw0[i] = b.add_side(xform.mul_point({ 0.0,  wy, wz }));
		bw0[i] = b.add_side(xform.mul_point({ 0.0, -wy, wz }));
	}
	uint[12] ring_w0 = {
		tw0[0], tw0[1], tw0[2], tw0[3], tw0[4], tw0[5],
		bw0[5], bw0[4], bw0[3], bw0[2], bw0[1], bw0[0],
	};
	if (out_wrist != null) *out_wrist = ring_w0;
	if (close_wrist)
	{
		for (sz i = 0; i < 5; i++)
		{
			b.add_quad(tw0[i], tw0[i + 1], bw0[i + 1], bw0[i], uv_w, r_wrist);
		}
	}

	// Ring W1 (carpal heel / thumb base start): 6 top + 6 bottom with thenar/hypothenar heel start.
	double[6] w1_x = { 0.018 * s, 0.019 * s, 0.019 * s, 0.019 * s, 0.019 * s, 0.018 * s };
	double[6] w1_z = {
		 0.0320 * s * th * w1_z_scale,  0.0226 * s * th * w1_z_scale,  0.0078 * s * w1_z_scale,
		-0.0078 * s * w1_z_scale,      -0.0212 * s * th * w1_z_scale, -0.0290 * s * th * w1_z_scale,
	};
	double[6] w1_yt = {
		0.0048 * s * th * w1_y_scale, 0.0118 * s * th * w1_y_scale, 0.0156 * s * th * w1_y_scale,
		0.0152 * s * th * w1_y_scale, 0.0112 * s * th * w1_y_scale, 0.0046 * s * th * w1_y_scale,
	};
	double[6] w1_yb = {
		-0.0055 * s * th * w1_y_scale, -0.0150 * s * th * w1_y_scale, -0.0124 * s * th * w1_y_scale,
		-0.0124 * s * th * w1_y_scale, -0.0144 * s * th * w1_y_scale, -0.0052 * s * th * w1_y_scale,
	};
	uint[6] tw1;
	uint[6] bw1;
	for (sz i = 0; i < 6; i++)
	{
		tw1[i] = b.add_side(xform.mul_point({ w1_x[i], w1_yt[i], w1_z[i] }));
		bw1[i] = b.add_side(xform.mul_point({ w1_x[i], w1_yb[i], w1_z[i] }));
	}

	uint[12] ring_w1 = {
		tw1[0], tw1[1], tw1[2], tw1[3], tw1[4], tw1[5],
		bw1[5], bw1[4], bw1[3], bw1[2], bw1[1], bw1[0],
	};
	b.bridge_ring(ring_w0[..], ring_w1[..], uv_w, r_wrist);

	// Ring P1 (mid-palm / distal thumb socket): 6 top + 6 bottom (1-to-1 from W1) with sculpted
	// dorsal metacarpal arch, recessed palm hollow, thenar pad (+Z), and hypothenar pad (-Z).
	double[6] p1_x = { 0.046 * s, 0.054 * s, 0.056 * s, 0.055 * s, 0.052 * s, 0.049 * s };
	double[6] p1_z = { 0.042 * s, 0.025 * s, 0.008 * s, -0.009 * s, -0.025 * s, -0.038 * s };
	double[6] p1_yt = { 0.0095 * s * th, 0.0155 * s * th, 0.0172 * s * th, 0.0165 * s * th, 0.0142 * s * th, 0.0082 * s * th };
	double[6] p1_yb = { -0.0095 * s * th, -0.0205 * s * th, -0.0095 * s * th, -0.0098 * s * th, -0.0170 * s * th, -0.0088 * s * th };
	uint[6] tp1;
	uint[6] bp1;
	for (sz i = 0; i < 6; i++)
	{
		tp1[i] = b.add_side(xform.mul_point({ p1_x[i], p1_yt[i], p1_z[i] }));
		bp1[i] = b.add_side(xform.mul_point({ p1_x[i], p1_yb[i], p1_z[i] }));
	}

	for (sz i = 0; i < 5; i++)
	{
		b.add_quad(tw1[i], tp1[i], tp1[i + 1], tw1[i + 1], uv_w, r_palm);
		b.add_quad(bw1[i], bw1[i + 1], bp1[i + 1], bp1[i], uv_w, r_palm);
	}
	// Keep -Z side quad between W1 and P1; omit +Z side quad so the thumb attaches there seamlessly.
	b.add_quad(tw1[5], tp1[5], bp1[5], bw1[5], uv_w, r_palm);

	// Ring P2 (arched MCP knuckle ridge): 8 top + 8 bottom (expands 5 -> 7 across Z: 4 finger sockets + 3 webs).
	double[8] p2_x = { 0.087 * s, 0.085 * s, 0.091 * s, 0.089 * s, 0.087 * s, 0.084 * s, 0.079 * s, 0.076 * s };
	double[8] p2_z = { 0.041 * s, 0.0235 * s, 0.0175 * s, -0.0020 * s, -0.0080 * s, -0.0265 * s, -0.0320 * s, -0.0460 * s };
	double[8] p2_yt = { 0.0110 * s * th, 0.0138 * s * th, 0.0152 * s * th, 0.0156 * s * th, 0.0146 * s * th, 0.0128 * s * th, 0.0112 * s * th, 0.0080 * s * th };
	double[8] p2_yb = { -0.0102 * s * th, -0.0120 * s * th, -0.0130 * s * th, -0.0130 * s * th, -0.0122 * s * th, -0.0112 * s * th, -0.0100 * s * th, -0.0078 * s * th };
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
		xform.mul_point({ 0.072 * s, 0.0148 * s * th,  0.003 * s }),
		xform.mul_point({ 0.072 * s, 0.0145 * s * th, -0.006 * s }),
		false, uv_w, r_palm);
	b.add_quad(tp1[3], tp2[5], tp2[6], tp1[4], uv_w, r_palm);
	b.add_quad(tp1[4], tp2[6], tp2[7], tp1[5], uv_w, r_palm);

	b.add_quad(bp1[0], bp1[1], bp2[1], bp2[0], uv_w, r_palm);
	b.add_quad(bp1[1], bp1[2], bp2[2], bp2[1], uv_w, r_palm);
	emit_quad_1to3(
		b, bp1[2], bp1[3], { bp2[2], bp2[3], bp2[4], bp2[5] },
		xform.mul_point({ 0.072 * s, -0.0112 * s * th,  0.003 * s }),
		xform.mul_point({ 0.072 * s, -0.0112 * s * th, -0.006 * s }),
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
		{ 0.044, 0.029, 0.023 }, // middle (total 0.091 + 0.096 = 0.187m)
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

		// Extra stations refine knuckle creases, phalanx bellies, and the dorsal fingernail-bed bevel.
		double rem_prox = math::max(0.004 * s, l0 - 0.008 * s * fl);
		double[6] seg_step = {
			0.008 * s * fl,
			rem_prox * 0.50, rem_prox * 0.50,
			l1,
			l2 * 0.72, l2 * 0.28,
		};
		double[6] seg_pitch = {
			cum_pitch[0], cum_pitch[0], cum_pitch[0],
			cum_pitch[1], cum_pitch[2], cum_pitch[3],
		};
		double[6] seg_rz = { 1.02, 1.00, 0.98, 0.91, 0.87, 0.45 };
		double[6] seg_ry = { 1.02, 0.99, 0.96, 0.89, 0.78, 0.40 };
		double[6] seg_dorsal = { 0.0, 0.0, 0.0005, 0.0005, 0.0, 0.0 };
		double[6] seg_nail_top = { 1.0, 1.0, 1.0, 1.0, 0.78, 0.65 };
		double[6] seg_nail_z = { 1.0, 1.0, 1.0, 1.0, 0.92, 0.85 };
		double[6] seg_pad_bot = { 1.0, 1.0, 1.0, 1.0, 1.08, 1.14 };

		for (sz st = 0; st < 6; st++)
		{
			double cp = math::cos(seg_pitch[st]);
			double sp = math::sin(seg_pitch[st]);
			Vec3d fwd = dir_flat * cp - up_y * sp;
			Vec3d n_up = up_y * cp + dir_flat * sp;
			cursor += fwd * seg_step[st];

			Vec3d ring_center = cursor + n_up * (seg_dorsal[st] * s * th);
			double rsz = rz * seg_rz[st];
			double rsz_top = rsz * seg_nail_z[st];
			double rsy_top = ry * seg_ry[st] * seg_nail_top[st];
			double rsy_bot = ry * seg_ry[st] * seg_pad_bot[st];
			uint[4] cur_ring = {
				b.add_side(xform.mul_point(ring_center + n_up * rsy_top + side_z * rsz_top)),
				b.add_side(xform.mul_point(ring_center - n_up * rsy_bot + side_z * rsz)),
				b.add_side(xform.mul_point(ring_center - n_up * rsy_bot - side_z * rsz)),
				b.add_side(xform.mul_point(ring_center + n_up * rsy_top - side_z * rsz_top)),
			};
			b.bridge_ring_opp(prev_ring[..], cur_ring[..], uv_w, r_fingers[fi]);
			prev_ring = cur_ring;
		}
		b.add_quad(prev_ring[0], prev_ring[1], prev_ring[2], prev_ring[3], uv_w, r_fingers[fi]);
	}

	// Emit opposable Thumb out of the +Z palm socket between W1 and P1 (6 stations: CMC, shaft, MCP, IP, nail bed, tip).
	uint[4] thumb_prev = { tw1[0], bw1[0], bp1[0], tp1[0] };
	Vec3d th_cursor = { 0.5 * (w1_x[0] + p1_x[0]) + 0.004 * s, -0.002 * s * th, 0.5 * (w1_z[0] + p1_z[0]) + 0.002 * s };

	Vec3d th_base_dir = kmath::vec3d_safe_norm({ 0.66, -0.22, 0.72 });
	Vec3d flex_axis = kmath::vec3d_safe_norm({ 0.48, 0.76, -0.44 });
	double th_roll_full = kmath::deg_to_rad(28.0);

	double[6] th_steps = {
		0.009 * s * fl, 0.015 * s * fl, 0.016 * s * fl,
		0.015 * s * fl, 0.013 * s * fl, 0.007 * s * fl,
	};
	double[6] th_angles = {
		kmath::deg_to_rad(2.0 + 10.0 * p.thumb_curl),
		kmath::deg_to_rad(7.0 + 20.0 * p.thumb_curl),
		kmath::deg_to_rad(12.0 + 32.0 * p.thumb_curl),
		kmath::deg_to_rad(15.0 + 48.0 * p.thumb_curl),
		kmath::deg_to_rad(18.0 + 70.0 * p.thumb_curl),
		kmath::deg_to_rad(20.0 + 84.0 * p.thumb_curl),
	};
	double[6] th_roll_frac = { 0.22, 0.52, 0.78, 0.94, 1.0, 1.0 };
	double[6] th_rx = { 0.0138 * s * th, 0.0118 * s * th, 0.0106 * s * th, 0.0096 * s * th, 0.0084 * s * th, 0.0052 * s * th };
	double[6] th_ry = { 0.0110 * s * th, 0.0108 * s * th, 0.0100 * s * th, 0.0090 * s * th, 0.0076 * s * th, 0.0046 * s * th };
	double[6] th_nail_top = { 1.0, 1.0, 1.0, 1.0, 0.78, 0.66 };
	double[6] th_pad_bot = { 1.0, 1.0, 1.0, 1.0, 1.08, 1.12 };

	for (sz st = 0; st < 6; st++)
	{
		Vec3d fwd = rotate_about_axis(th_base_dir, flex_axis, th_angles[st]);
		Vec3d n_side0 = kmath::vec3d_safe_norm(((Vec3d){ 0.0, 1.0, 0.0 }).cross(fwd));
		Vec3d n_up0 = kmath::vec3d_safe_norm(fwd.cross(n_side0));
		Vec3d n_up = rotate_about_axis(n_up0, fwd, -th_roll_full * th_roll_frac[st]);
		Vec3d n_side = kmath::vec3d_safe_norm(n_up.cross(fwd));

		th_cursor += fwd * th_steps[st];
		double rx = th_rx[st];
		double rx_top = st >= 4 ? rx * 0.90 : rx;
		double ry_top = th_ry[st] * th_nail_top[st];
		double ry_bot = th_ry[st] * th_pad_bot[st];
		uint[4] cur_ring = {
			b.add_side(xform.mul_point(th_cursor + n_up * ry_top - n_side * rx_top)),
			b.add_side(xform.mul_point(th_cursor - n_up * ry_bot - n_side * rx)),
			b.add_side(xform.mul_point(th_cursor - n_up * ry_bot + n_side * rx)),
			b.add_side(xform.mul_point(th_cursor + n_up * ry_top + n_side * rx_top)),
		};
		b.bridge_ring_opp(thumb_prev[..], cur_ring[..], uv_w, r_thumb);
		thumb_prev = cur_ring;
	}
	b.add_quad(thumb_prev[0], thumb_prev[1], thumb_prev[2], thumb_prev[3], uv_w, r_thumb);
}

// Emit one all-quad 3D eyeball (mirrored symmetrically across X=0 by `b`) with concentric pupil/iris/sclera tags.
fn void emit_eyeballs_sym(
	SymMeshBuilder* b,
	Vec3d center_r,
	double r_eye,
	double iris_size,
	double eff_anime) @local
{
	RegionId r_pupil = b.out.intern_region("eye_pupil");
	RegionId r_iris = b.out.intern_region("eye_iris");
	RegionId r_sclera = b.out.intern_region("eye_sclera");

	double iris_mult = math::clamp(iris_size * (1.0 + 0.28 * eff_anime), 0.3, 2.8);
	double iris_out_deg = math::clamp(22.8 * iris_mult, 7.0, 47.0);
	double pupil_deg = math::clamp(9.5 * iris_mult, 2.5, iris_out_deg * 0.46);
	double iris_mid_deg = 0.5 * (pupil_deg + iris_out_deg);
	double inner_cap_step = pupil_deg * 0.758;

	// Build 16-sided polar ring helper.
	double[16] cos_t;
	double[16] sin_t;
	for (int k = 0; k < 16; k++)
	{
		double th = kmath::deg_to_rad(-135.0 + 22.5 * (double)k);
		cos_t[k] = math::cos(th);
		sin_t[k] = math::sin(th);
	}

	// Front 4x4 pupil cap (5x5 grid mapped inside 0..pupil_deg).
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
				double phi = kmath::deg_to_rad(pupil_deg);
				double sp = math::sin(phi);
				p_loc = { r_eye * sp * cos_t[pk], r_eye * sp * sin_t[pk], r_eye * math::cos(phi) };
			}
			else
			{
				double gx = (double)(ix - 2) * 0.5;
				double gy = (double)(iy - 2) * 0.5;
				double rad = math::sqrt(gx * gx + gy * gy);
				double phi = kmath::deg_to_rad(rad * inner_cap_step);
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

	double s0 = math::max(42.0, iris_out_deg + 10.0);
	double[6] s_frac = { 0.0, 0.205, 0.425, 0.661, 0.866, 1.0 };
	double[8] ring_degs = {
		iris_mid_deg, iris_out_deg,
		s0 + (169.0 - s0) * s_frac[0],
		s0 + (169.0 - s0) * s_frac[1],
		s0 + (169.0 - s0) * s_frac[2],
		s0 + (169.0 - s0) * s_frac[3],
		s0 + (169.0 - s0) * s_frac[4],
		169.0,
	};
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

fn double head_eff_anime(HeadBaseParams p) @local @inline
{
	double base = 0.0;
	switch (p.style)
	{
		case REALISTIC: base = 0.0;
		case STYLIZED:  base = 0.45;
		case ANIME:     base = 1.0;
	}
	return math::clamp(math::max(p.anime, base), 0.0, 1.0);
}

struct HeadEyeSpec @local
{
	Vec3d center;
	double r_ball;
	double r_shell;
	double rx_lid;
	double ry_up;
	double ry_dn;
	double eff_anime;
}

fn HeadEyeSpec compute_head_eye_spec(HeadBaseParams p) @local
{
	double eff_anime = head_eff_anime(p);
	double es = math::clamp(p.eye_size, 0.4, 2.0);
	double esp = math::clamp(p.eye_spacing, 0.65, 1.5);

	// Keep 3D eyeballs spherical while fitting cleanly inside aspect-scaled skulls.
	double fit_w = p.head_w < 1.0 ? p.head_w : 1.0 + 0.35 * (p.head_w - 1.0);
	double fit_h = p.head_h < 1.0 ? 0.25 + 0.75 * p.head_h : 1.0 + 0.35 * (p.head_h - 1.0);
	double fit_d = p.head_d < 1.0 ? 0.30 + 0.70 * p.head_d : 1.0 + 0.25 * (p.head_d - 1.0);
	double r_ball = 0.0152 * es * math::min(fit_w, math::min(fit_h, fit_d));

	double cx = math::max(0.0325 * esp * p.head_w, 0.0135 * p.head_w + r_ball * 1.21);
	// Recede large eyeballs slightly deeper into the orbit to prevent lower-cheek or brow clipping.
	double cz = (0.0725 - 0.0065 * p.eye_depth - 0.0030 * eff_anime) * p.head_d - math::max(0.0, r_ball - 0.0152) * 0.45;

	double r_shell = r_ball * 1.125;
	double rx_lid = math::min(r_ball * 0.95, r_shell * 0.93);
	double eh_mult = p.eye_height * (1.0 + 0.52 * eff_anime);
	double ry_up = math::min(r_ball * 0.36 * eh_mult, r_shell * 0.87);
	double ry_dn = math::min(r_ball * 0.27 * eh_mult, r_shell * 0.81);

	double y_eye_raw = (0.0050 - 0.0040 * eff_anime + 0.0160 * p.eye_y) * p.head_h;
	double y7_off = math::max(ry_dn * 1.15, r_ball * 0.92) + 0.0050 * p.head_h;
	double y9_off = math::max(ry_up * 1.14, r_ball * 0.90) + 0.0050 * p.head_h;
	double brow_h = 0.0068 * (1.0 - 0.54 * eff_anime) * p.head_h * 1.02;
	double arch_10 = (0.0018 + 0.0016 * eff_anime) * p.head_h;
	double y_eye_max = (0.055 - 0.0105) * p.head_h - y9_off - brow_h - arch_10;
	double y_eye_min = (-0.028 - 0.0055 * eff_anime) * p.head_h + y7_off;
	double cy = y_eye_min <= y_eye_max
		? math::clamp(y_eye_raw, y_eye_min, y_eye_max)
		: 0.5 * (y_eye_min + y_eye_max);

	return {
		.center = { cx, cy, cz },
		.r_ball = r_ball,
		.r_shell = r_shell,
		.rx_lid = rx_lid,
		.ry_up = ry_up,
		.ry_dn = ry_dn,
		.eff_anime = eff_anime,
	};
}

// Compute unscaled (pre-`scale_eff`, post-`head_w/h/d`) half-head vertex position at `(r, c)` (`r = 0..13`, `c = 0..9`).
fn Vec3d head_grid_pos(
	HeadBaseParams p,
	HeadEyeSpec eye,
	int r,
	int c,
	double neck_drop_local) @local
{
	double eff = eye.eff_anime;
	double taper_raw = p.chin_taper >= 0.0
		? p.chin_taper + 0.35 * eff * (1.0 - 0.35 * p.chin_taper)
		: p.chin_taper;
	double taper = math::clamp(taper_raw, -1.2, 1.35);

	double jw = p.jaw_w;
	double ch = p.chin;
	double cb = p.cheekbones * (1.0 - 0.30 * eff);
	double br = p.brow * (p.brow > 0.0 ? 1.0 - 0.65 * eff : 1.0);
	double esp = p.eye_spacing;
	double ed = p.eye_depth;
	double nl = p.nose_len * (1.0 - 0.20 * eff);
	double nw = p.nose_w * (1.0 - 0.26 * eff);
	double nb = p.nose_bridge * (1.0 - 0.40 * eff);
	double mw = p.mouth_w * (1.0 - 0.14 * eff);
	double cr = p.cranium * (1.0 + 0.04 * eff);
	double nt = p.neck_thick;

	double hw = p.head_w;
	double hh = p.head_h;
	double hd = p.head_d;

	double x_eye = eye.center.x;
	double y_eye = eye.center.y;
	double y_eye_def = (0.0050 - 0.0040 * eff) * hh;
	double dy_eye_temple = y_eye - y_eye_def;
	double r_ball = eye.r_ball;
	double j_smooth = math::clamp(math::max(0.0, taper) * (1.0 + math::max(0.0, 1.05 - jw) * 1.4), 0.0, 1.2);
	double dy_nose = 0.0110 * p.nose_y;
	double dy_mouth = 0.0105 * p.mouth_y;

	double x_ear_f = 0.074 * hw;
	double x_ear_b = 0.076 * hw;

	double theta = (double)c * (math::PI / 9.0);
	double st = math::sin(theta);
	double ct = math::cos(theta);

	double[10] ys2_base = { -0.102, -0.102, -0.100, -0.097, -0.093, -0.088, -0.085, -0.083, -0.082, -0.082 };
	double y2_shift = 0.008 * eff;
	double y0_loc = (ys2_base[0] + y2_shift) * hh - neck_drop_local;

	switch (r)
	{
		case 0:
			double rx0 = 0.052 * nt;
			double rz0 = ct >= 0.0 ? 0.050 * nt : 0.056 * nt;
			return { c == 0 || c == 9 ? 0.0 : rx0 * st, y0_loc, -0.016 + rz0 * ct };
		case 1:
			double w1 = 0.5 + 0.5 * hw;
			double d1 = 0.5 + 0.5 * hd;
			double rx1 = 0.046 * nt * w1;
			double rz1 = (ct >= 0.0 ? 0.044 * nt : 0.050 * nt) * d1;
			double y2_c = (ys2_base[c] + y2_shift) * hh;
			double y1_c = y0_loc + (y2_c - y0_loc) * 0.52;
			return { c == 0 || c == 9 ? 0.0 : rx1 * st, y1_c, -0.015 * d1 + rz1 * ct };
		case 2:
			double j2 = math::clamp(1.0 - 0.14 * taper, 0.72, 1.25);
			double[10] xs2 = { 0.0, 0.015 * nt * j2, 0.028 * nt * j2, 0.038 * nt * j2, 0.044 * nt, 0.046 * nt, 0.044 * nt, 0.036 * nt, 0.020 * nt, 0.0 };
			double[10] zs2 = { 0.034 * nt, 0.032 * nt, 0.026 * nt, 0.016 * nt, 0.000, -0.018, -0.038, -0.054 * nt, -0.068 * nt, -0.074 * nt };
			return { xs2[c] * hw, (ys2_base[c] + y2_shift) * hh, zs2[c] * hd };
		case 3:
			double t3_1 = math::clamp(1.0 - 0.34 * taper, 0.45, 1.45);
			double t3_2 = math::clamp(1.0 - 0.30 * taper, 0.48, 1.45);
			double t3_3 = math::clamp(1.0 - 0.25 * taper, 0.52, 1.42);
			double t3_4 = math::clamp(1.0 - 0.18 * taper, 0.62, 1.38);
			double t3_5 = math::clamp(1.0 - 0.08 * taper, 0.80, 1.15);
			double[10] xs3 = { 0.0, 0.015 * jw * t3_1, 0.029 * jw * t3_2, math::max(0.020, 0.042 * jw * t3_3 - 0.0015 * j_smooth), 0.055 * jw * t3_4, 0.058 * t3_5, 0.054 * cr, 0.046 * cr, 0.026 * cr, 0.0 };
			double[10] ys3 = {
				-0.100 - 0.005 * ch + 0.0075 * eff,
				-0.099 - 0.005 * ch + 0.0075 * eff,
				-0.095 - 0.004 * ch + 0.0080 * eff + 0.003 * taper + 0.0012 * j_smooth,
				-0.089 + 0.0080 * eff + 0.0055 * taper,
				-0.078 + 0.0070 * eff + 0.0070 * taper,
				-0.069 + 0.0050 * eff, -0.064, -0.060, -0.057, -0.056,
			};
			double[10] zs3 = {
				0.077 + 0.008 * ch + 0.003 * taper - 0.004 * eff,
				0.073 + 0.007 * ch - 0.003 * eff,
				0.065 + 0.005 * ch - 0.004 * taper - 0.002 * eff,
				0.050 - 0.004 * taper - 0.0045 * j_smooth,
				0.014, -0.018, -0.042, -0.066 * cr, -0.084 * cr, -0.092 * cr,
			};
			return { xs3[c] * hw, ys3[c] * hh, zs3[c] * hd };
		case 4:
			double t4_1 = math::clamp(1.0 - 0.28 * taper, 0.52, 1.40);
			double t4_2 = math::clamp(1.0 - 0.26 * taper, 0.54, 1.40);
			double t4_3 = math::clamp(1.0 - 0.21 * taper, 0.58, 1.38);
			double t4_4 = math::clamp(1.0 - 0.14 * taper, 0.66, 1.34);
			double[10] xs4 = { 0.0, 0.017 * jw * t4_1, 0.033 * jw * t4_2, math::max(0.024, 0.047 * jw * t4_3 - 0.0015 * j_smooth), 0.063 * jw * t4_4, 0.065, 0.062 * cr, 0.054 * cr, 0.030 * cr, 0.0 };
			double[10] ys4 = {
				-0.088 - 0.005 * ch + 0.0050 * eff,
				-0.086 - 0.005 * ch + 0.0050 * eff,
				-0.082 - 0.003 * ch + 0.0055 * eff + 0.002 * taper + 0.0010 * j_smooth,
				-0.076 + 0.0065 * eff + 0.0045 * taper,
				-0.064 + 0.0055 * eff + 0.0050 * taper,
				-0.054 + 0.0040 * eff, -0.046, -0.041, -0.038, -0.036,
			};
			double[10] zs4 = {
				0.091 + 0.010 * ch + 0.002 * taper - 0.006 * eff,
				0.088 + 0.009 * ch - 0.005 * eff,
				0.078 + 0.006 * ch - 0.004 * taper - 0.003 * eff,
				0.062 - 0.004 * taper - 0.0040 * j_smooth,
				0.018, -0.016, -0.046, -0.074 * cr, -0.094 * cr, -0.102 * cr,
			};
			return { xs4[c] * hw, ys4[c] * hh, zs4[c] * hd };
		case 5:
			double xm1 = 0.0115 * mw * hw;
			double xm2 = math::min(0.036 * hw, 0.0235 * mw * hw);
			double t5_3 = math::clamp(1.0 - 0.10 * taper, 0.72, 1.25);
			double t5_4 = math::clamp(1.0 - 0.08 * taper, 0.75, 1.22);
			double x3_5 = math::max(0.044 * jw * t5_3 * hw, xm2 + 0.012 * hw);
			double[10] xs5 = { 0.0, xm1, xm2, x3_5, 0.066 * jw * t5_4 * hw, 0.072 * hw, 0.071 * cr * hw, 0.062 * cr * hw, 0.034 * cr * hw, 0.0 };
			double[10] ys5 = {
				-0.065 - 0.0035 * eff + dy_mouth, -0.064 - 0.0035 * eff + dy_mouth, -0.061 - 0.0030 * eff + dy_mouth * 0.85,
				-0.056 + 0.0010 * eff + dy_mouth * 0.45, -0.050 + 0.0030 * eff, -0.042 + 0.0020 * eff,
				-0.035, -0.030, -0.026, -0.024,
			};
			double[10] zs5 = {
				0.089 + 0.004 * ch, 0.087 + 0.003 * ch, 0.082 + 0.004 * eff,
				0.071 + 0.005 * eff, 0.030, -0.010, -0.044, -0.078 * cr, -0.100 * cr, -0.108 * cr,
			};
			return { xs5[c], ys5[c] * hh, zs5[c] * hd };
		case 6:
			double xs6_1 = 0.0078 * nw * hw;
			double xs6_2 = math::max(0.0170 * nw * hw, math::min(0.036 * hw, 0.023 * mw * hw));
			double xs6_3 = math::max((0.043 + 0.005 * cb) * hw, xs6_2 + 0.012 * hw);
			double[10] xs6 = { 0.0, xs6_1, xs6_2, xs6_3, (0.066 + 0.009 * cb) * hw, x_ear_f, x_ear_b, 0.068 * cr * hw, 0.038 * cr * hw, 0.0 };
			double[10] ys6 = {
				-0.027 - 0.0055 * eff + 0.50 * dy_mouth + 0.55 * dy_nose,
				-0.026 - 0.0055 * eff + 0.45 * dy_mouth + 0.55 * dy_nose,
				-0.025 - 0.0040 * eff + 0.40 * dy_mouth + 0.30 * dy_nose,
				-0.024 - 0.0015 * eff + 0.25 * dy_eye_temple / hh,
				-0.023 + 0.25 * dy_eye_temple / hh, -0.023, -0.023, -0.016, -0.010, -0.007,
			};
			double[10] zs6 = {
				0.095 + 0.003 * nl, 0.092, 0.086 + 0.004 * eff, 0.079 + 0.007 * cb + 0.006 * eff,
				0.047 + 0.006 * cb + 0.004 * eff, 0.008, -0.020, -0.072 * cr, -0.102 * cr, -0.112 * cr,
			};
			return { xs6[c], ys6[c] * hh, zs6[c] * hd };
		case 7:
			double x7_2 = math::max(0.0160 * nw * hw, math::min(0.0170 * esp * hw, x_eye - r_ball * 1.18));
			double x7_4 = math::max((0.056 * esp + 0.005 * cb) * hw, x_eye + r_ball * 1.24);
			double y7_eye = y_eye - math::max(eye.ry_dn * 1.15, r_ball * 0.92) - 0.005 * hh;
			double[10] xs7 = { 0.0, 0.0086 * nw * hw, x7_2, x_eye, x7_4, x_ear_f + 0.001 * hw, x_ear_b + 0.002 * hw, 0.071 * cr * hw, 0.040 * cr * hw, 0.0 };
			double[10] ys7 = {
				(-0.016 - 0.0035 * eff + dy_nose) * hh, (-0.017 - 0.0035 * eff + dy_nose) * hh,
				y7_eye + 0.002 * hh, y7_eye, y7_eye + 0.002 * hh,
				-0.003 * hh + 0.30 * dy_eye_temple, -0.003 * hh, 0.003 * hh, 0.008 * hh, 0.010 * hh,
			};
			double[10] zs7 = {
				(0.102 + 0.014 * nl) * hd, (0.096 + 0.009 * nl) * hd,
				(0.088 + 0.002 * nl) * hd,
				math::max((0.081 + 0.006 * cb) * hd, eye.center.z + r_ball * 0.72),
				math::max((0.068 + 0.007 * cb) * hd, eye.center.z + r_ball * 0.45),
				0.008 * hd, -0.022 * hd, -0.072 * cr * hd, -0.104 * cr * hd, -0.114 * cr * hd,
			};
			return { xs7[c], ys7[c], zs7[c] };
		case 8:
			double x8_2 = math::max(0.0115 * hw, math::min(0.0155 * esp * hw, x_eye - r_ball * 1.18));
			double x8_4 = math::max(0.055 * esp * hw, x_eye + r_ball * 1.24);
			double x8_5 = math::max(x_ear_f + 0.002 * hw, x8_4 + 0.008 * hw);
			double[10] xs8 = { 0.0, 0.0068 * nw * hw, x8_2, x_eye, x8_4, x8_5, x_ear_b + 0.002 * hw, 0.073 * cr * hw, 0.041 * cr * hw, 0.0 };
			double[10] ys8 = {
				(0.0055 - 0.0020 * eff + 0.70 * dy_nose) * hh,
				(0.0050 - 0.0020 * eff + 0.70 * dy_nose) * hh,
				y_eye, y_eye, y_eye + 0.001 * hh,
				0.014 * hh + 0.35 * dy_eye_temple, 0.014 * hh, 0.020 * hh, 0.024 * hh, 0.025 * hh,
			};
			double[10] zs8 = {
				(0.095 + 0.007 * nl + 0.006 * nb) * hd, (0.087 + 0.003 * nl + 0.003 * nb) * hd,
				(0.083 - 0.004 * ed) * hd, eye.center.z, (0.068 - 0.004 * ed) * hd,
				0.008 * hd, -0.024 * hd, -0.072 * cr * hd, -0.104 * cr * hd, -0.114 * cr * hd,
			};
			return { xs8[c], ys8[c], zs8[c] };
		case 9:
			double x9_2 = math::max(0.013 * hw, math::min(0.0175 * esp * hw, x_eye - r_ball * 1.08));
			double x9_4 = math::max(0.054 * esp * hw, x_eye + r_ball * 1.22);
			double y9_eye = y_eye + math::max(eye.ry_up * 1.14, r_ball * 0.90) + 0.0050 * hh;
			double arch_mid = (0.0018 + 0.0016 * eff) * hh;
			double[10] xs9 = { 0.0, 0.0095 * hw, x9_2, x_eye, x9_4, math::max(0.072 * cr * hw, x9_4 + 0.006 * hw), 0.075 * cr * hw, 0.071 * cr * hw, 0.040 * cr * hw, 0.0 };
			double[10] ys9 = {
				0.5 * ((0.0215 + 0.35 * dy_nose) * hh + 0.55 * dy_eye_temple) + 0.5 * (y9_eye - 0.002 * hh),
				0.5 * ((0.0225 + 0.35 * dy_nose) * hh + 0.55 * dy_eye_temple) + 0.5 * (y9_eye - 0.001 * hh),
				y9_eye - 0.0008 * hh,
				y9_eye + 0.0014 * hh + arch_mid,
				y9_eye - 0.0016 * hh,
				0.028 * hh + 0.45 * dy_eye_temple, 0.031 * hh, 0.036 * hh, 0.040 * hh, 0.042 * hh,
			};
			double[10] zs9 = {
				(0.096 + 0.007 * br) * hd, (0.095 + 0.007 * br) * hd, (0.093 + 0.006 * br) * hd,
				(0.091 + 0.006 * br) * hd, (0.078 + 0.004 * br) * hd,
				0.024 * hd, -0.022 * hd, -0.070 * cr * hd, -0.100 * cr * hd, -0.109 * cr * hd,
			};
			return { xs9[c], ys9[c], zs9[c] };
		case 10:
			// Slim arched eyebrow strip tapering softly toward medial/lateral ends over c=2..3.
			double x10_2 = math::max(0.014 * hw, math::min(0.0185 * esp * hw, x_eye - r_ball * 1.02));
			double x10_4 = math::max(0.054 * esp * hw, x_eye + r_ball * 1.18);
			double y9_ref = y_eye + math::max(eye.ry_up * 1.14, r_ball * 0.90) + 0.0050 * hh;
			double brow_h = 0.0068 * (1.0 - 0.54 * eff) * hh;
			double arch_10 = (0.0018 + 0.0016 * eff) * hh;
			double[10] xs10 = { 0.0, 0.011 * hw, x10_2, x_eye, x10_4, math::max(0.070 * cr * hw, x10_4 + 0.005 * hw), 0.073 * cr * hw, 0.068 * cr * hw, 0.039 * cr * hw, 0.0 };
			double[10] ys10 = {
				0.5 * ((0.0315 + 0.25 * dy_nose) * hh + 0.45 * dy_eye_temple) + 0.5 * (y9_ref - 0.002 * hh + brow_h * 0.90),
				0.5 * ((0.0325 + 0.25 * dy_nose) * hh + 0.45 * dy_eye_temple) + 0.5 * (y9_ref - 0.001 * hh + brow_h * 0.90),
				y9_ref - 0.0008 * hh + brow_h * 0.90,
				y9_ref + 0.0014 * hh + arch_10 + brow_h * 1.02,
				y9_ref - 0.0016 * hh + brow_h * 0.85,
				0.037 * hh + 0.35 * dy_eye_temple, 0.040 * hh, 0.044 * hh, 0.048 * hh, 0.049 * hh,
			};
			double[10] zs10 = {
				(0.094 + 0.005 * br) * hd, (0.093 + 0.005 * br) * hd, (0.091 + 0.005 * br) * hd,
				(0.088 + 0.004 * br) * hd, (0.075 + 0.003 * br) * hd,
				0.022 * hd, -0.022 * hd, -0.068 * cr * hd, -0.098 * cr * hd, -0.107 * cr * hd,
			};
			return { xs10[c], ys10[c], zs10[c] };
		case 11:
			// Mid-forehead hairline with classic Loomis width taper (never bulbous).
			double[10] xs11 = { 0.0, 0.014 * cr, 0.027 * cr, 0.043 * cr, 0.059 * cr, 0.069 * cr, 0.071 * cr, 0.064 * cr, 0.036 * cr, 0.0 };
			double[10] ys11 = { 0.055, 0.055, 0.055, 0.056, 0.056, 0.057, 0.059, 0.062, 0.064, 0.065 };
			double[10] zs11 = { 0.087, 0.085, 0.081, 0.073, 0.058, 0.020, -0.022, -0.065 * cr, -0.092 * cr, -0.101 * cr };
			return { xs11[c] * hw, ys11[c] * hh, zs11[c] * hd };
		case 12:
			double rx12 = 0.056 * cr * hw;
			double rz12 = (ct >= 0.0 ? 0.066 * cr : 0.076 * cr) * hd;
			return { c == 0 || c == 9 ? 0.0 : rx12 * st, 0.081 * hh, -0.006 * hd + rz12 * ct };
		case 13:
		default:
			double rx13 = 0.032 * cr * hw;
			double rz13 = (ct >= 0.0 ? 0.035 * cr : 0.043 * cr) * hd;
			return { c == 0 || c == 9 ? 0.0 : rx13 * st, 0.097 * hh, -0.006 * hd + rz13 * ct };
	}
}

// Feature-aligned head topology: a 10-column neck (welds to the torso collar), a 12-column
// face grid, explicit 10-segment eye and 8-segment ear loops, and an 18-vertex mouth loop.
<* Vertices across one half of a coarse neck ring. *>
const int HEAD_NECK_COLS = 10;

<* Vertices across one half of a fine facial grid row. *>
const int HEAD_FINE_COLS = 12;

<* Number of rows in the legacy 14-row head control cage. *>
const int HEAD_OLD_ROWS = 14;

<* Number of coarse rings in the welded neck section. *>
const int HEAD_NECK_ROWS = 3;

<* Number of fine rings in the face and forehead section; the crown transition closes the skull. *>
const int HEAD_FINE_ROWS = 12;

<* Coarse neck ring levels in old control-row units. *>
const double[HEAD_NECK_ROWS] HEAD_NECK_ROW_CTRL @local = {
	0.0, 1.0, 2.0,
};

<* Fine facial row levels in old control-row units, aligned to brow, eye, nose, lip, and jaw features. *>
const double[HEAD_FINE_ROWS] HEAD_FINE_ROW_CTRL @local = {
	2.30, 3.45, 4.75, 5.85,
	6.15, 6.65, 7.15, 7.70, 8.25, 9.00,
	9.65, 10.80,
};

<* Fine facial column levels in old control-column units; central intervals split 1-to-3 for philtrum, nose, and lips. *>
const double[HEAD_FINE_COLS] HEAD_FINE_COL_CTRL @local = {
	0.0, 0.3333333333333333, 0.6666666666666666, 1.0,
	2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0,
};

<* Fine column index corresponding to each legacy 10-column ring vertex. *>
const int[HEAD_NECK_COLS] HEAD_OLD_COL_TO_FINE @local = {
	0, 3, 4, 5, 6, 7, 8, 9, 10, 11,
};

// Patch cell spans in fine-grid indices. Mouth spans one tall row so the lip loop stays dense.
const int HEAD_MOUTH_ROW = 2;
const int HEAD_MOUTH_COLS = 4;
const int HEAD_NOSTRIL_ROW = 4;
const int HEAD_NOSTRIL_COL = 2;
const int HEAD_EYE_ROW = 6;
const int HEAD_EYE_COL = 4;
const int HEAD_EYE_ROWS = 3;
const int HEAD_EYE_COLS = 2;
const int HEAD_EAR_ROW = 4;
const int HEAD_EAR_COL = 7;
const int HEAD_EAR_ROWS = 3;
const int HEAD_EAR_COLS = 1;
const int HEAD_BROW_ROW = 9;

<* Legacy 14x10 control cage sampled to place the higher-resolution head grid. *>
struct HeadControlGrid @local
{
	Vec3d[HEAD_NECK_COLS][HEAD_OLD_ROWS] pt;
}

<* Face tags interned once per head build. *>
struct HeadRegionSet @local
{
	RegionId neck;
	RegionId face;
	RegionId brows;
	RegionId scalp;
	RegionId nose;
	RegionId lips;
	RegionId lids;
	RegionId ears;
}

// One-dimensional Catmull-Rom interpolation over uniformly spaced control values.
fn double head_catmull_rom(double p0, double p1, double p2, double p3, double t) @local @inline
{
	double t2 = t * t;
	double t3 = t2 * t;
	return 0.5 * (2.0 * p1 + (-p0 + p2) * t
		+ (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2
		+ (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3);
}

// Reflect phantom columns across the front/back centerlines so interpolation keeps a zero
// transverse derivative at X = 0 instead of pinching into a center seam.
fn Vec3d head_ctrl_col_pt(HeadControlGrid* ctrl, int ri, int ci) @local @inline
{
	int col = ci;
	bool mirrored = false;
	if (col < 0)
	{
		col = -col;
		mirrored = true;
	}
	else if (col >= HEAD_NECK_COLS)
	{
		col = 2 * (HEAD_NECK_COLS - 1) - col;
		mirrored = true;
	}
	Vec3d p = ctrl.pt[ri][col];
	if (mirrored) p.x = -p.x;
	return p;
}

// Sample the legacy head control cage at fractional `(row, col)` in old-grid units.
fn Vec3d head_ctrl_sample(HeadControlGrid* ctrl, double rf, double cf) @local
{
	double rc = math::clamp(rf, 0.0, (double)(HEAD_OLD_ROWS - 1));
	int r0 = (int)math::floor(rc);
	if (r0 > HEAD_OLD_ROWS - 2) r0 = HEAD_OLD_ROWS - 2;
	double tr = rc - (double)r0;

	double cc = math::clamp(cf, 0.0, (double)(HEAD_NECK_COLS - 1));
	int c0 = (int)math::floor(cc);
	if (c0 > HEAD_NECK_COLS - 2) c0 = HEAD_NECK_COLS - 2;
	double tc = cc - (double)c0;

	int[4] ci = { c0 - 1, c0, c0 + 1, c0 + 2 };
	Vec3d[4] row_val;
	for (int i = 0; i < 4; i++)
	{
		int ri_raw = r0 - 1 + i;
		int ri = ri_raw < 0 ? 0 : (ri_raw >= HEAD_OLD_ROWS ? HEAD_OLD_ROWS - 1 : ri_raw);
		Vec3d p0 = head_ctrl_col_pt(ctrl, ri, ci[0]);
		Vec3d p1 = head_ctrl_col_pt(ctrl, ri, ci[1]);
		Vec3d p2 = head_ctrl_col_pt(ctrl, ri, ci[2]);
		Vec3d p3 = head_ctrl_col_pt(ctrl, ri, ci[3]);
		row_val[i] = {
			head_catmull_rom(p0.x, p1.x, p2.x, p3.x, tc),
			head_catmull_rom(p0.y, p1.y, p2.y, p3.y, tc),
			head_catmull_rom(p0.z, p1.z, p2.z, p3.z, tc),
		};
	}
	return {
		head_catmull_rom(row_val[0].x, row_val[1].x, row_val[2].x, row_val[3].x, tr),
		head_catmull_rom(row_val[0].y, row_val[1].y, row_val[2].y, row_val[3].y, tr),
		head_catmull_rom(row_val[0].z, row_val[1].z, row_val[2].z, row_val[3].z, tr),
	};
}

fn Vec3d head_lerp(Vec3d a, Vec3d b, double t) @local @inline
{
	return a + (b - a) * t;
}

// Add nasal bridge, tip, alar wing, and alar crease volumes on top of the interpolated base.
fn void shape_head_nose_fine(Vec3d* lp, HeadBaseParams p, HeadEyeSpec eye, double r_ctrl, double c_ctrl) @local
{
	if (r_ctrl < 5.5 || r_ctrl > 8.7 || c_ctrl > 4.6) return;

	double eff = eye.eff_anime;
	double hw = p.head_w;
	double hh = p.head_h;
	double hd = p.head_d;
	double nl = p.nose_len * (1.0 - 0.20 * eff);
	double nw = p.nose_w * (1.0 - 0.26 * eff);
	double nb = p.nose_bridge * (1.0 - 0.40 * eff);
	double dy_nose = 0.0110 * p.nose_y;
	double y_tip = (-0.0160 + dy_nose) * hh;
	double y_ala = (-0.0240 + dy_nose) * hh;

	// Dorsal ridge: narrow forward crest between glabella and tip.
	if (r_ctrl >= 6.45 && r_ctrl <= 8.45 && c_ctrl <= 2.4)
	{
		double rw = math::sin(math::clamp((r_ctrl - 6.45) / 2.0, 0.0, 1.0) * math::PI);
		double lx = lp.x / math::max(1e-5, 0.0070 * nw * hw);
		double lat = math::exp(-lx * lx);
		lp.z += (0.0016 * nl + 0.0026 * nb) * hd * rw * lat;
	}

	// Rounded tip bulb with a slight downward droop.
	if (r_ctrl >= 5.8 && r_ctrl <= 7.9)
	{
		double tx = lp.x / math::max(1e-5, 0.0070 * nw * hw);
		double ty = (lp.y - y_tip) / math::max(1e-5, 0.0082 * hh);
		double wt = math::exp(-tx * tx - ty * ty);
		lp.z += 0.0022 * nl * hd * wt;
		lp.y -= 0.0005 * nl * hh * wt;
	}

	// Flared alar wings and a crease just lateral to them.
	if (r_ctrl >= 5.55 && r_ctrl <= 7.25)
	{
		double ax = (lp.x - 0.0135 * nw * hw) / math::max(1e-5, 0.0060 * nw * hw);
		double ay = (lp.y - y_ala) / math::max(1e-5, 0.0068 * hh);
		double wa = math::exp(-ax * ax - ay * ay);
		lp.x += 0.0016 * nw * hw * wa;
		lp.z += 0.0012 * nw * hd * wa;

		double cx = (lp.x - 0.0235 * nw * hw) / math::max(1e-5, 0.0050 * hw);
		double wc = math::exp(-cx * cx - ay * ay);
		lp.z -= 0.0012 * hd * wc;
	}

	// Columella/underside gathers the central base below the tip.
	if (r_ctrl >= 5.65 && r_ctrl <= 6.45 && c_ctrl <= 1.2)
	{
		double ux = lp.x / math::max(1e-5, 0.0045 * nw * hw);
		double uy = (lp.y - (-0.0265 + dy_nose) * hh) / math::max(1e-5, 0.0045 * hh);
		double wu = math::exp(-ux * ux - uy * uy);
		lp.y -= 0.0007 * hh * wu;
	}
}

// Define supraorbital brow ridge, zygomatic plane, cheek hollow, jaw angle, and chin relief.
fn void shape_head_brow_cheek_jaw_fine(Vec3d* lp, HeadBaseParams p, HeadEyeSpec eye, double r_ctrl, double c_ctrl) @local
{
	double eff = eye.eff_anime;
	double hw = p.head_w;
	double hh = p.head_h;
	double hd = p.head_d;
	double br = p.brow * (p.brow > 0.0 ? 1.0 - 0.65 * eff : 1.0);
	double cb = p.cheekbones * (1.0 - 0.30 * eff);
	double ch = p.chin;

	if (r_ctrl >= 8.3 && r_ctrl <= 10.5 && c_ctrl >= 0.6 && c_ctrl <= 4.8)
	{
		double dx = lp.x - eye.center.x;
		double dy = lp.y - eye.center.y;
		double wx = math::exp(-(dx / math::max(1e-5, 0.019 * hw)) * (dx / math::max(1e-5, 0.019 * hw)));
		double wy = math::exp(-((dy - eye.r_ball * 1.45) / math::max(1e-5, 0.0085 * hh))
			* ((dy - eye.r_ball * 1.45) / math::max(1e-5, 0.0085 * hh)));
		lp.z += 0.0015 * br * hd * wx * wy;
	}

	// Zygomatic prominence and submalar hollow create a readable cheekbone plane.
	double y_cheek = -0.0180 * hh;
	double x_cheek = 0.0500 * hw;
	double cbx = (lp.x - x_cheek) / math::max(1e-5, 0.0135 * hw);
	double cby = (lp.y - y_cheek) / math::max(1e-5, 0.0110 * hh);
	double wcb = math::exp(-cbx * cbx - cby * cby);
	lp.x += 0.0014 * (0.6 + cb) * hw * wcb;
	lp.z += 0.0010 * (0.6 + cb) * hd * wcb;

	double hx = (lp.x - 0.042 * hw) / math::max(1e-5, 0.010 * hw);
	double hy = (lp.y + 0.031 * hh) / math::max(1e-5, 0.008 * hh);
	double wh = math::exp(-hx * hx - hy * hy);
	lp.z -= 0.0006 * (0.8 + 0.3 * cb) * hd * wh;

	// Mandibular angle and mental protuberance.
	double jx = (lp.x - 0.052 * hw) / math::max(1e-5, 0.013 * hw);
	double jy = (lp.y + 0.066 * hh) / math::max(1e-5, 0.012 * hh);
	double wj = math::exp(-jx * jx - jy * jy);
	lp.x += 0.0009 * p.jaw_w * hw * wj;
	lp.z -= 0.0004 * hd * wj;

	double mx = lp.x / math::max(1e-5, 0.012 * hw);
	double my = (lp.y + 0.091 * hh) / math::max(1e-5, 0.007 * hh);
	double wm = math::exp(-mx * mx - my * my);
	lp.z += 0.0012 * (0.7 + 0.5 * ch) * hd * wm;
}

// Carve a shallow philtral groove and paired columns between the nose base and upper lip.
fn void shape_head_philtrum_fine(Vec3d* lp, HeadBaseParams p, double r_ctrl, double c_ctrl) @local
{
	if (r_ctrl < 5.55 || r_ctrl > 6.5 || c_ctrl > 2.4) return;
	double hw = p.head_w;
	double hd = p.head_d;
	double wrow = math::exp(-((r_ctrl - 5.95) / 0.38) * ((r_ctrl - 5.95) / 0.38));
	double gx = lp.x / math::max(1e-5, 0.0040 * hw);
	double rx = (lp.x - 0.0055 * hw) / math::max(1e-5, 0.0032 * hw);
	double wg = math::exp(-gx * gx);
	double wr = math::exp(-rx * rx);
	lp.z += (-0.0009 * wg + 0.0006 * wr) * wrow * hd;
}

// True when a grid vertex lies strictly inside one of the patched holes and is replaced by a patch.
fn bool head_fine_vertex_is_interior(int r, int c) @local @inline
{
	if (r >= HEAD_EYE_ROW + 1 && r <= HEAD_EYE_ROW + HEAD_EYE_ROWS - 1
		&& c >= HEAD_EYE_COL + 1 && c <= HEAD_EYE_COL + HEAD_EYE_COLS - 1) return true;
	if (r >= HEAD_EAR_ROW + 1 && r <= HEAD_EAR_ROW + HEAD_EAR_ROWS - 1
		&& c >= HEAD_EAR_COL + 1 && c <= HEAD_EAR_COL + HEAD_EAR_COLS - 1) return true;
	if (r == HEAD_NOSTRIL_ROW + 1 && c == HEAD_NOSTRIL_COL + 1) return true;
	return false;
}

// True when a base grid quad is removed and replaced by an explicit facial patch.
fn bool head_fine_quad_is_removed(int r, int c) @local @inline
{
	if (r == HEAD_MOUTH_ROW && c < HEAD_MOUTH_COLS) return true;
	if (r >= HEAD_NOSTRIL_ROW && r < HEAD_NOSTRIL_ROW + 2
		&& c >= HEAD_NOSTRIL_COL && c < HEAD_NOSTRIL_COL + 2) return true;
	if (r >= HEAD_EYE_ROW && r < HEAD_EYE_ROW + HEAD_EYE_ROWS
		&& c >= HEAD_EYE_COL && c < HEAD_EYE_COL + HEAD_EYE_COLS) return true;
	if (r >= HEAD_EAR_ROW && r < HEAD_EAR_ROW + HEAD_EAR_ROWS
		&& c >= HEAD_EAR_COL && c < HEAD_EAR_COL + HEAD_EAR_COLS) return true;
	return false;
}

// Semantic region for a fine-grid base quad. Brow tagging stays at exactly two quads per side
// so the existing Catmull-Clark brow counts remain 16 and 64.
fn RegionId head_fine_quad_region(HeadRegionSet rs, int r, int c) @local
{
	if (r == HEAD_BROW_ROW && (c == 4 || c == 5)) return rs.brows;
	if ((r == 3 && c <= 2)
		|| (r >= 4 && r <= 7 && c <= 3)) return rs.nose;

	double rm = 0.5 * (HEAD_FINE_ROW_CTRL[r] + HEAD_FINE_ROW_CTRL[r + 1]);
	double cm = 0.5 * (HEAD_FINE_COL_CTRL[c] + HEAD_FINE_COL_CTRL[c + 1]);
	// The cell just above the ear hole belongs to the temple/scalp, not the face mask.
	if (rm >= 10.9
		|| (rm >= 9.3 && cm >= 4.7)
		|| (r == HEAD_EAR_ROW + HEAD_EAR_ROWS && c == HEAD_EAR_COL)
		|| (rm >= 6.0 && cm >= 6.1)
		|| (rm >= 3.5 && cm >= 7.1)) return rs.scalp;
	return rs.face;
}

// Keep a front-facing skin or eyelid vertex outside the eyeball clearance sphere without moving x/y.
fn Vec3d push_outside_eye_sphere(Vec3d lp, HeadEyeSpec eye, double min_mult) @local
{
	Vec3d d = lp - eye.center;
	double clear = eye.r_ball * min_mult;
	if (d.dot(d) >= clear * clear) return lp;
	double dxy2 = d.x * d.x + d.y * d.y;
	if (dxy2 >= clear * clear) return lp;
	double need_z = math::sqrt(clear * clear - dxy2);
	lp.z = math::max(lp.z, eye.center.z + need_z);
	return lp;
}

// Bridge a 10-column coarse row to a 12-column fine row with all quads (intervals split 1-to-3).
fn void emit_head_band_coarse_to_fine(
	SymMeshBuilder* b,
	uint[HEAD_NECK_COLS] a,
	Vec3d[HEAD_NECK_COLS] a_pos,
	uint[HEAD_FINE_COLS] f,
	Vec3d[HEAD_FINE_COLS] f_pos,
	Vec3d origin,
	double s,
	float uv_w,
	RegionId reg) @local
{
	for (int k = 0; k < HEAD_NECK_COLS - 1; k++)
	{
		int p0 = HEAD_OLD_COL_TO_FINE[k];
		int p1 = HEAD_OLD_COL_TO_FINE[k + 1];
		if (p1 - p0 == 1)
		{
			b.add_quad(a[k], a[k + 1], f[p1], f[p0], uv_w, reg);
			continue;
		}
		Vec3d m1 = (a_pos[k] * (2.0 / 3.0) + a_pos[k + 1] * (1.0 / 3.0) + f_pos[p0 + 1]) * 0.5;
		Vec3d m2 = (a_pos[k] * (1.0 / 3.0) + a_pos[k + 1] * (2.0 / 3.0) + f_pos[p0 + 2]) * 0.5;
		uint m1_id = b.add_side(origin + m1 * s);
		uint m2_id = b.add_side(origin + m2 * s);
		b.add_quad(a[k], m1_id, f[p0 + 1], f[p0], uv_w, reg);
		b.add_quad(m1_id, m2_id, f[p0 + 2], f[p0 + 1], uv_w, reg);
		b.add_quad(m2_id, a[k + 1], f[p0 + 3], f[p0 + 2], uv_w, reg);
		b.add_quad(a[k], a[k + 1], m2_id, m1_id, uv_w, reg);
	}
}

// Bridge a 12-column fine row back down to a 10-column coarse crown ring with all quads.
fn void emit_head_band_fine_to_coarse(
	SymMeshBuilder* b,
	uint[HEAD_FINE_COLS] f,
	Vec3d[HEAD_FINE_COLS] f_pos,
	uint[HEAD_NECK_COLS] c,
	Vec3d[HEAD_NECK_COLS] c_pos,
	Vec3d origin,
	double s,
	float uv_w,
	RegionId reg) @local
{
	for (int k = 0; k < HEAD_NECK_COLS - 1; k++)
	{
		int p0 = HEAD_OLD_COL_TO_FINE[k];
		int p1 = HEAD_OLD_COL_TO_FINE[k + 1];
		if (p1 - p0 == 1)
		{
			b.add_quad(f[p0], f[p1], c[k + 1], c[k], uv_w, reg);
			continue;
		}
		Vec3d m1 = (f_pos[p0 + 1] + c_pos[k] * (2.0 / 3.0) + c_pos[k + 1] * (1.0 / 3.0)) * 0.5;
		Vec3d m2 = (f_pos[p0 + 2] + c_pos[k] * (1.0 / 3.0) + c_pos[k + 1] * (2.0 / 3.0)) * 0.5;
		uint m1_id = b.add_side(origin + m1 * s);
		uint m2_id = b.add_side(origin + m2 * s);
		b.add_quad(f[p0], f[p0 + 1], m1_id, c[k], uv_w, reg);
		b.add_quad(f[p0 + 1], f[p0 + 2], m2_id, m1_id, uv_w, reg);
		b.add_quad(f[p0 + 2], f[p0 + 3], c[k + 1], m2_id, uv_w, reg);
		b.add_quad(m1_id, m2_id, c[k + 1], c[k], uv_w, reg);
	}
}

// Connect two matching 10-vertex side loops with all quads.
fn void emit_ring10_band(SymMeshBuilder* b, uint[10] a, uint[10] c, float uv_w, RegionId reg) @local
{
	for (int k = 0; k < 10; k++)
	{
		int kn = (k + 1) % 10;
		b.add_quad(a[k], a[kn], c[kn], c[k], uv_w, reg);
	}
}

// Connect two matching 8-vertex side loops with all quads.
fn void emit_ring8_band(SymMeshBuilder* b, uint[8] a, uint[8] c, float uv_w, RegionId reg) @local
{
	for (int k = 0; k < 8; k++)
	{
		int kn = (k + 1) % 8;
		b.add_quad(a[k], a[kn], c[kn], c[k], uv_w, reg);
	}
}

fn Vec3d eye_dir_az_phi(double az, double phi) @local @inline
{
	double sp = math::sin(phi);
	return { sp * math::cos(az), sp * math::sin(az), math::cos(phi) };
}

struct HeadMouthFrame @local
{
	double x_corner;
	double y_mid;
	double z_center;
	double corner_back;
	double lo_ext;
	double up_ext;
	double corner_lo;
	double corner_hi;
	double cupid_lift;
	double cupid_dip;
	double lo_bulge;
	double up_bulge;
	double hh;
	double hd;
	double lip_full;
}

// Radial position on one of the concentric mouth loops (1 = vermilion border, 2 = lip crest,
// 3 = inner lip margin and closed seam).
fn Vec3d mouth_loop_pos(HeadMouthFrame f, int ring, int k) @local
{
	bool lower = k <= 4;
	double u = lower ? (double)k / 4.0 : (double)(9 - k) / 4.0;
	double s = math::sin(u * math::HALF_PI);
	double prof = math::pow(math::max(0.0, math::cos(u * math::HALF_PI)), 0.8);

	double x_scale = 0.86;
	double lo_scale = 0.18;
	double up_scale = 0.16;
	double corner_scale = 0.15;
	double crest_scale = 0.22;
	double z_extra = -0.0004 * f.hd;

	if (ring == 1)
	{
		x_scale = 0.94;
		lo_scale = 1.0;
		up_scale = 1.0;
		corner_scale = 1.0;
		crest_scale = 0.0;
		z_extra = 0.0004 * f.hd * f.lip_full;
	}
	else if (ring == 2)
	{
		x_scale = 0.90;
		lo_scale = 0.72;
		up_scale = 0.68;
		corner_scale = 0.5;
		crest_scale = 1.0;
		z_extra = 0.0;
	}
	double lo_amp = f.lo_ext * lo_scale;
	double up_amp = f.up_ext * up_scale;
	if (ring >= 3)
	{
		lo_amp = math::max(lo_amp, 0.0009 * f.hh);
		up_amp = math::max(up_amp, 0.0007 * f.hh);
	}
	double corner_lo = f.corner_lo * corner_scale;
	double corner_hi = f.corner_hi * corner_scale;
	double x = f.x_corner * x_scale * s;

	double y;
	double bulge;
	if (lower)
	{
		y = f.y_mid - lo_amp * prof - corner_lo * math::pow(u, 4.0);
		bulge = f.lo_bulge * crest_scale * math::pow(prof, 1.15);
	}
	else
	{
		double q = (s - 0.30) / 0.20;
		double c = s / 0.18;
		double cupid = f.cupid_lift * math::exp(-q * q) - f.cupid_dip * math::exp(-c * c);
		y = f.y_mid + up_amp * prof + cupid + corner_hi * math::pow(u, 4.0);
		bulge = f.up_bulge * crest_scale * math::pow(prof, 1.15);
	}
	double xr = x / math::max(1e-6, f.x_corner);
	double z = f.z_center - f.corner_back * xr * xr + bulge + z_extra;
	return { x, y, z };
}

// Replace the mouth hole with concentric all-quad lip loops and a closed recessed seam.
fn void emit_mouth_patch(
	SymMeshBuilder* b,
	HeadBaseParams p,
	HeadEyeSpec eye,
	Vec3d origin,
	double s,
	uint[10] hole_ring,
	Vec3d[10] hole_pos,
	RegionId r_face,
	RegionId r_lips) @local
{
	const float UV_FACE = 3.5f;
	double hw = p.head_w;
	double hh = p.head_h;
	double hd = p.head_d;
	double eff = eye.eff_anime;
	double lf = math::clamp(p.lip_fullness, 0.3, 2.5);
	double lf_y = math::pow(lf, 0.65);
	double lf_z = math::pow(lf, 0.85);

	double y_bot = hole_pos[0].y;
	double y_top = hole_pos[9].y;
	if (y_top < y_bot + 0.004 * hh) y_top = y_bot + 0.004 * hh;
	double y_mid = 0.5 * (y_bot + y_top) - 0.0020 * hh * eff;
	double span_lo = math::max(0.0025 * hh, y_mid - y_bot);
	double span_hi = math::max(0.0025 * hh, y_top - y_mid);
	double x_corner = math::max(0.0040 * hw, 0.5 * (hole_pos[4].x + hole_pos[5].x));
	double z_center = 0.5 * (hole_pos[0].z + hole_pos[9].z);
	double corner_z = 0.5 * (hole_pos[4].z + hole_pos[5].z);
	double corner_back = math::max(0.0, z_center - corner_z);

	HeadMouthFrame f = {
		.x_corner = x_corner,
		.y_mid = y_mid,
		.z_center = z_center,
		.corner_back = corner_back,
		.lo_ext = math::min(0.0100 * hh * lf_y, 0.62 * span_lo),
		.up_ext = math::min(0.0064 * hh * lf_y, 0.55 * span_hi),
		.corner_lo = math::min(0.0010 * hh * lf_y, 0.12 * span_lo),
		.corner_hi = math::min(0.0008 * hh * lf_y, 0.12 * span_hi),
		.cupid_lift = 0.0008 * hh,
		.cupid_dip = 0.00045 * hh,
		.lo_bulge = 0.0032 * hd * lf_z,
		.up_bulge = 0.0022 * hd * lf_z,
		.hh = hh,
		.hd = hd,
		.lip_full = lf,
	};

	uint[10] r1;
	uint[10] r2;
	uint[10] r3;
	for (int ring = 1; ring <= 3; ring++)
	{
		uint[10] ids;
		for (int k = 0; k < 10; k++)
		{
			Vec3d loc = mouth_loop_pos(f, ring, k);
			Vec3d wp = origin + loc * s;
			ids[k] = (k == 0 || k == 9) ? b.add_mid(wp) : b.add_side(wp);
		}
		if (ring == 1)
		{
			r1 = ids;
		}
		else if (ring == 2)
		{
			r2 = ids;
		}
		else
		{
			r3 = ids;
		}
	}

	for (int k = 0; k < 9; k++)
	{
		b.add_quad(hole_ring[k], hole_ring[k + 1], r1[k + 1], r1[k], UV_FACE, r_face);
		b.add_quad(r1[k], r1[k + 1], r2[k + 1], r2[k], UV_FACE, r_lips);
		b.add_quad(r2[k], r2[k + 1], r3[k + 1], r3[k], UV_FACE, r_lips);
	}
	for (int i = 0; i < 4; i++)
	{
		b.add_quad(r3[i], r3[i + 1], r3[8 - i], r3[9 - i], UV_FACE, r_lips);
	}
}

// Replace the nostril hole with an alar rim and a closed recessed nasal pocket.
fn void emit_nostril_patch(
	SymMeshBuilder* b,
	HeadBaseParams p,
	HeadEyeSpec eye,
	Vec3d origin,
	double s,
	uint[8] hole_ring,
	Vec3d[8] hole_pos,
	RegionId r_nose) @local
{
	const float UV_FACE = 3.5f;
	Vec3d c = { 0.0, 0.0, 0.0 };
	for (int k = 0; k < 8; k++) c += hole_pos[k];
	c = c / 8.0;

	double hh = p.head_h;
	double hd = p.head_d;
	double ala_s = math::clamp(1.0 - 0.95 * eye.eff_anime, 0.0, 1.0);

	// Fit the alar surface plane so the rim follows the nose while the pocket floor sits behind it.
	double z_min = 1e9;
	double sxx = 0.0;
	double syy = 0.0;
	double sxy = 0.0;
	double sxz = 0.0;
	double syz = 0.0;
	for (int k = 0; k < 8; k++)
	{
		double dx = hole_pos[k].x - c.x;
		double dy = hole_pos[k].y - c.y;
		double dz = hole_pos[k].z - c.z;
		if (hole_pos[k].z < z_min) z_min = hole_pos[k].z;
		sxx += dx * dx;
		syy += dy * dy;
		sxy += dx * dy;
		sxz += dx * dz;
		syz += dy * dz;
	}
	double det = sxx * syy - sxy * sxy;
	double slope_x = 0.0;
	double slope_y = 0.0;
	if (math::abs(det) > 1e-12)
	{
		slope_x = (sxz * syy - syz * sxy) / det;
		slope_y = (syz * sxx - sxz * sxy) / det;
	}
	double rim_lift = 0.0004 * hd;
	double y_push = 0.0003 * hh * ala_s;
	double center_z = z_min - (0.0008 + 0.0032 * ala_s) * hd;
	Vec3d center_pos = { c.x, c.y + y_push, center_z };

	uint[8] r1;
	for (int k = 0; k < 8; k++)
	{
		Vec3d d = hole_pos[k] - c;
		double x1 = c.x + d.x * 0.68;
		double y1 = c.y + d.y * 0.68 + y_push * 0.5;
		double z1 = c.z + slope_x * (x1 - c.x) + slope_y * (y1 - c.y) + rim_lift;
		Vec3d p1 = { x1, y1, z1 };
		r1[k] = b.add_side(origin + p1 * s);
	}
	uint center_id = b.add_side(origin + center_pos * s);

	for (int k = 0; k < 8; k++)
	{
		int kn = (k + 1) % 8;
		b.add_quad(hole_ring[k], hole_ring[kn], r1[kn], r1[k], UV_FACE, r_nose);
	}
	for (int i = 0; i < 4; i++)
	{
		int a = i * 2;
		int b1 = a + 1;
		int c2 = (a + 2) % 8;
		b.add_quad(center_id, r1[a], r1[b1], r1[c2], UV_FACE, r_nose);
	}
}

// Replace the orbital hole with a 10-segment almond eye aperture, lid thickness/fold,
// and a closed socket that wraps behind the eyeball.
fn void emit_eye_patch(
	SymMeshBuilder* b,
	HeadBaseParams p,
	HeadEyeSpec eye,
	Vec3d origin,
	double s,
	uint[10] rim_ids,
	Vec3d[10] rim_loc,
	RegionId r_face,
	RegionId r_lids) @local
{
	const float UV_FACE = 3.5f;
	double tilt = kmath::deg_to_rad(p.eye_tilt);
	double ct = math::cos(tilt);
	double st = math::sin(tilt);
	double r_shell = eye.r_shell;

	uint[10] id_fold;
	uint[10] id_margin;
	uint[10] id_margin_in;
	uint[10] id_socket1;
	uint[10] id_socket2;
	uint[10] id_back;
	double az0 = math::atan2(rim_loc[0].y - eye.center.y, rim_loc[0].x - eye.center.x);

	for (int k = 0; k < 10; k++)
	{
		// Uniform azimuth keeps the socket rings evenly fanned around the globe.
		double az = az0 + (double)k * (math::PI / 5.0);
		double ca = math::cos(az);
		double sa = math::sin(az);
		double cu = ca * ct + sa * st;
		double cv = -ca * st + sa * ct;
		double ry_axis = cv >= 0.0 ? eye.ry_up : eye.ry_dn;
		double taper = 0.62 + 0.38 * math::abs(cv);
		double ry_eff = ry_axis * taper;
		double inv_rx = 1.0 / math::max(eye.rx_lid, 1e-6);
		double inv_ry = 1.0 / math::max(ry_eff, 1e-6);
		double denom = math::sqrt((cu * inv_rx) * (cu * inv_rx) + (cv * inv_ry) * (cv * inv_ry));
		double r_ell = 1.0 / math::max(denom, 1e-6);
		double d2 = r_ell * r_ell;
		double max_d2 = r_shell * r_shell * 0.96;
		if (d2 > max_d2)
		{
			double sc = math::sqrt(max_d2 / d2);
			r_ell *= sc;
			d2 = max_d2;
		}
		double u0 = cu * r_ell;
		double v0 = cv * r_ell;
		double du = u0 * ct - v0 * st;
		double dv = u0 * st + v0 * ct;
		double dz = math::sqrt(math::max(0.0, r_shell * r_shell - d2));
		Vec3d margin = eye.center + (Vec3d){ du, dv, dz };
		Vec3d dm = margin - eye.center;
		double dl = dm.length();
		dm = dl > 1e-9 ? dm / dl : (Vec3d){ 0.0, 0.0, 1.0 };

		Vec3d lid_outer = eye.center + dm * (eye.r_ball * 1.20);
		Vec3d margin_in = eye.center + dm * (eye.r_ball * 1.10);
		Vec3d socket1 = eye.center + eye_dir_az_phi(az, 0.96) * (eye.r_ball * 1.30);
		Vec3d socket2 = eye.center + eye_dir_az_phi(az, 1.833) * (eye.r_ball * 1.32);
		Vec3d back = eye.center + (Vec3d){
			math::cos(az) * 0.80 * eye.r_ball,
			math::sin(az) * 0.80 * eye.r_ball,
			-eye.r_ball * 1.20,
		};

		Vec3d fold = head_lerp(rim_loc[k], lid_outer, 0.62);
		fold.z -= 0.0008 * p.head_d * math::clamp(sa, 0.0, 1.0);
		fold.z += 0.00035 * p.head_d * math::clamp(-sa, 0.0, 1.0);
		fold = push_outside_eye_sphere(fold, eye, 1.23);

		id_fold[k] = b.add_side(origin + fold * s);
		id_margin[k] = b.add_side(origin + margin * s);
		id_margin_in[k] = b.add_side(origin + margin_in * s);
		id_socket1[k] = b.add_side(origin + socket1 * s);
		id_socket2[k] = b.add_side(origin + socket2 * s);
		id_back[k] = b.add_side(origin + back * s);
	}

	emit_ring10_band(b, rim_ids, id_fold, UV_FACE, r_face);
	emit_ring10_band(b, id_fold, id_margin, UV_FACE, r_lids);
	emit_ring10_band(b, id_margin, id_margin_in, UV_FACE, r_lids);
	emit_ring10_band(b, id_margin_in, id_socket1, UV_FACE, r_lids);
	emit_ring10_band(b, id_socket1, id_socket2, UV_FACE, r_lids);
	emit_ring10_band(b, id_socket2, id_back, UV_FACE, r_lids);

	Vec3d back_center_loc = eye.center + (Vec3d){ 0.0, 0.0, -eye.r_ball * 1.42 };
	uint back_center = b.add_side(origin + back_center_loc * s);
	for (int i = 0; i < 5; i++)
	{
		int a = i * 2;
		int b1 = a + 1;
		int c2 = (a + 2) % 10;
		b.add_quad(back_center, id_back[a], id_back[b1], id_back[c2], UV_FACE, r_lids);
	}
}

// Replace the ear hole with an 8-segment pinna: root, helix rim, and a shaped concha bowl
// with antihelix ridge, tragus/antitragus relief, and style-dependent extension.
fn void emit_ear_patch(
	SymMeshBuilder* b,
	HeadBaseParams p,
	Vec3d origin,
	double s,
	uint[8] hole_ids,
	Vec3d[8] hole_loc,
	RegionId r_ears) @local
{
	const float UV_HEAD = 2.0f;
	Vec3d c = { 0.0, 0.0, 0.0 };
	for (int k = 0; k < 8; k++) c += hole_loc[k];
	c = c / 8.0;

	double min_y = 1e9;
	double max_y = -1e9;
	double min_z = 1e9;
	double max_z = -1e9;
	for (int k = 0; k < 8; k++)
	{
		if (hole_loc[k].y < min_y) min_y = hole_loc[k].y;
		if (hole_loc[k].y > max_y) max_y = hole_loc[k].y;
		if (hole_loc[k].z < min_z) min_z = hole_loc[k].z;
		if (hole_loc[k].z > max_z) max_z = hole_loc[k].z;
	}
	double base_half_y = math::max(0.004 * p.head_h, 0.5 * (max_y - min_y));
	double base_half_z = math::max(0.004 * p.head_d, 0.5 * (max_z - min_z));
	double half_y = math::max(0.0185 * p.head_h, base_half_y);
	double half_z = math::max(0.0160 * p.head_d, base_half_z);

	double es = p.ear_scale;
	double ear_y_s = 0.5 + 0.5 * p.head_h;
	double ear_z_s = 0.5 + 0.5 * p.head_d;
	Vec3d ext = { 0.0, 0.0, 0.0 };
	if (p.ear_style == POINTED)
	{
		ext = { 0.044 * es, 0.025 * es * ear_y_s, -0.042 * es * ear_z_s };
	}
	else if (p.ear_style == GOBLIN)
	{
		ext = { 0.112 * es, 0.036 * es * ear_y_s, -0.062 * es * ear_z_s };
	}

	double root_dx = 0.0018 * es;
	double helix_dx = 0.0135 * es;
	double concha_dx = -0.0005 * es;
	double center_dx = -0.0028 * es;

	double sy_h = 1.12 + 0.40 * es;
	double sz_h = 1.00 + 0.30 * es;
	double sy_c = 0.40 + 0.16 * es;
	double sz_c = 0.42 + 0.14 * es;

	uint[8] r_root;
	uint[8] r_helix;
	uint[8] r_concha;
	Vec3d center_pos = { c.x + center_dx, c.y - 0.0012 * es, c.z + 0.0012 * es };

	for (int k = 0; k < 8; k++)
	{
		Vec3d p0 = hole_loc[k];
		double oy = p0.y - c.y;
		double oz = p0.z - c.z;
		double olen = math::sqrt(oy * oy + oz * oz);
		double ny = olen > 1e-9 ? oy / olen : 0.0;
		double nz = olen > 1e-9 ? oz / olen : 0.0;

		double w_style = math::clamp(0.45 + 0.55 * ny - 0.45 * nz, 0.0, 1.15);
		double w_lobe = math::clamp(-ny, 0.0, 1.0);
		double w_tragus = math::clamp(nz * (0.5 - ny), 0.0, 1.0);
		double w_anti_tragus = math::clamp(-nz * (0.4 - ny), 0.0, 1.0);
		double w_ridge = math::clamp(0.65 * ny - 0.30 * nz, 0.0, 1.0);

		Vec3d root = {
			c.x + root_dx,
			c.y + ny * base_half_y * 0.84,
			c.z + nz * base_half_z * 0.84,
		};
		root += ext * (0.22 * w_style);

		Vec3d helix = {
			c.x + helix_dx + 0.0018 * es * math::clamp(ny, 0.0, 1.0),
			c.y + ny * half_y * sy_h,
			c.z + nz * half_z * sz_h * (1.0 - 0.08 * w_lobe),
		};
		helix += ext * w_style;

		Vec3d concha = {
			c.x + concha_dx + 0.0055 * es * w_ridge + 0.0026 * es * w_tragus + 0.0014 * es * w_anti_tragus,
			c.y - 0.0015 * es + ny * half_y * sy_c,
			c.z + 0.0015 * es + nz * half_z * sz_c,
		};
		concha += ext * (0.25 * w_style);

		r_root[k] = b.add_side(origin + root * s);
		r_helix[k] = b.add_side(origin + helix * s);
		r_concha[k] = b.add_side(origin + concha * s);
	}
	center_pos += ext * 0.10;
	uint concha_center = b.add_side(origin + center_pos * s);

	emit_ring8_band(b, hole_ids, r_root, UV_HEAD, r_ears);
	emit_ring8_band(b, r_root, r_helix, UV_HEAD, r_ears);
	emit_ring8_band(b, r_helix, r_concha, UV_HEAD, r_ears);
	for (int i = 0; i < 4; i++)
	{
		int a = i * 2;
		int b1 = a + 1;
		int c2 = (a + 2) % 8;
		b.add_quad(concha_center, r_concha[a], r_concha[b1], r_concha[c2], UV_HEAD, r_ears);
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
	uint[10]* existing_neck,
	double neck_drop_override = -1.0,
	double occiput_scale = 1.0) @local
{
	double s = scale_eff;
	const float UV_FACE = 3.5f;
	const float UV_HEAD = 2.0f;

	RegionId r_neck = b.out.intern_region("neck");
	RegionId r_face = b.out.intern_region("face");
	RegionId r_brows = b.out.intern_region("brows");
	RegionId r_scalp = b.out.intern_region("scalp");
	RegionId r_nose = b.out.intern_region("nose");
	RegionId r_lips = b.out.intern_region("lips");
	RegionId r_lids = b.out.intern_region("eyelids");
	RegionId r_ears = b.out.intern_region("ears");
	HeadRegionSet rs = {
		.neck = r_neck,
		.face = r_face,
		.brows = r_brows,
		.scalp = r_scalp,
		.nose = r_nose,
		.lips = r_lips,
		.lids = r_lids,
		.ears = r_ears,
	};

	HeadEyeSpec eye = compute_head_eye_spec(p);
	double neck_drop = neck_drop_override > 0.0
		? neck_drop_override
		: (open_neck ? 0.072 : 0.082) * p.head_h;
	double z_occ_pivot = -0.016 * p.head_d;

	// Sample the legacy control cage once, including the occiput depth compression.
	HeadControlGrid ctrl;
	for (int r = 0; r < HEAD_OLD_ROWS; r++)
	{
		double damp_w = r <= 1 ? 0.0 : (r == 2 ? 0.60 : 1.0);
		double row_occ_scale = 1.0 - (1.0 - occiput_scale) * damp_w;
		for (int c = 0; c < HEAD_NECK_COLS; c++)
		{
			Vec3d lp = head_grid_pos(p, eye, r, c, neck_drop);
			if (row_occ_scale < 1.0 && lp.z < z_occ_pivot)
			{
				lp.z = z_occ_pivot + (lp.z - z_occ_pivot) * row_occ_scale;
			}
			ctrl.pt[r][c] = lp;
		}
	}

	// Coarse neck rings stay at 10 vertices so the collar welds to the torso and open-neck tests keep 18 edge loops.
	uint[HEAD_NECK_COLS][HEAD_NECK_ROWS] neck_ids;
	Vec3d[HEAD_NECK_COLS][HEAD_NECK_ROWS] neck_loc;
	for (int r = 0; r < HEAD_NECK_ROWS; r++)
	{
		double r_ctrl = HEAD_NECK_ROW_CTRL[r];
		for (int c = 0; c < HEAD_NECK_COLS; c++)
		{
			Vec3d lp = head_ctrl_sample(&ctrl, r_ctrl, (double)c);
			if (c == 0 || c == HEAD_NECK_COLS - 1) lp.x = 0.0;
			neck_loc[r][c] = lp;

			if (r == 0 && existing_neck != null)
			{
				neck_ids[r][c] = (*existing_neck)[c];
				continue;
			}
			Vec3d wp = origin + lp * s;
			neck_ids[r][c] = (c == 0 || c == HEAD_NECK_COLS - 1) ? b.add_mid(wp) : b.add_side(wp);
		}
	}
	for (int r = 0; r < HEAD_NECK_ROWS - 1; r++)
	{
		for (int c = 0; c < HEAD_NECK_COLS - 1; c++)
		{
			b.add_quad(neck_ids[r][c], neck_ids[r][c + 1], neck_ids[r + 1][c + 1], neck_ids[r + 1][c], UV_HEAD, r_neck);
		}
	}

	// Higher-density fine grid sampled from the control cage, then shaped for facial landmarks.
	Vec3d[HEAD_FINE_COLS][HEAD_FINE_ROWS] fine_loc;
	for (int r = 0; r < HEAD_FINE_ROWS; r++)
	{
		double r_ctrl = HEAD_FINE_ROW_CTRL[r];
		for (int c = 0; c < HEAD_FINE_COLS; c++)
		{
			double c_ctrl = HEAD_FINE_COL_CTRL[c];
			Vec3d lp = head_ctrl_sample(&ctrl, r_ctrl, c_ctrl);
			shape_head_nose_fine(&lp, p, eye, r_ctrl, c_ctrl);
			shape_head_brow_cheek_jaw_fine(&lp, p, eye, r_ctrl, c_ctrl);
			shape_head_philtrum_fine(&lp, p, r_ctrl, c_ctrl);
			if (c == 0 || c == HEAD_FINE_COLS - 1)
			{
				lp.x = 0.0;
			}
			else if (lp.x < 0.0)
			{
				lp.x = 0.0;
			}
			lp = push_outside_eye_sphere(lp, eye, 1.26);
			fine_loc[r][c] = lp;
		}
	}
	double min_row_gap = 0.00035 * p.head_h;
	for (int c = 0; c < HEAD_FINE_COLS; c++)
	{
		for (int r = 1; r < HEAD_FINE_ROWS; r++)
		{
			double min_y = fine_loc[r - 1][c].y + min_row_gap;
			if (fine_loc[r][c].y < min_y) fine_loc[r][c].y = min_y;
		}
	}

	uint[HEAD_FINE_COLS][HEAD_FINE_ROWS] fine_ids;
	for (int r = 0; r < HEAD_FINE_ROWS; r++)
	{
		for (int c = 0; c < HEAD_FINE_COLS; c++)
		{
			if (head_fine_vertex_is_interior(r, c)) continue;
			Vec3d wp = origin + fine_loc[r][c] * s;
			fine_ids[r][c] = (c == 0 || c == HEAD_FINE_COLS - 1) ? b.add_mid(wp) : b.add_side(wp);
		}
	}

	// Transition from the 10-column neck ring into the 12-column face grid.
	{
		uint[HEAD_NECK_COLS] coarse_row;
		Vec3d[HEAD_NECK_COLS] coarse_row_pos;
		for (int c = 0; c < HEAD_NECK_COLS; c++)
		{
			coarse_row[c] = neck_ids[HEAD_NECK_ROWS - 1][c];
			coarse_row_pos[c] = neck_loc[HEAD_NECK_ROWS - 1][c];
		}
		emit_head_band_coarse_to_fine(
			b, coarse_row, coarse_row_pos, fine_ids[0], fine_loc[0], origin, s, UV_HEAD, r_neck);
	}

	for (int r = 0; r < HEAD_FINE_ROWS - 1; r++)
	{
		for (int c = 0; c < HEAD_FINE_COLS - 1; c++)
		{
			if (head_fine_quad_is_removed(r, c)) continue;
			RegionId reg = head_fine_quad_region(rs, r, c);
			float uvw = (reg == r_scalp || reg == r_neck) ? UV_HEAD : UV_FACE;
			b.add_quad(fine_ids[r][c], fine_ids[r][c + 1], fine_ids[r + 1][c + 1], fine_ids[r + 1][c], uvw, reg);
		}
	}

	// Mouth patch: 18-vertex perimeter loop with concentric lips and a closed seam pocket.
	{
		uint[10] mouth_ring;
		Vec3d[10] mouth_pos;
		for (int c = 0; c <= HEAD_MOUTH_COLS; c++)
		{
			mouth_ring[c] = fine_ids[HEAD_MOUTH_ROW][c];
			mouth_pos[c] = fine_loc[HEAD_MOUTH_ROW][c];
			int k = 9 - c;
			mouth_ring[k] = fine_ids[HEAD_MOUTH_ROW + 1][c];
			mouth_pos[k] = fine_loc[HEAD_MOUTH_ROW + 1][c];
		}
		emit_mouth_patch(b, p, eye, origin, s, mouth_ring, mouth_pos, r_face, r_lips);
	}

	// Nostril patches on both sides.
	{
		uint[8] nostril_ring;
		Vec3d[8] nostril_pos;
		int idx = 0;
		for (int c = HEAD_NOSTRIL_COL; c < HEAD_NOSTRIL_COL + 2; c++)
		{
			nostril_ring[idx] = fine_ids[HEAD_NOSTRIL_ROW][c];
			nostril_pos[idx] = fine_loc[HEAD_NOSTRIL_ROW][c];
			idx++;
		}
		for (int r = HEAD_NOSTRIL_ROW; r < HEAD_NOSTRIL_ROW + 2; r++)
		{
			nostril_ring[idx] = fine_ids[r][HEAD_NOSTRIL_COL + 2];
			nostril_pos[idx] = fine_loc[r][HEAD_NOSTRIL_COL + 2];
			idx++;
		}
		for (int c = HEAD_NOSTRIL_COL + 2; c > HEAD_NOSTRIL_COL; c--)
		{
			nostril_ring[idx] = fine_ids[HEAD_NOSTRIL_ROW + 2][c];
			nostril_pos[idx] = fine_loc[HEAD_NOSTRIL_ROW + 2][c];
			idx++;
		}
		for (int r = HEAD_NOSTRIL_ROW + 2; r > HEAD_NOSTRIL_ROW; r--)
		{
			nostril_ring[idx] = fine_ids[r][HEAD_NOSTRIL_COL];
			nostril_pos[idx] = fine_loc[r][HEAD_NOSTRIL_COL];
			idx++;
		}
		emit_nostril_patch(b, p, eye, origin, s, nostril_ring, nostril_pos, r_nose);
	}

	// Orbital lids, socket, and optional 3D eyeballs.
	{
		uint[10] eye_ring;
		Vec3d[10] eye_pos;
		int idx = 0;
		for (int c = HEAD_EYE_COL; c < HEAD_EYE_COL + HEAD_EYE_COLS; c++)
		{
			eye_ring[idx] = fine_ids[HEAD_EYE_ROW][c];
			eye_pos[idx] = fine_loc[HEAD_EYE_ROW][c];
			idx++;
		}
		for (int r = HEAD_EYE_ROW; r < HEAD_EYE_ROW + HEAD_EYE_ROWS; r++)
		{
			eye_ring[idx] = fine_ids[r][HEAD_EYE_COL + HEAD_EYE_COLS];
			eye_pos[idx] = fine_loc[r][HEAD_EYE_COL + HEAD_EYE_COLS];
			idx++;
		}
		for (int c = HEAD_EYE_COL + HEAD_EYE_COLS; c > HEAD_EYE_COL; c--)
		{
			eye_ring[idx] = fine_ids[HEAD_EYE_ROW + HEAD_EYE_ROWS][c];
			eye_pos[idx] = fine_loc[HEAD_EYE_ROW + HEAD_EYE_ROWS][c];
			idx++;
		}
		for (int r = HEAD_EYE_ROW + HEAD_EYE_ROWS; r > HEAD_EYE_ROW; r--)
		{
			eye_ring[idx] = fine_ids[r][HEAD_EYE_COL];
			eye_pos[idx] = fine_loc[r][HEAD_EYE_COL];
			idx++;
		}
		emit_eye_patch(b, p, eye, origin, s, eye_ring, eye_pos, r_face, r_lids);
		if (p.include_eyes)
		{
			emit_eyeballs_sym(b, origin + eye.center * s, eye.r_ball * s, p.iris_size, eye.eff_anime);
		}
	}

	// Ear pinnae.
	{
		uint[8] ear_ring;
		Vec3d[8] ear_pos;
		int idx = 0;
		for (int c = HEAD_EAR_COL; c < HEAD_EAR_COL + HEAD_EAR_COLS; c++)
		{
			ear_ring[idx] = fine_ids[HEAD_EAR_ROW][c];
			ear_pos[idx] = fine_loc[HEAD_EAR_ROW][c];
			idx++;
		}
		for (int r = HEAD_EAR_ROW; r < HEAD_EAR_ROW + HEAD_EAR_ROWS; r++)
		{
			ear_ring[idx] = fine_ids[r][HEAD_EAR_COL + HEAD_EAR_COLS];
			ear_pos[idx] = fine_loc[r][HEAD_EAR_COL + HEAD_EAR_COLS];
			idx++;
		}
		for (int c = HEAD_EAR_COL + HEAD_EAR_COLS; c > HEAD_EAR_COL; c--)
		{
			ear_ring[idx] = fine_ids[HEAD_EAR_ROW + HEAD_EAR_ROWS][c];
			ear_pos[idx] = fine_loc[HEAD_EAR_ROW + HEAD_EAR_ROWS][c];
			idx++;
		}
		for (int r = HEAD_EAR_ROW + HEAD_EAR_ROWS; r > HEAD_EAR_ROW; r--)
		{
			ear_ring[idx] = fine_ids[r][HEAD_EAR_COL];
			ear_pos[idx] = fine_loc[r][HEAD_EAR_COL];
			idx++;
		}
		emit_ear_patch(b, p, origin, s, ear_ring, ear_pos, r_ears);
	}

	// Bridge back down to the 10-vertex crown ring and close the skull cap.
	{
		uint[HEAD_NECK_COLS] crown_ids;
		Vec3d[HEAD_NECK_COLS] crown_pos;
		Vec3d[HEAD_NECK_COLS] crown_world;
		for (int c = 0; c < HEAD_NECK_COLS; c++)
		{
			Vec3d lp = ctrl.pt[HEAD_OLD_ROWS - 1][c];
			if (c == 0 || c == HEAD_NECK_COLS - 1) lp.x = 0.0;
			crown_pos[c] = lp;
			Vec3d wp = origin + lp * s;
			crown_world[c] = wp;
			crown_ids[c] = (c == 0 || c == HEAD_NECK_COLS - 1) ? b.add_mid(wp) : b.add_side(wp);
		}
		emit_head_band_fine_to_coarse(
			b, fine_ids[HEAD_FINE_ROWS - 1], fine_loc[HEAD_FINE_ROWS - 1], crown_ids, crown_pos, origin, s, UV_HEAD, r_scalp);
		emit_half_cap_9(b, crown_ids, crown_world, true, UV_HEAD, r_scalp);
	}

	if (!open_neck)
	{
		Vec3d[HEAD_NECK_COLS] neck_world;
		for (int c = 0; c < HEAD_NECK_COLS; c++) neck_world[c] = origin + neck_loc[0][c] * s;
		emit_half_cap_9(b, neck_ids[0], neck_world, false, UV_HEAD, r_neck);
	}
}

fn void smooth_axial_doubles(double[] vals, sz lo, sz hi, double alpha) @local
{
	if (alpha <= 0.0 || hi <= lo) return;
	double prev = vals[lo - 1];
	for (sz i = lo; i <= hi; i++)
	{
		double cur = vals[i];
		double avg = 0.25 * prev + 0.50 * cur + 0.25 * vals[i + 1];
		vals[i] = cur + (avg - cur) * alpha;
		prev = cur;
	}
}

fn void smooth_axial_pts(Vec3d[] pts, sz lo, sz hi, double alpha) @local
{
	if (alpha <= 0.0 || hi <= lo) return;
	Vec3d prev = pts[lo - 1];
	for (sz i = lo; i <= hi; i++)
	{
		Vec3d cur = pts[i];
		Vec3d avg = prev * 0.25 + cur * 0.50 + pts[i + 1] * 0.25;
		pts[i] = cur + (avg - cur) * alpha;
		prev = cur;
	}
}

// Extrude a 2-segment articulated toe (proximal + distal phalanx with dorsal nail pad) from a 4-vertex ball socket.
fn void emit_foot_toe(
	SymMeshBuilder* b,
	uint[4] base_ring,
	Vec3d[4] base_pos,
	double length,
	double splay_rad,
	double tip_taper,
	double curl_drop,
	double foot_y_scale,
	float uv_w,
	RegionId reg) @local
{
	double xc0 = 0.5 * (base_pos[0].x + base_pos[1].x);
	double half_w = 0.5 * math::abs(base_pos[1].x - base_pos[0].x);
	double y_bot0 = 0.5 * (base_pos[0].y + base_pos[1].y);
	double y_top0 = 0.5 * (base_pos[2].y + base_pos[3].y);
	double h0 = math::max(0.001, y_top0 - y_bot0);
	double z0 = 0.5 * (base_pos[0].z + base_pos[1].z);

	double[2] ts = { 0.54, 0.95 };
	double[2] w_scales = { 0.90 - tip_taper * 0.14, 1.0 - tip_taper };
	double[2] h_scales = { 0.84, 0.54 };
	double[2] y_arch = { 0.0014 * foot_y_scale, -curl_drop * foot_y_scale };
	double[2] nail_bevel = { 1.0, 0.86 };

	uint[4] prev = base_ring;
	for (sz seg = 0; seg < 2; seg++)
	{
		double t = ts[seg];
		double cx = xc0 + math::tan(splay_rad) * length * t;
		double hw = half_w * w_scales[seg];
		double hw_top = hw * nail_bevel[seg];
		double yb = seg == 0 ? y_bot0 + 0.0012 * foot_y_scale : math::max(0.0002 * foot_y_scale, y_bot0 * 0.45);
		double yt = yb + h0 * h_scales[seg] + y_arch[seg];
		if (yt < yb + 0.002 * foot_y_scale) yt = yb + 0.002 * foot_y_scale;
		double z = z0 + length * t;

		uint[4] ring = {
			b.add_side({ cx - hw,     yb, z }),
			b.add_side({ cx + hw,     yb, z }),
			b.add_side({ cx + hw_top, yt, z }),
			b.add_side({ cx - hw_top, yt, z }),
		};
		b.bridge_ring_opp(prev[..], ring[..], uv_w, reg);
		prev = ring;
	}
	b.add_quad(prev[0], prev[1], prev[2], prev[3], uv_w, reg);
}

// Evaluate cross-section radial multipliers and Z/Y shifts for a 12-sided leg ring (`k = 0..11`).
fn void eval_leg_ring_profile(
	sz st,
	double[12] ang_deg,
	double mt,
	double s_w,
	double lt,
	double at_s10,
	double fs,
	double rx,
	double rz,
	double cx,
	double cy,
	double cz,
	Vec3d[12]* out_pts) @local
{
	// `ang_deg` runs 150 -> 180 (-X medial) -> -150 -> -90 (-Z post) -> 0 (+X lat) -> 90 (+Z ant).
	double[16] pat_z = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0045, 0.0088, 0.0045, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
	double[16] tib_z = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0032, 0.0056, 0.0058, 0.0052, 0.0040, 0.0024, 0.0010, 0.0 };
	double[16] calf_z = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -0.006, -0.011, -0.012, -0.007, 0.0, 0.0, 0.0, 0.0 };
	double calf_damp = 0.15 + 0.85 * mt;

	for (int k = 0; k < 12; k++)
	{
		double a = kmath::deg_to_rad(ang_deg[k]);
		double ca = math::cos(a);
		double sa = math::sin(a);
		double r_mod_x = 1.0;
		double r_mod_z = 1.0;
		double dx_off = 0.0;
		double dy_off = 0.0;
		double dz_off = 0.0;

		if (st == 0)
		{
			// Soft medial adductor flare at top thigh to arch organically into the pelvis.
			if (k == 0 || k == 1 || k == 2) r_mod_x += (k == 1 ? 0.065 : 0.035);
		}
		else if (st >= 1 && st <= 4)
		{
			// Quadriceps teardrop (rectus femoris + vastus medialis lower flare), flat lateral IT-band, hamstring.
			double w_th = st == 1 ? 0.55 : (st == 2 ? 0.85 : (st == 3 ? 1.0 : 0.70));
			if (k == 10) r_mod_z += 0.065 * mt * w_th;                        // rectus femoris anterior
			if (k == 0 || k == 11) r_mod_x += (st >= 3 ? 0.085 : 0.055) * mt * w_th + (st == 1 ? 0.025 : 0.0); // medial adductor / VMO
			if (k == 7) r_mod_x -= 0.045 * mt * w_th;                         // flat lateral IT-band
			if (k == 8) r_mod_x += 0.030 * mt * w_th;                         // vastus lateralis ridge
			if (k == 4) r_mod_z += 0.055 * mt * w_th;                         // posterior hamstring fullness
		}
		else if (st >= 5 && st <= 7)
		{
			// 3-loop knee: patella shield, condyle breadth, and posterior popliteal hollow.
			double w_kn = st == 6 ? 1.0 : 0.48;
			if (k == 10) dz_off += pat_z[st] * s_w * lt * calf_damp;
			if (k == 9 || k == 11) dz_off += 0.55 * pat_z[st] * s_w * lt * calf_damp;
			if (k == 7 || k == 1) r_mod_x += 0.055 * mt * w_kn;               // femoral/tibial condyles
			if (k == 4) dz_off += 0.0055 * s_w * lt * mt * w_kn;              // popliteal hollow behind knee
			if (k == 3 || k == 5) dz_off -= 0.0025 * s_w * lt * mt * w_kn;    // hamstring tendon borders
		}
		else if (st >= 8 && st <= 14)
		{
			// Sharp anterior tibial crest, asymmetric gastroc heads (medial lower), narrow Achilles tendon.
			if (k == 10) dz_off += tib_z[st] * s_w * lt * (0.25 + 0.75 * mt);
			if (k == 11) r_mod_z -= 0.030 * mt;                               // flat anteromedial tibia plane
			if (k == 9) r_mod_x += 0.035 * mt;                                // tibialis anterior lateral bulge
			if (st >= 8 && st <= 11)
			{
				double w_g_lat = st == 9 ? 1.0 : (st == 8 ? 0.65 : (st == 10 ? 0.60 : 0.20));
				double w_g_med = st == 10 ? 1.0 : (st == 9 ? 0.85 : (st == 11 ? 0.45 : 0.30));
				if (k == 5 || k == 6) dz_off += calf_z[st] * s_w * lt * calf_damp * w_g_lat;
				if (k == 2 || k == 3) dz_off += calf_z[st] * s_w * lt * calf_damp * w_g_med * 1.10;
				if (k == 4) dz_off += 0.72 * calf_z[st] * s_w * lt * calf_damp;
			}
			else if (st >= 12)
			{
				// Narrow Achilles tendon + Kager's triangle hollows at st=12..14.
				double w_ach = st == 13 ? 1.0 : 0.65;
				if (k == 4) dz_off -= 0.0032 * s_w * lt * (0.25 + 0.75 * mt) * w_ach;
				if (k == 3 || k == 5) r_mod_z -= 0.060 * mt * w_ach;
			}
		}

		if (st >= 14)
		{
			// Asymmetric ankle malleoli: medial higher & slightly anterior; lateral lower & posterior.
			double w_mal = st == 15 ? 1.0 : 0.42;
			double bump = 0.0042 * s_w * lt * at_s10 * (0.85 + 0.15 * math::min(fs, 1.5)) * w_mal;
			if (k == 1 || k == 0 || k == 2)
			{
				double f = k == 1 ? 1.0 : 0.55;
				dx_off -= bump * f;
				dy_off += 0.0032 * s_w * lt * at_s10 * w_mal * f;
				dz_off += 0.0024 * s_w * lt * at_s10 * w_mal * f;
			}
			else if (k == 7 || k == 6 || k == 8)
			{
				double f = k == 7 ? 1.0 : 0.55;
				dx_off += bump * f;
				dy_off -= 0.0012 * s_w * lt * at_s10 * w_mal * f;
				dz_off -= 0.0024 * s_w * lt * at_s10 * w_mal * f;
			}
		}

		double px = math::max(0.003 * s_w, cx + rx * r_mod_x * ca + dx_off);
		(*out_pts)[k] = { px, cy + dy_off, cz + rz * r_mod_z * sa + dz_off };
	}
}

// Emit an articulated 16-ring 12-sided leg + 6-col arched foot with 2-segment toes grounded at y=0.
fn void emit_humanoid_leg_sym(
	SymMeshBuilder* b,
	HumanoidBaseParams p,
	uint[12] thigh_socket,
	Vec3d[12] thigh_pos,
	double s_leg,
	double s_w,
	double hip_x,
	double thigh_mult,
	double limb_scale,
	double fem,
	double heavy) @local
{
	RegionId r_thigh = b.out.intern_region("thigh");
	RegionId r_shin = b.out.intern_region("shin");
	RegionId r_foot = b.out.intern_region("foot");

	double lt = limb_scale;
	double bld = p.build;
	double fs = p.foot_scale;
	double at = p.ankle_thick;
	double mt = math::clamp(p.muscle_tone, 0.0, 1.0);
	double smooth_alpha = mt <= 0.30 ? 0.35 * (1.0 - mt / 0.30) : 0.0;

	double s_foot_y_raw = math::min(s_w * (0.85 + 0.15 * p.leg_len), s_leg * 1.15);
	double y_top = 0.782 * s_leg;
	double s_foot_y = math::min(s_foot_y_raw * fs, y_top * 0.48 / 0.082);
	double ank_y = math::min(y_top * 0.56, math::max(0.082 * s_leg, 0.068 * s_foot_y + 0.014 * s_w * (0.65 + 0.35 * fs)));
	double leg_span = math::max(0.05 * s_w, y_top - ank_y);

	double sock_rx = math::max(0.025 * s_w, 0.5 * (thigh_pos[7].x - thigh_pos[1].x));
	double sock_rz = math::max(0.025 * s_w, 0.5 * (thigh_pos[10].z - thigh_pos[4].z));
	double sock_cz = 0.5 * (thigh_pos[10].z + thigh_pos[4].z);

	double th_m0 = thigh_mult;
	double th_m1 = 0.25 + 0.75 * thigh_mult;
	double th_m2 = 0.60 + 0.40 * thigh_mult;
	double r_th_u = (0.092 + 0.006 * bld + 0.014 * heavy) * s_w * lt * th_m0;
	double r_th_m = (0.080 + 0.006 * bld + 0.011 * heavy) * s_w * lt * th_m1;
	double r_th_l = (0.064 + 0.005 * bld + 0.007 * heavy) * s_w * lt * th_m2;
	double r_knee = (0.052 + 0.005 * bld + 0.006 * heavy) * s_w * lt;
	double r_cneck = (0.050 + 0.004 * bld + 0.005 * heavy) * s_w * lt;

	double at_s8 = 1.0 + (at - 1.0) * 0.08;
	double at_s9 = 1.0 + (at - 1.0) * 0.14;
	double at_s10 = 1.0 + (at - 1.0) * 0.22;
	double at_s11 = 1.0 + (at - 1.0) * 0.38 + (fs - 1.0) * 0.04;
	double at_s12 = 1.0 + (at - 1.0) * 0.56 + (fs - 1.0) * 0.08;
	double at_s13 = 1.0 + (at - 1.0) * 0.76 + (fs - 1.0) * 0.12;
	double at_s14 = 1.0 + (at - 1.0) * 0.88 + (fs - 1.0) * 0.16;
	double at_s15 = math::clamp(0.80 * at + 0.20 * fs, 0.40, 2.5);

	double r_calf = (0.063 + 0.006 * bld + 0.008 * heavy) * s_w * lt;
	double r_shin_m = (0.048 + 0.004 * bld + 0.006 * heavy) * s_w * lt;
	double r_ach = (0.037 + 0.002 * bld + 0.004 * heavy) * s_w * lt;
	double r_ank_base = (0.034 + 0.002 * bld + 0.004 * heavy) * s_w * lt;
	double r_ank = r_ank_base * at_s15;

	double fw = s_w * (0.94 + 0.06 * lt) * (1.0 - 0.06 * fem) * fs;

	// 16 longitudinal stations: thigh (0..4), 3-loop knee (5..7), calf/shin (8..13), ankle (14..15).
	// `st=1` (`t_y=0.170 -> y=0.663`) and `st=11` (`t_y=0.750 -> y=0.257`) sit squarely on ring-smoothness test heights.
	double[16] t_y = {
		0.075, 0.170, 0.265, 0.350, 0.405,
		0.440, 0.470, 0.505,
		0.555, 0.610, 0.670, 0.750, 0.825, 0.900, 0.960, 1.000,
	};
	double[16] czs = {
		(0.65 - 0.25 * mt) * sock_cz + (0.35 + 0.25 * mt) * (0.002 * s_w),
		0.006 * s_w, 0.011 * s_w, 0.010 * s_w, 0.008 * s_w,
		0.007 * s_w, 0.005 * s_w, 0.002 * s_w,
		-0.003 * s_w, -0.009 * s_w, -0.010 * s_w, -0.008 * s_w,
		-0.007 * s_w, -0.006 * s_w, -0.005 * s_w, -0.005 * s_w,
	};
	double[16] at_mods = {
		1.0, 1.0, 1.0, 1.0, 1.0,
		1.0, 1.0, 1.0,
		at_s8, at_s9, at_s10, at_s11, at_s12, at_s13, at_s14, at_s15,
	};
	double[16] rxs_musc = {
		0.52 * sock_rx * (0.80 + 0.20 * lt) + 0.48 * (r_th_u * 0.90),
		r_th_u * 0.90, r_th_m * 0.99, r_th_m * 0.91, r_th_l * 0.96,
		r_knee * 1.00, r_knee * 0.97, r_knee * 0.96,
		r_cneck * 1.02 * at_s8, r_calf * 1.00 * at_s9, r_calf * (1.03 + 0.03 * fem) * at_s10,
		r_shin_m * at_s11, r_shin_m * 0.88 * at_s12, r_ach * at_s13, r_ank_base * 0.98 * at_s14, r_ank * 0.92,
	};
	double[16] rzs_musc = {
		0.52 * sock_rz * (0.80 + 0.20 * lt) + 0.48 * (r_th_u * 1.04),
		r_th_u * 0.99, r_th_m * 1.06, r_th_m * 1.02, r_th_l * 1.03,
		r_knee * 1.04, r_knee * 1.01, r_knee * 1.00,
		r_cneck * 1.02 * at_s8, r_calf * 1.08 * at_s9, r_calf * 1.11 * at_s10,
		r_shin_m * 1.05 * at_s11, r_shin_m * 0.96 * at_s12, r_ach * 1.08 * at_s13, r_ank_base * 1.10 * at_s14, r_ank * 1.12,
	};

	double rx0_s = sock_rx * (0.80 + 0.20 * lt) * 0.94;
	double rz0_s = sock_rz * (0.80 + 0.20 * lt);
	double rx15_base = r_ank_base * 0.92;
	double rz15_base = r_ank_base * 1.12;
	double[16] curve_mods = {
		0.95, 0.98, 0.98, 0.96, 0.94,
		0.92, 0.91, 0.92,
		0.95, 1.04, 1.07, 1.03, 1.00, 1.00, 1.00, 1.00,
	};

	double[16] rxs;
	double[16] rzs;
	for (sz st = 0; st < 16; st++)
	{
		double u = (t_y[st] - t_y[0]) / (t_y[15] - t_y[0]);
		double rx_s = (rx0_s + (rx15_base - rx0_s) * u) * at_mods[st] * curve_mods[st];
		double rz_s = (rz0_s + (rz15_base - rz0_s) * u) * at_mods[st] * curve_mods[st];
		rxs[st] = rx_s + (rxs_musc[st] - rx_s) * mt;
		rzs[st] = rz_s + (rzs_musc[st] - rz_s) * mt;
	}
	if (smooth_alpha > 0.0)
	{
		smooth_axial_doubles(&rxs, 1, 14, smooth_alpha);
		smooth_axial_doubles(&rzs, 1, 14, smooth_alpha);
		smooth_axial_doubles(&czs, 1, 14, smooth_alpha);
	}

	double ank_x = math::max(hip_x - 0.011 * s_w, math::max(r_ank * 0.92, 0.041 * fw) + 0.004 * s_w);
	double[16] cxs;
	for (sz st = 0; st < 16; st++)
	{
		double cx_lerp = hip_x + (ank_x - hip_x) * ((double)st / 15.0);
		cxs[st] = math::max(cx_lerp, rxs[st] + 0.005 * s_w);
	}
	ank_x = cxs[15];

	RegionId[16] regs = {
		r_thigh, r_thigh, r_thigh, r_thigh, r_thigh, r_thigh,
		r_shin, r_shin, r_shin, r_shin, r_shin, r_shin, r_shin, r_shin, r_shin, r_shin,
	};

	// Harmonic 12-gon aligned CCW with `thigh_socket` (`150° - k * 30°`).
	double[12] ang_deg = { 150.0, 180.0, -150.0, -120.0, -90.0, -60.0, -30.0, 0.0, 30.0, 60.0, 90.0, 120.0 };

	uint[12] prev = thigh_socket;
	uint[12] ankle;
	for (sz st = 0; st < 16; st++)
	{
		Vec3d[12] pts;
		double cy = y_top - leg_span * t_y[st];
		eval_leg_ring_profile(st, ang_deg, mt, s_w, lt, at_s15, fs, rxs[st], rzs[st], cxs[st], cy, czs[st], &pts);
		uint[12] ring;
		for (int k = 0; k < 12; k++) ring[k] = b.add_side(pts[k]);
		b.bridge_ring_opp(prev[..], ring[..], 1.0f, regs[st]);
		prev = ring;
		if (st == 15) ankle = ring;
	}

	// Sculpted 6-column x 7-station foot: curved calcaneus heel cup, high medial arch, talus instep,
	// grounded metatarsal ball, 12-vert ankle collar (st=1..4, col=1..4), and 5 two-segment toes.
	double z_ank = -0.005 * s_w;
	double[6][7] fz = {
		{ -0.056, -0.065, -0.068, -0.068, -0.064, -0.054 }, // st=0 curved heel cup
		{ -0.036, -0.038, -0.040, -0.040, -0.038, -0.034 }, // st=1 back ankle collar
		{ -0.010, -0.012, -0.014, -0.014, -0.012, -0.010 }, // st=2 mid malleoli
		{  0.016,  0.015,  0.014,  0.014,  0.015,  0.016 }, // st=3 anterior talus crease
		{  0.044,  0.044,  0.044,  0.044,  0.042,  0.039 }, // st=4 high instep / midfoot
		{  0.086,  0.088,  0.088,  0.086,  0.083,  0.078 }, // st=5 forefoot arch
		{  0.125,  0.127,  0.126,  0.123,  0.119,  0.114 }, // st=6 metatarsal toe cascade
	};
	double[6][7] fx = {
		{ -0.023, -0.016, -0.006,  0.006,  0.016,  0.023 },
		{ -0.029, -0.020, -0.007,  0.007,  0.020,  0.029 },
		{ -0.033, -0.023, -0.008,  0.008,  0.023,  0.033 },
		{ -0.035, -0.025, -0.009,  0.009,  0.025,  0.035 },
		{ -0.036, -0.025, -0.009,  0.010,  0.026,  0.037 },
		{ -0.039, -0.022, -0.004,  0.013,  0.028,  0.041 },
		{ -0.040, -0.017, -0.001,  0.014,  0.028,  0.043 },
	};
	double[6][7] fyt = {
		{ 0.024, 0.031, 0.035, 0.035, 0.030, 0.023 },
		{ 0.036, 0.048, 0.052, 0.052, 0.047, 0.034 },
		{ 0.044, 0.056, 0.062, 0.060, 0.054, 0.040 },
		{ 0.045, 0.060, 0.066, 0.063, 0.055, 0.040 },
		{ 0.038, 0.052, 0.058, 0.054, 0.046, 0.034 },
		{ 0.026, 0.036, 0.040, 0.037, 0.031, 0.024 },
		{ 0.016, 0.022, 0.024, 0.023, 0.020, 0.016 },
	};
	// Keep medial columns 0..2 elevated across st=2..4 so the medial longitudinal arch reads clearly.
	double[6][7] fyb = {
		{ 0.007, 0.002, 0.000, 0.000, 0.002, 0.007 },
		{ 0.009, 0.004, 0.000, 0.000, 0.000, 0.004 },
		{ 0.015, 0.011, 0.007, 0.001, 0.000, 0.001 },
		{ 0.019, 0.015, 0.009, 0.002, 0.000, 0.000 },
		{ 0.015, 0.011, 0.007, 0.001, 0.000, 0.000 },
		{ 0.006, 0.002, 0.000, 0.000, 0.000, 0.001 },
		{ 0.002, 0.0005, 0.000, 0.000, 0.0005, 0.002 },
	};

	uint[6][7] ftop;
	uint[6][7] fbot;
	Vec3d[6][7] ftop_pos;
	Vec3d[6][7] fbot_pos;
	for (sz st = 0; st < 7; st++)
	{
		for (sz col = 0; col < 6; col++)
		{
			double pz = z_ank + (fz[st][col] * s_w - z_ank) * fs;
			double px = math::max(0.003 * s_w, ank_x + fx[st][col] * fw);
			Vec3d tp = { px, fyt[st][col] * s_foot_y, pz };
			Vec3d bp = { px, fyb[st][col] * s_foot_y, pz };
			ftop_pos[st][col] = tp;
			fbot_pos[st][col] = bp;
			ftop[st][col] = b.add_side(tp);
			fbot[st][col] = b.add_side(bp);
		}
	}

	// Bridge 12-vertex ankle ring into the 12-vertex instep opening (`st = 1..4, col = 1..4`).
	uint[12] foot_sock = {
		ftop[4][1], ftop[3][1], ftop[2][1], ftop[1][1],
		ftop[1][2], ftop[1][3], ftop[1][4], ftop[2][4],
		ftop[3][4], ftop[4][4], ftop[4][3], ftop[4][2],
	};
	b.bridge_ring_opp(ankle[..], foot_sock[..], 1.0f, r_foot);

	// Heel, arch, instep, and ball surfaces (`st = 1..3, col = 1..3` is the ankle opening).
	for (sz st = 0; st < 6; st++)
	{
		for (sz col = 0; col < 5; col++)
		{
			if (!(st >= 1 && st <= 3 && col >= 1 && col <= 3))
			{
				b.add_quad(ftop[st][col], ftop[st + 1][col], ftop[st + 1][col + 1], ftop[st][col + 1], 1.0f, r_foot);
			}
			b.add_quad(fbot[st][col], fbot[st][col + 1], fbot[st + 1][col + 1], fbot[st + 1][col], 1.0f, r_foot);
		}
		b.add_quad(fbot[st][0], fbot[st + 1][0], ftop[st + 1][0], ftop[st][0], 1.0f, r_foot);
		b.add_quad(fbot[st][5], ftop[st][5], ftop[st + 1][5], fbot[st + 1][5], 1.0f, r_foot);
	}
	for (sz col = 0; col < 5; col++)
	{
		b.add_quad(ftop[0][col], ftop[0][col + 1], fbot[0][col + 1], fbot[0][col], 1.0f, r_foot);
	}

	// Five 2-segment articulated toes with natural cascade and soft rounded distal pads.
	double[5] toe_len = { 0.052, 0.055, 0.050, 0.045, 0.039 };
	double[5] toe_taper = { 0.20, 0.24, 0.26, 0.28, 0.32 };
	double[5] toe_splay_deg = { -1.5, 0.5, 2.0, 3.8, 5.5 };
	double[5] toe_curl = { 0.0005, 0.0012, 0.0016, 0.0020, 0.0024 };
	for (int fi = 0; fi < 5; fi++)
	{
		uint[4] toe_base = { fbot[6][fi], fbot[6][fi + 1], ftop[6][fi + 1], ftop[6][fi] };
		Vec3d[4] toe_base_pos = { fbot_pos[6][fi], fbot_pos[6][fi + 1], ftop_pos[6][fi + 1], ftop_pos[6][fi] };
		emit_foot_toe(
			b,
			toe_base,
			toe_base_pos,
			toe_len[fi] * s_w * fs,
			kmath::deg_to_rad(toe_splay_deg[fi]),
			toe_taper[fi],
			toe_curl[fi],
			s_foot_y,
			1.0f,
			r_foot);
	}
}

// Evaluate cross-section radial multipliers and Z/Y shifts for a 12-sided arm ring (`k = 0..11`).
fn void eval_arm_ring_profile(
	sz st,
	double twist_rad,
	double mt,
	double s_w,
	double lt,
	double rad_elb,
	double rad_wrs,
	Vec3d center,
	Vec3d ay,
	Vec3d az,
	double ry,
	double rz,
	Vec3d[12]* out_pts) @local
{
	// Base angle `0` = +Z anterior, `90` = +Y dorsal/lateral, `180` = -Z posterior, `270` = -Y medial/palmar.
	for (int k = 0; k < 12; k++)
	{
		double ka = kmath::deg_to_rad(30.0 * (double)k) + twist_rad;
		double ck = math::cos(ka);
		double sk = math::sin(ka);
		double r_mod_y = 1.0;
		double r_mod_z = 1.0;
		double dz_off = 0.0;
		double dy_off = 0.0;

		if (st <= 2)
		{
			// Smooth rounded deltoid cap curving down cleanly from acromion onto humeral shaft.
			double wd = st == 1 ? 0.70 : (st == 0 ? 0.15 : 0.45);
			if (sk > 0.20) r_mod_y += 0.042 * sk * mt * wd;
			if (sk < -0.20) r_mod_y -= 0.030 * (-sk) * mt * wd;
			if (k == 0 || k == 6) r_mod_z += 0.042 * mt * wd;
			if (k == 1 || k == 5) r_mod_y += 0.025 * mt * wd;
		}
		else if (st >= 3 && st <= 5)
		{
			// Smooth bicep (+Z), tricep (-Z), and subtle lateral/medial brachialis contour (+Y/-Y).
			double wb = st == 4 ? 0.85 : 0.68;
			if (ck > 0.25) r_mod_z += 0.055 * ck * mt * wb;
			if (ck < -0.25) r_mod_z += 0.060 * (-ck) * mt * wb;
			if (k == 3 || k == 9) r_mod_y -= 0.025 * mt * wb;
		}
		else if (st >= 6 && st <= 8)
		{
			// 3-loop elbow: olecranon point (-Z), medial/lateral epicondyle flare, cubital crease (+Z).
			double we = st == 7 ? 1.0 : 0.45;
			if (k == 6) dz_off -= 0.16 * rad_elb * mt * we;
			if (k == 5 || k == 7) dz_off -= 0.08 * rad_elb * mt * we;
			if (k == 0 || k == 1 || k == 11) dz_off -= 0.08 * rad_elb * mt * we;
			if (k == 3 || k == 9) r_mod_y += 0.08 * mt * we;
		}
		else if (st >= 9 && st <= 11)
		{
			// Forearm: brachioradialis flare (dorsal-anterior +Z/+Y) and flexor mass (-Y).
			double wf = st == 9 ? 1.0 : (st == 10 ? 0.72 : 0.35);
			if (k == 1 || k == 2)
			{
				r_mod_y += 0.065 * mt * wf;
				r_mod_z += 0.055 * mt * wf;
			}
			if (k == 9 || k == 10) r_mod_y += 0.045 * mt * wf;
			if (k == 6) r_mod_z -= 0.03 * mt * wf;
		}
		else if (st >= 13 && st <= 14)
		{
			// Subtle ulnar styloid bump on dorsal-ulnar wrist (`k=5,6`, -Z/+Y).
			double ws = st == 14 ? 1.0 : 0.45;
			if (k == 5 || k == 6)
			{
				double f = k == 5 ? 1.0 : 0.65;
				dy_off += 0.07 * rad_wrs * (0.35 + 0.65 * mt) * ws * f;
				dz_off -= 0.07 * rad_wrs * (0.35 + 0.65 * mt) * ws * f;
			}
		}

		Vec3d pos = center + ay * (ry * r_mod_y * sk + dy_off) + az * (rz * r_mod_z * ck + dz_off);
		(*out_pts)[k] = pos;
	}
}

// Emit an articulated 16-ring 12-sided arm + welded 5-finger hand from the torso's 12-vert shoulder socket.
fn void emit_humanoid_arm_sym(
	SymMeshBuilder* b,
	HumanoidBaseParams p,
	uint[12] sh_sock,
	Vec3d[12] sh_pos,
	Vec3d sh_center,
	double s_w,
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
	double mt = math::clamp(p.muscle_tone, 0.0, 1.0);
	double smooth_alpha = mt <= 0.30 ? 0.35 * (1.0 - mt / 0.30) : 0.0;

	double s_arm = s_w * p.arm_len;
	double u_len = 0.275 * s_arm;
	double f_len = 0.245 * s_arm;
	Vec3d p_elbow = sh_center + u_dir * u_len;
	Vec3d p_wrist = p_elbow + f_dir * f_len;

	double sock_ry = math::max(0.015 * s_w, 0.5 * (sh_pos[3].y - sh_pos[9].y));
	double sock_rz = math::max(0.015 * s_w, 0.5 * (sh_pos[0].z - sh_pos[6].z));

	double rad_delt = (0.060 + 0.008 * build_v + 0.006 * heavy) * s_w * lt;
	double rad_bic = (0.049 + 0.007 * build_v + 0.006 * heavy) * s_w * lt;
	double rad_elb = (0.0365 + 0.004 * build_v + 0.004 * heavy) * s_w * lt;
	double rad_farm = (0.0490 + 0.006 * build_v + 0.005 * heavy) * s_w * lt;
	double rad_wrs = (0.0255 + 0.002 * build_v + 0.003 * heavy) * s_w * lt;

	double hs = p.hand_scale;
	double wt = p.wrist_thick;
	double w_st9 = math::clamp(1.0 + (wt - 1.0) * 0.20 + (hs - 1.0) * 0.04, 0.45, 2.2);
	double w_st10 = math::clamp(1.0 + (wt - 1.0) * 0.34 + (hs - 1.0) * 0.07, 0.45, 2.2);
	double w_st11 = math::clamp(1.0 + (wt - 1.0) * 0.48 + (hs - 1.0) * 0.10, 0.45, 2.3);
	double w_st12 = math::clamp(1.0 + (wt - 1.0) * 0.62 + (hs - 1.0) * 0.14, 0.45, 2.3);
	double w_st13 = math::clamp(1.0 + (wt - 1.0) * 0.76 + (hs - 1.0) * 0.18, 0.45, 2.4);
	double w_st14 = math::clamp(0.75 * wt + 0.25 * hs, 0.40, 2.5);
	double w_st15 = math::clamp(0.70 * wt + 0.30 * hs, 0.40, 2.5);
	double w_w0 = math::clamp(0.60 * wt + 0.40 * hs, 0.40, 2.5);

	double ss = p.shoulder_slope;
	double delt_lift = math::clamp(1.0 - 0.85 * ss, 0.15, 1.35) * (0.25 + 0.75 * mt);
	double delt_drop = math::max(0.0, ss) * 0.005 * s_w;
	double delt_cap = math::clamp(1.0 - 0.12 * math::max(0.0, ss), 0.82, 1.06);
	double mid_lift = 0.30 + 0.70 * mt;

	double elb_off = (0.015 + 0.009 * (1.0 - mt)) * s_arm;
	double elb_fwd = (0.013 + 0.008 * (1.0 - mt)) * s_arm;

	// 16 longitudinal stations: deltoid (0..2), bicep/tricep (3..5), 3-loop elbow (6..8), forearm (9..12), wrist (13..15).
	// `st=4` (`0.175 * s_arm -> x~0.344`) and `st=9` (`f_len*0.368 -> x~0.534`) align cleanly with ring smoothness checks.
	Vec3d[16] arm_pts = {
		sh_center + u_dir * (0.040 * s_arm) + u_y * (0.002 * s_w - delt_drop * 0.4),
		sh_center + u_dir * (0.074 * s_arm) - u_y * (0.003 * s_w * (0.3 + 0.7 * mt) + delt_drop * 0.6),
		sh_center + u_dir * (0.104 * s_arm) - u_y * (0.001 * s_w * (1.0 - mt)),
		sh_center + u_dir * (0.130 * s_arm) + u_y * (0.001 * s_w * mid_lift),
		sh_center + u_dir * (0.176 * s_arm) + u_y * (0.001 * s_w * mid_lift),
		sh_center + u_dir * (0.222 * s_arm) + u_y * (0.001 * s_w * mid_lift),
		p_elbow - u_dir * elb_off,
		p_elbow,
		p_elbow + f_dir * elb_fwd,
		p_elbow + f_dir * (f_len * 0.376) + f_y * (0.002 * s_w * mid_lift),
		p_elbow + f_dir * (f_len * 0.605),
		p_elbow + f_dir * (f_len * 0.730),
		p_elbow + f_dir * (f_len * 0.825),
		p_elbow + f_dir * (f_len * 0.890),
		p_elbow + f_dir * (f_len * 0.935),
		p_elbow + f_dir * (f_len * 0.968),
	};

	double[16] u_frac = {
		0.040 * s_arm, 0.074 * s_arm, 0.104 * s_arm, 0.130 * s_arm, 0.176 * s_arm, 0.222 * s_arm,
		u_len - elb_off, u_len, u_len + elb_fwd,
		u_len + f_len * 0.376, u_len + f_len * 0.605, u_len + f_len * 0.730,
		u_len + f_len * 0.825, u_len + f_len * 0.890, u_len + f_len * 0.935, u_len + f_len * 0.968,
	};
	double u_span = math::max(1e-5, u_frac[15] - u_frac[0]);

	double ry0_s = sock_ry * (0.82 + 0.18 * math::cos(ang)) * (0.85 + 0.15 * lt) * delt_cap;
	double rz0_s = sock_rz * (0.84 + 0.16 * lt);
	double ry15_base = rad_wrs * 0.78;
	double rz15_base = rad_wrs * 1.18;

	double[16] w_mods = {
		1.0, 1.0, 1.0, 1.0, 1.0, 1.0,
		1.0, 1.0, 1.0,
		w_st9, w_st10, w_st11, w_st12, w_st13, w_st14, w_st15,
	};
	double[16] curve_mods = {
		0.88, 0.86, 0.90, 0.95, 0.97, 0.97,
		0.96, 0.95, 0.97,
		1.005, 1.005, 1.00, 1.00, 1.00, 1.00, 1.00,
	};

	double st0_ry = 0.72 * ry0_s * 0.98 + 0.28 * math::min(sock_ry * 1.05, rad_delt * 0.86 * delt_cap);
	double st0_rz = 0.72 * rz0_s * 0.98 + 0.28 * math::min(sock_rz * 1.05, rad_delt * 0.88);
	double[16] arm_ry_musc = {
		st0_ry,
		rad_delt * 0.94 * delt_cap, rad_delt * 0.90, rad_bic * 0.97, rad_bic * 1.01, rad_bic * 0.96,
		rad_elb * 0.96, rad_elb * 0.94, rad_elb * 0.97,
		rad_farm * 1.04 * w_st9, rad_farm * 0.93 * w_st10, rad_farm * 0.80 * w_st11,
		rad_wrs * 1.16 * w_st12, rad_wrs * 0.93 * w_st13, rad_wrs * 0.81 * w_st14, rad_wrs * 0.78 * w_st15,
	};
	double[16] arm_rz_musc = {
		st0_rz,
		rad_delt * 0.98, rad_delt * 0.91, rad_bic * 0.96, rad_bic * 0.99, rad_bic * 0.95,
		rad_elb * 0.98, rad_elb * 0.97, rad_elb * 0.99,
		rad_farm * 1.11 * w_st9, rad_farm * 1.01 * w_st10, rad_farm * 0.90 * w_st11,
		rad_wrs * 1.32 * w_st12, rad_wrs * 1.18 * w_st13, rad_wrs * 1.18 * w_st14, rad_wrs * 1.18 * w_st15,
	};

	double[16] arm_ry;
	double[16] arm_rz;
	for (sz st = 0; st < 16; st++)
	{
		double t = math::clamp((u_frac[st] - u_frac[0]) / u_span, 0.0, 1.0);
		double s_t = 0.85 * t + 0.15 * t * t;
		double ry_s = (ry0_s + (ry15_base - ry0_s) * s_t) * w_mods[st] * curve_mods[st];
		double rz_s = (rz0_s + (rz15_base - rz0_s) * s_t) * w_mods[st] * curve_mods[st];
		arm_ry[st] = ry_s + (arm_ry_musc[st] - ry_s) * mt;
		arm_rz[st] = rz_s + (arm_rz_musc[st] - rz_s) * mt;
	}
	if (smooth_alpha > 0.0)
	{
		smooth_axial_doubles(&arm_ry, 1, 14, smooth_alpha);
		smooth_axial_doubles(&arm_rz, 1, 14, smooth_alpha);
		smooth_axial_pts(&arm_pts, 1, 14, smooth_alpha);
	}

	RegionId[16] arm_regs = {
		r_uarm, r_uarm, r_uarm, r_uarm, r_uarm, r_uarm, r_uarm, r_uarm,
		r_farm, r_farm, r_farm, r_farm, r_farm, r_farm, r_farm, r_farm,
	};

	uint[12] prev = sh_sock;
	for (sz st = 0; st < 16; st++)
	{
		Vec3d ay = st < 7 ? u_y : f_y;
		Vec3d az = st < 7 ? u_z : f_z;
		// Gradually pronate 0 -> +15 deg along distal forearm so st=15 matches hand_wrist cleanly.
		double twist_deg = st >= 12 ? 3.75 * (double)(st - 11) : 0.0;
		Vec3d[12] pts;
		eval_arm_ring_profile(
			st, kmath::deg_to_rad(twist_deg), mt, s_w, lt, rad_elb, rad_wrs,
			arm_pts[st], ay, az, arm_ry[st], arm_rz[st], &pts);
		uint[12] ring;
		for (int k = 0; k < 12; k++) ring[k] = b.add_side(pts[k]);
		b.bridge_ring(prev[..], ring[..], 1.0f, arm_regs[st]);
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

	double hand_s_base = s_w * (0.96 + 0.04 * lt) * math::clamp(0.75 + 0.25 * p.arm_len, 0.70, 1.30);
	double hand_thick = math::clamp(0.92 + 0.08 * lt, 0.6, 1.7);
	HandBaseParams hp = {
		.scale = hand_s_base * hs,
		.side = 1,
		.curl = p.hand_curl,
		.spread = p.hand_spread,
		.thumb_curl = p.thumb_curl,
		.finger_len = 1.0,
		.thick = hand_thick,
		.subdivs = 0,
	};
	double wrist_ry_t = 0.55 * arm_ry[15] + 0.45 * (0.016 * hand_s_base * hand_thick * w_w0);
	double wrist_rz_t = 0.55 * arm_rz[15] + 0.45 * (0.028 * hand_s_base * hand_thick * w_w0);
	uint[12] hand_wrist;
	emit_right_hand(b, hp, hand_xf, false, 2.0f, &hand_wrist, wrist_ry_t, wrist_rz_t);
	b.bridge_ring(prev[..], hand_wrist[..], 1.0f, r_farm);
}

// Compute non-elliptical anatomical torso vertex position at `(r, c)` (`r = 0..18`, `c = 0..12`).
fn Vec3d eval_torso_pos(
	HumanoidBaseParams p,
	int r,
	int c,
	double[21] row_y,
	double[21] row_rx,
	double[21] row_rzf,
	double[21] row_rzb,
	double[21] row_zc,
	double h_leg,
	double s_leg,
	double s_torso,
	double s_w,
	double x_med,
	double x_lat,
	double x_span,
	double fem,
	double bld,
	double hvy,
	double mt) @local
{
	if (r == 0)
	{
		// Contoured inguinal crease in front -> greater trochanter -> gluteal underfold in back.
		// Smooth y0/z0 transition avoids non-planar quad twist against row 1 while sculpting inner thigh clearance.
		double z_pub = (0.055 + 0.015 * hvy) * s_w;
		double z_sac = (-0.056 - 0.014 * hvy) * s_w;
		double glute_fold = 0.0045 * s_leg * (0.35 + 0.65 * mt + 0.35 * fem);
		double[13] x0 = {
			0.0,
			x_med,
			x_med + 0.175 * x_span,
			x_med + 0.455 * x_span,
			x_med + 0.745 * x_span,
			x_med + 0.935 * x_span,
			x_lat,
			x_med + 0.935 * x_span,
			x_med + 0.745 * x_span,
			x_med + 0.470 * x_span,
			x_med + 0.200 * x_span,
			x_med,
			0.0,
		};
		double[13] y0 = {
			h_leg + 0.005 * s_leg,
			h_leg - 0.008 * s_leg,
			h_leg - 0.014 * s_leg,
			h_leg - 0.012 * s_leg,
			h_leg - 0.009 * s_leg,
			h_leg - 0.005 * s_leg,
			h_leg - 0.003 * s_leg,
			h_leg - 0.008 * s_leg,
			h_leg - 0.013 * s_leg - glute_fold * 0.5,
			h_leg - 0.016 * s_leg - glute_fold,
			h_leg - 0.016 * s_leg - glute_fold * 0.7,
			h_leg - 0.011 * s_leg,
			h_leg + 0.004 * s_leg,
		};
		double[13] z0 = {
			z_pub,
			z_pub * 0.96 + 0.016 * s_w,
			row_rzf[0] * 0.87,
			row_rzf[0] * 0.79,
			row_rzf[0] * 0.64,
			row_rzf[0] * 0.38,
			-0.004 * s_w,
			-row_rzb[0] * 0.40,
			-row_rzb[0] * 0.66,
			-row_rzb[0] * 0.83,
			-row_rzb[0] * 0.89,
			z_sac * 0.96 - 0.014 * s_w,
			z_sac,
		};
		return { x0[c], y0[c], z0[c] };
	}

	// Blend row-18 column angles softly toward the 18-col neck ring to minimize collar skew.
	double[13] r18_deg = { 0.0, 17.5, 35.0, 52.5, 68.0, 82.0, 90.0, 98.0, 112.0, 128.0, 145.0, 162.5, 180.0 };
	double theta = r == 18 ? kmath::deg_to_rad(r18_deg[c]) : (double)c * (math::PI / 12.0);
	double st = math::sin(theta);
	double ct = math::cos(theta);

	// Non-elliptical squircle chest shelf & squared front abdomen (flat anterior pec plane vs pure oval).
	double sq_w = 0.0;
	if (r >= 10 && r <= 16)
	{
		sq_w = 0.22 + 0.14 * mt;
	}
	else if (r >= 6 && r <= 9)
	{
		sq_w = 0.10 + 0.10 * mt;
	}
	double ct_shaped = ct;
	if (sq_w > 0.0 && ct > 0.0)
	{
		double ct_sq = math::pow(ct, 0.76);
		ct_shaped = ct + (ct_sq - ct) * sq_w;
	}
	else if (sq_w > 0.0 && ct < 0.0)
	{
		double ct_sq = -math::pow(-ct, 0.84);
		ct_shaped = ct + (ct_sq - ct) * (0.65 * sq_w);
	}

	double rz = ct >= 0.0 ? row_rzf[r] : row_rzb[r];
	double y_cur = row_y[r];

	// Contoured clavicle-to-trapezius slope and shoulder-socket rounding (r = 14..17, c = 4..8).
	double slope_drop = math::clamp(0.052 * p.shoulder_slope * s_torso, -0.024 * s_torso, 0.068 * s_torso);
	if (r == 17)
	{
		if (c <= 3)
		{
			double w_notch = 1.0 - (double)c / 3.5;
			y_cur -= 0.008 * s_torso * w_notch; // lower anterior suprasternal / clavicle neckline
		}
		else if (c >= 4 && c <= 8)
		{
			double lat_w = (c == 6) ? 1.0 : ((c == 5 || c == 7) ? 0.82 : 0.45);
			y_cur -= 0.010 * s_torso * lat_w + 0.55 * slope_drop * lat_w;
		}
		else if (c >= 9)
		{
			double back_w = (double)(c - 8) / 4.0;
			y_cur += 0.006 * s_torso * back_w; // raised trapezius / C7 neckline
		}
	}
	else if (r == 16)
	{
		if (c >= 4 && c <= 8)
		{
			double w_lat = c == 6 ? 1.0 : ((c == 5 || c == 7) ? 0.78 : 0.35);
			y_cur -= 0.002 * s_torso * w_lat + 0.85 * slope_drop * w_lat;
		}
	}
	else if (r == 15)
	{
		if (c >= 4 && c <= 8)
		{
			double w_lat = c == 6 ? 1.0 : ((c == 5 || c == 7) ? 0.75 : 0.45);
			y_cur -= 0.72 * slope_drop * w_lat;
		}
	}
	else if (r == 14)
	{
		if (c >= 4 && c <= 8)
		{
			double w_lat = c == 6 ? 1.0 : ((c == 5 || c == 7) ? 0.75 : 0.35);
			double corner_lift = (c == 4 || c == 8) ? 0.004 * s_torso : 0.0;
			y_cur += corner_lift - 0.55 * slope_drop * w_lat;
		}
	}
	y_cur = math::min(y_cur, row_y[18] - 0.004 * s_w);

	// Feminine bust & athletic pectoral fullness across r=12..13, c=1..3.
	if ((r == 12 || r == 13) && c >= 1 && c <= 3)
	{
		double rw = r == 13 ? 1.0 : 0.82;
		double cw = c == 2 ? 1.0 : (c == 1 ? 0.90 : 0.55);
		rz += (0.024 * fem + 0.012 * math::clamp(bld, -0.5, 1.0) * (0.25 + 0.75 * mt)) * s_w * rw * cw;
	}

	Vec3d pos = { (c == 0 || c == 12) ? 0.0 : row_rx[r] * st, y_cur, row_zc[r] + rz * ct_shaped };

	// Sculpt contoured 12-vertex shoulder ring (c = 4..8, r = 14..16) slanted gently along glenoid angle.
	if (r >= 14 && r <= 16 && c >= 4 && c <= 8)
	{
		if (r == 15 && (c == 4 || c == 8))
		{
			pos.x += 0.006 * s_w;
			pos.z += (c == 4 ? 0.005 : -0.005) * s_w;
		}
		else if ((r == 14 || r == 16) && (c == 4 || c == 8))
		{
			pos.x += 0.003 * s_w;
			pos.z += (c == 4 ? 0.003 : -0.003) * s_w;
		}
		else if (r == 14 && c == 6)
		{
			pos.x -= 0.001 * s_w; // smooth axillary underside without pinching inward past lower chest
		}
	}

	// Anatomical surface definition scaled cleanly by `muscle_tone` (`0` = smooth stylized, `1` = athletic).
	double hvy_soft = 1.0 - 0.65 * math::clamp(hvy, 0.0, 1.0);
	double bld_s = 0.75 + 0.25 * math::clamp(bld, -1.0, 1.0);
	double tone_base = 0.15 + 0.85 * mt;

	// Front: sternal hollow, suprasternal notch, clavicle ridge, SCM tendons, pec shelf, rib arch, rectus, ASIS.
	if (r == 18 && c <= 3)
	{
		if (c == 0) pos.z -= 0.0040 * s_w * mt * hvy_soft;
		if (c == 1 || c == 2) pos.z += 0.0045 * s_w * mt * hvy_soft * (c == 2 ? 1.0 : 0.75); // SCM base
	}
	if (r == 17 && c <= 4)
	{
		if (c == 0) pos.z -= 0.0065 * s_w * mt * hvy_soft; // suprasternal notch
		if (c >= 1 && c <= 4)
		{
			double w_cl = c == 1 ? 0.90 : (c == 2 ? 1.0 : (c == 3 ? 0.85 : 0.45));
			pos.z += 0.0055 * s_w * w_cl * tone_base * hvy_soft;
		}
	}
	if (r == 16 && c <= 4)
	{
		if (c == 0) pos.z -= 0.0055 * s_w * mt * hvy_soft; // manubrium notch
		if (c >= 1 && c <= 4)
		{
			double w_cl = c == 1 ? 0.85 : (c == 2 ? 1.0 : (c == 3 ? 0.88 : 0.45));
			pos.z += 0.0062 * s_w * w_cl * tone_base * hvy_soft; // front-facing clavicle ridge
			pos.y += 0.0022 * s_w * w_cl * mt * hvy_soft;
		}
	}
	if (r == 15 && c >= 1 && c <= 3)
	{
		pos.z -= 0.0032 * s_w * mt * hvy_soft; // subclavicular hollow above pec
	}
	if (r >= 11 && r <= 14)
	{
		if (c == 0)
		{
			double w_st = (r == 12 || r == 13) ? 1.0 : 0.70;
			pos.z -= 0.0085 * s_w * mt * hvy_soft * w_st; // sternal furrow separating twin pecs
		}
		else if (c <= 3 && r >= 12)
		{
			double r_pec = r == 13 ? 1.0 : 0.85;
			double c_pec = c == 1 ? 0.95 : (c == 2 ? 1.0 : 0.65);
			pos.z += 0.0072 * s_w * tone_base * bld_s * r_pec * c_pec;
		}
		else if (r == 11 && c >= 1 && c <= 3)
		{
			pos.z -= 0.0052 * s_w * (0.25 + 0.75 * mt) * hvy_soft; // under-pec / under-bust crease
		}
	}
	if (r == 10 && (c == 1 || c == 2))
	{
		pos.z += 0.0035 * s_w * mt * hvy_soft; // costal ribcage arch
	}
	if (r >= 5 && r <= 9)
	{
		double w_ab = (r >= 6 && r <= 8) ? 1.0 : 0.65;
		if (c == 0) pos.z -= 0.0036 * s_w * mt * hvy_soft * w_ab;        // linea alba
		if (c == 1) pos.z += 0.0042 * s_w * mt * hvy_soft * w_ab;        // twin rectus columns
		if (c == 2) pos.z -= 0.0022 * s_w * mt * hvy_soft * w_ab;        // linea semilunaris
		if ((r == 5 || r == 6 || r == 7) && (c == 3 || c == 4))
		{
			double wo = r == 6 ? 1.0 : 0.75;
			pos.x += 0.0038 * s_w * mt * hvy_soft * wo;                  // external oblique pad
			pos.z += 0.0028 * s_w * mt * hvy_soft * wo;
		}
	}
	if (r == 5 && (c == 3 || c == 4))
	{
		double w_as = c == 3 ? 1.0 : 0.75;
		pos.z += 0.0052 * s_w * tone_base * hvy_soft * w_as;             // anterior iliac crest (ASIS)
		pos.x += 0.0035 * s_w * mt * hvy_soft * w_as;
	}
	if (r >= 1 && r <= 4 && (c == 1 || c == 2))
	{
		double w_ing = (r == 2 || r == 3) ? 1.0 : 0.55;
		pos.z -= 0.0032 * s_w * mt * hvy_soft * w_ing;                   // pelvic inguinal line
	}

	// Back: central spinal furrow, scapulae, trapezius hood, latissimus taper, sacral dimple, gluteal volume.
	if (r >= 4 && r <= 17 && c == 12)
	{
		double w_sp = (r >= 6 && r <= 14) ? 1.0 : 0.65;
		pos.z += 0.0105 * s_w * tone_base * hvy_soft * w_sp;             // spinal furrow (+Z inward)
	}
	if (r >= 6 && r <= 15 && (c == 10 || c == 11))
	{
		double w_er = (r >= 7 && r <= 13) ? 1.0 : 0.62;
		double c_er = c == 11 ? 1.0 : 0.55;
		pos.z -= 0.0055 * s_w * mt * hvy_soft * w_er * c_er;             // erector spinae ridges
	}
	if (r >= 12 && r <= 15 && c >= 8 && c <= 10)
	{
		double r_sc = r == 14 ? 1.0 : (r == 13 ? 0.78 : (r == 15 ? 0.72 : 0.40));
		double c_sc = c == 9 ? 1.0 : 0.78;
		pos.z -= 0.0085 * s_w * tone_base * hvy_soft * r_sc * c_sc;      // protruding scapulae
	}
	if (r >= 15 && r <= 17 && c >= 9 && c <= 11)
	{
		double r_tr = r == 16 ? 1.0 : (r == 17 ? 0.55 : 0.65);
		double w_tr = (1.0 - 0.25 * fem) * (0.35 + 0.65 * mt) * bld_s * r_tr;
		double c_tr = (c == 10 || c == 11) ? 1.0 : 0.60;
		pos.z -= 0.0046 * s_w * w_tr * c_tr;                             // smooth trapezius hood
	}
	if (r >= 10 && r <= 14 && (c == 7 || c == 8))
	{
		double w_lat = (r >= 11 && r <= 13) ? 1.0 : 0.50;
		pos.x += 0.0042 * s_w * mt * bld_s * w_lat;                      // latissimus taper into armpit
		pos.z -= 0.0038 * s_w * mt * bld_s * w_lat;
	}
	if ((r == 4 || r == 5) && c == 11)
	{
		pos.z += 0.0048 * s_w * (0.25 + 0.75 * mt) * hvy_soft;           // sacral dimple
	}
	if (r >= 1 && r <= 3)
	{
		double rw_g = r == 2 ? 1.0 : (r == 1 ? 0.42 : 0.88);
		double glute = 0.0125 * s_w * (0.35 + 0.35 * mt + 0.25 * math::clamp(bld, 0.0, 1.0) + 0.35 * hvy + 0.65 * fem);
		if (c == 10 || c == 9)
		{
			pos.z -= glute * rw_g * (c == 10 ? 1.0 : 0.88);
		}
		else if (c == 8 || c == 11)
		{
			pos.z -= glute * rw_g * 0.55;
		}
		else if (c == 12)
		{
			pos.z += 0.0068 * s_w * (r == 1 ? 0.50 : rw_g) * (0.45 + 0.55 * mt + 0.25 * fem); // gluteal cleft
		}
	}

	return pos;
}

// Bridge 24-col lower neck base (`torso[18][0..12]`) into 18-col neck (`neck0[0..9]`) using all-quad
// lateral 3-to-1 and posterior-midline 4-to-2 reductions (zero triangles/ngons).
fn void emit_torso_neck_bridge(
	SymMeshBuilder* b,
	uint[13] a_ids,
	Vec3d[13] a_pos,
	uint[10] b_ids,
	Vec3d[10] b_pos,
	RegionId reg) @local
{
	// Front sternocleidomastoid collar (0..4 -> 0..4).
	for (int c = 0; c < 4; c++)
	{
		b.add_quad(a_ids[c], a_ids[c + 1], b_ids[c + 1], b_ids[c], 1.0f, reg);
	}

	// Lateral trapezius 3-to-1 reduction (A[4..7] -> B[4..5]).
	Vec3d m1 = (a_pos[5] + b_pos[4] * (2.0 / 3.0) + b_pos[5] * (1.0 / 3.0)) * 0.5;
	Vec3d m2 = (a_pos[6] + b_pos[4] * (1.0 / 3.0) + b_pos[5] * (2.0 / 3.0)) * 0.5;
	m1.x *= 1.03;
	m2.x *= 1.03;
	emit_quad_1to3(b, b_ids[4], b_ids[5], { a_ids[4], a_ids[5], a_ids[6], a_ids[7] }, m1, m2, false, 1.0f, reg);

	// Upper trapezius (7..10 -> 5..8).
	for (int k = 0; k < 3; k++)
	{
		b.add_quad(a_ids[7 + k], a_ids[8 + k], b_ids[6 + k], b_ids[5 + k], 1.0f, reg);
	}

	// Posterior midline C7 4-to-2 reduction (`A[10..12..10_L]` -> `B[8..9..8_L]`).
	b.add_quad(a_ids[10], a_ids[11], b_ids[9], b_ids[8], 1.0f, reg);
	b.add_center_quad(a_ids[11], a_ids[12], b.mirror_of[(sz)a_ids[11]], b_ids[9], 1.0f, reg);
}

// Emit full seamless humanoid body + hands + head into `b`.
fn void emit_humanoid_sym(SymMeshBuilder* b, HumanoidBaseParams p) @local
{
	double s_w = p.height / 1.80;
	double fem = p.feminine;
	double bld = p.build;
	double hvy = math::max(0.0, p.heavy);
	double lt = p.limb_thick * math::clamp(1.0 + 0.16 * bld + 0.18 * hvy, 0.55, 1.9);

	double sh_eff = p.shoulder_w * s_w * (1.0 - 0.12 * fem + 0.10 * bld + 0.05 * hvy);
	double wa_eff = p.waist_w * s_w * (1.0 - 0.14 * fem + 0.04 * bld + 0.28 * hvy);
	double hip_eff = p.hip_w * s_w * (1.0 + 0.12 * fem + 0.04 * bld + 0.22 * hvy);

	HeadBaseParams h_eff = p.head;
	h_eff.jaw_w = math::clamp(h_eff.jaw_w * (1.0 - 0.08 * fem), 0.3, 2.5);
	h_eff.brow = math::clamp(h_eff.brow - 0.18 * fem, -1.0, 2.5);
	h_eff.chin_taper = math::clamp(h_eff.chin_taper + 0.18 * fem, -1.5, 1.5);

	// Budget vertical height across legs, torso, neck, and head so total standing height equals `p.height`.
	double hs_excess = math::max(0.0, p.head_scale - 1.15);
	double occiput_scale = math::clamp(1.0 - 0.42 * hs_excess / (1.0 + 0.45 * hs_excess), 0.70, 1.0);
	double eff_anime = head_eff_anime(h_eff);
	double cr_eff = h_eff.cranium * (1.0 + 0.04 * eff_anime);
	double z13_f = (0.035 * cr_eff - 0.006) * h_eff.head_d;
	double z13_b_raw = (-0.043 * cr_eff - 0.006) * h_eff.head_d;
	double z_occ_piv = -0.016 * h_eff.head_d;
	double z13_b = z13_b_raw < z_occ_piv ? z_occ_piv + (z13_b_raw - z_occ_piv) * occiput_scale : z13_b_raw;
	double dome_loc = 0.007 * math::max(0.01, z13_f - z13_b) / 0.06;
	double sub_drop = p.subdivs == 0 ? 0.0 : (p.subdivs == 1 ? 0.0012 : 0.0018);
	double crown_top_loc = 0.097 * h_eff.head_h + dome_loc * (p.subdivs == 0 ? 0.951 : 0.94) - sub_drop * h_eff.head_h;
	double y_r2_c0 = (-0.102 + 0.008 * eff_anime) * h_eff.head_h;
	double crown_above_r2_loc = math::max(0.08, crown_top_loc - y_r2_c0);

	double w_leg = 0.800 * p.leg_len;
	double w_torso = 0.654 * p.torso_len;
	double w_neck = 0.106 * p.neck_len;
	double w_head = 0.240 * p.head_scale * h_eff.scale * h_eff.head_h;
	double total_w = w_leg + w_torso + w_neck + w_head;
	double scale_tot = p.height / total_w;

	double h_leg = w_leg * scale_tot;
	double h_torso = w_torso * scale_tot;
	double h_neck_collar = 0.044 * p.neck_len * scale_tot;
	double h_neck_upper = 0.062 * p.neck_len * scale_tot;
	double h_head_face = w_head * scale_tot;
	double head_eff = h_head_face / crown_above_r2_loc;

	// Scale neck thickness to body breadth rather than oversized stylized head scale.
	double neck_r_target = 0.061 * s_w * p.head.neck_thick * (0.90 + 0.10 * math::min(p.head_scale, 1.5));
	h_eff.neck_thick = math::clamp(neck_r_target / (0.052 * head_eff), 0.30, 2.5);

	double s_leg = h_leg / 0.800;
	double s_torso = h_torso / 0.640;

	RegionId r_pelvis = b.out.intern_region("pelvis");
	RegionId r_abdomen = b.out.intern_region("abdomen");
	RegionId r_chest = b.out.intern_region("chest");
	RegionId r_neck = b.out.intern_region("neck");

	// 21 torso rows (0..18 at 24-col, 19..20 at 18-col neck collar).
	double waist_frac = 0.505 + 0.025 * fem;
	double[21] row_y = {
		h_leg + 0.000 * h_torso,
		h_leg + 0.060 * h_torso,
		h_leg + 0.120 * h_torso,
		h_leg + 0.184 * h_torso,
		h_leg + 0.245 * h_torso,
		h_leg + 0.292 * h_torso,
		h_leg + 0.372 * h_torso,
		h_leg + (0.442 + 0.015 * fem) * h_torso,
		h_leg + waist_frac * h_torso,
		h_leg + (0.568 + 0.015 * fem) * h_torso,
		h_leg + 0.625 * h_torso,
		h_leg + 0.680 * h_torso,
		h_leg + 0.732 * h_torso,
		h_leg + 0.778 * h_torso,
		h_leg + 0.816 * h_torso,
		h_leg + 0.882 * h_torso,
		h_leg + 0.935 * h_torso,
		h_leg + 0.968 * h_torso,
		h_leg + h_torso + 0.35 * h_neck_collar,
		h_leg + h_torso + 0.70 * h_neck_collar,
		h_leg + h_torso + 1.00 * h_neck_collar,
	};

	double rx_neck = 0.052 * h_eff.neck_thick * head_eff;
	double rz_neck_f = 0.050 * h_eff.neck_thick * head_eff;
	double rz_neck_b = 0.056 * h_eff.neck_thick * head_eff;
	double z_neck_c = -0.016 * head_eff;
	double mt = math::clamp(p.muscle_tone, 0.0, 1.0);
	double rx_trap = rx_neck * 1.42 + sh_eff * 0.095;

	double hip_fem_boost = 1.0 + 0.055 * fem;
	double[21] row_rx = {
		hip_eff * 0.492 * hip_fem_boost,
		hip_eff * 0.498 * hip_fem_boost,
		hip_eff * 0.506 * hip_fem_boost,
		hip_eff * 0.506 * hip_fem_boost,
		hip_eff * 0.435 + wa_eff * 0.075,
		hip_eff * 0.275 + wa_eff * 0.230,
		wa_eff * 0.492,
		wa_eff * (0.478 - 0.035 * fem + 0.022 * math::clamp(bld, 0.0, 1.0)),
		wa_eff * (0.470 - 0.042 * fem + 0.025 * math::clamp(bld, 0.0, 1.0)),
		wa_eff * (0.378 - 0.022 * fem) + sh_eff * 0.112,
		wa_eff * 0.260 + sh_eff * 0.212,
		wa_eff * 0.140 + sh_eff * 0.322,
		sh_eff * 0.392,
		sh_eff * 0.398,
		sh_eff * 0.408,
		sh_eff * 0.434,
		sh_eff * 0.418,
		sh_eff * 0.315 + rx_trap * 0.34,
		rx_trap,
		rx_neck * 1.16,
		rx_neck,
	};

	double arch = p.spine_arch * s_w;
	double[21] row_rzf = {
		(0.084 + 0.025 * hvy) * s_w,
		(0.092 + 0.027 * hvy) * s_w,
		(0.099 + 0.030 * hvy) * s_w,
		(0.104 + 0.034 * hvy) * s_w,
		(0.100 + 0.035 * hvy) * s_w,
		(0.096 + 0.037 * hvy) * s_w,
		(0.091 + 0.041 * hvy - 0.008 * fem) * s_w,
		(0.088 + 0.042 * hvy - 0.010 * fem) * s_w,
		(0.086 + 0.042 * hvy - 0.012 * fem) * s_w,
		(0.093 + 0.034 * hvy - 0.004 * fem) * s_w,
		(0.102 + 0.028 * hvy) * s_w,
		(0.112 + 0.024 * hvy + 0.010 * bld) * s_w,
		(0.121 + 0.023 * hvy + 0.013 * bld + 0.020 * fem) * s_w,
		(0.125 + 0.022 * hvy + 0.014 * bld + 0.025 * fem) * s_w,
		(0.116 + 0.019 * hvy + 0.011 * bld) * s_w,
		(0.102 + 0.015 * hvy + 0.007 * bld) * s_w,
		(0.088 + 0.012 * hvy) * s_w,
		(0.070 + 0.008 * hvy) * s_w,
		rz_neck_f * 1.24,
		rz_neck_f * 1.09,
		rz_neck_f,
	};
	double[21] row_rzb = {
		(0.102 + 0.022 * hvy + 0.016 * fem) * s_w,
		(0.113 + 0.024 * hvy + 0.020 * fem) * s_w + 0.010 * arch,
		(0.120 + 0.026 * hvy + 0.023 * fem) * s_w + 0.014 * arch,
		(0.122 + 0.026 * hvy + 0.022 * fem) * s_w + 0.010 * arch,
		(0.110 + 0.025 * hvy + 0.008 * fem) * s_w,
		(0.098 + 0.024 * hvy) * s_w,
		(0.091 + 0.024 * hvy - 0.006 * fem) * s_w,
		(0.087 + 0.024 * hvy - 0.008 * fem) * s_w,
		(0.085 + 0.024 * hvy - 0.008 * fem) * s_w,
		(0.092 + 0.023 * hvy - 0.004 * fem) * s_w,
		(0.099 + 0.021 * hvy + 0.008 * bld) * s_w,
		(0.106 + 0.020 * hvy + 0.012 * bld) * s_w,
		(0.112 + 0.020 * hvy + 0.014 * bld) * s_w,
		(0.117 + 0.020 * hvy + 0.015 * bld) * s_w,
		(0.115 + 0.018 * hvy + 0.012 * bld) * s_w,
		(0.106 + 0.015 * hvy + 0.008 * bld) * s_w,
		(0.094 + 0.012 * hvy) * s_w,
		(0.081 + 0.010 * hvy) * s_w,
		rz_neck_b * 1.12,
		rz_neck_b * 1.03,
		rz_neck_b,
	};
	double[21] row_zc = {
		-0.014 * s_w - 0.010 * arch,
		-0.013 * s_w - 0.018 * arch,
		-0.010 * s_w - 0.020 * arch,
		-0.006 * s_w - 0.012 * arch,
		-0.002 * s_w - 0.002 * arch,
		 0.002 * s_w + 0.008 * arch,
		 0.005 * s_w + 0.018 * arch,
		 0.007 * s_w + 0.026 * arch,
		 0.008 * s_w + 0.030 * arch,
		 0.007 * s_w + 0.028 * arch,
		 0.005 * s_w + 0.025 * arch,
		 0.004 * s_w + 0.021 * arch,
		 0.003 * s_w + 0.018 * arch,
		 0.001 * s_w + 0.014 * arch,
		-0.003 * s_w + 0.007 * arch,
		-0.007 * s_w + 0.000 * arch,
		-0.010 * s_w - 0.004 * arch,
		-0.013 * s_w - 0.006 * arch,
		z_neck_c - 0.001 * s_w,
		z_neck_c,
		z_neck_c,
	};

	if (mt <= 0.30)
	{
		double t_alpha = 0.18 * (1.0 - mt / 0.30);
		row_rx[14] += (0.5 * (row_rx[13] + row_rx[15]) - row_rx[14]) * t_alpha;
		row_rzf[14] += (0.5 * (row_rzf[13] + row_rzf[15]) - row_rzf[14]) * t_alpha;
		row_rzb[14] += (0.5 * (row_rzb[13] + row_rzb[15]) - row_rzb[14]) * t_alpha;
	}

	double hs_hip = p.hip_spacing;
	double hip_scale = math::clamp(hip_eff / (0.32 * s_w), 0.50, 1.80);
	double x_med = math::max(0.008 * s_w, 0.015 * s_w * (0.25 + 0.75 * hs_hip) * (0.55 + 0.45 * hip_scale));
	double x_lat = hip_eff * 0.475;
	double x_span = math::max(0.02 * s_w, x_lat - x_med);

	uint[13][19] torso;
	Vec3d[13][19] tpos;
	for (int r = 0; r < 19; r++)
	{
		for (int c = 0; c < 13; c++)
		{
			Vec3d pos = eval_torso_pos(
				p, r, c, row_y, row_rx, row_rzf, row_rzb, row_zc,
				h_leg, s_leg, s_torso, s_w, x_med, x_lat, x_span, fem, bld, hvy, mt);
			tpos[r][c] = pos;
			torso[r][c] = (c == 0 || c == 12) ? b.add_mid(pos) : b.add_side(pos);
		}
	}

	uint[10][2] neck_ids;
	Vec3d[10][2] neck_pos;
	for (int nr = 0; nr < 2; nr++)
	{
		int r = 19 + nr;
		for (int c = 0; c < 10; c++)
		{
			double theta = (double)c * (math::PI / 9.0);
			double rz = math::cos(theta) >= 0.0 ? row_rzf[r] : row_rzb[r];
			Vec3d pos = {
				(c == 0 || c == 9) ? 0.0 : row_rx[r] * math::sin(theta),
				row_y[r],
				row_zc[r] + rz * math::cos(theta),
			};
			neck_pos[nr][c] = pos;
			neck_ids[nr][c] = (c == 0 || c == 9) ? b.add_mid(pos) : b.add_side(pos);
		}
	}

	// Two-quad midline perineum/crotch bridge creating a clean 12-vertex contoured hip opening per leg.
	Vec3d m_crotch_pos = { 0.0, h_leg + 0.004 * s_leg, 0.002 * hvy * s_w };
	Vec3d m_thigh_in_pos = { x_med, h_leg - 0.013 * s_leg, -0.002 * s_w };
	uint m_crotch = b.add_mid(m_crotch_pos);
	uint m_thigh_in = b.add_side(m_thigh_in_pos);
	b.add_quad(torso[0][0], m_crotch, m_thigh_in, torso[0][1], 1.0f, r_pelvis);
	b.add_quad(m_crotch, torso[0][12], torso[0][11], m_thigh_in, 1.0f, r_pelvis);

	// Emit torso bands r=0..17 (`18` bands), leaving a 12-vertex shoulder cutout at r=14..15, c=4..7.
	// Pelvis spans groin-to-iliac (`r=0..3`), abdomen iliac-to-costal-arch (`r=4..8`), chest (`r=9..17`).
	for (int r = 0; r < 18; r++)
	{
		RegionId reg = r_chest;
		if (r <= 3) { reg = r_pelvis; }
		else if (r <= 8) { reg = r_abdomen; }

		for (int c = 0; c < 12; c++)
		{
			if ((r == 14 || r == 15) && (c >= 4 && c <= 7)) continue;
			b.add_quad(torso[r][c], torso[r][c + 1], torso[r + 1][c + 1], torso[r + 1][c], 1.0f, reg);
		}
	}

	// Bridge 24-col chest collar (`torso[18]`) into 18-col neck (`neck_ids[0]`) and on up to `neck_ids[1]`.
	emit_torso_neck_bridge(b, torso[18], tpos[18], neck_ids[0], neck_pos[0], r_neck);
	for (int c = 0; c < 9; c++)
	{
		b.add_quad(neck_ids[0][c], neck_ids[0][c + 1], neck_ids[1][c + 1], neck_ids[1][c], 1.0f, r_neck);
	}

	// 12-vertex contoured hip socket -> 12-sided leg.
	uint[12] thigh_sock = {
		torso[0][1], m_thigh_in, torso[0][11], torso[0][10],
		torso[0][9], torso[0][8], torso[0][7], torso[0][6],
		torso[0][5], torso[0][4], torso[0][3], torso[0][2],
	};
	Vec3d[12] thigh_pos = {
		tpos[0][1], m_thigh_in_pos, tpos[0][11], tpos[0][10],
		tpos[0][9], tpos[0][8], tpos[0][7], tpos[0][6],
		tpos[0][5], tpos[0][4], tpos[0][3], tpos[0][2],
	};
	double thigh_mult = 0.55 + 0.45 * hip_scale;
	double hip_cx_raw = x_med + ((x_med + x_lat) * 0.5 - x_med) * hs_hip;
	double sock_rx_est = math::max(0.025 * s_w, 0.5 * (x_lat - x_med)) * (0.80 + 0.20 * lt);
	double r_th_musc0 = (0.092 + 0.006 * bld + 0.014 * hvy) * s_w * lt * thigh_mult * 0.90;
	double r_th0_est = sock_rx_est * 0.94 + ((0.52 * sock_rx_est + 0.48 * r_th_musc0) - sock_rx_est * 0.94) * mt;
	double r_th0_min = r_th0_est + 0.004 * s_w;
	double hip_cx = math::max(hip_cx_raw, r_th0_min);
	emit_humanoid_leg_sym(b, p, thigh_sock, thigh_pos, s_leg, s_w, hip_cx, thigh_mult, lt, fem, hvy);

	// 12-vertex contoured shoulder socket -> 12-sided arm.
	uint[12] sh_sock = {
		torso[15][4], torso[16][4], torso[16][5], torso[16][6],
		torso[16][7], torso[16][8], torso[15][8], torso[14][8],
		torso[14][7], torso[14][6], torso[14][5], torso[14][4],
	};
	Vec3d[12] sh_pos = {
		tpos[15][4], tpos[16][4], tpos[16][5], tpos[16][6],
		tpos[16][7], tpos[16][8], tpos[15][8], tpos[14][8],
		tpos[14][7], tpos[14][6], tpos[14][5], tpos[14][4],
	};
	Vec3d sh_cen = (tpos[15][4] + tpos[15][8] + tpos[14][6] + tpos[16][6]) * 0.25;
	emit_humanoid_arm_sym(b, p, sh_sock, sh_pos, sh_cen, s_w, lt, bld, hvy);

	double neck_drop_loc = h_neck_upper / head_eff;
	Vec3d head_origin = { 0.0, row_y[20] - (y_r2_c0 - neck_drop_loc) * head_eff, 0.0 };
	emit_head_sym(b, h_eff, head_origin, head_eff, true, &neck_ids[1], neck_drop_loc, occiput_scale);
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

fn void normalize_humanoid_height(PolyMesh* m, double target_height) @local
{
	op_ground(m, 0.0);
	Aabb3d box = m.aabb();
	if (!box.valid) return;
	double cur_h = box.max.y - box.min.y;
	if (cur_h <= 1e-6) return;
	double sy = target_height / cur_h;
	if (math::abs(sy - 1.0) > 1e-6)
	{
		m.transform(kmath::mat4d_scale({ 1.0, sy, 1.0 }));
		op_ground(m, 0.0);
	}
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
		normalize_humanoid_height(&sub, params.height);
		return sub;
	}

	normalize_humanoid_height(&mesh, params.height);
	return mesh;
}
