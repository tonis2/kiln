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
	uint[8]* out_wrist,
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

	// Ring W0 (x = 0.000): 8-vertex oval wrist base.
	double[4] w0_z = { 0.028 * s * th * w0_z_scale, 0.010 * s * th * w0_z_scale, -0.010 * s * th * w0_z_scale, -0.028 * s * th * w0_z_scale };
	double[4] w0_y = { 0.009 * s * th * w0_y_scale, 0.016 * s * th * w0_y_scale,  0.016 * s * th * w0_y_scale,  0.009 * s * th * w0_y_scale };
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
	double[4] w1_z = { 0.033 * s * th * w1_z_scale, 0.011 * s * w1_z_scale, -0.011 * s * w1_z_scale, -0.030 * s * th * w1_z_scale };
	double[4] w1_yt = { 0.0085 * s * th * w1_y_scale, 0.0155 * s * th * w1_y_scale, 0.0150 * s * th * w1_y_scale, 0.008 * s * th * w1_y_scale };
	double[4] w1_yb = { -0.0090 * s * th * w1_y_scale, -0.0155 * s * th * w1_y_scale, -0.0150 * s * th * w1_y_scale, -0.0085 * s * th * w1_y_scale };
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

// Keep a skin vertex outside the eyeball clearance sphere without reversing vertical row order.
fn Vec3d enforce_eye_clearance(Vec3d lp, HeadEyeSpec eye, int r, int c, double head_w, double min_mult) @local
{
	Vec3d d = lp - eye.center;
	double min_clear = eye.r_ball * min_mult;
	if (d.length_sq() >= min_clear * min_clear) return lp;

	double dxy2 = d.x * d.x + d.y * d.y;
	if ((r <= 7 || r >= 9) && lp.z >= eye.center.z - 0.30 * eye.r_ball && dxy2 < min_clear * min_clear)
	{
		double need_z = math::sqrt(min_clear * min_clear - dxy2);
		lp.z = math::max(lp.z, eye.center.z + need_z);
		return lp;
	}

	// Preserve row elevation `y` while pushing out radially in X/Z around orbital corners and temple.
	double req_xz2 = min_clear * min_clear - d.y * d.y;
	if (req_xz2 > 0.0)
	{
		double cur_xz = math::sqrt(d.x * d.x + d.z * d.z);
		double req_xz = math::sqrt(req_xz2);
		if (cur_xz > 1e-8)
		{
			lp.x = eye.center.x + d.x / cur_xz * req_xz;
			lp.z = eye.center.z + d.z / cur_xz * req_xz;
		}
		else
		{
			lp.z = eye.center.z + req_xz;
		}
		if (c == 1 && lp.x < 0.004 * head_w)
		{
			lp.x = 0.004 * head_w;
			double dx = lp.x - eye.center.x;
			double rem = req_xz2 - dx * dx;
			if (rem > 0.0) lp.z = eye.center.z + math::sqrt(rem);
		}
		return lp;
	}

	Vec3d dir = d.length() > 1e-8 ? d.normalize() : (Vec3d){ 0.0, 0.0, 1.0 };
	return eye.center + dir * min_clear;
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

	HeadEyeSpec eye = compute_head_eye_spec(p);
	double neck_drop = neck_drop_override > 0.0
		? neck_drop_override
		: (open_neck ? 0.072 : 0.082) * p.head_h;

	Vec3d[10][14] loc_pos;
	double z_occ_pivot = -0.016 * p.head_d;
	for (int r = 0; r < 14; r++)
	{
		double damp_w = r <= 1 ? 0.0 : (r == 2 ? 0.60 : 1.0);
		double row_occ_scale = 1.0 - (1.0 - occiput_scale) * damp_w;
		for (int c = 0; c < 10; c++)
		{
			Vec3d lp = head_grid_pos(p, eye, r, c, neck_drop);
			if (row_occ_scale < 1.0 && lp.z < z_occ_pivot)
			{
				lp.z = z_occ_pivot + (lp.z - z_occ_pivot) * row_occ_scale;
			}
			loc_pos[r][c] = lp;
		}
	}

	// Enforce vertical row ordering across face & orbital loops before eyeball clearance.
	for (int c = 0; c <= 5; c++)
	{
		loc_pos[7][c].y = math::min(loc_pos[7][c].y, loc_pos[8][c].y - 0.0070 * p.head_h);
		loc_pos[7][c].y = math::max(loc_pos[7][c].y, loc_pos[4][c].y + 0.0320 * p.head_h);
		loc_pos[6][c].y = math::clamp(loc_pos[6][c].y, loc_pos[4][c].y + 0.0195 * p.head_h, loc_pos[7][c].y - 0.0055 * p.head_h);
		loc_pos[5][c].y = math::clamp(loc_pos[5][c].y, loc_pos[4][c].y + 0.0065 * p.head_h, loc_pos[6][c].y - 0.0125 * p.head_h);
		loc_pos[9][c].y = math::max(loc_pos[9][c].y, loc_pos[8][c].y + 0.0070 * p.head_h);
		loc_pos[10][c].y = math::max(loc_pos[10][c].y, loc_pos[9][c].y + 0.0026 * p.head_h);
		loc_pos[11][c].y = math::max(loc_pos[11][c].y, loc_pos[10][c].y + 0.0085 * p.head_h);
	}
	for (int c = 1; c <= 4; c++)
	{
		loc_pos[6][c].y = math::min(loc_pos[6][c].y, loc_pos[7][c].y - 0.0075 * p.head_h);
	}
	for (int r = 5; r <= 11; r++)
	{
		for (int c = 1; c <= 6; c++)
		{
			if (r == 8 && c == 3) continue;
			loc_pos[r][c] = enforce_eye_clearance(loc_pos[r][c], eye, r, c, p.head_w, 1.22);
		}
	}

	uint[10][14] grid;
	Vec3d[10][14] gpos;
	for (int r = 0; r < 14; r++)
	{
		for (int c = 0; c < 10; c++)
		{
			Vec3d wp = origin + loc_pos[r][c] * s;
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
		Vec3d l0 = loc_pos[6][1];
		Vec3d l1_n = loc_pos[6][2];
		Vec3d l2_n = loc_pos[7][2];
		Vec3d l3_n = loc_pos[7][1];
		Vec3d cen = (l0 + l1_n + l2_n + l3_n) * 0.25;
		double ala_s = math::clamp(1.0 - 0.95 * eye.eff_anime, 0.0, 1.0);
		Vec3d push_in = { 0.0, 0.0020 * p.head_h * ala_s, -0.0018 * p.head_d * ala_s };
		Vec3d ala_out = { 0.0012 * p.head_w * ala_s, 0.0005 * p.head_h * ala_s, 0.0010 * p.head_d * ala_s };
		Vec3d[4] q_loc = {
			enforce_eye_clearance(cen + (l0 - cen) * 0.40 + push_in, eye, 6, 1, p.head_w, 1.20),
			enforce_eye_clearance(cen + (l1_n - cen) * 0.40 + ala_out, eye, 6, 2, p.head_w, 1.20),
			enforce_eye_clearance(cen + (l2_n - cen) * 0.40 + ala_out, eye, 7, 2, p.head_w, 1.20),
			enforce_eye_clearance(cen + (l3_n - cen) * 0.40 + push_in, eye, 7, 1, p.head_w, 1.20),
		};
		uint q0 = b.add_side(origin + q_loc[0] * s);
		uint q1 = b.add_side(origin + q_loc[1] * s);
		uint q2 = b.add_side(origin + q_loc[2] * s);
		uint q3 = b.add_side(origin + q_loc[3] * s);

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
		double mw = p.mouth_w * (1.0 - 0.14 * eye.eff_anime);
		double lf_delta = (p.lip_fullness - 1.0) * (1.0 - 0.25 * eye.eff_anime);
		double d_lip = 0.0038 * lf_delta;
		double d_low = 0.0018 * lf_delta;
		double y_m_bot = math::max(loc_pos[5][0].y, math::max(loc_pos[5][1].y, loc_pos[5][2].y)) / p.head_h;
		double y_m_top = math::min(loc_pos[6][0].y, math::min(loc_pos[6][1].y, loc_pos[6][2].y)) / p.head_h;
		double y_off_raw = -0.0065 * eye.eff_anime + 0.0105 * p.mouth_y;
		double lip_lo_rel = -0.0550 - d_low;
		double lip_hi_rel = -0.0412;
		double y_off_min = (y_m_bot + 0.0030) - lip_lo_rel;
		double y_off_max = (y_m_top - 0.0030) - lip_hi_rel;
		double y_off = y_off_min <= y_off_max
			? math::clamp(y_off_raw, y_off_min, y_off_max)
			: 0.5 * (y_off_min + y_off_max);

		uint[6] m_outer = { grid[5][0], grid[5][1], grid[5][2], grid[6][2], grid[6][1], grid[6][0] };

		Vec3d[6] v_ring1 = {
			{ 0.0,         -0.0550 - d_low + y_off, 0.0918 },
			{ 0.0095 * mw, -0.0536 - d_low + y_off, 0.0890 },
			{ 0.0205 * mw, -0.0472 + y_off,         0.0825 },
			{ 0.0205 * mw, -0.0462 + y_off,         0.0825 },
			{ 0.0085 * mw, -0.0412 + y_off,         0.0928 },
			{ 0.0,         -0.0424 + y_off,         0.0940 },
		};
		Vec3d[6] v_ring2 = {
			{ 0.0,         -0.0496 - d_low * 0.45 + y_off, 0.0965 + d_lip },
			{ 0.0085 * mw, -0.0490 - d_low * 0.35 + y_off, 0.0932 + d_lip * 0.80 },
			{ 0.0190 * mw, -0.0468 + y_off,                0.0835 },
			{ 0.0190 * mw, -0.0464 + y_off,                0.0835 },
			{ 0.0080 * mw, -0.0445 + y_off,                0.0958 + d_lip * 0.80 },
			{ 0.0,         -0.0454 + y_off,                0.0972 + d_lip * 0.90 },
		};
		Vec3d[6] v_ring3 = {
			{ 0.0,         -0.0468 + y_off, 0.0940 },
			{ 0.0080 * mw, -0.0468 + y_off, 0.0912 },
			{ 0.0180 * mw, -0.0466 + y_off, 0.0830 },
			{ 0.0180 * mw, -0.0465 + y_off, 0.0830 },
			{ 0.0080 * mw, -0.0464 + y_off, 0.0914 },
			{ 0.0,         -0.0464 + y_off, 0.0942 },
		};

		Vec3d aspect = { p.head_w, p.head_h, p.head_d };
		uint[6] r1;
		uint[6] r2;
		uint[6] r3;
		for (sz k = 0; k < 6; k++)
		{
			Vec3d p1 = origin + (v_ring1[k] * aspect) * s;
			Vec3d p2 = origin + (v_ring2[k] * aspect) * s;
			Vec3d p3 = origin + (v_ring3[k] * aspect) * s;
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
		Vec3d[8] o_loc = {
			loc_pos[7][2], loc_pos[7][3], loc_pos[7][4], loc_pos[8][4],
			loc_pos[9][4], loc_pos[9][3], loc_pos[9][2], loc_pos[8][2],
		};

		double tilt = kmath::deg_to_rad(p.eye_tilt);
		double ct_e = math::cos(tilt);
		double st_e = math::sin(tilt);

		uint[8] l1;
		uint[8] l2;
		uint[8] l3;
		uint[8] l3b;
		uint[8] l4;

		for (int k = 0; k < 8; k++)
		{
			double ang = kmath::deg_to_rad(-135.0 + 45.0 * (double)k);
			double ca = math::cos(ang);
			double sa = math::sin(ang);
			double u0 = eye.rx_lid * ca;
			// Taper diagonal eye corners so medial/lateral canthi form crisp almonds rather than octagons.
			double almond_taper = (0.45 + 0.15 * eye.eff_anime) + (0.55 - 0.15 * eye.eff_anime) * math::abs(sa);
			double v0 = (sa >= 0.0 ? eye.ry_up : eye.ry_dn) * sa * almond_taper;
			double du = u0 * ct_e - v0 * st_e;
			double dv = u0 * st_e + v0 * ct_e;
			double d2 = du * du + dv * dv;
			double dz = d2 < eye.r_shell * eye.r_shell ? math::sqrt(eye.r_shell * eye.r_shell - d2) : 0.0;

			double ux = ca * ct_e - sa * st_e;
			double uy = ca * st_e + sa * ct_e;

			Vec3d l2_loc = eye.center + (Vec3d){ du, dv, dz };
			Vec3d l3_loc = eye.center + (Vec3d){ ux * (eye.r_ball * 1.22), uy * (eye.r_ball * 1.22), eye.r_ball * 0.56 };
			Vec3d l3b_loc = eye.center + (Vec3d){ ux * (eye.r_ball * 1.22), uy * (eye.r_ball * 1.22), -eye.r_ball * 0.52 };
			Vec3d l4_loc = eye.center + (Vec3d){ ux * (eye.r_ball * 0.86), uy * (eye.r_ball * 0.86), -eye.r_ball * 1.35 };

			Vec3d fold_loc = o_loc[k] * 0.28 + l2_loc * 0.72;
			if (k >= 4 && k <= 6) fold_loc.z += 0.0020 * p.head_d;
			Vec3d fold_d = fold_loc - eye.center;
			double fold_min = eye.r_ball * 1.16;
			if (fold_d.length() < fold_min)
			{
				fold_loc = eye.center + kmath::vec3d_safe_norm(fold_d) * fold_min;
			}

			l1[k] = b.add_side(origin + fold_loc * s);
			l2[k] = b.add_side(origin + l2_loc * s);
			l3[k] = b.add_side(origin + l3_loc * s);
			l3b[k] = b.add_side(origin + l3b_loc * s);
			l4[k] = b.add_side(origin + l4_loc * s);
		}

		for (int k = 0; k < 8; k++)
		{
			int kn = (k + 1) % 8;
			b.add_quad(o_rim[k], o_rim[kn], l1[kn], l1[k], UV_FACE, r_face);
			b.add_quad(l1[k], l1[kn], l2[kn], l2[k], UV_FACE, r_lids);
			b.add_quad(l2[k], l2[kn], l3[kn], l3[k], UV_FACE, r_lids);
			b.add_quad(l3[k], l3[kn], l3b[kn], l3b[k], UV_FACE, r_lids);
			b.add_quad(l3b[k], l3b[kn], l4[kn], l4[k], UV_FACE, r_lids);
		}
		b.add_quad(l4[0], l4[1], l4[2], l4[3], UV_FACE, r_lids);
		b.add_quad(l4[0], l4[3], l4[4], l4[7], UV_FACE, r_lids);
		b.add_quad(l4[4], l4[5], l4[6], l4[7], UV_FACE, r_lids);

		if (p.include_eyes)
		{
			emit_eyeballs_sym(b, origin + eye.center * s, eye.r_ball * s, p.iris_size, eye.eff_anime);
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
		double ear_y_s = 0.5 + 0.5 * p.head_h;
		double ear_z_s = 0.5 + 0.5 * p.head_d;

		double ext_x = 0.0;
		double ext_y = 0.0;
		double ext_z = 0.0;
		if (p.ear_style == POINTED)
		{
			ext_x = 0.044 * es_ear * s;
			ext_y = 0.025 * es_ear * ear_y_s * s;
			ext_z = -0.042 * es_ear * ear_z_s * s;
		}
		else if (p.ear_style == GOBLIN)
		{
			ext_x = 0.112 * es_ear * s;
			ext_y = 0.036 * es_ear * ear_y_s * s;
			ext_z = -0.062 * es_ear * ear_z_s * s;
		}

		Vec3d[6] root_off = {
			{ 0.003, -0.004 * ear_y_s, -0.002 * ear_z_s },
			{ 0.006, -0.005 * ear_y_s, -0.005 * ear_z_s },
			{ 0.010,  0.001 * ear_y_s, -0.009 * ear_z_s },
			{ 0.008,  0.007 * ear_y_s, -0.008 * ear_z_s },
			{ 0.003,  0.006 * ear_y_s,  0.001 * ear_z_s },
			{ 0.002,  0.000,            0.002 * ear_z_s },
		};
		Vec3d[6] rim_off = {
			{ 0.007, -0.009 * ear_y_s, -0.004 * ear_z_s },
			{ 0.010, -0.009 * ear_y_s, -0.008 * ear_z_s },
			{ 0.019,  0.003 * ear_y_s, -0.015 * ear_z_s },
			{ 0.017,  0.014 * ear_y_s, -0.013 * ear_z_s },
			{ 0.007,  0.012 * ear_y_s,  0.002 * ear_z_s },
			{ 0.004,  0.000,            0.004 * ear_z_s },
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
					p_rim.y = (k == 2) ? p_rim.y + 0.007 * es_ear * ear_y_s * s : p_rim.y - 0.005 * es_ear * ear_y_s * s;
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

// Emit an articulated 11-ring 8-sided leg + arched foot grounded near y=0 from the 8-vert pelvis thigh socket.
fn void emit_humanoid_leg_sym(
	SymMeshBuilder* b,
	HumanoidBaseParams p,
	uint[8] thigh_socket,
	Vec3d[8] thigh_pos,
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
	double cos225 = 0.9238795325112867;

	double s_foot_y_raw = math::min(s_w * (0.85 + 0.15 * p.leg_len), s_leg * 1.15);
	double y_top = 0.782 * s_leg;
	double s_foot_y = math::min(s_foot_y_raw * fs, y_top * 0.48 / 0.082);
	double ank_y = math::min(y_top * 0.56, math::max(0.082 * s_leg, 0.068 * s_foot_y + 0.014 * s_w * (0.65 + 0.35 * fs)));
	double leg_span = math::max(0.05 * s_w, y_top - ank_y);

	double sock_x_min = math::min(thigh_pos[0].x, thigh_pos[1].x);
	double sock_x_max = math::max(thigh_pos[4].x, thigh_pos[5].x);
	double sock_z_max = math::max(thigh_pos[6].z, thigh_pos[7].z);
	double sock_z_min = math::min(thigh_pos[2].z, thigh_pos[3].z);
	double sock_rx = math::max(0.025 * s_w, 0.5 * (sock_x_max - sock_x_min) / cos225);
	double sock_rz = math::max(0.025 * s_w, 0.5 * (sock_z_max - sock_z_min) / cos225);
	double sock_cz = 0.5 * (sock_z_max + sock_z_min);

	double th_m0 = thigh_mult;
	double th_m1 = 0.25 + 0.75 * thigh_mult;
	double th_m2 = 0.60 + 0.40 * thigh_mult;
	double r_th_u = (0.090 + 0.006 * bld + 0.014 * heavy) * s_w * lt * th_m0;
	double r_th_m = (0.075 + 0.006 * bld + 0.011 * heavy) * s_w * lt * th_m1;
	double r_th_l = (0.058 + 0.004 * bld + 0.007 * heavy) * s_w * lt * th_m2;
	double r_knee = (0.047 + 0.003 * bld + 0.006 * heavy) * s_w * lt;
	double r_cneck = (0.046 + 0.003 * bld + 0.005 * heavy) * s_w * lt;
	double at_s7 = 1.0 + (at - 1.0) * 0.12;
	double at_s8 = 1.0 + (at - 1.0) * 0.45 + (fs - 1.0) * 0.05;
	double at_s9 = 1.0 + (at - 1.0) * 0.78 + (fs - 1.0) * 0.12;
	double at_s10 = math::clamp(0.80 * at + 0.20 * fs, 0.40, 2.5);
	double r_calf = (0.062 + 0.006 * bld + 0.008 * heavy) * s_w * lt * at_s7;
	double r_shin_m = (0.047 + 0.004 * bld + 0.006 * heavy) * s_w * lt * at_s8;
	double r_ach = (0.036 + 0.002 * bld + 0.004 * heavy) * s_w * lt * at_s9;
	double r_ank_base = (0.033 + 0.002 * bld + 0.004 * heavy) * s_w * lt;
	double r_ank = r_ank_base * at_s10;

	double fw = s_w * (0.94 + 0.06 * lt) * (1.0 - 0.06 * fem) * fs;

	// 11 longitudinal stations from gluteal fold (0) down to Achilles ankle (10).
	double[11] t_y = { 0.075, 0.170, 0.285, 0.390, 0.445, 0.485, 0.535, 0.635, 0.750, 0.880, 1.000 };
	double[11] czs = {
		(0.65 - 0.25 * mt) * sock_cz + (0.35 + 0.25 * mt) * (0.002 * s_w),
		0.006 * s_w,
		0.012 * s_w,
		0.009 * s_w,
		0.007 * s_w,
		0.004 * s_w,
		-0.002 * s_w,
		-0.010 * s_w,
		-0.008 * s_w,
		-0.006 * s_w,
		-0.005 * s_w,
	};
	double[11] rxs_musc = {
		0.55 * sock_rx * (0.80 + 0.20 * lt) + 0.45 * (r_th_u * 0.96),
		r_th_u * 0.93, r_th_m, r_th_l, r_knee * 0.98, r_knee * 0.94,
		r_cneck, r_calf * (1.03 + 0.03 * fem), r_shin_m, r_ach, r_ank * 0.94,
	};
	double[11] rzs_musc = {
		0.55 * sock_rz * (0.80 + 0.20 * lt) + 0.45 * (r_th_u * 1.06),
		r_th_u * 1.02, r_th_m * 1.08, r_th_l * 1.05, r_knee * 1.06, r_knee * 1.02,
		r_cneck * 1.00, r_calf * 1.10, r_shin_m * 1.05, r_ach * 1.08, r_ank * 1.12,
	};

	double rx0_s = sock_rx * (0.80 + 0.20 * lt);
	double rz0_s = sock_rz * (0.80 + 0.20 * lt);
	double rx10_base = r_ank_base * 0.94;
	double rz10_base = r_ank_base * 1.12;
	double[11] at_mods = { 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, at_s7, at_s8, at_s9, at_s10 };
	double[11] curve_mods = { 1.00, 0.98, 0.95, 0.92, 0.905, 0.895, 0.925, 1.08, 1.03, 1.00, 1.00 };

	double[11] rxs;
	double[11] rzs;
	for (sz st = 0; st < 11; st++)
	{
		double u = (t_y[st] - t_y[0]) / (t_y[10] - t_y[0]);
		double rx_s = (rx0_s + (rx10_base - rx0_s) * u) * at_mods[st] * curve_mods[st];
		double rz_s = (rz0_s + (rz10_base - rz0_s) * u) * at_mods[st] * curve_mods[st];
		rxs[st] = rx_s + (rxs_musc[st] - rx_s) * mt;
		rzs[st] = rz_s + (rzs_musc[st] - rz_s) * mt;
	}
	if (smooth_alpha > 0.0)
	{
		smooth_axial_doubles(&rxs, 1, 9, smooth_alpha);
		smooth_axial_doubles(&rzs, 1, 9, smooth_alpha);
		smooth_axial_doubles(&czs, 1, 9, smooth_alpha);
	}

	double ank_x = math::max(hip_x - 0.011 * s_w, math::max(r_ank * 0.94 * cos225, 0.040 * fw) + 0.004 * s_w);
	double[11] cxs;
	for (sz st = 0; st < 11; st++)
	{
		double cx_lerp = hip_x + (ank_x - hip_x) * ((double)st / 10.0);
		cxs[st] = math::max(cx_lerp, rxs[st] * cos225 + 0.004 * s_w);
	}
	ank_x = cxs[10];
	double[11] patella_z = { 0.0, 0.0, 0.002, 0.003, 0.006, 0.004, 0.002, 0.0, 0.0, 0.0, 0.0 };
	double[11] post_z = { 0.0, 0.0, 0.0, 0.0, 0.002, 0.002, 0.0, -0.011, -0.005, -0.003, -0.003 };
	double calf_damp = 0.20 + 0.80 * mt;
	RegionId[11] regs = {
		r_thigh, r_thigh, r_thigh, r_thigh, r_thigh,
		r_shin, r_shin, r_shin, r_shin, r_shin, r_shin,
	};

	// Evenly spaced harmonic 8-gon aligned CCW with `thigh_socket` and `foot_sock` (`157.5° + k * 45°`).
	double[8] ang_deg = { 157.5, -157.5, -112.5, -67.5, -22.5, 22.5, 67.5, 112.5 };

	uint[8] prev = thigh_socket;
	uint[8] ankle;
	for (sz st = 0; st < 11; st++)
	{
		uint[8] ring;
		double cx = cxs[st];
		double cy = y_top - leg_span * t_y[st];
		for (int k = 0; k < 8; k++)
		{
			double a = kmath::deg_to_rad(ang_deg[k]);
			double dz_extra = 0.0;
			if (k == 6 || k == 7) dz_extra += patella_z[st] * s_w * lt * calf_damp;
			if (k == 2 || k == 3) dz_extra += post_z[st] * s_w * lt * calf_damp;
			Vec3d pos = { cx + rxs[st] * math::cos(a), cy, czs[st] + rzs[st] * math::sin(a) + dz_extra };
			ring[k] = b.add_side(pos);
		}
		for (int k = 0; k < 8; k++)
		{
			int kn = (k + 1) % 8;
			b.add_quad(prev[k], prev[kn], ring[kn], ring[k], 1.0f, regs[st]);
		}
		prev = ring;
		if (st == 10) ankle = ring;
	}

	// Sculpted all-quad foot (6 Z-stations x 4 top + 4 bottom = 8 verts per station).
	double z_ank = -0.005 * s_w;
	double[6] fz = { -0.066 * s_w, -0.040 * s_w, 0.026 * s_w, 0.088 * s_w, 0.146 * s_w, 0.184 * s_w };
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
			double px = math::max(0.004 * s_w, ank_x + fx[st][col] * fw);
			double pz_base = fz[st] + (st == 5 && col <= 1 ? 0.006 * s_w : 0.0);
			double pz = z_ank + (pz_base - z_ank) * fs;
			ftop[st][col] = b.add_side({ px, fyt[st][col] * s_foot_y, pz });
			fbot[st][col] = b.add_side({ px, fyb[st][col] * s_foot_y, pz });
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

// Emit an articulated 12-ring 8-sided arm + welded 5-finger hand from the torso's 8-vert shoulder socket.
fn void emit_humanoid_arm_sym(
	SymMeshBuilder* b,
	HumanoidBaseParams p,
	uint[8] sh_sock,
	Vec3d[8] sh_pos,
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
	double sin675 = 0.9238795325112867;

	double s_arm = s_w * p.arm_len;
	double u_len = 0.275 * s_arm;
	double f_len = 0.245 * s_arm;
	Vec3d p_elbow = sh_center + u_dir * u_len;
	Vec3d p_wrist = p_elbow + f_dir * f_len;

	double sh_y_top = 0.25 * (sh_pos[0].y + sh_pos[1].y + sh_pos[2].y + sh_pos[3].y);
	double sh_y_bot = 0.25 * (sh_pos[4].y + sh_pos[5].y + sh_pos[6].y + sh_pos[7].y);
	double sh_z_fwd = 0.5 * (sh_pos[0].z + sh_pos[7].z);
	double sh_z_bck = 0.5 * (sh_pos[3].z + sh_pos[4].z);
	double sock_ry = math::max(0.015 * s_w, 0.5 * (sh_y_top - sh_y_bot) / sin675);
	double sock_rz = math::max(0.015 * s_w, 0.5 * (sh_z_fwd - sh_z_bck) / sin675);

	double rad_delt = (0.068 + 0.012 * build_v + 0.008 * heavy) * s_w * lt;
	double rad_bic = (0.052 + 0.011 * build_v + 0.008 * heavy) * s_w * lt;
	double rad_elb = (0.036 + 0.004 * build_v + 0.005 * heavy) * s_w * lt;
	double rad_farm = (0.048 + 0.008 * build_v + 0.006 * heavy) * s_w * lt;
	double rad_wrs = (0.024 + 0.002 * build_v + 0.003 * heavy) * s_w * lt;

	double hs = p.hand_scale;
	double wt = p.wrist_thick;
	double w_st9 = math::clamp(1.0 + (wt - 1.0) * 0.30 + (hs - 1.0) * 0.05, 0.45, 2.2);
	double w_st10 = math::clamp(1.0 + (wt - 1.0) * 0.68 + (hs - 1.0) * 0.16, 0.45, 2.4);
	double w_st11 = math::clamp(0.75 * wt + 0.25 * hs, 0.40, 2.5);
	double w_w0 = math::clamp(0.60 * wt + 0.40 * hs, 0.40, 2.5);

	double ss = p.shoulder_slope;
	double delt_lift = math::clamp(1.0 - 0.85 * ss, 0.15, 1.35) * (0.25 + 0.75 * mt);
	double delt_drop = math::max(0.0, ss) * 0.005 * s_w;
	double delt_cap = math::clamp(1.0 - 0.12 * math::max(0.0, ss), 0.82, 1.06);
	double mid_lift = 0.30 + 0.70 * mt;

	// Smooth harmonic 8-gon aligned with `sh_sock` and `hand_wrist` at `22.5° + k * 45°`.
	double[8] l_y;
	double[8] l_z;
	for (int k = 0; k < 8; k++)
	{
		double ka = kmath::deg_to_rad(22.5 + 45.0 * (double)k);
		l_z[k] = math::cos(ka);
		l_y[k] = math::sin(ka);
	}

	double elb_off = (0.013 + 0.011 * (1.0 - mt)) * s_arm;
	double elb_fwd = (0.014 + 0.014 * (1.0 - mt)) * s_arm;
	double st5_off = (0.034 + 0.008 * (1.0 - mt)) * s_arm;

	// 12 longitudinal stations from shoulder collar (0) through elbow (6..8) to wrist (11).
	Vec3d[12] arm_pts = {
		sh_center + u_dir * (0.026 * s_arm) + u_y * (0.014 * s_w * delt_lift - delt_drop),
		sh_center + u_dir * (0.064 * s_arm) + u_y * (0.011 * s_w * delt_lift - delt_drop * 0.7),
		sh_center + u_dir * (0.108 * s_arm) + u_y * (0.004 * s_w * mid_lift),
		sh_center + u_dir * (0.156 * s_arm) + u_y * (0.003 * s_w * mid_lift),
		sh_center + u_dir * (0.205 * s_arm) + u_y * (0.002 * s_w * mid_lift),
		p_elbow - u_dir * st5_off,
		p_elbow - u_dir * elb_off,
		p_elbow,
		p_elbow + f_dir * elb_fwd,
		p_elbow + f_dir * (f_len * 0.28) + f_y * (0.003 * s_w * mid_lift),
		p_elbow + f_dir * (f_len * 0.65),
		p_elbow + f_dir * (f_len * 0.93),
	};

	double ry0_s = sock_ry * (0.72 + 0.28 * math::cos(ang)) * (0.78 + 0.22 * lt) * delt_cap;
	double rz0_s = sock_rz * (0.78 + 0.22 * lt);
	double ry11_base = rad_wrs * 0.80;
	double rz11_base = rad_wrs * 1.16;

	double[12] u_frac = {
		0.026 * s_arm,
		0.064 * s_arm,
		0.108 * s_arm,
		0.156 * s_arm,
		0.205 * s_arm,
		u_len - st5_off,
		u_len - elb_off,
		u_len,
		u_len + elb_fwd,
		u_len + f_len * 0.28,
		u_len + f_len * 0.65,
		u_len + f_len * 0.93,
	};
	double u_span = math::max(1e-5, u_frac[11] - u_frac[0]);

	double[12] w_mods = { 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, w_st9, w_st10, w_st11 };
	double[12] curve_mods = { 1.00, 1.00, 1.00, 1.00, 1.00, 0.99, 0.975, 0.96, 0.985, 1.045, 1.02, 1.00 };

	double[12] arm_ry_musc = {
		0.55 * ry0_s + 0.45 * (rad_delt * 0.98 * delt_cap),
		rad_delt * 1.06 * delt_cap, rad_bic * 0.95, rad_bic * 1.10, rad_bic * 1.02, rad_elb * 1.06,
		rad_elb * 0.96, rad_elb * 0.90, rad_elb * 0.98, rad_farm * 1.08 * w_st9, rad_farm * 0.78 * w_st10, rad_wrs * 0.78 * w_st11,
	};
	double[12] arm_rz_musc = {
		0.55 * rz0_s + 0.45 * (rad_delt * 0.94),
		rad_delt * 1.00, rad_bic * 0.88, rad_bic * 0.98, rad_bic * 0.92, rad_elb * 0.98,
		rad_elb * 0.98, rad_elb * 1.00, rad_elb * 1.00, rad_farm * 1.15 * w_st9, rad_farm * 0.88 * w_st10, rad_wrs * 1.18 * w_st11,
	};

	double[12] arm_ry;
	double[12] arm_rz;
	for (sz st = 0; st < 12; st++)
	{
		double t = math::clamp((u_frac[st] - u_frac[0]) / u_span, 0.0, 1.0);
		double s_t = 0.85 * t + 0.15 * t * t;
		double ry_s = (ry0_s + (ry11_base - ry0_s) * s_t) * w_mods[st] * curve_mods[st];
		double rz_s = (rz0_s + (rz11_base - rz0_s) * s_t) * w_mods[st] * curve_mods[st];
		arm_ry[st] = ry_s + (arm_ry_musc[st] - ry_s) * mt;
		arm_rz[st] = rz_s + (arm_rz_musc[st] - rz_s) * mt;
	}
	if (smooth_alpha > 0.0)
	{
		smooth_axial_doubles(&arm_ry, 1, 10, smooth_alpha);
		smooth_axial_doubles(&arm_rz, 1, 10, smooth_alpha);
		smooth_axial_pts(&arm_pts, 1, 10, smooth_alpha);
	}

	RegionId[12] arm_regs = {
		r_uarm, r_uarm, r_uarm, r_uarm, r_uarm, r_uarm, r_uarm,
		r_farm, r_farm, r_farm, r_farm, r_farm,
	};

	uint[8] prev = sh_sock;
	for (sz st = 0; st < 12; st++)
	{
		Vec3d ay = st < 7 ? u_y : f_y;
		Vec3d az = st < 7 ? u_z : f_z;
		uint[8] ring;
		for (int k = 0; k < 8; k++)
		{
			Vec3d pos = arm_pts[st] + ay * (arm_ry[st] * l_y[k]) + az * (arm_rz[st] * l_z[k]);
			// Articulate center elbow ring with posterior olecranon point (-Z) and anterior crease (+Z) scaled by muscle_tone.
			if (st == 7 && mt > 0.0)
			{
				if (k == 3 || k == 4) pos -= az * (0.005 * s_w * lt * mt);
				if (k == 0 || k == 7) pos -= az * (0.003 * s_w * lt * mt);
			}
			ring[k] = b.add_side(pos);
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
	double wrist_ry_t = 0.55 * arm_ry[11] + 0.45 * (0.016 * hand_s_base * hand_thick * w_w0);
	double wrist_rz_t = 0.55 * arm_rz[11] + 0.45 * (0.028 * hand_s_base * hand_thick * w_w0);
	uint[8] hand_wrist;
	emit_right_hand(b, hp, hand_xf, false, 2.0f, &hand_wrist, wrist_ry_t, wrist_rz_t);

	for (int k = 0; k < 8; k++)
	{
		int kn = (k + 1) % 8;
		b.add_quad(prev[k], hand_wrist[k], hand_wrist[kn], prev[kn], 1.0f, r_farm);
	}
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
	double w_torso = 0.640 * p.torso_len;
	double w_neck = 0.120 * p.neck_len;
	double w_head = 0.240 * p.head_scale * h_eff.scale * h_eff.head_h;
	double total_w = w_leg + w_torso + w_neck + w_head;
	double scale_tot = p.height / total_w;

	double h_leg = w_leg * scale_tot;
	double h_torso = w_torso * scale_tot;
	double h_neck_collar = 0.036 * p.neck_len * scale_tot;
	double h_neck_upper = 0.084 * p.neck_len * scale_tot;
	double h_head_face = w_head * scale_tot;
	double head_eff = h_head_face / crown_above_r2_loc;

	// Scale neck thickness to body breadth rather than oversized stylized head scale.
	double neck_r_target = 0.056 * s_w * p.head.neck_thick * (0.90 + 0.10 * math::min(p.head_scale, 1.5));
	h_eff.neck_thick = math::clamp(neck_r_target / (0.052 * head_eff), 0.30, 2.5);

	double s_leg = h_leg / 0.800;
	double s_torso = h_torso / 0.640;

	RegionId r_pelvis = b.out.intern_region("pelvis");
	RegionId r_abdomen = b.out.intern_region("abdomen");
	RegionId r_chest = b.out.intern_region("chest");

	// 12 torso rows: groin (0) -> lower glute (1) -> max hip (2) -> iliac (3) -> lower waist (4)
	// -> waist cinch (5) -> lower ribcage (6) -> under-bust (7) -> pec/bust (8) -> armpit (9)
	// -> clavicle slope (10) -> neck collar (11).
	double waist_frac = 0.473 + 0.030 * fem;
	double[12] row_y = {
		h_leg + 0.000 * h_torso,
		h_leg + 0.101 * h_torso,
		h_leg + 0.194 * h_torso,
		h_leg + 0.287 * h_torso,
		h_leg + 0.380 * h_torso,
		h_leg + waist_frac * h_torso,
		h_leg + 0.574 * h_torso,
		h_leg + 0.674 * h_torso,
		h_leg + 0.767 * h_torso,
		h_leg + 0.845 * h_torso,
		h_leg + 1.000 * h_torso,
		h_leg + h_torso + h_neck_collar,
	};

	double rx_neck = 0.052 * h_eff.neck_thick * head_eff;
	double rz_neck_f = 0.050 * h_eff.neck_thick * head_eff;
	double rz_neck_b = 0.056 * h_eff.neck_thick * head_eff;
	double z_neck_c = -0.016 * head_eff;

	// Compensate waist cinch control cage slightly so Catmull-Clark preserves sharp waist definition.
	double[12] row_rx = {
		hip_eff * 0.515,
		hip_eff * 0.525,
		hip_eff * 0.538,
		hip_eff * 0.320 + wa_eff * 0.180,
		wa_eff * 0.455,
		wa_eff * 0.420,
		wa_eff * 0.355 + sh_eff * 0.120,
		wa_eff * 0.120 + sh_eff * 0.340,
		sh_eff * 0.425,
		sh_eff * 0.448,
		sh_eff * 0.455,
		rx_neck,
	};

	double arch = p.spine_arch * s_w;
	double[12] row_rzf = {
		(0.084 + 0.025 * hvy) * s_w,
		(0.096 + 0.028 * hvy) * s_w,
		(0.104 + 0.034 * hvy) * s_w,
		(0.098 + 0.036 * hvy) * s_w,
		(0.090 + 0.042 * hvy - 0.010 * fem) * s_w,
		(0.086 + 0.042 * hvy - 0.012 * fem) * s_w,
		(0.098 + 0.030 * hvy) * s_w,
		(0.112 + 0.025 * hvy + 0.010 * bld) * s_w,
		(0.125 + 0.022 * hvy + 0.014 * bld + 0.026 * fem) * s_w,
		(0.112 + 0.018 * hvy + 0.010 * bld) * s_w,
		(0.078 + 0.010 * hvy) * s_w,
		rz_neck_f,
	};
	double[12] row_rzb = {
		(0.102 + 0.022 * hvy + 0.016 * fem) * s_w,
		(0.118 + 0.026 * hvy + 0.022 * fem) * s_w + 0.014 * arch,
		(0.122 + 0.026 * hvy + 0.022 * fem) * s_w + 0.010 * arch,
		(0.104 + 0.024 * hvy) * s_w,
		(0.088 + 0.024 * hvy - 0.008 * fem) * s_w,
		(0.085 + 0.024 * hvy - 0.008 * fem) * s_w,
		(0.096 + 0.022 * hvy + 0.008 * bld) * s_w,
		(0.106 + 0.020 * hvy + 0.012 * bld) * s_w,
		(0.116 + 0.020 * hvy + 0.015 * bld) * s_w,
		(0.114 + 0.018 * hvy + 0.012 * bld) * s_w,
		(0.088 + 0.012 * hvy) * s_w,
		rz_neck_b,
	};
	double[12] row_zc = {
		-0.014 * s_w - 0.010 * arch,
		-0.012 * s_w - 0.020 * arch,
		-0.006 * s_w - 0.012 * arch,
		 0.000 * s_w + 0.004 * arch,
		 0.006 * s_w + 0.022 * arch,
		 0.008 * s_w + 0.030 * arch,
		 0.006 * s_w + 0.026 * arch,
		 0.004 * s_w + 0.022 * arch,
		 0.002 * s_w + 0.016 * arch,
		-0.004 * s_w + 0.005 * arch,
		-0.012 * s_w - 0.005 * arch,
		z_neck_c,
	};

	double mt = math::clamp(p.muscle_tone, 0.0, 1.0);
	if (mt <= 0.30)
	{
		double t_alpha = 0.20 * (1.0 - mt / 0.30);
		row_rx[9] = row_rx[9] + (0.5 * (row_rx[8] + row_rx[10]) - row_rx[9]) * t_alpha;
		row_rzf[9] = row_rzf[9] + (0.5 * (row_rzf[8] + row_rzf[10]) - row_rzf[9]) * t_alpha;
		row_rzb[9] = row_rzb[9] + (0.5 * (row_rzb[8] + row_rzb[10]) - row_rzb[9]) * t_alpha;
	}

	double hs_hip = p.hip_spacing;
	double hip_scale = math::clamp(hip_eff / (0.32 * s_w), 0.50, 1.80);
	double x_med = math::max(0.008 * s_w, 0.022 * s_w * (0.25 + 0.75 * hs_hip) * (0.55 + 0.45 * hip_scale));
	double x_lat = hip_eff * 0.48;
	double x_span = math::max(0.02 * s_w, x_lat - x_med);

	uint[10][12] torso;
	Vec3d[10][12] tpos;

	for (int r = 0; r < 12; r++)
	{
		for (int c = 0; c < 10; c++)
		{
			Vec3d pos;
			if (r == 0)
			{
				double z_pub = 0.042 * s_w + 0.015 * hvy * s_w;
				double z_sac = -0.046 * s_w - 0.014 * hvy * s_w;
				double[10] x0 = {
					0.0, x_med, x_med + 0.258 * x_span, x_med + 0.706 * x_span, x_lat,
					x_lat, x_med + 0.783 * x_span, x_med + 0.349 * x_span, x_med, 0.0,
				};
				double[10] y0 = {
					h_leg + 0.005 * s_leg, h_leg - 0.015 * s_leg, h_leg - 0.015 * s_leg,
					h_leg - 0.010 * s_leg, h_leg - 0.005 * s_leg, h_leg - 0.005 * s_leg,
					h_leg - 0.015 * s_leg, h_leg - 0.018 * s_leg, h_leg - 0.018 * s_leg,
					h_leg + 0.005 * s_leg,
				};
				double[10] z0 = {
					z_pub, z_pub * 0.92, row_rzf[0] * 0.82, row_rzf[0] * 0.68, 0.030 * s_w,
					-0.036 * s_w, -row_rzb[0] * 0.74, -row_rzb[0] * 0.86, z_sac * 0.92, z_sac,
				};
				pos = { x0[c], y0[c], z0[c] };
			}
			else if (r == 11)
			{
				double theta = (double)c * (math::PI / 9.0);
				double st = math::sin(theta);
				double ct = math::cos(theta);
				double rz = ct >= 0.0 ? rz_neck_f : rz_neck_b;
				pos = { c == 0 || c == 9 ? 0.0 : rx_neck * st, row_y[11], z_neck_c + rz * ct };
			}
			else
			{
				double theta = (double)c * (math::PI / 9.0);
				double st = math::sin(theta);
				double ct = math::cos(theta);
				double rz = ct >= 0.0 ? row_rzf[r] : row_rzb[r];
				double y_cur = row_y[r];

				double slope_drop = 0.052 * p.shoulder_slope * s_torso;
				if (r == 10)
				{
					double c_drop = 0.008 * s_torso + slope_drop;
					if (c >= 3 && c <= 6) { y_cur -= c_drop; }
					else if (c == 2 || c == 7) { y_cur -= 0.45 * c_drop; }
					else if (c == 1 || c == 8) { y_cur -= 0.15 * c_drop; }
					y_cur = math::min(y_cur, row_y[11] - 0.006 * s_w);
				}
				else if (r == 9)
				{
					if (c >= 3 && c <= 6) { y_cur -= 0.55 * slope_drop; }
					else if (c == 2 || c == 7) { y_cur -= 0.22 * slope_drop; }
				}
				if (r == 8 && (c == 1 || c == 2))
				{
					rz += (0.020 * fem + 0.012 * bld * (0.25 + 0.75 * mt)) * s_w;
				}
				pos = { c == 0 || c == 9 ? 0.0 : row_rx[r] * st, y_cur, row_zc[r] + rz * ct };
			}

			tpos[r][c] = pos;
			torso[r][c] = (c == 0 || c == 9) ? b.add_mid(pos) : b.add_side(pos);
		}
	}

	b.add_quad(torso[0][0], torso[0][9], torso[0][8], torso[0][1], 1.0f, r_pelvis);

	for (int r = 0; r < 11; r++)
	{
		RegionId reg = r_chest;
		if (r <= 2) { reg = r_pelvis; }
		else if (r <= 5) { reg = r_abdomen; }

		for (int c = 0; c < 9; c++)
		{
			if (r == 9 && (c == 3 || c == 4 || c == 5)) continue;
			b.add_quad(torso[r][c], torso[r][c + 1], torso[r + 1][c + 1], torso[r + 1][c], 1.0f, reg);
		}
	}

	uint[8] thigh_sock = {
		torso[0][1], torso[0][8], torso[0][7], torso[0][6],
		torso[0][5], torso[0][4], torso[0][3], torso[0][2],
	};
	Vec3d[8] thigh_pos = {
		tpos[0][1], tpos[0][8], tpos[0][7], tpos[0][6],
		tpos[0][5], tpos[0][4], tpos[0][3], tpos[0][2],
	};
	double cos225 = 0.9238795325112867;
	double thigh_mult = 0.55 + 0.45 * hip_scale;
	double hip_cx_raw = x_med + ((x_med + x_lat) * 0.5 - x_med) * hs_hip;
	double sock_rx_est = math::max(0.025 * s_w, 0.5 * (x_lat - x_med) / cos225) * (0.80 + 0.20 * lt);
	double r_th_musc0 = (0.090 + 0.006 * bld + 0.014 * hvy) * s_w * lt * thigh_mult * 0.96;
	double r_th0_est = sock_rx_est + ((0.55 * sock_rx_est + 0.45 * r_th_musc0) - sock_rx_est) * mt;
	double r_th0_min = r_th0_est * cos225 + 0.004 * s_w;
	double hip_cx = math::max(hip_cx_raw, r_th0_min);
	emit_humanoid_leg_sym(b, p, thigh_sock, thigh_pos, s_leg, s_w, hip_cx, thigh_mult, lt, fem, hvy);

	uint[8] sh_sock = {
		torso[10][3], torso[10][4], torso[10][5], torso[10][6],
		torso[9][6], torso[9][5], torso[9][4], torso[9][3],
	};
	Vec3d[8] sh_pos = {
		tpos[10][3], tpos[10][4], tpos[10][5], tpos[10][6],
		tpos[9][6], tpos[9][5], tpos[9][4], tpos[9][3],
	};
	Vec3d sh_cen = (tpos[9][4] + tpos[9][5] + tpos[10][4] + tpos[10][5]) * 0.25;
	emit_humanoid_arm_sym(b, p, sh_sock, sh_pos, sh_cen, s_w, lt, bld, hvy);

	double neck_drop_loc = h_neck_upper / head_eff;
	Vec3d head_origin = { 0.0, row_y[11] - (y_r2_c0 - neck_drop_loc) * head_eff, 0.0 };
	emit_head_sym(b, h_eff, head_origin, head_eff, true, &torso[11], neck_drop_loc, occiput_scale);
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
