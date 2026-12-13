# Building Game Characters in `kiln`

This guide covers the recommended end-to-end workflow for modeling, sculpting, clothing, texturing, and validating stylized or realistic **3D game characters** in `.kiln` — producing clean watertight 2-manifold meshes, auto-unwrapped UVs, and baked PBR `.glb` assets.

> **Golden Rule — Separate Base Proportions from Clothing**: Never model a full clothed + haired character in a single blind pass from a posed concept image. Posed limbs and baggy garments hide the underlying skeleton and cause severe proportion drift (too-wide adult shoulders, corset waists, tiny extremities, or elongated faces). Always **lock and verify the unclothed T-pose/A-pose base mesh first**, then extract garments and hair directly off that verified body.

---

## 1. Recommended 6-Stage Workflow (Human + AI Agents)

1. **Stage 1 — Measure Turnarounds & Prep Canonical Ortho Sheets**
   - When starting from orthographic **front + side T-pose** reference PNGs, run `kiln measure <front.png> [side.png] [--height 1.56]` first to measure landmarks (crotch, waist, armpit, shoulder, neck) and output a calibrated `humanoid_base(...)` + `silhouette(...)` `.kiln` starter.
   - When starting from a posed, clothed 2D illustration, generate (or sketch) clean orthographic front/side T-pose sheets first (Sheet A: unclothed base mannequin, Sheet B: front face + depth map, Sheet C: outfit & hairstyle breakdown).
2. **Stage 2 — Establish the Unclothed Base Mesh & Proportions (`humanoid_base`)**
   - Pick an `archetype` (`"adult"`, `"teen"`, `"jrpg"`, `"chibi"`, `"heroic"`, or `"brute"` — e.g. `humanoid_base(archetype="jrpg", pose="tpose")`) and refine `height`, `head_scale`, segment ratios (`torso_len`, `leg_len`, `arm_len`, `neck_len`), extremity ratios (`hand_scale`, `foot_scale`, `wrist_thick`, `ankle_thick`, `hip_spacing`, `shoulder_slope`), skull aspect (`head_w`, `head_h`, `head_d`), facial feature heights (`eye_y`, `nose_y`, `mouth_y`), and `spine_arch`.
   - Render `front` and `right` previews (`--preview front:front.png --preview right:right.png`) — optionally diffing against your reference via `--ref front.png` — and verify base proportions before adding clothing.
3. **Stage 3 — Match Bespoke Silhouette & Curvature (`fit_silhouette`, `silhouette`, `limb_profile`, `ffd`, `sculpt_*`)**
   - Fit torso/body regions directly to reference sheets with `fit_silhouette(by_tag("pelvis|abdomen|chest"), "front.png", side="side.png")`, refine cross-sections in exact meters using `silhouette(..., mode="target")`, shape limb diameters in `mode="scale"` or `mode="target"` via `limb_profile(...)`, adjust broad appeal using `ffd(...)`, and sculpt local detail with `sculpt_grab` / `sculpt_inflate` / `sculpt_crease` / `sculpt_smooth`.
   - Check exact world-space dimensions numerically with `region_size(by_tag(...))` and `region_center(by_tag(...))`.
4. **Stage 4 — Facial Details (3D Anatomical Tags + Optional 2D Depth/Albedo Projection)**
   - Either shade the built-in 3D facial topology (`eye_sclera`, `eye_iris`, `eye_pupil`, `eyelids`, `brows`, `lips`) with `std/characters.kiln` materials, **or** project an AI-generated front face depth map + color painting onto `by_tag("face")` via `displace_proj` + `decal_proj`.
5. **Stage 5 — Conform Garments, Surface Straps, Hair & Creature Appendages**
   - Extract non-clipping, watertight double-walled garments directly from the sculpted body using `extract(...)` (combining region tags with selector boolean operators `&`, `+`, `-`, `!` before `border_smooth`), strip occluded unseen skin under clothes cleanly with `cull_under([vest, trousers, ...])`, and project belts/straps cleanly over the surface with `project_curve(...)` piped into `tube(...)` or `sweep(...)`.
   - Build collision-aware anime hair blades with `hair_lock(...)` or the layered `hair_anime_bob(body)` macro, and multi-branching tails, horns, or wings with `skin_tree(...)`.
6. **Stage 6 — Painterly PBR Shading, Assembly Lint & KTX2 `.glb` Bake**
   - Apply `painted_skin`, `painted_cloth`, `painted_leather`, `painted_hair`, or custom Tex-Graph shaders, boost facial UV texels with `uv_weight(3.5, faces=by_tag("face"))`, run `kiln inspect <file.kiln> --lint`, and bake to `.glb` (`--textures ktx2`).

---

## 2. Anatomical Base Meshes & Built-In Region Tags

`humanoid_base`, `head_base`, and `hand_base` generate **100% polygonal, watertight, all-quad** Catmull-Clark cages in native Y-up meters (`+Y` up, `+Z` forward, `+X` right), grounded at `y = 0` and symmetric across `X = 0`.

```python
import "std/anatomy.kiln"
import "std/characters.kiln"

_body = humanoid_base(
  archetype="jrpg", height=1.54, pose="tpose",
  hand_scale=1.38, foot_scale=1.34, wrist_thick=1.24, ankle_thick=1.22,
  hip_spacing=0.82, shoulder_slope=0.36,
  eye_y=0.0, nose_y=-0.15, mouth_y=-0.25,
  hand_curl=0.18, hand_spread=0.12, thumb_curl=0.15,
  include_eyes=true, subdivs=1
)
```

### Region Tags on `humanoid_base` / `head_base` / `hand_base`

Every quad inherits a semantic region tag through `subsurf`, `silhouette`, `ffd`, `sculpt_*`, and `extract`:

| Body Zone | Region Tags (`by_tag("...")`) | Typical Use |
|---|---|---|
| **Head & Face** | `scalp`, `face`, `brows`, `eyelids`, `nose`, `lips`, `ears`, `neck` | Hair caps (`scalp`), high-res facial UVs & depth projection (`face`), per-feature materials (`brows`, `lips`), pointed/creature ear tweaks (`ears`) |
| **3D Eyeballs** | `eye_sclera`, `eye_iris`, `eye_pupil` | Separate watertight eyeball spheres inside orbital sockets; query right/left eye centers via `by_tag("eye_iris") & by_box((0,-10,-10),(10,10,10))` |
| **Torso** | `chest`, `abdomen`, `pelvis` | Vests, tunics, armor breastplates, belts, trousers, torso `silhouette()` shaping |
| **Arms** | `upper_arm`, `forearm`, `wrist` | Sleeves, bracers, flared cuffs, `limb_profile()` bicep/forearm sculpting |
| **5-Finger Hands** | `palm`, `thumb`, `index`, `middle`, `ring`, `pinky` | 5-finger `fitted_gloves`, fingerless gloves (`by_tag("wrist|palm")`), rings/claws |
| **Legs & Feet** | `thigh`, `shin`, `foot` | Trousers, greaves, split-cuff boots, thigh/calf `limb_profile()` sculpting |

`by_tag(...)` accepts single tags (`"chest"`), `|`-delimited unions (`"chest|abdomen"`), list literals (`["chest", "abdomen"]`), and `*` prefix wildcards (`"eye*"`).

---

## 3. Shaping Proportions & Reference Curvature

Do **not** leave `humanoid_base` untouched if your reference character has distinct proportions. Use the three curvature deformers together with region measurement queries:

### A. Exact Meter Width/Depth Profiles (`silhouette`)

`silhouette` evaluates an overshoot-free monotonic cubic Hermite spline along `axis` (`t = 0.0` min → `t = 1.0` max of the selected faces). With `mode="target"`, tuple values specify **exact cross-section widths (`X`) and depths (`Z`) in meters**, plus optional side-view centerline shifts (`shift_z` for lumbar S-arch / chest lift / glutes):

```python
# Shape torso from pelvis bottom (t=0) to collar top (t=1): (t, width_x_m, depth_z_m, center_z_shift_m)
_body = _body | silhouette(
  by_tag("pelvis|abdomen|chest"),
  [
    (0.00, 0.25, 0.17, -0.006),  # low hips / glutes
    (0.38, 0.21, 0.145, 0.008),  # compact boyish waist + subtle lumbar sway
    (0.76, 0.27, 0.175, 0.010),  # ribcage / chest
    (1.00, 0.24, 0.14,  0.000)   # sloped upper collar
  ],
  axis=y, mode="target", feather=0.04
)
```

### B. Pose-Invariant Limb Contours (`limb_profile`)

`limb_profile` automatically splits `+X` and `-X` limbs when `mirror_x=true` and measures `t = 0.0` (proximal shoulder/hip root) to `t = 1.0` (distal wrist/ankle) along each limb's medial axis — working identically in **T-pose**, **A-pose**, or **vertical legs**:

```python
# Add stylized JRPG forearm swell & sturdy calves: (t, r_up_scale, r_fwd_scale, bow_up_m, bow_fwd_m)
_body = _body
  | limb_profile(
      by_tag("upper_arm|forearm"),
      [(0.0, 0.95, 0.95), (0.28, 1.08, 1.05), (0.50, 0.92, 0.94), (0.72, 1.18, 1.14), (1.0, 1.05, 1.02)],
      mirror_x=true, feather=0.035
    )
  | limb_profile(
      by_tag("thigh|shin"),
      [(0.0, 1.04, 1.05), (0.46, 0.92, 0.94), (0.68, 1.16, 1.18, 0.0, -0.006), (1.0, 1.06, 1.06)],
      mirror_x=true, feather=0.04
    )
```

### C. Smooth 3D Cage Sculpting (`ffd`) & Local Brushes (`sculpt_*`)

Use `ffd` (`2..7`×`2..7`×`2..7` Bernstein Bezier lattice localized to `faces`) for broad organic volume edits without lumps, and `sculpt_grab` / `sculpt_inflate` / `sculpt_crease` / `sculpt_smooth` for localized anatomical landmarks:

```python
# Soften lower cheeks & taper chin tip symmetrically on the head
_body = _body | ffd(
  grid=(4, 4, 3),
  faces=by_tag("face|scalp|ears"),
  mirror_x=true,
  feather=0.04,
  edits=[
    ((3, 1, 2), ( 0.006, -0.004,  0.004)),  # fuller lower anime cheek appeal plane
    ((3, 3, 1), (-0.005,  0.000,  0.000))   # slimmer upper temple
  ]
)
```

### D. Numerical Landmark & Proportion Verification (`region_*`)

Never hardcode magic world coordinates after morphing `height` or `head_scale`. Query exact region bounds, surface centroids, and outward normals directly:

```python
eye_r     = _body | region_center(by_tag("eye_iris") & by_box((0, -10, -10), (10, 10, 10)))
waist_sz  = _body | region_size(by_tag("abdomen"))
buckle_pt = _body | region_center(by_tag("pelvis") & front)
buckle_n  = _body | region_normal(by_tag("pelvis") & front)
```

---

## 4. Tailored Non-Clipping Garments (`extract` & Selector Algebra)

Instead of modeling hollow cylinders around limbs and fighting CSG intersections, `extract()` offsets selected body faces along smooth full-body vertex normals, relaxes boundary jaggedness (`border_smooth`), flares hems (`flare`), and bridges a **100% watertight double-walled garment shell**.

Combine `FaceSelector`s with boolean algebra (`&` intersection, `+` union, `-` difference, `!` complement) to tailor open fronts, V-necks, cropped hems, and split cuffs **before** `extract()` smooths and thickens the border:

```python
# Cropped open-front vest: subtract a narrow center-front box from "chest" BEFORE border_smooth!
vest = _body
  | extract(
      by_tag("chest") - by_box((-0.032, 0.85, 0.0), (0.032, 1.35, 0.30)),
      offset=0.009, thickness=0.005, border_smooth=4, flare=0.004
    )
  | mat(painted_cloth(color="#1d4d5c", rough=0.84))

# Undershirt, trousers, 5-finger gloves, and flared V-notch boots
shirt    = _body | extract(by_tag("chest|abdomen"), offset=0.004, thickness=0.003, border_smooth=3)
trousers = _body | extract(by_tag("pelvis|thigh|shin") - by_box((-0.4, 0.0, -0.4), (0.4, 0.24, 0.4)),
                           offset=0.006, thickness=0.004, border_smooth=3, flare=0.003)
gloves   = fitted_gloves(_body, offset=0.0025, thickness=0.0025)
boots    = _body | extract(by_tag("shin|foot") & by_box((-0.4, 0.0, -0.4), (0.4, 0.30, 0.4))
                           - by_box((-0.018, 0.22, 0.02), (0.018, 0.32, 0.30)),
                           offset=0.010, thickness=0.006, border_smooth=4, flare=0.008)
```

- **Layering rule**: Increase `offset` monotonically from inner to outer layers (e.g. skin `0.000` → shirt `0.004` → vest `0.009` → belt `0.015`) so outer layers never pierce inner layers.
- **Conforming external props**: Pipe modeled armor plates, shoulder pads, or pouches into `shrinkwrap(_body, offset=0.006, mode="nearest")` to mold them onto the body surface.

---

## 5. Two Ways to Build Faces: 3D Tags vs. 2D AI Depth + Albedo Projection

### Option A — Pure 3D Tagged Topology (Zero External Images)
Assign `std/characters.kiln` materials directly to the built-in facial tags and boost facial UV priority:

```python
body = _body
  | uv_weight(3.5, faces=by_tag("face|lips|brows|eyelids"))
  | mat(painted_skin(base="#eab999", blush="#d97b6c"))
  | mat(painted_hair(base="#6e4726"), faces=by_tag("brows"))
  | mat(lip_mat(color="#c47468"), faces=by_tag("lips"))
  | mat(eye_sclera_mat(), faces=by_tag("eye_sclera"))
  | mat(eye_iris_mat(color="#2a7b88"), faces=by_tag("eye_iris"))
  | mat(eye_pupil_mat(), faces=by_tag("eye_pupil"))
```

### Option B — Hybrid 2D Image-AI Depth + Albedo Projection (`displace_proj` + `decal_proj`)
When you have a clean orthographic front face image (`face_albedo.png`) and matching grayscale depth map (`face_depth.png`), `displace_proj` and `decal_proj` share **identical** `(pos, dir, up, size)` projection framing so 3D relief and baked PBR color/normals align pixel-for-pixel with smooth Hermite border feathering and zero side-cliff artifacts:

```python
face_c  = _body | region_center(by_tag("face"))
face_sz = _body | region_size(by_tag("face"))
proj_sz = (face_sz.x * 0.95, face_sz.y * 0.95)

material hero_skin = painted_skin(base="#ecc0a1")
  | decal_proj(
      "assets/face_albedo.png",
      height_map="assets/face_depth.png",
      height_strength=0.35, cavity_strength=0.25,
      pos=face_c, dir=(0, 0, 1), up=(0, 1, 0), size=proj_sz,
      depth=0.14, border_fade=0.15, normal_falloff=0.35
    )

body = _body
  | displace_proj(
      "assets/face_depth.png",
      pos=face_c, dir=(0, 0, 1), up=(0, 1, 0), size=proj_sz,
      depth=0.012, reach=0.14, mid=0.5, blur=1.5,
      border_fade=0.15, normal_falloff=0.35,
      subdivs=1, faces=by_tag("face")
    )
  | uv_weight(4.0, faces=by_tag("face"))
  | mat(hero_skin)
```

---

## 6. Branching Appendages & Non-Humanoid Creatures (`skin_tree`)

For monkey tails, horns, antlers, wings, quadrupeds, or multi-limbed creatures, `skin_tree` builds a watertight all-quad B-Mesh directly from a tree of `(name, pos, radius, parent[, tag[, roll_deg]])` skeleton nodes:

```python
tail = skin_tree([
  ("root", (0.0, 0.72, -0.10), 0.026, -1,    "tail"),
  ("mid1", (0.0, 0.58, -0.24), 0.023, "root","tail"),
  ("mid2", (0.08, 0.42, -0.34), 0.021, "mid1","tail"),
  ("curl", (0.14, 0.34, -0.40), 0.019, "mid2","tail"),
  ("tip",  (0.18, 0.40, -0.43), 0.015, "curl","tail")
], subdivs=1, limb_segments=2) | mat(painted_fur(dorsal="#d9b07c", belly="#ebd0a7"))
```

---

## 7. Validation Checklist, Lint & Export

Always run these two checks before finalizing a character:

1. **Topology & Penetration Lint** (`0` non-manifold edges, `100%` watertight parts, check garment-to-body clearances):
   ```bash
   kiln inspect character.kiln --lint
   ```
2. **Orthographic Front / Side / 4-View Studio Preview, Reference Diff & GPU-Ready KTX2 `.glb` Bake**:
   ```bash
   # Measure front/side turnaround PNGs into calibrated proportions
   kiln measure ref_front.png ref_side.png --height 1.56

   # Repeatable multi-view preview + silhouette IoU comparison against ref_front.png
   kiln eval character.kiln --preview front:char_front.png --preview right:char_right.png --preview quad:char_quad.png --ref ref_front.png --width 512 --height 512

   # Production 1024px KTX2 .glb (ETC1S sRGB albedo + UASTC 4x4 normal/ORM + full mip chains)
   kiln bake character.kiln --res 1024 --textures ktx2 --out character.glb --preview front:character_front.png
   ```
