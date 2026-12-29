# Building Game Characters in `kiln`

This guide covers the recommended end-to-end workflow for modeling, sculpting, clothing, texturing, and validating stylized or realistic **3D game characters** in `.kiln` — producing clean watertight 2-manifold meshes, auto-unwrapped UVs, and baked PBR `.glb` assets.

> **Golden Rule — Separate Base Proportions from Clothing & Sculpt from a Neutral Smooth Cage**: Never model a full clothed + haired character in one pass from a posed concept image, and avoid relying on rigid preset archetypes that force pre-baked muscle bumps onto every character. Always start from a **clean, bump-free neutral quad cage** (`muscle_tone=0.0` / `smooth_base`), insert **Blender `Ctrl+R`-style edge loops (`loop_cut`)** where finer silhouette curvature is needed, **trace your front/side turnaround (`trace_turnaround`)**, fine-tune local areas with **proportional slim/fatten rings (`shape_ring`)**, and verify the unclothed base mesh against `--ref` **before** extracting garments and hair.

---

## 1. Recommended 6-Stage Workflow (Human + AI Agents)

1. **Stage 1 — Prep Canonical Ortho Sheets & Run `kiln measure`**
   - When starting from a posed, clothed 2D illustration, first generate (or sketch) clean orthographic **front + side T-pose** unclothed mannequin sheets on a flat solid background (Sheet A: bald unclothed T-pose front & side mannequin, Sheet B: front face close-up + optional depth map, Sheet C: outfit & hairstyle reference).
   - Run `kiln measure <front.png> [side.png] [--height 1.50]` to measure exact anatomical landmarks (`crotch`, `waist`, `armpit`, `shoulder`, `neck`), `head_scale`, segment length ratios, and torso/limb widths automatically — zero manual pixel-to-meter guessing.
2. **Stage 2 — Start from a Neutral Bump-Free Smooth Base Cage (`muscle_tone=0.0` / `smooth_base`)**
   - Build a clean, circular-ring all-quad mannequin using `humanoid_base(..., muscle_tone=0.0, pose="tpose")` (or `smooth_base(...)`) calibrated with the overall `height`, `head_scale`, `torso_len`, `leg_len`, `arm_len`, `neck_len`, `hand_scale`, and `foot_scale` measured in Stage 1.
   - Keeping `muscle_tone=0.0` (or `0.05..0.20` for soft stylized anatomy, raising toward `1.0` only when you specifically want defined athletic deltoid/bicep/quad/calf ridges) eliminates forced "action-figure" muscle bumps so the silhouette is yours to shape cleanly.
3. **Stage 3 — Blender `Ctrl+R` Loop Cuts (`loop_cut`), Whole-Body Tracing (`trace_turnaround`) & Proportional Ring Shaping (`shape_ring`)**
   - **Add loops first (`Ctrl+R`)**: Insert extra quad edge rings *only* where your reference curves sharply (waist/ribs, calves/shins, forearms, cheeks) using `loop_cut(at=..., dir=y, cuts=2, smooth=true, mirror_x=true)` — Catmull-Rom curvature interpolation keeps new cuts silky-smooth and 100% watertight all-quad.
   - **Trace front + side turnarounds smoothly**: Pipe into `trace_turnaround("front.png", side="side.png", strength=1.0, smooth=3)` to conform torso width/depth/S-curve, bilateral leg thickness & ankle X stance, bilateral arm thickness & Y height, and head aspect simultaneously across Taubin-smoothed shoulder/hip junctions (zero boundary steps).
   - **Slim / fatten locally (`O`-key proportional editing)**: Refine any region smoothly with `shape_ring(at=..., scale=(sx, sz), shift=..., axis="auto", radius=0.12, smooth=2, mirror_x=true)` — C² Wendland geodesic falloff crosses region boundaries (`pelvis ↔ thigh`, `chest ↔ upper_arm`) seamlessly followed by volume-preserving Taubin smoothing so transitions never crease.
   - **Turnaround & landmarks**: When shaping from 2D art, run `kiln measure <front.png> [side.png]` (also reports chest, waist, hip, mid-thigh, knee, calf, ankle, elbow, and wrist proportions), insert `loop_cut` slices where curvature bends, trace with `trace_turnaround` / `shape_ring`, and verify front/side silhouettes against `--ref`.
   - **Volumetric & curve sculpting**: Build or fuse muscle volumes using `anatomy_muscle_sdf(...)` or `voxel_remesh(...)`, project a clean all-quad `humanoid_base` cage onto high-res geometry with guarded `shrinkwrap(..., max_dist=..., max_angle=..., relax=...)`, carve clean muscles/folds along surface curves via `project_curve` + `sculpt_stroke`, blend boundaries cleanly with masked `mesh_filter`, and transfer crisp normal/AO/curvature maps onto the lightweight low-poly mesh via `bake_from(high)`.
4. **Stage 4 — Facial & Material Detail, External `.obj`/`.glb` Bases & Targeted Creases**
   - Shade the built-in 3D facial topology (`eye_sclera`, `eye_iris`, `eye_pupil`, `eyelids`, `brows`, `lips`), project 2D face depth/albedo with `displace_proj` + `decal_proj`, or import an artist-sculpted base mesh with `load("base.obj", center=true, ground=true, groups_as_tags=true) | transfer_tags(humanoid_base())`.
   - Sharpen garment seams, armor rims, and anatomical creases using `crease(boundary_of=by_tag("chest"), weight=0.9)` or `sculpt_brush("crease", ...)`.
5. **Stage 5 — Conform Garments, Surface Straps, Hair & Creature Appendages**
   - Extract non-clipping, watertight double-walled garments directly from the verified body using `extract(...)` (combining region tags with selector boolean operators `&`, `+`, `-`, `!` before `border_smooth`), strip occluded unseen skin beneath opaque clothes with `cull_under([vest, trousers, ...])`, and project belts/straps cleanly over the surface with `project_curve(...)` piped into `tube(...)` or `sweep(...)`.
   - Build collision-aware anime hair blades with `hair_lock(...)` or the layered `hair_anime_bob(body)` macro, and multi-branching tails, horns, or wings with `skin_tree(...)`.
6. **Stage 6 — Painterly PBR Shading, Clay Inspection, Debug Camera & KTX2 `.glb` Bake**
   - Inspect sculpted planes quickly with `--channel clay` and 360° `--view ring` (or `--focus "chest|upper_arm"` + `--cam-yaw`/`--cam-pitch`/`--cam-zoom`) without triggering texture bakes.
   - Apply `painted_skin`, `painted_cloth`, `painted_leather`, `painted_hair`, or custom Tex-Graph shaders, boost facial UV texels with `uv_weight(4.0, faces=by_tag("face|lips|brows|eyelids"))`, run `kiln inspect <file.kiln> --lint`, and bake all transferred/PBR maps + KTX2 `.glb` (`--textures ktx2`).

---

## 2. Modern Body Topology (v3) & Built-In Region Tags

`humanoid_base`, `smooth_base`, `head_base`, and `hand_base` generate **100% polygonal, watertight, all-quad** cages in native Y-up meters (`+Y` up, `+Z` forward, `+X` right), grounded at `y = 0` and symmetric across `X = 0`. `humanoid_base` builds a 24-column anatomically contoured torso, 12-sided muscle-profiled limbs, 3-loop elbows/knees, arched palm pads, and 2-segment toes whose anatomical plane definition scales smoothly via `muscle_tone` (`0.0` neutral stylized clay to `1.0` athletic anatomy).

```python
import "std/anatomy.kiln"
import "std/characters.kiln"

# 1. Neutral, bump-free smooth quad base (`muscle_tone=0.0`, circular limb rings)
_base = humanoid_base(
  height=1.50, pose="tpose", muscle_tone=0.0,
  head_scale=1.66, head_w=0.98, head_h=1.02, head_d=0.92,
  torso_len=0.98, leg_len=0.85, arm_len=0.93, neck_len=0.62,
  hand_scale=1.34, foot_scale=1.34, wrist_thick=1.22, ankle_thick=1.26,
  style="anime", anime=0.95, eye_size=1.48, eye_height=1.40, iris_size=1.35,
  include_eyes=true, subdivs=1
)

# 2. Drop Blender Ctrl+R loop cuts where we want extra silhouette curvature
_body = _base
  | loop_cut(at=(0.0, 0.85, 0.0),  dir=y, cuts=2, smooth=true)                # waist/torso loops
  | loop_cut(at=(0.12, 0.28, 0.0), dir=y, cuts=2, smooth=true, mirror_x=true) # calf/shin loops
  | loop_cut(at=(0.45, 1.05, 0.0), dir=x, cuts=2, smooth=true, mirror_x=true) # forearm loops

  # 3. Trace front + side turnaround silhouettes smoothly across the whole body
  | trace_turnaround("ref_front.jpg", side="ref_side.jpg", strength=1.0, smooth=3)

  # 4. Fine-tune local areas with O-key proportional ring slimming/fattening
  | shape_ring(at=(0.0, 0.85, 0.0),  scale=(0.94, 0.96), radius=0.16, smooth=2)
  | shape_ring(at=(0.13, 0.26, 0.0), scale=(1.08, 1.04), radius=0.12, smooth=2, mirror_x=true)
  | smooth(60)
```

> **Tip**: `smooth_base(height=1.60, pose="tpose", style="anime", head_scale=1.0, subdivs=1)` is a shorthand for `humanoid_base(..., muscle_tone=0.0)`. Optional `archetype="adult|teen|jrpg|chibi|heroic|brute"` presets also exist for rapid prototyping, but starting from `muscle_tone=0.0` + `loop_cut` + `trace_turnaround` + `shape_ring` gives far better bespoke fidelity to any 2D reference.

### Region Tags on `humanoid_base` / `head_base` / `hand_base`

Every quad inherits its semantic region tag through `loop_cut`, `subsurf`, `trace_turnaround`, `shape_ring`, `silhouette`, `ffd`, `sculpt_*`, and `extract`:

| Body Zone | Region Tags (`by_tag("...")`) | Typical Use |
|---|---|---|
| **Head & Face** | `scalp`, `face`, `brows`, `eyelids`, `nose`, `lips`, `ears`, `neck` | Hair caps (`scalp`), high-res facial UVs & depth projection (`face`), per-feature materials (`brows`, `lips`), pointed/creature ear tweaks (`ears`) |
| **3D Eyeballs** | `eye_sclera`, `eye_iris`, `eye_pupil` | Separate watertight eyeball spheres inside orbital sockets; query right/left eye centers via `by_tag("eye_iris") & by_box((0,-10,-10),(10,10,10))` |
| **Torso** | `chest`, `abdomen`, `pelvis` | Vests, tunics, armor breastplates, belts, trousers, torso `loop_cut`/`silhouette` shaping |
| **Arms** | `upper_arm`, `forearm`, `wrist` | Sleeves, bracers, flared cuffs, `loop_cut`/`shape_ring`/`limb_profile` shaping |
| **5-Finger Hands** | `palm`, `thumb`, `index`, `middle`, `ring`, `pinky` | 5-finger `fitted_gloves`, fingerless gloves (`by_tag("wrist|palm")`), rings/claws |
| **Legs & Feet** | `thigh`, `shin`, `foot` | Trousers, greaves, split-cuff boots, thigh/calf `loop_cut`/`shape_ring` shaping |

`by_tag(...)` accepts single tags (`"chest"`), `|`-delimited unions (`"chest|abdomen"`), list literals (`["chest", "abdomen"]`), and `*` prefix wildcards (`"eye*"`).

---

## 3. Blender-Style Loop Cuts, Tracing & Curvature Shaping

### A. Blender `Ctrl+R` Quad Edge-Loop Insertion (`loop_cut`)

`loop_cut(at, dir=(0,1,0), cuts=1, slide=0.0, smooth=true, mirror_x=false, faces=all)` walks opposite edges around an all-quad edge ring perpendicular to `dir`, splits each traversed quad into `cuts + 1` quads with Catmull-Rom curvature smoothing (`smooth=true`), and keeps the mesh 100% watertight with zero T-junctions. Always insert `loop_cut` slices **before** tracing or shaping so curves have local density right where you need it:

```python
_body = _body
  | loop_cut(at=(0.0, 0.86, 0.0),  dir=y, cuts=3, smooth=true)                     # torso/waist
  | loop_cut(at=(0.12, 0.30, 0.0), dir=y, cuts=2, slide=0.1, mirror_x=true)        # shins/calves
  | loop_cut(at=(0.45, 1.05, 0.0), dir=(1, 0, 0), cuts=2, mirror_x=true)           # T-pose forearms
```

### B. Whole-Body Smooth Turnaround Tracing (`trace_turnaround` & `fit_silhouette`)

- **`trace_turnaround(front_path, side="", strength=1.0, smooth=2)`**: Automatically conforms torso width/depth/S-curve, bilateral leg thickness & ankle X stance, bilateral arm thickness & Y height, and head width/depth simultaneously across Taubin-smoothed shoulder/hip junctions while keeping 3D eyeballs centered in their sockets.
- **`fit_silhouette([faces], front_path, side="", feather=0.04, subdivs=0, pin_ends=true)`**: Conforms a single selected zone directly to turnaround images; set `pin_ends=true` on open sub-regions (`pelvis|abdomen|chest`) to roll off smoothly into neighboring sockets with zero step.

### C. Blender `O`-Key Proportional Ring Slimming & Fattening (`shape_ring`)

`shape_ring(at, scale=(sx, sz), shift=(dx, dy, dz), axis="auto", radius=0.10, smooth=2, mirror_x=false, faces=all)` scales or shifts cross-sections smoothly around the local curved centerline using C² Wendland geodesic falloff (so editing a forearm never bleeds across air onto the hip, while waist/hip/shoulder edits cross region-tag borders smoothly) followed by `smooth` volume-preserving Taubin transition passes:

```python
_body = _body
  | shape_ring(at=(0.0, 0.84, 0.0),  scale=(0.88, 0.92), radius=0.16, smooth=2)                 # slim waist
  | shape_ring(at=(0.12, 0.28, 0.0), scale=(1.15, 1.10), radius=0.12, smooth=2, mirror_x=true)  # fatten calves
  | shape_ring(at=(0.48, 1.05, 0.0), scale=1.12, axis="auto", radius=0.10, smooth=2, mirror_x=true) # thicken forearms
```

### D. High-to-Low Sculpting: Volumes (`voxel_remesh`), Curve Strokes (`sculpt_stroke`), Filters (`mesh_filter`) & `bake_from`

Beyond turnaround silhouette tracing, you can block out anatomical/creature volumes, carve clean lines along surface curves, blend transitions with feathered masks, and bake sculpted high-res detail onto the clean 20–40k tri game cage:

```python
import "std/anatomy.kiln"
import "std/characters.kiln"

# 1. Smooth volumetric muscle blockout + high-res detail pass
_muscle_vol = anatomy_muscle_sdf(height=1.80, build=0.6) | sdf_mesh(res=64)
_clav_pts   = _muscle_vol | project_curve([(0.02, 1.43, 0.08), (0.09, 1.44, 0.07), (0.16, 1.42, 0.03)], offset=0.0, smooth=2)
_high_sculpt = _muscle_vol
  | sculpt_stroke("crease", _clav_pts, amount=0.008, radius=0.018, taper=0.25, mirror_x=true)
  | mesh_filter("smooth", strength=0.30, iters=2)

# 2. Wrap clean all-quad tagged cage onto sculpt (guarded against armpit/groin snapping) & transfer high->low maps
body = humanoid_base(height=1.80, build=0.6, muscle_tone=0.8, subdivs=1)
  | shrinkwrap(_high_sculpt, offset=0.0, max_dist=0.08, max_angle=70, relax=4)
  | bake_from(_high_sculpt, distance=0.04, match_tags=true, maps="normal,ao,curvature")
  | crease(boundary_of=by_tag("chest"), weight=0.6)
  | mat(painted_skin())
```

- **`voxel_remesh(voxel_size=0, resolution=48, smooth_iters=2, project_iters=2, mirror_x=false, ...)`**: Fuses overlapping closed primitives or muscle spheres/capsules into a single watertight manifold ready for `sculpt_stroke` and `shrinkwrap`.
- **`sculpt_stroke(kind, points, amount=0.01, radius=0.05, taper=0.20, ...)`**: Sweeps `clay`, `flatten`, `pinch`, `draw`, `scrape`, or `crease` continuously along a 3D spline / `project_curve(...)` path with endpoint tapering and optional `mirror_x=true`.
- **`mesh_filter(kind="smooth|relax|inflate|sharpen|flatten", strength=0.35, iters=3, faces=all, feather=0.02, mirror_x=false)`**: Applies regional or full-body Taubin smoothing, tangential relaxation, inflation, sharpening, or planar flattening with smooth distance feathering.
- **`load("mesh.obj", scale=1.0, center=true, ground=true, groups_as_tags=true) | transfer_tags(humanoid_base())`**: Imports external quad/polygonal `.obj`/`.glb` bases and transfers canonical `humanoid_base` `RegionId` tags automatically.
- **`ffd(grid=(nx, ny, nz), edits=[...], faces=..., mirror_x=true, feather=0.05)`** & **`sculpt_grab` / `sculpt_inflate` / `sculpt_crease` / `sculpt_smooth` / `sculpt_brush`**: Smooth 3D Bezier cage edits and local brushes (`sculpt_brush` supports `clay`, `flatten`, `pinch`, `draw`, `scrape`, and `crease`).

### E. Numerical Landmark & Proportion Verification (`region_*`)

Never hardcode magic world coordinates after morphing `height` or `head_scale`. Query exact region bounds, surface centroids, and outward normals directly:

```python
eye_r     = _body | region_center(by_tag("eye_iris") & by_box((0, -10, -10), (10, 10, 10)))
waist_sz  = _body | region_size(by_tag("abdomen"))
buckle_pt = _body | region_center(by_tag("pelvis") & front)
buckle_n  = _body | region_normal(by_tag("pelvis") & front)
```

---

## 4. Tailored Non-Clipping Garments (`extract`, Selector Algebra, `project_curve`, `cull_under`)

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

# Surface-hugging leather cross-strap via `project_curve`
strap_pts = _body | project_curve([(-0.10, 1.12, 0.08), (0.02, 0.96, 0.10), (0.12, 0.82, 0.07)], offset=0.014, smooth=3)
strap     = tube([(p, 0.012) for p in strap_pts], segs=8) | mat(painted_leather(color="#5e3a20"))

# Collision-aware layered anime hair (`hair_anime_bob` / `hair_lock`)
hair = hair_anime_bob(_body, len=0.22, volume=1.0) | mat(painted_hair(base="#d49b44"))

# Strip hidden skin underneath opaque garments (watertight caps + 3-4x higher face UV texels!)
body = _body | cull_under([shirt, vest, trousers, gloves, boots], max_depth=0.045, keep_rim=1)
```

- **Layering rule**: Increase `offset` monotonically from inner to outer layers (e.g. skin `0.000` → shirt `0.004` → vest `0.009` → strap `0.014`) so outer layers never pierce inner layers.
- **Conforming external props**: Pipe modeled armor plates, shoulder pads, or pouches into `shrinkwrap(_body, offset=0.006, mode="nearest")` to mold them onto the body surface.

---

## 5. Two Ways to Build Faces: 3D Tags vs. 2D AI Depth + Albedo Projection

### Option A — Pure 3D Tagged Topology (Zero External Images)
Assign `std/characters.kiln` materials directly to the built-in facial tags and boost facial UV priority:

```python
body = _body
  | uv_weight(4.0, faces=by_tag("face|lips|brows|eyelids"))
  | mat(painted_skin(base="#eab997", blush="#d9806c"))
  | mat(painted_hair(base="#7a4c28"), faces=by_tag("brows"))
  | mat(lip_mat(color="#d89a86"), faces=by_tag("lips"))
  | mat(eye_sclera_mat(), faces=by_tag("eye_sclera"))
  | mat(eye_iris_mat(color="#15887c"), faces=by_tag("eye_iris"))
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

## 7. Game-Ready ~5K-Triangle Workflow (External `.glb`/`.obj` + High-to-Low `bake_from`)

When dressing an external humanoid base mesh (e.g. a 3–5K-tri Tripo, MakeHuman, or artist-sculpted `.glb`/`.obj`) for real-time games, naive `subsurf(1)` + un-decimated garment extraction easily balloons past 50K tris and 20+ draw calls. The pattern below keeps a fully clothed, **100% watertight** character around **~5,000 triangles and 1 draw call** without losing facial or sculpted garment fidelity:

1. **Keep the un-subsurfed base for visible skin**: Apply `transfer_tags` and gentle proportion edits (`shape_ring`, `mesh_filter`) on `_body_base`, and only call `subsurf(1)` on a separate `_body_hi` copy used for smooth garment extraction and `bake_from()` normal/AO baking. This preserves the artist's original face and 5-finger hand topology instead of subdividing and distorting it back down.
2. **Cull occluded skin *before* decimating `body`**: Pass watertight `solid=true` high-poly garments into `cull_under(..., max_depth=0.06, keep_rim=1)` so hidden torso, leg, and foot skin is stripped cleanly. *(Tip: if you `ground()` boots, pass the pre-`ground()` boot mesh to `cull_under` so foot soles stay strictly enclosed and get culled completely.)*
3. **Use `focus`-weighted QEM `decimate()` + `bake_from()`**: Weight the face (`12x`) and hands (`4x`) during `body` decimation so spare triangles collapse on flat limbs/neck rather than eyes or fingers, and attach `bake_from(_part_hi, distance=0.02)` to every decimated garment/hair/body part so smooth subsurf curvature and sculpted creases bake into the normal map.
4. **Add +2–3 mm garment clearance**: Coarser 400–500-tri garments flatten slightly across curves, so step offsets cleanly (`shirt=0.010`, `trousers=0.013`, `vest=0.018`, `belt=0.024`, `baldric=0.028`) and keep `solid=true` on garments with visible rims so edges never look jagged.

```python
import "std/anatomy.kiln"
import "std/characters.kiln"

# 1. Clean un-subsurfed base for visible skin + subsurf(1) high-poly copy for extraction & normal baking
_ref       = humanoid_base(height=1.78, pose="tpose", subdivs=0)
_body_base = load("base_character.glb", scale=1.78, center=true, ground=true, groups_as_tags=true)
  | transfer_tags(_ref, normalize_bounds=true)
  | shape_ring(at=(0.0, 1.33, 0.0), scale=(1.04, 1.04), radius=0.18, smooth=2)
  | smooth(60)
_body_hi   = _body_base | subsurf(1) | smooth(60)

# 2. Extract smooth high-poly garments, QEM-decimate to tight budgets, bake normals from high-poly
_shirt_hi = _body_hi | extract(by_tag("chest|abdomen|upper_arm"), offset=0.010, thickness=0.004, border_smooth=4, solid=true)
shirt     = _shirt_hi | decimate(target_tris=420, angle=60) | bake_from(_shirt_hi, distance=0.02) | smooth(55) | mat(mat_linen)

_vest_hi  = _body_hi | extract(by_tag("chest|abdomen") - by_box((-0.048, 0.94, 0.0), (0.048, 1.52, 0.30)), offset=0.018, thickness=0.006, border_smooth=4, solid=true)
vest      = _vest_hi  | decimate(target_tris=420, angle=55) | bake_from(_vest_hi,  distance=0.02) | smooth(55) | mat(mat_vest)

_boots_raw = _body_hi | extract(by_tag("shin|foot") & by_box((-0.40, 0.0, -0.40), (0.40, 0.39, 0.40)), offset=0.016, thickness=0.008, border_smooth=5, flare=0.012, solid=true)
_boots_hi  = _boots_raw | ground()
boots      = _boots_hi | decimate(target_tris=500, angle=55) | bake_from(_boots_hi, distance=0.02) | ground() | smooth(55) | mat(mat_leather)

# 3. Strip hidden skin (use pre-ground _boots_raw), protect face (12x) & hands (4x), bake high-poly skin normals
body = _body_base
  | cull_under([_shirt_hi, _vest_hi, _trousers_hi, _boots_raw, _bracers_hi, _belt_hi, _hair_hi], max_depth=0.06, keep_rim=1)
  | decimate(
      target_tris=1700, preserve_boundary=true, angle=60,
      focus=[
        ((0.0, 1.65, 0.04), 0.14, 12.0),   # face
        ((0.80, 1.40, 0.0), 0.14,  4.0),   # left hand
        ((-0.80, 1.40, 0.0), 0.14, 4.0)    # right hand
      ]
    )
  | bake_from(_body_hi, distance=0.025)
  | uv_weight(4.0, faces=by_tag("face"))
  | smooth(60)
  | mat(mat_skin)
```

### Typical ~5K Triangle Budget Breakdown

| Part Group | Target Tris | Notes |
|---|---:|---|
| Visible `body` (head, neck, arms, 5-finger hands) | ~1,700 | Occluded torso/legs/feet removed by `cull_under` |
| Major garments (`boots`, `trousers`, `shirt`, `vest`) | ~1,800 | ~420–500 tris each, `solid=true` + `bake_from` |
| Sculpted `hair` | ~360 | Sculpted creases baked onto low-poly cap via `bake_from` |
| Armor & accessories (`pauldron`, `bracers`, `belt`, `baldric`, `pouch`, `buckle`) | ~1,000 | Lean primitives + normal-baked extracted shells |
| 3D Eyes (`sclera`, `iris`, `pupil`) | ~180 | `sphere(segs=8, rings=6)` + low-seg iris/pupil discs |
| **Total** | **~5,000** | **1 mesh / 1 draw call** with `--atlas --merge` |

### Export Flags for Single-Draw-Call Game Assets

```bash
# Universal viewer-safe single-atlas .glb (1 mesh, 1 material, 1024px PNG, ~4 MB)
kiln bake character_5k.kiln --out character_5k.glb --atlas --merge --res 1024

# Compact engine build (KTX2 + mesh quantization, ~1–2.5 MB; add --lods 3 for auto LOD chain)
kiln bake character_5k.kiln --out character_5k_game.glb --atlas --merge --res 1024 --textures ktx2 --quantize
```

> **Tip**: At 5K tris, mesh geometry is only ~250 KB of the `.glb`; texture resolution and format dominate file size. Use `--res 1024` PNG for maximum viewer compatibility (e.g. Apple Quick Look), or `--textures ktx2 --quantize` (or `--res 512`) for shipping mobile/web builds.

---

## 8. Rigging, Auto-Skinning, Joint Limits & Skinned `.glb` Export

Once the body, garments, and hair look right, bind them directly to a shared skeleton using `rig.c3l`:

```python
# 1. Build a symmetric skeleton from region tags (or hand-author with `skeleton([...], mirror_x=true)`)
rig = humanoid_skeleton(_body, fingers=false, limits="auto")
  | joint_limits("forearm_L", x=(-10, 130), lock_z=0, mirror_x=true)

# 2. Skin the welded body (pin eyes rigidly to `head`), then copy weights onto garments & hair
body  = _body  | skin(rig, mode="geodesic", pin=[("eye*", "head")])
shirt = _shirt | transfer_weights(body, smooth=2)
vest  = _vest  | transfer_weights(body, smooth=2)
hair  = _hair  | transfer_weights(body)

# 3. Preview a posed frame, attach keyframed clips, or retarget mocap from another .glb/.gltf
rig = rig | pose([("upper_arm_L", (0, 0, -35)), ("forearm_L", (0, -45, 0))], clamp=true)
rig = rig | anim("forearm_L", sway(axis=x, angle=25, duration=1.6), clip="wave")
rig = rig
  | retarget("mocap_source.glb", clips=["idle", "walk", "run"], ground="auto", loop=true)
  | retarget("mocap_source.glb", clips=["attack", "hit"], ground="every", loop=false)
  | retarget("mocap_source.glb", clip="fall", ground="none", loop=false)
  | ground_clip("walk", feet=[("foot_L", 0.05, 0.35), ("foot_R", 0.55, 0.85)])
  | pin_joint("hand_L", (0.25, 1.35, 0.35), clip="idle", from=0.0, to=-1.0)
```

- **Welded-seam guarantee**: `skin()` runs before `triangulate()` UV/crease splits, so split vertices always carry identical bone indices and weights with zero seam tears.
- **Geodesic windowing & trunk volume**: By default `skin()` uses `sharpness=2.0`, scale-aware `eps=0` (`(1e-3 * size)^2`), knuckle digit banding, and geodesic windowing (`band=0.45` of bone length; `0` disables). `humanoid_skeleton()` also assigns anatomical trunk/head capsule radii (`grow`) kept inside the shoulder seam so raised arms do not pull the ribcage.
- **Retargeting, foot grounding & pin IK (`rig.c3l`)**:
  - `skeleton(from="base.glb", skin=0, limits="auto|none")` imports an existing glTF skin's exact rest hierarchy directly (using `inverseBindMatrices` inverse translation with node-hierarchy FK fallback) so retarget scripts never duplicate joint tables.
  - `retarget(path, clip="", clips=[], as="", ground="auto|every|none", feet=[], floor=, every_run=false, keep_root_travel=false, clamp=false, loop=, close_loop=false, aim=(from, to), speed=1, optimize=false, remove_translation=, remove_rotation=, remove_jitter=, smooth_window=0, level=, on_root=false, vertical=false)` matches arbitrary source rigs by topology/arc length (with parent-consistent exact-name refinement so cross-convention rigs like `shoulder_L` vs `clavicle_L` never collide), folds unmapped intermediate bones through world space, carries arms cleanly across T-pose ↔ A-pose, optionally optimizes clips (`rig::optimize_poses`: Gaussian jitter smoothing in playback seconds, pinned in-place/on-root motion and yaw removal, and mean sideways roll/pitch leveling), grounds continuously across stance and flight (`rig::ground_poses` with toe-subtree contact detection), closes loop seams symmetrically when `close_loop=true`, and rotates steady hold yaw onto `+Z` when `aim=("wrist_R", "wrist_L")` is given. When `optimize=true`, defaults are `remove_jitter=true`, `remove_translation=!keep_root_travel`, `remove_rotation=loop`, and `level="roll"` for looping clips (`"none"` for one-shots).
  - `optimize_clip(clip="", translation=true, rotation=true, jitter=true, window=0.1, level="none|roll|upright", on_root=false, vertical=false, linear_travel=false, hold_contacts=true, ground="auto|every|none", feet=[], floor=, every_run=false, samples=0)` applies the same Rigsmith-shared optimizer directly to one clip (or all clips when `clip=""`).
  - `kiln patch-anims <file.kiln> --target <base.glb> [-o <out.glb>] [--skeleton <name>]` atomically replaces or appends retargeted clips directly into an existing `.glb` without touching meshes, morph targets, skins, joint order, materials, `KHR_physics_rigid_bodies`, or unrelated animations.
  - `ground_clip(clip, feet=[], floor=, every_run=false, samples=0)` solves continuous root Y and toe clearance across stance and flight against the target skeleton's own limb lengths using explicit `[(joint, down, up[, off_floor]), ...]` windows or automatic contact detection.
  - `pin_joint(joint, at=, clip="", from=0, to=-1, blend=0.05, orient=, travel=(0,0,0), relative_to="", clamp=true, samples=0)` runs analytic 2-bone + CCD IK on either the static preview pose (`clip=""`) or a named clip.
- **Shifting/grounding a rigged asset**: Apply `move`/`rot`/`scale`/`xform` to both the mesh and skeleton (e.g. `_dy = -bounds(hero).min[1]; hero = hero | move(0, _dy, 0); rig = rig | move(0, _dy, 0)`).
- **Shared skin & glTF safety**: All parts bound to the same skeleton share one glTF `skin` (`inverseBindMatrices`), emit identity root TRS (node-TRS quantization is automatically disabled on skinned primitives), and export `limits="auto"` / `joint_limits(...)` as `KHR_physics_rigid_bodies` joint constraints.
- **Skinned LODs**: `--lods N` automatically transfers weights onto decimated LOD1..LOD{N-1} meshes.
- **Visual & lint checks**:
  ```bash
  kiln eval character.kiln --channel weights --skeleton --preview char_weights.png
  kiln inspect character.kiln --lint
  ```

---

## 9. Validation Checklist, Lint & Export

Always verify both geometry integrity and silhouette fidelity:

1. **Topology & Penetration Lint** (`0` non-manifold edges, `100%` watertight parts, check garment-to-body clearances):
   ```bash
   kiln inspect character.kiln --lint
   ```
2. **Turnaround Measurement, Orthographic `--ref` Diff & Single-Bake Multi-View KTX2 `.glb`**:
   ```bash
   # Measure front/side turnaround PNGs into calibrated starting ratios
   kiln measure ref_front.jpg ref_side.jpg --height 1.50

   # Fast silhouette IoU + coral/cyan diff overlay (`left` view faces right +Z; `right` faces left)
   kiln eval character.kiln --preview front:char_front_diff.png --ref ref_front.jpg --width 768 --height 768
   kiln eval character.kiln --preview left:char_side_diff.png   --ref ref_side.jpg  --width 768 --height 768

   # Inspect form with unbaked clay shading, 360-degree ring sheet, or targeted debug camera
   kiln eval character.kiln --channel clay --view ring --width 1024 --height 512 --preview char_ring.png
   kiln eval character.kiln --channel clay --focus "chest|upper_arm" --cam-yaw 32 --cam-pitch 12 --cam-zoom 1.4 --preview bust_clay.png

   # Production 1024px KTX2 .glb + 4 studio previews (auto-bakes any `bake_from` sources)
   kiln bake character.kiln --res 1024 --atlas --textures ktx2 --out character.glb \
     --preview front:char_front.png --preview left:char_side.png \
     --preview iso:char_iso.png --preview quad:char_quad.png --width 896 --height 896
   ```
