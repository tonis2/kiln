# Standard Library Catalog (`std/`)

`kiln` ships with **107 public macros across 9 modules**: parametric geometry (`std/hardware.kiln`, `std/arch.kiln`, `std/organic.kiln`, `std/anatomy.kiln`), procedural masks & smart shaders (`std/masks.kiln`, `std/materials.kiln`, `std/characters.kiln`), VFX shaders & spell shells (`std/vfx.kiln`), and declarative animation helpers (`std/anim.kiln`). All geometry dimensions are in native right-handed **Y-up** meters.

```python
import "std/hardware.kiln"
import "std/arch.kiln"
import "std/organic.kiln"
import "std/anatomy.kiln"
import "std/masks.kiln"
import "std/materials.kiln"
import "std/characters.kiln"
import "std/vfx.kiln"
import "std/anim.kiln"
```

---

## `std/hardware.kiln` (11 Macros)

Parametric fasteners, brackets, latches, handles, mechanical wheels, gears, and clock dials. Round parts take `segs` (and `rings` / `bend_segs`) so small or distant detail can fit a low-poly triangle budget.

| Macro & Signature | Geometry & Orientation |
|---|---|
| `hex_bolt(r=0.04, head_h=0.05, shaft_r=0.022, shaft_h=0.14, segs=16)` | Beveled 6-sided hex head unioned with chamfered shaft; seating face under the head lies at `y = 0` (head `+Y`, shaft `-Y`) |
| `rivet(r=0.025, h=0.018, segs=20, rings=5)` | Lathe-turned domed rivet head seated at `y = 0`, rising to `+h` (`segs=8, rings=2` → 48 tris for distant low-poly props) |
| `washer(outer_r=0.055, inner_r=0.026, h=0.012, segs=20)` | Flat circular washer with central through-bore, centered at the origin |
| `hex_nut(r=0.048, inner_r=0.024, h=0.036, segs=16)` | Top- and bottom-chamfered hex nut with central bore, centered at the origin |
| `bracket_l(w=0.25, h=0.25, d=0.16, t=0.035)` | Structural L-bracket with beveled sharp edges, centered around the origin |
| `handle_bar(span=0.30, stand_h=0.06, bar_r=0.016, segs=12, bend_segs=5)` | Swept D-shaped industrial grab handle with rounded bends; feet seated at `y = 0` |
| `crate_latch(w=0.10, h=0.14, d=0.03, segs=12)` | Beveled latch hasp plate with hinge barrel (`+Y`) and slotted clasp cutout |
| `wheel(r=0.35, width=0.22, hub_r=0.16, segs=24)` | Upright beveled wheel with dual-sided recessed hub dish and axle boss (axle along `X`) |
| `gear(r=0.30, teeth=12, thick=0.06, bore_r=0.08, tooth_h=0.045, axis=y)` | Extruded spur gear with trapezoidal teeth and optional central bore (`bore_r > 0`), centered along `axis` |
| `radial_ticks(r=0.45, count=12, tick_len=0.06, tick_w=0.015, thick=0.012, major_every=3, major_scale=1.5)` | Radial dial tick marks in the XY plane facing `+Z`, with longer/wider major ticks every `major_every` steps |
| `clock_dial(r=0.50, thick=0.05, bezel_w=0.04, hour_deg=300, min_deg=60)` | Complete clock face in the XY plane facing `+Z` (back plate, beveled outer bezel ring, 12 `radial_ticks`, center pin, and rotated hour/minute hands), with region tags `dial_face`, `bezel`, `ticks`, `hands`, and `pin` for `by_tag(...)` styling |

### Example

```python
import "std/hardware.kiln"

material iron = preset("cast_iron", wear=0.6)
material steel = preset("brushed_steel", wear=0.4)
material brass = pbr(color="#d4a84f", rough=0.25, metal=0.95)
material cream = pbr(color="#f0ead8", rough=0.75)

bracket = bracket_l(w=0.30, h=0.30, d=0.18, t=0.04) | ground() | mat(iron)
bolts = [
  hex_bolt(r=0.025, head_h=0.03, shaft_r=0.014, shaft_h=0.06)
    | move(0.08, 0.04, z)
    | mat(steel)
  for z in [-0.045, 0.045]
] | merge()
cog = gear(r=0.24, teeth=16, thick=0.05, axis=z) | move(0, 0.35, 0) | mat(brass)
clock = clock_dial(r=0.42, hour_deg=300, min_deg=60)
  | move(0.9, 0.6, 0)
  | mat(brass)
  | mat(cream, faces=by_tag("dial_face"))
```

---

## `std/arch.kiln` (19 Macros)

Modular architectural, roofing, timber framing, masonry, and diorama plinth building blocks ready for kitbashing and level assembly.

| Macro & Signature | Geometry & Orientation |
|---|---|
| `plank(length=1.6, width=0.18, thick=0.035, bevel_w=0.005)` | Beveled timber plank (length `X`, thickness `Y`, width `Z`), centered at origin |
| `beam(length=2.4, w=0.16, h=0.20, bevel_w=0.012)` | Structural beveled timber/stone beam (length `X`, height `Y`, width `Z`), centered at origin |
| `column_pillar(r=0.26, h=2.6, base_w=0.68, base_h=0.24, segs=16)` | Stepped plinth, cylindrical shaft, and beveled capital unioned into one solid, grounded at `y = 0` |
| `arch_block(w=1.8, h=2.2, depth=0.45, opening_w=1.0, spring_h=1.2)` | Solid archway wall block with semicircular CSG through-opening along `Z`, grounded at `y = 0` |
| `stair_flight(steps=6, width=1.2, rise=0.18, run=0.28)` | Stepped staircase extruded cleanly along `X`, centered in `X`/`Z` and grounded at `y = 0` |
| `window_frame(w=1.0, h=1.3, depth=0.16, frame_t=0.08)` | Four-pane window frame with recessed central mullion and transom crossbar, centered at origin |
| `battlement(w=2.4, h=1.1, depth=0.45, merlons=3)` | Crenellated castle parapet wall segment with `merlons` merlons and embrasures, grounded at `y = 0` |
| `roof_gable(span=4.0, depth=5.0, rise=1.6, overhang=0.25, thick=0.14)` | Pitched two-slope chevron gable roof extruded along `Z`; bearing plates at `x = ±span/2` sit at `y = 0` with overhang eaves |
| `roof_hip(span=4.0, depth=5.0, rise=1.6, overhang=0.25, thick=0.14)` | Four-slope hipped roof lofted from eave footprint at `y = 0` up to a clamped ridge at `y = rise` |
| `roof_pyramid(w=3.0, d=3.0, rise=2.2, overhang=0.20, thick=0.12)` | Four-sided pyramidal tower/turret roof rising to apex at `y = rise` with optional base fascia skirt `thick`, grounded at `y = 0` |
| `shingle_slope(w=4.0, length=2.4, rows=6, cols=8, thick=0.025, overlap=0.15)` | Staggered overlapping roof shingle courses in XZ (`w` along `X`, `length` along `Z`), seated at `y = 0` |
| `dormer(w=1.0, h=1.2, depth=1.1, roof_rise=0.45, overhang=0.12, thick=0.08)` | Gable-roofed dormer housing with side cheeks, front window cutout/frame, sill, and pitched roof cap, grounded at `y = 0`, facing `+Z` |
| `chimney(w=0.65, d=0.65, h=1.8, cap_overhang=0.08, flues=1)` | Stepped masonry chimney stack with corbelled crown cap and `flues` terracotta flue pot(s), grounded at `y = 0` |
| `porch_hood(w=1.6, depth=0.9, rise=0.38, thick=0.08, brackets=true)` | Cantilevered entry canopy extending `+Z` from `z = 0`, with optional diagonal timber support brackets (`beam_between`) |
| `frame_rect(w=1.2, h=1.8, depth=0.12, bar_w=0.08)` | Four-sided beveled rectangular timber framing ring centered at origin |
| `half_timber_bay(w=2.0, h=2.4, depth=0.12, bar_w=0.10, brace="x")` | Modular half-timbered wall bay centered at origin with `brace="x"\|"k"\|"slash"\|"backslash"\|"studs"\|"none"` |
| `fence(length=2.4, height=1.0, style="picket", posts=3, post_w=0.08, rail_h=0.05)` | Modular fence run along `X` grounded at `y = 0`; supports `"picket"` (pointed pickets) and `"rail"` (split rails) |
| `stone_wall(length=2.4, h=0.9, depth=0.35, courses=3, steps=0)` | Coursed staggered beveled stone wall along `X` grounded at `y = 0`; `steps > 0` terraces height across `steps` segments |
| `strata_slab(w=6.0, d=6.0, layers=3, h=0.6, taper=0.08)` | Layered tabletop diorama base plinth with `layers` stepped beveled geological strata, grounded at `y = 0` |

### Example

```python
import "std/arch.kiln"

material stone = preset("stone_brick", grime=0.5)
material timber = preset("oak_wood", wear=0.3)

plinth = strata_slab(w=6.0, d=5.0, layers=3, h=0.5) | mat(stone)
bay = half_timber_bay(w=2.4, h=2.2, brace="k") | move(0, 1.6, 0) | mat(timber)
roof = roof_gable(span=3.2, depth=3.6, rise=1.2) | move(0, 2.7, 0) | mat(stone)
stack = chimney(h=2.0, flues=2) | move(1.0, 2.4, -0.8) | mat(stone)
wall = stone_wall(length=3.0, h=0.9, steps=3) | move(0, 0.5, 1.6) | mat(stone)
```

---

## `std/organic.kiln` (7 Macros)

SDF-sculpted natural environment props (automatically QEM-decimated to game budgets) plus faceted crystal formations.

| Macro & Signature | Geometry & Orientation |
|---|---|
| `rock_boulder(r=0.6, seed=1, amp=0.12, freq=2.4, res=36, target_tris=600)` | Weathered organic boulder with FBM displacement and flat seated base at `y = 0` |
| `rock_crag(w=0.9, h=1.4, d=0.75, seed=7, res=38, target_tris=800)` | Jagged ridged stone spire with flanking rock shoulder, grounded at `y = 0` |
| `mushroom(stem_r=0.08, stem_h=0.38, cap_r=0.28, res=36, target_tris=600)` | Curved smooth-blended stem with hollowed dome cap, grounded at `y = 0` |
| `tree_trunk(r_bot=0.24, r_top=0.12, h=2.4, seed=3, res=40, target_tris=900)` | Tapered trunk with 4 flared root buttresses, 2 upper fork stubs, and ridged bark displacement, grounded at `y = 0` |
| `canopy_cluster(r=0.85, seed=5, res=36, target_tris=700)` | Stylized foliage puff built from 5 smooth-blended organic lobes and FBM displacement |
| `crystal_spire(r=0.14, h=0.75, sides=6)` | Flat-shaded faceted hexagonal crystal spire grounded at `y = 0` |
| `crystal_cluster(scale_s=1.0)` | Three angled crystal spires unioned and bisected flush onto `y = 0`, flat-shaded |

### Example

```python
import "std/organic.kiln"

material bark = preset("oak_wood", grime=0.6)
material moss = preset("stylized_paint", color="#3f6e34")
material crystal_mat = pbr(color="#154d5c", rough=0.15, metal=0.1) | emissive(color="#2af2ff", strength=3.0)

trunk = tree_trunk(r_bot=0.26, r_top=0.13, h=2.4, seed=9) | mat(bark)
foliage = canopy_cluster(r=1.0, seed=12) | move(0, 2.55, 0) | mat(moss)
boulder = rock_boulder(r=0.55, seed=4) | move(1.1, 0, 0.5)
crystals = crystal_cluster(scale_s=0.7) | move(-0.9, 0, 0.4) | mat(crystal_mat)
```

---

## `std/masks.kiln` (7 Macros)

Procedural scalar mask generators (`[0, 1]`) driven by baked geometry maps (`curvature`, `edge_wear`, `ao`, `cavity`, `bent_ny`, `ny`, `by`) and 3D breakup noise for use inside `material name { ... }` blocks and `layer(mask=...)` stages.

| Macro & Signature | Mask Output |
|---|---|
| `mask_edge_wear(curv=curvature, wear=edge_wear, grunge=ridged(14, 3), level=0.48, contrast=0.72, grunge_amount=0.55)` | Convex edge wear and chipping mask modulated by directional/ridged grunge |
| `mask_dirt(ao_in=ao, cav=cavity, up=ny, grunge=fbm(9, 4), level=0.48, contrast=0.65)` | Occluded crevice and sheltered-cavity dirt accumulation mask |
| `mask_dust(up=bent_ny, ao_in=ao, grunge=fbm(10, 3), level=0.52, contrast=0.68)` | Sky-facing surface dust settling driven by unoccluded `bent_ny` and AO |
| `mask_rust(cav=cavity, ao_in=ao, grunge=warped(8, 0.7), drips_amt=0.45, level=0.50, contrast=0.68, seed=0)` | Crevice-seeded oxidation mask with domain-warped blooms and downward streaks |
| `mask_ground(height=by, grunge=fbm(8, 3), reach=0.24, contrast=0.65)` | Lower-elevation ground contact splash/dampness gradient along normalized `by` |
| `mask_light(dir_x=0.4, dir_y=0.8, dir_z=0.4, soft=0.35)` | Directional surface orientation mask relative to `(dir_x, dir_y, dir_z)` with softness `soft` |
| `mask_drips(scale=6.0, length=1.3, cav=cavity, ao_in=ao, level=0.50, contrast=0.68, seed=0)` | Gravity-driven `-Y` rain/rust streak mask anchored to cavities and occluded seams |

### Example

```python
import "std/masks.kiln"

material painted_armor {
  wear = mask_edge_wear(level=0.52, contrast=0.76)
  dust = mask_dust(level=0.55)
  pbr(color="#3c4c5c", rough=0.42, metal=0.20)
    | layer(color="#bcc4cc", rough=0.22, metal=0.94, bump=-0.06, mask=wear)
    | layer(color="#8c8376", rough=0.90, metal=0.0, mask=dust * 0.65)
}
```

---

## `std/materials.kiln` (8 Macros)

Composable Substance / Material Maker–style smart material layers (pipeable onto any base material) and standalone procedural materials.

| Macro & Signature | Material Behavior |
|---|---|
| `smart_moss(base, amount=0.48, scale=11.0, contrast=0.75, seed=0)` | Pipeable sky-facing moss coat height-blended onto `base` using `bent_ny`, AO, multi-tone foliage color, subtle organic velvet sheen (`KHR_materials_sheen`), and `clearcoat=0.0` / `anisotropy=0.0` to break glossy coats and brushed metallic anisotropy underneath |
| `smart_rust(base, amount=0.48, drips_amt=0.45, scale=10.0, contrast=0.78, seed=0)` | Pipeable pitted iron-oxide rust layer (`metal=0.0`, `clearcoat=0.0`, `anisotropy=0.0`) with downward drips height-blended over `base`, stripping underlying clearcoat and brushed metallic anisotropy |
| `smart_edge_chip(base, under_color="#CFD4D9", under_rough=0.18, under_metal=1.0, curv=curvature, level=0.46, contrast=0.74, seed=0)` | Pipeable chipped-paint edge wear exposing a matte primer rim and underlying physical metallic surface along convex edges while stripping clearcoat (`clearcoat=0.0`) |
| `smart_grime(base, amount=0.46, reach=0.22, color="#1a1712", seed=0)` | Pipeable crevice dirt and lower-`by` ground grime weathering pass over `base` that also strips clearcoat (`clearcoat=0.0`) and metallic anisotropy (`anisotropy=0.0`) |
| `smart_stone_wall(scale=4.0, ratio=2.0, moss=0.35, seed=0)` | Standalone variable-length dressed stone wall built with `uneven_bricks`, per-stone `cell_uv` grain, `slope_blur`, height curvature/HBAO, dielectric cavity specular occlusion (`KHR_materials_specular`) on pores and recessed mortar, and optional moss |
| `smart_aged_bronze(patina=0.52, wear=0.50, seed=0)` | Standalone cast bronze (`metal_f0("bronze")`) with subtle brushed metallic anisotropy (`anisotropy=0.38`, `KHR_materials_anisotropy`), strictly dielectric matte crevice tarnish and verdigris patina (`anisotropy=0.0`), and burnished metallic highlights on raised edges |
| `smart_oak_planks(base_color="#8a623c", scale=4.0, ratio=4.0, gap=0.024, wear=0.35, seed=0)` | Standalone seamless `tileable=true` oak floorboards with independent per-plank `cell_uv(wood_grain)` + `cell_uv(fibers)`, horizon `height_ao`, and fine `scratches` |
| `smart_woven_cloth(base_color="#4b5a68", scale=18.0, stitch=1, wear=0.25, seed=0)` | Standalone seamless `tileable=true` interlaced fabric using `weave_grid`, aligned yarn `cell_uv(fibers)`, surface fuzz, horizon `height_ao`, and yarn-masked grazing micro-fiber `sheen(...)` (`KHR_materials_sheen`) |

### Example

```python
import "std/materials.kiln"

material ruined_wall = smart_stone_wall(scale=4.5, ratio=2.2, moss=0.45, seed=3)
material weathered_hull = pbr(color="#4a5d4e", rough=0.44, metal=0.18)
  | smart_edge_chip(level=0.50)
  | smart_rust(amount=0.42, drips_amt=0.50)
  | smart_grime(amount=0.40, reach=0.25)
material statue = smart_aged_bronze(patina=0.58, wear=0.55)
```

---

## `std/anatomy.kiln` (3D Characters, Fitted Garments & Low-Poly Kit)

Surface-conforming garment extractors, fitted hair, and full 3D character builders built over `humanoid_base(...)`, alongside backward-compatible modular low-poly humanoid and quadruped builders.

### Next-Gen 3D Character & Fitted Garment Helpers

| Macro & Signature | Behavior |
|---|---|
| `smooth_base(height=1.60, pose="tpose", style="anime", head_scale=1.0, subdivs=1)` | Neutral bump-free stylized mannequin (`humanoid_base(..., muscle_tone=0.0)`) ready for `trace_turnaround`, `loop_cut`, and `shape_ring` |
| `anatomy_muscle_sdf(height=1.80, build=0.0, feminine=0.0, heavy=0.0)` | Smooth-unioned (`sdf_union`) anatomical torso + limb muscle blockout SDF in Y-up meters ready for `sdf_mesh` -> `shrinkwrap` -> `bake_from` |
| `character_humanoid(archetype="adult\|teen\|jrpg\|chibi\|heroic\|brute", height=..., build=..., feminine=..., muscle_tone=..., hand_scale=..., foot_scale=..., wrist_thick=..., ankle_thick=..., hip_spacing=..., shoulder_slope=..., eye_y=..., nose_y=..., mouth_y=..., pose="apose", ear_style="human", skin_color="#dda985", lip_color="#ad625a", iris_color="#3b6b4c", tunic=false, trousers=false, boots=false, gloves=false, ...)` | Wraps `humanoid_base(...)` with archetype presets, automatic `painted_skin`, `lip_mat` on `by_tag("lips")`, wet clearcoat 3D eyeball shaders (`eye_sclera_mat`, `eye_iris_mat`, `eye_pupil_mat`), and optional surface-extracted tunic, trousers, boots, and 5-finger gloves |
| `fitted_garment(body, region="chest\|abdomen", offset=0.006, thickness=0.005, border_smooth=3, flare=0.010, solid=true)` | Pipeable wrapper around `extract(by_tag(region), ...)` producing watertight conforming clothing/armor shells |
| `fitted_gloves(body, offset=0.0025, thickness=0.0025, cuff_forearm=false, border_smooth=2)` | Extracts articulated 5-finger gloves from `"wrist\|palm\|thumb\|index\|middle\|ring\|pinky"` (or including `"forearm"` when `cuff_forearm=true`) |
| `fitted_hair_short(body, offset=-0.001, thickness=0.015)` | Extracts a hair shell from `by_tag("scalp")` and sculpts crown volume, fringe, and strand grooves via `sculpt_inflate`/`sculpt_grab`/`sculpt_crease` so hair fits any `head_scale` or `cranium` morph with zero clipping |
| `hair_anime_bob(body, part_x=0.0, len=0.22, volume=1.0)` | Builds a layered JRPG/anime bob from a `"scalp"` base cap plus proportional collision-aware `hair_lock(...)` bangs, side-framing locks, and back/nape blades adapted to any `height`, `head_scale`, or `archetype` |

### Modular Low-Poly Character & Creature Builders (Legacy Kit)

| Macro & Signature | Geometry & Orientation |
|---|---|
| `stylized_head(scale=1.0, jaw_w=1.0, brow=0.5, nose_len=1.0, ear_style="human")` | Sculpted faceted stylized head with `uv_weight(3.5)` and `"human"`, `"pointed"`, or `"goblin"` ears |
| `humanoid_body(height=1.80, head_scale=1.0, shoulder_w=0.42, waist_w=0.28, limb_thick=1.0, pose="tpose", ...)` | Clothed low-poly humanoid grounded at `y = 0` (`humanoid_torso`, `humanoid_arms`, `humanoid_legs`, `humanoid_head_scale`, `humanoid_head_y` also exported individually) |
| `lp_hand(scale=1.0, side=1)` / `lp_boot(h=0.36, foot_len=0.25, scale=1.0, cuff=true)` | Stylized low-poly mitten hand and cuffed leather boot grounded at `y = 0` |
| `lp_belt(y=1.00, rx=0.148, rz=0.112, h=0.056, thick=0.018, buckle=true, pouch=false, ...)` | Fitted leather belt with 3D open-frame metallic buckle and optional angled hip pouch |
| `hair_short(scale=1.0)` / `hair_bob(scale=1.0)` / `hair_hood(scale=1.0)` / `iron_helmet(scale=1.0, nasal=true)` | Faceted modular hair shells, cloth hood, and spangenhelm centered in `stylized_head` local coordinates |
| `quadruped_body(shoulder_h=0.80, length=1.30, chest_d=1.0, muzzle_len=1.0, ear_h=0.15, tail_len=0.52, ...)` | Faceted X-symmetric quadruped (wolf, hound, boar, mount) grounded at `y = 0`, facing `+Z` |

---

## `std/characters.kiln` (3D Eyes, Lips, Relief Stamping & Painterly Shaders)

PBR shaders for 3D character bases, 2D relief decal stamping, and stylized hand-painted RPG materials.

### 3D Eye, Lip & Relief Stamping Helpers

| Macro & Signature | Shader Output |
|---|---|
| `eye_sclera_mat(color="#f4f0e8", shadow="#c9beb4")` | Warm wet 3D eyeball sclera shader for `by_tag("eye_sclera")` with cavity shadow and `clearcoat(0.75, rough=0.05)` |
| `eye_iris_mat(color="#3b6b4c", limbal="#1c2e22")` | Wet 3D iris shader for `by_tag("eye_iris")` with procedural fiber/streak depth, limbal ring, `ior(1.40)`, and `clearcoat(0.95, rough=0.03)` |
| `eye_pupil_mat()` | Deep glossy black pupil shader (`#0c0b10`, `rough=0.05`, `clearcoat(0.98, rough=0.02)`) for `by_tag("eye_pupil")` |
| `lip_mat(color="#ad625a", rough=0.58)` | Soft-satin vermilion shader with crevice darkening for `by_tag("lips")` |
| `stamp_relief(base, albedo_map, depth_map="", pos=(0,0,0), dir=(0,0,1), up=(0,1,0), size=(0.20,0.24), height_strength=0.10, cavity_strength=0.35, border_fade=0.15, normal_falloff=0.30, mirror_x=false, depth=0.25)` | Pipeable wrapper around `decal_proj` pairing albedo + `height_map` + `border_fade` + `normal_falloff` with geometry `displace_proj` |

### Painterly & Organic Character Shaders

| Macro & Signature | Shader Output |
|---|---|
| `painted_skin(base="#dda985", blush="#c86b5e", shadow="#8a5646", ...)` | Soft matte hand-painted skin with broad mottling, sky-lit bent-normal lift, blush, and crevice warmth |
| `painted_cloth(color="#4a634c", shadow="#2d3e30", trim_color="#c6a96b", trim_y=0.0, trim_h=0.0, ...)` | Hand-painted linen/wool with vertical tonal shading, fold edge wear, and optional world-Y trim band |
| `painted_leather(color="#684327", edge="#8a5e3b", shadow="#382213", ...)` | Warm matte-satin leather with burnished edge wear and crevice AO |
| `painted_hair(base="#5a3a24", root="#362113", tip="#7a5236", ...)` / `painted_fur(...)` | Stylized anisotropic strand hair and dorsal-to-belly painted creature fur |
| `smart_skin(...)` / `smart_cloth(...)` / `smart_fur(...)` | Higher-frequency micro-detail skin, woven cloth, and fiber-tuft fur shaders |
| `paint_eye(...)` / `paint_face(...)` | Projected 2D SDF facial & eye overlays for low-poly stylized heads |

### Example

```python
import "std/anatomy.kiln"
import "std/characters.kiln"

material stamped_steel = pbr(color="#73808e", rough=0.32, metal=0.84)
  | stamp_relief("crest_albedo.png", depth_map="crest_depth.png", pos=(0, 1.30, 0.14), size=(0.20, 0.20), height_strength=0.22)

_hero = character_humanoid(height=1.80, tunic=true, trousers=true, boots=true, gloves=true)
_hair = fitted_hair_short(_hero) | mat(painted_hair())
_crest_plate = fitted_garment(_hero, region="chest", offset=0.012, thickness=0.005)
  | displace_proj("crest_depth.png", pos=(0, 1.30, 0.14), size=(0.20, 0.20), depth=0.015, mode="normal", subdivs=2)
  | mat(stamped_steel)

knight = merge([_hero, _hair, _crest_plate]) | ground()
```

---

## `std/vfx.kiln` (9 Macros)

Unlit, double-sided, alpha-masked procedural VFX shaders (including a `time`-driven flipbook) and composable UV-mapped spell mesh helpers (see [`vfx-pipeline.md`](vfx-pipeline.md)).

| Macro & Signature | Behavior |
|---|---|
| `vfx_fire_mat(core="#fff4c2", mid="#ff6b1a", edge="#991a00", strength=4.5, scale=4.0, seed=1)` | Vertical turbulent flame streaks with top/bottom alpha fade |
| `vfx_arcane_mat(core="#e8f6ff", mid="#4dc8ff", edge="#4b22c8", strength=5.0, scale=5.0, seed=2)` | Swirling Voronoi + warped FBM arcane plasma with glowing cell veins |
| `vfx_lightning_mat(core="#ffffff", glow="#55c8ff", strength=7.0, scale=6.0, seed=3)` | Ridged electric arcs with white-hot core and plasma halo |
| `vfx_slash_mat(core="#ffffff", mid="#48e5ff", edge="#1b4fd8", strength=5.5, seed=4)` | Directional crescent weapon-slash gradient (`u` radial, `v` sweep) |
| `vfx_rune_ring_mat(color="#55e8ff", strength=4.5, rings=3, ticks=16, seed=5)` | Concentric SDF magic rings, inner hex seal, and radial ticks |
| `vfx_explosion_flipbook_mat(core="#fff8cc", mid="#ff6a14", smoke="#2a1e1a", cols=4, rows=4, strength=5.5, seed=6)` | `time`-driven sprite-sheet flipbook from ignition to fire to eroding smoke |
| `vfx_spell_vortex(r_bot=0.25, r_top=0.9, h=1.8, twist=180.0)` | Open twisted vortex cone shell grounded at `y = 0` (`vfx_cone` wrapper) |
| `vfx_spell_slash(radius=1.1, arc=160.0, width=0.38)` | Curved crescent weapon-slash arc along `+Z` (`vfx_slash` wrapper) |
| `vfx_spell_shockwave(r_inner=0.15, r_outer=1.0, dome_h=0.06)` | Arched XZ ground shockwave ring (`vfx_ring` wrapper with `radial_rings=4`) |

### Example

```python
import "std/vfx.kiln"

clip("cast", duration=1.2, loop=true)
material fire = vfx_fire_mat() | anim(scroll_uv(delta=(0, -1), duration=1.2))
vortex = vfx_spell_vortex(h=1.8) | mat(fire) | anim(spin(axis=y, duration=1.2), pivot=center)
```

---

## `std/anim.kiln` (9 Macros)

Ready-to-use declarative game-scene animation helpers returning target-free `AnimDef` values attachable to meshes, `group(...)` rigs, or materials via `| anim(...)` (see [`animations.md`](animations.md)). Parameters named `axis` accept bare identifiers (`axis=x`, `axis=-z`), strings (`"x"`, `"y"`, `"z"`, `"-x"`, `"-y"`, `"-z"`), or 3-tuples `(ax, ay, az)`.

| Macro & Signature | Animation Behavior |
|---|---|
| `anim_windmill(rpm=10, axis="z")` | Continuous windmill rotor spin (`spin(axis=axis, rpm=rpm)`) |
| `anim_fan(rpm=90, axis="y")` | Continuous ceiling/cooling fan spin (`spin(axis=axis, rpm=rpm)`) |
| `anim_planet_spin(duration=8.0, axis="y", deg=360.0)` | Steady planetary or turntable rotation (`spin(axis=axis, duration=duration, deg=deg)`) |
| `anim_pickup_bob(amp=0.15, duration=2.0, spin_duration=3.0)` | Combined Y-axis spin and smooth bob (`bob` only when `spin_duration <= 0`) |
| `anim_door_swing(angle=95.0, duration=0.75, axis="y")` | Non-looping `in_out` hinge swing from `(0, 0, 0)` to `angle` degrees around `axis` |
| `anim_pendulum(angle=15.0, duration=3.0, axis="z")` | Smooth pendulum sway (`sway(angle=angle, axis=axis, duration=duration)`) |
| `anim_breathe(min=0.95, max=1.05, duration=2.4)` | Gentle looping scale pulse (`pulse(min=min, max=max, duration=duration)`) |
| `anim_beacon_glow(min=1.0, max=5.0, duration=1.6)` | Looping `MAT_EMISSIVE_STRENGTH` glow pulse (`pulse_emissive(...)`) |
| `anim_water_scroll(speed=(0.0, -0.35), duration=2.0)` | Continuous `MAT_UV_OFFSET` scroll (`scroll_uv(speed=speed, duration=duration)`) |

### Example

```python
import "std/anim.kiln"

material beacon_mat = pbr(color="#2266ff", emissive="#44aaff", emissive_strength=2.0) | anim(anim_beacon_glow(), clip="beacon")
material river_mat  = pbr(color="#1a5c8a", rough=0.15, tileable=true) | anim(anim_water_scroll(), clip="river")

clip("idle")
pickup = icosphere(0.25) | move(0, 1.0, 0) | anim(anim_pickup_bob(), pivot=center)
beacon = box(0.3, 0.8, 0.3) | ground() | move(2.0, 0, 0) | mat(beacon_mat)
river  = box(2.0, 0.04, 4.0) | ground() | move(-2.0, 0, 0) | mat(river_mat)

clip("")
door = box(0.9, 2.1, 0.08) | move(0.45, 1.05, 2.0) | anim(anim_door_swing(), pivot=(0, 0, 2.0), clip="open")
```
