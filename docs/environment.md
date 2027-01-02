# Building Modular Game Environments in `kiln`

This guide covers the recommended end-to-end workflow for designing, greyboxing, validating, texturing, and animating **modular 3D game environments** (town squares, streets, interiors, ruins, and landmarks) in `.kiln` — producing watertight meshes, clean slope-aligned UVs, parallax-ready PBR materials, and engine-ready `.glb` exports.

> **Golden Rule — Build Modularly and Lock Geometry in Clay Before Baking a Single Texture**: Never model and texture a whole level in one monolithic script. Split your scene into **Parts → Archetypes → Greybox Layout → Lint & Polish → Materials → Animations**, verify silhouettes and sightlines with fast `--channel clay` previews at each checkpoint, and bind materials late via semantic `tag("...")` helpers so geometry and look-dev stay completely decoupled.

---

## 1. Recommended 6-Stage Environment Workflow (Human + AI Agents)

1. **Stage 1 — Modular Parts Kit (`pieces.kiln`)**
   - Break your reference art into reusable architectural kit pieces (columns, arches, windows, doors, balconies, dormers, roofs, awnings, chimneys, finials) and street props (stalls, barrels, crates, signs, lanterns, fences, planters).
   - Enforce strict local coordinate conventions on every macro (see §3), keep every piece watertight, tag every material zone semantically (`tag("plaster")`, `tag("timber")`, `tag("roof_tile")`, `tag("glass")`, `tag("iron")`, etc.), and UV-project directional surfaces (like roof slopes) in local flat space *before* tilting.
   - Place all parts in a temporary showcase script, run `kiln inspect parts_preview.kiln --lint`, and inspect a `--channel clay` contact sheet before building houses.

2. **Stage 2 — Building & Landmark Archetypes (`houses.kiln`, `landmarks.kiln`)**
   - Assemble full modular structures (townhouses, taverns, curved-arc facades, shopfronts, gatehouses, towers, windmills, monuments) strictly out of Stage 1 pieces plus clean structural shells.
   - Keep each archetype's origin at its **ground-floor front center `(0, 0, 0)` facing `+Z`** so any layout script can rotate and place buildings along streets, grids, or circular plazas uniformly.
   - Keep separate named parts or groups for distinct buildings so game engines get automatic frustum culling and per-building collision meshes.

3. **Stage 3 — Greybox World Layout & Sightlines (`layout.kiln` + temporary `greybox.kiln`)**
   - Lay out zones in clear spatial progression (e.g., central plaza → passage → Zone 1 avenue → Zone 2 narrow market alley → Zone 3 focal landmark gatehouse) with consistent road centerlines and setbacks.
   - Prefer **flat, continuous, world-UV-projected ground slabs** (`uv_project(mode="box", scale=0.35)`) over thousands of individual 3D paver boxes when targeting PBR cobblestone/terrain textures with parallax occlusion mapping — it cuts tens of thousands of triangles and eliminates seam flicker.
   - Render **top-down**, **isometric**, and **eye-level perspective** (`--persp --fov 50..60 --cam-pos ... --cam-target ...`) `--channel clay` views matching your reference camera angles, and verify scale, walkable clearance, roof junctions, and focal sightlines before adding fine detail.

4. **Stage 4 — Verify, Lint & Finalize Geometry**
   - Run `kiln inspect <greybox.kiln> --lint --contacts cross-group` to catch:
     - `floating` props or detached trim,
     - `intersecting` eaves, stalls, banners, or adjacent rowhouses,
     - `z_fighting` coplanar overlaps (especially roof bargeboards, floor-to-floor back walls, and horizontal trim beams),
     - `dense_detail` hotspots (tiny props with unnecessarily high segment counts).
   - Do a dedicated silhouette & dressing polish pass: upgrade foliage/verges from spiky primitives to layered rounded clusters, add architectural accents (keystones, knee braces, carved portico ribs, wall lanterns), close any gaps at road/plaza junctions, and confirm clean re-renders.

5. **Stage 5 — Materials, `.ktx2` PBR Packs & Weathering Overlays (`materials.kiln`)**
   - Apply all materials centrally via region-tag pipe helpers (`apply_plaza_mats(m)`, `apply_ground_mats(m)`) so geometry scripts never hardcode material definitions.
   - Combine pre-made or generated **tileable `.ktx2` PBR packs** (basecolor + normal + roughness + height for parallax relief on roofs, masonry walls, and cobblestone streets) with kiln **procedural PBR shaders** (stucco plaster, smooth broad-grain oak timber, wrought iron, burnished gold, warm emissive windows, woven banners).
   - Add low-frequency GPU-friendly **dirt/soot/dust `| overlay(...)` layers** (`mask_uv_scale=0.11..0.24`) over tiled surfaces to break up large-scale repetition organically across wide plazas and long streets.

6. **Stage 6 — Scene Animations, Export & Engine Verification (`scene.kiln`)**
   - Attach declarative animations only where motion brings the environment to life (spinning windmill sails with explicit world `pivot(...)`, swaying hanging signs/lanterns, flickering flames, or scrolling water — see [Scene & Prop Animations](animations.md) and [VFX & Flipbook Pipeline](vfx-pipeline.md)).
   - Export with KTX2 texture compression (`kiln export kiln/scene.kiln -o assets/scene.glb --bake 512 --textures ktx2`), verify live lighting, shadows, parallax relief, and walkthrough collision in your target engine, and delete temporary greybox preview scripts/renders before committing.

---

## 2. Recommended Project File Structure

Keep large environments organized into small, single-responsibility `.kiln` modules that compose cleanly into one entry point (`scene.kiln`):

```text
my_environment/
├── assets/
│   ├── cobblestone_street.ktx2   # Seamless 2-layer UASTC PBR pack (color+height, normal+rough)
│   ├── sunset_sky.png            # Environment skybox / IBL
│   └── scene.glb                 # Exported runtime asset (typically gitignored)
├── kiln/
│   ├── pieces.kiln               # Stage 1: core architectural kit & props (untextured, tagged)
│   ├── street_pieces.kiln        # Stage 1 (extension): zone-specific pieces & props
│   ├── houses.kiln               # Stage 2: building archetypes built from pieces
│   ├── landmarks.kiln            # Stage 2: hero monuments, gatehouses, windmills, ground helpers
│   ├── street_layout.kiln        # Stage 3: reusable zone placement helpers (supports tex=false|true)
│   ├── materials.kiln            # Stage 5: load_mat(.ktx2) + procedural PBR + apply_*_mats()
│   └── scene.kiln                # Stage 6: final assembled, textured & animated scene entry point
└── main.js                       # Engine harness (lighting, parallax, camera bookmarks, collision)
```

### Sharing Exact Coordinates Between Greybox and Textured Scenes

Avoid duplicating building coordinates between a greybox review script and `scene.kiln`. Pass a single `tex=false` flag into your layout builders:

```python
import "houses.kiln"
import "materials.kiln"

def _paint(m, tex) = tex ? apply_plaza_mats(m) : m

def build_zone1_houses(tex=false) = group(
  tavern    = house_lyre_tavern(w=5.0, d=6.2)     | move(-33.8, 0, -3.8) | _paint(tex),
  wing_left = house_curved_balcony_wing(w=4.5)    | move(-38.6, 0, -3.7) | _paint(tex),
  wing_rgt  = house_curved_balcony_wing(w=4.5)    | move(-29.0, 0, -3.7) | _paint(tex)
)
```

In `scene.kiln`, call `zone1_houses = build_zone1_houses(tex=true)`. While iterating in clay greybox, call `build_zone1_houses()` (untextured, instant evaluation).

---

## 3. Coordinate & Tagging Conventions

Consistent local origins make kitbashing effortless and prevent subtle alignment errors across dozens of buildings:

| Asset Category | Local Origin `(0, 0, 0)` | Facing / Axis | Required Post-Op |
|---|---|---|---|
| **Grounded props & columns** (`column`, `barrel`, `signpost`, `fence`, `kiosk`, `stall`) | Centered in `X/Z`, base at `y = 0` | Front faces `+Z` | `\| ground()` |
| **Wall-mounted pieces** (`window`, `balcony`, `corbel`, `awning`, `shop_sign`, `dormer`) | Centered in `X`, wall plane at `z = 0` | Extends into `+Z` | Snap via `against(wall, side=front, at=(x, y), embed=0.02)` |
| **Building archetypes** (`house_*`, `gatehouse`) | Ground-floor facade center at `(0, 0, 0)` | Front faces `+Z`, depth extends `-Z` | `\| ground()` |
| **Curved-plaza houses** | Concave facade center at `(0, 0, 0)` around `arc_r` | Faces `+Z` toward plaza center `(0, 0, +arc_r)` | Place via `move(0, 0, -arc_r) \| rot(0, theta, 0)` |

### Semantic Region Tags

Tag every sub-mesh inside Stage 1 & 2 macros using stable material names:

- **Architecture:** `"plaster"`, `"stone"`, `"carved_stone"`, `"timber"`, `"roof_tile"`, `"door"`, `"glass"`, `"green_glass"`, `"clock_face"`
- **Hardware & Accents:** `"iron"`, `"bronze"`, `"gold"`
- **Textiles & Nature:** `"cloth"`, `"banner_a"`, `"banner_b"`, `"foliage"`, `"earth"`, `"cobble_ground"`

Because `apply_plaza_mats(m)` binds materials with `faces=by_tag("...")` — and `mat(...)` propagates recursively into `group(...)` assemblies — you can iterate on colors, weathering, or swap `.ktx2` texture packs in one file without touching a single modeling coordinate.

### Multi-Tag Anchors

Faces can carry both a material tag and one or more structural anchor tags using `add_tag(...)` / `remove_tag(...)` instead of overwriting the material tag with `tag(...)`. For example, `wall | tag("plaster") | add_tag("east_wall", faces=right)` keeps the wall plaster-shaded while exposing a clean `"east_wall"` plane for `face_plane(wall, tag="east_wall")` and `trim_against(wall, tag="east_wall")`.

---

## 4. Proven Architectural Recipes & Common Pitfalls

### A. Flush Roof Pitch & Eave Overhang Math

A classic bug when building pitched roofs is computing the slope angle from the *overhanging* run (`d * 0.5 + overhang_z`). That lifts the roof underside `25–40 cm` above the wall top at `z = ±d * 0.5`, leaving a visible air gap between wall and roof.

Always derive the slope angle from the **wall half-depth `hd = d * 0.5`**, then extend along that exact slope down past the wall by `eave_drop`:

```python
def ridge_roof(w=4.6, d=5.2, rise=2.35, overhang_z=0.45, overhang_x=0.10, thick=0.14) {
  hd = d * 0.5
  pitch = atan2d(rise, hd)
  eave_drop = overhang_z * (rise / hd)
  total_run = hd + overhang_z
  total_drop = rise + eave_drop
  slope_len = sqrt(total_run * total_run + total_drop * total_drop)
  rw = w + overhang_x * 2.0

  # Project UVs FLAT before tilting so parallax roof tiles run cleanly down the slope
  front = box(rw, thick, slope_len + 0.04, anchor=bottom)
    | move(z=slope_len * 0.5 - 0.02)
    | uv_project(mode="box", scale=1.0, flip_v=true)
    | rx(pitch)
    | move(y=rise)

  # Rotate to pitch FIRST, then spin 180 deg around Y for exact back-slope symmetry
  back = box(rw - 0.012, thick, slope_len + 0.04, anchor=bottom)
    | move(z=slope_len * 0.5 - 0.02)
    | uv_project(mode="box", scale=1.0, flip_v=true)
    | rx(pitch)
    | ry(180)
    | move(y=rise)

  ridge = box(rw + 0.06, 0.16, 0.22) | bevel(all, 0.035, segs=1) | move(y=rise + thick * 0.65)
  gable_pts = [(-hd + 0.02, -0.02), (hd - 0.02, -0.02), (0.0, rise)]
  gables = extrude2d(gable_pts, -w * 0.49, w * 0.49, axis=x) | flat() | tag("plaster")

  assemble {
    with tag("roof_tile") { front; back; ridge }
    gables
    with tag("timber") {
      [box(rw - 0.02, 0.10, 0.06) | move(y=-eave_drop - 0.02, z=sz * (total_run - 0.05)) for sz in [-1, 1]]
    }
  }
}
```

### B. Slope-Aligned UVs for Directional & Parallax Roof Tiles

For already-tilted roof slabs, call `uv_project(mode="slope", scale=1.0)` so `U` stays horizontal across the slope and `V` runs strictly down-slope. For flat-authored or segmented curved barrel/conical strips:
1. Build each roof slab, barrel strip, or conical/curved-arc wedge **flat in local XZ**.
2. Call `uv_project(mode="box", scale=1.0, flip_v=true)` while flat (for segmented curved roofs, offset each slice along X by its cumulative arc length before projecting, then shift back).
3. Tilt (`rot(pitch, 0, 0)`) and place into world/arc position.

### C. Seamless Flat Ground Slabs Without CSG Slivers

When connecting a straight street to a circular plaza at `y = 0.0`:
- Avoid stacking overlapping road strips on the same `y = 0.0` plane (causes `z_fighting`).
- Avoid boolean `box(...) | cut(cyl(..., segs=48))` across huge spans (produces skinny cap triangles).
- Instead, sample the exact plaza outer arc in 2D and extrude one clean watertight polygon with matching world-scale UVs (for curved walls, curbs, or retaining edges, pair `arc2d(...)` with `offset2d(...)` or `extrude2d(..., wall=0.35, open=true)`):

```python
def street_ground_abutting_plaza(r_plaza=14.5) {
  r = r_plaza + 8.525
  z_min = -10.8
  z_max = 13.2
  x_end = -87.0
  arc_pts = [
    { x = -sqrt(max(1.0, r * r - z * z)); (x, z) }
    for z in linspace(z_max, z_min, 25)
  ]
  extrude2d(arc_pts + [(x_end, z_min), (x_end, z_max)], -0.35, 0.0, axis=y)
    | flat()
    | uv_project(mode="box", scale=0.35)
    | tag("cobble_ground")
}
```

### D. Preventing `z_fighting` by Construction

`kiln inspect --lint` detects coplanar overlapping faces automatically. Build these habits into Stage 1 & 2 macros so lint stays green:
- **Floor-to-floor walls:** Bury jettied upper-story cores `1–2 cm` into the ground floor top (`gf_h - 0.01`), and offset their rear face `4–6 cm` from the ground floor back wall so plaster boxes never share exact exterior planes.
- **Timber framing & bargeboards:** Keep horizontal fascia beams inset/proud by `1.5–2.5 cm` rather than flush with plaster box edges, and recess gable bargeboards `2 cm` underneath the clay tile overhang.
- **Alternating overlap seams:** On segmented curved ridges, barrel-vault strips, or split-rail wooden fences, stagger alternating segments by `0.5–1.5 cm` in thickness or depth so adjacent caps never share an exact plane.
- **Mirror symmetry:** Build one half of symmetric ornaments or flared dormer roofs and mirror cleanly with `| mirror(axis=x, keep=true, weld=false)` instead of duplicating rotation math with sign flips.

### E. Keeping Prop Triangle Density Balanced

Avoid high-segment `sphere()` calls on small background props (like fruit in baskets or rivets), which trigger `dense_detail` lint warnings. Stylized beveled boxes (`box(0.22, 0.18, 0.22) | bevel(all, 0.065, segs=1)`) or low-segment `cyl(..., segs=6..8)` read cleanly at game scale for a fraction of the triangles.

---

## 5. Materials, `.ktx2` Parallax Packs & Weathering Overlays

### Loading Multi-Layer `.ktx2` PBR Packs with GPU Dirt/Dust Breakup

`load_mat(...)` reads 2-layer UASTC `.ktx2` packs (`layer 0: sRGB basecolor + height`, `layer 1: linear OpenGL normal + roughness`) directly and passes the height map through for engine parallax occlusion mapping (`bump_distance`):

```python
_COBBLE_TEX = "assets/cobblestone_street.ktx2"

material m_cobble_ground = load_mat(
  _COBBLE_TEX,
  mode="uv",
  uv_scale=1.0,
  normal_strength=1.0,
  bump_distance=0.065,
  tileable=true
)
  | overlay(
      name="cobble_wear",
      color="#4e4032",
      blend="multiply",
      opacity=0.42,
      mask=clamp(warped(2.8, warp=0.72, seed=211) * 0.58 + grunge(4.5, seed=223) * 0.42, 0.0, 1.0)
        | hist_scan(pos=0.48, contrast=0.60),
      mask_uv_scale=0.11,
      res=256
    )
  | overlay(
      name="cobble_dust",
      color="#bda888",
      rough=0.96,
      blend="mix",
      opacity=0.22,
      mask=clamp(fbm(3.2, 4, seed=229) * 0.62 + grunge(6.0, seed=239) * 0.38, 0.0, 1.0)
        | hist_scan(pos=0.46, contrast=0.58),
      mask_uv_scale=0.14,
      res=256
    )
```

Notice how `mask_uv_scale=0.11..0.14` runs at a much lower frequency than the base cobblestones — this breaks up tile repetition naturally across wide squares and long avenues without enlarging the base texture resolution.

For authored terrain, pair `heightfield(...) | carve_curve(...) | paint_vcolor(channel="r", by="curve", ...)` with `overlay(..., mask="vcolor.r")` to drive dirt roads or cliff rock directly from exported `COLOR_0` vertex colors (preserved in both unbaked and baked `.glb` output).

### Offline SoftSeam Contact Dressing (`std/seams.kiln`)

Ground buildings, props, and outcrops into terrain with area-scoped, deterministic offline seam passes via `apply_seams(...)` (pipeable on a `group`/`PolyMesh` or called at scene level with optional `parts=[...]`):

```python
import "std/seams.kiln"

alley_dressed = alley_raw | apply_seams(
  area = by_box((-45, -1, -12), (-20, 12, 12)),
  wind = (0.8, 0.0, 0.4),
  rules = [
    seams_sand_edges(material=m_sand),
    seams_moss_top(on="stone|roof_tile", material=m_moss),
    seams_contact_dirt(between=("plaster|stone|wood", "cobble_ground"), channel="r", edge_len=0.08),
    seams_litter(items=[pebble_a, weed_tuft], density=14.0, seed=42),
    seams_rock_join(on="rock", k=0.12, res=48),
  ]
)
```

Available rule constructors: `seam_blend` (local conformal subdivision + `MASK` vertex-color blend; `attr="auto"` writes `COLOR_1` automatically when `COLOR_0` holds `TINT`), `seam_shade` (darkening into `TINT` vertex colors), `seam_drift` (watertight tucked 3D fillet/chamfer banks), `seam_cap` (marching-triangles sky-exposed moss/snow cushions), `seam_conform` (windward scour + leeward drift ground pull-up), `seam_litter` (contact-hugging deduplicated `instances(...)`), and `seam_join` (narrow-band smooth/chamfer rock outcrop welding; preserves per-source materials across seams, blends vertex colors/masks, and supports optional `channel=`/`attr=` join-collar masks). Generated deposit meshes set `is_seam_deposit = true` so `kiln inspect --lint` skips false-positive `z_fighting` / `intersecting` warnings on tucked skirts. Preview painted masks with `--channel vcolor` (alias `mask`; prefers `COLOR_1` when `COLOR_0` holds `TINT`). Pair `COLOR_1` seam masks with `overlay(mask="vcolor1.r", height=..., height_blend=0.75, detail=..., detail_strength=0.5)` for height-blended weathering in `three.c3`.

### Practical Procedural Shading Guidelines

- **Timber vs. doors:** Use smooth broad-grain noise (`fbm` + `warped`, no plank seams) for beams, frames, and window mullions so strips never clash across corners; reserve vertical grain (`fbm_aniso`) for doors and gates where 3D plank geometry already defines seams.
- **Emissive windows:** Pair warm amber/emerald `emissive` (`emissive_strength=0.7..1.25`) with subtle `fbm` mottling so facades glow warmly in golden-hour or dusk lighting.
- **Avoid brick textures on 3D stone blocks:** Use tileable brick `.ktx2` packs on flat masonry walls, and non-tiling solid rock shaders (`m_carved_stone`, `m_paver_*`) on individually modeled 3D blocks, columns, sills, and curbs.

---

## 6. Scene Animations (When Needed)

Keep static architecture in static parts and isolate moving elements (windmill rotors, waterwheels, hanging signs, clock hands, flickering torches) as dedicated named nodes with explicit world `pivot((x, y, z))`:

```python
_WM_FRAME = frame(pos=(-12.2, 0, -39.0), rot=(0, 28.0, 0))
_HUB = xform_point((0, 13.65, 2.37), frame=_WM_FRAME)

wm_rotor = windmill_sails(blade_len=5.4, sail_w=1.05, tilt_deg=20.0)
  | move(0, 13.65, 2.37)
  | xform(_WM_FRAME)
  | pivot(_HUB)
  | apply_windmill_mats()
  | anim(spin(axis=xform_dir((0, 0, 1), frame=_WM_FRAME), rpm=3.0), clip="wind")
```

In your game engine, mark static buildings `static = true` / `collides = true` and exclude animated rotor/banner nodes from static shadow caches and collision. You can also author `point_light`/`spot_light`/`dir_light`, `camera`, `socket`/`marker` spawn nodes, simplified proxy colliders (`collider(proxy, mode="convex")`), and invisible `trigger_box(...)` volumes directly in `scene.kiln`. See [Scene & Prop Animations](animations.md) for full `anim(...)` and `clip(...)` details.

---

## 7. CLI Command Cheat Sheet

```bash
# Stage 1: Inspect & lint modular parts kit, render clay contact sheet
kiln inspect kiln/parts_preview.kiln --lint
kiln eval kiln/parts_preview.kiln --channel clay --width 1400 --height 860 \
  --cam-yaw 26 --cam-pitch 24 --preview iso:parts_preview.png

# Stage 3: Render greybox top-down + eye-level perspective zone views
kiln eval kiln/greybox.kiln --channel clay --width 1280 --height 720 \
  --preview top:greybox_top.png --preview iso:greybox_iso.png

kiln eval kiln/greybox.kiln --channel clay --width 1280 --height 720 \
  --persp --fov 52 --cam-pos -57.0,2.1,1.6 --cam-target -71.5,4.2,1.0 \
  --preview front:greybox_zone3.png

# Stage 4: Full geometry + cross-group contact + z-fighting audit (use --compact / --severity warning / --print)
kiln inspect kiln/greybox.kiln --lint --contacts cross-group
kiln inspect kiln/greybox.kiln --lint --compact --severity warning --print "bounds(zone1_houses)"

# Render directly from a named scene camera(...)
kiln eval kiln/scene.kiln --camera hero_cam --preview iso:hero_cam.png

# Stage 5 & 6: Bake procedural PBR + pack KTX2 .glb (add --watch for live rebuilds)
kiln export kiln/scene.kiln -o assets/scene.glb --bake 512 --textures ktx2 --watch
```
