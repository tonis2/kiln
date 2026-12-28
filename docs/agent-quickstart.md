# AI Agent Quickstart & Good Practices

Read this guide first when building `.kiln` models, materials, animations, or scenes — whether via CLI, native MCP (`kiln --mcp`), or the hosted Kiln Playground MCP. It puts the highest-impact conventions up-front and points to the exact doc, `spec` topic, and `std/` module for deeper research.

---

## 1. Coordinate Mental Model & Winding

- **Space:** Right-handed **Y-up**, **`+Z` forward**, **`+X` right**, **`1.0` = `1 m`**, ground plane **`y = 0`**.
- **Angles:** Always in **degrees** (`rot`, `rx`/`ry`/`rz`, `bevel`, `by_normal`, `bend`, `lathe`, `smooth`). Prefer degree-native trig: `sind`, `cosd`, `tand`, `asind`, `acosd`, `atand`, `atan2d`.
- **Right-handed rotation signs:**
  - `+rx(deg)`: `+Y → +Z` (tips top forward)
  - `+ry(deg)`: `+Z → +X` (turns front toward right)
  - `+rz(deg)`: `+X → +Y` (tips right side upward)
- **2D → 3D plane mapping (`extrude2d`, `loft`):**
  - `axis=y` → `(u, v) = (x, z)`, extruded height along `y`
  - `axis=z` → `(u, v) = (x, y)`, extruded height along `z`
  - `axis=x` → `(u, v) = (z, y)`, extruded height along `x`
- **Mirroring & winding:** `scale(-1, 1, 1)` automatically flips triangle winding to preserve outward CCW normals, but prefer **`mirror(axis=x, keep=false)`** or **`ry(180)`** for reflected parts so intent and seams stay explicit.

---

## 2. Fast Iteration Workflow

1. **Iterate geometry unbaked first:** use `bake=false` / `bake_res=0` (or CLI `--channel clay`) for sub-second rebuilds.
2. **Verify bounds & assembly early:** run `inspect(lint=true)` (MCP) or `kiln inspect file.kiln --lint` (CLI). Fix `non_watertight`, `floating`, `intersecting`, `z_fighting`, and `emissive_saturation` before baking.
3. **Inspect all angles in one call:** use **`view="quad"`** (2×2 sheet: `iso`, `front`, `left`, `back`) rather than 4–6 sequential single-angle captures. On hosted Playground `set_view`, raw `yaw`/`pitch` are in **radians** (native CLI `--cam-yaw`/`--cam-pitch` are in **degrees**).
4. **Bake last:** once geometry reads cleanly, run final PBR baking (`bake=true, bake_res=512`, optional `textures="ktx2"` for much smaller `.glb` files).

---

## 3. Materials, Bake Speed & Instancing Rules

- **Share procedural materials with `tileable=true`:** Whenever a procedural material does not depend on per-part AO, `edge_wear`, `cavity`, or object height, pass **`tileable=true`** on `pbr(..., tileable=true)` or `preset(..., tileable=true)`. Kiln synthesizes it **once** into `shared_materials` instead of baking once per part.
- **Automatic engine dedup:** Kiln also auto-promotes mesh-independent procedural shaders used across `>= 2` parts into `shared_materials`, and reuses baked textures across rigid-equivalent part copies (e.g., `wheel_fl`/`fr`/`rl`/`rr` built from the same macro and placed via `move`/`ry(180)`).
- **Instance repeated parts:** Prefix reusable prototypes with `_` (so they are not emitted at the origin) and place them via **`instance()`** / **`instances()`** (or `array(..., instanced=true)` / `radial(..., instanced=true)`). Both vertex buffers and baked texture sets are shared via `EXT_mesh_gpu_instancing`.
- **Keep emissives crisp under ACES:** Use **`emissive_strength` in `1.5..3.5`** for saturated LEDs, runes, and beacons. Higher values (`5.0+`) clip the dominant channel under ACES filmic tonemapping and shift red/blue toward coral/cyan.
- **Prefer pure-strip trim sheets for props:** For crates, barrels, doors, chests, and timber kits, load a horizontal strip `.ktx2` sheet via `load_mat(...)` + `trim_sheet(...)` + `trim(...)`, and vary instances with `tint()` / `vcolor_jitter()` / `vcolor_ao()`.
- **Lighting tip (Playground viewer):** Adding only `point_light` / `spot_light` accents layers cleanly on top of the default 3-point studio directional rig; add `dir_light` only when you want to fully override the directional rig.

---

## 4. Curved-Surface Placement & Decals

Avoid hand-interpolating `loft` stations or guessing offsets when attaching headlights, badges, lamps, trim, or decals to curved shells:

- **`surface_hit(target, origin, dir=(...), max_dist=0, offset=0)`** *(alias `surface_point`)*: casts a ray (or finds the nearest point if `dir` is omitted) and returns `{ hit, pos, normal, dist }` with outward interpolated `normal`.
- **`against(target, side=front, at=(0,0), embed=0, gap=0)`**: seats boxes/parts flush onto flat or tagged faces.
- **`face_plane(target, sel|tag=)`**: extracts `{ normal, offset, center }` for cutting or mounting flush (`bisect(..., plane=)` / `trim_against`).
- **`snap_points(..., mode="drop"|"nearest", align_normal=1)`**: projects scatter/curve frames directly onto curved terrain or hulls.
- **`decal_proj(...)`**: projects stripes, logos, or surface details straight onto curved panels in material space with zero extra geometry or z-fighting:

```python
material door_livery = pbr("#e8edf2", rough=0.22, clearcoat=1.0)
  | decal_proj(sd_box(w=0.95, h=0.08), pos=(0.94, 0.59, 0.0), dir=(1, 0, 0),
               size=(1.6, 0.14), mirror_x=true, color="#1b4ca8", rough=0.20)
```

---

## 5. Progressive Research Index

Start with `core`, then read **only** the doc, `spec` topic, or `std/` module needed for your task:

| Task | Guide (`docs/`) | `spec` Topic (`--topic` / `get_docs`) | `std/` Module |
| --- | --- | --- | --- |
| Syntax, pipes, blocks, comprehensions | [`language.md`](language.md) | `core`, `expressions` | — |
| Primitives, transforms, instancing, `surface_hit` | [`modeling.md`](modeling.md) | `modeling`, `selectors` | `std/hardware.kiln`, `std/arch.kiln` |
| Curves, `extrude2d`, `loft`, `sweep`, `tube` | [`modeling.md`](modeling.md) | `curves`, `geo` | `std/arch.kiln`, `std/organic.kiln` |
| Exact CSG booleans (`add`, `cut`, `intersect`) | [`modeling.md`](modeling.md) | `booleans` | `std/hardware.kiln` |
| SDF sculpting, remeshing, QEM decimation | [`modeling.md`](modeling.md) | `sculpt`, `deform` | `std/organic.kiln`, `std/anatomy.kiln` |
| Stylized / realistic characters | [`character-pipeline.md`](character-pipeline.md) | `sculpt`, `deform`, `rig` | `std/anatomy.kiln`, `std/characters.kiln` |
| Skeletons, auto-skinning, joint limits | [`character-pipeline.md`](character-pipeline.md) | `rig` | `std/anatomy.kiln` |
| Modular environments & buildings | [`environment.md`](environment.md) | `modeling`, `geo`, `trim` | `std/arch.kiln`, `std/organic.kiln` |
| Procedural PBR, presets, `decal_proj`, baking, KTX2 | [`materials-and-pbr.md`](materials-and-pbr.md) | `materials`, `tex_nodes`, `presets`, `uv` | `std/materials.kiln`, `std/masks.kiln` |
| Trim sheets & `COLOR_0` tinting | [`trim-sheets.md`](trim-sheets.md) | `trim`, `uv` | — |
| Prop/scene animations & clips | [`animations.md`](animations.md) | `vfx` | `std/anim.kiln` |
| VFX shells & procedural flipbooks | [`vfx-pipeline.md`](vfx-pipeline.md) | `vfx` | `std/vfx.kiln` |
| MCP tools, assembly lint, colliders, engine export | [`mcp-and-engine.md`](mcp-and-engine.md) | `mcp` | — |
| All bundled macros & signatures | [`std-library.md`](std-library.md) | `get_docs(std="list")` | all 9 `std/*.kiln` |
