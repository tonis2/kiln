# MCP Server, Assembly Lint & Engine Integration

`kiln` exposes a four-tool Model Context Protocol (MCP) server built on `mcp.c3l`, paired with `collision.c3l` triangle-level assembly linting and `KHR_physics_rigid_bodies` / `KHR_implicit_shapes` collider export.

## Starting the MCP Server

```bash
# Stdio transport (for Claude, Cursor, Antigravity, etc.)
kiln --mcp --root /path/to/workspace

# Loopback HTTP transport on http://127.0.0.1:8080/mcp
kiln --mcp-http 8080 --root /path/to/workspace
```

### `--root` Sandbox Rules

When `--root DIR` is supplied:

- All output writes (`export_path`, `path`, `preview_path`, `maps_dir`) and all non-`std/` `.kiln` `import` paths are resolved relative to `DIR` (or validated if absolute).
- Any path containing `..` segments, NUL bytes, or resolving outside `DIR` is rejected with a sandbox error.
- Built-in `import "std/..."` libraries remain accessible regardless of `--root`.

## The 4 MCP Tools

### 1. `eval`

Execute a `.kiln` script or incremental statements transactionally against the persistent session scene. Errors roll back geometry, variables, macros, and shaders atomically. Returns a JSON report plus an attached studio preview PNG by default.

| Parameter | Type | Default | Description |
|---|---|---|---|
| `code` / `source` | `string` | *(required)* | `.kiln` script or statements to execute |
| `preview` | `boolean` | `true` | Render and attach studio preview PNG when visible parts exist |
| `width`, `height` | `integer` | `512` | Preview dimensions clamped to `64..2048` |
| `wireframe` | `boolean` | `false` | Overlay triangle wireframe edges on the preview |
| `export_path` | `string` | `""` | Optional `.glb` destination to export immediately on success |

Also accepts all [shared preview/camera and export/bake parameters](#shared-preview-export-and-bake-parameters) below.

### 2. `inspect`

Inspect scene topology, bounds, UV coverage, texel density, materials, budget `summary`, and optional triangle-level assembly lint — **or** fetch progressive `.kiln` reference docs by passing `topic`.

| Parameter | Type | Default | Description |
|---|---|---|---|
| `part` | `string` | `""` | Optional part name filter; omit for all visible parts |
| `topic` | `string` | `""` | Return concise `.kiln` spec text instead of scene metrics |
| `lint` | `boolean` | `false` | Include triangle-level `contacts` and structured `lint` issues |

### 3. `export`

Export all visible parts (or a single named `part`) to a binary `.glb` file, optionally baking PBR maps, emitting physics colliders, and saving a preview PNG.

| Parameter | Type | Default | Description |
|---|---|---|---|
| `path` | `string` | *(required)* | Destination `.glb` path |
| `part` | `string` | `""` | Optional single part name |
| `preview_path` | `string` | `""` | Optional studio preview `.png` path |

Also accepts all [shared preview/camera and export/bake parameters](#shared-preview-export-and-bake-parameters) below.

### Shared Preview, Export, and Bake Parameters

Used by both `eval` and `export` (CLI flags shown in parentheses where names differ):

#### Preview & Debug Camera

| Parameter | Type | Default | Description |
|---|---|---|---|
| `view` | `string` | `"quad"` | `quad`, `iso`, `front`, `back`, `right`, `left`, `top`, `ring` (8-angle 360° sheet), `strip` (animation frames) |
| `anim_time` | `number` | — | Playback timestamp in seconds for single-frame preview (CLI `--time SEC`) |
| `anim_frames` | `integer` | `8` | Frame count in `2..16` when `view="strip"` (CLI `--anim-frames N`) |
| `cam_yaw`, `cam_pitch` | `number` | — | Orbit azimuth (`0=+Z`, `90=+X`) and elevation (`-85..85°`); defaults view to `iso` |
| `cam_zoom`, `cam_dist` | `number` | — | Framing zoom multiplier (`> 0`) or explicit distance / ortho span in meters |
| `cam_pos`, `cam_target` | `string` | — | Explicit world camera eye or look-at target `"x,y,z"` in meters |
| `cam_perspective` | `boolean` | — | Projection override (`true`=perspective, `false`=orthographic; CLI `--persp`/`--ortho`) |
| `cam_fov` | `number` | — | Perspective vertical FOV in degrees (`10..120`; CLI `--fov DEG`) |
| `focus` | `string` | `""` | Auto-frame target: part name, region tag expression, or `"x,y,z[:r]"` |
| `channel` | `string` | `"shaded"` | `shaded`, `clay` (unbaked matcap), `albedo`, `normal`, `roughness`, `metallic`, `ao`, `uv`, `sheen`, `clearcoat`, `anisotropy`, `specular`, `transmission`, `thickness` |

#### Export & PBR Baking

| Parameter | Type | Default | Description |
|---|---|---|---|
| `merge` | `boolean` | `false` | Merge visible non-instanced parts into one glTF mesh/node (preserves instanced nodes as `EXT_mesh_gpu_instancing` with a warning) |
| `collider` | `string` | `"none"` | Override: `none`, `box`, `sphere`, `capsule`, `convex` (`quickhull`), `mesh` (defaults to per-part `.kiln` `collider(...)`) |
| `cull_hidden` | `boolean` | `false` | Cull faces fully covered by flush opaque solids before UV/bake/export (colliders and AO stay watertight; CLI `--cull-hidden`) |
| `quantize` | `boolean` | `false` | Quantize attributes via `KHR_mesh_quantization` (`SHORT` pos, `BYTE` normal/tangent, `USHORT` UVs; CLI `--quantize`) |
| `batch_flat` | `boolean` | `false` | Merge `>= 2` opaque matte dielectric flat primitives per mesh into one `COLOR_0` primitive (CLI `--batch-flat`) |
| `lods` | `integer` | `0` | LOD count (`0`/`1` = LOD0 only; `2..8` emits `<name>_LOD0.._LOD{N-1}` sharing LOD0 textures) |
| `lod_ratio` | `number` | `0.5` | Per-step triangle retention ratio between consecutive LODs in `0.05..0.95` (CLI `--lod-ratio`) |
| `bake_res` | `integer` | `0` | PBR bake resolution (`32..4096`; `0` = unbaked flat preview/export; CLI `--bake` / `--res`) |
| `bake_flat` | `boolean` | `false` | Also bake flat `pbr(...)` materials (default skips them so they stay glTF factors; CLI `--bake-flat`) |
| `bake_materials` | `string[]` | `[]` | Bake only the named material(s); supports standalone `maps_dir` baking with zero geometry (CLI `--material NAME`) |
| `atlas` | `boolean` | `false` | Pack all materials and visible parts into one shared UV atlas and single glTF material |
| `ao_samples` | `integer` | `32` | Hemisphere contact AO rays per texel (`0` disables AO) |
| `ao_in_albedo` | `number` | `0.30` | Dielectric-only crevice AO darkening in albedo (`0..1`; `0` disables) |
| `edge_width` | `number` | `0` | Sharp `edge_wear`/`cavity` falloff in meters (`0` = auto `3.5%` bbox diag capped per feature) |
| `textures` | `string` | `"png"` | Embedded `.glb` and `maps_dir` format: `png`, `ktx2` (ETC1S color + UASTC normal/ORM), `uastc`, `etc1s` |
| `ktx_quality` | `integer` | `90` | KTX2 quality in `1..100` |
| `maps_dir` | `string` | `""` | Optional directory to write baked PNG or KTX2 maps matching `textures` |
| `preset` | `string` | `""` | Optional global smart material preset override |

When `.glb` export drops an animation channel (e.g., UV animation on an unbaked material without `KHR_texture_transform`, or an unused/missing material or node), both `eval` and `export` return actionable diagnostics in `"warnings"`.

CLI-only helpers: `kiln eval`/`export`/`bake` also accept `--ref ref.png` for orthographic silhouette IoU diff overlays, and `kiln measure <front.png> [side.png] [--height M]` measures turnaround proportions directly.

### 4. `tx`

Manage session transaction history:

| Parameter | Type | Description |
|---|---|---|
| `action` | `string` *(required)* | `"checkpoint"`, `"rollback"`, `"undo"`, or `"reset"` |
| `tag` | `string` | Checkpoint name (required for `checkpoint` and `rollback`) |

## Progressive `spec` Discovery

Agents avoid loading large monolithic prompts by calling `inspect(topic=...)` (or CLI `kiln spec --topic <name>`) on demand across **16 topics**:

`core` (default), `modeling`, `booleans` (alias `csg`), `sculpt` (aliases `sdf`, `decimate`), `selectors`, `curves`, `geo` (aliases `scatter`, `points`, `geo_pipe`), `deform`, `materials`, `tex_nodes` (aliases `nodes`, `tex_graph`, `graph`), `presets`, `uv`, `trim` (aliases `trim_sheet`, `trim_sheets`, `vcolor`), `vfx` (aliases `anim`, `animation`), `expressions`, `mcp`.

CLI `kiln inspect` also supports `--compact`, `--severity error|warning|info`, `--contacts cross-group`, and `--print "<expr>"` (evaluate a query like `bounds(wall)` or `face_plane(wall, tag="east_wall")` without re-exporting).

## Assembly Lint (`collision.c3l`)

Running `kiln inspect <file.kiln> --lint` or MCP `inspect(lint=true)` builds a world-space `collision::TriBVH` per visible part and checks:

- **Top-level `summary`**: `{ "parts", "tris", "verts", "render_verts", "draw_calls", "materials" }` (and `kiln inspect` reports instance counts, unique vs instanced triangles, and expanded world bounds across all instances).
- **Per-part metrics**: vertex/face/tri/edge counts, `watertight`, `consistent_winding`, `ok`, `genus`, `volume`, `surface_area`, `min`/`max`/`size`/`center`/`pivot`, `has_uvs`, `uv_coverage`, `texel_density`, `collider`, `material_count`, `grounded`, `supported`, `render_verts` (vertices the `.glb` exporter emits after welding identical corners; bake-time auto-unwrap seams add a few more), and `acmr` (post-transform cache misses per triangle after Forsyth ordering: `3.0` = no reuse, smooth meshes reach `~0.6–0.8`, hard-surface `~1.0–1.3`).
- **Pairwise `contacts`** (exact triangle-triangle distance, transverse crossing, and 3-ray parity containment):
  - `contact`: surface distance `<= 2 mm` without piercing beyond `1 mm`
  - `intersecting`: penetration depth `> 1 mm` (reports `penetration` in meters)
  - `near_gap`: separation in `(2 mm, 20 mm]` (reports `distance` in meters)
- **Diagnostic `lint` codes**:
  - Errors: `non_watertight`, `nan_verts`, `degenerate_faces`, `zero_volume`
  - Warnings: `floating` (above ground with no support path to a grounded part), `disjoint` (disconnected below ground), `uv_overlap`, `intersecting`, `near_gap`
  - Info (advisory hints): `dense_detail` (small connected pieces with >= 48 tris at >= 40x the scene's triangle density), `emissive_saturation` (HDR emissive colors whose dominant channel clips under ACES tonemapping and shifts hue or washes out)

## GPU Instancing (`EXT_mesh_gpu_instancing`)

Instanced sets authored via `instances()`, `instance()`, `array(..., instanced=true)`, or `radial(..., instanced=true)` export natively using the glTF `EXT_mesh_gpu_instancing` extension:

- **glTF representation**: Emits `"EXT_mesh_gpu_instancing"` in `extensionsUsed` with a deduplicated shared glTF `mesh` per prototype and per-instance attributes `TRANSLATION` (`VEC3`, `FLOAT`), plus `ROTATION` (`VEC4` quaternion, `FLOAT`), `SCALE` (`VEC3`, `FLOAT`), and optional `_COLOR_0` (`VEC4`, `FLOAT`, linear RGBA converted from display sRGB) only when non-default.
- **Pipeline compatibility**: Works seamlessly with `--textures ktx2` / `uastc` (`tileable=true`), `--quantize` (`KHR_mesh_quantization`), `--lods`, node `extras`, `KHR_physics_rigid_bodies` colliders, and `three.c3`.
- **`--merge` behavior**: `--merge` merges non-instanced parts while **preserving** instanced nodes as `EXT_mesh_gpu_instancing` (emitting a warning) rather than flattening or dropping them.
- **Metrics & stats**: `GlbExportStats.instances` and `kiln inspect` report instance counts, unique vs instanced triangles, and expanded world bounds.

## Physics Colliders & `three.c3` Integration

Parts can author their exact collider shape directly in `.kiln` (`plinth | collider("box")`, `dome | collider("quickhull")`, `post | collider("capsule")`), which emits standard glTF `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` automatically on export — including compound per-part child colliders under `--merge`. Passing `--collider <MODE>` (CLI) or `collider: "<MODE>"` (MCP) overrides all exported parts globally:

| Mode | Emitted glTF Physics Representation |
|---|---|
| `none` | No collider emitted (default) |
| `box` | Deduplicated `KHR_implicit_shapes` box sized to local bounds (offset via invisible child node if off-origin) |
| `sphere` | Deduplicated bounding sphere implicit shape |
| `capsule` | Deduplicated Y-axis bounding capsule implicit shape |
| `convex` (aliases `quickhull`, `hull`) | Single QuickHull convex hull written as a collision-only glTF mesh (`convexHull: true`, never drawn visually) |
| `mesh` | Exact triangle-mesh collider referencing the visual mesh (`convexHull: false`) |

### Loading in `three.c3`

Export with KTX2 textures and colliders:

```bash
kiln bake examples/golem.kiln --res 512 --textures ktx2 --collider convex --out golem.glb
```

Instantiate directly in `three.c3` with physics enabled (native Y-up, meters, zero axis swizzling):

```js
const golemAsset = three.load('golem.glb');
const golem = golemAsset.instantiate({ physics: true });
scene.add(golem);
```

`three.c3` automatically attaches all `KHR_physics_rigid_bodies` / `KHR_implicit_shapes` shapes and collision-only convex hull proxies for physics simulation and raycasting while keeping visual draw calls separate.
