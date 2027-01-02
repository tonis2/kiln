# kiln

Pure-CPU, headless 3D game-asset modeler, procedural PBR texture baker, and MCP server written in [C3](https://c3-lang.org/).

`kiln` compiles concise `.kiln` scripts into watertight, game-ready binary glTF 2.0 (`.glb`) assets in native right-handed **Y-up** (`1.0 = 1m`) — with zero GPU and zero Python/Blender runtime dependencies.

## Showcase Gallery

Every model below is built, auto-UV unwrapped, procedural PBR baked at **1024×1024** (Albedo + packed ORM + MikkTSpace Normal + Emissive), and rendered **100% on CPU** by `kiln` with **0 lint issues**:

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/diving_helmet.png" alt="Vintage Mark V Diving Helmet" width="380" /><br/>
      <b><a href="examples/diving_helmet.kiln">Vintage Mark V Diving Helmet</a></b><br/>
      <code>22,476 tris · 2 parts · 12.6 MB KTX2 (1024px)</code><br/>
      <sub>Hammered copper dimples, measured brass F0, hairline scratches &amp; planked <code>cell_uv</code> oak plinth</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/airlock.png" alt="Sci-Fi Heavy Airlock Bay" width="380" /><br/>
      <b><a href="examples/airlock.kiln">Sci-Fi Heavy Airlock Bay</a></b><br/>
      <code>6,188 tris · 4 parts · 2.79 s (512px)</code><br/>
      <sub>Exact CSG portal, interlocking chevron doors, hex grate, hazard stripes &amp; console</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/temple.png" alt="Classical Ruined Temple Portico" width="380" /><br/>
      <b><a href="examples/temple.kiln">Ruined Temple Portico</a></b><br/>
      <code>6,936 tris · 4 parts · 3.69 s (512px)</code><br/>
      <sub>Fluted Doric columns, <code>bisect</code> stepped ruin collapse, SDF rubble &amp; glowing brazier</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/golem.png" alt="Ancient Mossy Rune Golem" width="380" /><br/>
      <b><a href="examples/golem.kiln">Ancient Mossy Rune Golem</a></b><br/>
      <code>4,618 tris · 4 parts · 2.45 s (512px)</code><br/>
      <sub>Analytic SDF sculpt, bilateral <code>mirror(x)</code>, QEM <code>decimate</code> &amp; HDR rune glow</sub>
    </td>
  </tr>
</table>

Reproduce any showcase in one command (1024px `.glb` + preview PNG):

```bash
kiln bake examples/airlock.kiln --res 1024 --out airlock.glb --preview airlock.png --view iso --width 1024 --height 1024
```

## Install

Install the latest prebuilt release (macOS arm64, Linux x64, or Windows x64 via Git Bash / MSYS2) with one command:

```bash
curl -fsSL https://raw.githubusercontent.com/tonis2/kiln/main/install.sh | sh
```

This downloads the latest self-contained bundle (`kiln`, `std/`, `examples/`, `docs/`) from [GitHub Releases](https://github.com/tonis2/kiln/releases) into `~/.local/share/kiln` and installs the `kiln` launcher into `~/.local/bin` (or `/usr/local/share/kiln` and `/usr/local/bin` when run as root) with `KILN_STD_DIR` preconfigured so `import "std/..."` works from any directory.

```bash
# Pin a specific release version
curl -fsSL https://raw.githubusercontent.com/tonis2/kiln/main/install.sh | sh -s -- --version v0.1.0

# Custom directories (or via KILN_BIN_DIR / KILN_INSTALL_DIR env vars)
curl -fsSL https://raw.githubusercontent.com/tonis2/kiln/main/install.sh | sh -s -- --bin-dir /usr/local/bin

# Uninstall
curl -fsSL https://raw.githubusercontent.com/tonis2/kiln/main/install.sh | sh -s -- --uninstall
```

## Example `.kiln` Script

```python
import "std/organic.kiln"
import "std/masks.kiln"

material oak_planks {
  p  = planks(scale=5, ratio=5, gap=0.012, bevel=0.028, grain=0)
  wg = wood_grain(ring_scale=15, pore_scale=105, warp=0.5)
    | cell_uv(p, rot=90, jitter_rot=2.2, jitter_offset=1, jitter_scale=0.15)
  h  = clamp(p.height * 0.72 + wg.height * 0.28 * p.mask, 0, 1)
  col = wg.tone | gradient([(0, "#332216"), (0.55, "#674a32"), (1, "#9a7a5a")])
  pbr(color=col, rough=0.64 + wg.pores * 0.22, metal=0.0,
      ao=height_ao(h, radius=5, strength=1.1), height=h * 0.10,
      detail=-wg.pores * 0.035, tileable=true, uv_scale=(2, 2))
}

material bronze_trim {
  wear = mask_edge_wear(level=0.42, contrast=0.78)
  sc   = scratches(scale=28, layers=4, length=0.5, width=0.035)
  pbr(color=metal_f0("brass"), rough=0.22 + sc * 0.10, metal=1.0, detail=-sc * 0.01)
    | layer(color="#faebb9", rough=0.12, metal=1.0, mask=wear * 0.65)
}

material rune = pbr(color="#0b3a48", rough=0.14, metal=0.15)
  | emissive(color="#2af2ff", strength=3.5)

pedestal = box(1.2, 0.24, 1.2)
  | bevel(top_rim, 0.03, segs=2)
  | cut(cyl(0.18, 0.4))
  | ground()
  | mat(oak_planks)
  | collider("box")

monolith = sdf_round_box(0.55, 1.1, 0.45, r=0.08)
  | smin(sdf_sphere(0.32), k=0.12, at=(0, 0.45, 0))
  | sdf_displace(amp=0.03, freq=3.2, octaves=3, seed=7, ridged=true)
  | sdf_mesh(res=48)
  | decimate(target_tris=1200)
  | on(pedestal)
  | mat(bronze_trim)
  | collider("quickhull")

crystal = crystal_cluster(scale_s=0.45) | on(monolith) | mat(rune)
```

## Features

### Modeling, Characters & Sculpting
- **Pipe-based `.kiln` DSL**: Transactional scripting with variables, `def` macros (with `axis` forwarding and trailing `{ ... }` / `{ i, a => ... }` block lambdas), `assemble`/`merge { ... }` & `with <ops> { ... }` blocks, mesh `+`, `if / else` & `match`, closures, tuple arithmetic/destructuring, `linspace` & degree trig (`sind`/`cosd`/`atan2d`), record literals (`{ key: value }`), comprehensions, CWD-independent `std/` `import` modules, named checkpoints, and atomic rollback on error.
- **Manifold mesh kernel**: Double-precision Y-up primitives (`box` with interval/bounds/`anchor=`, `box_bounds`, `arch`, `wedge`, `prism`, `gable`, `beam_between`, partial `torus`, `empty()`), `load()` for `.obj`/`.glb`/`.gltf`, default metric UVs (`1.0 UV = 1.0 m`) with `merge()` UV backfill, alignment/frames/arrays (`rx`/`ry`/`rz`, `frame`/`xform`, `on`, `against`, `trim_against`, `ground`, `mirror`/`sym`, `radial`), GPU instancing (`instances`, `instance`, `instanced=true` on `array`/`radial`), curve & 2D builders (`arc2d`, `arch2d`, `offset2d`, `extrude2d`, `lathe`, `loft`, `sweep`, `tube`, `skin_tree`), topology & multi-tag ops (`bevel`, `inset`, `loop_cut`, `subsurf`, `crease`, `add_tag`/`remove_tag`, `cull_contacts`, `cull_under`), and deformers.
- **Exact CSG & organic sculpting**: Manifold `add`/`cut`/`intersect`, analytic SDF modeling (`sdf_mesh`), `voxel_remesh`, QEM `decimate`, and sculpt brushes/strokes (`sculpt_brush`, `sculpt_stroke`, `mesh_filter`).
- **3D character pipeline**: All-quad `humanoid_base` / `head_base` / `hand_base` with region tags, `kiln measure` turnaround calibration, `trace_turnaround`, `shape_ring`, surface-extracted garments (`extract`, `shrinkwrap`), hair locks, and high-to-low `bake_from`.

### Animation & VFX
- **Unified declarative animations**: Define reusable `anim name = ...` / `anim name { ... }` clips and attach them via `| anim(...)` to meshes, hierarchical `group(...)` rigs, or materials (`spin`, `orbit`, `bob`, `sway`, `pulse`, `scroll_uv`, `flipbook`, `fade`, `pulse_emissive`, `cycle_color`, `keyframe`).
- **Procedural VFX pipeline**: Continuous-UV open shells (`vfx_ribbon`, `vfx_slash`, `vfx_cone`, `vfx_ring`, `vfx_dome`, `vfx_billboard`), `time`-driven sprite-sheet flipbooks, `KHR_animation_pointer` export, and `extras.kiln_vfx` metadata.

### Materials, Baking & Engine Export
- **Procedural Tex-Graph & PBR baking**: Bytecode-compiled node graphs, 13 built-in smart presets, 3D/periodic patterns (`tile_grid`, `uneven_bricks`, `planks`, `wood_grain`, `weave_grid`, `voronoi`, `scratches`, `hammered`), `cell_uv`, 2D SDFs, spatial filters (`height_ao`, `slope_blur`), and seamless `tileable=true` synthesis.
- **Auto-UV, MikkTSpace & KTX2 export**: Default metric UVs on primitives/builders, per-material `world_uv` / `auto_uv` post-transform box projection, conformal LSCM `unwrap`, `--atlas` packing, multi-threaded BVH AO/cavity/curvature baking up to 4096×4096, selective `--bake-flat` / `--material` baking, shared material deduplication, and PNG or KTX2 (`--textures ktx2|uastc|etc1s`) export.
- **Game-ready output**: Per-part `KHR_physics_rigid_bodies` colliders (`collider(...)`), `--lods`, `--quantize`, `--cull-hidden`, `--batch-flat`, and `collision.c3l` assembly lint (`inspect --lint`).
- **GPU instancing (`EXT_mesh_gpu_instancing`)**: Emits `"EXT_mesh_gpu_instancing"` in `extensionsUsed` with deduplicated shared glTF meshes, `TRANSLATION` (`VEC3`), and non-default `ROTATION` (`VEC4` quaternion), `SCALE` (`VEC3`), and linear RGBA `_COLOR_0` (`VEC4`) attributes. Works with `--textures ktx2`/`uastc` (`tileable=true`), `--quantize`, `--lods`, `extras`, colliders, and `three.c3`; `--merge` preserves instanced nodes (with a warning), while `GlbExportStats.instances` and `kiln inspect` report instance counts, unique vs instanced triangles, and expanded world bounds.

### Preview & Tooling
- **Pure-CPU GGX studio previewer**: `quad`, `iso`, orthographic, 360° `ring`, and animation `strip` contact sheets, `--ref` silhouette diffs, debug camera framing (`--focus`, `--cam-yaw`/`--cam-pitch`), and channels including `clay` (matcap), PBR maps, and `uv`.
- **Standard library & MCP server**: **107 public macros** across **9 `std/` modules**, plus a 4-tool sandboxed MCP server (`eval`, `inspect`, `export`, `tx`) over stdio or HTTP with progressive `spec` docs.


## Building & Testing

Prebuilt self-contained bundles for **macOS (arm64)**, **Linux (x64)**, and **Windows (x64)** are built and published automatically on `v*` tags via [`.github/workflows/release.yml`](.github/workflows/release.yml).

Building from source requires [c3c](https://c3-lang.org/) 0.8.6+ and git submodules (`gltf.c3l`, `image.c3l`, `collision.c3l`, `mcp.c3l`, `ktx.c3l` — all pure C3 with no system dependencies needed):

```bash
git clone --recursive https://github.com/tonis2/kiln.git
cd kiln

# Debug/safe build (contracts checked)
c3c build

# Release build (optimized native binary in ./build/release/kiln)
c3c build --safe=no -O3 -g0 --output-dir ./build/release --obj-out ./build/release/obj

# Fast test suite (without tracking leak allocator)
c3c test --test-noleak

# Full test suite with leak detection
c3c test
```

## Quick Start

```bash
# Build unbaked geometry to .glb
kiln build examples/flange.kiln --out flange.glb

# Bake 512px procedural PBR textures + 4-view GGX preview PNG
kiln bake examples/treasure_chest.kiln --res 512 --out chest.glb --preview chest.png

# Bake 1024px KTX2 textures (ETC1S color + UASTC normal/ORM + mip chains)
kiln bake examples/diving_helmet.kiln --res 1024 --textures ktx2 --out diving_helmet.glb

# Single-draw-call merged atlas with quantized attributes
kiln bake examples/treasure_chest.kiln --res 512 --atlas --merge --quantize --out chest_opt.glb

# Measure front/side turnaround PNGs for character proportions
kiln measure ref_front.png ref_side.png --height 1.70

# Preview unbaked clay, 360° turntable, or animation contact strip
kiln eval examples/villager.kiln --channel clay --view ring --preview villager_ring.png
kiln eval spell.kiln --bake 512 --view strip --anim-frames 8 --preview strip:spell_strip.png

# Inspect topology, budgets, UV coverage, colliders, and assembly lint
kiln inspect examples/golem.kiln --lint

# List built-in smart PBR presets or print progressive DSL docs
kiln presets
kiln spec --topic core
kiln spec --topic tex_nodes

# Start MCP server (stdio or local HTTP on 127.0.0.1:8080/mcp)
kiln --mcp --root .
kiln --mcp-http 8080 --root .
```



## Examples & Standard Library

### Showcase Examples (`examples/`)

| File | Lines | Tris | Description | Highlights |
|---|---:|---:|---|---|
| [`examples/storm_lantern.kiln`](examples/storm_lantern.kiln) | 792 | 14,348 | Expedition brass & enamel storm lantern | 2K Tex-Graph PBR, clearcoat/anisotropy/sheen/transmission/dispersion, contact culling, quantization, LODs |
| [`examples/diving_helmet.kiln`](examples/diving_helmet.kiln) | 614 | 22,476 | Vintage Mark V brass & copper diving helmet | Hammered copper, measured `metal_f0("brass")`, `scratches`, seamless `planks` + `cell_uv(wood_grain)` oak plinth |
| [`examples/torii.kiln`](examples/torii.kiln) | 461 | 5,170 | Japanese Torii gate & Tōrō lantern | Lofted *sori* lintel, CSG 6-window glowing lantern, Tex-Graph vermilion lacquer, SDF boulders |
| [`examples/airlock.kiln`](examples/airlock.kiln) | 365 | 6,188 | Sci-fi heavy airlock bay | Exact CSG octagonal doorway, chevron blast doors, hex grate, hazard stripes & console |
| [`examples/temple.kiln`](examples/temple.kiln) | 349 | 6,812 | Classical ruined temple portico | 10-flute Doric columns, triglyph frieze, `bisect` stepped ruin collapse, `smart_stone_wall`, SDF rubble |
| [`examples/softseam_shrine.kiln`](examples/softseam_shrine.kiln) | 366 | 51,597 | Wind-swept desert oasis shrine | Full SoftSeam showcase: `seam_join` multi-material rock weld, `seam_conform`, `seams_sand_edges`, `seams_moss_top`, `COLOR_1` `seam_blend`, `seams_contact_shade`, `seams_litter`, lazy Tex-Pipe `seam_*` channels |
| [`examples/golem.kiln`](examples/golem.kiln) | 296 | 4,618 | Ancient mossy rune golem | Analytic SDF sculpting, bilateral `mirror(x)`, QEM `decimate`, `smart_moss` & HDR rune glow |
| [`examples/arched_pavilion.kiln`](examples/arched_pavilion.kiln) | 151 | 3,312 | Classical arched garden pavilion | `assemble`/`with` blocks, trailing-block macros, `arc2d`/`arch2d`/`offset2d`, multi-tag `add_tag`/`trim_against`, `frame`/`xform`, `match` |
| [`examples/treasure_chest.kiln`](examples/treasure_chest.kiln) | 149 | 2,444 | Fantasy oak & wrought-iron treasure chest | `planks` + `cell_uv(wood_grain)`, curved straps, gold lock, ruby & hardware fasteners |
| [`examples/villager.kiln`](examples/villager.kiln) | 86 | 49,908 | Stylized medieval villager character | All-quad `humanoid_base`, 3D eyes/lips, 5-finger hands, extracted garments & fitted hair |
| [`examples/pillar.kiln`](examples/pillar.kiln) | 38 | 404 | Mossy brick pillar | Procedural `bricks`, directional `+Y` moss masks, concrete & weathered copper presets |
| [`examples/flange.kiln`](examples/flange.kiln) | 34 | 1,012 | Mechanical mounting hub | Exact manifold CSG `add` + batched `cut(..., at=[...])`, per-face materials, `hex` pattern |

### Standard Library (`std/`) — 107 Public Macros across 9 Modules

| Module | Public Macros |
|---|---|
| [`std/anatomy.kiln`](std/anatomy.kiln) (22) | `smooth_base`, `anatomy_muscle_sdf`, `character_humanoid`, `fitted_garment`, `fitted_gloves`, `fitted_hair_short`, `hair_anime_bob`, plus legacy low-poly builders (`stylized_head`, `humanoid_body`, `quadruped_body`, `lp_hand`, `lp_boot`, `lp_belt`, `hair_short`, `hair_bob`, `hair_hood`, `iron_helmet`, ...) |
| [`std/arch.kiln`](std/arch.kiln) (19) | `plank`, `beam`, `column_pillar`, `arch_block`, `stair_flight`, `window_frame`, `battlement`, `roof_gable`, `roof_hip`, `roof_pyramid`, `shingle_slope`, `dormer`, `chimney`, `porch_hood`, `frame_rect`, `half_timber_bay`, `fence`, `stone_wall`, `strata_slab` |
| [`std/characters.kiln`](std/characters.kiln) (15) | `eye_sclera_mat`, `eye_iris_mat`, `eye_pupil_mat`, `lip_mat`, `stamp_relief`, `painted_skin`, `painted_cloth`, `painted_leather`, `painted_hair`, `painted_fur`, `smart_skin`, `smart_cloth`, `smart_fur`, `paint_eye`, `paint_face` |
| [`std/hardware.kiln`](std/hardware.kiln) (11) | `hex_bolt`, `rivet`, `washer`, `hex_nut`, `bracket_l`, `handle_bar`, `crate_latch`, `wheel`, `gear`, `radial_ticks`, `clock_dial` |
| [`std/anim.kiln`](std/anim.kiln) (9) | `anim_windmill`, `anim_fan`, `anim_planet_spin`, `anim_pickup_bob`, `anim_door_swing`, `anim_pendulum`, `anim_breathe`, `anim_beacon_glow`, `anim_water_scroll` |
| [`std/vfx.kiln`](std/vfx.kiln) (9) | `vfx_fire_mat`, `vfx_arcane_mat`, `vfx_lightning_mat`, `vfx_slash_mat`, `vfx_rune_ring_mat`, `vfx_explosion_flipbook_mat`, `vfx_spell_vortex`, `vfx_spell_slash`, `vfx_spell_shockwave` |
| [`std/materials.kiln`](std/materials.kiln) (8) | `smart_moss`, `smart_rust`, `smart_edge_chip`, `smart_grime`, `smart_stone_wall`, `smart_aged_bronze`, `smart_oak_planks`, `smart_woven_cloth` |
| [`std/masks.kiln`](std/masks.kiln) (7) | `mask_edge_wear`, `mask_dirt`, `mask_dust`, `mask_rust`, `mask_ground`, `mask_light`, `mask_drips` |
| [`std/organic.kiln`](std/organic.kiln) (7) | `rock_boulder`, `rock_crag`, `mushroom`, `tree_trunk`, `canopy_cluster`, `crystal_spire`, `crystal_cluster` |

## MCP Server Configuration

`kiln` exposes four tools (`eval`, `inspect`, `export`, `tx`) over stdio or loopback HTTP (`127.0.0.1:<port>/mcp`). Pass `--root <dir>` to confine file writes and non-`std/` imports to your workspace:

```json
{
  "mcpServers": {
    "kiln": {
      "command": "/path/to/kiln",
      "args": ["--mcp", "--root", "."]
    }
  }
}
```

Or run the HTTP transport locally:

```bash
kiln --mcp-http 8080 --root .
```

## Measured Release Benchmarks

Measured on AMD Ryzen 7 7800X3D with `c3c 0.8.6` release build (`--safe=no -O3 -g0`, **3.2 MB** native Linux x86_64 binary with pure-C3 `ktx.c3l`; reproducible via `./tools/bench.sh`):

| Metric / Workload | Measured Time | Peak RSS | Notes |
|---|---:|---:|---|
| Release binary size | — | — | **3.2 MB** native Linux x86_64 executable (includes pure-C3 `ktx.c3l`) |
| Cold start (`kiln --version`) | **1.13 ms** | — | Avg of 10 runs |
| Cold start (`kiln spec --topic core`) | **0.94 ms** | — | Avg of 10 runs |
| Unbaked build: `pillar.kiln` | **3 ms** | 4.2 MB | 4 parts, 404 tris |
| Unbaked build: `sword.kiln`* | **4 ms** | 5.1 MB | 7 parts, 3,276 tris |
| Unbaked build: `crate.kiln`* | **6 ms** | 4.9 MB | 9 parts, 2,972 tris |
| Unbaked build: `flange.kiln` | **17 ms** | 7.2 MB | 4 exact manifold CSG booleans |
| Unbaked build: `airlock.kiln` | **99 ms** | — | 4 parts, 6,188 tris (CSG portal + hardware) |
| Unbaked build: `temple.kiln` | **161 ms** | — | 4 parts, 6,936 tris (fluted columns + `bisect` + SDF rubble) |
| Unbaked build: `torii.kiln` | **198 ms** | — | 4 parts, 5,160 tris (lofted *sori* + CSG lantern + SDF boulders) |
| Unbaked build: `golem.kiln` | **544 ms** | 19.3 MB | SDF `res=60` + QEM decimation to 3,500 tris |
| 512px PBR bake + `.glb` + preview: `flange.kiln` | **805 ms** | 34.9 MB | Single merged hub, 2 materials |
| 512px PBR bake + `.glb` + preview: `crate.kiln --merge`* | **861 ms** | — | Shared 512px atlas across all 9 parts |
| 512px PBR bake + `.glb` + preview: `pillar.kiln` | **1.48 s** | 86.0 MB | 4 separate parts |
| 512px PBR bake + `.glb` + 768px preview: `golem.kiln` | **2.45 s** | 102.5 MB | 4 parts |
| 512px PBR bake + `.glb` + 768px preview: `airlock.kiln` | **2.79 s** | — | 4 parts |
| 512px PBR bake + `.glb` + 768px preview: `torii.kiln` | **3.17 s** | — | 4 parts |
| 512px PBR bake + `.glb` + 768px preview: `temple.kiln` | **3.69 s** | — | 4 parts |
| 1024px PBR bake + PNG `.glb`: `diving_helmet.kiln` | **27.8 s** | — | 22,476 tris, 18 adaptive-filtered 1024px PNG maps (**18.0 MB** `.glb`) |
| 1024px PBR bake + KTX2 `.glb`: `diving_helmet.kiln` | **38.0 s** | — | 22,476 tris, 18 KTX2 maps w/ 11 mip levels (**12.6 MB** `.glb`, ETC1S color + UASTC normal/ORM) |
| Progressive MCP `spec` budget | — | — | 17 topics (`core`, `modeling`, `booleans`, `sculpt`, `selectors`, `curves`, `geo`, `rig`, `deform`, `materials`, `tex_nodes`, `presets`, `uv`, `trim`, `vfx`, `expressions`, `mcp`) |

<sub>*Note: `sword.kiln` and `crate.kiln` were removed from `examples/` after that benchmark capture.*</sub>

## Documentation

Read only the guide you need:

- [AI Agent Quickstart & Good Practices](docs/agent-quickstart.md) — start here: coordinate/axis mapping, fast iteration loop, `tileable=true` & `instance()` rules, `surface_hit()`, ACES emissives, and progressive research index.
- [`.kiln` Language Reference](docs/language.md) — syntax, Y-up conventions, statements, pipes, records, comprehensions, expressions, selectors, and checkpoints.
- [Modeling, Booleans & SDF Sculpting](docs/modeling.md) — primitives, `load()`, transforms, GPU instancing (`instances`, `instance`), curve builders, topology ops, deformers, manifold CSG, SDF sculpting, `voxel_remesh`, and QEM `decimate`.
- [Character Modeling Pipeline](docs/character-pipeline.md) — `kiln measure`, `humanoid_base` / `smooth_base`, `loop_cut`, `trace_turnaround`, `shape_ring`, garments/hair, `bake_from`, and the ~5K-tri workflow.
- [Modular Environment Pipeline](docs/environment.md) — staged environment workflow (parts kit → building archetypes → clay greybox → lint & polish → `.ktx2`/procedural PBR & weathering overlays → scene animations).
- [Scene & Prop Animations](docs/animations.md) — declarative `anim` definitions, node/material presets, `group(...)` hierarchies, `clip(...)`, auto-tiling, and `CUBICSPLINE` export.
- [VFX & Flipbook Pipeline](docs/vfx-pipeline.md) — continuous-UV VFX shells, `time`-driven procedural flipbooks, `--view strip`, `KHR_animation_pointer`, and `extras.kiln_vfx`.
- [Materials, Presets & PBR Baking](docs/materials-and-pbr.md) — PBR model, 13 smart presets, Tex-Graph nodes, selective `--bake-flat`/`--material` baking, KTX2 compression, and preview channels.
- [Trim Sheets & Albedo Vertex Colors](docs/trim-sheets.md) — pure-strip `.ktx2` layouts, `trim_sheet`/`trim`, coopered-barrel and slatted-crate recipes, `tile=` rivet scaling, and `COLOR_0` variation.
- [MCP Server, Lint & Engine Integration](docs/mcp-and-engine.md) — 4-tool MCP API, `--root` sandbox, progressive `spec`, `collision.c3l` assembly lint, `EXT_mesh_gpu_instancing` export, and per-part `collider(...)` export.
- [Standard Library Catalog (`std/`)](docs/std-library.md) — signatures, defaults, and examples for all 9 `std/` modules.

## License

Copyright (c) 2026 Tonis.

`kiln` is licensed under the **GNU Affero General Public License v3.0 (AGPL-3.0)** — see [LICENSE](LICENSE) for the full text.

- You are free to use `kiln` (including commercially) to create 3D models and textures; the `.glb` meshes, textures, and renders you export belong to you, not the AGPL.
- If you distribute modified versions of `kiln`, or run a modified version as a network/cloud service (including over HTTP/MCP), you must make the corresponding source code available under AGPL-3.0.
- Submodules in `lib/` (`gltf.c3l`, `image.c3l`, `collision.c3l`, `mcp.c3l`, `ktx.c3l`) remain under their own MIT / Apache-2.0 licenses.
