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

## Features

- **Pipe-based `.kiln` DSL**: Clean, transactional scripting with variables, block-scoped `material name { ... }` graphs, parametric `def` macros, list comprehensions, `import` modules, named checkpoints, and atomic rollback on error.
- **Double-precision manifold mesh kernel**: Watertight 2-manifold primitives, transforms, alignment/stacking (`on`, `ground`, `align`, `mirror`, `array`, `radial`), 2D/curve solid builders (`extrude2d`, `lathe`, `loft`, `sweep`, `bezier`, `spline`), `.glb`/`.gltf` import (`load`), topology modifiers (`bevel`, `extrude`, `inset`, `shell`, `solidify`, `bisect`, `subsurf`, `subdivide`), deformers (`bend`, `twist`, `taper`, `bulge`, `lattice`, `curve`, `displace`), and per-part physics colliders (`collider("box|sphere|capsule|convex|quickhull|mesh")`).
- **Exact-predicate manifold CSG booleans**: `add`, `cut`, `intersect`, batched `at=[...]` placement, and `simplify_coplanar` n-gon merging preserving per-face materials and outward CCW winding.
- **SDF organic sculpting & QEM decimation**: Analytic SDF primitives, smooth booleans (`smin`, `ssub`, `smax`), bilateral mirroring, displacement, Marching Tetrahedra extraction (`sdf_mesh`), and Garland-Heckbert QEM `decimate` to exact triangle budgets.
- **Substance / Material Maker–style Tex-Graph & PBR baking**: Zero-allocation compiled bytecode VM supporting 13 built-in smart presets, multi-output 3D & periodic patterns (`tile_grid`, `uneven_bricks`, `voronoi`, `planks`, `weave_grid`, `cracks`, `wood_grain`, `tiler`, `splatter`) with `.local_u`/`.local_v` and `cell_uv(...)` per-cell transforms, 2D analytic SDF shapes (`sd_*`), multi-layer tapered `scratches`/`fibers`/`hammered`/`grunge`, 3D warps & `slope_blur`, 2D UV-guarded spatial passes (`blur`, `dir_blur`, `sharpen`, `edge_detect`, `dilate`/`erode`, 16-direction horizon `height_ao`, `height_curv`, `bevel_map`, `buffer`), RNM layered micro-normals, measured `metal_f0(...)` swatches, dielectric-only `ao_in_albedo`, physical height-blended `mat_blend`, and seamless `tileable=true` synthesis with glTF `KHR_texture_transform`.
- **Auto-UV, MikkTSpace & KTX2 (`KHR_texture_basisu`) export**: Front-seam-free conformal LSCM `unwrap`, parametric `uv_project`, shared `atlas` packing, OpenGL MikkTSpace `TANGENT` generation, multi-threaded BVH dual-scale `ao`/`contact_ao`, `bent_normal`, lazy `thickness`, `edge_wear`, and `cavity` baking up to **4096×4096**, exporting adaptive-filtered lossless PNGs or GPU-transcodable **KTX2** (`--textures ktx2|uastc|etc1s` via `ktx.c3l`, using smart hybrid **ETC1S** for sRGB albedo/emissive and **UASTC 4×4 + Zstd** for linear normal/ORM with full sRGB & renormalized mip chains, plus per-material `ktx="auto|uastc|etc1s"` hints).
- **Pure-CPU GGX studio previewer**: Multi-view (`quad`, `iso`, `front`, `back`, `right`, `left`, `top`) Cook-Torrance GGX software renderer with ACES tonemapping, wireframe overlay, and PBR debug channels (`shaded`, `albedo`, `normal`, `roughness`, `metallic`, `ao`, `uv`).
- **Assembly lint & per-part colliders (`collision.c3l`)**: Triangle-level contact, intersection, near-gap, and floating-part diagnostics (`inspect --lint`), plus authored `KHR_physics_rigid_bodies` / `KHR_implicit_shapes` colliders (including compound child colliders under `--merge`).
- **37-macro `std/` library**: Ready-to-import parametric hardware (`std/hardware.kiln`), architecture (`std/arch.kiln`), organic SDF props (`std/organic.kiln`), smart geometry masks (`std/masks.kiln`), and composable smart materials (`std/materials.kiln`).
- **4-tool MCP server**: Token-lean `eval`, `inspect`, `export`, and `tx` tools over stdio or loopback HTTP with `--root` sandboxing and progressive `spec` documentation.


## Building & Testing

Prebuilt self-contained bundles for **macOS (arm64)**, **Linux (x64)**, and **Windows (x64)** are built and published automatically on `v*` tags via [`.github/workflows/release.yml`](.github/workflows/release.yml).

Building from source requires [c3c](https://c3-lang.org/) 0.8.6+ and git submodules (`gltf.c3l`, `image.c3l`, `collision.c3l`, `mcp.c3l`, `ktx.c3l` — `ktx.c3l` bundles prebuilt static `libzstd` per target, so no system dependencies are needed):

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
kiln build examples/sword.kiln --out sword.glb

# Bake 512px procedural PBR textures + 4-view GGX preview PNG
kiln bake examples/flange.kiln --res 512 --out flange.glb --preview flange.png

# Bake 1024px GPU-ready KTX2 textures (ETC1S albedo/emissive + UASTC normal/ORM + full mip chains)
kiln bake examples/diving_helmet.kiln --res 1024 --textures ktx2 --out diving_helmet.glb

# Merge all parts into one shared 512px atlas & draw call
kiln bake examples/crate.kiln --res 512 --merge --out crate.glb

# Inspect topology, budgets, UV coverage, colliders, and triangle-level assembly lint
kiln inspect examples/golem.kiln --lint

# List all 13 built-in smart PBR presets or print progressive DSL docs
kiln presets
kiln spec --topic core
kiln spec --topic tex_nodes

# Start MCP server (stdio or local HTTP on 127.0.0.1:8080/mcp)
kiln --mcp --root .
kiln --mcp-http 8080 --root .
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

## Examples & Standard Library

### Showcase Examples (`examples/`)

| File | Lines | Tris | Description | Highlights |
|---|---:|---:|---|---|
| [`examples/diving_helmet.kiln`](examples/diving_helmet.kiln) | 605 | 22,476 | Vintage Mark V brass & copper diving helmet | Hammered C1 copper dimples, measured `metal_f0("brass")`, multi-layer `scratches`, seamless `planks` + `cell_uv(wood_grain)` oak plinth with `KHR_texture_transform` & HBAO seams |
| [`examples/torii.kiln`](examples/torii.kiln) | 459 | 5,160 | Japanese Torii gate & Tōrō lantern | Lofted *sori* lintel, inward-leaning pillars, CSG 6-window glowing lantern, Tex-Graph vermilion lacquer, Zen gravel & SDF boulders |
| [`examples/airlock.kiln`](examples/airlock.kiln) | 365 | 6,188 | Sci-fi heavy airlock bay | Exact CSG octagonal doorway, interlocking chevron blast doors, hex grate, hazard stripes, Tex-Graph weathered hull & console |
| [`examples/temple.kiln`](examples/temple.kiln) | 345 | 6,936 | Classical ruined temple portico | 10-flute Doric columns, triglyph frieze, `bisect` stepped ruin collapse, `smart_stone_wall`, SDF rubble, aged bronze brazier |
| [`examples/golem.kiln`](examples/golem.kiln) | 296 | 4,618 | Ancient mossy rune golem | Analytic SDF sculpting, bilateral `mirror(x)`, QEM `decimate`, `import "std/organic.kiln"`, `smart_moss` & HDR rune glow |
| [`examples/crate.kiln`](examples/crate.kiln) | 80 | 2,972 | Sci-fi supply crate | Bevels, insets, `on()` stacking, Tex-Pipe panel lines, edge-wear chipping, emissive LED |
| [`examples/flange.kiln`](examples/flange.kiln) | 34 | 1,012 | Mechanical mounting hub | Exact manifold CSG `add` + batched `cut(..., at=[...])`, per-face materials, `hex` micro-pattern |
| [`examples/sword.kiln`](examples/sword.kiln) | 59 | 3,276 | Medieval broadsword | `loft`, `bezier` + `sweep`, `lathe`, `bulge` deformer, brushed steel & ruby emissive |
| [`examples/pillar.kiln`](examples/pillar.kiln) | 38 | 404 | Mossy brick pillar | Procedural `bricks`, directional `+Y` moss masks, concrete & weathered copper presets |

### Standard Library (`std/`) — 37 Macros across 5 Modules

| Module | Macros |
|---|---|
| [`std/hardware.kiln`](std/hardware.kiln) (8) | `hex_bolt`, `rivet`, `washer`, `hex_nut`, `bracket_l`, `handle_bar`, `crate_latch`, `wheel` |
| [`std/arch.kiln`](std/arch.kiln) (7) | `plank`, `beam`, `column_pillar`, `arch_block`, `stair_flight`, `window_frame`, `battlement` |
| [`std/organic.kiln`](std/organic.kiln) (7) | `rock_boulder`, `rock_crag`, `mushroom`, `tree_trunk`, `canopy_cluster`, `crystal_spire`, `crystal_cluster` |
| [`std/masks.kiln`](std/masks.kiln) (7) | `mask_edge_wear`, `mask_dirt`, `mask_dust`, `mask_rust`, `mask_ground`, `mask_light`, `mask_drips` |
| [`std/materials.kiln`](std/materials.kiln) (8) | `smart_moss`, `smart_rust`, `smart_edge_chip`, `smart_grime`, `smart_stone_wall`, `smart_aged_bronze`, `smart_oak_planks`, `smart_woven_cloth` |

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

Measured on AMD Ryzen 7 7800X3D with `c3c 0.8.6` release build (`--safe=no -O3 -g0`, **3.2 MB** native Linux x86_64 binary with statically linked `ktx.c3l`/`libzstd`; reproducible via `./tools/bench.sh`):

| Metric / Workload | Measured Time | Peak RSS | Notes |
|---|---:|---:|---|
| Release binary size | — | — | **3.2 MB** native Linux x86_64 executable (includes `ktx.c3l` + static `libzstd`) |
| Cold start (`kiln --version`) | **1.13 ms** | — | Avg of 10 runs |
| Cold start (`kiln spec --topic core`) | **0.94 ms** | — | Avg of 10 runs |
| Unbaked build: `pillar.kiln` | **3 ms** | 4.2 MB | 4 parts, 404 tris |
| Unbaked build: `sword.kiln` | **4 ms** | 5.1 MB | 7 parts, 3,276 tris |
| Unbaked build: `crate.kiln` | **6 ms** | 4.9 MB | 9 parts, 2,972 tris |
| Unbaked build: `flange.kiln` | **17 ms** | 7.2 MB | 4 exact manifold CSG booleans |
| Unbaked build: `airlock.kiln` | **99 ms** | — | 4 parts, 6,188 tris (CSG portal + hardware) |
| Unbaked build: `temple.kiln` | **161 ms** | — | 4 parts, 6,936 tris (fluted columns + `bisect` + SDF rubble) |
| Unbaked build: `torii.kiln` | **198 ms** | — | 4 parts, 5,160 tris (lofted *sori* + CSG lantern + SDF boulders) |
| Unbaked build: `golem.kiln` | **544 ms** | 19.3 MB | SDF `res=60` + QEM decimation to 3,500 tris |
| 512px PBR bake + `.glb` + preview: `flange.kiln` | **805 ms** | 34.9 MB | Single merged hub, 2 materials |
| 512px PBR bake + `.glb` + preview: `crate.kiln --merge` | **861 ms** | — | Shared 512px atlas across all 9 parts |
| 512px PBR bake + `.glb` + preview: `pillar.kiln` | **1.48 s** | 86.0 MB | 4 separate parts |
| 512px PBR bake + `.glb` + 768px preview: `golem.kiln` | **2.45 s** | 102.5 MB | 4 parts |
| 512px PBR bake + `.glb` + 768px preview: `airlock.kiln` | **2.79 s** | — | 4 parts |
| 512px PBR bake + `.glb` + 768px preview: `torii.kiln` | **3.17 s** | — | 4 parts |
| 512px PBR bake + `.glb` + 768px preview: `temple.kiln` | **3.69 s** | — | 4 parts |
| 1024px PBR bake + PNG `.glb`: `diving_helmet.kiln` | **27.8 s** | — | 22,476 tris, 18 adaptive-filtered 1024px PNG maps (**18.0 MB** `.glb`) |
| 1024px PBR bake + KTX2 `.glb`: `diving_helmet.kiln` | **38.0 s** | — | 22,476 tris, 18 KTX2 maps w/ 11 mip levels (**12.6 MB** `.glb`, ETC1S color + UASTC normal/ORM) |
| Progressive MCP `spec` budget | — | — | 13 topics, `121–376` words each (**23.9 KB** total) |

## Documentation

Read only the guide you need:

- [`.kiln` Language Reference](docs/language.md) — syntax, Y-up conventions, statements, pipes, comprehensions, expressions, selectors, and checkpoints.
- [Modeling, Booleans & SDF Sculpting](docs/modeling.md) — primitives, `load()`, transforms, 2D/curve builders, topology ops, deformers, manifold CSG, SDF sculpting, and QEM `decimate`.
- [Character Modeling Pipeline](docs/character-pipeline.md) — reference turnaround decomposition, `humanoid_base` proportions & curvature deformers (`silhouette`, `limb_profile`, `ffd`), non-clipping `extract()` garments, 2D face depth/albedo projection, `skin_tree`, and lint/KTX2 export.
- [Materials, Presets & PBR Baking](docs/materials-and-pbr.md) — unified PBR model, all 13 smart presets, Tex-Graph nodes (`cell_uv`, 2D SDFs, `tiler`/`splatter`, spatial filters/HBAO), seamless `tileable` + `KHR_texture_transform`, KTX2 (`KHR_texture_basisu`) compression, and preview channels.
- [MCP Server, Lint & Engine Integration](docs/mcp-and-engine.md) — 4-tool MCP API, `--root` sandbox, progressive `spec`, `collision.c3l` assembly lint, and per-part `collider(...)` export.
- [Standard Library Catalog (`std/`)](docs/std-library.md) — full signatures, defaults, and examples for all 37 macros across `hardware`, `arch`, `organic`, `masks`, and `materials`.

## License

Copyright (c) 2026 Tonis.

`kiln` is licensed under the **GNU Affero General Public License v3.0 (AGPL-3.0)** — see [LICENSE](LICENSE) for the full text.

- You are free to use `kiln` (including commercially) to create 3D models and textures; the `.glb` meshes, textures, and renders you export belong to you, not the AGPL.
- If you distribute modified versions of `kiln`, or run a modified version as a network/cloud service (including over HTTP/MCP), you must make the corresponding source code available under AGPL-3.0.
- Submodules in `lib/` (`gltf.c3l`, `image.c3l`, `collision.c3l`, `mcp.c3l`, `ktx.c3l`) remain under their own MIT / Apache-2.0 licenses.
