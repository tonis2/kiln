# kiln — SoftSeam Offline Contact Blending & Scene Dressing Plan

## Status
- **Implemented (Phases 1–5)** across `kiln`, `gltf.c3` (`CUSTOM_materials_layers` optional `heightBlend`, `heightOffset`, `detailTexture`, `detailStrength`), and `three.c3` (`COLOR_1` `mask_colors` stream + Mishkinis height-blending and detail breakup in `LayeredMaterial`).
- **Reference project:** [`impossible-things-studio/softseam`](https://github.com/impossible-things-studio/softseam) (MIT, Impossible Things Studio) — live WebGPU mesh-to-mesh seam blending, covers, drifts, and litter for three.js.
- **Goal:** Provide a declarative, area-scoped, deterministic offline system in `kiln` that grounds meshes into their environment (sand/snow drifts along wall edges, moss/snow cushions on upward ledges, contact dirt/dampness climbing edges, contact-hugging pebbles/leaves/tufts, and optional terrain conforming or rock-outcrop joining). Designed to work cleanly for **both** shared-texture tiled game scenes (like `kiln_plaza_game`) and uniquely baked PBR hero assets, paired with a small companion upgrade in `three.c3`.

---

## Scope & Design Decisions

- **Offline advantage over live WebGPU:** Running offline in `kiln` avoids `softseam`'s hard GPU constraints — no 64-piece group cap, no coarse 32³ SDF losing thin architectural walls, works on arbitrary open or closed meshes, handles stacked/multi-tier shelves and overhangs via sky raycasts, and outputs standard glTF 2.0 geometry, instances, and textures (with optional `CUSTOM_materials_layers` overlays).
- **DSL ergonomics (pipeable + scene-level call, zero new keywords):** Implement `apply_seams(...)` as a regular operator with **two forms** and **zero new lexer keywords**:
  1. **Pipeable on any `group` or `PolyMesh`** (`alley = alley_raw | apply_seams(area=..., wind=..., rules=[...])`) so modular builders (`build_zone1(tex=false)`) stay pure, composable, and testable in isolation.
  2. **Scene-level call** (`apply_seams(area=..., wind=..., rules=[...], parts=[...])`, mirroring existing `atlas(...)`) that mutates matching visible scene parts/groups in place and appends generated seam meshes and litter instance sets at the end of a `scene.kiln` script without requiring the whole scene to be wrapped in one root group.
  - Rule constructors (`seam_drift`, `seam_cap`, `seam_blend`, `seam_shade`, `seam_litter`, `seam_conform`, `seam_join`) return plain rule descriptors/records that compose cleanly inside `rules=[...]` and wrap cleanly into presets in `std/seams.kiln`.
- **Dual rendering support (Tiled vs. Baked):**
  - **Tiled game environments (`load_mat(..., tileable=true)` + `overlay`):** Adaptive local seam-band subdivision + vertex mask painting (`COLOR_0` / `COLOR_1`) + real 3D deposit meshes (`drift`, `cap`) + glTF `instances(...)` (`litter`).
  - **Uniquely baked hero assets (`--bake 512..2048`):** Lazy per-texel cross-part contact maps in `BakedMaps` feeding Tex-Pipe `blend="height"` (Mishkinis height blending).
- **Kiln conventions:** Right-handed Y-up (`1.0 = 1m`), `Vec3d` modeling kernel, `float[<3>]` baking/BVH/export, persistent owning structs store `Allocator` with `init(Allocator)` / `free()`, scratch allocations in `@pool()` / `tmem`, `<* *>` contracts on public APIs, `excuse` + `T?` errors, and deterministic seeding.

---

## Target `.kiln` Authoring Examples

### Tiled Environment Zone (Pipeable & Scene-Level)

```python
import "std/seams.kiln"

alley_dressed = alley_raw | apply_seams(
  area = by_box((-45, -1, -12), (-20, 12, 12)), # or sphere / cylinder / parts / all
  wind = (0.8, 0.0, 0.4),
  rules = [
    # 1. Real 3D sand drifts banked along wall/prop bases (thicker on lee side)
    seam_drift(
      between = ("stone|plaster|wood", "cobble_ground"),
      reach = 0.35, height = 0.12, round = 0.9,
      lee = 1.7, windward = 0.5, overhang = 0.35,
      noise = 0.45, material = m_desert_sand
    ),

    # 2. Real 3D moss cushions on upward-facing stone & roof ledges
    seam_cap(
      on = "stone|roof_tile",
      min_up = 0.55, shelter = 0.65,
      thick = 0.032, clump = 0.09, fray = 0.35,
      material = m_moss_cushion
    ),

    # 3. Edge dirt/dampness painted into vcolor mask (only subdivides inside reach)
    seam_blend(
      between = ("plaster|stone|wood", "cobble_ground"),
      reach = 0.28, climb = 0.55, wet = 0.10, shade = 0.45,
      channel = "r", edge_len = 0.08
    ),

    # 4. Pebbles, weed tufts & fallen leaves hugging wall bases
    seam_litter(
      between = ("stone|plaster|wood", "cobble_ground"),
      items = [pebble_a, pebble_b, weed_tuft],
      reach = 0.38, density = 14.0, lean = 0.4, lee_bias = 0.6, seed = 42
    ),
  ]
)

# Scene-level alternative (mirrors atlas(...)):
apply_seams(area=all, wind=(0.8, 0.0, 0.4), rules=[seams_contact_dirt()])
```

### Baked Hero Asset (Tex-Pipe)

```python
material ruin_pillar = load_mat("stone.ktx2")
  | seam_sand(reach=0.35, wind=(0.8, 0, 0.4), color="#d2b483", blend="height")
  | seam_moss(amount=0.50, shelter=0.7)
  | seam_contact_ao(reach=0.18, strength=0.55, crack=0.02)
```

---

## Phased Implementation Roadmap

### Phase 1. Contact Field, Adaptive Seam Refinement & VColor Blending
- **World-space contact field (`src/mesh/seam_field.c3`):**
  - Build `SceneContactField` reusing `TriBvh` ([`surface_curves.c3`](file:///var/home/tonis/Documents/c3/kiln/src/mesh/surface_curves.c3)) and `collision::TriBVH` ([`baker.c3`](file:///var/home/tonis/Documents/c3/kiln/src/tex/baker.c3)).
  - Cull triangles spatially by `area` (`by_box`, sphere, cylinder, part list, or `all`) padded by `max_reach`; attach per-triangle part, group, material, and semantic tag metadata.
  - Expose four queries:
    1. `nearest_other(p, exclude_part, tag_filter, max_dist)` — exact distance, closest point, neighbor normal, and tag.
    2. `sky_exposure(p, n)` — upper-hemisphere ray visibility and overhang factor.
    3. `seam_width(base_w, n_self, n_other, wind, lee, windward, overhang)` — adapts `softseam`'s contact-angle widening `1 + 1.5 * sat(dot(nA, nB))^4`, wind/lee asymmetry, and overhang suppression.
    4. `extract_seam_contours(set_a, set_b, tol)` — triangle-triangle intersection plus near-contact polylines between matching tag sets (handles both closed loops and open polylines).
- **Local refinement & vertex painting (`src/mesh/seam_paint.c3`):**
  - `seam_subdivide`: conformal longest-edge bisection strictly on triangles inside `area` and within `reach` (or matching `cap` normal criteria), keeping watertight manifold topology with zero T-junctions while preserving UVs, face tags, smooth groups, and materials; guarded by `min_edge` and `max_tris` caps.
  - `seam_blend`: writes contact/climb/wet/cap weights modulated by 3D fBM/ridged noise into `vcolor` `MASK` channel `r|g|b|a` (or `COLOR_1` once Phase 5A lands).
  - `seam_shade`: multiplies contact AO and damp darkening into `TINT` vertex colors without clobbering existing `vcolor_jitter`.
- **Terrain `paint_vcolor` extension ([`src/mesh/terrain.c3`](file:///var/home/tonis/Documents/c3/kiln/src/mesh/terrain.c3)):** Add `by="contact"` (target mesh/tag/scene proximity) and `by="sky"` (upper-hemisphere exposure).
- **DSL & preview wiring:**
  - Wire `apply_seams(...)` (pipeable + top-level scene call) and rule constructors into `src/lang/eval_mesh_ops.c3` and [`src/lang/eval.c3`](file:///var/home/tonis/Documents/c3/kiln/src/lang/eval.c3).
  - Add `--channel vcolor` (or `mask`) debug view to [`src/preview/render.c3`](file:///var/home/tonis/Documents/c3/kiln/src/preview/render.c3) so AI agents can visually verify painted seam masks inside `kiln` before exporting.
- **Files:** `src/mesh/seam_field.c3`, `src/mesh/seam_paint.c3`, [`src/mesh/terrain.c3`](file:///var/home/tonis/Documents/c3/kiln/src/mesh/terrain.c3), `src/lang/eval_mesh_ops.c3`, [`src/lang/eval.c3`](file:///var/home/tonis/Documents/c3/kiln/src/lang/eval.c3), [`src/preview/render.c3`](file:///var/home/tonis/Documents/c3/kiln/src/preview/render.c3), `test/seam_phase1_test.c3`.

### Phase 2. Real 3D Seam Geometry (`seam_drift`, `seam_cap`, `seam_conform`)
- **Deposit mesh builders (`src/mesh/seam_geo.c3`):**
  - `seam_drift`: sweep a multi-segment fillet/chamfer profile (`round=1` concave drift ↔ `round=0` flat rock bevel) along `extract_seam_contours` between `between=(tag_a, tag_b)`. Modulate reach and height by contact angle, wind/lee direction, overhang, and multi-octave 3D noise; snap outer rim onto the ground, tuck both boundary rims `2–4 mm` inside adjacent surfaces (zero floating gaps, zero z-fighting), blend boundary vertex normals smoothly toward ground/wall normals, emit world-scale UVs, and assign rule `material`.
  - `seam_cap`: select upward-facing faces (`ny >= min_up`) filtered by `area`, `on=` tag, and `sky_exposure` (so stacked shelves work and undersides stay bare); duplicate and adaptively subdivide to `clump / 3`; evaluate `softseam`'s `cover.js`-style climate/clump field (`up`, `shelter`, `foot`, `hollow`, big/small clump noise); clip organically along the iso-contour via marching-triangles edge interpolation (no sawtooth triangle edges); inflate interior vertices with the rounded dome profile `thick * sqrt(t * (2 - t))` and roll/tuck the rim downward `2–4 mm`.
  - `seam_conform`: localized ground/heightfield pull-up around touching bases with optional windward scour hollow and leeward drift tail (adapting `softseam`'s `PLAN.md` §5), optionally refining coarse ground triangles near footprints.
- **Instanced props:** Evaluate contact fields against expanded `SceneInstanceSet` world transforms, generating world-space deposit meshes without mutating shared prototypes.
- **Lint integration (`src/mesh/lint.c3`):** Tag generated seam deposit meshes with an internal flag (e.g. `is_seam_deposit` on `PolyMesh` / `ScenePart`) so `kiln inspect --lint` suppresses false-positive `z_fighting` / `intersecting` warnings on intentional tucked drift/cap skirts.
- **Files:** `src/mesh/seam_geo.c3`, `src/mesh/polymesh.c3`, `src/mesh/lint.c3`, `test/seam_phase2_test.c3`.

### Phase 3. Contact-Hugging Micro-Dressing (`seam_litter`)
- **Instance scatter (`src/mesh/seam_litter.c3`):**
  - Sample candidate positions along `between` seam contours at bias distance `stop = u^2.6 * reach + margin` (concentrated right at the foot, fading organically outward, inspired by `softseam`'s `src/litter.js` and `src/pebbles.js`).
  - Filter by `area`, ground slope (`n.y > 0.45`), wind lee bias, 3D patch noise clumping, and Poisson `min_dist` rejection (reusing spatial-hash helpers from [`src/mesh/geo_pipe.c3`](file:///var/home/tonis/Documents/c3/kiln/src/mesh/geo_pipe.c3)).
  - Compute ground-normal alignment, random yaw, scale range, optional subtle overlap lift, and **wall-lean tilt** for items closest to vertical surfaces.
  - Emit standard deduplicated `SceneInstanceSet` (`instances(...)`) referencing caller `items=[...]` prototypes — zero duplicated vertex buffers, full glTF `EXT_mesh_gpu_instancing` / node-instancing compatibility.
- **Files:** `src/mesh/seam_litter.c3`, `test/seam_phase3_test.c3`.

### Phase 4. Baked Tex-Pipe Seam Channels, `std/seams.kiln` & Optional Rock Welding
- **Lazy per-texel seam baking ([`src/tex/types.c3`](file:///var/home/tonis/Documents/c3/kiln/src/tex/types.c3), [`src/tex/baker.c3`](file:///var/home/tonis/Documents/c3/kiln/src/tex/baker.c3), [`src/tex/pipeline.c3`](file:///var/home/tonis/Documents/c3/kiln/src/tex/pipeline.c3)):**
  - Extend `BakeOccluder` with per-triangle `part_idx` and `region_id` (semantic tag).
  - Add lazy `BakedMaps` fields (`seam_dist`, `seam_dot`, `ground_dist`, `sky_exposure`) allocated and computed **only** when a `TexProgram` references a seam opcode (mirroring lazy `thickness`, 0 ms overhead when unused).
- **Tex-Pipe VM & compiler ([`src/tex/vm.c3`](file:///var/home/tonis/Documents/c3/kiln/src/tex/vm.c3), `src/tex/tex_compiler_expr.c3`):**
  - Add opcodes `LOAD_SEAM_DIST`, `LOAD_SEAM_DOT`, `LOAD_GROUND_DIST`, `LOAD_SKY_EXPOSURE` and built-in scalar context variables `seam_dist`, `seam_dot`, `ground_dist`, `sky_exposure`.
- **Standard library (`std/seams.kiln`):**
  - High-level zone rule presets (`seams_sand_edges`, `seams_moss_top`, `seams_snow_blanket`, `seams_contact_dirt`, `seams_litter`).
  - Tex-Pipe height-blended modifiers (`seam_sand`, `seam_moss`, `seam_snow`, `seam_dirt`, `seam_damp`, `seam_contact_ao`) built on `kiln`'s existing `layer(..., blend="height")`.
- **Optional `seam_join` (organic rock outcrops):** Localized narrow-band pairwise quadratic `smin` / chamfer union via existing `src/mesh/marching_tets.c3` and dipole winding in [`src/mesh/remesh.c3`](file:///var/home/tonis/Documents/c3/kiln/src/mesh/remesh.c3), sharing world-space strata UVs across joined rock pieces.
- **Docs & spec:** Update [`src/lang/spec.c3`](file:///var/home/tonis/Documents/c3/kiln/src/lang/spec.c3) (staying within `test/phase6_test.c3` progressive token budgets: `< 3500` bytes / `< 450` words per topic, `< 24000` total), [`docs/environment.md`](file:///var/home/tonis/Documents/c3/kiln/docs/environment.md), and [`docs/materials-and-pbr.md`](file:///var/home/tonis/Documents/c3/kiln/docs/materials-and-pbr.md).
- **Files:** [`src/tex/types.c3`](file:///var/home/tonis/Documents/c3/kiln/src/tex/types.c3), [`src/tex/baker.c3`](file:///var/home/tonis/Documents/c3/kiln/src/tex/baker.c3), [`src/tex/pipeline.c3`](file:///var/home/tonis/Documents/c3/kiln/src/tex/pipeline.c3), [`src/tex/vm.c3`](file:///var/home/tonis/Documents/c3/kiln/src/tex/vm.c3), `src/tex/tex_compiler_expr.c3`, `std/seams.kiln`, [`src/lang/spec.c3`](file:///var/home/tonis/Documents/c3/kiln/src/lang/spec.c3), `test/seam_phase4_test.c3`.

### Phase 5. Companion Upgrade: `kiln` + `three.c3` `CUSTOM_materials_layers` (`COLOR_1` + Height/Detail Breakup)
Solves the two remaining limitations for **tiled game environments** (e.g. `kiln_plaza_game` running in `three.c3`).

- **5A — Dedicated `COLOR_1` vertex-mask stream (`TINT` + `MASK` coexistence):**
  - **`kiln`:** Add optional secondary mask stream `List {Vec4f} vmasks` on `PolyMesh` / `TriMesh` (`src/mesh/polymesh.c3`), exported as glTF attribute `COLOR_1` in `src/io/glb_export.c3` alongside `COLOR_0` (`TINT`). Extend `overlay(...)` shorthand (`mask="vcolor1.r|g|b|a"`, mapping to already-wired `mask_source=VERTEX_COLOR`, `mask_attribute="COLOR_1"` in `src/tex/tex_compiler_stages.c3` and `src/io/glb_export.c3`). Allow `seam_blend(..., channel="r", attr="COLOR_1")` to target `COLOR_1` automatically when a mesh already carries `TINT` on `COLOR_0`.
  - **`three.c3`:**
    - `src/scene/asset.c3` (`L4816-L4845`): Also read `primitive.attributes.get("COLOR_1")` into an optional `mesh.mask_colors` stream alongside `mesh.colors`.
    - [`src/gpu/pipeline.c3`](file:///home/tonis/Documents/c3/three.c3/src/gpu/pipeline.c3): Add `FLAG_HAS_MASK_COLORS` bit alongside `FLAG_HAS_COLORS` (`4`) and `FLAG_COLORS_ARE_MASK` (`1024`), and expose `mask_colors` pointer on `DrawRecord`.
    - [`shaders/mesh.shady`](file:///home/tonis/Documents/c3/three.c3/shaders/mesh.shady) & `shaders/material.shady`: Pass optional `vertex_mask` varying populated from `draw.mask_colors[input.vid]` when `FLAG_HAS_MASK_COLORS` is set (keeping full backwards compatibility with `FLAG_COLORS_ARE_MASK` on `COLOR_0` when `COLOR_1` is absent).
    - [`src/js/prelude/layers.js`](file:///home/tonis/Documents/c3/three.c3/src/js/prelude/layers.js) & `src/scene/asset.c3`: Honor `LayerMask.attribute` (`"COLOR_1"` vs `"COLOR_0"` / `""`) already parsed/serialized by [`lib/gltf.c3l/src/materials_layers.c3`](file:///home/tonis/Documents/c3/three.c3/lib/gltf.c3l/src/materials_layers.c3).
- **5B — Pixel-sharp Mishkinis height-blending & detail breakup on `vertex_mask` layers:**
  - **`three.c3/lib/gltf.c3l/src/materials_layers.c3` & `kiln` (`src/tex/{types,vm,tex_compiler_stages}.c3`, `src/io/glb_export.c3`):** Add backwards-compatible optional JSON keys on `CUSTOM_materials_layers` layers (omitted when default):
    - `heightBlend` (`float` in `[0, 1]`, default `0` = linear blend) + `heightOffset` (`float`, default `0`) — when `> 0`, combines the smooth layer weight `w` with the base material's `heightTexture` (already loaded for parallax on bricks/cobbles/roofs) and/or the layer's `heightTexture` using Mishkinis height blending (`depth = mix(0.35, 0.04, heightBlend)`, `top = max(h_base + (1 - w), h_layer + w) - depth`) so sand/dirt/moss packs into brick mortar and cobble crevices first at full texture resolution.
    - Allow `maskTexture` alongside `maskSource: "vertexColor"` (or optional `detailTexture` / `detailUvScale` / `detailStrength`) so a smooth vertex contact gradient can be broken up per-pixel by a small tiled grunge/noise map without extra geometry.
  - **`three.c3/src/js/prelude/layers.js`:** Relax the mutual-exclusion throw at [`L360-L366`](file:///home/tonis/Documents/c3/three.c3/src/js/prelude/layers.js#L360-L366) when `detail` breakup is enabled, and emit the Mishkinis height-blend + detail modulation in the layer weight block ([`L883-L920`](file:///home/tonis/Documents/c3/three.c3/src/js/prelude/layers.js#L883-L920)), reusing already-sampled base/layer height values.
- **Files:**
  - `kiln`: `src/mesh/polymesh.c3`, `src/io/glb_export.c3`, [`src/tex/types.c3`](file:///var/home/tonis/Documents/c3/kiln/src/tex/types.c3), [`src/tex/vm.c3`](file:///var/home/tonis/Documents/c3/kiln/src/tex/vm.c3), `src/tex/synth.c3`, `src/tex/tex_compiler_stages.c3`.
  - `three.c3`: [`lib/gltf.c3l/src/materials_layers.c3`](file:///home/tonis/Documents/c3/three.c3/lib/gltf.c3l/src/materials_layers.c3), `src/scene/asset.c3`, [`src/gpu/pipeline.c3`](file:///home/tonis/Documents/c3/three.c3/src/gpu/pipeline.c3), [`shaders/mesh.shady`](file:///home/tonis/Documents/c3/three.c3/shaders/mesh.shady), `shaders/material.shady`, [`src/js/prelude/layers.js`](file:///home/tonis/Documents/c3/three.c3/src/js/prelude/layers.js), plus glTF round-trip tests in `lib/gltf.c3l/test/writer_test.c3`.

---

## Known Risks, Guardrails & Pitfalls

- **Triangle budget caps:** Enforce explicit `max_tris` and `min_edge` caps on `seam_subdivide`, `seam_drift`, and `seam_cap` (matching [`sdf.c3`](file:///var/home/tonis/Documents/c3/kiln/src/mesh/sdf.c3) / [`remesh.c3`](file:///var/home/tonis/Documents/c3/kiln/src/mesh/remesh.c3)) so wide zone rules cannot explode polycount on large levels.
- **`TINT` vs. `MASK` `COLOR_0` coexistence:** Mitigated in Phase 1 via `seam_shade` (or keeping `TINT` and `MASK` on separate meshes), and permanently resolved by dedicated `COLOR_1` in Phase 5A.
- **Open & non-manifold architecture edges:** `seam_drift` contour tracing must support open polylines cleanly (not only closed loops) and reject degenerate slivers.
- **Instanced prototype immutability:** Evaluating `seam_drift`, `seam_cap`, or `seam_litter` against `instances(...)` must generate world-space outputs without mutating shared prototypes.
- **Lint noise on tucked skirts/caps:** Mark generated deposit meshes with an explicit seam-deposit flag in Phase 2 so `kiln inspect --lint` does not raise false-positive `z_fighting` / `intersecting` warnings.
- **Spec token budgets & leak checking:** Keep new [`src/lang/spec.c3`](file:///var/home/tonis/Documents/c3/kiln/src/lang/spec.c3) documentation terse so `test_spec_topics_progressive_token_budgets` (`test/phase6_test.c3`) continues to pass; run `c3c test --test-noleak` during development and ask the user before running leak-checked `c3c test` per `AGENTS.md`.
