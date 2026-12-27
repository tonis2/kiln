# kiln — SVG / BendSketch Freeform Surface Plan

## Status
- **Proposed / Future Work** (not yet implemented).
- **Reference paper:** Changjian Li, Hao Pan, Yang Liu, Xin Tong, Alla Sheffer, and Wenping Wang, *"BendSketch: Modeling Freeform Surfaces Through 2D Sketching"*, ACM Trans. Graph. (SIGGRAPH 2017), 36(4), Article 125 (local copy: [`bendsketch.pdf`](file:///run/media/tonis/extra/documents/bendsketch.pdf)).
- **No AI / ML required:** BendSketch is 100% classical computational geometry, differential geometry, and sparse linear optimization. Everything can be implemented in pure C3 (`0.8.6+`), matching kiln's zero-external-C++-dependency philosophy.

**Goal:** Enable authoring stylized organic and freeform curved meshes (leaves, seashells, pillows/cushions, curved shields, embossed stone/wood architectural reliefs, pottery, armor plates, drapery panels, stylized birds/fish) by sketching color-coded 2D vector strokes in an `.svg` file (or passing 2D curves in `.kiln`) and rebuilding live with `kiln --watch`.

---

## Scope & Design Decisions

- **Single-view patch + mirror / solidify first:** Covers ~70% of BendSketch's shapes (open curved patches, mirror-symmetric closed shells, solidified relief plates). Defer Sec. 4 interactive multi-view 3D wireframe registration unless a concrete use case warrants it later.
- **Explicit-first stroke typing, optional auto-convexity:** Support explicit stroke tags (`boundary`, `contour`, `convex`, `concave`, `ridge`, `valley`, `sharp`, `flat`) from SVG layers/classes/colors or `.kiln` tuples. Keep Sec. 3.2.2 automatic convex/concave graph labeling as an opt-in (`auto_label=true`) when unlabeled bending strokes are provided.
- **Kiln conventions:** Right-handed Y-up (`1.0 = 1m`), `Vec3d` double-precision solver, persistent owning structs storing `Allocator` with `init(Allocator)` / `free()`, scratch allocations in `@pool()` / `tmem`, `<* *>` contracts on public APIs, `excuse` + `T?` errors, and clean `PolyMesh` output (planar UVs, smooth normals, watertight 2-manifold when `mirror=true` or `thickness > 0`).
- **Live authoring loop:** Register loaded `.svg` paths in `Evaluator.imported_files` so `kiln export --watch` and `kiln build --watch` reload automatically on save from Inkscape, Figma, or a companion browser canvas.

---

## Phased Implementation Roadmap

### Phase 1. Reusable Sparse Direct Linear Solver (`src/math/sparse.c3`)
- **Why needed:** BendSketch's shape-operator energy $E_{\text{match}}(z)$ differentiates triangle gradients (discrete Hessian), producing a 4th-order (biharmonic-like) SPD linear system combined with high boundary penalty weights ($\omega_0 \sim 10^6$). Matrix-free Jacobi-PCG (as used for LSCM in [`src/mesh/uv.c3`](file:///var/home/tonis/Documents/c3/kiln/src/mesh/uv.c3)) converges too slowly for this conditioning; a direct sparse Cholesky / `LDL^T` solver is required.
- **Deliverables:**
  - Triplet-to-CSC/CSR symmetric sparse matrix builder.
  - Fill-reducing ordering (Reverse Cuthill-McKee or AMD).
  - Symbolic + numeric simplicial `LDL^T` factorization.
  - Fast repeated back-substitution reusing the cached factorization when only RHS constraints change (e.g., $E_\lambda$ across joint iterations).
- **Bonus reuse across kiln:** Laplacian/biharmonic deformation, ARAP, smooth hole-filling, and faster LSCM UV unwrapping.
- **Files:** `src/math/sparse.c3`, `test/sparse_solver_test.c3`.

### Phase 2. 2D Polygon Constrained Delaunay Refinement (`src/mesh/delaunay2d.c3`)
- Build on kiln's existing exact 2D predicates (`kmath::orient2d`, `kmath::incircle2d` in [`src/math/predicates.c3`](file:///var/home/tonis/Documents/c3/kiln/src/math/predicates.c3)) and CDT infrastructure ([`src/mesh/cdt2d.c3`](file:///var/home/tonis/Documents/c3/kiln/src/mesh/cdt2d.c3)).
- Accept an arbitrary closed 2D boundary polygon plus interior constrained polylines (`sharp` features).
- Resample the boundary using a local feature size approximation, construct the initial CDT, and run Ruppert Delaunay refinement (angle bound `~25°–28°`, max edge/area budget, capped vertex/triangle count; default `~1,500–3,000` tris for fast `~0.2–0.8s` pure-C3 solves).
- **Files:** `src/mesh/delaunay2d.c3` (sharing helpers with [`src/mesh/cdt2d.c3`](file:///var/home/tonis/Documents/c3/kiln/src/mesh/cdt2d.c3)), `test/delaunay2d_test.c3`.

### Phase 3. BendSketch Curvature-Field & Height-Field Solver (`src/mesh/bendsketch.c3`)
- **Stroke parsing & optional convexity disambiguation (Sec. 3.2):**
  - Uniformly resample and smooth input 2D polylines.
  - Split bending strokes at 2D inflection points (`k(t)` sign change) into simple strokes.
  - When `auto_label=true`, build the local parallel/sequential correlation graph ($\alpha_0 = \alpha_2 = 15^\circ$, $\alpha_1 = 20^\circ$, $d = D/30$, neighbor threshold $< D/10$, convex prior `0.4 / 0.6`, Eq. 1) while honoring user-pinned stroke signs.
  - Expand `ridge` / `valley` strokes into short orthogonal convex/concave bending ticks spaced at `D/10` (length `D/10`).
- **Curvature direction field (Sec. 3.4 & Appendix Eqs. 9–12):**
  - Solve the PolyVector harmonic non-orthogonal 4-direction field using complex variables $a = u^2 + v^2$, $b = u^2 v^2$ ($\omega_c = 10^3$, $\omega_o = 10^{-5}$).
  - Recover branch-consistent $(u, v)$ directions across triangles.
  - Run 5 linear BendField refinement iterations minimizing $\int \|\nabla_u v\|^2 + \|\nabla_v u\|^2\,d\sigma$.
- **Joint curvature magnitude & surface optimization (Sec. 3.5–3.6 & Appendix Eqs. 2, 4, 6–8):**
  - Initialize stroke curvatures to $\pm \mu$ ($\mu = 1$), diffuse $(\lambda_u, \lambda_v)$ by solving $E_\lambda$ ($\beta = 0.01$, factored once), and perform 1 initial $E_{\text{match}}$ solve to escape the flat trivial solution.
  - Run 5 joint iterations:
    1. Lift bending strokes onto the current height field $z(x,y)$, split into segments of length `D/30`, project each neighborhood onto the normal section plane $(T, N)$, and fit a circle via 3-variable Gauss-Newton ($\mu_{\text{reg}} = 2 \times 10^{-5}$) to estimate signed curvature $\pm 1/r$.
    2. Re-solve $E_\lambda$ via back-substitution using the updated stroke constraints.
    3. Freeze triangle normals so the first fundamental form $G$ is fixed and the discrete Hessian $H$ is linear in $z$, then solve $E_{\text{match}} + E_{\text{bdry}} + E_{\text{cntr}} + E_{\text{flat}} + E_{\text{fea}}$.
  - Handle boundary triangles (`< 3` edge neighbors) with a least-squares / weak-regularization fallback instead of the exact 3-neighbor $3\times 3$ Hessian stencil in Eq. 8.
  - Additional stroke energies: `E_bdry` ($\omega_0 \in [0.1, 10^6]$, $\omega_1 = 1$), `E_cntr` (2:1 interpolation `2 N_v + N_bdry`), `E_flat` ($\omega = 10^3$), and `E_fea` (prescribed isotropic gradient jump $s e_{ij}^\perp$).
- **Mesh assembly:**
  - Lift the refined 2D mesh into right-handed Y-up `PolyMesh` space on the requested plane (`xy`, `xz`, `yz`) with planar `[0, 1]^2` UVs.
  - Support open single patch, `mirror=true` (symmetric half welded across the drawing plane into a watertight 2-manifold shell), and `thickness > 0` (solidified plate).
- **Files:** `src/mesh/bendsketch.c3`, `test/bendsketch_test.c3` (include ground-truth 1/8-torus or dome accuracy test targeting `< 2%` bounding-box diagonal max error, mirror watertightness, and zero leaks).

### Phase 4. Minimal SVG Stroke Importer (`src/io/svg_import.c3`)
- Zero-dependency SVG parser supporting:
  - `<path>` commands `M/m/L/l/H/h/V/v/C/c/S/s/Q/q/T/t/Z/z` with adaptive cubic/quadratic Bezier flattening.
  - `<polyline>`, `<polygon>`, `<circle>`, `<ellipse>`.
  - Nested `<g transform="...">` (`translate`, `scale`, `rotate`, `matrix`).
  - `viewBox` normalization to meters.
- Resolve file paths through [`src/io/sandbox_path.c3`](file:///var/home/tonis/Documents/c3/kiln/src/io/sandbox_path.c3) and register them in `Evaluator.imported_files` for `--watch` hot-reload.
- **Stroke classification convention** (checked by `id` / group layer name / `data-kind` attribute first, with default stroke color fallback):

  | Stroke kind | Default color | Meaning |
  |---|---|---|
  | `boundary` | `#000000` | Closed outer patch outline |
  | `contour` | `#444444` | Boundary with silhouette normal constraint |
  | `convex` | `#e03131` | Red bending stroke (positive curvature) |
  | `concave` | `#1971c2` | Blue bending stroke (negative curvature) |
  | `auto` | `#868e96` | Unlabeled bending stroke for auto-disambiguation |
  | `ridge` | `#2f9e44` | Green ridge curve |
  | `valley` | `#7048e8` | Purple valley curve |
  | `sharp` | `#f08c00` | Orange sharp feature crease |
  | `flat` | `#0c8599` | Teal zero-bending developable stroke |

- Optional `data-scale` attribute (or relative `stroke-width` multiplier) for per-stroke curvature scaling (Sec. 3.5, Fig. 12).
- **Files:** `src/io/svg_import.c3`, `test/svg_import_test.c3`.

### Phase 5. DSL Integration, Companion Sketchpad & Examples
- **DSL constructor (`src/lang/eval_prims.c3`):**
  - SVG mode:
    `bend_patch(svg_path, width=1.0, depth=1.0, mirror=false, thickness=0.0, boundary_stiffness=1e6, max_tris=2500, plane="xy"|"xz"|"yz", auto_label=false)`
  - Programmatic overload:
    `bend_patch(boundary=curve, strokes=[...], ...)` accepting explicit `(curve, kind, scale=1.0)` tuples.
- **Docs & spec:** Update [`src/lang/spec.c3`](file:///var/home/tonis/Documents/c3/kiln/src/lang/spec.c3) (staying within `test/phase6_test.c3` progressive token budgets: `< 3500` bytes / `< 450` words per topic, `< 24000` total) and [`docs/modeling.md`](file:///var/home/tonis/Documents/c3/kiln/docs/modeling.md).
- **Optional browser sketchpad:** Single-file, zero-dependency `tools/svg_draw.html` allowing users to load a reference image underlay, pick color-coded stroke types, draw/undo strokes, and export `.svg` directly for `kiln --watch`.
- **Showcase examples:** `examples/bendsketch_leaf.kiln`, `examples/bendsketch_shield.kiln`, `examples/bendsketch_pillow.kiln`.

---

## Known Risks & Pitfalls

- **Bas-relief depth ambiguity:** Expose top-level `depth` (uniform curvature-field scale) and per-stroke `scale` so users can tune relief height without redrawing strokes.
- **PolyVector direction pairing:** Recovering $(u, v)$ from $(a, b)$ has 4-way sign/swap symmetry; propagate consistent pairing across adjacent dual edges / spanning trees before BendField iterations to avoid artificial seams.
- **Boundary-triangle Hessian stencil:** Interior triangles have 3 edge neighbors (exact $3\times 3$ system), whereas boundary triangles only have 1–2; regularize or fall back cleanly so boundary geometry does not explode.
- **Sparse solver fill-in & memory:** Use RCM/AMD fill-reducing ordering and cap default triangle count (`~2,500`) so `LDL^T` stays fast and memory-bounded in `tmem`/allocator memory; verify with leak checking (`c3c test`, after asking the user per `AGENTS.md`).
- **SVG coordinate Y-flip:** SVG `+Y` points down while kiln is right-handed `+Y` up; flip Y during import and re-verify CCW boundary winding before running CDT.
- **`kiln spec` token budgets:** Keep the new `src/lang/spec.c3` entry terse so `test_spec_topics_progressive_token_budgets` continues to pass.
