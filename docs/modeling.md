# Modeling, Booleans & SDF Sculpting

All polygon modeling in `kiln` runs in double precision (`Vec3d`) and maintains watertight 2-manifold topology with outward CCW winding. All operations work both piped (`mesh | op(...)`) and directly (`op(mesh, ...)`).

## Primitives & Asset Import

| Constructor | Description |
|---|---|
| `box(s)` / `box(w, h, d)` | Centered cube or box (`X`, `Y`, `Z` dimensions in meters) |
| `cyl(r, h, segs=24, axis=y)` | Cylinder aligned along `x`, `y`, or `z` |
| `cone(r, h)` / `cone(r_bot, r_top, h, segs=24, axis=y)` | Pointed cone or truncated frustum |
| `sphere(r, segs=24, rings=16)` | UV sphere |
| `icosphere(r, subdiv=2)` | Geodesic icosahedron subdivision sphere |
| `torus(major, minor, major_segs=32, minor_segs=16, axis=y)` | Torus ring |
| `capsule(r, h, segs=24, rings=8, axis=y)` | Cylinder capped with hemispheres |
| `plane(w, d, segs_x=1, segs_z=1)` | Open quad grid in the XZ plane |
| `load(path, weld=true, node="")` | Import `.glb`/`.gltf` mesh + PBR materials into a `PolyMesh` |

```python
prop = load("base.glb") | scale(1.2) | bevel(sharp, 0.01)
```

## Transforms & Assembly

| Operation | Description |
|---|---|
| `move(x, y, z)` | Translate by `(x, y, z)` meters |
| `rot(rx, ry, rz)` | Intrinsic XYZ Euler rotation in degrees |
| `scale(s)` / `scale(sx, sy, sz)` | Uniform or per-axis scale (negative mirror scales automatically preserve CCW winding) |
| `align(axis, min\|center\|max, val=0)` | Snap AABB bound along `x`, `y`, or `z` to `val` |
| `on(base, gap=0)` | Stack `min.y` onto `base.max.y + gap` |
| `ground(y=0)` | Seat `min.y` on `y` (default `y = 0`) |
| `center(x=true, y=false, z=true)` | Center AABB on selected axes |
| `pivot(origin\|center\|base\|(x, y, z))` | Set export origin pivot without shifting world geometry |
| `mirror(axis=x, keep=true, weld=true)` | Mirror across an axis plane, optionally keeping original and welding seam vertices |
| `array(n, dx, dy, dz)` | Linear repetition of `n` copies offset by `(dx, dy, dz)` |
| `radial(n, r=0, axis=y)` | Circular array of `n` copies at radius `r` around `axis` |
| `merge(a, b, ...)` | Combine meshes or lists of meshes into one `PolyMesh` |

## 2D Profiles, Curves & Solid Builders

Curve evaluators return lists of 3-tuples `(x, y, z)` directly consumable by `sweep()` and `deform("curve")`. All solid builders produce watertight meshes with outward CCW winding.

| Function | Description |
|---|---|
| `bezier(pts, segs=24)` | Arbitrary-degree De Casteljau Bezier curve (`segs + 1` points) |
| `spline(pts, segs=24, closed=false)` | Centripetal Catmull-Rom spline (`segs` points when `closed=true`) |
| `extrude2d(outer, h0, h1, holes=[], axis=y)` | Extrude 2D polygon + optional holes from `h0` to `h1` (2-arg `extrude2d(outer, height)` uses `0..height`) |
| `lathe(profile, segs=32, angle=360, axis=y)` | Revolve 2D `(radius, height)` profile list around `axis` |
| `loft(sections, closed_caps=true, closed_loop=false, axis=y)` | Loft 2D sections `[(h0, pts2d_0), ...]` along `axis`, or 3D rings `[pts3d_0, ...]` (auto-resampled and twist-aligned) |
| `sweep(profile, path, scale_end=1.0, twist=0.0, closed=false)` | Sweep a 2D closed profile along a 3D path using twist-free Bishop frames |

## Topology & Surface Modifiers

| Operation | Description |
|---|---|
| `extrude(faces, dist)` | Extrude selected faces along face normals (`d=` alias) |
| `inset(faces, amount, depth=0.0)` | Inset selected faces (`amt=` alias; negative `depth` creates a recess) |
| `bevel(edges, width, segs=1)` | Chamfer (`segs=1`) or smooth fillet (`segs>=2`; `w=` alias) |
| `shell(thickness, open=top, open_top=true)` | Hollow a solid into thin walls (`open=face_sel` or `open_top=false`) |
| `solidify(thickness)` | Thicken an open surface (e.g. `plane()`) into a closed solid |
| `bisect(normal=(0, 1, 0), offset=0, clear_inner=false, cap=true)` | Planar slice with optional watertight cap |
| `subsurf(levels=1, crease=false, angle=45.0)` | Catmull-Clark subdivision (`crease=true` keeps edges `>= angle` sharp) |
| `subdivide(levels=1)` | Linear midpoint/centroid quad subdivision (`0..4` levels) |
| `cull_contacts([other], [eps=0.002])` | Drop faces 100% covered by flush opposite-facing opaque faces of `other` (mesh, part name, or list) or disconnected internal shells |
| `smooth(angle=35)` / `flat()` | Set crease-angle smooth shading or flat shading |
| `mat(name, faces=...)` / `color(hex, faces=...)` | Whole-mesh or per-face material assignment |

## Deformers

All deformers preserve topology and accept `subdivs=1..4` to linearly subdivide coarse geometry before deforming smoothly.

- Generic form: `deform(kind, ...)`
  - `deform("bend", axis=y, dir=x, angle=90.0, subdivs=0)`
  - `deform("twist", axis=y, angle=90.0, subdivs=0)`
  - `deform("taper", axis=y, factor=0.5, subdivs=0)`
  - `deform("bulge", axis=y, amount=0.25, subdivs=0)`
  - `deform("lattice", corners=[8 3-tuples], subdivs=0)` (corner index `ix | (iy << 1) | (iz << 2)`)
  - `deform("curve", path=[3-tuples], axis=y, subdivs=0)`
  - `deform("displace", amplitude=0.05, scale=2.0, octaves=3, seed=0, subdivs=0)` (`amp=` alias)
- Direct pipe aliases: `bend(...)`, `twist(...)`, `taper(...)`, `bulge(...)`, `displace(...)`.

## Exact-Predicate Manifold CSG Booleans

Booleans use adaptive exact geometric predicates and constrained Delaunay retriangulation to preserve watertight 2-manifold topology, outward CCW winding, and per-face material IDs.

| Operator | Aliases | Effect |
|---|---|---|
| `add(other, at=..., merge_coplanar=true)` | `union` | Boolean union (`A ∪ B`) |
| `cut(other, at=..., merge_coplanar=true)` | `subtract`, `diff` | Boolean difference (`A \ B`) |
| `intersect(other, at=..., merge_coplanar=true)` | `common` | Boolean intersection (`A ∩ B`) |
| `simplify_coplanar(tol=0.5)` | `merge_coplanar` | Merge coplanar same-material faces into clean n-gons (`tol` in degrees) |

- **`other`**: Any watertight mesh expression or the string name of an existing scene part (e.g. `cut("bolt")`).
- **`at=`**: Pass `(x, y, z)` to offset a single copy or a list `[(x, y, z), ...]` to batch multiple instances. Disjoint offsets in `add`/`cut` execute in fast batched CSG passes.
- **`merge_coplanar=true`** (default): Re-merges coplanar regions into clean n-gons so downstream `bevel(sharp, ...)` works cleanly.
- **Requirements**: Both operands must be watertight 2-manifold solids. Open surfaces (such as `plane()`) fail cleanly and roll back transactionally.

```python
flange = box(1.5, 0.22, 1.5)
  | bevel(vertical, 0.22, segs=3)
  | cut(cyl(0.24, 1.0))
  | cut(cyl(0.085, 0.8), at=[(cos(rad(i * 60)) * 0.56, 0, sin(rad(i * 60)) * 0.56) for i in range(6)])
  | ground()
```

## SDF Organic Sculpting

Build smooth organic forms as analytic signed-distance graphs, extract watertight 2-manifold meshes via Marching Tetrahedra (`sdf_mesh`), and simplify to exact game budgets with QEM `decimate`.

### SDF Primitives

- `sdf_sphere(r=0.5)`
- `sdf_box(s)` / `sdf_box(w, h, d)`
- `sdf_round_box(s, r=0.05)` / `sdf_round_box(w, h, d, r=0.05)`
- `sdf_capsule(r=0.25, h=1.0)` (vertical Y-up) or `sdf_capsule(a, b, r=0.25)` (3D segment from `a` to `b`)
- `sdf_torus(major=0.5, minor=0.15)`
- `sdf_ellipsoid(rx, ry, rz)` (semi-axis radii or 3-tuple)
- `sdf_cone(r, h)` / `sdf_cone(r_bot, r_top, h)`
- `sdf_cyl(r=0.5, h=1.0)`
- `sdf_plane(normal=(0, 1, 0), offset=0)` (half-space; combine with `intersect` or `ssub`)

### SDF Combinators & Modifiers

- **Smooth combinators**: `smin(other, k=0.1, at=...)` (`sdf_union`), `ssub(other, k=0.1, at=...)` (`sdf_sub`), `smax(other, k=0.1, at=...)` (`sdf_intersect`). Standard `add`/`cut`/`intersect` also work on SDFs with sharp `k=0.0` by default. `at=` accepts `(x, y, z)` or a list of offsets.
- **Modifiers**: `move(x, y, z)`, `rot(rx, ry, rz)`, `scale(s | sx, sy, sz)`, `mirror(axis=x)`, `shell(thickness)` / `sdf_shell(thickness)`, `sdf_round(radius)`, `sdf_displace(amp=0.05, freq=3.0, octaves=3, seed=0, ridged=false)` (alias `displace`).

### Extraction & QEM Decimation

```python
sdf_mesh(res=48, voxel_size=0, iso=0, project=2, angle=60)   # aliases: to_mesh, sculpt

decimate(
  ratio=0.5,
  target_tris=0,
  max_error=0,
  preserve_boundary=true,
  preserve_uv=true,
  preserve_materials=true,
  angle=35
)
```

Positional shorthand on `decimate`: a value in `(0, 1]` sets `ratio` (e.g. `decimate(0.3)`), while an integer `> 1` sets `target_tris` (e.g. `decimate(1200)`).

```python
boulder = sdf_ellipsoid(0.6, 0.45, 0.5)
  | smin(sdf_sphere(0.35), k=0.14, at=(0.35, 0.15, 0.1))
  | sdf_displace(amp=0.06, freq=3.5, octaves=4, seed=7, ridged=true)
  | ssub(sdf_plane((0, 1, 0), -0.35), k=0.06)
  | sdf_mesh(res=56)
  | decimate(target_tris=900)
  | ground()
```
