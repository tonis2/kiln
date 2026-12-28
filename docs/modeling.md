# Modeling, Booleans & SDF Sculpting

All polygon modeling in `kiln` runs in double precision (`Vec3d`) and maintains watertight 2-manifold topology with outward CCW winding. All operations work both piped (`mesh | op(...)`) and directly (`op(mesh, ...)`).

## Primitives & Asset Import

| Constructor | Description |
|---|---|
| `box(s)` / `box(w, h, d)` / `box(x=(x0, x1), y=(y0, y1), z=(z0, z1), min=, max=, anchor=)` | Box from size, axis intervals, or corner bounds (`anchor=` aligns `"center"`, `"bottom"`, `"top"`, `"left"`, `"right"`, `"front"`, `"back"`, or a `(ax, ay, az)` tuple) |
| `box_bounds(min_pt, max_pt)` / `box_bounds(bounds_rec)` | Axis-aligned box spanning `min_pt..max_pt` or a record returned by `bounds(...)` |
| `cyl(r, h, segs=24, axis=y, phase=0, anchor=)` | Cylinder aligned along `x`, `y`, or `z` (`phase` start angle in degrees) |
| `cone(r, h)` / `cone(r_bot, r_top, h, segs=24, axis=y, phase=0, anchor=)` | Pointed cone or truncated frustum |
| `sphere(r, segs=24, rings=16)` | UV sphere |
| `icosphere(r, subdiv=2)` | Geodesic icosahedron subdivision sphere |
| `torus(major, minor, major_segs=32, minor_segs=16, axis=y, arc=360, phase=0)` | Full or capped partial-arc torus (`arc < 360` emits watertight end caps; `phase` start angle in degrees) |
| `capsule(r, h, segs=24, rings=8, axis=y)` | Cylinder capped with hemispheres |
| `plane(w, d, segs_x=1, segs_z=1)` | Open quad grid in the XZ plane |
| `heightfield(w=10, d=10, segs_x=32, segs_z=32, amp=1, freq=0.25, octaves=4, seed=0, ridged=false, image="", thickness=0.5, solid=true, diagonal="quad")` | Procedural fBM/ridged or PNG/JPEG/KTX2 height-image terrain (watertight slab when `solid=true`, open sheet when `solid=false`; `segs=` alias; `diagonal="quad\|+x+z\|+x-z"` locks top cell split direction) |
| `trigger_box(w, h=w, d=w)` | Invisible box trigger volume (`collider=BOX`, `trigger=true`, `visual=false`; exports `mesh: -1` with `is_trigger` in `KHR_physics_rigid_bodies`) |
| `arch(r, width, depth, segs=16, arc=180, axis=z)` | Watertight rectangular-section arch ring (inner radius `r`, radial thickness `width`, depth `depth`, springing at `y = 0` for `axis=z`; `arc=360` closes into a ring) |
| `wedge(w, h, d)` | Watertight right-triangular wedge centered at origin (vertical back at `-d/2`, sloping down toward `+d/2`) |
| `prism(r, h, sides=3, axis=y, phase=0)` | Flat-shaded regular `sides`-sided prism aligned along `axis` |
| `gable(span, rise, thick, axis=z)` | Symmetric triangular pitched gable wall/roof prism (base at `y = 0`, ridge at `y = rise`) |
| `beam_between(a, b, w, h=w, extend=0, segs=0)` | Watertight beam connecting 3D points `a` and `b` via an orthonormal frame with grain-aligned metric UVs (rectangular by default; cylindrical when `segs >= 3` or `round=true`) |
| `empty()` | Empty `PolyMesh` identity element: no-ops through transforms, modifiers, and `mat()`, and acts as identity for `merge()`, `add()`, `cut()`, and `intersect()` |
| `load(path, scale=1.0, weld=true, weld_eps=1e-6, center=false, ground=false, groups_as_tags=true, import_materials=true, node="")` | Import `.obj`, `.glb`, or `.gltf` into a `PolyMesh` preserving quads/n-gons, UVs, materials, and OBJ `g`/`o` region tags (`import_mesh` alias) |

> **Eliminating half-height offsets (`anchor=`)**: Use `box(w, h, d, anchor=bottom)` (or `cyl(..., anchor=bottom)`, `cone(..., anchor=bottom)`) to seat the primitive directly on `y = 0` without manual `| move(0, h * 0.5, 0)`. Interval boxes like `box(x=(-1, 1), y=(0, 3), z=(-0.5, 0.5))` and `box_bounds(min_pt, max_pt)` place walls, plinths, and lintels directly by world coordinates.

> **Default metric UVs (`1.0 UV = 1.0 m`)**: Every built-in primitive (`box`, `sphere`, `icosphere`, `cyl`, `cone`, `torus`, `capsule`, `plane`, `arch`, `wedge`, `prism`, `gable`, `beam_between`) and solid builder (`extrude2d`, `lathe`, `loft`, `sweep`, `tube`) emits default metric UVs out of the box, and `merge()` preserves UVs by backfilling metric box UVs on missing sub-meshes instead of dropping `TEXCOORD_0`. See [`materials-and-pbr.md`](materials-and-pbr.md#uv-mapping--mikktspace-tangents) for per-material `world_uv` / `auto_uv`.

> **Polygon start angle (`phase`)**: `cyl` and `cone` place vertex `0` on `+X` when `axis=y` and `phase=0` (rotating CCW around `axis`), so `segs=4` places corners on `±X`/`±Z` as a 45° diamond. Pass `phase=45` to align a 4-sided prism or pyramid cap with an axis-aligned `box`, e.g., `cyl(r, h, segs=4, phase=45)` or `cone(r_bot, 0, h, segs=4, phase=45)` (`phase_deg=` alias).

```python
prop = load("base.glb") | scale(1.2) | bevel(sharp, 0.01)
body = import_mesh("artist_base.obj", scale=1.0, center=true, ground=true) | transfer_tags(humanoid_base())
```

## Transforms & Assembly

| Operation | Description |
|---|---|
| `move(x, y, z)` / `move(x=, y=, z=)` | Translate by `(x, y, z)` meters (keyword form omits zero axes) |
| `rot(rx, ry, rz)` / `rot(x=, y=, z=)` | Intrinsic XYZ Euler rotation in degrees (`Rz * Ry * Rx`). Right-handed signs: `+rx` rotates `+Y → +Z`, `+ry` rotates `+Z → +X`, `+rz` rotates `+X → +Y` |
| `rx(deg)` / `ry(deg)` / `rz(deg)` | Single-axis rotation helpers in degrees (works on meshes, groups, instances, SDFs, and rig nodes) |
| `frame(pos=(0,0,0), rot=(0,0,0), scale=1)` | Construct a reusable local coordinate frame record `{ pos, rot, scale }` |
| `xform(frame=, pos=, rot=, scale=, inverse=false)` | Apply a frame (or explicit TRS) transform, or its inverse when `inverse=true` |
| `xform_point(v, frame=, inverse=false)` / `xform_dir(v, frame=, inverse=false)` | Transform a 3D point (with translation/scale) or direction vector through a `frame` |
| `scale(s)` / `scale(sx, sy, sz)` | Uniform or per-axis scale (negative mirror scales automatically flip triangle winding to preserve outward CCW normals; prefer `mirror(axis=x, keep=false)` or `ry(180)` for reflected parts) |
| `align(axis, min\|center\|max, val=0)` | Snap AABB bound along `x`, `y`, or `z` to `val` |
| `on(base, gap=0)` | Stack `min.y` onto `base.max.y + gap` |
| `against(target, side=front, at=(0,0), embed=0, gap=0, target_faces=)` | Snap mesh or `group` against `target`'s (or `"group/child"` path's) `front`/`back`/`left`/`right`/`top`/`bottom` (or `"±x"`/`"±y"`/`"±z"`) side, optionally restricted to `target_faces=` (e.g. `by_tag("stone")`), with tangent offset `at`, `embed`, and `gap` |
| `ground(y=0)` | Seat `min.y` on `y` (default `y = 0`) |
| `center(x=true, y=false, z=true)` | Center AABB on selected axes |
| `pivot(origin\|center\|base\|(x, y, z))` | Set export origin pivot without shifting world geometry |
| `mirror(axis=x, keep=true, weld=true)` / `sym(...)` | Mirror across an axis plane, optionally keeping original and welding seam vertices (`sym` is a concise alias) |
| `array(n, dx, dy, dz, instanced=false)` / `array(n, step, instanced=false)` | Linear repetition of `n` copies offset by `(dx, dy, dz)` (`instanced=true` emits GPU instances for meshes or groups) |
| `radial(n, r=0, axis=y, instanced=false)` | Circular array of `n` copies at radius `r` around `axis` (`instanced=true` emits GPU instances for meshes or groups) |
| `instances(target, transforms)` | GPU-instance a mesh or `group(...)` across a list/tuple of `(x, y, z)` offsets or `{ pos:, rot:, scale:, color: }` records |
| `instance(target, pos=(0,0,0), rot=(0,0,0), scale=1, color=...)` | Single GPU-instanced placement sharing `target`'s prototype mesh |
| `merge(a, b, ...)` / `a + b` / `assemble { ... }` / `merge { ... }` | Combine meshes or lists of meshes into one `PolyMesh`, preserving/backfilling metric UVs (`empty()` is the identity; `with <ops> { ... }` applies modifiers to the assembled result) |
| `bounds(x)` | Return `{ min, max, center, size }` AABB record for a mesh, group, or instanced set |
| `face_plane(mesh, sel\|tag=)` | Compute fitted `{ normal, offset, center }` plane record for selected or tagged faces |
| `surface_hit(target, origin, dir=, max_dist=0, offset=0)` | Raycast (or nearest-surface query when `dir` is omitted; alias `surface_point`) returning `{ hit, pos, normal, dist }` with outward interpolated `normal` — ideal for seating headlights, lamps, badges, and mounts flush onto curved `loft`/SDF hulls |
| `trim_against(neighbor, side=, faces=, tag=, plane=, embed=0, gap=0, cap=1)` | Slice and cap a mesh flush against a neighbor's face, tagged plane, or explicit `plane=` record |

> **Group propagation**: `mat(...)`, `color(...)`, `tag(...)`/`region(...)`, `add_tag(...)`, `remove_tag(...)`, `uv_project(...)`, `uv_transform(...)`, `uv_jitter(...)`, `trim(...)`, `collider(...)`, `paint_vcolor(...)`, `tint(...)`, `vcolor_jitter(...)`, `vcolor_ao(...)`, `vcolor_grad(...)`, `rx`/`ry`/`rz`, `xform(...)`, and `against(...)` work directly on `group(...)` (and recursively on nested groups), letting you style, UV-project, trim-map, tag, vertex-paint/tint, transform, collide, or wall-snap whole assemblies in one pipe stage.

### GPU Instancing (`EXT_mesh_gpu_instancing`)

Use `instances()`, `instance()`, or `instanced=true` on `array()`/`radial()` to repeat props, foliage, fasteners, wheels, or `group(...)` assemblies without duplicating vertex buffers **or baked texture sets** (one prototype bake shared across every instance):

- **`instances(target, transforms)`** (or `target | instances(transforms)`): Accepts a `MESH` or `GROUP` and a list/tuple of placements. Each placement is either:
  - A `(x, y, z)` translation tuple shorthand, or
  - A `{ pos:, rot:, scale:, color: }` record (aliases: `position`/`t` for `pos`, `rotation`/`r` for `rot`, `s` for `scale`, `tint`/`c` for `color`). `rot` is intrinsic XYZ Euler angles in degrees, `scale` accepts a uniform scalar or `(sx, sy, sz)` 3-tuple, and `color` accepts hex strings or RGB/RGBA tuples in display sRGB (exported as linear RGBA `_COLOR_0`).
- **`instance(target, pos=(0,0,0), rot=(0,0,0), scale=1, color=...)`**: Creates a single instanced placement sharing the same prototype mesh.
- **Opt-in array/radial instancing**: Pass `instanced=true` to `array(n, step, instanced=true)` (or `array(n, dx, dy, dz, instanced=true)`) and `radial(n, r=0, axis=y, instanced=true)` for both meshes and `group(...)` values.
- **`_template` convention**: Name prototype definitions with a leading underscore (`_wall = ...`) so the template is not also emitted as a standalone scene part at the origin, or pipe directly (`wall_bay(...) | ground() | instances([...])`).
- **Supported operations**: Instanced sets support `move`, `rot`, `scale`, `ground`, `extras`, `anim(...)` animations, nesting inside `group(...)` children, `hide`/`show`/`del`, and `.min`, `.max`, `.size`, `.center`, and `.count` property queries. `merge()` rejects instanced sets — use `group(...)` to compose them without flattening.

```python
_post = cyl(0.06, 1.2, segs=12) | ground() | mat(wood)

fence_posts = _post | instances([
  { pos: (0, 0, 0), rot: (0, 5, 0), scale: 1.0, color: "#d9c2a3" },
  { pos: (1.5, 0, 0), rot: (0, -3, 0), scale: (1, 1.05, 1), color: "#c8ae8c" },
  (3.0, 0, 0),
])

corner_post = _post | instance(pos=(4.5, 0, 0), rot=(0, 90, 0))
lamp_ring   = lantern() | radial(6, r=2.4, axis=y, instanced=true)
bay_row     = group(post=_post, cap=box(0.2, 0.05, 0.2) | on(_post)) | array(4, (1.5, 0, 0), instanced=true)
```

## 2D Profiles, Curves & Solid Builders

Curve evaluators return lists of 3-tuples `(x, y, z)` directly consumable by `sweep()` and `deform("curve")`. All solid builders produce watertight meshes with outward CCW winding and default metric UVs (`1.0 UV = 1.0 m`).

**2D → 3D plane mapping (`extrude2d`, `loft`):**

| `axis` | 2D profile `(u, v)` maps to | Extruded / lofted coordinate `h` |
| --- | --- | --- |
| `y` *(default)* | `(x, z)` | `y` |
| `z` | `(x, y)` | `z` |
| `x` | `(z, y)` | `x` |

Tip: when building side-profile parts such as fender flares or wheel arches with `axis=x`, write 2D points as `(z, y)` so arcs sweep forward/back along `Z` and up/down along `Y`.

| Function | Description |
|---|---|
| `bezier(pts, segs=24)` | Arbitrary-degree De Casteljau Bezier curve (`segs + 1` points) |
| `spline(pts, segs=24, closed=false)` | Centripetal Catmull-Rom spline (`segs` points when `closed=true`) |
| `project_curve(target, pts, offset=0.004, smooth=2, closed=false, segs=0)` | Project and smooth a 3D point polyline onto a target mesh or scene part with guaranteed surface clearance (pipeable or direct) |
| `hair_lock(target, root, tip_dir=(0,-1,0.15), len=0.22, width=0.045, thick=0.016, curl=0, flare_out=0.02, taper=0.88, clearance=0.004, segs=10, mirror_x=false)` | Build a scalp-rooted, BVH-collision-aware watertight anime hair blade over `target` tagged `"hair"` |
| `arc2d(r, start, end, segs=16, rx=, ry=, center=(0,0), closed=false)` | 2D circular or elliptical arc polyline `[(x, y), ...]` (angles in degrees) |
| `arch2d(w, h, spring=, segs=12, center_x=0, base_y=0)` | CCW closed arch profile polygon for windows, portals, and `extrude2d` holes |
| `offset2d(pts, delta, closed=true, miter_limit=4)` | Mitered 2D ring or polyline offset (pair with `arc2d` for curved wall footprints) |
| `extrude2d(outer, h0, h1, holes=[], axis=y, wall=0, open=false)` | Extrude 2D polygon + optional holes from `h0` to `h1` (2-arg `extrude2d(outer, height)` uses `0..height`; `wall > 0, open=true` thickens an open polyline into a curved wall) |
| `lathe(profile, segs=32, angle=360, axis=y)` | Revolve 2D `(radius, height)` profile list around `axis` |
| `loft(sections, closed_caps=true, closed_loop=false, axis=y)` | Loft 2D sections `[(h0, pts2d_0), ...]` along `axis`, or 3D rings `[pts3d_0, ...]` (auto-resampled and twist-aligned) |
| `sweep(profile, path, scale_end=1.0, twist=0.0, closed=false)` | Sweep a 2D closed profile along a 3D path using twist-free Bishop frames |
| `tube(sections, segs=8, ...)` | Sweep variable-radius 3D spine stations `[((x,y,z), r_or_rxry), ...]` with `cap="flat\|dome\|point"` |
| `skin_tree(nodes, subdivs=0, limb_segments=1, uv_weight=0.0)` | Build a watertight all-quad branching B-Mesh from skeleton nodes `(pos, r)`, `(name, pos, r)`, or `(name, pos, r, parent[, tag[, roll_deg]])` (`segs=` alias) |

```python
branch = skin_tree([
  ("root", (0.0, 0.0, 0.0), (0.05, 0.04, 0.05)),
  ("mid",  (0.0, 0.25, 0.0), 0.035, "root"),
  ("fork_a", (0.12, 0.45, 0.0), 0.022, "mid", "twig"),
  ("fork_b", (-0.10, 0.42, 0.04), 0.020, "mid", "twig")
], subdivs=1, limb_segments=2)

# Curved arcade wall + wall with an arched cutout (`base_y > 0` keeps hole strictly inside outer polygon)
curved_wall = extrude2d(arc2d(4.0, 0, 120, segs=20), 0, 2.8, wall=0.35, open=true)
arch_facade = extrude2d(
  [(-2.0, 0.0), (2.0, 0.0), (2.0, 3.6), (-2.0, 3.6)],
  -0.2, 0.2,
  holes=[arch2d(1.6, 2.4, segs=12, base_y=0.35)],
  axis=z
)

# Seat a badge or headlamp flush onto a curved hull with surface_hit()
hit = surface_hit(hull, (0.62, 0.65, 3.0), dir=(0, 0, -1), offset=0.01)
lamp = box(0.28, 0.11, 0.04) | move(hit.pos[0], hit.pos[1], hit.pos[2])
```

## Topology & Surface Modifiers

| Operation | Description |
|---|---|
| `extrude(faces, dist)` | Extrude selected faces along face normals (`d=` alias) |
| `inset(faces, amount, depth=0.0)` | Inset selected faces (`amt=` alias; negative `depth` creates a recess) |
| `bevel(edges, width, segs=1)` | Chamfer (`segs=1`) or smooth fillet (`segs>=2`; `w=` alias) |
| `shell(thickness, open=top, open_top=true)` | Hollow a solid into thin walls (`open=face_sel` or `open_top=false`) |
| `solidify(thickness)` | Thicken an open surface (e.g. `plane()`) into a closed solid |
| `bisect(normal=(0, 1, 0), offset=0, clear_inner=false, cap=true, plane=)` | Planar slice with optional watertight cap (pass `plane=` from `face_plane(...)` to reuse a queried plane) |
| `loop_cut(at, dir=(0, 1, 0), cuts=1, slide=0.0, smooth=true, mirror_x=false, faces=all)` | Blender `Ctrl+R` edge-ring loop insertion across quad rings (watertight even across non-quad terminations; `smooth=true` uses Catmull-Rom curvature) |
| `subsurf(levels=1, crease=false, angle=45.0)` | Catmull-Clark subdivision (`crease=true` keeps edges `>= angle` sharp; explicit weights from `crease()` are always honored) |
| `crease(edges=all, weight=1.0, faces=all, boundary_of=...)` | Set explicit Catmull-Clark edge crease weights in `[0, 1]` on matching edges or perimeter edges (`boundary_of(faces)` / `boundary_of=sel`; `weight=0` clears); creases `>= 0.5` also split shading normals on bake/export |
| `subdivide(levels=1)` | Linear midpoint/centroid quad subdivision (`0..4` levels) |
| `cull_contacts([other], [eps=0.002])` | Drop faces 100% covered by flush opposite-facing opaque faces of `other` (mesh, part name, or list) or disconnected internal shells |
| `cull_under(garments, max_depth=0.045, keep_rim=1)` | Strip unseen body skin faces occluded underneath opaque `garments` (mesh, part name, or list) while keeping `keep_rim` overlap rings and capping holes watertight |
| `tag(name, faces=all)` | Assign/replace a semantic face region tag (`region()` alias; clear with `""`) selectable via `by_tag(pattern_or_list)` (`by_region()` alias) |
| `add_tag(name, faces=all)` / `remove_tag(name, faces=all)` | Add or remove a face tag without overwriting existing tags (multi-tags coexist for material + structural anchors; also propagates on `group`) |
| `transfer_tags(source, max_dist=0.0, normalize_bounds=true)` | Spatial nearest-triangle transfer of `RegionId` face tags from `source` mesh or part onto target faces |
| `extract(faces=all, offset=0.006, thickness=0.004, border_smooth=2, flare=0.0, solid=true)` | Extract and solidify a surface-conforming garment/armor shell from selected faces (`region=`/`tag=` shorthand supported) |
| `shrinkwrap(target, offset=0.004, mode="nearest\|normal", faces=all, blend=1.0, feather=0.0, max_dist=0.0, max_angle=0.0, relax=0)` | Conform vertices onto a target mesh or scene part with optional boundary `feather`, `max_dist`/`max_angle` guards against gap snapping, and tangential `relax` passes (`strength=` alias for `blend`) |
| `bake_from(high, distance=0.0, cage_offset=0.0, match_tags=true, maps="normal,ao,curvature")` | Attach a high-poly bake source to a low-poly mesh (piped or `bake_from("part", high)`) for tangent-space normal, AO, curvature, and optional `height` map transfer (`bake_transfer` alias) |
| `smooth(angle=35)` / `flat()` | Set crease-angle smooth shading or flat shading |
| `mat(name, faces=...)` / `color(hex, faces=...)` | Whole-mesh or per-face material assignment (also propagates recursively on `group`) |
| `carve_curve(path, width=2, depth=0, falloff=1.5, flatten=true, target_y=, bank=0)` | Carve or grade a road/channel path into a `heightfield()` or terrain mesh with smooth shoulder `falloff`, optional `flatten`/`target_y`, and `bank` |
| `paint_vcolor(channel="r\|g\|b\|a\|rgba", by="slope\|height\|curve\|noise\|tag\|ao\|constant\|image", blend="replace\|max\|add\|mul", strength=1, invert=false, blur=0, min_deg, max_deg, min_y, max_y, path, width, falloff, curve_3d, freq, octaves, seed, lo, hi, tag, radius, value, color, image, uv_rect, bounds, faces=)` | Paint per-vertex `COLOR_0` weights or linear RGBA colors procedurally or from an image onto meshes or groups (pairs with `overlay(..., mask="vcolor.r\|g\|b\|a")`) |
| `tint(color, strength=1, blend="mul\|replace\|add\|mix", sharp=true, faces=, tag=)` | Apply an sRGB tint in linear space to `TINT`-mode per-vertex `COLOR_0` (splits shared vertices along selection boundaries when `sharp=true`) |
| `vcolor_jitter(val=0.12, hue=0, sat=0, seed=0, by="island\|face\|part", sharp=true, faces=, tag=)` | Deterministic per-island, per-face, or per-part darkening/hue variation in `TINT` mode (uses group-transformed centroids for `by="part"` inside groups) |
| `vcolor_ao(strength=0.45, radius=0.35, blur=1, faces=, tag=)` | Multiply `TINT`-mode vertex colors by baked 2-ring concavity ambient occlusion |
| `vcolor_grad(bottom, top, axis=y, lo=0, hi=1, strength=1, blend="mul", faces=, tag=)` | Axis-aligned linear-space gradient across `TINT`-mode vertex colors (`from=`/`to=` aliases; flows seamlessly across `group(...)` bounds) |
| `uv_project(mode="box\|planar\|cylindrical\|slope", scale=1\|(su,sv), axis=y, rot=0, flip_u=false, flip_v=false, offset=(0,0), faces=, tag=)` | Parametric UV projection; `mode="slope"` keeps `U` horizontal across sloped faces and runs `V` strictly down-slope |
| `uv_transform(scale=1\|(su,sv), offset=(0,0), rot=0, flip_u=false, flip_v=false, pivot=(0,0), center=false, faces=, tag=)` | Transform existing per-corner UVs in place around `pivot` (or active mean UV when `center=true`) |
| `uv_jitter(offset=1\|(du,dv), rot=0, seed=0, rot_step=0, scale=0, flip=false, flip_u=false, flip_v=false, faces=, tag=)` | Deterministically offset (`(1, 0)` keeps horizontal strips safe from V-bleed), rotate (`rot` or snapped `rot_step`), scale (`1±scale`), and flip each connected mesh island's UVs around its UV centroid |
| `trim_sheet(material=none, regions={}, size=(0,0), meters=1, pad_px=0, pad_uv=0, grid=(0,0), units="uv")` / `trim(sheet, "region", faces=, tag=, proj="auto", fit="auto", axis=y, tile=1, rot=0, flip_u=false, flip_v=false, offset=(0,0), align=0.5, align_long_edge=true, apply_mat=true, pad_px=, pad_uv=)` | Declare reusable trim-sheet atlases with `strip(v0, v1, axis="u", pad=-1, pad_px=, pad_uv=, meters=0, px=false)`, `rect(u0, v0, u1, v1, pad=-1, pad_px=, pad_uv=, px=false)`, and `cell(col, row, w=1, h=1, mode="rect", pad=-1, pad_px=, pad_uv=)`, then project/fit faces or groups onto named regions (`proj="column"` maps welded lathe/cylinder staves per vertical column; `fit="square"` preserves 1:1 texel aspect on strips/rects) |

### Trim Sheets & Albedo Vertex Tinting

Declare a sheet once (with pixel `pad` when `size=(w, h)` is set, `units="uv"|"px"`, and optional `grid=(cols, rows)` where `row=0` is at the top V=0), then map faces or groups onto named regions and layer albedo-ready vertex tint/variation/AO:

```python
sheet = trim_sheet(
  load_mat("textures/wood_trim"),
  size=(2048, 2048),
  pad=2,
  meters=2.0,
  grid=(4, 4),
  regions={
    "beam":    strip(0, 256, px=true),
    "molding": strip(0.125, 0.25, axis="u", meters=1.0),
    "panel":   rect(0.0, 0.5, 0.5, 1.0),
    "rivet":   cell(2, 0, w=1, h=1, mode="rect"),
  },
)

crate = box(1.2, 0.8, 0.8)
  | trim(sheet, "panel", faces=sides)
  | trim(sheet, "beam", faces=top + bottom)
  | tint("#e8d4b8", strength=0.85, blend="mul")
  | vcolor_jitter(val=0.12, hue=0.04, by="island", seed=7)
  | vcolor_ao(strength=0.45, radius=0.35, blur=1)
```

### Custom Collider Proxies & Trigger Volumes

Attach physics colliders directly to meshes or groups without duplicating geometry boilerplate:

- `collider(mode, trigger=false, visual=true)` — attach a `none`/`box`/`sphere`/`capsule`/`convex`/`mesh` collider (`visual=false` emits a collision-only node with `mesh: -1`; `trigger=true` flags `"trigger"` in `KHR_physics_rigid_bodies`).
- `collider(proxy_mesh_or_group, mode="convex", trigger=false, visual=true)` (or `proxy=...`) — build the collider from a simplified proxy mesh or `group(...)` while rendering the detailed visual mesh (on a `group(...)`, attaches a single collider directly on the group node instead of duplicating it onto child meshes).
- `trigger_box(w, h=w, d=w)` — shorthand for an invisible box trigger volume (`collider=BOX`, `trigger=true`, `visual=false`).

### Named Face Regions, Compound Selectors & Fitted Garments

Use `tag()` (replace) or `add_tag()` / `remove_tag()` (coexisting multi-tags) with `by_tag()` (accepting exact names, `"a|b*"` wildcards, or lists `["chest", "abdomen"]`) to target materials, subdivision weights, or `extract()` garment shells cleanly onto any character or prop surface. Multi-tags let a face carry both its material tag and a structural anchor tag (e.g. `tag("plaster") | add_tag("east_wall", faces=right)`) for `face_plane(..., tag="east_wall")` and `trim_against(..., tag="east_wall")`. Combine any face selectors with boolean algebra — intersection (`&`, `sel_and`), union (`+`, `sel_or`), difference (`-`, `sel_sub`), and complement (`!` / `not`, `sel_not`), with precedence `!` > `&` > `+`, `-` — and query bounds or landmarks via `region_min(mesh, sel)`, `region_max(mesh, sel)`, `region_size(mesh, sel)`, `region_center(mesh, sel)`, and `region_normal(mesh, sel)` (pipeable or direct; returning `(x, y, z)` tuples):

```python
cuirass = body
  | extract(by_tag(["chest", "abdomen"]), offset=0.006, thickness=0.005, border_smooth=3, flare=0.006)
  | mat(steel)

# Open-front vest by subtracting a center slit box from the chest region
vest = body
  | extract(by_tag("chest") - by_box((-0.05, 0.8, 0.0), (0.05, 1.5, 0.4)), offset=0.010, thickness=0.005, border_smooth=3)

# Right iris landmark via spatial half-space intersection, and right chest flank via normal intersection
right_iris = body | region_center(by_tag("eye_iris") & by_box((0, 0, -1), (1, 3, 1)))
right_flank = body | region_center(by_tag("chest") & right)

hood = sphere(0.22) | shrinkwrap(head, offset=0.004, mode="nearest", blend=0.9)
```

## Deformers

All deformers preserve topology and accept `subdivs=1..4` to linearly subdivide coarse geometry before deforming smoothly.

- Generic form: `deform(kind, ...)`
  - `deform("bend", axis=y, dir=x, angle=90.0, subdivs=0)`
  - `deform("twist", axis=y, angle=90.0, subdivs=0)`
  - `deform("taper", axis=y, factor=0.5, subdivs=0)`
  - `deform("bulge", axis=y, amount=0.25, subdivs=0, origin=)` (optional `origin=(x,y,z)` / `center=` radial scaling origin)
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

- **`other`**: Any watertight mesh expression, `empty()` (identity element), or the string name of an existing scene part (e.g. `cut("bolt")`).
- **`at=`**: Pass `(x, y, z)` to offset a single copy or a list `[(x, y, z), ...]` to batch multiple instances. Disjoint offsets in `add`/`cut` execute in fast batched CSG passes.
- **`merge_coplanar=true`** (default): Re-merges coplanar regions into clean n-gons so downstream `bevel(sharp, ...)` works cleanly.
- **Requirements**: Both operands must be watertight 2-manifold solids. Open surfaces (such as `plane()`) fail cleanly and roll back transactionally.

```python
flange = box(1.5, 0.22, 1.5)
  | bevel(vertical, 0.22, segs=3)
  | cut(cyl(0.24, 1.0))
  | cut(cyl(0.085, 0.8), at=[(cosd(i * 60) * 0.56, 0, sind(i * 60) * 0.56) for i in range(6)])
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

### Extraction, Voxel Remeshing & QEM Decimation

```python
sdf_mesh(res=48, voxel_size=0, iso=0, project=2, angle=60)   # aliases: to_mesh, sculpt

voxel_remesh(
  voxel_size=0,
  resolution=48,
  smooth_iters=2,
  project_iters=2,
  mirror_x=false,
  iso_offset=0,
  smooth_angle=60,
  material=0
)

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

`voxel_remesh` converts any closed or overlapping polygon meshes (for example merged spheres, capsules, or armor components) into a single watertight, uniform-density manifold mesh (`mirror_x=true` enforces X symmetry; aliases `voxel`, `res`, `smooth`, `project`, `mirror`, `iso`, `angle`, `mat`).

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

## Parametric 3D Anatomical Bases

`kiln` provides built-in all-quad, watertight 2-manifold anatomical bases with concentric facial edge loops, integrated 3D eyeballs, articulated 5-finger hands, UV priority weights (`3.5` on faces), and tagged regions ready for per-tag shaders and `extract()` garments:

| Constructor | Tagged Regions & Key Sliders |
|---|---|
| `head_base(scale=1, style="realistic\|stylized\|anime", head_w=1, head_h=1, head_d=1, anime=0, jaw_w=1, chin=0, chin_taper=0, cheekbones=0, brow=0.35, eye_size=1, eye_height=1, iris_size=1, eye_spacing=1, eye_tilt=2, eye_depth=0, eye_y=0, nose_y=0, mouth_y=0, nose_len=1, nose_w=1, nose_bridge=0, lip_fullness=1, mouth_w=1, ear_style="human\|pointed\|goblin", ear_scale=1, cranium=1, neck_thick=1, include_eyes=true, subdivs=1)` | Tags: `"face"`, `"brows"`, `"nose"`, `"lips"`, `"eyelids"`, `"ears"`, `"scalp"`, `"neck"`, plus optional 3D eyeball shells `"eye_sclera"`, `"eye_iris"`, `"eye_pupil"` |
| `hand_base(scale=1, side="right\|left"\|1\|-1, curl=0.22, spread=0.15, thumb_curl=0.18, finger_len=1, thick=1, subdivs=1)` | Tags: `"wrist"`, `"palm"`, `"thumb"`, `"index"`, `"middle"`, `"ring"`, `"pinky"` |
| `humanoid_base(height=1.80, archetype="adult\|teen\|jrpg\|chibi\|heroic\|brute", build=0, heavy=0, feminine=0, head_scale=1, shoulder_w=0.42, waist_w=0.28, hip_w=0.32, limb_thick=1, torso_len=1, leg_len=1, arm_len=1, neck_len=1, spine_arch=0.35, hand_scale=1, foot_scale=1, wrist_thick=1, ankle_thick=1, hip_spacing=1, shoulder_slope=0, muscle_tone=0.35, pose="apose\|tpose\|relaxed", hand_curl=0.22, hand_spread=0.15, thumb_curl=0.18, subdivs=1, ...head kwargs)` | Single seamless body welded to head and 5-finger hands, grounded at `y = 0` (`muscle_tone=0.0` gives neutral smooth clay, or use `smooth_base` from `std/anatomy.kiln`); body tags `"chest"`, `"abdomen"`, `"pelvis"`, `"upper_arm"`, `"forearm"`, `"thigh"`, `"shin"`, `"foot"` plus all head & hand tags |

## Organic Silhouette, Limb Profiling, FFD & Sculpt Brushes

Refine organic meshes, anatomical proportions, or 2D height maps directly in mesh vertices while preserving watertight 2-manifold topology and region tags:

| Operator | Description |
|---|---|
| `silhouette([faces], curve, axis=y, mode="scale\|target", faces=all, feather=0.04, subdivs=0)` | Overshoot-free monotonic Hermite silhouette shaping along `axis` with knots `(t, w)`, `(t, (w1, w2[, shift2]))`, or `(t, w1, w2[, shift1], shift2)` (`mode="target"` sets exact meter spans) |
| `limb_profile([faces], curve, faces=all, mirror_x=true, feather=0.04, subdivs=0, mode="scale\|target")` | Pose-invariant limb cross-section & bow shaping along local proximal-to-distal centerlines with knots `(t, r)`, `(t, (r_up, r_fwd))`, or `(t, r_up, r_fwd[, bow_up], bow_fwd)` (`mode="target"` sets exact meter diameters) |
| `fit_silhouette([faces], front, side="", feather=0.04, subdivs=0, pin_ends=false, faces=all)` | Fit a mesh region's X/Z cross-section silhouette directly to orthographic front (and optional side) turnaround PNG/JPEG/KTX2 images (`pin_ends=true` pins `t=0`/`t=1` seams when `faces != all`) |
| `trace_turnaround(front, side="", strength=1.0, smooth=2)` | Trace an entire body mesh (torso, limbs, stance, neck, head) smoothly to front (and optional side) turnaround images while keeping 3D eyeball sockets undistorted |
| `shape_ring(at, scale=(1, 1), shift=(0, 0, 0), axis="auto", radius=0.10, smooth=2, mirror_x=false, faces=all)` | Proportional geodesic ring scaler/shifter (`O`-key style) around `at` along PCA `axis="auto"` or `x`/`y`/`z`/`(dx,dy,dz)`, with Taubin smoothing and optional `mirror_x` |
| `ffd(grid=(3, 3, 3), edits=[], faces=all, mirror_x=false, feather=0.05, subdivs=0)` | Bernstein Bezier free-form deformation cage over `faces` (`edits` as `[((ix, iy, iz), (dx, dy, dz)), ...]` or `[(ix, iy, iz, dx, dy, dz), ...]`) |
| `displace_proj(path, pos=(0,0,0), dir=(0,0,1), up=(0,1,0), size=(0.2,0.2), depth=0.02, reach=0.2, mid=0.5, blur=1, normal_falloff=0.30, border_fade=0.12, mode="dir\|normal", mirror_x=false, layer=0, subdivs=0, faces=all)` | Orthographically project a 2D grayscale/alpha PNG/JPEG/KTX2 height map onto mesh vertices (`mid` = neutral height, `normal_falloff` prevents side-cliff stretching, `border_fade` feathers edges); shares exact projection coordinates with `decal_proj` |
| `sculpt_grab(at, delta, radius=0.08, mirror_x=false, subdivs=0, faces=all)` | Smooth falloff pull/push brush centered at `at` shifted by `delta` |
| `sculpt_inflate(at, amount=0.01, radius=0.06, mirror_x=false, subdivs=0, faces=all)` | Push or pinch vertices locally along area-weighted surface normals |
| `sculpt_crease(path, depth=0.005, radius=0.015, pinch=0.4, mirror_x=false, subdivs=0, faces=all)` | Carve a pinched groove or cloth/hair fold along a 3D `spline(...)` / `bezier(...)` polyline |
| `sculpt_smooth(at=(0,0,0), radius=0, strength=0.5, iters=3, mirror_x=false, faces=all)` | Volume-preserving Taubin smoothing (`radius <= 0` smooths globally across `faces`) |
| `sculpt_brush(kind="clay\|flatten\|pinch\|draw\|scrape\|crease", at, amount=0.01, radius=0.1, dir=(0,0,0), falloff="smooth\|linear\|sharp\|spherical", mirror_x=false, subdivs=0, faces=all)` | Unified single-point sculpt brush: fits a local plane for `clay`/`flatten`/`scrape`, pinches for `pinch`, draws along normals for `draw`, or carves/pinches ridges for `crease` |
| `sculpt_stroke(kind, points, amount=0.01, radius=0.05, taper=0.20, spacing=0, falloff="smooth", mirror_x=false, smooth_curve=true, smooth_post=0, faces=all)` | Continuous brush stroke swept along a 3D `points` polyline or `project_curve(...)` output with endpoint `taper` and Catmull-Rom curve smoothing |
| `mesh_filter(kind="smooth\|relax\|inflate\|sharpen\|flatten", strength=0.35, iters=3, faces=all, feather=0.02, mirror_x=false)` | Region-masked global/local mesh filter with metric `feather` transition and optional X symmetry |

## Inspection Previews & Debug Camera

- `--channel clay` (or `"matcap"`): neutral sculpted clay shading with geometric cavity and key/rim lighting (skips texture baking unless shaders or `bake_from` require it).
- `--view ring` (`"turntable"`): 2×4 8-angle 360° turntable sheet (`iso`, `front`, `right`, `back`, `left` presets also work).
- `--focus <part|tag|x,y,z[:r]>`, `--cam-yaw`, `--cam-pitch`, `--cam-zoom`, `--cam-dist`, `--cam-pos`, `--cam-target`, `--ortho`/`--persp`, `--fov`: model-agnostic camera framing in CLI (`kiln eval/export/bake`) and MCP (`eval`, `export`).

```python
armor = body
  | extract(by_tag("chest|abdomen"), offset=0.006, thickness=0.005, border_smooth=3)
  | displace_proj("crest_depth.png", pos=(0, 1.30, 0.14), size=(0.20, 0.20), depth=0.015, mode="normal", subdivs=2)
  | sculpt_crease(spline([(0.05, 1.02, 0.11), (0.04, 1.12, 0.12)], segs=8), depth=0.003, radius=0.02, mirror_x=true)
```
