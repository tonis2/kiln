<*
 Progressive, token-efficient `.kiln` language documentation for AI agents.

 Agents request only the topic they need (`core`, `modeling`, `selectors`, `curves`,
 `deform`, `materials`, `expressions`, `mcp`) rather than loading the entire reference up front.
*>
module kiln::lang;

const String SPEC_CORE =
`# .kiln Core Reference
Conventions: right-handed Y-up (+Y up, +Z forward, +X right), 1.0 = 1 meter, angles in degrees.

## Statements
  name = expr                       # bind variable or named scene part (_name stays temporary)
  material name = expr              # define PBR material
  def fn_name(a, b=1.0) = expr      # reusable parametric helper
  expr                              # standalone call or command (del, checkpoint, rollback, undo)
Statements end at newline or ';'. Comments start with '#'.

## Pipe Chains
  crate = box(1.0, 0.6, 0.8)
    | bevel(all, 0.03, segs=2)
    | inset(top, 0.06, depth=-0.03)
    | ground()
    | mat(wood)
Leading '|' on the next line continues a pipe chain (comments/blank lines allowed).
Newlines are ignored freely inside (...) and [...].

## Lists & Comprehensions
  latches = [latch() | move(x, 0.58, 0.41) for x in [-0.38, 0.38]] | merge()
  posts   = [post() | move(x, 0, 0) for x in range(-2, 3) if x != 0]

Topics: core (default), modeling, selectors, curves, deform, materials, expressions, mcp.`;

const String SPEC_MODELING =
`# .kiln Modeling Reference
All geometry runs in double precision and preserves watertight outward CCW winding.

## Primitives & Import
  box(s) / box(w, h, d)                       # centered cube or box (X, Y, Z)
  cyl(r, h, segs=24, axis=y)                  # cylinder along axis
  cone(r, h) / cone(r_bot, r_top, h, segs=24, axis=y)
  sphere(r, segs=24, rings=16)                # UV sphere
  icosphere(r, subdiv=2)                      # geodesic sphere
  torus(major, minor, major_segs=32, minor_segs=16, axis=y)
  capsule(r, h, segs=24, rings=8, axis=y)     # cylinder with hemisphere caps
  plane(w, d, segs_x=1, segs_z=1)             # open quad grid in XZ plane
  load(path, weld=true, node="")              # import .glb/.gltf mesh + PBR materials

## Transforms & Assembly (pipeable or direct)
  move(x, y, z) / rot(rx, ry, rz)             # translate (m) / intrinsic XYZ Euler (deg)
  scale(s) / scale(sx, sy, sz)                # uniform or per-axis scale (mirrors keep CCW)
  align(axis, min|center|max, val=0)          # snap AABB bound along x/y/z
  on(base, gap=0)                             # stack min.y onto base.max.y + gap
  ground(y=0) / center(x=true, y=false, z=true) / pivot(origin|center|base|(x,y,z))
  mirror(axis=x, keep=true, weld=true)        # mirror across axis plane
  array(n, dx, dy, dz) / radial(n, r=0, axis=y)
  merge(a, b, ...)                            # combine meshes or lists of meshes

## Topology & Surface Modifiers (pipeable or direct)
  extrude(faces, dist)                        # extrude selected faces along normals (d= alias)
  inset(faces, amount, depth=0.0)             # inset selected faces (amt= alias; depth<0 recesses)
  bevel(edges, width, segs=1)                 # chamfer (segs=1) or fillet (segs>=2; w= alias)
  shell(thickness, open=top, open_top=true)   # hollow solid; open=face_sel or open_top=false
  solidify(thickness)                         # thicken open surface without removing faces
  bisect(normal=(0,1,0), offset=0, clear_inner=false, cap=true)  # planar cut + cap
  subsurf(levels=1, crease=false, angle=45)   # Catmull-Clark subdivision
  subdivide(levels=1)                         # linear quad subdivision
  smooth(angle=35) / flat()                   # crease-angle smooth or flat shading
  mat(name, faces=...) / color(hex, faces=...)# whole-mesh or per-face material assignment

See also: selectors, curves, deform, materials.`;

const String SPEC_SELECTORS =
`# .kiln Selectors Reference
Selectors work as bare identifiers, strings, or constructor calls in native Y-up coordinates.

## Face Selectors (extrude, inset, shell open=, mat/color faces=)
  all                                         # every face
  top / bottom                                # +Y / -Y facing (dot > 0.7)
  front / back                                # +Z / -Z facing
  right / left                                # +X / -X facing
  sides                                       # non-top, non-bottom faces (|n.y| <= 0.7)
  by_normal((nx, ny, nz), angle=30)           # faces within angle deg of normal (or nx, ny, nz)
  by_box((minx, miny, minz), (maxx, maxy, maxz)) # faces whose centroid lies inside AABB
  by_mat(mat_or_name)                         # faces currently assigned a material or name

## Edge Selectors (bevel)
  all                                         # every manifold edge
  vertical / horizontal                       # |dy|/len > 0.7 or < 0.3
  top_rim / bottom_rim                        # edges bordering top or bottom faces
  outer_rim                                   # boundary + convex sharp edges (>= 30 deg)
  sharp / "sharp:45" / sharp(deg=30)          # interior edges with dihedral >= deg
  boundary                                    # open boundary edges (1 incident face)

## Per-Face Material Assignment
  chassis | mat(glass, faces=front) | mat(trim, faces=by_box((-1,0,-1), (1,0.2,1)))
  body | color("#ff4422", faces=by_normal((0, 1, 0), angle=20))`;

const String SPEC_CURVES =
`# .kiln Curves & 2D/3D Builders Reference
Curve evaluators return a list of 3-tuples (x, y, z) usable directly in sweep() or deform("curve").

## Curve Sampling
  bezier(pts, segs=24)                        # arbitrary-degree De Casteljau Bezier (segs+1 pts)
  spline(pts, segs=24, closed=false)          # centripetal Catmull-Rom spline (segs pts if closed)

## Solid Builders (all watertight with automatic outward CCW winding)
  extrude2d(outer, h0, h1, holes=[], axis=y)  # extrude 2D polygon + holes from h0 to h1
  extrude2d(outer, height, holes=[], axis=y)  # 2-arg height shorthand (h0=0, h1=height)
  lathe(profile, segs=32, angle=360, axis=y)  # revolve 2D (radius, height) list around axis
  loft(sections, closed_caps=true, closed_loop=false, axis=y)
    # 2D form: sections = [(h0, pts2d_0), (h1, pts2d_1), ...] lifted along axis
    # 3D form: sections = [pts3d_ring_0, pts3d_ring_1, ...] (auto-resampled & twist-aligned)
  sweep(profile, path, scale_end=1.0, twist=0.0, closed=false)
    # sweep 2D profile along 3D path using twist-free Bishop frames

## External Asset Import
  load(path, weld=true, node="")              # load .glb/.gltf into PolyMesh; pipe into any op
  prop = load("base.glb") | scale(1.2) | bevel(sharp, 0.01)`;

const String SPEC_DEFORM =
`# .kiln Subdivision & Deformers Reference
All deformers are pipeable (mesh | op(...)) or direct (op(mesh, ...)) and preserve topology.
Pass subdivs=1..4 to linearly subdivide coarse meshes before deforming smoothly.

## Subdivision
  subsurf(levels=1, crease=false, angle=45.0) # Catmull-Clark (crease=true preserves >= angle)
  subdivide(levels=1)                         # linear midpoint/centroid quad subdivision (0..4)

## Generic deform(kind, ...)
  deform("bend",     axis=y, dir=x, angle=90.0, subdivs=0)
  deform("twist",    axis=y, angle=90.0, subdivs=0)
  deform("taper",    axis=y, factor=0.5, subdivs=0)
  deform("bulge",    axis=y, amount=0.25, subdivs=0)
  deform("lattice",  corners=[8 3-tuples], subdivs=0) # ix | (iy << 1) | (iz << 2)
  deform("curve",    path=[3-tuples], axis=y, subdivs=0)
  deform("displace", amplitude=0.05, scale=2.0, octaves=3, seed=0, subdivs=0) # amp= alias

## Direct Pipe Aliases
  bend(axis=y, dir=x, angle=90.0, subdivs=0)
  twist(axis=y, angle=90.0, subdivs=0)
  taper(axis=y, factor=0.5, subdivs=0)
  bulge(axis=y, amount=0.25, subdivs=0)
  displace(amplitude=0.05, scale=2.0, octaves=3, seed=0, subdivs=0)`;

const String SPEC_MATERIALS =
`# .kiln Materials Reference
Materials use glTF 2.0 PBR metallic-roughness. Colors are authored in sRGB and
converted to linear light on preview/export. Slot 0 is always "default" grey.

## Definition Syntax
  material dark_wood = color("#6b4423") | roughness(0.75)
  material iron = color("#3a3a3a")
    | metallic(0.85)
    | roughness(0.35)
  material lamp = color("#fff4d6")
    | emissive("#ffcc66", strength=3.0)
  material steel = preset("brushed_steel", roughness=0.25)

## Material Modifiers
  color("#rrggbb")                  # hex (#rgb, #rrggbb, #rrggbbaa) or color(r, g, b[, a])
  pbr(color, rough, metal, ...)     # full PBR constructor
  metallic(m) / metal(m)            # [0, 1] dielectric (0) to bare metal (1)
  roughness(r) / rough(r)           # [0, 1] mirror (0) to matte (1)
  alpha(a)                          # [0, 1] opacity
  emissive(hex_or_rgb, strength=1)  # HDR emission when strength > 1
  double_sided(true)                # disable backface culling in glTF

## Assignment
  mesh | mat(iron)                  # assign material to all faces of mesh
  mesh | mat(glass, faces=front)    # assign material only to selected faces
  mesh | color("#cc3322", faces=top)# inline color on selected faces`;

const String SPEC_EXPRESSIONS =
`# .kiln Expressions & Grammar
## Literals & Collections
  Numbers: 42, 0.08, .5, 1e-3, 2.5E+2
  Bools:   true, false
  Strings: "text", 'text' (escapes: \", \', \\, \n, \t, \r)
  Tuples:  (a, b), (a, b, c), (a,) for 1-tuple, () for empty; (a) is grouping
  Lists:   [a, b, c], []
  Comps:   [expr for x in iter] or [expr for x in iter if cond]

## Precedence (lowest to highest)
  1. Ternary:        cond ? then_expr : else_expr   (right-assoc)
  2. Pipe:           a | b                          (left-assoc, multi-line '|')
  3. Logical OR:     ||, or
  4. Logical AND:    &&, and
  5. Equality:       ==, !=
  6. Comparison:     <, <=, >, >=
  7. Additive:       +, -
  8. Multiplicative: *, /, %
  9. Unary:          -, !, not
 10. Postfix:        f(a, k=v), xs[i], obj.field    (e.g. body.max.y, body.size)

## Keywords (10)
  def, material, for, in, if, true, false, and, or, not`;

const String SPEC_MCP =
`# .kiln MCP Agent Workflow
1. Discover progressively: call spec("core"), then load "modeling", "selectors",
   "curves", "deform", "materials", or "expressions" only as needed.
2. Build iteratively: evaluate .kiln scripts or incremental statements; failed runs
   roll back the scene atomically without corrupting prior state.
3. Verify geometry: inspect part bounds (min/max/size), triangle counts, and mesh
   invariants (watertight, consistent winding, zero non-manifold edges).
4. Visually check: render multi-angle preview views to confirm silhouette, alignment,
   and proportions before finishing.
5. Checkpoint & export: snapshot before risky edits and export final assets to .glb
   (Y-up meters, PBR materials, clean normals).`;

const String SPEC_UNKNOWN =
`Unknown spec topic. Valid topics: core (default), modeling, selectors, curves, deform, materials, expressions, mcp.`;

<*
 Return concise `.kiln` reference documentation for a progressive disclosure topic.

 @param [in] topic : "Topic name ('', 'core', 'modeling', 'selectors', 'curves', 'deform', 'materials', 'expressions', 'mcp')"

 @return "Static reference text (borrowed; do not free)"
*>
fn String get_spec(String topic = "")
{
	switch (topic.trim())
	{
		case "":
		case "core":        return SPEC_CORE;
		case "modeling":    return SPEC_MODELING;
		case "selectors":   return SPEC_SELECTORS;
		case "curves":      return SPEC_CURVES;
		case "deform":      return SPEC_DEFORM;
		case "materials":   return SPEC_MATERIALS;
		case "expressions": return SPEC_EXPRESSIONS;
		case "mcp":         return SPEC_MCP;
		default:            return SPEC_UNKNOWN;
	}
}
