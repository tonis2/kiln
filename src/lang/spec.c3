<*
 Progressive, token-efficient `.kiln` language documentation for AI agents.

 Agents request only the topic they need (`core`, `modeling`, `materials`,
 `expressions`, `mcp`) rather than loading the entire reference up front.
*>
module kiln::lang;

const String SPEC_CORE =
`# .kiln Core Reference
Conventions: right-handed Y-up (+Y up, +Z forward, +X right), 1.0 = 1 meter, angles in degrees.

## Statements
  name = expr                       # bind variable or named scene part
  material name = expr              # define PBR material
  def fn_name(a, b=1.0) = expr      # reusable parametric helper
  expr                              # standalone call or expression
Statements end at newline or ';'. Comments start with '#'.

## Pipe Chains
  part = box(1.0, 0.6, 0.8)
    | bevel(0.02, segments=2)
    | move(0, 0.3, 0)
    | mat(wood)
Leading '|' on the next line continues a pipe chain (comments/blank lines allowed).
Newlines are ignored freely inside (...) and [...].

## Lists & Comprehensions
  latches = [latch() | move(x, 0.58, 0.41) for x in [-0.38, 0.38]]
  posts   = [post() | move(x, 0, 0) for x in range(-2, 3) if x != 0]

Topics: core (default), modeling, materials, expressions, mcp.`;

const String SPEC_MODELING =
`# .kiln Modeling Reference
All geometry runs in double precision and preserves watertight outward CCW winding.

## Primitives
  box(w, h, d)                      # centered box of width X, height Y, depth Z
  cyl(r, h, segs=24)                # cylinder along Y
  cone(r_bot, r_top, h, segs=24)    # frustum/cone along Y
  sphere(r, segs=24)                # UV/ico sphere
  torus(major, minor, segs=24)      # ring in XZ plane
  plane(w, d)                       # flat quad in XZ plane

## Transforms (pipe-friendly)
  move(x, y, z)                     # translate in meters
  rot(rx, ry, rz)                   # intrinsic XYZ Euler rotation in degrees
  scale(s) / scale(sx, sy, sz)      # uniform or per-axis scale (mirrors keep CCW winding)
  mirror(axis="x")                  # mirror across axis plane
  ground() / center()               # rest bottom on Y=0 or center at origin

## Mesh Operations & Assembly
  bevel(amount, segments=1)         # chamfer/round sharp edges
  inset(amount)                     # inset selected faces
  extrude(dist)                     # extrude profile or selected faces
  subdivide(levels=1)               # Catmull-Clark / quad subdivision
  smooth(angle=35) / flat()         # crease-angle smooth or flat normals
  union(a, b) / merge(a, b, ...)    # combine parts or lists of parts
  diff(a, b) / intersect(a, b)      # CSG boolean subtract / intersect
  mat(name)                         # assign named material to mesh`;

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

## Material Modifiers
  color("#rrggbb")                  # hex (#rgb, #rrggbb, #rrggbbaa) or color(r, g, b[, a])
  metallic(m)                       # [0, 1] dielectric (0) to bare metal (1)
  roughness(r)                      # [0, 1] mirror (0) to matte (1)
  emissive(hex_or_rgb, strength=1)  # HDR emission when strength > 1
  double_sided(true)                # disable backface culling in glTF

## Assignment
  mesh | mat(iron)                  # assign material to all faces of mesh`;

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
1. Discover progressively: call spec("core"), then only load "modeling", "materials",
   or "expressions" as needed.
2. Build iteratively: evaluate .kiln scripts or incremental statements; failed runs
   roll back the scene atomically without corrupting prior state.
3. Verify geometry: inspect part bounds (min/max/size), triangle counts, and mesh
   invariants (watertight, consistent winding, zero non-manifold edges).
4. Visually check: render multi-angle preview views to confirm silhouette, alignment,
   and proportions before finishing.
5. Checkpoint & export: snapshot before risky edits and export final assets to .glb
   (Y-up meters, PBR materials, clean normals).`;

const String SPEC_UNKNOWN =
`Unknown spec topic. Valid topics: core (default), modeling, materials, expressions, mcp.`;

<*
 Return concise `.kiln` reference documentation for a progressive disclosure topic.

 @param [in] topic : "Topic name ('', 'core', 'modeling', 'materials', 'expressions', 'mcp')"

 @return "Static reference text (borrowed; do not free)"
*>
fn String get_spec(String topic = "")
{
	switch (topic.trim())
	{
		case "":
		case "core":        return SPEC_CORE;
		case "modeling":    return SPEC_MODELING;
		case "materials":   return SPEC_MATERIALS;
		case "expressions": return SPEC_EXPRESSIONS;
		case "mcp":         return SPEC_MCP;
		default:            return SPEC_UNKNOWN;
	}
}
