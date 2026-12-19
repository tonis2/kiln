# `.kiln` Language Reference

`.kiln` is a concise, pipe-oriented 3D modeling and procedural PBR shading language designed for both humans and AI agents. Every evaluation runs transactionally: a syntax or runtime error rolls back scene geometry, variables, macros, and compiled shaders atomically.

## Coordinate Conventions

- **Coordinate system**: Right-handed **Y-up** (`+Y` up, `+Z` forward, `+X` right), matching glTF 2.0 and `three.c3` directly.
- **Units**: `1.0` = `1 meter`.
- **Angles**: Degrees everywhere (`rot`, `bevel`, `by_normal`, `bend`, `twist`, `lathe`, `smooth`). Use `rad(deg)` / `deg(rad)` for trigonometric functions (`sin`, `cos`, `tan` take radians).
- **Precision**: All mesh modeling runs in double precision (`double`), preserving watertight outward CCW winding; baking, previewing, and `.glb` export convert to 32-bit floats.

## Statements

Statements terminate at a newline or `;`. Comments start with `#` and run to end of line.

```python
# Bind a variable or named visible scene part (leading '_' keeps a mesh temporary/hidden)
width = 1.2
_helper = box(width, 0.4, 0.8)
body = _helper | bevel(all, 0.03, segs=2) | ground()

# Define a PBR material (flat, Tex-Pipe, or node graph block with optional animation)
material steel = preset("brushed_steel", wear=0.5)
material water {
  pbr(color="#1a5c8a", rough=0.15, tileable=true)
} | anim(scroll_uv(speed=(0, -0.35), duration=2.0))

# Define reusable target-free animations (expression or keyframe block) and attach via `| anim(...)`
anim rotor_spin = spin(axis=z, rpm=10)
anim door_open { duration = 0.7; loop = false; ease = in_out; rot = [(0.0, (0, 0, 0)), (0.7, (0, 95, 0))] }
clip("idle")
blades = box(2.0, 0.2, 0.1) | anim(rotor_spin, pivot=center)
clip("") # clear default clip so subsequent attachments use each `anim` name

# Define a reusable parametric macro (`axis` / `*_axis` params forward bare `x`/`y`/`z`/`-y` or strings)
def post(r=0.06, h=1.0, axis=y) = cyl(r, h, segs=16, axis=axis) | ground()

# Import macros, materials, and animations from std/ or a relative .kiln file
import "std/hardware.kiln"

# Standalone scene commands
clip("idle", duration=2.0, loop=true)
del("tmp_part")
checkpoint("v1")
rollback("v1")
undo()
```

See [`animations.md`](animations.md) for all animation presets, hierarchical `group(...)` rigs, and `clip(...)` details.

### `def` Macros & `axis` Forwarding

- Define parametric macros with `def name(args...) = expr` or a scoped block `def name(args...) { ... }` ending in a result expression (or `out = ...`).
- Parameters named `axis` or ending in `_axis` automatically accept both bare identifiers (`axis=x`, `axis=y`, `axis=z`, `axis=-y`) and strings (`"x"`, `"y"`, `"z"`), including as parameter defaults (e.g., `def gear_cyl(r, h, axis=y) = cyl(r, h, axis=axis)`).

### `import` Resolution

- `import "std/<name>.kiln"` searches (in order): the `KILN_STD_DIR` environment variable, `./std`, up to 4 parent directories from the current script directory (`base_dir`), up to 4 parent directories from CWD, and relative to the `kiln` executable directory (`<exe_dir>/std`, `<exe_dir>/../share/kiln/std`, and up to 4 parent directories from `<exe_dir>`), so `import "std/..."` works from any working directory. `..` segments are rejected.
- Relative imports resolve from the current script directory (or CWD). When running with `--root DIR`, non-`std/` imports cannot contain `..` or escape the sandbox root.
- Cyclic imports are detected and rejected cleanly.

## Pipe Chains & Multiline Continuation

The pipe operator `|` passes the left-hand value as the implicit first argument to the right-hand operation. At top level and inside `{ ... }` blocks, `|`, `?`, `:`, and binary `+` continue an expression across newlines, blank lines, and `#` comments — both when placed at the start of the next line and when followed by a newline. Newlines are also ignored freely inside `(...)`, `[...]`, and record literals `{...}`. A leading `-` on a new line starts a separate statement (unary negation), not binary subtraction.

```python
crate = box(1.2, 0.6, 0.8)
  | bevel(all, 0.04, segs=2)
  | inset(top, 0.06, depth=-0.025)
  | ground()
  | mat(steel)

def make_parts(nc) {
  v = (nc > 1)
    ? box(1.0)
    : cyl(0.5, 1.0)
  parts = [v]
    + [sphere(0.25) | move(0, 1.0, 0)]
  parts | merge()
}
```

## Literals, Tuples, Lists, Records & Comprehensions

| Kind | Syntax | Notes |
|---|---|---|
| Numbers | `42`, `0.08`, `.5`, `1e-3`, `2.5E+2` | IEEE-754 `double` |
| Booleans | `true`, `false` | |
| Strings | `"text"`, `'text'` | Escapes: `\"`, `\'`, `\\`, `\n`, `\t`, `\r` |
| Tuples | `(a, b)`, `(a, b, c)`, `(a,)`, `()` | `(a)` is grouping; 1-tuple needs trailing comma |
| Lists | `[a, b, c]`, `[]` | Concatenatable with `+`, indexable with `xs[i]` |
| Records | `{ key: value, ... }`, `{}` | Key-value maps; supports multi-line entries and trailing commas |
| Comprehensions | `[expr for x in iter]`, `[expr for x in a if c1 for y in b if c2]` | Iterate over lists/tuples/`range(...)`; chain multiple `for`/`if` clauses (flat order) |

```python
latches = [latch() | move(x, 0.58, 0.41) for x in [-0.38, 0.38]] | merge()
posts   = [post() | move(x, 0, 0) for x in range(-2, 3) if x != 0] | merge()
rivets  = [rivet() | move(x, y, 0.3) for x in [-0.3, 0.3] for y in [0.1, 0.3]] | merge()
bolts   = [(cos(rad(i * 60)) * 0.56, 0, sin(rad(i * 60)) * 0.56) for i in range(6)]
```

### Records & Block Disambiguation

Record literals use `{ key: value, ... }` (or `{}` for an empty record), allow multi-line layouts and trailing commas, and support both dot (`r.pos`) and string-key bracket (`r["pos"]`) field access:

```python
empty_rec = {}
placement = {
  pos: (0.64, 0, 0),
  rot: (0, 90, 0),
  scale: (1, 1.2, 1),
  color: "#ffccaa",
}
p = placement.pos
c = placement["color"]
```

`{ ... }` is shared with scoped expression blocks (`{ a = 1; a * 2 }`): `{}` and `{ key: ... }` (where the opening `{` is immediately followed by `key:`) parse as record literals, while `{ ... }` without a leading `key:` parses as an expression block.

### Property Access

- **Tuples**: `.x`/`.r`, `.y`/`.g`, `.z`/`.b`, `.w`/`.a`
- **Records**: `.field` and `["field"]` (e.g., `r.pos`, `r["pos"]`)
- **Meshes & Instanced Sets**: `.min`, `.max`, `.size`, `.center` (each returns a 3-tuple `(x, y, z)`); instanced sets also expose `.count`
- **Materials**: `.metallic`, `.roughness`, `.alpha`, `.emissive_strength`, `.double_sided`

```python
ribs = [
  box(0.07, 0.035, 0.78) | move(x, lid.max.y + 0.0175, 0)
  for x in [-0.42, -0.14, 0.14, 0.42]
] | merge()
```

## Expressions, Precedence & Keywords

Operator precedence from lowest to highest:

1. Ternary: `cond ? then_expr : else_expr` (right-associative; `?` and `:` continue across newlines)
2. Pipe: `a | b` (left-associative; `|` continues across newlines)
3. Logical OR: `||`, `or`
4. Logical AND: `&&`, `and`
5. Equality: `==`, `!=`
6. Comparison: `<`, `<=`, `>`, `>=`
7. Additive: `+`, `-` (`+` continues across newlines; leading `-` on a new line is unary)
8. Multiplicative: `*`, `/`, `%`
9. Unary: `-`, `!`, `not`
10. Postfix: `f(a, k=v)`, `xs[i]`, `obj.field`

**Keywords (11)**: `def`, `material`, `import`, `for`, `in`, `if`, `true`, `false`, `and`, `or`, `not`. (`anim` is contextual at statement start for `anim <name> = ...` / `anim <name> { ... }`, so `anim(...)` and parameter names remain usable.)

### Built-in Math & Helpers

| Function | Description |
|---|---|
| `abs(x)`, `sqrt(x)`, `pow(a, b)` | Magnitude, square root, exponentiation |
| `sin(r)`, `cos(r)`, `tan(r)`, `asin(x)`, `acos(x)`, `atan(x)`, `atan2(y, x)` | Trigonometry (radians) |
| `rad(d)`, `deg(r)` | Degree/radian conversion |
| `floor(x)`, `ceil(x)`, `round(x)` | Rounding |
| `min(a, b)`, `max(a, b)`, `clamp(x, lo, hi)` | Clamping and bounds |
| `lerp(a, b, t)` / `mix(a, b, t)` | Linear interpolation |
| `step(edge, x)`, `smoothstep(e0, e1, x)` | Threshold and Hermite interpolation |
| `rand(...)` | Deterministic pseudo-random number |
| `rand_range(lo, hi[, seed])` | Deterministic pseudo-random number in `[lo, hi]` |
| `pick(items[, seed])` | Deterministically pick one element from a non-empty list or tuple |
| `range(stop)` / `range(start, stop[, step])` | Integer sequence list for comprehensions |
| `len(xs)` | Length of a list, tuple, or string |

## Selectors

Selectors accept bare identifiers, strings, or constructor calls in native Y-up coordinates.

### Face Selectors (`extrude`, `inset`, `shell open=`, `mat`/`color faces=`)

| Selector | Matches |
|---|---|
| `all` | Every face |
| `top` / `bottom` | `+Y` / `-Y` facing (`dot(n, axis) > 0.7`) |
| `front` / `back` | `+Z` / `-Z` facing |
| `right` / `left` | `+X` / `-X` facing |
| `sides` | Non-top, non-bottom faces (`|n.y| <= 0.7`) |
| `by_normal((nx, ny, nz), angle=30)` | Faces within `angle` degrees of the given normal (also accepts `nx, ny, nz`) |
| `by_box((minx, miny, minz), (maxx, maxy, maxz))` | Faces whose centroid lies inside the world-space AABB |
| `by_mat(mat_or_name)` | Faces currently assigned the given material or material name |
| `by_tag(pattern_or_list)` | Faces matching a `tag()` / `region()` name, `"a\|b*"` wildcard, or list (`by_region` alias) |

Face selectors combine with boolean algebra (`!` / `not` > `&` > `+`, `-`; aliases `sel_not`, `sel_and`, `sel_or`, `sel_sub`), e.g. `by_tag("chest") - by_box((-0.05, 0.8, 0), (0.05, 1.5, 0.4))`.

### Edge Selectors (`bevel`)

| Selector | Matches |
|---|---|
| `all` | Every manifold edge |
| `vertical` / `horizontal` | `|dy| / len > 0.7` or `< 0.3` |
| `top_rim` / `bottom_rim` | Edges bordering `top` or `bottom` faces |
| `outer_rim` | Boundary edges plus convex sharp edges (`>= 30°`) |
| `sharp` / `"sharp:45"` / `sharp(deg=30)` | Interior edges with dihedral angle `>= deg` |
| `boundary` | Open boundary edges (1 incident face) |

## Declarative Rig Nodes (Lights, Cameras & Sockets)

Scene scripts can declare engine-ready lights, cameras, and empty attachment sockets top-level or inside `group(...)`. All rig nodes export directly to glTF 2.0 (`KHR_lights_punctual`, `cameras`, and empty nodes with `mesh: -1` plus `extras`):

| Constructor / Op | Description |
|---|---|
| `point_light(color, intensity=10, range=0, pos=(0,0,0))` | Punctual point light (`color` in display sRGB, exported linear) |
| `spot_light(color, intensity=20, range=0, inner=25, outer=45, pos, target, dir, up=(0,1,0))` | Punctual spot light (`inner`/`outer` cone angles in degrees, `0 <= inner <= outer <= 90`) |
| `dir_light(color, intensity=3, dir=(0,-1,0), target, pos, up=(0,1,0))` | Punctual directional light aligned along `dir` or toward `target` |
| `camera(fov=55, near=0.1, far=0, aspect=0, pos=(0,0,0), target, up=(0,1,0))` | Perspective camera (`fov` vertical degrees in `(0, 180)`, `-Z` points toward `target`) |
| `socket(pos, rot, scale=1)` / `marker(pos, rot, scale=1)` | Empty attachment node (`mesh: -1`) preserving TRS and custom `extras` |
| `look_at(target, up=(0, 1, 0))` | Orient a light, camera, or socket so its local `-Z` faces `target` |

Rig nodes accept `move`, `rot`, `scale` (sockets only), `extras`, `anim`, `hide`/`show`, and `del`.

```python
sun = dir_light(color="#fff4e0", intensity=4.0, dir=(0.4, -1.0, -0.5))
hero_cam = camera(fov=50, pos=(0, 1.8, 6.0), target=(0, 1.2, 0))
spawn = socket(pos=(0, 0, 2.0), rot=(0, 180, 0)) | extras(kind="spawn", id=1)
lamp_rig = group(
  bulb = point_light(color="#ffaa55", intensity=12, range=6, pos=(0, 2.2, 0)),
  hook = marker(pos=(0, 2.5, 0)) | extras(kind="mount")
) | move(4.0, 0, 0)
```

## Checkpoints, Undo & Transactional Safety

- Every `eval()` call saves an undo snapshot before executing and rolls back completely if any statement fails.
- `checkpoint("tag")` snapshots the entire evaluator state (scene parts, variables, macros, materials, compiled Tex-Pipe shaders).
- `rollback("tag")` restores a named checkpoint (pushing pre-rollback state onto the undo stack).
- `undo()` reverts the last `eval` or `rollback`.
- `del("part_name")` removes a part from the scene.

## CLI Rig & Watch Flags

- `--camera <name>`: Render preview frames from a named scene `camera(...)` (resolves world pose through parent `group(...)` transforms) in CLI `eval`/`export`/`bake` and MCP `eval`/`export`.
- `--watch` / `--watch-ms <N>`: Re-run CLI `build`/`export`/`bake` automatically whenever the entry script or any imported `.kiln` file changes.
