# Scene & Prop Animations

`kiln` provides a single unified, declarative animation system that mirrors `material` / `| mat(...)` and works across individual meshes, hierarchical `group(...)` rigs, and procedural PBR materials.

Only **three** surface concepts exist in `.kiln`:
1. **`anim <name> = ...` / `anim <name> { ... }`** — define a reusable, target-free `AnimDef`.
2. **`target | anim(...)`** — attach an animation to a mesh, group, or material.
3. **`clip(name, ...)`** — optional scene-level default clip directive.

For UV-mapped VFX shells, `time`-driven procedural flipbooks, and spell examples, see [`vfx-pipeline.md`](vfx-pipeline.md). For ready-to-use motion helpers (`anim_windmill`, `anim_door_swing`, `anim_pickup_bob`, etc.), see [`std/anim.kiln`](std-library.md#stdanimkiln-9-macros).

---

## 1. Defining Animations (`anim`)

`anim` is a contextual statement keyword (`anim <ident> = <expr>` or `anim <ident> { ... }`), so `anim(...)` in pipe/call position and parameter names named `anim` remain valid.

```python
# 1. One-liner node and material presets
anim rotor_spin  = spin(axis=z, rpm=10)
anim earth_orbit = orbit(radius=6.0, duration=16.0)
anim torch_glow  = pulse_emissive(min=2.0, max=5.5, duration=1.2)
anim water_flow  = scroll_uv(speed=(0.0, -0.35), duration=2.0)

# 2. Compose non-overlapping tracks with `+` or `combine(...)`
anim coin_idle = spin(axis=y, duration=2.0) + bob(amp=0.15, axis=y, duration=2.0)
anim fire_flow = scroll_uv(delta=(0, -1), duration=1.2) + pulse_emissive(min=2.0, max=5.5, duration=1.2)

# 3. Declarative multi-track keyframe block (supports local vars, math & comprehensions)
anim door_open {
  duration = 0.8
  loop = false
  ease = in_out
  rot = [(0.0, (0, 0, 0)), (0.8, (0, 95, 0))]
}

anim bounce {
  h = 0.8
  duration = 1.0
  pos = [(i / 16.0, (0, abs(sin(i / 16.0 * pi)) * h, 0)) for i in range(17)]
}

# 4. Functional keyframe builder (usable inside expressions or `def` macros)
anim chest_open = keyframe(
  duration=0.7, loop=false, ease="in_out",
  rot=[(0.0, (0, 0, 0)), (0.7, (-110, 0, 0))],
  pos=[(0.0, (0, 0, 0)), (0.35, (0, 0.04, 0)), (0.7, (0, 0, 0))]
)
```

Inside declarative `anim name { ... }` blocks:
- Supported settings are `duration` (`dur`), `loop`, `ease`, `interp`, and `space`. `ease`, `interp`, and `space` accept either strings (`"in_out"`) or bare identifiers (`in_out`).
- Track fields are `pos`, `rot`, `scale`, `uv_offset`, `uv_scale`, `uv_rot`, `color`, `alpha`, `emissive`, and `emissive_color` (each a list of `(time, value)` pairs with `time >= 0`).
- Alternatively, a block may end in an `AnimDef` expression (and optionally chain `| combine(...)`).

---

## 2. Preset & Builder Reference

Every preset returns a first-class, target-free `AnimDef` value:

| Category | Signature & Defaults | Tracks & Behavior |
|---|---|---|
| **Node** | `spin(axis=y, duration=2.0, rpm=0.0, deg=360.0, loop=true, ease="linear", interp=...)` | `NODE_ROTATION` (`dur=`, `angle=` aliases). `rpm != 0` sets `duration = 60 / abs(rpm)` (negative `rpm`/`deg` reverses). Subdivides `<= 90°` linear or `<= 45°` cubic steps with hemisphere-aligned quaternions. |
| **Node** | `orbit(radius=1.0, duration=6.0, axis=y, rx=0.0, rz=0.0, deg=360.0, tilt=0.0, face_tangent=false, loop=true, interp="cubic", steps=0)` | `NODE_TRANSLATION` (+ `NODE_ROTATION` when `face_tangent=true`; `r=`, `dur=`, `angle=` aliases). Circular (`radius`) or elliptical (`rx`, `rz`) `CUBICSPLINE` path with analytic tangents. |
| **Node** | `bob(amp=0.2, axis=y, duration=2.0, symmetric=true, loop=true, ease="smooth", interp="cubic")` | `NODE_TRANSLATION` (`amplitude=`, `dur=` aliases). Smooth oscillation (`0 -> +amp -> 0 -> -amp -> 0`, or `0 -> +amp -> 0` when `symmetric=false`). |
| **Node** | `sway(angle=15.0, axis=z, duration=3.0, loop=true, ease="smooth", interp="cubic")` | `NODE_ROTATION` (`deg=`, `amp=`, `dur=` aliases). Smooth pendulum swing (`0 -> +angle -> 0 -> -angle -> 0`) around the node pivot. |
| **Node** | `pulse(min=0.9, max=1.1, duration=1.5, loop=true, ease="smooth", interp="cubic")` | `NODE_SCALE` (`dur=` alias). `min` and `max` accept either a uniform scalar or `(sx, sy, sz)`. |
| **Material** | `scroll_uv(delta=(0, -1), speed=(0, 0), duration=1.0, loop=true)` | `MAT_UV_OFFSET` (`dur=` alias). Accepts `delta` or `speed` (UV/sec, computing `delta = speed * duration`), not both. |
| **Material** | `flipbook(duration=1.0, cols=0, rows=0, loop=true)` | `MAT_UV_OFFSET` (`STEP` keys; `dur=` alias). `cols=0, rows=0` auto-infers grid dimensions from the attached material's `flipbook=(c, r)` (falling back to `4x4`). |
| **Material** | `fade(from=1.0, to=0.0, duration=1.0, hold=0.0, loop=false, ease="linear", interp="linear")` | `MAT_ALPHA` (`dur=` alias). Holds `from` for `hold` seconds (`0 <= hold < duration`), then eases to `to`. |
| **Material** | `pulse_emissive(min=1.0, max=4.0, duration=1.5, loop=true, ease="smooth", interp="cubic")` | `MAT_EMISSIVE_STRENGTH` (`dur=` alias; `min >= 0`, `max >= 0`). |
| **Material** | `cycle_color(colors, duration=2.0, emissive=false, loop=true, ease="linear", interp="linear")` | `MAT_BASE_COLOR` (or `MAT_EMISSIVE_COLOR` when `emissive=true`; `dur=` alias). `colors` requires `>= 2` hex strings or RGB/RGBA tuples. |
| **General** | `keyframe(pos=, rot=, scale=, uv_offset=, uv_scale=, uv_rot=, color=, alpha=, emissive=, emissive_color=, duration=0.0, loop=true, ease="linear", interp="", space="relative")` | Any combination of node and material keyframe lists (`dur=` alias). |
| **Compose** | `a + b` or `combine(a, b, ...)` / `a \| combine(b)` | Merges non-overlapping tracks (`duration = max`, `loop = any`, `space = first`). Errors if two inputs drive the same track kind or combine multiple flipbooks / `uv_offset`. |

> **Axis arguments**: Builtins (`spin`, `orbit`, `bob`, `sway`) and `def` macro parameters named `axis` (or ending in `_axis`, such as `anim_windmill(axis=x)` in `std/anim.kiln`) accept bare identifiers (`x`, `y`, `z`, `-x`, `-y`, `-z`), strings (`"y"`, `"-z"`), or non-zero 3-tuples `(ax, ay, az)`.

---

## 3. Attaching Animations (`| anim(...)`) & `clip(...)` Grouping

```python
target | anim(
  anim_def,          # declared `anim` name or inline preset expression
  clip="",           # explicit clip name (overrides active `clip(...)` directive)
  phase=0.0,         # cyclic phase offset wrapped to [0, 1) for looping tracks
  speed=1.0,         # playback speed multiplier (> 0)
  delay=0.0,         # start offset in seconds (>= 0)
  pivot=...,         # mesh-only pivot shortcut: origin | center | base | (x, y, z)
  space="relative",  # "relative" (default, composes with rest TRS) or "absolute"
  loop=...           # optional bool override of anim_def.loop
)
```

You can also call the 2-argument form `anim(target, anim_def, ...)`.

### Supported Targets
- **Meshes (`PolyMesh`)**: `blades = _blades | anim(rotor_spin, pivot=center)`
- **Groups (`SceneGroup`)**: `earth_orbit_rig = group(earth_system=_es) | anim(earth_orbit)`
- **Materials (`Material`)** — works in expression form, directly chained onto a `material name { ... }` block, or standalone:
  ```python
  material fire_mat = vfx_fire_mat(...) | anim(fire_flow)

  material water {
    col = lerp("#0c4a6e", "#38bdf8", fbm(6, 3))
    pbr(color=col, rough=0.12, tileable=true)
  } | anim(water_flow)

  water | anim(pulse_emissive(min=0.5, max=2.0))
  ```
- **Track compatibility**: Mesh and group targets require at least one `NODE_*` track; material targets require at least one `MAT_*` track (or `flipbook(...)`). Attaching a mixed node+material `AnimDef` to a mesh emits a warning and drives both the mesh node and its assigned materials.

### Clip Name Resolution & `clip(...)`
Each binding resolves its glTF clip name in this priority order:
1. Explicit `clip="name"` argument on `| anim(...)` (must be non-empty if supplied).
2. Active scene-level `clip("name")` directive, if set.
3. Declared `anim` variable name (e.g., `anim open { ... }` resolves to `"open"`).
4. `"default"` for anonymous inline expressions (e.g., `| anim(spin())`).

Use `clip(...)` at the top level to group multiple animations into one clip or customize its clip metadata:
- `clip("idle")` — sets `"idle"` as the default clip for subsequent `| anim(...)` bindings, adopts any earlier implicit `"default"` bindings (such as animated materials or helpers from imported kits), and prioritizes `"idle"` as the primary clip (`animations[0]`). Already-adopted bindings (and explicit `clip="default"`) are never overwritten by later `clip(...)` calls.
- `clip("cast", duration=1.2, loop=true, adopt_default=true)` — also configures explicit clip duration (`> 0`) and loop flag; pass `adopt_default=false` (or explicit `clip="default"` on `| anim(...)`) to opt out of adopting earlier implicit `"default"` bindings.
- `clip("")` or `clip(none)` — clears the active default clip so subsequent bindings revert to their `anim` variable names (or `"default"`).

### Auto-Tiling Unequal Loop Durations
In glTF 2.0, channels shorter than the clip's total duration clamp at their last keyframe until the clip wraps. When a looping track (`delay == 0`) of duration `d` shares a clip of duration `D > d`, `kiln` automatically tiles the track across `[0, D]`. If `D / d` is not within `1e-3` of an integer, `kiln` emits a warning about the loop seam so you can adjust durations or `speed`.

---

## 4. End-to-End Examples

### Windmill Village (Reusable `def`, Hierarchical Paths & Phase Offsets)

```python
clip("idle")

material wood  = pbr(color="#8b5a2b", roughness=0.75)
material sail  = pbr(color="#e8dec8", roughness=0.85)
material stone = pbr(color="#7a7772", roughness=0.90)

anim windmill_spin = spin(axis=z, rpm=10)

def windmill(phase=0.0, speed=1.0) {
  _tower = cone(r_bot=1.8, r_top=1.1, h=6.0, segs=8) | ground() | mat(stone)
  _hub   = cyl(r=0.35, h=0.6) | rot(90, 0, 0) | mat(wood)
  _arm   = box(0.18, 3.8, 0.12) | move(0, 1.9, 0) | mat(wood)
  _cloth = box(0.75, 2.8, 0.04) | move(0.42, 2.2, 0.05) | mat(sail)
  _blade = add(_arm, _cloth)
  _rotor = add(_hub, _blade | radial(4, axis=z))
         | move(0, 5.1, 1.25)
         | anim(windmill_spin, pivot=center, phase=phase, speed=speed)
  group(tower=_tower, rotor=_rotor)
}

mill_west = windmill(phase=0.0)             | move(-8, 0, 0)
mill_east = windmill(phase=0.37, speed=2.0) | move(8, 0, -4) | rot(0, -35, 0)
```

Notice:
- Both windmills create a child named `rotor`, exported cleanly as `mill_west/rotor` and `mill_east/rotor` with zero name collision.
- `mill_east` runs at `speed=2.0` (`3.0s` cycle), which automatically tiles twice to match `mill_west`'s `6.0s` cycle (`10 RPM`).

### Solar System (3-Level Hierarchy, Axial Tilt & Auto-Tiled Loops)

```python
clip("orbit")

material sun_mat   = pbr(color="#ffdd88", emissive="#ff9922", emissive_strength=3.0)
material earth_mat = pbr(color="#2b6cb0", roughness=0.6)
material moon_mat  = pbr(color="#a0aec0", roughness=0.85)

anim sun_spin    = spin(axis=y, duration=16.0)
anim earth_spin  = spin(axis=y, duration=4.0)
anim earth_orbit = spin(axis=y, duration=16.0)
anim moon_orbit  = spin(axis=y, duration=4.0)

sun = sphere(1.5) | mat(sun_mat) | anim(sun_spin)

_earth        = sphere(0.55) | pivot(center) | mat(earth_mat) | anim(earth_spin)
_earth_tilted = group(planet=_earth) | rot(0, 0, 23.5)

_moon     = sphere(0.16) | move(1.4, 0, 0) | pivot(center) | mat(moon_mat)
_moon_rig = group(moon=_moon) | anim(moon_orbit)

_earth_system   = group(earth=_earth_tilted, moon_rig=_moon_rig) | move(6.0, 0, 0)
earth_orbit_rig = group(earth_system=_earth_system) | anim(earth_orbit)
```

Because `space="relative"` is the default, `_earth` spins around its `23.5°` tilted local Y axis inside `_earth_tilted`, while the `4.0s` `earth_spin` and `moon_orbit` tracks automatically tile 4 times across the `16.0s` orbital clip.

### Interactive Multi-Clip Prop (No `clip(...)` Directive Needed)

```python
anim open  { duration = 0.7; loop = false; ease = in_out; rot = [(0.0, (0, 0, 0)), (0.7, (0, 95, 0))] }
anim close { duration = 0.5; loop = false; ease = in_out; rot = [(0.0, (0, 95, 0)), (0.5, (0, 0, 0))] }

door_leaf = box(0.9, 2.1, 0.08)
          | move(0.45, 1.05, 0)
          | anim(open, pivot=(0, 0, 0))
          | anim(close)
```

Here each `| anim(...)` inherits its `anim` variable's name, exporting two distinct glTF clips (`"open"` and `"close"`) targeting `door_leaf` around its hinge pivot `(0, 0, 0)`.

---

## 5. `CUBICSPLINE` Easing, Hierarchical Targeting & Safeguards

### Easing & `CUBICSPLINE` Interpolation
- **`ease`**: `"linear"`, `"smooth"`, `"in_out"` (`"inout"`, `"ease_in_out"`), `"in"` (`"ease_in"`), `"out"` (`"ease_out"`), or `"step"`.
- **`interp`**: `"linear"`, `"step"`, or `"cubic"` (`"cubicspline"`, `"cubic_spline"`).
- `orbit`, `bob`, `sway`, and eased `spin` emit `CUBICSPLINE` tracks with exact analytic Hermite tangents (`[in_tangent, value, out_tangent]` triplets in glTF 2.0 and identical cubic Hermite evaluation on CPU preview).
- Eased `keyframe` / `anim { ... }` / `fade` / `pulse` / `pulse_emissive` / `cycle_color` tracks derive clamped Catmull-Rom or one-sided Hermite tangents and align consecutive quaternion keyframes to the same hemisphere.

### Relative vs. Absolute Space & Hierarchical Paths
- **`space="relative"`** (default) composes keyframes with the target node's rest transform (`T0 + dT`, `R0 * q(t)`, `S0 * s(t)`), so moving/rotating a mesh or `group(...)` preserves its animated motion in local space. Pass `space="absolute"` to replace the node's rest TRS directly.
- Child nodes inside `group(...)` emit hierarchical paths (`"group/child"`), keeping multiple instanced rigs from a `def` completely independent.

### Built-In Safeguards
- **Origin-pivot warning**: Attaching a `rot` or `scale` animation to a `PolyMesh` whose pivot is `(0, 0, 0)` while its geometry center is `> 0.05m` away triggers a warning reminding you to pass `pivot=center` or `pivot=(x, y, z)` to `anim(...)`.
- **Boolean/merge protection**: CSG (`add`, `cut`, `intersect`) and `merge()` collapse meshes into one solid, clearing mesh animations and warning you to use `group(...)` instead. Single-mesh transforms and modifiers (`move`, `rot`, `scale`, `mat`, `bevel`, `smooth`, `pivot`, `extras`, `collider`) preserve attached animations.
- **Cross-part AO & contact culling**: Animated meshes and descendants of animated groups are automatically excluded from cross-part AO occlusion (keeping self-AO intact) and from `--cull-hidden` / `cull_contacts` cross-part culling so moving parts never leave frozen `t=0` ghost shadows or missing faces.
- **LODs & quantization**: With `--lods > 1`, `kiln` wraps animated meshes under a single animated parent transform node so all LOD levels move together without duplicating samplers; `--quantize` preserves node TRS for animated nodes at every hierarchy depth.

---

## 6. Previewing & Exporting

- **Contact strip**: Render evenly spaced frames (`2..16`, default `8`) across the primary clip:
  ```sh
  kiln eval windmill.kiln --view strip --anim-frames 8 --preview strip:windmill_strip.png
  ```
- **Single-timestamp inspect**: Evaluate node TRS and material/UV tracks at `T` seconds:
  ```sh
  kiln eval windmill.kiln --time 1.5 --preview iso:windmill_t15.png
  ```
- **MCP**: Pass `view="strip"`, `anim_frames`, or `anim_time` to the `eval` / `export` MCP tools.
- **Export `.glb`**: Writes standard glTF 2.0 `translation` / `rotation` / `scale` channels (`LINEAR`, `STEP`, and `CUBICSPLINE`) plus `KHR_animation_pointer` material/UV tracks:
  ```sh
  kiln export windmill.kiln --out windmill.glb --bake 512 --textures ktx2
  ```
