# VFX Geometry, Procedural Flipbooks & glTF Animation Pipeline

`kiln` authors self-contained, game-ready 3D VFX assets in `.kiln`: UV-mapped open geometry shells, unlit/alpha-blended procedural textures (including `time`-driven sprite-sheet flipbooks), and unified declarative node + material animation clips exported with `KHR_animation_pointer` and `kiln_vfx` metadata. See [`animations.md`](animations.md) for the full scene and prop animation guide.

---

## 1. Mesh + Scrolling Noise Spell Example

VFX shells (`vfx_cone`, `vfx_ring`, `vfx_slash`, `vfx_ribbon`, `vfx_dome`, `vfx_billboard`) carry continuous `[0, 1]^2` UVs out of the box, so `tileable=true` materials from `std/vfx.kiln` bake cleanly without raytracing and animate immediately via declarative `anim` definitions and `| anim(...)`:

```python
import "std/vfx.kiln"

clip("cast", duration=1.2, loop=true)

anim fire_flow = scroll_uv(delta=(0, -1), duration=1.2) + pulse_emissive(min=2.0, max=5.5, duration=1.2)
anim wave_fade = fade(from=1.0, to=0.0, duration=1.2, hold=0.6)
anim wave_expand {
  duration = 1.2
  scale = [(0.0, 0.2), (1.2, 1.4)]
}

material fire_mat = vfx_fire_mat(core="#fff4c2", mid="#ff6b1a", edge="#991a00", strength=4.5, scale=4.0) | anim(fire_flow)
material wave_mat = vfx_arcane_mat(core="#e8f6ff", mid="#4dc8ff", edge="#4b22c8", strength=5.0, scale=5.0) | anim(wave_fade)

vortex    = vfx_spell_vortex(r_bot=0.25, r_top=0.95, h=1.8, twist=180.0) | mat(fire_mat) | anim(spin(axis=y, duration=1.2), pivot=center)
shockwave = vfx_spell_shockwave(r_inner=0.15, r_outer=1.1, dome_h=0.08)  | mat(wave_mat) | anim(wave_expand)
```

> **360° Spins Without Gimbal Cancellation**: `spin(...)` and `rot` keyframe tracks (`anim { ... }` / `keyframe(...)`) accept `(rx, ry, rz)` Euler degrees and automatically subdivide large turns into `<= 90°` (`<= 45°` for `CUBICSPLINE`) / `<= 120°` hemisphere-aligned quaternion sub-keys, so full 360° rotations interpolate smoothly instead of cancelling out in glTF slerp.

---

## 2. Procedural True-Alpha Flipbook Example

Inside `material { ... }` or `def ...` blocks, `time` is a built-in scalar uniform spanning `[0, 1]` across the flipbook sequence. Setting `flipbook=(cols, rows)` on `pbr(...)` synthesizes a zero-bleed `cols × rows` sprite-sheet atlas (with automatic `uv_scale = (1/cols, 1/rows)` and `tileable=true`). Attaching `flipbook(...)` via `| anim(...)` emits a matching `STEP`-interpolated `MAT_UV_OFFSET` track and automatically infers `cols`/`rows` from the attached material when omitted:

```python
import "std/vfx.kiln"

anim blast_scale = keyframe(
  duration=0.8,
  loop=false,
  scale=[(0.0, 0.65), (0.2, 1.15), (0.8, 1.35)]
)

material blast_mat = vfx_explosion_flipbook_mat(
  core="#fff8cc",
  mid="#ff6a14",
  smoke="#2a1e1a",
  cols=4,
  rows=4,
  strength=5.5
) | anim(flipbook(duration=0.8, loop=false) + fade(from=1.0, to=0.0, duration=0.8, hold=0.65), clip="explode")

blast = vfx_billboard(1.8)
      | move(0, 0.9, 0)
      | mat(blast_mat)
      | anim(blast_scale, clip="explode")
```

You can also author custom procedural flipbooks directly using `time` and `pbr(..., flipbook=(cols, rows), flipbook_loop=...)`, chaining `| anim(...)` onto the `material` block:

```python
material shock_fb {
  r = sqrt((u - 0.5) * (u - 0.5) + (v - 0.5) * (v - 0.5))
  ring_r = 0.10 + 0.35 * time
  ring_m = 1.0 - smoothstep(0.02, 0.06, abs(r - ring_r))
  alpha_m = ring_m * (1.0 - smoothstep(0.65, 1.0, time))
  col = lerp("#55e8ff", "#ffffff", smoothstep(0.5, 1.0, ring_m))
  pbr(
    color=col,
    alpha=alpha_m,
    emissive=col,
    emissive_strength=5.0 * alpha_m,
    unlit=true,
    double_sided=true,
    flipbook=(4, 4),
    flipbook_loop=false
  )
} | anim(flipbook(duration=0.6, loop=false), clip="shock")
```

---

## 3. Previewing VFX Animations (`--view strip` & `--time`)

Inspect animated meshes, UV scrolls, opacity fades, and flipbooks directly on CPU without needing a runtime viewer:

- **Animation contact strip**: `--view strip --anim-frames 8` renders an evenly spaced multi-frame contact sheet (`2..16` frames) across the active clip duration:
  ```sh
  kiln eval spell.kiln --bake 512 --view strip --anim-frames 8 --preview strip:spell_strip.png
  ```
- **Single-timestamp inspect**: `--time T` evaluates node TRS and material/UV tracks at `T` seconds:
  ```sh
  kiln eval spell.kiln --bake 512 --time 0.4 --preview iso:spell_mid.png
  ```

---

## 4. Exporting `.glb` (`KHR_animation_pointer` + `kiln_vfx` Extras)

Exporting a scene with animations to `.glb` writes:
1. Standard glTF 2.0 node animation channels (`translation`, `rotation`, `scale`) with `LINEAR`, `STEP`, and `CUBICSPLINE` samplers for node presets and keyframe tracks.
2. `KHR_animation_pointer` channels targeting material and `KHR_texture_transform` properties (`MAT_UV_OFFSET`, `MAT_UV_SCALE`, `MAT_UV_ROTATION`, `MAT_BASE_COLOR`, `MAT_ALPHA`, `MAT_EMISSIVE_STRENGTH`, `MAT_EMISSIVE_COLOR`).
3. Material `extras.kiln_vfx` metadata (such as flipbook `cols`, `rows`, and `loop`) so engines like `three.c3` / `gltf.c3l` or custom glTF loaders can drive both standard pointer animations and flipbook metadata directly.

```sh
kiln export spell.kiln --out spell.glb --bake 512 --textures ktx2
```

---

## 5. DSL Quick Reference

### VFX Geometry Builtins (Continuous `[0, 1]^2` UVs, Y-up)

| Function & Defaults | Geometry & UV Layout |
|---|---|
| `vfx_ribbon(points, width=0.2, twist=0.0, taper=0.0, segs=0)` | Parallel-transport ribbon along `[(x,y,z), ...]`; `u` across width, `v` along arc length |
| `vfx_slash(radius=1.0, arc=150.0, width=0.35, tilt=0.0, taper=0.85, segs=32)` | Curved crescent around `+Z` (`r=`, `arc_deg=`, `tilt_deg=` aliases); `u` inner→outer, `v` along arc |
| `vfx_cone(r_bot=0.15, r_top=0.8, h=1.5, twist=0.0, segs=24, rings=8)` | Open twisted vortex cone on `y=0..h` (`height=`, `twist_deg=` aliases); cylindrical UVs |
| `vfx_ring(r_inner=0.4, r_outer=1.0, dome_h=0.0, segs=32, rings=1)` | Open XZ annulus/shockwave (`radial_rings=` alias); polar UVs (`u` azimuth, `v` radial) |
| `vfx_dome(r=1.0, height_frac=0.5, segs=24, rings=12)` | Energy dome on `y=0` (`radius=` alias; `0.5`=hemisphere, `1.0`=closed sphere); spherical UVs |
| `vfx_billboard(w=1.0, h=1.0)` | Quad facing `+Z` (`width=`, `height=`, `s=` aliases; 1-arg `vfx_billboard(s)` makes `s×s`) |

### `std/vfx.kiln` Shaders & Helpers

- **Shaders**: `vfx_fire_mat`, `vfx_arcane_mat`, `vfx_lightning_mat`, `vfx_slash_mat`, `vfx_rune_ring_mat`, `vfx_explosion_flipbook_mat`
- **Spell Mesh Helpers**: `vfx_spell_vortex`, `vfx_spell_slash`, `vfx_spell_shockwave`

### Unified Declarative Animation Reference

| Form / Preset | Description |
|---|---|
| `anim name = expr` / `anim name { ... }` | Define a reusable, target-free `AnimDef` (`duration`, `loop`, `ease`, `interp`, `space`, plus track lists `pos`, `rot`, `scale`, `uv_offset`, `uv_scale`, `uv_rot`, `color`, `alpha`, `emissive`, `emissive_color`) |
| `spin(axis=y, duration=2.0, rpm=0.0, deg=360.0, loop=true, ease="linear")` | Continuous or eased rotation (`NODE_ROTATION`); `rpm != 0` overrides `duration` |
| `orbit(radius=1.0, duration=6.0, axis=y, rx=0.0, rz=0.0, deg=360.0, tilt=0.0, face_tangent=false, loop=true)` | Smooth `CUBICSPLINE` circular/elliptical orbit (`NODE_TRANSLATION` + optional `NODE_ROTATION`) |
| `bob(amp=0.2, axis=y, duration=2.0, symmetric=true, loop=true, ease="smooth")` | Smooth `CUBICSPLINE` translational oscillation (`NODE_TRANSLATION`) |
| `sway(angle=15.0, axis=z, duration=3.0, loop=true, ease="smooth")` | Smooth `CUBICSPLINE` pendulum swing (`NODE_ROTATION`) |
| `pulse(min=0.9, max=1.1, duration=1.5, loop=true, ease="smooth")` | Smooth scale pulse (`NODE_SCALE`; scalar or `(sx, sy, sz)`) |
| `scroll_uv(delta=(0, -1), speed=(0, 0), duration=1.0, loop=true)` | Linear UV offset scroll (`MAT_UV_OFFSET`; pass `delta` or `speed`, not both) |
| `flipbook(duration=1.0, cols=0, rows=0, loop=true)` | `STEP` sprite-sheet `MAT_UV_OFFSET`; `cols=0, rows=0` infers grid from material `flipbook=(c, r)` |
| `fade(from=1.0, to=0.0, duration=1.0, hold=0.0, loop=false, ease="linear")` | Opacity fade (`MAT_ALPHA`) with optional initial `hold` |
| `pulse_emissive(min=1.0, max=4.0, duration=1.5, loop=true, ease="smooth")` | Emissive glow oscillation (`MAT_EMISSIVE_STRENGTH`) |
| `cycle_color(colors, duration=2.0, emissive=false, loop=true, ease="linear")` | Color cycle (`MAT_BASE_COLOR` or `MAT_EMISSIVE_COLOR` when `emissive=true`) |
| `keyframe(pos=, rot=, scale=, uv_offset=, uv_scale=, uv_rot=, color=, alpha=, emissive=, emissive_color=, duration=0.0, loop=true, ease="linear", interp="", space="relative")` | Functional multi-track keyframe builder |
| `a + b` / `combine(a, b, ...)` | Merge non-overlapping `AnimDef` tracks into one reusable definition |
| `target \| anim(def, clip="", phase=0.0, speed=1.0, delay=0.0, pivot=..., space="relative", loop=...)` | Attach `AnimDef` to a mesh, `group(...)`, or material (supports block/expression `material` and `mat \| anim(...)`) |
| `clip(name, duration=0.0, loop=true)` | Set scene default clip for subsequent `\| anim(...)` calls; `clip("")` or `clip(none)` clears |

See [`animations.md`](animations.md) for hierarchical targeting, auto-tiling unequal loop durations, `CUBICSPLINE` details, and baking/AO safeguards.
