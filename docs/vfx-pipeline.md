# VFX Geometry, Procedural Flipbooks & glTF Animation Pipeline

`kiln` authors self-contained, game-ready 3D VFX assets in `.kiln`: UV-mapped open geometry shells, unlit/alpha-blended procedural textures (including `time`-driven sprite-sheet flipbooks), and glTF node + material animation clips exported with `KHR_animation_pointer` and `kiln_vfx` metadata.

---

## 1. Mesh + Scrolling Noise Spell Example

VFX shells (`vfx_cone`, `vfx_ring`, `vfx_slash`, `vfx_ribbon`, `vfx_dome`, `vfx_billboard`) carry continuous `[0, 1]^2` UVs out of the box, so `tileable=true` materials from `std/vfx.kiln` bake cleanly without raytracing and animate immediately via `anim(...)`:

```python
import "std/vfx.kiln"

material fire_mat = vfx_fire_mat(core="#fff4c2", mid="#ff6b1a", edge="#991a00", strength=4.5, scale=4.0)
material wave_mat = vfx_arcane_mat(core="#e8f6ff", mid="#4dc8ff", edge="#4b22c8", strength=5.0, scale=5.0)

vortex = vfx_spell_vortex(r_bot=0.25, r_top=0.95, h=1.8, twist=180.0) | mat(fire_mat)
shockwave = vfx_spell_shockwave(r_inner=0.15, r_outer=1.1, dome_h=0.08) | mat(wave_mat)

anim(
  "cast",
  channels=[
    anim_rot(vortex, [(0.0, (0, 0, 0)), (1.2, (0, 360, 0))]),
    anim_uv_offset(fire_mat, [(0.0, (0.0, 0.0)), (1.2, (0.0, -1.0))]),
    anim_emissive(fire_mat, [(0.0, 2.0), (0.6, 5.5), (1.2, 2.0)]),
    anim_scale(shockwave, [(0.0, 0.2), (1.2, 1.4)]),
    anim_alpha(wave_mat, [(0.0, 1.0), (0.8, 0.7), (1.2, 0.0)])
  ],
  duration=1.2,
  loop=true
)
```

> **360° Spins Without Gimbal Cancellation**: `anim_rot(...)` takes `(rx, ry, rz)` Euler angles in degrees and automatically inserts intermediate `<= 120°` hemisphere-aligned quaternion sub-keys in `LINEAR` mode, so `[(0.0, (0, 0, 0)), (1.2, (0, 360, 0))]` rotates smoothly through the full 360° turn rather than cancelling out in glTF slerp.

---

## 2. Procedural True-Alpha Flipbook Example

Inside `material { ... }` or `def ...` blocks, `time` is a built-in scalar uniform spanning `[0, 1]` across the flipbook sequence. Setting `flipbook=(cols, rows)` on `pbr(...)` synthesizes a zero-bleed `cols × rows` sprite-sheet atlas (with automatic `uv_scale = (1/cols, 1/rows)` and `tileable=true`), and `anim_flipbook(...)` registers a matching `STEP`-interpolated `MAT_UV_OFFSET` track:

```python
import "std/vfx.kiln"

material blast_mat = vfx_explosion_flipbook_mat(
  core="#fff8cc",
  mid="#ff6a14",
  smoke="#2a1e1a",
  cols=4,
  rows=4,
  strength=5.5
)

blast = vfx_billboard(1.8) | move(0, 0.9, 0) | mat(blast_mat)

anim_flipbook(
  "explode",
  blast_mat,
  cols=4,
  rows=4,
  duration=0.8,
  loop=false,
  channels=[
    anim_scale(blast, [(0.0, 0.65), (0.2, 1.15), (0.8, 1.35)]),
    anim_alpha(blast_mat, [(0.0, 1.0), (0.65, 1.0), (0.8, 0.0)])
  ]
)
```

You can also author custom procedural flipbooks directly using `time` and `pbr(..., flipbook=(cols, rows), flipbook_loop=...)`:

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
}
```

---

## 3. Previewing VFX Animations (`--view strip` & `--time`)

Inspect animated meshes, UV scrolls, opacity fades, and flipbooks directly on CPU without needing a runtime viewer:

- **Animation contact strip**: `--view strip --anim-frames 8` renders an evenly spaced multi-frame contact sheet across the active clip duration:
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
1. Standard glTF 2.0 node animation channels (`translation`, `rotation`, `scale`) for `anim_pos`, `anim_rot`, and `anim_scale`.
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

### Animation Channels & Clips

| Function & Defaults | Target & Keyframe Value |
|---|---|
| `anim_pos(target, keys, interp="linear")` | Node translation: `(t, (x, y, z))` in meters |
| `anim_rot(target, keys, interp="linear")` | Node rotation: `(t, (rx, ry, rz))` in degrees |
| `anim_scale(target, keys, interp="linear")` | Node scale: `(t, s)` or `(t, (sx, sy, sz))` |
| `anim_uv_offset(mat, keys, interp="linear")` | Material UV offset: `(t, (u, v))` |
| `anim_uv_scale(mat, keys, interp="linear")` | Material UV scale: `(t, s)` or `(t, (su, sv))` |
| `anim_uv_rot(mat, keys, interp="linear")` | Material UV rotation: `(t, deg)` (converted to radians) |
| `anim_alpha(mat, keys, interp="linear")` | Material opacity: `(t, a)` in `[0, 1]` |
| `anim_color(mat, keys, interp="linear")` | Material base color: `(t, "#rrggbb" \| (r, g, b[, a]))` |
| `anim_emissive(mat, keys, interp="linear")` | Emissive strength: `(t, strength)` (`>= 0`) |
| `anim_emissive_color(mat, keys, interp="linear")` | Emissive RGB color: `(t, "#rrggbb" \| (r, g, b))` |
| `anim(name, channels, duration=0.0, loop=true)` | Register a named `AnimClip` in the scene |
| `anim_flipbook(name, mat, cols=4, rows=4, duration=1.0, loop=true, channels=[])` | Register a `STEP` UV-offset flipbook clip (plus optional extra channels) |
