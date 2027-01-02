# Materials, Smart Presets & Procedural PBR Baking

`kiln` uses the glTF 2.0 metallic-roughness PBR model. Colors are authored in display sRGB (`"#rrggbb"` or RGB/RGBA tuples) and automatically converted to linear light during baking, preview rendering, and `.glb` export. Material slot `0` is always `"default"` neutral grey.

## Unified PBR Materials & Tex-Pipe VM

Procedural materials are written as a base stage (`pbr(...)`, `preset(...)`, or `load_mat(...)`) followed by optional pipeline stages. Every Tex-Pipe shader compiles to a zero-allocation 3D object-space bytecode program evaluated in parallel across UV texels, while unmodified `load_mat(...)` materials also support a zero-bake direct passthrough path.

```python
olive = "#434f3a"
material crate_paint = pbr(color=olive, rough=0.44 + 0.12 * fbm(20, 3), metal=0.16)
  | panel_lines(scale=3.2, width=0.022, depth=0.22, color="#191e16")
  | stripe(axis=by, pos=0.64, width=0.07, color="#d9a21b", rough=0.34, mask=(abs(ny) < 0.45))
  | layer(color="#b4bcc4", rough=0.24, metal=0.94, bump=-0.10,
          mask=smoothstep(0.26, 0.55, edge_wear * (0.55 + 0.70 * ridged(16, 3))))
  | coat(color="#231f18", rough=0.88, metal=0.0, mask=clamp(cavity * 0.72, 0, 0.85))
  | emissive(color="#35ff6b", strength=3.0, mask=smoothstep(0.88, 0.94, by))
```

### Base Stages

- `pbr(color, rough=, metal=, height=, bump=, detail=, normal=, normal_flip_y=, normal_strength=, alpha=, ao=, emissive=, emissive_strength=, sheen=|sheen_color=, sheen_rough=, clearcoat=, clearcoat_rough=, clearcoat_bump=, anisotropy=, anisotropy_rot=, specular=, specular_color=, transmission=, thickness=, attenuation_color=, attenuation_dist=, dispersion=, ior=, unlit=, double_sided=, alpha_mode=, alpha_cutoff=, seed=, tileable=, uv_scale=, uv_offset=, uv_rot=, world_uv=, auto_uv=, ktx=)`
- `preset(name, color=, rust=, wear=, grime=, scratches=, scale=1.0, seed=0, tileable=, uv_scale=, uv_offset=, uv_rot=, world_uv=, auto_uv=, ktx=)`
- `load_mat(path, albedo=, normal=, orm=, rough=, metal=, ao=, height=, emissive=, layer=0, mode="uv|triplanar", uv_scale=, uv_offset=, uv_rot=, world_uv=, auto_uv=, normal_flip_y=false, normal_strength=1.0, emissive_strength=1.0, alpha=, double_sided=false, alpha_mode="auto", alpha_cutoff=0.5, ior=, unlit=false, tileable=true, ktx=)` — load a pre-made PNG/JPEG/KTX2 PBR material (single texture, explicit map paths, folder auto-discovery, or multi-layer `three.layers` KTX2 pack)

### Pipeline Stages

Every pipeline stage accepts an optional `mask=expr` scalar expression in `[0, 1]`:

| Stage | Signature & Purpose |
|---|---|
| `layer` / `coat` | `layer(color=, rough=, metal=, height=, bump=, detail=, normal=, normal_flip_y=, normal_strength=, alpha=, ao=, emissive=, emissive_strength=, sheen=/sheen_color=, sheen_rough=, clearcoat=, clearcoat_rough=, clearcoat_bump=, anisotropy=, anisotropy_rot=, specular=, specular_color=, transmission=, thickness=, mask=, opacity=, blend=, height_contrast=, height_offset=, color_blend=, rough_blend=, height_blend=)` — blend a material layer using `mask` (supports `blend="height"` physical height blending, tangent-space `normal=` maps, additive RNM `detail=` micro-normals, per-texel `normal_strength=`, sheen/clearcoat/anisotropy/specular/transmission/thickness overrides, and per-channel blend modes) |
| `mat_blend` | `mat_blend(other, mask=1, opacity=1, blend="normal\|height", height_contrast=0.75, height_offset=0, color_blend=, rough_blend=, height_blend=)` — compose two full PBR materials (pipeable `base \| mat_blend(other, ...)` or direct `mat_blend(base, other, ...)`) |
| `bump` | `bump(amount, mask=)` — add micro-height detail folded into the tangent-space normal map |
| `stripe` | `stripe(axis=by, pos=0.5, width=0.1, soft=0.008, color=, rough=, metal=, bump=, emissive=, mask=)` — band along `x`/`y`/`z`/`bx`/`by`/`bz`/`u`/`v` |
| `weave` | `weave(scale=24, color_a=, color_b=, rough_a=, rough_b=, metal=, bump=, mask=)` — woven cross-hatch pattern |
| `checker` | `checker(scale=8, color_a=, color_b=, rough=, rough_b=, metal=, bump=, mask=)` — 3D checker pattern |
| `bricks` | `bricks(scale=6, mortar=0.08, vary=0.08, color=, mortar_color=, rough=, metal=, bump=, mask=)` — running-bond brick wall with recessed mortar and per-block tint, roughness, proudness, and tilt variation (`vary=0` for uniform bricks) |
| `hex` | `hex(scale=12, gap=0.08, color=, gap_color=, rough=, metal=, bump=, mask=)` — hexagonal tile/grip micro-pattern |
| `panel_lines` | `panel_lines(scale=3, width=0.02, depth=0.18, vary=0.05, color=, rough=, metal=, mask=)` — recessed mechanical panel seams with deterministic per-panel albedo and roughness modulation |
| `image` / `tex` | `image(path, scale=1.0, strength=1.0, rough=, metal=, bump=0.0, mode="triplanar\|uv", layer=0, mask=1.0)` — PNG, JPEG, or KTX2 texture blending albedo (modulated by image alpha × `strength` × `mask`), optional roughness/metallic, and luminance height bump in triplanar or mesh UV space |
| `overlay` | `overlay(name=, pack=, color=, rough=, metal=, height=, bump_distance=, bump_strength=, height_blend=0, height_offset=0, detail=, detail_strength=0.5, detail_uv_scale=1, detail_uv_offset=(0,0), blend="mix\|multiply\|...", opacity=1, mask=, mask_source=, mask_channel=, mask_invert=false, mask_uv_scale=, uv_scale=, res=)` — emit a `CUSTOM_materials_layers` overlay layer (works under `--bake` or direct unbaked export with `pack=` pointing at a PNG/JPEG/KTX2/folder pack; preserves direct `load_mat` height maps); `mask="vcolor.r\|g\|b\|a"` (or `vcolor0.*` / `vcolor1.*` for `COLOR_0` / `COLOR_1`) is shorthand for `mask_source="vertex_color"`. Setting `height_blend > 0` exports `heightTexture` (with zero `bump` unless `bump_distance > 0`) for Mishkinis height-blending, and `detail=` exports a linear breakup map (`detailTexture`) |
| `decal_proj` | `decal_proj(source, pos=(0,0,0), dir=(0,0,1), up=(0,1,0), size=(0.1,0.1), depth=0.15, mirror_x=false, height_map=, normal_map=, height_strength=0.08, cavity_strength=0, border_fade=0, normal_falloff=, color=, rough=, metal=, bump=, opacity=1, mask=1)` — project a procedural expression, 2D SDF, or PNG/KTX2 texture along `dir` with optional `height_map`/`normal_map`, cavity AO darkening, `border_fade`, and `normal_falloff` (e.g. `pbr("#e8edf2", rough=0.22, clearcoat=1) \| decal_proj(sd_box(w=0.95, h=0.08), pos=(0.94, 0.59, 0), dir=(1, 0, 0), size=(1.6, 0.14), mirror_x=true, color="#1b4ca8")`) |
| `emissive` | `emissive(color, strength=1.0, mask=)` — self-illuminated emission (`strength > 1` exports `KHR_materials_emissive_strength` and scales HDR preview glow; keep **`strength` in `1.5..3.5`** for saturated LEDs/runes to avoid ACES hue shift toward coral/cyan) |
| `alpha` | `alpha(value, mask=)` — opacity in `[0, 1]` |
| `sheen` | `sheen(color, rough=0.5, mask=)` (keywords `color=`/`sheen_color=`, `rough=`/`sheen_rough=`, `mask=`) — grazing micro-fiber sheen (`KHR_materials_sheen`) |
| `clearcoat` | `clearcoat(factor=1.0, rough=0.08, bump=, mask=)` (keywords `factor=`/`clearcoat=`, `rough=`/`clearcoat_rough=`, `bump=`/`clearcoat_bump=`, `mask=`) — secondary glossy clearcoat varnish/lacquer with optional dedicated clearcoat micro-height normal (`KHR_materials_clearcoat`) |
| `anisotropy` | `anisotropy(strength=0.6, rot=0, mask=)` (keywords `strength=`/`anisotropy=`, `rot=`/`rotation=`/`anisotropy_rot=`/`anisotropy_rotation=` in degrees, `mask=`) — directional brushed/machined GGX specular anisotropy (`KHR_materials_anisotropy`) |
| `specular` | `specular(factor=1.0, color="#ffffff", ior=, mask=)` (keywords `factor=`/`specular=`/`specular_factor=`, `color=`/`specular_color=`, optional constant `ior=`, `mask=`) — dielectric specular reflectance scaling and tint (`KHR_materials_specular`) |
| `transmission` | `transmission(factor=1.0, ior=, thickness=, attenuation_color=, attenuation_dist=, dispersion=, mask=)` (keywords `factor=`/`transmission=`, constant `ior=`, `thickness=` in meters, constant `attenuation_color=`, constant `attenuation_dist=`/`attenuation_distance=` `> 0` meters, constant `dispersion=` `>= 0`, `mask=`) — optical glass/gemstone transmission with optional IOR, volume absorption, and dispersion (`KHR_materials_transmission`) |
| `volume` | `volume(thickness=0.1, attenuation_color=, attenuation_dist=, dispersion=, mask=)` (keywords `thickness=` in meters, constant `attenuation_color=`/`color=`, constant `attenuation_dist=`/`attenuation_distance=`/`distance=` `> 0` meters, constant `dispersion=` `>= 0`, `mask=`) — transmissive volume thickness and Beer-Lambert absorption (`KHR_materials_volume`) |
| `dispersion` | `dispersion(value)` (constant finite number `>= 0`, default `0`) — Abbe chromatic refraction dispersion for glass and gemstones (`KHR_materials_dispersion`) |
| `ior` | `ior(value)` (constant finite number `>= 1.0`, default `1.5`) — dielectric index of refraction (`KHR_materials_ior`) |
| `unlit` | `unlit(value=true)` (constant boolean) — shadeless unlit shading (`KHR_materials_unlit`) |
| `double_sided` | `double_sided(value=true)` (constant boolean) — render both front and back faces (`doubleSided: true` in glTF) |
| `alpha_mode` | `alpha_mode(mode)` (`"auto"`, `"opaque"`, `"mask"`, or `"blend"`) — override glTF `alphaMode` (`"auto"` infers `OPAQUE`/`BLEND` from alpha) |
| `alpha_cutoff` | `alpha_cutoff(value)` (constant float in `[0, 1]`, default `0.5`) — glTF `alphaCutoff` threshold used when `alpha_mode="mask"` |
| `tile` | `tile(scale=, offset=, rot=, seamless=true, world_uv=, auto_uv=)` — mark a material for seamless 2D repeating tile baking (`seamless=true` by default) and configure glTF `KHR_texture_transform` UV scale, offset, and rotation (degrees) |
| `uv_transform` | `uv_transform(scale=, offset=, rot=, tileable=, world_uv=, auto_uv=)` — configure glTF `KHR_texture_transform` UV scale (`s` or `(sx, sy)`), offset `(ox, oy)`, and rotation (degrees) without changing `tileable` unless passed explicitly |

### Legacy Flat Modifiers & Assignment

Flat glTF material chains remain supported: `color("#rrggbb") | metallic(m) | roughness(r) | alpha(a) | emissive(col, strength=) | sheen(col, rough=) | clearcoat(factor, rough=) | anisotropy(strength, rot=) | specular(factor, color=) | transmission(factor, ...) | volume(thickness, ...) | dispersion(value) | ior(n) | unlit(true) | double_sided(true) | alpha_mode("mask") | alpha_cutoff(0.38)`. Inline `mat(...)` overrides also accept `sheen=`/`sheen_color=`, `sheen_rough=`, `clearcoat=`, `clearcoat_rough=`, `anisotropy=`, `anisotropy_rot=`, `specular=`, `specular_color=`, `transmission=`, `thickness=`, `attenuation_color=`, `attenuation_dist=`, `dispersion=`, `ior=`, `unlit=`, `double_sided=`, `alpha_mode=`, `alpha_cutoff=`, and `world_uv=`/`auto_uv=`.

Assign materials to whole parts or selected faces, either by name or inline:

```python
body | mat(crate_paint)
hub  | mat(preset("weathered_copper") | hex(scale=14))
wall | mat(pbr("#8a4b38") | bricks(scale=5), faces=sides)
cap  | color("#cc3322", faces=top)
```

## Tex-Graph Material Node Pipeline (Substance-Style)

Beyond single pipe chains, `material name { ... }` defines a scoped node graph with local scalar, color, pattern, and material bindings ending in either a trailing material expression or `out = ...`. Reusable shader helpers, custom masks, and smart material wrappers are authored with `def name(args...) { ... }` and expand directly into the same zero-allocation bytecode VM (with piped first-argument support). See [`std-library.md`](std-library.md) for the built-in `std/masks.kiln` (`mask_edge_wear`, `mask_dirt`, `mask_dust`, `mask_rust`, `mask_ground`, `mask_light`, `mask_drips`) and `std/materials.kiln` (`smart_moss`, `smart_rust`, `smart_edge_chip`, `smart_grime`, `smart_stone_wall`, `smart_aged_bronze`, `smart_oak_planks`, `smart_woven_cloth`) libraries, or inspect `kiln spec --topic tex_nodes`.

```python
def moss_coat(base, amount=0.48) {
  up_mask = (bent_ny * 0.65 + (1 - ao) * 0.35)
    | blend("multiply", fbm(10, 4))
    | hist_scan(amount, 0.72)
  base | layer(
    color=fbm(14, 3) | gradient([(0.0, "#233319"), (1.0, "#4e6b2f")]),
    rough=0.88,
    height=0.55 + 0.35 * fbm(18, 3),
    mask=up_mask,
    blend="height",
    height_contrast=0.80
  )
}

material temple_stone {
  blocks = tile_grid(scale=4, ratio=2, stagger=0.5, gap=0.05, bevel=0.08, vary=0.25)
  chipped = blocks.height | slope_blur(fbm(10, 3), intensity=0.04, samples=4, mode="min")
  h = chipped + 0.08 * fbm(16, 4) * blocks.mask
  micro_curv = height_curv(h, radius=3, strength=1.2)
  micro_ao = height_ao(h, radius=4, strength=1.0)
  col = blocks.cell_id
    | gradient([(0.0, "#625d55"), (0.5, "#7d776d"), (1.0, "#8f887d")])
    | tint("#b5afa3", clamp(micro_curv * 0.35, 0, 0.35))
    | blend("multiply", rgb(micro_ao, micro_ao, micro_ao), opacity=0.45)
  stone = pbr(color=col, rough=0.72 + 0.14 * (1 - blocks.mask), height=h, ao=micro_ao)
  stone | moss_coat(amount=0.48)
}
```

### Multi-Output 3D Patterns

Pattern generators evaluate once per texel into a pattern register and expose seven fields:

- `.height` — `[0, 1]` beveled surface elevation
- `.mask` — `[0, 1]` interior mask (`1` on cell/tile/strand/stamp, `0` in gap/background)
- `.cell_id` — `[0, 1]` deterministic per-cell hash
- `.edge_dist` — `[0, 1]` normalized border-to-center distance
- `.tilt` — `[-1, 1]` deterministic per-cell planar slope
- `.local_u`, `.local_v` — `[0, 1]` normalized per-cell local UV coordinates

| Pattern | Signature & Defaults |
|---|---|
| `tile_grid` | `tile_grid(scale=4, ratio=2, stagger=0.5, gap=0.05, bevel=0.08, vary=0.25, seed=0)` |
| `uneven_bricks` | `uneven_bricks(scale=4, ratio=2, min_len=0.45, max_len=1.55, gap=0.05, bevel=0.08, vary=0.25, seed=0)` — variable-length coursed masonry/stonework with deterministic jittered vertical joints (`min_len` in `[0.2, 1.0]`, `max_len` in `[min_len, 2.5]`), uniform mortar gaps, beveled faces, and per-stone local UVs |
| `voronoi` | `voronoi(scale=4, jitter=0.9, gap=0.06, bevel=0.10, seed=0)` |
| `planks` | `planks(scale=3, ratio=5, stagger=0.35, gap=0.03, bevel=0.06, vary=0.30, grain=1, seed=0)` |
| `weave_grid` | `weave_grid(scale=12, width=0.72, stitch=1, bevel=0.25, vary=0.15, seed=0)` — interlaced over/under warp and weft fabric/basket weave (`stitch` in `1..4`: `1` plain weave, `2` 2×2 basket weave) with arched strands, open gaps, and strand-aligned `.local_u`/`.local_v` |
| `cracks` | `cracks(scale=3, width=0.04, depth=0.80, warp=0.45, oct=3, seed=0)` |
| `wood_grain` | `wood_grain(ring_scale=18, pore_scale=140, warp=0.45, splits=0.25, seed=0)` — multi-channel 3D timber grain exposing `.tone` (`.cell_id`), `.height`, `.pores` (`.mask`), `.splits` (`.edge_dist`), `.tilt`, `.local_u`, and `.local_v` |
| `tiler` | `tiler(shape\|stamp, cols=4, rows=4, scale=0.7, jitter=0.15, rot=0, rot_jitter=0, scale_jitter=0.15, vary=0.25, bevel=0.12, seed=0)` — regular/jittered 2D stamp grid composited via 3×3 height-max Z-buffering |
| `splatter` | `splatter(shape\|stamp, count=6, layers=3, density=0.65, scale=0.65, rot=0, rot_jitter=180, scale_jitter=0.35, vary=0.35, bevel=0.15, seed=0)` — multi-layer randomized stamp scatter (`layers` in `1..8`, `density` in `[0, 1]`) composited via height-max Z-buffering |

### Per-Cell Local UVs & `cell_uv` Coordinate Scope

Because every multi-output pattern exposes `.local_u` and `.local_v` in `[0, 1]` alongside `.cell_id`, you can evaluate any downstream generator inside each cell's own independent coordinate frame using `cell_uv`:

```python
cell_uv(target, pat, rot=0, jitter_rot=0, jitter_offset=1, jitter_scale=0, scale=1)
# or piped:
expr | cell_uv(pat, rot=0, jitter_rot=0, jitter_offset=1, jitter_scale=0, scale=1)
```

- **Target types**: Works uniformly on **scalar**, **color**, and **multi-output pattern** targets. Rotating around `(0.5, 0.5)` by `rot ± jitter_rot` degrees, scaling by `scale * (1 ± jitter_scale)`, and offsetting `(u, v)` plus the 3D `Y`-slice from `pat.cell_id` via `jitter_offset` guarantees neighboring planks, stones, or tiles never share continuous grain or identical noise slices.
- **Exact seamless tiling**: When `pat` is periodic (under `tileable=true`), `cell_uv` derives every cell coordinate purely from `pat`'s wrapped `.local_u`, `.local_v`, and `.cell_id`, preserving exact `0.00e+00` border error across tile edges even when the inner target is non-periodic.

```python
material oak_floor {
  p = planks(scale=3, ratio=5, stagger=0.35, gap=0.03, bevel=0.06, vary=0.28)
  # Each plank receives its own rotated, offset, scaled multi-channel wood_grain:
  wg = wood_grain(ring_scale=16, pore_scale=120, warp=0.40, splits=0.20)
    | cell_uv(p, rot=90, jitter_rot=2.5, jitter_offset=1, jitter_scale=0.15)
  col = wg.tone
    | gradient([(0.0, "#4b2e19"), (0.55, "#83542e"), (1.0, "#b07c49")])
    | hsl(light=(p.cell_id - 0.5) * 0.14)
  h = clamp(p.height * 0.80 + wg.height * 0.20 * p.mask, 0, 1)
  pbr(color=col, rough=0.42 + 0.22 * wg.pores, height=h, ao=height_ao(h, radius=4, strength=1))
    | tile(scale=1.0)
}
```

### 2D Analytic SDF Toolkit & `tiler` / `splatter` Scatter Patterns

Build crisp mechanical hardware, rivets, tiles, leaves, bolts, and custom stamps analytically in 2D without raster aliasing. Signed distances are negative inside the shape, `0` on the boundary, and positive outside. Globally they evaluate on `(fract(x), fract(z))` in `[0, 1)^2`; inside `cell_uv` or a custom `tiler`/`splatter` stamp they evaluate directly in cell/stamp-local `(u, v)` centered at `(0.5, 0.5)`.

**2D SDF Primitives:**

- `sd_circle(r=0.35, cx=0.5, cy=0.5)` — exact circle distance
- `sd_box(w=0.5, h=0.5, r=0, cx=0.5, cy=0.5)` — axis-aligned box with optional corner rounding `r`
- `sd_polygon(sides=6, r=0.35, round=0, rot=0, cx=0.5, cy=0.5)` — regular `3..16`-sided polygon (circumradius `r`, rotation `rot` in degrees)
- `sd_capsule(len=0.4, r=0.12, rot=0, cx=0.5, cy=0.5)` — 2D capsule / stadium
- `sd_ring(r=0.35, width=0.08, cx=0.5, cy=0.5)` — annular ring of centerline radius `r` and thickness `width`
- `sd_cross(size=0.4, arm=0.12, round=0, cx=0.5, cy=0.5)` — symmetric plus/cross (`size` = arm half-length, `arm` = arm half-width)

**2D SDF Operators (direct or piped `d | op(...)`):**

- `sd_union(a, b)` (`min(a, b)`), `sd_sub(a, b)` (`max(a, -b)`), `sd_intersect(a, b)` (`max(a, b)`)
- `sd_smin(a, b, k=0.05)` / `sd_smax(a, b, k=0.05)` — C1 quadratic polynomial smooth union / intersection
- `sd_annular(d, r=0.05)` — convert any SDF into an outline shell (`abs(d) - r`)
- `sd_show(d, bevel=0.05)` — convert a signed distance into a beveled `[0, 1]` height profile

**`tiler` & `splatter` Scatter Patterns:**

Both `tiler` and `splatter` accept either a built-in shape string (`"circle"`, `"box"`, `"hex"`/`"hexagon"`, `"ring"`, `"capsule"`, `"cross"`, `"dome"`; defaulting to `"circle"` for `tiler` and `"dome"` for `splatter`) OR any custom scalar stamp expression (direct `tiler(stamp, ...)` or piped `stamp | tiler(...)`). Each stamp instance evaluates in its own rotated, scaled local `[0, 1]^2` frame and composites over a 3×3 neighborhood via height-max Z-buffering (`jitter <= 0.45`, effective scale `<= 1.35` prevent cell-edge clipping; periodic wrap is exact in `tileable` mode).

```python
material bolted_plate {
  # Custom chamfered hex-bolt stamp with recessed center socket:
  bolt_stamp = sd_polygon(sides=6, r=0.38, round=0.03)
    | sd_sub(sd_circle(r=0.15))
    | sd_show(bevel=0.06)
  bolts = bolt_stamp | tiler(cols=4, rows=4, scale=0.45, jitter=0.0, rot_jitter=60, vary=0.15)
  pbr(
    color=metal_f0("steel"),
    rough=0.28 + 0.16 * (1 - bolts.mask),
    metal=1.0,
    height=0.20 + 0.80 * bolts.height,
    ao=height_ao(bolts.height, radius=5, strength=1.1)
  ) | tile(scale=1.0)
}
```

### Atomic Value & Color Filters

Filters work either directly (`op(x, ...)`) or piped (`x | op(...)`):

- **Scalar remapping**: `levels(in_low=0, in_high=1, gamma=1, out_low=0, out_high=1)`, `hist_scan(pos=0.5, contrast=0.5)`, `hist_range(pos=0.5, range=0.5)`, `invert()`, `curve([(x, y), ...])`.
- **Color synthesis & adjustment**: `metal_f0(name)` (compile-time folded physically measured metallic `F0` sRGB swatch: `"gold"`, `"copper"`, `"brass"`, `"bronze"`, `"silver"`, `"aluminum"`/`"aluminium"`, `"chrome"`/`"chromium"`, `"steel"`, `"iron"`, `"titanium"`), `gradient([(pos, col), ...])` (maps scalar `[0, 1]` to RGBA color), `hsl(hue=0, sat=0, light=0)`, `tint(col, amount=0.5)`, `rgb(r, g, b)` / `rgba(r, g, b, a=1)`, and color channel unpacking via `.r`, `.g`, `.b`, `.a`, `.luma`.
- **Compositing**: `blend(mode, other, opacity=1)` works on both scalars and colors with modes `normal`, `multiply`, `screen`, `overlay`, `soft_light`, `add`, `sub`, `min`, `max` (`lerp`/`mix` also accept colors).

### 3D Domain Warps & Slope Blur

Warp nodes distort 3D evaluation coordinates seamlessly across UV seams (accepting scalar or color targets, direct or piped):

- `warp(field, intensity=0.05)` — tetrahedral gradient warp along a scalar field, or `warp(dx, dy, dz, intensity=0.05)` for an explicit 3D displacement vector.
- `dir_warp(field, dir=(0, -1, 0), intensity=0.08)` — directional offset along a constant 3-tuple or axis (`x`, `-x`, `y`, `-y`, `z`, `-z`).
- `slope_blur(slope, intensity=0.05, samples=4, mode="min")` — tangent-plane slope erosion/dilation (`samples` in `1..8`, `mode` in `"min"`, `"max"`, `"avg"`).

### 2D Spatial Anchor Passes

2D neighborhood filters run in topological order ahead of PBR synthesis using UV-continuity guards (halting across UV island seams, normal creases, and invalid gutters so charts never bleed) or exact toroidal wrap in `tileable` mode. `radius` is clamped to `1..32` texels (`width` in `1..8` texels for `edge_detect`):

- `blur(radius=2)` — separable Gaussian blur.
- `dir_blur(x, angle=0, radius=6)` — directional anisotropic Gaussian blur along `angle` (degrees; bilinear-sampled toroidally in `tileable` mode).
- `sharpen(radius=2, amount=1)` — unsharp mask enhancement.
- `height_curv(h, radius=3, strength=1)` — micro-curvature derived from a procedural height field (`[-1, 1]`).
- `height_ao(h, radius=4, strength=1)` — **16-direction Horizon-Based Ambient Occlusion (HBAO)** marching outward from each texel to integrate elevation horizon angles with distance falloff, producing accurate cavity darkening with zero raised-lip halos around proud bricks, bevels, or rivets.
- `bevel_map(mask, radius=3)` — 16-direction distance-field bevel from a binary/soft mask.
- `edge_detect(x, width=2, threshold=0.15, strength=1)` — 3×3 Scharr gradient magnitude edge extractor (`width` = sample stride in `1..8` texels; smoothstepped against `threshold`).
- `dilate(x, radius=3)` / `erode(x, radius=3)` — separable morphological max / min filters for expanding or shrinking masks and profiles.
- `buffer(x)` — explicit intermediate 2D pass cache; pre-evaluates an expensive scalar expression once per texel, and inside `warp`/`dir_warp`/`slope_blur`/`cell_uv` in `tileable` mode reads the cached buffer via wrapped bilinear interpolation instead of re-evaluating the subgraph.

### Images as Signals (PNG, JPEG & KTX2)

In addition to `image(...)` and `load_mat(...)`, PNG, JPEG, and KTX2 textures (BasisLZ/ETC1S, UASTC+Zstd, and VkFormat RGBA/BCn/ASTC containers, including multi-layer KTX2 via `layer=`) can feed any scalar mask, height, color, or tangent-space normal input directly (sandbox-enforced under MCP). Compile-time string expressions — including script-scope string variables, macro parameters, `+` path concatenation (e.g. `tex_dir + "roof.ktx2"`), and compile-time ternaries — can be passed directly as path arguments:

- `image_gray(path, scale=1, channel="luma", mode="triplanar", layer=0)` — `channel` in `luma|r|g|b|a`; `mode` in `triplanar|uv`.
- `image_color(path, scale=1, mode="triplanar", layer=0)` — returns an RGBA color value (`triplanar|uv`).
- `image_normal(path, scale=1, mode="uv", layer=0, flip_y=false)` — loads an RGB tangent-space normal map (`flip_y=true` converts DirectX green-down normals to OpenGL green-up) for `pbr(normal=...)` or `layer(normal=...)`.

### 2D Depth-to-Relief Decals (`decal_proj` & `stamp_relief`)

`decal_proj` shares the exact same orthographic projection basis `(pos, dir, up, size, mirror_x)` as geometry `displace_proj` so 2D albedo stamps and 3D depth relief align pixel-for-pixel without UV distortion:

- **`height_map=` / `normal_map=`**: Sample a matching grayscale height PNG (`height_strength` scales height relief around `height_mid=0.5`) or tangent-space normal map (`normal_flip_y=true` for DirectX green-down maps) directly in the decal's projected `(right, ortho_up)` basis.
- **`cavity_strength=`**: Automatically darkens `ao` inside recessed `height_map < height_mid` grooves.
- **`border_fade=` & `normal_falloff=`**: Feather decal opacity smoothly inside the UV border (`[0, 0.5]`) and fade out grazing normals (`dot(N, dir) <= normal_falloff`) so decals never stretch down side cliffs.

For a single-call wrapper combining albedo + depth relief, see `stamp_relief(...)` in `std/characters.kiln`.

### Pre-Made PBR Materials (`load_mat`)

`load_mat(...)` applies external PNG, JPEG, or KTX2 PBR textures directly to `kiln` geometry and composes cleanly with procedural Tex-Pipe stages and `--atlas` baking:

```python
tex_root = "references/materials"

# 1. Multi-layer KTX2 pack with `three.layers` metadata (auto-unpacks basecolor, normal, roughness/ORM):
material roof  = load_mat("references/materials/antigravity/roof_tile.ktx2", uv_scale=0.5)

# 2. Folder auto-discovery (prefers .ktx2 > .png > .jpg for basecolor/albedo, normal, orm, rough, metal, ao, height, emissive):
material trim  = load_mat("references/materials/trim/trim_wood_metal")

# 3. Explicit map paths or single image with scalar fallbacks:
material wall  = load_mat(albedo="wall_albedo.png", normal="wall_nrm.png", rough=0.75, normal_flip_y=true)

# 4. Layer procedural weathering onto a pre-made texture (automatically switches to mesh-space bake):
material mossy_roof = load_mat("references/materials/antigravity/roof_tile.ktx2", uv_scale=0.5)
  | layer(color="#3d5628", rough=0.90, metal=0.0, mask=clamp((ny - 0.35) * fbm(8, 3), 0, 0.85))
```

- **Fast direct passthrough (default)**: Unmodified UV-mode `load_mat(...)` materials work immediately in `kiln build`, `kiln export`, `kiln eval --preview`, and MCP `eval`/`export` even with `bake_res=0`. Single-layer 2D `.ktx2` files embed their compressed bytes **verbatim** via `KHR_texture_basisu` with zero lossy recompression (pass `--textures png` to force PNG re-encoding). Unused ORM or normal maps are omitted cleanly, and materials shared across multiple parts are deduplicated to a single glTF material and texture set. Parts without explicit UVs receive world-scale box projection automatically; explicit `uv_project()` or `unwrap()` UVs are preserved untouched.
- **Multi-layer `three.layers` KTX2 unpacking**: Two-layer KTX2 packs carrying `three.layers` KVD metadata (e.g. `srgb rgb=basecolor a=height; linear rgb=normal a=roughness`) automatically unpack into standard glTF 2.0 `baseColor` + `normal` + `ORM` maps (keeping `baseColor` opaque when layer 0 alpha stores height) for universal compatibility with `three.c3`, Blender, and `--atlas`.
- **Procedural compositing & `--atlas` baking**: Piping any surface stage (`layer`, `coat`, `emissive`, `bump`, etc.) onto `load_mat(...)`, setting `tileable=false`, or baking with `--atlas` automatically evaluates the full shader on the mesh—reprojecting authored tangent-space normals cleanly from source UVs into the packed atlas and combining them with procedural `height`/`detail` bumps via RNM.

### Physical Height Blending & Material Composition

- **Height-aware `layer(...)`**: Pass `blend="height"` with `height_contrast` (default `0.75`, in `[0, 1]`), `height_offset` (default `0`), and `opacity` (default `1`) so higher features naturally poke through lower layers (e.g., stone proud of mortar, paint flaking over primer). Fine-tune channel compositing with `color_blend=`, `rough_blend=` (any `blend` mode), and `height_blend=` (`replace`, `add`, `max`, `min`).
- **Full material blending (`mat_blend`)**: Combine any two materials—including previously defined scene materials referenced by name or local material variables inside a block—via `base | mat_blend(other, mask=..., blend="height", height_contrast=0.75, height_offset=0, opacity=1, color_blend=, rough_blend=, height_blend=)`.

### Bent Normals, Contact AO & Lazy Thickness

- **`contact_ao`**: Tight micro-crevice contact ambient occlusion in `[0, 1]` baked alongside broad `ao` (captures fine cracks and part-to-part contact seams).
- **`bent_nx`, `bent_ny`, `bent_nz`**: Average unoccluded world-space hemisphere direction baked automatically alongside contact AO (ideal for directional sky/dust masks such as `bent_ny`).
- **`thickness`**: Inverted-normal raytraced local thickness in `[0, 1]` (`0` = thin edges/shells, `1` = deep interior). Baked lazily only when a shader actually references `thickness`, so materials that do not use it pay zero extra raytracing cost.

### Height, Bump, RNM Micro-Normals & Per-Texel Normal Strength

Understanding the four surface relief controls on `pbr(...)` and `layer(...)` / `coat(...)`:

- **`height=`**: Macro surface elevation field (e.g. `blocks.height`, `fbm(4)`) differentiated across neighboring texels into the tangent-space normal map and compared during `blend="height"` compositing. On `pbr(...)`, `height=` is evaluated directly without scaling.
- **`bump=`**: Additive height offset (`s.height = height + bump` on `pbr(...)`; `s.height += bump * w` on `layer(...)`).
  - On `pbr(...)`, `bump=` **must be a spatially varying expression** (such as `bump=fbm(20) * 0.05`) to create micro-bump slopes. Passing a constant scalar like `pbr(height=h, bump=0.04)` adds a flat offset with zero spatial gradient and **does not** scale `height=` normals (the compiler emits a non-fatal warning); use **`normal_strength=`** to scale height normal intensity instead.
  - On a masked `layer(...)` / `coat(...)` (or with `blend="height"`), a constant `bump=` (such as `bump=-0.04, mask=edge_wear`) creates a real step-height bevel along the mask boundary.
- **`detail=` (alias `detail_bump=`)**: Available on `pbr(...)` and `layer(...)` / `coat(...)`. Differentiated independently from macro `height` and combined via **Reoriented Normal Mapping (RNM)** so fine surface micro-grain wraps cleanly over macro bevels and panels without flattening macro tilt. Layers stack `detail=` additively weighted by their blend mask.
- **`normal_strength=`**: Per-texel tangent-space normal map strength multiplier (`[0, 8]`, default `1.0`) available on `pbr(...)`, `layer(...)` / `coat(...)`, and `load_mat(...)` (use `< 1.0` to soften or `> 1.0` to sharpen height/detail/normal-map slopes, `0.0` for flat normals).

### Seamless 2D Tileable PBR & `KHR_texture_transform`

Materials can bake directly onto a seamless repeating `[0, 1)^2` tile plane via `pbr(..., tileable=true, uv_scale=..., uv_offset=..., uv_rot=...)`, `preset(..., tileable=true, ...)`, or by piping `| tile(scale=..., offset=..., rot=..., seamless=true)` / `| uv_transform(...)`:

```python
material hammered_brass {
  dimples = hammered(scale=24, depth=0.9)
  pbr(color=metal_f0("brass"), rough=0.22 + 0.14 * (1 - dimples), metal=1.0, height=dimples * 0.4)
    | tile(scale=2.0)
}
```

- **Exact periodic evaluation**: During tileable synthesis, all 3D noises and multi-output patterns (`wood_grain`, `hammered`, `tile_grid`, `uneven_bricks`, `voronoi`, `planks`, `weave_grid`, `cracks`, `tiler`, `splatter`, `fbm`, `ridged`, `warped`, `worley`, `brushed`, `scratches`, `fibers`, `drips`, `fbm_aniso`, `micro_pitting`, `grunge`) dispatch to periodic `*_tile` lattice evaluators, `cell_uv` preserves exact `0.00e+00` border error whenever its driving pattern is periodic, 2D spatial anchor passes (`blur`, `dir_blur`, `sharpen`, `height_curv`, `height_ao`, `bevel_map`, `edge_detect`, `dilate`, `erode`, `buffer`) wrap toroidally across borders, and Pass 2 computes wrapped 3×3 Scharr OpenGL normals (including RNM `detail=`) across every border texel.
- **Fast baking & world-scale box UVs**: Tileable materials skip mesh geometry rasterization and BVH raytracing completely. Parts without explicit UVs receive distortion-free world-scale (`1.0` UV = `1.0 m`) box projection on tileable faces (with slight Y-bias so 45° chamfer bevels share continuous top-down grain), while explicit `uv_project()`/`unwrap()` UVs are preserved untouched.
- **glTF & preview transforms**: Non-identity `uv_scale`, `uv_offset`, and `uv_rot` (authored in degrees, stored in radians) are emitted via glTF 2.0 `KHR_texture_transform` on all active texture slots and applied with wrapped bilinear sampling in the software previewer. Identity transforms omit `KHR_texture_transform` from the `.glb`.

## Khronos glTF 2.0 PBR Material Extensions

`kiln` exports and previews ten ratified Khronos PBR extensions alongside core metallic-roughness PBR, emitting each extension only when actively used by a material:

| glTF 2.0 Extension | Authored Via | Packing & Export Behavior |
|---|---|---|
| `KHR_materials_emissive_strength` | `pbr(emissive=, emissive_strength=)` or `\| emissive(color, strength=)` | Emitted when `emissive_strength > 1.0`; `emissive.png` is normalized to `[0, 1]` and scaled by the peak HDR `emissiveStrength` factor |
| `KHR_materials_sheen` | `pbr(sheen=/sheen_color=, sheen_rough=)`, `layer(...)`, `\| sheen(...)` | **Zero-texture scalar fast path** (`sheenColorFactor` + `sheenRoughnessFactor`) when uniform within `1/255`; otherwise packs one shared RGBA8 `sheen.png` (`RGB` = sRGB sheen color, `A` = linear sheen roughness) referenced by both sheen texture slots |
| `KHR_materials_clearcoat` | `pbr(clearcoat=, clearcoat_rough=, clearcoat_bump=)`, `layer(...)`, `\| clearcoat(...)` | **Zero-texture scalar fast path** (`clearcoatFactor` + `clearcoatRoughnessFactor`) when uniform within `1/255`; otherwise packs one shared linear RG `clearcoat.png` (`R` = factor, `G` = roughness, `B` = 0) referenced by both clearcoat texture slots, plus optional OpenGL tangent-space `clearcoat_normal.png` (`clearcoatNormalTexture`) when `clearcoat_bump` produces non-flat slopes |
| `KHR_materials_ior` | `pbr(ior=)`, `\| ior(value)`, `\| specular(ior=)`, or `\| transmission(ior=)` (`>= 1.0`, constant) | Emitted whenever explicit `ior` differs from the glTF default `1.5` |
| `KHR_materials_unlit` | `pbr(unlit=true)` or `\| unlit(true)` (constant) | Emits shadeless glTF material and bypasses lighting in the software previewer |
| `KHR_materials_anisotropy` | `pbr(anisotropy=, anisotropy_rot=)`, `layer(...)`, `\| anisotropy(...)` | **Zero-texture scalar fast path** (`anisotropyStrength` + `anisotropyRotation` in radians) when uniform within `1/255`; otherwise packs linear RGB `anisotropy.png` (`R` = `cos(rot) * 0.5 + 0.5`, `G` = `sin(rot) * 0.5 + 0.5` unit tangent-space direction, `B` = strength, with `anisotropyStrength = 1.0`, `anisotropyRotation = 0.0`) |
| `KHR_materials_specular` | `pbr(specular=, specular_color=)`, `layer(...)`, `\| specular(...)` | Omitted automatically when at glTF default (`specular = 1.0`, `specular_color = "#ffffff"`); **zero-texture scalar fast path** (`specularFactor` + linear `specularColorFactor`) when uniform within `1/255`; otherwise packs one shared RGBA8 `specular.png` (`RGB` = sRGB specular color, `A` = linear specular factor) referenced by both `specularTexture` and `specularColorTexture` |
| `KHR_materials_transmission` | `pbr(transmission=)`, `layer(...)`, `\| transmission(...)` | **Zero-texture scalar fast path** (`transmissionFactor`) when uniform within `1/255`; otherwise packs into the **`R` channel** of shared linear RGB `transmission_volume.png` (`transmissionFactor = 1.0`) |
| `KHR_materials_volume` | `pbr(thickness=, attenuation_color=, attenuation_dist=)`, `layer(thickness=)`, `\| transmission(...)`, `\| volume(...)` | **Zero-texture scalar fast path** (`thicknessFactor` in meters, plus optional `attenuationColor` and positive `attenuationDistance`) when thickness is uniform; when thickness varies spatially, sets `thicknessFactor` to the peak thickness in meters and packs peak-normalized `thickness / thicknessFactor` into the **`G` channel** of shared linear RGB `transmission_volume.png` (`B = 0`) |
| `KHR_materials_dispersion` | `pbr(dispersion=)`, `\| transmission(dispersion=)`, `\| volume(dispersion=)`, `\| dispersion(value)` (`>= 0`, constant) | Emitted when `dispersion > 0` for refractive chromatic dispersion in glass and gemstones |

- **Zero-texture scalar fast path**: Uniform `sheen`, `clearcoat`, `anisotropy`, `specular`, `transmission`, or `thickness` values emit scalar glTF factors only and allocate zero extra PNG/KTX2 textures. Weathering layers (`smart_rust`, `smart_edge_chip`, `smart_grime`, and `smart_moss`) pass `clearcoat=0.0` — and `smart_rust`, `smart_grime`, and `smart_moss` also pass `anisotropy=0.0` — so corrosion, moss, and grime strip clearcoat and directional metallic brushing naturally and switch automatically to packed maps when layered over a clearcoated or brushed base.
- **Shared `transmission_volume.png` & lazy raytraced `thickness`**: Because `KHR_materials_transmission` reads `R` and `KHR_materials_volume` reads `G`, spatially varying transmission and thickness share a single linear RGB texture (`transmission_volume.png`, `B = 0`) with `thicknessFactor` set to the peak thickness in meters. Referencing the built-in `thickness` context input (e.g. `transmission(factor=0.88, ior=1.52, thickness=clamp(thickness, 0.15, 1.0) * 0.08, attenuation_color="#0b5566", attenuation_dist=0.14)`) automatically triggers inverted-normal raytraced thickness baking only for shaders that read it.
- **KTX2 UASTC encoding**: Under hybrid `--textures ktx2`, all extension maps (`sheen`, `clearcoat`, `clearcoat_normal`, `anisotropy`, `specular`, `transmission_volume`) encode as **UASTC 4×4 + Zstd** (with full mip chains and normal renormalization on `clearcoat_normal`) so uncorrelated RGBA/RG channels, tangent-space anisotropy directions, and clearcoat normals never suffer ETC1S cross-channel bleed.

## Smart Material Presets (13 Built-ins)

All 13 presets evaluate seamlessly in 3D Y-up object space (no UV seam discontinuities) and react automatically to baked AO, convex `edge_wear`, concave `cavity`, and signed `curvature`. List them anytime with `kiln presets`.

| Preset Name | Surface Character |
|---|---|
| `rusted_steel` | Brushed steel with cavity-driven pitted iron-oxide rust blooms |
| `painted_metal` | Satin industrial paint with chipped edges revealing scratched steel |
| `brushed_steel` | Anisotropic directional brushed steel with `KHR_materials_anisotropy`, micro-scratches, and oiled crevices that strip anisotropy |
| `weathered_copper` | Warm metallic copper with matte teal verdigris patina in cavities and streaks |
| `anodized_aluminum` | Bead-blasted anodized aluminum with bright raw metallic edge scuffs |
| `rally_paint` | Automotive paint with glossy `KHR_materials_clearcoat` + orange-peel clearcoat normal, stripped over chipped edges and lower-Y road grime |
| `cast_iron` | Rough dark sand-cast pitted iron with burnished metallic edges |
| `concrete` | Poured architectural concrete with aggregate pores, mottling, and damp moss |
| `oak_wood` | 3D cylindrical oak growth rings with anisotropic wood fiber grain and satin varnish `KHR_materials_clearcoat` (stripped by wear and grime) |
| `rubber_tire` | Matte dark vulcanized rubber with micro-pebble grain and lower-Y road dust |
| `stone_brick` | 3D triplanar running-bond dressed stone blocks with recessed mortar and moss |
| `fabric` | 3D woven cloth cross-hatch fibers with grazing micro-fiber `KHR_materials_sheen`, soft roughness, and fold variation |
| `stylized_paint` | Painterly hand-brushed color modulation with crisp edge rim highlights and cavity shading |

## Tex-Pipe Context Variables, Math & 3D Noises

Any scalar parameter inside a Tex-Pipe stage (such as `rough=`, `bump=`, or `mask=`) can reference these built-in inputs and functions:

- **3D position**: `x`, `y`, `z` (world/object-space meters)
- **Normalized bounding box (`[0, 1]`)**: `bx`, `by` (height along `+Y`), `bz`
- **Unit surface normal**: `nx`, `ny` (`+1` facing straight up), `nz`
- **Baked geometry masks**: `bent_nx`, `bent_ny`, `bent_nz` (average unoccluded world-space direction baked alongside AO), `ao` (raytraced broad hemisphere ambient occlusion), `contact_ao` (tight micro-crevice contact AO in `[0, 1]`), `thickness` (inverted-normal raytraced thickness in `[0, 1]`, baked lazily only when referenced), `edge_wear` (alias `wear`, convex edge proximity), `cavity` (concave crevice mask), `curvature` (alias `curv`, signed multi-scale geometric mean curvature in `[-1, 1]`, `+` convex ridges, `-` concave grooves)
- **Texture coordinates**: `u`, `v`
- **Math functions**: `sin`, `cos`, `abs`, `sqrt`, `floor`, `ceil`, `fract`, `pow`, `min`, `max`, `step`, `clamp`, `lerp` / `mix`, `smoothstep`
- **3D procedural noises**:
  - `perlin(scale)` — 3D gradient Perlin noise
  - `fbm(scale, oct=4)` — fractal Brownian motion
  - `fbm_aniso(sx, sy, sz, oct=5, seed=0)` — anisotropic stretched multi-octave FBM
  - `ridged(scale, oct=4)` — ridged multifractal noise (cracks, wear edges, rock veins)
  - `warped(scale, warp=0.65)` — domain-warped organic noise
  - `worley(scale)` / `worley_edge(scale)` — cellular Voronoi distance / cell borders
  - `cell_id(scale=4.0, seed=0)` — deterministic per-cell Worley/Voronoi hash in `[0, 1]`
  - `drips(scale=4.0, stretch=1.0, seed=0)` — vertical `-Y` gravity weathering streak mask
  - `brushed(sx, sy, sz)` — anisotropic stretched brushing noise
  - `scratches(scale=12, layers=4, length=0.55, width=0.055, waviness=0.18, angle=0, jitter=1, seed=0)` — multi-layer curved, tapered procedural scratches (`layers` in `1..6`, `waviness` in `[0, 1]`, `angle` in degrees, `jitter` angular spread fraction in `[0, 1]`; 1-arg `scratches(scale)` stays fully compatible)
  - `fibers(scale=28, length=0.65, width=0.08, waviness=0.25, angle=0, jitter=0.35, seed=0)` — dense screen-blended 3D micro-fiber mat for woven cloth, felt, paper, and fine organic grain
  - `hammered(scale=24.0, depth=1.0, seed=0)` — C1-smooth hand-hammered metal dimples
  - `micro_pitting(scale=65.0, density=0.45, seed=0)` — clustered corrosion pits and cast-metal pinholes
  - `grunge(scale=8.0, seed=0)` (alias `grunge_stains`) — multi-frequency oxidation, tide-ring, and dusty-bloom grunge

> **Image Path Sandbox**: Relative `image(...)`, `image_color(...)`, `image_gray(...)`, `image_normal(...)`, and `load_mat(...)` paths (files and folders) resolve against the executing `.kiln` script directory (`base_dir`). When running under an MCP `sandbox_root`, absolute paths and `..` traversal segments are rejected cleanly at compile time.

## UV Mapping & MikkTSpace Tangents

All built-in primitives and solid builders emit default metric UVs (`1.0 UV = 1.0 m`), and `merge()` backfills missing sub-meshes with metric box UVs. For world-space tiling aligned across transformed or differently scaled parts, pass **`world_uv=`** (alias **`auto_uv=`**) on `pbr(...)`, `preset(...)`, `load_mat(...)`, `tile(...)`, `uv_transform(...)`, or `mat(...)`:

- **`world_uv=true`**: Auto-projects world-space box UVs from final post-transform vertex coordinates at `1.0` repeat/meter during both unbaked (`build`) and baked (`bake` / `export`) `.glb` output.
- **`world_uv=s` or `world_uv=(su, sv)`**: Projects world-space box UVs scaled by `s` or `(su, sv)` repeats per meter (for example, `load_mat("roof_tile.ktx2", world_uv=0.5)` or `mat(brick, world_uv=(2, 2))`).

Parts lacking UVs are otherwise automatically unwrapped when baked: single-material parts pack into `[0, 1]^2`, while **multi-material parts (and `--merge` multi-material scenes) automatically run per-material full-atlas UV packing** so each distinct material fills 100% of its own `[0, 1]^2` UV atlas rather than competing for space in one cramped shared layout. Parts with explicit `unwrap()`, `uv_project()`, or `atlas()` UVs preserve their single-atlas layout untouched. Use explicit UV operators when you want custom seams, projection, or shared atlases:

```python
mesh | unwrap(angle=45.0, margin=0.01)                           # conformal LSCM unwrap + skyline/exact-shape pack into [0,1]^2
mesh | uv_project(mode="box", scale=1.0, axis=y, rot=0, flip_u=false, flip_v=false, offset=(0,0), faces=, tag=) # scale=(su,sv) supported
mesh | uv_transform(scale=1, offset=(0,0), rot=0, flip_u=false, flip_v=false, pivot=(0,0), center=false, faces=, tag=)
mesh | uv_jitter(offset=(1.0, 0.0), rot=0, seed=0, faces=, tag=) # tuple offset keeps strips from bleeding across V
atlas(parts=[], angle=45.0, margin=0.01)                         # pack listed parts (or all visible) into a shared [0,1]^2 atlas
```

### Trim Sheets & Albedo-Ready Vertex Color Tinting

Declare a trim-sheet atlas once with `trim_sheet(material=none, regions={}, size=(0,0), meters=1.0, pad_px=0, pad_uv=0, grid=(0,0), units="uv")` (legacy `pad=` stays accepted as pixels on `trim_sheet`, unit-following on regions, and UV on `trim`). Prefer explicit `pad_px=` (always pixels, requires `size=(w, h)`) or `pad_uv=` (always UV) across `trim_sheet`, `strip`, `rect`, `cell`, and `trim`. `grid=(cols, rows)` places `row=0` at top (`V = 0`), and `regions` accepts:

- `strip(v0, v1, axis="u", pad=-1, pad_px=, pad_uv=, meters=0, px=false)` — horizontal (`axis="u"`) or vertical (`axis="v"`) tiling band (`v=(v0, v1)`, `u=(u0, u1)`, or both for partial spans; `pad=-1` inherits sheet padding). Full-span strips skip border padding along their tiling axis.
- `rect(u0, v0, u1, v1, pad=-1, pad_px=, pad_uv=, px=false)` — bounded rectangle (also accepts `u=(u0, u1), v=(v0, v1)` or 4-tuple shorthand `(u0, v0, u1, v1)` in `regions`).
- `cell(col, row, w=1, h=1, mode="rect", pad=-1, pad_px=, pad_uv=, meters=0)` — uniform grid sub-region (`mode` in `"rect"`, `"strip_u"`, `"strip_v"`).

Inspect sheet properties with `sheet.material`, `sheet.regions`, `sheet.size`, `sheet.meters`, `sheet.grid`, `sheet.<region_name>` / `sheet["<region_name>"]`, and `len(sheet)`. Apply regions to meshes or groups with `trim(sheet, "region", faces=, tag=, proj="auto|face|box|planar|cylindrical|column|existing", fit="auto|stretch|contain|cover|meter|square", axis=y, tile=1.0, rot=0, flip_u=false, flip_v=false, offset=(0,0), align=0.5, align_long_edge=true, apply_mat=true, pad_px=, pad_uv=)` (or one-off `trim(rect=(u0,v0,u1,v1), ...)` / `trim(strip=(v0,v1), axis="u", meters=1.0, ...)`). Use `proj="column"` (`"stave"`) for welded `lathe`/cylinder stave mapping and `fit="square"` (`"proportional"`) for automatic 1:1 texel aspect on thin strips. Inline `load_mat(...)`, `pbr(...)`, and `preset(...)` expressions inside `trim_sheet(...)` compile once and reuse their registered `MatId` when `apply_mat=true`.

Pair neutral trim sheets with albedo-ready `TINT`-mode vertex colors (`COLOR_0` exported as linear RGBA, preserved across unbaked and baked `.glb` output and skipped by `--batch-flat`):

- `tint(color, strength=1.0, blend="mul|replace|add|mix", sharp=true, faces=, tag=)`
- `vcolor_jitter(val=0.12, hue=0.0, sat=0.0, seed=0, by="island|face|part", sharp=true, faces=, tag=)`
- `vcolor_ao(strength=0.45, radius=0.35, blur=1, faces=, tag=)`
- `vcolor_grad(bottom, top, axis=y, lo=0.0, hi=1.0, strength=1.0, blend="mul", faces=, tag=)` (`from=`/`to=` aliases)

```python
trim_atlas = trim_sheet(
  load_mat("textures/stone_trim"),
  size=(2048, 2048),
  pad=2,
  meters=2.0,
  grid=(4, 4),
  regions={
    "course": strip(0, 256, px=true),
    "arch":   rect(0.0, 0.5, 0.5, 1.0),
    "boss":   cell(2, 0, w=1, h=1, mode="rect"),
  },
)

wall = box(4.0, 2.5, 0.4)
  | trim(trim_atlas, "course", faces=sides)
  | tint("#dcd2c0", strength=0.9, blend="mul")
  | vcolor_jitter(val=0.10, hue=0.03, by="island", seed=3)
  | vcolor_ao(strength=0.45, radius=0.35, blur=1)
```

During baking and `.glb` export, `kiln` computes per-vertex **MikkTSpace `TANGENT`** attributes (`float4` with bitangent sign) so tangent-space normal maps render consistently in `three.c3`, Blender, and glTF viewers.

## Multi-Threaded Baking & `--merge` Atlas Best Practices

The baking pipeline runs across up to 8 worker threads (`res` in `32..4096`, default `512` for `kiln bake`):

1. **UV-space geometry rasterization**: World position, smooth normal, MikkTSpace tangent, `[0, 1]` bbox coordinates, and multi-scale signed geometric curvature in glTF UV space (filtered per material when per-material full-atlas mode is active).
2. **Shared `TriBVH` contact baking**: Builds a single scene `TriBVH` occluder shared across all parts and materials to raytrace hemisphere ambient occlusion + tight `contact_ao` + `bent_normal` (`--ao-samples`, default `32`; `0` disables AO), lazy inverted-normal `thickness` (when referenced by a shader), lazy cross-part seam maps (`seam_dist`, `seam_dot`, `ground_dist`, `sky_exposure` — zero bytes and zero ms when unreferenced), sharp convex `edge_wear` (`35°` default crease), concave `cavity`, and signed `curvature`, cached across edits via geometry + material-filter + occluder hashing.

### Lazy Baked Seam Channels & `std/seams.kiln` Modifiers

Shaders referencing any of the four seam context variables (`seam_dist`, `seam_dot`, `ground_dist`, `sky_exposure`) automatically enable lazy `SceneContactField` baking on `BakedMaps` (and opt out of rigid-copy texture sharing so identical parts with different neighbors bake distinct contacts):

- `seam_dist` — distance in meters to the nearest other mesh surface
- `seam_dot` — `dot(n_self, n_other)` at that nearest neighbor (`[-1, 1]`)
- `ground_dist` — distance in meters to the nearest other ground/support surface
- `sky_exposure` — upper-hemisphere sky visibility (`[0, 1]`)

`import "std/seams.kiln"` provides ready-made Tex-Pipe height-blended modifiers built on `layer(..., blend="height")`: `seam_sand`, `seam_moss`, `seam_snow`, `seam_dirt`, `seam_damp`, and `seam_contact_ao`.
3. **Tex-Graph / Tex-Pipe synthesis, RNM normals & TPDF dithering**: Evaluates any 2D UV-continuity-guarded (or toroidal in tileable mode) spatial anchor passes (`blur`, `dir_blur`, `sharpen`, `height_curv`, `height_ao`, `bevel_map`, `edge_detect`, `dilate`, `erode`, `buffer`) in topological order, then evaluates compiled material programs per texel—optionally grounding crevices into linear-space dielectric albedo weighted by `1 - metallic` so pure metallic `F0` reflectance is never darkened (`--ao-in-albedo` / MCP `ao_in_albedo`, range `0..1`, default `0.30`; `0` disables)—and records macro `height`, optional RNM `detail_bump`, and per-texel `normal_strength`. Converts height fields into OpenGL green-up tangent-space normal maps via 2×2 UV→(T,B) Jacobian inversion with a 3×3 Scharr kernel on continuous interiors (wrapped toroidally in tileable mode; falling back to centered 3D finite differences at UV island boundaries and seams), layers micro-detail via RNM, quantizes albedo/ORM/normals with deterministic TPDF dithering (preserving exact `(128, 128, 255)` on flat surfaces), and runs 8-pass bias-free UV gutter dilation (skipped in tileable mode) to prevent mipmap bleeding.
4. **Packed glTF maps & `--maps-dir`**: Embeds lossless PNG textures (default) or GPU-ready KTX2 (`KHR_texture_basisu`) textures directly in `.glb`, and optionally writes `albedo.<ext>`, `orm.<ext>` (`R=AO, G=Roughness, B=Metallic`), `normal.<ext>`, `emissive.<ext>`, `sheen.<ext>`, `clearcoat.<ext>`, `clearcoat_normal.<ext>`, `anisotropy.<ext>`, `specular.<ext>`, and `transmission_volume.<ext>` to `--maps-dir` matching `--textures` (`png` or `.ktx2` with `ktx2|uastc|etc1s`, preserving direct single-layer `.ktx2` blobs verbatim unless `--textures png` is specified).

### Selective Baking, Material Deduplication & Standalone Maps

- **Flat materials stay flat by default**: Under `--bake` (CLI) or `bake_res > 0` (MCP), non-procedural flat `pbr(...)` materials are skipped by default so they remain lightweight glTF scalar factors compatible with `--batch-flat` (`COLOR_0` primitive merging). Pass `--bake-flat` (MCP `bake_flat: true`) to explicitly bake AO/textures onto flat materials; parts using `bake_from(...)` or `--atlas`/`--preset` always bake normally.
- **Authored vertex colors (`COLOR_0`) preserved**: Meshes painted via `paint_vcolor(...)` or tinted via `tint(...)` / `vcolor_jitter(...)` / `vcolor_ao(...)` / `vcolor_grad(...)` export `COLOR_0` (`USHORT` `VEC4` normalized) in both unbaked and baked `.glb` output, and skip `--batch-flat` primitive color merging so vertex-color masks and albedo tints remain intact.
- **Shared tileable/flipbook deduplication & auto-promotion**: Mesh-independent `tileable=true` and `flipbook` materials synthesize once per scene and deduplicate to a single shared glTF material across all parts (matching `load_mat(...)`). Pass `tileable=true` on `pbr(...)` / `preset(...)` whenever per-part AO/edge-wear is unnecessary. In multi-part bakes, Kiln also automatically promotes mesh-independent procedural shaders used across `>= 2` parts into `shared_materials`, and reuses baked textures across rigid-equivalent part copies (e.g., `wheel_fl`/`fr`/`rl`/`rr` built from the same macro and placed via `move()` / `ry(180)`, emitted as one shared `wheel_<mat>` material). Identical embedded texture buffers are also deduplicated across materials.
- **Single-material & standalone baking (`--material NAME`)**: Repeatable `--material NAME` (MCP `bake_materials`) restricts baking to the listed material(s) while leaving other materials unbaked/passthrough. Combining `--material NAME` with `--maps-dir DIR` and no `--out` or `--preview` runs standalone tileable/material synthesis directly to `DIR` (even on material-only `.kiln` scripts with zero parts):
  ```bash
  kiln bake water.kiln --material water --res 256 --textures uastc --maps-dir ./textures
  ```
- **Actionable export warnings**: Exporting `.glb` reports warnings to `stderr` (CLI) or `"warnings"` (MCP) when an animation channel is dropped (such as a UV transform animation on an unbaked procedural material lacking `KHR_texture_transform`, or an animation targeting a hidden/missing/merged material or node).

## KTX2 Export & Smart Per-Channel Compression (`KHR_texture_basisu`)

Export baked `.glb` assets with GPU-transcodable KTX2 textures (full mip chains with sRGB-aware color filtering and unit-length normal renormalization) via `--textures` / `--ktx-quality` on the CLI (`eval`, `build`, `export`, `bake`) or `textures` / `ktx_quality` on MCP `eval` and `export`:

```bash
kiln bake examples/treasure_chest.kiln --out chest.glb --res 512 --textures ktx2 --ktx-quality 90
```

| Mode (`--textures` / MCP `textures`) | Albedo & Emissive (sRGB) | Normal, ORM & Extension Maps (Sheen, Clearcoat, Anisotropy, Specular, Transmission/Volume) | Best For |
|---|---|---|---|
| `png` *(default)* | Lossless PNG | Lossless PNG | Core glTF 2.0 universal compatibility |
| `ktx2` *(smart hybrid)* | **ETC1S + BasisLZ** (5×–10× smaller) | **UASTC 4×4 + Zstd** (artifact-free) | Default game/web delivery — sharp normals and independent ORM channels with compact color maps |
| `uastc` | **UASTC 4×4 + Zstd** | **UASTC 4×4 + Zstd** | Hero close-up props, fast encoding, highest fidelity |
| `etc1s` | **ETC1S + BasisLZ** | **ETC1S + BasisLZ** | Smallest download size for distant/background props |

- **Why hybrid `ktx2` matters**: Linear normal maps suffer visible block faceting under ETC1S, and packed ORM maps store uncorrelated channels (`R=AO`, `G=Roughness`, `B=Metallic`) that bleed across ETC1S's shared RGB codebook. Using UASTC 4×4 + Zstd for linear data maps and ETC1S + BasisLZ for sRGB albedo/emissive preserves specular highlight quality while cutting `.glb` size dramatically.
- **Per-material `ktx=` override**: Under `--textures ktx2`, individual materials can opt into a specific codec via `pbr(..., ktx="auto"|"uastc"|"etc1s")` or `preset(..., ktx="auto"|"uastc"|"etc1s")`:
  - `ktx="auto"` *(default)*: smart per-channel hybrid (ETC1S color/emissive, UASTC normal/ORM).
  - `ktx="uastc"`: promotes all maps (including albedo and emissive) to UASTC 4×4 + Zstd for hero materials with sharp decals or text.
  - `ktx="etc1s"`: forces ETC1S + BasisLZ on all maps for low-priority background materials.
- **Global overrides**: `--textures uastc` and `--textures etc1s` override per-material `ktx=` hints across the entire export. `--ktx-quality <1..100>` (default `90`) tunes ETC1S codebook quality.
- **Mipmaps & alpha**: Every embedded KTX2 carries a full mip chain (`srgb=true` for albedo/emissive, `srgb=false, renormalize=true` for tangent normals). Opaque materials omit the alpha channel/slice automatically; `KHR_texture_transform` works seamlessly alongside `KHR_texture_basisu`.

### Performance Tip: Use `--atlas` and `--merge` for Compact Assets

- **Default (per-material full-atlas)**: Each distinct material fills 100% of its own `[0, 1]^2` UV texture set (best when hero materials each need full resolution).
- **`--atlas` (MCP `atlas: true`)**: Packs all distinct materials — and across multi-part scenes, all visible parts via `op_atlas_pack` — into **one shared `[0, 1]^2` UV atlas and one glTF material** (`<part>_atlas` or `atlas`), preserving per-part nodes/pivots/LODs while cutting texture count, VRAM, and bake time dramatically. Material boundaries stay chart-split with UV gutters and continuity guards so normals and spatial passes never bleed across materials.
- **`--merge` + `--atlas`**: Combines all visible parts into one single mesh, one primitive, and one material (1 draw call total), ideal for static game props.

## Studio Software Preview & Debug Channels

The pure-CPU Cook-Torrance GGX studio previewer renders without any GPU:

- **Views (`--view` / MCP `view`)**: `quad` (default 2×2 sheet: ISO, FRONT, RIGHT, TOP), `iso`, `front`, `back`, `right`, `left`, `top`, `ring` (8-angle 360° turntable sheet), `strip` (animation frame contact sheet via `--anim-frames 2..16`; inspect a single timestamp with `--time SEC`).
- **Debug channels (`--channel` / MCP `channel`)**:
  - `shaded` (default): Full Cook-Torrance GGX PBR with 3-point + hemisphere studio lighting and ACES filmic tonemapping
  - `clay` (alias `matcap`): Neutral sculpted clay shading with cavity and key/rim lighting (does not trigger texture baking)
  - `albedo`: Linear/sRGB base color without lighting
  - `normal`: Tangent-space / world normal visualization
  - `roughness`: Roughness channel grayscale
  - `metallic`: Metallic channel grayscale
  - `ao`: Baked hemisphere ambient occlusion grayscale
  - `sheen`: Sheen color and grazing velvet sheen map visualization
  - `clearcoat`: Clearcoat factor and roughness visualization
  - `anisotropy`: Anisotropy strength and tangent-space direction visualization
  - `specular`: Dielectric specular factor and specular color visualization
  - `transmission`: Optical transmission factor grayscale
  - `thickness`: Normalized volume thickness grayscale
  - `vcolor` (alias `mask`): Authored `COLOR_0` vertex colors / seam masks without triggering auto-bake
  - `uv`: Checker/coordinate UV layout inspection

Non-`shaded` debug channels trigger baking automatically if `bake_res` was omitted.
