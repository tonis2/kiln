# Materials, Smart Presets & Procedural PBR Baking

`kiln` uses the glTF 2.0 metallic-roughness PBR model. Colors are authored in display sRGB (`"#rrggbb"` or RGB/RGBA tuples) and automatically converted to linear light during baking, preview rendering, and `.glb` export. Material slot `0` is always `"default"` neutral grey.

## Unified PBR Materials & Tex-Pipe VM

Procedural materials are written as a base stage (`pbr(...)` or `preset(...)`) followed by optional pipeline stages. Every Tex-Pipe shader compiles to a zero-allocation 3D object-space bytecode program evaluated in parallel across UV texels.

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

- `pbr(color, rough=, metal=, height=, bump=, alpha=, ao=, emissive=, emissive_strength=, seed=)`
- `preset(name, color=, rust=, wear=, grime=, scratches=, scale=1.0, seed=0)`

### Pipeline Stages

Every pipeline stage accepts an optional `mask=expr` scalar expression in `[0, 1]`:

| Stage | Signature & Purpose |
|---|---|
| `layer` / `coat` | `layer(color=, rough=, metal=, height=, bump=, alpha=, ao=, emissive=, emissive_strength=, mask=)` — blend a material layer using `mask` |
| `bump` | `bump(amount, mask=)` — add micro-height detail folded into the tangent-space normal map |
| `stripe` | `stripe(axis=by, pos=0.5, width=0.1, soft=0.008, color=, rough=, metal=, bump=, emissive=, mask=)` — band along `x`/`y`/`z`/`bx`/`by`/`bz` |
| `weave` | `weave(scale=24, color_a=, color_b=, rough_a=, rough_b=, metal=, bump=, mask=)` — woven cross-hatch pattern |
| `checker` | `checker(scale=8, color_a=, color_b=, rough=, rough_b=, metal=, bump=, mask=)` — 3D checker pattern |
| `bricks` | `bricks(scale=6, mortar=0.08, vary=0.08, color=, mortar_color=, rough=, metal=, bump=, mask=)` — running-bond brick wall with recessed mortar and per-block tint, roughness, proudness, and tilt variation (`vary=0` for uniform bricks) |
| `hex` | `hex(scale=12, gap=0.08, color=, gap_color=, rough=, metal=, bump=, mask=)` — hexagonal tile/grip micro-pattern |
| `panel_lines` | `panel_lines(scale=3, width=0.02, depth=0.18, vary=0.05, color=, rough=, metal=, mask=)` — recessed mechanical panel seams with deterministic per-panel albedo and roughness modulation |
| `image` / `tex` | `image(path, scale=1.0, strength=1.0, rough=, metal=, bump=0.0, mask=1.0)` — triplanar-projected PNG or JPEG texture blending albedo (modulated by image alpha × `strength` × `mask`), optional roughness/metallic, and luminance height bump |
| `emissive` | `emissive(color, strength=1.0, mask=)` — self-illuminated emission (`strength > 1` scales HDR preview glow) |
| `alpha` | `alpha(value, mask=)` — opacity in `[0, 1]` |

### Legacy Flat Modifiers & Assignment

Flat glTF material chains remain supported: `color("#rrggbb") | metallic(m) | roughness(r) | alpha(a) | double_sided(true)`.

Assign materials to whole parts or selected faces, either by name or inline:

```python
body | mat(crate_paint)
hub  | mat(preset("weathered_copper") | hex(scale=14))
wall | mat(pbr("#8a4b38") | bricks(scale=5), faces=sides)
cap  | color("#cc3322", faces=top)
```

## Smart Material Presets (13 Built-ins)

All 13 presets evaluate seamlessly in 3D Y-up object space (no UV seam discontinuities) and react automatically to baked AO, convex `edge_wear`, concave `cavity`, and signed `curvature`. List them anytime with `kiln presets`.

| Preset Name | Surface Character |
|---|---|
| `rusted_steel` | Brushed steel with cavity-driven pitted iron-oxide rust blooms |
| `painted_metal` | Satin industrial paint with chipped edges revealing scratched steel |
| `brushed_steel` | Anisotropic directional brushed steel with micro-scratches and oiled crevices |
| `weathered_copper` | Warm metallic copper with matte teal verdigris patina in cavities and streaks |
| `anodized_aluminum` | Bead-blasted anodized aluminum with bright raw metallic edge scuffs |
| `rally_paint` | Automotive paint with orange-peel clearcoat, chipped edges, and lower-Y road grime |
| `cast_iron` | Rough dark sand-cast pitted iron with burnished metallic edges |
| `concrete` | Poured architectural concrete with aggregate pores, mottling, and damp moss |
| `oak_wood` | 3D cylindrical oak growth rings with anisotropic wood fiber grain and satin varnish |
| `rubber_tire` | Matte dark vulcanized rubber with micro-pebble grain and lower-Y road dust |
| `stone_brick` | 3D triplanar running-bond dressed stone blocks with recessed mortar and moss |
| `fabric` | 3D woven cloth cross-hatch fibers with soft roughness and fold variation |
| `stylized_paint` | Painterly hand-brushed color modulation with crisp edge rim highlights and cavity shading |

## Tex-Pipe Context Variables, Math & 3D Noises

Any scalar parameter inside a Tex-Pipe stage (such as `rough=`, `bump=`, or `mask=`) can reference these built-in inputs and functions:

- **3D position**: `x`, `y`, `z` (world/object-space meters)
- **Normalized bounding box (`[0, 1]`)**: `bx`, `by` (height along `+Y`), `bz`
- **Unit surface normal**: `nx`, `ny` (`+1` facing straight up), `nz`
- **Baked geometry masks**: `ao` (raytraced contact ambient occlusion), `edge_wear` (alias `wear`, convex edge proximity), `cavity` (concave crevice mask), `curvature` (alias `curv`, signed multi-scale geometric mean curvature in `[-1, 1]`, `+` convex ridges, `-` concave grooves)
- **Texture coordinates**: `u`, `v`
- **Math functions**: `sin`, `cos`, `abs`, `sqrt`, `floor`, `ceil`, `fract`, `pow`, `min`, `max`, `step`, `clamp`, `lerp` / `mix`, `smoothstep`
- **3D procedural noises**:
  - `perlin(scale)` — 3D gradient Perlin noise
  - `fbm(scale, oct=4)` — fractal Brownian motion
  - `ridged(scale, oct=4)` — ridged multifractal noise (cracks, wear edges, rock veins)
  - `warped(scale, warp=0.65)` — domain-warped organic noise
  - `worley(scale)` / `worley_edge(scale)` — cellular Voronoi distance / cell borders
  - `cell_id(scale=4.0, seed=0)` — deterministic per-cell Worley/Voronoi hash in `[0, 1]`
  - `drips(scale=4.0, length=1.0, seed=0)` — vertical `-Y` gravity weathering streak mask
  - `brushed(sx, sy, sz)` — anisotropic stretched brushing noise
  - `scratches(scale)` — sharp procedural surface scratches

> **Image Path Sandbox**: Relative `image(...)` paths resolve against the executing `.kiln` script directory (`base_dir`). When running under an MCP `sandbox_root`, absolute paths and `..` traversal segments are rejected cleanly at compile time.

## UV Mapping & MikkTSpace Tangents

Parts lacking UVs are automatically unwrapped when baked: single-material parts pack into `[0, 1]^2`, while **multi-material parts (and `--merge` multi-material scenes) automatically run per-material full-atlas UV packing** so each distinct material fills 100% of its own `[0, 1]^2` UV atlas rather than competing for space in one cramped shared layout. Parts that already have explicit UVs from `unwrap()`, `uv_project()`, or `atlas()` preserve their single-atlas layout untouched. Use explicit UV operators when you want custom seams, projection, or shared atlases:

```python
mesh | unwrap(angle=45.0, margin=0.01)            # conformal LSCM unwrap + skyline pack into [0,1]^2
mesh | uv_project(mode="box", scale=1.0, axis=y)  # parametric projection: "box", "planar", "cylindrical"
atlas(parts=[], angle=45.0, margin=0.01)          # pack listed parts (or all visible) into a shared [0,1]^2 atlas
```

During baking and `.glb` export, `kiln` computes per-vertex **MikkTSpace `TANGENT`** attributes (`float4` with bitangent sign) so tangent-space normal maps render consistently in `three.c3`, Blender, and glTF viewers.

## Multi-Threaded Baking & `--merge` Atlas Best Practices

The baking pipeline runs across up to 8 worker threads (`res` in `32..2048`, default `512` for `kiln bake`):

1. **UV-space geometry rasterization**: World position, smooth normal, MikkTSpace tangent, `[0, 1]` bbox coordinates, and multi-scale signed geometric curvature in glTF UV space (filtered per material when per-material full-atlas mode is active).
2. **Shared `TriBVH` contact baking**: Builds a single scene `TriBVH` occluder shared across all parts and materials to raytrace hemisphere ambient occlusion (`--ao-samples`, default `32`; `0` disables AO), sharp convex `edge_wear` (`35°` default crease), concave `cavity`, and signed `curvature`, cached across edits via geometry + material-filter + occluder hashing.
3. **Tex-Pipe synthesis & UV-Jacobian Scharr normals**: Pass 1 evaluates compiled shaders per material and records scalar micro-height; Pass 2 converts micro-height into texel-sharp OpenGL tangent-space normal maps via 2×2 UV→(T,B) Jacobian inversion with a 3×3 Scharr kernel on continuous interiors (falling back to centered 3D finite differences at UV island boundaries and seams), followed by 8-pass bias-free UV gutter dilation to prevent mipmap bleeding.
4. **Packed glTF maps**: Embeds PNG textures directly in `.glb` (and optionally writes `albedo.png`, `orm.png` with `R=AO, G=Roughness, B=Metallic`, `normal.png`, and `emissive.png` to `--maps-dir`).

### Performance Tip: Use `--merge` for Multi-Part Props

Without `--merge`, baking synthesizes a separate texture set per part and per material. Passing `--merge` combines all visible parts into one glTF node with one full `[0, 1]^2` UV atlas per distinct material (sharing a single `TriBVH` occluder), cutting both bake time and runtime draw calls while preserving full texture resolution for every material.

## Studio Software Preview & Debug Channels

The pure-CPU Cook-Torrance GGX studio previewer renders without any GPU:

- **Views (`--view` / MCP `view`)**: `quad` (default 2×2 sheet: ISO, FRONT, RIGHT, TOP), `iso`, `front`, `back`, `right`, `left`, `top`.
- **Debug channels (`--channel` / MCP `channel`)**:
  - `shaded` (default): Full Cook-Torrance GGX PBR with 3-point + hemisphere studio lighting and ACES filmic tonemapping
  - `albedo`: Linear/sRGB base color without lighting
  - `normal`: Tangent-space / world normal visualization
  - `roughness`: Roughness channel grayscale
  - `metallic`: Metallic channel grayscale
  - `ao`: Baked hemisphere ambient occlusion grayscale
  - `uv`: Checker/coordinate UV layout inspection

Non-`shaded` debug channels trigger baking automatically if `bake_res` was omitted.
