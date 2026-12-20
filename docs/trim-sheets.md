# Trim Sheets & Albedo Vertex Colors

A practical guide to authoring, packing, modeling for, and tinting **trim sheets** in `.kiln` — so barrels, crates, doors, shutters, beams, fences, and hardware all share one or two crisp `.ktx2` textures instead of dozens of bespoke maps.

---

## 1. Pure Trim Strips vs. Bespoke Panels

A good trim sheet is built from **reusable edge-to-edge strips**, not finished one-off prop faces:

- **Do:** fill each horizontal band with a single continuous, horizontally seamless material strip with chamfered top and bottom borders (`oak_plank`, `chestnut_plank`, `dark_beam`, `pale_pine`, `iron_hoop`, `wrought_iron`, `rusted_iron`, `aged_brass`). Every plank strip can serve barrel staves, crate slats, door boards, shutters, benches, carts, and timber beams.
- **Avoid:** baking a whole crate side (with outer square frame + diagonal brace) or whole door into the sheet. Those only fit one prop shape and waste atlas space.
- **Include one neutral strip:** keep a pale, desaturated wood strip (`pale_pine`) so `tint(...)` and `vcolor_jitter(...)` can shift props warm, cool, dark, or sun-bleached without adding extra textures.

Example pure-strip `1024×1024` layout (4 × `256 px` bands):

| Band | `v` range | `wood_trim.ktx2` (dielectric) | `iron_trim.ktx2` (metal + rust) |
| --- | --- | --- | --- |
| 0 | `0.00..0.25` | `oak_plank` — warm honey beveled board | `iron_hoop` — riveted hammered iron band |
| 1 | `0.25..0.50` | `chestnut_plank` — medium weathered board | `wrought_iron` — clean hammered iron band |
| 2 | `0.50..0.75` | `dark_beam` — deep walnut adze-hewn beam | `rusted_iron` — weathered rust-bloom band |
| 3 | `0.75..1.00` | `pale_pine` — neutral strip for tinting | `aged_brass` — burnished brass molding |

---

## 2. Packing Trim Sheets as `.ktx2`

Match `kiln`'s `three.layers` metadata so `load_mat(...)` unpacks PBR maps automatically:

- **Dielectric sheet (2 layers, UASTC 4×4 + Zstd, full mip chain):**
  - Layer 0 (`srgb`): `rgb=basecolor a=height`
  - Layer 1 (`linear`, normal-renormalized mips): `rgb=normal a=roughness`
  - KVD: `three.layers=srgb rgb=basecolor a=height; linear rgb=normal a=roughness`
- **Metallic sheet (3 layers, UASTC 4×4 + Zstd, full mip chain):**
  - Layer 0 (`srgb`): `rgb=basecolor a=height`
  - Layer 1 (`linear`, normal-renormalized mips): `rgb=normal a=roughness`
  - Layer 2 (`linear`): `rgb=orm` (`R=ao`, `G=roughness`, `B=metallic`)
  - KVD: `three.layers=srgb rgb=basecolor a=height; linear rgb=normal a=roughness; linear rgb=orm`

Authoring quality checklist:
1. **OpenGL tangent normals:** `+X` right, **`+Y` up**, `+Z` out (top slope of a raised dome is bright green/cyan, bottom is dark magenta/blue).
2. **Compute blur/normals periodically along `U`:** wrap horizontally when deriving heights, normals, and AO for full-width strips so mipmaps and seams never crease.
3. **Level horizontal vignette:** flatten gentle left-to-right brightness falloff in AI-generated or painted strips before cosine-crossfading the seam; otherwise a subtle dark band repeats every tile.
4. **Mask rust/patina in ORM:** bare iron/brass should stay metallic (`~0.88–0.95`) with lower roughness (`~0.24–0.52`), while rust blooms and dark patina grooves drop metallic low (`~0.06–0.22`) and raise roughness (`~0.80–0.94`).
5. **Keep strip aspect reasonable:** round rivets and hammer dimples must stay circular inside their band (e.g. tile a `16:9` riveted strip `2×` horizontally into `1024×256` rather than squashing it `2.25×` wide).

---

## 3. Declaring `trim_sheet(...)`

Put shared `trim_sheet(...)` declarations in one leaf file (e.g., `materials.kiln`) imported by your prop modules:

```kiln
wood_trim = trim_sheet(
  load_mat("assets/wood_trim.ktx2", mode="uv", normal_strength=1.0, tileable=true),
  size=(1024, 1024),
  meters=1.6,
  pad_px=3,                 # explicit cross-axis mip gutter in pixels (requires size=); pad_uv= always in UV units
  regions={
    oak_plank:      strip(v=(0.00, 0.25), meters=1.6),
    chestnut_plank: strip(v=(0.25, 0.50), meters=1.6),
    dark_beam:      strip(v=(0.50, 0.75), meters=1.8),
    pale_pine:      strip(v=(0.75, 1.00), meters=1.6),
  }
)

iron_trim = trim_sheet(
  load_mat("assets/iron_trim.ktx2", mode="uv", normal_strength=1.0, tileable=true),
  size=(1024, 1024),
  meters=1.2,
  pad=3,
  regions={
    iron_hoop:    strip(v=(0.00, 0.25), meters=1.2),
    wrought_iron: strip(v=(0.25, 0.50), meters=1.2),
    rusted_iron:  strip(v=(0.50, 0.75), meters=1.2),
    aged_brass:   strip(v=(0.75, 1.00), meters=1.2),
  }
)
```

Key behaviors:
- **Padding rule:** full-width `strip(v=(v0, v1))` pads **only `V`**, never `U`, so horizontal tiling stays seamless across `U = 1`.
- **Other region constructors:** `rect(u0, v0, u1, v1, pad=-1, pad_px=, pad_uv=, px=false)` for bounded sub-regions, `strip(u=(u0, u1), ...)` for vertical strips, and `cell(col, row, w=1, h=1, mode="rect", pad=-1, pad_px=, pad_uv=)` with `grid=(cols, rows)` (`row=0` at top `V = 0`). Use explicit `pad_px=` (always pixels, requires `size=`) or `pad_uv=` (always UV) across `trim_sheet`, `strip`, `rect`, `cell`, and `trim` to avoid unit ambiguity; legacy `pad=` keeps existing defaults (`trim_sheet`=px, region=follows `px`/`units`, `trim`=UV). Set `px=true` or `units="px"` to author coordinates in pixels.
- **Lazy spec topic:** run `kiln spec --topic trim` (or MCP `inspect(topic="trim")`; aliases `trim_sheet`, `trim_sheets`, `vcolor`) for the compact trim-sheet and albedo vertex-color reference.
- **Inspection:** `sheet.material`, `sheet.regions`, `sheet.size`, `sheet.meters`, `sheet.grid`, `sheet.<name>` / `sheet["<name>"]`, and `len(sheet)`.
- **One-off mapping:** omit the sheet with `mesh | trim(rect=(u0, v0, u1, v1), ...)` or `mesh | trim(strip=(v0, v1), axis="u", meters=1.0, ...)`.

---

## 4. Modeling Geometry for Trim Sheets

To make a prop look constructed out of individual beveled boards from one sheet, **model the board seams as simple geometry and map each board's faces straight onto a strip**.

### Recipe A — Coopered Barrel (Straight Stave → Map → Bulge)

A single welded `lathe(...)` barrel can map individual staves cleanly with `proj="column"` (alias `"stave"`), or you can build **one straight 3-segment trapezoidal stave**, map it straight onto one plank strip with `rot=90` so its chamfered borders hug the stave edges, duplicate it radially with per-stave U-offsets and color jitter, then run `deform("bulge", ...)` — or pass `origin=(0, 0, 0)` to bulge a single off-center stave directly around the barrel axis:

```kiln
def wooden_barrel(r=0.31, h=0.84, wood="oak_plank", rusted=false) {
  n_staves = 12
  half_a = 180.0 / n_staves
  r0 = r * 0.80
  bulge_amt = 0.25
  st_t = max(0.036, r * 0.14)
  z_out = r0 * cos(rad(half_a))
  z_in = z_out - st_t
  hw_out = r0 * sin(rad(half_a)) + 0.0025
  hw_in = max(0.01, (r0 - st_t) * tan(rad(half_a)))

  stave_sec = [(-hw_in, z_in), (hw_in, z_in), (hw_out, z_out), (-hw_out, z_out)]
  stave_base = loft(
    [(0.0, stave_sec), (h * 0.30, stave_sec), (h * 0.70, stave_sec), (h, stave_sec)],
    closed_caps=true, axis=y, align=false
  )
    | flat()
    # rot=90 sends stave height along tiling U (grain vertical) and width across V (bevels on edges)
    | trim(wood_trim, wood, proj="planar", axis=z, rot=90, fit="meter", apply_mat=true)
    | trim(wood_trim, wood, faces=top + bottom, proj="planar", axis=y, fit="meter", apply_mat=true)

  base_tint = (wood == "pale_pine") ? "#d8bc96" : "#ffffff"
  staves = merge([
    stave_base
      | uv_transform(offset=(i * 0.29 + h * 0.37, 0.0))
      | vcolor_jitter(val=0.14, hue=0.03, sat=0.10, seed=i * 17 + round(r * 100), by="part")
      | rot(0, i * (360.0 / n_staves), 0)
    for i in range(n_staves)
  ])
    | deform("bulge", axis=y, amount=bulge_amt, subdivs=0)
    | tint(base_tint, strength=1.0, blend="mul", sharp=false)
    | vcolor_ao(strength=0.28, radius=r * 0.50, blur=1)
    | tag("trim_wood")

  # Flat recessed lid slightly below the stave rim
  lid = cyl(r0 * 0.96, 0.042, segs=n_staves)
    | flat() | rot(0, half_a, 0) | move(0, h - 0.065, 0)
    | trim(wood_trim, wood, proj="planar", axis=y, fit="meter", apply_mat=true)
    | tint(base_tint, strength=1.0, blend="mul", sharp=false)
    | tag("trim_wood")

  # Riveted iron hoops (tile= keeps rivets perfectly circular — see section 5!)
  hoop_reg = rusted ? "rusted_iron" : "iron_hoop"
  hoop_h = max(0.068, h * 0.092)
  hoops = merge([
    (
      cone(
        r0 * (1.0 + bulge_amt * sin(rad(max(0.02, ht - hoop_h * 0.5 / h) * 180.0))) + 0.013,
        r0 * (1.0 + bulge_amt * sin(rad(min(0.98, ht + hoop_h * 0.5 / h) * 180.0))) + 0.013,
        hoop_h, segs=n_staves
      )
        | cut(cone(
            r0 * (1.0 + bulge_amt * sin(rad(max(0.02, ht - hoop_h * 0.5 / h) * 180.0))) - 0.022,
            r0 * (1.0 + bulge_amt * sin(rad(min(0.98, ht + hoop_h * 0.5 / h) * 180.0))) - 0.022,
            hoop_h + 0.06, segs=n_staves
          ))
        | flat()
        | trim(iron_trim, hoop_reg, proj="cylindrical", fit="meter", tile=3.6, apply_mat=true)
        | trim(iron_trim, "wrought_iron", faces=top + bottom, proj="box", fit="meter", apply_mat=true)
        | rot(0, half_a, 0) | move(0, h * ht, 0)
    )
    for ht in [0.22, 0.78]
  ]) | tag("trim_iron")

  merge([staves, lid, hoops]) | ground()
}
```

### Recipe B — Slatted Crates, Planks, Braces & Doors (`proj="face"`)

When each slat, corner post, brace, skid, or door plank is its own box/beam, use `proj="face", fit="meter"` so `kiln` aligns `U` along each face's longest edge and locks `V` inside the plank's chamfered borders automatically:

```kiln
slats = merge([
  box(w + 0.012, slat_h * 0.88, 0.034)
    | bevel(all, 0.006, segs=1)
    | move(0, 0.07 + (i + 0.5) * step_h, sz * (d * 0.5))
  for sz in [-1, 1] for i in range(n_slats)
])
  | trim(wood_trim, "oak_plank", proj="face", fit="meter", apply_mat=true)
  | uv_jitter(offset=(1.0, 0.0), seed=7)         # slide U along the strip only!
  | vcolor_jitter(val=0.14, hue=0.025, sat=0.08, by="island")
  | tag("trim_wood")
```

For iron straps on doors and corner brackets on crates, apply the same pattern with `iron_trim` and `"iron_hoop"` / `"rusted_iron"`, setting `tile=` so the rivets stay round.

### Projection Mode Quick Reference

| Mode | Best for | Behavior |
| --- | --- | --- |
| `auto` | Mixed selections | Planar islands use 2D PCA long-axis; 6+ sided curved islands unwrap cylindrically; 4-sided slender beams and boxy meshes fall back to per-face |
| `face` | Crate slats, door planks, braces, brackets | Each face maps independently with `U` along its longest edge (`align_long_edge=true`) |
| `planar` | Straight staves before `bulge`, flat lids | Whole selection projects onto one plane perpendicular to `axis=` |
| `cylindrical` | Barrel hoops, pipes, round trim rings | Wraps circumference in metric arc length around `axis=` with seam handling |
| `column` | Welded `lathe` / cylinder barrels and fluted columns | Groups stacked side faces per vertical column, mapping height along the strip and column width across `V` (caps use `face` basis) |
| `box` | Thick posts, small plugs/hardware | Dominant-axis projection per face in meters |
| `existing` | Remapping already-unwrapped islands | Fits current UVs per island into the target region |

---

## 5. Matching `tile=` to Band Height (Avoid Squashed Rivets)

On a strip, `V` is always stretched across the geometry's cross-axis height (`geom_h`), while `U` tiles by `meters / tile`. If `tile` is left at `1.0` with `fit="meter"` on a thin band like a barrel hoop or door strap, round rivets and hammered dimples squash horizontally into dashes (and hammered iron can even read like wood grain).

Prefer **`fit="square"`** (alias `"proportional"`) to compute exact 1:1 texel density automatically (respecting `sheet_aspect` and `tile=`), or compute `tile=` explicitly with `fit="meter"`:

```text
tile = region_meters / (geom_band_height * strip_aspect)
```

Example: `iron_hoop` is `1024×256` (`strip_aspect = 4.0`) with `meters = 1.2`:
- Barrel hoop (`0.08 m` tall): `1.2 / (0.08 * 4.0) = 3.75` (used `3.6`).
- Door strap (`0.064 m` tall): `1.2 / (0.064 * 4.0) = 4.69` (used `4.5`).
- Crate corner bracket (`0.048 m` tall): `1.2 / (0.048 * 4.0) = 6.25` (used `4.8` for slightly larger rivets).

---

## 6. Breaking Repetition With Vertex Colors (`COLOR_0`)

All albedo vertex-color ops switch the mesh to `TINT` mode (neutral white `{1, 1, 1, 1}` when merging with untinted meshes and inside GLB `merge_all`), convert sRGB hex/tuples to linear automatically, and preview in software renders:

- `tint(color, strength=1, blend="mul|replace|add|mix", sharp=true, faces=, tag=)` — tints selected faces. Keep `sharp=true` on multi-material or adjacent-board boundaries so shared vertices split and colors never bleed.
- `vcolor_jitter(val=0.12, hue=0, sat=0, seed=0, by="island|face|part", sharp=true, faces=, tag=)` — deterministic per-board/per-stave/per-part variation kept in `(0, 1]` before sRGB→linear conversion so bright boards never clip to white.
- `vcolor_ao(strength=0.45, radius=0.35, blur=1, faces=, tag=)` — bakes soft crevice darkening into `COLOR_0` at zero texture cost (`0.25–0.35` stays readable in warm/shaded scenes; `0.45` works well on slatted crates).
- `vcolor_grad(bottom, top, axis=y, lo=0, hi=1, strength=1, blend="mul", faces=, tag=)` — ground-grime or sun-bleaching gradient; computes a combined bounding box across all children on `group(...)`.

Low-level UV helpers that pair well with strips:
- `uv_jitter(offset=(1.0, 0.0), flip_u=true, ...)` — pass `(du, 0.0)` so `V` **never** drifts out of a strip.
- `uv_transform(scale=, offset=, rot=, flip_u=, flip_v=, pivot=, center=, faces=, tag=)` — shift or flip a stave's grain along `U` without disturbing `V`.
- `uv_project(..., scale=(su, sv), rot=, flip_u=, flip_v=, faces=, tag=)` — project only matched faces without wiping unselected UVs.

---

## 7. Pitfalls Checklist

- **Protect trim-mapped faces from scene-wide material passes:** tag them with dedicated names like `"trim_wood"` and `"trim_iron"` so helpers like `apply_plaza_mats()` (`mat(..., faces=by_tag(...))`) don't overwrite the trim sheet material.
- **Don't mix `MASK` and `TINT` on one mesh:** `paint_vcolor(...)` defaults unpainted vertices to `{0, 0, 0, 1}` for shader layer masks (`overlay(..., mask="vcolor.r")`), whereas `tint`/`vcolor_*` use `{1, 1, 1, 1}` for albedo multiplication. Keep them on separate meshes/parts.
- **Check `.glb` material deduplication:** verify in the exported `.glb` JSON that all props referencing `wood_trim` share **1** material and all props referencing `iron_trim` share **1** material.
- **Inspect close-up lit renders:** sloped metallic hoops reflect different sky/ground hemispheres (`ny > 0` catches warm sky; `ny < 0` catches cool shadow bounce), and vertical squash from too-small `tile=` is immediately visible up close.
