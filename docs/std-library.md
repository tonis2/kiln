# Standard Library Catalog (`std/`)

`kiln` ships with 22 parametric, watertight 2-manifold macros organized into three importable `.kiln` modules (`std/hardware.kiln`, `std/arch.kiln`, and `std/organic.kiln`). All dimensions are in native right-handed **Y-up** meters.

```python
import "std/hardware.kiln"
import "std/arch.kiln"
import "std/organic.kiln"
```

---

## `std/hardware.kiln` (8 Macros)

Parametric fasteners, brackets, latches, handles, and mechanical wheels.

| Macro & Signature | Geometry & Orientation |
|---|---|
| `hex_bolt(r=0.04, head_h=0.05, shaft_r=0.022, shaft_h=0.14)` | Beveled 6-sided hex head unioned with chamfered shaft; seating face under the head lies at `y = 0` (head `+Y`, shaft `-Y`) |
| `rivet(r=0.025, h=0.018)` | Lathe-turned domed rivet head seated at `y = 0`, rising to `+h` |
| `washer(outer_r=0.055, inner_r=0.026, h=0.012, segs=20)` | Flat circular washer with central through-bore, centered at the origin |
| `hex_nut(r=0.048, inner_r=0.024, h=0.036)` | Top- and bottom-chamfered hex nut with central bore, centered at the origin |
| `bracket_l(w=0.25, h=0.25, d=0.16, t=0.035)` | Structural L-bracket with beveled sharp edges, centered around the origin |
| `handle_bar(span=0.30, stand_h=0.06, bar_r=0.016)` | Swept D-shaped industrial grab handle with rounded bends; feet seated at `y = 0` |
| `crate_latch(w=0.10, h=0.14, d=0.03)` | Beveled latch hasp plate with hinge barrel (`+Y`) and slotted clasp cutout |
| `wheel(r=0.35, width=0.22, hub_r=0.16, segs=24)` | Upright beveled wheel with dual-sided recessed hub dish and axle boss (axle along `X`) |

### Example

```python
import "std/hardware.kiln"

material iron = preset("cast_iron", wear=0.6)
material steel = preset("brushed_steel", wear=0.4)

bracket = bracket_l(w=0.30, h=0.30, d=0.18, t=0.04) | ground() | mat(iron)
bolts = [
  hex_bolt(r=0.025, head_h=0.03, shaft_r=0.014, shaft_h=0.06)
    | move(0.08, 0.04, z)
    | mat(steel)
  for z in [-0.045, 0.045]
] | merge()
```

---

## `std/arch.kiln` (7 Macros)

Modular architectural building blocks ready for kitbashing and level assembly.

| Macro & Signature | Geometry & Orientation |
|---|---|
| `plank(length=1.6, width=0.18, thick=0.035, bevel_w=0.005)` | Beveled timber plank (length `X`, thickness `Y`, width `Z`), centered at origin |
| `beam(length=2.4, w=0.16, h=0.20, bevel_w=0.012)` | Structural beveled timber/stone beam (length `X`, height `Y`, width `Z`), centered at origin |
| `column_pillar(r=0.26, h=2.6, base_w=0.68, base_h=0.24, segs=16)` | Stepped plinth, cylindrical shaft, and beveled capital unioned into one solid, grounded at `y = 0` |
| `arch_block(w=1.8, h=2.2, depth=0.45, opening_w=1.0, spring_h=1.2)` | Solid archway wall block with semicircular CSG through-opening along `Z`, grounded at `y = 0` |
| `stair_flight(steps=6, width=1.2, rise=0.18, run=0.28)` | Stepped staircase extruded cleanly along `X`, centered in `X`/`Z` and grounded at `y = 0` |
| `window_frame(w=1.0, h=1.3, depth=0.16, frame_t=0.08)` | Four-pane window frame with recessed central mullion and transom crossbar, centered at origin |
| `battlement(w=2.4, h=1.1, depth=0.45, merlons=3)` | Crenellated castle parapet wall segment with `merlons` merlons and embrasures, grounded at `y = 0` |

### Example

```python
import "std/arch.kiln"

material stone = preset("stone_brick", grime=0.5)

gate = arch_block(w=2.2, h=2.6, depth=0.5, opening_w=1.2, spring_h=1.4) | mat(stone)
parapet = battlement(w=2.2, h=0.9, depth=0.5, merlons=3) | on(gate) | mat(stone)
steps = stair_flight(steps=4, width=1.2) | move(0, 0, 0.85) | mat(stone)
```

---

## `std/organic.kiln` (7 Macros)

SDF-sculpted natural environment props (automatically QEM-decimated to game budgets) plus faceted crystal formations.

| Macro & Signature | Geometry & Orientation |
|---|---|
| `rock_boulder(r=0.6, seed=1, amp=0.12, freq=2.4, res=36, target_tris=600)` | Weathered organic boulder with FBM displacement and flat seated base at `y = 0` |
| `rock_crag(w=0.9, h=1.4, d=0.75, seed=7, res=38, target_tris=800)` | Jagged ridged stone spire with flanking rock shoulder, grounded at `y = 0` |
| `mushroom(stem_r=0.08, stem_h=0.38, cap_r=0.28, res=36, target_tris=600)` | Curved smooth-blended stem with hollowed dome cap, grounded at `y = 0` |
| `tree_trunk(r_bot=0.24, r_top=0.12, h=2.4, seed=3, res=40, target_tris=900)` | Tapered trunk with 4 flared root buttresses, 2 upper fork stubs, and ridged bark displacement, grounded at `y = 0` |
| `canopy_cluster(r=0.85, seed=5, res=36, target_tris=700)` | Stylized foliage puff built from 5 smooth-blended organic lobes and FBM displacement |
| `crystal_spire(r=0.14, h=0.75, sides=6)` | Flat-shaded faceted hexagonal crystal spire grounded at `y = 0` |
| `crystal_cluster(scale_s=1.0)` | Three angled crystal spires unioned and bisected flush onto `y = 0`, flat-shaded |

### Example

```python
import "std/organic.kiln"

material bark = preset("oak_wood", grime=0.6)
material moss = preset("stylized_paint", color="#3f6e34")
material crystal_mat = pbr(color="#154d5c", rough=0.15, metal=0.1) | emissive(color="#2af2ff", strength=3.0)

trunk = tree_trunk(r_bot=0.26, r_top=0.13, h=2.4, seed=9) | mat(bark)
foliage = canopy_cluster(r=1.0, seed=12) | move(0, 2.55, 0) | mat(moss)
boulder = rock_boulder(r=0.55, seed=4) | move(1.1, 0, 0.5)
crystals = crystal_cluster(scale_s=0.7) | move(-0.9, 0, 0.4) | mat(crystal_mat)
```
