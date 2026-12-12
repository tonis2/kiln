<*
 Progressive, token-efficient `.kiln` language documentation for AI agents.

 Agents request only the topic they need (`core`, `modeling`, `booleans`, `sculpt`, `selectors`,
 `curves`, `deform`, `materials`, `tex_nodes`, `presets`, `uv`, `expressions`, `mcp`) rather than
 loading the entire reference up front.
*>
module kiln::lang;

const String SPEC_CORE =
`# .kiln Core Reference
Conventions: right-handed Y-up (+Y up, +Z forward, +X right), 1.0 = 1 meter, angles in degrees.

## Statements
  name = expr                 # bind variable or named scene part (_name stays temporary)
  material name = expr        # define PBR material (or material name { ... } node graph)
  def fn_name(a, b=1.0) = expr # reusable parametric/shader macro (or { ... } block)
  import "std/hardware.kiln"  # load shared macros/materials from std/ or relative path
  expr                        # standalone call or command (del, hide, show, checkpoint, rollback, undo)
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
  flange  = plate | cut(cyl(0.08, 0.5), at=[(cos(rad(i*60))*0.5, 0, sin(rad(i*60))*0.5) for i in range(6)])

Topics: core (default), modeling, booleans, sculpt, selectors, curves, deform, materials, tex_nodes, presets, uv, expressions, mcp.`;

const String SPEC_MODELING =
`# .kiln Modeling Reference
All geometry runs in double precision and preserves watertight outward CCW winding.

## Primitives & Import
  box(s) / box(w, h, d)              # centered cube or box (X, Y, Z)
  cyl(r, h, segs=24, axis=y)         # cylinder along axis
  cone(r, h) / cone(r_bot, r_top, h, segs=24, axis=y)
  sphere(r, segs=24, rings=16)       # UV sphere
  icosphere(r, subdiv=2)             # geodesic sphere
  torus(major, minor, major_segs=32, minor_segs=16, axis=y)
  capsule(r, h, segs=24, rings=8, axis=y) # cylinder with hemisphere caps
  plane(w, d, segs_x=1, segs_z=1)    # open quad grid in XZ plane
  load(path, weld=true, node="")     # import .glb/.gltf mesh + PBR materials

## Transforms & Assembly (pipeable or direct)
  move(x, y, z) / rot(rx, ry, rz)    # translate (m) / intrinsic XYZ Euler (deg)
  scale(s) / scale(sx, sy, sz)       # uniform or per-axis scale (mirrors keep CCW)
  align(axis, min|center|max, val=0) # snap AABB bound along x/y/z
  on(base, gap=0)                    # stack min.y onto base.max.y + gap
  ground(y=0) / center(x=true, y=false, z=true) / pivot(origin|center|base|(x,y,z))
  mirror(axis=x, keep=true, weld=true) # mirror across axis plane
  array(n, dx, dy, dz) / radial(n, r=0, axis=y)
  merge(a, b, ...)                   # combine meshes or lists of meshes
  group(k=mesh|grp, ...)             # glTF node hierarchy (move/rot/scale/ground/extras)
  extras(k=v, ...)                   # glTF node extras (str, bool, num, list) on mesh/group

## Topology & Surface Modifiers (pipeable or direct)
  extrude(faces, dist)               # extrude selected faces along normals (d= alias)
  inset(faces, amount, depth=0.0)    # inset selected faces (amt= alias; depth<0 recesses)
  bevel(edges, width, segs=1)        # chamfer (segs=1) or fillet (segs>=2; w= alias)
  shell(thickness, open=top, open_top=true) # hollow solid; open=face_sel or open_top=false
  solidify(thickness)                # thicken open surface without removing faces
  bisect(normal=(0,1,0), offset=0, clear_inner=false, cap=true) # planar cut + cap
  subsurf(levels=1, crease=false, angle=45) # Catmull-Clark subdivision
  subdivide(levels=1)                # linear quad subdivision
  decimate(ratio=0.5, target_tris=0, ...) # QEM edge-collapse (see "sculpt")
  cull_contacts([other], eps=0.002)  # drop 100%-covered flush contact faces
  smooth(angle=35) / flat()          # crease-angle smooth or flat shading
  mat(name, faces=...) / color(hex, faces=...) # whole-mesh or per-face material assignment
  collider("none|box|sphere|capsule|convex|quickhull|mesh") # per-part .glb physics collider

## Booleans (CSG; see topic "booleans")
  add(other, at=..., merge_coplanar=true)       # manifold union (alias: union)
  cut(other, at=..., merge_coplanar=true)       # manifold subtract (aliases: subtract, diff)
  intersect(other, at=..., merge_coplanar=true) # manifold intersection (alias: common)
  simplify_coplanar(tol=0.5)                    # merge coplanar faces (alias: merge_coplanar)

See also: booleans, sculpt, selectors, curves, deform, materials, presets, uv.`;

const String SPEC_BOOLEANS =
`# .kiln Booleans (CSG) Reference
Exact double-precision manifold CSG preserving per-face materials, outward CCW winding,
and watertight 2-manifold topology. All boolean ops are pipeable (a | op(b)) or direct (op(a, b)).

## Operators
  add(other, at=..., merge_coplanar=true)       # union (a U b); alias: union
  cut(other, at=..., merge_coplanar=true)       # difference (a \ b); aliases: subtract, diff
  intersect(other, at=..., merge_coplanar=true) # intersection (a n b); alias: common
  simplify_coplanar(tol=0.5)                    # merge coplanar faces into clean n-gons; alias: merge_coplanar

## Operands & Placement (at=)
  other             Mesh expression or string name of an existing scene part (e.g. cut("bolt"))
  at=(x, y, z)      Shift a copy of 'other' by (x, y, z) before applying the boolean
  at=[(x,y,z), ...] Batch multiple instances via list comprehensions:
                      add/cut group disjoint offsets into fast batched CSG passes;
                      intersect applies each offset sequentially.
  merge_coplanar    True (default) simplifies coplanar same-material regions into clean n-gons
                    so downstream bevel(sharp, ...) works cleanly; false keeps raw triangulation.

## Examples
  flange = box(1.6, 0.2, 1.6)
    | bevel(vertical, 0.18, segs=3)
    | cut(cyl(0.32, 0.6))
    | cut(cyl(0.08, 0.6), at=[(cos(rad(i * 60)) * 0.56, 0, sin(rad(i * 60)) * 0.56) for i in range(6)])
  dice    = box(1.0) | intersect(sphere(0.68))
  bracket = box(1.2, 1.2, 0.4) | cut(box(0.8, 0.8, 0.8), at=(0.3, 0.3, 0)) | bevel(sharp, 0.04, segs=2)

## Requirements & Rollback
  Both operands must be watertight 2-manifold solids (open meshes like plane() fail cleanly
  with "boolean requires watertight manifold meshes" and roll back the scene transactionally).`;

const String SPEC_SCULPT =
`# .kiln SDF Sculpting & QEM Decimation Reference
Build organic blended solids as analytic SDF graphs, extract watertight 2-manifold meshes
via Marching Tetrahedra, then simplify to exact game-asset budgets with QEM decimation.

## SDF Primitives (all centered at origin in Y-up meters)
  sdf_sphere(r=0.5)
  sdf_box(s) / sdf_box(w, h, d)               # full dimensions matching box()
  sdf_round_box(s, r=0.05) / sdf_round_box(w, h, d, r=0.05)
  sdf_capsule(r=0.25, h=1.0)                  # vertical Y-up capsule
  sdf_capsule(a, b, r=0.25)                   # 3D segment capsule from a=(x,y,z) to b=(x,y,z)
  sdf_taper_capsule(a, b, r0, r1)             # exact round-cone capsule (or vertical (r0, r1, h))
  sdf_chain([(pt, r), ...], k=0.0)            # multi-joint tapered limb/tail chain (or (x,y,z,r))
  sdf_torus(major=0.5, minor=0.15)            # ring in XZ plane
  sdf_ellipsoid(rx, ry, rz)                   # semi-axis radii (or 3-tuple)
  sdf_cone(r, h) / sdf_cone(r_bot, r_top, h)
  sdf_cyl(r=0.5, h=1.0)
  sdf_plane(normal=(0,1,0), offset=0)         # half-space (combine via intersect/ssub)

## SDF Combinators (pipeable a | op(b, ...) or direct op(a, b, ...))
  smin(other, k=0.1, at=...)                  # smooth union (alias: sdf_union)
  ssub(other, k=0.1, at=...)                  # smooth subtract (alias: sdf_sub)
  smax(other, k=0.1, at=...)                  # smooth intersect (alias: sdf_intersect)
  add/union, cut/subtract/diff, intersect/common  # overloaded on SDF with default k=0.0
  # at=(x,y,z) or at=[(x,y,z), ...] offsets 'other' before combining.

## SDF Modifiers (pipeable or direct)
  move(x, y, z) / rot(rx, ry, rz) / scale(s | sx, sy, sz)
  mirror(axis=x)                              # symmetric reflection across axis plane
  shell(thickness) / sdf_shell(thickness)     # hollow wall of given thickness
  sdf_round(radius)                           # smooth outward inflation by radius
  sdf_displace(amp=0.05, freq=3.0, octaves=3, seed=0, ridged=false)  # or displace(...)
  sdf_garment(offset=0.015, thickness=0.015, mask=..., flare=0.0, k=0.008) # clothing/armor shell

## Extraction & QEM Decimation
  sdf_mesh(res=48, voxel_size=0, iso=0, project=2, angle=60)  # res 8..384; aliases: to_mesh, sculpt
  decimate(ratio=0.5, target_tris=0, max_error=0, preserve_boundary=true,
           preserve_uv=true, preserve_materials=true, angle=35, focus=[])
    # Positional shorthand: decimate(0.3) sets ratio; decimate(1200) sets target_tris.
    # focus=[((x,y,z), radius, weight), ...] boosts QEM error inside spheres (e.g. head/face).

## Example
  rock = sdf_ellipsoid(0.6, 0.45, 0.5)
    | smin(sdf_sphere(0.35), k=0.14, at=(0.35, 0.15, 0.1))
    | sdf_displace(amp=0.06, freq=3.5, octaves=4, seed=7, ridged=true)
    | sdf_mesh(res=56)
    | decimate(target_tris=1200)
    | ground()`;

const String SPEC_SELECTORS =
`# .kiln Selectors Reference
Selectors work as bare identifiers, strings, or constructor calls in native Y-up coordinates.

## Face Selectors (extrude, inset, shell open=, mat/color faces=)
  all                                # every face
  top / bottom / front / back / right / left # +/-Y, +/-Z, +/-X facing (dot > 0.7)
  sides                              # non-top, non-bottom faces (|n.y| <= 0.7)
  by_normal((nx, ny, nz), angle=30)  # faces within angle deg of normal (or nx, ny, nz)
  by_box((minx, miny, minz), (maxx, maxy, maxz)) # faces whose centroid lies inside AABB
  by_mat(mat_or_name)                # faces currently assigned a material or name

## Edge Selectors (bevel)
  all                                # every manifold edge
  vertical / horizontal              # |dy|/len > 0.7 or < 0.3
  top_rim / bottom_rim               # edges bordering top or bottom faces
  outer_rim                          # boundary + convex sharp edges (>= 30 deg)
  sharp / "sharp:45" / sharp(deg=30) # interior edges with dihedral >= deg
  boundary                           # open boundary edges (1 incident face)

## Per-Face Material Assignment
  chassis | mat(glass, faces=front) | mat(trim, faces=by_box((-1,0,-1), (1,0.2,1)))
  body | color("#ff4422", faces=by_normal((0, 1, 0), angle=20))`;

const String SPEC_CURVES =
`# .kiln Curves & 2D/3D Builders Reference
Curve evaluators return a list of 3-tuples (x, y, z) usable directly in sweep() or deform("curve").

## Curve Sampling
  bezier(pts, segs=24)               # arbitrary-degree De Casteljau Bezier (segs+1 pts)
  spline(pts, segs=24, closed=false) # centripetal Catmull-Rom spline (segs pts if closed)

## Solid Builders (all watertight with automatic outward CCW winding)
  extrude2d(outer, h0, h1, holes=[], axis=y) # extrude 2D polygon + holes from h0 to h1
  extrude2d(outer, height, holes=[], axis=y) # 2-arg height shorthand (h0=0, h1=height)
  lathe(profile, segs=32, angle=360, axis=y) # revolve 2D (radius, height) list around axis
  loft(sections, closed_caps=true, closed_loop=false, axis=y)
    # 2D: [(h0, pts2d_0), ...] along axis; 3D: [pts3d_ring_0, ...] (auto-resampled & twist-aligned)
  sweep(profile, path, scale_end=1.0, twist=0.0, closed=false)
    # sweep 2D profile along 3D path using twist-free Bishop frames

## External Asset Import
  load(path, weld=true, node="")     # load .glb/.gltf into PolyMesh; pipe into any op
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
`# .kiln Materials & Tex-Pipe
glTF 2.0 PBR (sRGB display colors; slot 0 is "default").

## Tex-Pipe Syntax (Base + Stages)
material crate = pbr("#434f3a", rough=.46, metal=.18)
  | panel_lines(scale=3, width=.03, depth=.2, vary=.05)
  | layer(color="#b8c0c8", rough=.22, metal=.95, bump=-.05, mask=edge_wear)
  | emissive("#00e5ff", strength=2.5, mask=smoothstep(.84, .92, by))
material hull = preset("painted_metal", color="#3a4c5e", wear=.6, grime=.3)

## Base Stages
pbr(color,rough=,metal=,height=,bump=,normal=,normal_flip_y=,alpha=,ao=,emissive=,emissive_strength=,sheen=,sheen_rough=,
  clearcoat=,clearcoat_rough=,clearcoat_bump=,anisotropy=,anisotropy_rot=,specular=,specular_color=,
  transmission=,thickness=,attenuation_color=,attenuation_dist=,dispersion=,ior=1.5,unlit=false,double_sided=,seed=,ktx="auto|uastc|etc1s")
preset(name,color=,rust=,wear=,grime=,scratches=,scale=,seed=,ktx=) # see "presets"
load_mat(path,albedo=,normal=,orm=,rough=,metal=,ao=,height=,emissive=,tint=,layer=0,mode="uv|triplanar",
  uv_scale=,uv_offset=,uv_rot=,normal_flip_y=,normal_strength=1,bump_distance=0,bump_strength=1,double_sided=,tileable=true,ktx=)

## Pipeline Stages (optional mask=expr)
layer/coat(color=,rough=,metal=,height=,bump=,normal=,normal_flip_y=,alpha=,ao=,emissive=,sheen=,clearcoat=,anisotropy=,specular=,transmission=,thickness=,mask=)
bump(amount,mask=) | stripe(axis=by,pos=.5,width=.1,soft=.008,color=,rough=,metal=,bump=,emissive=,mask=)
weave(scale=24,color_a=,color_b=,rough_a=,rough_b=,metal=,bump=,mask=)
checker(scale=8,color_a=,color_b=,rough=,rough_b=,metal=,bump=,mask=)
bricks(scale=6,mortar=.08,vary=.08,color=,mortar_color=,rough=,metal=,bump=,mask=)
hex(scale=12,gap=.08,color=,gap_color=,rough=,metal=,bump=,mask=)
panel_lines(scale=3,width=.02,depth=.18,vary=.05,color=,rough=,metal=,mask=)
image/tex(path,scale=1,strength=1,rough=,metal=,bump=0,mode="triplanar|uv",layer=0,mask=1)
decal_proj(source,pos=,dir=,up=,size=,depth=.15,mirror_x=0,color=,rough=,metal=,bump=,opacity=1,mask=1)
emissive(color,strength=1,mask=) | alpha(value,mask=)
sheen(color,rough=.5,mask=) | clearcoat(factor=1,rough=.08,bump=0,mask=)
anisotropy(strength=.6,rot=0,mask=) | specular(factor=1,color="#fff",ior=,mask=)
transmission(factor=1,ior=,thickness=,attenuation_color=,attenuation_dist=,dispersion=,mask=)
volume(thickness=.1,attenuation_color=,attenuation_dist=,dispersion=,mask=)
ior(val) | dispersion(val) | unlit(b=true) | double_sided(b=true)

## Context, Noises & 3D Masks
Vars: x,y,z, bx,by,bz (0..1,by=Y), nx/ny/nz, bent_nx/ny/nz, ao, thickness, edge_wear (wear), cavity, curvature (curv), u,v
Math: sin,cos,abs,sqrt,floor,ceil,fract,pow,min,max,step,clamp,lerp/mix,smoothstep
Noises: perlin(s), fbm(s,oct=4), ridged(s,oct=4), warped(s,warp=.65), worley(s), worley_edge(s), cell_id(s=4), drips(s=4,length=1), brushed(sx,sy,sz), scratches(s,..), fibers(s,..)
Masks: mask_ellipsoid(center=,radii=,rot=,soft=.35,mirror_x=0), mask_capsule(a=,b=,r=.1,soft=.35,mirror_x=0)

## Flat Modifiers & Assignment
color("#rrggbb")|metallic(m)|roughness(r)|alpha(a)|sheen(c,r)|clearcoat(f,r)|anisotropy(s,rot)|specular(f,c)|transmission(t)|volume(th)|dispersion(d)|ior(n)|unlit(b)|double_sided(b)
mesh | mat(crate) | mat(preset("weathered_copper") | hex(scale=12)) | color("#cc3322", faces=top)
Node graphs ("tex_nodes"): material name { ... } / def fn(...) { ... }`;

const String SPEC_TEX_NODES =
`# .kiln Tex-Graph Nodes
## Blocks & Stdlib
material m{...} def f(a,b=1){...} # locals; out=
std/{masks,materials,characters}.kiln: mask_{edge_wear,dirt,dust,rust,ground,light,drips}; smart_{moss,rust,edge_chip,grime,stone_wall,aged_bronze,oak_planks,woven_cloth,skin,fur,cloth}; paint_eye
## Patterns (.height/.mask/.cell_id/.edge_dist/.tilt/.local_u/.local_v;seed=0)
tile_grid(scale=4,ratio=2,stagger=.5,gap=.05,bevel=.08,vary=.25)
uneven_bricks(scale=4,ratio=2,min_len=.45,max_len=1.55,gap=.05,bevel=.08,vary=.25)
voronoi(scale=4,jitter=.9,gap=.06,bevel=.1) cracks(scale=3,width=.04,depth=.8,warp=.45,oct=3)
planks(scale=3,ratio=5,stagger=.35,gap=.03,bevel=.06,vary=.3,grain=1)
weave_grid(scale=12,width=.72,stitch=1,bevel=.25,vary=.15)
wood_grain(ring_scale=18,pore_scale=140,warp=.45,splits=.25)#.tone/.height/.pores/.splits
tiler(s,cols=4,rows=4,scale=.7,jitter=.15,rot=0,rot_jitter=0,scale_jitter=.15,vary=.25,bevel=.12)
splatter(s,count=6,layers=3,density=.65,scale=.65,rot=0,rot_jitter=180,scale_jitter=.35,vary=.35,bevel=.15)#s=circle|box|hex|ring|capsule|cross|dome|scalar
## 2D SDFs, 3D Masks & Decals
sd_circle(r=.35) sd_box(w=.5,h=.5,r=0) sd_ring(r=.35,width=.08)#cx=.5,cy=.5
sd_polygon(sides=6,r=.35,round=0,rot=0) sd_capsule(len=.4,r=.12,rot=0) sd_cross(size=.4,arm=.12,round=0)
sd_{union,sub,intersect}(a,b) sd_{smin,smax}(a,b,k=.05) sd_annular(d,r=.05) sd_show(d,bevel=.05)
mask_ellipsoid(center=,radii=,rot=,soft=.35,mirror_x=0) mask_capsule(a=,b=,r=.1,soft=.35,mirror_x=0)
decal_proj(source,pos=,dir=,up=,size=,depth=.15,mirror_x=0)#expr|PNG->s|RGBA|stage
## Noises & F0 (seed=0)
fbm_aniso(sx,sy,sz,oct=5) hammered(scale=24,depth=1) micro_pitting(scale=65,density=.45) grunge(scale=8)
scratches(scale=12,layers=4,length=.55,width=.055,waviness=.18,angle=0,jitter=1)
fibers(scale=28,length=.65,width=.08,waviness=.25,angle=0,jitter=.35)
metal_f0(gold|copper|brass|bronze|silver|aluminum|chrome|steel|iron|titanium) detail=,normal_strength=1
## Filters (piped)
levels(in_low=,in_high=,gamma=,out_low=,out_high=) invert() hist_scan(pos=,contrast=) hist_range(pos=,range=) curve([(x,y),..])
gradient([(p,c),..]) hsl(hue=,sat=,light=) tint(col,amount=.5) rgb/rgba(r,g,b,a=1) .r/.g/.b/.a/.luma
blend(mode,other,opacity=1)#normal|multiply|screen|overlay|soft_light|add|sub|min|max
## Scope, Warps & Passes (1..32px)
cell_uv(target,pat,rot=,jitter_rot=,jitter_offset=1,jitter_scale=,scale=1)#piped
warp(f|dx,dy,dz,intensity=.05) dir_warp(f,dir=,intensity=.08) slope_blur(s,intensity=.05,samples=4,mode="min|max|avg")
blur(radius=2) sharpen(radius=2,amount=1) bevel_map(m,radius=3) height_curv(h,radius=3,strength=1) height_ao(h,radius=4,strength=1)
dir_blur(x,angle=0,radius=6) edge_detect(x,width=2,threshold=.15,strength=1) dilate/erode(x,radius=3) buffer(x)
## Tile & Blend
pbr/preset/load_mat(..,tileable=,uv_scale=,uv_offset=,uv_rot=,ktx=)|tile(scale=,offset=,rot=,seamless=)|uv_transform(..)
image_{gray(p,s=1,channel=),color(p,s=1),normal(p,s=1,flip_y=0)}(..,mode="triplanar|uv",layer=0)
Vars: contact_ao,bent_nx/ny/nz,thickness; normal=,normal_flip_y=
layer/mat_blend(..,blend="normal|height",height_contrast=,height_offset=,opacity=1,color_blend=,rough_blend=,height_blend=)`;

const String SPEC_PRESETS =
`# .kiln Smart Material Presets (13 Built-ins)
Usage: preset("name", color=, rust=, wear=, grime=, scratches=, scale=1.0, seed=0)
All presets run in 3D Y-up object space and respond to baked AO, edge_wear, cavity, and curvature.

  rusted_steel       Brushed steel with cavity-driven pitted iron-oxide rust blooms
  painted_metal      Satin industrial paint with chipped edges revealing scratched steel
  brushed_steel      Anisotropic directional brushed steel with micro-scratches and oiled crevices
  weathered_copper   Warm metallic copper with matte teal verdigris patina in cavities and streaks
  anodized_aluminum  Bead-blasted anodized aluminum with bright raw metallic edge scuffs
  rally_paint        Automotive paint with orange-peel clearcoat, chipped edges, and lower-Y road grime
  cast_iron          Rough dark sand-cast pitted iron with burnished metallic edges
  concrete           Poured architectural concrete with aggregate pores, mottling, and damp moss
  oak_wood           3D cylindrical oak growth rings with anisotropic wood fiber grain and satin varnish
  rubber_tire        Matte dark vulcanized rubber with micro-pebble grain and lower-Y road dust
  stone_brick        3D triplanar running-bond dressed stone blocks with recessed mortar and moss
  fabric             3D woven cloth cross-hatch fibers with soft roughness and fold variation
  stylized_paint     Painterly hand-brushed color modulation with crisp edge rim highlights and cavity shading`;

const String SPEC_UV =
`# .kiln UV Mapping & Procedural PBR Baking Reference
Parts are automatically unwrapped when baked if they lack UVs; use UV ops for explicit control.

## UV Operators
  mesh | unwrap(angle=45.0, margin=0.01)          # conformal LSCM unwrap + skyline packing into [0,1]^2
  mesh | uv_project(mode="box", scale=1.0, axis=y, flip_v=false) # parametric projection: box, planar, cylindrical
  atlas(parts=[], angle=45.0, margin=0.01)        # pack listed parts (or all visible) into shared [0,1]^2 atlas

## Baking & Debug Channels (MCP eval/export & CLI bake/eval/export)
  bake_res    Texture res (32..4096; 0=flat preview; CLI bake default 512)
  atlas       Pack all materials & parts into 1 shared UV atlas & 1 material (CLI --atlas)
  ao_samples  Hemisphere contact AO samples/texel (default 32; 0 disables)
  ao_in_albedo Dielectric-only (1-metal) crevice AO in albedo (0..1; default 0.30; 0 disables)
  channel     Preview channel: shaded (default), albedo, normal, roughness, metallic, ao, uv
  maps_dir    Optional directory to write albedo.png, orm.png (R=AO G=Rough B=Metal), normal.png, emissive.png
  preset      Optional global smart preset override applied to every baked material
  textures    GLB textures: png (default), ktx2 (ETC1S color+emissive, UASTC normal+ORM), uastc, etc1s
  ktx_quality KTX2 quality (1..100, default 90)
  cull_hidden Drop 100%-covered flush contact faces before unwrap/export (CLI --cull-hidden)
  lods / lod_ratio Export 2..8 LOD levels with per-step triangle ratio 0.05..0.95 (default 0.5; CLI --lods, --lod-ratio)`;

const String SPEC_EXPRESSIONS =
`# .kiln Expressions & Grammar
## Literals & Collections
  Numbers: 42, 0.08, .5, 1e-3, 2.5E+2
  Bools:   true, false
  Strings: "text", 'text' (escapes: \", \', \\, \n, \t, \r)
  Tuples:  (a, b), (a, b, c), (a,) for 1-tuple, () for empty; (a) is grouping
  Lists:   [a, b, c], []
  Comps:   [expr for x in a if c1 for y in b if c2] (chain for/if)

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

## Keywords (11)
  def, material, import, for, in, if, true, false, and, or, not`;

const String SPEC_MCP =
`# .kiln MCP Agent Workflow
1. Discover: inspect(topic="core"), then "modeling", "booleans", "sculpt", "selectors",
   "curves", "deform", "materials", "tex_nodes", "presets", "uv", or "expressions".
2. Build: eval .kiln scripts/statements (with import "std/..."); failed runs roll back atomically.
3. Verify: inspect returns bounds, UV/texel metrics, grounded/supported, render_verts/acmr,
   and budget summary; pass lint=true for contacts (contact|intersecting|near_gap) and issues.
4. Preview & bake: fast unbaked previews first, then bake_res (256..1024), ao_samples,
   edge_width, preset, channel (shaded|albedo|normal|roughness|metallic|ao|uv), maps_dir.
5. Checkpoint & export: snapshot before edits; export .glb with bake_res, atlas, lods (2..8),
   lod_ratio (0.05..0.95), cull_hidden, quantize, textures (png|ktx2|uastc|etc1s), maps_dir, collider (none|box|sphere|capsule|convex|quickhull|mesh).`;

const String SPEC_UNKNOWN =
`Unknown spec topic. Valid topics: core (default), modeling, booleans (alias csg), sculpt (aliases sdf, decimate), selectors, curves, deform, materials, tex_nodes (aliases nodes, tex_graph, graph), presets, uv, expressions, mcp.`;

<*
 Return concise `.kiln` reference documentation for a progressive disclosure topic.

 @param [in] topic : "Topic name ('', 'core', 'modeling', 'booleans', 'csg', 'sculpt', 'sdf', 'decimate', 'selectors', 'curves', 'deform', 'materials', 'tex_nodes', 'nodes', 'tex_graph', 'graph', 'presets', 'uv', 'expressions', 'mcp')"

 @return "Static reference text (borrowed; do not free)"
*>
fn String get_spec(String topic = "")
{
	switch (topic.trim())
	{
		case "":
		case "core":        return SPEC_CORE;
		case "modeling":    return SPEC_MODELING;
		case "booleans":
		case "csg":         return SPEC_BOOLEANS;
		case "sculpt":
		case "sdf":
		case "decimate":    return SPEC_SCULPT;
		case "selectors":   return SPEC_SELECTORS;
		case "curves":      return SPEC_CURVES;
		case "deform":      return SPEC_DEFORM;
		case "materials":   return SPEC_MATERIALS;
		case "tex_nodes":
		case "nodes":
		case "tex_graph":
		case "graph":       return SPEC_TEX_NODES;
		case "presets":     return SPEC_PRESETS;
		case "uv":          return SPEC_UV;
		case "expressions": return SPEC_EXPRESSIONS;
		case "mcp":         return SPEC_MCP;
		default:            return SPEC_UNKNOWN;
	}
}
