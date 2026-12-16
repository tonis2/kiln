<*
 Progressive, token-efficient `.kiln` language documentation for AI agents.

 Agents request only the topic they need (`core`, `modeling`, `booleans`, `sculpt`, `selectors`,
 `curves`, `deform`, `materials`, `tex_nodes`, `presets`, `uv`, `vfx`, `expressions`, `mcp`) rather than
 loading the entire reference up front.
*>
module kiln::lang;

const String SPEC_CORE @local =
`# .kiln Core Reference
Right-handed Y-up (+Y up, +Z forward, +X right), 1.0=1m, angles in deg.

## Statements
  name = expr             # bind var/part (_name=temp)
  material name = expr    # PBR material (or material name { ... } node graph)
  anim name = expr        # reusable anim (or anim name { ... } keyframes; see "vfx")
  def fn(a, b=1.0) = expr # macro (or { ... } block)
  import "std/hardware.kiln" # std/{hardware,arch,organic,anatomy,masks,materials,characters,vfx,anim}.kiln
  expr                    # clip, del, hide, show, checkpoint, rollback, undo
Statements end at newline/';'. Comments start with '#'.

## Pipe Chains
  crate = box(1, .6, .8) | bevel(all, .03, segs=2) | inset(top, .06, depth=-.03) | ground() | mat(wood)
Leading '|' continues a pipe chain. Newlines ignored inside (...) and [...].

## Lists & Comprehensions
  latches = [latch() | move(x, .58, .41) for x in [-.38, .38]] | merge()
  posts   = [post() | move(x, 0, 0) for x in range(-2, 3) if x != 0]
  flange  = plate | cut(cyl(.08, .5), at=[(cos(rad(i*60))*.5, 0, sin(rad(i*60))*.5) for i in range(6)])

Topics: core (default), modeling, booleans, sculpt, selectors, curves, deform, materials, tex_nodes, presets, uv, vfx, expressions, mcp.`;

const String SPEC_MODELING @local =
`# .kiln Modeling Reference
Double-precision geometry; keeps watertight outward CCW winding.

## Primitives & Import
  box(s) / box(w, h, d)
  cyl(r, h, segs=24, axis=y, phase=0) / capsule(r, h, segs=24, rings=8, axis=y)
  cone(r, h) / cone(r_bot, r_top, h, segs=24, axis=y, phase=0) # v0=+X (axis=y); phase=45 aligns segs=4 w/ box
  sphere(r, segs=24, rings=16) / icosphere(r, subdiv=2)
  torus(major, minor, major_segs=32, minor_segs=16, axis=y)
  plane(w, d, segs_x=1, segs_z=1) # open XZ quad grid
  vfx_{ribbon,slash,cone,ring,dome,billboard}(...) # UV-mapped VFX (see "vfx")
  load(path, scale=1, weld=true, center=false, ground=false, groups_as_tags=true, node="") # .obj/.glb/.gltf (import_mesh alias)
  transfer_tags(source, max_dist=0, normalize_bounds=true) # copy RegionId tags from source mesh/part

## Transforms & Assembly (pipeable or direct)
  move(x, y, z) / rot(rx, ry, rz) # m / XYZ Euler deg
  scale(s) / scale(sx, sy, sz) # mirrors keep CCW
  align(axis, min|center|max, val=0) / on(base, gap=0)
  ground(y=0) / center(x=true, y=false, z=true) / pivot(origin|center|base|(x,y,z))
  mirror(axis=x, keep=true, weld=true)
  array(n, dx, dy, dz) / radial(n, r=0, axis=y)
  merge(a, b, ...) / group(k=mesh|grp, ...) / extras(k=v, ...)

## Topology, Regions & Garments (pipeable or direct)
  extrude(faces, dist) / inset(faces, amount, depth=0.0) # d=, amt= aliases
  bevel(edges, width, segs=1) # chamfer or fillet (w= alias)
  shell(thickness, open=top, open_top=true) / solidify(thickness)
  bisect(normal=(0,1,0), offset=0, clear_inner=false, cap=true)
  loop_cut(at, dir=(0,1,0), cuts=1, slide=0, smooth=true, mirror_x=false, faces=all) # Ctrl+R quad ring cut
  subsurf(levels=1, crease=false, angle=45) / subdivide(levels=1)
  crease(edges=all, weight=1, faces=all, boundary_of=) # edge crease weights [0..1] (0 clears)
  decimate(ratio=0.5, target_tris=0, ...) # see "sculpt"
  cull_contacts([other], eps=0.002) # drop 100%-covered flush faces
  cull_under(garments, max_depth=.045, keep_rim=1) # strip occluded body skin under clothes; watertight
  tag(name, faces=all) # assign region tag (region= alias)
  extract([faces=all], offset=.006, thickness=.004, border_smooth=2, flare=0, solid=true) # garment shell
  shrinkwrap(target, offset=.004, mode="nearest|normal", faces=all, blend=1, feather=0, max_dist=0, max_angle=0, relax=0)
  smooth(angle=35, faces=) / flat(faces=) / mat(name, faces=) / color(hex, faces=)
  collider("none|box|sphere|capsule|convex|quickhull|mesh")

## Booleans (CSG; see "booleans")
  add/union, cut/subtract/diff, intersect/common(other, at=..., merge_coplanar=true)
  simplify_coplanar(tol=0.5) # merge_coplanar alias

See also: booleans, sculpt, selectors, curves, deform, materials, presets, uv.`;

const String SPEC_BOOLEANS @local =
`# .kiln Booleans (CSG) Reference
Manifold CSG keeping materials, outward CCW, and watertight 2-manifold topology. Pipeable or direct.

## Operators
  add(other, at=..., merge_coplanar=true)       # union (alias: union)
  cut(other, at=..., merge_coplanar=true)       # diff (aliases: subtract, diff)
  intersect(other, at=..., merge_coplanar=true) # common (alias: common)
  simplify_coplanar(tol=0.5) # merge coplanar same-mat n-gons (alias: merge_coplanar)

## Operands & Placement
  other          Mesh expr or scene part name string (e.g. cut("bolt"))
  at=(x,y,z)     Offset copy of 'other'; at=[...] batches list comps
  merge_coplanar True (default) merges coplanar same-mat faces so bevel(sharp) works

## Examples
  flange = box(1.6, 0.2, 1.6) | bevel(vertical, 0.18, segs=3) | cut(cyl(0.32, 0.6))
    | cut(cyl(0.08, 0.6), at=[(cos(rad(i * 60)) * 0.56, 0, sin(rad(i * 60)) * 0.56) for i in range(6)])
  dice = box(1.0) | intersect(sphere(0.68))

Both operands must be watertight 2-manifold solids (open meshes roll back).`;

const String SPEC_SCULPT @local =
`# .kiln SDF Sculpting, Anatomical Bases & QEM Decimation
Organic solids via SDF graphs or parametric all-quad anatomical bases, then decimate.

## SDF Primitives (origin, Y-up m)
  sdf_sphere(r=0.5) / sdf_box(s | w,h,d) / sdf_round_box(w,h,d, r=0.05)
  sdf_capsule(r=0.25, h=1.0) / sdf_capsule(a, b, r=0.25) / sdf_taper_capsule(a, b, r0, r1)
  sdf_chain([(pt, r), ...], k=0.0) / sdf_torus(major=0.5, minor=0.15) / sdf_ellipsoid(rx, ry, rz)
  sdf_cone(r, h) / sdf_cone(r_bot, r_top, h) / sdf_cyl(r=0.5, h=1.0) / sdf_plane(normal=(0,1,0), offset=0)

## SDF Combinators & Modifiers (pipeable or direct)
  smin(other, k=0.1, at=...) / ssub(...) / smax(...) # smooth union/sub/intersect
  add/union, cut/subtract/diff, intersect/common # k=0; at=(x,y,z)|[...]
  move / rot / scale / mirror(axis=x) / shell(t) / sdf_shell(t) / sdf_round(r)
  sdf_displace(amp=0.05, freq=3.0, octaves=3, seed=0, ridged=false)
  sdf_garment(offset=0.015, thickness=0.015, mask=..., flare=0.0, k=0.008)

## Anatomical Base Meshes (all-quad, tagged regions, watertight)
  head_base(scale=1, style="realistic|stylized|anime", head_{w,h,d}=1, anime=0, jaw_w=1, chin=0, chin_taper=0, cheekbones=0, brow=.35, eye_size=1, eye_height=1, iris_size=1, eye_spacing=1, eye_tilt=2, eye_depth=0, {eye,nose,mouth}_y=0, nose_len=1, nose_w=1, nose_bridge=0, lip_fullness=1, mouth_w=1, ear_style="human|pointed|goblin", ear_scale=1, cranium=1, neck_thick=1, include_eyes=true, subdivs=1)
  hand_base(scale=1, side="right|left"|1|-1, curl=.22, spread=.15, thumb_curl=.18, finger_len=1, thick=1, subdivs=1)
  humanoid_base(height=1.8, archetype="adult|teen|jrpg|chibi|heroic|brute", build=0, heavy=0, feminine=0, head_scale=1, shoulder_w=.42, waist_w=.28, hip_w=.32, limb_thick=1, {torso,leg,arm,neck}_len=1, spine_arch=.35, hand_scale=1, foot_scale=1, wrist_thick=1, ankle_thick=1, hip_spacing=1, shoulder_slope=0, muscle_tone=.35, pose="apose|tpose|relaxed", hand_curl=.22, hand_spread=.15, thumb_curl=.18, subdivs=1, ...head kwargs)

## Extraction, Remeshing, Decimation & Stdlib (std/anatomy.kiln)
  sdf_mesh(res=48, voxel_size=0, iso=0, project=2, angle=60) # to_mesh/sculpt
  voxel_remesh(voxel_size=0, resolution=48, smooth_iters=2, project_iters=2, mirror_x=false, iso_offset=0, smooth_angle=60, material=0) # fuse overlapping meshes into watertight manifold
  decimate(ratio=0.5, target_tris=0, max_error=0, preserve_boundary=true, preserve_uv=true, preserve_materials=true, angle=35, focus=[], symmetric=false)
  character_humanoid / anatomy_muscle_sdf / smooth_base / hair_anime_bob / stylized_head / hair_{short,bob,hood} / iron_helmet / humanoid_{body,torso,arms,legs}`;

const String SPEC_SELECTORS @local =
`# .kiln Selectors Reference
Selectors work as bare identifiers, strings, or calls in Y-up coordinates.

## Face Selectors
  all / sides / top / bottom / front / back / right / left
  by_normal((nx,ny,nz), angle=30)
  by_box((minx,miny,minz),(maxx,maxy,maxz))
  by_mat(mat_or_name)
  by_tag(pat_or_list)                # "chest", "a|b*", ["a","b"], "tag:name" (by_region alias)

## Compound Face Algebra (!, &, +, - ; precedence: ! > & > +,-)
  a & b / sel_and(a, b, ...)         # intersection
  a + b / sel_or(a, b, ...)          # union
  a - b / sel_sub(a, b)              # difference
  !a / not a / sel_not(a)            # complement
  vest = body | extract(by_tag("chest") - by_box((-0.05,0.8,0), (0.05,1.5,0.4)), offset=.01, thickness=.005)
  eye_r = body | region_center(by_tag("eye_iris") & by_box((0,0,-1), (1,3,1)))

## Edge Selectors (bevel, crease)
  all / vertical / horizontal / top_rim / bottom_rim / outer_rim / boundary
  sharp / "sharp:45" / sharp(deg=30) / boundary_of(faces) # crease() perimeter of face sel

## Per-Face Material, Tag & Region Queries
  mesh | mat(glass, faces=front) | tag("torso", faces=by_box((-1,0,-1),(1,1,1)))
  body | color("#ff4422", faces=by_tag(["chest","abdomen"]))
  region_{min,max,size,center,normal}(sel) # pipe/direct; sel=FaceSelector|tag|list -> 3-tuple`;

const String SPEC_CURVES @local =
`# .kiln Curves & 2D/3D Builders Reference
Curve evaluators return a list of 3-tuples (x, y, z) usable in sweep(), sculpt_crease(), or deform("curve").

## Curve Sampling & Surface Curves
  bezier(pts, segs=24) # De Casteljau Bezier (segs+1 pts)
  spline(pts, segs=24, closed=false) # centripetal Catmull-Rom spline
  project_curve(target, pts, offset=.004, smooth=2, closed=false, segs=0) # pipe/direct over mesh/part -> [(x,y,z),...]
  hair_lock(target, root, tip_dir=(0,-1,.15), len=.22, width=.045, thick=.016, curl=0, flare_out=.02, taper=.88, clearance=.004, segs=10, mirror_x=false) # scalp-rooted watertight anime hair blade

## Solid Builders (watertight outward CCW)
  extrude2d(outer, h0, h1, holes=[], axis=y) # or (outer, height, ...)
  lathe(profile, segs=32, angle=360, axis=y) # revolve 2D (r, h) profile
  loft(sections, closed_caps=true, closed_loop=false, axis=y, align=true, cap="flat|dome|point", cap_start=, cap_end=)
  sweep(profile, path, scale_end=1.0, twist=0.0, closed=false) # Bishop frame sweep
  tube(sections, segs=8, profile=[], closed_caps=true, closed_loop=false, cap="flat|dome|point", cap_start=, cap_end=, twist=0)
  skin_tree(nodes, subdivs=0, limb_segments=1, uv_weight=0.0) # segs= alias; nodes=(name,pos,r,parent[,tag[,roll]])

## External Asset Import & Tag Transfer
  load(path, scale=1, weld=true, center=false, ground=false, groups_as_tags=true, node="") # import_mesh alias; .obj/.glb/.gltf
  transfer_tags(source, max_dist=0, normalize_bounds=true) # transfer RegionId tags`;

const String SPEC_DEFORM @local =
`# .kiln Subdivision, Deformers & Sculpt Brushes
Pipeable (mesh | op(...)) or direct (op(mesh, ...)); preserves topology.

## Subdivision
  subsurf(levels=1, crease=false, angle=45.0) / subdivide(levels=1)

## Generic deform(kind, ...) & Pipe Aliases
  deform("bend", axis=y, dir=x, angle=90, subdivs=0) / bend(...)
  deform("twist", axis=y, angle=90, subdivs=0) / twist(...)
  deform("taper", axis=y, factor=.5, subdivs=0) / taper(...)
  deform("bulge", axis=y, amount=.25, subdivs=0) / bulge(...)
  deform("lattice", corners=[8 3-tuples], subdivs=0) # ix|(iy<<1)|(iz<<2)
  deform("curve", path=[3-tuples], axis=y, subdivs=0)
  deform("displace", amplitude=.05, scale=2, octaves=3, seed=0, subdivs=0) / displace(...)

## Silhouette, Limbs & FFD
  silhouette([faces], curve, axis=y, mode="scale|target", faces=all, feather=.04, subdivs=0) # [(t,w|(w1,w2[,s2])|w1,w2[,s1],s2)]
  limb_profile([faces], curve, faces=all, mirror_x=true, feather=.04, subdivs=0, mode="scale|target") # [(t,r|(ru,rf)|ru,rf[,bu],bf)]
  fit_silhouette([faces], front, side="", feather=.04, subdivs=0, pin_ends=false, faces=all) # fit region to turnaround PNG(s)
  trace_turnaround(front, side="", strength=1, smooth=2) # whole-body turnaround trace (preserves eyes)
  shape_ring(at, scale=(1,1), shift=(0,0,0), axis="auto", radius=.1, smooth=2, mirror_x=false, faces=all)
  ffd(grid=(3,3,3), edits=[], faces=all, mirror_x=false, feather=.05, subdivs=0) # [((ix,iy,iz),(dx,dy,dz))|(ix,iy,iz,dx,dy,dz)]

## Depth Relief & Sculpt Brushes
  displace_proj(path, pos=(0,0,0), dir=(0,0,1), up=(0,1,0), size=(.2,.2), depth=.02, reach=.2, mid=.5, blur=1, normal_falloff=.3, border_fade=.12, mode="dir|normal", mirror_x=false, layer=0, subdivs=0, faces=all)
  sculpt_grab(at, delta, radius=.08, mirror_x=false, subdivs=0, faces=all)
  sculpt_inflate(at, amount=.01, radius=.06, mirror_x=false, subdivs=0, faces=all)
  sculpt_crease(path, depth=.005, radius=.015, pinch=.4, mirror_x=false, subdivs=0, faces=all)
  sculpt_smooth(at=(0,0,0), radius=0, strength=.5, iters=3, mirror_x=false, faces=all)
  sculpt_brush(kind="clay|flatten|pinch|draw|scrape|crease", at, amount=.01, radius=.1, dir=(0,0,0), falloff="smooth|linear|sharp|spherical", mirror_x=false, subdivs=0, faces=all)
  sculpt_stroke(kind, points, amount=.01, radius=.05, taper=.2, spacing=0, falloff="smooth", mirror_x=false, smooth_curve=true, smooth_post=0, faces=all)
  mesh_filter(kind="smooth|relax|inflate|sharpen|flatten", strength=.35, iters=3, faces=all, feather=.02, mirror_x=false)`;

const String SPEC_MATERIALS @local =
`# .kiln Materials & Tex-Pipe
glTF 2.0 PBR (sRGB display colors; slot 0 is "default").

## Tex-Pipe
material crate=pbr("#434f3a",rough=.46,metal=.18)|panel_lines(scale=3,width=.03,depth=.2,vary=.05)
  |layer(color="#b8c0c8",rough=.22,metal=.95,bump=-.05,mask=edge_wear)|emissive("#00e5ff",strength=2.5,mask=smoothstep(.84,.92,by))

## Base Stages
pbr(color,rough=,metal=,height=,bump=,normal=,normal_flip_y=,alpha=,ao=,emissive=,emissive_strength=,sheen=,sheen_rough=,
  clearcoat=,clearcoat_rough=,clearcoat_bump=,anisotropy=,anisotropy_rot=,specular=,specular_color=,
  transmission=,thickness=,attenuation_color=,attenuation_dist=,dispersion=,ior=1.5,unlit=false,double_sided=,seed=,flipbook=,flipbook_loop=,ktx="auto|uastc|etc1s")
preset(name,color=,rust=,wear=,grime=,scratches=,scale=,seed=,ktx=) # see "presets"
load_mat(path,albedo=,normal=,orm=,rough=,metal=,ao=,height=,emissive=,tint=,layer=0,mode="uv|triplanar",
  uv_scale=,uv_offset=,uv_rot=,normal_flip_y=,normal_strength=1,bump_distance=0,bump_strength=1,double_sided=,tileable=true,ktx=)

## Stages (optional mask=expr)
layer/coat(color=,rough=,metal=,height=,bump=,normal=,normal_flip_y=,alpha=,ao=,emissive=,sheen=,clearcoat=,anisotropy=,specular=,transmission=,thickness=,mask=)
bump(amount,mask=)|stripe(axis=by,pos=.5,width=.1,soft=.008,color=,rough=,metal=,bump=,emissive=,mask=)
weave(scale=24,color_a=,color_b=,rough_a=,rough_b=,metal=,bump=,mask=)
checker(scale=8,color_a=,color_b=,rough=,rough_b=,metal=,bump=,mask=)
bricks(scale=6,mortar=.08,vary=.08,color=,mortar_color=,rough=,metal=,bump=,mask=)
hex(scale=12,gap=.08,color=,gap_color=,rough=,metal=,bump=,mask=)
panel_lines(scale=3,width=.02,depth=.18,vary=.05,color=,rough=,metal=,mask=)
image/tex(path,scale=1,strength=1,rough=,metal=,bump=0,mode="triplanar|uv",layer=0,mask=1)
decal_proj(source,pos=,dir=,up=,size=,depth=.15,mirror_x=0,height_map=,normal_map=,height_strength=,cavity_strength=,border_fade=,normal_falloff=,color=,rough=,metal=,bump=,opacity=1,mask=1)
emissive(color,strength=1,mask=)|alpha(value,mask=)
sheen(color,rough=.5,mask=)|clearcoat(factor=1,rough=.08,bump=0,mask=)
anisotropy(strength=.6,rot=0,mask=)|specular(factor=1,color="#fff",ior=,mask=)
transmission(factor=1,ior=,thickness=,attenuation_color=,attenuation_dist=,dispersion=,mask=)
volume(thickness=.1,attenuation_color=,attenuation_dist=,dispersion=,mask=)
ior(val)|dispersion(val)|unlit(b=true)|double_sided(b=true)

## Context & Noises
Vars: x,y,z,bx,by,bz,nx,ny,nz,bent_nx/ny/nz,ao,thickness,edge_wear(wear),cavity,curvature(curv),u,v,time
Math: sin,cos,abs,sqrt,floor,ceil,fract,pow,min,max,step,clamp,lerp/mix,smoothstep
Noises: perlin(s),fbm(s,oct=4),ridged(s,oct=4),warped(s,warp=.65),worley(s),worley_edge(s),cell_id(s=4),drips(s=4,length=1),brushed(sx,sy,sz),scratches(s,..),fibers(s,..)
Masks: mask_ellipsoid(center=,radii=,rot=,soft=.35,mirror_x=0),mask_capsule(a=,b=,r=.1,soft=.35,mirror_x=0)

## Flat & Assign
color("#rrggbb")|metallic(m)|roughness(r)|alpha(a)|sheen(c,r)|clearcoat(f,r)|anisotropy(s,rot)|specular(f,c)|transmission(t)|volume(th)|dispersion(d)|ior(n)|unlit(b)|double_sided(b)
mesh|mat(crate)|mat(preset("weathered_copper")|hex(scale=12))|color("#c32",faces=top)#see "tex_nodes"

## Bake: --bake skips flat pbr() (--bake-flat/bake_flat); tileable/flipbook share 1 mat; --material/bake_materials; --maps-dir follows --textures.`;

const String SPEC_TEX_NODES @local =
`# .kiln Tex-Graph Nodes
## Blocks & Stdlib
material m{..} def f(a,b=1){..}#locals;out=
std/{masks,materials,characters}.kiln: mask_{edge_wear,dirt,dust,rust,ground,light,drips}; smart_{moss,rust,edge_chip,grime,stone_wall,aged_bronze,oak_planks,woven_cloth,skin,fur,cloth}; painted_{skin,cloth,leather,hair,fur}; paint_{eye,face}
## Patterns (.{height,mask,cell_id,edge_dist,tilt,local_u,local_v};seed=0)
tile_grid/uneven_bricks(scale=4,ratio=2,stagger=.5,min_len=.45,max_len=1.55,gap=.05,bevel=.08,vary=.25)
voronoi(scale=4,jitter=.9,gap=.06,bevel=.1) cracks(scale=3,width=.04,depth=.8,warp=.45,oct=3)
planks(scale=3,ratio=5,stagger=.35,gap=.03,bevel=.06,vary=.3,grain=1) weave_grid(scale=12,width=.72,stitch=1,bevel=.25,vary=.15)
wood_grain(ring_scale=18,pore_scale=140,warp=.45,splits=.25)#.{tone,height,pores,splits}
tiler(s,cols=4,rows=4,scale=.7,jitter=.15,rot=0,rot_jitter=0,scale_jitter=.15,vary=.25,bevel=.12)
splatter(s,count=6,layers=3,density=.65,scale=.65,rot=0,rot_jitter=180,scale_jitter=.35,vary=.35,bevel=.15)#s=circle|box|hex|ring|capsule|cross|dome|scalar
## 2D SDFs, Masks & Decals
sd_circle(r=.35) sd_box(w=.5,h=.5,r=0) sd_ring(r=.35,width=.08)#cx=.5,cy=.5
sd_polygon(sides=6,r=.35,round=0,rot=0) sd_capsule(len=.4,r=.12,rot=0) sd_cross(size=.4,arm=.12,round=0)
sd_{union,sub,intersect}(a,b) sd_{smin,smax}(a,b,k=.05) sd_annular(d,r=.05) sd_show(d,bevel=.05)
mask_ellipsoid(center=,radii=,rot=,soft=.35,mirror_x=0) mask_capsule(a=,b=,r=.1,soft=.35,mirror_x=0)
decal_proj(source,pos=,dir=,up=,size=,depth=.15,mirror_x=0,height_map=,normal_map=,height_strength=,cavity_strength=,border_fade=,normal_falloff=)#expr|PNG->s|RGBA|stage
## Noises & F0
fbm_aniso(sx,sy,sz,oct=5) hammered(scale=24,depth=1) micro_pitting(scale=65,density=.45) grunge(scale=8)
scratches(scale=12,layers=4,length=.55,width=.055,waviness=.18,angle=0,jitter=1) fibers(scale=28,length=.65,width=.08,waviness=.25,angle=0,jitter=.35)
metal_f0(gold|copper|brass|bronze|silver|aluminum|chrome|steel|iron|titanium) detail=,normal_strength=1
## Filters
levels(in_{low,high}=,gamma=,out_{low,high}=) invert() hist_{scan(pos=,contrast=),range(pos=,range=)} curve([(x,y),..])
gradient([(p,c),..]) hsl(hue=,sat=,light=) tint(col,amount=.5) rgb/rgba(r,g,b,a=1) .{r,g,b,a,luma,x,y,z}
blend(mode,other,opacity=1)#normal|multiply|screen|overlay|soft_light|add|sub|min|max
## Warps & Passes (1..32px)
cell_uv(target,pat,rot=,jitter_{rot,offset,scale}=,scale=1)#piped
warp(f|dx,dy,dz,intensity=.05) dir_warp(f,dir=,intensity=.08) slope_blur(s,intensity=.05,samples=4,mode="min|max|avg")
blur(radius=2) sharpen(radius=2,amount=1) bevel_map(m,radius=3) height_{curv,ao}(h,radius=,strength=1)
dir_blur(x,angle=0,radius=6) edge_detect(x,width=2,threshold=.15,strength=1) dilate/erode(x,radius=3) buffer(x)
## Tile/Blend
pbr/preset/load_mat(..,tileable=,uv_scale=,uv_offset=,uv_rot=,ktx=)|tile(scale=,offset=,rot=,seamless=)|uv_transform(..)
image_{gray(p,s=1,channel=),color(p,s=1),normal(p,s=1,flip_y=0)}(..,mode="triplanar|uv",layer=0)
Vars: contact_ao,bent_nx/ny/nz,thickness; normal=,normal_flip_y=
layer/mat_blend(..,blend="normal|height",height_contrast=,height_offset=,opacity=1,{color,rough,height}_blend=)`;

const String SPEC_PRESETS @local =
`# .kiln Smart Material Presets (13 Built-ins)
Usage: preset("name", color=, rust=, wear=, grime=, scratches=, scale=1.0, seed=0)
3D Y-up object space driven by baked AO, edge_wear, cavity, and curvature.

  rusted_steel       Brushed steel + pitted iron-oxide rust blooms
  painted_metal      Satin paint + chipped edges over scratched steel
  brushed_steel      Anisotropic brushed steel + micro-scratches
  weathered_copper   Copper + matte teal verdigris patina
  anodized_aluminum  Bead-blasted aluminum + metallic edge scuffs
  rally_paint        Clearcoat auto paint + chipped edges + lower grime
  cast_iron          Sand-cast pitted iron + burnished edges
  concrete           Poured concrete + pores + moss
  oak_wood           3D oak growth rings + fiber grain + satin varnish
  rubber_tire        Matte rubber + pebble grain + lower dust
  stone_brick        Triplanar dressed stone blocks + mortar + moss
  fabric             Woven cross-hatch fibers + soft fold variation
  stylized_paint     Painterly brushed color + rim highlights + cavity shading`;

const String SPEC_UV @local =
`# .kiln UV Mapping & Procedural PBR Baking
Auto-unwrapped on bake if UVs are absent; use UV ops for explicit control.

## UV Operators
  mesh | unwrap(angle=45.0, margin=0.01) # LSCM unwrap + skyline pack
  mesh | uv_project(mode="box", scale=1.0, axis=y, flip_v=false) # box|planar|cylindrical
  mesh | uv_weight(weight, faces=all) # per-face texel priority [0.1..8.0]
  atlas(parts=[], angle=45.0, margin=0.01) # pack parts into shared [0,1]^2 atlas
  bake_from(high, distance=0, cage_offset=0, match_tags=true, maps="normal,ao,curvature") # bake_transfer alias; pipe on low or bake_from("part", high)

## Baking, Views & Debug Camera (MCP & CLI bake/eval/export)
  bake_res    Res 32..4096 (0=flat; CLI bake default 512)
  atlas       Pack all materials & parts into 1 atlas/material (--atlas)
  ao_samples  Contact AO samples/texel (default 32; 0 disables)
  ao_in_albedo Dielectric crevice AO darkening in albedo (0..1; default .30)
  channel     shaded|clay|albedo|normal|roughness|metallic|ao|uv
  view        quad|iso|front|back|right|left|top|ring|strip (--anim-frames N, --time T)
  camera      cam_{yaw,pitch,zoom,dist,pos,target,perspective,fov}, focus (CLI --cam-* / --focus)
  maps_dir    Write albedo/orm/normal/emissive maps (PNG or KTX2 matching --textures)
  preset      Global smart material preset override
  textures    png (default), ktx2 (ETC1S color, UASTC normal/ORM), uastc, etc1s
  ktx_quality KTX2 quality (1..100, default 90)
  cull_hidden Drop 100%-covered flush faces before unwrap/export (--cull-hidden)
  lods / lod_ratio Emit 2..8 LODs with ratio 0.05..0.95 (--lods, --lod-ratio)`;

const String SPEC_EXPRESSIONS @local =
`# .kiln Expressions & Grammar
## Literals & Collections
  Numbers: 42, 0.08, .5, 1e-3, 2.5E+2 | Bools: true, false
  Strings: "text", 'text' (\", \', \\, \n, \t, \r)
  Tuples:  (a, b), (a, b, c), (a,) 1-tuple, () empty; (a) grouping
  Lists:   [a, b, c], [] | Comps: [expr for x in a if c1 for y in b if c2]

## Precedence (lowest to highest)
  1. Ternary:   cond ? a : b (right) | 2. Pipe: a | b (left, multiline '|')
  3. OR:        ||, or               | 4. AND:  &&, and
  5. Eq:        ==, !=               | 6. Cmp:  <, <=, >, >=
  7. Add:       +, -                 | 8. Intersect: & (selectors)
  9. Mul:       *, /, %              | 10. Unary: -, !, not
 11. Postfix:   f(a, k=v), xs[i], obj.field (body.max.y, body.size)

## Keywords (11)
  def, material, import, for, in, if, true, false, and, or, not`;

const String SPEC_MCP @local =
`# .kiln MCP Agent Workflow
1. Discover: inspect(topic="core"), or "modeling", "booleans", "sculpt", "selectors",
   "curves", "deform", "materials", "tex_nodes", "presets", "uv", "vfx", "expressions".
2. Build: eval .kiln scripts/statements (import "std/..."); errors roll back atomically.
3. Verify: inspect returns bounds, UV metrics, grounded/supported, render_verts/acmr,
   budget summary; pass lint=true for contacts (contact|intersecting|near_gap) and issues.
4. Preview & bake: clay (--channel clay) / ring (--view ring) + --cam-{yaw,pitch,zoom,dist,pos,target,fov} + --focus,
   or PBR bake (bake_res, bake_flat, bake_materials, ao_samples, edge_width, preset, channel, maps_dir).
5. Export: checkpoint before edits; export .glb with bake_res, bake_flat, bake_materials, atlas, lods (2..8), lod_ratio,
   cull_hidden, quantize, batch_flat, textures (png|ktx2|uastc|etc1s), maps_dir (PNG/KTX2), collider.`;

const String SPEC_VFX @local =
`# .kiln VFX & Unified Declarative Animation
UV-mapped open shells, procedural flipbooks, reusable anim defs, and glTF node + KHR_animation_pointer clips.

## VFX Geometry & Materials (std/vfx.kiln)
  vfx_ribbon(points, width=0.2, twist=0, taper=0, segs=0) # parallel-transport strip along [(x,y,z),...]
  vfx_slash(radius=1, arc=150, width=0.35, tilt=0, taper=0.85, segs=32) # r=, arc_deg=, tilt_deg= aliases
  vfx_cone(r_bot=0.15, r_top=0.8, h=1.5, twist=0, segs=24, rings=8) # height=, twist_deg= aliases
  vfx_ring(r_inner=0.4, r_outer=1, dome_h=0, segs=32, rings=1) # radial_rings= alias
  vfx_dome(r=1, height_frac=0.5, segs=24, rings=12) # radius= alias; 0.5=hemi, 1.0=sphere on y=0
  vfx_billboard(w=1, h=1) # width=, height= aliases; 1-arg vfx_billboard(s) for sxs quad
  pbr(..., unlit=true, double_sided=true, tileable=true, flipbook=(cols, rows), flipbook_loop=false) # time in [0,1]
  Shaders: vfx_{fire,arcane,lightning,slash,rune_ring,explosion_flipbook}_mat(...) | Spell: vfx_spell_{vortex,slash,shockwave}(...)

## Defining Animations & Stdlib (std/anim.kiln)
  anim name = expr                  # reusable target-free AnimDef (or anim name { duration=..; loop=..; ease=..; rot=[..]; ... })
  Node presets: spin(axis=y, duration=2, rpm=0, deg=360, loop=true, ease="linear")
    orbit(radius=1, duration=6, axis=y, rx=0, rz=0, deg=360, tilt=0, face_tangent=false, loop=true)
    bob(amp=0.2, axis=y, duration=2, symmetric=true, loop=true, ease="smooth")
    sway(angle=15, axis=z, duration=3, loop=true, ease="smooth") | pulse(min=0.9, max=1.1, duration=1.5, loop=true, ease="smooth")
  Mat presets:  scroll_uv(delta=(0,-1), speed=(0,0), duration=1, loop=true) | flipbook(duration=1, cols=0, rows=0, loop=true) # 0=auto-infer
    fade(from=1, to=0, duration=1, hold=0, loop=false, ease="linear") | pulse_emissive(min=1, max=4, duration=1.5, loop=true, ease="smooth")
    cycle_color(colors, duration=2, emissive=false, loop=true)
  Keyframes & Compose: keyframe(pos=, rot=, scale=, uv_offset=, uv_scale=, uv_rot=, color=, alpha=, emissive=, emissive_color=, duration=0, loop=true, ease="linear", interp="", space="relative") | a + b | combine(a, b, ...)
  std/anim.kiln: anim_{windmill,fan,planet_spin,pickup_bob,door_swing,pendulum,breathe,beacon_glow,water_scroll}

## Attaching, Clips & Export
  target | anim(def, clip="", phase=0, speed=1, delay=0, pivot=..., space="relative", loop=...) # mesh, group, or material (block/expr)
  clip(name, duration=0, loop=true) # set scene default clip; clip("") or clip(none) clears
  Relative TRS is default; shorter loops auto-tile to clip duration; group hierarchy emits "group/child" paths.
  Preview: --view strip --anim-frames 8 | --time T. Export: .glb TRS + CUBICSPLINE + KHR_animation_pointer + kiln_vfx.`;

const String SPEC_UNKNOWN @local =
`Unknown spec topic. Valid topics: core (default), modeling, booleans (alias csg), sculpt (aliases sdf, decimate), selectors, curves, deform, materials, tex_nodes (aliases nodes, tex_graph, graph), presets, uv, vfx (aliases anim, animation), expressions, mcp.`;

<*
 Return concise `.kiln` reference documentation for a progressive disclosure topic.

 @param [in] topic : "Topic name or alias (trimmed, case-insensitive; empty selects `core`)"

 @return "Static reference text (borrowed; do not free)"
*>
fn String get_spec(String topic = "")
{
	String trimmed = topic.trim();
	if (trimmed.len == 0) return SPEC_CORE;

	char[32] buf;
	if (trimmed.len > buf.len) return SPEC_UNKNOWN;
	foreach (i, c : trimmed)
	{
		buf[i] = (c >= 'A' && c <= 'Z') ? (char)(c + ('a' - 'A')) : c;
	}

	switch ((String)buf[:trimmed.len])
	{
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
		case "vfx":
		case "anim":
		case "animation":   return SPEC_VFX;
		case "expressions": return SPEC_EXPRESSIONS;
		case "mcp":         return SPEC_MCP;
		default:            return SPEC_UNKNOWN;
	}
}

<*
 Return whether `topic` names a known `.kiln` spec topic or alias (empty selects `core`).

 @param [in] topic : "Topic name or alias to test (trimmed, case-insensitive)"

 @return "True when `topic` resolves to a documented spec topic"
*>
fn bool is_known_spec_topic(String topic) => get_spec(topic) != SPEC_UNKNOWN;
