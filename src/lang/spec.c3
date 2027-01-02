<*
 Progressive, token-efficient `.kiln` language documentation for AI agents.

 Agents request only the topic they need (`core`, `modeling`, `booleans`, `sculpt`, `selectors`,
 `curves`, `geo`, `rig`, `deform`, `materials`, `tex_nodes`, `presets`, `uv`, `trim`, `vfx`, `expressions`, `mcp`) rather than
 loading the entire reference up front.
*>
module kiln::lang;

const String SPEC_CORE @local =
`# .kiln Core Reference
Right-handed Y-up (+Y up, +Z forward, +X right), 1.0=1m, angles in deg.

## Statements
  name=expr # bind/part (_name=temp); a,b=pair unpacks
  material name=expr # or material name{..} node graph
  anim name=expr # or anim name{..} keyframes; see "vfx"
  def fn(a,b=1,axis=y)=expr # macro; trailing {..} binds body/block/fn
  import "std/hardware.kiln" # std/{hardware,arch,organic,anatomy,masks,materials,characters,seams,vfx,anim}
  expr # clip,del,hide,show,checkpoint,rollback,undo
Statements end at newline/';'. Comments: '#'.

## Pipe Chains, Blocks & Control Flow
  crate = box(1,.6,.8)|bevel(all,.03,segs=2)|inset(top,.06,depth=-.03)|ground()|mat(wood)
  part = assemble { a=box(1); a; box(1)|move(2,0,0) } # or merge{..}, a+b; with tag("b")|move(0,2,0){..}
  val = if c { a=1; a+2 } else { 0 }; m = match k { "a"|"b"=>1, _=>2 }; f = x=>x*2
Leading '|','?',':','+' continue across newlines (leading '-' starts stmt). Newlines ignored in () and [].

## Lists & Comprehensions
  latches = [latch()|move(x,.58,.41) for x in [-.38,.38]]|merge()
  posts   = [post()|move(x,0,0) for x in range(-2,3) if x!=0]
  flange  = plate|cut(cyl(.08,.5),at=[(cosd(i*60)*.5,0,sind(i*60)*.5) for i in range(6)])

## Best Practices
- Unbaked first (bake=false/--channel clay), inspect(lint=true), view="quad", bake last.
- Shared mats: tileable=true; repeated parts: _proto+instance().
- Curved shells: surface_hit()/against()/decal_proj(). Emissive: 1.5..3.5 (ACES). Docs: docs/agent-quickstart.md.

Topics: core,modeling,booleans,sculpt,selectors,curves,geo,rig,deform,materials,tex_nodes,presets,uv,trim,seams,vfx,expressions,mcp.`;

const String SPEC_MODELING @local =
`# .kiln Modeling Reference
Y-up watertight CCW (1UV=1m). Pipe/direct.

## Primitives & Import
  box(s|w,h,d|x=(a,b),y=,z=|min=,max=,anchor=)/box_bounds(min,max)
  wedge(w,h,d)/plane(w,d,segs_x=1,segs_z=1)
  cyl(r,h,segs=24,axis=y,phase=0,anchor=)/capsule(r,h,segs=24,rings=8)
  cone(r,h|r0,r1,h,segs=24,axis=y,phase=0,anchor=)/prism(r,h,sides=3,axis=y)
  sphere(r,segs=24,rings=16)/icosphere(r,subdiv=2)/empty()
  torus(maj,min,maj_s=32,min_s=16,axis=y,arc=360,phase=0)
  arch(r,w,d,segs=16,arc=180,axis=z)/gable(span,rise,thick,axis=z)
  beam_between(a,b,w,h=w,extend=0,segs=0)#round=true for cyl
  heightfield(w,d,segs_x,segs_z,amp,freq,octaves,seed,ridged,image,min_y=,max_y=,uv_unit=,uv_rect=,thickness,solid)|trigger_box(w,h=w,d=w)
  vfx_{ribbon,slash,cone,ring,dome,billboard}(...)#vfx
  load(path,scale=1,weld=1,center=0,ground=0,groups_as_tags=1,node="")/transfer_tags(source,max_dist=0,normalize_bounds=1)

## Transforms,Assembly,Rig
  move/rot(x,y,z) [Rz*Ry*Rx,+ry:+Z->+X]/rx/ry/rz(deg)/scale(s|sx,sy,sz)[neg=CCW]/align(axis,min|center|max,val=0)
  frame(pos=,rot=,scale=)/xform(frame=,pos=,rot=,scale=,inverse=0)/xform_{point,dir}(v,frame=,inverse=0)
  on(base,gap=0)/against(target,side=front,at=,embed=0,gap=0,target_faces=)/ground(y=0)/center(x=1,y=0,z=1)
  pivot(origin|center|base|(x,y,z))/mirror|sym(axis=x,keep=1,weld=1)#keep=0 or ry(180)
  surface_hit(target,origin,dir=,max_dist=0,offset=0)->{hit,pos,normal,dist}
  array(n,dx,dy,dz,instanced=0)/radial(n,r=0,axis=y,instanced=0)/merge(...)/a+b/assemble{...}
  instances(target,transforms)/instance(target,pos=,rot=,scale=,color=)#shares VBs+bakes
  group(k=...)/extras(k=v,...)/look_at(target,up=(0,1,0))
  point_light/spot_light(color,intensity,range,inner,outer,pos,target)/dir_light(color,intensity,dir,target)
  camera(fov=55,near=.1,far=0,aspect=0,pos=,target=)/socket|marker(pos=,rot=,scale=1)/external_ref(uri,preview=)

## Topology,Terrain,VColor
  extrude(faces,dist)/inset(faces,amt,depth=0)/bevel(edges,w,segs=1)
  shell(t,open=top)/solidify(t)/bisect(normal|plane=,offset=0,clear_inner=0,cap=1)
  trim_against(neighbor,side=,faces=,tag=,plane=,embed=0,gap=0,cap=1)
  loop_cut(at,dir,cuts=1,slide=0,smooth=1,mirror_x=0,faces=all)
  subsurf(lvl=1,crease=0,angle=45)/subdivide(lvl=1)/crease(edges,w=1,faces,boundary_of=)
  decimate(ratio=.5,target_tris=0)/cull_contacts([other])/cull_under(garments)
  tag(n,faces=)/add_tag(n)/remove_tag(n)/extract(faces,offset,thickness,border_smooth,flare,solid)
  shrinkwrap(target,offset,mode,faces,blend,feather,max_dist,max_angle,relax)
  smooth(angle=35,faces=)/flat(faces=)/mat(name,faces=)/color(hex,faces=)
  carve_curve(path,width=2,depth=0,falloff=1.5,flatten=1,target_y=,bank=0)
  paint_vcolor(channel="r",by="slope|height|curve|noise|tag|ao|contact|sky|image",...)
  tint/vcolor_{jitter,ao,grad}#trim
  collider("none|box|sphere|capsule|convex|mesh"|proxy,mode="convex",trigger=0,visual=1)

## Booleans,Stdlib
  add/cut/intersect(other,at=,merge_coplanar=1)/simplify_coplanar(tol=.5)
  arch: plank,beam,column_pillar,arch_block,stair_flight,window_frame,battlement,roof_{gable,hip,pyramid},shingle_slope,dormer,chimney,porch_hood,frame_rect,half_timber_bay,fence,stone_wall,strata_slab,arc_{wall,roof},place_on_arc,cobble_path,fence_along
  hardware: hex_bolt,rivet,washer,hex_nut,bracket_l,handle_bar,crate_latch,wheel,gear,radial_ticks,clock_dial
Also: booleans,sculpt,selectors,curves,deform,materials,presets,uv,trim,seams.`;

const String SPEC_BOOLEANS @local =
`# .kiln Booleans (CSG) Reference
Manifold CSG keeping materials & watertight CCW topology. Pipeable or direct.

## Operators
add(other,at=,merge_coplanar=1) # union
cut(other,at=,merge_coplanar=1) # subtract,diff
intersect(other,at=,merge_coplanar=1) # common
simplify_coplanar(tol=.5) # merge_coplanar

## Operands & Placement
other: watertight mesh, empty(), or part name ("bolt")
at=(x,y,z): offset copy of 'other'; at=[...] batches list comps
merge_coplanar: merges coplanar same-mat faces so bevel(sharp) works

## Examples
  flange = box(1.6,.2,1.6) | bevel(vertical,.18,segs=3) | cut(cyl(.32,.6))
    | cut(cyl(.08,.6), at=[(cos(rad(i*60))*.56,0,sin(rad(i*60))*.56) for i in range(6)])
  dice = box(1) | intersect(sphere(.68))

Operands must be watertight 2-manifold solids (open meshes roll back).`;

const String SPEC_SCULPT @local =
`# .kiln SDF Sculpting, Anatomical Bases & QEM Decimation
Organic solids via SDF graphs or all-quad anatomical bases, then decimate.

## SDF Primitives (origin, Y-up m)
  sdf_sphere(r=.5) / sdf_box(s|w,h,d) / sdf_round_box(w,h,d,r=.05)
  sdf_capsule(r=.25,h=1) / sdf_capsule(a,b,r=.25) / sdf_taper_capsule(a,b,r0,r1)
  sdf_chain([(pt,r),...],k=0) / sdf_torus(major=.5,minor=.15) / sdf_ellipsoid(rx,ry,rz)
  sdf_cone(r,h) / sdf_cone(r_bot,r_top,h) / sdf_cyl(r=.5,h=1) / sdf_plane(normal=(0,1,0),offset=0)

## SDF Combinators & Modifiers (pipeable or direct)
  smin(other,k=.1,at=...) / ssub(...) / smax(...) # smooth union/sub/intersect
  add/union, cut/subtract/diff, intersect/common # k=0; at=(x,y,z)|[...]
  move / rot / scale / mirror(axis=x) / shell(t) / sdf_shell(t) / sdf_round(r)
  sdf_displace(amp=.05,freq=3,octaves=3,seed=0,ridged=false)
  sdf_garment(offset=.015,thickness=.015,mask=...,flare=0,k=.008)

## Anatomical Base Meshes (all-quad, tagged, watertight)
  head_base(scale=1,style="realistic|stylized|anime",head_{w,h,d}=1,anime=0,jaw_w=1,chin=0,chin_taper=0,cheekbones=0,brow=.35,eye_size=1,eye_height=1,iris_size=1,eye_spacing=1,eye_tilt=2,eye_depth=0,{eye,nose,mouth}_y=0,nose_len=1,nose_w=1,nose_bridge=0,lip_fullness=1,mouth_w=1,ear_style="human|pointed|goblin",ear_scale=1,cranium=1,neck_thick=1,include_eyes=true,subdivs=1)
  hand_base(scale=1,side="right|left"|1|-1,curl=.22,spread=.15,thumb_curl=.18,finger_len=1,thick=1,subdivs=1)
  humanoid_base(height=1.8,archetype="adult|teen|jrpg|chibi|heroic|brute",build=0,heavy=0,feminine=0,head_scale=1,shoulder_w=.42,waist_w=.28,hip_w=.32,limb_thick=1,{torso,leg,arm,neck}_len=1,spine_arch=.35,hand_scale=1,foot_scale=1,wrist_thick=1,ankle_thick=1,hip_spacing=1,shoulder_slope=0,muscle_tone=.35,pose="apose|tpose|relaxed",hand_curl=.22,hand_spread=.15,thumb_curl=.18,subdivs=1,...head kwargs)

## Extraction, Remeshing, Decimation & Stdlib (std/anatomy.kiln)
  sdf_mesh(res=48,voxel_size=0,iso=0,project=2,angle=60) # to_mesh/sculpt
  voxel_remesh(voxel_size=0,resolution=48,smooth_iters=2,project_iters=2,mirror_x=false,iso_offset=0,smooth_angle=60,material=0)
  decimate(ratio=.5,target_tris=0,max_error=0,preserve_boundary=true,preserve_uv=true,preserve_materials=true,angle=35,focus=[],symmetric=false)
  character_humanoid / anatomy_muscle_sdf / smooth_base / hair_anime_bob / stylized_head / hair_{short,bob,hood} / iron_helmet / humanoid_{body,torso,arms,legs}`;

const String SPEC_SELECTORS @local =
`# .kiln Selectors Reference
Selectors accept bare identifiers, strings, or calls in Y-up coordinates.

## Face Selectors
  all / sides / top / bottom / front / back / right / left
  by_normal((nx,ny,nz),angle=30) / by_box((minx,miny,minz),(maxx,maxy,maxz))
  by_mat(mat_or_name) / by_tag(pat_or_list) # "chest","a|b*",["a","b"] (by_region)

## Compound Face Algebra (!, &, +, - ; precedence: ! > & > +,-)
  a & b / sel_and(a,b,...) | a + b / sel_or(a,b,...) | a - b / sel_sub(a,b) | !a / not a / sel_not(a)
  vest = body | extract(by_tag("chest") - by_box((-.05,.8,0),(.05,1.5,.4)), offset=.01, thickness=.005)
  eye_r = body | region_center(by_tag("eye_iris") & by_box((0,0,-1),(1,3,1)))

## Edge Selectors (bevel, crease)
  all / vertical / horizontal / top_rim / bottom_rim / outer_rim / boundary
  sharp / "sharp:45" / sharp(deg=30) / boundary_of(faces) # crease() perimeter

## Per-Face Material, Tag & Region Queries
  mesh | mat(glass,faces=front) | tag("plaster") | add_tag("east_wall",faces=right) | remove_tag("old") # tag replaces; add/remove coexist
  body | color("#ff4422",faces=by_tag("chest") & by_tag("front_panel"))
  region_{min,max,size,center,normal}(sel) # sel=FaceSelector|tag|list -> 3-tuple
  bounds(x) # -> {min,max,center,size} | face_plane(m,sel|tag=) # -> {normal,offset,center}`;

const String SPEC_CURVES @local =
`# .kiln Curves & 2D/3D Builders Reference
Curves return 3-tuples (x,y,z) for sweep(), sculpt_crease(), deform("curve"). Builders emit 1UV=1m UVs & watertight CCW.

## Curve Sampling & Surface Curves
  bezier(pts,segs=24) # De Casteljau (segs+1 pts)
  spline(pts,segs=24,closed=false) # centripetal Catmull-Rom
  arc2d(r,start,end,segs=16,rx=,ry=,center=(0,0),closed=false) # 2D [(x,y),...] (deg)
  arch2d(w,h,spring=,segs=12,center_x=0,base_y=0) # CCW closed arch polygon
  project_curve(target,pts,offset=.004,smooth=2,closed=false,segs=0) # -> [(x,y,z),...]
  hair_lock(target,root,tip_dir=(0,-1,.15),len=.22,width=.045,thick=.016,curl=0,flare_out=.02,taper=.88,clearance=.004,segs=10,mirror_x=false)

## Solid Builders (watertight CCW)
2D->3D plane by axis (extrude2d/loft): axis=y -> (x,z), axis=z -> (x,y), axis=x -> (z,y).
  extrude2d(outer,h0,h1,holes=[],axis=y,wall=0,open=false) # or (outer,height,...)
  offset2d(pts,delta,closed=true,miter_limit=4) # mitered 2D ring/polyline offset
  lathe(profile,segs=32,angle=360,axis=y) # revolve 2D (r,h) profile
  loft(sections,closed_caps=true,closed_loop=false,axis=y,align=true,cap="flat|dome|point",cap_start=,cap_end=)
  sweep(profile,path,scale_end=1,twist=0,closed=false) # Bishop frame
  tube(sections,segs=8,profile=[],closed_caps=true,closed_loop=false,cap="flat|dome|point",cap_start=,cap_end=,twist=0)
  skin_tree(nodes,subdivs=0,limb_segments=1,uv_weight=0) # nodes=(name,pos,r,parent[,tag[,roll]])

## External Asset Import & Tag Transfer
  load(path,scale=1,weld=true,center=false,ground=false,groups_as_tags=true,node="") # import_mesh; .obj/.glb/.gltf
  transfer_tags(source,max_dist=0,normalize_bounds=true)

See "geo" for curve/scatter/place() and "rig" for skeletons/skinning.`;

const String SPEC_DEFORM @local =
`# .kiln Subdivision, Deformers & Sculpt Brushes
Pipeable (mesh | op(...)) or direct (op(mesh,...)); preserves topology.

## Subdivision
  subsurf(levels=1,crease=false,angle=45) / subdivide(levels=1)

## Generic deform(kind, ...) & Pipe Aliases
  deform("bend",axis=y,dir=x,angle=90,subdivs=0) / bend(...)
  deform("twist",axis=y,angle=90,subdivs=0) / twist(...)
  deform("taper",axis=y,factor=.5,subdivs=0) / taper(...)
  deform("bulge",axis=y,amount=.25,subdivs=0,origin=) / bulge(...) # origin=(x,y,z) radial center
  deform("lattice",corners=[8 3-tuples],subdivs=0) # ix|(iy<<1)|(iz<<2)
  deform("curve",path=[3-tuples],axis=y,subdivs=0)
  deform("displace",amplitude=.05,scale=2,octaves=3,seed=0,subdivs=0) / displace(...)

## Silhouette, Limbs & FFD
  silhouette([faces],curve,axis=y,mode="scale|target",faces=all,feather=.04,subdivs=0) # [(t,w|(w1,w2[,s2])|w1,w2[,s1],s2)]
  limb_profile([faces],curve,faces=all,mirror_x=true,feather=.04,subdivs=0,mode="scale|target") # [(t,r|(ru,rf)|ru,rf[,bu],bf)]
  fit_silhouette([faces],front,side="",feather=.04,subdivs=0,pin_ends=false,faces=all)
  trace_turnaround(front,side="",strength=1,smooth=2) # turnaround fit (preserves eyes)
  shape_ring(at,scale=(1,1),shift=(0,0,0),axis="auto",radius=.1,smooth=2,mirror_x=false,faces=all)
  ffd(grid=(3,3,3),edits=[],faces=all,mirror_x=false,feather=.05,subdivs=0) # [((ix,iy,iz),(dx,dy,dz))|(ix,iy,iz,dx,dy,dz)]

## Depth Relief & Sculpt Brushes
  displace_proj(path,pos=(0,0,0),dir=(0,0,1),up=(0,1,0),size=(.2,.2),depth=.02,reach=.2,mid=.5,blur=1,normal_falloff=.3,border_fade=.12,mode="dir|normal",mirror_x=false,layer=0,subdivs=0,faces=all)
  sculpt_grab(at,delta,radius=.08,mirror_x=false,subdivs=0,faces=all)
  sculpt_inflate(at,amount=.01,radius=.06,mirror_x=false,subdivs=0,faces=all)
  sculpt_crease(path,depth=.005,radius=.015,pinch=.4,mirror_x=false,subdivs=0,faces=all)
  sculpt_smooth(at=(0,0,0),radius=0,strength=.5,iters=3,mirror_x=false,faces=all)
  sculpt_brush(kind="clay|flatten|pinch|draw|scrape|crease",at,amount=.01,radius=.1,dir=(0,0,0),falloff="smooth|linear|sharp|spherical",mirror_x=false,subdivs=0,faces=all)
  sculpt_stroke(kind,points,amount=.01,radius=.05,taper=.2,spacing=0,falloff="smooth",mirror_x=false,smooth_curve=true,smooth_post=0,faces=all)
  mesh_filter(kind="smooth|relax|inflate|sharpen|flatten",strength=.35,iters=3,faces=all,feather=.02,mirror_x=false)`;

const String SPEC_MATERIALS @local =
`# .kiln Materials & Tex-Pipe
glTF 2.0 PBR (sRGB colors; slot 0 is "default").

## Tex-Pipe
material m=pbr("#434f3a",rough=.46,metal=.18)|layer(color="#b8c0c8",mask=edge_wear)|emissive("#0ff",strength=2.5,mask=by)

## Base Stages
pbr(color,rough=,metal=,height=,bump=,detail=,normal=,normal_flip_y=,normal_strength=1,alpha=,ao=,emissive=,emissive_strength=,sheen=,sheen_rough=,
  clearcoat=,clearcoat_rough=,clearcoat_bump=,anisotropy=,anisotropy_rot=,specular=,specular_color=,
  transmission=,thickness=,attenuation_{color,dist}=,dispersion=,ior=1.5,unlit=0,double_sided=,alpha_mode=,alpha_cutoff=,seed=,tileable=,flipbook=,flipbook_loop=,world_uv=,ktx=)
preset(name,color=,rust=,wear=,grime=,scratches=,scale=,seed=,world_uv=,ktx=)#see "presets"
load_mat(path,albedo=,normal=,orm=,rough=,metal=,ao=,height=,emissive=,tint=,layer=0,mode="uv|triplanar",uv_scale=,uv_offset=,uv_rot=,world_uv=,normal_flip_y=,normal_strength=1,bump_distance=0,bump_strength=1,double_sided=,alpha_mode=,alpha_cutoff=,tileable=1,ktx=)
# height= uses normal_strength=

## Stages (optional mask=expr)
layer/coat(color=,rough=,metal=,height=,bump=,detail=,normal=,normal_flip_y=,normal_strength=,alpha=,ao=,emissive=,sheen=,clearcoat=,anisotropy=,specular=,transmission=,thickness=,mask=)
bump(amt,mask=)|stripe(axis=by|u|v,pos=.5,width=.1,soft=.008,color=,rough=,metal=,bump=,emissive=,mask=)
weave(scale=24,color_a=,color_b=,rough_a=,rough_b=,metal=,bump=,mask=)
checker(scale=8,color_a=,color_b=,rough=,rough_b=,metal=,bump=,mask=)
bricks(scale=6,mortar=.08,vary=.08,color=,mortar_color=,rough=,metal=,bump=,mask=)
hex(scale=12,gap=.08,color=,gap_color=,rough=,metal=,bump=,mask=)
panel_lines(scale=3,width=.02,depth=.18,vary=.05,color=,rough=,metal=,mask=)
image/tex(path,scale=1,strength=1,rough=,metal=,bump=0,mode="triplanar|uv",layer=0,mask=1)
overlay(pack=,mask="vcolor.r")#vcolor.{r,g,b,a}
decal_proj(src,pos=,dir=,up=,size=,depth=.15,mirror_x=0,height_map=,normal_map=,border_fade=,normal_falloff=,color=,rough=,metal=,bump=,opacity=1,mask=1)
emissive(c,strength=1,mask=)|alpha(v,mask=)#1.5..3.5 ACES
sheen(c,rough=.5,mask=)|clearcoat(f=1,rough=.08,bump=0,mask=)
anisotropy(s=.6,rot=0,mask=)|specular(f=1,color="#fff",ior=,mask=)
transmission(f=1,ior=,thickness=,attenuation_color=,attenuation_dist=,dispersion=,mask=)
volume(thickness=.1,attenuation_color=,attenuation_dist=,dispersion=,mask=)
ior(v)|dispersion(v)|unlit(b=1)|double_sided(b=1)|alpha_mode(m)|alpha_cutoff(c)

## Context & Noises
Vars: x,y,z,bx,by,bz,nx,ny,nz,bent_nx/ny/nz,ao,thickness,seam_{dist,dot},ground_dist,sky_exposure,edge_wear(wear),cavity,curvature(curv),u,v,time
Math: sin,cos,abs,sqrt,floor,ceil,fract,pow,min,max,step,clamp,lerp/mix,smoothstep
Noises: perlin(s),fbm(s,oct=4),ridged(s,oct=4),warped(s,warp=.65),worley(s),worley_edge(s),cell_id(s=4),drips(s=4,length=1),brushed(sx,sy,sz),scratches(s,..),fibers(s,..)
Masks: mask_ellipsoid(center=,radii=,rot=,soft=.35,mirror_x=0),mask_capsule(a=,b=,r=.1,soft=.35,mirror_x=0)

## Flat & Assign
color(hex)|metallic(m)|roughness(r)|alpha(a)|sheen(c,r)|clearcoat(f,r)|anisotropy(s,rot)|specular(f,c)|transmission(t)|volume(th)|dispersion(d)|ior(n)|unlit(b)|double_sided(b)|alpha_mode(m)|alpha_cutoff(c)
mesh|mat(crate,world_uv=true|s|(su,sv))|mat(preset("weathered_copper")|hex(scale=12))|color("#c32",faces=top)

## Bake: -o;--bake[N]/--res N skips flat pbr()(--bake-flat);tileable=true shares 1 mat (auto-dedup noise/rigid);--material;--maps-dir.`;

const String SPEC_TEX_NODES @local =
`# .kiln Tex-Graph Nodes
## Blocks & Stdlib
material m{..} def f(a,b=1){..}#locals;out=
std/{masks,materials,characters,seams}: mask_{edge_wear,dirt,dust,rust,ground,light,drips};smart_{moss,rust,edge_chip,grime,stone_wall,aged_bronze,oak_planks,woven_cloth,skin,fur,cloth};painted_{skin,cloth,leather,hair,fur};paint_{eye,face}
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
pbr/preset/load_mat(..,tileable=,uv_{scale,offset,rot}=,world_uv=,ktx=)|tile(scale=,offset=,rot=,seamless=)|uv_transform(..)
image_{gray(p,s=1,channel=),color(p,s=1),normal(p,s=1,flip_y=0)}(..,mode="triplanar|uv",layer=0)
Vars: contact_ao,bent_*,thickness,seam_*; normal=,normal_flip_y=
layer/mat_blend(..,blend="normal|height",height_{contrast,offset}=,opacity=1,{color,rough,height}_blend=)`;

const String SPEC_PRESETS @local =
`# .kiln Smart Material Presets (13 Built-ins)
Usage: preset("name",color=,rust=,wear=,grime=,scratches=,scale=1,seed=0,tileable=)
3D Y-up space driven by AO,edge_wear,cavity,curv (tileable=true: 1 bake/scene).

  rusted_steel: Brushed steel+pitted rust
  painted_metal: Satin paint+chipped steel edges
  brushed_steel: Anisotropic steel+micro-scratches
  weathered_copper: Copper+teal verdigris patina
  anodized_aluminum: Bead-blasted aluminum+edge scuffs
  rally_paint: Clearcoat paint+chipped edges+grime
  cast_iron: Pitted iron+burnished edges
  concrete: Poured concrete+pores+moss
  oak_wood: 3D oak rings+fiber grain+varnish
  rubber_tire: Matte rubber+pebble grain+dust
  stone_brick: Triplanar stone blocks+mortar+moss
  fabric: Woven cross-hatch fibers+folds
  stylized_paint: Painterly brush+rim+cavity`;

const String SPEC_UV @local =
`# .kiln UV & PBR Baking
Prims emit 1UV=1m; merge() backfills; mat(...,world_uv=) projects final world UVs.

## UV Ops
unwrap(angle=45,margin=.01) # LSCM+skyline
uv_project(mode="box",scale=1|(su,sv),axis=y,rot=0,flip_u=0,flip_v=0,offset=(0,0),faces=,tag=) # box|planar|cylindrical|slope
uv_transform(scale=1|(su,sv),offset=(0,0),rot=0,flip_u=0,flip_v=0,pivot=(0,0),center=0,faces=,tag=)
uv_jitter(offset=1|(du,dv),rot=0,seed=0,rot_step=0,scale=0,flip=0,flip_u=0,flip_v=0,faces=,tag=) # (1,0)=strip-safe
uv_weight(w,faces=all) # [0.1..8] | atlas(parts=[],angle=45,margin=.01)
bake_from(high,distance=0,cage_offset=0,match_tags=1,maps="normal,ao,curvature")
# Trim sheets & albedo vertex colors: see "trim".

## Bake & Preview (CLI/MCP)
bake_res: 32..4096 (0=flat; CLI default 512) | atlas (--atlas)
ao_samples: default 32 (0=off) | ao_in_albedo: 0..1 (default .30)
channel: shaded|clay|albedo|normal|roughness|metallic|ao|uv|vcolor
view: quad|iso|front|back|right|left|top|ring|strip (--anim-frames N,--clip NAME,--time T)
camera: cam_{yaw,pitch,zoom,dist,pos,target,perspective,fov}, focus
maps_dir | preset | textures: png|ktx2|uastc|etc1s | ktx_quality (1..100,def 90)
cull_hidden (--cull-hidden) | lods (2..8), lod_ratio (0.05..0.95)`;

const String SPEC_TRIM @local =
`# .kiln Trim Sheets & Albedo Vertex Colors
Pure horizontal/vertical strips + rects shared across props, tinted via linear COLOR_0.

## Declaring trim_sheet(...)
sheet=trim_sheet(mat=none,regions={k:desc},size=(0,0),meters=1,pad_px=0,pad_uv=0,grid=(0,0),units="uv")
strip(v0,v1,axis="u",pad=-1,pad_px=,pad_uv=,meters=0,px=0) # full-span pads cross-axis only
rect(u0,v0,u1,v1,pad=-1,pad_px=,pad_uv=,meters=0,px=0)
cell(col,row,w=1,h=1,mode="rect",pad=-1,pad_px=,pad_uv=,meters=0) # row=0 at V=0; needs grid=
# pad_px= always pixels (needs size=); pad_uv= always UV; pad= keeps legacy defaults (sheet=px, region=units, trim=uv).
# Inspect: sheet.{material,regions,size,meters,grid,<name>}, sheet["<name>"], len(sheet).

## Mapping trim(...)
trim(sheet,"r",faces=,tag=,proj="auto",fit="auto",axis=y,tile=1,rot=0,flip_u=0,flip_v=0,offset=(0,0),align=.5,align_long_edge=1,apply_mat=1,pad_px=,pad_uv=)
trim(rect=(u0,v0,u1,v1)|strip=(v0,v1),axis="u",pad=0,meters=1,...) # one-off inline region
proj: auto | face | box | planar | cylindrical | column (per-stave welded lathe/cyl) | existing
fit:  auto | stretch | contain | cover | meter | square (1:1 texel aspect on strips/rects)

## Albedo Vertex Colors (TINT mode, sRGB -> linear COLOR_0)
tint(color,strength=1,blend="mul|replace|add|mix",sharp=1,faces=,tag=)
vcolor_jitter(val=.12,hue=0,sat=0,seed=0,by="island|face|part",sharp=1,faces=,tag=)
vcolor_ao(strength=.45,radius=.35,blur=1,faces=,tag=)
vcolor_grad(bottom,top,axis=y,lo=0,hi=1,strength=1,blend="mul",faces=,tag=) # from=/to=
# Neutral backfill is {1,1,1,1} in TINT mode vs {0,0,0,1} in paint_vcolor() MASK mode; keep separate meshes.`;

const String SPEC_EXPRESSIONS @local =
`# .kiln Expressions & Grammar
## Literals & Collections
  Numbers: 42, 0.08, .5, 1e-3, 2.5E+2 | Bools: true, false
  Strings: "text", 'text' (\", \', \\, \n, \t, \r)
  Tuples:  (a, b), (a, b, c), (a,) 1-tuple, () empty; (a) grouping
  Lists:   [a, b, c], [] | Comps: [expr for x,y in pairs if c1 for z in b if c2]
  Records: {k: v, "key": v}, {} (access r.k or r["key"])
  Blocks:  { a = 1; a + 2 } | assemble/merge { ... } | with op() | op2() { ... }
  Control: if cond { ... } else if c2 { ... } else { ... } | match v { p1|p2 => e, _ => e }
  Lambdas: x => expr | (a, b=1) => { ... } | call(args) { i, a => ... }
  Unpack:  x, y, z = pt | (a, b) = pair | _, y, _ = pt

## Tuple Math, Trig & Interpolation
  Numeric tuples support unary -, +, -, *, / (equal-length or tuple/scalar) & lerp/mix(a,b,t).
  Degree trig: sind, cosd, tand, asind, acosd, atand, atan2d | linspace(a,b,n,endpoint=true)
  Mesh merge: a + b (same as merge(a, b))

## Precedence (lowest to highest)
0.Lambda: x=>e | 1.Ternary: c ? a : b (right,multiline '?',':') | 2.Pipe: a | b (left,multiline '|')
3.OR: ||,or | 4.AND: &&,and | 5.Eq: ==,!= | 6.Cmp: <,<=,>,>=
7.Add: +,- (multiline '+') | 8.Intersect: & (selectors) | 9.Mul: *,/,%
10.Unary: -,!,not | 11.Postfix: f(a,k=v), xs[i], obj.field

## Keywords (12) & Operators
  def, material, import, for, in, if, else, true, false, and, or, not | '=>'
  (contextual: assemble, merge, with, match)

## Deterministic Random
  rand(i,seed=0) / rand_range(lo,hi,seed=0) / pick(list_or_tuple,seed=0)`;

const String SPEC_MCP @local =
`# .kiln MCP Agent Workflow
1. Discover: inspect(topic="core"), modeling, booleans, sculpt, selectors,
   curves, deform, materials, tex_nodes, presets, uv, trim, seams, vfx, expressions.
2. Build: eval .kiln scripts/statements (import "std/..."); errors roll back atomically.
3. Verify: inspect returns bounds,UVs,grounded/supported (incl. instances),render_verts/acmr,budget;lint=true checks contacts & issues (multi-cluster z_fighting).
4. Preview & bake: clay/quad (--view quad)/ring + --cam-{yaw,pitch,zoom,dist,pos,target,fov} + --focus,
   or PBR bake (bake_res, bake_flat, bake_materials, ao_samples, edge_width, preset, channel, maps_dir).
5. Export: checkpoint before edits; export .glb with bake_res, bake_flat, bake_materials, atlas, lods (2..8), lod_ratio,
   cull_hidden, quantize, batch_flat, textures (png|ktx2|uastc|etc1s), maps_dir, collider.`;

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
  clip(name, duration=0, loop=true, adopt_default=true) # set default clip & adopt earlier implicit "default" bindings (e.g. imported kits); opt out via adopt_default=false or explicit clip="default"; clip("")/clip(none) clears
  Relative TRS is default; shorter loops auto-tile to clip duration; group hierarchy emits "group/child" paths.
  Preview: --view strip --anim-frames 8 | --clip NAME --time T. Export: .glb TRS + CUBICSPLINE + KHR_animation_pointer + kiln_vfx.`;

const String SPEC_GEO @local =
`# .kiln Geo-Pipe (Curves, Point Frames, Scatter & Placement)
Composable Geometry-Nodes-style pipelines over 3D curves and PointFrame records.
Frame record: {pos:(x,y,z), rot:(rx,ry,rz), quat:(qx,qy,qz,qw), scale:(sx,sy,sz), normal:, tangent:, u:0..1, dist:m, index:i[, color:]}
PointFrames plug straight into instances() and list comprehensions ([p for p in pts if ...]).

## Curve Generators & Modifiers (return [(x,y,z), ...])
  curve_line(a,b,segs=8) | curve_arc(r=1,start=0,end=90,segs=16,axis=y,center=(0,0,0))
  curve_circle(r=1,segs=24,axis=y,center=(0,0,0)) | curve_spiral(r0=.5,r1=r0,h=2,turns=2,segs=32,axis=y,center=(0,0,0))
  curve | curve_resample(count=0,spacing=0,closed=false) | curve_trim(start=0,end=1,closed=false)
  curve | curve_offset(dist,up=(0,1,0),closed=false)
  curve | curve_noise(amp=.05,freq=2,octaves=3,seed=0,target=,offset=.004,pin_ends=false,closed=false)
  spine | curve_branch(count=6,spacing=0,start=.12,end=.92,len=(.25,.55),angle=(25,55),segs=8,noise=.02,target=,offset=.006,seed=0) # -> [curve,...]
  curve_or_list | curve_tube(r0=.02,r1=r0,segs=6,profile=[],closed=false,cap="flat",twist=0) # r= uniform alias

## Point Distribution & Modifiers (return [Frame, ...])
  curve_or_list | sample_curve(count=16,spacing=0,start=0,end=1,closed=false,rows=1,row_spacing=0,stagger=0,align="tangent|surface|up",target=,offset=0)
  mesh | scatter_surface(count=32,density=0,faces=all,min_dist=0,align="surface|up",offset=0,seed=0) # Poisson when min_dist>0
  pts | jitter_points(pos=0,rot=0,scale=(1,1),color=,local=true,uniform_scale=true,seed=0)
  pts | filter_points(min_y=,max_y=,min_slope=,max_slope=,min_u=,max_u=,prob=1,noise_scale=1,noise_min=0,noise_max=1,avoid=,min_dist=0,seed=0)
  pts | snap_points(target,mode="nearest|drop",dir=(0,-1,0),lift=.25,max_dist=0,offset=0,align_normal=1,drop_misses=true)

## Placement & Stdlib Macros
  pts | place(proto_or_list,mode="instanced|merged",weights=[],seed=0) # also proto | place(pts); multi-variant -> GPU-instanced group
  std/arch.kiln:    arc_wall, arc_roof, place_on_arc, cobble_path, fence_along
  std/organic.kiln: ivy_leaf, ivy_vine, climbing_vines, moss_scatter`;

const String SPEC_RIG @local =
`# .kiln Rigging, Auto-Skinning & Joint Limits
Skeletons store model-space Y-up joints (parents-before-children after sorting).

## Skeletons & Limits
  skeleton(joints|from="base.glb",skin=0,mirror_x=false,limits="none") # joints list or glTF skin
  humanoid_skeleton(mesh_or_part,fingers=false,limits="none") # derives rig from region tags
  skel | joint_limits("auto")
  skel | joint_limits(joint,x=(min,max),y=,z=,lock_x=,lock_y=,lock_z=,mirror_x=false) # deg

## Skinning & Weight Transfer
  mesh | skin(skel,mode="geodesic|geometric",voxel_res=0,sharpness=2,eps=0,band=.45,rigid_shells=true,isolate_chains=true,pin=[(tag,joint)])
  mesh | transfer_weights(source,max_dist=0,smooth=0) # copy skin weights onto garments/LODs
  skel | move/rot/rx/ry/rz/scale/xform(...) # keep joints aligned when shifting a skinned mesh

## Preview Posing & Skeletal Clips
  skel | pose(joint,rot=(rx,ry,rz),pos=(0,0,0),clamp=true) # or pose([(joint,rot[,pos]),...])
  skel | anim(joint,anim_def,clip=,phase=0,speed=1,delay=0) # exported in bone-local frame
  skel | retarget(path,clip="",clips=[],as="",ground="auto|every|none",feet=[],floor=,every_run=false,keep_root_travel=false,clamp=false,loop=,close_loop=false,aim=,speed=1,optimize=false,remove_translation=,remove_rotation=,remove_jitter=,smooth_window=0,level=,on_root=false,vertical=false)
  skel | optimize_clip(clip="",translation=true,rotation=true,jitter=true,window=0.1,level="none|roll|upright",on_root=false,vertical=false,linear_travel=false,hold_contacts=true,ground="auto|every|none",feet=[],floor=,every_run=false,samples=0)
  skel | ground_clip(clip,feet=[],floor=,every_run=false,samples=0)
  skel | pin_joint(joint,at=,clip="",from=0,to=-1,blend=.05,orient=,travel=(0,0,0),relative_to="",clamp=true,samples=0)

## Preview, Validation & Export
  --channel weights --skeleton # bone-weight colors and X-ray rig overlay (no auto-bake)
  inspect --lint               # checks missing skeletons, bounds, weights & unskinned siblings
  kiln patch-anims f.kiln --target base.glb [-o out.glb] [--skeleton name] # atomic lossless clip patch
  .glb export shares one skin per skeleton, disables node-TRS quantization on skinned meshes, transfers weights onto --lods, and emits KHR_physics_rigid_bodies limits.`;

const String SPEC_SEAMS @local =
`# .kiln SoftSeam Contact Dressing & Weathering
Offline area-scoped contact blending, 3D drifts/caps, litter, rock welding & lazy Tex-Pipe channels.

## Calling apply_seams(...) (pipeable or scene-level)
  zone | apply_seams(area=all, wind=(0,0,0), rules=[...])
  apply_seams(area=all, wind=(0,0,0), rules=[...], parts=[]) # mutates scene parts/groups
  area: all | by_box((x0,y0,z0),(x1,y1,z1)) | ((x0,y0,z0),(x1,y1,z1)) | {kind:"sphere"|"cylinder",center:,radius:,min_y:,max_y:}

## Rule Constructors (import "std/seams.kiln")
  seam_blend(between=(a,b)|on=, reach=.28, climb=.5, wet=0, channel="r", attr="auto"|"COLOR_0"|"COLOR_1", blend="max", edge_len=.08, max_tris=, blur=1, lee=1, windward=1, overhang=.4, noise=.35, seed=0)
  seam_shade(between=(a,b)|on=, reach=.28, climb=.5, shade=.45, color="#261f1a", edge_len=.08, blur=1, seed=0)
  seam_drift(between=(a,b), reach=.35, height=.12, round=.9, tuck=.003, profile_segs=4, lee=1.5, windward=.5, overhang=.35, noise=.4, material=, tag=, name=, seed=0)
  seam_cap(on="*", min_up=.55, shelter=.65, thick=.032, clump=.09, fray=.35, threshold=.45, foot=.25, tuck=.003, material=, tag=, name=, seed=0)
  seam_conform(between=(a,b), reach=.35, height=.12, scour=.12, tail=1.5, blur=2, seed=0)
  seam_litter(between=(a,b), items=[...], reach=.38, density=12, min_dist=.08, lean=.4, lee_bias=.6, patch=.5, scale=(.75,1.25), lift=.008, max_count=2048, seed=0)
  seam_join(on="rock", k=.12, round=1, res=48, voxel_size=0, smooth_iters=2, material=, channel=, attr=, tag=, name=, max_tris=)

## Stdlib Presets & Tex-Pipe Modifiers (std/seams.kiln)
  Zone rules: seams_{sand_edges,moss_top,snow_blanket,contact_dirt,contact_shade,litter,rock_join}
  Tex-Pipe (lazy BakedMaps seam_{dist,dot}, ground_dist, sky_exposure): seam_{sand,moss,snow,dirt,damp,contact_ao}
  overlay() Phase 5: mask="vcolor1.r"|"vcolor0.r"|"vcolor.r", height_blend=[0,1], height_offset=, detail=, detail_strength=, detail_uv_scale=, detail_uv_offset=
  Preview: --channel vcolor (alias mask). Deposits set is_seam_deposit (exempt from lint z_fighting).`;

const String SPEC_UNKNOWN @local =
`Unknown spec topic. Valid topics: core (default), modeling, booleans (alias csg), sculpt (aliases sdf, decimate), selectors, curves, geo (aliases scatter, points, geo_pipe), rig (aliases rigging, skin, skeleton), deform, materials, tex_nodes (aliases nodes, tex_graph, graph), presets, uv, trim (aliases trim_sheet, trim_sheets, vcolor), seams (alias softseam), vfx (aliases anim, animation), expressions, mcp.`;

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
		case "geo":
		case "scatter":
		case "points":
		case "geo_pipe":    return SPEC_GEO;
		case "rig":
		case "rigging":
		case "skin":
		case "skeleton":    return SPEC_RIG;
		case "deform":      return SPEC_DEFORM;
		case "materials":   return SPEC_MATERIALS;
		case "tex_nodes":
		case "nodes":
		case "tex_graph":
		case "graph":       return SPEC_TEX_NODES;
		case "presets":     return SPEC_PRESETS;
		case "uv":          return SPEC_UV;
		case "trim":
		case "trim_sheet":
		case "trim_sheets":
		case "vcolor":      return SPEC_TRIM;
		case "seams":
		case "softseam":    return SPEC_SEAMS;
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
