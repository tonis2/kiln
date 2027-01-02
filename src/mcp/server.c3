<*
 MCP server exposing `kiln` through four fused, token-lean tools (`eval`, `inspect`,
 `export`, `tx`) over stdio or local loopback HTTP (`127.0.0.1:<port>/mcp`).
*>
module kiln::server;

import std::collections::list;
import std::collections::map;
import std::collections::object;
import std::encoding::base64;
import std::io;
import std::math;
import std::thread;
import mcp;
import kiln::kmath;
import kiln::mesh;
import kiln::tex;
import kiln::glb;
import kiln::preview;
import kiln::lang;
import kiln::sandbox;

<* Semantic version reported by the CLI and MCP `initialize` handshake. *>
const String KILN_VERSION = env::PROJECT_VERSION.len > 0 ? env::PROJECT_VERSION : "0.1.6";

<* MCP tool handler error excuses. *>
excuse TOOL_BAD_ARGS, TOOL_FAILED, TOOL_PATH_FORBIDDEN;

<*
 Host state passed to MCP tool handlers. Must outlive the `mcp::Server`.
*>
struct ServerHost
{
	<* Active `.kiln` evaluator owning the scene, variables, macros, and checkpoints. *>
	lang::Evaluator* evaluator;
	<* Optional directory sandbox for file writes and non-`std/` imports; empty means unrestricted. *>
	String root_dir;
}

<*
 Initialize `self` with `evaluator` and optional sandbox `root_dir`, wiring sandbox and base directory onto `evaluator`.

 @param [&out] self : "ServerHost to initialize"
 @param [&inout] evaluator : "Active evaluator instance"
 @param [in] root_dir : "Optional sandbox root directory (empty disables sandboxing)"
*>
fn void ServerHost.init(&self, lang::Evaluator* evaluator, String root_dir = "")
{
	*self = {
		.evaluator = evaluator,
		.root_dir = root_dir,
	};
	if (root_dir.len > 0)
	{
		evaluator.set_sandbox_root(root_dir);
		evaluator.set_base_dir(root_dir);
	}
}

const String SCHEMA_PREVIEW_CAMERA_PROPS @local =
	`"view":{"type":"string","enum":["quad","iso","front","back","right","left","top","ring","strip"],"description":"Preview camera preset (default quad; 'ring' renders an 8-angle 360-deg contact sheet; 'strip' renders animation frames)."},`
	`"camera":{"type":"string","description":"Named scene camera to render from (sets eye, target, vertical FOV, and perspective mode). Defaults view to 'iso' when view omitted."},`
	`"anim_clip":{"type":"string","description":"Optional animation clip name to evaluate (defaults to first clip in scene)."},`
	`"anim_time":{"type":"number","description":"Animation playback timestamp in seconds for single-frame preview evaluation."},`
	`"anim_frames":{"type":"integer","description":"Number of animation frames in 2..16 when view='strip' (default 8)."},`
	`"cam_yaw":{"type":"number","description":"Debug camera orbit azimuth in degrees (0=+Z front, 90=+X right). Defaults view to 'iso' when view omitted."},`
	`"cam_pitch":{"type":"number","description":"Debug camera orbit elevation in degrees (-85..85). Defaults view to 'iso' when view omitted."},`
	`"cam_zoom":{"type":"number","description":"Framing zoom multiplier (> 0; 2.0 frames 2x tighter)."},`
	`"cam_dist":{"type":"number","description":"Explicit camera distance / ortho span in meters (> 0)."},`
	`"cam_pos":{"type":"string","description":"Explicit world camera eye position 'x,y,z' in meters. Defaults view to 'iso' when view omitted."},`
	`"cam_target":{"type":"string","description":"Explicit world look-at target 'x,y,z' in meters."},`
	`"cam_perspective":{"type":"boolean","description":"Override camera projection (true=perspective, false=orthographic)."},`
	`"cam_fov":{"type":"number","description":"Perspective vertical FOV in degrees (10..120)."},`
	`"focus":{"type":"string","description":"Auto-framing target: scene part name, region tag expression, or 'x,y,z[:r]'."},`
	`"skeleton":{"type":"boolean","description":"Overlay skeleton bones and joints in X-ray mode on the preview (default false)."},`;

const String SCHEMA_EXPORT_BAKE_PROPS @local =
	`"merge":{"type":"boolean","description":"Merge visible non-instanced parts into one glTF mesh/node when exporting (preserving instanced nodes as EXT_mesh_gpu_instancing; default false)."},`
	`"collider":{"type":"string","enum":["none","box","sphere","capsule","convex","quickhull","mesh"],"description":"Optional KHR_physics_rigid_bodies collider override for .glb export (default 'none' emits part-authored colliders)."},`
	`"cull_hidden":{"type":"boolean","description":"Cull faces 100% covered by flush opposite-facing opaque solids before baking/export (default false)."},`
	`"quantize":{"type":"boolean","description":"Quantize vertex attributes using KHR_mesh_quantization when exporting .glb (default false)."},`
	`"batch_flat":{"type":"boolean","description":"Merge >= 2 opaque matte dielectric flat primitives per mesh into one primitive using COLOR_0 (default false)."},`
	`"lods":{"type":"integer","description":"Number of LOD levels to export (0 or 1 = LOD0 only; 2..8 emits <name>_LOD0.._LOD{N-1} sharing LOD0 textures, default 0)."},`
	`"lod_ratio":{"type":"number","description":"Per-step triangle retention ratio between consecutive LOD levels in 0.05..0.95 (default 0.5)."},`
	`"bake_res":{"type":"integer","description":"Bake procedural PBR textures at this resolution (32..4096; 0 disables baking, default 0)."},`
	`"bake_flat":{"type":"boolean","description":"Also bake flat pbr(...) materials when baking (default false skips flat materials so they remain lightweight glTF factors)."},`
	`"bake_materials":{"type":"array","items":{"type":"string"},"description":"Optional list of material names to bake; skips other materials and supports standalone baking to maps_dir without geometry."},`
	`"atlas":{"type":"boolean","description":"Pack all materials (and visible parts) into one shared UV atlas and single glTF material (default false)."},`
	`"ao_samples":{"type":"integer","description":"Hemisphere raytraced AO samples per texel when baking (default 32; 0 disables AO)."},`
	`"ao_in_albedo":{"type":"number","description":"Linear-space crevice AO grounding folded into albedo (0..1, default 0.30; 0 disables)."},`
	`"edge_width":{"type":"number","description":"Sharp edge_wear/cavity falloff width in meters (0 = auto 3.5% bbox diag capped per feature, > 0 = explicit width)."},`
	`"channel":{"type":"string","enum":["shaded","clay","albedo","normal","roughness","metallic","ao","uv","sheen","clearcoat","anisotropy","specular","transmission","thickness","weights","vcolor"],"description":"Preview output channel (default shaded; 'clay' renders unbaked matcap; 'weights' renders unbaked bone weights; 'vcolor' renders unbaked vertex colors/masks; PBR channels auto-bake)."},`
	`"maps_dir":{"type":"string","description":"Optional directory to write baked PBR PNG or KTX2 maps matching textures (albedo, orm, normal, emissive)."},`
	`"preset":{"type":"string","description":"Optional global smart material preset override applied to every baked material."},`
	`"textures":{"type":"string","enum":["png","ktx2","uastc","etc1s"],"description":"Embedded glTF texture format when baking (default png; ktx2 uses ETC1S for color/emissive and UASTC for normal/ORM)."},`
	`"ktx_quality":{"type":"integer","description":"KTX2 encoding quality in 1..100 (default 90)."}`;

const String SCHEMA_EVAL_HEAD @local =
	`{"type":"object","properties":{`
	`"code":{"type":"string","description":"The .kiln script or incremental statements to execute."},`
	`"source":{"type":"string","description":"Alias of code."},`
	`"preview":{"type":"boolean","description":"Render and attach a studio preview PNG when visible parts exist (default true)."},`
	`"width":{"type":"integer","description":"Preview width in pixels, clamped to 64..2048 (default 512)."},`
	`"height":{"type":"integer","description":"Preview height in pixels, clamped to 64..2048 (default 512)."},`
	`"wireframe":{"type":"boolean","description":"Overlay triangle wireframe edges on the preview (default false)."},`
	`"export_path":{"type":"string","description":"Optional .glb path to export immediately when eval succeeds."},`;

const String SCHEMA_EVAL @local =
	SCHEMA_EVAL_HEAD +++ SCHEMA_PREVIEW_CAMERA_PROPS +++ SCHEMA_EXPORT_BAKE_PROPS
	+++ `},"anyOf":[{"required":["code"]},{"required":["source"]}]}`;

const String SCHEMA_INSPECT @local =
	`{"type":"object","properties":{`
	`"part":{"type":"string","description":"Optional part, group, or instance set name to inspect; omit for all visible items."},`
	`"topic":{"type":"string","enum":["core","modeling","booleans","sculpt","selectors","curves","geo","rig","deform","materials","tex_nodes","presets","uv","trim","vfx","expressions","mcp"],"description":"Return concise .kiln reference docs for this topic instead of scene metrics."},`
	`"lint":{"type":"boolean","description":"Include triangle-level assembly contacts and geometry/assembly lint checks (default false)."},`
	`"contacts":{"type":"string","enum":["all","cross-group","summary"],"description":"Contact filtering mode when lint is enabled: 'all' (default), 'cross-group' (suppress intra-group/intra-prototype overlaps in contacts and lint), or 'summary' (omit raw contacts list, keep contacts_summary counts)."}`
	`}}`;

const String SCHEMA_EXPORT_HEAD @local =
	`{"type":"object","properties":{`
	`"path":{"type":"string","description":"Destination .glb file path."},`
	`"part":{"type":"string","description":"Optional part, group, or instance set name to export; omit for all visible items."},`
	`"preview_path":{"type":"string","description":"Optional .png path to render a studio preview alongside the .glb."},`;

const String SCHEMA_EXPORT @local =
	SCHEMA_EXPORT_HEAD +++ SCHEMA_PREVIEW_CAMERA_PROPS +++ SCHEMA_EXPORT_BAKE_PROPS
	+++ `},"required":["path"]}`;

const String SCHEMA_TX @local =
	`{"type":"object","properties":{`
	`"action":{"type":"string","enum":["checkpoint","rollback","undo","reset"],"description":"Transaction action to execute."},`
	`"tag":{"type":"string","description":"Checkpoint tag name (required for checkpoint and rollback)."}`
	`},"required":["action"]}`;

<*
 Build an `mcp::Server` wired to `host` with the `eval`, `inspect`, `export`, and `tx` tools.

 @param [&inout] host : "Host state owning the evaluator and optional write sandbox; must outlive the server"

 @return "Configured MCP server ready for `handle_message`, `serve`, or `Listener.pump`"
*>
fn mcp::Server new_mcp_server(ServerHost* host)
{
	if (host.evaluator != null && host.root_dir.len > 0)
	{
		host.evaluator.set_sandbox_root(host.root_dir);
		host.evaluator.set_base_dir(host.root_dir);
	}

	mcp::Server server = mcp::new_server({
		.name = "kiln",
		.version = KILN_VERSION,
	});

	server.add_tool({
		.name = "eval",
		.description = "Execute a .kiln modeling script transactionally against the persistent scene "
			"(rolls back atomically on error). Iterate fast unbaked (bake_res=0, channel='clay', view='quad'), "
			"pass tileable=true on shared procedural materials, and use instance()/instances() for repeated parts. "
			"Returns a JSON report with part stats and, by default, a studio preview PNG. Optionally exports .glb in the same call.",
		.input_schema = SCHEMA_EVAL,
		.handler = &tool_eval,
		.user_data = host,
		.raw_content = true,
	});

	server.add_tool({
		.name = "inspect",
		.description = "Inspect scene topology, bounds, UV coverage, texel density, budget summary, materials, and optional triangle-level contacts/lint "
			"checks — or pass `topic` (core [call first for best practices], modeling, booleans, sculpt, selectors, curves, geo, rig, deform, materials, tex_nodes, presets, uv, trim, vfx, expressions, mcp) to read concise .kiln docs.",
		.input_schema = SCHEMA_INSPECT,
		.handler = &tool_inspect,
		.user_data = host,
	});

	server.add_tool({
		.name = "export",
		.description = "Export visible scene geometry (or a single named part) to a binary glTF 2.0 (.glb) file, "
			"and optionally write a rendered studio preview PNG.",
		.input_schema = SCHEMA_EXPORT,
		.handler = &tool_export,
		.user_data = host,
	});

	server.add_tool({
		.name = "tx",
		.description = "Manage scene transaction state: save a named checkpoint, roll back to one, "
			"undo the last eval/rollback, or reset the scene completely.",
		.input_schema = SCHEMA_TX,
		.handler = &tool_tx,
		.user_data = host,
	});

	return server;
}

<*
 Run the MCP JSON-RPC server over stdin/stdout until EOF.

 @param [&inout] host : "Server host owning the evaluator"
*>
fn void serve_stdio(ServerHost* host)
{
	mcp::Server server = new_mcp_server(host);
	server.serve();
}

<*
 Run the MCP server on loopback HTTP (`127.0.0.1:<port>/mcp`) until stopped.

 @param [&inout] host : "Server host owning the evaluator"
 @param port : "TCP port to bind on 127.0.0.1 (`1..65535`)"

 @return? TOOL_BAD_ARGS, mcp::Listener.start!
*>
fn void? serve_http(ServerHost* host, int port)
{
	if (port <= 0 || port > 65535) return TOOL_BAD_ARGS~;

	mcp::Server server = new_mcp_server(host);
	mcp::Listener listener;
	listener.start(port)!;
	defer listener.stop();

	io::eprintfn("kiln %s MCP HTTP server listening on http://127.0.0.1:%d/mcp", KILN_VERSION, port);

	while (listener.listening())
	{
		if (listener.pump(&server) == 0)
		{
			(void)thread::sleep_ms(5);
		}
	}
}

// ============================================================================
// JSON formatting helpers
// ============================================================================

fn void append_json_string(DString* out, String text) @private
{
	out.append_char('"');
	mcp::json_escape_into(out, text);
	out.append_char('"');
}

fn void append_json_num(DString* out, double v) @private
{
	if (!math::is_finite(v) || math::abs(v) < 1e-12)
	{
		out.append_char('0');
		return;
	}
	out.appendf("%.6g", v);
}

fn void append_json_vec3(DString* out, Vec3d v) @private
{
	out.append_char('[');
	append_json_num(out, v.x);
	out.append_char(',');
	append_json_num(out, v.y);
	out.append_char(',');
	append_json_num(out, v.z);
	out.append_char(']');
}

fn void append_json_vec3f(DString* out, Vec3f v) @private
{
	out.append_char('[');
	append_json_num(out, (double)v.x);
	out.append_char(',');
	append_json_num(out, (double)v.y);
	out.append_char(',');
	append_json_num(out, (double)v.z);
	out.append_char(']');
}

fn void append_json_vec4f(DString* out, Vec4f v) @private
{
	out.append_char('[');
	append_json_num(out, (double)v.x);
	out.append_char(',');
	append_json_num(out, (double)v.y);
	out.append_char(',');
	append_json_num(out, (double)v.z);
	out.append_char(',');
	append_json_num(out, (double)v.w);
	out.append_char(']');
}

fn void append_export_stats_fields(DString* out, String path_str, GlbExportStats stats) @private
{
	out.append_string(`"path":`);
	append_json_string(out, path_str);
	out.appendf(
		`,"nodes":%d,"meshes":%d,"primitives":%d,"materials":%d,"vertices":%d,"triangles":%d,"instances":%d,"colliders":%d,"collider_meshes":%d,"animations":%d,"bytes":%d`,
		stats.nodes,
		stats.meshes,
		stats.primitives,
		stats.materials,
		stats.vertices,
		stats.triangles,
		stats.instances,
		stats.colliders,
		stats.collider_meshes,
		stats.animations,
		stats.bytes
	);
}

// ============================================================================
// Argument and path validation helpers
// ============================================================================

fn ServerHost*? require_host(void* user_data, DString* detail) @private
{
	ServerHost* host = (ServerHost*)user_data;
	if (host == null || host.evaluator == null)
	{
		detail.append_string("server host has no active evaluator");
		return TOOL_FAILED~;
	}
	return host;
}

fn bool has_non_null_arg(Object* args, String key) @local
{
	if (args == null || !args.has_key(key)) return false;
	if (try obj = args.get(key))
	{
		return !obj.is_null();
	}
	return false;
}

fn bool? opt_bool(Object* args, String key, bool fallback, DString* detail) @local
{
	if (!has_non_null_arg(args, key)) return fallback;
	bool? val = args.get_bool(key);
	if (catch val)
	{
		detail.appendf("argument `%s` must be a boolean", key);
		return TOOL_BAD_ARGS~;
	}
	return val;
}

fn int? opt_int(Object* args, String key, int fallback, DString* detail) @local
{
	if (!has_non_null_arg(args, key)) return fallback;
	int? val = args.get_int(key);
	if (catch val)
	{
		detail.appendf("argument `%s` must be an integer", key);
		return TOOL_BAD_ARGS~;
	}
	return val;
}

fn double? opt_float(Object* args, String key, double fallback, DString* detail) @local
{
	if (!has_non_null_arg(args, key)) return fallback;
	double? val = args.get_float(key);
	if (catch val)
	{
		detail.appendf("argument `%s` must be a number", key);
		return TOOL_BAD_ARGS~;
	}
	return val;
}

fn String? opt_string(Object* args, String key, String fallback, DString* detail) @local
{
	if (!has_non_null_arg(args, key)) return fallback;
	String? val = args.get_string(key);
	if (catch val)
	{
		detail.appendf("argument `%s` must be a string", key);
		return TOOL_BAD_ARGS~;
	}
	return val;
}

fn void? parse_preview_camera_args(
	Object* args,
	preview::PreviewOptions* opts,
	bool* out_has_explicit_cam,
	DString* detail) @local
{
	*out_has_explicit_cam = false;
	if (args == null) return;

	if (has_non_null_arg(args, "cam_yaw"))
	{
		double v = opt_float(args, "cam_yaw", 0.0, detail)!;
		if (!math::is_finite(v) || !math::is_finite((float)v))
		{
			detail.append_string("`cam_yaw` must be a finite number");
			return TOOL_BAD_ARGS~;
		}
		opts.has_cam_yaw = true;
		opts.cam_yaw_deg = (float)v;
		*out_has_explicit_cam = true;
	}
	if (has_non_null_arg(args, "cam_pitch"))
	{
		double v = opt_float(args, "cam_pitch", 0.0, detail)!;
		if (!math::is_finite(v) || !math::is_finite((float)v))
		{
			detail.append_string("`cam_pitch` must be a finite number");
			return TOOL_BAD_ARGS~;
		}
		opts.has_cam_pitch = true;
		opts.cam_pitch_deg = (float)v;
		*out_has_explicit_cam = true;
	}
	if (has_non_null_arg(args, "cam_zoom"))
	{
		double v = opt_float(args, "cam_zoom", 1.0, detail)!;
		if (!math::is_finite(v) || v <= 0.0 || !math::is_finite((float)v))
		{
			detail.append_string("`cam_zoom` must be a positive number");
			return TOOL_BAD_ARGS~;
		}
		opts.cam_zoom = (float)v;
	}
	if (has_non_null_arg(args, "cam_dist"))
	{
		double v = opt_float(args, "cam_dist", 0.0, detail)!;
		if (!math::is_finite(v) || v <= 0.0 || !math::is_finite((float)v))
		{
			detail.append_string("`cam_dist` must be a positive number");
			return TOOL_BAD_ARGS~;
		}
		opts.cam_dist = (float)v;
	}
	String cam_pos_str = opt_string(args, "cam_pos", "", detail)!;
	if (cam_pos_str.len > 0)
	{
		if (!preview::parse_vec3f_csv(cam_pos_str, &opts.cam_pos))
		{
			detail.appendf("invalid `cam_pos` `%s`: expected 'x,y,z'", cam_pos_str);
			return TOOL_BAD_ARGS~;
		}
		opts.has_cam_pos = true;
		*out_has_explicit_cam = true;
	}
	String cam_target_str = opt_string(args, "cam_target", "", detail)!;
	if (cam_target_str.len > 0)
	{
		if (!preview::parse_vec3f_csv(cam_target_str, &opts.cam_target))
		{
			detail.appendf("invalid `cam_target` `%s`: expected 'x,y,z'", cam_target_str);
			return TOOL_BAD_ARGS~;
		}
		opts.has_cam_target = true;
	}
	if (has_non_null_arg(args, "cam_perspective"))
	{
		opts.cam_perspective = opt_bool(args, "cam_perspective", true, detail)!;
		opts.has_proj_override = true;
	}
	if (has_non_null_arg(args, "cam_fov"))
	{
		double v = opt_float(args, "cam_fov", 26.0, detail)!;
		if (!math::is_finite(v) || v < 10.0 || v > 120.0)
		{
			detail.append_string("`cam_fov` must be a finite angle in 10..120");
			return TOOL_BAD_ARGS~;
		}
		opts.cam_fov_deg = (float)v;
	}
	opts.focus = opt_string(args, "focus", "", detail)!;
	opts.anim_clip = opt_string(args, "anim_clip", "", detail)!;
	if (has_non_null_arg(args, "anim_time"))
	{
		double v = opt_float(args, "anim_time", 0.0, detail)!;
		if (!math::is_finite(v))
		{
			detail.append_string("`anim_time` must be a finite number");
			return TOOL_BAD_ARGS~;
		}
		opts.anim_time = v;
		opts.has_anim_time = true;
	}
	if (has_non_null_arg(args, "anim_frames"))
	{
		int n = opt_int(args, "anim_frames", 8, detail)!;
		if (n < 2 || n > 16)
		{
			detail.append_string("`anim_frames` must be an integer in 2..16");
			return TOOL_BAD_ARGS~;
		}
		opts.anim_frames = (uint)n;
	}
}

fn String? resolve_write_path(
	ServerHost* host,
	String raw_path,
	Allocator allocator,
	DString* detail,
	bool allow_root = false
) @local
{
	if (raw_path.len == 0)
	{
		detail.append_string("output path cannot be empty");
		return TOOL_BAD_ARGS~;
	}
	foreach (ch : raw_path)
	{
		if (ch == '\0')
		{
			detail.append_string("output path contains a NUL byte");
			return TOOL_PATH_FORBIDDEN~;
		}
	}

	if (host.root_dir.len == 0) return raw_path.copy(allocator);

	if (sandbox::has_parent_segment(raw_path))
	{
		detail.appendf("path `%s` is forbidden: `..` segments are not allowed under root `%s`", raw_path, host.root_dir);
		return TOOL_PATH_FORBIDDEN~;
	}

	String? resolved = sandbox::resolve_in_sandbox(
		raw_path,
		host.root_dir,
		"",
		allocator,
		allow_root: allow_root,
		allow_absolute_inside: true
	);
	if (catch err = resolved)
	{
		if (err == sandbox::SANDBOX_FORBIDDEN)
		{
			detail.appendf("path `%s` escapes allowed root directory `%s`", raw_path, host.root_dir);
		}
		else
		{
			detail.appendf("could not resolve output path `%s` under `%s`", raw_path, host.root_dir);
		}
		return TOOL_PATH_FORBIDDEN~;
	}
	return resolved;
}

// ============================================================================
// Inspection & lint formatting (shared by MCP `inspect` and CLI `kiln inspect`)
// ============================================================================

struct RenderStats @private
{
	sz verts;   // vertices the exporter emits across all material primitives
	float acmr; // cache misses per triangle after `optimize_vertex_cache`
}

// Mirror the exporter: one cache-ordered, first-use-compacted primitive per material. UV seams
// added later by bake-time auto-unwrap are not included.
fn RenderStats render_stats(mesh::PolyMesh* m) @private => @pool()
{
	mesh::TriMesh tri = m.triangulate(tmem);
	sz tri_count = tri.tri_materials.len();
	if (tri_count == 0) return {};

	List {MatId} mats;
	mats.tinit(4);
	foreach (mat : tri.tri_materials)
	{
		if (!mats.contains(mat)) mats.push(mat);
	}

	sz nv = tri.positions.len();
	uint[] local = alloc::new_array(tmem, uint, nv);
	List {uint} idx;
	idx.tinit(tri.indices.len());
	RenderStats stats;
	double misses = 0.0;
	foreach (mat : mats)
	{
		idx.clear();
		foreach (t, tm : tri.tri_materials)
		{
			if (tm == mat) idx.push_all(tri.indices.array_view()[t * 3 : 3]);
		}
		mesh::optimize_vertex_cache(idx.array_view(), nv);
		foreach (&l : local) *l = uint::max;
		uint used = 0;
		foreach (&i : idx)
		{
			if (local[*i] == uint::max) local[*i] = used++;
			*i = local[*i];
		}
		stats.verts += used;
		misses += (double)mesh::acmr(idx.array_view(), used) * (double)(idx.len() / 3);
	}
	stats.acmr = (float)(misses / (double)tri_count);
	return stats;
}

<* Multi-part, substring, and minimum severity filters for inspect output. *>
struct InspectFilter
{
	String[] parts;                  // exact part/group prefixes (OR'd; empty = unrestricted)
	String[] match_substrs;          // case-insensitive substrings (OR'd; empty = unrestricted)
	mesh::LintSeverity min_severity; // minimum lint diagnostic severity (default INFO)
}

fn char ascii_lower(char c) @local @inline => (c >= 'A' && c <= 'Z') ? (char)(c + 32) : c;

fn bool str_contains_ci(String haystack, String needle) @local
{
	if (needle.len == 0) return true;
	if (needle.len > haystack.len) return false;
	sz limit = haystack.len - needle.len;
	for (sz i = 0; i <= limit; i++)
	{
		bool ok = true;
		for (sz j = 0; j < needle.len; j++)
		{
			if (ascii_lower(haystack[i + j]) != ascii_lower(needle[j]))
			{
				ok = false;
				break;
			}
		}
		if (ok) return true;
	}
	return false;
}

fn bool inspect_name_matches(String name, String filter) @private @inline
{
	if (filter.len == 0) return true;
	if (name == filter) return true;
	return name.len > filter.len && name.starts_with(filter) && name[filter.len] == '/';
}

fn bool inspect_filter_matches(String name, InspectFilter* f) @private
{
	if (f == null || (f.parts.len == 0 && f.match_substrs.len == 0)) return true;
	if (f.parts.len > 0)
	{
		bool hit = false;
		foreach (p : f.parts)
		{
			if (inspect_name_matches(name, p))
			{
				hit = true;
				break;
			}
		}
		if (!hit) return false;
	}
	if (f.match_substrs.len > 0)
	{
		bool hit = false;
		foreach (sub : f.match_substrs)
		{
			if (str_contains_ci(name, sub))
			{
				hit = true;
				break;
			}
		}
		if (!hit) return false;
	}
	return true;
}

fn bool inspect_filter_matches_group_subtree(String grp_name, InspectFilter* f) @private
{
	if (f == null || f.parts.len == 0) return true;
	foreach (p : f.parts)
	{
		if (inspect_name_matches(p, grp_name) || inspect_name_matches(grp_name, p)) return true;
	}
	return false;
}

fn bool inspect_filter_relation_matches(mesh::PartRelation* rel, InspectFilter* f) @local
{
	return inspect_filter_matches(rel.part_a, f) || inspect_filter_matches(rel.part_b, f);
}

fn bool inspect_filter_issue_matches(mesh::LintIssue* iss, InspectFilter* f) @local
{
	if (f != null && !mesh::lint_severity_passes(iss.severity, f.min_severity)) return false;
	if (inspect_filter_matches(iss.part, f)) return true;
	return iss.other_part.len > 0 && inspect_filter_matches(iss.other_part, f);
}

fn PolyMesh*? find_proto_leaf_mesh(mesh::Scene* scene, mesh::ProtoId pid, String rel_path) @local
{
	if (scene == null || pid == mesh::INVALID_PROTO || (ulong)pid >= (ulong)scene.prototypes.len()) return NOT_FOUND~;
	mesh::ScenePrototype* pr = scene.prototypes.get_ref((sz)pid);
	switch (pr.kind)
	{
		case EXTERNAL:
			return NOT_FOUND~;
		case MESH:
			return rel_path.len == 0 ? &pr.mesh : NOT_FOUND~;
		case GROUP:
			return rel_path.len > 0 ? find_group_leaf_mesh_rec(scene, &pr.group, rel_path) : NOT_FOUND~;
	}
}

fn PolyMesh*? find_group_leaf_mesh_rec(mesh::Scene* scene, mesh::SceneGroup* grp, String rel_path) @local
{
	if (try slash = rel_path.index_of_char('/'))
	{
		String head = rel_path[:slash];
		String tail = slash + 1 < rel_path.len ? rel_path[slash + 1..] : "";
		foreach (&c : grp.children)
		{
			if (c.name != head) continue;
			if (c.kind == GROUP && c.group != null)
			{
				return find_group_leaf_mesh_rec(scene, c.group, tail);
			}
			if (c.kind == INSTANCES && c.inst != null)
			{
				return find_proto_leaf_mesh(scene, c.inst.proto_id, tail);
			}
		}
		return NOT_FOUND~;
	}
	foreach (&c : grp.children)
	{
		if (c.name != rel_path) continue;
		if (c.kind == MESH) return &c.mesh;
		if (c.kind == INSTANCES && c.inst != null)
		{
			return find_proto_leaf_mesh(scene, c.inst.proto_id, "");
		}
	}
	return NOT_FOUND~;
}

fn PolyMesh*? find_scene_leaf_mesh(mesh::Scene* scene, String path) @local
{
	if (try slash = path.index_of_char('/'))
	{
		String head = path[:slash];
		String rest = slash + 1 < path.len ? path[slash + 1..] : "";
		if (try g = scene.find_group(head))
		{
			return find_group_leaf_mesh_rec(scene, &g.group, rest);
		}
		if (try ni = scene.find_instance_set(head))
		{
			return find_proto_leaf_mesh(scene, ni.inst.proto_id, rest);
		}
		return NOT_FOUND~;
	}
	if (try p = scene.find_part(path)) return &p.mesh;
	if (try ni = scene.find_instance_set(path))
	{
		return find_proto_leaf_mesh(scene, ni.inst.proto_id, "");
	}
	return NOT_FOUND~;
}

fn void collect_group_camera_paths(mesh::SceneGroup* grp, String prefix, List {String}* out) @local
{
	if (grp == null) return;
	foreach (&c : grp.children)
	{
		String path = string::tformat("%s/%s", prefix, c.name);
		switch (c.kind)
		{
			case CAMERA:
				if (c.camera != null) out.push(path);
			case GROUP:
				if (c.group != null) collect_group_camera_paths(c.group, path, out);
			case MESH:
			case INSTANCES:
			case LIGHT:
			case SOCKET:
				break;
		}
	}
}

<*
 Resolve `cam_name` against visible cameras in `scene` and apply its world pose to `opts`.

 @param [&in] scene : "Scene to search for the named camera"
 @param cam_name : "Camera name to resolve via `Scene.find_camera_world_pose`"
 @param [&inout] opts : "Preview options receiving eye position, target, perspective mode, and vertical FOV"
 @param [inout] detail : "Optional buffer receiving an error message listing available cameras on failure"

 @return? TOOL_FAILED
*>
fn void? apply_scene_camera(
	mesh::Scene* scene,
	String cam_name,
	preview::PreviewOptions* opts,
	DString* detail = null
) => @pool()
{
	mesh::WorldCameraPose? pose = scene.find_camera_world_pose(cam_name);
	if (catch pose)
	{
		if (detail != null)
		{
			List {String} avail;
			avail.tinit(scene.cameras.len());
			foreach (&nc : scene.cameras)
			{
				if (!nc.hidden) avail.push(nc.name);
			}
			foreach (&g : scene.groups)
			{
				if (g.hidden) continue;
				collect_group_camera_paths(&g.group, g.name, &avail);
			}
			if (avail.len() == 0)
			{
				detail.appendf("camera '%s' not found (scene has no visible cameras)", cam_name);
			}
			else
			{
				detail.appendf("camera '%s' not found (available cameras: ", cam_name);
				foreach (i, name : avail)
				{
					if (i > 0) detail.append_string(", ");
					detail.append_string(name);
				}
				detail.append_char(')');
			}
		}
		return TOOL_FAILED~;
	}

	opts.has_cam_pos = true;
	opts.cam_pos = pose.pos;
	opts.has_cam_target = true;
	opts.cam_target = pose.target;
	opts.has_proj_override = true;
	opts.cam_perspective = true;
	opts.cam_fov_deg = pose.fov_deg;
}

fn void append_part_inspect_json(
	DString* out,
	String name,
	PolyMesh* mesh_ptr,
	Vec3d pivot,
	mesh::ColliderMode collider,
	MeshInvariants inv,
	bool has_uvs,
	double uv_coverage,
	double texel_density,
	sz material_count,
	bool grounded,
	bool supported,
	sz* render_total
) @private
{
	Vec3d bmin = inv.bounds.valid ? inv.bounds.min : (Vec3d){ 0, 0, 0 };
	Vec3d bmax = inv.bounds.valid ? inv.bounds.max : (Vec3d){ 0, 0, 0 };
	RenderStats rs = mesh_ptr != null ? render_stats(mesh_ptr) : (RenderStats){};
	bool is_trigger = mesh_ptr != null && mesh_ptr.collider_is_trigger;
	bool collider_only = mesh_ptr != null && mesh_ptr.collider_only;
	bool has_vcolors = mesh_ptr != null && mesh_ptr.has_vcolors();
	bool is_skinned = mesh_ptr != null && mesh_ptr.has_skin();
	*render_total += rs.verts;

	out.append_string(`{"name":`);
	append_json_string(out, name);
	out.appendf(
		`,"verts":%d,"faces":%d,"tris":%d,"edges":%d,"watertight":%s,"consistent_winding":%s,"ok":%s,`
		`"boundary_edges":%d,"non_manifold_edges":%d,"genus":%d,"volume":`,
		inv.verts,
		inv.faces,
		inv.tris,
		inv.edges,
		inv.watertight ? "true" : "false",
		inv.consistent_winding ? "true" : "false",
		inv.ok ? "true" : "false",
		inv.boundary_edges,
		inv.non_manifold_edges,
		inv.genus
	);
	append_json_num(out, inv.volume);
	out.append_string(`,"surface_area":`);
	append_json_num(out, inv.surface_area);
	out.append_string(`,"min":`);
	append_json_vec3(out, bmin);
	out.append_string(`,"max":`);
	append_json_vec3(out, bmax);
	out.append_string(`,"size":`);
	append_json_vec3(out, inv.bounds.size());
	out.append_string(`,"center":`);
	append_json_vec3(out, inv.bounds.center());
	out.append_string(`,"pivot":`);
	append_json_vec3(out, pivot);
	out.append_string(`,"has_uvs":`);
	out.append_string(has_uvs ? "true" : "false");
	out.append_string(`,"uv_coverage":`);
	append_json_num(out, uv_coverage);
	out.append_string(`,"texel_density":`);
	append_json_num(out, texel_density);
	out.append_string(`,"collider":`);
	append_json_string(out, collider.label());
	out.appendf(
		`,"trigger":%s,"collider_only":%s,"has_vcolors":%s,"skinned":%s`,
		is_trigger ? "true" : "false",
		collider_only ? "true" : "false",
		has_vcolors ? "true" : "false",
		is_skinned ? "true" : "false"
	);
	if (is_skinned)
	{
		out.append_string(`,"skin_skeleton":`);
		append_json_string(out, mesh_ptr.skin_skeleton);
	}
	out.appendf(
		`,"material_count":%d,"grounded":%s,"supported":%s,"render_verts":%d,"acmr":`,
		material_count,
		grounded ? "true" : "false",
		supported ? "true" : "false",
		rs.verts
	);
	append_json_num(out, (double)rs.acmr);
	out.append_char('}');
}

fn void append_aabb_json(DString* out, Aabb3d box) @private
{
	Vec3d bmin = box.valid ? box.min : (Vec3d){ 0, 0, 0 };
	Vec3d bmax = box.valid ? box.max : (Vec3d){ 0, 0, 0 };
	out.append_string(`{"min":`);
	append_json_vec3(out, bmin);
	out.append_string(`,"max":`);
	append_json_vec3(out, bmax);
	out.append_string(`,"size":`);
	append_json_vec3(out, box.size());
	out.append_char('}');
}

const int MAX_INSPECT_PROTO_DEPTH @local = 16;

fn sz group_tri_count(mesh::Scene* scene, mesh::SceneGroup* grp, int depth) @private
{
	if (grp == null || depth >= MAX_INSPECT_PROTO_DEPTH) return 0;
	sz total = 0;
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case MESH:
				total += c.mesh.tri_count();
			case GROUP:
				total += group_tri_count(scene, c.group, depth);
			case INSTANCES:
				if (c.inst != null && scene != null && c.inst.transforms.len() > 0)
				{
					total += proto_tri_count(scene, c.inst.proto_id, depth + 1) * c.inst.transforms.len();
				}
			case LIGHT:
			case CAMERA:
			case SOCKET:
				break;
		}
	}
	return total;
}

fn sz proto_tri_count(mesh::Scene* scene, mesh::ProtoId pid, int depth = 0) @private
{
	if (scene == null || depth >= MAX_INSPECT_PROTO_DEPTH) return 0;
	if (pid == mesh::INVALID_PROTO || (ulong)pid >= (ulong)scene.prototypes.len()) return 0;
	mesh::ScenePrototype* pr = scene.prototypes.get_ref((sz)pid);
	switch (pr.kind)
	{
		case MESH:     return pr.mesh.tri_count();
		case GROUP:    return group_tri_count(scene, &pr.group, depth);
		case EXTERNAL: return pr.has_preview
			? (pr.preview_kind == GROUP ? group_tri_count(scene, &pr.group, depth) : pr.mesh.tri_count())
			: 0;
	}
}

fn String proto_kind_label(mesh::Scene* scene, mesh::ProtoId pid) @private
{
	if (scene == null || pid == mesh::INVALID_PROTO || (ulong)pid >= (ulong)scene.prototypes.len()) return "unknown";
	switch (scene.prototypes.get_ref((sz)pid).kind)
	{
		case MESH:     return "mesh";
		case GROUP:    return "group";
		case EXTERNAL: return "external";
	}
}

struct InstanceAttrFlags @private
{
	bool has_rotation;
	bool has_scale;
	bool has_color;
}

fn InstanceAttrFlags detect_instance_attr_flags(mesh::InstanceTransform[] transforms) @private
{
	InstanceAttrFlags flags;
	foreach (&tr : transforms)
	{
		if (!flags.has_rotation)
		{
			Vec4d r = kmath::quat_norm(tr.rotation);
			if (math::abs(r.x) > 1e-6 || math::abs(r.y) > 1e-6 || math::abs(r.z) > 1e-6
				|| math::abs(math::abs(r.w) - 1.0) > 1e-6)
			{
				flags.has_rotation = true;
			}
		}
		if (!flags.has_scale)
		{
			if (math::abs(tr.scale.x - 1.0) > 1e-6 || math::abs(tr.scale.y - 1.0) > 1e-6
				|| math::abs(tr.scale.z - 1.0) > 1e-6)
			{
				flags.has_scale = true;
			}
		}
		if (tr.has_color) flags.has_color = true;
		if (flags.has_rotation && flags.has_scale && flags.has_color) break;
	}
	return flags;
}

fn void append_instance_set_inspect_json(
	DString* out,
	mesh::Scene* scene,
	mesh::SceneNamedInstanceSet* ni
) @private
{
	long proto_id = ni.inst.proto_id == mesh::INVALID_PROTO ? -1 : (long)ni.inst.proto_id;
	String proto_kind = proto_kind_label(scene, ni.inst.proto_id);
	sz count = ni.inst.transforms.len();
	InstanceAttrFlags flags = detect_instance_attr_flags(ni.inst.transforms.array_view());
	sz unique_tris = proto_tri_count(scene, ni.inst.proto_id);
	sz instanced_tris = unique_tris * count;
	Aabb3d box = scene != null ? ni.inst.aabb(scene) : (Aabb3d){};

	out.append_string(`{"name":`);
	append_json_string(out, ni.name);
	out.appendf(`,"proto_id":%d,"proto_kind":`, proto_id);
	append_json_string(out, proto_kind);
	out.appendf(
		`,"count":%d,"has_rotation":%s,"has_scale":%s,"has_color":%s,"unique_triangles":%d,"instanced_triangles":%d,"bounds":`,
		count,
		flags.has_rotation ? "true" : "false",
		flags.has_scale ? "true" : "false",
		flags.has_color ? "true" : "false",
		unique_tris,
		instanced_tris
	);
	append_aabb_json(out, box);
	out.append_char('}');
}

fn void append_group_children_json(
	DString* out,
	mesh::Scene* scene,
	mesh::SceneGroup* grp,
	Mat4d cur
) @private
{
	foreach (i, &c : grp.children)
	{
		if (i > 0) out.append_char(',');
		out.append_string(`{"name":`);
		append_json_string(out, c.name);
		switch (c.kind)
		{
			case MESH:
				out.append_string(`,"kind":"mesh"}`);
			case GROUP:
				out.append_string(`,"kind":"group"`);
				if (c.group != null)
				{
					Mat4d child_cur = cur.mul(c.group.local_matrix());
					Aabb3d child_box = c.group.aabb(cur, scene);
					out.append_string(`,"bounds":`);
					append_aabb_json(out, child_box);
					out.append_string(`,"children":[`);
					append_group_children_json(out, scene, c.group, child_cur);
					out.append_char(']');
				}
				out.append_char('}');
			case INSTANCES:
				out.append_string(`,"kind":"instances"`);
				long proto_id = -1;
				sz count = 0;
				Aabb3d child_box;
				if (c.inst != null)
				{
					if (c.inst.proto_id != mesh::INVALID_PROTO) proto_id = (long)c.inst.proto_id;
					count = c.inst.transforms.len();
					if (scene != null) child_box = c.inst.aabb(scene, cur);
				}
				out.appendf(`,"proto_id":%d,"count":%d,"bounds":`, proto_id, count);
				append_aabb_json(out, child_box);
				out.append_char('}');
			case LIGHT:
				out.append_string(`,"kind":"light"}`);
			case CAMERA:
				out.append_string(`,"kind":"camera"}`);
			case SOCKET:
				out.append_string(`,"kind":"socket"}`);
		}
	}
}

fn void append_group_inspect_json(
	DString* out,
	mesh::Scene* scene,
	String name,
	mesh::SceneGroup* grp,
	Mat4d parent_xform
) @private => @pool()
{
	Aabb3d box = grp.aabb(parent_xform, scene);
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	Vec3d bmin = box.valid ? box.min : (Vec3d){ 0, 0, 0 };
	Vec3d bmax = box.valid ? box.max : (Vec3d){ 0, 0, 0 };
	out.append_string(`{"name":`);
	append_json_string(out, name);
	out.append_string(`,"translation":`);
	append_json_vec3(out, grp.translation);
	out.append_string(`,"scale":`);
	append_json_vec3(out, grp.scale);
	out.append_string(`,"min":`);
	append_json_vec3(out, bmin);
	out.append_string(`,"max":`);
	append_json_vec3(out, bmax);
	out.append_string(`,"size":`);
	append_json_vec3(out, box.size());
	out.append_string(`,"children":[`);
	append_group_children_json(out, scene, grp, cur);
	out.append_char(']');
	if (!grp.extras.is_empty())
	{
		out.append_string(`,"extras":`);
		out.append_string(grp.extras.to_json(tmem));
	}
	out.append_char('}');
}

struct InspectSummaryStats @private
{
	sz non_inst_tris;
	sz instance_sets;
	sz instances;
	sz unique_proto_tris;
	sz inst_expanded_tris;
	sz lights;
	sz cameras;
	sz sockets;
	Aabb3d bounds;
}

fn String light_kind_label(mesh::LightKind kind) @local
{
	switch (kind)
	{
		case POINT:       return "point";
		case SPOT:        return "spot";
		case DIRECTIONAL: return "directional";
	}
}

fn void append_light_entry_json(DString* out, String name, mesh::SceneLight* light, Mat4d parent_xform) @local
{
	out.append_string(`{"name":`);
	append_json_string(out, name);
	out.append_string(`,"kind":`);
	append_json_string(out, light_kind_label(light.kind));
	out.append_string(`,"color":`);
	append_json_vec3f(out, light.color);
	out.append_string(`,"intensity":`);
	append_json_num(out, (double)light.intensity);
	out.append_string(`,"range":`);
	append_json_num(out, (double)light.range);
	if (light.kind == SPOT)
	{
		out.append_string(`,"inner_cone_deg":`);
		append_json_num(out, (double)light.inner_cone_deg);
		out.append_string(`,"outer_cone_deg":`);
		append_json_num(out, (double)light.outer_cone_deg);
	}
	out.append_string(`,"pos":`);
	append_json_vec3(out, parent_xform.mul_point(light.translation));
	out.append_char('}');
}

fn void append_camera_entry_json(DString* out, String name, mesh::SceneCamera* cam, Mat4d parent_xform) @local
{
	out.append_string(`{"name":`);
	append_json_string(out, name);
	out.append_string(`,"fov_deg":`);
	append_json_num(out, (double)cam.fov_deg);
	out.append_string(`,"znear":`);
	append_json_num(out, (double)cam.znear);
	out.append_string(`,"zfar":`);
	append_json_num(out, (double)cam.zfar);
	out.append_string(`,"pos":`);
	append_json_vec3(out, parent_xform.mul_point(cam.translation));
	out.append_char('}');
}

fn void append_socket_entry_json(DString* out, String name, mesh::SceneSocket* sock, Mat4d parent_xform) @local
{
	out.append_string(`{"name":`);
	append_json_string(out, name);
	out.append_string(`,"pos":`);
	append_json_vec3(out, parent_xform.mul_point(sock.translation));
	out.append_char('}');
}

fn void append_group_rig_entries_json(
	DString* out,
	mesh::SceneGroup* grp,
	String prefix,
	Mat4d parent_xform,
	InspectFilter* filter,
	mesh::GroupChildKind target_kind,
	sz* written
) @local => @pool()
{
	if (grp == null) return;
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	foreach (&c : grp.children)
	{
		String child_path = string::tformat("%s/%s", prefix, c.name);
		if (c.kind == GROUP && c.group != null)
		{
			append_group_rig_entries_json(out, c.group, child_path, cur, filter, target_kind, written);
			continue;
		}
		if (c.kind != target_kind || !inspect_filter_matches(child_path, filter)) continue;
		switch (target_kind)
		{
			case LIGHT:
				if (c.light != null)
				{
					if ((*written)++ > 0) out.append_char(',');
					append_light_entry_json(out, child_path, c.light, cur);
				}
			case CAMERA:
				if (c.camera != null)
				{
					if ((*written)++ > 0) out.append_char(',');
					append_camera_entry_json(out, child_path, c.camera, cur);
				}
			case SOCKET:
				if (c.socket != null)
				{
					if ((*written)++ > 0) out.append_char(',');
					append_socket_entry_json(out, child_path, c.socket, cur);
				}
			case MESH:
			case GROUP:
			case INSTANCES:
				break;
		}
	}
}

fn Aabb3d mesh_xform_aabb(PolyMesh* m, Mat4d xform) @private
{
	if (m == null || m.verts.len() == 0) return {};
	if (xform.is_identity()) return m.aabb();
	Aabb3d box;
	foreach (v : m.verts) box.expand(xform.mul_point(v));
	return box;
}

fn void record_summary_instance_set(
	mesh::Scene* scene,
	mesh::SceneInstanceSet* inst,
	Mat4d parent_xform,
	InspectSummaryStats* stats,
	List {mesh::ProtoId}* seen_protos
) @private
{
	if (inst == null) return;
	stats.instance_sets++;
	sz cnt = inst.transforms.len();
	stats.instances += cnt;
	if (cnt == 0 || scene == null) return;

	sz ptris = proto_tri_count(scene, inst.proto_id);
	stats.inst_expanded_tris += ptris * cnt;
	if (inst.proto_id != mesh::INVALID_PROTO && !seen_protos.contains(inst.proto_id))
	{
		seen_protos.push(inst.proto_id);
		stats.unique_proto_tris += ptris;
	}
	stats.bounds.merge(inst.aabb(scene, parent_xform));
}

fn void collect_group_summary_stats_filtered(
	mesh::Scene* scene,
	String prefix,
	mesh::SceneGroup* grp,
	Mat4d parent_xform,
	InspectFilter* filter,
	InspectSummaryStats* stats,
	List {mesh::ProtoId}* seen_protos
) @local => @pool()
{
	if (grp == null) return;
	Mat4d cur = parent_xform.mul(grp.local_matrix());
	foreach (&c : grp.children)
	{
		String child_path = string::tformat("%s/%s", prefix, c.name);
		switch (c.kind)
		{
			case MESH:
				if (inspect_filter_matches(child_path, filter))
				{
					stats.non_inst_tris += c.mesh.tri_count();
					stats.bounds.merge(mesh_xform_aabb(&c.mesh, cur));
				}
			case GROUP:
				if (c.group != null)
				{
					collect_group_summary_stats_filtered(
						scene, child_path, c.group, cur, filter, stats, seen_protos
					);
				}
			case INSTANCES:
				if (c.inst != null && inspect_filter_matches(child_path, filter))
				{
					record_summary_instance_set(scene, c.inst, cur, stats, seen_protos);
				}
			case LIGHT:
				if (c.light != null && inspect_filter_matches(child_path, filter)) stats.lights++;
			case CAMERA:
				if (c.camera != null && inspect_filter_matches(child_path, filter)) stats.cameras++;
			case SOCKET:
				if (c.socket != null && inspect_filter_matches(child_path, filter)) stats.sockets++;
		}
	}
}

fn InspectSummaryStats collect_inspect_summary_stats_filtered(mesh::Scene* scene, InspectFilter* filter) @local
{
	InspectSummaryStats stats;
	if (scene == null) return stats;

	bool has_filter = filter != null && (filter.parts.len > 0 || filter.match_substrs.len > 0);
	List {mesh::ProtoId} seen_protos;
	seen_protos.tinit(scene.prototypes.len());

	foreach (&p : scene.parts)
	{
		if (has_filter ? !inspect_filter_matches(p.name, filter) : p.hidden) continue;
		stats.non_inst_tris += p.mesh.tri_count();
		stats.bounds.merge(p.mesh.aabb());
	}

	Mat4d ident = kmath::mat4d_identity();
	foreach (&grp : scene.groups)
	{
		bool grp_matches = has_filter
			? inspect_filter_matches_group_subtree(grp.name, filter)
			: !grp.hidden;
		if (!grp_matches) continue;
		collect_group_summary_stats_filtered(scene, grp.name, &grp.group, ident, filter, &stats, &seen_protos);
	}

	foreach (&ni : scene.instances)
	{
		if (has_filter ? !inspect_filter_matches(ni.name, filter) : ni.hidden) continue;
		record_summary_instance_set(scene, &ni.inst, ident, &stats, &seen_protos);
	}

	foreach (&nl : scene.lights)
	{
		if (!nl.hidden && inspect_filter_matches(nl.name, filter)) stats.lights++;
	}
	foreach (&nc : scene.cameras)
	{
		if (!nc.hidden && inspect_filter_matches(nc.name, filter)) stats.cameras++;
	}
	foreach (&ns : scene.sockets)
	{
		if (!ns.hidden && inspect_filter_matches(ns.name, filter)) stats.sockets++;
	}
	return stats;
}

// Collect summary triangle, instance, and expanded world-bounds stats inside an active `@pool()`.
fn InspectSummaryStats collect_inspect_summary_stats(mesh::Scene* scene, String part_name) @private
{
	String[1] parts = { part_name };
	InspectFilter filter = { .parts = part_name.len > 0 ? parts[..] : {} };
	return collect_inspect_summary_stats_filtered(scene, &filter);
}

fn void append_inspect_lint_and_contacts(
	DString* out,
	mesh::SceneLintReport* report,
	InspectFilter* filter,
	mesh::ContactsMode contacts_mode
) @local
{
	out.append_string(`,"lint":[`);
	sz iss_written = 0;
	foreach (&iss : report.issues)
	{
		if (!inspect_filter_issue_matches(iss, filter)) continue;
		if (iss_written++ > 0) out.append_char(',');
		out.append_string(`{"part":`);
		append_json_string(out, iss.part);
		if (iss.other_part.len > 0)
		{
			out.append_string(`,"other_part":`);
			append_json_string(out, iss.other_part);
		}
		out.append_string(`,"code":`);
		append_json_string(out, iss.code);
		out.append_string(`,"severity":`);
		append_json_string(out, iss.severity);
		out.append_string(`,"message":`);
		append_json_string(out, iss.message);
		out.append_char('}');
	}

	sz total = 0;
	sz contact_cnt = 0;
	sz intersecting_cnt = 0;
	sz near_gap_cnt = 0;
	sz intra_group_cnt = 0;
	sz cross_group_cnt = 0;
	sz cross_intersecting_cnt = 0;
	sz cross_near_gap_cnt = 0;
	foreach (&rel : report.relations)
	{
		if (!inspect_filter_relation_matches(rel, filter)) continue;
		total++;
		bool intra = mesh::is_intra_group_pair(rel.part_a, rel.part_b);
		if (intra)
		{
			intra_group_cnt++;
		}
		else
		{
			cross_group_cnt++;
		}
		switch (rel.kind)
		{
			case CONTACT:
				contact_cnt++;
			case INTERSECTING:
				intersecting_cnt++;
				if (!intra) cross_intersecting_cnt++;
			case NEAR_GAP:
				near_gap_cnt++;
				if (!intra) cross_near_gap_cnt++;
		}
	}

	out.appendf(
		`],"contacts_summary":{"total":%d,"contact":%d,"intersecting":%d,"near_gap":%d,"intra_group":%d,"cross_group":%d,"cross_group_intersecting":%d,"cross_group_near_gap":%d},"contacts":[`,
		total,
		contact_cnt,
		intersecting_cnt,
		near_gap_cnt,
		intra_group_cnt,
		cross_group_cnt,
		cross_intersecting_cnt,
		cross_near_gap_cnt
	);

	if (contacts_mode != SUMMARY)
	{
		sz rel_written = 0;
		foreach (&rel : report.relations)
		{
			if (!inspect_filter_relation_matches(rel, filter)) continue;
			if (contacts_mode == CROSS_GROUP && mesh::is_intra_group_pair(rel.part_a, rel.part_b)) continue;
			if (rel_written++ > 0) out.append_char(',');
			out.append_string(`{"a":`);
			append_json_string(out, rel.part_a);
			out.append_string(`,"b":`);
			append_json_string(out, rel.part_b);
			out.append_string(`,"kind":`);
			append_json_string(out, rel.kind.label());
			out.append_string(`,"distance":`);
			append_json_num(out, rel.distance);
			out.append_string(`,"penetration":`);
			append_json_num(out, rel.penetration);
			if (rel.has_contact_pos)
			{
				out.append_string(`,"pos":[`);
				append_json_num(out, rel.contact_pos.x);
				out.append_char(',');
				append_json_num(out, rel.contact_pos.y);
				out.append_char(',');
				append_json_num(out, rel.contact_pos.z);
				out.append_char(']');
			}
			out.append_char('}');
		}
	}
	out.append_char(']');
}

<*
 Format filtered scene geometry invariants, budget summary, materials, and optional triangle-level
 contacts and lint diagnostics as JSON.

 @param [&in] scene : "Scene to inspect"
 @param filter : "Part, substring, and minimum severity filters"
 @param lint : "When true, append `lint`, `contacts_summary`, and `contacts` fields"
 @param [&inout] allocator : "Allocator owning the returned JSON string"
 @param [in] tex_programs : "Optional compiled Tex-Pipe shader map used to mark procedural materials"
 @param contacts_mode : "Filtering mode for `contacts` and pairwise `lint` issues when `lint` is true"

 @return "Owned JSON string; release with `alloc::free(allocator, str)`"
*>
fn String format_inspect_json_filtered(
	mesh::Scene* scene,
	InspectFilter filter,
	bool lint = false,
	Allocator allocator = mem,
	HashMap {mesh::MatId, tex::TexProgram}* tex_programs = null,
	mesh::ContactsMode contacts_mode = ALL
)
{
	// Keep the output buffer and lint report on `mem` outside `@pool` so callers may safely pass `tmem`.
	DString out;
	out.init(mem, 2048);
	defer out.free();

	bool has_filter = filter.parts.len > 0 || filter.match_substrs.len > 0;
	mesh::LintOptions lopts = mesh::default_lint_options();
	lopts.part_name = (filter.parts.len == 1 && filter.match_substrs.len == 0) ? filter.parts[0] : "";
	lopts.contacts_mode = contacts_mode;
	bool[] tex_flags = {};
	defer if (tex_flags.len > 0) alloc::free(mem, tex_flags);
	if (tex_programs != null && scene.materials.len() > 0)
	{
		tex_flags = alloc::new_array(mem, bool, scene.materials.len());
		for (sz i = 0; i < scene.materials.len(); i++)
		{
			tex_flags[i] = tex_programs.has_key((mesh::MatId)i);
		}
		lopts.textured_mats = tex_flags;
	}
	mesh::SceneLintReport report = mesh::lint_scene(scene, lopts, mem);
	defer report.free();

	@pool()
	{
		out.append_string(`{"parts":[`);
		sz written_parts = 0;
		sz render_verts = 0;
		foreach (&info : report.parts)
		{
			if (!inspect_filter_matches(info.name, &filter)) continue;
			if (written_parts++ > 0) out.append_char(',');
			PolyMesh* mesh_ptr = info.scene_index >= 0
				? &scene.parts.get_ref(info.scene_index).mesh
				: (find_scene_leaf_mesh(scene, info.name) ?? null);
			append_part_inspect_json(
				&out,
				info.name,
				mesh_ptr,
				info.pivot,
				info.collider,
				info.inv,
				info.has_uvs,
				info.uv_coverage,
				info.texel_density_hint,
				info.material_count,
				info.grounded,
				info.supported,
				&render_verts
			);
		}
		// Fallback when caller explicitly inspects a hidden part (excluded from `report.parts`).
		if (has_filter && written_parts == 0)
		{
			foreach (&part : scene.parts)
			{
				if (!inspect_filter_matches(part.name, &filter)) continue;
				if (written_parts++ > 0) out.append_char(',');
				MeshInvariants inv = mesh::check_invariants(&part.mesh);
				bool has_uvs = part.mesh.uvs.len() > 0 && part.mesh.uvs.len() == part.mesh.face_verts.len();
				append_part_inspect_json(
					&out, part.name, &part.mesh, part.mesh.pivot, part.mesh.collider, inv, has_uvs, 0.0, 0.0, 0, false, false, &render_verts
				);
			}
		}

		if (scene.groups.len() > 0)
		{
			out.append_string(`],"groups":[`);
			sz written_groups = 0;
			Mat4d ident = kmath::mat4d_identity();
			foreach (&grp : scene.groups)
			{
				if (has_filter)
				{
					if (!inspect_filter_matches(grp.name, &filter)) continue;
				}
				else if (grp.hidden)
				{
					continue;
				}
				if (written_groups++ > 0) out.append_char(',');
				append_group_inspect_json(&out, scene, grp.name, &grp.group, ident);
			}
		}

		bool has_root_instances = false;
		foreach (&ni : scene.instances)
		{
			if (has_filter ? inspect_filter_matches(ni.name, &filter) : !ni.hidden)
			{
				has_root_instances = true;
				break;
			}
		}
		if (has_root_instances)
		{
			out.append_string(`],"instances":[`);
			sz written_instances = 0;
			foreach (&ni : scene.instances)
			{
				if (has_filter ? !inspect_filter_matches(ni.name, &filter) : ni.hidden) continue;
				if (written_instances++ > 0) out.append_char(',');
				append_instance_set_inspect_json(&out, scene, ni);
			}
		}

		Mat4d rig_ident = kmath::mat4d_identity();
		out.append_string(`],"lights":[`);
		sz written_lights = 0;
		foreach (&nl : scene.lights)
		{
			if (nl.hidden || !inspect_filter_matches(nl.name, &filter)) continue;
			if (written_lights++ > 0) out.append_char(',');
			append_light_entry_json(&out, nl.name, &nl.light, rig_ident);
		}
		foreach (&grp : scene.groups)
		{
			if (grp.hidden) continue;
			bool grp_matches = has_filter
				? inspect_filter_matches_group_subtree(grp.name, &filter)
				: true;
			if (!grp_matches) continue;
			append_group_rig_entries_json(&out, &grp.group, grp.name, rig_ident, &filter, LIGHT, &written_lights);
		}

		out.append_string(`],"cameras":[`);
		sz written_cameras = 0;
		foreach (&nc : scene.cameras)
		{
			if (nc.hidden || !inspect_filter_matches(nc.name, &filter)) continue;
			if (written_cameras++ > 0) out.append_char(',');
			append_camera_entry_json(&out, nc.name, &nc.camera, rig_ident);
		}
		foreach (&grp : scene.groups)
		{
			if (grp.hidden) continue;
			bool grp_matches = has_filter
				? inspect_filter_matches_group_subtree(grp.name, &filter)
				: true;
			if (!grp_matches) continue;
			append_group_rig_entries_json(&out, &grp.group, grp.name, rig_ident, &filter, CAMERA, &written_cameras);
		}

		out.append_string(`],"sockets":[`);
		sz written_sockets = 0;
		foreach (&ns : scene.sockets)
		{
			if (ns.hidden || !inspect_filter_matches(ns.name, &filter)) continue;
			if (written_sockets++ > 0) out.append_char(',');
			append_socket_entry_json(&out, ns.name, &ns.socket, rig_ident);
		}
		foreach (&grp : scene.groups)
		{
			if (grp.hidden) continue;
			bool grp_matches = has_filter
				? inspect_filter_matches_group_subtree(grp.name, &filter)
				: true;
			if (!grp_matches) continue;
			append_group_rig_entries_json(&out, &grp.group, grp.name, rig_ident, &filter, SOCKET, &written_sockets);
		}

		out.append_string(`],"skeletons":[`);
		sz written_skeletons = 0;
		foreach (&nsk : scene.skeletons)
		{
			if (nsk.hidden || !inspect_filter_matches(nsk.name, &filter)) continue;
			if (written_skeletons++ > 0) out.append_char(',');
			sz roots = 0;
			sz constrained = 0;
			foreach (&j : nsk.skeleton.joints)
			{
				if (j.parent < 0) roots++;
				if (j.has_limit && j.limit.constrained) constrained++;
			}
			out.append_string(`{"name":`);
			append_json_string(&out, nsk.name);
			out.appendf(
				`,"joints":%d,"roots":%d,"constrained_joints":%d,"has_pose":%s,"joint_list":[`,
				nsk.skeleton.joints.len(),
				roots,
				constrained,
				nsk.skeleton.has_pose ? "true" : "false"
			);
			foreach (ji, &j : nsk.skeleton.joints)
			{
				if (ji > 0) out.append_char(',');
				out.append_string(`{"name":`);
				append_json_string(&out, j.name);
				out.appendf(`,"parent":%d,"pos":`, j.parent);
				append_json_vec3(&out, j.position);
				out.appendf(`,"constrained":%s}`, (j.has_limit && j.limit.constrained) ? "true" : "false");
			}
			out.append_string(`]}`);
		}

		out.append_string(`],"materials":[`);

		foreach (i, mat : scene.materials)
		{
			if (i > 0) out.append_char(',');
			out.append_string(`{"name":`);
			append_json_string(&out, mat.name);
			out.append_string(`,"base_color":`);
			append_json_vec4f(&out, mat.base_color);
			out.append_string(`,"metallic":`);
			append_json_num(&out, (double)mat.metallic);
			out.append_string(`,"roughness":`);
			append_json_num(&out, (double)mat.roughness);
			out.append_string(`,"emissive":`);
			append_json_vec3f(&out, mat.emissive);
			out.append_string(`,"emissive_strength":`);
			append_json_num(&out, (double)mat.emissive_strength);
			out.append_string(`,"double_sided":`);
			out.append_string(mat.double_sided ? "true" : "false");
			out.append_string(`,"alpha_mode":`);
			append_json_string(&out, mat.alpha_mode.gltf_name);
			out.append_string(`,"alpha_cutoff":`);
			append_json_num(&out, (double)mat.effective_alpha_cutoff());
			bool is_procedural = false;
			if (tex_programs != null)
			{
				if (try tp = tex_programs.get_ref((MatId)i))
				{
					is_procedural = tp.is_procedural;
				}
			}
			out.append_string(`,"procedural":`);
			out.append_string(is_procedural ? "true" : "false");
			out.append_char('}');
		}

		InspectSummaryStats sum_stats = collect_inspect_summary_stats_filtered(scene, &filter);
		sz summary_unique_tris = sum_stats.non_inst_tris + sum_stats.unique_proto_tris;
		sz summary_instanced_tris = sum_stats.non_inst_tris + sum_stats.inst_expanded_tris;

		out.appendf(
			`],"summary":{"parts":%d,"tris":%d,"verts":%d,"render_verts":%d,"draw_calls":%d,"materials":%d,"animations":%d,"lights":%d,"cameras":%d,"sockets":%d,"skeletons":%d,"instance_sets":%d,"instances":%d,"unique_triangles":%d,"instanced_triangles":%d,"bounds":`,
			report.total_parts,
			report.total_tris,
			report.total_verts,
			render_verts,
			report.draw_calls,
			report.unique_materials,
			scene.animations.len(),
			sum_stats.lights,
			sum_stats.cameras,
			sum_stats.sockets,
			written_skeletons,
			sum_stats.instance_sets,
			sum_stats.instances,
			summary_unique_tris,
			summary_instanced_tris
		);
		append_aabb_json(&out, sum_stats.bounds);
		out.append_char('}');

		if (lint)
		{
			append_inspect_lint_and_contacts(&out, &report, &filter, contacts_mode);
		}

		out.append_char('}');
	};

	return out.copy_str(allocator);
}

<*
 Format filtered scene inspection output as a compact, human-readable one-line-per-part summary.

 @param [&in] scene : "Scene to inspect"
 @param filter : "Part, substring, and minimum severity filters"
 @param lint : "When true, append filtered contact totals and lint diagnostics"
 @param [&inout] allocator : "Allocator owning the returned string"
 @param [in] tex_programs : "Optional compiled Tex-Pipe shader map used to flag textured materials"
 @param contacts_mode : "Filtering mode for pairwise lint issues"

 @return "Owned formatted text; release with `alloc::free(allocator, str)`"
*>
fn String format_inspect_compact(
	mesh::Scene* scene,
	InspectFilter filter,
	bool lint = false,
	Allocator allocator = mem,
	HashMap {mesh::MatId, tex::TexProgram}* tex_programs = null,
	mesh::ContactsMode contacts_mode = ALL
)
{
	DString out;
	out.init(mem, 1024);
	defer out.free();

	mesh::LintOptions lopts = mesh::default_lint_options();
	lopts.part_name = (filter.parts.len == 1 && filter.match_substrs.len == 0) ? filter.parts[0] : "";
	lopts.contacts_mode = contacts_mode;
	bool[] tex_flags = {};
	defer if (tex_flags.len > 0) alloc::free(mem, tex_flags);
	if (tex_programs != null && scene.materials.len() > 0)
	{
		tex_flags = alloc::new_array(mem, bool, scene.materials.len());
		for (sz i = 0; i < scene.materials.len(); i++)
		{
			tex_flags[i] = tex_programs.has_key((mesh::MatId)i);
		}
		lopts.textured_mats = tex_flags;
	}
	mesh::SceneLintReport report = mesh::lint_scene(scene, lopts, mem);
	defer report.free();

	DString lines;
	lines.init(mem, 1024);
	defer lines.free();

	sz matched = 0;
	foreach (&info : report.parts)
	{
		if (!inspect_filter_matches(info.name, &filter)) continue;
		matched++;
		MeshInvariants inv = info.inv;
		Vec3d bmin = inv.bounds.valid ? inv.bounds.min : (Vec3d){ 0, 0, 0 };
		Vec3d bmax = inv.bounds.valid ? inv.bounds.max : (Vec3d){ 0, 0, 0 };
		String skin_tag = "";
		if (try pidx = scene.part_map[info.name])
		{
			if (scene.parts[pidx].mesh.has_skin()) skin_tag = string::tformat(" skin=%s", scene.parts[pidx].mesh.skin_skeleton);
		}
		lines.appendf(
			"  %s  ok=%s wt=%s bnd=%d nm=%d tris=%d%s bounds=[%.2f..%.2f, %.2f..%.2f, %.2f..%.2f]\n",
			info.name,
			inv.ok ? "true" : "false",
			inv.watertight ? "true" : "false",
			inv.boundary_edges,
			inv.non_manifold_edges,
			inv.tris,
			skin_tag,
			bmin.x, bmax.x,
			bmin.y, bmax.y,
			bmin.z, bmax.z
		);
	}

	sz vis_skels = 0;
	foreach (&nsk : scene.skeletons)
	{
		if (nsk.hidden || !inspect_filter_matches(nsk.name, &filter)) continue;
		vis_skels++;
		sz constrained = 0;
		foreach (&j : nsk.skeleton.joints)
		{
			if (j.has_limit && j.limit.constrained) constrained++;
		}
		lines.appendf(
			"  skel %s  joints=%d constrained=%d posed=%s\n",
			nsk.name,
			nsk.skeleton.joints.len(),
			constrained,
			nsk.skeleton.has_pose ? "true" : "false"
		);
	}

	if (vis_skels > 0)
	{
		out.appendf(
			"scene: %d/%d parts, %d skeletons, %d tris, %d verts, %d materials\n",
			matched,
			report.total_parts,
			vis_skels,
			report.total_tris,
			report.total_verts,
			report.unique_materials
		);
	}
	else
	{
		out.appendf(
			"scene: %d/%d parts, %d tris, %d verts, %d materials\n",
			matched,
			report.total_parts,
			report.total_tris,
			report.total_verts,
			report.unique_materials
		);
	}
	out.append_string(lines.str_view());

	if (lint)
	{
		sz total = 0;
		sz contact_cnt = 0;
		sz intersecting_cnt = 0;
		sz near_gap_cnt = 0;
		sz cross_intersecting_cnt = 0;
		foreach (&rel : report.relations)
		{
			if (!inspect_filter_relation_matches(rel, &filter)) continue;
			total++;
			bool intra = mesh::is_intra_group_pair(rel.part_a, rel.part_b);
			switch (rel.kind)
			{
				case CONTACT: contact_cnt++;
				case INTERSECTING:
					intersecting_cnt++;
					if (!intra) cross_intersecting_cnt++;
				case NEAR_GAP: near_gap_cnt++;
			}
		}
		out.appendf(
			"contacts: total=%d contact=%d intersecting=%d near_gap=%d (cross_group_intersecting=%d)\n",
			total,
			contact_cnt,
			intersecting_cnt,
			near_gap_cnt,
			cross_intersecting_cnt
		);
		sz iss_count = 0;
		foreach (&iss : report.issues)
		{
			if (!inspect_filter_issue_matches(iss, &filter)) continue;
			iss_count++;
			String sev_tag = "INFO";
			if (iss.severity == "error") { sev_tag = "ERROR"; }
			else if (iss.severity == "warning") { sev_tag = "WARN"; }
			if (iss.other_part.len > 0)
			{
				out.appendf("  [%s] %s %s <-> %s: %s\n", sev_tag, iss.code, iss.part, iss.other_part, iss.message);
			}
			else
			{
				out.appendf("  [%s] %s %s: %s\n", sev_tag, iss.code, iss.part, iss.message);
			}
		}
		if (iss_count == 0) out.append_string("  lint: 0 issues\n");
	}

	if (out.len() > 0 && out.str_view()[^1] == '\n') out.chop(out.len() - 1);
	return out.copy_str(allocator);
}

<*
 Format a `MeshDistanceReport` as either JSON or concise human-readable text.

 @param [in] name_a : "First target path"
 @param [in] name_b : "Second target path"
 @param [&in] r : "Distance report"
 @param compact : "True for compact text output, false for JSON"
 @param [&inout] allocator : "Allocator owning the returned string"

 @return "Owned formatted string; release with `alloc::free(allocator, str)`"
*>
fn String format_distance_report(
	String name_a,
	String name_b,
	mesh::MeshDistanceReport* r,
	bool compact,
	Allocator allocator = mem
)
{
	Vec3d delta = r.point_b - r.point_a;
	DString out;
	out.init(mem, 256);
	defer out.free();

	if (compact)
	{
		out.appendf(
			"distance: %s <-> %s\n  status: %s  distance=%.4gm  penetration=%.4gm\n  point_a: (%.3f, %.3f, %.3f)  point_b: (%.3f, %.3f, %.3f)  delta: (%.3f, %.3f, %.3f)",
			name_a,
			name_b,
			r.status.label(),
			r.distance,
			r.penetration,
			r.point_a.x, r.point_a.y, r.point_a.z,
			r.point_b.x, r.point_b.y, r.point_b.z,
			delta.x, delta.y, delta.z
		);
		return out.copy_str(allocator);
	}

	out.append_string(`{"a":`);
	append_json_string(&out, name_a);
	out.append_string(`,"b":`);
	append_json_string(&out, name_b);
	out.append_string(`,"status":`);
	append_json_string(&out, r.status.label());
	out.append_string(`,"distance":`);
	append_json_num(&out, r.distance);
	out.append_string(`,"penetration":`);
	append_json_num(&out, r.penetration);
	out.append_string(`,"point_a":`);
	append_json_vec3(&out, r.point_a);
	out.append_string(`,"point_b":`);
	append_json_vec3(&out, r.point_b);
	out.append_string(`,"delta":`);
	append_json_vec3(&out, delta);
	out.append_char('}');
	return out.copy_str(allocator);
}

<*
 Format scene geometry invariants, budget summary, materials, and optional triangle-level
 contacts and lint diagnostics as JSON.

 Shared by the MCP `inspect` tool and the `kiln inspect` CLI subcommand so both
 surfaces produce identical output.

 @param [&in] scene : "Scene to inspect"
 @param part_name : "Optional part, group, or instance set name to filter to; empty inspects all visible items"
 @param lint : "When true, append `lint`, `contacts_summary`, and `contacts` fields"
 @param [&inout] allocator : "Allocator owning the returned JSON string"
 @param [in] tex_programs : "Optional compiled Tex-Pipe shader map used to mark procedural materials"
 @param contacts_mode : "Filtering mode for `contacts` and pairwise `lint` issues when `lint` is true"

 @return "Owned JSON string; release with `alloc::free(allocator, str)`"
*>
fn String format_inspect_json(
	mesh::Scene* scene,
	String part_name = "",
	bool lint = false,
	Allocator allocator = mem,
	HashMap {mesh::MatId, tex::TexProgram}* tex_programs = null,
	mesh::ContactsMode contacts_mode = ALL
)
{
	String[1] parts = { part_name };
	InspectFilter filter = {
		.parts = part_name.len > 0 ? parts[..] : {},
		.min_severity = INFO,
	};
	return format_inspect_json_filtered(scene, filter, lint, allocator, tex_programs, contacts_mode);
}

// ============================================================================
// Shared export / bake / preview helpers
// ============================================================================

struct ExportBakeArgs @local
{
	bool merge;
	mesh::ColliderMode collider_mode;
	bool cull_hidden;
	bool quantize;
	bool batch_flat;
	uint lods;
	double lod_ratio;
	uint bake_res;
	bool bake_flat;
	List {String} bake_materials;
	bool single_atlas;
	int ao_samples;
	float ao_in_albedo;
	float edge_width;
	String maps_dir_raw;
	glb::TextureFormat texture_format;
	bool textures_explicit;
	int ktx_quality;
	tex::TexProgram override_prog;
	bool has_override;
	String camera_name;
	preview::PreviewOptions preview_opts;
}

fn void ExportBakeArgs.free(&self)
{
	self.bake_materials.free();
	if (self.has_override)
	{
		self.override_prog.free();
		self.has_override = false;
	}
}

fn ExportBakeArgs? parse_export_bake_args(Object* args, DString* detail) @local
{
	ExportBakeArgs out;
	out.bake_materials.init(mem);
	defer catch out.free();

	out.merge = opt_bool(args, "merge", false, detail)!;
	String collider_str = opt_string(args, "collider", "none", detail)!;
	out.cull_hidden = opt_bool(args, "cull_hidden", false, detail)!;
	out.quantize = opt_bool(args, "quantize", false, detail)!;
	out.batch_flat = opt_bool(args, "batch_flat", false, detail)!;
	int lods = opt_int(args, "lods", 0, detail)!;
	double lod_ratio = opt_float(args, "lod_ratio", tex::DEFAULT_LOD_RATIO, detail)!;
	String view_str = opt_string(args, "view", "quad", detail)!;
	int bake_res = opt_int(args, "bake_res", 0, detail)!;
	out.bake_flat = opt_bool(args, "bake_flat", false, detail)!;
	if (has_non_null_arg(args, "bake_materials"))
	{
		Object* mat_arr = args.get("bake_materials") ?? null;
		if (mat_arr == null || !mat_arr.is_array())
		{
			detail.append_string("argument `bake_materials` must be an array of non-empty strings");
			return TOOL_BAD_ARGS~;
		}
		for (sz i = 0; i < mat_arr.get_len(); i++)
		{
			String item = mat_arr.get_string_at(i) ?? "";
			if (item.len == 0)
			{
				detail.append_string("argument `bake_materials` must be an array of non-empty strings");
				return TOOL_BAD_ARGS~;
			}
			out.bake_materials.push(item);
		}
	}
	out.single_atlas = opt_bool(args, "atlas", false, detail)!;
	int ao_samples = opt_int(args, "ao_samples", 32, detail)!;
	double ao_in_albedo = opt_float(args, "ao_in_albedo", 0.30, detail)!;
	double edge_width = opt_float(args, "edge_width", 0.0, detail)!;
	String channel_str = opt_string(args, "channel", "shaded", detail)!;
	out.maps_dir_raw = opt_string(args, "maps_dir", "", detail)!;
	String preset_str = opt_string(args, "preset", "", detail)!;
	String textures_str = opt_string(args, "textures", "png", detail)!;
	int ktx_quality = opt_int(args, "ktx_quality", 90, detail)!;

	out.camera_name = opt_string(args, "camera", "", detail)!;
	bool show_skeleton = opt_bool(args, "skeleton", false, detail)!;
	bool has_explicit_cam = false;
	parse_preview_camera_args(args, &out.preview_opts, &has_explicit_cam, detail)!;
	if (!has_non_null_arg(args, "view") && (has_explicit_cam || out.camera_name.len > 0))
	{
		view_str = "iso";
	}

	mesh::ColliderMode? parsed_collider = mesh::parse_collider_mode(collider_str);
	if (catch parsed_collider)
	{
		detail.appendf("invalid collider `%s`: expected none, box, sphere, capsule, convex, quickhull, or mesh", collider_str);
		return TOOL_BAD_ARGS~;
	}
	glb::TextureFormat? parsed_textures = glb::parse_texture_format(textures_str);
	if (catch parsed_textures)
	{
		detail.appendf("invalid textures format `%s`: expected png, ktx2, uastc, or etc1s", textures_str);
		return TOOL_BAD_ARGS~;
	}
	if (ktx_quality < 1 || ktx_quality > 100)
	{
		detail.append_string("`ktx_quality` must be an integer in 1..100");
		return TOOL_BAD_ARGS~;
	}
	PreviewView? parsed_view = preview::parse_view(view_str);
	if (catch parsed_view)
	{
		detail.appendf("invalid view `%s`: expected quad, iso, front, back, right, left, top, ring, or strip", view_str);
		return TOOL_BAD_ARGS~;
	}
	PreviewChannel? parsed_channel = preview::parse_channel(channel_str);
	if (catch parsed_channel)
	{
		detail.appendf("invalid channel `%s`: expected shaded, clay, albedo, normal, roughness, metallic, ao, uv, sheen, clearcoat, anisotropy, specular, transmission, thickness, weights, or vcolor", channel_str);
		return TOOL_BAD_ARGS~;
	}
	if (bake_res < 0)
	{
		detail.append_string("`bake_res` must be a non-negative integer");
		return TOOL_BAD_ARGS~;
	}
	if (lods < 0 || lods > (int)tex::MAX_LOD_LEVELS)
	{
		detail.appendf("`lods` must be an integer in 0..%d", tex::MAX_LOD_LEVELS);
		return TOOL_BAD_ARGS~;
	}
	if (!math::is_finite(lod_ratio) || lod_ratio < tex::MIN_LOD_RATIO || lod_ratio > tex::MAX_LOD_RATIO)
	{
		detail.appendf("`lod_ratio` must be a number in %.2f..%.2f", tex::MIN_LOD_RATIO, tex::MAX_LOD_RATIO);
		return TOOL_BAD_ARGS~;
	}
	if (ao_samples < 0)
	{
		detail.append_string("`ao_samples` must be a non-negative integer");
		return TOOL_BAD_ARGS~;
	}
	if (!math::is_finite(ao_in_albedo) || ao_in_albedo < 0.0 || ao_in_albedo > 1.0)
	{
		detail.append_string("`ao_in_albedo` must be a number in 0..1");
		return TOOL_BAD_ARGS~;
	}
	if (!math::is_finite(edge_width) || edge_width < 0.0)
	{
		detail.append_string("`edge_width` must be a non-negative number");
		return TOOL_BAD_ARGS~;
	}

	if (preset_str.len > 0)
	{
		tex::PresetKind? pk = tex::parse_preset(preset_str);
		if (catch pk)
		{
			detail.appendf("unknown preset `%s`", preset_str);
			return TOOL_BAD_ARGS~;
		}
		out.override_prog = tex::tex_program_from_preset(tex::default_preset_params(pk), mem);
		out.has_override = true;
	}

	out.collider_mode = parsed_collider;
	out.texture_format = parsed_textures;
	out.textures_explicit = has_non_null_arg(args, "textures");
	out.ktx_quality = ktx_quality;
	out.bake_res = (uint)bake_res;
	out.lods = (uint)lods;
	out.lod_ratio = lod_ratio;
	out.ao_samples = ao_samples;
	out.ao_in_albedo = (float)ao_in_albedo;
	out.edge_width = (float)edge_width;
	out.preview_opts.view = parsed_view;
	out.preview_opts.channel = parsed_channel;
	out.preview_opts.show_skeleton = show_skeleton;
	return out;
}

struct PreparedTextures @local
{
	tex::BakedScene baked;
	bool has_baked;
	uint actual_baked_res;
}

fn void PreparedTextures.free(&self)
{
	if (self.has_baked)
	{
		self.baked.free();
		self.has_baked = false;
	}
}

fn tex::MapWriteFormat map_write_format_from_glb(glb::TextureFormat fmt) @local
{
	switch (fmt)
	{
		case PNG:        return PNG;
		case KTX2:       return KTX2;
		case KTX2_UASTC: return KTX2_UASTC;
		case KTX2_ETC1S: return KTX2_ETC1S;
	}
}

fn tex::MapWriteOptions make_map_write_options(ExportBakeArgs* eb) @local
{
	return {
		.format = map_write_format_from_glb(eb.texture_format),
		.ktx_quality = eb.ktx_quality,
		.disable_ktx_passthrough = (eb.textures_explicit && eb.texture_format == PNG),
	};
}

fn void append_bake_error_detail(
	mesh::Scene* scene,
	String[] mat_names,
	fault err,
	DString* detail
) @local
{
	if (err == tex::BAKE_MATERIAL_NOT_FOUND)
	{
		foreach (mname : mat_names)
		{
			if (!scene.mat_map.has_key(mname))
			{
				detail.appendf("material `%s` not found in scene", mname);
				return;
			}
		}
	}
	detail.appendf("bake failed: %s", err);
}

fn PreparedTextures? prepare_baked_or_direct_scene(
	lang::Evaluator* ev,
	ExportBakeArgs* eb,
	String part_name,
	bool merge_all,
	bool allow_channel_auto_bake,
	bool has_maps_dir,
	bool has_output_or_preview,
	DString* detail
) @local
{
	PreparedTextures out;
	bool need_bake = (eb.bake_res > 0)
		|| eb.single_atlas
		|| has_maps_dir
		|| eb.has_override
		|| (eb.bake_materials.len() > 0)
		|| ev.scene.has_bake_sources()
		|| (allow_channel_auto_bake && eb.preview_opts.channel != SHADED && eb.preview_opts.channel != CLAY && eb.preview_opts.channel != WEIGHTS && eb.preview_opts.channel != VCOLOR);

	if (need_bake)
	{
		uint eff_res = eb.bake_res > 0
			? eb.bake_res
			: ((eb.single_atlas || ev.scene.has_bake_sources()) ? tex::DEFAULT_BAKE_RES : 256);
		out.actual_baked_res = math::clamp(eff_res, tex::MIN_BAKE_RES, tex::MAX_BAKE_RES);
		if (eb.bake_materials.len() > 0 && has_maps_dir && !has_output_or_preview)
		{
			tex::BakedScene? s_res = tex::bake_materials_standalone(
				&ev.scene,
				&ev.tex_programs,
				eb.bake_materials.array_view(),
				out.actual_baked_res,
				{ .ao_in_albedo = eb.ao_in_albedo },
				mem
			);
			if (catch err = s_res)
			{
				append_bake_error_detail(&ev.scene, eb.bake_materials.array_view(), err, detail);
				return TOOL_FAILED~;
			}
			out.baked = s_res;
			out.has_baked = true;
			return out;
		}

		tex::SceneBakeOptions bake_opts = {
			.bake = {
				.res = out.actual_baked_res,
				.ao_samples = eb.ao_samples > 0 ? (uint)eb.ao_samples : 0,
				.disable_ao = (eb.ao_samples == 0),
				.edge_width = eb.edge_width,
			},
			.synth = {
				.ao_in_albedo = eb.ao_in_albedo,
			},
			.part_name = part_name,
			.merge_all = merge_all,
			.skip_flat_materials = !eb.bake_flat,
			.bake_materials = eb.bake_materials.array_view(),
			.override_shader = eb.has_override ? &eb.override_prog : null,
			.cull_hidden = eb.cull_hidden,
			.single_atlas = eb.single_atlas,
			.lods = eb.lods,
			.lod_ratio = eb.lod_ratio,
		};
		tex::BakedScene? b_res = tex::bake_scene(
			&ev.scene,
			&ev.tex_programs,
			bake_opts,
			&ev.bake_cache,
			mem
		);
		if (catch err = b_res)
		{
			append_bake_error_detail(&ev.scene, eb.bake_materials.array_view(), err, detail);
			return TOOL_FAILED~;
		}
		out.baked = b_res;
		out.has_baked = true;
	}
	else if (tex::scene_has_direct_textures(&ev.scene, &ev.tex_programs, part_name))
	{
		tex::BakedScene? d_res = tex::build_direct_scene(
			&ev.scene,
			&ev.tex_programs,
			{
				.part_name = part_name,
				.merge_all = merge_all,
				.cull_hidden = eb.cull_hidden,
				.lods = eb.lods,
				.lod_ratio = eb.lod_ratio,
			},
			mem
		);
		if (catch err = d_res)
		{
			detail.appendf("direct texture setup failed: %s", err);
			return TOOL_FAILED~;
		}
		out.baked = d_res;
		out.has_baked = true;
	}
	return out;
}

fn glb::GlbExportOptions make_glb_export_options(
	ExportBakeArgs* eb,
	PreparedTextures* prep,
	String part_name = "",
	List {String}* warnings_out = null
) @local
{
	return {
		.part_name = part_name,
		.merge_all = eb.merge,
		.baked = prep.has_baked ? &prep.baked : null,
		.collider_mode = eb.collider_mode,
		.texture_format = eb.texture_format,
		.ktx_quality = eb.ktx_quality,
		.cull_hidden = eb.cull_hidden,
		.quantize = eb.quantize,
		.lods = eb.lods,
		.lod_ratio = eb.lod_ratio,
		.disable_ktx_passthrough = (eb.textures_explicit && eb.texture_format == PNG),
		.batch_flat = eb.batch_flat,
		.warnings_out = warnings_out,
	};
}

fn mesh::Scene cull_scene_for_preview(mesh::Scene* src) @local
{
	mesh::Scene culled = src.clone(mem);
	foreach (i, &p : culled.parts)
	{
		if (p.hidden || p.mesh.faces.len() == 0) continue;
		(void)mesh::cull_scene_part_contacts(src, i, &p.mesh);
	}
	return culled;
}

// ============================================================================
// Tool handlers
// ============================================================================

fn String? tool_eval(Object* args, void* user_data, DString* detail) @private => @pool()
{
	ServerHost* host = require_host(user_data, detail)!;
	if (args == null)
	{
		detail.append_string("eval requires a `code` (or `source`) string");
		return TOOL_BAD_ARGS~;
	}

	String? code = args.get_string("code");
	if (catch code) code = args.get_string("source");
	if (catch code)
	{
		detail.append_string("eval requires a `code` (or `source`) string");
		return TOOL_BAD_ARGS~;
	}

	bool want_preview = opt_bool(args, "preview", true, detail)!;
	int width = opt_int(args, "width", (int)preview::DEFAULT_WIDTH, detail)!;
	int height = opt_int(args, "height", (int)preview::DEFAULT_HEIGHT, detail)!;
	bool wireframe = opt_bool(args, "wireframe", false, detail)!;
	String export_path_raw = opt_string(args, "export_path", "", detail)!;
	if (width <= 0 || height <= 0)
	{
		detail.append_string("`width` and `height` must be positive integers");
		return TOOL_BAD_ARGS~;
	}

	ExportBakeArgs eb = parse_export_bake_args(args, detail)!;
	defer eb.free();

	String resolved_export_path = "";
	if (export_path_raw.len > 0)
	{
		resolved_export_path = resolve_write_path(host, export_path_raw, tmem, detail)!;
	}
	String resolved_maps_dir = "";
	if (eb.maps_dir_raw.len > 0)
	{
		resolved_maps_dir = resolve_write_path(host, eb.maps_dir_raw, tmem, detail, allow_root: true)!;
	}

	if (host.root_dir.len > 0 && host.evaluator.sandbox_root != host.root_dir)
	{
		host.evaluator.set_sandbox_root(host.root_dir);
		host.evaluator.set_base_dir(host.root_dir);
	}

	EvalResult res = host.evaluator.eval(code);
	defer res.free();

	if (res.ok && eb.camera_name.len > 0)
	{
		apply_scene_camera(&host.evaluator.scene, eb.camera_name, &eb.preview_opts, detail)!;
	}

	bool has_output_or_preview = resolved_export_path.len > 0 || (want_preview && host.evaluator.scene.has_visible_geometry());
	bool can_standalone_bake = res.ok && resolved_maps_dir.len > 0 && eb.bake_materials.len() > 0 && !has_output_or_preview;
	PreparedTextures prep;
	defer prep.free();
	if ((host.evaluator.scene.has_visible_geometry() && (res.ok || want_preview)) || can_standalone_bake)
	{
		prep = prepare_baked_or_direct_scene(
			host.evaluator,
			&eb,
			"",
			resolved_export_path.len > 0 && eb.merge,
			true,
			resolved_maps_dir.len > 0,
			has_output_or_preview,
			detail
		)!;
	}

	List {String} export_warnings;
	export_warnings.init(mem);
	defer
	{
		foreach (w : export_warnings) alloc::free(mem, w);
		export_warnings.free();
	}

	bool did_export = false;
	GlbExportStats export_stats;
	if (resolved_export_path.len > 0 && res.ok)
	{
		GlbExportStats? stats = glb::export_glb(
			&host.evaluator.scene,
			resolved_export_path,
			make_glb_export_options(&eb, &prep, warnings_out: &export_warnings)
		);
		if (catch err = stats)
		{
			detail.appendf("export to `%s` failed: %s", resolved_export_path, err);
			return TOOL_FAILED~;
		}
		export_stats = stats;
		did_export = true;
	}

	bool wrote_maps = false;
	if (resolved_maps_dir.len > 0 && res.ok && prep.has_baked)
	{
		if (catch err = tex::write_baked_scene_maps(&prep.baked, resolved_maps_dir, &host.evaluator.scene, make_map_write_options(&eb)))
		{
			detail.appendf("writing PBR maps to `%s` failed: %s", resolved_maps_dir, err);
			return TOOL_FAILED~;
		}
		wrote_maps = true;
	}

	DString report;
	report.init(tmem, 2048);

	report.append_string(`{"ok":`);
	report.append_string(res.ok ? "true" : "false");

	if (!res.ok)
	{
		report.append_string(`,"error":`);
		append_json_string(&report, res.error);
	}

	report.append_string(`,"modified":[`);
	foreach (i, name : res.modified_parts)
	{
		if (i > 0) report.append_char(',');
		append_json_string(&report, name);
	}
	report.append_string(`],"parts":[`);

	sz part_written = 0;
	foreach (&part : host.evaluator.scene.parts)
	{
		if (part.hidden) continue;
		if (part_written++ > 0) report.append_char(',');
		MeshInvariants inv = mesh::check_invariants(&part.mesh);
		report.append_string(`{"name":`);
		append_json_string(&report, part.name);
		report.appendf(
			`,"verts":%d,"tris":%d,"watertight":%s,"size":`,
			inv.verts,
			inv.tris,
			inv.watertight ? "true" : "false"
		);
		append_json_vec3(&report, inv.bounds.size());
		if (part.mesh.collider != NONE)
		{
			report.append_string(`,"collider":`);
			append_json_string(&report, part.mesh.collider.label());
		}
		if (part.mesh.collider_is_trigger) report.append_string(`,"trigger":true`);
		if (part.mesh.collider_only) report.append_string(`,"collider_only":true`);
		if (part.mesh.has_vcolors()) report.append_string(`,"has_vcolors":true`);
		report.append_char('}');
	}
	report.append_char(']');

	if (host.evaluator.scene.groups.len() > 0)
	{
		report.append_string(`,"groups":[`);
		sz grp_written = 0;
		Mat4d ident = kmath::mat4d_identity();
		foreach (&grp : host.evaluator.scene.groups)
		{
			if (grp.hidden) continue;
			if (grp_written++ > 0) report.append_char(',');
			append_group_inspect_json(&report, &host.evaluator.scene, grp.name, &grp.group, ident);
		}
		report.append_char(']');
	}

	bool has_visible_inst = false;
	foreach (&ni : host.evaluator.scene.instances)
	{
		if (!ni.hidden)
		{
			has_visible_inst = true;
			break;
		}
	}
	if (has_visible_inst)
	{
		report.append_string(`,"instances":[`);
		sz inst_written = 0;
		foreach (&ni : host.evaluator.scene.instances)
		{
			if (ni.hidden) continue;
			if (inst_written++ > 0) report.append_char(',');
			append_instance_set_inspect_json(&report, &host.evaluator.scene, ni);
		}
		report.append_char(']');
	}

	if (res.warnings.len() > 0 || export_warnings.len() > 0)
	{
		report.append_string(`,"warnings":[`);
		sz warn_idx = 0;
		foreach (w : res.warnings)
		{
			if (warn_idx++ > 0) report.append_char(',');
			append_json_string(&report, w);
		}
		foreach (w : export_warnings)
		{
			if (warn_idx++ > 0) report.append_char(',');
			append_json_string(&report, w);
		}
		report.append_char(']');
	}

	if (prep.actual_baked_res > 0)
	{
		report.appendf(`,"baked_res":%d`, prep.actual_baked_res);
	}

	if (wrote_maps)
	{
		report.append_string(`,"maps_dir":`);
		append_json_string(&report, resolved_maps_dir);
	}

	if (did_export)
	{
		report.append_string(`,"exported":{`);
		append_export_stats_fields(&report, resolved_export_path, export_stats);
		report.append_char('}');
	}

	report.append_char('}');

	String b64_png = "";
	if (want_preview && host.evaluator.scene.has_visible_geometry())
	{
		mesh::Scene preview_culled;
		mesh::Scene* preview_scene = &host.evaluator.scene;
		bool has_preview_culled = false;
		defer if (has_preview_culled) preview_culled.free();

		if (eb.cull_hidden && !prep.has_baked)
		{
			preview_culled = cull_scene_for_preview(&host.evaluator.scene);
			has_preview_culled = true;
			preview_scene = &preview_culled;
		}

		preview::PreviewOptions preview_opts = eb.preview_opts;
		preview_opts.width = (uint)width;
		preview_opts.height = (uint)height;
		preview_opts.wireframe = wireframe;
		preview_opts.baked = prep.has_baked ? &prep.baked : null;

		char[]? png_bytes = preview::render_scene_png(
			preview_scene,
			preview_opts,
			tmem
		);
		if (catch err = png_bytes)
		{
			if (res.ok && err == preview::RENDER_INVALID_FOCUS)
			{
				detail.appendf("invalid focus `%s`", preview_opts.focus);
				return TOOL_BAD_ARGS~;
			}
		}
		else
		{
			b64_png = base64::tencode(png_bytes);
		}
	}

	DString out;
	out.init(tmem, 4096 + b64_png.len);
	out.append_string(`[{"type":"text","text":`);
	append_json_string(&out, report.str_view());
	out.append_char('}');

	if (b64_png.len > 0)
	{
		out.append_string(`,{"type":"image","mimeType":"image/png","data":"`);
		out.append_string(b64_png);
		out.append_string(`"}`);
	}

	out.append_char(']');
	return out.copy_str(mem);
}

fn String? tool_inspect(Object* args, void* user_data, DString* detail) @private => @pool()
{
	ServerHost* host = require_host(user_data, detail)!;

	String topic = opt_string(args, "topic", "", detail)!;
	if (topic.len > 0)
	{
		return lang::get_spec(topic).copy(mem);
	}

	String part_name = opt_string(args, "part", "", detail)!;
	String match_substr = opt_string(args, "match", "", detail)!;
	bool has_severity = has_non_null_arg(args, "severity");
	String sev_str = opt_string(args, "severity", "info", detail)!;
	mesh::LintSeverity? parsed_sev = mesh::parse_lint_severity(sev_str);
	if (catch parsed_sev)
	{
		detail.appendf("invalid severity `%s`: expected info, warning, or error", sev_str);
		return TOOL_BAD_ARGS~;
	}
	bool has_contacts = has_non_null_arg(args, "contacts");
	String contacts_str = opt_string(args, "contacts", "all", detail)!;
	mesh::ContactsMode? parsed_contacts = mesh::parse_contacts_mode(contacts_str);
	if (catch parsed_contacts)
	{
		detail.appendf("invalid contacts `%s`: expected all, cross-group, or summary", contacts_str);
		return TOOL_BAD_ARGS~;
	}
	bool lint = opt_bool(args, "lint", (has_contacts && contacts_str.len > 0) || has_severity, detail)!;

	if (part_name.len > 0)
	{
		if (!host.evaluator.scene.has_item(part_name) && !@ok(host.evaluator.scene.find_node_by_path(part_name)))
		{
			detail.appendf("part, group, or instance set `%s` not found in scene", part_name);
			return TOOL_FAILED~;
		}
	}

	String[1] parts = { part_name };
	String[1] matches = { match_substr };
	InspectFilter filter = {
		.parts = part_name.len > 0 ? parts[..] : {},
		.match_substrs = match_substr.len > 0 ? matches[..] : {},
		.min_severity = parsed_sev,
	};
	return format_inspect_json_filtered(
		&host.evaluator.scene,
		filter,
		lint,
		mem,
		&host.evaluator.tex_programs,
		parsed_contacts
	);
}

fn String? tool_export(Object* args, void* user_data, DString* detail) @private => @pool()
{
	ServerHost* host = require_host(user_data, detail)!;
	if (args == null)
	{
		detail.append_string("export requires a `path` string");
		return TOOL_BAD_ARGS~;
	}

	String raw_path = args.get_string("path") ?? "";
	if (raw_path.len == 0)
	{
		detail.append_string("export requires a non-empty `path` string");
		return TOOL_BAD_ARGS~;
	}

	String part_name = opt_string(args, "part", "", detail)!;
	String preview_path_raw = opt_string(args, "preview_path", "", detail)!;

	ExportBakeArgs eb = parse_export_bake_args(args, detail)!;
	defer eb.free();

	if (eb.camera_name.len > 0)
	{
		apply_scene_camera(&host.evaluator.scene, eb.camera_name, &eb.preview_opts, detail)!;
	}

	String resolved_path = resolve_write_path(host, raw_path, tmem, detail)!;
	String resolved_preview = "";
	if (preview_path_raw.len > 0)
	{
		resolved_preview = resolve_write_path(host, preview_path_raw, tmem, detail)!;
	}
	String resolved_maps_dir = "";
	if (eb.maps_dir_raw.len > 0)
	{
		resolved_maps_dir = resolve_write_path(host, eb.maps_dir_raw, tmem, detail, allow_root: true)!;
	}

	PreparedTextures prep = prepare_baked_or_direct_scene(
		host.evaluator,
		&eb,
		part_name,
		eb.merge,
		resolved_preview.len > 0,
		resolved_maps_dir.len > 0,
		resolved_path.len > 0 || resolved_preview.len > 0,
		detail
	)!;
	defer prep.free();

	List {String} export_warnings;
	export_warnings.init(mem);
	defer
	{
		foreach (w : export_warnings) alloc::free(mem, w);
		export_warnings.free();
	}

	GlbExportStats? stats = glb::export_glb(
		&host.evaluator.scene,
		resolved_path,
		make_glb_export_options(&eb, &prep, part_name, warnings_out: &export_warnings)
	);
	if (catch err = stats)
	{
		detail.appendf("export to `%s` failed: %s", resolved_path, err);
		return TOOL_FAILED~;
	}

	if (resolved_preview.len > 0)
	{
		mesh::Scene preview_culled;
		mesh::Scene* preview_scene = &host.evaluator.scene;
		bool has_preview_culled = false;
		defer if (has_preview_culled) preview_culled.free();

		if (eb.cull_hidden && !prep.has_baked)
		{
			preview_culled = cull_scene_for_preview(&host.evaluator.scene);
			has_preview_culled = true;
			preview_scene = &preview_culled;
		}

		preview::PreviewOptions preview_opts = eb.preview_opts;
		preview_opts.part_name = part_name;
		preview_opts.baked = prep.has_baked ? &prep.baked : null;

		if (catch err = preview::render_scene_to_file(
			preview_scene,
			resolved_preview,
			preview_opts
		))
		{
			if (err == preview::RENDER_INVALID_FOCUS)
			{
				detail.appendf("invalid focus `%s`", preview_opts.focus);
				return TOOL_BAD_ARGS~;
			}
			detail.appendf("preview render to `%s` failed: %s", resolved_preview, err);
			return TOOL_FAILED~;
		}
	}

	if (resolved_maps_dir.len > 0 && prep.has_baked)
	{
		if (catch err = tex::write_baked_scene_maps(&prep.baked, resolved_maps_dir, &host.evaluator.scene, make_map_write_options(&eb)))
		{
			detail.appendf("writing PBR maps to `%s` failed: %s", resolved_maps_dir, err);
			return TOOL_FAILED~;
		}
	}

	DString out;
	out.init(tmem, 256);
	out.append_string(`{"ok":true,`);
	append_export_stats_fields(&out, resolved_path, stats);
	if (prep.actual_baked_res > 0)
	{
		out.appendf(`,"baked_res":%d`, prep.actual_baked_res);
	}
	if (resolved_preview.len > 0)
	{
		out.append_string(`,"preview_path":`);
		append_json_string(&out, resolved_preview);
	}
	if (resolved_maps_dir.len > 0 && prep.has_baked)
	{
		out.append_string(`,"maps_dir":`);
		append_json_string(&out, resolved_maps_dir);
	}
	if (export_warnings.len() > 0)
	{
		out.append_string(`,"warnings":[`);
		foreach (i, w : export_warnings)
		{
			if (i > 0) out.append_char(',');
			append_json_string(&out, w);
		}
		out.append_char(']');
	}
	out.append_char('}');
	return out.copy_str(mem);
}

fn String? tool_tx(Object* args, void* user_data, DString* detail) @private => @pool()
{
	ServerHost* host = require_host(user_data, detail)!;
	if (args == null)
	{
		detail.append_string("tx requires an `action` string (checkpoint, rollback, undo, or reset)");
		return TOOL_BAD_ARGS~;
	}

	String action = args.get_string("action") ?? "";
	if (action.len == 0)
	{
		detail.append_string("tx requires an `action` string (checkpoint, rollback, undo, or reset)");
		return TOOL_BAD_ARGS~;
	}

	String tag = opt_string(args, "tag", "", detail)!;

	switch (action)
	{
		case "checkpoint":
			if (tag.len == 0)
			{
				detail.append_string("tx action `checkpoint` requires a non-empty `tag` string");
				return TOOL_BAD_ARGS~;
			}
			if (catch err = host.evaluator.checkpoint(tag))
			{
				detail.appendf("checkpoint `%s` failed: %s", tag, err);
				return TOOL_FAILED~;
			}
		case "rollback":
			if (tag.len == 0)
			{
				detail.append_string("tx action `rollback` requires a non-empty `tag` string");
				return TOOL_BAD_ARGS~;
			}
			if (catch err = host.evaluator.rollback(tag))
			{
				detail.appendf("rollback to `%s` failed: %s", tag, err);
				return TOOL_FAILED~;
			}
		case "undo":
			if (catch err = host.evaluator.undo())
			{
				detail.appendf("undo failed: %s", err);
				return TOOL_FAILED~;
			}
		case "reset":
			host.evaluator.reset();
		default:
			detail.appendf("invalid tx action `%s`: expected checkpoint, rollback, undo, or reset", action);
			return TOOL_BAD_ARGS~;
	}

	InspectSummaryStats tx_stats = collect_inspect_summary_stats(&host.evaluator.scene, "");

	DString out;
	out.init(tmem, 192);
	out.append_string(`{"ok":true,"action":`);
	append_json_string(&out, action);
	out.appendf(
		`,"part_count":%d,"instance_set_count":%d,"instance_count":%d`,
		host.evaluator.scene.parts.len(),
		tx_stats.instance_sets,
		tx_stats.instances
	);
	if (tag.len > 0 && (action == "checkpoint" || action == "rollback"))
	{
		out.append_string(`,"tag":`);
		append_json_string(&out, tag);
	}
	out.append_char('}');
	return out.copy_str(mem);
}
