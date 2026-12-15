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
import std::io::path;
import std::math;
import std::thread;
import mcp;
import kiln::kmath;
import kiln::mesh;
import kiln::tex;
import kiln::glb;
import kiln::preview;
import kiln::lang;

<* Semantic version reported by the CLI and MCP `initialize` handshake. *>
const String KILN_VERSION = "0.1.0";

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

const String SCHEMA_EVAL @private =
	`{"type":"object","properties":{`
	`"code":{"type":"string","description":"The .kiln script or incremental statements to execute."},`
	`"source":{"type":"string","description":"Alias of code."},`
	`"preview":{"type":"boolean","description":"Render and attach a studio preview PNG when visible parts exist (default true)."},`
	`"view":{"type":"string","enum":["quad","iso","front","back","right","left","top","ring","strip"],"description":"Preview camera preset (default quad; 'ring' renders an 8-angle 360-deg contact sheet; 'strip' renders animation frames)."},`
	`"anim_time":{"type":"number","description":"Animation playback timestamp in seconds for single-frame preview evaluation."},`
	`"anim_frames":{"type":"integer","description":"Number of animation frames in 2..16 when view='strip' (default 8)."},`
	`"width":{"type":"integer","description":"Preview width in pixels, clamped to 64..2048 (default 512)."},`
	`"height":{"type":"integer","description":"Preview height in pixels, clamped to 64..2048 (default 512)."},`
	`"wireframe":{"type":"boolean","description":"Overlay triangle wireframe edges on the preview (default false)."},`
	`"cam_yaw":{"type":"number","description":"Debug camera orbit azimuth in degrees (0=+Z front, 90=+X right). Defaults view to 'iso' when view omitted."},`
	`"cam_pitch":{"type":"number","description":"Debug camera orbit elevation in degrees (-85..85). Defaults view to 'iso' when view omitted."},`
	`"cam_zoom":{"type":"number","description":"Framing zoom multiplier (> 0; 2.0 frames 2x tighter)."},`
	`"cam_dist":{"type":"number","description":"Explicit camera distance / ortho span in meters (> 0)."},`
	`"cam_pos":{"type":"string","description":"Explicit world camera eye position 'x,y,z' in meters. Defaults view to 'iso' when view omitted."},`
	`"cam_target":{"type":"string","description":"Explicit world look-at target 'x,y,z' in meters."},`
	`"cam_perspective":{"type":"boolean","description":"Override camera projection (true=perspective, false=orthographic)."},`
	`"cam_fov":{"type":"number","description":"Perspective vertical FOV in degrees (10..120)."},`
	`"focus":{"type":"string","description":"Auto-framing target: scene part name, region tag expression, or 'x,y,z[:r]'."},`
	`"export_path":{"type":"string","description":"Optional .glb path to export immediately when eval succeeds."},`
	`"merge":{"type":"boolean","description":"Merge all visible parts into one glTF mesh/node when exporting (default false)."},`
	`"collider":{"type":"string","enum":["none","box","sphere","capsule","convex","quickhull","mesh"],"description":"Optional KHR_physics_rigid_bodies collider override for .glb export (default 'none' emits part-authored colliders)."},`
	`"cull_hidden":{"type":"boolean","description":"Cull faces 100% covered by flush opposite-facing opaque solids before baking/export (default false)."},`
	`"quantize":{"type":"boolean","description":"Quantize vertex attributes using KHR_mesh_quantization when exporting .glb (default false)."},`
	`"batch_flat":{"type":"boolean","description":"Merge >= 2 opaque matte dielectric flat primitives per mesh into one primitive using COLOR_0 (default false)."},`
	`"lods":{"type":"integer","description":"Number of LOD levels to export (0 or 1 = LOD0 only; 2..8 emits <name>_LOD0.._LOD{N-1} sharing LOD0 textures, default 0)."},`
	`"lod_ratio":{"type":"number","description":"Per-step triangle retention ratio between consecutive LOD levels in 0.05..0.95 (default 0.5)."},`
	`"bake_res":{"type":"integer","description":"Bake procedural PBR textures at this resolution (32..4096; 0 disables baking, default 0)."},`
	`"atlas":{"type":"boolean","description":"Pack all materials (and visible parts) into one shared UV atlas and single glTF material (default false)."},`
	`"ao_samples":{"type":"integer","description":"Hemisphere raytraced AO samples per texel when baking (default 32; 0 disables AO)."},`
	`"ao_in_albedo":{"type":"number","description":"Linear-space crevice AO grounding folded into albedo (0..1, default 0.30; 0 disables)."},`
	`"edge_width":{"type":"number","description":"Sharp edge_wear/cavity falloff width in meters (0 = auto 3.5% bbox diag capped per feature, > 0 = explicit width)."},`
	`"channel":{"type":"string","enum":["shaded","clay","albedo","normal","roughness","metallic","ao","uv","sheen","clearcoat","anisotropy","specular","transmission","thickness"],"description":"Preview output channel (default shaded; 'clay' renders unbaked matcap; PBR channels auto-bake)."},`
	`"maps_dir":{"type":"string","description":"Optional directory to write baked PBR PNG maps (albedo, orm, normal, emissive)."},`
	`"preset":{"type":"string","description":"Optional global smart material preset override applied to every baked material."},`
	`"textures":{"type":"string","enum":["png","ktx2","uastc","etc1s"],"description":"Embedded glTF texture format when baking (default png; ktx2 uses ETC1S for color/emissive and UASTC for normal/ORM)."},`
	`"ktx_quality":{"type":"integer","description":"KTX2 encoding quality in 1..100 (default 90)."}`
	`},"anyOf":[{"required":["code"]},{"required":["source"]}]}`;

const String SCHEMA_INSPECT @private =
	`{"type":"object","properties":{`
	`"part":{"type":"string","description":"Optional part name to inspect; omit for all visible parts."},`
	`"topic":{"type":"string","enum":["core","modeling","booleans","sculpt","selectors","curves","deform","materials","tex_nodes","presets","uv","expressions","mcp"],"description":"Return concise .kiln reference docs for this topic instead of scene metrics."},`
	`"lint":{"type":"boolean","description":"Include triangle-level assembly contacts and geometry/assembly lint checks (default false)."}`
	`}}`;

const String SCHEMA_EXPORT @private =
	`{"type":"object","properties":{`
	`"path":{"type":"string","description":"Destination .glb file path."},`
	`"part":{"type":"string","description":"Optional part name to export; omit for all visible parts."},`
	`"merge":{"type":"boolean","description":"Merge visible parts into one glTF mesh/node (default false)."},`
	`"collider":{"type":"string","enum":["none","box","sphere","capsule","convex","quickhull","mesh"],"description":"Optional KHR_physics_rigid_bodies collider override for .glb export (default 'none' emits part-authored colliders)."},`
	`"cull_hidden":{"type":"boolean","description":"Cull faces 100% covered by flush opposite-facing opaque solids before baking/export (default false)."},`
	`"quantize":{"type":"boolean","description":"Quantize vertex attributes using KHR_mesh_quantization (default false)."},`
	`"batch_flat":{"type":"boolean","description":"Merge >= 2 opaque matte dielectric flat primitives per mesh into one primitive using COLOR_0 (default false)."},`
	`"lods":{"type":"integer","description":"Number of LOD levels to export (0 or 1 = LOD0 only; 2..8 emits <name>_LOD0.._LOD{N-1} sharing LOD0 textures, default 0)."},`
	`"lod_ratio":{"type":"number","description":"Per-step triangle retention ratio between consecutive LOD levels in 0.05..0.95 (default 0.5)."},`
	`"preview_path":{"type":"string","description":"Optional .png path to render a studio preview alongside the .glb."},`
	`"view":{"type":"string","enum":["quad","iso","front","back","right","left","top","ring","strip"],"description":"Camera preset for preview_path (default quad; 'ring' renders an 8-angle 360-deg contact sheet; 'strip' renders animation frames)."},`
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
	`"bake_res":{"type":"integer","description":"Bake procedural PBR textures at this resolution (32..4096; 0 exports flat materials, default 0)."},`
	`"atlas":{"type":"boolean","description":"Pack all materials (and visible parts) into one shared UV atlas and single glTF material (default false)."},`
	`"ao_samples":{"type":"integer","description":"Hemisphere raytraced AO samples per texel when baking (default 32; 0 disables AO)."},`
	`"ao_in_albedo":{"type":"number","description":"Linear-space crevice AO grounding folded into albedo (0..1, default 0.30; 0 disables)."},`
	`"edge_width":{"type":"number","description":"Sharp edge_wear/cavity falloff width in meters (0 = auto 3.5% bbox diag capped per feature, > 0 = explicit width)."},`
	`"channel":{"type":"string","enum":["shaded","clay","albedo","normal","roughness","metallic","ao","uv","sheen","clearcoat","anisotropy","specular","transmission","thickness"],"description":"Preview channel for preview_path (default shaded; 'clay' renders unbaked matcap)."},`
	`"maps_dir":{"type":"string","description":"Optional directory to write baked PBR PNG maps alongside the .glb."},`
	`"preset":{"type":"string","description":"Optional global smart material preset override applied to every baked material."},`
	`"textures":{"type":"string","enum":["png","ktx2","uastc","etc1s"],"description":"Embedded glTF texture format when baking (default png; ktx2 uses ETC1S for color/emissive and UASTC for normal/ORM)."},`
	`"ktx_quality":{"type":"integer","description":"KTX2 encoding quality in 1..100 (default 90)."}`
	`},"required":["path"]}`;

const String SCHEMA_TX @private =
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
	if (host != null && host.evaluator != null && host.root_dir.len > 0)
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
			"(rolls back atomically on error). Returns a JSON report with part stats and, by default, "
			"a studio preview PNG. Optionally exports .glb in the same call.",
		.input_schema = SCHEMA_EVAL,
		.handler = &tool_eval,
		.user_data = host,
		.raw_content = true,
	});

	server.add_tool({
		.name = "inspect",
		.description = "Inspect scene topology, bounds, UV coverage, texel density, budget summary, materials, and optional triangle-level contacts/lint "
			"checks — or pass `topic` (core, modeling, booleans, sculpt, selectors, curves, deform, materials, tex_nodes, presets, uv, expressions, mcp) to read concise .kiln docs.",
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
		`,"nodes":%d,"meshes":%d,"primitives":%d,"materials":%d,"vertices":%d,"triangles":%d,"colliders":%d,"collider_meshes":%d,"animations":%d,"bytes":%d`,
		stats.nodes,
		stats.meshes,
		stats.primitives,
		stats.materials,
		stats.vertices,
		stats.triangles,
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

fn bool? opt_bool(Object* args, String key, bool fallback, DString* detail) @private
{
	if (args == null || !args.has_key(key)) return fallback;
	if (try obj = args.get(key))
	{
		if (obj.is_null()) return fallback;
	}
	bool? val = args.get_bool(key);
	if (catch val)
	{
		detail.appendf("argument `%s` must be a boolean", key);
		return TOOL_BAD_ARGS~;
	}
	return val;
}

fn int? opt_int(Object* args, String key, int fallback, DString* detail) @private
{
	if (args == null || !args.has_key(key)) return fallback;
	if (try obj = args.get(key))
	{
		if (obj.is_null()) return fallback;
	}
	int? val = args.get_int(key);
	if (catch val)
	{
		detail.appendf("argument `%s` must be an integer", key);
		return TOOL_BAD_ARGS~;
	}
	return val;
}

fn double? opt_float(Object* args, String key, double fallback, DString* detail) @private
{
	if (args == null || !args.has_key(key)) return fallback;
	if (try obj = args.get(key))
	{
		if (obj.is_null()) return fallback;
	}
	double? val = args.get_float(key);
	if (catch val)
	{
		detail.appendf("argument `%s` must be a number", key);
		return TOOL_BAD_ARGS~;
	}
	return val;
}

fn String? opt_string(Object* args, String key, String fallback, DString* detail) @private
{
	if (args == null || !args.has_key(key)) return fallback;
	if (try obj = args.get(key))
	{
		if (obj.is_null()) return fallback;
	}
	String? val = args.get_string(key);
	if (catch val)
	{
		detail.appendf("argument `%s` must be a string", key);
		return TOOL_BAD_ARGS~;
	}
	return val;
}

fn bool has_non_null_arg(Object* args, String key) @private
{
	if (args == null || !args.has_key(key)) return false;
	if (try obj = args.get(key))
	{
		return !obj.is_null();
	}
	return false;
}

fn void? parse_preview_camera_args(
	Object* args,
	preview::PreviewOptions* opts,
	bool* out_has_explicit_cam,
	DString* detail) @private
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
		if (!math::is_finite(v) || v <= 0.0 || v >= 180.0 || !math::is_finite((float)v))
		{
			detail.append_string("`cam_fov` must be a finite angle in (0, 180)");
			return TOOL_BAD_ARGS~;
		}
		opts.cam_fov_deg = (float)v;
	}
	opts.focus = opt_string(args, "focus", "", detail)!;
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

fn bool has_parent_segment(String raw) @private
{
	sz seg_start = 0;
	for (sz i = 0; i <= raw.len; i++)
	{
		if (i < raw.len && raw[i] != '/' && raw[i] != '\\') continue;
		if (i - seg_start == 2 && raw[seg_start] == '.' && raw[seg_start + 1] == '.')
		{
			return true;
		}
		seg_start = i + 1;
	}
	return false;
}

fn bool path_is_within(String target, String root) @private
{
	String r = root;
	while (r.len > 1 && (r[^1] == '/' || r[^1] == '\\')) r = r[:r.len - 1];
	if (r.len == 1 && (r[0] == '/' || r[0] == '\\'))
	{
		return target.len > 1 && (target[0] == '/' || target[0] == '\\');
	}
	if (target.len <= r.len || !target.starts_with(r)) return false;
	char sep = target[r.len];
	return sep == '/' || sep == '\\';
}

fn String? resolve_write_path(ServerHost* host, String raw_path, Allocator allocator, DString* detail) @private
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

	if (has_parent_segment(raw_path))
	{
		detail.appendf("path `%s` is forbidden: `..` segments are not allowed under root `%s`", raw_path, host.root_dir);
		return TOOL_PATH_FORBIDDEN~;
	}

	// Copy the normalized result out of scratch before returning so callers may safely pass `tmem`.
	DString resolved;
	resolved.init(mem, 256);
	defer resolved.free();

	@pool()
	{
		Path? root_abs = host.root_dir.to_absolute_path(tmem);
		if (catch root_abs)
		{
			detail.appendf("invalid server root directory `%s`", host.root_dir);
			return TOOL_PATH_FORBIDDEN~;
		}

		Path? raw_norm = path::tnew(raw_path);
		if (catch raw_norm)
		{
			detail.appendf("invalid output path `%s`", raw_path);
			return TOOL_PATH_FORBIDDEN~;
		}

		bool is_abs = raw_norm.is_absolute() ?? false;
		Path target;
		if (is_abs)
		{
			target = raw_norm;
		}
		else
		{
			Path? joined = root_abs.tappend((String)raw_norm);
			if (catch joined)
			{
				detail.appendf("could not resolve output path `%s` under `%s`", raw_path, host.root_dir);
				return TOOL_PATH_FORBIDDEN~;
			}
			target = joined;
		}

		String target_str = (String)target;
		if (!path_is_within(target_str, (String)root_abs))
		{
			detail.appendf("path `%s` escapes allowed root directory `%s`", raw_path, (String)root_abs);
			return TOOL_PATH_FORBIDDEN~;
		}

		resolved.append_string(target_str);
	};

	return resolved.copy_str(allocator);
}

fn bool scene_has_visible_geometry(mesh::Scene* scene) @private
{
	return scene.has_visible_geometry();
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

fn bool inspect_name_matches(String name, String filter) @private @inline
{
	if (filter.len == 0) return true;
	if (name == filter) return true;
	return name.len > filter.len && name.starts_with(filter) && name[filter.len] == '/';
}

fn PolyMesh* find_group_leaf_mesh_rec(mesh::SceneGroup* grp, String rel_path) @private
{
	sz slash = -1;
	for (sz i = 0; i < rel_path.len; i++)
	{
		if (rel_path[i] == '/')
		{
			slash = i;
			break;
		}
	}
	String head = slash >= 0 ? rel_path[:slash] : rel_path;
	String tail = slash >= 0 ? rel_path[slash + 1..] : "";
	foreach (&c : grp.children)
	{
		if (c.name != head) continue;
		if (slash < 0 && c.kind == MESH) return &c.mesh;
		if (slash >= 0 && c.kind == GROUP && c.group != null)
		{
			return find_group_leaf_mesh_rec(c.group, tail);
		}
	}
	return null;
}

fn PolyMesh* find_scene_leaf_mesh(mesh::Scene* scene, String path) @private
{
	sz slash = -1;
	for (sz i = 0; i < path.len; i++)
	{
		if (path[i] == '/')
		{
			slash = i;
			break;
		}
	}
	if (slash < 0)
	{
		if (try p = scene.find_part(path)) return &p.mesh;
		return null;
	}
	String gname = path[:slash];
	String rest = path[slash + 1..];
	if (try g = scene.find_group(gname))
	{
		return find_group_leaf_mesh_rec(&g.group, rest);
	}
	return null;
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
		`,"material_count":%d,"grounded":%s,"supported":%s,"render_verts":%d,"acmr":`,
		material_count,
		grounded ? "true" : "false",
		supported ? "true" : "false",
		rs.verts
	);
	append_json_num(out, (double)rs.acmr);
	out.append_char('}');
}

fn void append_group_inspect_json(DString* out, String name, mesh::SceneGroup* grp, Mat4d parent_xform) @private => @pool()
{
	Aabb3d box = grp.aabb(parent_xform);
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
	foreach (i, &c : grp.children)
	{
		if (i > 0) out.append_char(',');
		append_json_string(out, c.name);
	}
	out.append_char(']');
	if (!grp.extras.is_empty())
	{
		out.append_string(`,"extras":`);
		out.append_string(grp.extras.to_json(tmem));
	}
	out.append_char('}');
}

<*
 Format scene geometry invariants, budget summary, materials, and optional triangle-level
 contacts and lint diagnostics as JSON.

 Shared by the MCP `inspect` tool and the `kiln inspect` CLI subcommand so both
 surfaces produce identical output.

 @param [&in] scene : "Scene to inspect"
 @param part_name : "Optional part name to filter to; empty inspects all visible parts"
 @param lint : "When true, append `lint` diagnostics and pairwise `contacts` arrays"
 @param [&inout] allocator : "Allocator owning the returned JSON string"
 @param [in] tex_programs : "Optional compiled Tex-Pipe shader map used to mark procedural materials"

 @return "Owned JSON string; release with `alloc::free(allocator, str)`"
*>
fn String format_inspect_json(
	mesh::Scene* scene,
	String part_name = "",
	bool lint = false,
	Allocator allocator = mem,
	HashMap {mesh::MatId, tex::TexProgram}* tex_programs = null
)
{
	// Keep the output buffer and lint report on `mem` outside `@pool` so callers may safely pass `tmem`.
	DString out;
	out.init(mem, 2048);
	defer out.free();

	mesh::LintOptions lopts = mesh::default_lint_options();
	lopts.part_name = part_name;
	mesh::SceneLintReport report = mesh::lint_scene(scene, lopts, mem);
	defer report.free();

	@pool()
	{
		out.append_string(`{"parts":[`);
		sz written_parts = 0;
		sz render_verts = 0;
		foreach (&info : report.parts)
		{
			if (!inspect_name_matches(info.name, part_name)) continue;
			if (written_parts++ > 0) out.append_char(',');
			PolyMesh* mesh_ptr = info.scene_index >= 0
				? &scene.parts.get_ref(info.scene_index).mesh
				: find_scene_leaf_mesh(scene, info.name);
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
		if (part_name.len > 0 && written_parts == 0)
		{
			foreach (&part : scene.parts)
			{
				if (part.name != part_name) continue;
				MeshInvariants inv = mesh::check_invariants(&part.mesh);
				bool has_uvs = part.mesh.uvs.len() > 0 && part.mesh.uvs.len() == part.mesh.face_verts.len();
				append_part_inspect_json(
					&out, part.name, &part.mesh, part.mesh.pivot, part.mesh.collider, inv, has_uvs, 0.0, 0.0, 0, false, false, &render_verts
				);
				break;
			}
		}

		if (scene.groups.len() > 0)
		{
			out.append_string(`],"groups":[`);
			sz written_groups = 0;
			Mat4d ident = kmath::mat4d_identity();
			foreach (&grp : scene.groups)
			{
				if (part_name.len > 0)
				{
					if (grp.name != part_name) continue;
				}
				else if (grp.hidden)
				{
					continue;
				}
				if (written_groups++ > 0) out.append_char(',');
				append_group_inspect_json(&out, grp.name, &grp.group, ident);
			}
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

		out.appendf(
			`],"summary":{"parts":%d,"tris":%d,"verts":%d,"render_verts":%d,"draw_calls":%d,"materials":%d,"animations":%d}`,
			report.total_parts,
			report.total_tris,
			report.total_verts,
			render_verts,
			report.draw_calls,
			report.unique_materials,
			scene.animations.len()
		);

		if (lint)
		{
			out.append_string(`,"lint":[`);
			foreach (i, &iss : report.issues)
			{
				if (i > 0) out.append_char(',');
				out.append_string(`{"part":`);
				append_json_string(&out, iss.part);
				if (iss.other_part.len > 0)
				{
					out.append_string(`,"other_part":`);
					append_json_string(&out, iss.other_part);
				}
				out.append_string(`,"code":`);
				append_json_string(&out, iss.code);
				out.append_string(`,"severity":`);
				append_json_string(&out, iss.severity);
				out.append_string(`,"message":`);
				append_json_string(&out, iss.message);
				out.append_char('}');
			}
			out.append_string(`],"contacts":[`);

			sz rel_written = 0;
			foreach (&rel : report.relations)
			{
				if (part_name.len > 0 && rel.part_a != part_name && rel.part_b != part_name) continue;
				if (rel_written++ > 0) out.append_char(',');
				out.append_string(`{"a":`);
				append_json_string(&out, rel.part_a);
				out.append_string(`,"b":`);
				append_json_string(&out, rel.part_b);
				out.append_string(`,"kind":`);
				append_json_string(&out, rel.kind.label());
				out.append_string(`,"distance":`);
				append_json_num(&out, rel.distance);
				out.append_string(`,"penetration":`);
				append_json_num(&out, rel.penetration);
				out.append_char('}');
			}
			out.append_char(']');
		}

		out.append_char('}');
	};

	return out.copy_str(allocator);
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
	String view_str = opt_string(args, "view", "quad", detail)!;
	int width = opt_int(args, "width", (int)preview::DEFAULT_WIDTH, detail)!;
	int height = opt_int(args, "height", (int)preview::DEFAULT_HEIGHT, detail)!;
	bool wireframe = opt_bool(args, "wireframe", false, detail)!;
	String export_path_raw = opt_string(args, "export_path", "", detail)!;
	bool merge = opt_bool(args, "merge", false, detail)!;
	String collider_str = opt_string(args, "collider", "none", detail)!;
	bool cull_hidden = opt_bool(args, "cull_hidden", false, detail)!;
	bool quantize = opt_bool(args, "quantize", false, detail)!;
	bool batch_flat = opt_bool(args, "batch_flat", false, detail)!;
	int lods = opt_int(args, "lods", 0, detail)!;
	double lod_ratio = opt_float(args, "lod_ratio", tex::DEFAULT_LOD_RATIO, detail)!;
	int bake_res = opt_int(args, "bake_res", 0, detail)!;
	bool single_atlas = opt_bool(args, "atlas", false, detail)!;
	int ao_samples = opt_int(args, "ao_samples", 32, detail)!;
	double ao_in_albedo = opt_float(args, "ao_in_albedo", 0.30, detail)!;
	double edge_width = opt_float(args, "edge_width", 0.0, detail)!;
	String channel_str = opt_string(args, "channel", "shaded", detail)!;
	String maps_dir_raw = opt_string(args, "maps_dir", "", detail)!;
	String preset_str = opt_string(args, "preset", "", detail)!;
	String textures_str = opt_string(args, "textures", "png", detail)!;
	int ktx_quality = opt_int(args, "ktx_quality", 90, detail)!;
	preview::PreviewOptions preview_opts = {};
	bool has_explicit_cam = false;
	parse_preview_camera_args(args, &preview_opts, &has_explicit_cam, detail)!;
	if (!has_non_null_arg(args, "view") && has_explicit_cam)
	{
		view_str = "iso";
	}

	glb::ColliderMode? parsed_collider = glb::parse_collider_mode(collider_str);
	if (catch parsed_collider)
	{
		detail.appendf("invalid collider `%s`: expected none, box, sphere, capsule, convex, quickhull, or mesh", collider_str);
		return TOOL_BAD_ARGS~;
	}
	glb::TextureFormat? parsed_textures = glb::parse_texture_format(textures_str);
	bool textures_explicit = args != null && args.has_key("textures");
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
		detail.appendf("invalid channel `%s`: expected shaded, clay, albedo, normal, roughness, metallic, ao, uv, sheen, clearcoat, anisotropy, specular, transmission, or thickness", channel_str);
		return TOOL_BAD_ARGS~;
	}
	if (width <= 0 || height <= 0)
	{
		detail.append_string("`width` and `height` must be positive integers");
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

	tex::TexProgram override_prog;
	bool has_override = false;
	defer if (has_override) override_prog.free();
	if (preset_str.len > 0)
	{
		tex::PresetKind? pk = tex::parse_preset(preset_str);
		if (catch pk)
		{
			detail.appendf("unknown preset `%s`", preset_str);
			return TOOL_BAD_ARGS~;
		}
		override_prog = tex::tex_program_from_preset(tex::default_preset_params(pk), mem);
		has_override = true;
	}

	String resolved_export_path = "";
	if (export_path_raw.len > 0)
	{
		resolved_export_path = resolve_write_path(host, export_path_raw, tmem, detail)!;
	}
	String resolved_maps_dir = "";
	if (maps_dir_raw.len > 0)
	{
		resolved_maps_dir = resolve_write_path(host, maps_dir_raw, tmem, detail)!;
	}

	if (host.root_dir.len > 0 && host.evaluator.sandbox_root != host.root_dir)
	{
		host.evaluator.set_sandbox_root(host.root_dir);
		host.evaluator.set_base_dir(host.root_dir);
	}

	EvalResult res = host.evaluator.eval(code);
	defer res.free();

	uint actual_baked_res = 0;
	tex::BakedScene baked;
	bool has_baked = false;
	defer if (has_baked) baked.free();

	bool need_bake = (bake_res > 0)
		|| single_atlas
		|| (parsed_channel != SHADED && parsed_channel != CLAY)
		|| (resolved_maps_dir.len > 0)
		|| has_override
		|| host.evaluator.scene.has_bake_sources();
	if (need_bake && scene_has_visible_geometry(&host.evaluator.scene) && (res.ok || want_preview))
	{
		uint eff_res = bake_res > 0 ? (uint)bake_res : ((single_atlas || host.evaluator.scene.has_bake_sources()) ? tex::DEFAULT_BAKE_RES : 256);
		actual_baked_res = math::clamp(eff_res, tex::MIN_BAKE_RES, tex::MAX_BAKE_RES);
		tex::SceneBakeOptions bake_opts = {
			.bake = {
				.res = actual_baked_res,
				.ao_samples = ao_samples > 0 ? (uint)ao_samples : 0,
				.disable_ao = (ao_samples == 0),
				.edge_width = (float)edge_width,
			},
			.synth = {
				.ao_in_albedo = (float)ao_in_albedo,
			},
			.merge_all = (resolved_export_path.len > 0 && merge),
			.override_shader = has_override ? &override_prog : null,
			.cull_hidden = cull_hidden,
			.single_atlas = single_atlas,
			.lods = (uint)lods,
			.lod_ratio = lod_ratio,
		};
		tex::BakedScene? b_res = tex::bake_scene(
			&host.evaluator.scene,
			&host.evaluator.tex_programs,
			bake_opts,
			&host.evaluator.bake_cache,
			mem
		);
		if (catch err = b_res)
		{
			detail.appendf("bake failed: %s", err);
			return TOOL_FAILED~;
		}
		baked = b_res;
		has_baked = true;
	}
	else if (scene_has_visible_geometry(&host.evaluator.scene)
		&& (res.ok || want_preview)
		&& tex::scene_has_direct_textures(&host.evaluator.scene, &host.evaluator.tex_programs))
	{
		tex::BakedScene? d_res = tex::build_direct_scene(
			&host.evaluator.scene,
			&host.evaluator.tex_programs,
			{
				.merge_all = (resolved_export_path.len > 0 && merge),
				.cull_hidden = cull_hidden,
				.lods = (uint)lods,
				.lod_ratio = lod_ratio,
			},
			mem
		);
		if (catch err = d_res)
		{
			detail.appendf("direct texture setup failed: %s", err);
			return TOOL_FAILED~;
		}
		baked = d_res;
		has_baked = true;
	}

	bool did_export = false;
	GlbExportStats export_stats;
	if (resolved_export_path.len > 0 && res.ok)
	{
		GlbExportStats? stats = glb::export_glb(
			&host.evaluator.scene,
			resolved_export_path,
			{
				.merge_all = merge,
				.baked = has_baked ? &baked : null,
				.collider_mode = parsed_collider,
				.texture_format = parsed_textures,
				.ktx_quality = ktx_quality,
				.cull_hidden = cull_hidden,
				.quantize = quantize,
				.lods = (uint)lods,
				.lod_ratio = lod_ratio,
				.disable_ktx_passthrough = (textures_explicit && parsed_textures == PNG),
				.batch_flat = batch_flat,
			}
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
	if (resolved_maps_dir.len > 0 && res.ok && has_baked)
	{
		if (catch err = tex::write_baked_scene_maps(&baked, resolved_maps_dir, &host.evaluator.scene))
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
			append_group_inspect_json(&report, grp.name, &grp.group, ident);
		}
		report.append_char(']');
	}

	if (res.warnings.len() > 0)
	{
		report.append_string(`,"warnings":[`);
		foreach (i, w : res.warnings)
		{
			if (i > 0) report.append_char(',');
			append_json_string(&report, w);
		}
		report.append_char(']');
	}

	if (has_baked)
	{
		report.appendf(`,"baked_res":%d`, actual_baked_res);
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
	if (want_preview && scene_has_visible_geometry(&host.evaluator.scene))
	{
		mesh::Scene preview_culled;
		mesh::Scene* preview_scene = &host.evaluator.scene;
		bool has_preview_culled = false;
		defer if (has_preview_culled) preview_culled.free();

		if (cull_hidden && !has_baked)
		{
			preview_culled = host.evaluator.scene.clone(mem);
			has_preview_culled = true;
			foreach (i, &p : preview_culled.parts)
			{
				if (p.hidden || p.mesh.faces.len() == 0) continue;
				(void)mesh::cull_scene_part_contacts(&host.evaluator.scene, i, &p.mesh);
			}
			preview_scene = &preview_culled;
		}

		preview_opts.view = parsed_view;
		preview_opts.width = (uint)width;
		preview_opts.height = (uint)height;
		preview_opts.wireframe = wireframe;
		preview_opts.baked = has_baked ? &baked : null;
		preview_opts.channel = parsed_channel;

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
	bool lint = opt_bool(args, "lint", false, detail)!;

	if (part_name.len > 0)
	{
		if (!host.evaluator.scene.has_item(part_name))
		{
			detail.appendf("part or group `%s` not found in scene", part_name);
			return TOOL_FAILED~;
		}
	}

	return format_inspect_json(&host.evaluator.scene, part_name, lint, mem, &host.evaluator.tex_programs);
}

fn String? tool_export(Object* args, void* user_data, DString* detail) @private => @pool()
{
	ServerHost* host = require_host(user_data, detail)!;
	if (args == null)
	{
		detail.append_string("export requires a `path` string");
		return TOOL_BAD_ARGS~;
	}

	String? raw_path = args.get_string("path");
	if (catch raw_path)
	{
		detail.append_string("export requires a non-empty `path` string");
		return TOOL_BAD_ARGS~;
	}
	if (raw_path.len == 0)
	{
		detail.append_string("export requires a non-empty `path` string");
		return TOOL_BAD_ARGS~;
	}

	String part_name = opt_string(args, "part", "", detail)!;
	bool merge = opt_bool(args, "merge", false, detail)!;
	String collider_str = opt_string(args, "collider", "none", detail)!;
	bool cull_hidden = opt_bool(args, "cull_hidden", false, detail)!;
	bool quantize = opt_bool(args, "quantize", false, detail)!;
	bool batch_flat = opt_bool(args, "batch_flat", false, detail)!;
	int lods = opt_int(args, "lods", 0, detail)!;
	double lod_ratio = opt_float(args, "lod_ratio", tex::DEFAULT_LOD_RATIO, detail)!;
	String preview_path_raw = opt_string(args, "preview_path", "", detail)!;
	String view_str = opt_string(args, "view", "quad", detail)!;
	int bake_res = opt_int(args, "bake_res", 0, detail)!;
	bool single_atlas = opt_bool(args, "atlas", false, detail)!;
	int ao_samples = opt_int(args, "ao_samples", 32, detail)!;
	double ao_in_albedo = opt_float(args, "ao_in_albedo", 0.30, detail)!;
	double edge_width = opt_float(args, "edge_width", 0.0, detail)!;
	String channel_str = opt_string(args, "channel", "shaded", detail)!;
	String maps_dir_raw = opt_string(args, "maps_dir", "", detail)!;
	String preset_str = opt_string(args, "preset", "", detail)!;
	String textures_str = opt_string(args, "textures", "png", detail)!;
	int ktx_quality = opt_int(args, "ktx_quality", 90, detail)!;
	preview::PreviewOptions preview_opts = {};
	bool has_explicit_cam = false;
	parse_preview_camera_args(args, &preview_opts, &has_explicit_cam, detail)!;
	if (!has_non_null_arg(args, "view") && has_explicit_cam)
	{
		view_str = "iso";
	}

	glb::ColliderMode? parsed_collider = glb::parse_collider_mode(collider_str);
	if (catch parsed_collider)
	{
		detail.appendf("invalid collider `%s`: expected none, box, sphere, capsule, convex, quickhull, or mesh", collider_str);
		return TOOL_BAD_ARGS~;
	}
	glb::TextureFormat? parsed_textures = glb::parse_texture_format(textures_str);
	bool textures_explicit = args != null && args.has_key("textures");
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
		detail.appendf("invalid channel `%s`: expected shaded, clay, albedo, normal, roughness, metallic, ao, uv, sheen, clearcoat, anisotropy, specular, transmission, or thickness", channel_str);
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

	tex::TexProgram override_prog;
	bool has_override = false;
	defer if (has_override) override_prog.free();
	if (preset_str.len > 0)
	{
		tex::PresetKind? pk = tex::parse_preset(preset_str);
		if (catch pk)
		{
			detail.appendf("unknown preset `%s`", preset_str);
			return TOOL_BAD_ARGS~;
		}
		override_prog = tex::tex_program_from_preset(tex::default_preset_params(pk), mem);
		has_override = true;
	}

	String resolved_path = resolve_write_path(host, raw_path, tmem, detail)!;
	String resolved_preview = "";
	if (preview_path_raw.len > 0)
	{
		resolved_preview = resolve_write_path(host, preview_path_raw, tmem, detail)!;
	}
	String resolved_maps_dir = "";
	if (maps_dir_raw.len > 0)
	{
		resolved_maps_dir = resolve_write_path(host, maps_dir_raw, tmem, detail)!;
	}

	uint actual_baked_res = 0;
	tex::BakedScene baked;
	bool has_baked = false;
	defer if (has_baked) baked.free();

	bool need_bake = (bake_res > 0)
		|| single_atlas
		|| (resolved_maps_dir.len > 0)
		|| has_override
		|| host.evaluator.scene.has_bake_sources()
		|| (resolved_preview.len > 0 && parsed_channel != SHADED && parsed_channel != CLAY);
	if (need_bake)
	{
		uint eff_res = bake_res > 0 ? (uint)bake_res : ((single_atlas || host.evaluator.scene.has_bake_sources()) ? tex::DEFAULT_BAKE_RES : 256);
		actual_baked_res = math::clamp(eff_res, tex::MIN_BAKE_RES, tex::MAX_BAKE_RES);
		tex::SceneBakeOptions bake_opts = {
			.bake = {
				.res = actual_baked_res,
				.ao_samples = ao_samples > 0 ? (uint)ao_samples : 0,
				.disable_ao = (ao_samples == 0),
				.edge_width = (float)edge_width,
			},
			.synth = {
				.ao_in_albedo = (float)ao_in_albedo,
			},
			.part_name = part_name,
			.merge_all = merge,
			.override_shader = has_override ? &override_prog : null,
			.cull_hidden = cull_hidden,
			.single_atlas = single_atlas,
			.lods = (uint)lods,
			.lod_ratio = lod_ratio,
		};
		tex::BakedScene? b_res = tex::bake_scene(
			&host.evaluator.scene,
			&host.evaluator.tex_programs,
			bake_opts,
			&host.evaluator.bake_cache,
			mem
		);
		if (catch err = b_res)
		{
			detail.appendf("bake failed: %s", err);
			return TOOL_FAILED~;
		}
		baked = b_res;
		has_baked = true;
	}
	else if (tex::scene_has_direct_textures(&host.evaluator.scene, &host.evaluator.tex_programs, part_name))
	{
		tex::BakedScene? d_res = tex::build_direct_scene(
			&host.evaluator.scene,
			&host.evaluator.tex_programs,
			{
				.part_name = part_name,
				.merge_all = merge,
				.cull_hidden = cull_hidden,
				.lods = (uint)lods,
				.lod_ratio = lod_ratio,
			},
			mem
		);
		if (catch err = d_res)
		{
			detail.appendf("direct texture setup failed: %s", err);
			return TOOL_FAILED~;
		}
		baked = d_res;
		has_baked = true;
	}

	GlbExportStats? stats = glb::export_glb(
		&host.evaluator.scene,
		resolved_path,
		{
			.part_name = part_name,
			.merge_all = merge,
			.baked = has_baked ? &baked : null,
			.collider_mode = parsed_collider,
			.texture_format = parsed_textures,
			.ktx_quality = ktx_quality,
			.cull_hidden = cull_hidden,
			.quantize = quantize,
			.lods = (uint)lods,
			.lod_ratio = lod_ratio,
			.disable_ktx_passthrough = (textures_explicit && parsed_textures == PNG),
			.batch_flat = batch_flat,
		}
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

		if (cull_hidden && !has_baked)
		{
			preview_culled = host.evaluator.scene.clone(mem);
			has_preview_culled = true;
			foreach (i, &p : preview_culled.parts)
			{
				if (p.hidden || p.mesh.faces.len() == 0) continue;
				(void)mesh::cull_scene_part_contacts(&host.evaluator.scene, i, &p.mesh);
			}
			preview_scene = &preview_culled;
		}

		preview_opts.view = parsed_view;
		preview_opts.part_name = part_name;
		preview_opts.baked = has_baked ? &baked : null;
		preview_opts.channel = parsed_channel;

		if (catch err = preview::render_scene_to_file(
			preview_scene,
			resolved_preview,
			preview_opts
		))
		{
			detail.appendf("preview render to `%s` failed: %s", resolved_preview, err);
			return TOOL_FAILED~;
		}
	}

	if (resolved_maps_dir.len > 0 && has_baked)
	{
		if (catch err = tex::write_baked_scene_maps(&baked, resolved_maps_dir, &host.evaluator.scene))
		{
			detail.appendf("writing PBR maps to `%s` failed: %s", resolved_maps_dir, err);
			return TOOL_FAILED~;
		}
	}

	DString out;
	out.init(tmem, 256);
	out.append_string(`{"ok":true,`);
	append_export_stats_fields(&out, resolved_path, stats);
	if (has_baked)
	{
		out.appendf(`,"baked_res":%d`, actual_baked_res);
	}
	if (resolved_preview.len > 0)
	{
		out.append_string(`,"preview_path":`);
		append_json_string(&out, resolved_preview);
	}
	if (resolved_maps_dir.len > 0 && has_baked)
	{
		out.append_string(`,"maps_dir":`);
		append_json_string(&out, resolved_maps_dir);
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

	String? action = args.get_string("action");
	if (catch action)
	{
		detail.append_string("tx requires an `action` string (checkpoint, rollback, undo, or reset)");
		return TOOL_BAD_ARGS~;
	}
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

	DString out;
	out.init(tmem, 128);
	out.append_string(`{"ok":true,"action":`);
	append_json_string(&out, action);
	out.appendf(`,"part_count":%d`, host.evaluator.scene.parts.len());
	if (tag.len > 0 && (action == "checkpoint" || action == "rollback"))
	{
		out.append_string(`,"tag":`);
		append_json_string(&out, tag);
	}
	out.append_char('}');
	return out.copy_str(mem);
}
