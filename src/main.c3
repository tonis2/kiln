<*
 Command-line interface and MCP entry point for `kiln`.
*>
module kiln;

import std::collections::list;
import std::io;
import std::io::file;
import std::io::path;
import libc;
import std::math;
import std::thread;
import std::time;
import kiln::mesh;
import kiln::tex;
import kiln::glb;
import kiln::preview;
import kiln::lang;
import kiln::sandbox;
import kiln::server;
import kiln::update;

<* Returned by CLI flag parsers on missing or invalid arguments. *>
excuse CLI_BAD_ARGS;

const String USAGE_TEXT @local =
`kiln - pure-CPU headless 3D game-asset modeler

Usage:
  kiln --help | -h
  kiln --version | -V
  kiln --mcp [--root DIR]
  kiln --mcp-http <port> [--root DIR]
  kiln eval <file.kiln> [-o, --out out.glb] [--preview [view:]out.png]... [--view VIEW]
            [--camera NAME] [--clip NAME] [--time SEC] [--anim-frames N]
            [--cam-yaw DEG] [--cam-pitch DEG] [--cam-zoom K] [--cam-dist M]
            [--cam-pos X,Y,Z] [--cam-target X,Y,Z] [--ortho|--persp] [--fov DEG] [--focus TARGET]
            [--ref ref.png] [--width N] [--height N] [--wireframe] [--skeleton] [--merge]
            [--part NAME] [--collider MODE] [--cull-hidden] [--quantize]
            [--batch-flat] [--lods N] [--lod-ratio R] [--bake [RES]] [--res RES] [--bake-flat]
            [--material NAME]... [--atlas] [--ao-samples N] [--ao-in-albedo N]
            [--edge-width M] [--channel CH] [--maps-dir DIR] [--preset NAME]
            [--textures FMT] [--ktx-quality N] [--print EXPR]...
  kiln build <file.kiln> [same options as eval] [--watch] [--watch-ms N]
  kiln export <file.kiln> -o, --out <out.glb> [--merge] [--part NAME] [--collider MODE]
              [--cull-hidden] [--quantize] [--batch-flat] [--lods N] [--lod-ratio R]
              [--preview [view:]out.png]... [--view VIEW] [--camera NAME] [--clip NAME] [--time SEC] [--anim-frames N]
              [--cam-yaw DEG] [--cam-pitch DEG] [--cam-zoom K] [--cam-dist M]
              [--cam-pos X,Y,Z] [--cam-target X,Y,Z] [--ortho|--persp] [--fov DEG]
              [--focus TARGET] [--ref ref.png] [--width N] [--height N] [--wireframe] [--skeleton]
              [--bake [RES]] [--res RES] [--bake-flat] [--material NAME]... [--atlas]
              [--ao-samples N] [--ao-in-albedo N] [--edge-width M] [--channel CH]
              [--maps-dir DIR] [--preset NAME] [--textures FMT] [--ktx-quality N]
              [--watch] [--watch-ms N]
  kiln bake <file.kiln> [-o, --out out.glb] [--res 512] [--bake [RES]] [--bake-flat] [--material NAME]...
            [--atlas] [--ao-samples 32] [--ao-in-albedo 0.30] [--edge-width M]
            [--collider MODE] [--cull-hidden] [--quantize] [--batch-flat] [--lods N]
            [--lod-ratio R] [--preview [view:]out.png]... [--view VIEW] [--camera NAME] [--clip NAME] [--time SEC]
            [--anim-frames N] [--cam-yaw DEG] [--cam-pitch DEG] [--cam-zoom K]
            [--cam-dist M] [--cam-pos X,Y,Z] [--cam-target X,Y,Z] [--ortho|--persp]
            [--fov DEG] [--focus TARGET] [--ref ref.png] [--width N] [--height N]
            [--wireframe] [--skeleton] [--channel CH] [--maps-dir DIR] [--merge] [--part NAME]
            [--preset NAME] [--textures FMT] [--ktx-quality N] [--watch] [--watch-ms N]
  kiln presets
  kiln inspect <file.kiln> [--part NAME]... [--match SUBSTR]... [--lint]
               [--severity info|warning|error] [--contacts all|cross-group|summary]
               [--compact|--summary|--json] [--distance PART_A PART_B]
  kiln measure <front.png> [side.png] [--height M]
  kiln patch-anims <file.kiln> --target <target.glb> [-o, --out <out.glb>] [--skeleton <name>]
  kiln spec [--topic core|modeling|booleans|sculpt|selectors|curves|geo|rig|deform|materials|tex_nodes|presets|uv|trim|vfx|expressions|mcp]
  kiln update [--check] [--force] [--version TAG] [--repo OWNER/REPO]

Views:
  quad (default), iso, front, back, right, left, top, ring (turntable), strip (animation frames) (repeatable --preview [view:]out.png)

Channels:
  shaded (default), clay (matcap), albedo, normal, roughness, metallic, ao, uv,
  sheen, clearcoat, anisotropy, specular, transmission, thickness, weights, vcolor

Colliders:
  none (default), box, sphere, capsule, convex (quickhull), mesh

Textures:
  png (default), ktx2 (ETC1S color + UASTC normal/ORM), uastc, etc1s

Options:
  --merge  Merge non-instanced parts while preserving instanced nodes as EXT_mesh_gpu_instancing`;

<* Action returned by CLI argument parsers. *>
enum CliAction : char
{
	RUN,
	SHOW_HELP,
}

fn void print_usage() @local
{
	io::printn(USAGE_TEXT);
}

macro void cli_error(DString* err_out, String fmt, ...) @local
{
	if (err_out != null)
	{
		err_out.clear();
		err_out.appendf(fmt, ...$vaarg);
	}
	else
	{
		io::eprintfn(fmt, ...$vaarg);
	}
}

fn bool is_cli_flag_token(String arg) @local
{
	if (!arg.starts_with("-")) return false;
	// Negative numbers (`-5`, `-0`, `-.5`) must be parsed as invalid resolutions, not flags.
	if (arg.len > 1 && ((arg[1] >= '0' && arg[1] <= '9') || arg[1] == '.')) return false;
	return true;
}

fn String? take_flag_value(String[] args, sz* idx, String flag, DString* err_out = null) @local
{
	if (*idx + 1 >= args.len)
	{
		cli_error(err_out, "error: missing value for %s", flag);
		return CLI_BAD_ARGS~;
	}
	(*idx)++;
	return args[*idx];
}

fn int? parse_int_opt(
	String raw,
	String label,
	int min_val,
	int max_val,
	String expected,
	DString* err_out = null
) @local
{
	if (try parsed = raw.to_int())
	{
		if (parsed >= min_val && parsed <= max_val) return parsed;
	}
	cli_error(err_out, "error: invalid %s '%s' (expected %s)", label, raw, expected);
	return CLI_BAD_ARGS~;
}

fn double? parse_double_opt(
	String raw,
	String label,
	double min_val,
	double max_val,
	String expected,
	bool exclusive_min = false,
	bool exclusive_max = false,
	DString* err_out = null
) @local
{
	if (try parsed = raw.to_double())
	{
		bool lo_ok = exclusive_min ? (parsed > min_val) : (parsed >= min_val);
		bool hi_ok = exclusive_max ? (parsed < max_val) : (parsed <= max_val);
		if (math::is_finite(parsed) && lo_ok && hi_ok) return parsed;
	}
	cli_error(err_out, "error: invalid %s '%s' (expected %s)", label, raw, expected);
	return CLI_BAD_ARGS~;
}

fn float? parse_float_opt(
	String raw,
	String label,
	float min_val,
	float max_val,
	String expected,
	bool exclusive_min = false,
	bool exclusive_max = false,
	DString* err_out = null
) @local
{
	if (try parsed = raw.to_double())
	{
		float f = (float)parsed;
		bool lo_ok = exclusive_min ? (parsed > (double)min_val) : (parsed >= (double)min_val);
		bool hi_ok = exclusive_max ? (parsed < (double)max_val) : (parsed <= (double)max_val);
		if (math::is_finite(parsed) && math::is_finite(f) && lo_ok && hi_ok) return f;
	}
	cli_error(err_out, "error: invalid %s '%s' (expected %s)", label, raw, expected);
	return CLI_BAD_ARGS~;
}

struct McpRootArgs @local
{
	CliAction action;
	String root_dir;
}

fn McpRootArgs? parse_mcp_root_arg(String[] flag_args, String cmd_flag) @local
{
	String root_dir = "";
	for (sz i = 0; i < flag_args.len; i++)
	{
		String arg = flag_args[i];
		if (arg == "-h" || arg == "--help")
		{
			print_usage();
			return { .action = SHOW_HELP };
		}
		if (arg == "--root")
		{
			root_dir = take_flag_value(flag_args, &i, "--root")!;
			continue;
		}
		io::eprintfn("error: unknown option for %s: '%s'", cmd_flag, arg);
		return CLI_BAD_ARGS~;
	}
	return { .action = RUN, .root_dir = root_dir };
}

fn void init_evaluator_with_exe_fallback(lang::Evaluator* ev, String argv0) @local
{
	ev.init(mem);
	if (ev.exe_dir.len == 0 && argv0.len > 0 && (argv0.contains("/") || argv0.contains("\\")))
	{
		@pool()
		{
			if (try abs = argv0.to_absolute_path(tmem))
			{
				ev.set_exe_dir(sandbox::path_dirname((String)abs));
			}
		};
	}
}

fn int run_mcp_stdio(String[] sub_args, String argv0 = "") @local
{
	McpRootArgs? parsed = parse_mcp_root_arg(sub_args, "--mcp");
	if (catch parsed) return 1;
	if (parsed.action == SHOW_HELP) return 0;

	lang::Evaluator ev;
	init_evaluator_with_exe_fallback(&ev, argv0);
	defer ev.free();

	server::ServerHost host;
	host.init(&ev, parsed.root_dir);
	server::serve_stdio(&host);
	return 0;
}

fn int run_mcp_http(String[] sub_args, String argv0 = "") @local
{
	if (sub_args.len == 0)
	{
		io::eprintfn("error: --mcp-http requires a <port> argument");
		return 1;
	}
	if (sub_args[0] == "-h" || sub_args[0] == "--help")
	{
		print_usage();
		return 0;
	}

	int? port = parse_int_opt(sub_args[0], "port", 1, 65535, "an integer in 1..65535");
	if (catch port) return 1;

	String[] rest = sub_args.len > 1 ? sub_args[1..] : {};
	McpRootArgs? parsed = parse_mcp_root_arg(rest, "--mcp-http");
	if (catch parsed) return 1;
	if (parsed.action == SHOW_HELP) return 0;

	lang::Evaluator ev;
	init_evaluator_with_exe_fallback(&ev, argv0);
	defer ev.free();

	server::ServerHost host;
	host.init(&ev, parsed.root_dir);
	if (catch err = server::serve_http(&host, port))
	{
		io::eprintfn("error: failed to start MCP HTTP server on port %d: %s", port, err);
		return 1;
	}
	return 0;
}

fn bool eval_file_into(lang::Evaluator* ev, String path) @local
{
	char[]? raw = file::load(mem, path);
	if (catch err = raw)
	{
		io::eprintfn("error: could not read '%s': %s", path, err);
		return false;
	}
	defer alloc::free(mem, raw);

	ev.set_base_dir(sandbox::path_dirname(path));

	EvalResult res = ev.eval((String)raw);
	defer res.free();

	if (!res.ok)
	{
		io::eprintfn("error: %s: %s", path, res.error);
		return false;
	}

	foreach (w : res.warnings)
	{
		io::eprintfn("warning: %s", w);
	}
	return true;
}

<* Execution mode for script-evaluating CLI subcommands. *>
enum ScriptCmdMode : char
{
	EVAL,
	EXPORT,
	BAKE,
}

<* Parsed `--preview` output target and optional view override. *>
struct PreviewSpec
{
	<* Preview camera view. *>
	preview::PreviewView view;
	<* True when the argument specified a `view:` prefix. *>
	bool has_explicit_view;
	<* Output PNG path (borrowed from CLI arguments). *>
	String path;
}

fn PreviewSpec? parse_preview_spec(String raw, DString* err_out = null) @local
{
	if (raw.len == 0)
	{
		cli_error(err_out, "error: --preview path cannot be empty");
		return CLI_BAD_ARGS~;
	}
	if (try colon = raw.index_of_char(':'))
	{
		if (colon > 0)
		{
			String prefix = raw[:colon];
			if (try v = preview::parse_view(prefix))
			{
				if (colon + 1 >= raw.len)
				{
					cli_error(err_out, "error: missing output path after view prefix in --preview '%s'", raw);
					return CLI_BAD_ARGS~;
				}
				return {
					.view = v,
					.has_explicit_view = true,
					.path = raw[colon + 1..],
				};
			}
		}
	}
	return {
		.has_explicit_view = false,
		.path = raw,
	};
}

const int DEFAULT_WATCH_MS @local = 250;
const int MIN_WATCH_MS @local = 50;
const int MAX_WATCH_MS @local = 10000;

<* Parsed options for `eval`, `build`, `export`, and `bake` CLI subcommands. *>
struct ScriptCmdOpts
{
	<* Allocator owning `previews`, `bake_materials`, and `override_prog`. *>
	Allocator allocator;
	<* Input `.kiln` script path (borrowed from CLI arguments). *>
	String input_path;
	<* Output `.glb` path (borrowed from CLI arguments). *>
	String out_path;
	<* Optional reference PNG path (borrowed from CLI arguments). *>
	String ref_path;
	<* Optional named scene camera for preview rendering (borrowed from CLI arguments). *>
	String camera_name;
	<* Requested preview renders. *>
	List {PreviewSpec} previews;
	<* Selected preview channel string. *>
	String channel_str;
	<* Optional directory for standalone PBR texture map output. *>
	String maps_dir;
	<* Optional target part, group, or instance set name. *>
	String part_name;
	<* Collider export mode. *>
	mesh::ColliderMode collider_mode;
	<* Output texture encoding format. *>
	glb::TextureFormat tex_format;
	<* Bake resolution in texels (`0` unless baking is requested). *>
	uint bake_res;
	<* Requested LOD count (`0` disables LOD generation). *>
	uint lods;
	<* Target triangle decimation ratio per LOD step. *>
	double lod_ratio;
	<* Contact AO sample count per texel. *>
	int ao_samples;
	<* Dielectric crevice AO darkening factor in albedo. *>
	float ao_in_albedo;
	<* Bevel/edge highlight width for baking. *>
	float edge_width;
	<* KTX2 encoding quality in `1..100`. *>
	int ktx_quality;
	<* True to watch entry and imported scripts for changes and rebuild. *>
	bool watch;
	<* Watch polling interval in milliseconds (clamped to `[50, 10000]`). *>
	int watch_ms;
	<* True to merge non-instanced scene parts. *>
	bool merge;
	<* True to cull occluded flush faces. *>
	bool cull_hidden;
	<* True to apply glTF mesh quantization. *>
	bool quantize;
	<* True to batch flat-shaded parts sharing a material. *>
	bool batch_flat;
	bool inline_refs;
	<* True to include flat `pbr()` materials when baking. *>
	bool bake_flat;
	<* Material names restricted for baking (empty bakes all eligible). *>
	List {String} bake_materials;
	<* Optional `.kiln` expressions evaluated and printed after script execution. *>
	List {String} print_exprs;
	<* True to pack baked materials into one shared texture atlas. *>
	bool single_atlas;
	<* True when `--textures` was explicitly specified. *>
	bool textures_explicit;
	<* Optional global preset shader override. *>
	tex::TexProgram override_prog;
	<* True when `override_prog` is initialized. *>
	bool has_override;
	<* Camera and viewport options for preview rendering. *>
	preview::PreviewOptions preview_opts;
}

<*
 Initialize `self` with mode-specific defaults (`BAKE` defaults `bake_res` to `DEFAULT_BAKE_RES`).

 @param [&out] self : "Options struct to initialize"
 @param mode : "Subcommand mode"
 @param [&inout] allocator : "Allocator for option lists and preset override"
*>
fn void ScriptCmdOpts.init(&self, ScriptCmdMode mode, Allocator allocator = mem)
{
	*self = {
		.allocator = allocator,
		.channel_str = "shaded",
		.bake_res = mode == BAKE ? tex::DEFAULT_BAKE_RES : 0,
		.ao_samples = 32,
		.ao_in_albedo = 0.30f,
		.ktx_quality = 90,
		.watch_ms = DEFAULT_WATCH_MS,
		.preview_opts = { .anim_frames = 8 },
	};
	self.previews.init(allocator);
	self.bake_materials.init(allocator);
	self.print_exprs.init(allocator);
}

<*
 Release option lists and optional override shader owned by `self`.

 @param [&inout] self : "Options struct to free"
*>
fn void ScriptCmdOpts.free(&self)
{
	self.previews.free();
	self.bake_materials.free();
	self.print_exprs.free();
	if (self.has_override)
	{
		self.override_prog.free();
		self.has_override = false;
	}
}

<*
 Parse CLI arguments for `eval`, `build`, `export`, or `bake` into `opts`.

 @param [in] cmd : "Subcommand name for diagnostics"
 @param [in] sub_args : "CLI arguments following the subcommand"
 @param mode : "Subcommand mode"
 @param [&inout] opts : "Initialized options struct populated on success"
 @param [inout] err_out : "Optional buffer receiving the error message instead of stderr"

 @return "`RUN` when execution should proceed, or `SHOW_HELP` on `-h`/`--help`"
 @return? CLI_BAD_ARGS
*>
fn CliAction? parse_script_cmd_args(
	String cmd,
	String[] sub_args,
	ScriptCmdMode mode,
	ScriptCmdOpts* opts,
	DString* err_out = null
) => @pool()
{
	String view_str = "quad";
	String collider_str = "none";
	String textures_str = "png";
	String preset_name = "";
	bool has_explicit_view = false;

	for (sz i = 0; i < sub_args.len; i++)
	{
		String arg = sub_args[i];
		switch (arg)
		{
			case "-h":
			case "--help":
				return SHOW_HELP;
			case "-o":
			case "--out":
				opts.out_path = take_flag_value(sub_args, &i, arg, err_out)!;
			case "--preview":
				String val = take_flag_value(sub_args, &i, "--preview", err_out)!;
				opts.previews.push(parse_preview_spec(val, err_out)!);
			case "--ref":
				opts.ref_path = take_flag_value(sub_args, &i, "--ref", err_out)!;
			case "--view":
				view_str = take_flag_value(sub_args, &i, "--view", err_out)!;
				has_explicit_view = true;
			case "--camera":
				String val = take_flag_value(sub_args, &i, "--camera", err_out)!;
				if (val.len == 0)
				{
					cli_error(err_out, "error: --camera NAME cannot be empty");
					return CLI_BAD_ARGS~;
				}
				opts.camera_name = val;
			case "--watch":
				if (cmd == "eval")
				{
					cli_error(err_out, "error: --watch is only supported for build, export, and bake");
					return CLI_BAD_ARGS~;
				}
				opts.watch = true;
			case "--watch-ms":
				if (cmd == "eval")
				{
					cli_error(err_out, "error: --watch-ms is only supported for build, export, and bake");
					return CLI_BAD_ARGS~;
				}
				String val = take_flag_value(sub_args, &i, "--watch-ms", err_out)!;
				int raw_ms = parse_int_opt(val, "watch-ms", 1, int::max, "a positive integer", err_out)!;
				opts.watch_ms = math::clamp(raw_ms, MIN_WATCH_MS, MAX_WATCH_MS);
			case "--clip":
				String val = take_flag_value(sub_args, &i, "--clip", err_out)!;
				opts.preview_opts.anim_clip = val;
			case "--time":
				String val = take_flag_value(sub_args, &i, "--time", err_out)!;
				opts.preview_opts.anim_time = parse_double_opt(val, "time", -double::max, double::max, "a finite number", err_out: err_out)!;
				opts.preview_opts.has_anim_time = true;
			case "--anim-frames":
				String val = take_flag_value(sub_args, &i, "--anim-frames", err_out)!;
				opts.preview_opts.anim_frames = (uint)parse_int_opt(val, "anim-frames", 2, 16, "an integer in 2..16", err_out)!;
			case "--cam-yaw":
				String val = take_flag_value(sub_args, &i, "--cam-yaw", err_out)!;
				opts.preview_opts.cam_yaw_deg = parse_float_opt(val, "cam-yaw", -float::max, float::max, "a finite number", err_out: err_out)!;
				opts.preview_opts.has_cam_yaw = true;
			case "--cam-pitch":
				String val = take_flag_value(sub_args, &i, "--cam-pitch", err_out)!;
				opts.preview_opts.cam_pitch_deg = parse_float_opt(val, "cam-pitch", -float::max, float::max, "a finite number", err_out: err_out)!;
				opts.preview_opts.has_cam_pitch = true;
			case "--cam-zoom":
				String val = take_flag_value(sub_args, &i, "--cam-zoom", err_out)!;
				opts.preview_opts.cam_zoom = parse_float_opt(val, "cam-zoom", 0.0f, float::max, "a positive number", exclusive_min: true, err_out: err_out)!;
			case "--cam-dist":
				String val = take_flag_value(sub_args, &i, "--cam-dist", err_out)!;
				opts.preview_opts.cam_dist = parse_float_opt(val, "cam-dist", 0.0f, float::max, "a positive number", exclusive_min: true, err_out: err_out)!;
			case "--cam-pos":
				String val = take_flag_value(sub_args, &i, "--cam-pos", err_out)!;
				if (!preview::parse_vec3f_csv(val, &opts.preview_opts.cam_pos))
				{
					cli_error(err_out, "error: invalid cam-pos '%s' (expected 'x,y,z')", val);
					return CLI_BAD_ARGS~;
				}
				opts.preview_opts.has_cam_pos = true;
			case "--cam-target":
				String val = take_flag_value(sub_args, &i, "--cam-target", err_out)!;
				if (!preview::parse_vec3f_csv(val, &opts.preview_opts.cam_target))
				{
					cli_error(err_out, "error: invalid cam-target '%s' (expected 'x,y,z')", val);
					return CLI_BAD_ARGS~;
				}
				opts.preview_opts.has_cam_target = true;
			case "--ortho":
				opts.preview_opts.has_proj_override = true;
				opts.preview_opts.cam_perspective = false;
			case "--persp":
				opts.preview_opts.has_proj_override = true;
				opts.preview_opts.cam_perspective = true;
			case "--fov":
				String val = take_flag_value(sub_args, &i, "--fov", err_out)!;
				opts.preview_opts.cam_fov_deg = parse_float_opt(
					val, "fov", 0.0f, 180.0f, "degrees in (0, 180)",
					exclusive_min: true, exclusive_max: true, err_out: err_out
				)!;
			case "--focus":
				String val = take_flag_value(sub_args, &i, "--focus", err_out)!;
				if (val.len == 0)
				{
					cli_error(err_out, "error: focus target cannot be empty");
					return CLI_BAD_ARGS~;
				}
				opts.preview_opts.focus = val;
			case "--width":
				String val = take_flag_value(sub_args, &i, "--width", err_out)!;
				opts.preview_opts.width = (uint)parse_int_opt(val, "width", 1, int::max, "a positive integer", err_out)!;
			case "--height":
				String val = take_flag_value(sub_args, &i, "--height", err_out)!;
				opts.preview_opts.height = (uint)parse_int_opt(val, "height", 1, int::max, "a positive integer", err_out)!;
			case "--wireframe":
				opts.preview_opts.wireframe = true;
			case "--skeleton":
				opts.preview_opts.show_skeleton = true;
			case "--merge":
				opts.merge = true;
			case "--cull-hidden":
				opts.cull_hidden = true;
			case "--quantize":
				opts.quantize = true;
			case "--batch-flat":
				opts.batch_flat = true;
			case "--inline-refs":
				opts.inline_refs = true;
			case "--atlas":
				opts.single_atlas = true;
			case "--lods":
				String val = take_flag_value(sub_args, &i, "--lods", err_out)!;
				opts.lods = (uint)parse_int_opt(
					val, "lods", 1, (int)tex::MAX_LOD_LEVELS,
					string::tformat("an integer in 1..%d", tex::MAX_LOD_LEVELS),
					err_out
				)!;
			case "--lod-ratio":
				String val = take_flag_value(sub_args, &i, "--lod-ratio", err_out)!;
				opts.lod_ratio = parse_double_opt(
					val, "lod-ratio", tex::MIN_LOD_RATIO, tex::MAX_LOD_RATIO,
					string::tformat("a number in %.2f..%.2f", tex::MIN_LOD_RATIO, tex::MAX_LOD_RATIO),
					err_out: err_out
				)!;
			case "--part":
				opts.part_name = take_flag_value(sub_args, &i, "--part", err_out)!;
			case "--print":
				String val = take_flag_value(sub_args, &i, "--print", err_out)!;
				if (val.len == 0)
				{
					cli_error(err_out, "error: --print EXPR cannot be empty");
					return CLI_BAD_ARGS~;
				}
				opts.print_exprs.push(val);
			case "--bake":
				if (i + 1 < sub_args.len
					&& !is_cli_flag_token(sub_args[i + 1])
					&& !(opts.input_path.len == 0 && sub_args[i + 1].ends_with(".kiln")))
				{
					String val = take_flag_value(sub_args, &i, "--bake", err_out)!;
					opts.bake_res = (uint)parse_int_opt(val, "bake resolution", 1, int::max, "a positive integer", err_out)!;
				}
				else if (opts.bake_res == 0)
				{
					// Bare `--bake` defaults to 512 without clobbering an earlier `--res`.
					opts.bake_res = tex::DEFAULT_BAKE_RES;
				}
			case "--res":
				String val = take_flag_value(sub_args, &i, arg, err_out)!;
				opts.bake_res = (uint)parse_int_opt(val, "bake resolution", 1, int::max, "a positive integer", err_out)!;
			case "--bake-flat":
				opts.bake_flat = true;
			case "--material":
				String val = take_flag_value(sub_args, &i, "--material", err_out)!;
				if (val.len == 0)
				{
					cli_error(err_out, "error: --material NAME cannot be empty");
					return CLI_BAD_ARGS~;
				}
				opts.bake_materials.push(val);
			case "--ao-samples":
				String val = take_flag_value(sub_args, &i, "--ao-samples", err_out)!;
				opts.ao_samples = parse_int_opt(val, "ao-samples", 0, int::max, "a non-negative integer", err_out)!;
			case "--ao-in-albedo":
				String val = take_flag_value(sub_args, &i, "--ao-in-albedo", err_out)!;
				opts.ao_in_albedo = parse_float_opt(val, "ao-in-albedo", 0.0f, 1.0f, "a number in 0..1", err_out: err_out)!;
			case "--edge-width":
				String val = take_flag_value(sub_args, &i, "--edge-width", err_out)!;
				opts.edge_width = parse_float_opt(val, "edge-width", 0.0f, float::max, "a non-negative number", err_out: err_out)!;
			case "--channel":
				opts.channel_str = take_flag_value(sub_args, &i, "--channel", err_out)!;
			case "--maps-dir":
				opts.maps_dir = take_flag_value(sub_args, &i, "--maps-dir", err_out)!;
			case "--preset":
				preset_name = take_flag_value(sub_args, &i, "--preset", err_out)!;
			case "--collider":
				collider_str = take_flag_value(sub_args, &i, "--collider", err_out)!;
			case "--textures":
				textures_str = take_flag_value(sub_args, &i, "--textures", err_out)!;
				opts.textures_explicit = true;
			case "--ktx-quality":
				String val = take_flag_value(sub_args, &i, "--ktx-quality", err_out)!;
				opts.ktx_quality = parse_int_opt(val, "ktx-quality", 1, 100, "an integer in 1..100", err_out)!;
			default:
				if (arg.starts_with("-"))
				{
					cli_error(err_out, "error: unknown option for %s: '%s'", cmd, arg);
					return CLI_BAD_ARGS~;
				}
				if (opts.input_path.len == 0)
				{
					opts.input_path = arg;
				}
				else
				{
					cli_error(err_out, "error: unexpected extra argument '%s'", arg);
					return CLI_BAD_ARGS~;
				}
		}
	}

	if (opts.input_path.len == 0)
	{
		cli_error(err_out, "error: %s requires a <file.kiln> path", cmd);
		return CLI_BAD_ARGS~;
	}
	if (mode == EXPORT && opts.out_path.len == 0)
	{
		cli_error(err_out, "error: export requires -o, --out <out.glb>");
		return CLI_BAD_ARGS~;
	}
	if (mode == BAKE && opts.out_path.len == 0 && opts.previews.len() == 0 && opts.maps_dir.len == 0)
	{
		cli_error(err_out, "error: bake requires at least one of -o, --out <out.glb>, --preview <[view:]out.png>, or --maps-dir <dir>");
		return CLI_BAD_ARGS~;
	}

	if (!has_explicit_view && (opts.preview_opts.has_cam_yaw || opts.preview_opts.has_cam_pitch || opts.preview_opts.has_cam_pos || opts.camera_name.len > 0))
	{
		view_str = "iso";
	}

	PreviewView? view = preview::parse_view(view_str);
	if (catch view)
	{
		cli_error(err_out, "error: invalid view '%s' (expected quad, iso, front, back, right, left, top, ring, or strip)", view_str);
		return CLI_BAD_ARGS~;
	}
	foreach (&spec : opts.previews)
	{
		if (!spec.has_explicit_view) spec.view = view;
	}

	PreviewChannel? channel = preview::parse_channel(opts.channel_str);
	if (catch channel)
	{
		cli_error(err_out, "error: invalid channel '%s' (expected shaded, clay, albedo, normal, roughness, metallic, ao, uv, sheen, clearcoat, anisotropy, specular, transmission, thickness, weights, or vcolor)", opts.channel_str);
		return CLI_BAD_ARGS~;
	}
	opts.preview_opts.channel = channel;

	mesh::ColliderMode? collider_mode = mesh::parse_collider_mode(collider_str);
	if (catch collider_mode)
	{
		cli_error(err_out, "error: invalid collider '%s' (expected none, box, sphere, capsule, convex, quickhull, or mesh)", collider_str);
		return CLI_BAD_ARGS~;
	}
	opts.collider_mode = collider_mode;

	glb::TextureFormat? tex_format = glb::parse_texture_format(textures_str);
	if (catch tex_format)
	{
		cli_error(err_out, "error: invalid textures format '%s' (expected png, ktx2, uastc, or etc1s)", textures_str);
		return CLI_BAD_ARGS~;
	}
	opts.tex_format = tex_format;

	if (preset_name.len > 0)
	{
		tex::PresetKind? pk = tex::parse_preset(preset_name);
		if (catch pk)
		{
			cli_error(err_out, "error: unknown preset '%s' (run `kiln presets` to list available presets)", preset_name);
			return CLI_BAD_ARGS~;
		}
		opts.override_prog = tex::tex_program_from_preset(tex::default_preset_params(pk), opts.allocator);
		opts.has_override = true;
	}

	return RUN;
}

struct CliPreparedTextures @local
{
	tex::BakedScene baked;
	bool has_baked;
}

fn void CliPreparedTextures.free(&self)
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

fn void report_bake_error(mesh::Scene* scene, ScriptCmdOpts* opts, fault err) @local
{
	if (err == tex::BAKE_MATERIAL_NOT_FOUND)
	{
		foreach (mname : opts.bake_materials)
		{
			if (!scene.mat_map.has_key(mname))
			{
				io::eprintfn("error: failed to bake '%s': material '%s' not found in scene", opts.input_path, mname);
				return;
			}
		}
	}
	io::eprintfn("error: failed to bake '%s': %s", opts.input_path, err);
}

fn CliPreparedTextures? prepare_scene_textures(
	lang::Evaluator* ev,
	ScriptCmdOpts* opts,
	ScriptCmdMode mode
) @local
{
	bool need_bake = (mode == BAKE)
		|| (opts.bake_res > 0)
		|| opts.single_atlas
		|| (opts.maps_dir.len > 0)
		|| opts.has_override
		|| (opts.bake_materials.len() > 0)
		|| ev.scene.has_bake_sources()
		|| (opts.previews.len() > 0 && opts.preview_opts.channel != SHADED && opts.preview_opts.channel != CLAY && opts.preview_opts.channel != WEIGHTS && opts.preview_opts.channel != VCOLOR);

	if (need_bake)
	{
		uint eff_res = opts.bake_res > 0
			? opts.bake_res
			: ((mode == BAKE || opts.single_atlas || ev.scene.has_bake_sources()) ? tex::DEFAULT_BAKE_RES : 256);
		uint actual_res = math::clamp(eff_res, tex::MIN_BAKE_RES, tex::MAX_BAKE_RES);
		if (opts.bake_materials.len() > 0
			&& opts.out_path.len == 0
			&& opts.previews.len() == 0
			&& opts.maps_dir.len > 0)
		{
			tex::BakedScene? s_res = tex::bake_materials_standalone(
				&ev.scene,
				&ev.tex_programs,
				opts.bake_materials.array_view(),
				actual_res,
				{ .ao_in_albedo = opts.ao_in_albedo },
				mem
			);
			if (catch err = s_res)
			{
				report_bake_error(&ev.scene, opts, err);
				return err~;
			}
			return { .baked = s_res, .has_baked = true };
		}

		tex::SceneBakeOptions bake_opts = {
			.bake = {
				.res = actual_res,
				.ao_samples = opts.ao_samples > 0 ? (uint)opts.ao_samples : 0,
				.disable_ao = (opts.ao_samples == 0),
				.edge_width = opts.edge_width,
			},
			.synth = {
				.ao_in_albedo = opts.ao_in_albedo,
			},
			.part_name = opts.part_name,
			.merge_all = opts.merge,
			.skip_flat_materials = !opts.bake_flat,
			.bake_materials = opts.bake_materials.array_view(),
			.override_shader = opts.has_override ? &opts.override_prog : null,
			.cull_hidden = opts.cull_hidden,
			.single_atlas = opts.single_atlas,
			.lods = opts.lods,
			.lod_ratio = opts.lod_ratio,
		};
		tex::BakedScene? b_res = tex::bake_scene(&ev.scene, &ev.tex_programs, bake_opts, &ev.bake_cache, mem);
		if (catch err = b_res)
		{
			report_bake_error(&ev.scene, opts, err);
			return err~;
		}
		return { .baked = b_res, .has_baked = true };
	}

	if (tex::scene_has_direct_textures(&ev.scene, &ev.tex_programs, opts.part_name))
	{
		tex::SceneBakeOptions direct_opts = {
			.part_name = opts.part_name,
			.merge_all = opts.merge,
			.cull_hidden = opts.cull_hidden,
			.lods = opts.lods,
			.lod_ratio = opts.lod_ratio,
		};
		tex::BakedScene? d_res = tex::build_direct_scene(&ev.scene, &ev.tex_programs, direct_opts, mem);
		if (catch err = d_res)
		{
			io::eprintfn("error: failed to prepare direct textures for '%s': %s", opts.input_path, err);
			return err~;
		}
		return { .baked = d_res, .has_baked = true };
	}

	return {};
}

fn bool export_and_report_glb(
	mesh::Scene* scene,
	ScriptCmdOpts* opts,
	tex::BakedScene* baked,
	bool atomic = false
) @local => @pool()
{
	List {String} export_warnings;
	export_warnings.init(mem);
	defer
	{
		foreach (w : export_warnings) alloc::free(mem, w);
		export_warnings.free();
	}

	String target_path = atomic ? string::tformat("%s.tmp", opts.out_path) : opts.out_path;
	GlbExportStats? stats = glb::export_glb(
		scene,
		target_path,
		{
			.part_name = opts.part_name,
			.merge_all = opts.merge,
			.baked = baked,
			.collider_mode = opts.collider_mode,
			.texture_format = opts.tex_format,
			.ktx_quality = opts.ktx_quality,
			.cull_hidden = opts.cull_hidden,
			.quantize = opts.quantize,
			.lods = opts.lods,
			.lod_ratio = opts.lod_ratio,
			.disable_ktx_passthrough = (opts.textures_explicit && opts.tex_format == PNG),
			.batch_flat = opts.batch_flat,
			.inline_external_refs = opts.inline_refs,
			.warnings_out = &export_warnings,
		}
	);
	if (catch err = stats)
	{
		if (atomic) (void)file::delete(target_path);
		if (err == glb::EXPORT_WRITE_FAILED)
		{
			io::eprintfn(
				"error: failed to export '%s': could not create parent directory or write file (%s)",
				opts.out_path,
				err
			);
		}
		else
		{
			io::eprintfn("error: failed to export '%s': %s", opts.out_path, err);
		}
		return false;
	}
	if (atomic)
	{
		if (libc::rename(target_path.zstr_tcopy(), opts.out_path.zstr_tcopy()) != 0)
		{
			(void)file::delete(target_path);
			io::eprintfn("error: failed to move '%s' to '%s'", target_path, opts.out_path);
			return false;
		}
	}
	foreach (w : export_warnings)
	{
		io::eprintfn("warning: %s", w);
	}
	DString msg;
	msg.tinit(128);
	msg.appendf(
		"exported %s (%d nodes, %d meshes, %d tris",
		opts.out_path,
		stats.nodes,
		stats.meshes,
		stats.triangles
	);
	if (stats.instances > 0) msg.appendf(", %d instances", stats.instances);
	if (stats.colliders > 0) msg.appendf(", %d colliders", stats.colliders);
	if (stats.lights > 0) msg.appendf(", %d lights", stats.lights);
	if (stats.cameras > 0) msg.appendf(", %d cameras", stats.cameras);
	if (stats.sockets > 0) msg.appendf(", %d sockets", stats.sockets);
	msg.appendf(", %d bytes)", stats.bytes);
	io::printn(msg.str_view());
	return true;
}

fn bool render_cli_previews(
	mesh::Scene* scene,
	ScriptCmdOpts* opts,
	preview::PreviewOptions* base_preview_opts,
	tex::BakedScene* baked,
	tex::TexImage* ref_img
) @local
{
	mesh::Scene preview_culled;
	mesh::Scene* preview_scene = scene;
	bool has_preview_culled = false;
	defer if (has_preview_culled) preview_culled.free();

	if (opts.cull_hidden && baked == null)
	{
		preview_culled = scene.clone(mem);
		has_preview_culled = true;
		foreach (i, &p : preview_culled.parts)
		{
			if (p.hidden || p.mesh.faces.len() == 0) continue;
			(void)mesh::cull_scene_part_contacts(scene, i, &p.mesh);
		}
		preview_scene = &preview_culled;
	}

	if (base_preview_opts.anim_clip.len > 0)
	{
		if (catch preview_scene.find_animation(base_preview_opts.anim_clip))
		{
			DString avail;
			avail.tinit(64);
			foreach (ci, &c : preview_scene.animations)
			{
				if (ci > 0) avail.append_string(", ");
				avail.append_string(c.name);
			}
			if (preview_scene.animations.len() > 0)
			{
				io::eprintfn(
					"error: unknown animation clip '%s' (available: %s)",
					base_preview_opts.anim_clip,
					avail.str_view()
				);
			}
			else
			{
				io::eprintfn(
					"error: unknown animation clip '%s' (scene has no animations)",
					base_preview_opts.anim_clip
				);
			}
			return false;
		}
	}

	foreach (spec : opts.previews)
	{
		preview::RefComparisonReport ref_report;
		preview::PreviewOptions render_opts = *base_preview_opts;
		render_opts.view = spec.view;
		render_opts.part_name = opts.part_name;
		render_opts.baked = baked;
		if (ref_img != null)
		{
			render_opts.ref_rgba = ref_img.rgba;
			render_opts.ref_width = ref_img.width;
			render_opts.ref_height = ref_img.height;
			render_opts.ref_report_out = &ref_report;
		}

		if (catch err = preview::render_scene_to_file(preview_scene, spec.path, render_opts))
		{
			io::eprintfn("error: failed to render preview '%s': %s", spec.path, err);
			return false;
		}
		io::printfn("rendered preview %s (%s, %s)", spec.path, spec.view.label, opts.channel_str);
		if (ref_img != null)
		{
			String rep_str = preview::format_ref_report(&ref_report, mem);
			defer alloc::free(mem, rep_str);
			io::printn(rep_str);
		}
	}
	return true;
}

fn void count_visible_rig_in_group(mesh::SceneGroup* grp, sz* lights, sz* cameras, sz* sockets) @local
{
	if (grp == null) return;
	foreach (&c : grp.children)
	{
		switch (c.kind)
		{
			case LIGHT:
				if (c.light != null) (*lights)++;
			case CAMERA:
				if (c.camera != null) (*cameras)++;
			case SOCKET:
				if (c.socket != null) (*sockets)++;
			case GROUP:
				if (c.group != null) count_visible_rig_in_group(c.group, lights, cameras, sockets);
			case MESH:
			case INSTANCES:
				break;
		}
	}
}

fn bool execute_script_once(
	lang::Evaluator* ev,
	ScriptCmdOpts* opts,
	ScriptCmdMode mode,
	tex::TexImage* ref_img,
	bool atomic_out,
	bool* eval_ok_out = null
) @local
{
	if (!eval_file_into(ev, opts.input_path))
	{
		if (eval_ok_out != null) *eval_ok_out = false;
		return false;
	}
	if (eval_ok_out != null) *eval_ok_out = true;

	if (opts.part_name.len > 0 && !ev.scene.has_item(opts.part_name))
	{
		io::eprintfn("error: part, group, or instance set '%s' not found in scene", opts.part_name);
		return false;
	}

	preview::PreviewOptions run_preview_opts = opts.preview_opts;
	if (opts.camera_name.len > 0)
	{
		@pool()
		{
			DString cam_err;
			cam_err.tinit(128);
			if (catch server::apply_scene_camera(&ev.scene, opts.camera_name, &run_preview_opts, &cam_err))
			{
				io::eprintfn("error: %s", cam_err.str_view());
				return false;
			}
		};
	}

	CliPreparedTextures? prep = prepare_scene_textures(ev, opts, mode);
	if (catch prep) return false;
	defer prep.free();

	tex::BakedScene* baked_ptr = prep.has_baked ? &prep.baked : null;

	if (opts.out_path.len > 0)
	{
		if (!export_and_report_glb(&ev.scene, opts, baked_ptr, atomic: atomic_out)) return false;
	}

	if (opts.maps_dir.len > 0 && prep.has_baked)
	{
		tex::MapWriteOptions write_opts = {
			.format = map_write_format_from_glb(opts.tex_format),
			.ktx_quality = opts.ktx_quality,
			.disable_ktx_passthrough = (opts.textures_explicit && opts.tex_format == PNG),
		};
		if (catch err = tex::write_baked_scene_maps(&prep.baked, opts.maps_dir, &ev.scene, write_opts))
		{
			io::eprintfn("error: failed to write PBR maps to '%s': %s", opts.maps_dir, err);
			return false;
		}
		io::printfn("wrote PBR maps to %s", opts.maps_dir);
	}

	if (opts.previews.len() > 0)
	{
		if (!render_cli_previews(&ev.scene, opts, &run_preview_opts, baked_ptr, ref_img)) return false;
	}

	if (opts.print_exprs.len() > 0)
	{
		foreach (expr : opts.print_exprs)
		{
			String? printed = ev.eval_expr_to_string(expr, mem);
			if (catch printed)
			{
				io::eprintfn("error: --print '%s': %s", expr, ev.err_buf.str_view());
				return false;
			}
			defer alloc::free(mem, printed);
			io::printn(printed);
		}
	}

	if (opts.out_path.len == 0 && opts.previews.len() == 0 && opts.maps_dir.len == 0 && opts.print_exprs.len() == 0)
	{
		sz visible = 0;
		foreach (&p : ev.scene.parts)
		{
			if (!p.hidden) visible++;
		}
		sz visible_groups = 0;
		sz visible_lights = 0;
		sz visible_cameras = 0;
		sz visible_sockets = 0;
		foreach (&g : ev.scene.groups)
		{
			if (g.hidden) continue;
			visible_groups++;
			count_visible_rig_in_group(&g.group, &visible_lights, &visible_cameras, &visible_sockets);
		}
		foreach (&nl : ev.scene.lights) if (!nl.hidden) visible_lights++;
		foreach (&nc : ev.scene.cameras) if (!nc.hidden) visible_cameras++;
		foreach (&ns : ev.scene.sockets) if (!ns.hidden) visible_sockets++;
		sz visible_instances = 0;
		foreach (&ni : ev.scene.instances)
		{
			if (!ni.hidden) visible_instances++;
		}
		@pool()
		{
			DString msg;
			msg.tinit(128);
			msg.appendf("ok: %s (%d visible parts", opts.input_path, visible);
			if (visible_groups > 0) msg.appendf(", %d visible groups", visible_groups);
			if (visible_instances > 0) msg.appendf(", %d visible instance sets", visible_instances);
			if (visible_lights > 0) msg.appendf(", %d lights", visible_lights);
			if (visible_cameras > 0) msg.appendf(", %d cameras", visible_cameras);
			if (visible_sockets > 0) msg.appendf(", %d sockets", visible_sockets);
			msg.appendf(", %d materials)", ev.scene.materials.len());
			io::printn(msg.str_view());
		};
	}

	return true;
}

struct WatchEntry @local
{
	String path; // owned by `WatchState.allocator`
	Time mtime;
	long size;
	bool exists;
}

struct WatchState @local
{
	Allocator allocator;
	List {WatchEntry} entries;
}

fn void WatchState.init(&self, Allocator allocator)
{
	self.allocator = allocator;
	self.entries.init(allocator);
}

fn void WatchState.free(&self)
{
	foreach (&e : self.entries) alloc::free(self.allocator, e.path);
	self.entries.free();
}

fn WatchEntry stat_watch_path(String path) @local
{
	Time? mtime = file::last_modified(path);
	long? size = file::get_size(path);
	if (catch mtime) return { .path = path, .exists = false };
	if (catch size) return { .path = path, .exists = false };
	return { .path = path, .mtime = mtime, .size = size, .exists = true };
}

fn String canonical_watch_path_t(String p) @local
{
	if (try abs = p.to_absolute_path(tmem)) return (String)abs;
	return p;
}

fn sz? WatchState.find_index(&self, String path)
{
	foreach (i, &e : self.entries)
	{
		if (e.path == path) return i;
	}
	return NOT_FOUND~;
}

fn void WatchState.sync_from_eval(&self, String entry_path, lang::Evaluator* ev, bool replace_imports) => @pool()
{
	List {String} desired;
	desired.tinit(ev.imported_files.len() + 1);
	String entry_abs = canonical_watch_path_t(entry_path);
	desired.push(entry_abs);
	foreach (imp : ev.imported_files)
	{
		String imp_abs = canonical_watch_path_t(imp);
		if (!desired.contains(imp_abs)) desired.push(imp_abs);
	}

	if (!replace_imports)
	{
		foreach (p : desired)
		{
			if (@ok(self.find_index(p))) continue;
			WatchEntry st = stat_watch_path(p);
			st.path = p.copy(self.allocator);
			self.entries.push(st);
		}
		return;
	}

	List {WatchEntry} next;
	next.init(self.allocator, desired.len());
	bool[] kept = alloc::new_array(tmem, bool, self.entries.len());
	foreach (p : desired)
	{
		if (try idx = self.find_index(p))
		{
			next.push(self.entries[idx]);
			kept[idx] = true;
		}
		else
		{
			WatchEntry st = stat_watch_path(p);
			st.path = p.copy(self.allocator);
			next.push(st);
		}
	}
	foreach (i, &e : self.entries)
	{
		if (!kept[i]) alloc::free(self.allocator, e.path);
	}
	self.entries.free();
	self.entries = next;
}

fn bool WatchState.poll_and_snapshot_changes(&self)
{
	bool changed = false;
	foreach (&e : self.entries)
	{
		WatchEntry cur = stat_watch_path(e.path);
		if (cur.exists != e.exists || cur.mtime != e.mtime || cur.size != e.size)
		{
			changed = true;
			e.exists = cur.exists;
			e.mtime = cur.mtime;
			e.size = cur.size;
		}
	}
	return changed;
}

fn int run_script_watch(
	ScriptCmdOpts* opts,
	ScriptCmdMode mode,
	tex::TexImage* ref_img,
	String argv0
) @local
{
	WatchState watch;
	watch.init(mem);
	defer watch.free();

	{
		lang::Evaluator ev;
		init_evaluator_with_exe_fallback(&ev, argv0);
		defer ev.free();

		bool eval_ok = false;
		(void)execute_script_once(&ev, opts, mode, ref_img, atomic_out: true, eval_ok_out: &eval_ok);
		watch.sync_from_eval(opts.input_path, &ev, replace_imports: eval_ok);
	}

	io::printfn("Watching %d file(s) (interval %dms)... Ctrl+C to stop", watch.entries.len(), opts.watch_ms);
	(void)io::stdout().flush();

	while (true)
	{
		(void)thread::sleep_ms((long)opts.watch_ms);
		if (!watch.poll_and_snapshot_changes()) continue;

		Clock t0 = clock::now();
		lang::Evaluator ev;
		init_evaluator_with_exe_fallback(&ev, argv0);
		bool eval_ok = false;
		bool build_ok = execute_script_once(&ev, opts, mode, ref_img, atomic_out: true, eval_ok_out: &eval_ok);
		watch.sync_from_eval(opts.input_path, &ev, replace_imports: eval_ok);
		ev.free();

		long elapsed_ms = t0.to_now().to_ms();
		if (build_ok)
		{
			io::printfn("rebuilt in %d ms", elapsed_ms);
		}
		else
		{
			io::eprintfn("rebuild failed after %d ms (watching %d file(s))", elapsed_ms, watch.entries.len());
		}
		(void)io::stdout().flush();
	}
}

fn int run_script_cmd(String cmd, String[] sub_args, ScriptCmdMode mode, String argv0 = "") @local
{
	ScriptCmdOpts opts;
	opts.init(mode);
	defer opts.free();

	CliAction? action = parse_script_cmd_args(cmd, sub_args, mode, &opts);
	if (catch action) return 1;
	if (action == SHOW_HELP)
	{
		print_usage();
		return 0;
	}

	tex::TexImage ref_img;
	bool has_ref = false;
	defer if (has_ref) ref_img.free();
	if (opts.ref_path.len > 0)
	{
		char[]? raw_ref = file::load(mem, opts.ref_path);
		if (catch err = raw_ref)
		{
			io::eprintfn("error: could not read reference image '%s': %s", opts.ref_path, err);
			return 1;
		}
		defer alloc::free(mem, raw_ref);

		tex::TexImage? dec_ref = tex::decode_tex_image_bytes(raw_ref, 0, mem);
		if (catch err = dec_ref)
		{
			io::eprintfn("error: could not decode reference image '%s': %s", opts.ref_path, err);
			return 1;
		}
		ref_img = dec_ref;
		has_ref = true;
	}

	tex::TexImage* ref_ptr = has_ref ? &ref_img : null;
	if (opts.watch)
	{
		return run_script_watch(&opts, mode, ref_ptr, argv0);
	}

	lang::Evaluator ev;
	init_evaluator_with_exe_fallback(&ev, argv0);
	defer ev.free();

	return execute_script_once(&ev, &opts, mode, ref_ptr, atomic_out: false) ? 0 : 1;
}

fn int run_presets_cmd(String[] sub_args) @local
{
	for (sz i = 0; i < sub_args.len; i++)
	{
		String arg = sub_args[i];
		if (arg == "-h" || arg == "--help")
		{
			print_usage();
			return 0;
		}
		io::eprintfn("error: unexpected argument for presets: '%s'", arg);
		return 1;
	}

	for (int i = 0; i < tex::PresetKind::len; i++)
	{
		tex::PresetKind kind = tex::PresetKind::from_ordinal(i);
		io::printfn("%-18s %s", kind.id(), kind.summary());
	}
	return 0;
}

fn int run_inspect_cmd(String[] sub_args, String argv0 = "") @local
{
	String input_path = "";
	List {String} part_filters;
	part_filters.init(mem);
	defer part_filters.free();
	List {String} match_filters;
	match_filters.init(mem);
	defer match_filters.free();
	bool lint = false;
	bool compact = false;
	bool has_distance = false;
	String dist_a = "";
	String dist_b = "";
	mesh::ContactsMode contacts_mode = ALL;
	mesh::LintSeverity min_severity = INFO;

	for (sz i = 0; i < sub_args.len; i++)
	{
		String arg = sub_args[i];
		if (arg == "-h" || arg == "--help")
		{
			print_usage();
			return 0;
		}
		if (arg == "--part")
		{
			String? val = take_flag_value(sub_args, &i, "--part");
			if (catch val) return 1;
			part_filters.push(val);
		}
		else if (arg == "--match")
		{
			String? val = take_flag_value(sub_args, &i, "--match");
			if (catch val) return 1;
			match_filters.push(val);
		}
		else if (arg == "--severity" || arg.starts_with("--severity="))
		{
			String raw_sev = "";
			if (arg == "--severity")
			{
				String? val = take_flag_value(sub_args, &i, "--severity");
				if (catch val) return 1;
				raw_sev = val;
			}
			else
			{
				String prefix = "--severity=";
				raw_sev = arg.len > prefix.len ? arg[prefix.len..] : "";
			}
			mesh::LintSeverity? parsed_sev = mesh::parse_lint_severity(raw_sev);
			if (catch parsed_sev)
			{
				io::eprintfn("error: invalid severity '%s' (expected info, warning, or error)", raw_sev);
				return 1;
			}
			min_severity = parsed_sev;
			lint = true;
		}
		else if (arg == "--compact" || arg == "--summary")
		{
			compact = true;
		}
		else if (arg == "--distance")
		{
			String? va = take_flag_value(sub_args, &i, "--distance");
			if (catch va) return 1;
			String? vb = take_flag_value(sub_args, &i, "--distance");
			if (catch vb) return 1;
			dist_a = va;
			dist_b = vb;
			has_distance = true;
		}
		else if (arg == "--lint")
		{
			lint = true;
		}
		else if (arg == "--json")
		{
			compact = false;
		}
		else if (arg == "--contacts" || arg.starts_with("--contacts="))
		{
			String raw_mode = "";
			if (arg == "--contacts")
			{
				String? val = take_flag_value(sub_args, &i, "--contacts");
				if (catch val) return 1;
				raw_mode = val;
			}
			else
			{
				String prefix = "--contacts=";
				raw_mode = arg.len > prefix.len ? arg[prefix.len..] : "";
			}
			mesh::ContactsMode? parsed = mesh::parse_contacts_mode(raw_mode);
			if (catch parsed)
			{
				io::eprintfn("error: invalid contacts '%s' (expected all, cross-group, or summary)", raw_mode);
				return 1;
			}
			contacts_mode = parsed;
			lint = true;
		}
		else if (arg.starts_with("-"))
		{
			io::eprintfn("error: unknown option for inspect: '%s'", arg);
			return 1;
		}
		else if (input_path.len == 0)
		{
			input_path = arg;
		}
		else
		{
			io::eprintfn("error: unexpected extra argument '%s'", arg);
			return 1;
		}
	}

	if (input_path.len == 0)
	{
		io::eprintfn("error: inspect requires a <file.kiln> path");
		return 1;
	}

	lang::Evaluator ev;
	init_evaluator_with_exe_fallback(&ev, argv0);
	defer ev.free();

	if (!eval_file_into(&ev, input_path)) return 1;

	if (has_distance)
	{
		mesh::MeshDistanceReport? dist_rep = mesh::measure_scene_pair_distance(&ev.scene, dist_a, dist_b);
		if (catch dist_rep)
		{
			io::eprintfn("error: could not measure distance between '%s' and '%s' (check both names exist with geometry)", dist_a, dist_b);
			return 1;
		}
		String out = server::format_distance_report(dist_a, dist_b, &dist_rep, compact, mem);
		defer alloc::free(mem, out);
		io::printn(out);
		return 0;
	}

	foreach (p : part_filters)
	{
		if (!ev.scene.has_item(p) && !@ok(ev.scene.find_node_by_path(p)))
		{
			io::eprintfn("error: part, group, or instance set '%s' not found in scene", p);
			return 1;
		}
	}

	server::InspectFilter filter = {
		.parts = part_filters.array_view(),
		.match_substrs = match_filters.array_view(),
		.min_severity = min_severity,
	};
	String report = compact
		? server::format_inspect_compact(&ev.scene, filter, lint, mem, &ev.tex_programs, contacts_mode)
		: server::format_inspect_json_filtered(&ev.scene, filter, lint, mem, &ev.tex_programs, contacts_mode);
	defer alloc::free(mem, report);
	io::printn(report);
	return 0;
}

fn int run_measure_cmd(String[] sub_args) @local
{
	String front_path = "";
	String side_path = "";
	double height_m = 1.60;

	for (sz i = 0; i < sub_args.len; i++)
	{
		String arg = sub_args[i];
		if (arg == "-h" || arg == "--help")
		{
			print_usage();
			return 0;
		}
		if (arg == "--height")
		{
			String? val = take_flag_value(sub_args, &i, "--height");
			if (catch val) return 1;
			double? parsed = parse_double_opt(val, "height", 0.1, 20.0, "meters in (0.1, 20.0]", exclusive_min: true);
			if (catch parsed) return 1;
			height_m = parsed;
		}
		else if (arg.starts_with("-"))
		{
			io::eprintfn("error: unknown option for measure: '%s'", arg);
			return 1;
		}
		else if (front_path.len == 0)
		{
			front_path = arg;
		}
		else if (side_path.len == 0)
		{
			side_path = arg;
		}
		else
		{
			io::eprintfn("error: unexpected extra argument '%s'", arg);
			return 1;
		}
	}

	if (front_path.len == 0)
	{
		io::eprintfn("error: measure requires <front.png> [side.png] [--height M]");
		return 1;
	}

	mesh::TurnaroundAnalysis? analysis = mesh::analyze_turnaround_files(front_path, side_path, height_m);
	if (catch err = analysis)
	{
		if (err == mesh::TURNAROUND_EMPTY_MASK)
		{
			io::eprintfn("error: turnaround foreground mask is empty in '%s'", front_path);
		}
		else if (side_path.len > 0)
		{
			io::eprintfn("error: failed to analyze turnaround images '%s' / '%s': %s", front_path, side_path, err);
		}
		else
		{
			io::eprintfn("error: failed to analyze turnaround image '%s': %s", front_path, err);
		}
		return 1;
	}

	String report = mesh::format_turnaround_report(&analysis, mem);
	defer alloc::free(mem, report);
	io::print(report);
	return 0;
}

fn int run_patch_anims_cmd(String[] sub_args, String argv0 = "") @local
{
	String script_path = "";
	String target_path = "";
	String out_path = "";
	String skel_name = "";

	for (sz i = 0; i < sub_args.len; i++)
	{
		String arg = sub_args[i];
		if (arg == "-h" || arg == "--help")
		{
			print_usage();
			return 0;
		}
		if (arg == "--target")
		{
			String? val = take_flag_value(sub_args, &i, "--target");
			if (catch val) return 1;
			target_path = val;
			continue;
		}
		if (arg == "-o" || arg == "--out")
		{
			String? val = take_flag_value(sub_args, &i, arg);
			if (catch val) return 1;
			out_path = val;
			continue;
		}
		if (arg == "--skeleton")
		{
			String? val = take_flag_value(sub_args, &i, "--skeleton");
			if (catch val) return 1;
			skel_name = val;
			continue;
		}
		if (is_cli_flag_token(arg))
		{
			io::eprintfn("error: unknown option for patch-anims: '%s'", arg);
			return 1;
		}
		if (script_path.len == 0)
		{
			script_path = arg;
			continue;
		}
		io::eprintfn("error: unexpected extra argument for patch-anims: '%s'", arg);
		return 1;
	}

	if (script_path.len == 0 || target_path.len == 0)
	{
		io::eprintfn("error: patch-anims requires <file.kiln> --target <target.glb> [-o <out.glb>] [--skeleton <name>]");
		return 1;
	}
	if (out_path.len == 0) out_path = target_path;

	lang::Evaluator ev;
	init_evaluator_with_exe_fallback(&ev, argv0);
	defer ev.free();

	if (!eval_file_into(&ev, script_path)) return 1;

	glb::GlbPatchAnimsStats? stats = glb::patch_glb_animations(&ev.scene, target_path, out_path, mem, skel_name);
	if (catch err = stats)
	{
		io::eprintfn("error: patch-anims failed on '%s': %s", target_path, err);
		return 1;
	}
	io::printfn(
		"patched %s: %d clips, %d/%d joints, %d channels (%d bytes)",
		out_path,
		stats.clips_patched,
		stats.joints_matched,
		stats.total_joints,
		stats.channels_written,
		stats.bytes_written
	);
	return 0;
}

fn int run_spec_cmd(String[] sub_args) @local
{
	String topic = "";
	bool topic_set = false;

	for (sz i = 0; i < sub_args.len; i++)
	{
		String arg = sub_args[i];
		if (arg == "-h" || arg == "--help")
		{
			print_usage();
			return 0;
		}
		if (arg == "--topic")
		{
			String? val = take_flag_value(sub_args, &i, "--topic");
			if (catch val) return 1;
			topic = val;
			topic_set = true;
		}
		else if (arg.starts_with("-"))
		{
			io::eprintfn("error: unknown option for spec: '%s'", arg);
			return 1;
		}
		else if (!topic_set)
		{
			topic = arg;
			topic_set = true;
		}
		else
		{
			io::eprintfn("error: unexpected extra argument '%s'", arg);
			return 1;
		}
	}

	if (!lang::is_known_spec_topic(topic))
	{
		io::eprintfn("error: %s", lang::get_spec(topic));
		return 1;
	}

	io::printn(lang::get_spec(topic));
	return 0;
}

<*
 CLI entry point for `kiln`.

 @param [in] args : "Process command-line arguments"

 @return "Exit code (`0` on success, non-zero on error)"
*>
fn int main(String[] args)
{
	if (args.len < 2)
	{
		print_usage();
		return 0;
	}

	String argv0 = args[0];
	String cmd = args[1];
	String[] rest = args.len > 2 ? args[2..] : {};

	switch (cmd)
	{
		case "-h":
		case "--help":
		case "help":
			print_usage();
			return 0;
		case "-V":
		case "--version":
		case "version":
			io::printfn("kiln %s", server::KILN_VERSION);
			return 0;
		case "--mcp":
			return run_mcp_stdio(rest, argv0);
		case "--mcp-http":
			return run_mcp_http(rest, argv0);
		case "eval":
			return run_script_cmd("eval", rest, EVAL, argv0);
		case "build":
			return run_script_cmd("build", rest, EVAL, argv0);
		case "export":
			return run_script_cmd("export", rest, EXPORT, argv0);
		case "bake":
			return run_script_cmd("bake", rest, BAKE, argv0);
		case "presets":
			return run_presets_cmd(rest);
		case "inspect":
			return run_inspect_cmd(rest, argv0);
		case "measure":
			return run_measure_cmd(rest);
		case "patch-anims":
			return run_patch_anims_cmd(rest, argv0);
		case "spec":
			return run_spec_cmd(rest);
		case "update":
			return update::run_update_cmd(rest, argv0);
		default:
			io::eprintfn("error: unknown command '%s' (run `kiln --help` for usage)", cmd);
			return 1;
	}
}
