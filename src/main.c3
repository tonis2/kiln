<*
 Command-line interface and MCP entry point for `kiln`.
*>
module kiln;

import std::collections::list;
import std::io;
import std::io::file;
import std::io::path;
import std::math;
import kiln::kmath;
import kiln::mesh;
import kiln::tex;
import kiln::glb;
import kiln::preview;
import kiln::lang;
import kiln::server;

const String USAGE_TEXT @private =
`kiln - pure-CPU headless 3D game-asset modeler

Usage:
  kiln --help | -h
  kiln --version | -V
  kiln --mcp [--root DIR]
  kiln --mcp-http <port> [--root DIR]
  kiln eval <file.kiln> [--out out.glb] [--preview [view:]out.png]... [--view VIEW]
            [--time SEC] [--anim-frames N]
            [--cam-yaw DEG] [--cam-pitch DEG] [--cam-zoom K] [--cam-dist M]
            [--cam-pos X,Y,Z] [--cam-target X,Y,Z] [--ortho|--persp] [--fov DEG] [--focus TARGET]
            [--ref ref.png] [--width N] [--height N] [--wireframe] [--merge]
            [--part NAME] [--collider MODE] [--cull-hidden] [--quantize]
            [--batch-flat] [--lods N] [--lod-ratio R] [--bake RES] [--atlas]
            [--ao-samples N] [--ao-in-albedo N] [--edge-width M] [--channel CH]
            [--maps-dir DIR] [--preset NAME] [--textures FMT] [--ktx-quality N]
  kiln build <file.kiln> [same options as eval]
  kiln export <file.kiln> --out <out.glb> [--merge] [--part NAME] [--collider MODE]
              [--cull-hidden] [--quantize] [--batch-flat] [--lods N] [--lod-ratio R]
              [--preview [view:]out.png]... [--view VIEW] [--time SEC] [--anim-frames N]
              [--cam-yaw DEG] [--cam-pitch DEG] [--cam-zoom K] [--cam-dist M]
              [--cam-pos X,Y,Z] [--cam-target X,Y,Z] [--ortho|--persp] [--fov DEG]
              [--focus TARGET] [--ref ref.png] [--width N] [--height N] [--wireframe]
              [--bake RES] [--atlas] [--ao-samples N] [--ao-in-albedo N]
              [--edge-width M] [--channel CH] [--maps-dir DIR] [--preset NAME]
              [--textures FMT] [--ktx-quality N]
  kiln bake <file.kiln> [--out out.glb] [--res 512] [--atlas] [--ao-samples 32]
            [--ao-in-albedo 0.30] [--edge-width M] [--collider MODE] [--cull-hidden]
            [--quantize] [--batch-flat] [--lods N] [--lod-ratio R]
            [--preview [view:]out.png]... [--view VIEW] [--time SEC] [--anim-frames N]
            [--cam-yaw DEG] [--cam-pitch DEG] [--cam-zoom K] [--cam-dist M]
            [--cam-pos X,Y,Z] [--cam-target X,Y,Z] [--ortho|--persp] [--fov DEG]
            [--focus TARGET] [--ref ref.png] [--width N] [--height N] [--wireframe]
            [--channel CH] [--maps-dir DIR] [--merge] [--part NAME] [--preset NAME]
            [--textures FMT] [--ktx-quality N]
  kiln presets
  kiln inspect <file.kiln> [--part NAME] [--lint]
  kiln measure <front.png> [side.png] [--height M]
  kiln spec [--topic core|modeling|booleans|sculpt|selectors|curves|deform|materials|tex_nodes|presets|uv|expressions|mcp]

Views:
  quad (default), iso, front, back, right, left, top, ring (turntable), strip (animation frames) (repeatable --preview [view:]out.png)

Channels:
  shaded (default), clay (matcap), albedo, normal, roughness, metallic, ao, uv,
  sheen, clearcoat, anisotropy, specular, transmission, thickness

Colliders:
  none (default), box, sphere, capsule, convex (quickhull), mesh

Textures:
  png (default), ktx2 (ETC1S color + UASTC normal/ORM), uastc, etc1s`;

fn void print_usage() @private
{
	io::printn(USAGE_TEXT);
}

fn String? take_flag_value(String[] args, sz* idx, String flag) @private
{
	if (*idx + 1 >= args.len)
	{
		io::eprintfn("error: missing value for %s", flag);
		return server::TOOL_BAD_ARGS~;
	}
	(*idx)++;
	return args[*idx];
}

fn int? parse_positive_int(String raw, String label) @private
{
	int? parsed = raw.to_int();
	if (catch parsed)
	{
		io::eprintfn("error: invalid %s '%s' (expected a positive integer)", label, raw);
		return server::TOOL_BAD_ARGS~;
	}
	if (parsed <= 0)
	{
		io::eprintfn("error: invalid %s '%s' (expected a positive integer)", label, raw);
		return server::TOOL_BAD_ARGS~;
	}
	return parsed;
}

fn int? parse_nonneg_int(String raw, String label) @private
{
	int? parsed = raw.to_int();
	if (catch parsed)
	{
		io::eprintfn("error: invalid %s '%s' (expected a non-negative integer)", label, raw);
		return server::TOOL_BAD_ARGS~;
	}
	if (parsed < 0)
	{
		io::eprintfn("error: invalid %s '%s' (expected a non-negative integer)", label, raw);
		return server::TOOL_BAD_ARGS~;
	}
	return parsed;
}

fn float? parse_unit_float(String raw, String label) @private
{
	double? parsed = raw.to_double();
	if (catch parsed)
	{
		io::eprintfn("error: invalid %s '%s' (expected a number in 0..1)", label, raw);
		return server::TOOL_BAD_ARGS~;
	}
	if (!math::is_finite(parsed) || parsed < 0.0 || parsed > 1.0)
	{
		io::eprintfn("error: invalid %s '%s' (expected a number in 0..1)", label, raw);
		return server::TOOL_BAD_ARGS~;
	}
	return (float)parsed;
}

fn float? parse_nonneg_float(String raw, String label) @private
{
	double? parsed = raw.to_double();
	if (catch parsed)
	{
		io::eprintfn("error: invalid %s '%s' (expected a non-negative number)", label, raw);
		return server::TOOL_BAD_ARGS~;
	}
	if (!math::is_finite(parsed) || parsed < 0.0)
	{
		io::eprintfn("error: invalid %s '%s' (expected a non-negative number)", label, raw);
		return server::TOOL_BAD_ARGS~;
	}
	return (float)parsed;
}

fn float? parse_finite_float(String raw, String label) @private
{
	double? parsed = raw.to_double();
	if (catch parsed)
	{
		io::eprintfn("error: invalid %s '%s' (expected a finite number)", label, raw);
		return server::TOOL_BAD_ARGS~;
	}
	if (!math::is_finite(parsed) || !math::is_finite((float)parsed))
	{
		io::eprintfn("error: invalid %s '%s' (expected a finite number)", label, raw);
		return server::TOOL_BAD_ARGS~;
	}
	return (float)parsed;
}

fn double? parse_finite_double(String raw, String label) @private
{
	double? parsed = raw.to_double();
	if (catch parsed)
	{
		io::eprintfn("error: invalid %s '%s' (expected a finite number)", label, raw);
		return server::TOOL_BAD_ARGS~;
	}
	if (!math::is_finite(parsed))
	{
		io::eprintfn("error: invalid %s '%s' (expected a finite number)", label, raw);
		return server::TOOL_BAD_ARGS~;
	}
	return parsed;
}

fn float? parse_positive_float(String raw, String label) @private
{
	double? parsed = raw.to_double();
	if (catch parsed)
	{
		io::eprintfn("error: invalid %s '%s' (expected a positive number)", label, raw);
		return server::TOOL_BAD_ARGS~;
	}
	if (!math::is_finite(parsed) || parsed <= 0.0 || !math::is_finite((float)parsed))
	{
		io::eprintfn("error: invalid %s '%s' (expected a positive number)", label, raw);
		return server::TOOL_BAD_ARGS~;
	}
	return (float)parsed;
}

fn int run_mcp_stdio(String[] sub_args) @private
{
	String root_dir = "";
	for (sz i = 0; i < sub_args.len; i++)
	{
		String arg = sub_args[i];
		if (arg == "-h" || arg == "--help")
		{
			print_usage();
			return 0;
		}
		if (arg == "--root")
		{
			String? val = take_flag_value(sub_args, &i, "--root");
			if (catch val) return 1;
			root_dir = val;
			continue;
		}
		io::eprintfn("error: unknown option for --mcp: '%s'", arg);
		return 1;
	}

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	server::ServerHost host;
	host.init(&ev, root_dir);
	server::serve_stdio(&host);
	return 0;
}

fn int run_mcp_http(String[] sub_args) @private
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

	int? port = parse_positive_int(sub_args[0], "port");
	if (catch port) return 1;
	if (port > 65535)
	{
		io::eprintfn("error: invalid port %d (expected 1..65535)", port);
		return 1;
	}

	String root_dir = "";
	for (sz i = 1; i < sub_args.len; i++)
	{
		String arg = sub_args[i];
		if (arg == "-h" || arg == "--help")
		{
			print_usage();
			return 0;
		}
		if (arg == "--root")
		{
			String? val = take_flag_value(sub_args, &i, "--root");
			if (catch val) return 1;
			root_dir = val;
			continue;
		}
		io::eprintfn("error: unknown option for --mcp-http: '%s'", arg);
		return 1;
	}

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	server::ServerHost host;
	host.init(&ev, root_dir);
	if (catch err = server::serve_http(&host, port))
	{
		io::eprintfn("error: failed to start MCP HTTP server on port %d: %s", port, err);
		return 1;
	}
	return 0;
}

fn bool eval_file_into(lang::Evaluator* ev, String path) @private
{
	char[]? raw = file::load(mem, path);
	if (catch err = raw)
	{
		io::eprintfn("error: could not read '%s': %s", path, err);
		return false;
	}
	defer alloc::free(mem, raw);

	@pool()
	{
		if (try dir = path.path_tdirname())
		{
			ev.set_base_dir(dir);
		}
	};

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

enum ScriptCmdMode : char @private
{
	EVAL,
	EXPORT,
	BAKE,
}

struct PreviewSpec @private
{
	preview::PreviewView view;
	bool has_explicit_view;
	String path;
}

fn PreviewSpec? parse_preview_spec(String raw) @private
{
	if (raw.len == 0)
	{
		io::eprintfn("error: --preview path cannot be empty");
		return server::TOOL_BAD_ARGS~;
	}
	sz colon = 0;
	bool has_colon = false;
	for (sz i = 0; i < raw.len; i++)
	{
		if (raw[i] == ':')
		{
			colon = i;
			has_colon = true;
			break;
		}
	}
	if (has_colon && colon > 0)
	{
		String prefix = raw[0..colon - 1];
		if (try v = preview::parse_view(prefix))
		{
			if (colon + 1 >= raw.len)
			{
				io::eprintfn("error: missing output path after view prefix in --preview '%s'", raw);
				return server::TOOL_BAD_ARGS~;
			}
			return {
				.view = v,
				.has_explicit_view = true,
				.path = raw[colon + 1..],
			};
		}
	}
	return {
		.has_explicit_view = false,
		.path = raw,
	};
}

fn String preview_view_name(preview::PreviewView v) @private
{
	switch (v)
	{
		case QUAD:  return "quad";
		case ISO:   return "iso";
		case FRONT: return "front";
		case BACK:  return "back";
		case RIGHT: return "right";
		case LEFT:  return "left";
		case TOP:   return "top";
		case RING:  return "ring";
		case STRIP: return "strip";
	}
}

fn int run_script_cmd(String cmd, String[] sub_args, ScriptCmdMode mode) @private
{
	String input_path = "";
	String out_path = "";
	String ref_path = "";
	List {PreviewSpec} previews;
	previews.init(mem);
	defer previews.free();
	String view_str = "quad";
	String channel_str = "shaded";
	String collider_str = "none";
	String textures_str = "png";
	String maps_dir = "";
	String preset_name = "";
	String part_name = "";
	uint width = 0;
	uint height = 0;
	uint bake_res = mode == BAKE ? tex::DEFAULT_BAKE_RES : 0;
	uint lods = 0;
	double lod_ratio = 0.0;
	int ao_samples = 32;
	float ao_in_albedo = 0.30f;
	float edge_width = 0.0f;
	int ktx_quality = 90;
	bool wireframe = false;
	bool merge = false;
	bool cull_hidden = false;
	bool quantize = false;
	bool batch_flat = false;
	bool single_atlas = false;
	bool textures_explicit = false;
	bool has_explicit_view = false;
	bool has_cam_yaw = false;
	float cam_yaw_deg = 0.0f;
	bool has_cam_pitch = false;
	float cam_pitch_deg = 0.0f;
	float cam_zoom = 0.0f;
	float cam_dist = 0.0f;
	bool has_cam_pos = false;
	Vec3f cam_pos;
	bool has_cam_target = false;
	Vec3f cam_target;
	bool has_proj_override = false;
	bool cam_perspective = false;
	float cam_fov_deg = 0.0f;
	String focus = "";
	bool has_anim_time = false;
	double anim_time = 0.0;
	uint anim_frames = 8;

	for (sz i = 0; i < sub_args.len; i++)
	{
		String arg = sub_args[i];
		if (arg == "-h" || arg == "--help")
		{
			print_usage();
			return 0;
		}
		if (arg == "--out")
		{
			String? val = take_flag_value(sub_args, &i, "--out");
			if (catch val) return 1;
			out_path = val;
		}
		else if (arg == "--preview")
		{
			String? val = take_flag_value(sub_args, &i, "--preview");
			if (catch val) return 1;
			PreviewSpec? spec = parse_preview_spec(val);
			if (catch spec) return 1;
			previews.push(spec);
		}
		else if (arg == "--ref")
		{
			String? val = take_flag_value(sub_args, &i, "--ref");
			if (catch val) return 1;
			ref_path = val;
		}
		else if (arg == "--view")
		{
			String? val = take_flag_value(sub_args, &i, "--view");
			if (catch val) return 1;
			view_str = val;
			has_explicit_view = true;
		}
		else if (arg == "--time")
		{
			String? val = take_flag_value(sub_args, &i, "--time");
			if (catch val) return 1;
			double? t = parse_finite_double(val, "time");
			if (catch t) return 1;
			anim_time = t;
			has_anim_time = true;
		}
		else if (arg == "--anim-frames")
		{
			String? val = take_flag_value(sub_args, &i, "--anim-frames");
			if (catch val) return 1;
			int? n = parse_positive_int(val, "anim-frames");
			if (catch n) return 1;
			if (n < 2 || n > 16)
			{
				io::eprintfn("error: invalid anim-frames '%s' (expected an integer in 2..16)", val);
				return 1;
			}
			anim_frames = (uint)n;
		}
		else if (arg == "--cam-yaw")
		{
			String? val = take_flag_value(sub_args, &i, "--cam-yaw");
			if (catch val) return 1;
			float? f = parse_finite_float(val, "cam-yaw");
			if (catch f) return 1;
			cam_yaw_deg = f;
			has_cam_yaw = true;
		}
		else if (arg == "--cam-pitch")
		{
			String? val = take_flag_value(sub_args, &i, "--cam-pitch");
			if (catch val) return 1;
			float? f = parse_finite_float(val, "cam-pitch");
			if (catch f) return 1;
			cam_pitch_deg = f;
			has_cam_pitch = true;
		}
		else if (arg == "--cam-zoom")
		{
			String? val = take_flag_value(sub_args, &i, "--cam-zoom");
			if (catch val) return 1;
			float? f = parse_positive_float(val, "cam-zoom");
			if (catch f) return 1;
			cam_zoom = f;
		}
		else if (arg == "--cam-dist")
		{
			String? val = take_flag_value(sub_args, &i, "--cam-dist");
			if (catch val) return 1;
			float? f = parse_positive_float(val, "cam-dist");
			if (catch f) return 1;
			cam_dist = f;
		}
		else if (arg == "--cam-pos")
		{
			String? val = take_flag_value(sub_args, &i, "--cam-pos");
			if (catch val) return 1;
			if (!preview::parse_vec3f_csv(val, &cam_pos))
			{
				io::eprintfn("error: invalid cam-pos '%s' (expected 'x,y,z')", val);
				return 1;
			}
			has_cam_pos = true;
		}
		else if (arg == "--cam-target")
		{
			String? val = take_flag_value(sub_args, &i, "--cam-target");
			if (catch val) return 1;
			if (!preview::parse_vec3f_csv(val, &cam_target))
			{
				io::eprintfn("error: invalid cam-target '%s' (expected 'x,y,z')", val);
				return 1;
			}
			has_cam_target = true;
		}
		else if (arg == "--ortho")
		{
			has_proj_override = true;
			cam_perspective = false;
		}
		else if (arg == "--persp")
		{
			has_proj_override = true;
			cam_perspective = true;
		}
		else if (arg == "--fov")
		{
			String? val = take_flag_value(sub_args, &i, "--fov");
			if (catch val) return 1;
			float? f = parse_positive_float(val, "fov");
			if (catch f) return 1;
			if (f >= 180.0f)
			{
				io::eprintfn("error: invalid fov '%s' (expected degrees in (0, 180))", val);
				return 1;
			}
			cam_fov_deg = f;
		}
		else if (arg == "--focus")
		{
			String? val = take_flag_value(sub_args, &i, "--focus");
			if (catch val) return 1;
			if (val.len == 0)
			{
				io::eprintfn("error: focus target cannot be empty");
				return 1;
			}
			focus = val;
		}
		else if (arg == "--width")
		{
			String? val = take_flag_value(sub_args, &i, "--width");
			if (catch val) return 1;
			int? n = parse_positive_int(val, "width");
			if (catch n) return 1;
			width = (uint)n;
		}
		else if (arg == "--height")
		{
			String? val = take_flag_value(sub_args, &i, "--height");
			if (catch val) return 1;
			int? n = parse_positive_int(val, "height");
			if (catch n) return 1;
			height = (uint)n;
		}
		else if (arg == "--wireframe")
		{
			wireframe = true;
		}
		else if (arg == "--merge")
		{
			merge = true;
		}
		else if (arg == "--cull-hidden")
		{
			cull_hidden = true;
		}
		else if (arg == "--quantize")
		{
			quantize = true;
		}
		else if (arg == "--batch-flat")
		{
			batch_flat = true;
		}
		else if (arg == "--atlas")
		{
			single_atlas = true;
		}
		else if (arg == "--lods")
		{
			String? val = take_flag_value(sub_args, &i, "--lods");
			if (catch val) return 1;
			int? n = parse_positive_int(val, "lods");
			if (catch n) return 1;
			if (n > (int)tex::MAX_LOD_LEVELS)
			{
				io::eprintfn("error: invalid lods '%s' (expected an integer in 1..%d)", val, tex::MAX_LOD_LEVELS);
				return 1;
			}
			lods = (uint)n;
		}
		else if (arg == "--lod-ratio")
		{
			String? val = take_flag_value(sub_args, &i, "--lod-ratio");
			if (catch val) return 1;
			double? r = val.to_double();
			if (catch r)
			{
				io::eprintfn("error: invalid lod-ratio '%s' (expected a number in %.2f..%.2f)", val, tex::MIN_LOD_RATIO, tex::MAX_LOD_RATIO);
				return 1;
			}
			if (!math::is_finite(r) || r < tex::MIN_LOD_RATIO || r > tex::MAX_LOD_RATIO)
			{
				io::eprintfn("error: invalid lod-ratio '%s' (expected a number in %.2f..%.2f)", val, tex::MIN_LOD_RATIO, tex::MAX_LOD_RATIO);
				return 1;
			}
			lod_ratio = r;
		}
		else if (arg == "--part")
		{
			String? val = take_flag_value(sub_args, &i, "--part");
			if (catch val) return 1;
			part_name = val;
		}
		else if (arg == "--bake" || arg == "--res")
		{
			String? val = take_flag_value(sub_args, &i, arg);
			if (catch val) return 1;
			int? n = parse_positive_int(val, "bake resolution");
			if (catch n) return 1;
			bake_res = (uint)n;
		}
		else if (arg == "--ao-samples")
		{
			String? val = take_flag_value(sub_args, &i, "--ao-samples");
			if (catch val) return 1;
			int? n = parse_nonneg_int(val, "ao-samples");
			if (catch n) return 1;
			ao_samples = n;
		}
		else if (arg == "--ao-in-albedo")
		{
			String? val = take_flag_value(sub_args, &i, "--ao-in-albedo");
			if (catch val) return 1;
			float? f = parse_unit_float(val, "ao-in-albedo");
			if (catch f) return 1;
			ao_in_albedo = f;
		}
		else if (arg == "--edge-width")
		{
			String? val = take_flag_value(sub_args, &i, "--edge-width");
			if (catch val) return 1;
			float? f = parse_nonneg_float(val, "edge-width");
			if (catch f) return 1;
			edge_width = f;
		}
		else if (arg == "--channel")
		{
			String? val = take_flag_value(sub_args, &i, "--channel");
			if (catch val) return 1;
			channel_str = val;
		}
		else if (arg == "--maps-dir")
		{
			String? val = take_flag_value(sub_args, &i, "--maps-dir");
			if (catch val) return 1;
			maps_dir = val;
		}
		else if (arg == "--preset")
		{
			String? val = take_flag_value(sub_args, &i, "--preset");
			if (catch val) return 1;
			preset_name = val;
		}
		else if (arg == "--collider")
		{
			String? val = take_flag_value(sub_args, &i, "--collider");
			if (catch val) return 1;
			collider_str = val;
		}
		else if (arg == "--textures")
		{
			String? val = take_flag_value(sub_args, &i, "--textures");
			if (catch val) return 1;
			textures_str = val;
			textures_explicit = true;
		}
		else if (arg == "--ktx-quality")
		{
			String? val = take_flag_value(sub_args, &i, "--ktx-quality");
			if (catch val) return 1;
			int? n = parse_positive_int(val, "ktx-quality");
			if (catch n) return 1;
			if (n > 100)
			{
				io::eprintfn("error: invalid ktx-quality '%s' (expected an integer in 1..100)", val);
				return 1;
			}
			ktx_quality = n;
		}
		else if (arg.starts_with("-"))
		{
			io::eprintfn("error: unknown option for %s: '%s'", cmd, arg);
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
		io::eprintfn("error: %s requires a <file.kiln> path", cmd);
		return 1;
	}
	if (mode == EXPORT && out_path.len == 0)
	{
		io::eprintfn("error: export requires --out <out.glb>");
		return 1;
	}
	if (mode == BAKE && out_path.len == 0 && previews.len() == 0 && maps_dir.len == 0)
	{
		io::eprintfn("error: bake requires at least one of --out <out.glb>, --preview <[view:]out.png>, or --maps-dir <dir>");
		return 1;
	}

	if (!has_explicit_view && (has_cam_yaw || has_cam_pitch || has_cam_pos))
	{
		view_str = "iso";
	}

	PreviewView? view = preview::parse_view(view_str);
	if (catch view)
	{
		io::eprintfn("error: invalid view '%s' (expected quad, iso, front, back, right, left, top, ring, or strip)", view_str);
		return 1;
	}
	foreach (&spec : previews)
	{
		if (!spec.has_explicit_view) spec.view = view;
	}

	PreviewChannel? channel = preview::parse_channel(channel_str);
	if (catch channel)
	{
		io::eprintfn("error: invalid channel '%s' (expected shaded, clay, albedo, normal, roughness, metallic, ao, uv, sheen, clearcoat, anisotropy, specular, transmission, or thickness)", channel_str);
		return 1;
	}

	glb::ColliderMode? collider_mode = glb::parse_collider_mode(collider_str);
	if (catch collider_mode)
	{
		io::eprintfn("error: invalid collider '%s' (expected none, box, sphere, capsule, convex, quickhull, or mesh)", collider_str);
		return 1;
	}

	glb::TextureFormat? tex_format = glb::parse_texture_format(textures_str);
	if (catch tex_format)
	{
		io::eprintfn("error: invalid textures format '%s' (expected png, ktx2, uastc, or etc1s)", textures_str);
		return 1;
	}

	tex::TexProgram override_prog;
	bool has_override = false;
	defer if (has_override) override_prog.free();
	if (preset_name.len > 0)
	{
		tex::PresetKind? pk = tex::parse_preset(preset_name);
		if (catch pk)
		{
			io::eprintfn("error: unknown preset '%s' (run `kiln presets` to list available presets)", preset_name);
			return 1;
		}
		override_prog = tex::tex_program_from_preset(tex::default_preset_params(pk), mem);
		has_override = true;
	}

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	if (!eval_file_into(&ev, input_path)) return 1;

	if (part_name.len > 0)
	{
		if (!ev.scene.has_item(part_name))
		{
			io::eprintfn("error: part or group '%s' not found in scene", part_name);
			return 1;
		}
	}

	tex::TexImage ref_img;
	bool has_ref = false;
	defer if (has_ref) ref_img.free();
	if (ref_path.len > 0)
	{
		char[]? raw_ref = file::load(mem, ref_path);
		if (catch err = raw_ref)
		{
			io::eprintfn("error: could not read reference image '%s': %s", ref_path, err);
			return 1;
		}
		defer alloc::free(mem, raw_ref);

		tex::TexImage? dec_ref = tex::decode_tex_image_bytes(raw_ref, 0, mem);
		if (catch err = dec_ref)
		{
			io::eprintfn("error: could not decode reference image '%s': %s", ref_path, err);
			return 1;
		}
		ref_img = dec_ref;
		has_ref = true;
	}

	tex::BakedScene baked;
	bool has_baked = false;
	defer if (has_baked) baked.free();

	bool need_bake = (mode == BAKE)
		|| (bake_res > 0)
		|| single_atlas
		|| (maps_dir.len > 0)
		|| has_override
		|| ev.scene.has_bake_sources()
		|| (previews.len() > 0 && channel != SHADED && channel != CLAY);
	if (need_bake)
	{
		uint eff_res = bake_res > 0 ? bake_res : ((mode == BAKE || single_atlas || ev.scene.has_bake_sources()) ? tex::DEFAULT_BAKE_RES : 256);
		uint actual_res = math::clamp(eff_res, tex::MIN_BAKE_RES, tex::MAX_BAKE_RES);
		tex::SceneBakeOptions bake_opts = {
			.bake = {
				.res = actual_res,
				.ao_samples = ao_samples > 0 ? (uint)ao_samples : 0,
				.disable_ao = (ao_samples == 0),
				.edge_width = edge_width,
			},
			.synth = {
				.ao_in_albedo = ao_in_albedo,
			},
			.part_name = part_name,
			.merge_all = merge,
			.override_shader = has_override ? &override_prog : null,
			.cull_hidden = cull_hidden,
			.single_atlas = single_atlas,
			.lods = lods,
			.lod_ratio = lod_ratio,
		};
		tex::BakedScene? b_res = tex::bake_scene(&ev.scene, &ev.tex_programs, bake_opts, &ev.bake_cache, mem);
		if (catch err = b_res)
		{
			io::eprintfn("error: failed to bake '%s': %s", input_path, err);
			return 1;
		}
		baked = b_res;
		has_baked = true;
	}
	else if (tex::scene_has_direct_textures(&ev.scene, &ev.tex_programs, part_name))
	{
		tex::SceneBakeOptions direct_opts = {
			.part_name = part_name,
			.merge_all = merge,
			.cull_hidden = cull_hidden,
			.lods = lods,
			.lod_ratio = lod_ratio,
		};
		tex::BakedScene? d_res = tex::build_direct_scene(&ev.scene, &ev.tex_programs, direct_opts, mem);
		if (catch err = d_res)
		{
			io::eprintfn("error: failed to prepare direct textures for '%s': %s", input_path, err);
			return 1;
		}
		baked = d_res;
		has_baked = true;
	}

	if (out_path.len > 0)
	{
		GlbExportStats? stats = glb::export_glb(
			&ev.scene,
			out_path,
			{
				.part_name = part_name,
				.merge_all = merge,
				.baked = has_baked ? &baked : null,
				.collider_mode = collider_mode,
				.texture_format = tex_format,
				.ktx_quality = ktx_quality,
				.cull_hidden = cull_hidden,
				.quantize = quantize,
				.lods = lods,
				.lod_ratio = lod_ratio,
				.disable_ktx_passthrough = (textures_explicit && tex_format == PNG),
				.batch_flat = batch_flat,
			}
		);
		if (catch err = stats)
		{
			io::eprintfn("error: failed to export '%s': %s", out_path, err);
			return 1;
		}
		if (stats.colliders > 0)
		{
			io::printfn(
				"exported %s (%d nodes, %d meshes, %d tris, %d colliders, %d bytes)",
				out_path,
				stats.nodes,
				stats.meshes,
				stats.triangles,
				stats.colliders,
				stats.bytes
			);
		}
		else
		{
			io::printfn(
				"exported %s (%d nodes, %d meshes, %d tris, %d bytes)",
				out_path,
				stats.nodes,
				stats.meshes,
				stats.triangles,
				stats.bytes
			);
		}
	}

	if (maps_dir.len > 0 && has_baked)
	{
		if (catch err = tex::write_baked_scene_maps(&baked, maps_dir, &ev.scene))
		{
			io::eprintfn("error: failed to write PBR maps to '%s': %s", maps_dir, err);
			return 1;
		}
		io::printfn("wrote PBR maps to %s", maps_dir);
	}

	if (previews.len() > 0)
	{
		mesh::Scene preview_culled;
		mesh::Scene* preview_scene = &ev.scene;
		bool has_preview_culled = false;
		defer if (has_preview_culled) preview_culled.free();

		if (cull_hidden && !has_baked)
		{
			preview_culled = ev.scene.clone(mem);
			has_preview_culled = true;
			foreach (i, &p : preview_culled.parts)
			{
				if (p.hidden || p.mesh.faces.len() == 0) continue;
				(void)mesh::cull_scene_part_contacts(&ev.scene, i, &p.mesh);
			}
			preview_scene = &preview_culled;
		}

		foreach (spec : previews)
		{
			preview::RefComparisonReport ref_report;
			if (catch err = preview::render_scene_to_file(
				preview_scene,
				spec.path,
				{
					.view = spec.view,
					.width = width,
					.height = height,
					.part_name = part_name,
					.wireframe = wireframe,
					.baked = has_baked ? &baked : null,
					.channel = channel,
					.ref_rgba = has_ref ? ref_img.rgba : {},
					.ref_width = has_ref ? ref_img.width : 0,
					.ref_height = has_ref ? ref_img.height : 0,
					.ref_report_out = has_ref ? &ref_report : null,
					.has_cam_yaw = has_cam_yaw,
					.cam_yaw_deg = cam_yaw_deg,
					.has_cam_pitch = has_cam_pitch,
					.cam_pitch_deg = cam_pitch_deg,
					.cam_zoom = cam_zoom,
					.cam_dist = cam_dist,
					.has_cam_pos = has_cam_pos,
					.cam_pos = cam_pos,
					.has_cam_target = has_cam_target,
					.cam_target = cam_target,
					.has_proj_override = has_proj_override,
					.cam_perspective = cam_perspective,
					.cam_fov_deg = cam_fov_deg,
					.focus = focus,
					.anim_time = anim_time,
					.has_anim_time = has_anim_time,
					.anim_frames = anim_frames,
				}
			))
			{
				io::eprintfn("error: failed to render preview '%s': %s", spec.path, err);
				return 1;
			}
			io::printfn("rendered preview %s (%s, %s)", spec.path, preview_view_name(spec.view), channel_str);
			if (has_ref)
			{
				String rep_str = preview::format_ref_report(&ref_report, mem);
				defer alloc::free(mem, rep_str);
				io::printn(rep_str);
			}
		}
	}

	if (out_path.len == 0 && previews.len() == 0 && maps_dir.len == 0)
	{
		sz visible = 0;
		foreach (&p : ev.scene.parts)
		{
			if (!p.hidden) visible++;
		}
		sz visible_groups = 0;
		foreach (&g : ev.scene.groups)
		{
			if (!g.hidden) visible_groups++;
		}
		if (visible_groups > 0)
		{
			io::printfn("ok: %s (%d visible parts, %d visible groups, %d materials)", input_path, visible, visible_groups, ev.scene.materials.len());
		}
		else
		{
			io::printfn("ok: %s (%d visible parts, %d materials)", input_path, visible, ev.scene.materials.len());
		}
	}

	return 0;
}

fn int run_presets_cmd(String[] sub_args) @private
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

fn int run_inspect_cmd(String[] sub_args) @private
{
	String input_path = "";
	String part_name = "";
	bool lint = false;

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
			part_name = val;
		}
		else if (arg == "--lint")
		{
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
	ev.init(mem);
	defer ev.free();

	if (!eval_file_into(&ev, input_path)) return 1;

	if (part_name.len > 0)
	{
		if (!ev.scene.has_item(part_name))
		{
			io::eprintfn("error: part or group '%s' not found in scene", part_name);
			return 1;
		}
	}

	String report = server::format_inspect_json(&ev.scene, part_name, lint, mem, &ev.tex_programs);
	defer alloc::free(mem, report);
	io::printn(report);
	return 0;
}

fn int run_measure_cmd(String[] sub_args) @private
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
			double? parsed = val.to_double();
			if (catch parsed)
			{
				io::eprintfn("error: invalid height '%s' (expected meters in (0.1, 20.0])", val);
				return 1;
			}
			if (!math::is_finite(parsed) || parsed <= 0.1 || parsed > 20.0)
			{
				io::eprintfn("error: invalid height '%s' (expected meters in (0.1, 20.0])", val);
				return 1;
			}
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

fn bool is_known_spec_topic(String topic) @private
{
	switch (topic.trim())
	{
		case "":
		case "core":
		case "modeling":
		case "booleans":
		case "csg":
		case "sculpt":
		case "sdf":
		case "decimate":
		case "selectors":
		case "curves":
		case "deform":
		case "materials":
		case "tex_nodes":
		case "nodes":
		case "tex_graph":
		case "graph":
		case "presets":
		case "uv":
		case "expressions":
		case "mcp":
			return true;
		default:
			return false;
	}
}

fn int run_spec_cmd(String[] sub_args) @private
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

	if (!is_known_spec_topic(topic))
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
			return run_mcp_stdio(rest);
		case "--mcp-http":
			return run_mcp_http(rest);
		case "eval":
			return run_script_cmd("eval", rest, EVAL);
		case "build":
			return run_script_cmd("build", rest, EVAL);
		case "export":
			return run_script_cmd("export", rest, EXPORT);
		case "bake":
			return run_script_cmd("bake", rest, BAKE);
		case "presets":
			return run_presets_cmd(rest);
		case "inspect":
			return run_inspect_cmd(rest);
		case "measure":
			return run_measure_cmd(rest);
		case "spec":
			return run_spec_cmd(rest);
		default:
			io::eprintfn("error: unknown command '%s' (run `kiln --help` for usage)", cmd);
			return 1;
	}
}
