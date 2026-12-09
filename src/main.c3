<*
 Command-line interface and MCP entry point for `kiln`.
*>
module kiln;

import std::io;
import std::io::file;
import kiln::mesh;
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
  kiln eval <file.kiln> [--out out.glb] [--preview out.png] [--view VIEW]
            [--width N] [--height N] [--wireframe] [--merge] [--part NAME]
  kiln export <file.kiln> --out <out.glb> [--merge] [--part NAME]
              [--preview out.png] [--view VIEW] [--width N] [--height N] [--wireframe]
  kiln inspect <file.kiln> [--part NAME] [--lint]
  kiln spec [--topic core|modeling|materials|expressions|mcp]

Views:
  quad (default), iso, front, back, right, left, top`;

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

	server::ServerHost host = {
		.evaluator = &ev,
		.root_dir = root_dir,
	};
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

	server::ServerHost host = {
		.evaluator = &ev,
		.root_dir = root_dir,
	};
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

fn int run_script_cmd(String cmd, String[] sub_args, bool require_out) @private
{
	String input_path = "";
	String out_path = "";
	String preview_path = "";
	String view_str = "quad";
	String part_name = "";
	uint width = 0;
	uint height = 0;
	bool wireframe = false;
	bool merge = false;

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
			preview_path = val;
		}
		else if (arg == "--view")
		{
			String? val = take_flag_value(sub_args, &i, "--view");
			if (catch val) return 1;
			view_str = val;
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
		else if (arg == "--part")
		{
			String? val = take_flag_value(sub_args, &i, "--part");
			if (catch val) return 1;
			part_name = val;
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
	if (require_out && out_path.len == 0)
	{
		io::eprintfn("error: export requires --out <out.glb>");
		return 1;
	}

	PreviewView? view = preview::parse_view(view_str);
	if (catch view)
	{
		io::eprintfn("error: invalid view '%s' (expected quad, iso, front, back, right, left, or top)", view_str);
		return 1;
	}

	lang::Evaluator ev;
	ev.init(mem);
	defer ev.free();

	if (!eval_file_into(&ev, input_path)) return 1;

	if (part_name.len > 0)
	{
		if (catch ev.scene.find_part(part_name))
		{
			io::eprintfn("error: part '%s' not found in scene", part_name);
			return 1;
		}
	}

	if (out_path.len > 0)
	{
		GlbExportStats? stats = glb::export_glb(
			&ev.scene,
			out_path,
			{ .part_name = part_name, .merge_all = merge }
		);
		if (catch err = stats)
		{
			io::eprintfn("error: failed to export '%s': %s", out_path, err);
			return 1;
		}
		io::printfn(
			"exported %s (%d nodes, %d meshes, %d tris, %d bytes)",
			out_path,
			stats.nodes,
			stats.meshes,
			stats.triangles,
			stats.bytes
		);
	}

	if (preview_path.len > 0)
	{
		if (catch err = preview::render_scene_to_file(
			&ev.scene,
			preview_path,
			{
				.view = view,
				.width = width,
				.height = height,
				.part_name = part_name,
				.wireframe = wireframe,
			}
		))
		{
			io::eprintfn("error: failed to render preview '%s': %s", preview_path, err);
			return 1;
		}
		io::printfn("rendered preview %s (%s)", preview_path, view_str);
	}

	if (out_path.len == 0 && preview_path.len == 0)
	{
		sz visible = 0;
		foreach (&p : ev.scene.parts)
		{
			if (!p.hidden) visible++;
		}
		io::printfn("ok: %s (%d visible parts, %d materials)", input_path, visible, ev.scene.materials.len());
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
		if (catch ev.scene.find_part(part_name))
		{
			io::eprintfn("error: part '%s' not found in scene", part_name);
			return 1;
		}
	}

	String report = server::format_inspect_json(&ev.scene, part_name, lint, mem);
	defer alloc::free(mem, report);
	io::printn(report);
	return 0;
}

fn bool is_known_spec_topic(String topic) @private
{
	switch (topic.trim())
	{
		case "":
		case "core":
		case "modeling":
		case "materials":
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
			return run_script_cmd("eval", rest, false);
		case "export":
			return run_script_cmd("export", rest, true);
		case "inspect":
			return run_inspect_cmd(rest);
		case "spec":
			return run_spec_cmd(rest);
		default:
			io::eprintfn("error: unknown command '%s' (run `kiln --help` for usage)", cmd);
			return 1;
	}
}
