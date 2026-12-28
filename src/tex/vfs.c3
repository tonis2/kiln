<*
 In-memory virtual file system for freestanding WebAssembly (`wasm32`).

 Stores raw host-supplied byte buffers keyed by normalized POSIX-style relative paths
 so `load_mat(...)`, `image()`, `import`, `heightfield(image=...)`, `paint_vcolor(by="image")`,
 and `displace_proj(...)` work in browsers without a real filesystem.
*>
module kiln::tex;

import std::collections::map;
import std::core::ascii;
import std::core::mem;

<* Returned when a normalized path is absent from the in-memory VFS. *>
excuse VFS_NOT_FOUND;

HashMap {String, char[]} g_vfs @local;
bool g_vfs_ready @local;

fn void ensure_vfs() @local
{
	if (!g_vfs_ready)
	{
		g_vfs.init(mem);
		g_vfs_ready = true;
	}
}

<*
 Normalize a virtual path (`\` -> `/`, trims leading `./` and `/`, trims trailing `/`).

 @param [in] raw : "Input path string"
 @param [&inout] allocator : "Allocator for normalized string"

 @return "Owned normalized path (empty if input had no path characters)"
*>
fn String vfs_normalize_path(String raw, Allocator allocator)
{
	if (raw.len == 0) return "";
	DString out;
	out.init(allocator, raw.len);
	bool prev_slash = false;
	foreach (c : raw)
	{
		if (c == '\0') break;
		char ch = c == '\\' ? '/' : c;
		if (ch == '/')
		{
			if (out.len() == 0 || prev_slash) continue;
			prev_slash = true;
			out.append_char('/');
		}
		else
		{
			prev_slash = false;
			out.append_char(ch);
		}
	}
	String s = out.str_view();
	while (s.len >= 2 && s[0] == '.' && s[1] == '/') s = s[2..];
	while (s.len > 0 && s[0] == '/') s = s[1..];
	while (s.len > 0 && s[^1] == '/') s = s[:s.len - 1];
	String res = s.len > 0 ? s.copy(allocator) : "";
	out.free();
	return res;
}

<*
 Insert or replace a file in the in-memory VFS with an owned copy of `data`.

 @param [in] raw_path : "Virtual file path"
 @param [in] data : "Raw file bytes copied into VFS storage"

 @return "`true` on success, `false` when the normalized path is empty"
*>
fn bool vfs_put(String raw_path, char[] data)
{
	ensure_vfs();
	String key = vfs_normalize_path(raw_path, mem);
	if (key.len == 0) return false;
	defer alloc::free(mem, key);

	if (try old = g_vfs.get(key))
	{
		if (old.len > 0) alloc::free(mem, old);
	}
	char[] copy;
	if (data.len > 0)
	{
		copy = alloc::new_array(mem, char, data.len);
		copy[..] = data[..];
	}
	g_vfs.set(key, copy);
	return true;
}

<*
 Remove a file entry from the in-memory VFS.

 @param [in] raw_path : "Virtual file path"

 @return "`true` if an entry was removed"
*>
fn bool vfs_remove(String raw_path)
{
	if (!g_vfs_ready) return false;
	@pool()
	{
		String key = vfs_normalize_path(raw_path, tmem);
		if (key.len == 0) return false;
		if (try old = g_vfs.get(key))
		{
			if (old.len > 0) alloc::free(mem, old);
			g_vfs.remove(key);
			return true;
		}
		return false;
	};
}

<* Release all files stored in the in-memory VFS. *>
fn void vfs_clear()
{
	if (!g_vfs_ready) return;
	g_vfs.@each(; String k, char[] v)
	{
		(void)k;
		if (v.len > 0) alloc::free(mem, v);
	};
	g_vfs.clear();
}

<* Return the number of files currently stored in the in-memory VFS. *>
fn sz vfs_count()
{
	if (!g_vfs_ready) return 0;
	return g_vfs.len();
}

<*
 Look up raw file bytes stored in the in-memory VFS.

 @param [in] raw_path : "Virtual file path"

 @return "Borrowed byte slice (invalid after `vfs_put` on the same path, `vfs_remove`, or `vfs_clear`)"
 @return? VFS_NOT_FOUND
*>
fn char[]? vfs_get(String raw_path)
{
	if (!g_vfs_ready) return VFS_NOT_FOUND~;
	char[] found;
	bool ok = false;
	@pool()
	{
		String key = vfs_normalize_path(raw_path, tmem);
		if (key.len == 0) return VFS_NOT_FOUND~;
		if (try data = g_vfs.get(key))
		{
			found = data;
			ok = true;
		}
	};
	if (!ok) return VFS_NOT_FOUND~;
	return found;
}

<* Return true if an exact file entry exists for `raw_path`. *>
fn bool vfs_exists(String raw_path)
{
	return @ok(vfs_get(raw_path));
}

<* Return true if any VFS file sits inside directory `raw_path`. *>
fn bool vfs_is_dir(String raw_path)
{
	if (!g_vfs_ready || g_vfs.len() == 0) return false;
	bool found = false;
	@pool()
	{
		String dir = vfs_normalize_path(raw_path, tmem);
		if (dir.len == 0)
		{
			found = true;
		}
		else
		{
			String prefix = string::tformat("%s/", dir);
			g_vfs.@each(; String k, char[] v)
			{
				(void)v;
				if (!found && k.starts_with(prefix)) found = true;
			};
		}
	};
	return found;
}

fn String vfs_find_folder_map(String dir_norm, String[] stems, Allocator allocator) @local => @pool()
{
	String[4] exts = { ".ktx2", ".png", ".jpg", ".jpeg" };
	foreach (stem : stems)
	{
		foreach (ext : exts)
		{
			String candidate = dir_norm.len > 0
				? string::tformat("%s/%s%s", dir_norm, stem, ext)
				: string::tformat("%s%s", stem, ext);
			if (vfs_exists(candidate)) return candidate.copy(allocator);
		}
	}
	return "";
}

<*
 Scan the in-memory VFS directory `dir` for conventional PBR map filenames
 (preferring `.ktx2`, then `.png`, `.jpg`, `.jpeg`).

 @param [in] dir : "Directory path"
 @param [&inout] allocator : "Owner allocator for discovered path strings"

 @return "Discovered map paths; caller frees with `FolderPbrMaps.free()`"
*>
fn FolderPbrMaps vfs_discover_folder_pbr_maps(String dir, Allocator allocator)
{
	if (!g_vfs_ready) return { .allocator = allocator };
	FolderPbrMaps out = { .allocator = allocator };
	@pool()
	{
		String dir_norm = vfs_normalize_path(dir, tmem);
		String[5] albedo_stems   = { "basecolor", "base_color", "albedo", "color", "diffuse" };
		String[3] normal_stems   = { "normal", "normal_gl", "nrm" };
		String[4] orm_stems      = { "orm", "ORM", "metallicroughness", "occlusionroughnessmetallic" };
		String[2] rough_stems    = { "roughness", "rough" };
		String[3] metal_stems    = { "metallic", "metal", "metalness" };
		String[3] ao_stems       = { "ao", "occlusion", "ambient_occlusion" };
		String[3] height_stems   = { "height", "displacement", "disp" };
		String[2] emissive_stems = { "emissive", "emission" };

		out.albedo = vfs_find_folder_map(dir_norm, albedo_stems[..], allocator);
		out.normal = vfs_find_folder_map(dir_norm, normal_stems[..], allocator);
		out.orm = vfs_find_folder_map(dir_norm, orm_stems[..], allocator);
		out.rough = vfs_find_folder_map(dir_norm, rough_stems[..], allocator);
		out.metal = vfs_find_folder_map(dir_norm, metal_stems[..], allocator);
		out.ao = vfs_find_folder_map(dir_norm, ao_stems[..], allocator);
		out.height = vfs_find_folder_map(dir_norm, height_stems[..], allocator);
		out.emissive = vfs_find_folder_map(dir_norm, emissive_stems[..], allocator);
	};
	return out;
}
