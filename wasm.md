# Kiln WebAssembly (`wasm32`) Target

Kiln compiles to a self-contained, freestanding `wasm32` module (`./build/kiln_wasm.wasm`) with zero host imports. Any browser UI or playground lives in a separate repository and talks to `kiln_wasm.wasm` through the small `@wasm` C-ABI defined in [api.c3](file:///Users/tonis/Documents/c3/kiln/src/wasm/api.c3).

Recommended browser usage: load and run `kiln_wasm.wasm` inside a **Web Worker** so heavy CSG, SDF evaluation, or procedural PBR baking never blocks the UI thread.

## Supported vs. Disabled Features

### Supported in WASM
- Full `.kiln` language evaluator (transactional eval, macros, lambdas, comprehensions, all 9 built-in `std/*.kiln` libraries embedded at compile time via `$embed`).
- Polygon, CSG, SDF, character/anatomy, garment, rigging/auto-skinning, terrain, and VFX modeling.
- Procedural PBR texture synthesis & baking (single-threaded, embedded PNG or KTX2 `KHR_texture_basisu` output via `kiln_eval_glb_ex`).
- Pure-C3 KTX2 / Basis Universal **encoding & decoding** (`lib/ktx.c3l` with pure-C3 RFC 8878 Zstd, including `kiln_decode_ktx2_rgba` and multi-layer `three.layers` KTX2 textures).
- In-memory virtual file system (`kiln_vfs_*`) so browser hosts can supply raw bytes for `load_mat(...)`, `image()`, `import`, `heightfield(image=...)`, `paint_vcolor(by="image")`, and `displace_proj(...)`.
- Pure-CPU studio software preview rendering (both encoded PNG and raw RGBA8 pixels).
- In-memory binary glTF 2.0 (`.glb`) export, including animations, skinning, instancing, colliders, and quantization.

### Disabled in WASM (compile-time guarded via `@feat(!WASM)` / `$if env::WASM`)
- CLI entry point & MCP server (`src/main.c3`, `src/mcp/**`, `lib/mcp.c3l`).
- Real filesystem imports & loaders (`import_glb`, `import_obj`, `retarget`, `fit_silhouette`, `trace_turnaround`, and missing VFS paths return clean runtime errors without trapping).
- Disk writers (`write_glb_file`, `render_scene_to_file`, `write_pbr_maps_dir`).
- OS worker threads (texture baking and spatial passes run single-threaded).

## Build

```sh
c3c build kiln_wasm
```

Build configuration in [project.json](file:///Users/tonis/Documents/c3/kiln/project.json):
- `target`: `"wasm32"`
- `link-libc`: `false` (uses C3's freestanding `SimpleHeapAllocator` + `std::math::nolibc`)
- `no-entry`: `true`
- `reloc`: `"none"`
- `strip-unused`: `true`
- `opt`: `"O3"`, `debug-info`: `"none"`
- `link-args`: `["-z", "stack-size=2097152"]` (2 MB linear-memory stack for recursive parser, CSG BVH, CDT, and SDF evaluation)
- `dependencies-override`: `["gltf", "image", "collision", "rig", "ktx"]`
- Weak `@nostrip` math shims in [api.c3](file:///Users/tonis/Documents/c3/kiln/src/wasm/api.c3) bridge 5 symbols absent from C3 0.8.7's `std::math::nolibc`: `fmin`, `fmax`, `fminf`, `fmaxf`, and `tanhf`.

Optional post-processing if `wasm-opt` (Binaryen) is installed in the consuming build pipeline:

```sh
wasm-opt -Oz build/kiln_wasm.wasm -o kiln_wasm.opt.wasm
```

## Submodule Requirements

Pure-C3 dependency submodules require `wasm32` target entries in their `manifest.json`:
- `lib/gltf.c3l/manifest.json` (already includes `"wasm32": {}`)
- `lib/image.c3l/manifest.json` (`"wasm32": { "linked-libraries": [] }`)
- `lib/rig.c3l/manifest.json` (`"wasm32": {}`)
- `lib/collision.c3l/manifest.json` (`"wasm32": {}`) and `$if $defined(os::num_cpu):` guard in `lib/collision.c3l/src/solver/worker_pool.c3`
- `lib/ktx.c3l/manifest.json` (`"wasm32": { "linked-libraries": [] }`), `parallel::Once` / inline `parallel::run`, and pure-C3 Zstd decompressor (`src/ktx/zstd_pure.c3`)

## WASM ABI Contract (v1)

Call `_initialize()` **once** immediately after instantiation before calling any other export so C3 constructors and the freestanding WASM heap allocator (`std::core::mem`) are initialized.

### Exports

| Export | Signature | Description |
| --- | --- | --- |
| `_initialize` | `() -> void` | C3 runtime initializer (must be called once after instantiate). |
| `kiln_abi_version` | `() -> u32` | Returns ABI version (`1`). |
| `kiln_alloc` | `(sz size) -> void*` | Allocates `size` bytes via C3's `mem` allocator (`0` returns `null`). |
| `kiln_free` | `(void* ptr) -> void` | Frees a pointer returned by `kiln_alloc` (`null` is a no-op). |
| `kiln_reset` | `() -> void` | Frees module-owned result, error, and info buffers. |
| `kiln_clear_cache` | `() -> void` | Clears cached UV-space geometry maps retained across `kiln_eval_*` calls (capped automatically at 32 entries). |
| `kiln_vfs_put` | `(char* path, sz path_len, char* data, sz data_len) -> i32` | Stores a copy of raw bytes in the in-memory VFS under normalized `path` (`0` ok, `1` invalid args). |
| `kiln_vfs_remove` | `(char* path, sz path_len) -> i32` | Removes a VFS entry (`0` removed, `1` missing/invalid). |
| `kiln_vfs_clear` | `() -> void` | Releases all entries in the in-memory VFS. |
| `kiln_vfs_count` | `() -> sz` | Returns the number of files currently stored in the in-memory VFS. |
| `kiln_eval_glb` | `(char* src, sz src_len, u32 bake_res, u32 flags) -> i32` | Evaluates `.kiln` source, optionally bakes PBR PNG maps, and writes `.glb` bytes into the result buffer. |
| `kiln_eval_glb_ex` | `(char* src, sz src_len, u32 bake_res, u32 flags, u32 tex_format, u32 ktx_quality, u32 ao_samples, u32 lods, f32 lod_ratio) -> i32` | Extended GLB export supporting KTX2 (`0=PNG`, `1=KTX2`, `2=UASTC`, `3=ETC1S`), KTX2 quality, AO samples, flat batching, and LODs. |
| `kiln_decode_ktx2_rgba` | `(char* data, sz data_len) -> i32` | Decodes mip 0 of a KTX2 container (BasisU or VkFormat) to RGBA8 pixels without clearing `g_bake_cache`. |
| `kiln_eval_preview_png` | `(char* src, sz src_len, u32 width, u32 height, u32 view_ord, u32 channel_ord, u32 bake_res, u32 flags) -> i32` | Evaluates and renders an encoded PNG preview into the result buffer. |
| `kiln_eval_preview_rgba` | `(char* src, sz src_len, u32 width, u32 height, u32 view_ord, u32 channel_ord, u32 bake_res, u32 flags) -> i32` | Evaluates and renders raw RGBA8 pixels (`width * height * 4` bytes) into the result buffer. |
| `kiln_get_spec` | `(char* topic, sz topic_len) -> i32` | Returns concise `.kiln` reference docs for `topic` (empty selects `core`) without clearing `g_bake_cache`. |
| `kiln_get_std` | `(char* name, sz name_len) -> i32` | Returns an embedded `std/*.kiln` module source, or a JSON array of bundled paths when `name` is empty or `"list"`, without clearing `g_bake_cache`. |
| `kiln_inspect_json` | `(char* src, sz src_len, char* part_filter, sz part_len, u32 flags) -> i32` | Evaluates `.kiln` source and emits JSON scene bounds, per-part metrics, and optional assembly lint contacts/issues (capped at 64 entries) without clearing `g_bake_cache`. |
| `kiln_result_ptr` | `() -> char*` | Pointer to last binary output (`.glb`, `.png`, or RGBA8). |
| `kiln_result_len` | `() -> sz` | Byte length of last binary output. |
| `kiln_error_ptr` | `() -> char*` | Pointer to last UTF-8 error message. |
| `kiln_error_len` | `() -> sz` | Byte length of last UTF-8 error message. |
| `kiln_info_ptr` | `() -> char*` | Pointer to last UTF-8 JSON metadata (stats & warnings). |
| `kiln_info_len` | `() -> sz` | Byte length of last UTF-8 JSON metadata. |

### Return Codes
- `0`: success (`kiln_result_*` and `kiln_info_*` populated)
- `1`: invalid arguments (null/empty source, invalid view/channel ordinal, etc.)
- `2`: `.kiln` evaluation / syntax / runtime error
- `3`: texture bake error
- `4`: `.glb` export or preview render error

### Flags Bitmask (`flags`)

| Flag | Bit | Applies to | Description |
| --- | --- | --- | --- |
| `BAKE` | `1 << 0` | GLB, Preview | Bake procedural PBR textures (PNG). `bake_res == 0` defaults to `512`. |
| `SKIP_FLAT` | `1 << 1` | GLB, Preview | Skip baking non-procedural flat materials. |
| `MERGE_ALL` | `1 << 2` | GLB | Merge all visible parts into one mesh. |
| `QUANTIZE` | `1 << 3` | GLB | Enable glTF mesh attribute quantization. |
| `CULL_HIDDEN` | `1 << 4` | GLB, Preview | Cull hidden contact faces before baking. |
| `SINGLE_ATLAS` | `1 << 5` | GLB, Preview | Pack multi-material parts into a single shared atlas. |
| `WIREFRAME` | `1 << 6` | Preview | Overlay triangle wireframe edges. |
| `SKELETON` | `1 << 7` | Preview | Overlay skeleton bones and joints. |
| `FAST_BAKE` | `1 << 8` | GLB, Preview | Use faster interactive bake settings (`8` AO samples, `4` gutter dilation passes). |
| `BATCH_FLAT` | `1 << 9` | GLB | Merge matte opaque dielectric flat primitives per mesh via `COLOR_0`. |
| `NO_AO` | `1 << 10` | GLB, Preview | Disable raytraced AO during baking. |

### Inspect Flags Bitmask (`kiln_inspect_json`)

| Flag | Bit | Description |
| --- | --- | --- |
| `LINT` | `1 << 0` | Include `contacts` and `issues` diagnostics from `mesh::lint_scene`. |
| `CROSS_GROUP` | `1 << 1` | Exclude intra-group contact pairs sharing a top-level prefix. |
| `NO_CONTACTS` | `1 << 2` | Omit pairwise `contacts` while keeping `issues` and part bounds. |

### Preview Ordinals
- `view_ord` matches `kiln::preview::PreviewView`: `0=QUAD`, `1=ISO`, `2=FRONT`, `3=BACK`, `4=RIGHT`, `5=LEFT`, `6=TOP`, `7=RING`, `8=STRIP`.
- `channel_ord` matches `kiln::preview::PreviewChannel`: `0=SHADED`, `1=CLAY`, `2=ALBEDO`, `3=NORMAL`, `4=ROUGHNESS`, `5=METALLIC`, `6=AO`, `7=UV`, `8=SHEEN`, `9=CLEARCOAT`, `10=ANISOTROPY`, `11=SPECULAR`, `12=TRANSMISSION`, `13=THICKNESS`, `14=WEIGHTS`.

### Output Buffer Lifetime
Each `kiln_eval_*` call frees any previous `result`, `error`, and `info` buffers before writing new ones. Copy bytes out of `wasm.memory.buffer` immediately after the call returns, and call `kiln_reset()` when finished if you want to release memory early. Note that `wasm.memory.buffer` may detach whenever C3 grows linear memory, so always construct fresh typed-array views from `instance.exports.memory.buffer`.

## Minimal JS Web Worker Example

```js
// kiln-worker.js (lives in the separate website repo)
let wasm = null;
const enc = new TextEncoder();
const dec = new TextDecoder();

async function ensureInit(wasmUrl) {
	if (wasm) return wasm;
	const { instance } = await WebAssembly.instantiateStreaming(fetch(wasmUrl), {});
	instance.exports._initialize();
	wasm = instance.exports;
	return wasm;
}

function readBytes(ptrFn, lenFn) {
	const len = lenFn();
	if (len === 0) return new Uint8Array(0);
	return new Uint8Array(wasm.memory.buffer, ptrFn(), len).slice();
}

self.onmessage = async ({ data }) => {
	const w = await ensureInit(data.wasmUrl ?? "/kiln_wasm.wasm");
	const src = enc.encode(data.source);
	const ptr = w.kiln_alloc(src.length);
	try {
		new Uint8Array(w.memory.buffer, ptr, src.length).set(src);
		const rc = w.kiln_eval_glb(ptr, src.length, data.bakeRes ?? 0, data.flags ?? 0);
		if (rc !== 0) {
			const err = dec.decode(readBytes(w.kiln_error_ptr, w.kiln_error_len));
			self.postMessage({ ok: false, code: rc, error: err });
			return;
		}
		const glb = readBytes(w.kiln_result_ptr, w.kiln_result_len);
		const info = JSON.parse(dec.decode(readBytes(w.kiln_info_ptr, w.kiln_info_len)));
		self.postMessage({ ok: true, glb, info }, [glb.buffer]);
	} finally {
		w.kiln_free(ptr);
		w.kiln_reset();
	}
};
```

## Possible Future Extension: In-Memory VFS

Because `image.c3l` and `gltf.c3l` already support decoding from memory buffers, a future phase can expose `kiln_vfs_put(path, ptr, len)` / `kiln_vfs_clear()` backed by a `HashMap {String, char[]}` checked before failing on WASM, allowing drag-and-drop multi-file `.kiln` scripts and local image assets with no backend server.
