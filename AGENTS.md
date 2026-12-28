# kiln

Read `https://github.com/tonis2/claude-skills/tree/main/c3` before writing or refactoring C3 code. Target C3 0.8.6+ syntax strictly.
When authoring `.kiln` scripts, examples, or MCP guidance, read [`docs/agent-quickstart.md`](docs/agent-quickstart.md) first.

## Build & Test

While developing, always run tests without the leak checker:

    c3c test --test-noleak
    c3c test --test-noleak --test-filter <name>

    c3c build kiln                       # debug/safe build with contracts checked
    c3c build --safe=no -O3 -g0          # release build

Before running `c3c test` with leak detection, ask the user.

## Conventions

- Native right-handed **Y-up** (`1.0 = 1m`) everywhere (`+Y` up, `+Z` forward, `+X` right).
- Modeling kernel uses double precision (`Vec3d` / `double[<3>]`); baking, BVH, preview, and `.glb` output use `float[<3>]`.
- Every persistent owning struct stores its `Allocator` and exposes `init(Allocator)` and `free()`.
- Scratch allocations use `@pool()` and `tmem`. Worker threads wrap entry in `@pool_init(mem, 64 * 1024)`.
- Public functions, methods, and macros carry `<* *>` contracts (`@param`, `@require`, `@return`, `@return?`).
- Errors use `excuse` and `T?` optionals — no sentinel returns or ignored optionals.
- Keep comments concise and explain *why*, not what.


## Working on features.

When agent is working on features and discovers a bug/issue, difficult problem, collect these ideas in the end of the implementation and ask the user if they should create a github issue for these, 1 issue with checklist of items.
