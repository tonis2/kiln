<*
 Cross-platform test bootstrap ensuring `/tmp` exists before any `@test` executes
 (Windows runners have no `D:\tmp` directory until created).
*>
module kiln_test_env_init;

import std::io::path;

fn void ensure_test_tmp_dir() @init
{
	@pool()
	{
		(void)path::mkdir("/tmp", recursive: true);
	};
}
