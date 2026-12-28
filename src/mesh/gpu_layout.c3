<*
 GPU-friendly index and vertex ordering for exported triangle lists.

 `optimize_vertex_cache` reorders triangles with Tom Forsyth's linear-speed algorithm so
 recently transformed vertices are reused; `acmr` measures the result. Exporters then number
 vertices in first-use order so attribute reads stream through memory.
*>
module kiln::mesh;

import std::math;

// Forsyth scoring targets a 32-entry LRU, which also scores well on smaller real FIFO caches.
const int FORSYTH_CACHE_SIZE @local = 32;
const float FORSYTH_DECAY_POWER @local = 1.5f;
const float FORSYTH_LAST_TRI_SCORE @local = 0.75f;
const float FORSYTH_VALENCE_SCALE @local = 2.0f;
const float FORSYTH_VALENCE_POWER @local = -0.5f;
// Valence boosts past this many remaining triangles are indistinguishable, so they share one entry.
const int FORSYTH_MAX_VALENCE @local = 32;

fn float forsyth_vertex_score(int cache_pos, int remaining) @local
{
	if (remaining <= 0) return -1.0f;
	float score = 0.0f;
	if (cache_pos >= 0)
	{
		score = cache_pos < 3
			? FORSYTH_LAST_TRI_SCORE
			: math::pow(1.0f - (float)(cache_pos - 3) / (float)(FORSYTH_CACHE_SIZE - 3), FORSYTH_DECAY_POWER);
	}
	int valence = math::min(remaining, FORSYTH_MAX_VALENCE);
	return score + FORSYTH_VALENCE_SCALE * math::pow((float)valence, FORSYTH_VALENCE_POWER);
}

<*
 Reorder triangles in place to maximize post-transform vertex cache reuse.

 The triangle set and each triangle's winding are preserved; only triangle order changes.
 Deterministic: ties go to the lowest triangle index.

 @param [inout] indices : "Triangle list indices"
 @param vertex_count : "Number of vertices the indices refer to"
 @require indices.len % 3 == 0 : "Indices must form whole triangles"
 @require vertex_count >= 0 && (ulong)vertex_count <= (ulong)uint::max : "Vertex count out of range"
*>
fn void optimize_vertex_cache(uint[] indices, sz vertex_count) => @pool()
{
	sz tri_count = indices.len / 3;
	if (tri_count < 2 || vertex_count == 0) return;
	foreach (i : indices) assert((sz)i < vertex_count, "Index out of range");

	// Vertex -> incident triangle lists (CSR), consumed as triangles are emitted.
	int[] remaining = alloc::new_array(tmem, int, vertex_count);
	foreach (i : indices) remaining[i]++;
	uint[] adj_start = alloc::new_array(tmem, uint, vertex_count + 1);
	for (sz v = 0; v < vertex_count; v++) adj_start[v + 1] = adj_start[v] + (uint)remaining[v];
	uint[] adj = alloc::new_array(tmem, uint, indices.len);
	uint[] fill = alloc::new_array(tmem, uint, vertex_count);
	for (sz t = 0; t < tri_count; t++)
	{
		for (sz k = 0; k < 3; k++)
		{
			uint v = indices[t * 3 + k];
			adj[adj_start[v] + fill[v]++] = (uint)t;
		}
	}

	int[] cache_pos = alloc::new_array(tmem, int, vertex_count);
	foreach (&p : cache_pos) *p = -1;
	float[] vscore = alloc::new_array(tmem, float, vertex_count);
	for (sz v = 0; v < vertex_count; v++) vscore[v] = forsyth_vertex_score(-1, remaining[v]);

	bool[] emitted = alloc::new_array(tmem, bool, tri_count);
	uint[] out = alloc::new_array(tmem, uint, indices.len);
	// Room for the cache plus the 3 vertices pushed in front before the tail is evicted.
	uint[FORSYTH_CACHE_SIZE + 3] cache;
	sz cache_len = 0;
	uint[FORSYTH_CACHE_SIZE + 3] next_cache;
	sz scan_cursor = 0;

	sz best = 0;
	float best_init_score = vscore[indices[0]] + vscore[indices[1]] + vscore[indices[2]];
	for (sz t = 1; t < tri_count; t++)
	{
		float score = vscore[indices[t * 3]] + vscore[indices[t * 3 + 1]] + vscore[indices[t * 3 + 2]];
		if (score > best_init_score)
		{
			best_init_score = score;
			best = t;
		}
	}

	for (sz emitted_count = 0; emitted_count < tri_count; emitted_count++)
	{
		uint[3] tv = { indices[best * 3], indices[best * 3 + 1], indices[best * 3 + 2] };
		out[emitted_count * 3 : 3] = tv[..];
		emitted[best] = true;

		// Drop the emitted triangle from each vertex's pending list.
		foreach (v : tv)
		{
			uint s = adj_start[v];
			uint e = s + (uint)remaining[v];
			for (uint a = s; a < e; a++)
			{
				if (adj[a] != (uint)best) continue;
				adj[a] = adj[e - 1];
				break;
			}
			remaining[v]--;
		}

		// LRU update: emitted vertices move to the front (deduplicated for degenerate tris).
		sz next_len = 0;
		next_cache[next_len++] = tv[0];
		if (tv[1] != tv[0]) next_cache[next_len++] = tv[1];
		if (tv[2] != tv[0] && tv[2] != tv[1]) next_cache[next_len++] = tv[2];
		for (sz c = 0; c < cache_len; c++)
		{
			uint v = cache[c];
			if (v != tv[0] && v != tv[1] && v != tv[2]) next_cache[next_len++] = v;
		}
		for (sz c = 0; c < next_len; c++)
		{
			uint v = next_cache[c];
			cache_pos[v] = c < FORSYTH_CACHE_SIZE ? (int)c : -1;
			vscore[v] = forsyth_vertex_score(cache_pos[v], remaining[v]);
		}
		cache_len = math::min(next_len, (sz)FORSYTH_CACHE_SIZE);
		cache[:next_len] = next_cache[:next_len];

		// Rescore triangles touched by cache changes and pick the best among them.
		float best_score = -1.0f;
		sz next_best = -1;
		for (sz c = 0; c < next_len; c++)
		{
			uint v = next_cache[c];
			uint s = adj_start[v];
			uint e = s + (uint)remaining[v];
			for (uint a = s; a < e; a++)
			{
				uint t = adj[a];
				float score = vscore[indices[t * 3]] + vscore[indices[t * 3 + 1]] + vscore[indices[t * 3 + 2]];
				if (score > best_score || (score == best_score && (sz)t < next_best))
				{
					best_score = score;
					next_best = (sz)t;
				}
			}
		}

		if (next_best < 0)
		{
			// Cache neighbourhood exhausted: restart from the next unemitted triangle.
			while (scan_cursor < tri_count && emitted[scan_cursor]) scan_cursor++;
			if (scan_cursor >= tri_count) break;
			next_best = scan_cursor;
		}
		best = next_best;
	}

	indices[..] = out[..];
}

<*
 Average cache miss ratio: vertex transforms per triangle under a FIFO cache of `cache_size`.

 `3.0` means no reuse; well-ordered smooth meshes approach `0.5`–`0.7`.

 @param [in] indices : "Triangle list indices"
 @param vertex_count : "Number of vertices the indices refer to"
 @param cache_size : "Simulated FIFO cache entries"
 @require indices.len % 3 == 0 : "Indices must form whole triangles"
 @require vertex_count >= 0 && (ulong)vertex_count <= (ulong)uint::max : "Vertex count out of range"
 @require cache_size > 0 : "Cache size must be positive"

 @return "Misses per triangle, or 0 for an empty list"
*>
fn float acmr(uint[] indices, sz vertex_count, uint cache_size = 32) => @pool()
{
	if (indices.len == 0) return 0.0f;
	// A vertex is cached while fewer than `cache_size` misses happened since it was loaded.
	ulong[] loaded_at = alloc::new_array(tmem, ulong, vertex_count);
	bool[] seen = alloc::new_array(tmem, bool, vertex_count);
	ulong misses = 0;
	foreach (i : indices)
	{
		assert((sz)i < vertex_count, "Index out of range");
		if (seen[i] && misses - loaded_at[i] < cache_size) continue;
		seen[i] = true;
		loaded_at[i] = misses++;
	}
	return (float)misses / (float)(indices.len / 3);
}
