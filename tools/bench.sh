#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BIN="${1:-$ROOT_DIR/build/release/kiln}"
TMP_DIR="$(mktemp -d /tmp/kiln-bench-XXXXXX)"
trap 'rm -rf "$TMP_DIR"' EXIT

if [[ ! -x "$BIN" ]]; then
	echo "error: kiln binary not found or not executable at: $BIN" >&2
	echo "build it first with: c3c build --safe=no -O3 -g0 --output-dir ./build/release --obj-out ./build/release/obj" >&2
	exit 1
fi

measure_cmd() {
	local label="$1"
	shift
	local out_file="$TMP_DIR/time.out"
	local t0 t1 ms rss_kb rss_mb
	t0=$(date +%s%N)
	if command -v /usr/bin/time >/dev/null 2>&1; then
		/usr/bin/time -f "%M" -o "$out_file" "$@" >/dev/null 2>&1
		rss_kb=$(cat "$out_file")
	else
		"$@" >/dev/null 2>&1
		rss_kb=0
	fi
	t1=$(date +%s%N)
	ms=$(( (t1 - t0) / 1000000 ))
	if [[ "$rss_kb" -gt 0 ]]; then
		rss_mb=$(awk "BEGIN { printf \"%.1f MB\", $rss_kb / 1024.0 }")
	else
		rss_mb="n/a"
	fi
	printf "%-38s %6d ms   RSS: %s\n" "$label" "$ms" "$rss_mb"
}

echo "=== kiln release benchmark ==="
echo "Binary : $BIN ($(du -h "$BIN" | awk '{print $1}'))"
echo "CPU    : $(nproc) threads ($(grep -m1 'model name' /proc/cpuinfo 2>/dev/null | cut -d: -f2- | xargs || uname -m))"
echo ""

echo "--- Cold Start (avg of 10 runs) ---"
t0=$(date +%s%N)
for _ in $(seq 1 10); do
	"$BIN" --version >/dev/null
done
t1=$(date +%s%N)
printf "%-38s %6.2f ms\n" "kiln --version" "$(awk "BEGIN { printf \"%.2f\", ($t1 - $t0) / 10000000.0 }")"

t0=$(date +%s%N)
for _ in $(seq 1 10); do
	"$BIN" spec --topic core >/dev/null
done
t1=$(date +%s%N)
printf "%-38s %6.2f ms\n" "kiln spec --topic core" "$(awk "BEGIN { printf \"%.2f\", ($t1 - $t0) / 10000000.0 }")"
echo ""

echo "--- Examples: Geometry Build + Inspect --lint ---"
for ex in crate sword pillar flange golem; do
	measure_cmd "build $ex.kiln (unbaked)" \
		"$BIN" build "$ROOT_DIR/examples/$ex.kiln" --out "$TMP_DIR/$ex-raw.glb"
done
echo ""

echo "--- Examples: 512px PBR Bake + GLB + 4-View GGX Preview ---"
for ex in crate sword pillar flange golem; do
	measure_cmd "bake 512 + preview $ex.kiln" \
		"$BIN" bake "$ROOT_DIR/examples/$ex.kiln" --res 512 \
		--out "$TMP_DIR/$ex-512.glb" --preview "$TMP_DIR/$ex-512.png" --view quad
done
for ex in crate golem; do
	measure_cmd "bake 512 --merge $ex.kiln" \
		"$BIN" bake "$ROOT_DIR/examples/$ex.kiln" --res 512 --merge \
		--out "$TMP_DIR/$ex-512-merged.glb" --preview "$TMP_DIR/$ex-512-merged.png" --view quad
done
echo ""

echo "--- Examples: 1024px PBR Bake + Auto Colliders ---"
for ex in crate flange golem; do
	measure_cmd "bake 1024 + collider auto $ex.kiln" \
		"$BIN" bake "$ROOT_DIR/examples/$ex.kiln" --res 1024 --collider auto \
		--out "$TMP_DIR/$ex-1024.glb"
done
echo ""

echo "--- Spec Topic Sizes (MCP progressive loading) ---"
total_bytes=0
for topic in core modeling booleans sculpt selectors curves deform materials presets uv expressions mcp; do
	b=$("$BIN" spec --topic "$topic" | wc -c)
	w=$("$BIN" spec --topic "$topic" | wc -w)
	total_bytes=$((total_bytes + b))
	printf "  %-12s %5d bytes (%3d words)\n" "$topic" "$b" "$w"
done
printf "  %-12s %5d bytes total across 12 topics\n" "TOTAL" "$total_bytes"
