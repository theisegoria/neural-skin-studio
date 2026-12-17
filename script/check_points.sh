#!/bin/bash
# Check a fresh v4 pair, with no game engine, GPU, or source checkout required.
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd -P)"
cd "$root"
if [[ -n "${SKIN_CLI:-}" ]]; then
    cli="$SKIN_CLI"
elif [[ -x "$root/Command Line/neural-skin" ]]; then
    cli="$root/Command Line/neural-skin"
elif [[ -x "$root/Neural Skin Studio.app/Contents/MacOS/neural-skin" ]]; then
    cli="$root/Neural Skin Studio.app/Contents/MacOS/neural-skin"
elif [[ -f "$root/Package.swift" ]]; then
    swift build -c release -j 3 --product neural-skin
    cli="$(swift build -c release --show-bin-path)/neural-skin"
else
    printf 'Set SKIN_CLI to the path of the neural-skin executable.\n' >&2
    exit 2
fi
[[ -x "$cli" && -f "$cli" ]] || { printf 'Cannot run neural-skin at %s\n' "$cli" >&2; exit 2; }
work="$(mktemp -d "${TMPDIR:-/tmp}/skin-points.XXXXXXXX")"
cleanup() {
    if [[ "$work" == */skin-points.???????? && -d "$work" ]]; then rm -rf -- "$work"; fi
}
trap cleanup EXIT
clang -std=c99 -O3 -Wall -Wextra -Werror -Wpedantic -I Runtime Runtime/check_anchors.c -o "$work/check" -lm
clang++ -x c++ -std=c++17 -O3 -Wall -Wextra -Werror -Wpedantic -I Runtime Runtime/check_anchors.c -o "$work/check-cpp" -lm
swiftc -O -swift-version 6 -warnings-as-errors -parse-as-library -I Runtime \
    Runtime/PointLoads.swift Runtime/check_anchors.swift -o "$work/check-swift"
check_point_pair() {
    local project="$1" id="$2" pair="$work/$2"
    shift 2
    "$cli" point-loads "$project" "$@" --out "$pair" > "$work/$id.json"
    "$cli" train "$project" --out "$work/$id.nskinmodel" --reactions >/dev/null
    cmp "$work/$id.nskinmodel" "$pair/Skin.nskinmodel"
    [[ -s "$pair/PointPoses.csv" ]] || { printf 'Missing posed contact checks.\n' >&2; exit 1; }
    "$work/check" "$pair/Skin.nskinmodel" "$pair/Skin.nskinanchors" "$pair/PointLoads.csv" "$pair/PointPoses.csv"
    "$work/check-cpp" "$pair/Skin.nskinmodel" "$pair/Skin.nskinanchors" "$pair/PointLoads.csv" "$pair/PointPoses.csv"
    "$work/check-swift" "$pair" "--$id"
}
check_point_pair Examples/Dents.nskinproject dents
swift Examples/PointRig.swift > "$work/Taper.gltf"
"$cli" import "$work/Taper.gltf" --out "$work/Taper.nskinproject"
check_point_pair "$work/Taper.nskinproject" taper
check_point_pair Examples/Elastic.nskinproject dynamic --vertex 559
