#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p build
swift test -j 3
swift build -j 3
cli="$(swift build --show-bin-path)/neural-skin"
example="$PWD/Examples/Sample.nskinproject"
work="$(mktemp -d "$PWD/build/check.XXXXXXXX")"
"$cli" demo --out "$work/Sample.nskinproject"
cmp "$example" "$work/Sample.nskinproject"
"$cli" inspect "$example"
"$cli" preview "$example"
"$cli" export "$example" --out "$work/Baked.nskinmodel"
test -s "$work/Baked.nskinmodel" || test -d "$work/Baked.nskinmodel"
./script/build_and_run.sh --build
app="$PWD/build/Build/Products/Debug/Neural Skin Studio.app"
open -n -g -a "$app" --env "STUDIO_SMOKE_RESULT=$work/render.txt" "$work/Sample.nskinproject"
for ((i=0;i<180;i++)); do
    if test -s "$work/render.txt" && test -s "$work/render.txt.pid"; then
        pid="$(cat "$work/render.txt.pid")"
        if ! kill -0 "$pid" 2>/dev/null; then
            cat "$work/render.txt"
            grep -q 'Sample: Metal frame completed' "$work/render.txt"
            echo 'Verified test application exit.'
            exit 0
        fi
    fi
    sleep 0.5
done
echo 'Sample rendering or application shutdown timed out.' >&2
exit 1
