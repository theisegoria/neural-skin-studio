#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p build
work="$(mktemp -d "$PWD/build/parity.XXXXXXXX")"
swift build -c release --product neural-skin
cli="$(swift build -c release --show-bin-path)/neural-skin"
"$cli" demo --out "$work/arm.nskinproject"
"$cli" train "$work/arm.nskinproject" --out "$work/arm.nskinmodel"
clang -O2 -std=c99 -Wall -Wextra -Werror Runtime/example.c -o "$work/example"
"$work/example" "$work/arm.nskinmodel"
clang -O2 -fobjc-arc -framework Foundation -framework Metal Runtime/check_metal.m -o "$work/compare"
"$work/compare" "$work/arm.nskinmodel"
"$cli" evaluate "$work/arm.nskinproject"
"$cli" train "$work/arm.nskinproject" --out "$work/dynamic.nskinmodel" --energy --dynamics --self-contact
"$work/example" "$work/dynamic.nskinmodel"
"$work/compare" "$work/dynamic.nskinmodel"
"$cli" cloth "$work/arm.nskinproject" --out "$work/surface" --energy --dynamics --self-contact
test -s "$work/surface/manifest.json"
test -s "$work/surface/body.vertices.f32"
"$cli" evaluate "$work/arm.nskinproject" --energy
