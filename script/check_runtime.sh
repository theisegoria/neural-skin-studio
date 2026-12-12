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
