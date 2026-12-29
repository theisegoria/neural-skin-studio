#!/bin/bash
# Validate the fast and elastic contact APIs using the same exported models.
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd -P)"
cd "$root"
case "${1:-}" in
    ""|--metal) ;;
    *) printf 'Usage: %s [--metal]\n' "$0" >&2; exit 2 ;;
esac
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
work="$(mktemp -d "${TMPDIR:-/tmp}/skin-elastic.XXXXXXXX")"
cleanup() {
    if [[ "$work" == */skin-elastic.???????? && -d "$work" ]]; then rm -rf -- "$work"; fi
}
trap cleanup EXIT
clang -std=c99 -O3 -Wall -Wextra -Werror -Wpedantic Runtime/check_elastic.c -o "$work/check" -lm
if [[ "${1:-}" == --metal ]]; then
    clang -O2 -fobjc-arc -framework Foundation -framework Metal Runtime/check_metal.m -o "$work/metal"
fi
for variant in Dents Elastic Posed Fold; do
    project="Examples/$variant.nskinproject"
    dest="$work/$variant"
    mode=--elastic-dents
    if [[ "$variant" == Dents ]]; then
        seed=142857
        "$cli" export-elastic "$project" --out "$dest"
        "$cli" train "$project" --out "$work/control.nskinmodel" --dents --force
    elif [[ "$variant" == Elastic ]]; then
        seed=22877
        "$cli" export-elastic "$project" --out "$dest" --reactions
        "$cli" train "$project" --out "$work/control.nskinmodel" --reactions --force
    else
        seed=761
        project="Examples/Dents.nskinproject"
        mode=--posed-dents
        if [[ "$variant" == Fold ]]; then
            mode=--guard-folds
            seed=772381
        fi
        "$cli" export-elastic "$project" --out "$dest" "$mode"
        "$cli" train "$project" --out "$work/control.nskinmodel" --dents --guard-volume --force
    fi
    model="$dest/Skin.nskinmodel"
    table="$dest/Skin.nskinpatch"
    cmp "$model" "$work/control.nskinmodel"
    printf '%s, seed %s, standard model bytes unchanged\n' "$variant" "$seed"
    wc -c "$model" "$table"
    "$cli" check-dents "$project" "$mode" --patch-out "$work/spheres.bin" --seed "$seed" >"$work/spheres.json"
    "$cli" check-dents "$project" "$mode" --capsule-out "$work/capsules.bin" --seed "$seed" >"$work/capsules.json"
    "$work/check" "$model" "$table" "$work/spheres.bin" "$work/capsules.bin"
    if [[ "${1:-}" == --metal ]]; then
        "$work/metal" "$model" "$table" --eight
        "$work/metal" "$model" "$table" "$work/spheres.bin"
        "$work/metal" "$model" "$table" "$work/capsules.bin"
    fi
done
