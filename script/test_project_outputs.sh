#!/bin/bash
# Exercise the installed CLI with disposable documents and real history links.
set -euo pipefail
umask 077
cli="${1:?pass the built CLI}"
root="$(cd "$(dirname "$0")/.." && pwd -P)"
d="$(mktemp -d)"
trap 'rm -rf "$d"' EXIT
ext=nskinproject
sample="$root/Examples/Sample.$ext"
input="$d/Input.$ext"
src="$d/Source.$ext"
edited="$d/Edited.$ext"
side="$d/Press.json"
cp "$root/Examples/Press.json" "$side"
cp "$sample" "$input"
cp "$sample" "$d/Other.$ext"
printf '\n' >> "$input"
cp "$input" "$d/original"
ln "$input" "$d/hard"
ln -s "$input" "$d/link"
ln -s "$d" "$d/folder"
refuse() {
    if "$cli" "$@" >"$d/error" 2>&1; then echo "Unexpected success: $*" >&2; exit 1; fi
    cmp "$input" "$d/original"
}
for dest in "$input" "$d/hard" "$d/link" "$d/folder/Input.$ext"; do
    refuse demo --out "$dest"
    test "$input" -ef "$dest"
done
for dest in "$input" "$d/hard" "$d/link" "$d/folder/Input.$ext"; do
    refuse export "$input" --out "$dest"
    grep -q 'is also an input' "$d/error"
    test "$input" -ef "$dest"
done
refuse export "$input" --out "$d/Other.$ext"
cmp "$d/Other.$ext" "$sample"

"$cli" history init "$input" --out "$src" >/dev/null
printf 'fixture' > "$d/asset.bin"
"$cli" history link "$src" --kind mesh --role source --file "$d/asset.bin" >/dev/null
cp "$src" "$d/snapshot"
cp "$src" "$d/Bundle.$ext"
mkdir -p "$d/Geometry/meshes" "$d/Shortcuts"
printf '{}' > "$d/Geometry/manifest.json"
printf 'fixture' > "$d/Geometry/meshes/pose.obj"
"$cli" history link "$d/Bundle.$ext" --kind mesh --role geometry --file "$d/Geometry" >/dev/null
"$cli" history undo "$d/Bundle.$ext" >/dev/null
ln -s "$d/Bundle.$ext" "$d/Shortcuts/View.$ext"
ln -s "$d/Geometry/meshes" "$d/Alias"
refuse solve "$d/Shortcuts/View.$ext" --out "$d/Alias/pose.obj"
grep -q 'linked to this project' "$d/error"
printf 'fixture' | cmp - "$d/Geometry/meshes/pose.obj"
refuse contact-cache "$d/Bundle.$ext" --out "$d/Alias" --case "$side"
grep -q 'linked to this project' "$d/error"
test ! -e "$d/Geometry/meshes/manifest.json"
for linked in "$d/asset.bin" "$d/folder/asset.bin"; do
    refuse solve "$src" --out "$linked"
    grep -q 'linked to this project' "$d/error"
    printf 'fixture' | cmp - "$d/asset.bin"
done
cp "$src" "$d/Redo.$ext"
"$cli" history undo "$d/Redo.$ext" >/dev/null
cp "$d/Redo.$ext" "$d/extensionless"
for copy in "$d/Redo.$ext" "$d/extensionless"; do
    refuse solve "$copy" --out "$d/asset.bin"
    grep -q 'linked to this project' "$d/error"
    printf 'fixture' | cmp - "$d/asset.bin"
done
"$cli" history redo "$d/Redo.$ext" >/dev/null
"$cli" contact-cache "$input" --case "$side" --out "$d/cache" >/dev/null
cp "$d/cache/contacts/0.json" "$d/case-original"
"$cli" history link "$d/Redo.$ext" --kind mesh --role collider --file "$d/cache/contacts/0.json" >/dev/null
refuse contact-cache "$d/Redo.$ext" --out "$d/cache" --case "$root/Examples/PressBoth.json"
grep -q 'different contact cache' "$d/error"
cmp "$d/cache/contacts/0.json" "$d/case-original"
edit=(contacts "$src" "$side" --out)
mkdir "$d/other"
refuse "${edit[@]}" "$d/other/Copy.$ext"
test ! -e "$d/other/Copy.$ext"
refuse "${edit[@]}" "$side"
cmp "$side" "$root/Examples/Press.json"
"$cli" "${edit[@]}" "$d/folder/Edited.$ext" >/dev/null
cp "$edited" "$d/written"
refuse "${edit[@]}" "$edited"
cmp "$edited" "$d/written"
"$cli" history verify "$edited" >"$d/check"
grep -q '"status" : "current"' "$d/check"
"$cli" history extract "$edited" --out "$d/current.$ext" >/dev/null
if cmp -s "$d/current.$ext" "$input"; then echo 'Edit had no effect' >&2; exit 1; fi
"$cli" history undo "$edited" >/dev/null
"$cli" history extract "$edited" --out "$d/undo.$ext" >/dev/null
cmp "$d/undo.$ext" "$input"
"$cli" history redo "$edited" >/dev/null
"$cli" history extract "$edited" --out "$d/after-redo.$ext" >/dev/null
cmp "$d/after-redo.$ext" "$d/current.$ext"
# A second identical edit must leave the last meaningful edit as the undo target.
"$cli" contacts "$edited" "$side" --out "$d/Again.$ext" >/dev/null
"$cli" history undo "$d/Again.$ext" >/dev/null
"$cli" history extract "$d/Again.$ext" --out "$d/previous.$ext" >/dev/null
cmp "$d/previous.$ext" "$input"
cmp "$src" "$d/snapshot"
cmp "$input" "$d/original"
printf 'fixture' | cmp - "$d/asset.bin"
echo "Verified $ext output safety, linked asset and exact undo/redo."
