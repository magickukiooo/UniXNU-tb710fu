#!/bin/bash
# Standalone numeric test. Compile the production loader, excluding all other UI.
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
src="$root/tools/tb710fu-touch-suite/OPDUnlock/Plugin/OPDPinPadView.swift"
bench="$root/scripts/iris-grid/time-grid.swift"
tmp=$(mktemp -d)
trap 'rm -f "$tmp/run.swift"; rmdir "$tmp"' EXIT
sed -n '/^\/\/ MARK: - Native wallpaper backdrop/,/^\/\/ MARK: - 120 Hz/p' "$src" > "$tmp/run.swift"
cat "$bench" >> "$tmp/run.swift"
xcrun swiftc -O -parse-as-library -target arm64-apple-macos26.0 "$tmp/run.swift" -o "$1"
