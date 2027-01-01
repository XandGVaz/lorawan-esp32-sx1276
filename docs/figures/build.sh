#!/bin/sh
# Builds ../images/*.svg from the TikZ sources. Needs tectonic and pdftocairo (poppler-utils).
set -e
cd "$(dirname "$0")"
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT

for name in sync-architecture async-architecture sync-uplink async-uplink; do
    tectonic --outdir "$out" "$name.tex"
    pdftocairo -svg "$out/$name.pdf" "../images/$name.svg"
    # Without the unit, browsers read points as pixels and show the figure too small
    sed -i -E '/<svg /s/(width|height)="([0-9.]+)"/\1="\2pt"/g' "../images/$name.svg"
    # White background: the text is black and would disappear in the dark theme of GitHub
    sed -i -E '0,/<svg [^>]*>/s//&\n<rect width="100%" height="100%" fill="white"\/>/' "../images/$name.svg"
done
