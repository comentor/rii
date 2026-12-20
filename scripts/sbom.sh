#!/usr/bin/env bash
# A CycloneDX 1.5 bill of materials per crate of the Rust workspace, collected in out/sbom/ (run by `pixi run -e supply sbom`).
set -euo pipefail
cd "$(dirname "$0")/../fleet"
cargo cyclonedx --format json --spec-version 1.5
mkdir -p ../out/sbom
for f in */*.cdx.json; do
  cp "$f" "../out/sbom/$(basename "$f")"
  rm "$f"
done
ls ../out/sbom
