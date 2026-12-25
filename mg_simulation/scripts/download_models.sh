#!/bin/bash
set -euo pipefail
MODELS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/models"
MODELS_URL="https://github.com/clearpathrobotics/clearpath_simulator/archive/refs/heads/jazzy.tar.gz"

mkdir -p "$MODELS_DIR"
if [ -n "$(find "$MODELS_DIR" -mindepth 1 -maxdepth 1 ! -name .gitkeep -print -quit)" ]; then
    echo "Models already exist at $MODELS_DIR"
    exit 0
fi

WORK_DIR="$(mktemp -d)"
trap 'rm -rf "$WORK_DIR"' EXIT

echo "Downloading clearpath_simulator jazzy models (approx 280MB)..."
wget -qO "$WORK_DIR/jazzy.tar.gz" "$MODELS_URL"
mkdir "$WORK_DIR/src"
tar -xzf "$WORK_DIR/jazzy.tar.gz" -C "$WORK_DIR/src" --strip-components=1
mv "$WORK_DIR"/src/clearpath_gz/meshes/* "$MODELS_DIR/"
echo "Models downloaded to $MODELS_DIR"
