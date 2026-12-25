#!/bin/bash
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
PYTHON="${OSCOK_MEDIAPIPE_PYTHON:-/opt/homebrew/bin/python3}"
VENV="${OSCOK_MEDIAPIPE_VENV:-$ROOT/build-mediapipe-venv}"
MODEL_DIR="$ROOT/build-mediapipe/models"
MODEL="$MODEL_DIR/pose_landmarker_full.task"
MODEL_URL="https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_full/float16/latest/pose_landmarker_full.task"
MODEL_SHA256="4eaa5eb7a98365221087693fcc286334cf0858e2eb6e15b506aa4a7ecdcec4ad"

if [ ! -x "$PYTHON" ]; then
    echo "Homebrew Python not found at $PYTHON; install it with: brew install python" >&2
    exit 1
fi
"$PYTHON" -m venv "$VENV"
"$VENV/bin/python" -m pip install --upgrade pip
"$VENV/bin/python" -m pip install -r "$HERE/requirements.txt"
mkdir -p "$MODEL_DIR"
if [ ! -f "$MODEL" ]; then
    echo "Downloading MediaPipe pose_landmarker_full model..."
    curl -fL --retry 3 "$MODEL_URL" -o "$MODEL"
fi
ACTUAL="$(shasum -a 256 "$MODEL" | cut -d' ' -f1)"
if [ "$ACTUAL" != "$MODEL_SHA256" ]; then
    echo "Model checksum mismatch: $MODEL" >&2
    exit 1
fi
echo "MediaPipe environment ready: $VENV"
echo "Model verified: $MODEL"
