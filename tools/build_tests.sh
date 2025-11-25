#!/bin/bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
echo "Project root detected: $PROJECT_ROOT"

TARGET=""

for ARG in "$@"; do
    if [[ $ARG == target=* ]]; then
        TARGET="${ARG#*=}"
    fi
done

if [[ -z "$TARGET" ]]; then
    echo "Error: No target specified. Usage: ./build.sh target=foo"
    exit 1
fi

echo "Selected target: $TARGET"

BUILD_DIR="$PROJECT_ROOT/build"
mkdir -p "$BUILD_DIR"
cd "$BUILD_DIR"

cmake -DSELECTED_TARGET="$TARGET" "$PROJECT_ROOT"
make
