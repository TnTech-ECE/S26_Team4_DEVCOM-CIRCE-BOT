#!/usr/bin/env bash
# Run ON THE PI. Packs circe_ws for a laptop into ~/circe_ws_laptop.tar.gz:
# the source tree (no build/install/log/.git), plus the CirceSoft message files
# (*_pb2.py) generated into src/circe_comm/ground/, so the laptop needs no protoc.
#
#   ~/circe_ws/laptop/make_laptop_bundle.sh
#
# Re-run after changing anything a laptop uses: laptop/, src/circe_comm/ (ground, proto),
# src/circe_description, the .rviz files.

set -eo pipefail

WS="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." && pwd)"
PARENT="$(dirname "$WS")"
NAME="$(basename "$WS")"
OUT="$HOME/circe_ws_laptop.tar.gz"
STAGE="$(mktemp -d)"
trap 'rm -rf "$STAGE"' EXIT

command -v protoc > /dev/null || { echo "protoc missing: sudo apt install protobuf-compiler" >&2; exit 1; }

# Message files: protoc 3.21 output loads with pip protobuf 4.21 through 7.x.
mkdir -p "$STAGE/$NAME/src/circe_comm/ground"
protoc --python_out="$STAGE/$NAME/src/circe_comm/ground" \
    -I "$WS/src/circe_comm/proto" \
    "$WS/src/circe_comm/proto/CirceBot2CirceSoft.proto" \
    "$WS/src/circe_comm/proto/CirceSoft2CirceBot.proto"

tar -C "$PARENT" -cf "$STAGE/bundle.tar" \
    --exclude="$NAME/build" --exclude="$NAME/install" --exclude="$NAME/log" \
    --exclude=.git --exclude=.pio --exclude=__pycache__ --exclude=.vscode \
    --exclude="$NAME/src/circe_comm/ground/link_stats*.csv" \
    --exclude="$NAME/src/circe_comm/ground/telemetry_log*.csv" \
    "$NAME"
tar -C "$STAGE" -rf "$STAGE/bundle.tar" \
    "$NAME/src/circe_comm/ground/CirceBot2CirceSoft_pb2.py" \
    "$NAME/src/circe_comm/ground/CirceSoft2CirceBot_pb2.py"
gzip -c "$STAGE/bundle.tar" > "$OUT.tmp"
mv "$OUT.tmp" "$OUT"

echo "Wrote $OUT ($(du -h "$OUT" | cut -f1)). On the laptop:"
echo "  scp circe:circe_ws_laptop.tar.gz ."
echo "  tar -xzf circe_ws_laptop.tar.gz -C ~"
