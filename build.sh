#!/usr/bin/env bash
set -e

SKETCH_DIR="./melt"
FQBN="esp32:esp32:esp32"
BUILD_DIR="$SKETCH_DIR/build"
ARDUINO_CLI="flatpak run --filesystem=/run/media --command=/app/arduino-ide/resources/app/lib/backend/resources/arduino-cli cc.arduino.IDE2"

echo "==> Generating compile_commands.json for clangd..."
$ARDUINO_CLI compile --fqbn "$FQBN" --only-compilation-database --build-path "$BUILD_DIR" "$SKETCH_DIR"
cp "$BUILD_DIR/compile_commands.json" "$SKETCH_DIR/"
cp "$BUILD_DIR/compile_commands.json" .

echo "==> Compiling firmware in $SKETCH_DIR for Elegoo ESP32 DevBoard V1..."
$ARDUINO_CLI compile --fqbn "$FQBN" --build-path "$BUILD_DIR" "$SKETCH_DIR"

# Optional: Flash board if --upload (or -u) is passed
if [[ "$1" == "--upload" || "$1" == "-u" ]]; then
    PORT="${2:-/dev/ttyUSB0}"
    echo "==> Uploading to ESP32 on $PORT..."
    $ARDUINO_CLI upload --fqbn "$FQBN" --port "$PORT" --input-dir "$BUILD_DIR" "$SKETCH_DIR"
fi

echo "==> Done!"
