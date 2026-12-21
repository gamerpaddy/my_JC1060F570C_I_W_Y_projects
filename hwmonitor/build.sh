#!/usr/bin/env bash
# Build this project, or build and flash it. Needs ESP-IDF v6.1 (Linux / macOS).
#   ./build.sh                  build
#   ./build.sh /dev/ttyACM0     build and flash
cd "$(dirname "$0")" || exit 1
port="$1"
set --

if ! command -v idf.py >/dev/null 2>&1; then
    for dir in "$IDF_PATH" "$HOME/esp/v6.1/esp-idf" "$HOME/esp/esp-idf"; do
        if [ -n "$dir" ] && [ -f "$dir/export.sh" ]; then
            export IDF_PATH="$dir"
            . "$dir/export.sh"
            break
        fi
    done
fi
if ! command -v idf.py >/dev/null 2>&1; then
    echo "ESP-IDF v6.1 not found. Set IDF_PATH, or source export.sh first." >&2
    exit 1
fi

# esp32s31 is a preview target in v6.1
if [ -n "$port" ]; then
    exec idf.py --preview -p "$port" flash
fi
exec idf.py --preview build
