#!/bin/sh
# Installs build/ReQ.driver and restarts CoreAudio. Needs admin rights.
set -e
cd "$(dirname "$0")"
if [ ! -d build/ReQ.driver ]; then
    echo "Build it first: make" >&2
    exit 1
fi
# Gatekeeper won't let CoreAudio load a driver that isn't signed and notarized.
if ! spctl --assess --type install build/ReQ.driver 2>/dev/null; then
    echo "build/ReQ.driver isn't notarized, so Gatekeeper will block it. Run: make notarize" >&2
    exit 1
fi
sudo rm -rf /Library/Audio/Plug-Ins/HAL/ReQ.driver
sudo cp -R build/ReQ.driver /Library/Audio/Plug-Ins/HAL/
sudo killall coreaudiod
echo "Installed ReQ.driver"
