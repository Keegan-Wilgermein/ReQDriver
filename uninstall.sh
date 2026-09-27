#!/bin/sh
# Removes ReQ.driver and restarts CoreAudio. Needs admin rights.
set -e
sudo rm -rf /Library/Audio/Plug-Ins/HAL/ReQ.driver
sudo killall coreaudiod
echo "Removed ReQ.driver"
