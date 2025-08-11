#!/bin/bash
picotool reboot -f -u
sleep 1 # Wait for the Pico to reboot
picotool uf2 convert build/release/PicoTest.elf build/release/main.uf2
picotool load build/release/main.uf2
picotool reboot

if [[ "$OSTYPE" == "darwin"* ]]; then
    killall NotificationCenter
fi