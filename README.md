# Pico Spectrum Visualizer

Real-time audio spectrum visualizer for Raspberry Pi Pico

## Hardware
- Raspberry Pi Pico
- Audio input on GPIO29 (ADC3)
- RGB LED outputs on GPIO0, GPIO1, GPIO2


## Implementation
- **Sampling rate**: ADC sampling at 20kHz
- **Visualization**: PWM LED output for visual frequency indication
- **Goertzel Algorithm**: Efficient single-frequency DFT
- **GCEM**: compile-time calculations

## Build and Flash
- **pico-sdk** is required to build this project
- **picotool** is required to flash the firmware
```bash
./build.sh
./flash.sh
```
