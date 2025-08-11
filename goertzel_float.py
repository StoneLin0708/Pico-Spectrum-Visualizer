from machine import Pin, ADC, PWM
from time import ticks_ms
import math
import micropython
from ulab import numpy as np

# Parameters
SAMPLE_RATE = 5000  # Hz (approx, from your loop speed)
BUFFER_SIZE = 512
TARGET_FREQS = [440, 1250, 2500]  # example frequencies in Hz

coeffs = []
for f in TARGET_FREQS:
    k = int(0.5 + (BUFFER_SIZE * f) / SAMPLE_RATE)
    omega = (2.0 * math.pi * k) / BUFFER_SIZE
    coeffs.append(2.0 * math.cos(omega))
colors = [PWM(Pin(pin_num), freq=500) for pin_num in (1, 0, 2)]
adc = ADC(29)

buffer = np.zeros(BUFFER_SIZE, dtype=np.int16)
norm = 1.0 / (BUFFER_SIZE // 2)

@micropython.native
def goertzel(samples, coeff):
    s_prev = 0.0
    s_prev2 = 0.0
    for sample in samples:
        s = sample + coeff * s_prev - s_prev2
        s_prev2 = s_prev
        s_prev = s
    power = s_prev2**2 + s_prev**2 - coeff * s_prev * s_prev2
    return power * norm

# Main loop
idx = 0
start = ticks_ms()
while True:
    buffer[idx] = adc.read_u16() >> 4  # scale to 12-bit
    idx += 1

    if idx >= BUFFER_SIZE:
        idx = 0
        # Remove DC offset
        dc_avg = np.mean(buffer)
        sig = buffer - dc_avg

        # Run Goertzel for each frequency
        for coeff, color in zip(coeffs, colors):
            mag2 = goertzel(sig, coeff) / 32
            print(mag2)
            if mag2 > 5000:
                color.duty_u16(int(mag2))
            else:
                color.duty_u16(0)

        # Debug speed
        curr = ticks_ms()
        sps = 1000 * BUFFER_SIZE / (curr - start)
        print(f"{sps:.1f} samples/sec")
        start = curr