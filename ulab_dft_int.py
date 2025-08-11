from machine import Pin, ADC, PWM
import math
from time import ticks_ms
import micropython
try:
    from ulab import numpy as np
    from ulab import scipy
except ImportError:
    import numpy as np
    import scipy.special


@micropython.native
def main():
    colors = [
        PWM(Pin(1, Pin.OUT), freq=500),
        PWM(Pin(0, Pin.OUT), freq=500),
        PWM(Pin(2, Pin.OUT), freq=500)
    ]

    adc = ADC(29)

    buffer_size_bits = 9
    BUFFER_SIZE = int(1) << buffer_size_bits
    fixpoint_res = 8
    dt0 = np.int16
    freqs = [128, 256, 512]
    freqs = [16, 64, 256]
    coss = [
        np.array(
            [
                int(math.cos(-2 * math.pi * f * n / BUFFER_SIZE) * fixpoint_res)
                for n in range(BUFFER_SIZE)
            ],
            dtype=dt0
        )
        for f in freqs
    ]

    buffer = np.array([0] * BUFFER_SIZE, dtype=np.uint16)
    idx = 0
    dc_sum = 0
    dc_avg = 0
    cc = 0
    start = ticks_ms()
    while True:
        reading = adc.read_u16()
        dc_sum = dc_sum + reading - buffer[idx]
        buffer[idx] = reading

        idx = (idx + 1) % BUFFER_SIZE
        cc += 1

        if idx == 0:
            dc_avg = int(dc_sum) >> buffer_size_bits

            for cos, color in zip(coss, colors):
                magnitude = np.mean((buffer - dc_avg) * cos)
                if magnitude > 5000:
                    color.duty_u16(max(int(min(65535, magnitude)), 0))
                else:
                    color.duty_u16(0)
            curr = ticks_ms()
            if curr - start > 100:
                print(f'{cc * 1000 / (curr - start):7.1f} op/s')
                cc = 0
                start = curr
            # print(f'{magnitude:7.1f} {dc_sum:10d} {dc_avg:5d} {reading:6d} {reading - dc_avg:6d}')


main()
