# https://github.com/orgs/micropython/discussions/12899#discussioncomment-7496020
#!/usr/bin/python3
# -*- coding: UTF-8 -*-
# vim:fileencoding=UTF-8:ts=4

from array import array
from machine import ADC
from time import ticks_ms, ticks_diff, sleep_ms


def measure(data):
    index = 0
    adc = ADC(ADC.CORE_TEMP)
    f = adc.read_u16
    t0 = ticks_ms()
    while index < NUM:
        data[index] = f()
        index += 1
    t1 = ticks_ms()
    td_µs = ticks_diff(t1, t0) * 1e3
    print(f'{td_µs/NUM:6.2f} µs/conversion   {1e6/td_µs*NUM:6.0f} sps')
    sleep_ms(20)


@micropython.native
def measure_native(data):
    index = 0
    adc = ADC(ADC.CORE_TEMP)
    f = adc.read_u16
    t0 = ticks_ms()
    while index < NUM:
        data[index] = f()
        index += 1
    t1 = ticks_ms()
    td_µs = ticks_diff(t1, t0) * 1e3
    print(f'{td_µs/NUM:6.2f} µs/conversion   {1e6/td_µs*NUM:6.0f} sps')
    sleep_ms(20)


@micropython.viper
def measure_viper(data):
    d: ptr16 = ptr16(data)
    _num: int = int(NUM)
    index: int = 0
    adc = ADC(ADC.CORE_TEMP)
    f = adc.read_u16
    t0: int = ticks_ms()
    while index < _num:
        d[index] = int(f())
        index += 1
    t1: int = ticks_ms()
    td_µs = ticks_diff(t1, t0) * 1e3
    print(f'{td_µs/NUM:6.2f} µs/conversion   {1e6/td_µs*NUM:6.0f} sps')
    sleep_ms(20)


NUM = const(10_000)
data = array('H', (0 for _ in range(NUM)))
print('start')
measure(data)
measure_native(data)
measure_viper(data)
