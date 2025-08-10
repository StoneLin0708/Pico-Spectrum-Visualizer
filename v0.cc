#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <numeric>

#include "hardware/adc.h"
#include "hardware/pwm.h"
#include "hardware/timer.h"
#include "pico/stdlib.h"

constexpr uint BUFFER_SIZE = 1024;

struct ADCBuffer {
    std::array<int16_t, BUFFER_SIZE> samples;
    uint index = 0;
    std::atomic_bool full = false;
};

bool sample_timer_callback(repeating_timer_t *rt)
{
    auto buffer = (ADCBuffer *) rt->user_data;
    buffer->samples[buffer->index++] = adc_read() >> 3;
    if (buffer->index >= buffer->samples.size()) {
        buffer->index = 0;
        buffer->full = true;
    }
    return true;
}

float goertzel(const int16_t *samples, float coeff, int16_t offset)
{
    float norm_factor = 1.0f / (BUFFER_SIZE / 2);
    float s_prev = 0.0f;
    float s_prev2 = 0.0f;
    for (size_t i = 0; i < BUFFER_SIZE; ++i) {
        float s = samples[i] - offset + coeff * s_prev - s_prev2;
        s_prev2 = s_prev;
        s_prev = s;
    }
    float power = s_prev2 * s_prev2 + s_prev * s_prev - coeff * s_prev * s_prev2;
    return power * norm_factor;
}


inline float compute_coefficient(float freq, uint sample_rate, uint buffer_size)
{
    float k = 0.5f + (buffer_size * freq) / sample_rate;
    float omega = (2.0f * (float) M_PI * k) / buffer_size;
    return 2.0f * cosf(omega);
}

int main()
{
    stdio_init_all();

    adc_init();
    adc_gpio_init(29);
    adc_select_input(3);

    constexpr uint SAMPLE_RATE = 20000;
    struct LED {
        uint pin;
        float freq;
        uint slice;
        uint channel;
        float coeff;
    };
    std::array<LED, 3> leds{LED{1, 320.0f}, LED{0, 2500.0f}, LED{2, 5000.0f}};
    for (int i = 0; i < leds.size(); ++i) {
        gpio_set_function(leds[i].pin, GPIO_FUNC_PWM);
        leds[i].slice = pwm_gpio_to_slice_num(leds[i].pin);
        leds[i].channel = pwm_gpio_to_channel(leds[i].pin);
        pwm_set_wrap(leds[i].slice, 65535);
        pwm_set_enabled(leds[i].slice, true);
        leds[i].coeff = compute_coefficient(leds[i].freq, SAMPLE_RATE, BUFFER_SIZE);
    }

    repeating_timer_t timer;

    ADCBuffer adc_buffer;
    add_repeating_timer_us(1000000 / SAMPLE_RATE, sample_timer_callback, &adc_buffer, &timer);

    auto start_time = get_absolute_time();
    while (true) {
        if (adc_buffer.full == false) continue;

        auto compute_start = get_absolute_time();
        adc_buffer.full = false;
        auto dc_avg =
            std::accumulate(adc_buffer.samples.begin(), adc_buffer.samples.end(), int32_t{0}) /
            BUFFER_SIZE;
        for (auto &led : leds) {
            float mag2 = goertzel(adc_buffer.samples.data(), led.coeff, dc_avg);
            // printf("Freq %.1f Hz: %.2f\n", led.config.freq, mag2);
            if (mag2 > 3000.0f) {
                pwm_set_chan_level(led.slice, led.channel, (uint16_t) fminf(mag2, 65535.0f));
            } else {
                pwm_set_chan_level(led.slice, led.channel, 0);
            }
        }

        auto now = get_absolute_time();
        int64_t elapsed_ms = absolute_time_diff_us(start_time, now) / 1000;
        auto compute_time = absolute_time_diff_us(compute_start, now);
        float sps = (1000.0f * BUFFER_SIZE) / elapsed_ms;
        printf("Sample rate: %.1f sps, Compute time: %lld us\n", sps, compute_time);
        start_time = now;
    }
}