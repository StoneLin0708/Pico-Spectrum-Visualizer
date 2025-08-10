#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "gcem/include/gcem.hpp"
#include "hardware/adc.h"
#include "hardware/pwm.h"
#include "pico/stdlib.h"

constexpr uint BUFFER_SIZE = 256;
constexpr uint HOP_SIZE = 200;
constexpr uint Q_BITS = 14;
constexpr uint32_t Q_SCALE = 1 << Q_BITS;
constexpr uint SAMPLE_RATE = 20000;
constexpr uint PRE_SCALE = 8;

struct ADCBuffer {
    std::array<int32_t, BUFFER_SIZE> samples;
    uint write_index = 0;
    std::atomic<uint> new_samples = 0;
    int32_t x_prev = 0;
    int32_t y_prev = 0;
};

ADCBuffer adc_buffer;

constexpr int32_t compute_hpf_alpha(float fc, uint sample_rate, uint q_bits)
{
    float alpha_f =
        (1.0f / (2.0f * M_PI * fc)) / ((1.0f / (float) sample_rate) + (1.0f / (2.0f * M_PI * fc)));
    return (int32_t) (alpha_f * (1 << q_bits));
}

bool sample_timer_callback(repeating_timer_t *rt)
{
    const int32_t raw = adc_read() >> 1;

    constexpr float fc = 100.0f;
    constexpr int HP_Q = 15;
    constexpr int32_t alpha_q15 = compute_hpf_alpha(fc, SAMPLE_RATE, HP_Q);

    const int32_t y = ((alpha_q15 * (adc_buffer.y_prev + raw - adc_buffer.x_prev)) >> HP_Q);
    adc_buffer.x_prev = raw;
    adc_buffer.y_prev = y;

    const int32_t y_fixed = (int32_t) (y) * (1 << (Q_BITS - PRE_SCALE));

    adc_buffer.samples[adc_buffer.write_index] = y_fixed;
    adc_buffer.write_index = (adc_buffer.write_index + 1) % BUFFER_SIZE;
    adc_buffer.new_samples++;

    return true;
}

static inline int32_t fixed_mul(int32_t a, int32_t b)
{
    return (a >> (Q_BITS / 2)) * (b >> (Q_BITS / 2));
}

int32_t goertzel_fixed(
    const std::array<int32_t, BUFFER_SIZE> &samples, uint start_index, int32_t coeff_f
)
{
    int64_t s_prev = 0;
    int64_t s_prev2 = 0;

    for (uint i = 0; i < BUFFER_SIZE; i++) {
        const auto sample = samples[(start_index + i) % BUFFER_SIZE];
        int64_t s = sample + fixed_mul(coeff_f, s_prev) - s_prev2;
        s_prev2 = s_prev;
        s_prev = s;
    }
    s_prev /= BUFFER_SIZE;
    s_prev2 /= BUFFER_SIZE;
    int64_t power = fixed_mul(s_prev2, s_prev2) + fixed_mul(s_prev, s_prev) -
                    fixed_mul(fixed_mul(coeff_f, s_prev), s_prev2);

    return std::sqrt(std::max<int64_t>(power, 0)) * (1 << PRE_SCALE);
}

inline constexpr int32_t compute_coefficient_q15(float freq, uint sample_rate)
{
    float k = 0.5f + (BUFFER_SIZE * freq) / sample_rate;
    float omega = (2.0f * (float) M_PI * k) / BUFFER_SIZE;
    float coeff_f = 2.0f * gcem::cos(omega);
    return (int32_t) (coeff_f * Q_SCALE);
}

int main()
{
    stdio_init_all();

    adc_init();
    adc_gpio_init(29);
    adc_select_input(3);

    struct LED {
        uint pin;
        float freq;
        uint slice;
        uint channel;
        int32_t coeff;
        float smoothed_mag = 0.0f;
    };
    std::array<LED, 3> leds{LED{1, 150.0f}, LED{0, 800.0f}, LED{2, 1200.0f}};
    for (auto &led : leds) {
        gpio_set_function(led.pin, GPIO_FUNC_PWM);
        led.slice = pwm_gpio_to_slice_num(led.pin);
        led.channel = pwm_gpio_to_channel(led.pin);
        pwm_set_wrap(led.slice, 65535);
        pwm_set_enabled(led.slice, true);
        led.coeff = compute_coefficient_q15(led.freq, SAMPLE_RATE);
    }

    repeating_timer_t timer;
    add_repeating_timer_us(-1000000LL / SAMPLE_RATE, sample_timer_callback, nullptr, &timer);

    constexpr float ALPHA = 0.2f;

    auto start_time = get_absolute_time();
    uint update_count = 0;
    uint64_t compute_time_accum = 0;
    while (true) {
        if (adc_buffer.new_samples >= HOP_SIZE) {
            adc_buffer.new_samples -= HOP_SIZE;
            uint start_index = adc_buffer.write_index;
            ++update_count;

            auto compute_start = get_absolute_time();

            for (auto &led : leds) {
                auto mag = (float) goertzel_fixed(adc_buffer.samples, start_index, led.coeff);

                // if (update_count % 16 == 0)
                //     printf("LED %d: Frequency: %.1f Hz, Magnitude: %.2f\n", led.pin, led.freq,
                //     mag);

                led.smoothed_mag += ALPHA * (mag - led.smoothed_mag);

                if (led.smoothed_mag > 3000.0f) {
                    pwm_set_chan_level(
                        led.slice,
                        led.channel,
                        std::min<uint16_t>(65535, (uint16_t) led.smoothed_mag)
                    );
                } else {
                    pwm_set_chan_level(led.slice, led.channel, 0);
                }
            }

            auto now = get_absolute_time();
            auto compute_time = absolute_time_diff_us(compute_start, now);
            float updates_per_sec = 1000000.0f / absolute_time_diff_us(start_time, now);
            compute_time_accum += compute_time;
            if (update_count % 16 == 0) {
                printf(
                    "Updates/sec: %.1f, Compute time: %lld us\n",
                    updates_per_sec,
                    compute_time_accum / 16
                );
                compute_time_accum = 0;
            }

            start_time = now;
        }
    }
}