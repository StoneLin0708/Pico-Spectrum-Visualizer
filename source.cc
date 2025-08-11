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
constexpr float ALPHA_FLOAT = 0.2f;
constexpr int32_t ALPHA_Q = (int32_t) (ALPHA_FLOAT * (1 << Q_BITS));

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

    constexpr float fc = 10.0f;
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

static constexpr inline auto fixed_mul(auto a, int64_t b)
{
    return (a >> (Q_BITS / 2)) * (b >> (Q_BITS / 2));
}

template <typename Color>
int32_t goertzel_fixed(
    Color &color, const std::array<int32_t, BUFFER_SIZE> &samples, uint start_index
)
{
    int64_t s_prev = 0;
    int64_t s_prev2 = 0;

    for (uint i = 0; i < BUFFER_SIZE; i++) {
        const auto sample = samples[(start_index + i) % BUFFER_SIZE];
        auto s = sample + fixed_mul(Color::coeff, s_prev) - s_prev2;
        s_prev2 = s_prev;
        s_prev = s;
    }
    s_prev /= BUFFER_SIZE;
    s_prev2 /= BUFFER_SIZE;
    auto power = fixed_mul(s_prev2, s_prev2) + fixed_mul(s_prev, s_prev) -
                 fixed_mul(fixed_mul(Color::coeff, s_prev), s_prev2);

    return std::sqrt(std::max<int64_t>(power, 0)) * (1 << PRE_SCALE);
}

inline constexpr int32_t compute_coefficient_q15(float freq, uint sample_rate)
{
    float k = 0.5f + (BUFFER_SIZE * freq) / sample_rate;
    float omega = (2.0f * (float) M_PI * k) / BUFFER_SIZE;
    float coeff_f = 2.0f * gcem::cos(omega);
    return (int32_t) (coeff_f * Q_SCALE);
}

template <uint FREQ_INT>
struct Color {
    static constexpr float freq = (float) FREQ_INT;
    static constexpr int32_t coeff = compute_coefficient_q15(freq, SAMPLE_RATE);
    int32_t smoothed_mag_q = 0;
};

template <uint PIN>
struct LED {
    static constexpr uint pin = PIN;
    uint slice;
    uint channel;
};

int main()
{
    stdio_init_all();

    adc_init();
    adc_gpio_init(29);
    adc_select_input(3);

    LED<0> led_r;
    LED<1> led_g;
    LED<2> led_b;

    Color<120> color_r;    // Red
    Color<320> color_rg;   // Red+Green
    Color<440> color_g;    // Green
    Color<554> color_gb;   // Green+Blue
    Color<900> color_b;    // Blue
    Color<1200> color_rb;  // Red+Blue

    auto setup_led = [](auto &led) {
        gpio_set_function(led.pin, GPIO_FUNC_PWM);
        led.slice = pwm_gpio_to_slice_num(led.pin);
        led.channel = pwm_gpio_to_channel(led.pin);
        pwm_set_wrap(led.slice, 65535);
        pwm_set_enabled(led.slice, true);
    };

    setup_led(led_r);
    setup_led(led_g);
    setup_led(led_b);

    repeating_timer_t timer;
    add_repeating_timer_us(-1000000LL / SAMPLE_RATE, sample_timer_callback, nullptr, &timer);

    auto start_time = get_absolute_time();
    uint update_count = 0;
    uint64_t compute_time_accum = 0;
    while (true) {
        if (adc_buffer.new_samples >= HOP_SIZE) {
            adc_buffer.new_samples -= HOP_SIZE;
            uint start_index = adc_buffer.write_index;
            ++update_count;

            auto compute_start = get_absolute_time();

            auto process_color = [&](auto &color) {
                auto mag = (int32_t) goertzel_fixed(color, adc_buffer.samples, start_index);
                int32_t diff = mag - color.smoothed_mag_q;
                color.smoothed_mag_q += (ALPHA_Q * diff) >> Q_BITS;
            };

            process_color(color_r);
            process_color(color_g);
            process_color(color_b);
            process_color(color_rb);
            process_color(color_rg);
            process_color(color_gb);

            auto set_led = [](auto &led, int32_t value) {
                if (value > 3000) {
                    pwm_set_chan_level(
                        led.slice,
                        led.channel,
                        std::min<uint16_t>(65535, (uint16_t) std::max<int32_t>(0, value))
                    );
                } else {
                    pwm_set_chan_level(led.slice, led.channel, 0);
                }
            };

            int32_t final_r = color_r.smoothed_mag_q + (color_rb.smoothed_mag_q >> 1) +
                              (color_rg.smoothed_mag_q >> 1);
            int32_t final_g = color_g.smoothed_mag_q + (color_rg.smoothed_mag_q >> 1) +
                              (color_gb.smoothed_mag_q >> 1);
            int32_t final_b = color_b.smoothed_mag_q + (color_rb.smoothed_mag_q >> 1) +
                              (color_gb.smoothed_mag_q >> 1);

            set_led(led_r, final_r >> 1);
            set_led(led_g, final_g >> 1);
            set_led(led_b, final_b >> 1);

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