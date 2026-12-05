#include "status_led.h"
#include "status_led.pio.h"
#include "hardware/clocks.h"
#include "pico/stdlib.h"

bool StatusLed::initialize() {
    constexpr uint pin = 16;
    if (!pio_can_add_program(pio_, &status_led_program))
        return false;
    sm_ = pio_claim_unused_sm(pio_, false);
    if (sm_ < 0)
        return false;
    const uint offset = pio_add_program(pio_, &status_led_program);
    auto config = status_led_program_get_default_config(offset);
    sm_config_set_sideset_pins(&config, pin);
    sm_config_set_out_shift(&config, false, true, 24);
    sm_config_set_fifo_join(&config, PIO_FIFO_JOIN_TX);
    sm_config_set_clkdiv(&config, float(clock_get_hz(clk_sys)) / 8000000.0f);
    pio_gpio_init(pio_, pin);
    pio_sm_set_consecutive_pindirs(pio_, sm_, pin, 1, true);
    pio_sm_init(pio_, sm_, offset, &config);
    pio_sm_set_enabled(pio_, sm_, true);
    return true;
}

void StatusLed::set(State state) {
    if (sm_ < 0)
        return;
    uint8_t r = 0, g = 0, b = 0;
    constexpr uint8_t level = 12;
    switch (state) {
        case State::Initializing: b = level; break;
        case State::Recording: g = level; break;
        case State::Recovery: r = b = level; break;
        case State::Idle: r = g = level; break;
        case State::Fault: r = level; break;
    }
    // WS2812 expects GRB, most significant bit first.
    pio_sm_put_blocking(pio_, sm_, (uint32_t(g) << 24) |
                       (uint32_t(r) << 16) | (uint32_t(b) << 8));
    sleep_us(350); // Allow transmission and reset/latch interval.
}
