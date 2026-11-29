
#pragma once

#include <cstdint>

struct RawFlightSample {
    uint32_t timestamp_us;
    uint32_t pressure_adc;
    uint32_t temperature_adc;
    int16_t acceleration_x_adc;
    int16_t acceleration_y_adc;
    int16_t acceleration_z_adc;
};

static_assert(sizeof(RawFlightSample) == 20);
