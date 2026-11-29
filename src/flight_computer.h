
#pragma once

#include <cstdint>

#include "bmp390.h"
#include "adxl375.h"
#include "raw_flight_sample.h"

class FlightComputer {
public:
    explicit FlightComputer(BMP390& barometer, ADXL375& accelerometer);

    bool acquire(uint32_t timestamp_us,
                 RawFlightSample& sample);

private:
    BMP390& barometer_;
    ADXL375& accelerometer_;
};
