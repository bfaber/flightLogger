
#include "flight_computer.h"

FlightComputer::FlightComputer(BMP390& barometer, ADXL375& accelerometer)
    : barometer_(barometer), accelerometer_(accelerometer) {}

bool FlightComputer::acquire(
    uint32_t timestamp_us,
    RawFlightSample& output) {

    BMP390::RawSample raw{};

    if (!barometer_.read(raw))
        return false;

    output.timestamp_us = timestamp_us;
    output.pressure_adc = raw.pressure;
    output.temperature_adc = raw.temperature;

    ADXL375::RawSample accel_raw{};
    if (!accelerometer_.read(accel_raw))
        return false;

    output.acceleration_x_adc = accel_raw.x;
    output.acceleration_y_adc = accel_raw.y;
    output.acceleration_z_adc = accel_raw.z;

    return true;
}
