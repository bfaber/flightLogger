#include <cstdio>
#include <cstdint>

#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "bmp390.h"
#include "flight_computer.h"
#include "flash_logger.h"
#include "status_led.h"

namespace {
    constexpr uint SDA_PIN = 6;
    constexpr uint SCL_PIN = 7;
    constexpr uint32_t SAMPLE_INTERVAL_US = 100000;
    using State = StatusLed::State;

    void initializeI2C() {
        i2c_init(i2c1, 100000);
        gpio_set_function(SDA_PIN, GPIO_FUNC_I2C);
        gpio_set_function(SCL_PIN, GPIO_FUNC_I2C);
        gpio_pull_up(SDA_PIN);
        gpio_pull_up(SCL_PIN);
    }

    void printCommands() {
        printf("\nCommands:\n"
               "  r = start recording (empty flash only)\n"
               "  e = request erase\n"
               "  Y = confirm erase\n"
               "  s = stop recording\n"
               "  d = dump recording\n"
               "  i = logger status\n"
               "  h or ? = show commands\n\n");
    }
}

int main() {
    stdio_init_all();
    StatusLed led;
    if (!led.initialize())
        printf("WARNING: Status LED unavailable.\n");
    led.set(State::Initializing);

    FlashLogger logger;
    const bool flash_ready = logger.initialize();
    BMP390 barometer(i2c1, 0x77);
    ADXL375 accelerometer(i2c1, 0x53);
    FlightComputer computer(barometer, accelerometer);
    bool sensors_ready = false;
    bool awaiting_confirmation = false;
    uint64_t recording_start_us = 0;
    absolute_time_t next_sample = get_absolute_time();
    uint32_t missed_samples = 0;
    uint32_t consecutive_misses = 0;

    auto startRecording = [&]() {
        if (!flash_ready || logger.recording() || !logger.isErased()) {
            printf("Cannot start: flash unavailable, occupied, or recording.\n");
            return;
        }
        led.set(State::Initializing);
        if (!sensors_ready) {
            initializeI2C();
            sensors_ready = barometer.initialize() && accelerometer.initialize();
        }
        uint8_t calibration[21];
        if (!sensors_ready || !barometer.readFactoryCalibration(calibration) ||
            !logger.start(calibration)) {
            sensors_ready = false;
            led.set(State::Fault);
            printf("Failed to start recording.\n");
            return;
        }
        missed_samples = 0;
        consecutive_misses = 0;
        led.set(State::Recording);
        recording_start_us = time_us_64();
        next_sample = get_absolute_time();
        printf("Recording started.\n");
    };

    if (!flash_ready)
        led.set(State::Fault);
    else if (logger.isErased())
        startRecording();
    else
        led.set(State::Recovery);

    printCommands();

    while (true) {
        const int ch = getchar_timeout_us(0);
        if (ch != PICO_ERROR_TIMEOUT) {
            if (ch == 'e' && !logger.recording()) {
                awaiting_confirmation = true;
                printf("WARNING: This will erase the old log. Send uppercase Y to confirm.\n");
            } else if (ch == 'Y' && awaiting_confirmation) {
                awaiting_confirmation = false;
                led.set(State::Initializing);
                if (logger.erase()) {
                    led.set(State::Idle);
                    printf("Flash erased. Idle until restart or r.\n");
                } else {
                    led.set(State::Fault);
                    printf("Erase failed.\n");
                }
            } else if (ch == 'r') {
                awaiting_confirmation = false;
                startRecording();
            } else if (ch == 's') {
                awaiting_confirmation = false;
                if (logger.recording()) {
                    const bool ok = logger.stop();
                    led.set(ok ? State::Recovery : State::Fault);
                    printf(ok ? "Recording stopped.\n" : "Final flash write failed.\n");
                }
            } else if (ch == 'd') {
                awaiting_confirmation = false;
                logger.dump();
            } else if (ch == 'i') {
                awaiting_confirmation = false;
                logger.printInfo();
                printf("Missed acquisitions this session: %lu\n", static_cast<unsigned long>(missed_samples));
            } else if (ch == 'h' || ch == '?') {
                awaiting_confirmation = false;
                printCommands();
            } else if (ch != '\r' && ch != '\n') {
                awaiting_confirmation = false;
            }
        }

        if (logger.recording() && time_reached(next_sample)) {
            const uint64_t now = time_us_64();
            next_sample = make_timeout_time_us(SAMPLE_INTERVAL_US);
            RawFlightSample sample{};
            if (computer.acquire(static_cast<uint32_t>(now - recording_start_us), sample)) {
                consecutive_misses = 0;
                if (!logger.append(sample)) {
                    led.set(State::Fault);
                    printf("ERROR: Logging stopped.\n");
                } else if (logger.full()) {
                    led.set(State::Recovery);
                    printf("Recording complete: flash full.\n");
                }
            } else {
                ++missed_samples;
                // A prolonged failure is different from an occasional not-ready sample.
                if (++consecutive_misses >= 20) {
                    logger.stop();
                    sensors_ready = false;
                    led.set(State::Fault);
                    printf("ERROR: Repeated acquisition failures; recording stopped.\n");
                }
            }
        } else {
            sleep_us(SAMPLE_INTERVAL_US / 100);
        }
    }
}
