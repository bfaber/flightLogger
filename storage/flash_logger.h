
#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "hardware/flash.h"
#include "raw_flight_sample.h"

class FlashLogger {
public:
    static constexpr uint32_t HEADER_BYTES = 16; // Metadata prefix for log and data pages
    static constexpr uint32_t REGION_SIZE = 64 * 1024;
    // The flash region is at the end of flash, so that it doesn't overlap with the firmware.
    // REGION_OFFSET is REGION_SIZE bytes before the end of flash.
    static constexpr uint32_t REGION_OFFSET =
        PICO_FLASH_SIZE_BYTES - REGION_SIZE;

    static constexpr uint32_t SAMPLES_PER_PAGE = (FLASH_PAGE_SIZE - HEADER_BYTES) / sizeof(RawFlightSample);
    static constexpr uint32_t MAX_PAGES =
        REGION_SIZE / FLASH_PAGE_SIZE - 1;
    
    static_assert(REGION_SIZE % FLASH_SECTOR_SIZE == 0);
    static_assert(REGION_SIZE < PICO_FLASH_SIZE_BYTES);
    static_assert(REGION_OFFSET % FLASH_SECTOR_SIZE == 0);
    static_assert(HEADER_BYTES < FLASH_PAGE_SIZE);
    static_assert(SAMPLES_PER_PAGE > 0);
    static_assert(std::is_trivially_copyable_v<RawFlightSample>);
    static_assert(
        FlashLogger::HEADER_BYTES +
        FlashLogger::SAMPLES_PER_PAGE *
            sizeof(RawFlightSample) <= FLASH_PAGE_SIZE);


    bool initialize();
    bool erase();
    bool isErased() const;
    bool start(const uint8_t (&calibration)[21]);
    bool full() const { return next_page_ > MAX_PAGES; }
    bool append(const RawFlightSample& sample);
    bool stop();

    void dump() const;
    void printInfo() const;

    bool recording() const { return recording_; }

private:
    bool commitPage();
    bool programPage(uint32_t page_index,
                     const uint8_t* data);
    void preparePage();
    uint32_t scanPages() const;

    uint8_t page_[FLASH_PAGE_SIZE]{};

    uint32_t next_page_ = 1;
    uint32_t committed_samples_ = 0;
    uint32_t buffered_samples_ = 0;

    bool recording_ = false;
    bool available_ = false;
};
