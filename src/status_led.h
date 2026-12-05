#pragma once
#include <cstdint>
#include "hardware/pio.h"

class StatusLed {
public:
    enum class State { Initializing, Recording, Recovery, Idle, Fault };
    bool initialize();
    void set(State state);
private:
    PIO pio_ = pio0;
    int sm_ = -1;
};
