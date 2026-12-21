// The Zombie half of the software-in-the-loop harness (plan section 16).
//
// zombie_side.cpp is compiled against the Zombie tree (Stm32-vcu include/,
// libopeninv/include) and linked with the Zombie's own throttle.cpp,
// govlog.cpp and params.cpp. This header has no Zombie includes, so the
// harness's main file can include it next to this repo's headers.
#pragma once

#include <stdint.h>

namespace zside {

// Loads the Zombie's parameter defaults, then the tractor's governor setup
// (CLAUDE.md, 3 Nov 2026) and run mode. See zombie_side.cpp for the list.
void init();

// Writes a parameter by name with the raw fixed-point value an SDO write
// carries (value x 32), then runs the Zombie's parameter-change mapping.
// Returns nullptr, or an error for an unknown name or out-of-range value.
const char *set_raw(const char *name, int32_t raw);
bool get(const char *name, float &value);

struct Ms10Out {
    uint8_t f1d4[8];    // 0x1D4 as NissLeafMng::Task10Ms builds it
    bool    govlog;     // GovLog on: 0x4A0 and 0x4A1 were built
    bool    slow;       // 0x4A2 and 0x4A3 were built too
    bool    speed;      // speed mode in effect: 0x4A4 built (0x4A5 too if slow)
    uint8_t f4a0[8], f4a1[8], f4a2[8], f4a3[8], f4a4[8], f4a5[8];
    float   potnom;     // percent, after the governor and the ramp
};

// The driver's inputs for one tick.
//
// pedal: in torque mode, percent after the Zombie's pedal map, as before
// (the map is left out). In speed mode (throtmode 1, Zombie trees with
// src/speedmode.cpp), the pedal position in percent after calibration and
// the deadzone, which is what speed mode reads; the torque-mode request it
// falls back to (zero fade, brake) comes from the Zombie's own CalcThrottle
// on the matching pot value.
// pedal_fault: the pedal read fails (single channel out of range, or both
// channels in dual mode), so GetUserThrottleCommand returns 0.
struct Driver {
    float pedal = 100.0f;
    bool brake = false;
    bool pedal_fault = false;
};

// One Ms10Task in run mode, using the speed the previous call read. Ends, as
// the Zombie does, by reading the motor speed from the latest 0x1DA passed to
// receive_1da().
Ms10Out ms10(const Driver &drv);

// LeafINV::DecodeCAN for 0x1DA: stores the speed for the next read (and
// tells speed mode a speed frame arrived).
void receive_1da(const uint8_t d[8]);

// LeafINV::DecodeCAN for 0x55A: stores the temperatures, which reach tmpm and
// tmphs every tenth ms10() as Ms100Task copies them.
void receive_55a(const uint8_t d[8]);

// Param::dir, the direction the Zombie's shifter would set: 1 forward,
// -1 reverse, 0 neutral, 2 park.
void set_dir(int dir);

// True when the Zombie tree has speed mode (src/speedmode.cpp).
bool has_speed_mode();

// Runs the Zombie's own governor golden test inputs (test/test_throttle.cpp,
// GoldenInput) through SpeedLimitCommand as linked here, against
// test/golden_governor.h. Must run before any other governor call in the
// process. Returns the number of mismatching ticks (first in *first).
int golden_mismatches(int *first);

} // namespace zside
