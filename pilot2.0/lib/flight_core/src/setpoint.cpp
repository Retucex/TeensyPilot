#include "setpoint.h"

#include <stdint.h>

#include "config.h"

namespace {

// Teensy 4 core's integer map() (cores/teensy4/wiring.h), reproduced so the
// host computes exactly what the board does. It rounds to the nearest integer
// and corrects extrapolation for negative values. 32-bit like the Teensy's long.
int32_t teensyIntegerMap(int32_t x, int32_t in_min, int32_t in_max, int32_t out_min, int32_t out_max) {
    int32_t in_range = in_max - in_min;
    int32_t out_range = out_max - out_min;
    if (in_range == 0) return out_min + out_range / 2;
    int32_t num = (x - in_min) * out_range;
    if (out_range >= 0) {
        num += in_range / 2;
    } else {
        num -= in_range / 2;
    }
    int32_t result = num / in_range + out_min;
    if (out_range >= 0) {
        if (in_range * num < 0) return result - 1;
    } else {
        if (in_range * num >= 0) return result + 1;
    }
    return result;
}

} // namespace

float stickToAngleSetpoint(int stickUs) {
    return -teensyIntegerMap(stickUs, STICK_MIN_US, STICK_MAX_US, -MAX_TILT_ANGLE, MAX_TILT_ANGLE);
}

float stickToYawRate(int stickUs) {
    // map() converted its float limits to long, truncating; keep that.
    const int32_t maxRate = (int32_t)YAW_RATE_MAX;
    return teensyIntegerMap(stickUs, STICK_MIN_US, STICK_MAX_US, -maxRate, maxRate);
}
