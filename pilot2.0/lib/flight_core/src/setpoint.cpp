#include "setpoint.h"

#include "config.h"

namespace {

// Linear map of a stick pulse onto [-limit, limit], centred stick at 0. Keeps
// fractions. A pulse outside the stick range, including a lost one (0 µs),
// counts as the nearest end of it, so the result never exceeds the limit.
float stickToRange(int stickUs, float limit) {
    const int clamped = stickUs < STICK_MIN_US ? STICK_MIN_US : stickUs > STICK_MAX_US ? STICK_MAX_US : stickUs;
    const float travel = (clamped - STICK_MIN_US) / float(STICK_MAX_US - STICK_MIN_US);
    return -limit + travel * 2 * limit;
}

} // namespace

float stickToAngleSetpoint(int stickUs) {
    return -stickToRange(stickUs, MAX_TILT_ANGLE);
}

float stickToYawRate(int stickUs) {
    return stickToRange(stickUs, YAW_RATE_MAX);
}
