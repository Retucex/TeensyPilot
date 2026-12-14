#include "setpoint.h"

#include "config.h"

namespace {

// Linear map of a stick pulse onto [-limit, limit], centred stick at 0. Keeps
// fractions; like map(), it does not limit a pulse outside the stick range.
float stickToRange(int stickUs, float limit) {
    const float travel = (stickUs - STICK_MIN_US) / float(STICK_MAX_US - STICK_MIN_US);
    return -limit + travel * 2 * limit;
}

} // namespace

float stickToAngleSetpoint(int stickUs) {
    return -stickToRange(stickUs, MAX_TILT_ANGLE);
}

float stickToYawRate(int stickUs) {
    return stickToRange(stickUs, YAW_RATE_MAX);
}
