#include "mix.h"

#include "config.h"
#include "flight_math.h"

Mix computeMix(float throttle, const AxisCorrections &corrections) {
    const float base = throttle + THROTTLE_OFFSET;
    const float pitch = corrections.pitch;
    const float roll = corrections.roll;
    const float yaw = corrections.yaw;
    return {
        clamp((base + pitch - roll - yaw) * MOTOR_BIAS[FL], CLAMP_MIN, CLAMP_MAX),
        clamp((base + pitch + roll + yaw) * MOTOR_BIAS[FR], CLAMP_MIN, CLAMP_MAX),
        clamp((base - pitch - roll + yaw) * MOTOR_BIAS[BL], CLAMP_MIN, CLAMP_MAX),
        clamp((base - pitch + roll - yaw) * MOTOR_BIAS[BR], CLAMP_MIN, CLAMP_MAX),
    };
}
