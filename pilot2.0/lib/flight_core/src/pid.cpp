#include "pid.h"

#include "flight_math.h"

PidResult AxisPid::update(float setpoint, float measured, float gyroRate, float dt) {
    const float error = setpoint - measured;

    PidResult result;
    result.p = gains_.kp * error;
    result.i = gains_.ki * integral_;
    result.d = -gains_.kd * gyroRate;
    result.output = result.p + result.i + result.d;

    if (plausibleStep(dt)) {
        integral_ = clamp(integral_ + error * dt, -I_CLAMP, I_CLAMP);
    }
    return result;
}
