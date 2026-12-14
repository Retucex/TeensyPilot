#include "pid.h"

#include "flight_math.h"

PidResult AxisPid::update(float setpoint, float measured, float gyroRate) {
    const float error = setpoint - measured;

    float errorSum = 0;
    for (int i = 0; i < HISTORY; i++) {
        errorSum += errors_[i];
    }
    errorSum = clamp(errorSum, -I_CLAMP, I_CLAMP);

    PidResult result;
    result.p = gains_.kp * error;
    result.i = gains_.ki * errorSum;
    result.d = -gains_.kd * gyroRate;
    result.output = result.p + result.i + result.d;

    errors_[next_] = error;
    next_ = (next_ + 1) % HISTORY;
    return result;
}

void AxisPid::reset() {
    for (int i = 0; i < HISTORY; i++) {
        errors_[i] = 0;
    }
}
