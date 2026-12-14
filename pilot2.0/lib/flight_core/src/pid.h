#pragma once

#include "config.h"

// The P, I and D terms of one axis and their sum.
struct PidResult {
    float p;
    float i;
    float d;
    float output;
};

// The attitude controller for one axis (pitch, roll or yaw), with its own gains.
//
// The integral is error x dt, accumulated in deg·s and limited to ±I_CLAMP, so
// the same error held for the same time gives the same integral at any loop
// rate. The D term is -kd times the gyro rate, not the error's derivative.
class AxisPid {
public:
    explicit AxisPid(const PidGains &gains) : gains_(gains) {}

    // One controller step over dt seconds. The I term uses the integral up to
    // the previous step; this step's error is added after. A dt outside
    // (0, 0.1) s adds nothing.
    PidResult update(float setpoint, float measured, float gyroRate, float dt);

    // Clears the integral (on the arm edge).
    void reset() { integral_ = 0; }

private:
    PidGains gains_;
    float integral_ = 0;
};
