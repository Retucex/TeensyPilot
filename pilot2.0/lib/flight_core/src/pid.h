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
// Keeps pilot2.0's behaviour as it was before extraction:
// - the "integral" is the sum of the last HISTORY errors, clamped to
//   ±I_CLAMP, with no time scaling;
// - the D term is -kd times the gyro rate, not the error's derivative.
class AxisPid {
public:
    static constexpr int HISTORY = 10;

    explicit AxisPid(const PidGains &gains) : gains_(gains) {}

    // One controller step. The integral reads the history before this
    // step's error is stored.
    PidResult update(float setpoint, float measured, float gyroRate);

    // Forgets the error history (on the arm edge).
    void reset();

private:
    PidGains gains_;
    float errors_[HISTORY] = {};
    int next_ = 0;
};
