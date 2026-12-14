#pragma once

// Per-axis corrections from the attitude controllers.
struct AxisCorrections {
    float pitch;
    float roll;
    float yaw;
};

// One output per motor, in µs, before the armed check is applied.
struct Mix {
    float fl;
    float fr;
    float bl;
    float br;
};

// Combines throttle (µs) with the corrections, applies each motor's bias,
// and limits each output to the configured range.
Mix computeMix(float throttle, const AxisCorrections &corrections);
