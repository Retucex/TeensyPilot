#pragma once

#include "flight_controller.h"

// The telemetry frame's fields, in frame order: one entry per serial log
// column. X(name, decimals, value) where value reads the field from a
// TelemetryFrame named f. Add a field here and every user follows.
#define TELEMETRY_FIELDS(X)                    \
    X(pitch,       4, f.attitude.pitch)        \
    X(roll,        4, f.attitude.roll)         \
    X(yaw,         4, f.attitude.yaw)          \
    X(pitch_rate,  4, f.rates.pitch)           \
    X(roll_rate,   4, f.rates.roll)            \
    X(yaw_rate,    4, f.rates.yaw)             \
    X(pitch_p,     4, f.pitch.p)               \
    X(pitch_i,     4, f.pitch.i)               \
    X(pitch_d,     4, f.pitch.d)               \
    X(roll_p,      4, f.roll.p)                \
    X(roll_i,      4, f.roll.i)                \
    X(roll_d,      4, f.roll.d)                \
    X(yaw_p,       4, f.yaw.p)                 \
    X(yaw_i,       4, f.yaw.i)                 \
    X(yaw_d,       4, f.yaw.d)                 \
    X(roll_in,     0, f.pilot.roll)            \
    X(pitch_in,    0, f.pilot.pitch)           \
    X(throttle_in, 0, f.pilot.throttle)        \
    X(yaw_in,      0, f.pilot.yaw)             \
    X(mode_in,     0, f.pilot.mode)            \
    X(arm_in,      0, f.pilot.arm)             \
    X(mix_fl,      4, f.mix.fl)                \
    X(mix_fr,      4, f.mix.fr)                \
    X(mix_bl,      4, f.mix.bl)                \
    X(mix_br,      4, f.mix.br)                \
    X(cmd_fl,      4, f.motors.fl)             \
    X(cmd_fr,      4, f.motors.fr)             \
    X(cmd_bl,      4, f.motors.bl)             \
    X(cmd_br,      4, f.motors.br)

#define TELEMETRY_FIELD_ENUM(name, decimals, value) TELEMETRY_##name,
enum TelemetryField { TELEMETRY_FIELDS(TELEMETRY_FIELD_ENUM) TELEMETRY_FIELD_COUNT };
#undef TELEMETRY_FIELD_ENUM

extern const char *const TELEMETRY_FIELD_NAMES[TELEMETRY_FIELD_COUNT];
extern const unsigned char TELEMETRY_FIELD_DECIMALS[TELEMETRY_FIELD_COUNT];

// The frame's fields as numbers, in field-list order.
void telemetryValues(const TelemetryFrame &f, float out[TELEMETRY_FIELD_COUNT]);
