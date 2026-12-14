#pragma once

// The telemetry frame as it goes over the radio, shared by pilot2.0 and
// TeensyPilot.BaseRadio. Both include this file by relative path: change it
// for both ends at once.

#include <stdint.h>

// The telemetry frame's fields, in frame order: one entry per serial log
// column and per value on the wire. X(name, decimals, value): value reads the
// field from the controller's TelemetryFrame, named f; only the controller
// expands it. Add a field here and every user follows.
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

#define TELEMETRY_FIELD_NAME(name, decimals, value) #name,
static const char *const TELEMETRY_FIELD_NAMES[TELEMETRY_FIELD_COUNT] = { TELEMETRY_FIELDS(TELEMETRY_FIELD_NAME) };
#undef TELEMETRY_FIELD_NAME

#define TELEMETRY_FIELD_DECIMAL(name, decimals, value) decimals,
static const unsigned char TELEMETRY_FIELD_DECIMALS[TELEMETRY_FIELD_COUNT] = { TELEMETRY_FIELDS(TELEMETRY_FIELD_DECIMAL) };
#undef TELEMETRY_FIELD_DECIMAL

// On the wire: time since the controller started, then every field as a
// 32-bit float in field-list order, packed, little-endian (both ends' CPUs).
struct __attribute__((packed)) TelemetryWire {
    uint32_t elapsedMs;
    float values[TELEMETRY_FIELD_COUNT];
};

// The declared frame size. A field added without changing this fails the
// build at both ends.
#define TELEMETRY_WIRE_SIZE 120
static_assert(sizeof(TelemetryWire) == TELEMETRY_WIRE_SIZE, "telemetry frame size changed: update TELEMETRY_WIRE_SIZE");
