#pragma once

// Tunables and the pin map. No Arduino headers here: the flight core and the
// native tests include this file on the host.

// ── Pin Assignments ─────────────────────────────────────────────────────────
// Motors
constexpr int BACK_LEFT_MOTOR_SIGNAL   = 36;
constexpr int BACK_RIGHT_MOTOR_SIGNAL  = 37;
constexpr int FRONT_LEFT_MOTOR_SIGNAL  = 28;
constexpr int FRONT_RIGHT_MOTOR_SIGNAL = 29;

// RC Channels
constexpr int CHANNEL1_SIGNAL = 9; // Roll
constexpr int CHANNEL2_SIGNAL = 8; // Pitch
constexpr int CHANNEL3_SIGNAL = 7; // Throttle
constexpr int CHANNEL4_SIGNAL = 6; // Yaw
constexpr int CHANNEL5_SIGNAL = 5; // Mode
constexpr int CHANNEL6_SIGNAL = 4; // Arm

// Radio
constexpr int RFM95_CS  = 24;
constexpr int RFM95_RST = 25;
constexpr int RFM95_INT = 26;
constexpr float RF95_FREQ = 434.0f;

// ── Arming ──────────────────────────────────────────────────────────────────
constexpr int ARM_THRESHOLD = 1900; // µs on the arm switch channel
constexpr float ESC_STOP_US = 1000; // µs sent to every ESC while Disarmed and from power-up

// ── Attitude Control ────────────────────────────────────────────────────────
struct PidGains {
    float kp;
    float ki;
    float kd;
};

constexpr PidGains PITCH_GAINS = { 0.5f, 0.1f, 0.05f };
constexpr PidGains ROLL_GAINS  = { 0.5f, 0.1f, 0.05f };
constexpr PidGains YAW_GAINS   = { 0.5f, 0.1f, 0.05f };

// RC stick pulse range, µs
constexpr int STICK_MIN_US = 1000;
constexpr int STICK_MAX_US = 2000;

constexpr int MAX_TILT_ANGLE = 45; // degrees, pitch and roll at full stick deflection
constexpr float I_CLAMP      = 50.0f; // deg·s, limit on each axis's integral
constexpr float YAW_RATE_MAX = 180.0f; // deg/s at full stick deflection

// ── Mix ─────────────────────────────────────────────────────────────────────
enum MotorIndex { FL = 0, FR, BL, BR, MOTOR_COUNT };
constexpr float MOTOR_BIAS[MOTOR_COUNT] = { 1.0f, 1.0f, 1.0f, 1.0f }; // indexed by MotorIndex
constexpr float THROTTLE_OFFSET = 0;
constexpr float CLAMP_MIN = 1000;
constexpr float CLAMP_MAX = 2000;
