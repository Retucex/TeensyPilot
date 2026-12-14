#pragma once

#include "config.h"
#include "heading_hold.h"
#include "mix.h"
#include "pid.h"

// The pilot's stick and switch pulses, in µs, one per RC channel.
struct PilotInput {
    int roll;      // channel 1
    int pitch;     // channel 2
    int throttle;  // channel 3
    int yaw;       // channel 4
    int mode;      // channel 5, read but not used yet
    int arm;       // channel 6, the arm switch
};

// Angles in degrees.
struct Attitude {
    float pitch;
    float roll;
    float yaw;
};

// Angular velocity from the gyroscope, in deg/s.
struct BodyRates {
    float pitch;
    float roll;
    float yaw;
};

// The output sent to each motor, in µs.
struct MotorCommands {
    float fl;
    float fr;
    float bl;
    float br;
};

// One snapshot of the controller's state, for the radio and the serial log.
struct TelemetryFrame {
    Attitude attitude;
    BodyRates rates;
    PidResult pitch;
    PidResult roll;
    PidResult yaw;
    PilotInput pilot;
    Mix mix;
    MotorCommands motors;
};

struct StepResult {
    MotorCommands motors;
    TelemetryFrame telemetry;
};

// The flight core's one entry point. Owns the axis controllers, heading hold
// and the arming state. Starts Disarmed.
class FlightController {
public:
    // One control step. On the step that becomes Armed, it clears every axis's
    // history and holds the current heading. While Armed the motor commands
    // follow the mix; while Disarmed every motor command is stop.
    StepResult step(const PilotInput &pilot, const Attitude &attitude, const BodyRates &rates, float dt);

    bool armed() const { return armed_; }

private:
    AxisPid pitch_{ PITCH_GAINS };
    AxisPid roll_{ ROLL_GAINS };
    AxisPid yaw_{ YAW_GAINS };
    HeadingHold heading_;
    bool armed_ = false;
};
