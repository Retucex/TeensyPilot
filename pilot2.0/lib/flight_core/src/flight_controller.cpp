#include "flight_controller.h"

#include "setpoint.h"

StepResult FlightController::step(const PilotInput &pilot, const Attitude &attitude, const BodyRates &rates, float dt) {
    const bool armRequested = pilot.arm >= ARM_THRESHOLD;
    if (armRequested && !armed_) {
        pitch_.reset();
        roll_.reset();
        yaw_.reset();
        heading_.reset(attitude.yaw);
    }
    armed_ = armRequested;

    const float rollSetpoint = stickToAngleSetpoint(pilot.roll);
    const float pitchSetpoint = stickToAngleSetpoint(pilot.pitch);
    heading_.advance(pilot.yaw, dt);

    StepResult out;
    TelemetryFrame &frame = out.telemetry;
    frame.attitude = attitude;
    frame.rates = rates;
    frame.pilot = pilot;
    frame.pitch = pitch_.update(pitchSetpoint, attitude.pitch, rates.pitch, dt);
    frame.roll = roll_.update(rollSetpoint, attitude.roll, rates.roll, dt);

    // Yaw sees the wrapped error: the setpoint passed is the measured heading
    // plus that error, so the controller's own subtraction gives it back.
    const float yawError = heading_.error(attitude.yaw);
    frame.yaw = yaw_.update(attitude.yaw + yawError, attitude.yaw, rates.yaw, dt);

    frame.mix = computeMix(pilot.throttle, { frame.pitch.output, frame.roll.output, frame.yaw.output });
    out.motors = armed_
        ? MotorCommands{ frame.mix.fl, frame.mix.fr, frame.mix.bl, frame.mix.br }
        : MotorCommands{ ESC_STOP_US, ESC_STOP_US, ESC_STOP_US, ESC_STOP_US };
    frame.motors = out.motors;
    return out;
}
