#pragma once

// Heading hold: the yaw stick commands a turn rate that moves the heading
// setpoint; with the stick centred the setpoint stays where it is.
class HeadingHold {
public:
    // Holds the given heading (on the arm edge).
    void reset(float heading) { setpoint_ = heading; }

    // Moves the setpoint by the yaw stick's turn rate over dt seconds, wrapped
    // into [0, 360). A dt outside (0, 0.1) s is taken as a timer glitch and
    // leaves the setpoint unchanged.
    void advance(int yawStickUs, float dt);

    float setpoint() const { return setpoint_; }

    // Setpoint minus heading, in [-180, 180], so the correction turns the
    // short way round.
    float error(float heading) const;

private:
    float setpoint_ = 0;
};
