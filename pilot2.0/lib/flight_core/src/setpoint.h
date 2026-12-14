#pragma once

// Pitch or roll stick pulse (µs) to an angle setpoint in degrees.
float stickToAngleSetpoint(int stickUs);

// Yaw stick pulse (µs) to a commanded turn rate in deg/s.
float stickToYawRate(int stickUs);
