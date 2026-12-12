#pragma once

// Brings a heading in degrees into [0, 360), correcting by at most one turn.
float wrapHeading(float degrees);

// Brings an angle error in degrees into [-180, 180], correcting by at most one
// turn, so the controller turns the short way round.
float wrapAngleError(float degrees);
