#include "heading_hold.h"

#include "angle_wrap.h"
#include "flight_math.h"
#include "setpoint.h"

void HeadingHold::advance(int yawStickUs, float dt) {
    if (plausibleStep(dt)) {
        setpoint_ = wrapHeading(setpoint_ + stickToYawRate(yawStickUs) * dt);
    }
}

float HeadingHold::error(float heading) const {
    return wrapAngleError(setpoint_ - heading);
}
