#include "heading_hold.h"

#include "angle_wrap.h"
#include "setpoint.h"

void HeadingHold::advance(int yawStickUs, float dt) {
    if (dt > 0 && dt < 0.1f) {
        setpoint_ = wrapHeading(setpoint_ + stickToYawRate(yawStickUs) * dt);
    }
}

float HeadingHold::error(float heading) const {
    return wrapAngleError(setpoint_ - heading);
}
