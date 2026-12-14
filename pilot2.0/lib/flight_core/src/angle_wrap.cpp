#include "angle_wrap.h"

float wrapHeading(float degrees) {
    if (degrees >= 360) degrees -= 360;
    if (degrees < 0)    degrees += 360;
    return degrees;
}

float wrapAngleError(float degrees) {
    if (degrees > 180)  degrees -= 360;
    if (degrees < -180) degrees += 360;
    return degrees;
}
