#pragma once

inline float clamp(float in, float min, float max) {
    if (in < min) return min;
    if (in > max) return max;
    return in;
}
