#pragma once

inline float clamp(float in, float min, float max) {
    if (in < min) return min;
    if (in > max) return max;
    return in;
}

// A loop step whose dt (s) can be trusted. Zero or negative means a stalled
// timer or the first loop; 0.1 s or more means a hiccup.
inline bool plausibleStep(float dt) {
    return dt > 0 && dt < 0.1f;
}
