#include "telemetry_fields.h"

void telemetryValues(const TelemetryFrame &f, float out[TELEMETRY_FIELD_COUNT]) {
#define TELEMETRY_FIELD_VALUE(name, decimals, value) out[TELEMETRY_##name] = (value);
    TELEMETRY_FIELDS(TELEMETRY_FIELD_VALUE)
#undef TELEMETRY_FIELD_VALUE
}

TelemetryWire encodeTelemetry(const TelemetryFrame &f, uint32_t elapsedMs) {
    TelemetryWire wire;
    wire.elapsedMs = elapsedMs;
    float values[TELEMETRY_FIELD_COUNT];
    telemetryValues(f, values);
    for (int i = 0; i < TELEMETRY_FIELD_COUNT; i++) {
        wire.values[i] = values[i];
    }
    return wire;
}
