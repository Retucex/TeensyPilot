#include "telemetry_fields.h"

#define TELEMETRY_FIELD_NAME(name, decimals, value) #name,
const char *const TELEMETRY_FIELD_NAMES[TELEMETRY_FIELD_COUNT] = { TELEMETRY_FIELDS(TELEMETRY_FIELD_NAME) };
#undef TELEMETRY_FIELD_NAME

#define TELEMETRY_FIELD_DECIMAL(name, decimals, value) decimals,
const unsigned char TELEMETRY_FIELD_DECIMALS[TELEMETRY_FIELD_COUNT] = { TELEMETRY_FIELDS(TELEMETRY_FIELD_DECIMAL) };
#undef TELEMETRY_FIELD_DECIMAL

void telemetryValues(const TelemetryFrame &f, float out[TELEMETRY_FIELD_COUNT]) {
#define TELEMETRY_FIELD_VALUE(name, decimals, value) out[TELEMETRY_##name] = (value);
    TELEMETRY_FIELDS(TELEMETRY_FIELD_VALUE)
#undef TELEMETRY_FIELD_VALUE
}
