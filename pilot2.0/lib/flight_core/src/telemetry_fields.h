#pragma once

#include "flight_controller.h"
#include "telemetry_frame.h"

// The frame's fields as numbers, in field-list order.
void telemetryValues(const TelemetryFrame &f, float out[TELEMETRY_FIELD_COUNT]);

// The frame encoded for the radio.
TelemetryWire encodeTelemetry(const TelemetryFrame &f, uint32_t elapsedMs);
