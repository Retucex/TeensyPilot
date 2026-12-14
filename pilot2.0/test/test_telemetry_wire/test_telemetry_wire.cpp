// The radio encoding shared with the base radio: what the controller sends,
// the base radio decodes field for field.
#include <string.h>
#include <unity.h>
#include "telemetry_fields.h"

void setUp() {}
void tearDown() {}

static TelemetryFrame sampleFrame() {
    TelemetryFrame f = {};
    f.attitude = { 1.5f, -2.25f, 359.75f };
    f.rates = { 4, -5, 6 };
    f.pitch = { 7, 8, 9, 24 };
    f.roll = { 10, 11, 12, 33 };
    f.yaw = { 13, 14, 15, 42 };
    f.pilot = { 1100, 1200, 1300, 1400, 1500, 1600 };
    f.mix = { 1610.5f, 1620, 1630, 1640 };
    f.motors = { 1000, 1000, 1000, 1000 };
    return f;
}

void test_encoded_frame_has_the_declared_size() {
    TEST_ASSERT_EQUAL_INT(TELEMETRY_WIRE_SIZE, sizeof(TelemetryWire));
    TEST_ASSERT_EQUAL_INT(4 + 4 * TELEMETRY_FIELD_COUNT, TELEMETRY_WIRE_SIZE);
}

void test_base_radio_decodes_every_field_the_controller_sent() {
    const TelemetryFrame f = sampleFrame();
    const TelemetryWire sent = encodeTelemetry(f, 123456);

    // Over the air: bytes only.
    uint8_t air[TELEMETRY_WIRE_SIZE];
    memcpy(air, &sent, sizeof(air));
    TelemetryWire received;
    memcpy(&received, air, sizeof(received));

    float expected[TELEMETRY_FIELD_COUNT];
    telemetryValues(f, expected);
    TEST_ASSERT_EQUAL_UINT32(123456, received.elapsedMs);
    for (int i = 0; i < TELEMETRY_FIELD_COUNT; i++) {
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(expected[i], received.values[i], TELEMETRY_FIELD_NAMES[i]);
    }
    TEST_ASSERT_EQUAL_FLOAT(359.75f, received.values[TELEMETRY_yaw]);
    TEST_ASSERT_EQUAL_FLOAT(1610.5f, received.values[TELEMETRY_mix_fl]);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_encoded_frame_has_the_declared_size);
    RUN_TEST(test_base_radio_decodes_every_field_the_controller_sent);
    return UNITY_END();
}
