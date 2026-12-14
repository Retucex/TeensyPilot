// The serial log's columns come from the telemetry frame's one field list.
#include <string.h>
#include <unity.h>
#include "telemetry_fields.h"

void setUp() {}
void tearDown() {}

static int columnOf(const char *name) {
    for (int i = 0; i < TELEMETRY_FIELD_COUNT; i++) {
        if (strcmp(TELEMETRY_FIELD_NAMES[i], name) == 0) return i;
    }
    return -1;
}

void test_columns_follow_the_frame() {
    const char *expected[] = {
        "pitch", "roll", "yaw", "pitch_rate", "roll_rate", "yaw_rate",
        "pitch_p", "pitch_i", "pitch_d", "roll_p", "roll_i", "roll_d", "yaw_p", "yaw_i", "yaw_d",
        "roll_in", "pitch_in", "throttle_in", "yaw_in", "mode_in", "arm_in",
        "mix_fl", "mix_fr", "mix_bl", "mix_br", "cmd_fl", "cmd_fr", "cmd_bl", "cmd_br",
    };
    TEST_ASSERT_EQUAL_INT(sizeof(expected) / sizeof(expected[0]), TELEMETRY_FIELD_COUNT);
    for (int i = 0; i < TELEMETRY_FIELD_COUNT; i++) {
        TEST_ASSERT_EQUAL_STRING(expected[i], TELEMETRY_FIELD_NAMES[i]);
    }
}

void test_motor_columns_are_in_frame_order() {
    TEST_ASSERT_TRUE(columnOf("mix_fl") < columnOf("mix_fr"));
    TEST_ASSERT_TRUE(columnOf("mix_fr") < columnOf("mix_bl"));
    TEST_ASSERT_TRUE(columnOf("mix_bl") < columnOf("mix_br"));
    TEST_ASSERT_TRUE(columnOf("cmd_fl") < columnOf("cmd_fr"));
    TEST_ASSERT_TRUE(columnOf("cmd_fr") < columnOf("cmd_bl"));
    TEST_ASSERT_TRUE(columnOf("cmd_bl") < columnOf("cmd_br"));
}

void test_each_column_holds_its_frame_field() {
    TelemetryFrame f = {};
    f.attitude = { 1, 2, 3 };
    f.rates = { 4, 5, 6 };
    f.pitch = { 7, 8, 9, 0 };
    f.roll = { 10, 11, 12, 0 };
    f.yaw = { 13, 14, 15, 0 };
    f.pilot = { 1100, 1200, 1300, 1400, 1500, 1600 };
    f.mix = { 1610, 1620, 1630, 1640 };
    f.motors = { 1710, 1720, 1730, 1740 };
    float v[TELEMETRY_FIELD_COUNT];
    telemetryValues(f, v);
    TEST_ASSERT_EQUAL_FLOAT(3, v[columnOf("yaw")]);
    TEST_ASSERT_EQUAL_FLOAT(5, v[columnOf("roll_rate")]);
    TEST_ASSERT_EQUAL_FLOAT(8, v[columnOf("pitch_i")]);
    TEST_ASSERT_EQUAL_FLOAT(15, v[columnOf("yaw_d")]);
    TEST_ASSERT_EQUAL_FLOAT(1100, v[columnOf("roll_in")]);
    TEST_ASSERT_EQUAL_FLOAT(1600, v[columnOf("arm_in")]);
    TEST_ASSERT_EQUAL_FLOAT(1620, v[columnOf("mix_fr")]);
    TEST_ASSERT_EQUAL_FLOAT(1730, v[columnOf("cmd_bl")]);
}

void test_pilot_input_columns_print_as_whole_numbers() {
    TEST_ASSERT_EQUAL_INT(0, TELEMETRY_FIELD_DECIMALS[columnOf("throttle_in")]);
    TEST_ASSERT_EQUAL_INT(4, TELEMETRY_FIELD_DECIMALS[columnOf("pitch")]);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_columns_follow_the_frame);
    RUN_TEST(test_motor_columns_are_in_frame_order);
    RUN_TEST(test_each_column_holds_its_frame_field);
    RUN_TEST(test_pilot_input_columns_print_as_whole_numbers);
    return UNITY_END();
}
