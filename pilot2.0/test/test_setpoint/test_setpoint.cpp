// Characterisation: pins stick-to-setpoint mapping exactly as pilot2.0 did it
// before extraction, with Teensy's integer map(): results round to whole
// degrees (or deg/s), and the pitch/roll sign is inverted.
#include <unity.h>
#include "setpoint.h"

void setUp() {}
void tearDown() {}

void test_centred_stick_gives_a_level_setpoint() {
    TEST_ASSERT_EQUAL_FLOAT(0, stickToAngleSetpoint(1500));
}

void test_full_deflection_gives_the_maximum_angle_inverted() {
    TEST_ASSERT_EQUAL_FLOAT(45, stickToAngleSetpoint(1000));
    TEST_ASSERT_EQUAL_FLOAT(-45, stickToAngleSetpoint(2000));
}

void test_angle_setpoint_is_rounded_to_whole_degrees() {
    TEST_ASSERT_EQUAL_FLOAT(0, stickToAngleSetpoint(1505));  // 0.45° is lost
    TEST_ASSERT_EQUAL_FLOAT(-1, stickToAngleSetpoint(1506)); // 0.54° becomes 1°
    TEST_ASSERT_EQUAL_FLOAT(1, stickToAngleSetpoint(1494));
}

void test_a_lost_pulse_maps_far_outside_the_angle_limits() {
    // pulseIn() returns 0 on timeout; the integer map extrapolates to 135°.
    TEST_ASSERT_EQUAL_FLOAT(135, stickToAngleSetpoint(0));
}

void test_centred_yaw_stick_commands_no_turn() {
    TEST_ASSERT_EQUAL_FLOAT(0, stickToYawRate(1500));
}

void test_full_yaw_stick_commands_the_maximum_turn_rate() {
    TEST_ASSERT_EQUAL_FLOAT(180, stickToYawRate(2000));
    TEST_ASSERT_EQUAL_FLOAT(-180, stickToYawRate(1000));
}

void test_yaw_rate_is_rounded_to_whole_degrees_per_second() {
    TEST_ASSERT_EQUAL_FLOAT(0, stickToYawRate(1501)); // 0.36 deg/s is lost
    TEST_ASSERT_EQUAL_FLOAT(1, stickToYawRate(1502)); // 0.72 deg/s becomes 1
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_centred_stick_gives_a_level_setpoint);
    RUN_TEST(test_full_deflection_gives_the_maximum_angle_inverted);
    RUN_TEST(test_angle_setpoint_is_rounded_to_whole_degrees);
    RUN_TEST(test_a_lost_pulse_maps_far_outside_the_angle_limits);
    RUN_TEST(test_centred_yaw_stick_commands_no_turn);
    RUN_TEST(test_full_yaw_stick_commands_the_maximum_turn_rate);
    RUN_TEST(test_yaw_rate_is_rounded_to_whole_degrees_per_second);
    return UNITY_END();
}
