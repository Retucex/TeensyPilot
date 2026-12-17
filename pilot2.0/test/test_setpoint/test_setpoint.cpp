// Stick-to-setpoint mapping: linear, keeping fractions of a degree (or deg/s),
// with the pitch/roll sign inverted, clamped to the stick range.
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

void test_angle_setpoint_keeps_fractions_of_a_degree() {
    // One µs of stick is 0.09°; the sign is inverted.
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.36f, stickToAngleSetpoint(1496));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.45f, stickToAngleSetpoint(1505));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.54f, stickToAngleSetpoint(1506));
}

void test_a_lost_pulse_gives_the_maximum_angle_not_beyond() {
    // pulseIn() returns 0 on timeout; it reads as full deflection.
    TEST_ASSERT_EQUAL_FLOAT(45, stickToAngleSetpoint(0));
}

void test_a_pulse_beyond_the_stick_range_gives_the_angle_limit() {
    TEST_ASSERT_EQUAL_FLOAT(-45, stickToAngleSetpoint(2010));
    TEST_ASSERT_EQUAL_FLOAT(45, stickToAngleSetpoint(990));
}

void test_centred_yaw_stick_commands_no_turn() {
    TEST_ASSERT_EQUAL_FLOAT(0, stickToYawRate(1500));
}

void test_full_yaw_stick_commands_the_maximum_turn_rate() {
    TEST_ASSERT_EQUAL_FLOAT(180, stickToYawRate(2000));
    TEST_ASSERT_EQUAL_FLOAT(-180, stickToYawRate(1000));
}

void test_yaw_rate_keeps_fractions_of_a_degree_per_second() {
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.36f, stickToYawRate(1501));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.72f, stickToYawRate(1502));
}

void test_a_yaw_pulse_beyond_the_stick_range_gives_the_rate_limit() {
    TEST_ASSERT_EQUAL_FLOAT(180, stickToYawRate(2010));
    TEST_ASSERT_EQUAL_FLOAT(-180, stickToYawRate(990));
    TEST_ASSERT_EQUAL_FLOAT(-180, stickToYawRate(0));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_centred_stick_gives_a_level_setpoint);
    RUN_TEST(test_full_deflection_gives_the_maximum_angle_inverted);
    RUN_TEST(test_angle_setpoint_keeps_fractions_of_a_degree);
    RUN_TEST(test_a_lost_pulse_gives_the_maximum_angle_not_beyond);
    RUN_TEST(test_a_pulse_beyond_the_stick_range_gives_the_angle_limit);
    RUN_TEST(test_centred_yaw_stick_commands_no_turn);
    RUN_TEST(test_full_yaw_stick_commands_the_maximum_turn_rate);
    RUN_TEST(test_yaw_rate_keeps_fractions_of_a_degree_per_second);
    RUN_TEST(test_a_yaw_pulse_beyond_the_stick_range_gives_the_rate_limit);
    return UNITY_END();
}
