// Characterisation: pins heading hold exactly as pilot2.0 did it before
// extraction. The yaw stick's turn rate (whole deg/s, from the integer map)
// is integrated into the heading setpoint, which wraps into [0, 360). A step
// whose dt is not in (0, 0.1) s leaves the setpoint where it is.
#include <unity.h>
#include "heading_hold.h"

void setUp() {}
void tearDown() {}

static const int CENTRED = 1500;
static const int FULL_RIGHT = 2000;   // +180 deg/s
static const int FULL_LEFT = 1000;    // -180 deg/s

void test_arming_holds_the_current_heading() {
    HeadingHold hold;
    hold.reset(123.5f);
    TEST_ASSERT_EQUAL_FLOAT(123.5f, hold.setpoint());
}

void test_centred_stick_keeps_the_setpoint() {
    HeadingHold hold;
    hold.reset(90);
    for (int n = 0; n < 100; n++) hold.advance(CENTRED, 0.01f);
    TEST_ASSERT_EQUAL_FLOAT(90, hold.setpoint());
}

void test_stick_turns_the_setpoint_at_the_commanded_rate() {
    HeadingHold hold;
    hold.reset(90);
    hold.advance(FULL_RIGHT, 0.05f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 99, hold.setpoint());   // 90 + 180 * 0.05
    hold.advance(FULL_LEFT, 0.05f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 90, hold.setpoint());
}

void test_setpoint_wraps_past_north_turning_right() {
    HeadingHold hold;
    hold.reset(359);
    hold.advance(FULL_RIGHT, 2.0f / 180);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1, hold.setpoint());
}

void test_setpoint_wraps_past_north_turning_left() {
    HeadingHold hold;
    hold.reset(1);
    hold.advance(FULL_LEFT, 2.0f / 180);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 359, hold.setpoint());
}

void test_step_with_implausible_dt_is_ignored() {
    HeadingHold hold;
    hold.reset(90);
    hold.advance(FULL_RIGHT, 0);       // first loop, or a stalled timer
    hold.advance(FULL_RIGHT, -0.01f);
    hold.advance(FULL_RIGHT, 0.1f);    // a 100 ms hiccup
    TEST_ASSERT_EQUAL_FLOAT(90, hold.setpoint());
}

void test_error_takes_the_short_way_round() {
    HeadingHold hold;
    hold.reset(1);
    TEST_ASSERT_EQUAL_FLOAT(2, hold.error(359));
    hold.reset(359);
    TEST_ASSERT_EQUAL_FLOAT(-2, hold.error(1));
}

void test_pushed_off_heading_gives_an_error_back_towards_the_setpoint() {
    HeadingHold hold;
    hold.reset(90);
    hold.advance(CENTRED, 0.01f);
    TEST_ASSERT_EQUAL_FLOAT(90, hold.setpoint());
    TEST_ASSERT_EQUAL_FLOAT(-10, hold.error(100));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_arming_holds_the_current_heading);
    RUN_TEST(test_centred_stick_keeps_the_setpoint);
    RUN_TEST(test_stick_turns_the_setpoint_at_the_commanded_rate);
    RUN_TEST(test_setpoint_wraps_past_north_turning_right);
    RUN_TEST(test_setpoint_wraps_past_north_turning_left);
    RUN_TEST(test_step_with_implausible_dt_is_ignored);
    RUN_TEST(test_error_takes_the_short_way_round);
    RUN_TEST(test_pushed_off_heading_gives_an_error_back_towards_the_setpoint);
    return UNITY_END();
}
