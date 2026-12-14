// Characterisation: pins angle wrapping exactly as pilot2.0 did it before
// extraction. Both wraps correct by at most one turn.
#include <unity.h>
#include "angle_wrap.h"

void setUp() {}
void tearDown() {}

void test_heading_inside_a_turn_is_unchanged() {
    TEST_ASSERT_EQUAL_FLOAT(0, wrapHeading(0));
    TEST_ASSERT_EQUAL_FLOAT(10, wrapHeading(10));
}

void test_heading_past_north_wraps_into_one_turn() {
    TEST_ASSERT_EQUAL_FLOAT(0, wrapHeading(360));
    TEST_ASSERT_EQUAL_FLOAT(10, wrapHeading(370));
    TEST_ASSERT_EQUAL_FLOAT(359, wrapHeading(-1));
}

void test_heading_wrap_corrects_by_at_most_one_turn() {
    TEST_ASSERT_EQUAL_FLOAT(360, wrapHeading(720));
}

void test_angle_error_takes_the_short_way_round() {
    TEST_ASSERT_EQUAL_FLOAT(-2, wrapAngleError(358));
    TEST_ASSERT_EQUAL_FLOAT(2, wrapAngleError(-358));
    TEST_ASSERT_EQUAL_FLOAT(10, wrapAngleError(10));
}

void test_angle_error_keeps_both_half_turn_ends() {
    TEST_ASSERT_EQUAL_FLOAT(180, wrapAngleError(180));
    TEST_ASSERT_EQUAL_FLOAT(-180, wrapAngleError(-180));
}

void test_angle_error_wrap_corrects_by_at_most_one_turn() {
    TEST_ASSERT_EQUAL_FLOAT(180, wrapAngleError(540));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_heading_inside_a_turn_is_unchanged);
    RUN_TEST(test_heading_past_north_wraps_into_one_turn);
    RUN_TEST(test_heading_wrap_corrects_by_at_most_one_turn);
    RUN_TEST(test_angle_error_takes_the_short_way_round);
    RUN_TEST(test_angle_error_keeps_both_half_turn_ends);
    RUN_TEST(test_angle_error_wrap_corrects_by_at_most_one_turn);
    return UNITY_END();
}
