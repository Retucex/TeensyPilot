// Characterisation: pins the mix exactly as pilot2.0 computed it before
// extraction (config: bias 1.0 on every motor, output range 1000-2000 µs).
#include <unity.h>
#include "mix.h"

void setUp() {}
void tearDown() {}

static void assertMix(const Mix &m, float fl, float fr, float bl, float br) {
    TEST_ASSERT_EQUAL_FLOAT(fl, m.fl);
    TEST_ASSERT_EQUAL_FLOAT(fr, m.fr);
    TEST_ASSERT_EQUAL_FLOAT(bl, m.bl);
    TEST_ASSERT_EQUAL_FLOAT(br, m.br);
}

void test_no_correction_gives_every_motor_the_throttle() {
    assertMix(computeMix(1500, { 0, 0, 0 }), 1500, 1500, 1500, 1500);
}

void test_pitch_correction_raises_the_front_and_lowers_the_back() {
    assertMix(computeMix(1500, { 10, 0, 0 }), 1510, 1510, 1490, 1490);
}

void test_roll_correction_raises_the_right_and_lowers_the_left() {
    assertMix(computeMix(1500, { 0, 10, 0 }), 1490, 1510, 1490, 1510);
}

void test_yaw_correction_raises_one_diagonal_and_lowers_the_other() {
    assertMix(computeMix(1500, { 0, 0, 10 }), 1490, 1510, 1510, 1490);
}

void test_corrections_add_up_per_motor() {
    // fl = 1500 + 3 - 5 - 7, fr = 1500 + 3 + 5 + 7, bl = 1500 - 3 - 5 + 7, br = 1500 - 3 + 5 - 7
    assertMix(computeMix(1500, { 3, 5, 7 }), 1491, 1515, 1499, 1495);
}

void test_mix_is_limited_to_the_output_range() {
    assertMix(computeMix(1000, { 10, 0, 0 }), 1010, 1010, 1000, 1000);
    assertMix(computeMix(1995, { 10, 0, 0 }), 2000, 2000, 1985, 1985);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_no_correction_gives_every_motor_the_throttle);
    RUN_TEST(test_pitch_correction_raises_the_front_and_lowers_the_back);
    RUN_TEST(test_roll_correction_raises_the_right_and_lowers_the_left);
    RUN_TEST(test_yaw_correction_raises_one_diagonal_and_lowers_the_other);
    RUN_TEST(test_corrections_add_up_per_motor);
    RUN_TEST(test_mix_is_limited_to_the_output_range);
    return UNITY_END();
}
