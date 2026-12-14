#include <unity.h>
#include "config.h"

void setUp() {}
void tearDown() {}

// Per-axis gains start equal to the shared values pilot2.0 flew with (KP 0.5, KI 0.1, KD 0.05).
void test_every_axis_starts_with_the_baseline_gains() {
    const PidGains axes[] = { PITCH_GAINS, ROLL_GAINS, YAW_GAINS };
    for (const PidGains &g : axes) {
        TEST_ASSERT_EQUAL_FLOAT(0.5f, g.kp);
        TEST_ASSERT_EQUAL_FLOAT(0.1f, g.ki);
        TEST_ASSERT_EQUAL_FLOAT(0.05f, g.kd);
    }
}

void test_mixer_bias_is_neutral_on_every_motor() {
    for (int m = 0; m < MOTOR_COUNT; m++) {
        TEST_ASSERT_EQUAL_FLOAT(1.0f, MOTOR_BIAS[m]);
    }
}

void test_clamps_match_the_baseline() {
    TEST_ASSERT_EQUAL_FLOAT(1000.0f, CLAMP_MIN);
    TEST_ASSERT_EQUAL_FLOAT(2000.0f, CLAMP_MAX);
    TEST_ASSERT_EQUAL_FLOAT(50.0f, I_CLAMP);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, THROTTLE_OFFSET);
    TEST_ASSERT_EQUAL_FLOAT(180.0f, YAW_RATE_MAX);
}

// ESCs read 0 µs as a lost signal, not as stop; ~1000 µs is the stop pulse.
void test_stop_is_a_valid_esc_pulse() {
    TEST_ASSERT_EQUAL_FLOAT(1000.0f, ESC_STOP_US);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_every_axis_starts_with_the_baseline_gains);
    RUN_TEST(test_mixer_bias_is_neutral_on_every_motor);
    RUN_TEST(test_clamps_match_the_baseline);
    RUN_TEST(test_stop_is_a_valid_esc_pulse);
    return UNITY_END();
}
