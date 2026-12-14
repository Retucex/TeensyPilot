// Characterisation: pins the per-axis PID exactly as pilot2.0 computed it
// before extraction. The "integral" is the clamped sum of the last 10 errors,
// read before this sample's error is stored, with no time scaling; the D term
// is the gyro rate times -kd, not the error's derivative.
#include <unity.h>
#include "pid.h"

void setUp() {}
void tearDown() {}

static const PidGains GAINS = { 0.5f, 0.1f, 0.05f };

void test_first_sample_has_no_integral() {
    AxisPid pid(GAINS);
    PidResult r = pid.update(10, 0, 0);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, r.p);   // 0.5 * (10 - 0)
    TEST_ASSERT_EQUAL_FLOAT(0.0f, r.i);   // history still empty
    TEST_ASSERT_EQUAL_FLOAT(0.0f, r.d);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, r.output);
}

void test_error_is_setpoint_minus_measured() {
    AxisPid pid(GAINS);
    TEST_ASSERT_EQUAL_FLOAT(-1.5f, pid.update(2, 5, 0).p);   // 0.5 * (2 - 5)
}

void test_integral_sums_previous_errors_without_time_scaling() {
    AxisPid pid(GAINS);
    pid.update(10, 0, 0);
    pid.update(10, 0, 0);
    PidResult r = pid.update(10, 0, 0);
    TEST_ASSERT_EQUAL_FLOAT(2.0f, r.i);   // 0.1 * (10 + 10)
    TEST_ASSERT_EQUAL_FLOAT(7.0f, r.output);
}

void test_integral_window_is_the_last_ten_samples() {
    AxisPid pid(GAINS);
    for (int n = 0; n < 10; n++) pid.update(1, 0, 0);
    for (int n = 0; n < 10; n++) pid.update(2, 0, 0);
    // The ten 1° errors have all been overwritten by 2° errors.
    TEST_ASSERT_EQUAL_FLOAT(2.0f, pid.update(0, 0, 0).i);   // 0.1 * (10 * 2)
}

void test_integral_sum_is_clamped() {
    AxisPid pid(GAINS);
    for (int n = 0; n < 10; n++) pid.update(30, 0, 0);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, pid.update(30, 0, 0).i);    // 0.1 * min(300, 50)
    AxisPid neg(GAINS);
    for (int n = 0; n < 10; n++) neg.update(-30, 0, 0);
    TEST_ASSERT_EQUAL_FLOAT(-5.0f, neg.update(-30, 0, 0).i);
}

void test_d_term_is_gyro_rate_times_minus_kd() {
    AxisPid pid(GAINS);
    PidResult r = pid.update(0, 0, 20);
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, r.d);  // -0.05 * 20
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, r.output);
}

void test_reset_clears_the_history() {
    AxisPid pid(GAINS);
    for (int n = 0; n < 5; n++) pid.update(10, 0, 0);
    pid.reset();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.update(10, 0, 0).i);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, pid.update(10, 0, 0).i);
}

void test_each_axis_uses_its_own_gains() {
    AxisPid pitch(PidGains{ 0.5f, 0.1f, 0.05f });
    AxisPid yaw(PidGains{ 1.5f, 0.1f, 0.05f });
    TEST_ASSERT_EQUAL_FLOAT(3.0f, yaw.update(4, 0, 0).p / pitch.update(4, 0, 0).p);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_first_sample_has_no_integral);
    RUN_TEST(test_error_is_setpoint_minus_measured);
    RUN_TEST(test_integral_sums_previous_errors_without_time_scaling);
    RUN_TEST(test_integral_window_is_the_last_ten_samples);
    RUN_TEST(test_integral_sum_is_clamped);
    RUN_TEST(test_d_term_is_gyro_rate_times_minus_kd);
    RUN_TEST(test_reset_clears_the_history);
    RUN_TEST(test_each_axis_uses_its_own_gains);
    return UNITY_END();
}
