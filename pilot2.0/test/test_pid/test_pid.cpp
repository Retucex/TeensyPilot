// The per-axis PID. The integral is error x dt accumulated up to the previous
// step and limited to ±I_CLAMP, so it does not depend on the loop rate; the
// D term is -kd times the gyro rate.
#include <unity.h>
#include "pid.h"

void setUp() {}
void tearDown() {}

static const PidGains GAINS = { 0.5f, 0.1f, 0.05f };

// Holds the error for `seconds` at `hz`, then returns the next step's result.
static PidResult hold(AxisPid &pid, float error, float seconds, int hz) {
    const float dt = 1.0f / hz;
    const int steps = (int)(seconds * hz + 0.5f);
    for (int n = 0; n < steps; n++) pid.update(error, 0, 0, dt);
    return pid.update(error, 0, 0, dt);
}

void test_first_step_has_no_integral() {
    AxisPid pid(GAINS);
    PidResult r = pid.update(10, 0, 0, 0.01f);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, r.p);   // 0.5 * (10 - 0)
    TEST_ASSERT_EQUAL_FLOAT(0.0f, r.i);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, r.d);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, r.output);
}

void test_error_is_setpoint_minus_measured() {
    AxisPid pid(GAINS);
    TEST_ASSERT_EQUAL_FLOAT(-1.5f, pid.update(2, 5, 0, 0.01f).p);   // 0.5 * (2 - 5)
}

void test_integral_is_error_times_time() {
    AxisPid pid(GAINS);
    pid.update(10, 0, 0, 0.02f);
    pid.update(10, 0, 0, 0.03f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.05f, pid.update(0, 0, 0, 0.01f).i);   // 0.1 * 10 * 0.05
}

void test_integral_is_the_same_at_100_hz_and_1000_hz() {
    AxisPid slow(GAINS), fast(GAINS);
    const float atSlow = hold(slow, 5, 1.0f, 100).i;
    const float atFast = hold(fast, 5, 1.0f, 1000).i;
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.5f, atSlow);   // 0.1 * 5° * 1 s
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, atSlow, atFast);
}

void test_integral_stops_at_the_clamp() {
    AxisPid pid(GAINS);
    TEST_ASSERT_EQUAL_FLOAT(0.1f * I_CLAMP, hold(pid, 30, 10.0f, 100).i);
    AxisPid neg(GAINS);
    TEST_ASSERT_EQUAL_FLOAT(-0.1f * I_CLAMP, hold(neg, -30, 10.0f, 100).i);
}

void test_integral_unwinds_from_the_clamp_at_once() {
    AxisPid pid(GAINS);
    hold(pid, 30, 10.0f, 100);
    pid.update(-10, 0, 0, 0.1f / 2);   // -0.5 deg·s
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.1f * (I_CLAMP - 0.5f), pid.update(0, 0, 0, 0.01f).i);
}

void test_implausible_dt_adds_nothing() {
    AxisPid pid(GAINS);
    pid.update(10, 0, 0, 0);       // first loop, or a stalled timer
    pid.update(10, 0, 0, -0.01f);
    pid.update(10, 0, 0, 0.1f);    // a 100 ms hiccup
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.update(10, 0, 0, 0.01f).i);
}

void test_d_term_is_gyro_rate_times_minus_kd() {
    AxisPid pid(GAINS);
    PidResult r = pid.update(0, 0, 20, 0.01f);
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, r.d);  // -0.05 * 20
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, r.output);
}

void test_reset_clears_the_integral() {
    AxisPid pid(GAINS);
    hold(pid, 10, 1.0f, 100);
    pid.reset();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.update(10, 0, 0, 0.01f).i);
}

void test_each_axis_uses_its_own_gains() {
    AxisPid pitch(PidGains{ 0.5f, 0.1f, 0.05f });
    AxisPid yaw(PidGains{ 1.5f, 0.1f, 0.05f });
    TEST_ASSERT_EQUAL_FLOAT(3.0f, yaw.update(4, 0, 0, 0.01f).p / pitch.update(4, 0, 0, 0.01f).p);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_first_step_has_no_integral);
    RUN_TEST(test_error_is_setpoint_minus_measured);
    RUN_TEST(test_integral_is_error_times_time);
    RUN_TEST(test_integral_is_the_same_at_100_hz_and_1000_hz);
    RUN_TEST(test_integral_stops_at_the_clamp);
    RUN_TEST(test_integral_unwinds_from_the_clamp_at_once);
    RUN_TEST(test_implausible_dt_adds_nothing);
    RUN_TEST(test_d_term_is_gyro_rate_times_minus_kd);
    RUN_TEST(test_reset_clears_the_integral);
    RUN_TEST(test_each_axis_uses_its_own_gains);
    return UNITY_END();
}
