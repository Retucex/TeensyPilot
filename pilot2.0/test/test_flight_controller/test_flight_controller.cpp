// Tests through the core's one entry point, FlightController::step.
#include <unity.h>
#include "flight_controller.h"

void setUp() {}
void tearDown() {}

static const float DT = 0.01f;
static const int ARMED_US = 2000;
static const int DISARMED_US = 1000;

static PilotInput sticks(int arm, int throttle = 1500) {
    // roll, pitch, throttle, yaw, mode, arm
    return { 1500, 1500, throttle, 1500, 1500, arm };
}

void test_starts_disarmed() {
    FlightController fc;
    TEST_ASSERT_FALSE(fc.armed());
    fc.step(sticks(DISARMED_US), { 0, 0, 0 }, { 0, 0, 0 }, DT);
    TEST_ASSERT_FALSE(fc.armed());
}

void test_arm_switch_arms_on_that_step_and_disarms() {
    FlightController fc;
    fc.step(sticks(ARM_THRESHOLD - 1), { 0, 0, 0 }, { 0, 0, 0 }, DT);
    TEST_ASSERT_FALSE(fc.armed());
    fc.step(sticks(ARM_THRESHOLD), { 0, 0, 0 }, { 0, 0, 0 }, DT);
    TEST_ASSERT_TRUE(fc.armed());
    fc.step(sticks(DISARMED_US), { 0, 0, 0 }, { 0, 0, 0 }, DT);
    TEST_ASSERT_FALSE(fc.armed());
}

void test_level_hover_gives_every_motor_the_throttle() {
    FlightController fc;
    fc.step(sticks(ARMED_US), { 0, 0, 0 }, { 0, 0, 0 }, DT);
    StepResult out = fc.step(sticks(ARMED_US), { 0, 0, 0 }, { 0, 0, 0 }, DT);
    TEST_ASSERT_EQUAL_FLOAT(1500, out.motors.fl);   // Armed: motors follow the mix
    TEST_ASSERT_EQUAL_FLOAT(1500, out.motors.fr);
    TEST_ASSERT_EQUAL_FLOAT(1500, out.motors.bl);
    TEST_ASSERT_EQUAL_FLOAT(1500, out.motors.br);
}

void test_disarmed_tilt_still_computes_the_mix() {
    FlightController fc;
    StepResult out = fc.step(sticks(DISARMED_US), { 10, 0, 0 }, { 0, 0, 0 }, DT);
    // Pitched up 10°, setpoint level: pitch p = 0.5 * -10 = -5.
    TEST_ASSERT_EQUAL_FLOAT(-5, out.telemetry.pitch.p);
    TEST_ASSERT_EQUAL_FLOAT(1495, out.telemetry.mix.fl);
    TEST_ASSERT_EQUAL_FLOAT(1505, out.telemetry.mix.bl);
}

static void assertAllStop(const MotorCommands &m) {
    TEST_ASSERT_EQUAL_FLOAT(ESC_STOP_US, m.fl);
    TEST_ASSERT_EQUAL_FLOAT(ESC_STOP_US, m.fr);
    TEST_ASSERT_EQUAL_FLOAT(ESC_STOP_US, m.bl);
    TEST_ASSERT_EQUAL_FLOAT(ESC_STOP_US, m.br);
}

void test_disarmed_full_stick_gives_all_stop_and_a_non_zero_mix() {
    FlightController fc;
    PilotInput full = { 2000, 2000, 2000, 2000, 1500, DISARMED_US };
    StepResult out = fc.step(full, { 10, -10, 0 }, { 0, 0, 0 }, DT);
    assertAllStop(out.motors);
    TEST_ASSERT_NOT_EQUAL(0, out.telemetry.mix.fl);
    TEST_ASSERT_NOT_EQUAL(0, out.telemetry.mix.br);
}

void test_frame_carries_mix_and_motor_commands() {
    FlightController fc;
    StepResult disarmed = fc.step(sticks(DISARMED_US), { 10, 0, 0 }, { 0, 0, 0 }, DT);
    assertAllStop(disarmed.telemetry.motors);
    TEST_ASSERT_EQUAL_FLOAT(1495, disarmed.telemetry.mix.fl);

    StepResult armed = fc.step(sticks(ARMED_US), { 10, 0, 0 }, { 0, 0, 0 }, DT);
    TEST_ASSERT_EQUAL_FLOAT(armed.telemetry.mix.fl, armed.telemetry.motors.fl);
    TEST_ASSERT_EQUAL_FLOAT(armed.telemetry.mix.br, armed.telemetry.motors.br);
    TEST_ASSERT_EQUAL_MEMORY(&armed.motors, &armed.telemetry.motors, sizeof(MotorCommands));
}

void test_disarming_stops_the_motors_on_that_step() {
    FlightController fc;
    fc.step(sticks(ARMED_US, 1800), { 0, 0, 0 }, { 0, 0, 0 }, DT);
    assertAllStop(fc.step(sticks(DISARMED_US, 1800), { 0, 0, 0 }, { 0, 0, 0 }, DT).motors);
}

void test_armed_mix_above_the_range_is_limited() {
    FlightController fc;
    StepResult out = fc.step(sticks(ARMED_US, 1999), { -10, 0, 0 }, { 0, 0, 0 }, DT);
    TEST_ASSERT_EQUAL_FLOAT(CLAMP_MAX, out.motors.fl);  // 1999 + 5 is limited
}

void test_arm_edge_clears_history_and_holds_the_current_heading() {
    FlightController fc;
    // Disarmed on the bench, tilted and turned: history builds up and the
    // heading setpoint stays at its start-up value of 0.
    for (int n = 0; n < 10; n++) fc.step(sticks(DISARMED_US), { 10, -10, 90 }, { 0, 0, 0 }, DT);
    StepResult before = fc.step(sticks(DISARMED_US), { 10, -10, 90 }, { 0, 0, 0 }, DT);
    TEST_ASSERT_NOT_EQUAL(0, before.telemetry.pitch.i);
    TEST_ASSERT_EQUAL_FLOAT(-45, before.telemetry.yaw.p);   // 0.5 * (0 - 90)

    StepResult armed = fc.step(sticks(ARMED_US), { 10, -10, 90 }, { 0, 0, 0 }, DT);
    TEST_ASSERT_EQUAL_FLOAT(0, armed.telemetry.pitch.i);
    TEST_ASSERT_EQUAL_FLOAT(0, armed.telemetry.roll.i);
    TEST_ASSERT_EQUAL_FLOAT(0, armed.telemetry.yaw.i);
    TEST_ASSERT_EQUAL_FLOAT(0, armed.telemetry.yaw.p);      // heading held where it is
}

void test_no_reset_while_staying_armed() {
    FlightController fc;
    fc.step(sticks(ARMED_US), { 10, 0, 0 }, { 0, 0, 0 }, DT);
    StepResult out = fc.step(sticks(ARMED_US), { 10, 0, 0 }, { 0, 0, 0 }, DT);
    TEST_ASSERT_EQUAL_FLOAT(-0.01f, out.telemetry.pitch.i); // 0.1 * -10° * 0.01 s from the first step
}

void test_frame_carries_attitude_rates_and_pilot_input() {
    FlightController fc;
    PilotInput in = { 1400, 1600, 1300, 1550, 1234, DISARMED_US };
    StepResult out = fc.step(in, { 1, 2, 3 }, { 4, 5, 6 }, DT);
    TEST_ASSERT_EQUAL_FLOAT(1, out.telemetry.attitude.pitch);
    TEST_ASSERT_EQUAL_FLOAT(3, out.telemetry.attitude.yaw);
    TEST_ASSERT_EQUAL_FLOAT(5, out.telemetry.rates.roll);
    TEST_ASSERT_EQUAL_INT(1234, out.telemetry.pilot.mode);
    TEST_ASSERT_EQUAL_INT(1300, out.telemetry.pilot.throttle);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_starts_disarmed);
    RUN_TEST(test_arm_switch_arms_on_that_step_and_disarms);
    RUN_TEST(test_level_hover_gives_every_motor_the_throttle);
    RUN_TEST(test_disarmed_tilt_still_computes_the_mix);
    RUN_TEST(test_arm_edge_clears_history_and_holds_the_current_heading);
    RUN_TEST(test_no_reset_while_staying_armed);
    RUN_TEST(test_disarmed_full_stick_gives_all_stop_and_a_non_zero_mix);
    RUN_TEST(test_frame_carries_mix_and_motor_commands);
    RUN_TEST(test_disarming_stops_the_motors_on_that_step);
    RUN_TEST(test_armed_mix_above_the_range_is_limited);
    RUN_TEST(test_frame_carries_attitude_rates_and_pilot_input);
    return UNITY_END();
}
