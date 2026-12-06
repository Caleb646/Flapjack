/*
 * Mixer saturation feedback into the rate PIDs, on the host.
 *
 * Two halves of one loop: the mixer must report which axes it scaled back and
 * in which direction, and a PID told its axis is limited must stop integrating
 * in that direction only. The host build is the nucleo board (one motor, one
 * servo), so the motor differential cannot saturate here; the servo set can,
 * and it is the path the tilt-rotor's pitch and yaw go through.
 */

#include "unity/unity.h"

#include "common/pid.h"
#include "tasks/control/mixer.h"

/* Not in mixer.h: Mixer_Init hardcodes the profile, and the test wants its own
 * Mixer_t rather than the shared g_Mixer. */
eSTATUS_t Mixer_Init_ (eMIXER_PROFILE_ID_t profileId, Mixer_t* pOutMixer);

static Mixer_t s_mixer;

void setUp (void) {
    s_mixer = g_Mixer;
    Mixer_Init_ (eMIXER_PROFILE_TILT_ROTOR, &s_mixer);
}

void tearDown (void) {
}

static uint32_t MixServos (float roll, float pitch, float yaw) {
    float pid[AXIS_IDX_COUNT] = { roll, pitch, yaw, 0.5F };
    uint16_t out[BRD_SERVO_COUNT] = { 0 };
    return Mixer_MixServos (&s_mixer, pid, out);
}

void test_servos_inside_travel_report_nothing (void) {
    TEST_ASSERT_EQUAL_UINT32 (0U, MixServos (0.0F, 0.1F, 0.1F));
}

void test_servo_scale_flags_each_axis_in_its_commanded_direction (void) {
    /* Left servo = -pitch + yaw = -0.6, past the 0.333 travel limit. */
    uint32_t sat = MixServos (0.0F, 0.4F, -0.2F);
    TEST_ASSERT_EQUAL_UINT32 (MIXER_SAT_HIGH (AXIS_IDX_PITCH) | MIXER_SAT_LOW (AXIS_IDX_YAW), sat);
}

void test_axes_the_servos_do_not_carry_are_never_flagged (void) {
    uint32_t sat = MixServos (0.9F, 0.9F, 0.0F);
    TEST_ASSERT_EQUAL_UINT32 (MIXER_SAT_HIGH (AXIS_IDX_PITCH), sat);
}

void test_motors_inside_band_report_nothing (void) {
    float pid[AXIS_IDX_COUNT] = { 0.2F, 0.0F, 0.0F, 0.5F };
    float out[BRD_MOTOR_COUNT] = { 0.0F };
    TEST_ASSERT_EQUAL_UINT32 (0U, Mixer_MixMotors (&s_mixer, pid, out));
}

static PidAxis_t MakeAxis (void) {
    PidAxis_t axis = { .p = 0.01F, .i = 1.0F, .d = 0.0F, .integralLimit = 0.3F };
    LowPassFilter_Init (&axis.dLpf);
    return axis;
}

void test_limit_high_holds_the_integral_against_a_positive_error (void) {
    PidAxis_t axis = MakeAxis ();
    axis.limitHigh = true;
    for (int k = 0; k < 10; ++k) {
        (void)Pid_UpdateAxis (&axis, 0.0F, 5.0F, 0.01F);
    }
    TEST_ASSERT_EQUAL_FLOAT (0.0F, axis.prevIntegral);
}

void test_limit_high_still_integrates_an_error_that_unwinds_it (void) {
    PidAxis_t axis = MakeAxis ();
    axis.limitHigh = true;
    (void)Pid_UpdateAxis (&axis, 0.0F, -5.0F, 0.01F);
    TEST_ASSERT_FLOAT_WITHIN (1e-6F, -0.05F, axis.prevIntegral);
}

void test_limit_low_holds_the_integral_against_a_negative_error (void) {
    PidAxis_t axis = MakeAxis ();
    axis.limitLow = true;
    (void)Pid_UpdateAxis (&axis, 0.0F, -5.0F, 0.01F);
    TEST_ASSERT_EQUAL_FLOAT (0.0F, axis.prevIntegral);
}

void test_both_limits_freeze_the_integral_but_not_p (void) {
    PidAxis_t axis = MakeAxis ();
    axis.limitHigh = true;
    axis.limitLow  = true;
    (void)Pid_UpdateAxis (&axis, 0.0F, 5.0F, 0.01F);
    float out = Pid_UpdateAxis (&axis, 0.0F, -5.0F, 0.01F);
    TEST_ASSERT_EQUAL_FLOAT (0.0F, axis.prevIntegral);
    TEST_ASSERT_FLOAT_WITHIN (1e-6F, -0.05F, out);
}

void test_reset_clears_the_limits (void) {
    PidAxis_t axis = MakeAxis ();
    axis.limitHigh = true;
    axis.limitLow  = true;
    Pid_ResetAxis (&axis);
    TEST_ASSERT_FALSE (axis.limitHigh);
    TEST_ASSERT_FALSE (axis.limitLow);
}

int main (void) {
    UNITY_BEGIN ();
    RUN_TEST (test_servos_inside_travel_report_nothing);
    RUN_TEST (test_servo_scale_flags_each_axis_in_its_commanded_direction);
    RUN_TEST (test_axes_the_servos_do_not_carry_are_never_flagged);
    RUN_TEST (test_motors_inside_band_report_nothing);
    RUN_TEST (test_limit_high_holds_the_integral_against_a_positive_error);
    RUN_TEST (test_limit_high_still_integrates_an_error_that_unwinds_it);
    RUN_TEST (test_limit_low_holds_the_integral_against_a_negative_error);
    RUN_TEST (test_both_limits_freeze_the_integral_but_not_p);
    RUN_TEST (test_reset_clears_the_limits);
    return UNITY_END ();
}
