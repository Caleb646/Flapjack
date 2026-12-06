/*
 * The quaternion attitude loop, on the host.
 *
 * Pins the signs, which are where a quaternion controller goes wrong without
 * looking wrong: each axis must turn the vehicle TOWARDS the setpoint, the
 * yaw-rate feedforward must come out about body z when level, and a combined
 * error must be spent on tilt before heading.
 */

#include "unity/unity.h"

#include "common/maths.h"
#include "target.h"
#include "tasks/guidance/attitude_control.h"

void setUp (void) {
}

void tearDown (void) {
}

static umsg_rate_setpoint_t Run (float spRollDeg, float spPitchDeg, float spYawDeg, float yawRate,
                                 float rollDeg, float pitchDeg, float yawDeg) {
    Vec4f qd = Quat_FromEulerRad (DEG2RAD (spRollDeg), DEG2RAD (spPitchDeg), DEG2RAD (spYawDeg));
    Vec4f q  = Quat_FromEulerRad (DEG2RAD (rollDeg), DEG2RAD (pitchDeg), DEG2RAD (yawDeg));
    umsg_attitude_setpoint_t sp = { .quat = { qd.q1, qd.q2, qd.q3, qd.q4 },
                                    .yaw_rate_rads = yawRate, .thrust = 0.6F };
    umsg_nav_attitude_t att     = { .quat = { q.q1, q.q2, q.q3, q.q4 }, .valid = NAV_VALID_ATTITUDE };
    umsg_rate_setpoint_t out    = { 0 };
    AttitudeControl_Update (&sp, &att, &out);
    return out;
}

void test_euler_round_trip (void) {
    Vec4f q = Quat_FromEulerRad (DEG2RAD (10.0F), DEG2RAD (-20.0F), DEG2RAD (135.0F));
    Vec3f e;
    Quat_ToEulerDeg (&q, &e);
    TEST_ASSERT_FLOAT_WITHIN (1e-3F, 10.0F, e.roll);
    TEST_ASSERT_FLOAT_WITHIN (1e-3F, -20.0F, e.pitch);
    TEST_ASSERT_FLOAT_WITHIN (1e-3F, 135.0F, e.yaw);
}

void test_at_the_setpoint_nothing_is_commanded (void) {
    umsg_rate_setpoint_t out = Run (5.0F, -3.0F, 40.0F, 0.0F, 5.0F, -3.0F, 40.0F);
    for (int i = 0; i < 3; ++i) {
        TEST_ASSERT_FLOAT_WITHIN (1e-4F, 0.0F, out.xyz_rads[i]);
    }
    TEST_ASSERT_EQUAL_FLOAT (0.6F, out.thrust);
}

void test_small_errors_match_the_old_euler_p_loop (void) {
    umsg_rate_setpoint_t out = Run (0.0F, 0.0F, 0.0F, 0.0F, 2.0F, 0.0F, 0.0F);
    TEST_ASSERT_FLOAT_WITHIN (0.002F, -CFG_ANGLE_ROLL_P * DEG2RAD (2.0F), out.xyz_rads[0]);

    out = Run (0.0F, 2.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F);
    TEST_ASSERT_FLOAT_WITHIN (0.002F, CFG_ANGLE_PITCH_P * DEG2RAD (2.0F), out.xyz_rads[1]);

    out = Run (0.0F, 0.0F, 2.0F, 0.0F, 0.0F, 0.0F, 0.0F);
    TEST_ASSERT_FLOAT_WITHIN (0.002F, CFG_ANGLE_YAW_P * DEG2RAD (2.0F), out.xyz_rads[2]);
}

void test_heading_error_takes_the_short_way_across_the_wrap (void) {
    umsg_rate_setpoint_t out = Run (0.0F, 0.0F, -175.0F, 0.0F, 0.0F, 0.0F, 175.0F);
    TEST_ASSERT_TRUE (out.xyz_rads[2] > 0.0F);
}

void test_yaw_feedforward_is_body_z_when_level (void) {
    umsg_rate_setpoint_t out = Run (0.0F, 0.0F, 30.0F, 0.5F, 0.0F, 0.0F, 30.0F);
    TEST_ASSERT_FLOAT_WITHIN (1e-4F, 0.0F, out.xyz_rads[0]);
    TEST_ASSERT_FLOAT_WITHIN (1e-4F, 0.0F, out.xyz_rads[1]);
    TEST_ASSERT_FLOAT_WITHIN (1e-4F, 0.5F, out.xyz_rads[2]);
}

void test_a_large_heading_error_does_not_dilute_tilt (void) {
    umsg_rate_setpoint_t tiltOnly = Run (0.0F, 0.0F, 0.0F, 0.0F, 10.0F, 0.0F, 0.0F);
    umsg_rate_setpoint_t both     = Run (0.0F, 0.0F, 90.0F, 0.0F, 10.0F, 0.0F, 0.0F);
    TEST_ASSERT_FLOAT_WITHIN (0.05F, tiltOnly.xyz_rads[0], both.xyz_rads[0]);
    TEST_ASSERT_TRUE (both.xyz_rads[2] > 0.0F);
    TEST_ASSERT_TRUE (both.xyz_rads[2] < CFG_ANGLE_YAW_P * DEG2RAD (90.0F) * 1.05F);
}

void test_no_estimate_falls_back_to_a_rate_command (void) {
    Vec4f qd = Quat_FromEulerRad (DEG2RAD (CFG_ANGLE_MAX_DEG), 0.0F, DEG2RAD (60.0F));
    umsg_attitude_setpoint_t sp = { .quat = { qd.q1, qd.q2, qd.q3, qd.q4 }, .yaw_rate_rads = 0.3F };
    umsg_nav_attitude_t att     = { .quat = { 1.0F, 0.0F, 0.0F, 0.0F }, .valid = 0U };
    umsg_rate_setpoint_t out    = { 0 };
    AttitudeControl_Update (&sp, &att, &out);
    TEST_ASSERT_FLOAT_WITHIN (1e-3F, ATTITUDE_MAX_RATE_RAD_S, out.xyz_rads[0]);
    TEST_ASSERT_FLOAT_WITHIN (1e-3F, 0.0F, out.xyz_rads[1]);
    TEST_ASSERT_EQUAL_FLOAT (0.3F, out.xyz_rads[2]);
}

void test_landed_passes_through_with_thrust (void) {
    umsg_attitude_setpoint_t sp = { .quat = { 1.0F, 0.0F, 0.0F, 0.0F }, .thrust = 0.5F, .landed = 1U };
    umsg_nav_attitude_t att     = { .quat = { 1.0F, 0.0F, 0.0F, 0.0F }, .valid = NAV_VALID_ATTITUDE };
    umsg_rate_setpoint_t out    = { 0 };
    AttitudeControl_Update (&sp, &att, &out);
    TEST_ASSERT_EQUAL_UINT8 (1U, out.landed);
}

int main (void) {
    UNITY_BEGIN ();
    RUN_TEST (test_euler_round_trip);
    RUN_TEST (test_at_the_setpoint_nothing_is_commanded);
    RUN_TEST (test_small_errors_match_the_old_euler_p_loop);
    RUN_TEST (test_heading_error_takes_the_short_way_across_the_wrap);
    RUN_TEST (test_yaw_feedforward_is_body_z_when_level);
    RUN_TEST (test_a_large_heading_error_does_not_dilute_tilt);
    RUN_TEST (test_no_estimate_falls_back_to_a_rate_command);
    RUN_TEST (test_landed_passes_through_with_thrust);
    return UNITY_END ();
}
