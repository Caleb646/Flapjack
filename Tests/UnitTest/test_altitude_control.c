/*
 * The altitude loop's ground latch, on the host.
 *
 * On the gear the vehicle cannot answer an altitude error, so from arming until
 * it has climbed CFG_TAKEOFF_ALT_M the throttle integrator must stay at zero,
 * the target must not walk below the ground, and `landed` must tell Control to
 * hold the rate integrators too. Takeoff only: once airborne it stays airborne
 * until disarmed.
 */

#include "unity/unity.h"

#include "target.h"
#include "tasks/guidance/altitude_control.h"

#define DT     0.01F
#define GROUND 10.0F

void setUp (void) {
    (void)AltitudeControl_Init ();
}

void tearDown (void) {
}

static umsg_attitude_setpoint_t Step (float alt, float throttle, bool armed, uint32_t valid) {
    umsg_nav_position_t pos  = { .pos_ned = { 0.0F, 0.0F, -alt }, .valid = valid };
    umsg_nav_attitude_t att  = { .quat = { 1.0F, 0.0F, 0.0F, 0.0F }, .valid = NAV_VALID_ATTITUDE };
    umsg_rc_manual_t rc      = { .throttle = throttle };
    umsg_attitude_setpoint_t out = { 0 };
    AltitudeControl_Update (&pos, &att, &rc, armed, DT, &out);
    return out;
}

static umsg_attitude_setpoint_t Fly (float alt, float throttle) {
    return Step (alt, throttle, true, NAV_VALID_BARO_ALT);
}

static void Arm (void) {
    (void)Step (GROUND, 0.0F, false, NAV_VALID_BARO_ALT);
}

void test_landed_from_arming (void) {
    TEST_ASSERT_EQUAL_UINT8 (1U, Step (GROUND, 0.0F, false, NAV_VALID_BARO_ALT).landed);
    TEST_ASSERT_EQUAL_UINT8 (1U, Fly (GROUND, 0.5F).landed);
}

void test_centred_on_the_gear_idles (void) {
    Arm ();
    umsg_attitude_setpoint_t out = Fly (GROUND, 0.5F);
    TEST_ASSERT_EQUAL_FLOAT (0.0F, out.thrust);
    TEST_ASSERT_EQUAL_UINT8 (1U, out.landed);
}

void test_stick_down_on_the_gear_holds_the_target_at_the_ground (void) {
    Arm ();
    for (int k = 0; k < 300; ++k) {
        (void)Fly (GROUND, 0.0F);
    }
    /* Had 3 s of full descent walked the target 3 m under the ground, one
     * step of a small climb would still leave it below and idling. */
    float const climb = 0.2F * CFG_ALT_HOLD_CLIMB_RATE_MPS;   // throttle 0.6
    umsg_attitude_setpoint_t out = Fly (GROUND, 0.6F);
    float const expected = CFG_HOVER_THROTTLE + (CFG_PID_THROTTLE_P * climb * DT)
                         + (CFG_ALT_HOLD_VZ_DAMPING * climb);
    TEST_ASSERT_FLOAT_WITHIN (1e-4F, expected, out.thrust);
}

void test_walking_the_target_back_to_the_ground_idles_again (void) {
    Arm ();
    for (int k = 0; k < 50; ++k) {
        (void)Fly (GROUND, 0.6F);
    }
    umsg_attitude_setpoint_t out = { 0 };
    for (int k = 0; k < 100; ++k) {
        out = Fly (GROUND, 0.4F);
    }
    TEST_ASSERT_EQUAL_FLOAT (0.0F, out.thrust);
}

void test_stick_up_on_the_gear_does_not_integrate (void) {
    Arm ();
    float const climb = 0.2F * CFG_ALT_HOLD_CLIMB_RATE_MPS;   // throttle 0.6
    umsg_attitude_setpoint_t out = { 0 };
    for (int k = 0; k < 100; ++k) {
        out = Fly (GROUND, 0.6F);
    }
    /* P on the 0.2 m the target walked, plus the climb-rate feedforward. An
     * integrator would add about 0.02 on top over this second. */
    float const expected = CFG_HOVER_THROTTLE + (CFG_PID_THROTTLE_P * climb * 100.0F * DT)
                         + (CFG_ALT_HOLD_VZ_DAMPING * climb);
    TEST_ASSERT_FLOAT_WITHIN (1e-4F, expected, out.thrust);
}

void test_climbing_past_the_takeoff_altitude_is_airborne_for_good (void) {
    Arm ();
    TEST_ASSERT_EQUAL_UINT8 (1U, Fly (GROUND + (CFG_TAKEOFF_ALT_M * 0.9F), 0.5F).landed);
    TEST_ASSERT_EQUAL_UINT8 (0U, Fly (GROUND + CFG_TAKEOFF_ALT_M, 0.5F).landed);
    TEST_ASSERT_EQUAL_UINT8 (0U, Fly (GROUND, 0.5F).landed);
}

void test_airborne_integrates_again (void) {
    Arm ();
    float const alt = GROUND + CFG_TAKEOFF_ALT_M;
    umsg_attitude_setpoint_t out = { 0 };
    for (int k = 0; k < 100; ++k) {
        out = Fly (alt, 0.5F);
    }
    /* Target still at the ground, so P alone gives this; a second of the
     * -0.5 m error through the integrator takes about 0.1 more off. */
    float const pOnly = CFG_HOVER_THROTTLE - (CFG_PID_THROTTLE_P * CFG_TAKEOFF_ALT_M);
    TEST_ASSERT_LESS_THAN_FLOAT (pOnly - 0.05F, out.thrust);
}

void test_disarming_lands_again (void) {
    Arm ();
    (void)Fly (GROUND + CFG_TAKEOFF_ALT_M, 0.5F);
    TEST_ASSERT_EQUAL_UINT8 (1U, Step (GROUND, 0.0F, false, NAV_VALID_BARO_ALT).landed);
}

void test_without_an_altitude_it_is_never_landed (void) {
    TEST_ASSERT_EQUAL_UINT8 (0U, Step (GROUND, 0.5F, true, 0U).landed);
}

int main (void) {
    UNITY_BEGIN ();
    RUN_TEST (test_landed_from_arming);
    RUN_TEST (test_centred_on_the_gear_idles);
    RUN_TEST (test_stick_down_on_the_gear_holds_the_target_at_the_ground);
    RUN_TEST (test_walking_the_target_back_to_the_ground_idles_again);
    RUN_TEST (test_stick_up_on_the_gear_does_not_integrate);
    RUN_TEST (test_climbing_past_the_takeoff_altitude_is_airborne_for_good);
    RUN_TEST (test_airborne_integrates_again);
    RUN_TEST (test_disarming_lands_again);
    RUN_TEST (test_without_an_altitude_it_is_never_landed);
    return UNITY_END ();
}
