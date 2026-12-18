#include "tasks/mission/mission.h"
#include "common/maths.h"

#include "umsg_rc.h"
#include "umsg_mission.h"
#include "umsg_arming.h"
#include "umsg_nav.h"
#include "umsg_power.h"
#include "umsg_sensors.h"
#include "umsg_status.h"

#include "FreeRTOS.h"

/* Normalised throttle, 0..1, above which an arm request is refused. This is a
 * single threshold, not the two-sided hysteresis the arm switch uses (rc.c).
 * It is a level test, re-checked on every iteration an arm request waits, not
 * an edge-triggered latch, so there is no state to get stuck in if the stick
 * sits near the boundary. */
#define ARM_THROTTLE_MAX      0.1F
#define MISSION_RC_TIMEOUT_MS 20U

/*
 * Attitude-settle interlock. The Madgwick estimate needs a few seconds to
 * converge from its identity-quaternion start, and NAV_VALID_ATTITUDE is set
 * from the first sample onwards. It means "the filter is running", not "the
 * filter has converged". Arming on that alone hands the rate loop a setpoint
 * error of tens of degrees, and the aircraft departs immediately.
 *
 * So require the estimate to have actually stopped moving: every Euler axis
 * must stay within ARM_ATTITUDE_STABLE_DEG of a reference for
 * ARM_ATTITUDE_SETTLE_US. Any axis leaving the band resets the reference and
 * restarts the clock, which also blocks arming while the airframe is being
 * handled.
 */
#define ARM_ATTITUDE_STABLE_DEG 1.0F
#define ARM_ATTITUDE_SETTLE_US  3000000U

/*
 * Boot gyro check. The BMI323 calibrates its gyro offset at boot (bmi323.c) and
 * needs the vehicle still for it; one moved during that second keeps the error
 * until the next reset. On the bench that read -3.7 deg/s on z at rest: the
 * estimate drifted with it and the settle gate never opened, with nothing to
 * say why. So once the vehicle is still, average the gyro, log it every boot,
 * and refuse to arm until a reset if it is off.
 *
 * Still means every axis's standard deviation over one window is under
 * GYRO_CHECK_STILL_STD_DPS. A bad offset is steady, so it passes that test,
 * while a vehicle being handled does not. The bound has to clear the SIL's
 * 0.5 deg/s RMS gyro noise. A window that is not still is thrown away and the
 * next one tried.
 */
#define GYRO_CHECK_SAMPLES       100U   /* 2 s of mission's 50 Hz view of sensors.imu */
#define GYRO_CHECK_STILL_STD_DPS 1.0F
#define GYRO_CHECK_OFFSET_MAX_DPS 0.5F

typedef enum {
    ARM_INTENT_NONE = 0,
    ARM_INTENT_ARM,
    ARM_INTENT_DISARM,
} ArmIntent_t;

typedef enum {
    GYRO_CHECK_PENDING = 0,
    GYRO_CHECK_OK,
    GYRO_CHECK_BAD,
} GyroCheck_t;

typedef struct {
    umsg_sub_handle_t   rc_sub;
    umsg_sub_handle_t   arm_req_sub;
    umsg_sub_handle_t   nav_sub;
    umsg_sub_handle_t   imu_sub;
    umsg_sub_handle_t   status_sub;
    umsg_sub_handle_t   power_sub;
    umsg_mission_mode_t mode;
    bool                isArmed;
    bool                haveRc;
    bool                haveNav;
    bool                rcArmedRegion;
    bool                rcArmPending;
    umsg_rc_manual_t    lastRc;
    umsg_nav_attitude_t lastNav;
    // Zeroed until the first message, which reads as no battery: the safe side.
    umsg_power_battery_t lastPower;
    // Attitude-settle tracking (see ARM_ATTITUDE_* above).
    bool                haveSettleRef;
    float               settleEuler[3];
    uint32_t            usSettleSince;
    char const*         pLastBlocker;
    // Boot gyro check (see GYRO_CHECK_* above).
    GyroCheck_t         gyroCheck;
    uint32_t            gyroN;
    float               gyroSum[3];
    float               gyroSumSq[3];
    int                 gyroOffsetMdps[3];
} Mission_t;

static Mission_t s_Mission;

// NaN and +/-Inf without pulling in math.h: NaN fails self-comparison, and the
// magnitude test rejects the infinities that would hang the wrap loop below.
//
// -Wfloat-equal is suppressed rather than satisfied: `v == v` IS the test, not a
// sloppy equality that wants an epsilon. Comparing v against a tolerance would
// not detect NaN at all, since every comparison with NaN is false. The
// suppression is scoped to this function so the flag keeps working everywhere
// else.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wfloat-equal"
static bool Mission_IsFinite(float v) {
    return (v == v) && (v <= 3.0e38f) && (v >= -3.0e38f);
}
#pragma GCC diagnostic pop

// Absolute angular difference in degrees, wrap-safe so a yaw estimate crossing
// +/-180 does not read as 360 degrees of movement.
static float Mission_AngleDeltaDeg(float a, float b) {
    float d = a - b;
    while (d > 180.0f)  { d -= 360.0f; }
    while (d < -180.0f) { d += 360.0f; }
    return d < 0.0f ? -d : d;
}

// Fold the latest nav estimate into the settle tracker. Restarts the window
// whenever any axis leaves the band, or whenever the estimate is not finite.
static void Mission_TrackAttitudeSettle(void) {

    if (!s_Mission.haveNav || !(s_Mission.lastNav.valid & NAV_VALID_ATTITUDE)) {
        s_Mission.haveSettleRef = false;
        return;
    }

    /* Euler is derived here rather than published: the quaternion is Nav's
     * answer, and this is the only place that wants it as three angles. */
    float const* pQ = s_Mission.lastNav.quat;
    Vec4f q = { .q1 = pQ[0], .q2 = pQ[1], .q3 = pQ[2], .q4 = pQ[3] };
    Vec3f euler;
    Quat_ToEulerDeg (&q, &euler);
    float const pEuler[3] = { euler.roll, euler.pitch, euler.yaw };
    for (uint32_t i = 0; i < 3U; ++i) {
        if (!Mission_IsFinite(pEuler[i])) {
            s_Mission.haveSettleRef = false;
            return;
        }
    }

    uint32_t usNow = GetMicroseconds();

    bool restart = !s_Mission.haveSettleRef;
    for (uint32_t i = 0; i < 3U && !restart; ++i) {
        if (Mission_AngleDeltaDeg(pEuler[i], s_Mission.settleEuler[i]) > ARM_ATTITUDE_STABLE_DEG) {
            restart = true;
        }
    }

    if (restart) {
        for (uint32_t i = 0; i < 3U; ++i) {
            s_Mission.settleEuler[i] = pEuler[i];
        }
        s_Mission.usSettleSince = usNow;
        s_Mission.haveSettleRef = true;
    }
}

static void Mission_TrackGyroCheck(void) {

    umsg_sensors_imu_t imu;
    if (s_Mission.gyroCheck != GYRO_CHECK_PENDING ||
        !umsg_sensors_imu_receive(s_Mission.imu_sub, &imu, 0)) {
        return;
    }
    for (uint32_t i = 0; i < 3U; ++i) {
        s_Mission.gyroSum[i]   += imu.gyro[i];
        s_Mission.gyroSumSq[i] += imu.gyro[i] * imu.gyro[i];
    }
    if (++s_Mission.gyroN < GYRO_CHECK_SAMPLES) {
        return;
    }

    float const n     = (float)GYRO_CHECK_SAMPLES;
    bool        still = true;
    bool        offOk = true;
    for (uint32_t i = 0; i < 3U; ++i) {
        float const mean = s_Mission.gyroSum[i] / n;
        float const var  = (s_Mission.gyroSumSq[i] / n) - (mean * mean);
        still = still && (var < GYRO_CHECK_STILL_STD_DPS * GYRO_CHECK_STILL_STD_DPS);
        offOk = offOk && (mean < GYRO_CHECK_OFFSET_MAX_DPS) && (mean > -GYRO_CHECK_OFFSET_MAX_DPS);
        s_Mission.gyroOffsetMdps[i] = (int)(mean * 1000.0F);
        s_Mission.gyroSum[i]        = 0.0F;
        s_Mission.gyroSumSq[i]      = 0.0F;
    }
    s_Mission.gyroN = 0;

    int const* mdps = s_Mission.gyroOffsetMdps;

    if (!still) {
        return;
    }
    if (offOk) {
        LOG_INFO("Mission: gyro rest offset %d %d %d mdeg/s", mdps[0], mdps[1], mdps[2]);
        s_Mission.gyroCheck = GYRO_CHECK_OK;
    } else {
        LOG_WARN("Mission: gyro rest offset %d %d %d mdeg/s is past %d - reset with the vehicle still",
                 mdps[0], mdps[1], mdps[2], (int)(GYRO_CHECK_OFFSET_MAX_DPS * 1000.0F));
        s_Mission.gyroCheck = GYRO_CHECK_BAD;
    }
}

static bool Mission_IsAttitudeSettled(void) {
    return s_Mission.haveSettleRef &&
           (GetMicroseconds() - s_Mission.usSettleSince) >= ARM_ATTITUDE_SETTLE_US;
}

eSTATUS_t Mission_Init(void) {
    s_Mission.rc_sub        = umsg_rc_manual_subscribe(1, 4);
    s_Mission.arm_req_sub   = umsg_arming_request_subscribe(1, 4);
    s_Mission.nav_sub       = umsg_nav_attitude_subscribe(1, 1);
    s_Mission.imu_sub       = umsg_sensors_imu_subscribe(1, 1);
    s_Mission.status_sub    = umsg_status_request_subscribe(1, 1);
    s_Mission.power_sub     = umsg_power_battery_subscribe(1, 1);
    s_Mission.mode          = EMISSION_MODE_ALTITUDE_HOLD;
    s_Mission.isArmed       = false;
    s_Mission.haveRc        = false;
    s_Mission.haveNav       = false;
    s_Mission.rcArmedRegion = false;
    s_Mission.rcArmPending  = false;
    s_Mission.haveSettleRef = false;
    s_Mission.pLastBlocker  = NULL;
    s_Mission.gyroCheck     = GYRO_CHECK_PENDING;
    s_Mission.gyroN         = 0;
    return eSTATUS_SUCCESS;
}

// Arming preconditions. Returns NULL when armable, otherwise the reason it is
// not. The strings are literals, so the caller can compare pointers to log only
// on change.
static char const* Mission_ArmBlocker(void) {

    if (s_Mission.lastPower.present == 0U) {
        return "no battery";
    }
    if (!s_Mission.haveNav || !(s_Mission.lastNav.valid & NAV_VALID_ATTITUDE)) {
        return "no valid attitude estimate";
    }
    if (s_Mission.gyroCheck == GYRO_CHECK_BAD) {
        return "gyro calibration bad";
    }
    if (s_Mission.gyroCheck == GYRO_CHECK_PENDING) {
        return "gyro check waiting for the vehicle to be still";
    }
    if (!Mission_IsAttitudeSettled()) {
        return "attitude estimate still settling";
    }
    if (s_Mission.haveRc && s_Mission.lastRc.throttle > ARM_THROTTLE_MAX) {
        return "throttle not at minimum";
    }
    return NULL;
}

// The shell's status command: why the vehicle will or will not arm, in one line.
static void Mission_LogStatus(void) {

    static char const* const pGyroCheckName[] = {
        [GYRO_CHECK_PENDING] = "pending",
        [GYRO_CHECK_OK]      = "ok",
        [GYRO_CHECK_BAD]     = "bad",
    };

    char const* pBlocker = s_Mission.isArmed ? "armed" : Mission_ArmBlocker();
    if (pBlocker == NULL) {
        pBlocker = "ready";
    }

    uint32_t settleLeftMs = ARM_ATTITUDE_SETTLE_US / 1000U;
    if (s_Mission.haveSettleRef) {
        uint32_t const usSettled = GetMicroseconds() - s_Mission.usSettleSince;
        settleLeftMs = (usSettled >= ARM_ATTITUDE_SETTLE_US) ? 0U : (ARM_ATTITUDE_SETTLE_US - usSettled) / 1000U;
    }

    float const* pQ = s_Mission.lastNav.quat;
    Vec4f q = { .q1 = pQ[0], .q2 = pQ[1], .q3 = pQ[2], .q4 = pQ[3] };
    Vec3f euler = { 0 };
    if (s_Mission.haveNav) {
        Quat_ToEulerDeg (&q, &euler);
    }

    // Angles in centidegrees: the logger has no %f.
    LOG_INFO("Status: arm=%s | att=%d %d %d cdeg settle_left=%ums | gyro check=%s offset=%d %d %d mdeg/s",
             pBlocker,
             (int)(euler.roll * 100.0F), (int)(euler.pitch * 100.0F), (int)(euler.yaw * 100.0F),
             (unsigned int)settleLeftMs,
             pGyroCheckName[s_Mission.gyroCheck],
             s_Mission.gyroOffsetMdps[0], s_Mission.gyroOffsetMdps[1], s_Mission.gyroOffsetMdps[2]);
}

eSTATUS_t Mission_Update(void) {

    // Block on RC with a timeout so mission stays responsive (and can arm via shell) with no RC.
    umsg_rc_manual_t rc;
    if (umsg_rc_manual_receive(s_Mission.rc_sub, &rc, pdMS_TO_TICKS(MISSION_RC_TIMEOUT_MS))) {
        s_Mission.lastRc = rc;
        s_Mission.haveRc = true;
    }

    // Latest attitude; cached so armability does not depend on a nav message
    // landing in this exact iteration.
    umsg_nav_attitude_t nav;
    if (umsg_nav_attitude_receive(s_Mission.nav_sub, &nav, 0)) {
        s_Mission.lastNav = nav;
        s_Mission.haveNav = true;
    }
    (void)umsg_power_battery_receive(s_Mission.power_sub, &s_Mission.lastPower, 0);
    Mission_TrackAttitudeSettle();
    Mission_TrackGyroCheck();

    umsg_status_request_t statusReq;
    if (umsg_status_request_receive(s_Mission.status_sub, &statusReq, 0)) {
        Mission_LogStatus();
    }

    /* There is one flight mode: hold altitude on the throttle stick, and hold
     * attitude on roll and pitch. There is no AUX2 mode switch and no manual
     * alternative. A pilot should not have to pick, and every mode boundary is
     * a transient to get wrong.
     *
     * This is not the same as having no fallback. Both loops degrade on their
     * own inputs: guidance drops to throttle passthrough without
     * NAV_VALID_BARO_ALT, and to a rate command without NAV_VALID_ATTITUDE.
     * Those are sensor failures, not modes. */
    s_Mission.mode = EMISSION_MODE_ALTITUDE_HOLD;

    // RC arm-switch intent, edge-detected. rc.c applies the hysteresis.
    ArmIntent_t rcIntent = ARM_INTENT_NONE;
    if (s_Mission.haveRc) {
        bool armSwitch = s_Mission.lastRc.arm_switch != 0U;
        if (armSwitch && !s_Mission.rcArmedRegion) {
            rcIntent = ARM_INTENT_ARM;
        } else if (!armSwitch && s_Mission.rcArmedRegion) {
            rcIntent = ARM_INTENT_DISARM;
        }
        s_Mission.rcArmedRegion = armSwitch;
    }

    // Shell arm request (event).
    ArmIntent_t shellIntent = ARM_INTENT_NONE;
    umsg_arming_request_t req;
    if (umsg_arming_request_receive(s_Mission.arm_req_sub, &req, 0)) {
        shellIntent = req.arm ? ARM_INTENT_ARM : ARM_INTENT_DISARM;
    }

    // A raised arm switch is a standing request, not a one-shot edge: the
    // attitude gate can take seconds to open, and an edge-only request would be
    // dropped and never retried while the pilot holds the switch up. The
    // request is cleared the moment the switch leaves the armed region.
    if (rcIntent == ARM_INTENT_ARM) {
        s_Mission.rcArmPending = true;
    }
    if (!s_Mission.rcArmedRegion) {
        s_Mission.rcArmPending = false;
    }

    // A disarm from either source wins; otherwise arm if armable. A shell
    // request stays one-shot: it is an explicit command, so a rejection is
    // reported and dropped rather than latched.
    if (rcIntent == ARM_INTENT_DISARM || shellIntent == ARM_INTENT_DISARM) {
        if (s_Mission.isArmed) { LOG_INFO("Mission: disarmed"); }
        s_Mission.isArmed       = false;
        s_Mission.rcArmPending  = false;
        s_Mission.pLastBlocker  = NULL;
    } else if (s_Mission.rcArmPending || shellIntent == ARM_INTENT_ARM) {
        char const* pBlocker = s_Mission.isArmed ? NULL : Mission_ArmBlocker();
        if (pBlocker == NULL) {
            if (!s_Mission.isArmed) { LOG_INFO("Mission: armed"); }
            s_Mission.isArmed      = true;
            s_Mission.rcArmPending = false;
            s_Mission.pLastBlocker = NULL;
        } else if (shellIntent == ARM_INTENT_ARM || pBlocker != s_Mission.pLastBlocker) {
            // Every shell refusal is logged, since each request is dropped and
            // its sender needs the answer. The RC switch's standing request is
            // re-checked every iteration, so for it a pointer compare (the
            // reasons are literals) logs once per reason.
            LOG_WARN("Mission: arm blocked - %s", pBlocker);
            s_Mission.pLastBlocker = pBlocker;
        }
    }

    umsg_mission_state_t msg;
    msg.mode           = s_Mission.mode;
    msg.target_pos[0]  = 0.0f;
    msg.target_pos[1]  = 0.0f;
    msg.target_pos[2]  = 0.0f;
    msg.target_heading = 0.0f;
    msg.armed          = s_Mission.isArmed ? 1U : 0U;
    // Whether an arm request would be accepted now; 0 while armed.
    msg.arm_ready      = (!s_Mission.isArmed && Mission_ArmBlocker() == NULL) ? 1U : 0U;
    umsg_mission_state_publish(&msg);
    return eSTATUS_SUCCESS;
}

void Mission_Task(void* args) {
    (void)args;
    Mission_Init();
    while (1) {
        Mission_Update();
    }
}
