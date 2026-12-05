#include "tasks/control/control.h"
#include "tasks/control/mixer.h"

#include "common/maths.h"
#include "common/pid.h"

#include "devices/motors.h"
#include "devices/servos.h"

#include "umsg_control.h"
#include "umsg_guidance.h"
#include "umsg_mission.h"
#include "umsg_nav.h"
#include "umsg_rate.h"
#include "umsg_tune.h"

#include "FreeRTOS.h"

#include <string.h>

/*
 * The loop is clocked by the IMU directly - one iteration per rate.gyro
 * sample, 800 Hz - and the rate PID closes on that sample rather than on nav's
 * copy of it.
 *
 * Not through nav or guidance: blocking on either made their publish rate this
 * loop's clock and put the actuator loop at the mercy of the whole chain above
 * it. Not on its own timer either: a 500 Hz tick against a 400 Hz IMU reused
 * about one gyro sample in five, which the D term reads as zero rate change,
 * and the extra hop through nav added up to a period of latency. The sensor
 * layer sits below control, so subscribing to it directly is within the layer
 * rules; nav, guidance and mission stay latest-value reads.
 *
 * A timeout runs no control: the PIDs and mixer step only on a fresh sample,
 * and a timed-out iteration just resends the last actuator command. Stepping
 * them on a repeated gyro integrates and differentiates a value nobody measured.
 * What the timeout still buys is a frame clock that survives a stalled IMU, so
 * the ESC handshake and the motor stream keep their cadence.
 *
 * At most 5 ms, because Dshot_Arm needs a frame at least that often and this
 * loop is its only clock. At least a 400 Hz period plus a tick, because a tick
 * timeout can expire up to a tick early: at 3 ms it fired between 2.5 ms
 * samples ~190 times a second. With the IMU live at 800 Hz it never fires.
 */
#define CONTROL_IMU_TIMEOUT_MS 4U

// Plausible bounds on one control interval. dt is still MEASURED rather than
// assumed from the period above - an overrun should scale the integral and
// derivative by the time that actually passed, not by the time intended.
#define CONTROL_DT_MIN_S 0.0005f
#define CONTROL_DT_MAX_S 0.02f

typedef struct {
    umsg_sub_handle_t    gyro_sub;
    umsg_sub_handle_t    guidance_sub;
    umsg_sub_handle_t    nav_sub;
    umsg_sub_handle_t    mission_sub;
    umsg_sub_handle_t    tune_sub;
    uint32_t             usLastUpdateTime;
    umsg_rate_gyro_t     gyro;
    umsg_nav_state_t     nav;
    umsg_mission_state_t mission;
    umsg_guidance_setpoints_t sp;
    /* Write counts are SUCCESSFUL writes, as running totals: an armed vehicle
     * whose motor count stops climbing is not driving its ESCs, whatever the
     * reason - including a failed servo write returning before the motor one. */
    umsg_control_status_t status;
} Control_t;

static Control_t s_Control;

#define PID_CREATE_AXIS(AXIS_NAME) \
    { .p = CFG_PID_##AXIS_NAME##_P, .i = CFG_PID_##AXIS_NAME##_I, .d = CFG_PID_##AXIS_NAME##_D, .integralLimit = CFG_PID_INTEGRAL_LIMIT }

static Pid_t     s_pid = { .axes = {
    [AXIS_IDX_ROLL] = PID_CREATE_AXIS (ROLL),
    [AXIS_IDX_PITCH] = PID_CREATE_AXIS (PITCH),
    [AXIS_IDX_YAW] = PID_CREATE_AXIS (YAW),
    [AXIS_IDX_THROTTLE] = PID_CREATE_AXIS (THROTTLE),
    }
};

static Motors_t s_motors    = { 0 };
static bool     s_prevArmed = false;
static bool     s_prevAltHold = false;
/* g_Mixer holds a command computed since the motors last went live. Without it
 * a timeout straight after arming would resend the previous flight's outputs. */
static bool     s_outputsLive = false;

static eSTATUS_t Control_WriteOutputs(void) {

    eSTATUS_t status = Servos_Write(g_Mixer.servoOutputs);
    if (STATUS_FAIL(status)) {
        LOG_ERROR("Control: failed to write servo outputs");
        return status;
    }
    s_Control.status.servo_writes++;

    status = Motors_Write(&s_motors, g_Mixer.motorOutputs);
    if (STATUS_FAIL(status)) {
        LOG_ERROR("Control: failed to write motor outputs");
        return status;
    }
    s_Control.status.motor_writes++;

    return eSTATUS_SUCCESS;
}

eSTATUS_t Control_Init(void) {

    s_Control.gyro_sub          = umsg_rate_gyro_subscribe(1, 1);
    s_Control.guidance_sub      = umsg_guidance_setpoints_subscribe(1, 1);
    s_Control.nav_sub           = umsg_nav_state_subscribe(1, 1);
    s_Control.mission_sub       = umsg_mission_state_subscribe(1, 1);
    s_Control.tune_sub          = umsg_tune_pid_subscribe(1, 1);
    s_Control.usLastUpdateTime  = GetMicroseconds();

    eSTATUS_t status = eSTATUS_SUCCESS;
    do {
        if (STATUS_FAIL (Motors_Init (&s_motors))) {
            LOG_ERROR ("Failed to initialize Motors");
            status = eSTATUS_FAILURE;
            break;
        }
        s_Control.status.init_ok |= CONTROL_INIT_MOTORS;

        if (STATUS_FAIL (Servos_Init ())) {
            LOG_ERROR ("Failed to initialize Servos");
            status = eSTATUS_FAILURE;
            break;
        }
        s_Control.status.init_ok |= CONTROL_INIT_SERVOS;
        if (STATUS_FAIL (Mixer_Init ())) {
            LOG_ERROR ("Failed to initialize mixer");
            status = eSTATUS_FAILURE;
            break;
        }
        s_Control.status.init_ok |= CONTROL_INIT_MIXER;
        if (STATUS_FAIL (Pid_Init (&s_pid))) {
            LOG_ERROR ("Failed to initialize pid");
            status = eSTATUS_FAILURE;
            break;
        }
        s_Control.status.init_ok |= CONTROL_INIT_PID;
    } while(0);

    return status;
}

eSTATUS_t Control_Update(void) {

    bool freshImu = umsg_rate_gyro_receive(s_Control.gyro_sub, &s_Control.gyro,
                                           pdMS_TO_TICKS(CONTROL_IMU_TIMEOUT_MS)) != 0U;

    /* Latest-value caches, all three: the queues are length 1 (overwrite) and
     * receive() consumes, so keep the last value for iterations with no new
     * message. */
    umsg_guidance_setpoints_receive(s_Control.guidance_sub, &s_Control.sp, 0);
    umsg_nav_state_receive(s_Control.nav_sub, &s_Control.nav, 0);
    umsg_mission_state_receive(s_Control.mission_sub, &s_Control.mission, 0);

    bool armed = s_Control.mission.armed != 0;
    if (armed && !s_motors.armed) {
        /*
         * Called every iteration, not on the arm edge: the ESC arms only after a
         * continuous run of zero-throttle frames, and Dshot_Arm emits exactly one
         * per call. This loop is the frame clock, which puts them one IMU sample
         * apart - 1.25 ms, inside the 5 ms an ESC tolerates - and keeps the handshake
         * off the CPU. It used to block here for 350 ms.
         *
         * s_motors.armed rather than the s_prevArmed edge, because the condition
         * has to stay true for the whole handshake rather than for one iteration.
         */
        Motors_Arm(&s_motors);
    } else if (!armed && s_prevArmed) {
        Motors_Disarm(&s_motors);
    }
    s_prevArmed = armed;
    s_Control.status.motor_state = s_motors.armed ? CONTROL_MOTORS_ARMED
                                 : armed          ? CONTROL_MOTORS_ARMING
                                                  : CONTROL_MOTORS_DISARMED;

    umsg_tune_pid_t tune;
    if (umsg_tune_pid_receive(s_Control.tune_sub, &tune, 0) && tune.axis < AXIS_IDX_COUNT) {
        PidAxis_t* pAxis = &s_pid.axes[tune.axis];
        switch (tune.gain) {
            case TUNE_PID_GAIN_KP:             pAxis->p = tune.value; break;
            case TUNE_PID_GAIN_KI:             pAxis->i = tune.value; break;
            case TUNE_PID_GAIN_KD:             pAxis->d = tune.value; break;
            case TUNE_PID_GAIN_INTEGRAL_LIMIT: pAxis->integralLimit = tune.value; break;
            default: break;
        }
    }

    /* Held output, see CONTROL_IMU_TIMEOUT_MS. Returns before dt is taken, so
     * the next fresh sample's interval spans the whole gap rather than only the
     * part after the last timeout. */
    if (!freshImu) {
        return (armed && s_motors.armed && s_outputsLive) ? Control_WriteOutputs()
                                                          : eSTATUS_SUCCESS;
    }

    /* The sample's own time, so the scheduling jitter between the IMU publish
     * and this wake-up stays out of the integral and derivative. */
    uint32_t usNow = s_Control.gyro.timestamp_us;
    float dt = (float)(usNow - s_Control.usLastUpdateTime) / 1000000.0f;
    s_Control.usLastUpdateTime = usNow;

    // A stall produces an arbitrarily long interval, and the first sample is
    // measured against Control_Init. Neither is a real control interval; bound
    // dt rather than let it scale the integral and derivative terms.
    dt = clipf32(dt, CONTROL_DT_MIN_S, CONTROL_DT_MAX_S);

    /*
     * Disarmed, the loop does no work and every axis is held reset.
     *
     * It used to run in full and gate only the two actuator WRITES at the
     * bottom, which meant the rate PIDs spent the whole pre-arm hold
     * integrating a stick deflection the vehicle cannot answer - nothing moves,
     * so the error never reduces and the integral is pure stored lag. It landed
     * as a full-differential twitch in the first frames of flight: two opposite
     * 1.000/0.050 motor commands about 15 ms after the props spun.
     *
     * Holding the state reset here rather than clearing it on the arm edge is
     * the difference between the loop never winding up and unwinding it once
     * afterwards. It also keeps the mixer from leaving live actuator commands
     * in g_Mixer that nothing is executing.
     *
     * Placement is deliberate. The message reads, the arm edge and the TUNE
     * handler are all upstream: a bench `set_pid` over the shell has to work
     * while disarmed, which is precisely when it would be used. dt is taken
     * above too, so the first armed interval is one period rather than however
     * long the vehicle sat on the ground.
     */
    /* Arming counts as disarmed here: the ESC is still being handshaken, so the
     * loop holds its state reset and writes no actuators until it is live. */
    if (!armed || !s_motors.armed) {
        for (uint32_t i = 0; i < AXIS_IDX_COUNT; ++i) {
            Pid_ResetAxis (&s_pid.axes[i]);
        }
        /* So the altitude-hold entry below sees a genuine entry on arming,
         * rather than carrying s_prevAltHold across a disarm from the last
         * flight and skipping its own reset. */
        s_prevAltHold = false;
        s_outputsLive = false;
        return eSTATUS_SUCCESS;
    }

    // Rate PID: guidance w[] is in rad/s, rate.gyro xyz_dps[] is in deg/s.
    // Convert targets to deg/s to match the sensor units.
    float pid_data[AXIS_IDX_COUNT];
    float targets[3] = {
        RAD2DEG(s_Control.sp.w[0]),
        RAD2DEG(s_Control.sp.w[1]),
        RAD2DEG(s_Control.sp.w[2]),
    };

    // Pid_UpdateAxis already returns the normalised mixer command, clipped to
    // CFG_PID_MIN/MAX_VALUE (-1..+1). Re-clipping to a rate limit and dividing
    // by it - as this did - made the +/-5 PID clip bind first and capped every
    // axis at 2.8% of actuator travel.
    Pid_t* pPid = &s_pid;
    for (uint32_t i = 0; i < 3U; ++i) {
        pid_data[i] = Pid_UpdateAxis(&pPid->axes[i], s_Control.gyro.xyz_dps[i], targets[i], dt);
    }
    /*
     * Throttle. In MANUAL, vel_b[2] is the normalised collective the mixer
     * consumes and passes straight through. In ALTITUDE_HOLD it is a TARGET
     * ALTITUDE in metres, and the throttle PID trims around a hover
     * feedforward to reach it.
     *
     * This axis is deliberately not folded into the rate loop above: those
     * three close on gyro, and there is no gyro for the vertical axis. It
     * closes on the nav altitude estimate instead.
     *
     * NAV_VALID_BARO_ALT is checked here rather than trusted from guidance:
     * the estimate can drop out between the two tasks, and closing a loop on
     * an altitude that no longer exists commands full throttle at whatever the
     * stale error was.
     */
    bool altHold = (s_Control.nav.valid & NAV_VALID_BARO_ALT) != 0U;

    /* Entering the mode - or arming into it - starts from a clean integrator.
     * A stale one carries in the wind-up from the last engagement and spends
     * the first second of the hold unwinding it. */
    if (altHold && (!s_prevAltHold || !s_prevArmed)) {
        Pid_ResetAxis (&s_pid.axes[AXIS_IDX_THROTTLE]);
    }
    s_prevAltHold = altHold;

    if (altHold) {
        float alt = -s_Control.nav.pos_ned[2];   // NED, down positive
        float vz  = -s_Control.nav.vel_ned[2];   // climb rate, up positive
        float trim = Pid_UpdateAxis(&pPid->axes[AXIS_IDX_THROTTLE], alt, s_Control.sp.vel_b[2], dt);
        /*
         * Vertical damping, on the climb-rate ERROR rather than on vz itself.
         * It lives outside the PID because it is derived from a different (and
         * far cleaner) estimate than the one the PID closes on - see
         * CFG_ALT_HOLD_VZ_DAMPING.
         *
         * Subtracting the COMMANDED rate is what keeps this a damper rather
         * than a brake. Against raw vz it opposed the climb the pilot had just
         * asked for: at the full 1 m/s stick the term contributes -0.5 of
         * throttle, which P and I then have to manufacture back, so the vehicle
         * settled ~0.4 m under the target with the integrator pinned at
         * CFG_PID_INTEGRAL_LIMIT for the whole climb - and ballooned when the
         * stick centred, because the pinned integrator was left with nothing to
         * cancel. Zeroed in a tracked climb, the term now only fights the part
         * of vz the pilot did not ask for, and carries the climb-rate
         * feedforward for free.
         *
         * sp.climb_rate is d(sp.vel_b[2])/dt by construction (guidance.c); that
         * is the invariant this depends on, not merely a convenience.
         */
        trim -= CFG_ALT_HOLD_VZ_DAMPING * (vz - s_Control.sp.climb_rate);

        /*
         * Tilt compensation. Lift is the VERTICAL component of thrust, so a
         * banked or pitched airframe loses it as cos(tilt) - 13% at the 30 deg
         * angle limit (see CFG_ANGLE_MAX_DEG). Without this the integrator has
         * to discover that deficit and cancel it, and it has only
         * CFG_PID_INTEGRAL_LIMIT (0.3) of authority to do it with.
         *
         * cosTilt is the bottom-right element of the body->NED rotation, the
         * same one Nav_VerticalAccelUp forms its row from. Multiplying the WHOLE
         * command - feedforward included, not just the trim - is the point: it
         * is the hover thrust that is being projected away.
         *
         * Floored at 0.5 (60 deg, 2x boost) so an extreme attitude cannot ask
         * for unbounded throttle. Written as !(x > 0.5) rather than (x < 0.5) so
         * a NaN quaternion floors instead of propagating - same idiom as the dt
         * guard in pid.c.
         *
         * NOT the same thing as the mixer's ABS(pitch) collective term, which
         * gives back lift lost to ROTOR tilt relative to the airframe. Bank of
         * the airframe itself is what this covers.
         */
        float q2      = s_Control.nav.quat[1];
        float q3      = s_Control.nav.quat[2];
        float cosTilt = 1.0f - (2.0f * ((q2 * q2) + (q3 * q3)));
        if (!(cosTilt > 0.5f)) {
            cosTilt = 0.5f;
        }

        pid_data[AXIS_IDX_THROTTLE] =
            clipf32((CFG_HOVER_THROTTLE + trim) / cosTilt, 0.0f, 1.0f);
    } else {
        pid_data[AXIS_IDX_THROTTLE] = s_Control.sp.vel_b[2];
    }

    Mixer_MixMotors(&g_Mixer, pid_data, g_Mixer.motorOutputs);
    memset(g_Mixer.servoOutputs, 0, sizeof(g_Mixer.servoOutputs));
    Mixer_MixServos(&g_Mixer, pid_data, g_Mixer.servoOutputs);
    s_outputsLive = true;

    return Control_WriteOutputs();
}

void Control_Task(void* args) {
    (void)args;
    Control_Init();
    while (1) {
        Control_Update();   // blocks until the IMU publishes
        /* Here rather than inside Control_Update, which returns early on most
         * paths; published every iteration so its count is the loop rate. */
        umsg_control_status_publish (&s_Control.status);
    }
}
