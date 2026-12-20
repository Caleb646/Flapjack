#include "tasks/control/control.h"
#include "tasks/control/mixer.h"

#include "common/maths.h"
#include "common/pid.h"

#include "devices/motors.h"
#include "devices/servos.h"

#include "umsg_actuator.h"
#include "umsg_control.h"
#include "umsg_mission.h"
#include "umsg_power.h"
#include "umsg_rate.h"
#include "umsg_tune.h"

#include "FreeRTOS.h"

#include <string.h>

/*
 * The IMU clocks this loop directly: one iteration per rate.gyro sample, at
 * 800 Hz. The rate PID closes on that sample rather than on nav's copy of it.
 *
 * The loop does not wait on nav or guidance. Blocking on either made their
 * publish rate this loop's clock and left the actuator loop at the mercy of the
 * whole chain above it. It does not run on its own timer either. A 500 Hz tick
 * against a 400 Hz IMU reused about one gyro sample in five, which the D term
 * reads as zero rate change, and the extra hop through nav added up to a
 * period of latency. The sensor layer sits below control, so subscribing to it
 * directly is within the layer rules. The rate setpoint and mission stay
 * latest-value reads.
 *
 * A timeout runs no control. The PIDs and mixer step only on a fresh sample,
 * and a timed-out iteration just resends the last actuator command. Stepping
 * them on a repeated gyro sample integrates and differentiates a value nobody
 * measured. What the timeout still provides is a frame clock that survives a
 * stalled IMU, so the ESC handshake and the motor stream keep their cadence.
 *
 * The timeout must be at most 5 ms, because Dshot_Arm needs a frame at least
 * that often and this loop is its only clock. It must be at least a 400 Hz
 * period plus one tick, because a tick-based timeout can expire up to a tick
 * early: at 3 ms it fired between 2.5 ms samples ~190 times a second. With the
 * IMU live at 800 Hz it never fires.
 */
#define CONTROL_IMU_TIMEOUT_MS 4U

/* actuator.outputs has fixed-size arrays (umsg lengths are literals), sized for
 * the largest board. */
STATIC_ASSERT (BRD_MOTOR_COUNT <= 2, "actuator.outputs motor[] is too short for this board");
STATIC_ASSERT (BRD_SERVO_COUNT <= 2, "actuator.outputs servo_us[] is too short for this board");

// Plausible bounds on one control interval. dt is still MEASURED rather than
// assumed from the period above, because an overrun should scale the integral
// and derivative by the time that actually passed, not by the time intended.
#define CONTROL_DT_MIN_S 0.0005f
#define CONTROL_DT_MAX_S 0.02f

typedef struct {
    umsg_sub_handle_t    gyro_sub;
    umsg_sub_handle_t    setpoint_sub;
    umsg_sub_handle_t    mission_sub;
    umsg_sub_handle_t    tune_sub;
    umsg_sub_handle_t    power_sub;
    uint32_t             usLastUpdateTime;
    umsg_rate_gyro_t     gyro;
    umsg_mission_state_t mission;
    umsg_rate_setpoint_t sp;
    umsg_power_battery_t power;
    /* Write counts are running totals of SUCCESSFUL writes. An armed vehicle
     * whose motor count stops climbing is not driving its ESCs, whatever the
     * reason, including a failed servo write returning before the motor one. */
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
/* g_Mixer holds a command computed since the motors last went live. Without it
 * a timeout straight after arming would resend the previous flight's outputs. */
static bool     s_outputsLive = false;
/* The last mix's MIXER_SAT_* mask, applied to the next sample's PIDs. The mixer
 * runs after the PIDs, so one sample late is the soonest it can be known. */
static uint32_t s_mixerSat    = 0U;
/* Whether the actuators are being run for a connected battery: the ESC settings
 * pass has run and the servos have their neutral pulse. See Control_FollowBattery. */
static bool     s_batteryLive = false;

#if CFG_FLIGHT_CAPTURE_SAMPLES > 0
/* bench.py unpacks this with CAPTURE_SAMPLE_FMT: change the two together. */
typedef struct {
    uint32_t timestamp_us;
    float    gyro_dps[3];
    float    setpoint_dps[3];
    float    pid[3];          /* rate PID outputs, the mixer's normalised commands */
    float    thrust;
    float    motor[2];
    uint16_t servo_us[2];
} CaptureSample_t;
STATIC_ASSERT (sizeof (CaptureSample_t) == 56U, "bench.py's CAPTURE_SAMPLE_FMT unpacks 56 bytes");

typedef struct {
    uint32_t        count;   /* samples written since the last arm */
    CaptureSample_t samples[CFG_FLIGHT_CAPTURE_SAMPLES];
} FlightCapture_t;

/* Not static: nothing in the firmware reads it, so a static would have its writes
 * optimised away, and bench finds it by this symbol. */
FlightCapture_t g_FlightCapture;
#endif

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

    /* Published here, after both writes, so it reports what reached the
     * hardware: nothing while disarmed, and a repeat on a gyro timeout. */
    umsg_actuator_outputs_t out = { .timestamp_us = s_Control.gyro.timestamp_us,
                                    .saturation   = s_mixerSat };
    for (uint32_t i = 0; i < BRD_MOTOR_COUNT; ++i) {
        out.motor[i] = g_Mixer.motorOutputs[i];
    }
    for (uint32_t i = 0; i < BRD_SERVO_COUNT; ++i) {
        out.servo_us[i] = g_Mixer.servoOutputs[i];
    }
    umsg_actuator_outputs_publish(&out);
    return eSTATUS_SUCCESS;
}

/*
 * Neutral tilt once a battery is connected, and after every disarm. The servos get no
 * pulses while disarmed, so they sit wherever the last disturbance left them. A
 * reset leaves their signal lines undriven for seconds, and on the bench one
 * swung 90 deg during a flash and stayed there.
 */
static void Control_CenterServos(void) {

    uint16_t center[BRD_SERVO_COUNT];
    for (uint32_t i = 0; i < BRD_SERVO_COUNT; ++i) {
        center[i] = SERVO_CENTER_US_DC;
    }
    if (STATUS_FAIL(Servos_Write(center))) {
        LOG_ERROR("Control: failed to center servos");
    }
}

/* A 0 us pulse: the PWM output holds the pin low, so nothing back-feeds an
 * unpowered servo. */
static void Control_ParkServos(void) {

    uint16_t const off[BRD_SERVO_COUNT] = { 0 };
    if (STATUS_FAIL(Servos_Write(off))) {
        LOG_ERROR("Control: failed to park servos");
    }
}

/*
 * The USB-only interlock (devices/power.h): no actuator pin is driven high
 * without a battery. The motor lines idle low and DShot frames go out only
 * while armed, which Mission refuses without a battery, and the servos start
 * at 0 us. So what waits for the battery is the ESC settings pass and the
 * servos' neutral pulse.
 *
 * The settings pass runs here rather than before the scheduler, because on V4
 * the ESCs may only get power long after boot. While it runs, everything below
 * this task's priority stalls for its few seconds; it only ever runs disarmed.
 *
 * A battery lost while armed changes nothing until disarm. That is a sagging
 * or failing pack mid-flight, and stopping the outputs then is worse than the
 * back-feed.
 */
static void Control_FollowBattery(bool armed) {

    bool const present = s_Control.power.present != 0U;
    if (armed || (present == s_batteryLive)) {
        return;
    }
    s_batteryLive = present;
    if (present) {
        if (STATUS_FAIL(Motors_ConfigureEscs())) {
            LOG_WARN("ESC settings not verified on every ESC; they keep what they already hold");
        }
        Control_CenterServos();
    } else {
        Control_ParkServos();
    }
}

eSTATUS_t Control_Init(void) {

    s_Control.gyro_sub          = umsg_rate_gyro_subscribe(1, 1);
    s_Control.setpoint_sub      = umsg_rate_setpoint_subscribe(1, 1);
    s_Control.mission_sub       = umsg_mission_state_subscribe(1, 1);
    s_Control.tune_sub          = umsg_tune_pid_subscribe(1, 1);
    s_Control.power_sub         = umsg_power_battery_subscribe(1, 1);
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

    /* Both are latest-value caches. The queues are length 1 (overwrite) and
     * receive() consumes, so the last value is kept for iterations with no new
     * message. */
    umsg_rate_setpoint_receive(s_Control.setpoint_sub, &s_Control.sp, 0);
    umsg_mission_state_receive(s_Control.mission_sub, &s_Control.mission, 0);
    umsg_power_battery_receive(s_Control.power_sub, &s_Control.power, 0);

    bool armed = s_Control.mission.armed != 0;
    Control_FollowBattery(armed);
#if CFG_FLIGHT_CAPTURE_SAMPLES > 0
    if (armed && !s_prevArmed) {
        g_FlightCapture.count = 0U;
    }
#endif
    if (armed && !s_motors.armed) {
        /*
         * Called every iteration, not only on the arm edge. The ESC arms only
         * after a continuous run of zero-throttle frames, and Dshot_Arm emits
         * exactly one per call. This loop is the frame clock, which puts the
         * frames one IMU sample apart (1.25 ms, inside the 5 ms an ESC
         * tolerates) and keeps the handshake from hogging the CPU. It used to
         * block here for 350 ms.
         *
         * The test uses s_motors.armed rather than the s_prevArmed edge, because
         * the condition has to stay true for the whole handshake, not for one
         * iteration.
         */
        Motors_Arm(&s_motors);
    } else if (!armed && s_prevArmed) {
        Motors_Disarm(&s_motors);
        if (s_batteryLive) {
            Control_CenterServos();
        }
    }
    s_prevArmed = armed;
    s_Control.status.motor_state = s_motors.armed ? CONTROL_MOTORS_ARMED
                                 : armed          ? CONTROL_MOTORS_ARMING
                                                  : CONTROL_MOTORS_DISARMED;

    /* Rate axes only: the throttle axis lives in Guidance's altitude
     * controller, which takes its own copy of the message. */
    umsg_tune_pid_t tune;
    if (umsg_tune_pid_receive(s_Control.tune_sub, &tune, 0) && tune.axis < AXIS_IDX_THROTTLE) {
        PidAxis_t* pAxis = &s_pid.axes[tune.axis];
        switch (tune.gain) {
            case TUNE_PID_GAIN_KP:             pAxis->p = tune.value; break;
            case TUNE_PID_GAIN_KI:             pAxis->i = tune.value; break;
            case TUNE_PID_GAIN_KD:             pAxis->d = tune.value; break;
            case TUNE_PID_GAIN_INTEGRAL_LIMIT: pAxis->integralLimit = tune.value; break;
            default: break;
        }
    }

    /* Resend the held output (see CONTROL_IMU_TIMEOUT_MS). This returns before
     * dt is taken, so the next fresh sample's interval spans the whole gap
     * rather than only the part after the last timeout. */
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
     * While disarmed, the loop does no work and every axis is held reset.
     *
     * It used to run in full and gate only the two actuator WRITES at the
     * bottom. That meant the rate PIDs spent the whole pre-arm hold integrating
     * a stick deflection the vehicle cannot answer. Nothing moves, so the error
     * never shrinks and the integral is pure stored lag. It showed up as a
     * full-differential twitch in the first frames of flight: two opposite
     * 1.000/0.050 motor commands about 15 ms after the props spun.
     *
     * Holding the state reset here, rather than clearing it on the arm edge,
     * means the loop never winds up at all instead of unwinding once
     * afterwards. It also keeps the mixer from leaving live actuator commands
     * in g_Mixer that nothing is executing.
     *
     * The placement is deliberate. The message reads, the arm edge and the TUNE
     * handler all come before this point, because a bench `set_pid` over the
     * shell has to work while disarmed, which is exactly when it would be
     * used. dt is taken above too, so the first armed interval is one period
     * rather than however long the vehicle sat on the ground.
     */
    /* Arming counts as disarmed here. The ESC handshake is still in progress,
     * so the loop holds its state reset and writes no actuators until it is live. */
    if (!armed || !s_motors.armed) {
        for (uint32_t i = 0; i < AXIS_IDX_COUNT; ++i) {
            Pid_ResetAxis (&s_pid.axes[i]);
        }
        s_outputsLive = false;
        s_mixerSat    = 0U;
        return eSTATUS_SUCCESS;
    }

    // Rate PID: the setpoint is in rad/s, rate.gyro xyz_dps[] is in deg/s.
    // Convert targets to deg/s to match the sensor units.
    float pid_data[AXIS_IDX_COUNT];
    float targets[3] = {
        RAD2DEG(s_Control.sp.xyz_rads[0]),
        RAD2DEG(s_Control.sp.xyz_rads[1]),
        RAD2DEG(s_Control.sp.xyz_rads[2]),
    };

    // Pid_UpdateAxis already returns the normalised mixer command, clipped to
    // CFG_PID_MIN/MAX_VALUE (-1..+1). This code used to re-clip to a rate limit
    // and divide by it. That made the +/-5 PID clip bind first and capped every
    // axis at 2.8% of actuator travel.
    /*
     * On the gear the vehicle cannot roll, pitch or turn freely, so a rate
     * error there never closes and the integrator stores it as pure lag.
     * Setting both limits freezes the integrator at the zero that arming left
     * it at, until Guidance sees the takeoff. Found in the SIL: a roll step on
     * the gear left the motors at 0.29/0.05 after the stick centred, and that
     * lopsided thrust turned the vehicle 6 deg.
     */
    bool landed = s_Control.sp.landed != 0U;
    Pid_t* pPid = &s_pid;
    for (uint32_t i = 0; i < 3U; ++i) {
        pPid->axes[i].limitHigh = landed || ((s_mixerSat & MIXER_SAT_HIGH(i)) != 0U);
        pPid->axes[i].limitLow  = landed || ((s_mixerSat & MIXER_SAT_LOW(i)) != 0U);
        pid_data[i] = Pid_UpdateAxis(&pPid->axes[i], s_Control.gyro.xyz_dps[i], targets[i], dt);
    }
    /* Thrust comes down the cascade already closed: the altitude controller in
     * Guidance owns the vertical loop, so the throttle axis is a passthrough
     * here and only the rate axes close on the gyro. */
    pid_data[AXIS_IDX_THROTTLE] = s_Control.sp.thrust;

    /* Every armed step, for the RateLoop telemetry: its subscription keeps
     * only the newest, and the cost is one more copy per loop, about what the
     * actuator.outputs publish costs. */
    umsg_control_rate_loop_t loop = { .timestamp_us = usNow };
    for (uint32_t i = 0; i < 3U; ++i) {
        loop.setpoint_dps[i] = targets[i];
        loop.gyro_dps[i]     = s_Control.gyro.xyz_dps[i];
        loop.p[i]            = pPid->axes[i].pTerm;
        loop.i[i]            = pPid->axes[i].iTerm;
        loop.d[i]            = pPid->axes[i].dTerm;
        loop.output[i]       = pid_data[i];
    }
    umsg_control_rate_loop_publish (&loop);

    s_mixerSat = Mixer_MixMotors(&g_Mixer, pid_data, g_Mixer.motorOutputs);
    memset(g_Mixer.servoOutputs, 0, sizeof(g_Mixer.servoOutputs));
    s_mixerSat |= Mixer_MixServos(&g_Mixer, pid_data, g_Mixer.servoOutputs);
    s_outputsLive = true;

#if CFG_FLIGHT_CAPTURE_SAMPLES > 0
    if (g_FlightCapture.count < CFG_FLIGHT_CAPTURE_SAMPLES) {
        CaptureSample_t* pS = &g_FlightCapture.samples[g_FlightCapture.count++];
        pS->timestamp_us = usNow;
        for (uint32_t i = 0; i < 3U; ++i) {
            pS->gyro_dps[i]     = s_Control.gyro.xyz_dps[i];
            pS->setpoint_dps[i] = targets[i];
            pS->pid[i]          = pid_data[i];
        }
        pS->thrust = s_Control.sp.thrust;
        for (uint32_t i = 0; i < BRD_MOTOR_COUNT; ++i) {
            pS->motor[i] = g_Mixer.motorOutputs[i];
        }
        for (uint32_t i = 0; i < BRD_SERVO_COUNT; ++i) {
            pS->servo_us[i] = g_Mixer.servoOutputs[i];
        }
    }
#endif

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
