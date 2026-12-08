#include "tasks/sim/sim_telemetry.h"

#include "core/core.h"

#include "drivers/sim_link/sim_link.h"

#include "drivers/rx/rx.h"

#include "common/maths.h"
#include "umsg_attitude.h"
#include "umsg_nav.h"
#include "umsg_mission.h"
#include "umsg_actuator.h"
#include "umsg_sensors.h"

#include "FreeRTOS.h"
#include "task.h"

/*
 * Deep enough that draining once per 50 Hz iteration never misses a publish.
 * Baro runs at the bridge's baro rate (~50 Hz) against this task's 50 Hz, so
 * with a depth of 1 ordinary jitter would silently drop samples and
 * under-report the count. The counts below are the pacing metric, so they have
 * to be exact.
 */
#define SIMTLM_SENSOR_QUEUE_DEPTH 8U

/* Control publishes actuator.outputs at the IMU rate, 400 Hz in the SIL, so 8
 * land per iteration. Twice that, because a full queue drops the newest
 * outputs, and the saturation they carry is what this task reports. */
#define SIMTLM_ACTUATOR_QUEUE_DEPTH 16U

eSTATUS_t SimTelemetry_Init (void) {
    return SimLink_Init();
}

void SimTelemetry_Task (void* args) {

    (void)args;

    /* Depth 1 is right here, unlike the sensor queues below: imu_status carries
     * a running total, so the newest message is the whole answer and a missed
     * one costs nothing. */
    umsg_sub_handle_t imu_sub     = umsg_sensors_imu_status_subscribe (1, 1);
    umsg_sub_handle_t att_sub     = umsg_nav_attitude_subscribe (1, 1);
    umsg_sub_handle_t pos_sub     = umsg_nav_position_subscribe (1, 1);
    umsg_sub_handle_t origin_sub  = umsg_nav_origin_subscribe (1, 1);
    umsg_sub_handle_t mission_sub = umsg_mission_state_subscribe (1, 1);
    umsg_sub_handle_t baro_sub    = umsg_sensors_baro_subscribe (1, SIMTLM_SENSOR_QUEUE_DEPTH);
    umsg_sub_handle_t gps_sub     = umsg_sensors_gps_subscribe (1, SIMTLM_SENSOR_QUEUE_DEPTH);
    umsg_sub_handle_t act_sub     = umsg_actuator_outputs_subscribe (1, SIMTLM_ACTUATOR_QUEUE_DEPTH);
    umsg_sub_handle_t sp_sub      = umsg_attitude_setpoint_subscribe (1, 1);

    // Latest-value caches: receive() consumes, so hold the last value for
    // iterations where nothing new arrived.
    umsg_sensors_imu_status_t imuStatus = { 0 };
    umsg_nav_attitude_t  att     = { 0 };
    umsg_nav_position_t  pos     = { 0 };
    umsg_nav_origin_t    origin  = { 0 };
    umsg_mission_state_t mission = { 0 };
    umsg_sensors_baro_t  baro    = { 0 };
    umsg_sensors_gps_t   gps     = { 0 };
    umsg_attitude_setpoint_t sp  = { .quat = { 1.0f, 0.0f, 0.0f, 0.0f } };

    /*
     * Loopback counters. These count messages that reached the END of the
     * sensor chain (driver -> device -> task -> umsg publish), which is what
     * makes the bridge's round-trip assertion meaningful: a parser that decodes
     * a frame and then discards its fields moves SimLink's own frame counter but
     * never moves this one.
     */
    uint32_t baroCount = 0;
    uint32_t gpsCount  = 0;

    for (;;) {
        umsg_sensors_imu_status_receive (imu_sub, &imuStatus, 0);
        umsg_nav_attitude_receive (att_sub, &att, 0);
        umsg_nav_position_receive (pos_sub, &pos, 0);
        umsg_nav_origin_receive (origin_sub, &origin, 0);
        umsg_mission_state_receive (mission_sub, &mission, 0);
        umsg_attitude_setpoint_receive (sp_sub, &sp, 0);

        // Drain each queue rather than take one message, so the count is exact
        // whatever the ratio between the two rates.
        umsg_sensors_baro_t baroRx;
        while (umsg_sensors_baro_receive (baro_sub, &baroRx, 0)) {
            baro = baroRx;
            baroCount++;
        }
        umsg_sensors_gps_t gpsRx;
        while (umsg_sensors_gps_receive (gps_sub, &gpsRx, 0)) {
            gps = gpsRx;
            gpsCount++;
        }
        uint32_t mixerSat = 0U;
        umsg_actuator_outputs_t actRx;
        while (umsg_actuator_outputs_receive (act_sub, &actRx, 0)) {
            mixerSat |= actRx.saturation;
        }

        Vec4f q = { .q1 = att.quat[0], .q2 = att.quat[1], .q3 = att.quat[2], .q4 = att.quat[3] };
        Vec3f euler;
        Quat_ToEulerDeg (&q, &euler);
        Vec4f qSp = { .q1 = sp.quat[0], .q2 = sp.quat[1], .q3 = sp.quat[2], .q4 = sp.quat[3] };
        Vec3f spEuler;
        Quat_ToEulerDeg (&qSp, &spEuler);

        /* The array fields are copied element-wise rather than by a memcpy
         * after the fact: C cannot copy one array into another inside a
         * designated initializer, and splitting the copies out below would mean
         * a forgotten one leaves the field silently zeroed by the initializer.
         * Spelled out here, every field is visible in one place and the
         * compiler checks the counts. */
        SimLinkTelemetry_t tlm = {
            .eulerDeg  = { euler.roll, euler.pitch, euler.yaw },
            .armed     = mission.armed != 0U,
            .imuCount  = imuStatus.sample_count,
            .rcLinkUp  = Rx_IsLinkUp (),
            .baroPa    = baro.pressure,
            .baroCount = baroCount,
            .gpsLat    = gps.lat,
            .gpsLon    = gps.lon,
            .gpsAlt    = gps.alt,
            .gpsSats   = gps.sats,
            .gpsCount  = gpsCount,
            .posNed    = { pos.pos_ned[0], pos.pos_ned[1], pos.pos_ned[2] },
            .velNed    = { pos.vel_ned[0], pos.vel_ned[1], pos.vel_ned[2] },
            .navValid  = att.valid | pos.valid,
            .accelResidualDeg = att.accel_residual_deg,
            .originLat = origin.lat,
            .originLon = origin.lon,
            .mixerSat  = mixerSat,
            .spEulerDeg = { spEuler.roll, spEuler.pitch, spEuler.yaw },
        };
        SimLink_SendTelemetry (&tlm);
        vTaskDelay (pdMS_TO_TICKS (20));   // 50 Hz
    }
}
