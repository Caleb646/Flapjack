#ifndef DRIVERS_SIM_LINK_SIM_LINK_H
#define DRIVERS_SIM_LINK_SIM_LINK_H

/*
 * Protobuf codec for the JSBSim HIL link (CM7 only). It encodes the messages
 * defined in msgs/proto/defs/sim.proto. The wire itself belongs to the gcs
 * (tasks/gcs/gcs.c), which owns the UART and the framing. main.c hands this
 * module the gcs's send function, so a driver never includes a task header.
 * The sim actuator backends (servo/motor) talk to the PC only through
 * this module:
 *
 *   FC -> PC : ServoCmd, MotorCmd, Telemetry (sent by TX helpers)
 *
 * NOTHING arrives here any more. Every inbound path was retired in favour of a
 * wire the firmware has to parse for real:
 *
 *   - RC used to be an RcInput frame decoded straight into g_Rx.channels, which
 *     skipped the UART ISR, the CRSF deframing, the CRC and the channel
 *     mapping. It is real CRSF on the RX UART now.
 *   - IMU, mag and baro used to be SensorData and BaroData, decoded past the
 *     drivers into sim backends. All three parts are emulated in Renode now
 *     (the .cs models in Scripts/renode/) and read through their real drivers over emulated
 *     SPI, so the register maps, the chip selects and the barometer's
 *     compensation polynomial are all exercised rather than stepped over.
 *   - GPS never had a frame here, for the same reason.
 *
 * The module always compiles. SIM_HIL only decides whether main.c activates it,
 * so hardware builds keep it type-checked without ever running it.
 */

#include "core/core.h"

#include <stdbool.h>
#include <stdint.h>

// Frame message ids (must match the PC bridge and sim.proto comment). These
// share one namespace with every other gcs frame. See
// GCS_MSG_COMMAND in tasks/gcs/gcs.h.
/* 1 is retired (was SensorData: accel, gyro, mag). 2 is retired (was RcInput).
 * 7 is retired (was BaroData). Do not reuse any of them: an older bridge on the
 * other end of the wire would still be sending them, and they would decode as
 * whatever took their place. */
#define SIM_MSG_SERVO     3U
#define SIM_MSG_MOTOR     4U
#define SIM_MSG_TELEMETRY 5U
/* 6 is GCS_MSG_COMMAND (tasks/gcs/gcs.h), in the same namespace. */

/* The largest payload this module encodes: Telemetry_size (157), checked in
 * sim_link.c. main.c checks that the gcs carries it. */
#define SIM_MAX_PAYLOAD 160U

typedef eSTATUS_t (*SimLink_Send_t) (uint8_t msgId, uint8_t const* pPayload, uint8_t len);

/* GPS has no id here on purpose. It arrives as real UBX on the GPS UART, for
 * the same reason RC moved onto real CRSF. See tasks/gps/. */

// One-time init. Call once from main.c before the scheduler starts, with the
// function that frames and sends a payload (Gcs_SendFrame).
eSTATUS_t SimLink_Init (SimLink_Send_t send);

// --- Actuator / telemetry TX (FC -> PC) -------------------------------------
eSTATUS_t SimLink_SendServos (float const* anglesRad, uint32_t count);
eSTATUS_t SimLink_SendThrottles (float const* throttles, uint32_t count);

/*
 * Telemetry payload, gathered by tasks/sim/sim_telemetry.c.
 *
 * The baro/gps members are a loopback of what the FC decoded. They are read from
 * the umsg topics rather than from this module's own decode slots on purpose:
 * the round trip the bridge asserts on then covers the driver, the device and
 * the publish, not just the frame. It is a struct because the field list is far
 * too long for positional arguments.
 */
typedef struct {
    /* The vectors are arrays, not pointers, so their length is part of the type
     * rather than a comment nobody can check. */
    float    eulerDeg[3];   // deg [roll, pitch, yaw]
    bool     armed;
    uint32_t imuCount;      // sensors_imu_status, i.e. samples the IMU task read
    bool     rcLinkUp;

    float    baroPa;
    uint32_t baroCount;

    double   gpsLat;
    double   gpsLon;
    float    gpsAlt;
    uint32_t gpsSats;
    uint32_t gpsCount;

    /* Estimator output, NOT a loopback. See the nav_* comment in sim.proto.
     * NED frame with down positive, straight from umsg_nav_position_t. */
    float    posNed[3];   // metres
    float    velNed[3];   // metres/second
    uint32_t navValid;    // NAV_VALID_* bitmask
    float    accelResidualDeg;  // estimator innovation, deg (Nav_AccelResidualDeg)
    double   originLat;   // degrees, the NED origin posNed is measured from
    double   originLon;
    uint32_t mixerSat;    // MIXER_SAT_* bits ORed since the last frame
    float    spEulerDeg[3];   // attitude.setpoint, deg [roll, pitch, yaw]
} SimLinkTelemetry_t;

eSTATUS_t SimLink_SendTelemetry (SimLinkTelemetry_t const* pTelemetry);

#endif // DRIVERS_SIM_LINK_SIM_LINK_H
