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
 *   FC -> PC : ServoCmd, MotorCmd (sent by TX helpers)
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
 * 5 is retired (was Telemetry, now the gcs's own messages, tasks/gcs/telemetry.c).
 * 7 is retired (was BaroData). Do not reuse any of them: an older bridge on the
 * other end of the wire would still be sending them, and they would decode as
 * whatever took their place. */
#define SIM_MSG_SERVO     3U
#define SIM_MSG_MOTOR     4U
/* 6 is GCS_MSG_COMMAND (tasks/gcs/gcs.h), in the same namespace. */

/* The largest payload this module encodes: SIM_PB_H_MAX_SIZE (40), checked in
 * sim_link.c. main.c checks that the gcs carries it. */
#define SIM_MAX_PAYLOAD 40U

typedef eSTATUS_t (*SimLink_Send_t) (uint8_t msgId, uint8_t const* pPayload, uint8_t len);

/* GPS has no id here on purpose. It arrives as real UBX on the GPS UART, for
 * the same reason RC moved onto real CRSF. See tasks/gps/. */

// One-time init. Call once from main.c before the scheduler starts, with the
// function that frames and sends a payload (Gcs_SendFrame).
eSTATUS_t SimLink_Init (SimLink_Send_t send);

// --- Actuator TX (FC -> PC) -------------------------------------------------
eSTATUS_t SimLink_SendServos (float const* anglesRad, uint32_t count);
eSTATUS_t SimLink_SendThrottles (float const* throttles, uint32_t count);

#endif // DRIVERS_SIM_LINK_SIM_LINK_H
