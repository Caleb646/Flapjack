#include "drivers/sim_link/sim_link.h"

#include "target.h"

#include "core/core.h"

#include "sim.pb.h"
#include "pb_encode.h"

#include <string.h>

STATIC_ASSERT (SIM_PB_H_MAX_SIZE <= SIM_MAX_PAYLOAD, "a sim message outgrew SIM_MAX_PAYLOAD");

static SimLink_Send_t s_send;

eSTATUS_t SimLink_Init (SimLink_Send_t send) {

    if (!send) {
        return eSTATUS_NULL_ARG;
    }
    s_send = send;
    return eSTATUS_SUCCESS;
}

/* --- TX helpers ------------------------------------------------------------ */

static eSTATUS_t SimLink_SendFrame (uint8_t id, pb_msgdesc_t const* fields, void const* msg) {
    uint8_t payload[SIM_MAX_PAYLOAD];
    pb_ostream_t os = pb_ostream_from_buffer (payload, sizeof (payload));
    if (!pb_encode (&os, fields, msg)) {
        return eSTATUS_FAILURE;
    }
    if (!s_send) {
        return eSTATUS_FAILURE;
    }
    return s_send (id, payload, (uint8_t)os.bytes_written);
}

eSTATUS_t SimLink_SendServos (float const* anglesRad, uint32_t count) {
    ServoCmd msg = ServoCmd_init_zero;
    if (count > 8U) {
        count = 8U;
    }
    msg.angle_count = (pb_size_t)count;
    memcpy (msg.angle, anglesRad, count * sizeof (float));
    return SimLink_SendFrame (SIM_MSG_SERVO, ServoCmd_fields, &msg);
}

eSTATUS_t SimLink_SendThrottles (float const* throttles, uint32_t count) {
    MotorCmd msg = MotorCmd_init_zero;
    if (count > 8U) {
        count = 8U;
    }
    msg.throttle_count = (pb_size_t)count;
    memcpy (msg.throttle, throttles, count * sizeof (float));
    return SimLink_SendFrame (SIM_MSG_MOTOR, MotorCmd_fields, &msg);
}
