#include "tasks/gcs/command.h"

#include "tasks/gcs/gcs.h"

#include "target.h"

#include "common/pid.h"
#include "core/core.h"

#include "umsg_tune.h"
#include "umsg_arming.h"
#include "umsg_gcs.h"
#include "umsg_status.h"

#include "flapjack.pb.h"
#include <pb_decode.h>

#include <stdbool.h>
#include <stdint.h>

// ---------------------------------------------------------------------------
// Command handlers
// ---------------------------------------------------------------------------

static void Command_HandleSetPid (SetPidCmd const* pCmd) {

    uint32_t axisIdx = 0U;
    switch (pCmd->axis) {
    case Axis_ROLL: axisIdx = AXIS_IDX_ROLL; break;
    case Axis_PITCH: axisIdx = AXIS_IDX_PITCH; break;
    case Axis_YAW: axisIdx = AXIS_IDX_YAW; break;
    case Axis_THROTTLE: axisIdx = AXIS_IDX_THROTTLE; break;
    default: LOG_WARN ("Shell: unknown axis %d", (int)pCmd->axis); return;
    }

    umsg_tune_gain_t gain;
    switch (pCmd->gain) {
    case PidGainType_KP: gain = TUNE_PID_GAIN_KP; break;
    case PidGainType_KI: gain = TUNE_PID_GAIN_KI; break;
    case PidGainType_KD: gain = TUNE_PID_GAIN_KD; break;
    case PidGainType_INTEGRAL_LIMIT: gain = TUNE_PID_GAIN_INTEGRAL_LIMIT; break;
    default: LOG_WARN ("Shell: unknown gain type %d", (int)pCmd->gain); return;
    }

    umsg_tune_pid_t msg = { .axis = (uint8_t)axisIdx, .gain = gain, .value = pCmd->value };
    umsg_tune_pid_publish (&msg);

    /*
     * Printed in micro-units, not with %f. tfp_format handles only u/d/x/c/s,
     * so a %f prints nothing at all (and does not consume its vararg). Scaling
     * to an integer is the convention the LOG_*_FLOATS macros already use. The
     * scale is 1e6 because the rate gains go as small as ~1e-6.
     */
    LOG_INFO (
    "Shell: set pid axis=%d gain=%d value=%d e-6",
    (int)pCmd->axis,
    (int)pCmd->gain,
    (int)(pCmd->value * 1000000.0F)
    );
}

static void Command_HandleArm (ArmCmd const* pCmd) {

    umsg_arming_request_t msg = { .arm = pCmd->arm ? 1U : 0U };
    umsg_arming_request_publish (&msg);
    LOG_INFO ("Shell: arm request %d", (int)pCmd->arm);
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

// Telemetry applies it; logged here, because gcstx must never log.
static void Command_HandleStream (StreamCmd const* pCmd) {

    if (pCmd->msg_id < GCS_MSG_ATTITUDE || pCmd->msg_id > GCS_MSG_MAG_RAW) {
        LOG_WARN ("Shell: no telemetry message %u to stream", (unsigned)pCmd->msg_id);
        return;
    }
    if (pCmd->axis > Axis_YAW) {
        LOG_WARN ("Shell: RateLoop has no axis %d", (int)pCmd->axis);
        return;
    }
    umsg_gcs_stream_t msg = {
        .msg_id = (uint8_t)pCmd->msg_id,
        .hz     = (uint16_t)((pCmd->hz > UINT16_MAX) ? UINT16_MAX : pCmd->hz),
        .reset  = pCmd->reset ? 1U : 0U,
        .axis   = (uint8_t)pCmd->axis,
    };
    umsg_gcs_stream_publish (&msg);
    if (pCmd->reset) {
        LOG_INFO ("Shell: stream %u at its default rate", (unsigned)msg.msg_id);
    } else {
        LOG_INFO ("Shell: stream %u at %u Hz, axis %u", (unsigned)msg.msg_id, (unsigned)msg.hz, (unsigned)msg.axis);
    }
}

void Command_OnFrame (uint8_t const* pPayload, uint8_t len) {

    Command cmd     = Command_init_zero;
    pb_istream_t in = pb_istream_from_buffer (pPayload, len);
    if (!pb_decode (&in, Command_fields, &cmd)) {
        LOG_ERROR ("Shell: failed to decode command");
        return;
    }

    switch (cmd.which_cmd) {
    case Command_set_pid_tag: Command_HandleSetPid (&cmd.cmd.set_pid); break;
    case Command_arm_disarm_tag: Command_HandleArm (&cmd.cmd.arm_disarm); break;
    case Command_crash_report_tag: CriticalErrorReport (false); break;
    case Command_stream_tag: Command_HandleStream (&cmd.cmd.stream); break;
    case Command_status_tag: {
        umsg_status_request_t req = { 0 };   /* carries nothing; umsg wants one field */
        umsg_status_request_publish (&req);
        break;
    }
    default: LOG_WARN ("Shell: unknown command tag %d", (int)cmd.which_cmd); break;
    }
}
