#ifndef TASKS_GCS_COMMAND_H
#define TASKS_GCS_COMMAND_H

#include <stdint.h>

/*
 * The shell's commands, private to the gcs. gcs.c calls this from its RX task
 * once a GCS_MSG_COMMAND frame passes CRC, so the payload is a whole, verified
 * Command. Each command reaches the rest of the firmware as a umsg publish.
 */
void Command_OnFrame (uint8_t const* pPayload, uint8_t len);

#endif // TASKS_GCS_COMMAND_H
