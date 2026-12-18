#ifndef MC_MOTORS_H
#define MC_MOTORS_H

#include <stdbool.h>

#include "core/core.h"

#include "target.h"

#include "drivers/motor/motordrv.h"

typedef struct {
    MotorDriver_t drv;
    bool armed;
} Motors_t;

eSTATUS_t Motors_Init (Motors_t* pOutMotors);
eSTATUS_t Motors_Write (Motors_t* pMotors, float throttles[BRD_MOTOR_COUNT]);
eSTATUS_t Motors_Arm (Motors_t* pMotors);
eSTATUS_t Motors_Disarm (Motors_t* pMotors);
/* Brings the ESCs' own settings in line with the target config. They must be
 * powered, and it takes a few seconds; see MotorDrv_ConfigureEscs. */
eSTATUS_t Motors_ConfigureEscs (void);

#endif // MC_MOTORS_H
