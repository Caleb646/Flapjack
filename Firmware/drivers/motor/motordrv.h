#ifndef DRIVERS_MOTOR_MOTOR_DRIVER_H
#define DRIVERS_MOTOR_MOTOR_DRIVER_H

/*
 * Generic, device-agnostic motor (ESC) driver interface.
 *
 * The device layer (devices/motors.c) drives motors only through the
 * MotorDriver_t vtable below, so a DShot backend and a simulation backend are
 * interchangeable at compile time (selected by the driver profile), like the
 * IMU/mag drivers.
 *
 * `Write` takes per-motor throttle in [0.0, 1.0]. `Arm`/`Disarm` perform any
 * ESC handshake; the device layer owns the armed flag.
 *
 * This header is the boundary: it must not depend on any backend header.
 */

#include "core/core.h"

#include "target.h"

typedef struct MotorDriver_s {
    void* ctx;
    eSTATUS_t (*Write) (void* ctx, float const throttles[BRD_MOTOR_COUNT]);
    eSTATUS_t (*Arm) (void* ctx);
    eSTATUS_t (*Disarm) (void* ctx);
} MotorDriver_t;

eSTATUS_t MotorDrv_Init (MotorDriver_t* pOutDriver);

/*
 * Brings the ESCs' own settings in line with the target config, and leaves the
 * motor lines driven low, ready for DShot. The ESCs must be powered. It
 * bit-bangs with busy waits and interrupts off per byte, for a few seconds, so
 * call it only while disarmed from the task that owns the motor pins. A failure
 * leaves the ESCs on whatever settings they already hold, so it is reported but
 * not fatal.
 */
eSTATUS_t MotorDrv_ConfigureEscs (void);

#endif // DRIVERS_MOTOR_MOTOR_DRIVER_H
