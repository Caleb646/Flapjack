#ifndef DRIVERS_RX_RX_H
#define DRIVERS_RX_RX_H

#include "core/core.h"

#include "drivers/serial/uart.h"

/* RC channel layout produced by the receiver. */
#define RC_MAX_CHANNELS 16U
#define RC_CHANNEL_MIN  1000U
#define RC_CHANNEL_MID  1500U
#define RC_CHANNEL_MAX  2000U

/*
 * AETR, the ExpressLRS / EdgeTX / Betaflight default, so a stock radio binds
 * without a custom mix. This used to be AERT, which read a RadioMaster's
 * throttle stick as a yaw-rate command and its centred yaw stick as throttle.
 * Scripts/sim/plan.py mirrors these indices.
 */
#define RC_CHANNEL_IDX_ROLL     0U
#define RC_CHANNEL_IDX_PITCH    1U
#define RC_CHANNEL_IDX_THROTTLE 2U
#define RC_CHANNEL_IDX_YAW      3U
#define RC_CHANNEL_IDX_AUX_1    4U
#define RC_CHANNEL_IDX_AUX_2    5U

/*
 * How long without a valid RC frame before the link counts as lost. The CRSF
 * spec says a receiver in failsafe simply stops transmitting, and recommends
 * the FC waits one second before reacting.
 */
#define RX_LINK_TIMEOUT_US 1000000U

typedef struct {
    uint32_t channels[RC_MAX_CHANNELS];
    UartPort_t port;
    // Timestamp of the last frame that decoded cleanly, and whether one has ever
    // arrived. haveFrame makes a freshly booted FC read as link-DOWN, not link-up.
    uint32_t usLastFrameTime;
    bool haveFrame;
    /*
     * volatile because Rc_Task writes it inside Rx_Update and other tasks, such
     * as SimTelemetry_Task, read it through Rx_IsLinkUp(). Both run on the same
     * core, so a context switch already orders the accesses. volatile is extra
     * insurance on a flag whose whole purpose is to be polled from elsewhere.
     */
    bool volatile linkUp;
} Rx_t;

FJ_DECLARE_SHARED (Rx_t, g_Rx);

eSTATUS_t Rx_Init (void);
eSTATUS_t Rx_Update (uint32_t usCurrentTime, uint32_t usDeltaTime);

// Latest decoded channel positions in microseconds, RC_CHANNEL_MIN..MAX. Held
// from the last good frame, so pair it with Rx_IsLinkUp() to know whether they
// are still live.
static inline uint32_t const* Rx_GetChannels (void) {
    return g_Rx.channels;
}

/*
 * True while RC frames are still arriving. It is only reported. Nothing acts on
 * it yet, so a lost link leaves the vehicle flying its last stick commands. The
 * channels themselves are NOT scrubbed when this goes false. Deciding what a
 * failsafe should actually do is a separate piece of work.
 */
static inline bool Rx_IsLinkUp (void) {
    return g_Rx.linkUp;
}


#endif /* DRIVERS_RX_RX_H */