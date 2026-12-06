// Generated with umsg_gen - do not edit by hand
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <umsg_types.h>

// msg structure typedefs
typedef struct
{
    float roll;
    float pitch;
    float yaw;
    float throttle;
    uint8_t arm_switch;
    uint8_t link_ok;
} umsg_rc_manual_t;

// api function headers
umsg_sub_handle_t umsg_rc_manual_subscribe(uint32_t prescaler, uint8_t length);
umsg_sub_handle_t umsg_rc_manual_subscribe_ch(uint32_t prescaler, uint8_t length, uint8_t channel);
void umsg_rc_manual_publish(umsg_rc_manual_t* data);
void umsg_rc_manual_publish_ch(umsg_rc_manual_t* data, uint8_t channel);
uint8_t umsg_rc_manual_receive(umsg_sub_handle_t queue, umsg_rc_manual_t* data, uint32_t timeout);
// Running total of publishes; wraps, so diff two reads as unsigned. Only exact
// while the topic has a single publisher (one task, no ISR): see umsg_publish.
uint32_t umsg_rc_manual_count(void);


#ifdef __cplusplus
}
#endif

