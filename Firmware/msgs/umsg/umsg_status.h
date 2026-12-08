// Generated with umsg_gen - do not edit by hand
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <umsg_types.h>

// msg structure typedefs
typedef struct
{
    uint8_t unused;
} umsg_status_request_t;

// api function headers
umsg_sub_handle_t umsg_status_request_subscribe(uint32_t prescaler, uint8_t length);
umsg_sub_handle_t umsg_status_request_subscribe_ch(uint32_t prescaler, uint8_t length, uint8_t channel);
void umsg_status_request_publish(umsg_status_request_t* data);
void umsg_status_request_publish_ch(umsg_status_request_t* data, uint8_t channel);
uint8_t umsg_status_request_receive(umsg_sub_handle_t queue, umsg_status_request_t* data, uint32_t timeout);
// Running total of publishes; wraps, so diff two reads as unsigned. Only exact
// while the topic has a single publisher (one task, no ISR): see umsg_publish.
uint32_t umsg_status_request_count(void);


#ifdef __cplusplus
}
#endif

