// Generated with umsg_gen - do not edit by hand
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <umsg_types.h>

// msg structure typedefs
typedef struct
{
    uint8_t msg_id;
    uint16_t hz;
    uint8_t reset;
    uint8_t axis;
} umsg_gcs_stream_t;

// api function headers
umsg_sub_handle_t umsg_gcs_stream_subscribe(uint32_t prescaler, uint8_t length);
umsg_sub_handle_t umsg_gcs_stream_subscribe_ch(uint32_t prescaler, uint8_t length, uint8_t channel);
void umsg_gcs_stream_publish(umsg_gcs_stream_t* data);
void umsg_gcs_stream_publish_ch(umsg_gcs_stream_t* data, uint8_t channel);
uint8_t umsg_gcs_stream_receive(umsg_sub_handle_t queue, umsg_gcs_stream_t* data, uint32_t timeout);
// Running total of publishes; wraps, so diff two reads as unsigned. Only exact
// while the topic has a single publisher (one task, no ISR): see umsg_publish.
uint32_t umsg_gcs_stream_count(void);


#ifdef __cplusplus
}
#endif

