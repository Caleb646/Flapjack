// Generated with umsg_gen - do not edit by hand
#include <umsg.h>
#include <umsg_gcs.h>

// msg instances
static umsg_msg_metadata_t msg_gcs_stream = {.name = "gcs_stream"};

// msg api's
// gcs_stream
umsg_sub_handle_t umsg_gcs_stream_subscribe(uint32_t prescaler, uint8_t length)
{
    return umsg_subscribe(&msg_gcs_stream, prescaler, sizeof(umsg_gcs_stream_t), length, 0);
}
umsg_sub_handle_t umsg_gcs_stream_subscribe_ch(uint32_t prescaler, uint8_t length, uint8_t channel)
{
    return umsg_subscribe(&msg_gcs_stream, prescaler, sizeof(umsg_gcs_stream_t), length, channel);
}
void umsg_gcs_stream_publish(umsg_gcs_stream_t* data)
{
    umsg_publish(&msg_gcs_stream, data, 0);
}
void umsg_gcs_stream_publish_ch(umsg_gcs_stream_t* data, uint8_t channel)
{
    umsg_publish(&msg_gcs_stream, data, channel);
}
uint8_t umsg_gcs_stream_receive(umsg_sub_handle_t queue, umsg_gcs_stream_t* data, uint32_t timeout)
{
    return umsg_receive(queue, data, timeout);
}
uint32_t umsg_gcs_stream_count(void)
{
    return msg_gcs_stream.counter;
}
