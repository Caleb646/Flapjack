// Generated with umsg_gen - do not edit by hand
#include <umsg.h>
#include <umsg_status.h>

// msg instances
static umsg_msg_metadata_t msg_status_request = {.name = "status_request"};

// msg api's
// status_request
umsg_sub_handle_t umsg_status_request_subscribe(uint32_t prescaler, uint8_t length)
{
    return umsg_subscribe(&msg_status_request, prescaler, sizeof(umsg_status_request_t), length, 0);
}
umsg_sub_handle_t umsg_status_request_subscribe_ch(uint32_t prescaler, uint8_t length, uint8_t channel)
{
    return umsg_subscribe(&msg_status_request, prescaler, sizeof(umsg_status_request_t), length, channel);
}
void umsg_status_request_publish(umsg_status_request_t* data)
{
    umsg_publish(&msg_status_request, data, 0);
}
void umsg_status_request_publish_ch(umsg_status_request_t* data, uint8_t channel)
{
    umsg_publish(&msg_status_request, data, channel);
}
uint8_t umsg_status_request_receive(umsg_sub_handle_t queue, umsg_status_request_t* data, uint32_t timeout)
{
    return umsg_receive(queue, data, timeout);
}
uint32_t umsg_status_request_count(void)
{
    return msg_status_request.counter;
}
