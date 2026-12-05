// Generated with umsg_gen - do not edit by hand
#include <umsg.h>
#include <umsg_nav.h>

// msg instances
static umsg_msg_metadata_t msg_nav_state = {.name = "nav_state"};
static umsg_msg_metadata_t msg_nav_origin = {.name = "nav_origin"};

// msg api's
// nav_state
umsg_sub_handle_t umsg_nav_state_subscribe(uint32_t prescaler, uint8_t length)
{
    return umsg_subscribe(&msg_nav_state, prescaler, sizeof(umsg_nav_state_t), length, 0);
}
umsg_sub_handle_t umsg_nav_state_subscribe_ch(uint32_t prescaler, uint8_t length, uint8_t channel)
{
    return umsg_subscribe(&msg_nav_state, prescaler, sizeof(umsg_nav_state_t), length, channel);
}
void umsg_nav_state_publish(umsg_nav_state_t* data)
{
    umsg_publish(&msg_nav_state, data, 0);
}
void umsg_nav_state_publish_ch(umsg_nav_state_t* data, uint8_t channel)
{
    umsg_publish(&msg_nav_state, data, channel);
}
uint8_t umsg_nav_state_receive(umsg_sub_handle_t queue, umsg_nav_state_t* data, uint32_t timeout)
{
    return umsg_receive(queue, data, timeout);
}
uint32_t umsg_nav_state_count(void)
{
    return msg_nav_state.counter;
}
// nav_origin
umsg_sub_handle_t umsg_nav_origin_subscribe(uint32_t prescaler, uint8_t length)
{
    return umsg_subscribe(&msg_nav_origin, prescaler, sizeof(umsg_nav_origin_t), length, 0);
}
umsg_sub_handle_t umsg_nav_origin_subscribe_ch(uint32_t prescaler, uint8_t length, uint8_t channel)
{
    return umsg_subscribe(&msg_nav_origin, prescaler, sizeof(umsg_nav_origin_t), length, channel);
}
void umsg_nav_origin_publish(umsg_nav_origin_t* data)
{
    umsg_publish(&msg_nav_origin, data, 0);
}
void umsg_nav_origin_publish_ch(umsg_nav_origin_t* data, uint8_t channel)
{
    umsg_publish(&msg_nav_origin, data, channel);
}
uint8_t umsg_nav_origin_receive(umsg_sub_handle_t queue, umsg_nav_origin_t* data, uint32_t timeout)
{
    return umsg_receive(queue, data, timeout);
}
uint32_t umsg_nav_origin_count(void)
{
    return msg_nav_origin.counter;
}
