// Generated with umsg_gen - do not edit by hand
#include <umsg.h>
#include <umsg_nav.h>

// msg instances
static umsg_msg_metadata_t msg_nav_attitude = {.name = "nav_attitude"};
static umsg_msg_metadata_t msg_nav_position = {.name = "nav_position"};
static umsg_msg_metadata_t msg_nav_origin = {.name = "nav_origin"};

// msg api's
// nav_attitude
umsg_sub_handle_t umsg_nav_attitude_subscribe(uint32_t prescaler, uint8_t length)
{
    return umsg_subscribe(&msg_nav_attitude, prescaler, sizeof(umsg_nav_attitude_t), length, 0);
}
umsg_sub_handle_t umsg_nav_attitude_subscribe_ch(uint32_t prescaler, uint8_t length, uint8_t channel)
{
    return umsg_subscribe(&msg_nav_attitude, prescaler, sizeof(umsg_nav_attitude_t), length, channel);
}
void umsg_nav_attitude_publish(umsg_nav_attitude_t* data)
{
    umsg_publish(&msg_nav_attitude, data, 0);
}
void umsg_nav_attitude_publish_ch(umsg_nav_attitude_t* data, uint8_t channel)
{
    umsg_publish(&msg_nav_attitude, data, channel);
}
uint8_t umsg_nav_attitude_receive(umsg_sub_handle_t queue, umsg_nav_attitude_t* data, uint32_t timeout)
{
    return umsg_receive(queue, data, timeout);
}
uint32_t umsg_nav_attitude_count(void)
{
    return msg_nav_attitude.counter;
}
// nav_position
umsg_sub_handle_t umsg_nav_position_subscribe(uint32_t prescaler, uint8_t length)
{
    return umsg_subscribe(&msg_nav_position, prescaler, sizeof(umsg_nav_position_t), length, 0);
}
umsg_sub_handle_t umsg_nav_position_subscribe_ch(uint32_t prescaler, uint8_t length, uint8_t channel)
{
    return umsg_subscribe(&msg_nav_position, prescaler, sizeof(umsg_nav_position_t), length, channel);
}
void umsg_nav_position_publish(umsg_nav_position_t* data)
{
    umsg_publish(&msg_nav_position, data, 0);
}
void umsg_nav_position_publish_ch(umsg_nav_position_t* data, uint8_t channel)
{
    umsg_publish(&msg_nav_position, data, channel);
}
uint8_t umsg_nav_position_receive(umsg_sub_handle_t queue, umsg_nav_position_t* data, uint32_t timeout)
{
    return umsg_receive(queue, data, timeout);
}
uint32_t umsg_nav_position_count(void)
{
    return msg_nav_position.counter;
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
