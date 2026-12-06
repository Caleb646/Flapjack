// Generated with umsg_gen - do not edit by hand
#include <umsg.h>
#include <umsg_attitude.h>

// msg instances
static umsg_msg_metadata_t msg_attitude_setpoint = {.name = "attitude_setpoint"};

// msg api's
// attitude_setpoint
umsg_sub_handle_t umsg_attitude_setpoint_subscribe(uint32_t prescaler, uint8_t length)
{
    return umsg_subscribe(&msg_attitude_setpoint, prescaler, sizeof(umsg_attitude_setpoint_t), length, 0);
}
umsg_sub_handle_t umsg_attitude_setpoint_subscribe_ch(uint32_t prescaler, uint8_t length, uint8_t channel)
{
    return umsg_subscribe(&msg_attitude_setpoint, prescaler, sizeof(umsg_attitude_setpoint_t), length, channel);
}
void umsg_attitude_setpoint_publish(umsg_attitude_setpoint_t* data)
{
    umsg_publish(&msg_attitude_setpoint, data, 0);
}
void umsg_attitude_setpoint_publish_ch(umsg_attitude_setpoint_t* data, uint8_t channel)
{
    umsg_publish(&msg_attitude_setpoint, data, channel);
}
uint8_t umsg_attitude_setpoint_receive(umsg_sub_handle_t queue, umsg_attitude_setpoint_t* data, uint32_t timeout)
{
    return umsg_receive(queue, data, timeout);
}
uint32_t umsg_attitude_setpoint_count(void)
{
    return msg_attitude_setpoint.counter;
}
