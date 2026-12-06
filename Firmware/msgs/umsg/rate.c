// Generated with umsg_gen - do not edit by hand
#include <umsg.h>
#include <umsg_rate.h>

// msg instances
static umsg_msg_metadata_t msg_rate_gyro = {.name = "rate_gyro"};
static umsg_msg_metadata_t msg_rate_setpoint = {.name = "rate_setpoint"};

// msg api's
// rate_gyro
umsg_sub_handle_t umsg_rate_gyro_subscribe(uint32_t prescaler, uint8_t length)
{
    return umsg_subscribe(&msg_rate_gyro, prescaler, sizeof(umsg_rate_gyro_t), length, 0);
}
umsg_sub_handle_t umsg_rate_gyro_subscribe_ch(uint32_t prescaler, uint8_t length, uint8_t channel)
{
    return umsg_subscribe(&msg_rate_gyro, prescaler, sizeof(umsg_rate_gyro_t), length, channel);
}
void umsg_rate_gyro_publish(umsg_rate_gyro_t* data)
{
    umsg_publish(&msg_rate_gyro, data, 0);
}
void umsg_rate_gyro_publish_ch(umsg_rate_gyro_t* data, uint8_t channel)
{
    umsg_publish(&msg_rate_gyro, data, channel);
}
uint8_t umsg_rate_gyro_receive(umsg_sub_handle_t queue, umsg_rate_gyro_t* data, uint32_t timeout)
{
    return umsg_receive(queue, data, timeout);
}
uint32_t umsg_rate_gyro_count(void)
{
    return msg_rate_gyro.counter;
}
// rate_setpoint
umsg_sub_handle_t umsg_rate_setpoint_subscribe(uint32_t prescaler, uint8_t length)
{
    return umsg_subscribe(&msg_rate_setpoint, prescaler, sizeof(umsg_rate_setpoint_t), length, 0);
}
umsg_sub_handle_t umsg_rate_setpoint_subscribe_ch(uint32_t prescaler, uint8_t length, uint8_t channel)
{
    return umsg_subscribe(&msg_rate_setpoint, prescaler, sizeof(umsg_rate_setpoint_t), length, channel);
}
void umsg_rate_setpoint_publish(umsg_rate_setpoint_t* data)
{
    umsg_publish(&msg_rate_setpoint, data, 0);
}
void umsg_rate_setpoint_publish_ch(umsg_rate_setpoint_t* data, uint8_t channel)
{
    umsg_publish(&msg_rate_setpoint, data, channel);
}
uint8_t umsg_rate_setpoint_receive(umsg_sub_handle_t queue, umsg_rate_setpoint_t* data, uint32_t timeout)
{
    return umsg_receive(queue, data, timeout);
}
uint32_t umsg_rate_setpoint_count(void)
{
    return msg_rate_setpoint.counter;
}
