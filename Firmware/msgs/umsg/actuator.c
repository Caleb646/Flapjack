// Generated with umsg_gen - do not edit by hand
#include <umsg.h>
#include <umsg_actuator.h>

// msg instances
static umsg_msg_metadata_t msg_actuator_outputs = {.name = "actuator_outputs"};

// msg api's
// actuator_outputs
umsg_sub_handle_t umsg_actuator_outputs_subscribe(uint32_t prescaler, uint8_t length)
{
    return umsg_subscribe(&msg_actuator_outputs, prescaler, sizeof(umsg_actuator_outputs_t), length, 0);
}
umsg_sub_handle_t umsg_actuator_outputs_subscribe_ch(uint32_t prescaler, uint8_t length, uint8_t channel)
{
    return umsg_subscribe(&msg_actuator_outputs, prescaler, sizeof(umsg_actuator_outputs_t), length, channel);
}
void umsg_actuator_outputs_publish(umsg_actuator_outputs_t* data)
{
    umsg_publish(&msg_actuator_outputs, data, 0);
}
void umsg_actuator_outputs_publish_ch(umsg_actuator_outputs_t* data, uint8_t channel)
{
    umsg_publish(&msg_actuator_outputs, data, channel);
}
uint8_t umsg_actuator_outputs_receive(umsg_sub_handle_t queue, umsg_actuator_outputs_t* data, uint32_t timeout)
{
    return umsg_receive(queue, data, timeout);
}
uint32_t umsg_actuator_outputs_count(void)
{
    return msg_actuator_outputs.counter;
}
