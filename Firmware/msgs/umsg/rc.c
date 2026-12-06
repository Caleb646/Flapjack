// Generated with umsg_gen - do not edit by hand
#include <umsg.h>
#include <umsg_rc.h>

// msg instances
static umsg_msg_metadata_t msg_rc_manual = {.name = "rc_manual"};

// msg api's
// rc_manual
umsg_sub_handle_t umsg_rc_manual_subscribe(uint32_t prescaler, uint8_t length)
{
    return umsg_subscribe(&msg_rc_manual, prescaler, sizeof(umsg_rc_manual_t), length, 0);
}
umsg_sub_handle_t umsg_rc_manual_subscribe_ch(uint32_t prescaler, uint8_t length, uint8_t channel)
{
    return umsg_subscribe(&msg_rc_manual, prescaler, sizeof(umsg_rc_manual_t), length, channel);
}
void umsg_rc_manual_publish(umsg_rc_manual_t* data)
{
    umsg_publish(&msg_rc_manual, data, 0);
}
void umsg_rc_manual_publish_ch(umsg_rc_manual_t* data, uint8_t channel)
{
    umsg_publish(&msg_rc_manual, data, channel);
}
uint8_t umsg_rc_manual_receive(umsg_sub_handle_t queue, umsg_rc_manual_t* data, uint32_t timeout)
{
    return umsg_receive(queue, data, timeout);
}
uint32_t umsg_rc_manual_count(void)
{
    return msg_rc_manual.counter;
}
