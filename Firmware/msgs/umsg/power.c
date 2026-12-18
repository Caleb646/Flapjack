// Generated with umsg_gen - do not edit by hand
#include <umsg.h>
#include <umsg_power.h>

// msg instances
static umsg_msg_metadata_t msg_power_battery = {.name = "power_battery"};

// msg api's
// power_battery
umsg_sub_handle_t umsg_power_battery_subscribe(uint32_t prescaler, uint8_t length)
{
    return umsg_subscribe(&msg_power_battery, prescaler, sizeof(umsg_power_battery_t), length, 0);
}
umsg_sub_handle_t umsg_power_battery_subscribe_ch(uint32_t prescaler, uint8_t length, uint8_t channel)
{
    return umsg_subscribe(&msg_power_battery, prescaler, sizeof(umsg_power_battery_t), length, channel);
}
void umsg_power_battery_publish(umsg_power_battery_t* data)
{
    umsg_publish(&msg_power_battery, data, 0);
}
void umsg_power_battery_publish_ch(umsg_power_battery_t* data, uint8_t channel)
{
    umsg_publish(&msg_power_battery, data, channel);
}
uint8_t umsg_power_battery_receive(umsg_sub_handle_t queue, umsg_power_battery_t* data, uint32_t timeout)
{
    return umsg_receive(queue, data, timeout);
}
uint32_t umsg_power_battery_count(void)
{
    return msg_power_battery.counter;
}
