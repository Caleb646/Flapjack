// Generated with umsg_gen - do not edit by hand
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <umsg_types.h>

// msg structure typedefs
typedef struct
{
    uint32_t timestamp_us;
    float bus_v;
    float current_a;
    uint8_t monitored;
    uint8_t present;
    uint8_t ext5v_fault;
} umsg_power_battery_t;

// api function headers
umsg_sub_handle_t umsg_power_battery_subscribe(uint32_t prescaler, uint8_t length);
umsg_sub_handle_t umsg_power_battery_subscribe_ch(uint32_t prescaler, uint8_t length, uint8_t channel);
void umsg_power_battery_publish(umsg_power_battery_t* data);
void umsg_power_battery_publish_ch(umsg_power_battery_t* data, uint8_t channel);
uint8_t umsg_power_battery_receive(umsg_sub_handle_t queue, umsg_power_battery_t* data, uint32_t timeout);
// Running total of publishes; wraps, so diff two reads as unsigned. Only exact
// while the topic has a single publisher (one task, no ISR): see umsg_publish.
uint32_t umsg_power_battery_count(void);


#ifdef __cplusplus
}
#endif

