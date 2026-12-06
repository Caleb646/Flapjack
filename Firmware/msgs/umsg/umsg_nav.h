// Generated with umsg_gen - do not edit by hand
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <umsg_types.h>

// msg structure typedefs

typedef enum
{
    NAV_VALID_ATTITUDE = (1 << 0),
    NAV_VALID_POSITION = (1 << 1),
    NAV_VALID_VELOCITY = (1 << 2),
    NAV_VALID_BARO_ALT = (1 << 3)
} umsg_nav_valid_t;

typedef struct
{
    uint32_t timestamp_us;
    float quat[4];
    float accel_residual_deg;
    uint8_t valid;
} umsg_nav_attitude_t;

typedef struct
{
    uint32_t timestamp_us;
    float pos_ned[3];
    float vel_ned[3];
    uint8_t valid;
} umsg_nav_position_t;

typedef struct
{
    double lat;
    double lon;
} umsg_nav_origin_t;

// api function headers
umsg_sub_handle_t umsg_nav_attitude_subscribe(uint32_t prescaler, uint8_t length);
umsg_sub_handle_t umsg_nav_attitude_subscribe_ch(uint32_t prescaler, uint8_t length, uint8_t channel);
void umsg_nav_attitude_publish(umsg_nav_attitude_t* data);
void umsg_nav_attitude_publish_ch(umsg_nav_attitude_t* data, uint8_t channel);
uint8_t umsg_nav_attitude_receive(umsg_sub_handle_t queue, umsg_nav_attitude_t* data, uint32_t timeout);
// Running total of publishes; wraps, so diff two reads as unsigned. Only exact
// while the topic has a single publisher (one task, no ISR): see umsg_publish.
uint32_t umsg_nav_attitude_count(void);

umsg_sub_handle_t umsg_nav_position_subscribe(uint32_t prescaler, uint8_t length);
umsg_sub_handle_t umsg_nav_position_subscribe_ch(uint32_t prescaler, uint8_t length, uint8_t channel);
void umsg_nav_position_publish(umsg_nav_position_t* data);
void umsg_nav_position_publish_ch(umsg_nav_position_t* data, uint8_t channel);
uint8_t umsg_nav_position_receive(umsg_sub_handle_t queue, umsg_nav_position_t* data, uint32_t timeout);
// Running total of publishes; wraps, so diff two reads as unsigned. Only exact
// while the topic has a single publisher (one task, no ISR): see umsg_publish.
uint32_t umsg_nav_position_count(void);

umsg_sub_handle_t umsg_nav_origin_subscribe(uint32_t prescaler, uint8_t length);
umsg_sub_handle_t umsg_nav_origin_subscribe_ch(uint32_t prescaler, uint8_t length, uint8_t channel);
void umsg_nav_origin_publish(umsg_nav_origin_t* data);
void umsg_nav_origin_publish_ch(umsg_nav_origin_t* data, uint8_t channel);
uint8_t umsg_nav_origin_receive(umsg_sub_handle_t queue, umsg_nav_origin_t* data, uint32_t timeout);
// Running total of publishes; wraps, so diff two reads as unsigned. Only exact
// while the topic has a single publisher (one task, no ISR): see umsg_publish.
uint32_t umsg_nav_origin_count(void);


#ifdef __cplusplus
}
#endif

