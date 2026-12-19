#ifndef LOG_H
#define LOG_H

#include "hal.h"
#include "target.h"

#include "core/core_shared.h"
#include "core/log/format.h"

#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>


// Strips the directory from __FILE__. strrchr is a runtime call; GCC can fold
// it to a constant because __FILE__ is a literal, but only as an optimisation.
#ifdef _WIN32
#define __FILENAME__ (strrchr (__FILE__, '\\') ? strrchr (__FILE__, '\\') + 1 : __FILE__)
#else
#define __FILENAME__ (strrchr (__FILE__, '/') ? strrchr (__FILE__, '/') + 1 : __FILE__)
#endif

// clang-format off

/* The Log record's level field (LogLevel in flapjack.proto; logger.c checks they match). */
#define LOGGER_LEVEL_ERROR 1U
#define LOGGER_LEVEL_WARN  2U
#define LOGGER_LEVEL_INFO  3U
#define LOGGER_LEVEL_DEBUG 4U
#define LOGGER_LEVEL_DATA  5U

/*
 * One call per log line: formats it and sends it as a Log record, frame id 7.
 * Text past 180 bytes is cut, ending in '~'. Task context, or before the
 * scheduler starts; a call from an interrupt is dropped.
 */
void Logger_Log (uint32_t level, char const* pFunction, uint32_t line, char const* fmt, ...)
__attribute__ ((format (printf, 4, 5)));

#define LOG_(lvl, ...) Logger_Log ((lvl), __func__, __LINE__, __VA_ARGS__)

/*
 * The compiled-out stand-in for a log call, selected by CFG_LOG_LEVEL
 * (target/cfgs/cfg.h).
 *
 * The `if (0)` is deliberate and must stay: it keeps the arguments referenced,
 * so a variable used ONLY inside log calls does not become -Wunused, and it
 * keeps the format string type-checked. GCC drops the branch during
 * gimplification, so nothing reaches the image even at -O0 (Debug's setting).
 *
 * Only the log statement is replaced. The `return` in RETURN_IF and the `goto`
 * in GOTO_IF sit outside it and still fire at every level, including NONE.
 */
#define LOG_NOOP(...)                                         \
    do {                                                      \
        if (0) {                                              \
            Logger_Log (0U, __func__, __LINE__, __VA_ARGS__); \
        }                                                     \
    } while (0)

#if CFG_LOG_LEVEL >= CFG_LOG_LEVEL_ERROR
#define LOG_ERROR(...)          LOG_ (LOGGER_LEVEL_ERROR, __VA_ARGS__)
#else
#define LOG_ERROR(...)          LOG_NOOP (__VA_ARGS__)
#endif

#if CFG_LOG_LEVEL >= CFG_LOG_LEVEL_WARN
#define LOG_WARN(...)           LOG_ (LOGGER_LEVEL_WARN, __VA_ARGS__)
#else
#define LOG_WARN(...)           LOG_NOOP (__VA_ARGS__)
#endif

#if CFG_LOG_LEVEL >= CFG_LOG_LEVEL_INFO
#define LOG_INFO(...)           LOG_ (LOGGER_LEVEL_INFO, __VA_ARGS__)
#else
#define LOG_INFO(...)           LOG_NOOP (__VA_ARGS__)
#endif

#if CFG_LOG_LEVEL >= CFG_LOG_LEVEL_DEBUG
#define LOG_DEBUG(...)          LOG_ (LOGGER_LEVEL_DEBUG, __VA_ARGS__)
#else
#define LOG_DEBUG(...)          LOG_NOOP (__VA_ARGS__)
#endif

#define LOG_ERROR_IF(cond, ...) \
    do {                                 \
        if ((cond)) {                     \
            LOG_ERROR (__VA_ARGS__);    \
        }                                \
    } while (0)

#define LOG_ERROR_IF_NOT(cond, ...) LOG_ERROR_IF (!(cond), __VA_ARGS__)
#define LOG_ERROR_IF_NULL(ptr, ...) LOG_ERROR_IF ((ptr) == NULL, __VA_ARGS__)

#define RETURN_IF(cond, retval, ...)                \
    do {                                    \
        if ((cond)) {               \
            LOG_ERROR (__VA_ARGS__);        \
            return (retval);                \
        }                                   \
    } while (0)
#define RETURN_IF_NOT(cond, retval, ...) RETURN_IF (!(cond), (retval), __VA_ARGS__)
#define RETURN_IF_NULL(ptr, retval, ...) RETURN_IF ((ptr) == NULL, (retval), __VA_ARGS__)

#define GOTO_IF(cond, label, ...)          \
    do {                                    \
        if ((cond)) {               \
            LOG_ERROR (__VA_ARGS__);        \
            goto label;                     \
        }                                   \
    } while (0)

#define GOTO_IF_NOT(cond, label, ...) GOTO_IF (!(cond), label, __VA_ARGS__)
#define GOTO_IF_NULL(ptr, label, ...) GOTO_IF ((ptr) == NULL, label, __VA_ARGS__)

/*
 * Data streams are enabled only at DEBUG, and so is every LOG_DATA_* /
 * LOG_n_FLOATS below, because they expand to this. They carry no severity of
 * their own and are the heaviest users of the link. They are also what the GUI
 * plots, so a build below DEBUG stops those plots updating.
 */
// Example usage: LOG_DATA("imu", "{\"roll\":%d,\"pitch\":%d,\"yaw\":%d}", roll, pitch, yaw);
// The record carries the type as its function and the JSON object as its text.
#if CFG_LOG_LEVEL >= CFG_LOG_LEVEL_DEBUG
#define LOG_DATA(type, fmt, ...) Logger_Log (LOGGER_LEVEL_DATA, (type), 0U, fmt, __VA_ARGS__)
#else
#define LOG_DATA(type, fmt, ...)                                          \
    do {                                                                  \
        if (0) {                                                          \
            Logger_Log (LOGGER_LEVEL_DATA, (type), 0U, fmt, __VA_ARGS__); \
        }                                                                 \
    } while (0)
#endif


/*
 * Floats go out as int32 milli-units because tfp_format has no %f. They are
 * int32 rather than int16 because an int16 wrapped above 32.767, and gyro rates
 * in deg/s pass that in ordinary flight.
 */
#define _LOG_MILLI(v)        ((int32_t)((v) * 1000.0F))
#define _LOG_JSON_MILLI(key) "\"" #key "\":%" PRId32

#define LOG_4_FLOATS(type, k1, v1, k2, v2, k3, v3, k4, v4) \
    LOG_DATA (type, "{" _LOG_JSON_MILLI (k1) "," _LOG_JSON_MILLI (k2) "," _LOG_JSON_MILLI (k3) "," _LOG_JSON_MILLI (k4) "}", \
              _LOG_MILLI (v1), _LOG_MILLI (v2), _LOG_MILLI (v3), _LOG_MILLI (v4))

#define LOG_8_FLOATS(type, k1, v1, k2, v2, k3, v3, k4, v4, k5, v5, k6, v6, k7, v7, k8, v8) \
    LOG_DATA (type, "{" _LOG_JSON_MILLI (k1) "," _LOG_JSON_MILLI (k2) "," _LOG_JSON_MILLI (k3) "," _LOG_JSON_MILLI (k4) "," \
                        _LOG_JSON_MILLI (k5) "," _LOG_JSON_MILLI (k6) "," _LOG_JSON_MILLI (k7) "," _LOG_JSON_MILLI (k8) "}", \
              _LOG_MILLI (v1), _LOG_MILLI (v2), _LOG_MILLI (v3), _LOG_MILLI (v4), \
              _LOG_MILLI (v5), _LOG_MILLI (v6), _LOG_MILLI (v7), _LOG_MILLI (v8))

#define LOG_IMU_DATA(accel, gyro) LOG_8_FLOATS ("imu_data", ax, accel.x, ay, accel.y, az, accel.z, aw, 0.0F, gx, gyro.x, gy, gyro.y, gz, gyro.z, gw, 0.0F)

#define LOG_DATA_IMU_CALIB(calib) \
    LOG_DATA (LOG_DATA_TYPE_IMU_CALIB, "{\"rslt\":%d,\"err\":%d}", (calib).result, (calib).err)

/* accel data is in meters per second squared and gyro is in degrees per second */
#define LOG_DATA_IMU_DATA(accel, gyro) \
    LOG_DATA (LOG_DATA_TYPE_IMU_DATA, "{" _LOG_JSON_MILLI (ax) "," _LOG_JSON_MILLI (ay) "," _LOG_JSON_MILLI (az) "," \
                                          _LOG_JSON_MILLI (gx) "," _LOG_JSON_MILLI (gy) "," _LOG_JSON_MILLI (gz) "}", \
              _LOG_MILLI (accel.x), _LOG_MILLI (accel.y), _LOG_MILLI (accel.z), \
              _LOG_MILLI (gyro.x), _LOG_MILLI (gyro.y), _LOG_MILLI (gyro.z))
              
/* attitude is in degrees */
#define LOG_DATA_CURRENT_ATTITUDE(attitude) \
    LOG_DATA (LOG_DATA_TYPE_ATTITUDE, "{\"roll\":%d,\"pitch\":%d,\"yaw\":%d}", \
              (int16_t)((attitude).roll), (int16_t)((attitude).pitch), (int16_t)((attitude).yaw))

/* pid attitude is in degrees */
#define LOG_DATA_CURRENT_PID_ATTITUDE(PID) \
    LOG_DATA (LOG_DATA_TYPE_PID_ATTITUDE, "{\"roll\":%d,\"pitch\":%d,\"yaw\":%d}", \
              (int16_t)((PID).roll), (int16_t)((PID).pitch), (int16_t)((PID).yaw))

#define LOG_DATA_ACTUATORS_DATA(motorName, motor, servoName, servo) \
    LOG_DATA (LOG_DATA_TYPE_ACTUATORS, "{\"%s\":{\"type\":\"motor\",\"throttle\":%d,\"target_throttle\":%d},\"%s\":{\"type\":\"servo\",\"angle\":%d,\"target_angle\":%d}}", \
              motorName, (int16_t)((motor).curThrottle * 100.0F), (int16_t)((motor).curTargetThrottle * 100.0F), \
              servoName, (int16_t)((servo).curAngle), (int16_t)((servo).curTargetAngle))

// clang-format on

typedef void (*LoggerWriteToSink_t) (uint8_t const* pData, uint32_t len);

eSTATUS_t LoggerInit (void);
eSTATUS_t LoggerAddSink (LoggerWriteToSink_t sink);
eSTATUS_t LoggerRemoveSink (LoggerWriteToSink_t sink);
// void LogStackTrace (void);

#endif // LOG_H
