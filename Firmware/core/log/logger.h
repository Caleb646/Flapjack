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

// clang-format on

typedef void (*LoggerWriteToSink_t) (uint8_t const* pData, uint32_t len);

eSTATUS_t LoggerInit (void);
eSTATUS_t LoggerAddSink (LoggerWriteToSink_t sink);
eSTATUS_t LoggerRemoveSink (LoggerWriteToSink_t sink);
// void LogStackTrace (void);

#endif // LOG_H
