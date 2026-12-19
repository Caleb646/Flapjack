cmake_minimum_required(VERSION 3.20)

######## Toolchain setup start ###########

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

set(FLAPJACK_ROOT ${CMAKE_CURRENT_SOURCE_DIR})
set(TOOLCHAIN_BIN_PATH "${FLAPJACK_ROOT}/Tools/arm-gnu/bin")

find_program(CMAKE_C_COMPILER arm-none-eabi-gcc HINTS ${TOOLCHAIN_BIN_PATH})
find_program(CMAKE_CXX_COMPILER arm-none-eabi-g++ HINTS ${TOOLCHAIN_BIN_PATH})
find_program(CMAKE_ASM_COMPILER arm-none-eabi-gcc HINTS ${TOOLCHAIN_BIN_PATH})
find_program(CMAKE_AR arm-none-eabi-ar HINTS ${TOOLCHAIN_BIN_PATH})
find_program(CMAKE_OBJCOPY arm-none-eabi-objcopy HINTS ${TOOLCHAIN_BIN_PATH})
find_program(CMAKE_OBJDUMP arm-none-eabi-objdump HINTS ${TOOLCHAIN_BIN_PATH})
find_program(CMAKE_SIZE arm-none-eabi-size HINTS ${TOOLCHAIN_BIN_PATH})

set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(CMAKE_EXECUTABLE_SUFFIX_C   .elf)
set(CMAKE_EXECUTABLE_SUFFIX_CXX .elf)
set(CMAKE_EXECUTABLE_SUFFIX_ASM .elf)

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)

######## Toolchain setup end ###########

project(FlapJack C ASM)

# Not CMake's default of plain -g (-O0): at -O0 the armed Debug build ran out of CPU on the board.
set(CMAKE_C_FLAGS_DEBUG "-Og -g")
# -g changes no code, only the ELF; without it gdb and bench reads have no struct layouts.
set(CMAKE_C_FLAGS_RELEASE "-O3 -DNDEBUG -g")

set(TESTS_ROOT "${FLAPJACK_ROOT}/Tests")
set(FIRMWARE_ROOT "${FLAPJACK_ROOT}/Firmware")
set(PLATFORM_ROOT "${FIRMWARE_ROOT}/platform")
set(TARGET_ROOT "${FIRMWARE_ROOT}/target")

# ── Vendor group ─────────────────────────────────────────────────────────────
set(NANOPB_ROOT    "${FLAPJACK_ROOT}/Vendor/nanopb")
set(FREERTOS_ROOT  "${FLAPJACK_ROOT}/Vendor/FreeRTOS/Source")
set(UMSG_ROOT      "${FLAPJACK_ROOT}/Vendor/umsg/umsg_lib/core")
set(TINYUSB_ROOT   "${FLAPJACK_ROOT}/Vendor/tinyusb/src")

set(GENERATED_MSG_INCS "${FIRMWARE_ROOT}/msgs/proto" "${FIRMWARE_ROOT}/msgs/umsg")
file(GLOB_RECURSE GENERATED_MSG_SRCS "${FIRMWARE_ROOT}/msgs/*.c")

set(VENDOR_SRCS
    # nanopb
    "${NANOPB_ROOT}/pb_common.c"
    "${NANOPB_ROOT}/pb_encode.c"
    "${NANOPB_ROOT}/pb_decode.c"
    # FreeRTOS kernel (portable layer is per-core)
    "${FREERTOS_ROOT}/tasks.c"
    "${FREERTOS_ROOT}/queue.c"
    "${FREERTOS_ROOT}/list.c"
    "${FREERTOS_ROOT}/event_groups.c"
    "${FREERTOS_ROOT}/timers.c"
    "${FREERTOS_ROOT}/stream_buffer.c"
    # umsg core + FreeRTOS port + generated message types
    "${UMSG_ROOT}/src/umsg.c"
    "${UMSG_ROOT}/src/port_freertos.c"
    ${GENERATED_MSG_SRCS}
    # TinyUSB: the device stack, the CDC class and the H7's dwc2 OTG driver.
    # Every board builds it, because the gcs's USB link code is shared; only a
    # board with GCS_USB starts it, and --gc-sections drops it elsewhere.
    "${TINYUSB_ROOT}/tusb.c"
    "${TINYUSB_ROOT}/common/tusb_fifo.c"
    "${TINYUSB_ROOT}/device/usbd.c"
    "${TINYUSB_ROOT}/class/cdc/cdc_device.c"
    "${TINYUSB_ROOT}/portable/synopsys/dwc2/dcd_dwc2.c"
    "${TINYUSB_ROOT}/portable/synopsys/dwc2/dwc2_common.c"
)
set(VENDOR_INCS
    "${NANOPB_ROOT}"
    "${FREERTOS_ROOT}/include"
    "${UMSG_ROOT}/inc"
    "${GENERATED_MSG_INCS}"
    "${TINYUSB_ROOT}"
    "${FIRMWARE_ROOT}/drivers/usb"   # tusb_config.h, which TinyUSB includes by name
)

# ── App group ────────────────────────────────────────────────────────────────
option(SINGLE_CORE "Build a single-core CM7 image; no CM4 target is created" OFF)

set(APP_DEFS "")
if(SINGLE_CORE)
    list(APPEND APP_DEFS "SINGLE_CORE")
endif()
# Compile-time log verbosity; unset means the cfg.h default (DEBUG = everything).
if(DEFINED CFG_LOG_LEVEL)
    list(APPEND APP_DEFS "CFG_LOG_LEVEL=${CFG_LOG_LEVEL}")
    message(STATUS "Log level: ${CFG_LOG_LEVEL}")
endif()
# The boot log's version line. Stamped at configure time, which board.py runs on every build.
# file(CONFIGURE) rewrites the header only when its text changes, so a new commit recompiles
# main.c alone; a -D on the command line would recompile everything.
set(FW_GIT_HASH "unknown")
find_package(Git QUIET)
if(GIT_FOUND)
    execute_process(COMMAND ${GIT_EXECUTABLE} rev-parse --short HEAD
        WORKING_DIRECTORY ${FLAPJACK_ROOT}
        OUTPUT_VARIABLE GIT_HEAD OUTPUT_STRIP_TRAILING_WHITESPACE
        RESULT_VARIABLE GIT_RESULT ERROR_QUIET)
    # A SIL server snapshot is not a git checkout, so this can fail; it then stays "unknown".
    if(GIT_RESULT EQUAL 0)
        set(FW_GIT_HASH ${GIT_HEAD})
        execute_process(COMMAND ${GIT_EXECUTABLE} diff --quiet HEAD
            WORKING_DIRECTORY ${FLAPJACK_ROOT}
            RESULT_VARIABLE GIT_DIRTY ERROR_QUIET)
        if(NOT GIT_DIRTY EQUAL 0)
            string(APPEND FW_GIT_HASH "-dirty")
        endif()
    endif()
endif()
file(CONFIGURE OUTPUT "${CMAKE_BINARY_DIR}/generated/fw_version.h" CONTENT
"#pragma once\n#define FW_GIT_HASH   \"@FW_GIT_HASH@\"\n#define FW_BUILD_TYPE \"@CMAKE_BUILD_TYPE@\"\n")
message(STATUS "Firmware version: ${FW_GIT_HASH} ${CMAKE_BUILD_TYPE}")

set(APP_INCS
    "${FIRMWARE_ROOT}"
    "${CMAKE_BINARY_DIR}/generated"
)

file(GLOB_RECURSE APP_SRCS
    "${FIRMWARE_ROOT}/common/*.c"
    "${FIRMWARE_ROOT}/core/*.c"
    "${FIRMWARE_ROOT}/devices/*.c"
    "${FIRMWARE_ROOT}/tasks/*.c"
)

set(TARGETS "")
set(CFLAGS
    -Wall
    -Wextra
    -Wbad-function-cast
    -Wcast-align
    -Wcast-qual
    -Wfloat-equal
    -Wformat=2
    -Winline
    -Wnested-externs
    -Wpointer-arith
    -Wredundant-decls
    -Wshadow
    -Wstrict-prototypes
    -Wswitch
    -Wundef
    -Wunreachable-code
    -Wunused
    -Wwrite-strings
    -Wstrict-aliasing
    #
    # Promoted to errors, deliberately, while the rest stay warnings.
    #
    # These are the only ones in the set that mean "this call does not match
    # the thing being called", and all are silent at runtime until they corrupt
    # something. A BaroData_t vtable change left drivers/baro/sim.c on the old
    # two-float signature; the build still said "Build complete", and the FC then
    # wrote a float through an uninitialised pointer on every sample - the SIL
    # went dark with no fault, no log, and nothing to grep for. main.c called
    # Spi_InitSystem() with no declaration in scope for the same reason: the
    # warning was there, buried in ~150 others. LOG_4_FLOATS passed its values
    # as surplus format arguments and printed a literal "%d" in their place; a
    # short argument list makes tfp_format read whatever is next on the stack.
    #
    # -Werror as a whole is not on: there are too many pre-existing warnings for
    # that to be a small change. These are free today and catch the failure
    # mode that costs the most time.
    -Werror=incompatible-pointer-types
    -Werror=implicit-function-declaration
    -Werror=format
    # -Werror=format also resets -Wformat=2 back to level 1, silently dropping
    # these two, so they are named explicitly.
    -Werror=format-nonliteral
    -Werror=format-security
)
list(JOIN CFLAGS " " CFLAGS_STRING)

if(HIL_TEST STREQUAL "True")

    file(GLOB_RECURSE HIL_SRCS
        "${TESTS_ROOT}/HIL/*.c"
        "${TESTS_ROOT}/HIL/*.s"
        "${TESTS_ROOT}/unity/*.c"
        "${TESTS_ROOT}/unity/*.s"
    )
    set(HIL_INCS
        "${TESTS_ROOT}/HIL"
        "${TESTS_ROOT}/unity"
    )
    list(APPEND APP_INCS "${HIL_INCS}")
    list(APPEND APP_SRCS "${HIL_SRCS}")
    list(APPEND APP_DEFS "UNITY_INCLUDE_CONFIG_H")

else()

    list(APPEND APP_SRCS "${FIRMWARE_ROOT}/main.c")

endif()

include("${TARGET_ROOT}/target.cmake")

message(STATUS "Building for board: ${BOARD_NAME}")
message(STATUS "Board defines: ${BOARD_DEFINES}")

# ── Driver selection (independent of BOARD_NAME) ─────────────────────────────
include("${FIRMWARE_ROOT}/drivers/drivers.cmake")   # globs + prunes driver srcs into APP_SRCS

# ── Apply shared groups to all registered targets ────────────────────────────
foreach(target IN LISTS TARGETS)
    target_sources(${target} PRIVATE
        ${VENDOR_SRCS}
        ${PLATFORM_SRCS}
        ${APP_SRCS}
    )
    target_compile_definitions(${target} PRIVATE
        ${PLATFORM_DEFS}
        ${BOARD_DEFINES}
        ${APP_DEFS}
    )
    target_include_directories(${target} SYSTEM PRIVATE
        ${VENDOR_INCS}
        ${PLATFORM_INCS}
    )
    target_include_directories(${target} PRIVATE
        ${APP_INCS}
        ${TARGET_INCS}
    )
    set_source_files_properties(${APP_SRCS}
        TARGET_DIRECTORY ${target}
        PROPERTIES COMPILE_FLAGS ${CFLAGS_STRING}
    )
endforeach()

set(SIZE_COMMANDS "")
foreach(target IN LISTS TARGETS)
    list(APPEND SIZE_COMMANDS
        COMMAND ${CMAKE_SIZE} -A $<TARGET_FILE:${target}>
    )
endforeach()

add_custom_target(size ALL
    DEPENDS ${TARGETS}
    ${SIZE_COMMANDS}
    COMMENT "Reporting size for all MCU cores: ${TARGETS}"
)
