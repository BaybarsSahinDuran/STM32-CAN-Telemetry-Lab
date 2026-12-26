cmake_minimum_required(VERSION 3.21)

project(stm32_can_telemetry_lab
    VERSION 0.2.0
    DESCRIPTION "STM32 CAN Telemetry Lab - F407 Gateway & F103 (C6/C8) ECU Firmware"
    LANGUAGES C
)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(BUILD_FIRMWARE "Cross-compile STM32F407 and STM32F103 (.elf/.bin/.hex) targets" OFF)
option(BUILD_TESTING  "Build host desktop unit tests" ON)

add_library(telemetry_warnings INTERFACE)
if(MSVC)
    target_compile_options(telemetry_warnings INTERFACE /W4)
else()
    target_compile_options(telemetry_warnings INTERFACE -Wall -Wextra -Wpedantic)
endif()

set(TELEMETRY_SHARED_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/shared/telemetry_protocol.c
    ${CMAKE_CURRENT_SOURCE_DIR}/shared/gateway_monitor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/shared/can_ringbuf.c
    ${CMAKE_CURRENT_SOURCE_DIR}/shared/byte_ringbuf.c
)

if(NOT BUILD_FIRMWARE)
    # -------------------------------------------------------------------------
    # Host Build & Unit Test Targets (x86_64 GCC / Clang / MSVC)
    # -------------------------------------------------------------------------
    add_library(telemetry_shared STATIC ${TELEMETRY_SHARED_SOURCES})
    target_include_directories(telemetry_shared PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/shared
    )
    target_link_libraries(telemetry_shared PRIVATE telemetry_warnings)

    add_library(gateway_logger STATIC
        gateway-logger/Core/Src/gateway_logger.c
    )
    target_include_directories(gateway_logger PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/gateway-logger/Core/Inc
    )
    target_link_libraries(gateway_logger
        PUBLIC telemetry_shared
        PRIVATE telemetry_warnings
    )

    if(BUILD_TESTING)
        enable_testing()

        function(add_host_unit_test TEST_NAME SOURCE_FILE LINK_TARGET)
            add_executable(${TEST_NAME} ${SOURCE_FILE})
            target_link_libraries(${TEST_NAME} PRIVATE
                ${LINK_TARGET}
                telemetry_warnings
            )
            if(MSVC)
                target_compile_options(${TEST_NAME} PRIVATE /UNDEBUG)
            else()
                target_compile_options(${TEST_NAME} PRIVATE -UNDEBUG)
            endif()
            add_test(NAME ${TEST_NAME} COMMAND ${TEST_NAME})
        endfunction()

        add_host_unit_test(protocol_tests       tests/protocol_tests.c       telemetry_shared)
        add_host_unit_test(gateway_logger_tests tests/gateway_logger_tests.c gateway_logger)
        add_host_unit_test(ringbuf_tests        tests/ringbuf_tests.c        telemetry_shared)

        # Real ECU application logic with a recording bxcan_transmit_std() stub
        add_host_unit_test(ecu_simulator_tests  tests/ecu_simulator_tests.c  telemetry_shared)
        target_sources(ecu_simulator_tests PRIVATE ecu-simulator/Core/Src/ecu_simulator.c)
        target_include_directories(ecu_simulator_tests PRIVATE
            ecu-simulator/Core/Inc
            firmware/common
        )

        # Real bxCAN driver against a fake register block (tests/fakes/stm32f4xx.h)
        add_host_unit_test(bxcan_driver_tests   tests/bxcan_driver_tests.c   telemetry_shared)
        target_sources(bxcan_driver_tests PRIVATE firmware/common/bxcan_driver.c)
        target_compile_definitions(bxcan_driver_tests PRIVATE STM32F407xx)
        target_include_directories(bxcan_driver_tests PRIVATE
            tests/fakes
            firmware/common
        )

        # Virtual CAN bench: real ECU and gateway application code on a simulated bus
        add_library(virtual_bench STATIC
            tests/bench/virtual_bench.c
            tests/bench/bench_scenarios.c
            ecu-simulator/Core/Src/ecu_simulator.c
        )
        target_include_directories(virtual_bench PUBLIC
            tests/bench
            ecu-simulator/Core/Inc
            firmware/common
        )
        target_link_libraries(virtual_bench
            PUBLIC gateway_logger
            PRIVATE telemetry_warnings
        )

        add_host_unit_test(system_tests         tests/system_tests.c         virtual_bench)
        target_compile_definitions(system_tests PRIVATE
            BENCH_GOLDEN_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/bench/golden"
        )

        # Prints the gateway UART log of a bench scenario (docs/virtual-bench.md)
        add_executable(bench_demo tools/bench_demo.c)
        target_link_libraries(bench_demo PRIVATE virtual_bench telemetry_warnings)

        # Reliability layer and gateway main(), both included by the test, against tests/fakes/guard/stm32f4xx.h
        add_host_unit_test(system_guard_tests   tests/system_guard_tests.c   gateway_logger)
        target_sources(system_guard_tests PRIVATE firmware/common/crash_record.c)
        target_compile_definitions(system_guard_tests PRIVATE STM32F407xx)
        target_include_directories(system_guard_tests PRIVATE
            tests/fakes/guard
            firmware/common
        )

        # Prints frames of the real codec for tools/check_dbc.py (docs/can-database.md)
        add_executable(codec_vectors tools/codec_vectors.c)
        target_link_libraries(codec_vectors PRIVATE telemetry_shared telemetry_warnings)
        if(NOT MSVC)
            # An enumerator that is missing in the DBC cross-check must not go unnoticed
            target_compile_options(codec_vectors PRIVATE -Werror=switch)
        endif()

        find_package(Python3 3.11 QUIET COMPONENTS Interpreter)
        if(Python3_Interpreter_FOUND)
            execute_process(
                COMMAND "${Python3_EXECUTABLE}" -c "import cantools"
                RESULT_VARIABLE CANTOOLS_IMPORT_RESULT
                OUTPUT_QUIET ERROR_QUIET
            )
        endif()
        if(Python3_Interpreter_FOUND AND CANTOOLS_IMPORT_RESULT EQUAL 0)
            add_test(NAME dbc_matches_codec COMMAND
                "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/check_dbc.py"
                --vectors "$<TARGET_FILE:codec_vectors>"
            )
        else()
            message(STATUS "Python with cantools not found: test dbc_matches_codec is skipped")
        endif()
    endif()
else()
    # -------------------------------------------------------------------------
    # Bare-Metal STM32 Cross-Compilation Targets (arm-none-eabi-gcc)
    # -------------------------------------------------------------------------
    enable_language(ASM)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/stm32_cmsis.cmake)

    set(COMMON_EMBEDDED_CFLAGS
        -Os
        -g3
        -ffunction-sections
        -fdata-sections
        -fno-common
    )
    set(COMMON_EMBEDDED_LDFLAGS
        --specs=nano.specs
        -Wl,--gc-sections
    )

    # 1. Gateway / Logger Firmware -> STM32F407VGT6 Discovery (Cortex-M4F, 168 MHz)
    set(F407_CPU_FLAGS
        -mcpu=cortex-m4
        -mthumb
        -mfpu=fpv4-sp-d16
        -mfloat-abi=hard
    )
    set(F407_LINKER_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/firmware/linker/stm32f407vg.ld")

    add_executable(gateway_logger_f407vg.elf
        ${TELEMETRY_SHARED_SOURCES}
        firmware/common/bxcan_driver.c
        firmware/common/crash_record.c
        firmware/common/system_guard.c
        firmware/common/syscalls.c
        gateway-logger/Core/Src/bsp_f407.c
        gateway-logger/Core/Src/uart_dma_f407.c
        gateway-logger/Core/Src/gateway_logger.c
        gateway-logger/Core/Src/main.c
        "${CMSIS_DEVICE_F4_SOURCE_DIR}/system_stm32f4xx.c"
        "${CMSIS_DEVICE_F4_SOURCE_DIR}/gcc/startup_stm32f407xx.s"
    )
    target_compile_definitions(gateway_logger_f407vg.elf PRIVATE
        STM32F407xx
        HSE_VALUE=8000000U
    )
    target_include_directories(gateway_logger_f407vg.elf PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/shared
        ${CMAKE_CURRENT_SOURCE_DIR}/firmware/common
        ${CMAKE_CURRENT_SOURCE_DIR}/gateway-logger/Core/Inc
        "${CMSIS_CORE_INCLUDE_DIR}"
        "${CMSIS_DEVICE_F4_INCLUDE_DIR}"
    )
    target_compile_options(gateway_logger_f407vg.elf PRIVATE
        ${F407_CPU_FLAGS}
        ${COMMON_EMBEDDED_CFLAGS}
        $<$<COMPILE_LANGUAGE:C>:-Wall -Wextra -Wpedantic>
    )
    target_link_options(gateway_logger_f407vg.elf PRIVATE
        ${F407_CPU_FLAGS}
        ${COMMON_EMBEDDED_LDFLAGS}
        "-T${F407_LINKER_SCRIPT}"
        "-Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/gateway_logger_f407vg.map"
    )
    set_target_properties(gateway_logger_f407vg.elf PROPERTIES
        LINK_DEPENDS "${F407_LINKER_SCRIPT}"
    )
    stm32_generate_binary_artifacts(gateway_logger_f407vg.elf)

    # 2. ECU Simulator Firmware -> STM32F103C6 (32KB/10KB) & STM32F103C8 (64KB/20KB)
    set(F103_CPU_FLAGS
        -mcpu=cortex-m3
        -mthumb
        -mfloat-abi=soft
    )

    function(add_ecu_f103_firmware TARGET_BASE CMSIS_DEFINE STARTUP_FILE LINKER_FILE)
        set(ELF_TARGET "${TARGET_BASE}.elf")
        set(LD_PATH "${CMAKE_CURRENT_SOURCE_DIR}/firmware/linker/${LINKER_FILE}")

        add_executable(${ELF_TARGET}
            shared/telemetry_protocol.c
            shared/can_ringbuf.c
            firmware/common/bxcan_driver.c
            firmware/common/crash_record.c
            firmware/common/system_guard.c
            firmware/common/syscalls.c
            ecu-simulator/Core/Src/bsp_f103.c
            ecu-simulator/Core/Src/ecu_simulator.c
            ecu-simulator/Core/Src/main.c
            "${CMSIS_DEVICE_F1_SOURCE_DIR}/system_stm32f1xx.c"
            "${CMSIS_DEVICE_F1_SOURCE_DIR}/gcc/${STARTUP_FILE}"
        )
        target_compile_definitions(${ELF_TARGET} PRIVATE
            ${CMSIS_DEFINE}
            HSE_VALUE=8000000U
        )
        target_include_directories(${ELF_TARGET} PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/shared
            ${CMAKE_CURRENT_SOURCE_DIR}/firmware/common
            ${CMAKE_CURRENT_SOURCE_DIR}/ecu-simulator/Core/Inc
            "${CMSIS_CORE_INCLUDE_DIR}"
            "${CMSIS_DEVICE_F1_INCLUDE_DIR}"
        )
        target_compile_options(${ELF_TARGET} PRIVATE
            ${F103_CPU_FLAGS}
            ${COMMON_EMBEDDED_CFLAGS}
            $<$<COMPILE_LANGUAGE:C>:-Wall -Wextra -Wpedantic>
        )
        target_link_options(${ELF_TARGET} PRIVATE
            ${F103_CPU_FLAGS}
            ${COMMON_EMBEDDED_LDFLAGS}
            "-T${LD_PATH}"
            "-Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/${TARGET_BASE}.map"
        )
        set_target_properties(${ELF_TARGET} PROPERTIES
            LINK_DEPENDS "${LD_PATH}"
        )
        stm32_generate_binary_artifacts(${ELF_TARGET})
    endfunction()

    add_ecu_f103_firmware(ecu_simulator_f103c6 STM32F103x6 startup_stm32f103x6.s stm32f103c6.ld)
    add_ecu_f103_firmware(ecu_simulator_f103c8 STM32F103xB startup_stm32f103xb.s stm32f103c8.ld)
endif()
