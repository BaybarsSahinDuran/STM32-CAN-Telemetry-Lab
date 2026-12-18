cmake_minimum_required(VERSION 3.21)

project(stm32_can_telemetry_lab
    VERSION 0.1.0
    DESCRIPTION "STM32 CAN Telemetry Lab - host-testable protocol and node modules"
    LANGUAGES C
)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

add_library(telemetry_warnings INTERFACE)
if(MSVC)
    target_compile_options(telemetry_warnings INTERFACE /W4)
else()
    target_compile_options(telemetry_warnings INTERFACE -Wall -Wextra -Wpedantic)
endif()

# HAL-independent protocol codec and gateway fault monitor
add_library(telemetry_shared STATIC
    shared/telemetry_protocol.c
    shared/gateway_monitor.c
)
target_include_directories(telemetry_shared PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/shared
)
target_link_libraries(telemetry_shared PRIVATE telemetry_warnings)

# HAL-independent gateway logger formatting layer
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

option(BUILD_TESTING "Build host unit tests" ON)
if(BUILD_TESTING)
    enable_testing()
    add_executable(protocol_tests
        tests/protocol_tests.c
    )
    target_link_libraries(protocol_tests PRIVATE
        telemetry_shared
        telemetry_warnings
    )
    # Keep <assert.h> checks active even in Release builds
    if(MSVC)
        target_compile_options(protocol_tests PRIVATE /UNDEBUG)
    else()
        target_compile_options(protocol_tests PRIVATE -UNDEBUG)
    endif()

    add_test(NAME protocol_tests COMMAND protocol_tests)

    add_executable(gateway_logger_tests
        tests/gateway_logger_tests.c
    )
    target_link_libraries(gateway_logger_tests PRIVATE
        gateway_logger
        telemetry_warnings
    )
    if(MSVC)
        target_compile_options(gateway_logger_tests PRIVATE /UNDEBUG)
    else()
        target_compile_options(gateway_logger_tests PRIVATE -UNDEBUG)
    endif()

    add_test(NAME gateway_logger_tests COMMAND gateway_logger_tests)
endif()
