include(FetchContent)

# Official STMicroelectronics / ARM CMSIS headers & GCC startup tables
FetchContent_Declare(
    cmsis_core
    GIT_REPOSITORY https://github.com/STMicroelectronics/cmsis-core.git
    GIT_TAG        v5.9.0
    GIT_SHALLOW    TRUE
)

FetchContent_Declare(
    cmsis_device_f4
    GIT_REPOSITORY https://github.com/STMicroelectronics/cmsis-device-f4.git
    GIT_TAG        v2.6.9
    GIT_SHALLOW    TRUE
)

FetchContent_Declare(
    cmsis_device_f1
    GIT_REPOSITORY https://github.com/STMicroelectronics/cmsis-device-f1.git
    GIT_TAG        v4.3.5
    GIT_SHALLOW    TRUE
)

FetchContent_MakeAvailable(cmsis_core cmsis_device_f4 cmsis_device_f1)

set(CMSIS_CORE_INCLUDE_DIR      "${cmsis_core_SOURCE_DIR}/Core/Include")
set(CMSIS_DEVICE_F4_INCLUDE_DIR "${cmsis_device_f4_SOURCE_DIR}/Include")
set(CMSIS_DEVICE_F4_SOURCE_DIR  "${cmsis_device_f4_SOURCE_DIR}/Source/Templates")
set(CMSIS_DEVICE_F1_INCLUDE_DIR "${cmsis_device_f1_SOURCE_DIR}/Include")
set(CMSIS_DEVICE_F1_SOURCE_DIR  "${cmsis_device_f1_SOURCE_DIR}/Source/Templates")

function(stm32_generate_binary_artifacts TARGET_NAME)
    add_custom_command(TARGET ${TARGET_NAME} POST_BUILD
        COMMAND "${CMAKE_OBJCOPY}" -O binary "$<TARGET_FILE:${TARGET_NAME}>"
                "${CMAKE_CURRENT_BINARY_DIR}/${TARGET_NAME}.bin"
        COMMAND "${CMAKE_OBJCOPY}" -O ihex "$<TARGET_FILE:${TARGET_NAME}>"
                "${CMAKE_CURRENT_BINARY_DIR}/${TARGET_NAME}.hex"
        COMMAND "${CMAKE_SIZE_UTIL}" --format=berkeley "$<TARGET_FILE:${TARGET_NAME}>"
        COMMENT "Generating .bin/.hex and printing memory footprint for ${TARGET_NAME}"
    )
endfunction()
