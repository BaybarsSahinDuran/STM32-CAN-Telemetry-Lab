set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

# Bare-metal cross-compiler check without host OS CRT assumptions
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

find_program(ARM_GCC_COMPILER arm-none-eabi-gcc
    HINTS
        "$ENV{ProgramFiles}/Arm GNU Toolchain arm-none-eabi/12.2 mpacbti-rel1/bin"
        "$ENV{ProgramFiles\(x86\)}/Arm GNU Toolchain arm-none-eabi/12.2 mpacbti-rel1/bin"
        "$ENV{LOCALAPPDATA}/Programs/Arm GNU Toolchain arm-none-eabi/12.2 mpacbti-rel1/bin"
)

if(ARM_GCC_COMPILER)
    get_filename_component(ARM_TOOLCHAIN_BIN_DIR "${ARM_GCC_COMPILER}" DIRECTORY)
    set(TOOLCHAIN_PREFIX "${ARM_TOOLCHAIN_BIN_DIR}/arm-none-eabi-")
else()
    set(TOOLCHAIN_PREFIX "arm-none-eabi-")
endif()

if(WIN32)
    set(EXE_EXT ".exe")
else()
    set(EXE_EXT "")
endif()

set(CMAKE_C_COMPILER   "${TOOLCHAIN_PREFIX}gcc${EXE_EXT}")
set(CMAKE_ASM_COMPILER "${TOOLCHAIN_PREFIX}gcc${EXE_EXT}")
set(CMAKE_OBJCOPY      "${TOOLCHAIN_PREFIX}objcopy${EXE_EXT}" CACHE FILEPATH "objcopy")
set(CMAKE_SIZE_UTIL    "${TOOLCHAIN_PREFIX}size${EXE_EXT}"    CACHE FILEPATH "size")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
