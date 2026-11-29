# Our firmware for the OXI E16, built with OXI's SDK (deps/E16-SDK, pinned in deps.lock).
#   host/e16_build.sh            -> build/e16/clono_e16.bin (and .syx, .hex)
cmake_minimum_required(VERSION 3.20)

set(E16_SDK ${CMAKE_CURRENT_LIST_DIR}/../deps/E16-SDK CACHE PATH "OXI's E16 SDK")
if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE ${E16_SDK}/cmake/arm-none-eabi.cmake)
endif()

project(clono_e16 C CXX ASM)
set(CMAKE_C_STANDARD 11)

set(E16_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
add_subdirectory(${E16_SDK} e16_sdk)

e16_add_firmware(clono_e16 main.c core/ui.c USB_NAME "Clonomachine E16")
target_include_directories(clono_e16 PRIVATE ${CMAKE_CURRENT_LIST_DIR} ${E16_SDK}/examples/common)
target_compile_options(clono_e16 PRIVATE -Wall -Wextra -Wno-unused-parameter)

# The haptic motor's pin (MOTOR_PIN in the SDK's board.h) is unverified: off until it's checked on
# the unit, then host/e16_build.sh with E16_HAPTIC=ON in the environment.
option(E16_HAPTIC "drive the haptic motor" OFF)
if(E16_HAPTIC)
    target_compile_definitions(clono_e16 PRIVATE E16_HAPTIC)
endif()
