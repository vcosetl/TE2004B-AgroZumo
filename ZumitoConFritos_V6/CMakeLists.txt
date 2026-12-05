# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(ZumitoConFritos C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()
add_subdirectory(C:/Users/lenin/workRaspZumo/zumo-2040-robot/c/pololu_zumo_2040_robot pololu_zumo_2040_robot)

# ----------------------------------------------------------------------------
# FreeRTOS Configuration
# ----------------------------------------------------------------------------
set(FREERTOS_PORT GCC_RP2040 CACHE STRING "")
set(FREERTOS_HEAP 4 CACHE STRING "")

include(
    FreeRTOS-Kernel/portable/ThirdParty/GCC/RP2040/FreeRTOS_Kernel_import.cmake
)

# ----------------------------------------------------------------------------
# FreeRTOS Configuration Header
# ----------------------------------------------------------------------------
add_library(freertos_config INTERFACE)

target_include_directories(freertos_config
    INTERFACE
        ${CMAKE_CURRENT_LIST_DIR}/config
)

# Add executable. Default name is the project name, version 0.1
# ZumitoConFritos.c
#captura_blanco.c
add_executable(ZumitoConFritos
        ZumitoConFritos.c io_tasks.c imu.c trip.c
        mission1.c mission2.c mission_task.c
        mcp2515.c)

pico_set_program_name(ZumitoConFritos "ZumitoConFritos")
pico_set_program_version(ZumitoConFritos "0.1")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(ZumitoConFritos 0)
pico_enable_stdio_usb(ZumitoConFritos 1)

# Add the standard library to the build
target_link_libraries(ZumitoConFritos
        pico_stdlib
        FreeRTOS-Kernel
        FreeRTOS-Kernel-Heap4
        hardware_spi
        hardware_gpio
        pololu_zumo_2040_robot
        hardware_i2c
        hardware_pwm)

# Add the standard include files to the build
target_include_directories(ZumitoConFritos PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}/include
        ${CMAKE_CURRENT_LIST_DIR}/config
)

pico_add_extra_outputs(ZumitoConFritos)

