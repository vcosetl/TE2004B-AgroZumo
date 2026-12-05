
cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(PICO_BOARD pico2_w CACHE STRING "Board type")

include(pico_sdk_import.cmake)

project(Pico2W_MissionController C CXX ASM)

pico_sdk_init()

add_executable(Pico2W_MissionController
    main.c
    mcp2515.c
    goertzel.c
    tone_detector.c
    iir_filter.c
    mission_control.c
)

pico_set_program_name(Pico2W_MissionController "Pico2W_MissionController")
pico_set_program_version(Pico2W_MissionController "0.1")

pico_enable_stdio_usb(Pico2W_MissionController 1)
pico_enable_stdio_uart(Pico2W_MissionController 0)

target_link_libraries(Pico2W_MissionController
    pico_stdlib
    hardware_spi
    hardware_adc
    hardware_dma
    hardware_irq
    hardware_clocks
    pico_cyw43_arch_lwip_poll
    m
)

target_include_directories(Pico2W_MissionController PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
)

pico_add_extra_outputs(Pico2W_MissionController)
