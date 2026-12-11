cmake_minimum_required(VERSION 3.13)
set(PICO_BOARD pico CACHE STRING "Board type")
include(pico_sdk_import.cmake)
project(RP2040 C CXX ASM)
set(CMAKE_CXX_STANDARD 17)
set(PICO_USE_FASTEST_SUPPORTED_CLOCK 1)   # 200 MHz, officially supported; SDK sets the core voltage
pico_sdk_init()
add_executable(RP2040 src/main.cpp src/mic_array.cpp src/tdoa.cpp src/tdoa_dsp.S
        src/tdoa_dsp.h
        src/link_packet.h)
target_link_libraries(RP2040 pico_stdlib pico_multicore hardware_pio hardware_dma hardware_clocks hardware_uart)
pico_enable_stdio_usb(RP2040 1)
pico_enable_stdio_uart(RP2040 0)
pico_add_extra_outputs(RP2040)