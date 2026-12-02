# CHUNK - 4-voice WAV player for Eurorack
# https://polykit.rocks/chunk
# License: CC BY-NC-SA 4.0, see LICENSE.txt

cmake_minimum_required(VERSION 3.13)

# CHUNK runs on the Raspberry Pi Pico 2 (RP2350) only; must be set before the SDK is imported.
# The RP2040 (original Pico) is not supported: the sample caches don't fit in its RAM.
set(PICO_BOARD pico2 CACHE STRING "Board type")
if(NOT PICO_BOARD STREQUAL "pico2")
    message(FATAL_ERROR "CHUNK supports only the Raspberry Pi Pico 2 (PICO_BOARD=pico2), got '${PICO_BOARD}'")
endif()
include(pico_sdk_import.cmake)

# Set PICO_EXTRAS_PATH to local pico-extras directory
set(PICO_EXTRAS_PATH ${CMAKE_CURRENT_SOURCE_DIR}/pico-extras)
include(pico-extras/external/pico_extras_import.cmake)

project(polykit_chunk C CXX ASM)
pico_sdk_init()

add_executable(polykit_chunk
    main.c
    sd_card.c
    fatfs/source/ff.c
)

target_include_directories(polykit_chunk PRIVATE 
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/fatfs/source
)

target_link_libraries(polykit_chunk
    pico_stdlib
    pico_multicore
    hardware_adc
    hardware_spi
    hardware_pwm
    hardware_dma
    pico_audio_i2s
)

# Debug output over USB serial (trigger hits, input levels, SD init steps). Off by default:
#   cmake -DCHUNK_DEBUG=ON ..
option(CHUNK_DEBUG "Print debug output over USB serial" OFF)
if(CHUNK_DEBUG)
    target_compile_definitions(polykit_chunk PRIVATE CHUNK_DEBUG=1)
endif()

# Firmware version, printed over USB serial at startup. Set by the Makefile (VERSION).
set(CHUNK_VERSION "dev" CACHE STRING "Firmware version")
target_compile_definitions(polykit_chunk PRIVATE CHUNK_VERSION="${CHUNK_VERSION}")
# output files: polykit_chunk_<version>.uf2 / .elf / .bin / ...
set_target_properties(polykit_chunk PROPERTIES OUTPUT_NAME "polykit_chunk_${CHUNK_VERSION}")

pico_enable_stdio_usb(polykit_chunk 1)
pico_enable_stdio_uart(polykit_chunk 0)

pico_add_extra_outputs(polykit_chunk)
