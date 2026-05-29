cmake_minimum_required(VERSION 3.13)

# ── Board selection ─────────────────────────────────────────────────────────
# Requires vcc_gnd_yd_rp2040.h in <PICO_SDK_PATH>/src/boards/include/boards/
# (the file the user already placed there per the prompt).
set(PICO_BOARD vcc_gnd_yd_rp2040)

include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(sdr_stream C CXX ASM)
set(CMAKE_C_STANDARD 11)

pico_sdk_init()

add_executable(sdr_stream
    main.c
    usb_descriptors.c
)

# tusb_config.h is picked up from the project root
target_include_directories(sdr_stream PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
)

target_link_libraries(sdr_stream
    pico_stdlib
    pico_unique_id          # board serial number for USB iSerialNumber
    hardware_adc
    hardware_dma
    hardware_irq
    tinyusb_device
    tinyusb_board
)

# USB and UART stdio both conflict with our custom TinyUSB usage – disable both.
pico_enable_stdio_usb(sdr_stream 0)
pico_enable_stdio_uart(sdr_stream 0)

# Emit .uf2 / .bin / .hex / .map alongside the ELF
pico_add_extra_outputs(sdr_stream)
