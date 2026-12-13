# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.2.0)
set(toolchainVersion 14_2_Rel1)
set(picotoolVersion 2.2.0-a4)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
# ---- Board profile ----
# One firmware per board.  Select with -DREMORA_BOARD=<dir under boards/>:
#   waveshare-rp2350-plus   (default, dev board: SPI, SPI-builtin, ETH)
#   RP23-SV-P               (RasPiCNC servo board, SPI)
#   RP23-PP2-E              (RasPiCNC Ethernet board, W5500)
# See boards/README.md.
set(REMORA_BOARD "waveshare-rp2350-plus" CACHE STRING "Board profile (directory under boards/)")
set(REMORA_BOARD_DIR ${CMAKE_CURRENT_LIST_DIR}/boards/${REMORA_BOARD})
if(NOT EXISTS ${REMORA_BOARD_DIR}/board.cmake)
    message(FATAL_ERROR "Unknown REMORA_BOARD '${REMORA_BOARD}' (no ${REMORA_BOARD_DIR}/board.cmake)")
endif()
include(${REMORA_BOARD_DIR}/board.cmake)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    ${REMORA_BOARD_DIR}/board.cmake ${REMORA_BOARD_DIR}/config.txt)

list(APPEND PICO_BOARD_HEADER_DIRS ${CMAKE_CURRENT_LIST_DIR}/boards/include/boards)
set(PICO_BOARD ${REMORA_PICO_BOARD} CACHE STRING "Board type" FORCE)
message(STATUS "Remora board profile: ${REMORA_BOARD} (PICO_BOARD=${PICO_BOARD})")

cmake_minimum_required(VERSION 3.13)
include(pico_sdk_import.cmake)

project(remora_rp2350 C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

# Enable C++ exception handling globally.
# Must be set before pico_sdk_init() — the sdk otherwise forces -fno-exceptions
# on all targets through its interface compile options.
# The RP2350's 4 MB flash makes the binary size overhead acceptable.
set(PICO_CXX_ENABLE_EXCEPTIONS 1)

pico_sdk_init()

# ---- W5500 chip variant ----
# Common clone W5500 silicon (non-WIZnet third-party) differs from the genuine
# WIZnet W5500 in two ways that require build-time workarounds:
#   1. VERSIONR register returns 0x03 instead of 0x04.
#   2. Issuing a software PHY reset (ctlwizchip CW_RESET_PHY) immediately before
#      the MACRAW socket OPEN command causes the socket to latch at an undefined
#      status (0x0c) instead of SOCK_MACRAW (0x42), silently disabling all frame
#      reception.  The hardware RST-pin reset in wizchip_initialize() already
#      handles PHY init, so the software reset is simply skipped on clone chips.
#
# Set W5500_CLONE_CHIP=OFF on the cmake command line (or in CMakePresets.json)
# when building for a board fitted with genuine WIZnet W5500 silicon.
option(W5500_CLONE_CHIP
    "Target a W5500 clone chip (3rd-party silicon: VERSIONR=0x03, breaks on SW PHY reset before MACRAW open). ON=clone, OFF=genuine WIZnet."
    ON)

if(W5500_CLONE_CHIP)
    message(STATUS "W5500 chip variant: clone (VERSIONR normalisation + SW PHY reset suppressed)")
else()
    message(STATUS "W5500 chip variant: genuine WIZnet W5500")
endif()

# ---- no-OS-FatFS-SD-SPI-RPi-Pico (SPI build only — SD card config loader) ----
# Submodule must be present at lib/no-OS-FatFS-SD-SPI-RPi-Pico.
# To add it: git submodule add https://github.com/carlk3/no-OS-FatFS-SD-SPI-RPi-Pico.git lib/no-OS-FatFS-SD-SPI-RPi-Pico
#            git submodule update --init
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/lib/no-OS-FatFS-SD-SPI-RPi-Pico/FatFs_SPI/CMakeLists.txt)
    # hardware_rtc is RP2040-only and does not exist in the RP2350 pico-sdk.
    # Define an empty stub target so the FatFs_SPI CMakeLists.txt link dependency
    # resolves without error.  Our hardware/rtc.h stub handles the compile side.
    if(NOT TARGET hardware_rtc)
        add_library(hardware_rtc INTERFACE)
    endif()
    add_subdirectory(lib/no-OS-FatFS-SD-SPI-RPi-Pico/FatFs_SPI FatFs_SPI_build)
    set(FATFS_SPI_AVAILABLE TRUE)
    message(STATUS "no-OS-FatFS-SD-SPI-RPi-Pico found — SPI build will use real FatFs")
    # The RP2350 has no dedicated RTC peripheral so hardware/rtc.h does not exist
    # in the pico-sdk.  Prepend Src/ so our stub hardware/rtc.h is found first,
    # satisfying the include in the library's rtc.c.
    target_include_directories(FatFs_SPI INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/Src)
else()
    set(FATFS_SPI_AVAILABLE FALSE)
    message(WARNING
        "no-OS-FatFS-SD-SPI-RPi-Pico submodule not found. "
        "SPI build will fall back to the hardcoded default config (no SD card). "
        "To enable real FatFs, run:\n"
        "  git submodule add https://github.com/carlk3/no-OS-FatFS-SD-SPI-RPi-Pico.git lib/no-OS-FatFS-SD-SPI-RPi-Pico\n"
        "  git submodule update --init\n"
        "then re-run cmake.")
endif()

# ---- ArduinoJson (header-only, used by remora-core) ----
# TODO: ArduinoJson should be provided outside of CMake (e.g. as a git submodule
# or a manually downloaded copy placed under lib/ArduinoJson), rather than
# fetched at configure time via FetchContent.  Update this section accordingly
# once the preferred delivery method is decided.
include(FetchContent)
FetchContent_Declare(
    ArduinoJson
    GIT_REPOSITORY https://github.com/bblanchon/ArduinoJson.git
    GIT_TAG        v7.4.1
)
FetchContent_MakeAvailable(ArduinoJson)


# ---- remora-core sources (platform-agnostic) ----
set(REMORA_CORE_SOURCES
    Src/remora-core/remora.cpp
    Src/remora-core/halHooks.cpp
    Src/remora-core/comms/commsInterface.cpp
    Src/remora-core/comms/packetCrc.cpp
    Src/remora-core/thread/pruThread.cpp
    Src/remora-core/thread/pruTimer.cpp
    Src/remora-core/thread/timerInterrupt.cpp
    Src/remora-core/interrupt/interrupt.cpp
    Src/remora-core/modules/module.cpp
    Src/remora-core/modules/moduleFactory.cpp
    Src/remora-core/modules/comms/commsHandler.cpp
    Src/remora-core/modules/blink/blink.cpp
    Src/remora-core/modules/resetPin/resetPin.cpp
    Src/remora-core/modules/digitalPin/digitalPin.cpp
    Src/remora-core/modules/analogPin/analogPin.cpp
    Src/remora-core/modules/pwm/pwm.cpp
    Src/remora-core/modules/qei/qei.cpp
    Src/remora-core/modules/outputEnable/outputEnable.cpp
    Src/remora-core/modules/sigmaDelta/sigmaDelta.cpp
    Src/remora-core/modules/stepgen/stepgen.cpp
    Src/remora-core/modules/softEncoder/softEncoder.cpp
    Src/remora-core/modules/temperature/temperature.cpp
    Src/remora-core/modules/tmc/tmc2208.cpp
    Src/remora-core/modules/tmc/tmc2209.cpp
    Src/remora-core/modules/tmc/tmc5160.cpp
    Src/remora-core/json/jsonConfigHandler.cpp
    Src/remora-core/sensors/thermistor/thermistor.cpp
    Src/remora-core/drivers/SoftwareSPI/SoftwareSPI.cpp
    Src/remora-core/drivers/SoftwareSerial/SoftwareSerial.cpp
    Src/remora-core/drivers/TMCStepper/TMCStepper.cpp
    Src/remora-core/drivers/TMCStepper/TMC2130Stepper.cpp
    Src/remora-core/drivers/TMCStepper/TMC2160Stepper.cpp
    Src/remora-core/drivers/TMCStepper/TMC2208Stepper.cpp
    Src/remora-core/drivers/TMCStepper/TMC2209Stepper.cpp
    Src/remora-core/drivers/TMCStepper/TMC5130Stepper.cpp
    Src/remora-core/drivers/TMCStepper/TMC5160Stepper.cpp
    Src/remora-core/drivers/TMCStepper/CHOPCONF.cpp
    Src/remora-core/drivers/TMCStepper/COOLCONF.cpp
    Src/remora-core/drivers/TMCStepper/DRV_STATUS.cpp
    Src/remora-core/drivers/TMCStepper/GCONF.cpp
    Src/remora-core/drivers/TMCStepper/IHOLD_IRUN.cpp
    Src/remora-core/drivers/TMCStepper/PWMCONF.cpp
)

# ---- Common HAL sources (shared by SPI and ETH builds) ----
set(REMORA_HAL_SOURCES
    Src/main.cpp
    Src/remora-hal/pin/pin.cpp
    Src/remora-hal/analogIn/analogIn.cpp
    Src/remora-hal/hardware_pwm/hardware_pwm.cpp
    Src/remora-hal/hardware_qei/hardware_qei.cpp
    Src/remora-hal/hardware_stepgen/hardware_stepgen.cpp
    Src/remora-hal/board_led_status.cpp
    Src/remora-hal/hal_utils.cpp
    Src/remora-hal/hal_watchdog.cpp
    Src/remora-hal/hal_hooks.cpp
    Src/remora-hal/modules/pioStepgen/pioStepgen.cpp
    Src/remora-hal/RP2350_timer.cpp
)

set(REMORA_INCLUDE_DIRS
    Src
    Src/remora-core
    Src/remora-hal
)

set(REMORA_COMMON_LIBS
    pico_stdlib
    pico_unique_id
    hardware_gpio
    hardware_spi
    hardware_dma
    hardware_irq
    hardware_timer
    hardware_pwm
    hardware_adc
    hardware_pio
    hardware_flash
    hardware_sync
    pico_multicore
    ArduinoJson
)

# ---- Board default config, compiled in ----
# boards/<board>/config.txt becomes a C string the firmware uses when the
# flash config area is empty.
set(REMORA_BOARD_CONFIG_HEADER ${CMAKE_CURRENT_BINARY_DIR}/generated/board_default_config.h)
file(READ ${REMORA_BOARD_DIR}/config.txt REMORA_BOARD_CONFIG_JSON)
string(FIND "${REMORA_BOARD_CONFIG_JSON}" ")remora_json\"" _delim_pos)
if(NOT _delim_pos EQUAL -1)
    message(FATAL_ERROR "${REMORA_BOARD_DIR}/config.txt must not contain ')remora_json\"'")
endif()
file(WRITE ${REMORA_BOARD_CONFIG_HEADER}.tmp
    "// Generated from boards/${REMORA_BOARD}/config.txt — do not edit\n"
    "#pragma once\n"
    "static const char boardDefaultConfig[] = R\"remora_json(${REMORA_BOARD_CONFIG_JSON})remora_json\";\n")
configure_file(${REMORA_BOARD_CONFIG_HEADER}.tmp ${REMORA_BOARD_CONFIG_HEADER} COPYONLY)

# ---- W5500 / LwIP sources (ETH build only) ----
set(LWIP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/lib/W5500_Networking/lwip)
set(W5500_LIB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/lib/W5500_Networking)

set(LWIP_SOURCES
    # LwIP core (minimum set from Filelists.cmake lwipcore_SRCS)
    ${LWIP_DIR}/src/core/init.c
    ${LWIP_DIR}/src/core/def.c
    ${LWIP_DIR}/src/core/dns.c
    ${LWIP_DIR}/src/core/inet_chksum.c
    ${LWIP_DIR}/src/core/ip.c
    ${LWIP_DIR}/src/core/mem.c
    ${LWIP_DIR}/src/core/memp.c
    ${LWIP_DIR}/src/core/netif.c
    ${LWIP_DIR}/src/core/pbuf.c
    ${LWIP_DIR}/src/core/raw.c
    ${LWIP_DIR}/src/core/stats.c
    ${LWIP_DIR}/src/core/sys.c
    ${LWIP_DIR}/src/core/altcp.c
    ${LWIP_DIR}/src/core/altcp_alloc.c
    ${LWIP_DIR}/src/core/altcp_tcp.c
    ${LWIP_DIR}/src/core/tcp.c
    ${LWIP_DIR}/src/core/tcp_in.c
    ${LWIP_DIR}/src/core/tcp_out.c
    ${LWIP_DIR}/src/core/timeouts.c
    ${LWIP_DIR}/src/core/udp.c
    # LwIP IPv4 (lwipcore4_SRCS)
    ${LWIP_DIR}/src/core/ipv4/autoip.c
    ${LWIP_DIR}/src/core/ipv4/dhcp.c
    ${LWIP_DIR}/src/core/ipv4/etharp.c
    ${LWIP_DIR}/src/core/ipv4/icmp.c
    ${LWIP_DIR}/src/core/ipv4/igmp.c
    ${LWIP_DIR}/src/core/ipv4/ip4_frag.c
    ${LWIP_DIR}/src/core/ipv4/ip4.c
    ${LWIP_DIR}/src/core/ipv4/ip4_addr.c
    # LwIP netif — ethernet.c needed for MACRAW / ethernet_input
    ${LWIP_DIR}/src/netif/ethernet.c
    # WIZnet ioLibrary driver
    ${W5500_LIB_DIR}/ioLibrary_Driver/Ethernet/socket.c
    ${W5500_LIB_DIR}/ioLibrary_Driver/Ethernet/wizchip_conf.c
    ${W5500_LIB_DIR}/ioLibrary_Driver/Ethernet/W5500/w5500.c
    # Platform arch: sys_now() + Thumb-2 memcpy/checksum (required by arch/cc.h)
    ${W5500_LIB_DIR}/arch/sys_arch.c
    ${W5500_LIB_DIR}/arch/checksum.c
    ${W5500_LIB_DIR}/arch/memcpy.c
    # Remora W5500 networking glue
    Src/remora-core/drivers/W5500_Networking/W5500_Networking.cpp
)

set(W5500_INCLUDE_DIRS
    lib/W5500_Networking/lwip/src/include           # lwip/*.h
    lib/W5500_Networking/ioLibrary_Driver/Ethernet  # socket.h, wizchip_conf.h, W5500/w5500.h
    lib/W5500_Networking                            # arch/cc.h, lwipopts.h
)

# ---- FatFs SD card sources (SPI + SD config builds only) ----
set(REMORA_SD_SOURCES
    Src/remora-hal/sd_globals.cpp   # FatFs workspace objects (SDFatFS, SDFile, SDPath)
    Src/remora-hal/hw_config.c      # SD card SPI1 hardware config (GP10-GP13)
)

# ---- Firmware targets ----
# remora_add_firmware(<target> <SPI|ETH> <SD|FLASH>)
function(remora_add_firmware target comms config)
    set(sources ${REMORA_CORE_SOURCES} ${REMORA_HAL_SOURCES})
    set(defs
        REMORA_BOARD_NAME="${REMORA_BOARD}"
        REMORA_STATUS_LED_GPIO=${REMORA_STATUS_LED_GPIO}
        REMORA_BOARD_CONFIG_HEADER="${REMORA_BOARD_CONFIG_HEADER}"
        HAS_QUADRATURE_ENCODER_PIO_H=1
    )
    set(libs ${REMORA_COMMON_LIBS})
    set(incs ${REMORA_INCLUDE_DIRS})

    if(comms STREQUAL "SPI")
        list(APPEND sources Src/remora-hal/RP2350_SPIComms.cpp)
        list(APPEND defs
            SPI_CTRL=1
            SPI_MOSI_GPIO=${REMORA_SPI_MOSI_GPIO}
            SPI_MISO_GPIO=${REMORA_SPI_MISO_GPIO}
            SPI_CLK_GPIO=${REMORA_SPI_CLK_GPIO}
            SPI_CS_GPIO=${REMORA_SPI_CS_GPIO}
        )
        if(config STREQUAL "SD")
            if(NOT FATFS_SPI_AVAILABLE)
                message(WARNING "${target}: FatFs submodule missing — building with flash config instead of SD")
                set(config FLASH)
            else()
                list(APPEND sources ${REMORA_SD_SOURCES})
                list(APPEND libs FatFs_SPI)
            endif()
        endif()
        if(config STREQUAL "FLASH")
            list(APPEND defs NO_FATFS_SPI=1 REMORA_CONFIG_FLASH=1)
        endif()
    elseif(comms STREQUAL "ETH")
        list(APPEND sources Src/remora-hal/RP2350_EthComms.cpp ${LWIP_SOURCES})
        list(APPEND incs ${W5500_INCLUDE_DIRS})
        list(APPEND defs
            ETH_CTRL=1
            _WIZCHIP_=5500
            REMORA_CONFIG_FLASH=1
            # RP2350 is SPI master; pin roles are master-perspective (TX=MOSI, RX=MISO).
            SPI_MOSI_GPIO=${REMORA_W5500_MOSI_GPIO}
            SPI_MISO_GPIO=${REMORA_W5500_MISO_GPIO}
            SPI_CLK_GPIO=${REMORA_W5500_CLK_GPIO}
            SPI_CS_GPIO=${REMORA_W5500_CS_GPIO}
            WIZ_RST_GPIO=${REMORA_W5500_RST_GPIO}
            W5500_SPI_HZ=${REMORA_W5500_SPI_HZ}
            $<$<BOOL:${W5500_CLONE_CHIP}>:W5500_CLONE_CHIP>
        )
    else()
        message(FATAL_ERROR "${target}: comms must be SPI or ETH, got '${comms}'")
    endif()

    add_executable(${target} ${sources})
    target_include_directories(${target} PRIVATE ${incs})
    target_compile_options(${target} PRIVATE -fexceptions)
    target_compile_definitions(${target} PRIVATE ${defs})
    target_link_libraries(${target} ${libs})

    if(comms STREQUAL "SPI")
        pico_generate_pio_header(${target} ${CMAKE_CURRENT_FUNCTION_LIST_DIR}/Src/remora-hal/spi_slave.pio)
    endif()
    pico_generate_pio_header(${target} ${CMAKE_CURRENT_FUNCTION_LIST_DIR}/Src/remora-hal/hardware_qei/quadrature_encoder.pio)
    pico_generate_pio_header(${target} ${CMAKE_CURRENT_FUNCTION_LIST_DIR}/Src/remora-hal/hardware_stepgen/stepgen.pio)

    pico_enable_stdio_usb(${target} 1)
    pico_enable_stdio_uart(${target} 0)
    pico_add_extra_outputs(${target})  # generates .uf2, .bin, .hex

    # The firmware must end below the config area at the top of flash.
    add_custom_command(TARGET ${target} POST_BUILD
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_FUNCTION_LIST_DIR}/tools/check_flash_size.py
                $<TARGET_FILE:${target}> ${CMAKE_NM} "${PICO_FLASH_SIZE_BYTES}"
        VERBATIM)

    message(STATUS "Firmware ${target}: ${comms}, config from ${config}")
endfunction()

find_package(Python3 REQUIRED COMPONENTS Interpreter)

foreach(fw ${REMORA_FIRMWARES})
    string(REPLACE ":" ";" fw_parts ${fw})
    list(GET fw_parts 0 fw_name)
    list(GET fw_parts 1 fw_comms)
    list(GET fw_parts 2 fw_config)
    remora_add_firmware(${fw_name} ${fw_comms} ${fw_config})
endforeach()
