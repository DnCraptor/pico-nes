# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.2.0)
set(toolchainVersion 14_2_Rel1)
set(picotoolVersion 2.2.0)
unset(CMAKE_C_COMPILER CACHE)
unset(CMAKE_CXX_COMPILER CACHE)
unset(CMAKE_ASM_COMPILER CACHE)
unset(CMAKE_TOOLCHAIN_FILE CACHE)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
cmake_minimum_required(VERSION 3.22)
set(PICO_BOARD_HEADER_DIRS ${CMAKE_CURRENT_LIST_DIR}/boards )
set(PICO_PLATFORM "rp2040" CACHE STRING "Chip type")
#set(PICO_PLATFORM "rp2350" CACHE STRING "Chip type")
set(PICO_BOARD "murmulator" CACHE STRING "Board type")
#set(PICO_BOARD "murmulator2" CACHE STRING "Board type")
#set(PICO_BOARD "rp2040pizero" CACHE STRING "Board type")
#set(PICO_BOARD "rp2350pizero" CACHE STRING "Board type")
#set(PICO_BOARD "olimex-pico-pc" CACHE STRING "Board type")

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(nes C CXX ASM)

set(PICO_PROGRAM_VERSION_STRING "331")

option(I2S "Enable I2S sound" OFF)
option(I2S_CS4334 "Enable I2S CS4334 sound" OFF)
option(VGA "Enable VGA" OFF)
option(TFT "Enable TFT display" OFF)
option(ILI9341 "Enable TFT ILI9341 display" OFF)
option(HDMI "Enable HDMI display" OFF)
option(TV "Enable TV composite output" OFF)
option(SOFTTV "Enable TV soft composite output" OFF)
if( ${PICO_PLATFORM} MATCHES "rp2350" )
option(m1p2launcher "Enable m1p2-launcher support" OFF)
endif()

#set(m1p2launcher ON)
set(I2S ON)
#set(TFT ON)
#set(ILI9341 ON)
set(HDMI ON)
#set(TV ON)
#set(SOFTTV ON)

SET(PROJECT_NAME nes)
set(FLASH_SIZE 4096)
SET(BUILD_NAME "${PROJECT_NAME}")

set(OUTPUT_DIR "${CMAKE_SOURCE_DIR}/bin/${CMAKE_BUILD_TYPE}")
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${OUTPUT_DIR}")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${OUTPUT_DIR}")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${OUTPUT_DIR}")

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

add_subdirectory(infones)
add_subdirectory(drivers/audio)
add_subdirectory(drivers/vga-nextgen)
add_subdirectory(drivers/st7789)
add_subdirectory(drivers/hdmi)
add_subdirectory(drivers/tv)
add_subdirectory(drivers/tv-software)
add_subdirectory(drivers/graphics)

#target_compile_definitions(${PROJECT_NAME} PRIVATE VGA)

# INCLUDE FILES THAT SHOULD BE COMPILED:
file(GLOB_RECURSE SRC "src/*.cpp" "src/*.c")

message(STATUS "Add source files:")
foreach (SRC_FILE IN LISTS SRC)
    message(STATUS "${SRC_FILE}")
endforeach ()
message(STATUS "")

add_executable(${PROJECT_NAME} ${SRC})

if( ${PICO_PLATFORM} MATCHES "rp2040" )
	pico_define_boot_stage2(slower_boot2 ${PICO_DEFAULT_BOOT_STAGE2_FILE})
	target_compile_definitions(slower_boot2 PRIVATE PICO_FLASH_SPI_CLKDIV=4)
	pico_set_boot_stage2(${PROJECT_NAME} slower_boot2)
	# its second copy, to start without another loader (src/nes_boot2.S)
	set(nes_boot2_bin "${CMAKE_CURRENT_BINARY_DIR}/slower_boot2.bin")
	target_sources(${PROJECT_NAME} PRIVATE src/nes_boot2.S)
	set_source_files_properties(src/nes_boot2.S PROPERTIES
		COMPILE_DEFINITIONS "NES_BOOT2_BIN=\"${nes_boot2_bin}\"" OBJECT_DEPENDS "${nes_boot2_bin}")
	if ( ${PICO_BOARD} MATCHES "rp2040pizero")
        SET(BUILD_NAME "z0p1-${PROJECT_NAME}")
	elseif( ${PICO_BOARD} MATCHES "olimex-pico-pc")
		SET(BUILD_NAME "PCp1-${PROJECT_NAME}")
	elseif( ${PICO_BOARD} MATCHES "murmulator2")
		SET(BUILD_NAME "m2p1-${PROJECT_NAME}")
	else()
		SET(BUILD_NAME "m1p1-${PROJECT_NAME}")
	endif()
else()
	if ( ${PICO_BOARD} MATCHES "rp2350pizero")
        SET(BUILD_NAME "z0p2-${PROJECT_NAME}")
	elseif ( ${PICO_BOARD} MATCHES "murmulator2")
		# As pico-gameboy / pico-gamate: boot2 sets QE in the flash
		# (W25Q128FV*IG ships with QE=0, so the bootrom falls back to dual BBh
		# reads) and re-enters quad XIP at a safe divider after flash writes.
		# Runtime flash timing comes from clocks.c.
		pico_define_boot_stage2(m2p2_flash_boot2 "${PICO_SDK_PATH}/src/rp2350/boot_stage2/boot2_w25q080.S")
		target_compile_definitions(m2p2_flash_boot2 PRIVATE PICO_FLASH_SPI_CLKDIV=16 PICO_FLASH_SPI_RXDELAY=2)
		pico_set_boot_stage2(${PROJECT_NAME} m2p2_flash_boot2)
		target_compile_definitions(${PROJECT_NAME} PRIVATE PICO_EMBED_XIP_SETUP=1)
		SET(BUILD_NAME "m2p2-${PROJECT_NAME}")
	elseif( ${PICO_BOARD} MATCHES "olimex-pico-pc")
		SET(BUILD_NAME "PCp2-${PROJECT_NAME}")
	else()
		SET(BUILD_NAME "m1p2-${PROJECT_NAME}")
	endif()
endif()

if ( ${PICO_BOARD} MATCHES "rp2040pizero")
	pico_set_program_name(nes "Dendy/NES emulator by xrip for RP2040-PiZero board")
    target_compile_definitions(${PROJECT_NAME} PRIVATE ZERO=1)
elseif ( ${PICO_BOARD} MATCHES "rp2350pizero")
	pico_set_program_name(nes "Dendy/NES emulator by xrip for RP2350-PiZero board")
elseif ( ${PICO_BOARD} MATCHES "murmulator2")
	pico_set_program_name(nes "Dendy/NES emulator by xrip for MURMULATOR 2.0 board")
else()
	pico_set_program_name(nes "Dendy/NES emulator by xrip for MURMULATOR 1.x board")
endif()

# pull in common dependencies
target_link_libraries(nes PRIVATE
    infones
    audio
    graphics

    pico_runtime
    pico_rand
    pico_stdlib
    pico_multicore
    hardware_dma
    hardware_pio
    hardware_i2c
    hardware_interp
    hardware_timer
    hardware_clocks
    hardware_pwm
    hardware_flash
    stdc++
    
    tinyusb_board
)

target_include_directories(${PROJECT_NAME} PRIVATE
    infones
    src
)

if (PICO_CYW43_SUPPORTED)
    target_link_libraries(nes pico_cyw43_arch_none)
endif()

pico_enable_stdio_uart(${PROJECT_NAME} 0)
##pico_enable_stdio_usb(${PROJECT_NAME} 1)


# add url via pico_set_program_url
target_link_options(${PROJECT_NAME} PRIVATE -Xlinker --print-memory-usage)
target_compile_definitions(${PROJECT_NAME} PRIVATE FLASH_SIZE=${FLASH_SIZE})

if (CMAKE_C_COMPILER_ID STREQUAL "GNU")
target_compile_options(${PROJECT_NAME} PUBLIC
        -Wno-error=suggest-attribute=format
        -Wno-error=cast-qual
        -Wno-error=unused-parameter
        -Wno-error=conversion
        -Wno-error=format=
        -Wno-error=sign-compare
        -Wno-error=missing-field-initializers
        -Wno-error=switch
        -Wno-error=implicit-fallthrough=
        -Wno-error=stringop-truncation
        -Wno-error=restrict
        -w
)
endif ()

target_compile_definitions(${PROJECT_NAME} PRIVATE
        PICO_PROGRAM_VERSION_STRING="${PICO_PROGRAM_VERSION_STRING}"
        # Out of heap is an error to show (Common's tools check it), not a hang
        PICO_MALLOC_PANIC=0
)
if (PICO_PLATFORM STREQUAL "rp2040")
	# src/main.cpp: new/delete serve the browser from SCREEN (RP2040 RAM)
	target_compile_definitions(${PROJECT_NAME} PRIVATE PICO_CXX_DISABLE_ALLOCATION_OVERRIDES=1)
endif()

# Common (the pico-launcher submodule) owns the shared FATFS, SD, keyboard,
# gamepad (NES, I2C, USB) and USB drivers and the file browser.  The emulator
# keeps its own renderer, audio, clocks and cartridge loader.
if (NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launcher/src/resident_keyboard.h")
	message(FATAL_ERROR "Initialize/update the pico-launcher submodule (git submodule update --init launcher)")
endif()
# LAUNCHER_FOLLOW_MAIN (ON): configure checks out the current pico-launcher
# main in launcher/; OFF: the commit recorded here (releases, edits in launcher/).
include("${CMAKE_CURRENT_SOURCE_DIR}/launcher/cmake/LauncherFollowMain.cmake" OPTIONAL
        RESULT_VARIABLE launcher_follow_main)
if (launcher_follow_main) # an older launcher revision has no such module
	ch_launcher_follow_main("${CMAKE_CURRENT_SOURCE_DIR}/launcher")
endif()
add_subdirectory(launcher EXCLUDE_FROM_ALL)
string(REGEX MATCH "^[^-]+" launcher_profile "${BUILD_NAME}")
ch_launcher_add_common(nes_common PROFILE "${launcher_profile}" HID ON)
target_link_libraries(${PROJECT_NAME} PRIVATE nes_common)

IF(TFT)
    target_link_libraries(${PROJECT_NAME} PRIVATE st7789)
    target_compile_definitions(${PROJECT_NAME} PRIVATE TFT)
    SET(BUILD_NAME "${BUILD_NAME}-TFT")
    IF(ILI9341)
        SET(BUILD_NAME "${BUILD_NAME}-ILI9341")
        set(launcher_video TFT-ILI9341)
        target_compile_definitions(${PROJECT_NAME} PRIVATE ILI9341)
    ELSE()
        SET(BUILD_NAME "${BUILD_NAME}-ST7789")
        set(launcher_video TFT-ST7789)
    ENDIF()
ELSEIF(HDMI)
    # VGA or HDMI, found at power-on, by the embedded Resident too
    if (PICO_BOARD MATCHES "rp2350pizero|olimex-pico-pc")
        set(launcher_video HDMI) # these boards have no VGA
    else()
        set(launcher_video VGA-HDMI)
    endif()
    target_link_libraries(${PROJECT_NAME} PRIVATE vga-nextgen)
    target_link_libraries(${PROJECT_NAME} PRIVATE hdmi)
    target_compile_definitions(${PROJECT_NAME} PRIVATE VGA)
    target_compile_definitions(${PROJECT_NAME} PRIVATE HDMI)
    SET(BUILD_NAME "${BUILD_NAME}-VGA-HDMI")
ELSEIF(TV)
    target_compile_definitions(${PROJECT_NAME} PRIVATE TV)
    target_link_libraries(${PROJECT_NAME} PRIVATE tv)
    SET(BUILD_NAME "${BUILD_NAME}-TV")
    set(launcher_video TV)
ELSEIF(SOFTTV)
	target_compile_definitions(${PROJECT_NAME} PRIVATE SOFTTV)
	target_link_libraries(${PROJECT_NAME} PRIVATE tv-software)
	SET(BUILD_NAME "${BUILD_NAME}-TV-SOFT")
	set(launcher_video TV-SOFT)
ELSE()
    target_compile_definitions(${PROJECT_NAME} PRIVATE VGA)
    target_link_libraries(${PROJECT_NAME} PRIVATE vga-nextgen)
    SET(BUILD_NAME "${BUILD_NAME}-VGA")
    set(launcher_video VGA)
ENDIF()

# The launcher's application ABI; the normal UF2
# (RP2040 and RP2350) contains a board/video-matched, independently linked
# Resident (2 MiB is the minimum flash capacity for the packed image).
if (m1p2launcher AND NOT PICO_PLATFORM STREQUAL "rp2040")
	ch_launcher_add_application_abi(${PROJECT_NAME} LINKER_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/memmap.ld")
elseif (PICO_PLATFORM MATCHES "^(rp2040|rp2350(-arm-s)?)$" AND launcher_video)
	ch_launcher_add_application_abi(${PROJECT_NAME} EMBED_RESIDENT)
	ch_launcher_add_resident(nes_resident INSTALLABLE
		PROFILE "${launcher_profile}" VIDEO "${launcher_video}" HID ON FLASH_KIB 2048)
	ch_launcher_embed_resident(${PROJECT_NAME} nes_resident)
else()
	ch_launcher_add_application_abi(${PROJECT_NAME})
endif()
# The built-in LED shows the SD card and flash erase/program work
# (src/activity_led.c); XIP reads do not touch it.
target_link_options(${PROJECT_NAME} PRIVATE
	-Wl,--wrap=disk_initialize -Wl,--wrap=disk_read -Wl,--wrap=disk_write -Wl,--wrap=disk_ioctl
	-Wl,--wrap=flash_range_erase -Wl,--wrap=flash_range_program)

IF(NOT I2S)
    target_compile_definitions(${PROJECT_NAME} PRIVATE AUDIO_PWM)
    SET(BUILD_NAME "${BUILD_NAME}-PWM")
ELSEIF(I2S_CS4334)
    target_compile_definitions(${PROJECT_NAME} PRIVATE I2S_CS4334)
    SET(BUILD_NAME "${BUILD_NAME}-I2S-CS4334")
ELSE()
    SET(BUILD_NAME "${BUILD_NAME}-I2S")
ENDIF()

set_target_properties(${PROJECT_NAME} PROPERTIES OUTPUT_NAME "${BUILD_NAME}-${PICO_PROGRAM_VERSION_STRING}")
# create map/bin/hex file etc. (after the embedded Resident)
pico_add_extra_outputs(${PROJECT_NAME})

