cmake_minimum_required(VERSION 3.28)

# Kvasir_SDK: KVASIR_ROOT (variable or environment), else the checkout next to this repository, else fetched; the chip
# package and kvasir_devices the same way (kvasir_locate: Kvasir_SDK cmake/kvasir_locate.cmake)
if(NOT KVASIR_ROOT AND DEFINED ENV{KVASIR_ROOT})
    set(KVASIR_ROOT "$ENV{KVASIR_ROOT}")
endif()
if(NOT KVASIR_ROOT AND EXISTS "${CMAKE_CURRENT_LIST_DIR}/../Kvasir_SDK/cmake/kvasir_locate.cmake")
    get_filename_component(KVASIR_ROOT "${CMAKE_CURRENT_LIST_DIR}/../Kvasir_SDK" ABSOLUTE)
elseif(NOT KVASIR_ROOT)
    include(FetchContent)
    FetchContent_Declare(
        kvasir_sdk
        GIT_REPOSITORY https://github.com/kvasir-io/Kvasir_SDK.git
        GIT_TAG master
        GIT_SHALLOW TRUE
        GIT_SUBMODULES "" SOURCE_SUBDIR fetch-only)
    FetchContent_MakeAvailable(kvasir_sdk)
    set(KVASIR_ROOT "${kvasir_sdk_SOURCE_DIR}")
endif()
include("${KVASIR_ROOT}/cmake/kvasir_locate.cmake")
kvasir_locate(USE_ENVIRONMENT SDK_SUBMODULES ALL CHIP chip_atsame51 DEVICES)

include(${KVASIR_ROOT}/cmake/kvasir.cmake)

project(
    "same51_bench"
    VERSION 0.1.0
    DESCRIPTION "Bench firmware for the ATSAME51J18A: the chip package's start traits, EIC lines and FDPLL")

include(${KVASIR_ROOT}/cmake/util.cmake)

# clean_start: the image jumps into its own reset vector with SysTick running, PendSV pending, CONTROL.SPSEL and an IRQ
# pending; the start after each jump checks that Startup put everything back. Then GCLK0's park, forced twice: off
# OSCULP32K with the DFLL on demand, and off a DFLL in closed loop.
kvasir_executable_variants(clean_start SOURCES src/clean_start_main.cpp OPTIMIZATION size)

# eic: two EXTINT lines as Startup sub-interrupts by the E5x pad rule (PA27 is EXTINT11 here, 15 on a D21/C21), edges
# made by the pins' own pulls; then a panic on request.
kvasir_executable_variants(
    eic
    SOURCES
    src/eic_main.cpp
    MIN_STACK_SIZE
    4k
    OPTIMIZATION
    size
    LIBRARIES
    kvasir::devices)

# dpll: GCLK0 on FDPLL0 at 120 MHz with the errata 2.13.1 options (chip/Dpll.hpp), FDPLL1 configured at run time with
# its ready and settle times measured, both clocks counted by FREQM against the crystal.
kvasir_executable_variants(dpll SOURCES src/dpll_main.cpp OPTIMIZATION size)

# clock_tree: chip_atsame51's core clock Tree (chip/ClockTree.hpp) at 120 MHz with a firmware FDPLL setting and RWS from
# the table, read back and counted by FREQM; its refusals: chip_atsame51 tests/conformance/tree_must_fail.cpp.
kvasir_executable_variants(clock_tree SOURCES src/clock_tree_main.cpp OPTIMIZATION size)

# crc: the DMAC's CRC engine as the image's (Kvasir::DmaCrc::Dmac) against Kvasir::Crc::Engine on the E5x: values, the
# CRCBUSY flag, CRCDATAIN written back to back, cycles - samd21_bench's `crc` with the E5x's three differences.
kvasir_executable_variants(
    crc
    SOURCES
    src/crc_main.cpp
    MIN_STACK_SIZE
    4k
    OPTIMIZATION
    size)

foreach(main clean_start eic dpll clock_tree crc)
    add_custom_target(${main})
    foreach(variant debug release release_log sanitize)
        target_include_directories(${main}_${variant} PRIVATE ${CMAKE_CURRENT_LIST_DIR}/src)
        add_dependencies(${main} ${main}_${variant})
    endforeach()
endforeach()
