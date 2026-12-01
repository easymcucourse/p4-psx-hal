# SPDX-License-Identifier: MPL-2.0
#
# p4-psx-hal
#   * as an ESP-IDF component: add this directory to EXTRA_COMPONENT_DIRS
#   * standalone (host unit tests): cmake -S . -B build-host && cmake --build build-host

set(P4HAL_CORE_SRCS
    gpu/p4hal_gpu.c
    gpu/p4hal_dma2d.c
    gte/p4hal_gte.c
    spu/p4hal_spu.c
    io/p4hal_cd.c
    io/p4hal_mc.c
)

if(ESP_PLATFORM)
    set(P4HAL_BOARD_SRCS
        io/p4hal_sys.c
        io/p4hal_display.c
        io/p4hal_sdcard.c
        io/p4hal_audio.c
        io/p4hal_usb_pad.c
        io/p4hal_atom_ds4.c
    )
    set(P4HAL_ASM_SRCS)
    if(CONFIG_IDF_TARGET_ESP32P4 AND CONFIG_P4HAL_PIE_SIMD)
        list(APPEND P4HAL_ASM_SRCS gpu/p4hal_pie.S)
    endif()

    idf_component_register(
        SRCS ${P4HAL_CORE_SRCS} ${P4HAL_BOARD_SRCS} ${P4HAL_ASM_SRCS}
        INCLUDE_DIRS include
        PRIV_INCLUDE_DIRS gpu io
        LDFRAGMENTS linker.lf
        REQUIRES esp_common
        PRIV_REQUIRES
            esp_timer esp_hw_support esp_mm esp_psram log
            esp_lcd esp_driver_gpio esp_driver_i2c esp_driver_i2s esp_driver_ledc
            esp_driver_ppa esp_driver_sdmmc esp_driver_usb_serial_jtag
            fatfs sdmmc usb
    )
    target_compile_options(${COMPONENT_LIB} PRIVATE -std=gnu17 -fno-strict-aliasing)

    # Skip during ESP-IDF's early-expansion script pass; run on the real configure.
    if(CONFIG_P4HAL_PROVENANCE_CHECK AND NOT CMAKE_BUILD_EARLY_EXPANSION)
        # On Windows prefer Git's bash: the System32 bash.exe is WSL and cannot
        # see C:/ paths.
        set(p4hal_bash_hints)
        if(CMAKE_HOST_WIN32)
            find_package(Git QUIET)
            if(GIT_EXECUTABLE)
                get_filename_component(p4hal_git_dir "${GIT_EXECUTABLE}" DIRECTORY)
                list(APPEND p4hal_bash_hints "${p4hal_git_dir}/../bin"
                     "${p4hal_git_dir}/../usr/bin")
            endif()
            list(APPEND p4hal_bash_hints "$ENV{ProgramFiles}/Git/bin"
                 "$ENV{ProgramFiles}/Git/usr/bin")
            find_program(P4HAL_BASH bash HINTS ${p4hal_bash_hints} NO_DEFAULT_PATH)
        else()
            find_program(P4HAL_BASH bash)
        endif()
        if(P4HAL_BASH)
            execute_process(
                COMMAND ${P4HAL_BASH} ${CMAKE_CURRENT_LIST_DIR}/tools/check-provenance.sh
                        ${CMAKE_CURRENT_LIST_DIR}
                RESULT_VARIABLE p4hal_prov_rc
                OUTPUT_VARIABLE p4hal_prov_out
                ERROR_VARIABLE p4hal_prov_err)
            if(NOT p4hal_prov_rc EQUAL 0)
                message(FATAL_ERROR "p4-psx-hal provenance check failed:\n${p4hal_prov_err}")
            endif()
            message(STATUS "${p4hal_prov_out}")
        else()
            message(WARNING "bash not found: p4-psx-hal provenance check skipped")
        endif()
    endif()
    return()
endif()

# ---- standalone host build (unit tests) -------------------------------------
cmake_minimum_required(VERSION 3.16)
project(p4_psx_hal_host C)
set(CMAKE_C_STANDARD 17)
add_library(p4hal_core STATIC ${P4HAL_CORE_SRCS})
target_include_directories(p4hal_core PUBLIC include PRIVATE gpu io tests/host)
target_compile_options(p4hal_core PRIVATE -Wall -Wextra -fno-strict-aliasing)
if(NOT WIN32)
    target_link_libraries(p4hal_core PUBLIC m)
endif()

enable_testing()
foreach(t gte spu gpu xa)
    add_executable(test_${t} tests/host/test_${t}.c)
    target_link_libraries(test_${t} PRIVATE p4hal_core)
    add_test(NAME ${t} COMMAND test_${t})
endforeach()
