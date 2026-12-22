cmake_minimum_required(VERSION 3.16)

# Xenon's fork: the version is version.txt ("0.3.2-xenon-lo<N>", N = Xenon's firmware number) plus the short commit,
# so the Xenon app knows a box flashed from this fork and which build it runs. A -D PROJECT_VER=... still wins.
if(NOT DEFINED PROJECT_VER)
    file(STRINGS "${CMAKE_CURRENT_LIST_DIR}/version.txt" PROJECT_VER LIMIT_COUNT 1)
    execute_process(COMMAND git rev-parse --short=7 HEAD
        WORKING_DIRECTORY "${CMAKE_CURRENT_LIST_DIR}"
        OUTPUT_VARIABLE XENON_COMMIT OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    if(XENON_COMMIT)
        set(PROJECT_VER "${PROJECT_VER}-${XENON_COMMIT}")
    endif()
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(dashkit-firmware)
