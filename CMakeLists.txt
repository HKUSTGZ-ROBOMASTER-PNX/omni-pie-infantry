cmake_minimum_required(VERSION 3.22)

set(BOARD "h723_mc02" CACHE STRING "Target board")
if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE
        "${CMAKE_CURRENT_SOURCE_DIR}/boards/cubemx/${BOARD}/cmake/gcc-arm-none-eabi.cmake"
        CACHE FILEPATH "Board toolchain"
    )
endif()

project(embedded_framework LANGUAGES C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(ENABLE_ACQUISITION "Enable PNX high-speed acquisition" OFF)
option(DEBUG_SINGLE_PITCH_AXIS "Enable Pitch sine reference" OFF)
option(DEBUG_SINGLE_YAW_AXIS "Enable Yaw sine reference with Pitch held at zero" OFF)
option(DEBUG_ID_PITCH "Enable Pitch position identification experiments" OFF)
option(DEBUG_YAW_ID "Enable Yaw position identification experiments" OFF)
set(ACQUISITION_CHANNEL_COUNT 2 CACHE STRING "PNX acquisition float channel count")

if(ENABLE_ACQUISITION AND NOT BOARD STREQUAL "h723_mc02")
    message(FATAL_ERROR "ENABLE_ACQUISITION is currently supported only on h723_mc02")
endif()
if(ENABLE_ACQUISITION AND NOT ACQUISITION_CHANNEL_COUNT MATCHES "^[1-9][0-9]*$")
    message(FATAL_ERROR "ACQUISITION_CHANNEL_COUNT must be a positive integer")
endif()

add_executable(${PROJECT_NAME})
target_compile_definitions(${PROJECT_NAME} PRIVATE
    ENABLE_ACQUISITION=$<BOOL:${ENABLE_ACQUISITION}>
    DEBUG_ID_PITCH=$<BOOL:${DEBUG_ID_PITCH}>
    DEBUG_YAW_ID=$<BOOL:${DEBUG_YAW_ID}>
    ACQUISITION_CHANNEL_COUNT=${ACQUISITION_CHANNEL_COUNT}
)
if(DEBUG_SINGLE_PITCH_AXIS)
    target_compile_definitions(${PROJECT_NAME} PRIVATE DEBUG_SINGLE_PITCH_AXIS=1)
endif()
if(DEBUG_SINGLE_YAW_AXIS)
    target_compile_definitions(${PROJECT_NAME} PRIVATE DEBUG_SINGLE_YAW_AXIS=1)
endif()
add_subdirectory(boards)
add_subdirectory(libs)
add_subdirectory(bsp)
add_subdirectory(tools/acquisition)
include(configs/scripts/generate_config.cmake)
add_subdirectory(devices)
add_subdirectory(modules)
add_subdirectory(app)
target_link_libraries(${PROJECT_NAME} app)
