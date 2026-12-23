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

add_executable(${PROJECT_NAME})
add_subdirectory(boards)
add_subdirectory(libs)
add_subdirectory(bsp)
include(configs/scripts/generate_config.cmake)
add_subdirectory(devices)
add_subdirectory(modules)
target_link_libraries(${PROJECT_NAME} modules)

target_sources(${PROJECT_NAME} PRIVATE
    app/Src/remote_control.cpp
)
target_sources(${PROJECT_NAME} PRIVATE
    app/Src/motor_control.cpp
)
target_sources(${PROJECT_NAME} PRIVATE
    app/Src/chassis.cpp
)
target_sources(${PROJECT_NAME} PRIVATE
    app/Src/vision.cpp
)
target_sources(${PROJECT_NAME} PRIVATE
    app/Src/remote_mapping.cpp
)
target_sources(${PROJECT_NAME} PRIVATE
    app/Src/servo_pair.cpp
    app/Src/exchange.cpp
    app/Src/auto_exchange.cpp
)
target_sources(${PROJECT_NAME} PRIVATE
    app/Src/self_driving.cpp
)

target_include_directories(${PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/app/Inc
)
