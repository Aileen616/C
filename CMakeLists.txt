cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME C)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})
option(H7_PICK_DEBUG "从第一站停车点开始的单次抓取测试" OFF)
option(H7_FIFTH_PICK_DEBUG "从第五停车点启动右转和抓放单测" OFF)
option(H7_PICK_REPEAT "PickDebug 从手摆第一停车点左移找右三灯，视觉失败后回到示教起点" ON)

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    App/motor.c
    App/bluetooth.c
    App/imu.c
    App/hmi.c
    App/tracking.c
    App/line_follow.c
    App/station_route.c
    App/usb_debug.c
    App/pico_link.c
    App/arm_servo.c
    App/auto_pick.c
    App/k230.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    App
)

# Add project symbols (macros)
if(H7_PICK_DEBUG)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE App/pick_debug.c)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE H7_PICK_DEBUG)
    if(H7_FIFTH_PICK_DEBUG)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE H7_FIFTH_PICK_DEBUG)
    elseif(H7_PICK_REPEAT)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE H7_PICK_REPEAT)
    endif()
endif()
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
