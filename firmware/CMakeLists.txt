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
set(CMAKE_PROJECT_NAME BalanceLab)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME} LANGUAGES C ASM)
message("Build type: " ${CMAKE_BUILD_TYPE})

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

set(CAR_SOURCES
    User/App/app.c
    User/App/drive_log.c
    User/App/tune.c 
    User/App/recal.c
    User/Board/pid_store.c
    User/Control/gains.c
    User/App/display.c
    User/App/scheduler.c
    User/App/telemetry.c
    User/Board/console.c
    User/Board/encoder.c
    User/Board/imu.c
    User/Board/motor.c
    User/Board/oled.c
    User/Board/reset_gate.c
    User/Control/bench.c
    User/Control/deadzone.c
    User/Control/wheel_sync.c
    User/Control/yaw_hold.c
    User/Control/sweep.c
    User/Control/ground.c
    User/Control/attitude.c
    User/Control/command.c
    User/Control/control.c
    User/Control/loops.c
    User/Control/pid.c
    User/Control/wheel_speed.c
    User/Board/wheel_trace.c
    User/Board/imu_trace.c
)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    User/App User/Board User/Config User/Control
)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${CAR_SOURCES})
set_source_files_properties(${CAR_SOURCES} PROPERTIES COMPILE_OPTIONS "-Wextra;-Wshadow;-Werror;-Wstrict-prototypes"
)
target_link_libraries(${CMAKE_PROJECT_NAME} stm32cubemx m)
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.bin
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.hex
    VERBATIM
)
