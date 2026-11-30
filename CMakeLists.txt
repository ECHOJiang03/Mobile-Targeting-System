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
set(CMAKE_PROJECT_NAME Mobile_Targeting_System)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # 应用任务层 (App)
    User/App/Src/task_init.c
    User/App/Src/task_chassis.c
    User/App/Src/task_gimbal.c
    User/App/Src/task_indicator.c
    User/App/Src/task_key.c
    User/App/Src/task_oled.c
    User/App/Src/task_test.c

    # 中间件层 (Middleware)
    User/Middleware/Src/mod_motor.c
    User/Middleware/Src/mod_stepper.c
    User/Middleware/Src/mod_grayscale.c
    User/Middleware/Src/mod_k230.c
    User/Middleware/Src/mod_vofa.c
    User/Middleware/Src/mod_uart_guard.c
    User/Middleware/Src/mod_battery.c
    User/Middleware/Src/mod_led.c
    User/Middleware/Src/mod_key.c
    User/Middleware/Src/mod_relay.c
    User/Middleware/Src/mod_oled.c
    User/Middleware/Src/mod_oled_data.c

    # 中间件算法层 (Middleware/Algorithm)
    User/Middleware/Algorithm/Src/pid_pos.c
    User/Middleware/Algorithm/Src/pid_inc.c
    User/Middleware/Algorithm/Src/pid_multi.c
    User/Middleware/Algorithm/Src/feedforward.c
    User/Middleware/Algorithm/Src/ring_buffer.c
    User/Middleware/Algorithm/Src/common_str.c
    User/Middleware/Algorithm/Src/common_checksum.c

    # 底层驱动层 (Driver)
    User/Driver/Src/drv_gpio.c
    User/Driver/Src/drv_key.c
    User/Driver/Src/drv_uart.c
    User/Driver/Src/drv_adc.c
    User/Driver/Src/drv_pwm.c
    User/Driver/Src/drv_encoder.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    Core/Inc
    User/App/Inc
    User/Middleware/Inc
    User/Middleware/Algorithm/Inc
    User/Driver/Inc
)

# Add project symbols (macros)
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


