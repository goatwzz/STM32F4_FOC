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
set(CMAKE_PROJECT_NAME FOC_V1.0)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
# Windows ARM GCC 14 emits native drive paths in dependency files. The legacy
# MinGW make 4.2.1 supplied by this workspace cannot parse the resulting
# compiler_depend.make reliably. Let CMake scan includes for this generator.
if(CMAKE_HOST_WIN32 AND CMAKE_GENERATOR STREQUAL "MinGW Makefiles")
    set(CMAKE_DEPENDS_USE_COMPILER FALSE)
endif()
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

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
    # Add user sources here
    Core/Src/st7789.c
    Core/Src/ws2812.c
    Core/Src/buzzer.c
    Core/Src/board_demo.c
    Core/Src/motor_ui.c
    Core/Src/lcd_mode.c
    Core/Src/w25q32.c
    Core/Src/mt6816.c
    Core/Src/open_loop_motor.c
    Core/Src/torque_control.c
    Core/Src/foc_haptics.c
    Core/Src/foc_math.c
    Core/Src/foc_trace.c
    Core/Src/foc_trial.c
)

# Current ISR must meet a ~50 us deadline even in a Debug build.
set_source_files_properties(Core/Src/foc_math.c Core/Src/foc_haptics.c Core/Src/torque_control.c Core/Src/foc_trace.c Core/Src/board_demo.c
    PROPERTIES COMPILE_OPTIONS "-O2")

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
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
