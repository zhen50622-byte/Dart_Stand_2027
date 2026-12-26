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
set(CMAKE_PROJECT_NAME Dart_Stand_2027)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
        FR_Task/Inc/Windmill_4310.h
        FR_Task/Src/Windmill_4310.c
        FR_Task/Inc/PID_calculate.h
        FR_Task/Src/PID_calculate.c
        Others/Src/RC_remoto_control.c
        Others/Inc/define_files.h
        FR_Task/Inc/Timing_belt.h
        FR_Task/Src/Timing_belt.c
        FR_Task/Src/Micro_Switch.c
        FR_Task/Inc/Micro_Switch.h)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
        DM_Motor/Src/DM_Motor.c
        My_Can/Src/drv_can.c
        FR_Task/Src/Windmill_4310.c
        FR_Task/Src/PID_calculate.c
        FR_Task/Src/Timing_belt.c
        VOFA/Src/vofa.c
        PID/Src/PID.c
        Others/Src/RC_remoto_control.c
        Others/Src/darts.c
        Wfly/Src/RC.c
        FR_Task/Src/Micro_Switch.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
        DM_Motor/Inc
        My_Can/Inc
        FR_Task/Inc
        VOFA/Inc
        Others/Inc
        PID/Inc
        Wfly/Inc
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
