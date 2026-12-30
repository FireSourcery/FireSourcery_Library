cmake_minimum_required(VERSION 3.25)

# Host unit tests only. Firmware compiles this library inside the board project that consumes it.
# From ./CMake, builds in ./Build/Test. Presets in CMakePresets.json, this machine's paths in CMakeUserPresets.json
# cmake --workflow --preset Test

project(FireSourcery_Library_Test LANGUAGES C)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_C_STANDARD 23)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

cmake_path(SET LIBRARY_MODULES_DIR NORMALIZE "${CMAKE_CURRENT_SOURCE_DIR}/../Modules")

# FETCHCONTENT_SOURCE_DIR_UNITY=<path> builds a local checkout instead, at whatever version it has checked out
include(FetchContent)
FetchContent_Declare(unity
    GIT_REPOSITORY https://github.com/ThrowTheSwitch/Unity.git
    GIT_TAG        v2.7.0
    GIT_SHALLOW    ON
)
FetchContent_MakeAvailable(unity)

enable_testing()

# library_test(<module> [<source>...])
# Builds <module>.test.c with the sources it exercises, paths relative to Modules/
function(library_test MODULE)
    cmake_path(GET MODULE FILENAME NAME)
    list(TRANSFORM ARGN PREPEND "${LIBRARY_MODULES_DIR}/" OUTPUT_VARIABLE SOURCES)

    add_executable(${NAME}.test "${LIBRARY_MODULES_DIR}/${MODULE}.test.c" ${SOURCES})
    target_include_directories(${NAME}.test PRIVATE "${LIBRARY_MODULES_DIR}")
    target_compile_definitions(${NAME}.test PRIVATE HAL_PERIPHERAL_PATH_PLATFORM=Test)
    target_compile_options(${NAME}.test PRIVATE
        -O1
        -Wall
        -Wextra
        -Wno-unused-function
        -Wno-unused-parameter
        -fgnuc-version=4.2.1    # Without it Math/Fixed/fixed.c takes the C23 <stdbit.h> path, which the host's library lacks
    )
    target_link_libraries(${NAME}.test PRIVATE unity::framework)

    add_test(NAME ${NAME} COMMAND ${NAME}.test)
endfunction()

library_test(Framework/Ring/RingT)
library_test(Math/PID/PID
    Math/PID/PID.c
    Math/Fixed/fixed.c
)
library_test(Motor/Motor/Math/motor_electrical_math)
library_test(Transducer/UserIn/UserAIn
    Transducer/UserIn/UserAIn.c
    Transducer/UserIn/UserDIn.c
    Math/Linear/Linear.c
    Math/Fixed/fixed.c
)
library_test(Peripheral/ADC/ADC_Batch)
library_test(Peripheral/ADC/ADC_Sequence)
library_test(Motor/Motor/VBus/VBus
    Transducer/Monitor/Base/RangeMonitor.c
    Transducer/Monitor/Base/Monitor.c
)
library_test(Motor/Motor/Components/Motor_Electrical)
