cmake_minimum_required(VERSION 3.16)
project(autonomous_rover LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(WARN -Wall -Wextra -Werror -Wpedantic)

# The one copy of the controller. firmware/ (phase 2) compiles this same file.
add_library(rover_core core/src/control_step.cpp)
target_include_directories(rover_core PUBLIC core/include)
# -ffp-contract=off on both builds: no fused multiply-add, so x86 and Xtensa round the same way
target_compile_options(rover_core PRIVATE ${WARN} -Wdouble-promotion -Wfloat-conversion -ffp-contract=off)

add_library(rover_simlib sim/world.cpp sim/metrics.cpp sim/run.cpp)
target_include_directories(rover_simlib PUBLIC sim)
target_link_libraries(rover_simlib PUBLIC rover_core)
target_compile_options(rover_simlib PRIVATE ${WARN})

add_executable(rover_sim sim/main.cpp)
target_link_libraries(rover_sim PRIVATE rover_simlib)
target_compile_options(rover_sim PRIVATE ${WARN})

add_executable(rover_tests tests/test_main.cpp)
target_link_libraries(rover_tests PRIVATE rover_simlib)
target_compile_options(rover_tests PRIVATE ${WARN})
target_compile_definitions(rover_tests PRIVATE ROVER_SOURCE_DIR="${CMAKE_SOURCE_DIR}" ROVER_BUILD_DIR="${CMAKE_BINARY_DIR}")

enable_testing()
add_test(NAME unit COMMAND rover_tests)
add_test(NAME map_manifest COMMAND sha256sum --check --strict MANIFEST.sha256
         WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}/sim/maps)
add_test(NAME cli_record_replay
         COMMAND sh -c "$<TARGET_FILE:rover_sim> --map sim/maps/map01.json --seed 1 --record \"$1\" && $<TARGET_FILE:rover_sim> --replay \"$1\"" _ ${CMAKE_BINARY_DIR}/cli_rec.csv
         WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
