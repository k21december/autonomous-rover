cmake_minimum_required(VERSION 3.16)
project(autonomous_rover LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON) # read by tests/check_same_source.py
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

add_executable(rover_sim sim/main.cpp sim/bench.cpp)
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

find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_test(NAME check_bench_script COMMAND ${Python3_EXECUTABLE} tests/test_check_bench.py
         WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
add_test(NAME firmware_sim_same_source
         COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/check_same_source.py ${CMAKE_SOURCE_DIR} ${CMAKE_BINARY_DIR})
# A log in the firmware's serial format (decimal floats, boot text first) must replay bit-identically.
add_test(NAME firmware_log_replay
         COMMAND sh -c "$<TARGET_FILE:rover_sim> --map sim/maps/map06.json --seed 3 --record \"$1.csv\" && ${Python3_EXECUTABLE} tests/fw_log_from_record.py \"$1.csv\" \"$1.log\" && $<TARGET_FILE:rover_sim> --replay \"$1.log\"" _ ${CMAKE_BINARY_DIR}/fw_log
         WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
