cmake_minimum_required(VERSION 3.16)
project(BriansArch LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(brians_arch_sim sim/brians_arch_sim.cpp)
if(MSVC)
    target_compile_options(brians_arch_sim PRIVATE /O2 /W4)
else()
    target_compile_options(brians_arch_sim PRIVATE -O3 -Wall -Wextra)
endif()

# Simulator tests: adders at every width, the three ISA lifters, the netlist loader
enable_testing()
add_executable(sim_tests sim/tests/sim_tests.cpp)
target_include_directories(sim_tests PRIVATE sim)
add_test(NAME sim_tests COMMAND sim_tests)
