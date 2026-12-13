cmake_minimum_required(VERSION 3.16)
project(fieldfleet_sim_consumer LANGUAGES CXX)

add_subdirectory(../.. fieldfleet_sim)

if(TARGET fieldfleet_sim_tests OR TARGET fieldfleet_sim_example)
    message(FATAL_ERROR "The simulator must leave tests and examples off when embedded by default")
endif()

# Compile the same public example as a target owned by the parent project.
add_executable(fieldfleet_sim_consumer ../../examples/survey.cpp)
target_link_libraries(fieldfleet_sim_consumer PRIVATE fieldfleet::sim)
