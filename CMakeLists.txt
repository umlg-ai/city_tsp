cmake_minimum_required(VERSION 3.20)

project(city_tsp VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(CITY_TSP_WERROR "Treat compiler warnings as errors" OFF)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
    if(CITY_TSP_WERROR)
        add_compile_options(-Werror)
    endif()
endif()

add_library(city_tsp STATIC
    src/graph.cpp
    src/packet.cpp
    src/coroutine.cpp
    src/exact.cpp
    src/solver.cpp
)
target_include_directories(city_tsp PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

add_executable(city_tsp_demo src/main.cpp)
target_link_libraries(city_tsp_demo PRIVATE city_tsp)

include(CTest)
if(BUILD_TESTING)
    add_executable(city_tsp_tests tests/test_main.cpp)
    target_link_libraries(city_tsp_tests PRIVATE city_tsp)
    add_test(NAME city_tsp_tests COMMAND city_tsp_tests)
    set_tests_properties(city_tsp_tests PROPERTIES TIMEOUT 60)
endif()
