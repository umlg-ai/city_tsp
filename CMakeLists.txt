cmake_minimum_required(VERSION 3.20)

project(city_tsp VERSION 0.3.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(CITY_TSP_WERROR "Treat compiler warnings as errors" OFF)
option(CITY_TSP_SANITIZE "Build with AddressSanitizer and UBSan" OFF)
option(CITY_TSP_TSAN "Build with ThreadSanitizer" OFF)

if(CITY_TSP_SANITIZE AND CITY_TSP_TSAN)
    message(FATAL_ERROR "CITY_TSP_SANITIZE and CITY_TSP_TSAN are mutually exclusive")
endif()

find_package(Threads REQUIRED)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
    if(CITY_TSP_WERROR)
        add_compile_options(-Werror)
    endif()
    if(CITY_TSP_SANITIZE)
        add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -g)
        add_link_options(-fsanitize=address,undefined)
    endif()
    if(CITY_TSP_TSAN)
        add_compile_options(-fsanitize=thread -fno-omit-frame-pointer -g)
        add_link_options(-fsanitize=thread)
    endif()
endif()

add_library(city_tsp STATIC
    src/graph.cpp
    src/packet.cpp
    src/coroutine.cpp
    src/scratchpad.cpp
    src/thread_pool.cpp
    src/map.cpp
    src/router.cpp
    src/storage.cpp
)
target_include_directories(city_tsp PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(city_tsp PUBLIC Threads::Threads)

add_executable(city_tsp_demo src/main.cpp)
target_link_libraries(city_tsp_demo PRIVATE city_tsp)

add_executable(city_tsp_bench bench/bench_main.cpp)
target_link_libraries(city_tsp_bench PRIVATE city_tsp)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(city_tsp_bench PRIVATE $<$<CONFIG:Release>:-O3>)
endif()

include(CTest)
if(BUILD_TESTING)
    add_executable(city_tsp_tests tests/test_main.cpp)
    target_link_libraries(city_tsp_tests PRIVATE city_tsp)
    add_test(NAME city_tsp_tests COMMAND city_tsp_tests)
    set_tests_properties(city_tsp_tests PROPERTIES TIMEOUT 300)
endif()
