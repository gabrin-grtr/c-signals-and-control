# test/test_host/CMakeLists.txt
cmake_minimum_required(VERSION 3.16)
project(test_filter_abg_host C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -Wextra -Werror -pedantic")

add_executable(test_filter_abg_host
    test_filter_abg_host.c
    ../../src/filter_abg.c
)

target_include_directories(test_filter_abg_host PRIVATE
    ../../include
)

target_link_libraries(test_filter_abg_host PRIVATE m)

enable_testing()
add_test(NAME test_filter_abg_host COMMAND test_filter_abg_host)

