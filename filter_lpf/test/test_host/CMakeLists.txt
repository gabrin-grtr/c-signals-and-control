# test/test_host/CMakeLists.txt
cmake_minimum_required(VERSION 3.16)
project(test_filter_lpf_host C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -Wextra -Werror -pedantic")

add_executable(test_filter_lpf_host
    test_filter_lpf_host.c
    ../../src/filter_lpf.c
)

target_include_directories(test_filter_lpf_host PRIVATE
    ../../include
)

target_link_libraries(test_filter_lpf_host PRIVATE m)

enable_testing()
add_test(NAME test_filter_lpf_host COMMAND test_filter_lpf_host)

