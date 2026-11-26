# test/test_host/CMakeLists.txt
cmake_minimum_required(VERSION 3.16)
project(test_att_madgwick_host C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -Wextra -Werror -pedantic")

add_executable(test_att_madgwick_host
    test_att_madgwick_host.c
    ../../src/att_madgwick.c
)

target_include_directories(test_att_madgwick_host PRIVATE
    ../../include
)

target_link_libraries(test_att_madgwick_host PRIVATE m)

enable_testing()
add_test(NAME test_att_madgwick_host COMMAND test_att_madgwick_host)

