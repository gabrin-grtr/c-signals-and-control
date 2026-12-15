# test/test_host/CMakeLists.txt
cmake_minimum_required(VERSION 3.16)
project(test_ctrl_pid_host C)

set(CMAKE_C_STANDARD 99)

add_executable(test_ctrl_pid_host
    test_ctrl_pid_host.c
)

if(TARGET ctrl_pid)
    target_link_libraries(test_ctrl_pid_host PRIVATE ctrl_pid)
else()
    target_sources(test_ctrl_pid_host PRIVATE ../../src/ctrl_pid.c)
    target_include_directories(test_ctrl_pid_host PRIVATE
        ../../include
        ../../../core/include
    )
    target_link_libraries(test_ctrl_pid_host PRIVATE m)
endif()

enable_testing()
add_test(NAME test_ctrl_pid_host COMMAND test_ctrl_pid_host)
