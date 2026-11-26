# test/test_host/CMakeLists.txt
cmake_minimum_required(VERSION 3.16)
project(test_ctrl_imc_host C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -Wextra -Werror -pedantic")

add_executable(test_ctrl_imc_host
    test_ctrl_imc_host.c
    ../../src/ctrl_imc.c
)

target_include_directories(test_ctrl_imc_host PRIVATE
    ../../include
)

target_link_libraries(test_ctrl_imc_host PRIVATE m)

enable_testing()
add_test(NAME test_ctrl_imc_host COMMAND test_ctrl_imc_host)

