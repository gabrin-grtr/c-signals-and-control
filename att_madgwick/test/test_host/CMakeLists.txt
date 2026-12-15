cmake_minimum_required(VERSION 3.16)
project(test_att_madgwick_host C)

set(CMAKE_C_STANDARD 99)

add_executable(test_att_madgwick_host
    test_att_madgwick_host.c
)

if(TARGET att_madgwick)
    target_link_libraries(test_att_madgwick_host PRIVATE att_madgwick)
else()
    target_sources(test_att_madgwick_host PRIVATE ../../src/att_madgwick.c)
    target_include_directories(test_att_madgwick_host PRIVATE
        ../../include
        ../../../core/include
    )
    target_link_libraries(test_att_madgwick_host PRIVATE m)
endif()

enable_testing()
add_test(NAME test_att_madgwick_host COMMAND test_att_madgwick_host)
