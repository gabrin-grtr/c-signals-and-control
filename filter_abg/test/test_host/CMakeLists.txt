cmake_minimum_required(VERSION 3.16)
project(test_filter_abg_host C)

set(CMAKE_C_STANDARD 99)

add_executable(test_filter_abg_host
    test_filter_abg_host.c
)

if(TARGET filter_abg)
    target_link_libraries(test_filter_abg_host PRIVATE filter_abg)
else()
    target_sources(test_filter_abg_host PRIVATE ../../src/filter_abg.c)
    target_include_directories(test_filter_abg_host PRIVATE
        ../../include
        ../../../core/include
    )
    target_link_libraries(test_filter_abg_host PRIVATE m)
endif()

enable_testing()
add_test(NAME test_filter_abg_host COMMAND test_filter_abg_host)
