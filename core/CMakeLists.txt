cmake_minimum_required(VERSION 3.16)
project(csc_core C)

add_library(csc_core INTERFACE)
add_library(csc::core ALIAS csc_core)

target_include_directories(csc_core INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

if(CSC_ENABLE_DYNAMIC_ALLOC)
    target_compile_definitions(csc_core INTERFACE CSC_ENABLE_DYNAMIC_ALLOC=1)
else()
    target_compile_definitions(csc_core INTERFACE CSC_ENABLE_DYNAMIC_ALLOC=0)
endif()

if(CSC_USE_DOUBLE)
    target_compile_definitions(csc_core INTERFACE CSC_USE_DOUBLE=1)
else()
    target_compile_definitions(csc_core INTERFACE CSC_USE_DOUBLE=0)
endif()

target_link_libraries(csc_core INTERFACE m)
