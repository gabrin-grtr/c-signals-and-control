# CMakeLists.txt
if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "src/filter_ema.c"
        INCLUDE_DIRS "include"
    REQUIRES # Zero hardware dependencies
    )
else()
    cmake_minimum_required(VERSION 3.16)
    project(filter_ema C)

    add_library(filter_ema STATIC src/filter_ema.c)
    target_include_directories(filter_ema PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
    set_target_properties(filter_ema PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON)

    option(BUILD_TESTING "Build host unit tests" ON)
    if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_host/CMakeLists.txt")
        enable_testing()
        add_subdirectory(test/test_host)
    endif()
endif()
