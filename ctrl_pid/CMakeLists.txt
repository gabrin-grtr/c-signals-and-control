# CMakeLists.txt
if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "src/ctrl_pid.c"
        INCLUDE_DIRS "include" "../core/include"
        REQUIRES # Zero hardware dependencies
    )
else()
    cmake_minimum_required(VERSION 3.16)
    project(ctrl_pid C)

    add_library(ctrl_pid STATIC src/ctrl_pid.c)
    add_library(csc::ctrl_pid ALIAS ctrl_pid)

    target_include_directories(ctrl_pid PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
    set_target_properties(ctrl_pid PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON)

    if(TARGET csc_core)
        target_link_libraries(ctrl_pid PUBLIC csc::core)
    else()
        target_include_directories(ctrl_pid PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../core/include")
        target_link_libraries(ctrl_pid PUBLIC m)
    endif()

    option(BUILD_TESTING "Build host unit tests" ON)
    if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_host/CMakeLists.txt")
        enable_testing()
        add_subdirectory(test/test_host)
    endif()
endif()
