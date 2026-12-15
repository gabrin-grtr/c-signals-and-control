if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "src/att_madgwick.c"
        INCLUDE_DIRS "include" "../core/include"
    )
else()
    cmake_minimum_required(VERSION 3.16)
    project(att_madgwick C)

    add_library(att_madgwick STATIC src/att_madgwick.c)
    add_library(csc::att_madgwick ALIAS att_madgwick)

    target_include_directories(att_madgwick PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
    set_target_properties(att_madgwick PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON)

    if(TARGET csc_core)
        target_link_libraries(att_madgwick PUBLIC csc::core)
    else()
        target_include_directories(att_madgwick PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../core/include")
        target_link_libraries(att_madgwick PUBLIC m)
    endif()

    option(BUILD_TESTING "Build host unit tests" ON)
    if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_host/CMakeLists.txt")
        enable_testing()
        add_subdirectory(test/test_host)
    endif()
endif()
