if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "src/filter_abg.c"
        INCLUDE_DIRS "include" "../core/include"
    )
else()
    cmake_minimum_required(VERSION 3.16)
    project(filter_abg C)

    add_library(filter_abg STATIC src/filter_abg.c)
    add_library(csc::filter_abg ALIAS filter_abg)

    target_include_directories(filter_abg PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
    set_target_properties(filter_abg PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON)

    if(TARGET csc_core)
        target_link_libraries(filter_abg PUBLIC csc::core)
    else()
        target_include_directories(filter_abg PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../core/include")
        target_link_libraries(filter_abg PUBLIC m)
    endif()

    option(BUILD_TESTING "Build host unit tests" ON)
    if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_host/CMakeLists.txt")
        enable_testing()
        add_subdirectory(test/test_host)
    endif()
endif()
