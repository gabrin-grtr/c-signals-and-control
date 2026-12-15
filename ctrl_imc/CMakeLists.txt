if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "src/ctrl_imc.c"
        INCLUDE_DIRS "include" "../core/include"
    )
else()
    cmake_minimum_required(VERSION 3.16)
    project(ctrl_imc C)

    add_library(ctrl_imc STATIC src/ctrl_imc.c)
    add_library(csc::ctrl_imc ALIAS ctrl_imc)

    target_include_directories(ctrl_imc PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
    set_target_properties(ctrl_imc PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON)

    if(TARGET csc_core)
        target_link_libraries(ctrl_imc PUBLIC csc::core)
    else()
        target_include_directories(ctrl_imc PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../core/include")
        target_link_libraries(ctrl_imc PUBLIC m)
    endif()

    option(BUILD_TESTING "Build host unit tests" ON)
    if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_host/CMakeLists.txt")
        enable_testing()
        add_subdirectory(test/test_host)
    endif()
endif()
