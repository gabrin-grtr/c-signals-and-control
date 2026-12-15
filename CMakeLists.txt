if(DEFINED IDF_VER)
    idf_component_register(
        SRCS
            "filter_lpf/src/filter_lpf.c"
            "filter_ema/src/filter_ema.c"
            "filter_abg/src/filter_abg.c"
            "att_madgwick/src/att_madgwick.c"
            "ctrl_pid/src/ctrl_pid.c"
            "ctrl_imc/src/ctrl_imc.c"
        INCLUDE_DIRS
            "core/include"
            "filter_lpf/include"
            "filter_ema/include"
            "filter_abg/include"
            "att_madgwick/include"
            "ctrl_pid/include"
            "ctrl_imc/include"
    )
else()
    cmake_minimum_required(VERSION 3.16)
    project(c_signals_and_control VERSION 0.2.0 LANGUAGES C)

    option(BUILD_TESTING "Build host unit tests" ON)
    option(CSC_ENABLE_DYNAMIC_ALLOC "Enable optional heap-allocated create/destroy APIs" OFF)
    option(CSC_USE_DOUBLE "Use double precision instead of float" OFF)
    option(CSC_STRICT_WARNINGS "Enable strict compiler warnings" ON)
    option(CSC_ENABLE_SANITIZERS "Enable ASan and UBSan on host builds" OFF)

    option(CSC_BUILD_FILTER_LPF "Build filter_lpf module" ON)
    option(CSC_BUILD_FILTER_EMA "Build filter_ema module" ON)
    option(CSC_BUILD_FILTER_ABG "Build filter_abg module" ON)
    option(CSC_BUILD_ATT_MADGWICK "Build att_madgwick module" ON)
    option(CSC_BUILD_CTRL_PID "Build ctrl_pid module" ON)
    option(CSC_BUILD_CTRL_IMC "Build ctrl_imc module" ON)

    if(CSC_STRICT_WARNINGS)
        if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
            add_compile_options(-Wall -Wextra -Werror -Wpedantic -Wshadow -Wconversion)
        endif()
    endif()

    if(CSC_ENABLE_SANITIZERS)
        if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
            add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -g)
            add_link_options(-fsanitize=address,undefined)
        endif()
    endif()

    if(BUILD_TESTING)
        enable_testing()
    endif()

    add_subdirectory(core)

    add_library(csc_all INTERFACE)
    add_library(csc::all ALIAS csc_all)
    target_link_libraries(csc_all INTERFACE csc::core)

    if(CSC_BUILD_FILTER_LPF)
        add_subdirectory(filter_lpf)
        target_link_libraries(csc_all INTERFACE filter_lpf)
    endif()
    if(CSC_BUILD_FILTER_EMA)
        add_subdirectory(filter_ema)
        target_link_libraries(csc_all INTERFACE filter_ema)
    endif()
    if(CSC_BUILD_FILTER_ABG)
        add_subdirectory(filter_abg)
        target_link_libraries(csc_all INTERFACE filter_abg)
    endif()
    if(CSC_BUILD_ATT_MADGWICK)
        add_subdirectory(att_madgwick)
        target_link_libraries(csc_all INTERFACE att_madgwick)
    endif()
    if(CSC_BUILD_CTRL_PID)
        add_subdirectory(ctrl_pid)
        target_link_libraries(csc_all INTERFACE ctrl_pid)
    endif()
    if(CSC_BUILD_CTRL_IMC)
        add_subdirectory(ctrl_imc)
        target_link_libraries(csc_all INTERFACE ctrl_imc)
    endif()
endif()
