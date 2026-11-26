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
            "filter_lpf/include"
            "filter_ema/include"
            "filter_abg/include"
            "att_madgwick/include"
            "ctrl_pid/include"
            "ctrl_imc/include"
    )
else()
    cmake_minimum_required(VERSION 3.16)
    project(c_signals_and_control C)

    option(BUILD_TESTING "Build host unit tests" ON)
    if(BUILD_TESTING)
        enable_testing()
    endif()

    add_subdirectory(filter_lpf)
    add_subdirectory(filter_ema)
    add_subdirectory(filter_abg)
    add_subdirectory(att_madgwick)
    add_subdirectory(ctrl_pid)
    add_subdirectory(ctrl_imc)
endif()
