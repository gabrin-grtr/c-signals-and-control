# test/CMakeLists.txt
idf_component_register(
    SRCS "test_mcu/test_ctrl_pid_mcu.c"
    PRIV_REQUIRES unity ctrl_pid
)