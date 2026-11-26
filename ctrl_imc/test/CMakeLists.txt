# test/CMakeLists.txt
idf_component_register(
    SRCS "test_mcu/test_ctrl_imc_mcu.c"
    PRIV_REQUIRES unity ctrl_imc
)