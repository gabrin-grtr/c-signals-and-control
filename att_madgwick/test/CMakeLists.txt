# test/CMakeLists.txt
idf_component_register(
    SRCS "test_mcu/test_att_madgwick_mcu.c"
    PRIV_REQUIRES unity att_madgwick
)