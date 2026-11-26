# test/test_mcu/CMakeLists.txt
idf_component_register(
    SRCS "test_att_madgwick_mcu.c"
    PRIV_REQUIRES unity att_madgwick
)

