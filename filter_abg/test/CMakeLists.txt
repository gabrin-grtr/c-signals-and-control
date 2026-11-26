# test/CMakeLists.txt
idf_component_register(
    SRCS "test_mcu/test_filter_abg_mcu.c"
    PRIV_REQUIRES unity filter_abg
)