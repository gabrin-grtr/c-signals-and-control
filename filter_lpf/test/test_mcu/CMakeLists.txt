# test/test_mcu/CMakeLists.txt
idf_component_register(
    SRCS "test_filter_lpf_mcu.c"
    PRIV_REQUIRES unity filter_lpf
)

