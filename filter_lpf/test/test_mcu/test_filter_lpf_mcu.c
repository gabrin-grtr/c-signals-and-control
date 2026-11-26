/**
 * @file test_filter_lpf_mcu.c
 * @brief ESP-IDF Unity-compliant test for N-D low-pass filter.
 */

#include "unity.h"
#include "filter_lpf.h"

TEST_CASE("filter_lpf N-D initialization and process", "[dsp][lpf]")
{
    filter_lpf_handle_t filter = NULL;
    float mem_buf[FILTER_LPF_BUFFER_SIZE(3)];
    filter_lpf_config_t config = {
        .dim = 3,
        .mode = FILTER_LPF_INIT_DIRECT,
        .alpha = 0.25f,
        .memory_buffer = mem_buf
    };

    TEST_ASSERT_EQUAL(FILTER_LPF_OK, filter_lpf_init(&config, &filter));

    float in[3] = { 10.0f, 20.0f, 30.0f };
    float out[3] = { 0 };
    TEST_ASSERT_EQUAL(FILTER_LPF_OK, filter_lpf_process(filter, in, out));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.5f, out[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 5.0f, out[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 7.5f, out[2]);

    TEST_ASSERT_EQUAL(FILTER_LPF_OK, filter_lpf_reset(filter));
    TEST_ASSERT_EQUAL(FILTER_LPF_OK, filter_lpf_get_output(filter, out));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, out[0]);

    TEST_ASSERT_EQUAL(FILTER_LPF_OK, filter_lpf_deinit(filter));
}
