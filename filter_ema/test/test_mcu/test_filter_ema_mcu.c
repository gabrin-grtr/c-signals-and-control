/**
 * @file test_filter_ema_mcu.c
 * @brief ESP-IDF Unity-compliant test for N-D Exponential Moving Average filter.
 */

#include "unity.h"
#include "filter_ema.h"

TEST_CASE("filter_ema N-D initialization and process", "[dsp][ema]")
{
    filter_ema_handle_t filter = NULL;
    float mem_buf[FILTER_EMA_BUFFER_SIZE(2)];
    filter_ema_config_t config = {
        .dim = 2,
        .mode = FILTER_EMA_INIT_ALPHA,
        .alpha = 0.5f,
        .memory_buffer = mem_buf
    };

    TEST_ASSERT_EQUAL(FILTER_EMA_OK, filter_ema_init(&config, &filter));

    float in[2] = { 10.0f, 20.0f };
    float out[2] = { 0 };
    TEST_ASSERT_EQUAL(FILTER_EMA_OK, filter_ema_process(filter, in, out));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 5.0f, out[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f, out[1]);

    TEST_ASSERT_EQUAL(FILTER_EMA_OK, filter_ema_reset(filter));
    TEST_ASSERT_EQUAL(FILTER_EMA_OK, filter_ema_get_average(filter, out));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, out[0]);

    TEST_ASSERT_EQUAL(FILTER_EMA_OK, filter_ema_deinit(filter));
}
