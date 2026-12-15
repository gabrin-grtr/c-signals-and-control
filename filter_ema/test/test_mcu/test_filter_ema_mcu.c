/**
 * @file test_filter_ema_mcu.c
 * @brief MCU unit tests for filter_ema (Unity).
 */

#include "unity.h"
#include "filter_ema.h"

TEST_CASE("filter_ema N-D initialization and process", "[dsp][ema]")
{
    filter_ema_storage_t storage;
    filter_ema_handle_t filter = NULL;
    csc_real_t mem_buf[FILTER_EMA_BUFFER_SIZE(3)];
    filter_ema_config_t config = FILTER_EMA_CONFIG_DEFAULT(3, 0.2f, mem_buf);

    TEST_ASSERT_EQUAL(CSC_OK, filter_ema_init(&storage, &config, &filter));

    csc_real_t in[3] = { 10.0f, 20.0f, 30.0f };
    csc_real_t out[3] = { 0 };
    TEST_ASSERT_EQUAL(CSC_OK, filter_ema_process(filter, in, out));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.0f, out[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 4.0f, out[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 6.0f, out[2]);

    TEST_ASSERT_EQUAL(CSC_OK, filter_ema_reset(filter));
    TEST_ASSERT_EQUAL(CSC_OK, filter_ema_get_average(filter, out));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, out[0]);

    TEST_ASSERT_EQUAL(CSC_OK, filter_ema_deinit(filter));
}
