/**
 * @file test_filter_abg_mcu.c
 * @brief MCU unit tests for filter_abg (Unity).
 */

#include "unity.h"
#include "filter_abg.h"

TEST_CASE("filter_abg N-D initialization and process", "[dsp][abg]")
{
    filter_abg_storage_t storage;
    filter_abg_handle_t filter = NULL;
    csc_real_t mem_buf[FILTER_ABG_BUFFER_SIZE(2)];
    filter_abg_config_t config = FILTER_ABG_CONFIG_DEFAULT(2, 0.01f, 0.5f, 0.2f, 0.05f, mem_buf);

    TEST_ASSERT_EQUAL(CSC_OK, filter_abg_init(&storage, &config, &filter));

    csc_real_t init_p[2] = { 10.0f, -5.0f };
    csc_real_t init_v[2] = { 1.0f, 2.0f };
    csc_real_t init_a[2] = { 0.1f, 0.2f };
    TEST_ASSERT_EQUAL(CSC_OK, filter_abg_set_state(filter, init_p, init_v, init_a));

    csc_real_t p[2], v[2], a[2];
    filter_abg_output_t out = {
        .position = p,
        .velocity = v,
        .acceleration = a
    };
    TEST_ASSERT_EQUAL(CSC_OK, filter_abg_get_state(filter, &out));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f, p[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -5.0f, p[1]);

    TEST_ASSERT_EQUAL(CSC_OK, filter_abg_reset(filter));
    TEST_ASSERT_EQUAL(CSC_OK, filter_abg_get_state(filter, &out));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, p[0]);

    TEST_ASSERT_EQUAL(CSC_OK, filter_abg_deinit(filter));
}
