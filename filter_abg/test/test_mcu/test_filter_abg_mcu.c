/**
 * @file test_filter_abg_mcu.c
 * @brief ESP-IDF Unity-compliant test for N-D Alpha-Beta-Gamma filter.
 */

#include "unity.h"
#include "filter_abg.h"

TEST_CASE("filter_abg N-D initialization and process", "[dsp][abg]")
{
    filter_abg_handle_t filter = NULL;
    float mem_buf[FILTER_ABG_BUFFER_SIZE(2)]; /* 2D */
    filter_abg_config_t config = {
        .dim = 2,
        .mode = FILTER_ABG_INIT_DIRECT,
        .sample_period_s = 0.01f,
        .direct = { .alpha = 0.5f, .beta = 0.2f, .gamma = 0.05f },
        .memory_buffer = mem_buf
    };

    TEST_ASSERT_EQUAL(FILTER_ABG_OK, filter_abg_init(&config, &filter));

    float init_p[2] = { 10.0f, -5.0f };
    float init_v[2] = { 1.0f, 2.0f };
    float init_a[2] = { 0.1f, 0.2f };
    TEST_ASSERT_EQUAL(FILTER_ABG_OK, filter_abg_set_state(filter, init_p, init_v, init_a));

    float p[2], v[2], a[2];
    filter_abg_output_t out = {
        .position = p,
        .velocity = v,
        .acceleration = a
    };
    TEST_ASSERT_EQUAL(FILTER_ABG_OK, filter_abg_get_state(filter, &out));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f, p[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -5.0f, p[1]);

    TEST_ASSERT_EQUAL(FILTER_ABG_OK, filter_abg_reset(filter));
    TEST_ASSERT_EQUAL(FILTER_ABG_OK, filter_abg_get_state(filter, &out));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, p[0]);

    TEST_ASSERT_EQUAL(FILTER_ABG_OK, filter_abg_deinit(filter));
}
