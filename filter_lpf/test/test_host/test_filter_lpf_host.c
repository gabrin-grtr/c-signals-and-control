/**
 * @file test_filter_lpf_host.c
 * @brief Host unit tests for N-D framework-agnostic low-pass filter.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "filter_lpf.h"

static void test_invalid_parameters(void)
{
    filter_lpf_handle_t filter = NULL;
    float mem_buf[FILTER_LPF_BUFFER_SIZE(3)];
    filter_lpf_config_t config = {
        .dim = 3,
        .mode = FILTER_LPF_INIT_DIRECT,
        .alpha = 0.2f,
        .memory_buffer = mem_buf
    };

    assert(filter_lpf_init(NULL, &filter) == FILTER_LPF_ERR_INVALID_ARG);
    assert(filter_lpf_init(&config, NULL) == FILTER_LPF_ERR_INVALID_ARG);

    config.dim = 0;
    assert(filter_lpf_init(&config, &filter) == FILTER_LPF_ERR_INVALID_ARG);
    config.dim = 3;

    config.alpha = -0.1f;
    assert(filter_lpf_init(&config, &filter) == FILTER_LPF_ERR_INVALID_ARG);
    config.alpha = 0.0f;
    assert(filter_lpf_init(&config, &filter) == FILTER_LPF_ERR_INVALID_ARG);
    config.alpha = 1.1f;
    assert(filter_lpf_init(&config, &filter) == FILTER_LPF_ERR_INVALID_ARG);

    printf("[PASS] test_invalid_parameters\n");
}

static void test_scalar_1d(void)
{
    filter_lpf_handle_t filter = NULL;
    float mem_buf[FILTER_LPF_BUFFER_SIZE(1)];
    filter_lpf_config_t config = {
        .dim = 1,
        .mode = FILTER_LPF_INIT_DIRECT,
        .alpha = 0.1f,
        .memory_buffer = mem_buf
    };

    assert(filter_lpf_init(&config, &filter) == FILTER_LPF_OK);
    assert(filter != NULL);

    float out = 0.0f;
    for (int i = 0; i < 100; ++i) {
        assert(filter_lpf_process_scalar(filter, 1.0f, &out) == FILTER_LPF_OK);
    }
    assert(fabsf(out - 1.0f) < 1e-4f);

    assert(filter_lpf_deinit(filter) == FILTER_LPF_OK);

    printf("[PASS] test_scalar_1d\n");
}

static void test_multidimensional_8d(void)
{
    filter_lpf_handle_t filter = NULL;
    /* Test internal allocation by setting memory_buffer = NULL */
    filter_lpf_config_t config = {
        .dim = 8,
        .mode = FILTER_LPF_INIT_DIRECT,
        .alpha = 0.25f,
        .memory_buffer = NULL
    };

    assert(filter_lpf_init(&config, &filter) == FILTER_LPF_OK);
    assert(filter != NULL);

    /* Step response on an 8-channel array with distinct values */
    float in[8]  = { 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f, 8.0f };
    float out[8] = { 0 };

    for (int step = 0; step < 50; ++step) {
        assert(filter_lpf_process(filter, in, out) == FILTER_LPF_OK);
    }

    for (int ch = 0; ch < 8; ++ch) {
        assert(fabsf(out[ch] - in[ch]) < 1e-3f);
    }

    /* Test reset */
    assert(filter_lpf_reset(filter) == FILTER_LPF_OK);
    float current[8];
    assert(filter_lpf_get_output(filter, current) == FILTER_LPF_OK);
    for (int ch = 0; ch < 8; ++ch) {
        assert(fabsf(current[ch]) < 1e-6f);
    }

    assert(filter_lpf_deinit(filter) == FILTER_LPF_OK);

    printf("[PASS] test_multidimensional_8d\n");
}

static void test_multidimensional_distinct_parameters(void)
{
    filter_lpf_handle_t filter = NULL;
    float mem_buf[FILTER_LPF_BUFFER_SIZE(3)];
    const float alphas[3] = { 0.1f, 0.5f, 0.9f };

    filter_lpf_config_t config = {
        .dim = 3,
        .mode = FILTER_LPF_INIT_DIRECT,
        .alpha_array = alphas,
        .memory_buffer = mem_buf
    };

    assert(filter_lpf_init(&config, &filter) == FILTER_LPF_OK);
    assert(filter != NULL);

    float in[3] = { 10.0f, 10.0f, 10.0f };
    float out[3] = { 0 };

    assert(filter_lpf_process(filter, in, out) == FILTER_LPF_OK);
    assert(fabsf(out[0] - 1.0f) < 1e-5f);
    assert(fabsf(out[1] - 5.0f) < 1e-5f);
    assert(fabsf(out[2] - 9.0f) < 1e-5f);

    assert(filter_lpf_deinit(filter) == FILTER_LPF_OK);

    printf("[PASS] test_multidimensional_distinct_parameters\n");
}

int main(void)
{
    printf("--- Running Host Tests for N-D filter_lpf ---\n");
    test_invalid_parameters();
    test_scalar_1d();
    test_multidimensional_8d();
    test_multidimensional_distinct_parameters();
    printf("--- All N-D filter_lpf host tests passed successfully! ---\n");
    return 0;
}
