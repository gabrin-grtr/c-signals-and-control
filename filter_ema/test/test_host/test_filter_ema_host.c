/**
 * @file test_filter_ema_host.c
 * @brief Host unit tests for N-D framework-agnostic Exponential Moving Average filter.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "filter_ema.h"

static void test_invalid_parameters(void)
{
    filter_ema_handle_t filter = NULL;
    float mem_buf[FILTER_EMA_BUFFER_SIZE(3)];
    filter_ema_config_t config = {
        .dim = 3,
        .mode = FILTER_EMA_INIT_ALPHA,
        .alpha = 0.5f,
        .memory_buffer = mem_buf
    };

    assert(filter_ema_init(NULL, &filter) == FILTER_EMA_ERR_INVALID_ARG);
    assert(filter_ema_init(&config, NULL) == FILTER_EMA_ERR_INVALID_ARG);

    config.dim = 0;
    assert(filter_ema_init(&config, &filter) == FILTER_EMA_ERR_INVALID_ARG);
    config.dim = 3;

    config.alpha = 0.0f;
    assert(filter_ema_init(&config, &filter) == FILTER_EMA_ERR_INVALID_ARG);
    config.alpha = -0.1f;
    assert(filter_ema_init(&config, &filter) == FILTER_EMA_ERR_INVALID_ARG);
    config.alpha = 1.05f;
    assert(filter_ema_init(&config, &filter) == FILTER_EMA_ERR_INVALID_ARG);

    config.mode = FILTER_EMA_INIT_WINDOW;
    config.window_samples = 0;
    assert(filter_ema_init(&config, &filter) == FILTER_EMA_ERR_INVALID_ARG);

    printf("[PASS] test_invalid_parameters\n");
}

static void test_multidimensional_3d(void)
{
    filter_ema_handle_t filter = NULL;
    /* Test internal allocation with memory_buffer = NULL */
    filter_ema_config_t config = {
        .dim = 3,
        .mode = FILTER_EMA_INIT_WINDOW,
        .window_samples = 9, /* alpha = 2 / 10 = 0.2 */
        .memory_buffer = NULL
    };

    assert(filter_ema_init(&config, &filter) == FILTER_EMA_OK);
    assert(filter != NULL);

    float in[3]  = { 10.0f, 20.0f, 30.0f };
    float out[3] = { 0 };

    for (int step = 0; step < 50; ++step) {
        assert(filter_ema_process(filter, in, out) == FILTER_EMA_OK);
    }

    assert(fabsf(out[0] - 10.0f) < 1e-3f);
    assert(fabsf(out[1] - 20.0f) < 1e-3f);
    assert(fabsf(out[2] - 30.0f) < 1e-3f);

    assert(filter_ema_reset(filter) == FILTER_EMA_OK);
    float avgs[3];
    assert(filter_ema_get_average(filter, avgs) == FILTER_EMA_OK);
    assert(fabsf(avgs[0]) < 1e-6f);

    assert(filter_ema_deinit(filter) == FILTER_EMA_OK);

    printf("[PASS] test_multidimensional_3d\n");
}

static void test_multidimensional_distinct_parameters(void)
{
    filter_ema_handle_t filter = NULL;
    float mem_buf[FILTER_EMA_BUFFER_SIZE(3)];
    const float alphas[3] = { 0.1f, 0.4f, 0.8f };

    filter_ema_config_t config = {
        .dim = 3,
        .mode = FILTER_EMA_INIT_ALPHA,
        .alpha_array = alphas,
        .memory_buffer = mem_buf
    };

    assert(filter_ema_init(&config, &filter) == FILTER_EMA_OK);
    assert(filter != NULL);

    float in[3] = { 10.0f, 10.0f, 10.0f };
    float out[3] = { 0 };

    assert(filter_ema_process(filter, in, out) == FILTER_EMA_OK);
    assert(fabsf(out[0] - 1.0f) < 1e-5f);
    assert(fabsf(out[1] - 4.0f) < 1e-5f);
    assert(fabsf(out[2] - 8.0f) < 1e-5f);

    assert(filter_ema_deinit(filter) == FILTER_EMA_OK);

    printf("[PASS] test_multidimensional_distinct_parameters\n");
}

int main(void)
{
    printf("--- Running Host Tests for N-D filter_ema ---\n");
    test_invalid_parameters();
    test_multidimensional_3d();
    test_multidimensional_distinct_parameters();
    printf("--- All N-D filter_ema host tests passed successfully! ---\n");
    return 0;
}
