/**
 * @file test_filter_ema_host.c
 * @brief Host unit tests for filter_ema.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "filter_ema.h"

static void test_invalid_parameters(void)
{
    filter_ema_storage_t storage;
    filter_ema_handle_t filter = NULL;
    csc_real_t mem_buf[FILTER_EMA_BUFFER_SIZE(3)];
    filter_ema_config_t config = {
        .dim = 3,
        .mode = FILTER_EMA_INIT_ALPHA,
        .alpha = 0.5f,
        .memory_buffer = mem_buf
    };

    assert(filter_ema_init(NULL, &config, &filter) == CSC_ERR_INVALID_ARG);
    assert(filter_ema_init(&storage, NULL, &filter) == CSC_ERR_INVALID_ARG);
    assert(filter_ema_init(&storage, &config, NULL) == CSC_ERR_INVALID_ARG);

    config.memory_buffer = NULL;
    assert(filter_ema_init(&storage, &config, &filter) == CSC_ERR_INVALID_ARG);
    config.memory_buffer = mem_buf;

    config.dim = 0;
    assert(filter_ema_init(&storage, &config, &filter) == CSC_ERR_INVALID_ARG);
    config.dim = 3;

    config.alpha = 0.0f;
    assert(filter_ema_init(&storage, &config, &filter) == CSC_ERR_INVALID_ARG);
    config.alpha = -0.1f;
    assert(filter_ema_init(&storage, &config, &filter) == CSC_ERR_INVALID_ARG);
    config.alpha = 1.05f;
    assert(filter_ema_init(&storage, &config, &filter) == CSC_ERR_INVALID_ARG);

    config.mode = FILTER_EMA_INIT_WINDOW;
    config.window_samples = 0;
    assert(filter_ema_init(&storage, &config, &filter) == CSC_ERR_INVALID_ARG);

    printf("[PASS] test_invalid_parameters\n");
}

static void test_multidimensional_3d(void)
{
    filter_ema_storage_t storage;
    filter_ema_handle_t filter = NULL;
    csc_real_t mem_buf[FILTER_EMA_BUFFER_SIZE(3)];
    filter_ema_config_t config = FILTER_EMA_CONFIG_WINDOW(3, 9, mem_buf); /* alpha = 2 / 10 = 0.2 */

    assert(filter_ema_init(&storage, &config, &filter) == CSC_OK);
    assert(filter != NULL);

    csc_real_t in[3]  = { 10.0f, 20.0f, 30.0f };
    csc_real_t out[3] = { 0 };

    for (int step = 0; step < 50; ++step) {
        assert(filter_ema_process(filter, in, out) == CSC_OK);
    }

    assert(fabsf((float)out[0] - 10.0f) < 1e-3f);
    assert(fabsf((float)out[1] - 20.0f) < 1e-3f);
    assert(fabsf((float)out[2] - 30.0f) < 1e-3f);

    /* Reject non-finite sample without corrupting state. */
    csc_real_t bad[3] = { 1.0f, (csc_real_t)NAN, 3.0f };
    assert(filter_ema_process(filter, bad, out) == CSC_ERR_NON_FINITE);
    csc_fault_flags_t flags = CSC_FAULT_NONE;
    assert(filter_ema_get_fault_flags(filter, &flags) == CSC_OK);
    assert((flags & CSC_FAULT_NON_FINITE_INPUT) != 0u);

    assert(filter_ema_reset(filter) == CSC_OK);
    csc_real_t avgs[3];
    assert(filter_ema_get_average(filter, avgs) == CSC_OK);
    assert(fabsf((float)avgs[0]) < 1e-6f);

    assert(filter_ema_deinit(filter) == CSC_OK);
    printf("[PASS] test_multidimensional_3d\n");
}

static void test_multidimensional_distinct_parameters(void)
{
    filter_ema_storage_t storage;
    filter_ema_handle_t filter = NULL;
    csc_real_t mem_buf[FILTER_EMA_BUFFER_SIZE(3)];
    const csc_real_t alphas[3] = { 0.1f, 0.4f, 0.8f };

    filter_ema_config_t config = {
        .dim = 3,
        .mode = FILTER_EMA_INIT_ALPHA,
        .alpha_array = alphas,
        .memory_buffer = mem_buf
    };

    assert(filter_ema_init(&storage, &config, &filter) == CSC_OK);
    assert(filter != NULL);

    csc_real_t in[3] = { 10.0f, 10.0f, 10.0f };
    csc_real_t out[3] = { 0 };

    assert(filter_ema_process(filter, in, out) == CSC_OK);
    assert(fabsf((float)out[0] - 1.0f) < 1e-5f);
    assert(fabsf((float)out[1] - 4.0f) < 1e-5f);
    assert(fabsf((float)out[2] - 8.0f) < 1e-5f);

    assert(filter_ema_deinit(filter) == CSC_OK);
    printf("[PASS] test_multidimensional_distinct_parameters\n");
}

#if CSC_ENABLE_DYNAMIC_ALLOC
static void test_optional_dynamic_create(void)
{
    filter_ema_handle_t filter = NULL;
    filter_ema_config_t config = FILTER_EMA_CONFIG_DEFAULT(1, 0.25f, NULL);

    assert(filter_ema_create(&config, &filter) == CSC_OK);
    csc_real_t y = 0.0f;
    assert(filter_ema_process_scalar(filter, 4.0f, &y) == CSC_OK);
    assert(fabsf((float)y - 1.0f) < 1e-5f);
    assert(filter_ema_destroy(filter) == CSC_OK);
    printf("[PASS] test_optional_dynamic_create\n");
}
#endif

int main(void)
{
    printf("--- Running Host Tests for N-D filter_ema ---\n");
    test_invalid_parameters();
    test_multidimensional_3d();
    test_multidimensional_distinct_parameters();
#if CSC_ENABLE_DYNAMIC_ALLOC
    test_optional_dynamic_create();
#endif
    printf("--- All N-D filter_ema host tests passed successfully! ---\n");
    return 0;
}
