/**
 * @file test_filter_lpf_host.c
 * @brief Host unit tests for filter_lpf.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "filter_lpf.h"

static void test_invalid_parameters(void)
{
    filter_lpf_storage_t storage;
    filter_lpf_handle_t filter = NULL;
    csc_real_t mem_buf[FILTER_LPF_BUFFER_SIZE(3)];
    filter_lpf_config_t config = {
        .dim = 3,
        .mode = FILTER_LPF_INIT_DIRECT,
        .alpha = 0.2f,
        .memory_buffer = mem_buf
    };

    assert(filter_lpf_init(NULL, &config, &filter) == CSC_ERR_INVALID_ARG);
    assert(filter_lpf_init(&storage, NULL, &filter) == CSC_ERR_INVALID_ARG);
    assert(filter_lpf_init(&storage, &config, NULL) == CSC_ERR_INVALID_ARG);

    config.memory_buffer = NULL;
    assert(filter_lpf_init(&storage, &config, &filter) == CSC_ERR_INVALID_ARG);
    config.memory_buffer = mem_buf;

    config.dim = 0;
    assert(filter_lpf_init(&storage, &config, &filter) == CSC_ERR_INVALID_ARG);
    config.dim = 3;

    config.alpha = -0.1f;
    assert(filter_lpf_init(&storage, &config, &filter) == CSC_ERR_INVALID_ARG);
    config.alpha = 0.0f;
    assert(filter_lpf_init(&storage, &config, &filter) == CSC_ERR_INVALID_ARG);
    config.alpha = 1.1f;
    assert(filter_lpf_init(&storage, &config, &filter) == CSC_ERR_INVALID_ARG);

    printf("[PASS] test_invalid_parameters\n");
}

static void test_scalar_1d(void)
{
    filter_lpf_storage_t storage;
    filter_lpf_handle_t filter = NULL;
    csc_real_t mem_buf[FILTER_LPF_BUFFER_SIZE(1)];
    filter_lpf_config_t config = FILTER_LPF_CONFIG_DEFAULT(1, 0.1f, mem_buf);

    assert(filter_lpf_init(&storage, &config, &filter) == CSC_OK);
    assert(filter != NULL);

    csc_real_t out = 0.0f;
    for (int i = 0; i < 100; ++i) {
        assert(filter_lpf_process_scalar(filter, 1.0f, &out) == CSC_OK);
    }
    assert(fabsf((float)out - 1.0f) < 1e-4f);

    /* Reject non-finite input without corrupting filter state. */
    assert(filter_lpf_process_scalar(filter, (csc_real_t)NAN, &out) == CSC_ERR_NON_FINITE);
    csc_fault_flags_t flags = CSC_FAULT_NONE;
    assert(filter_lpf_get_fault_flags(filter, &flags) == CSC_OK);
    assert((flags & CSC_FAULT_NON_FINITE_INPUT) != 0u);
    assert(filter_lpf_get_output(filter, &out) == CSC_OK);
    assert(fabsf((float)out - 1.0f) < 1e-4f);

    assert(filter_lpf_deinit(filter) == CSC_OK);
    printf("[PASS] test_scalar_1d\n");
}

static void test_multidimensional_8d(void)
{
    filter_lpf_storage_t storage;
    filter_lpf_handle_t filter = NULL;
    csc_real_t mem_buf[FILTER_LPF_BUFFER_SIZE(8)];
    filter_lpf_config_t config = FILTER_LPF_CONFIG_DEFAULT(8, 0.25f, mem_buf);

    assert(filter_lpf_init(&storage, &config, &filter) == CSC_OK);
    assert(filter != NULL);

    csc_real_t in[8]  = { 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f, 8.0f };
    csc_real_t out[8] = { 0 };

    for (int step = 0; step < 50; ++step) {
        assert(filter_lpf_process(filter, in, out) == CSC_OK);
    }

    for (int ch = 0; ch < 8; ++ch) {
        assert(fabsf((float)(out[ch] - in[ch])) < 1e-3f);
    }

    assert(filter_lpf_reset(filter) == CSC_OK);
    csc_real_t current[8];
    assert(filter_lpf_get_output(filter, current) == CSC_OK);
    for (int ch = 0; ch < 8; ++ch) {
        assert(fabsf((float)current[ch]) < 1e-6f);
    }

    assert(filter_lpf_deinit(filter) == CSC_OK);
    printf("[PASS] test_multidimensional_8d\n");
}

static void test_multidimensional_distinct_parameters(void)
{
    filter_lpf_storage_t storage;
    filter_lpf_handle_t filter = NULL;
    csc_real_t mem_buf[FILTER_LPF_BUFFER_SIZE(3)];
    const csc_real_t alphas[3] = { 0.1f, 0.5f, 0.9f };

    filter_lpf_config_t config = {
        .dim = 3,
        .mode = FILTER_LPF_INIT_DIRECT,
        .alpha_array = alphas,
        .memory_buffer = mem_buf
    };

    assert(filter_lpf_init(&storage, &config, &filter) == CSC_OK);
    assert(filter != NULL);

    csc_real_t in[3] = { 10.0f, 10.0f, 10.0f };
    csc_real_t out[3] = { 0 };

    assert(filter_lpf_process(filter, in, out) == CSC_OK);
    assert(fabsf((float)out[0] - 1.0f) < 1e-5f);
    assert(fabsf((float)out[1] - 5.0f) < 1e-5f);
    assert(fabsf((float)out[2] - 9.0f) < 1e-5f);

    assert(filter_lpf_deinit(filter) == CSC_OK);
    printf("[PASS] test_multidimensional_distinct_parameters\n");
}

#if CSC_ENABLE_DYNAMIC_ALLOC
static void test_optional_dynamic_create(void)
{
    filter_lpf_handle_t filter = NULL;
    filter_lpf_config_t config = FILTER_LPF_CONFIG_CUTOFF(2, 10.0f, 0.01f, NULL);

    assert(filter_lpf_create(&config, &filter) == CSC_OK);
    csc_real_t in[2] = { 1.0f, 2.0f };
    csc_real_t out[2] = { 0 };
    assert(filter_lpf_process(filter, in, out) == CSC_OK);
    assert(out[0] > 0.0f && out[1] > out[0]);
    assert(filter_lpf_destroy(filter) == CSC_OK);
    printf("[PASS] test_optional_dynamic_create\n");
}
#endif

int main(void)
{
    printf("--- Running Host Tests for N-D filter_lpf ---\n");
    test_invalid_parameters();
    test_scalar_1d();
    test_multidimensional_8d();
    test_multidimensional_distinct_parameters();
#if CSC_ENABLE_DYNAMIC_ALLOC
    test_optional_dynamic_create();
#endif
    printf("--- All N-D filter_lpf host tests passed successfully! ---\n");
    return 0;
}
