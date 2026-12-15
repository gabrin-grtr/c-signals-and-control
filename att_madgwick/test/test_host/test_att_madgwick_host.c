/**
 * @file test_att_madgwick_host.c
 * @brief Host unit tests for att_madgwick.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "att_madgwick.h"

static void test_invalid_arguments(void)
{
    att_madgwick_storage_t storage;
    att_madgwick_handle_t handle = NULL;
    att_madgwick_config_t config = ATT_MADGWICK_CONFIG_DEFAULT(0.01f);

    assert(att_madgwick_init(NULL, &config, &handle) == CSC_ERR_INVALID_ARG);
    assert(att_madgwick_init(&storage, NULL, &handle) == CSC_ERR_INVALID_ARG);
    assert(att_madgwick_init(&storage, &config, NULL) == CSC_ERR_INVALID_ARG);

    config.sample_period_s = 0.0f;
    assert(att_madgwick_init(&storage, &config, &handle) == CSC_ERR_INVALID_ARG);
    config.sample_period_s = 0.01f;

    config.beta = -0.1f;
    assert(att_madgwick_init(&storage, &config, &handle) == CSC_ERR_INVALID_ARG);

    printf("[PASS] test_invalid_arguments\n");
}

static void test_axis_remapping(void)
{
    att_madgwick_axis_remap_t remap = {
        .x_axis = { .source_axis = ATT_MADGWICK_AXIS_Y, .sign = 1 },
        .y_axis = { .source_axis = ATT_MADGWICK_AXIS_X, .sign = -1 },
        .z_axis = { .source_axis = ATT_MADGWICK_AXIS_Z, .sign = 1 }
    };

    const float in[3] = { 1.0f, 2.0f, 3.0f };
    float out[3] = { 0 };

    assert(att_madgwick_remap_vector(&remap, in, out) == CSC_OK);
    assert(fabsf(out[0] - 2.0f) < 1e-6f);
    assert(fabsf(out[1] - (-1.0f)) < 1e-6f);
    assert(fabsf(out[2] - 3.0f) < 1e-6f);

    printf("[PASS] test_axis_remapping\n");
}

static void test_static_leveling_and_defaults(void)
{
    att_madgwick_storage_t storage;
    att_madgwick_handle_t handle = NULL;
    /* Zero-initialized beta and remap default to 0.1 and identity (+X, +Y, +Z). */
    att_madgwick_config_t config = ATT_MADGWICK_CONFIG_DEFAULT(0.01f);

    assert(att_madgwick_init(&storage, &config, &handle) == CSC_OK);
    assert(handle != NULL);

    for (int i = 0; i < 200; ++i) {
        assert(att_madgwick_update_6dof(handle, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f) == CSC_OK);
    }

    att_madgwick_euler_t euler;
    assert(att_madgwick_get_euler_deg(handle, &euler) == CSC_OK);
    assert(fabsf(euler.roll) < 1.0f);
    assert(fabsf(euler.pitch) < 1.0f);

    /* Reject non-finite sensor sample without corrupting quaternion state. */
    assert(att_madgwick_update_6dof(handle, NAN, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f) == CSC_ERR_NON_FINITE);
    csc_fault_flags_t flags = CSC_FAULT_NONE;
    assert(att_madgwick_get_fault_flags(handle, &flags) == CSC_OK);
    assert((flags & CSC_FAULT_NON_FINITE_INPUT) != 0u);

    assert(att_madgwick_deinit(handle) == CSC_OK);
    printf("[PASS] test_static_leveling_and_defaults (roll=%.2f deg, pitch=%.2f deg)\n",
           euler.roll, euler.pitch);
}

#if CSC_ENABLE_DYNAMIC_ALLOC
static void test_optional_dynamic_create(void)
{
    att_madgwick_handle_t handle = NULL;
    att_madgwick_config_t config = ATT_MADGWICK_CONFIG_DEFAULT(0.01f);

    assert(att_madgwick_create(&config, &handle) == CSC_OK);
    assert(att_madgwick_update_6dof(handle, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f) == CSC_OK);
    assert(att_madgwick_destroy(handle) == CSC_OK);
    printf("[PASS] test_optional_dynamic_create\n");
}
#endif

int main(void)
{
    printf("--- Running Host Tests for att_madgwick ---\n");
    test_invalid_arguments();
    test_axis_remapping();
    test_static_leveling_and_defaults();
#if CSC_ENABLE_DYNAMIC_ALLOC
    test_optional_dynamic_create();
#endif
    printf("--- All att_madgwick host tests passed successfully! ---\n");
    return 0;
}
