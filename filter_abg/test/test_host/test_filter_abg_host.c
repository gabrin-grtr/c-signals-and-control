/**
 * @file test_filter_abg_host.c
 * @brief Host unit tests for N-D framework-agnostic Alpha-Beta-Gamma filter.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "filter_abg.h"

static void test_invalid_arguments(void)
{
    filter_abg_handle_t filter = NULL;
    float mem_buf[FILTER_ABG_BUFFER_SIZE(3)];
    filter_abg_config_t config = {
        .dim = 3,
        .mode = FILTER_ABG_INIT_DIRECT,
        .sample_period_s = 0.01f,
        .direct = { .alpha = 0.5f, .beta = 0.2f, .gamma = 0.05f },
        .memory_buffer = mem_buf
    };

    assert(filter_abg_init(NULL, &filter) == FILTER_ABG_ERR_INVALID_ARG);
    assert(filter_abg_init(&config, NULL) == FILTER_ABG_ERR_INVALID_ARG);

    config.dim = 0;
    assert(filter_abg_init(&config, &filter) == FILTER_ABG_ERR_INVALID_ARG);
    config.dim = 3;

    config.sample_period_s = 0.0f;
    assert(filter_abg_init(&config, &filter) == FILTER_ABG_ERR_INVALID_ARG);
    config.sample_period_s = 0.01f;

    config.direct.alpha = 1.2f;
    assert(filter_abg_init(&config, &filter) == FILTER_ABG_ERR_INVALID_ARG);
    config.direct.alpha = 0.5f;

    printf("[PASS] test_invalid_arguments\n");
}

static void test_multidimensional_3d_tracking(void)
{
    filter_abg_handle_t filter = NULL;
    const float dt = 0.01f;
    /* Test internal allocation by setting memory_buffer = NULL */
    filter_abg_config_t config = {
        .dim = 3,
        .mode = FILTER_ABG_INIT_DIRECT,
        .sample_period_s = dt,
        .direct = {
            .alpha = 0.5f,
            .beta = 0.25f,
            .gamma = 0.05f
        },
        .memory_buffer = NULL
    };

    assert(filter_abg_init(&config, &filter) == FILTER_ABG_OK);
    assert(filter != NULL);

    /* Track 3 independent kinematic axes:
     * Axis 0 (X): a = 1.0 m/s^2
     * Axis 1 (Y): a = 2.0 m/s^2
     * Axis 2 (Z): a = -0.5 m/s^2
     */
    const float true_acc[3] = { 1.0f, 2.0f, -0.5f };
    float pos[3], vel[3], acc[3];
    filter_abg_output_t out = {
        .position = pos,
        .velocity = vel,
        .acceleration = acc
    };

    for (int i = 0; i < 500; ++i) {
        float t = (float)i * dt;
        float raw_p[3] = {
            0.5f * true_acc[0] * t * t,
            0.5f * true_acc[1] * t * t,
            0.5f * true_acc[2] * t * t
        };

        assert(filter_abg_process(filter, raw_p, &out) == FILTER_ABG_OK);
    }

    /* Verify all 3 axes converged */
    for (int ax = 0; ax < 3; ++ax) {
        assert(fabsf(acc[ax] - true_acc[ax]) < 0.2f);
    }

    assert(filter_abg_deinit(filter) == FILTER_ABG_OK);

    printf("[PASS] test_multidimensional_3d_tracking (acc_x=%.3f, acc_y=%.3f, acc_z=%.3f)\n",
           acc[0], acc[1], acc[2]);
}

static void test_multidimensional_distinct_parameters(void)
{
    filter_abg_handle_t filter = NULL;
    float mem_buf[FILTER_ABG_BUFFER_SIZE(3)];
    const float dt = 0.01f;

    const float alphas[3] = { 0.4f, 0.5f, 0.6f };
    const float betas[3]  = { 0.1f, 0.2f, 0.3f };
    const float gammas[3] = { 0.02f, 0.04f, 0.06f };

    filter_abg_config_t config = {
        .dim = 3,
        .mode = FILTER_ABG_INIT_DIRECT,
        .sample_period_s = dt,
        .direct = {
            .alpha_array = alphas,
            .beta_array = betas,
            .gamma_array = gammas
        },
        .memory_buffer = mem_buf
    };

    assert(filter_abg_init(&config, &filter) == FILTER_ABG_OK);
    assert(filter != NULL);

    float retrieved_a[3], retrieved_b[3], retrieved_g[3];
    assert(filter_abg_get_coefficients(filter, retrieved_a, retrieved_b, retrieved_g) == FILTER_ABG_OK);

    for (int i = 0; i < 3; ++i) {
        assert(fabsf(retrieved_a[i] - alphas[i]) < 1e-6f);
        assert(fabsf(retrieved_b[i] - betas[i]) < 1e-6f);
        assert(fabsf(retrieved_g[i] - gammas[i]) < 1e-6f);
    }

    assert(filter_abg_deinit(filter) == FILTER_ABG_OK);

    printf("[PASS] test_multidimensional_distinct_parameters\n");
}

static void test_scalar_tracking(void)
{
    filter_abg_handle_t filter = NULL;
    const float dt = 0.01f;
    filter_abg_config_t config = {
        .dim = 1,
        .mode = FILTER_ABG_INIT_DIRECT,
        .sample_period_s = dt,
        .direct = {
            .alpha = 0.5f,
            .beta = 0.25f,
            .gamma = 0.05f
        },
        .memory_buffer = NULL
    };

    assert(filter_abg_init(&config, &filter) == FILTER_ABG_OK);
    assert(filter != NULL);

    assert(filter_abg_set_state_scalar(filter, 5.0f, 1.0f, 0.5f) == FILTER_ABG_OK);
    filter_abg_output_scalar_t out_scalar = {0};
    assert(filter_abg_get_state_scalar(filter, &out_scalar) == FILTER_ABG_OK);
    assert(fabsf(out_scalar.position - 5.0f) < 1e-5f);
    assert(fabsf(out_scalar.velocity - 1.0f) < 1e-5f);
    assert(fabsf(out_scalar.acceleration - 0.5f) < 1e-5f);

    assert(filter_abg_reset(filter) == FILTER_ABG_OK);

    const float true_acc = 1.5f;
    for (int i = 0; i < 500; ++i) {
        float t = (float)i * dt;
        float raw_p = 0.5f * true_acc * t * t;
        assert(filter_abg_process_scalar(filter, raw_p, &out_scalar) == FILTER_ABG_OK);
    }

    assert(fabsf(out_scalar.acceleration - true_acc) < 0.2f);
    assert(filter_abg_deinit(filter) == FILTER_ABG_OK);
    printf("[PASS] test_scalar_tracking (acc=%.3f)\n", out_scalar.acceleration);
}

static void test_partial_nullable_outputs(void)
{
    filter_abg_handle_t filter = NULL;
    const float dt = 0.01f;
    filter_abg_config_t config = {
        .dim = 2,
        .mode = FILTER_ABG_INIT_DIRECT,
        .sample_period_s = dt,
        .direct = { .alpha = 0.5f, .beta = 0.2f, .gamma = 0.05f },
        .memory_buffer = NULL
    };

    assert(filter_abg_init(&config, &filter) == FILTER_ABG_OK);

    float pos[2];
    filter_abg_output_t out_pos_only = {
        .position = pos,
        .velocity = NULL,
        .acceleration = NULL
    };

    float raw[2] = { 10.0f, 20.0f };
    assert(filter_abg_process(filter, raw, &out_pos_only) == FILTER_ABG_OK);
    assert(fabsf(pos[0] - 5.0f) < 1e-3f);

    /* Null out_state entirely should also succeed (filter internal state still updates) */
    assert(filter_abg_process(filter, raw, NULL) == FILTER_ABG_OK);

    assert(filter_abg_deinit(filter) == FILTER_ABG_OK);
    printf("[PASS] test_partial_nullable_outputs\n");
}

int main(void)
{
    printf("--- Running Host Tests for N-D filter_abg ---\n");
    test_invalid_arguments();
    test_multidimensional_3d_tracking();
    test_multidimensional_distinct_parameters();
    test_scalar_tracking();
    test_partial_nullable_outputs();
    printf("--- All N-D filter_abg host tests passed successfully! ---\n");
    return 0;
}
