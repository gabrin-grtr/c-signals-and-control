/**
 * @file test_ctrl_imc_host.c
 * @brief Host unit tests for ctrl_imc.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "ctrl_imc.h"
#include "../../src/ctrl_imc_priv.h"

static void test_invalid_arguments(void)
{
    ctrl_imc_storage_t storage;
    ctrl_imc_handle_t imc = NULL;
    csc_real_t mem_buf[CTRL_IMC_BUFFER_SIZE(2)];
    ctrl_imc_config_t config = {
        .dim = 2,
        .sample_period_s = 0.01f,
        .plant_gain = 1.0f,
        .plant_time_constant_s = 0.5f,
        .control_time_constant_s = 0.2f,
        .out_min = -10.0f,
        .out_max = 10.0f,
        .memory_buffer = mem_buf
    };

    assert(ctrl_imc_init(NULL, &config, &imc) == CSC_ERR_INVALID_ARG);
    assert(ctrl_imc_init(&storage, NULL, &imc) == CSC_ERR_INVALID_ARG);
    assert(ctrl_imc_init(&storage, &config, NULL) == CSC_ERR_INVALID_ARG);

    config.memory_buffer = NULL;
    assert(ctrl_imc_init(&storage, &config, &imc) == CSC_ERR_INVALID_ARG);
    config.memory_buffer = mem_buf;

    config.dim = 0;
    assert(ctrl_imc_init(&storage, &config, &imc) == CSC_ERR_INVALID_ARG);
    config.dim = 2;

    config.plant_gain = 0.0f;
    assert(ctrl_imc_init(&storage, &config, &imc) == CSC_ERR_INVALID_ARG);
    config.plant_gain = 1.0f;

    config.plant_time_constant_s = -0.1f;
    assert(ctrl_imc_init(&storage, &config, &imc) == CSC_ERR_INVALID_ARG);
    config.plant_time_constant_s = 0.5f;

    config.out_min = 10.0f;
    config.out_max = -10.0f;
    assert(ctrl_imc_init(&storage, &config, &imc) == CSC_ERR_INVALID_ARG);

    printf("[PASS] test_invalid_arguments\n");
}

static void test_multidimensional_2d_simulation(void)
{
    ctrl_imc_storage_t storage;
    ctrl_imc_handle_t imc = NULL;
    csc_real_t mem_buf[CTRL_IMC_BUFFER_SIZE(2)];
    const csc_real_t dt = 0.01f;
    const csc_real_t kp = 2.0f;
    const csc_real_t tau_p = 0.2f;
    const csc_real_t tau_c = 0.1f;

    ctrl_imc_config_t config = {
        .dim = 2,
        .sample_period_s = dt,
        .plant_gain = kp,
        .plant_time_constant_s = tau_p,
        .control_time_constant_s = tau_c,
        .out_min = -50.0f,
        .out_max = 50.0f,
        .memory_buffer = mem_buf
    };

    assert(ctrl_imc_init(&storage, &config, &imc) == CSC_OK);
    assert(imc != NULL);

    csc_real_t y[2] = { 0.0f, 0.0f };
    csc_real_t u[2] = { 0.0f, 0.0f };
    const csc_real_t sp[2] = { 5.0f, 10.0f };

    for (int i = 0; i < 200; ++i) {
        assert(ctrl_imc_process(imc, sp, y, u) == CSC_OK);
        y[0] += (dt / tau_p) * (kp * u[0] - y[0]);
        y[1] += (dt / tau_p) * (kp * u[1] - y[1]);
    }

    assert(fabsf((float)(y[0] - sp[0])) < 0.05f);
    assert(fabsf((float)(y[1] - sp[1])) < 0.05f);

    assert(ctrl_imc_deinit(imc) == CSC_OK);
    printf("[PASS] test_multidimensional_2d_simulation (y0=%.3f, y1=%.3f)\n", y[0], y[1]);
}

static void test_multidimensional_distinct_parameters(void)
{
    ctrl_imc_storage_t storage;
    ctrl_imc_handle_t imc = NULL;
    csc_real_t mem_buf[CTRL_IMC_BUFFER_SIZE(2)];
    const csc_real_t dt = 0.01f;

    const csc_real_t kps[2]   = { 1.0f, 3.0f };
    const csc_real_t taus[2]  = { 0.5f, 0.2f };
    const csc_real_t taucs[2] = { 0.1f, 0.05f };

    ctrl_imc_config_t config = {
        .dim = 2,
        .sample_period_s = dt,
        .plant_gain_array = kps,
        .plant_time_constant_s_array = taus,
        .control_time_constant_s_array = taucs,
        .out_min = -100.0f,
        .out_max = 100.0f,
        .memory_buffer = mem_buf
    };

    assert(ctrl_imc_init(&storage, &config, &imc) == CSC_OK);
    assert(imc != NULL);

    /* Tustin coefficients: k1 = dt/(2*tau_c*kp) + tau_p/(tau_c*kp), k2 = dt/(2*tau_c*kp) - tau_p/(tau_c*kp). */
    assert(fabsf((float)imc->k1[0] - 5.05f) < 1e-4f);
    assert(fabsf((float)imc->k2[0] - (-4.95f)) < 1e-4f);

    assert(fabsf((float)imc->k1[1] - 1.3666667f) < 1e-4f);
    assert(fabsf((float)imc->k2[1] - (-1.3000000f)) < 1e-4f);

    assert(ctrl_imc_deinit(imc) == CSC_OK);
    printf("[PASS] test_multidimensional_distinct_parameters\n");
}

static void test_safety_and_defaults(void)
{
    ctrl_imc_storage_t storage;
    ctrl_imc_handle_t imc = NULL;
    csc_real_t mem_buf[CTRL_IMC_BUFFER_SIZE(1)];
    ctrl_imc_config_t config = CTRL_IMC_CONFIG_DEFAULT(1, 0.01f, 1.0f, 0.5f, 0.1f, mem_buf);

    assert(ctrl_imc_init(&storage, &config, &imc) == CSC_OK);

    csc_real_t u = 0.0f;
    assert(ctrl_imc_process_scalar(imc, 1.0f, 0.0f, &u) == CSC_OK);
    assert(u > 0.0f);

    assert(ctrl_imc_process_scalar(imc, 1.0f, (csc_real_t)NAN, &u) == CSC_ERR_NON_FINITE);
    assert(fabsf((float)u) < 1e-6f);

    csc_fault_flags_t flags = CSC_FAULT_NONE;
    assert(ctrl_imc_get_fault_flags(imc, &flags) == CSC_OK);
    assert((flags & CSC_FAULT_NON_FINITE_INPUT) != 0u);

    assert(ctrl_imc_set_safe_output(imc, -2.5f) == CSC_OK);
    assert(ctrl_imc_enter_safe_state(imc) == CSC_OK);
    assert(ctrl_imc_process_scalar(imc, 1.0f, 0.0f, &u) == CSC_ERR_FAULT_ACTIVE);
    assert(fabsf((float)u - (-2.5f)) < 1e-6f);

    assert(ctrl_imc_deinit(imc) == CSC_OK);
    printf("[PASS] test_safety_and_defaults\n");
}

int main(void)
{
    printf("--- Running Host Tests for N-D ctrl_imc ---\n");
    test_invalid_arguments();
    test_multidimensional_2d_simulation();
    test_multidimensional_distinct_parameters();
    test_safety_and_defaults();
    printf("--- All N-D ctrl_imc host tests passed successfully! ---\n");
    return 0;
}
