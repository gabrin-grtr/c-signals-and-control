/**
 * @file test_ctrl_imc_host.c
 * @brief Host unit tests for N-D framework-agnostic first-order IMC controller.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "ctrl_imc.h"
#include "../../src/ctrl_imc_priv.h"

static void test_invalid_arguments(void)
{
    ctrl_imc_handle_t imc = NULL;
    float mem_buf[CTRL_IMC_BUFFER_SIZE(2)];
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

    assert(ctrl_imc_init(NULL, &imc) == CTRL_IMC_ERR_INVALID_ARG);
    assert(ctrl_imc_init(&config, NULL) == CTRL_IMC_ERR_INVALID_ARG);

    config.dim = 0;
    assert(ctrl_imc_init(&config, &imc) == CTRL_IMC_ERR_INVALID_ARG);
    config.dim = 2;

    config.plant_gain = 0.0f;
    assert(ctrl_imc_init(&config, &imc) == CTRL_IMC_ERR_INVALID_ARG);
    config.plant_gain = 1.0f;

    config.plant_time_constant_s = -0.1f;
    assert(ctrl_imc_init(&config, &imc) == CTRL_IMC_ERR_INVALID_ARG);
    config.plant_time_constant_s = 0.5f;

    config.out_min = 10.0f;
    config.out_max = -10.0f;
    assert(ctrl_imc_init(&config, &imc) == CTRL_IMC_ERR_INVALID_ARG);

    printf("[PASS] test_invalid_arguments\n");
}

static void test_multidimensional_2d_simulation(void)
{
    ctrl_imc_handle_t imc = NULL;
    float mem_buf[CTRL_IMC_BUFFER_SIZE(2)]; /* 2D: dual drive */
    const float dt = 0.01f;
    const float kp = 2.0f;
    const float tau_p = 0.2f;
    const float tau_c = 0.1f;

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

    assert(ctrl_imc_init(&config, &imc) == CTRL_IMC_OK);
    assert(imc != NULL);

    /* Simulate two first-order channels */
    float y[2] = { 0.0f, 0.0f };
    float u[2] = { 0.0f, 0.0f };
    const float sp[2] = { 5.0f, 10.0f };

    for (int i = 0; i < 200; ++i) {
        assert(ctrl_imc_process(imc, sp, y, u) == CTRL_IMC_OK);
        y[0] += (dt / tau_p) * (kp * u[0] - y[0]);
        y[1] += (dt / tau_p) * (kp * u[1] - y[1]);
    }

    assert(fabsf(y[0] - sp[0]) < 0.05f);
    assert(fabsf(y[1] - sp[1]) < 0.05f);

    assert(ctrl_imc_deinit(imc) == CTRL_IMC_OK);
    printf("[PASS] test_multidimensional_2d_simulation (y0=%.3f, y1=%.3f)\n", y[0], y[1]);
}

static void test_multidimensional_distinct_parameters(void)
{
    ctrl_imc_handle_t imc = NULL;
    float mem_buf[CTRL_IMC_BUFFER_SIZE(2)];
    const float dt = 0.01f;

    const float kps[2]   = { 1.0f, 3.0f };
    const float taus[2]  = { 0.5f, 0.2f };
    const float taucs[2] = { 0.1f, 0.05f };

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

    assert(ctrl_imc_init(&config, &imc) == CTRL_IMC_OK);
    assert(imc != NULL);

    /* Verify distinct k1, k2 computed per channel:
       ch 0:
         aux1 = 0.1 * 1.0 = 0.1
         aux2 = 0.01 / (0.1 * 2) = 0.05
         aux3 = 0.5 / 0.1 = 5.0
         k1 = 5.05, k2 = -4.95
       ch 1:
         aux1 = 0.05 * 3.0 = 0.15
         aux2 = 0.01 / (0.15 * 2) = 0.0333333f
         aux3 = 0.2 / 0.15 = 1.3333333f
         k1 = 1.3666667f, k2 = -1.3000000f
    */
    assert(fabsf(imc->k1[0] - 5.05f) < 1e-4f);
    assert(fabsf(imc->k2[0] - (-4.95f)) < 1e-4f);

    assert(fabsf(imc->k1[1] - 1.3666667f) < 1e-4f);
    assert(fabsf(imc->k2[1] - (-1.3000000f)) < 1e-4f);

    assert(ctrl_imc_deinit(imc) == CTRL_IMC_OK);
    printf("[PASS] test_multidimensional_distinct_parameters\n");
}

int main(void)
{
    printf("--- Running Host Tests for N-D ctrl_imc ---\n");
    test_invalid_arguments();
    test_multidimensional_2d_simulation();
    test_multidimensional_distinct_parameters();
    printf("--- All N-D ctrl_imc host tests passed successfully! ---\n");
    return 0;
}
