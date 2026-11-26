/**
 * @file test_ctrl_imc_mcu.c
 * @brief ESP-IDF Unity-compliant test for N-D first-order IMC controller.
 */

#include "unity.h"
#include "ctrl_imc.h"

TEST_CASE("ctrl_imc N-D initialization and execution", "[control][imc]")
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

    TEST_ASSERT_EQUAL(CTRL_IMC_OK, ctrl_imc_init(&config, &imc));

    float ref[2] = { 1.0f, 2.0f };
    float fb[2]  = { 0.0f, 0.0f };
    float u[2]   = { 0 };

    TEST_ASSERT_EQUAL(CTRL_IMC_OK, ctrl_imc_process(imc, ref, fb, u));
    TEST_ASSERT_TRUE(u[0] > 0.0f);
    TEST_ASSERT_TRUE(u[1] > 0.0f);

    TEST_ASSERT_EQUAL(CTRL_IMC_OK, ctrl_imc_reset(imc));
    TEST_ASSERT_EQUAL(CTRL_IMC_OK, ctrl_imc_deinit(imc));
}
