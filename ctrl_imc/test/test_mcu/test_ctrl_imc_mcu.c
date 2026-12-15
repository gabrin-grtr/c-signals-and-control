/**
 * @file test_ctrl_imc_mcu.c
 * @brief MCU unit tests for ctrl_imc (Unity).
 */

#include "unity.h"
#include "ctrl_imc.h"

TEST_CASE("ctrl_imc N-D initialization and execution", "[control][imc]")
{
    ctrl_imc_storage_t storage;
    ctrl_imc_handle_t imc = NULL;
    csc_real_t mem_buf[CTRL_IMC_BUFFER_SIZE(2)];
    ctrl_imc_config_t config = {
        .dim = 2,
        .sample_period_s = 0.01f,
        .plant_gain = 1.0f,
        .plant_time_constant_s = 0.5f,
        .control_time_constant_s = 0.1f,
        .out_min = -10.0f,
        .out_max = 10.0f,
        .memory_buffer = mem_buf
    };

    TEST_ASSERT_EQUAL(CSC_OK, ctrl_imc_init(&storage, &config, &imc));

    csc_real_t sp[2] = { 1.0f, 2.0f };
    csc_real_t meas[2] = { 0.0f, 0.0f };
    csc_real_t u[2] = { 0 };

    TEST_ASSERT_EQUAL(CSC_OK, ctrl_imc_process(imc, sp, meas, u));
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, 5.05f, u[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, 10.0f, u[1]);

    TEST_ASSERT_EQUAL(CSC_OK, ctrl_imc_reset(imc));
    TEST_ASSERT_EQUAL(CSC_OK, ctrl_imc_deinit(imc));
}
