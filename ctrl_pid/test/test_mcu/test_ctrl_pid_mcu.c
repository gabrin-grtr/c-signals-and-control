/**
 * @file test_ctrl_pid_mcu.c
 * @brief ESP-IDF Unity-compliant test for N-D PID controller.
 */

#include "unity.h"
#include "ctrl_pid.h"

TEST_CASE("ctrl_pid N-D initialization and execution", "[control][pid]")
{
    ctrl_pid_handle_t pid = NULL;
    float mem_buf[CTRL_PID_BUFFER_SIZE(2)];
    ctrl_pid_config_t config = {
        .dim = 2,
        .kp = 2.0f,
        .ki = 1.0f,
        .kd = 0.1f,
        .sample_period_s = 0.01f,
        .out_min = -10.0f,
        .out_max = 10.0f,
        .memory_buffer = mem_buf
    };

    TEST_ASSERT_EQUAL(CTRL_PID_OK, ctrl_pid_init(&config, &pid));

    float sp[2] = { 1.0f, 2.0f };
    float meas[2] = { 0.0f, 0.0f };
    float u[2] = { 0 };

    TEST_ASSERT_EQUAL(CTRL_PID_OK, ctrl_pid_process(pid, sp, meas, NULL, NULL, u));
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, 2.01000f, u[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, 4.01990f, u[1]);

    TEST_ASSERT_EQUAL(CTRL_PID_OK, ctrl_pid_reset(pid));
    TEST_ASSERT_EQUAL(CTRL_PID_OK, ctrl_pid_deinit(pid));
}
