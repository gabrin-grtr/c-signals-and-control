/**
 * @file test_ctrl_pid_host.c
 * @brief Host unit tests for N-D framework-agnostic PID controller.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "ctrl_pid.h"
#include "../../src/ctrl_pid_priv.h"

static void test_invalid_arguments(void)
{
    ctrl_pid_handle_t pid = NULL;
    float mem_buf[CTRL_PID_BUFFER_SIZE(2)];
    ctrl_pid_config_t config = {
        .dim = 2,
        .kp = 1.0f,
        .ki = 0.5f,
        .kd = 0.1f,
        .sample_period_s = 0.01f,
        .out_min = -100.0f,
        .out_max = 100.0f,
        .memory_buffer = mem_buf
    };

    assert(ctrl_pid_init(NULL, &pid) == CTRL_PID_ERR_INVALID_ARG);
    assert(ctrl_pid_init(&config, NULL) == CTRL_PID_ERR_INVALID_ARG);

    config.dim = 0;
    assert(ctrl_pid_init(&config, &pid) == CTRL_PID_ERR_INVALID_ARG);
    config.dim = 2;

    config.sample_period_s = 0.0f;
    assert(ctrl_pid_init(&config, &pid) == CTRL_PID_ERR_INVALID_ARG);
    config.sample_period_s = 0.01f;

    config.out_min = 100.0f;
    config.out_max = -100.0f;
    assert(ctrl_pid_init(&config, &pid) == CTRL_PID_ERR_INVALID_ARG);

    printf("[PASS] test_invalid_arguments\n");
}

static void test_anti_windup_clamping_scalar(void)
{
    ctrl_pid_handle_t pid = NULL;
    float mem_buf[CTRL_PID_BUFFER_SIZE(1)];
    ctrl_pid_config_t config = {
        .dim = 1,
        .kp = 1.0f,
        .ki = 10.0f,
        .kd = 0.0f,
        .sample_period_s = 0.01f,
        .out_min = -50.0f,
        .out_max = 50.0f,
        .memory_buffer = mem_buf
    };

    assert(ctrl_pid_init(&config, &pid) == CTRL_PID_OK);
    assert(pid != NULL);

    float u = 0.0f;
    for (int i = 0; i < 500; ++i) {
        assert(ctrl_pid_process_scalar(pid, 1000.0f, 0.0f, 0.0f, NULL, &u) == CTRL_PID_OK);
        assert(u <= 50.0f);
    }

    assert(pid->integral_accum[0] <= 50.0f);

    assert(ctrl_pid_process_scalar(pid, -1000.0f, 0.0f, 0.0f, NULL, &u) == CTRL_PID_OK);
    assert(u <= 50.0f);

    assert(ctrl_pid_deinit(pid) == CTRL_PID_OK);
    printf("[PASS] test_anti_windup_clamping_scalar\n");
}

static void test_multidimensional_3d_control(void)
{
    ctrl_pid_handle_t pid = NULL;
    float mem_buf[CTRL_PID_BUFFER_SIZE(3)];
    ctrl_pid_config_t config = {
        .dim = 3,
        .kp = 2.0f,
        .ki = 1.0f,
        .kd = 0.05f,
        .sample_period_s = 0.01f,
        .out_min = -100.0f,
        .out_max = 100.0f,
        .memory_buffer = mem_buf
    };

    assert(ctrl_pid_init(&config, &pid) == CTRL_PID_OK);
    assert(pid != NULL);

    float sp[3] = { 10.0f, 20.0f, 30.0f };
    float meas[3] = { 0.0f, 0.0f, 0.0f };
    float u[3] = { 0 };

    assert(ctrl_pid_process(pid, sp, meas, NULL, NULL, u) == CTRL_PID_OK);

    /* On the first sample, I_prev = 0, so u = P + D + FF = kp * sp:
     * Channel 0: P = 2*10 = 20.0
     * Channel 1: P = 2*20 = 40.0
     * Channel 2: P = 2*30 = 60.0
     */
    assert(fabsf(u[0] - 20.0f) < 0.05f);
    assert(fabsf(u[1] - 40.0f) < 0.05f);
    assert(fabsf(u[2] - 60.0f) < 0.05f);

    /* On the second sample, I_accum = ki * dt * error has accumulated (0.1, 0.2, 0.3) */
    assert(ctrl_pid_process(pid, sp, meas, NULL, NULL, u) == CTRL_PID_OK);
    assert(fabsf(u[0] - 20.1f) < 0.05f);
    assert(fabsf(u[1] - 40.2f) < 0.05f);
    assert(fabsf(u[2] - 60.3f) < 0.05f);

    assert(ctrl_pid_deinit(pid) == CTRL_PID_OK);
    printf("[PASS] test_multidimensional_3d_control\n");
}

static void test_multidimensional_distinct_parameters(void)
{
    ctrl_pid_handle_t pid = NULL;
    float mem_buf[CTRL_PID_BUFFER_SIZE(3)];
    const float kps[3] = { 1.0f, 5.0f, 10.0f };
    const float kis[3] = { 0.0f, 0.0f, 0.0f };
    const float kds[3] = { 0.0f, 0.0f, 0.0f };
    const float out_mins[3] = { -10.0f, -50.0f, -100.0f };
    const float out_maxs[3] = {  10.0f,  50.0f,  100.0f };

    ctrl_pid_config_t config = {
        .dim = 3,
        .sample_period_s = 0.01f,
        .kp_array = kps,
        .ki_array = kis,
        .kd_array = kds,
        .out_min_array = out_mins,
        .out_max_array = out_maxs,
        .memory_buffer = mem_buf
    };

    assert(ctrl_pid_init(&config, &pid) == CTRL_PID_OK);
    assert(pid != NULL);

    float sp[3] = { 10.0f, 10.0f, 10.0f };
    float meas[3] = { 0.0f, 0.0f, 0.0f };
    float u[3] = { 0 };

    assert(ctrl_pid_process(pid, sp, meas, NULL, NULL, u) == CTRL_PID_OK);
    /* ch 0: 1.0 * 10 = 10.0 (at clamp 10.0)
       ch 1: 5.0 * 10 = 50.0 (at clamp 50.0)
       ch 2: 10.0 * 10 = 100.0 (at clamp 100.0)
    */
    assert(fabsf(u[0] - 10.0f) < 1e-4f);
    assert(fabsf(u[1] - 50.0f) < 1e-4f);
    assert(fabsf(u[2] - 100.0f) < 1e-4f);

    /* Test per-channel gain update */
    assert(ctrl_pid_set_gains_channel(pid, 0, 2.0f, 0.0f, 0.0f) == CTRL_PID_OK);
    assert(fabsf(pid->kp[0] - 2.0f) < 1e-6f);
    assert(fabsf(pid->kp[1] - 5.0f) < 1e-6f);

    assert(ctrl_pid_deinit(pid) == CTRL_PID_OK);
    printf("[PASS] test_multidimensional_distinct_parameters\n");
}

int main(void)
{
    printf("--- Running Host Tests for N-D ctrl_pid ---\n");
    test_invalid_arguments();
    test_anti_windup_clamping_scalar();
    test_multidimensional_3d_control();
    test_multidimensional_distinct_parameters();
    printf("--- All N-D ctrl_pid host tests passed successfully! ---\n");
    return 0;
}
