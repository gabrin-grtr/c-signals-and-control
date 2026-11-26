/**
 * @file test_att_madgwick_mcu.c
 * @brief ESP-IDF Unity-compliant test for Madgwick AHRS.
 */

#include "unity.h"
#include "att_madgwick.h"

TEST_CASE("att_madgwick initialization and execution", "[estimation][madgwick]")
{
    att_madgwick_handle_t ahrs = NULL;
    att_madgwick_config_t config = {
        .sample_period_s = 0.01f,
        .beta = 0.1f,
        .remap = {
            .x_axis = { .source_axis = ATT_MADGWICK_AXIS_X, .sign = 1 },
            .y_axis = { .source_axis = ATT_MADGWICK_AXIS_Y, .sign = 1 },
            .z_axis = { .source_axis = ATT_MADGWICK_AXIS_Z, .sign = 1 }
        }
    };

    TEST_ASSERT_EQUAL(ATT_MADGWICK_OK, att_madgwick_init(&config, &ahrs));

    att_madgwick_quaternion_t q;
    TEST_ASSERT_EQUAL(ATT_MADGWICK_OK, att_madgwick_get_quaternion(ahrs, &q));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, q.q0);

    TEST_ASSERT_EQUAL(ATT_MADGWICK_OK, att_madgwick_update_6dof(ahrs, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f));
    TEST_ASSERT_EQUAL(ATT_MADGWICK_OK, att_madgwick_deinit(ahrs));
}
