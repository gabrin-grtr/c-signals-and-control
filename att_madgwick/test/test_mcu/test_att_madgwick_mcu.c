/**
 * @file test_att_madgwick_mcu.c
 * @brief MCU unit tests for att_madgwick (Unity).
 */

#include "unity.h"
#include "att_madgwick.h"

TEST_CASE("att_madgwick initialization and execution", "[estimation][madgwick]")
{
    att_madgwick_storage_t storage;
    att_madgwick_handle_t ahrs = NULL;
    att_madgwick_config_t config = ATT_MADGWICK_CONFIG_DEFAULT(0.01f);

    TEST_ASSERT_EQUAL(CSC_OK, att_madgwick_init(&storage, &config, &ahrs));

    att_madgwick_quaternion_t q;
    TEST_ASSERT_EQUAL(CSC_OK, att_madgwick_get_quaternion(ahrs, &q));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, q.q0);

    TEST_ASSERT_EQUAL(CSC_OK, att_madgwick_update_6dof(ahrs, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f));
    TEST_ASSERT_EQUAL(CSC_OK, att_madgwick_deinit(ahrs));
}
