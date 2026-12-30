/*
    Host unit test for the Kv conversions of motor_electrical_math.h, on Unity.
*/
#include "Motor/Motor/Math/motor_electrical_math.h"
#include "unity.h"

void setUp(void) {}
void tearDown(void) {}

/* A host that writes back the Kv it read must not move it */
void test_Kv_RoundTrips(void)
{
    for (int polePairs = 1; polePairs <= 30; polePairs++)
    {
        for (int kv = 1; kv <= 1000; kv++) { TEST_ASSERT_EQUAL_UINT16(kv, kv_of_angle_freq(angle_freq_of_kv(kv, polePairs), polePairs)); }
    }
}

void test_KvLineToLine_IsRoot3Over2(void)
{
    TEST_ASSERT_EQUAL_UINT16(73U, kv_of_kv_ll(84U));
    TEST_ASSERT_EQUAL_UINT16(87U, kv_of_kv_ll(100U));
    TEST_ASSERT_EQUAL_UINT16(100U, kv_ll_of_kv(87U));
}

/* 60 / (2π · P · √3 · Kv_LL) = 13783 µWb at Kv_LL 100, 4 pole pairs. 87 for 86.6 is 0.5 % */
void test_KvLineToLine_GivesItsPsi(void)
{
    TEST_ASSERT_UINT32_WITHIN(100U, 13783U, psi_uwb_of_kv(kv_of_kv_ll(100U), 4U));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_Kv_RoundTrips);
    RUN_TEST(test_KvLineToLine_IsRoot3Over2);
    RUN_TEST(test_KvLineToLine_GivesItsPsi);
    return UNITY_END();
}
