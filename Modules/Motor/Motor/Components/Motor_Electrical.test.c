/*
    Host unit test for Motor_Electrical.h, on Unity.

    Build and run from the library root:
        clang -std=c23 -O1 -fgnuc-version=4.2.1 -IModules -IExternal/Unity \
            Modules/Motor/Motor/Components/Motor_Electrical.test.c External/Unity/unity.c -o Build/Test/Motor_Electrical.test.exe
        Build/Test/Motor_Electrical.test.exe

    The board: a 94 V, 625 A base, rated 72 V and 226 A peak.
    The motor: Kv 150, 4 pole pairs, so ψ = 7.96 mWb and PsiInv = 1,310,720. Ld 85 µH gives ψ / Ld = 93.6 A; ψ / 226 A is 35.2 µH.
*/
#include "Motor/Motor/Components/Motor_Electrical.h"
#include "unity.h"

const Motor_Board_T MOTOR_BOARD = { .V_MAX_VOLTS = 94U, .I_MAX_AMPS = 625U, .V_RATED_PU = 25098U, .I_RATED_PEAK_PU = 11863U, .I_RATED_FW_PU = 5931U, };

#define SPEED_EMF_LIMIT (28980U) /* 2/√3 · 25098: a line-to-line back-EMF of 72 V */

static Motor_Electrical_T MotorOfLd(int32_t ld_uH)
{
    return (Motor_Electrical_T)
    {
        .PolePairs = 4U,
        .PsiInv = angle_freq_of_kv(150U, 4U),
        .LdInv = _Motor_Electrical_RateOfSi(ld_uH, 1000000UL),
        .LqInv = _Motor_Electrical_RateOfSi(ld_uH, 1000000UL),
    };
}

void setUp(void) {}
void tearDown(void) {}

/******************************************************************************/
/*
    Short-circuit current
*/
/******************************************************************************/
/* 93.6 A of 625 A */
void test_Isc_Pu_IsPsiOverLd(void)
{
    Motor_Electrical_T motor = MotorOfLd(85);
    TEST_ASSERT_UINT32_WITHIN(1U, 4908U, Motor_Isc_Pu(&motor));
}

/* 1326 A of 625 A: past the base, and past 16 bits */
void test_Isc_Pu_KeepsValuePastBase(void)
{
    Motor_Electrical_T motor = MotorOfLd(6);
    TEST_ASSERT_UINT32_WITHIN(20U, 69535U, (uint32_t)Motor_Isc_Pu(&motor));
}

/* ψ of 10,430 Wb: the quotient is 2^32, which 32 bits read as 0 */
void test_Isc_Pu_KeepsValuePast32Bits(void)
{
    Motor_Electrical_T motor = MotorOfLd(85);
    motor.PsiInv = 1;
    motor.LdInv = 81920000;
    TEST_ASSERT_TRUE(Motor_Isc_Pu(&motor) == ((uint64_t)1U << 32));
}

/******************************************************************************/
/*
    Speed limits
*/
/******************************************************************************/
void test_SpeedEmfLimit_Pu_IsLineToLineAtRated(void)
{
    TEST_ASSERT_UINT16_WITHIN(1U, SPEED_EMF_LIMIT, Motor_SpeedEmfLimit_Pu());
}

/* 93.6 A within 226 A: V0 holds at any speed */
void test_SpeedFwLimit_Pu_IscWithinRated_IsSpeedBase(void)
{
    Motor_Electrical_T motor = MotorOfLd(85);
    TEST_ASSERT_EQUAL_UINT16(INT16_MAX, Motor_SpeedFwLimit_Pu(&motor));
}

/* 221 A and 234 A, either side of 226 A */
void test_SpeedFwLimit_Pu_TurnsAtRatedPeak(void)
{
    Motor_Electrical_T within = MotorOfLd(36);
    Motor_Electrical_T over = MotorOfLd(34);
    TEST_ASSERT_EQUAL_UINT16(INT16_MAX, Motor_SpeedFwLimit_Pu(&within));
    TEST_ASSERT_UINT16_WITHIN(1U, SPEED_EMF_LIMIT, Motor_SpeedFwLimit_Pu(&over));
}

/* PsiInv · 625 / 2^15 = 25000 per pu count: 11863 is the rating itself, 11864 one count over */
void test_SpeedFwLimit_Pu_RatedPeakItselfIsWithin(void)
{
    Motor_Electrical_T at = MotorOfLd(85);
    Motor_Electrical_T over = MotorOfLd(85);
    at.LdInv = 11863 * 25000;
    over.LdInv = 11864 * 25000;
    TEST_ASSERT_TRUE(Motor_Isc_Pu(&at) == MOTOR_BOARD.I_RATED_PEAK_PU);
    TEST_ASSERT_EQUAL_UINT16(INT16_MAX, Motor_SpeedFwLimit_Pu(&at));
    TEST_ASSERT_UINT16_WITHIN(1U, SPEED_EMF_LIMIT, Motor_SpeedFwLimit_Pu(&over));
}

/* 1326 A, 69535: 16 bits would read 3999, within the rating */
void test_SpeedFwLimit_Pu_IscPastBase_IsEmfLimit(void)
{
    Motor_Electrical_T motor = MotorOfLd(6);
    TEST_ASSERT_UINT16_WITHIN(1U, SPEED_EMF_LIMIT, Motor_SpeedFwLimit_Pu(&motor));
}

/* 2^32: 32 bits would read 0, within the rating */
void test_SpeedFwLimit_Pu_IscPast32Bits_IsEmfLimit(void)
{
    Motor_Electrical_T motor = MotorOfLd(85);
    motor.PsiInv = 1;
    motor.LdInv = 81920000;
    TEST_ASSERT_UINT16_WITHIN(1U, SPEED_EMF_LIMIT, Motor_SpeedFwLimit_Pu(&motor));
}

/* An unset rate reads as no current, or divides by zero: neither raises the limit */
void test_SpeedFwLimit_Pu_InvalidModel_IsEmfLimit(void)
{
    Motor_Electrical_T ldUnset = MotorOfLd(85);
    Motor_Electrical_T psiUnset = MotorOfLd(85);
    Motor_Electrical_T psiErased = MotorOfLd(85);
    ldUnset.LdInv = 0;
    psiUnset.PsiInv = 0;
    psiErased.PsiInv = -1;
    TEST_ASSERT_UINT16_WITHIN(1U, SPEED_EMF_LIMIT, Motor_SpeedFwLimit_Pu(&ldUnset));
    TEST_ASSERT_UINT16_WITHIN(1U, SPEED_EMF_LIMIT, Motor_SpeedFwLimit_Pu(&psiUnset));
    TEST_ASSERT_UINT16_WITHIN(1U, SPEED_EMF_LIMIT, Motor_SpeedFwLimit_Pu(&psiErased));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_Isc_Pu_IsPsiOverLd);
    RUN_TEST(test_Isc_Pu_KeepsValuePastBase);
    RUN_TEST(test_Isc_Pu_KeepsValuePast32Bits);
    RUN_TEST(test_SpeedEmfLimit_Pu_IsLineToLineAtRated);
    RUN_TEST(test_SpeedFwLimit_Pu_IscWithinRated_IsSpeedBase);
    RUN_TEST(test_SpeedFwLimit_Pu_TurnsAtRatedPeak);
    RUN_TEST(test_SpeedFwLimit_Pu_RatedPeakItselfIsWithin);
    RUN_TEST(test_SpeedFwLimit_Pu_IscPastBase_IsEmfLimit);
    RUN_TEST(test_SpeedFwLimit_Pu_IscPast32Bits_IsEmfLimit);
    RUN_TEST(test_SpeedFwLimit_Pu_InvalidModel_IsEmfLimit);
    return UNITY_END();
}
