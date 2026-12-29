/*
    Host unit test for Motor_Electrical.h, on Unity.

    Build and run from the library root:
        clang -std=c23 -O1 -fgnuc-version=4.2.1 -IModules -IExternal/Unity \
            Modules/Motor/Motor/Components/Motor_Electrical.test.c External/Unity/unity.c -o Build/Test/Motor_Electrical.test.exe
        Build/Test/Motor_Electrical.test.exe

    The board: a 94 V, 625 A base, rated 72 V and 226 A peak.
*/
#include "Motor/Motor/Components/Motor_Electrical.h"
#include "unity.h"

const Motor_Board_T MOTOR_BOARD = { .V_MAX_VOLTS = 94U, .I_MAX_AMPS = 625U, .V_RATED_PU = 25098U, .I_RATED_PEAK_PU = 11863U, .I_RATED_FW_PU = 5931U, };

void setUp(void) {}
void tearDown(void) {}

/* 2/√3 · 25098: a line-to-line back-EMF of 72 V */
void test_SpeedEmfLimit_Pu_IsLineToLineAtRated(void)
{
    TEST_ASSERT_UINT16_WITHIN(1U, 28980U, Motor_SpeedEmfLimit_Pu());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_SpeedEmfLimit_Pu_IsLineToLineAtRated);
    return UNITY_END();
}
