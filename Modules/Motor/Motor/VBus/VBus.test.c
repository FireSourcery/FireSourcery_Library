/*
    Host unit test for VBus.c and VBus_Config.h: the overvoltage thresholds and the regen derate, on Unity.

    Build and run from the library root:
        clang -std=c23 -O1 -fgnuc-version=4.2.1 -DHAL_PERIPHERAL_PATH_PLATFORM=Test -IModules -IExternal/Unity \
            Modules/Motor/Motor/VBus/VBus.test.c \
            Modules/Transducer/Monitor/Base/RangeMonitor.c Modules/Transducer/Monitor/Base/Monitor.c \
            External/Unity/unity.c -o Build/Test/VBus.test.exe
        Build/Test/VBus.test.exe

    The board: a 94 V base, rated 72 V. Its V_LIMIT_PU is the case under test.
*/
#define MOTOR_BOARD (*p_Board) /* The header's extern then declares the pointer, so a test can change the board. VBus.c is included for it, not linked */
#include "Motor/Motor/VBus/VBus.c"
#include "unity.h"

const Motor_Board_T * p_Board;

#define PU(volts)   ((int32_t)((volts) * 32768.0 / 94.0 + 0.5))
#define WITHIN      (3)     /* 9 mV */

static VBus_T VBus;

static void SetBoard(uint16_t vLimit_Pu)
{
    static struct Motor_Board board;
    board = (struct Motor_Board) { .V_MAX_VOLTS = 94U, .I_MAX_AMPS = 625U, .V_RATED_PU = 25098U, .I_RATED_PEAK_PU = 11863U, .I_RATED_FW_PU = 2965U, .V_LIMIT_PU = vLimit_Pu };
    p_Board = &board;
}

/* As the app's write of the nominal: the thresholds reload */
static void SetNominal(int volts)
{
    VBus.Config = VBus_Config_LiIon(volts);
    VBus_Config_Set(&VBus, VBUS_CONFIG_ID_VSUPPLY_NOMINAL_V, volts);
    VBus_Reinit(&VBus);
}

static float RegenAt(double volts) { _VBus_Capture(&VBus, PU(volts)); return VBus_GetIDerateOverV(&VBus) / 32768.0F; }

#define ASSERT_OVER_V(faultVolts, warningVolts) \
    TEST_ASSERT_INT32_WITHIN(WITHIN, PU(faultVolts), VBus.MonitorState.Config.Fault.LimitHigh); \
    TEST_ASSERT_INT32_WITHIN(WITHIN, PU(warningVolts), VBus.MonitorState.Config.Warning.LimitHigh)

void setUp(void) { SetBoard(PU(90.0)); }
void tearDown(void) {}

/******************************************************************************/
/*
    Thresholds
*/
/******************************************************************************/
void test_Reinit_PackWithinBoard_IsProfile(void)
{
    SetNominal(48); ASSERT_OVER_V(60.0, 54.48);
    SetNominal(60); ASSERT_OVER_V(75.0, 68.10);
    SetNominal(72); ASSERT_OVER_V(90.0, 81.72);
}

/* 14.7 V per 12 V battery */
void test_Reinit_FaultIsOverLeadAcidBoost(void)
{
    for (int batteries = 4; batteries <= 6; batteries++)
    {
        SetNominal(batteries * 12);
        TEST_ASSERT_GREATER_THAN_INT32(PU(batteries * 14.7), VBus.MonitorState.Config.Fault.LimitHigh);
    }
}

void test_Reinit_PackPastBoard_IsBoardLimit(void)
{
    SetBoard(PU(80.0));
    SetNominal(72);
    ASSERT_OVER_V(80.0, 76.0);
    TEST_ASSERT_TRUE(VBus_MonitorConfig_IsValid(&VBus.MonitorState.Config));
}

/* 0, 0xFFFF erased, and past the base */
void test_Reinit_BoardLimitUnset_IsPriorFault(void)
{
    static const uint16_t UNSET[] = { 0U, 0xFFFFU, 32769U };
    for (int i = 0; i < 3; i++)
    {
        SetBoard(UNSET[i]);
        SetNominal(72);
        ASSERT_OVER_V(87.84, 81.72);
    }
}

void test_Reinit_AppThresholds_KeptWithinBoardOnly(void)
{
    SetNominal(72);
    VBus.MonitorState.Config.Fault.LimitHigh = PU(88.0);
    VBus.MonitorState.Config.Warning.LimitHigh = PU(84.0);
    VBus_Reinit(&VBus);
    ASSERT_OVER_V(88.0, 84.0);

    VBus.MonitorState.Config.Fault.LimitHigh = PU(93.0);
    VBus.MonitorState.Config.Warning.LimitHigh = PU(89.0);
    VBus_Reinit(&VBus);
    ASSERT_OVER_V(90.0, 85.5);
}

/* Boot, with thresholds stored before the board's limit was set */
void test_InitMonitor_StoredPastBoard_IsBoardLimit(void)
{
    VMonitor_Config_T stored = VBus_MonitorConfig_LiIon(72);
    VBus_Config_T config = VBus_Config_LiIon(72);
    SetBoard(PU(80.0));
    VBus_InitMonitor(&VBus, &stored);
    VBus_InitBase(&VBus, &config);
    ASSERT_OVER_V(80.0, 76.0);
}

/* The warning meets nominal under 1.053 of the rating: INIT refuses it */
void test_Reinit_BoardLimitNearRating_IsInvalid(void)
{
    SetBoard(PU(75.0));
    SetNominal(72);
    TEST_ASSERT_FALSE(VBus_MonitorConfig_IsValid(&VBus.MonitorState.Config));
}

/******************************************************************************/
/*
    Regen derate
*/
/******************************************************************************/
void test_IDerateOverV_IsFullAtWarning_ZeroAtFault(void)
{
    SetNominal(72);
    TEST_ASSERT_FLOAT_WITHIN(0.001F, 1.0, RegenAt(76.5));
    TEST_ASSERT_FLOAT_WITHIN(0.001F, 1.0, RegenAt(81.7));
    TEST_ASSERT_FLOAT_WITHIN(0.001F, (90.0 - 83.2) / (90.0 - 81.72), RegenAt(83.2));
    TEST_ASSERT_FLOAT_WITHIN(0.001F, (90.0 - 88.2) / (90.0 - 81.72), RegenAt(88.2));
    TEST_ASSERT_FLOAT_WITHIN(0.001F, 0.0, RegenAt(90.0));
    TEST_ASSERT_FLOAT_WITHIN(0.001F, 0.0, RegenAt(93.0));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_Reinit_PackWithinBoard_IsProfile);
    RUN_TEST(test_Reinit_FaultIsOverLeadAcidBoost);
    RUN_TEST(test_Reinit_PackPastBoard_IsBoardLimit);
    RUN_TEST(test_Reinit_BoardLimitUnset_IsPriorFault);
    RUN_TEST(test_Reinit_AppThresholds_KeptWithinBoardOnly);
    RUN_TEST(test_InitMonitor_StoredPastBoard_IsBoardLimit);
    RUN_TEST(test_Reinit_BoardLimitNearRating_IsInvalid);
    RUN_TEST(test_IDerateOverV_IsFullAtWarning_ZeroAtFault);
    return UNITY_END();
}
