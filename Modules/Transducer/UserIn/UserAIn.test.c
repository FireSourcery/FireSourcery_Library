/*
    Host unit test for UserAIn.c, on Unity.

    Build and run from the library root:
        clang -std=c23 -O1 -fgnuc-version=4.2.1 -IModules -IExternal/Unity -DHAL_PERIPHERAL_PATH_PLATFORM=Test \
            Modules/Transducer/UserIn/UserAIn.test.c Modules/Transducer/UserIn/UserAIn.c Modules/Transducer/UserIn/UserDIn.c \
            Modules/Math/Linear/Linear.c Modules/Math/Fixed/fixed.c External/Unity/unity.c -o Build/Test/UserAIn.test.exe
        Build/Test/UserAIn.test.exe

    The chain under test, filter then zero hysteresis then map by mode: UserAIn.md § The chain.
*/
#include "Transducer/UserIn/UserAIn.h"
#include "unity.h"

static UserAIn_State_T state;
static UserAIn_T ain = { .P_EDGE_PIN = NULL, .P_STATE = &state, .P_NVM_CONFIG = NULL, .FILTER_SHIFT = 0U, };
static UserAIn_T ainFiltered = { .P_EDGE_PIN = NULL, .P_STATE = &state, .P_NVM_CONFIG = NULL, .FILTER_SHIFT = 2U, };

static HAL_Pin_T port;
static volatile uint32_t millis;
static UserDIn_State_T pinState;
static UserDIn_T pin = { .PIN = { .P_HAL_PIN = &port, .ID = 1U, }, .P_STATE = &pinState, .P_TIMER = &millis, .DEBOUNCE_TIME = 0U, };
static UserAIn_T ainGated = { .P_EDGE_PIN = &pin, .P_STATE = &state, .P_NVM_CONFIG = NULL, .FILTER_SHIFT = 0U, };

static const UserAIn_Config_T UNIPOLAR = { .AdcZero = 100U, .AdcMax = 4095U, .Mode = USER_AIN_MODE_UNIPOLAR, };
static const UserAIn_Config_T BIPOLAR = { .AdcZero = 2048U, .AdcMax = 4000U, .Mode = USER_AIN_MODE_BIPOLAR, };

static int32_t Capture(UserAIn_T * p_ain, uint16_t adcu) { UserAIn_CaptureValue(p_ain, adcu); return UserAIn_GetValue(p_ain); }

void setUp(void) { state = (UserAIn_State_T){0}; pinState = (UserDIn_State_T){0}; port = (HAL_Pin_T){0}; }
void tearDown(void) {}

/******************************************************************************/
/*
    Modes
*/
/******************************************************************************/
/* [AdcZero:AdcMax] to [0:65535], 0 below AdcZero */
void test_Unipolar_Map(void)
{
    UserAIn_InitFrom(&ain, &UNIPOLAR);
    TEST_ASSERT_EQUAL_INT32(0, Capture(&ain, 50U));
    TEST_ASSERT_EQUAL_INT32(0, Capture(&ain, 100U));
    TEST_ASSERT_INT32_WITHIN(32, 32768, Capture(&ain, 2098U));
    TEST_ASSERT_EQUAL_INT32(65535, Capture(&ain, 4095U));
}

/* [AdcZero:AdcMax] to [0:32767], mirrored below AdcZero */
void test_Bipolar_Map(void)
{
    UserAIn_InitFrom(&ain, &BIPOLAR);
    TEST_ASSERT_EQUAL_INT32(0, Capture(&ain, 2048U));
    TEST_ASSERT_INT32_WITHIN(32, 16384, Capture(&ain, 3024U));
    TEST_ASSERT_INT32_WITHIN(32, -16384, Capture(&ain, 1072U));
    TEST_ASSERT_EQUAL_INT32(32767, Capture(&ain, 4000U));
    TEST_ASSERT_EQUAL_INT32(-32768, Capture(&ain, 96U));
    TEST_ASSERT_EQUAL_INT32(-32768, Capture(&ain, 0U));
}

void test_Disabled_ReadsZero(void)
{
    UserAIn_InitFrom(&ain, &(UserAIn_Config_T){ .AdcZero = 100U, .AdcMax = 4095U, .Mode = USER_AIN_MODE_DISABLED, });
    TEST_ASSERT_EQUAL_INT32(0, Capture(&ain, 4095U));
    TEST_ASSERT_FALSE(UserAIn_IsOn(&ain));
}

/* Set by id rescales: the same ADC values read in the new mode's scale */
void test_ConfigSet_Mode_Rescales(void)
{
    UserAIn_InitFrom(&ain, &BIPOLAR);
    TEST_ASSERT_EQUAL_INT32(32767, Capture(&ain, 4000U));
    UserAIn_Config_Set(&ain, USER_AIN_MODE, USER_AIN_MODE_UNIPOLAR);
    TEST_ASSERT_EQUAL_INT32(65535, Capture(&ain, 4000U));
    TEST_ASSERT_EQUAL_INT32(0, Capture(&ain, 1000U));
}

/******************************************************************************/
/*
    Validate
*/
/******************************************************************************/
/* An interval under 2 reads 0 in either mode, and keeps Config as written */
void test_ShortInterval_ReadsZero(void)
{
    UserAIn_InitFrom(&ain, &(UserAIn_Config_T){ .AdcZero = 3000U, .AdcMax = 3001U, .Mode = USER_AIN_MODE_BIPOLAR, });
    TEST_ASSERT_EQUAL_INT(USER_AIN_MODE_BIPOLAR, state.Config.Mode);
    TEST_ASSERT_EQUAL_UINT16(3000U, state.Config.AdcZero);
    TEST_ASSERT_EQUAL_UINT16(3001U, state.Config.AdcMax);
    TEST_ASSERT_EQUAL_INT32(0, Capture(&ain, 0U));
    TEST_ASSERT_EQUAL_INT32(0, Capture(&ain, 4095U));
}

/* Calibration written in the wrong order passes through no scale, and the second write restores the input */
void test_ShortInterval_Recovers(void)
{
    UserAIn_InitFrom(&ain, &(UserAIn_Config_T){ .AdcZero = 100U, .AdcMax = 900U, .Mode = USER_AIN_MODE_UNIPOLAR, });
    UserAIn_Config_Set(&ain, USER_AIN_ZERO_ADCU, 1000);
    TEST_ASSERT_EQUAL_INT32(0, Capture(&ain, 4000U));
    UserAIn_Config_Set(&ain, USER_AIN_MAX_ADCU, 4000);
    TEST_ASSERT_EQUAL_INT(USER_AIN_MODE_UNIPOLAR, state.Config.Mode);
    TEST_ASSERT_EQUAL_INT32(65535, Capture(&ain, 4000U));
}

void test_Validate_UnknownMode_Disables(void)
{
    UserAIn_InitFrom(&ain, &UNIPOLAR);
    UserAIn_Config_Set(&ain, USER_AIN_MODE, 0xFF);
    TEST_ASSERT_EQUAL_INT(USER_AIN_MODE_DISABLED, state.Config.Mode);
    TEST_ASSERT_EQUAL_INT32(0, Capture(&ain, 4095U));
}

/* A BIPOLAR calibration that leaves no interval reads 0, not the −32768 a saturated scale would give */
void test_SetAdcZero_AboveMax_ReadsZero(void)
{
    UserAIn_InitFrom(&ain, &BIPOLAR);
    UserAIn_SetAdcZero(&ain, 4000U);
    TEST_ASSERT_EQUAL_INT32(0, Capture(&ain, 0U));
    UserAIn_SetAdcZero(&ain, 2048U);
    TEST_ASSERT_EQUAL_INT32(-32768, Capture(&ain, 0U));
}

/******************************************************************************/
/*
    Zero hysteresis
*/
/******************************************************************************/
/* Thresholds 0: on at any reading off AdcZero, the behavior from before the hysteresis */
void test_Hysteresis_Zero_OnOffAdcZero(void)
{
    UserAIn_InitFrom(&ain, &UNIPOLAR);
    TEST_ASSERT_GREATER_THAN_INT32(0, Capture(&ain, 101U));
    TEST_ASSERT_TRUE(UserAIn_IsRisingEdge(&ain));
    TEST_ASSERT_EQUAL_INT32(0, Capture(&ain, 100U));
    TEST_ASSERT_TRUE(UserAIn_IsFallingEdge(&ain));
}

/*
    On 40, Off 20, from AdcZero 1000:
        1039    band, from off      off
        1040    On                  on, rising edge
        1021    band, from on       on, no edge
        1020    Off                 off, falling edge
        1039    band, from off      off
*/
void test_Hysteresis_Unipolar_Band(void)
{
    UserAIn_InitFrom(&ain, &(UserAIn_Config_T){ .AdcZero = 1000U, .AdcMax = 4000U, .Mode = USER_AIN_MODE_UNIPOLAR, .OnThreshold_Adcu = 40U, .OffThreshold_Adcu = 20U, });
    TEST_ASSERT_EQUAL_INT32(0, Capture(&ain, 1039U));
    TEST_ASSERT_GREATER_THAN_INT32(0, Capture(&ain, 1040U));
    TEST_ASSERT_TRUE(UserAIn_IsRisingEdge(&ain));
    TEST_ASSERT_GREATER_THAN_INT32(0, Capture(&ain, 1021U));
    TEST_ASSERT_FALSE(UserAIn_IsEdge(&ain));
    TEST_ASSERT_EQUAL_INT32(0, Capture(&ain, 1020U));
    TEST_ASSERT_TRUE(UserAIn_IsFallingEdge(&ain));
    TEST_ASSERT_EQUAL_INT32(0, Capture(&ain, 1039U));
}

/* Noise around AdcZero, within Off, never makes an edge */
void test_Hysteresis_RestNoise_NoEdge(void)
{
    UserAIn_InitFrom(&ain, &(UserAIn_Config_T){ .AdcZero = 1000U, .AdcMax = 4000U, .Mode = USER_AIN_MODE_UNIPOLAR, .OnThreshold_Adcu = 40U, .OffThreshold_Adcu = 20U, });
    static const uint16_t NOISE[] = { 1003U, 997U, 1012U, 988U, 1019U, 1001U, 1015U, 999U };
    for (uint8_t i = 0U; i < sizeof(NOISE) / sizeof(NOISE[0U]); i++)
    {
        TEST_ASSERT_EQUAL_INT32(0, Capture(&ain, NOISE[i]));
        TEST_ASSERT_FALSE(UserAIn_IsEdge(&ain));
    }
}

/*
    The band is on |reading − AdcZero|, on the side Value holds. On 40, Off 20, from AdcZero 2048:
        −30     band, from off              0
        −40     On                          negative
        −30     band, held                  negative
        +30     band, on the other side     0
        +40     On                          positive
*/
void test_Hysteresis_Bipolar_Sides(void)
{
    UserAIn_InitFrom(&ain, &(UserAIn_Config_T){ .AdcZero = 2048U, .AdcMax = 4000U, .Mode = USER_AIN_MODE_BIPOLAR, .OnThreshold_Adcu = 40U, .OffThreshold_Adcu = 20U, });
    TEST_ASSERT_EQUAL_INT32(0, Capture(&ain, 2018U));
    TEST_ASSERT_LESS_THAN_INT32(0, Capture(&ain, 2008U));
    TEST_ASSERT_LESS_THAN_INT32(0, Capture(&ain, 2018U));
    TEST_ASSERT_EQUAL_INT32(0, Capture(&ain, 2078U));
    TEST_ASSERT_GREATER_THAN_INT32(0, Capture(&ain, 2088U));
}

/******************************************************************************/
/*
    Filter
*/
/******************************************************************************/
/* Unit gain: a held reading settles on itself, within the truncation of 2^FILTER_SHIFT − 1 */
void test_Filter_UnitGain(void)
{
    UserAIn_InitFrom(&ainFiltered, &UNIPOLAR);
    for (uint8_t i = 0U; i < 64U; i++) { UserAIn_CaptureValue(&ainFiltered, 3000U); }
    TEST_ASSERT_UINT16_WITHIN(3U, 2998U, state.Reading_Adcu);
    TEST_ASSERT_INT32_WITHIN(64, (int32_t)(65536L * (3000 - 100) / (4095 - 100)), UserAIn_GetValue(&ainFiltered));
}

/* FILTER_SHIFT 0 is no filter */
void test_Filter_ShiftZero_Passes(void)
{
    UserAIn_InitFrom(&ain, &UNIPOLAR);
    UserAIn_CaptureValue(&ain, 3000U);
    TEST_ASSERT_EQUAL_UINT16(3000U, state.Reading_Adcu);
}

/******************************************************************************/
/*
    Edge pin
*/
/******************************************************************************/
/* DISABLED turns the edge pin off; a mode turns it back on */
void test_EdgePin_FollowsMode(void)
{
    UserAIn_InitFrom(&ainGated, &(UserAIn_Config_T){ .AdcZero = 100U, .AdcMax = 4095U, .UseEdgePin = true, .Mode = USER_AIN_MODE_DISABLED, });
    TEST_ASSERT_TRUE(UserDIn_Modal_IsDisable(&pin));
    UserAIn_Config_Set(&ainGated, USER_AIN_MODE, USER_AIN_MODE_UNIPOLAR);
    TEST_ASSERT_FALSE(UserDIn_Modal_IsDisable(&pin));
}

/******************************************************************************/
/*
    Bipolar split
*/
/******************************************************************************/
void test_BipolarAlong(void)
{
    TEST_ASSERT_EQUAL_UINT16(32768U, UserAIn_BipolarAlong(SIGN_POSITIVE, 16384));
    TEST_ASSERT_EQUAL_UINT16(0U,     UserAIn_BipolarAlong(SIGN_NEGATIVE, 16384));
    TEST_ASSERT_EQUAL_UINT16(32768U, UserAIn_BipolarAlong(SIGN_NEGATIVE, -16384));
    TEST_ASSERT_EQUAL_UINT16(65535U, UserAIn_BipolarAlong(SIGN_NEGATIVE, INT16_MIN));
    TEST_ASSERT_EQUAL_UINT16(65534U, UserAIn_BipolarAlong(SIGN_POSITIVE, INT16_MAX));
    TEST_ASSERT_EQUAL_UINT16(0U,     UserAIn_BipolarAlong(SIGN_ZERO, INT16_MAX));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_Unipolar_Map);
    RUN_TEST(test_Bipolar_Map);
    RUN_TEST(test_Disabled_ReadsZero);
    RUN_TEST(test_ConfigSet_Mode_Rescales);
    RUN_TEST(test_ShortInterval_ReadsZero);
    RUN_TEST(test_ShortInterval_Recovers);
    RUN_TEST(test_Validate_UnknownMode_Disables);
    RUN_TEST(test_SetAdcZero_AboveMax_ReadsZero);
    RUN_TEST(test_Hysteresis_Zero_OnOffAdcZero);
    RUN_TEST(test_Hysteresis_Unipolar_Band);
    RUN_TEST(test_Hysteresis_RestNoise_NoEdge);
    RUN_TEST(test_Hysteresis_Bipolar_Sides);
    RUN_TEST(test_Filter_UnitGain);
    RUN_TEST(test_Filter_ShiftZero_Passes);
    RUN_TEST(test_EdgePin_FollowsMode);
    RUN_TEST(test_BipolarAlong);
    return UNITY_END();
}
