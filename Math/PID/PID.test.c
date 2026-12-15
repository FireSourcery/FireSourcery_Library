/*
    Host unit test for PID.c, on Unity.

    Build and run from the library root:
        clang -std=c23 -O1 -fgnuc-version=4.2.1 -I. -IExternal/Unity \
            Math/PID/PID.test.c Math/PID/PID.c Math/Fixed/fixed.c External/Unity/unity.c -o Build/Test/PID.test.exe
        Build/Test/PID.test.exe

    The clamp under test is the sliding form, Docs/Decisions/0004_PiSlidingAntiWindup.md.
    The cascade tests are the speed loop's hold at the Iq loop's bound, PID_CaptureOutputHold (the 0004 amendment, form A1i).
*/
#include "Math/PID/PID.h"
#include "Math/math_general.h"
#include "unity.h"

static PID_T pid;

static const PID_Config_T CONFIG = { .SampleFreq = 20000U / 2U, .Mode = PID_MODE_PI, .Kp = 65536, .Ki = 32768, };

void setUp(void) { PID_InitFrom(&pid, &CONFIG); }
void tearDown(void) {}

/******************************************************************************/
/*
    Gains and saturation
*/
/******************************************************************************/
/* A constant error integrates the output to the band's edge */
void test_ProcPI_SaturatesAtBand(void)
{
    int16_t high = 65535U / 2U;
    PID_SetOutputLimits(&pid, -high, high);
    int16_t output = 0;
    for (long k = 0; k < 10000000L; k++) { output = PID_ProcPI(&pid, 0, 100); }
    TEST_ASSERT_EQUAL_INT16(high, output);
}

void test_PID_SetKp_Fixed32(void)
{
    PID_SetKp_Fixed32(&pid, 65536);
    TEST_ASSERT_EQUAL_UINT8(13, pid.Kp.shift);
    TEST_ASSERT_EQUAL_INT16(16384, pid.Kp.mantissa);
}

void test_PID_SetKi_Fixed32(void)
{
    pid.Config.SampleFreq = 20000;
    PID_SetKi_Fixed32(&pid, 65536);
    TEST_ASSERT_EQUAL_UINT8(13, pid.KiPerTick.shift);
    TEST_ASSERT_EQUAL_INT16(26843, pid.KiPerTick.mantissa);
}

/* +1 at OutputMax, -1 at OutputMin, 0 inside */
void test_SaturationSign_SideOfBand(void)
{
    PID_SetOutputLimits(&pid, -1000, 1000);
    PID_SetOutputState(&pid, 1000);     TEST_ASSERT_EQUAL_INT(SIGN_POSITIVE, PID_SaturationSign(&pid));
    PID_SetOutputState(&pid, -1000);    TEST_ASSERT_EQUAL_INT(SIGN_NEGATIVE, PID_SaturationSign(&pid));
    PID_SetOutputState(&pid, 999);      TEST_ASSERT_EQUAL_INT(SIGN_ZERO,     PID_SaturationSign(&pid));
    PID_SetOutputState(&pid, 0);        TEST_ASSERT_EQUAL_INT(SIGN_ZERO,     PID_SaturationSign(&pid));
}

/* The pinned side's bound drops to the lower of the present output and the realized value; the other side and side 0 leave the band */
void test_CaptureOutputHold_CapsPinnedSide(void)
{
    PID_SetOutputLimits(&pid, -1000, 1000);
    PID_SetOutputState(&pid, 600);
    PID_CaptureOutputHold(&pid, SIGN_POSITIVE, 400);    TEST_ASSERT_EQUAL_INT16(400, pid.OutputMax);    TEST_ASSERT_EQUAL_INT16(-1000, pid.OutputMin);
    PID_SetOutputLimits(&pid, -1000, 1000);
    PID_CaptureOutputHold(&pid, SIGN_POSITIVE, 800);    TEST_ASSERT_EQUAL_INT16(600, pid.OutputMax);
    PID_SetOutputLimits(&pid, -1000, 1000);
    PID_CaptureOutputHold(&pid, SIGN_POSITIVE, -5000);  TEST_ASSERT_EQUAL_INT16(-1000, pid.OutputMax);  /* within the band */
    PID_SetOutputLimits(&pid, -1000, 1000);
    PID_CaptureOutputHold(&pid, SIGN_ZERO, 0);          TEST_ASSERT_EQUAL_INT16(1000, pid.OutputMax);   TEST_ASSERT_EQUAL_INT16(-1000, pid.OutputMin);

    PID_SetOutputState(&pid, -500);
    PID_CaptureOutputHold(&pid, SIGN_NEGATIVE, -200);   TEST_ASSERT_EQUAL_INT16(-200, pid.OutputMin);   TEST_ASSERT_EQUAL_INT16(1000, pid.OutputMax);
    PID_SetOutputLimits(&pid, -1000, 1000);
    PID_CaptureOutputHold(&pid, SIGN_NEGATIVE, -800);   TEST_ASSERT_EQUAL_INT16(-500, pid.OutputMin);
}

/******************************************************************************/
/*
    Sliding clamp. Current loop defaults at 20 kHz, output band ±16384.
    Feedback holds feedback0 for 10 ticks, then decays to the setpoint by tick 50.
*/
/******************************************************************************/
static const PID_Config_T CONFIG_I = { .SampleFreq = 20000U, .Mode = PID_MODE_PI, .Kp = ACCUM32(1.0F), .Ki = ACCUM32(100.0F), };

static void InitCurrentLoop(int16_t integral)
{
    PID_InitFrom(&pid, &CONFIG_I);
    PID_SetOutputLimits(&pid, -16384, 16384);
    PID_SetOutputState(&pid, integral);
}

static int16_t OvershootFeedback(int16_t setpoint, int16_t feedback0, int k)
{
    return (k < 10) ? feedback0 : (k < 50) ? (int16_t)(feedback0 + (int32_t)(setpoint - feedback0) * (k - 10) / 40) : setpoint;
}

static int32_t Proportional(const PID_T * p_pid, int16_t feedback, int16_t setpoint) { return fract16e_mul(p_pid->Kp, (int32_t)setpoint - feedback); }

/* Saturated by a P within the band's width, the integral is band-consistent: P + I lands on the bound */
void test_SlidingClamp_BandConsistent(void)
{
    InitCurrentLoop(0);
    for (int k = 0; k <= 60; k++)
    {
        int16_t feedback = OvershootFeedback(0, 29491, k);
        int16_t output = PID_ProcPI(&pid, feedback, 0);
        if (output == pid.OutputMin) { TEST_ASSERT_EQUAL_INT32(pid.OutputMin, Proportional(&pid, feedback, 0) + PID_GetIntegral(&pid)); }
    }
}

/* The ceiling falls under a settled integral, then rises: the output leaves the ceiling at zero error, it is not held there */
void test_SlidingClamp_FallingCeilingReleases(void)
{
    InitCurrentLoop(10000);
    PID_CaptureOutputLimits(&pid, -16384, 4000);
    TEST_ASSERT_EQUAL_INT16(4000, PID_ProcPI(&pid, 0, 0));
    PID_CaptureOutputLimits(&pid, -16384, 9000);
    TEST_ASSERT_LESS_THAN_INT16(9000, PID_ProcPI(&pid, 0, 0));
}

/* |error| near 2.0 at Kp 1.0: the bounds exceed int16 ahead of the shift */
void test_SlidingClamp_NoOverflow(void)
{
    InitCurrentLoop(0);
    for (int k = 0; k <= 60; k++)
    {
        int16_t output = PID_ProcPI(&pid, OvershootFeedback(-29491, 32767, k), -29491);
        TEST_ASSERT_INT32_WITHIN(1L << 30, 0, pid.IntegralAccum);
        TEST_ASSERT_TRUE(math_is_in_range(output, pid.OutputMin, pid.OutputMax));
    }
}

/* Per-cycle band dip, closed loop: the dip erases the integral, which recovers at the Ki rate (0004's accepted cost) */
void test_SlidingClamp_LimitDip(void)
{
    InitCurrentLoop(10000);
    int32_t y = 10000;
    for (int k = 0; k < 2000; k++)
    {
        PID_CaptureOutputLimits(&pid, -16384, (k < 200) ? 4000 : 16384);
        y += (PID_ProcPI(&pid, (int16_t)y, 10000) - y) / 16;
        if (k == 199) { TEST_ASSERT_LESS_THAN_INT32(4000, PID_GetIntegral(&pid)); }
    }
    TEST_ASSERT_INT32_WITHIN(500, 10000, y);
}

/* Random inputs and per-cycle bands: the accumulator stays within int16 << 15, the output within the band */
void test_SlidingClamp_Invariants(void)
{
    InitCurrentLoop(0);
    uint32_t seed = 1U;
    for (long k = 0; k < 1000000; k++)
    {
        seed = seed * 1664525U + 1013904223U;
        int16_t a = (int16_t)(seed >> 16);
        seed = seed * 1664525U + 1013904223U;
        int16_t b = (int16_t)(seed >> 16);
        PID_CaptureOutputLimits(&pid, math_min(a, b), math_max(a, b));
        seed = seed * 1664525U + 1013904223U;
        int16_t output = PID_ProcPI(&pid, (int16_t)(seed >> 16), (int16_t)seed);
        TEST_ASSERT_INT32_WITHIN(1L << 30, 0, pid.IntegralAccum);
        TEST_ASSERT_TRUE(math_is_in_range(output, math_min(a, b), math_max(a, b)));
    }
}

/******************************************************************************/
/*
    Cascade over a toy plant. The outer PI (speed, 1 kHz, the speed loop's Kp 0.1, Ki 2.0) sets the request
    of the inner PI (current, 10 kHz), whose output (voltage) drives a first-order current against a back-emf w/2.
    The inner band ±vMax sets the top speed: at vMax 9000, w 16000 with i = w/16 against friction.
    The outer band ±16000 stands for the current limits, resolved each tick as _Motor_ApplyILimits does.
*/
/******************************************************************************/
static const PID_Config_T CONFIG_OUTER = { .SampleFreq = 1000U, .Mode = PID_MODE_PI, .Kp = ACCUM32(0.1F), .Ki = ACCUM32(2.0F), };
static const PID_Config_T CONFIG_INNER = { .SampleFreq = 10000U, .Mode = PID_MODE_PI, .Kp = ACCUM32(1.0F), .Ki = ACCUM32(100.0F), };

#define OUTER_LIMIT     (16000)
#define INNER_PER_OUTER (10)
#define V_PINNED        (9000)  /* top speed 16000 */
#define V_HEADROOM      (16000) /* top speed 28444 */

static struct { PID_T Outer; PID_T Inner; int32_t W; int32_t I; } cascade; /* W, I: speed and current, Q8 */

static int16_t CascadeSpeed(void) { return (int16_t)(cascade.W >> 8); }
static int16_t CascadeCurrent(void) { return (int16_t)(cascade.I >> 8); }

static void Cascade_Init(void)
{
    PID_InitFrom(&cascade.Outer, &CONFIG_OUTER);
    PID_InitFrom(&cascade.Inner, &CONFIG_INNER);
    cascade.W = 0;
    cascade.I = 0;
}

/* One outer tick. Held: on the side the inner PI is pinned, the request stops at the current it delivers */
static void Cascade_Step(int16_t wReq, int16_t vMax, bool hold)
{
    PID_SetOutputLimits(&cascade.Outer, -OUTER_LIMIT, OUTER_LIMIT);
    if (hold == true) { PID_CaptureOutputHold(&cascade.Outer, PID_SaturationSign(&cascade.Inner), CascadeCurrent()); }
    int16_t iReq = PID_ProcPI(&cascade.Outer, CascadeSpeed(), wReq);

    for (int k = 0; k < INNER_PER_OUTER; k++)
    {
        PID_CaptureOutputLimits(&cascade.Inner, -vMax, vMax);
        int32_t u = PID_ProcPI(&cascade.Inner, CascadeCurrent(), iReq);
        cascade.I += ((u << 8) - cascade.W / 2 - cascade.I) / 4;
        cascade.W += (cascade.I - cascade.W / 16) / 32;
    }
}

/*
    Request above the top speed for 3 s (the inner PI pins at 76 ms): returns the largest excess of the request over the current from 1 s on.
    Not from the pin's onset: the first held tick zeroes the inner PI's error, and its integral, dragged by its own sliding clamp while
    saturated, lets the current dip for about 15 ticks (1375 -> 941) while the request climbs back to it.
*/
static int32_t Cascade_RunPinned(bool hold)
{
    bool pinned = false;
    int32_t excess = 0;
    for (int k = 0; k < 3000; k++)
    {
        Cascade_Step(20000, V_PINNED, hold);
        if (PID_SaturationSign(&cascade.Inner) == SIGN_POSITIVE) { pinned = true; }
        if (k >= 1000) { excess = math_max(excess, (int32_t)PID_GetOutput(&cascade.Outer) - CascadeCurrent()); }
    }
    TEST_ASSERT_TRUE(pinned);
    return excess;
}

/* The failing case: with nothing passed up, the request winds to its limit while the current stays at the friction level */
void test_Cascade_WindsUpWithoutHold(void)
{
    Cascade_Init();
    Cascade_RunPinned(false);
    TEST_ASSERT_EQUAL_INT16(OUTER_LIMIT, PID_GetOutput(&cascade.Outer));
    TEST_ASSERT_LESS_THAN_INT16(2000, CascadeCurrent());
}

/* Held, the request does not accumulate: it stays within 1 % of the limit of the current the inner loop delivers */
void test_Cascade_HoldTracksCurrent(void)
{
    Cascade_Init();
    TEST_ASSERT_LESS_OR_EQUAL_INT32(OUTER_LIMIT / 100, Cascade_RunPinned(true));
}

/* Headroom returns (field weakening, the bus rising): returns the speed's largest overshoot past the 20000 request over the next 3 s */
static int32_t Cascade_RunRelease(bool hold)
{
    int32_t overshoot = 0;
    for (int k = 0; k < 3000; k++)
    {
        Cascade_Step(20000, V_HEADROOM, hold);
        overshoot = math_max(overshoot, (int32_t)CascadeSpeed() - 20000);
    }
    return overshoot;
}

void test_Cascade_OvershootsWithoutHold(void)
{
    Cascade_Init();
    Cascade_RunPinned(false);
    TEST_ASSERT_GREATER_THAN_INT32(2000, Cascade_RunRelease(false));
}

/* Held, the release is a plain step: within 1 % of the request of the overshoot of an unpinned step 16000 -> 20000, and it settles */
void test_Cascade_HoldReleasesAsPlainStep(void)
{
    Cascade_Init();
    for (int k = 0; k < 3000; k++) { Cascade_Step(16000, V_HEADROOM, false); }
    int32_t plain = Cascade_RunRelease(false);
    Cascade_Init();
    Cascade_RunPinned(true);
    TEST_ASSERT_LESS_OR_EQUAL_INT32(plain + 200, Cascade_RunRelease(true));
    TEST_ASSERT_INT32_WITHIN(200, 20000, CascadeSpeed());
}

/* The request drops below the top speed (the hub motor's row 4): returns the ticks until the speed is within 1 % of 15000 */
static int Cascade_RunPullDown(bool hold)
{
    for (int k = 0; k < 10000; k++)
    {
        Cascade_Step(15000, V_PINNED, hold);
        if (math_abs((int32_t)CascadeSpeed() - 15000) < 150) { return k; }
    }
    return 10000;
}

void test_Cascade_PullDownStallsWithoutHold(void)
{
    Cascade_Init();
    Cascade_RunPinned(false);
    TEST_ASSERT_GREATER_THAN_INT(2000, Cascade_RunPullDown(false));
}

/* Held, the speed reaches the lower request within 0.5 s */
void test_Cascade_HoldPullsDown(void)
{
    Cascade_Init();
    Cascade_RunPinned(true);
    TEST_ASSERT_LESS_THAN_INT(500, Cascade_RunPullDown(true));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_ProcPI_SaturatesAtBand);
    RUN_TEST(test_PID_SetKp_Fixed32);
    RUN_TEST(test_PID_SetKi_Fixed32);
    RUN_TEST(test_SaturationSign_SideOfBand);
    RUN_TEST(test_CaptureOutputHold_CapsPinnedSide);
    RUN_TEST(test_SlidingClamp_BandConsistent);
    RUN_TEST(test_SlidingClamp_FallingCeilingReleases);
    RUN_TEST(test_SlidingClamp_NoOverflow);
    RUN_TEST(test_SlidingClamp_LimitDip);
    RUN_TEST(test_SlidingClamp_Invariants);
    RUN_TEST(test_Cascade_WindsUpWithoutHold);
    RUN_TEST(test_Cascade_HoldTracksCurrent);
    RUN_TEST(test_Cascade_OvershootsWithoutHold);
    RUN_TEST(test_Cascade_HoldReleasesAsPlainStep);
    RUN_TEST(test_Cascade_PullDownStallsWithoutHold);
    RUN_TEST(test_Cascade_HoldPullsDown);
    return UNITY_END();
}
