#include "../unity/unity.h"
#include "Math/Fixed/fract16.h"
#include "Motor/Motor/Math/math_foc.h"

#include <stdio.h>
#include <time.h>

void setUp(void) {
    // Set up code if needed
}

void tearDown(void) {
    // Tear down code if needed
}

void test_fract16_sin(void) {
    angle16_t angle = 0x0000; // 0 degrees
    fract16_t expected = 0;
    TEST_ASSERT_EQUAL_INT16(expected, fract16_sin(angle));

    angle = 0x4000; // 90 degrees
    expected = 32767;
    TEST_ASSERT_EQUAL_INT16(expected, fract16_sin(angle));

    angle = 0x8000; // 180 degrees
    expected = 0;
    TEST_ASSERT_EQUAL_INT16(expected, fract16_sin(angle));

    angle = 0xC000; // 270 degrees
    expected = -32767;
    TEST_ASSERT_EQUAL_INT16(expected, fract16_sin(angle));
}

void test_fract16_cos(void) {
    angle16_t angle = 0x0000; // 0 degrees
    fract16_t expected = 32767;
    TEST_ASSERT_EQUAL_INT16(expected, fract16_cos(angle));

    angle = 0x4000; // 90 degrees
    expected = 0;
    TEST_ASSERT_EQUAL_INT16(expected, fract16_cos(angle));

    angle = 0x8000; // 180 degrees
    expected = -32767;
    TEST_ASSERT_EQUAL_INT16(expected, fract16_cos(angle));

    angle = 0xC000; // 270 degrees
    expected = 0;
    TEST_ASSERT_EQUAL_INT16(expected, fract16_cos(angle));
}

void test_fract16_vector(void) {
    fract16_t cos, sin;
    angle16_t angle = 0x4000; // 90 degrees
    fract16_vector(&cos, &sin, angle);
    TEST_ASSERT_EQUAL_INT16(0, cos);
    TEST_ASSERT_EQUAL_INT16(32767, sin);
}

void test_fract16_vector_magnitude(void) {
    fract16_t x = 32767;
    fract16_t y = 0;
    uint16_t expected = 32767;
    TEST_ASSERT_EQUAL_UINT16(expected, fract16_vector_magnitude(x, y));

    x = 32767;
    y = 32767;
    expected = 46340; // sqrt(32767^2 + 32767^2)
    TEST_ASSERT_EQUAL_UINT16(expected, fract16_vector_magnitude(x, y));
}

// void test_fract16_vector_limit(void) {
//     fract16_t x = 32767;
//     fract16_t y = 32767;
//     fract16_t magnitudeMax = 32767;
//     uint16_t expected = 46340; // sqrt(32767^2 + 32767^2)
//     TEST_ASSERT_EQUAL_UINT16(expected, fract16_vector_limit(&x, &y, magnitudeMax));
//     TEST_ASSERT_EQUAL_INT16(23170, x); // 32767 * sqrt(2) / 2
//     TEST_ASSERT_EQUAL_INT16(23170, y); // 32767 * sqrt(2) / 2
// }

void test_fract16_vector_limit(void) {
    fract16_t d = 32767/3;
    fract16_t q = 32767;
    fract16_t magnitudeMax = 32767;
    uint16_t expected = 46340; // sqrt(32767^2 + 32767^2)

    printf("sqrt: %d\n", fixed_sqrt(32767*32767 + 32767*32767));

    printf("magnitude: %d\n", fract16_vector_magnitude(d, q));

    int32_t scalar = fract16_vector_norm(d, q, magnitudeMax);
    printf("scalar: %d\n", scalar);
    // fract16_vector_limit(&d, &q, magnitudeMax);
    foc_circle_limit(&d, &q, magnitudeMax, FRACT16_1_DIV_2);

    printf("d: %d\n", d);
    printf("q: %d\n", q);
    // printf("scalar: %d\n", scalar);
    printf("limited magnitude: %d\n", fract16_vector_magnitude(d, q));

    // TEST_ASSERT_EQUAL_UINT16(expected, fract16_vector_limit(&x, &y, magnitudeMax));
    // TEST_ASSERT_EQUAL_INT16(23170, x); // 32767 * sqrt(2) / 2
    // TEST_ASSERT_EQUAL_INT16(23170, y); // 32767 * sqrt(2) / 2
}

void test_fract16_atan2(void) {
    fract16_t y = 32767;
    fract16_t x = 32767;
    angle16_t expected = 0x2000; // 45 degrees
    TEST_ASSERT_EQUAL_INT16(expected, fract16_atan2(y, x));

    y = 32767;
    x = -32767;
    expected = 0x6000; // 135 degrees
    TEST_ASSERT_EQUAL_INT16(expected, fract16_atan2(y, x));

    y = -32767;
    x = -32767;
    expected = 0xA000; // 225 degrees
    TEST_ASSERT_EQUAL_INT16(expected, fract16_atan2(y, x));

    y = -32767;
    x = 32767;
    expected = 0xE000; // 315 degrees
    TEST_ASSERT_EQUAL_INT16(expected, fract16_atan2(y, x));
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_fract16_sin);
    RUN_TEST(test_fract16_cos);
    RUN_TEST(test_fract16_vector);
    RUN_TEST(test_fract16_vector_magnitude);
    RUN_TEST(test_fract16_vector_limit);
    RUN_TEST(test_fract16_atan2);

    return UNITY_END();
}