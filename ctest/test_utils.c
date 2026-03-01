#include <unity.h>
#include "utils.h"

void setUp() {}
void tearDown() {}

void test_map_bounds_lower() {
    const uint16_t res = map(0, 0, 100, 8, 64);
    TEST_ASSERT_EQUAL(8, res);
}

void test_map_bounds_upper() {
    const uint16_t res = map(100, 0, 100, 8, 64);
    TEST_ASSERT_EQUAL(64, res);
}

void test_map_down() {
    const uint16_t res = map(500, 0, 1000, 0, 100);
    TEST_ASSERT_EQUAL(50, res);
}

void test_map_up() {
    const uint16_t res = map(50, 0, 100, 0, 1000);
    TEST_ASSERT_EQUAL(500, res);
}

int main(void) {
    UNITY_BEGIN();

    RUN_TEST(test_map_bounds_lower);
    RUN_TEST(test_map_bounds_upper);
    RUN_TEST(test_map_down);
    RUN_TEST(test_map_up);

    return UNITY_END();
}