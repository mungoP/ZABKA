/**
 * @file test_main.c
 * @brief Smoke test for the host test build.
 *
 * Proves the whole chain works: control/ builds with the host compiler, its
 * public header resolves, the library links into a test binary, and Unity
 * runs and reports. Real module tests follow the same layout, one folder each
 * (test_gate_driver/, test_foc_math/, ...).
 */
#include "unity.h"

#include "control/control.h"

void setUp(void) {}

void tearDown(void) {}

static void test_control_version_packs_major_minor(void)
{
    TEST_ASSERT_EQUAL_HEX16((CONTROL_VERSION_MAJOR << 8) | CONTROL_VERSION_MINOR,
                            control_version());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_control_version_packs_major_minor);
    return UNITY_END();
}
