#include "test_framework.h"
#include "mock_hal.h"

extern void run_tier1_tests(void);
extern void run_tier2_tests(void);
extern void run_tier3_tests(void);
extern void run_tier4_tests(void);

int main(void) {
    printf("=======================================================\n");
    printf(" GB8115-4 JOINT DRIVER MOTION CONTROL - E2E TEST SUITE\n");
    printf(" Offline Host Mock Test Runner (User Rule 11 Compliant)\n");
    printf("=======================================================\n");

    /* Initialize Mock Environment & Test Framework */
    mock_hal_init();
    test_framework_init();

    /* Execute All Test Tiers */
    run_tier1_tests();
    run_tier2_tests();
    run_tier3_tests();
    run_tier4_tests();

    /* Cleanup Mock Environment */
    mock_hal_cleanup();

    /* Print Summary and Return Exit Code */
    return test_framework_summary();
}
