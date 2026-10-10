#include "test_framework.h"

test_stats_t g_test_stats = {0, 0, 0, NULL, NULL, false};

void test_framework_init(void) {
    g_test_stats.total_tests = 0;
    g_test_stats.passed_tests = 0;
    g_test_stats.failed_tests = 0;
    g_test_stats.current_test_name = NULL;
    g_test_stats.current_suite_name = NULL;
    g_test_stats.test_failed = false;
}

int test_framework_summary(void) {
    printf("\n=======================================================\n");
    printf(" TEST SUITE SUMMARY\n");
    printf("=======================================================\n");
    printf(" Total Tests Run:   %d\n", g_test_stats.total_tests);
    printf(" Tests Passed:      %d\n", g_test_stats.passed_tests);
    printf(" Tests Failed:      %d\n", g_test_stats.failed_tests);
    if (g_test_stats.failed_tests == 0 && g_test_stats.total_tests > 0) {
        printf(" Status:            ALL TESTS PASSED (100%%)\n");
        printf("=======================================================\n");
        return 0;
    } else {
        printf(" Status:            FAILURES DETECTED\n");
        printf("=======================================================\n");
        return 1;
    }
}
