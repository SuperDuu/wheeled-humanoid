#ifndef TEST_FRAMEWORK_H
#define TEST_FRAMEWORK_H

#include <stdio.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>

typedef struct {
    int total_tests;
    int passed_tests;
    int failed_tests;
    const char *current_test_name;
    const char *current_suite_name;
    bool test_failed;
} test_stats_t;

extern test_stats_t g_test_stats;

#define TEST_SUITE_START(suite_name) \
    do { \
        g_test_stats.current_suite_name = suite_name; \
        printf("\n=======================================================\n"); \
        printf(" RUNNING TEST SUITE: %s\n", suite_name); \
        printf("=======================================================\n"); \
    } while (0)

#define TEST_SUITE_END() \
    do { \
        printf("Finished suite: %s\n", g_test_stats.current_suite_name); \
    } while (0)

#define TEST_CASE_START(test_name) \
    do { \
        g_test_stats.current_test_name = test_name; \
        g_test_stats.total_tests++; \
        g_test_stats.test_failed = false; \
        printf("  [RUN]  %s ... ", test_name); \
        fflush(stdout); \
    } while (0)

#define TEST_FAIL(fmt, ...) \
    do { \
        g_test_stats.test_failed = true; \
        g_test_stats.failed_tests++; \
        printf("[FAIL]\n    FAILED: %s:%d: " fmt "\n", __FILE__, __LINE__, ##__VA_ARGS__); \
        return; \
    } while (0)

#define TEST_CASE_END() \
    do { \
        if (!g_test_stats.test_failed) { \
            g_test_stats.passed_tests++; \
            printf("[PASS]\n"); \
        } \
    } while (0)

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            TEST_FAIL("ASSERT_TRUE(%s) failed", #condition); \
        } \
    } while (0)

#define ASSERT_FALSE(condition) \
    do { \
        if (condition) { \
            TEST_FAIL("ASSERT_FALSE(%s) failed (was true)", #condition); \
        } \
    } while (0)

#define ASSERT_EQ(actual, expected) \
    do { \
        long long _a = (long long)(actual); \
        long long _e = (long long)(expected); \
        if (_a != _e) { \
            TEST_FAIL("ASSERT_EQ(%s, %s): actual=%lld, expected=%lld", #actual, #expected, _a, _e); \
        } \
    } while (0)

#define ASSERT_NEAR(actual, expected, tolerance) \
    do { \
        double _act = (double)(actual); \
        double _exp = (double)(expected); \
        double _tol = (double)(tolerance); \
        double _diff = fabs(_act - _exp); \
        if (_diff > _tol) { \
            TEST_FAIL("ASSERT_NEAR(%s, %s, %s): actual=%.6f, expected=%.6f, diff=%.6f > tol=%.6f", \
                      #actual, #expected, #tolerance, _act, _exp, _diff, _tol); \
        } \
    } while (0)

#define ASSERT_LE(actual, maximum) \
    do { \
        double _act = (double)(actual); \
        double _max = (double)(maximum); \
        if (_act > _max) { \
            TEST_FAIL("ASSERT_LE(%s, %s): actual=%.6f > max=%.6f", #actual, #maximum, _act, _max); \
        } \
    } while (0)

#define ASSERT_GE(actual, minimum) \
    do { \
        double _act = (double)(actual); \
        double _min = (double)(minimum); \
        if (_act < _min) { \
            TEST_FAIL("ASSERT_GE(%s, %s): actual=%.6f < min=%.6f", #actual, #minimum, _act, _min); \
        } \
    } while (0)

void test_framework_init(void);
int test_framework_summary(void);

#endif /* TEST_FRAMEWORK_H */
