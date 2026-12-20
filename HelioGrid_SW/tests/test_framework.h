/**
 * @file    test_framework.h
 * @brief   A minimal unit-test helper: CHECK macros and a test runner.
 *
 * No external library is needed. Each test is a void function; a failing
 * CHECK prints the file, line and condition and the run continues, so one
 * run shows every failure. The process exit code is the number of failed
 * checks (0 = all passed), which is what "make test" looks at.
 */
#ifndef HG_TEST_FRAMEWORK_H
#define HG_TEST_FRAMEWORK_H

#include <math.h>
#include <stdio.h>

extern int g_checks;
extern int g_failures;

#define CHECK(cond)                                                        \
    do {                                                                   \
        g_checks++;                                                        \
        if (!(cond)) {                                                     \
            g_failures++;                                                  \
            printf("    FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
        }                                                                  \
    } while (0)

#define CHECK_NEAR(actual, expected, tolerance)                            \
    do {                                                                   \
        const double a_ = (double)(actual);                                \
        const double e_ = (double)(expected);                              \
        g_checks++;                                                        \
        if (fabs(a_ - e_) > (tolerance)) {                                 \
            g_failures++;                                                  \
            printf("    FAIL %s:%d: %s = %.6f, expected %.6f\n",           \
                   __FILE__, __LINE__, #actual, a_, e_);                   \
        }                                                                  \
    } while (0)

typedef void (*TestFunction)(void);
void run_test(const char *name, TestFunction fn);
#define RUN(fn) run_test(#fn, fn)

/* Test groups, one per file. */
void run_buffer_tests(void);
void run_protocol_parser_tests(void);
void run_data_tests(void);
void run_analysis_tests(void);
void run_application_tests(void);
void run_transport_tests(void);

/* A valid firmware (v1) line used by several test files. */
#define VALID_V1_LINE \
    "HG,12345,500,510,490,505,4,-3,92,88,1,6000,150,900,3700,100,370,3700,NORM,ON,OFF,SOLAR,1,0"

#endif /* HG_TEST_FRAMEWORK_H */
