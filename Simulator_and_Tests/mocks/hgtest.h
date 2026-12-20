/**
 * @file    hgtest.h
 * @brief   Tiny test helper for the PC-side firmware tests (same idea as
 *          HelioGrid_SW/tests/test_framework.h, in C++). TEST CODE ONLY.
 *
 * Every test case prints one line with an ID, the expected result, the
 * actual result and PASS/FAIL, so TEST_RESULTS.md can be filled from the
 * real output instead of by hand.
 */
#ifndef HG_TEST_H
#define HG_TEST_H

#include <math.h>
#include <stdio.h>

#include <string>

namespace hgtest {
extern int checks;
extern int failures;
extern int caseFailuresAtStart;
extern const char* currentCase;
}  // namespace hgtest

/// Plain check. `what` is a short description printed on failure.
#define CHECK(cond)                                                         \
  do {                                                                      \
    ++hgtest::checks;                                                       \
    if (!(cond)) {                                                          \
      ++hgtest::failures;                                                   \
      printf("      FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);          \
    }                                                                       \
  } while (0)

/// Check with expected/actual numbers printed on failure.
#define CHECK_EQ(actual, expected)                                          \
  do {                                                                      \
    ++hgtest::checks;                                                       \
    const double a_ = static_cast<double>(actual);                          \
    const double e_ = static_cast<double>(expected);                        \
    if (a_ != e_) {                                                         \
      ++hgtest::failures;                                                   \
      printf("      FAIL %s:%d: %s = %g, expected %g\n", __FILE__,          \
             __LINE__, #actual, a_, e_);                                    \
    }                                                                       \
  } while (0)

#define CHECK_NEAR(actual, expected, tol)                                   \
  do {                                                                      \
    ++hgtest::checks;                                                       \
    const double a_ = static_cast<double>(actual);                          \
    const double e_ = static_cast<double>(expected);                        \
    if (fabs(a_ - e_) > (tol)) {                                            \
      ++hgtest::failures;                                                   \
      printf("      FAIL %s:%d: %s = %.4f, expected %.4f +- %g\n",          \
             __FILE__, __LINE__, #actual, a_, e_, static_cast<double>(tol)); \
    }                                                                       \
  } while (0)

typedef void (*TestFn)();

/// Runs one test case: id (e.g. "FW-03"), input description, expected
/// output description, and the function holding the checks.
void runCase(const char* id, const char* input, const char* expected,
             TestFn fn);

/// Prints the totals. Returns the process exit code (0 = all passed).
int finishTests(const char* suiteName);

#endif  // HG_TEST_H
