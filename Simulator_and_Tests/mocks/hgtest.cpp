/**
 * @file    hgtest.cpp
 * @brief   Implementation of the tiny test helper. TEST CODE ONLY.
 */
#include "hgtest.h"

namespace hgtest {
int checks = 0;
int failures = 0;
int caseFailuresAtStart = 0;
const char* currentCase = "";
static int casesRun = 0;
static int casesFailed = 0;
}  // namespace hgtest

void runCase(const char* id, const char* input, const char* expected,
             TestFn fn) {
  hgtest::currentCase = id;
  const int before = hgtest::failures;
  const int checksBefore = hgtest::checks;
  fn();
  const bool ok = (hgtest::failures == before);
  ++hgtest::casesRun;
  if (!ok) ++hgtest::casesFailed;
  printf("  %-7s %-4s | in: %s\n          | expected: %s | checks: %d\n",
         id, ok ? "PASS" : "FAIL", input, expected,
         hgtest::checks - checksBefore);
}

int finishTests(const char* suiteName) {
  printf("\n%s: %d cases, %d failed; %d checks, %d failed\n", suiteName,
         hgtest::casesRun, hgtest::casesFailed, hgtest::checks,
         hgtest::failures);
  return hgtest::failures == 0 ? 0 : 1;
}
