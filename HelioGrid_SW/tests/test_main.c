/**
 * @file    test_main.c
 * @brief   Runs every test group and reports the totals.
 */
#include "test_framework.h"

int g_checks   = 0;
int g_failures = 0;

void run_test(const char *name, TestFunction fn)
{
    const int failures_before = g_failures;
    fn();
    printf("  %-48s %s\n", name, g_failures == failures_before ? "ok" : "FAILED");
}

int main(void)
{
    printf("HelioGrid PC software - unit and integration tests\n");
    printf("[buffers]\n");              run_buffer_tests();
    printf("[protocol + parser]\n");    run_protocol_parser_tests();
    printf("[data manager + logger]\n"); run_data_tests();
    printf("[energy + PID analysis]\n"); run_analysis_tests();
    printf("[application + integration]\n"); run_application_tests();
    printf("[replay transport, link, dashboard]\n"); run_transport_tests();

    printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
