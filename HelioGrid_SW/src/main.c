/**
 * @file    main.c
 * @brief   Program entry point: options, one Application, run, clean up.
 *
 * main() is deliberately short; all the work is in application.c.
 */
#include <stdio.h>
#include <stdlib.h>

#include "application.h"
#include "platform.h"
#include "serial.h"

static int list_ports(void)
{
    char   names[64][HG_PORT_NAME_MAX];
    size_t n = serial_list_ports(names, 64);
    size_t i;

    if (n == 0u) {
        printf("No COM ports found. Is the Arduino plugged in and the CH340 "
               "driver installed?\n");
        return 1;
    }
    printf("COM ports on this PC:\n");
    for (i = 0; i < n; ++i) {
        printf("  %s\n", names[i]);
    }
    return 0;
}

int main(int argc, char **argv)
{
    AppOptions   options;
    Application *app;
    char         error[256] = "";
    int          exit_code;

    app_default_options(&options);
    switch (app_parse_args(argc, argv, &options, error, sizeof(error))) {
    case HG_ARGS_HELP:
        app_print_usage(stdout, "heliogrid.exe");
        return 0;
    case HG_ARGS_ERROR:
        fprintf(stderr, "Error: %s\n\n", error);
        app_print_usage(stderr, "heliogrid.exe");
        return 2;
    case HG_ARGS_OK:
        break;
    }

    if (options.list_ports) {
        return list_ports();
    }

    /* One heap allocation for the whole application (~100 kB): too big for
     * the stack, and calloc also sets every byte to zero. */
    app = calloc(1, sizeof(*app));
    if (app == NULL) {
        fprintf(stderr, "Error: out of memory\n");
        return 1;
    }

    if (!app_init(app, &options, platform_time_ms(), error, sizeof(error))) {
        fprintf(stderr, "Error: %s\n", error);
        free(app);
        return 1;
    }

    exit_code = app_run(app);
    app_shutdown(app);
    free(app);   /* matches the calloc above: nothing else was allocated */
    return exit_code;
}
