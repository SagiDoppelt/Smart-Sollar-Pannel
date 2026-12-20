/**
 * @file    platform.c
 * @brief   OS services: clock, sleep, console. See platform.h.
 */
#include "platform.h"

#include <time.h>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <conio.h>
#else
#include <unistd.h>
#endif

uint64_t platform_time_ms(void)
{
    struct timespec ts;
    /* timespec_get is standard C11: seconds + nanoseconds since 1970. */
    if (timespec_get(&ts, TIME_UTC) != TIME_UTC) {
        return 0;
    }
    return (uint64_t)ts.tv_sec * 1000u + (uint64_t)(ts.tv_nsec / 1000000L);
}

#ifdef _WIN32

void platform_sleep_ms(uint32_t ms) { Sleep(ms); }

bool platform_console_init(void)
{
    HANDLE out = GetStdHandle(STD_OUTPUT_HANDLE);
    DWORD  mode = 0;

    SetConsoleOutputCP(CP_UTF8);
    if (out == INVALID_HANDLE_VALUE || !GetConsoleMode(out, &mode)) {
        return false;  /* output redirected to a file: no console */
    }
    /* ENABLE_VIRTUAL_TERMINAL_PROCESSING (0x0004) turns on ANSI codes such
     * as "\x1b[H" (cursor home) in the classic Windows console. */
    return SetConsoleMode(out, mode | 0x0004) != 0;
}

int platform_poll_key(void)
{
    /* _kbhit() checks for a key without blocking; _getch() then reads it. */
    if (_kbhit()) {
        return _getch();
    }
    return -1;
}

#else

void platform_sleep_ms(uint32_t ms) { usleep((useconds_t)ms * 1000u); }
bool platform_console_init(void) { return true; }
int  platform_poll_key(void) { return -1; }

#endif
