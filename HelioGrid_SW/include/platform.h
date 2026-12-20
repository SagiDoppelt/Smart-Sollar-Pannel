/**
 * @file    platform.h
 * @brief   The few operating-system services the application needs besides
 *          the serial port: a clock, a short sleep and console keyboard /
 *          colour support.
 *
 * Together with serial.c, platform.c is the only file that includes
 * windows.h. Keeping these four functions apart from the serial module keeps
 * serial.c focused on the COM port (single responsibility), while every
 * other module stays plain, portable C11.
 */
#ifndef HG_PLATFORM_H
#define HG_PLATFORM_H

#include <stdbool.h>
#include <stdint.h>

/** Wall-clock time in ms since 1970-01-01 UTC (C11 timespec_get). */
uint64_t platform_time_ms(void);

/** Pauses the calling thread for about ms milliseconds. */
void platform_sleep_ms(uint32_t ms);

/** Enables ANSI colour/cursor codes in the Windows console.
 *  @return false if the console does not support them. */
bool platform_console_init(void);

/** @return a pressed key without waiting, or -1 when no key is pressed. */
int platform_poll_key(void);

#endif /* HG_PLATFORM_H */
