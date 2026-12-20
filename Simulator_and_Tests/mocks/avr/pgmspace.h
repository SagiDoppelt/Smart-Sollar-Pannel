/**
 * @file    avr/pgmspace.h  (PC MOCK)
 * @brief   On the AVR, PROGMEM data lives in Flash and needs special read
 *          functions. On the PC there is one address space, so every macro
 *          maps to the normal C function. TEST CODE ONLY.
 */
#ifndef HG_MOCK_PGMSPACE_H
#define HG_MOCK_PGMSPACE_H

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define PROGMEM
#define PSTR(s) (s)
#define pgm_read_byte(addr) (*reinterpret_cast<const uint8_t*>(addr))
#define strcmp_P(a, b) strcmp((a), (b))
#define strncpy_P(d, s, n) strncpy((d), (s), (n))
#define snprintf_P snprintf

#endif  // HG_MOCK_PGMSPACE_H
