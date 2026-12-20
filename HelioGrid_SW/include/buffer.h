/**
 * @file    buffer.h
 * @brief   The three hand-written buffers of the application.
 *
 *  1. ReceiveBuffer  - ring (circular) buffer of raw bytes from the port.
 *  2. LineAssembler  - message assembly buffer: collects bytes until '\n'
 *                      and hands out one complete line at a time.
 *  3. HistoryBuffer  - ring buffer of the most recent valid samples.
 *
 * All three use fixed-size arrays inside the struct: no malloc, no free,
 * so there is nothing to leak. Whoever declares the struct owns the memory;
 * its lifetime is the lifetime of that variable. In this program they all
 * live inside the Application struct (see application.h).
 *
 * How a ring buffer works (ReceiveBuffer and HistoryBuffer):
 *
 *     index:   0   1   2   3   4   5   6   7        capacity = 8
 *            [   | C | D | E |   |   |   |   ]      count    = 3
 *                  ^tail       ^head
 *
 *  - "head" is where the NEXT item will be written.
 *  - "tail" is the OLDEST item (the next one to read).
 *  - Both indices move forward and wrap from capacity-1 back to 0 using
 *    "index = (index + 1) % capacity". So the array is used as a circle and
 *    nothing ever has to be shifted.
 *  - "count" tells empty (0) and full (capacity) apart; without it, both
 *    cases would have head == tail.
 */
#ifndef HG_BUFFER_H
#define HG_BUFFER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "config.h"
#include "system_state.h"

/* ======================================================================== */
/* 1. Receive buffer (raw bytes)                                             */
/* ======================================================================== */
typedef struct {
    uint8_t  data[HG_RX_BUFFER_CAPACITY];
    size_t   head;            /* next write position                */
    size_t   tail;            /* oldest unread byte                 */
    size_t   count;           /* bytes currently stored             */
    uint32_t overflow_bytes;  /* bytes dropped because buffer full  */
} ReceiveBuffer;

void   rx_buffer_init(ReceiveBuffer *rb);
size_t rx_buffer_capacity(const ReceiveBuffer *rb);
size_t rx_buffer_count(const ReceiveBuffer *rb);
size_t rx_buffer_free(const ReceiveBuffer *rb);

/** Copies up to len bytes in. Bytes that do not fit are DROPPED (never
 *  written outside the array) and counted in overflow_bytes.
 *  @return number of bytes actually stored. */
size_t rx_buffer_write(ReceiveBuffer *rb, const uint8_t *src, size_t len);

/** Removes the oldest byte. @return false when the buffer is empty. */
bool   rx_buffer_read_byte(ReceiveBuffer *rb, uint8_t *out);

/* ======================================================================== */
/* 2. Message assembly buffer (bytes -> lines)                               */
/* ======================================================================== */
typedef enum {
    HG_ASM_NONE = 0,   /* byte stored, line not complete yet              */
    HG_ASM_LINE_READY, /* a complete line is in assembler->line           */
    HG_ASM_LINE_TOO_LONG /* a line longer than HG_LINE_MAX was dropped    */
} HgAssembleResult;

typedef struct {
    char   line[HG_LINE_MAX + 1]; /* +1 for the terminating '\0'           */
    size_t length;                /* characters stored (without '\0')      */
    bool   discarding;            /* true while skipping an over-long line */
    bool   ready;                 /* line[] holds a finished line          */
} LineAssembler;

void line_assembler_init(LineAssembler *la);

/** Feeds one byte. '\r' is ignored, '\n' ends a line.
 *  When the result is HG_ASM_LINE_READY, la->line is a valid C string that
 *  stays unchanged until the next call. */
HgAssembleResult line_assembler_feed(LineAssembler *la, uint8_t byte);

/* ======================================================================== */
/* 3. Circular history buffer (validated samples)                            */
/* ======================================================================== */
typedef struct {
    TelemetrySample items[HG_HISTORY_CAPACITY];
    size_t          head;   /* next write position                 */
    size_t          count;  /* valid items, at most the capacity   */
    uint32_t        total_pushed;
} HistoryBuffer;

void   history_init(HistoryBuffer *hb);
size_t history_count(const HistoryBuffer *hb);
size_t history_capacity(const HistoryBuffer *hb);

/** Stores a copy of *sample. When full, the OLDEST sample is overwritten. */
void   history_push(HistoryBuffer *hb, const TelemetrySample *sample);

/** Chronological access: index 0 = oldest, count-1 = newest.
 *  @return pointer INTO the buffer (valid until the next push), or NULL
 *          when index is out of range. */
const TelemetrySample *history_get(const HistoryBuffer *hb, size_t index);

/** @return the newest sample, or NULL when empty. */
const TelemetrySample *history_latest(const HistoryBuffer *hb);

void   history_clear(HistoryBuffer *hb);

#endif /* HG_BUFFER_H */
