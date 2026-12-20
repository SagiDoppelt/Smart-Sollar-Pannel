/**
 * @file    buffer.c
 * @brief   Receive ring buffer, line assembler and sample history.
 *
 * Memory safety rule used in this file: every array write is preceded by a
 * check that the index is smaller than the array size. Indices are always
 * reduced with "% capacity", so they can never leave the array.
 */
#include "buffer.h"

#include <string.h>

/* ======================================================================== */
/* 1. Receive buffer                                                         */
/* ======================================================================== */

void rx_buffer_init(ReceiveBuffer *rb)
{
    /* memset sets every byte of the struct to 0: indices, count, data. */
    memset(rb, 0, sizeof(*rb));
}

size_t rx_buffer_capacity(const ReceiveBuffer *rb)
{
    /* sizeof on the array member gives its size in bytes = capacity. */
    return sizeof(rb->data);
}

size_t rx_buffer_count(const ReceiveBuffer *rb) { return rb->count; }

size_t rx_buffer_free(const ReceiveBuffer *rb)
{
    return rx_buffer_capacity(rb) - rb->count;
}

size_t rx_buffer_write(ReceiveBuffer *rb, const uint8_t *src, size_t len)
{
    const size_t capacity = rx_buffer_capacity(rb);
    size_t stored = 0;

    if (src == NULL) {
        return 0;
    }

    /* Copy byte by byte. Simple and obviously correct; at 11.5 kB/s the
     * speed of a block copy is not needed. */
    while (stored < len && rb->count < capacity) {
        rb->data[rb->head] = src[stored];
        rb->head = (rb->head + 1u) % capacity;  /* wrap to 0 at the end */
        rb->count++;
        stored++;
    }

    /* Whatever did not fit is dropped on purpose: the alternative would be
     * overwriting unread bytes, which corrupts lines in the middle. A lost
     * tail only damages the current line, which the parser then rejects. */
    if (stored < len) {
        rb->overflow_bytes += (uint32_t)(len - stored);
    }
    return stored;
}

bool rx_buffer_read_byte(ReceiveBuffer *rb, uint8_t *out)
{
    if (rb->count == 0u) {
        return false;
    }
    *out = rb->data[rb->tail];
    rb->tail = (rb->tail + 1u) % rx_buffer_capacity(rb);
    rb->count--;
    return true;
}

/* ======================================================================== */
/* 2. Line assembler                                                         */
/* ======================================================================== */

void line_assembler_init(LineAssembler *la)
{
    memset(la, 0, sizeof(*la));
}

HgAssembleResult line_assembler_feed(LineAssembler *la, uint8_t byte)
{
    /* A finished line stays readable until the next byte arrives. */
    if (la->ready) {
        la->ready  = false;
        la->length = 0;
        la->line[0] = '\0';
    }

    if (byte == '\r') {
        return HG_ASM_NONE;  /* accept both "\n" and "\r\n" endings */
    }

    if (byte == '\n') {
        if (la->discarding) {
            /* End of an over-long line: report it once and start fresh. */
            la->discarding = false;
            la->length     = 0;
            la->line[0]    = '\0';
            return HG_ASM_LINE_TOO_LONG;
        }
        la->line[la->length] = '\0';  /* length <= HG_LINE_MAX, in bounds */
        la->ready = true;
        return HG_ASM_LINE_READY;
    }

    if (la->discarding) {
        return HG_ASM_NONE;  /* skip bytes until the next '\n' */
    }

    if (la->length < HG_LINE_MAX) {
        la->line[la->length] = (char)byte;
        la->length++;
    } else {
        /* No room left: the line is longer than any valid message.
         * Drop it completely instead of passing on half a message. */
        la->discarding = true;
        la->length     = 0;
        la->line[0]    = '\0';
    }
    return HG_ASM_NONE;
}

/* ======================================================================== */
/* 3. History buffer                                                         */
/* ======================================================================== */

void history_init(HistoryBuffer *hb)
{
    memset(hb, 0, sizeof(*hb));
}

size_t history_count(const HistoryBuffer *hb) { return hb->count; }

size_t history_capacity(const HistoryBuffer *hb)
{
    /* Number of elements = total bytes / bytes per element. */
    return sizeof(hb->items) / sizeof(hb->items[0]);
}

void history_push(HistoryBuffer *hb, const TelemetrySample *sample)
{
    const size_t capacity = history_capacity(hb);

    hb->items[hb->head] = *sample;            /* struct copy by value */
    hb->head = (hb->head + 1u) % capacity;
    if (hb->count < capacity) {
        hb->count++;
    }
    /* When the buffer was already full, head has just moved onto the oldest
     * item, so the oldest item is the one that will be overwritten next. */
    hb->total_pushed++;
}

const TelemetrySample *history_get(const HistoryBuffer *hb, size_t index)
{
    const size_t capacity = history_capacity(hb);
    size_t oldest;

    if (index >= hb->count) {
        return NULL;
    }
    /* The oldest item sits "count" places behind head. Adding capacity
     * before subtracting keeps the value positive (size_t is unsigned). */
    oldest = (hb->head + capacity - hb->count) % capacity;

    /* &array[i] is the address of element i. Returning a const pointer lets
     * the caller read the sample without copying it, but not change it. */
    return &hb->items[(oldest + index) % capacity];
}

const TelemetrySample *history_latest(const HistoryBuffer *hb)
{
    if (hb->count == 0u) {
        return NULL;
    }
    return history_get(hb, hb->count - 1u);
}

void history_clear(HistoryBuffer *hb)
{
    hb->head  = 0;
    hb->count = 0;
}
