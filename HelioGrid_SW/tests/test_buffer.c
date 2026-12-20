/**
 * @file    test_buffer.c
 * @brief   Receive buffer, line assembler and history buffer.
 */
#include <stdlib.h>
#include <string.h>

#include "buffer.h"
#include "test_framework.h"

static void test_rx_starts_empty(void)
{
    ReceiveBuffer rb;
    uint8_t b = 0;
    rx_buffer_init(&rb);
    CHECK(rx_buffer_count(&rb) == 0u);
    CHECK(rx_buffer_capacity(&rb) == HG_RX_BUFFER_CAPACITY);
    CHECK(rx_buffer_free(&rb) == HG_RX_BUFFER_CAPACITY);
    CHECK(!rx_buffer_read_byte(&rb, &b));
}

static void test_rx_fifo_order(void)
{
    ReceiveBuffer rb;
    const uint8_t data[] = {1, 2, 3, 4, 5};
    uint8_t b = 0;
    size_t i;
    rx_buffer_init(&rb);
    CHECK(rx_buffer_write(&rb, data, sizeof(data)) == sizeof(data));
    for (i = 0; i < sizeof(data); ++i) {
        CHECK(rx_buffer_read_byte(&rb, &b));
        CHECK(b == data[i]);
    }
    CHECK(rx_buffer_count(&rb) == 0u);
}

static void test_rx_wraparound(void)
{
    /* Fill most of the ring, empty it, then write across the array end. */
    static ReceiveBuffer rb;
    static uint8_t block[3000];
    uint8_t b = 0;
    size_t i;
    bool ok = true;

    rx_buffer_init(&rb);
    for (i = 0; i < sizeof(block); ++i) block[i] = (uint8_t)i;
    rx_buffer_write(&rb, block, sizeof(block));
    for (i = 0; i < sizeof(block); ++i) rx_buffer_read_byte(&rb, &b);
    CHECK(rb.tail == 3000u);

    for (i = 0; i < sizeof(block); ++i) block[i] = (uint8_t)(i * 7u);
    CHECK(rx_buffer_write(&rb, block, sizeof(block)) == sizeof(block));
    CHECK(rb.head == (3000u + 3000u) % HG_RX_BUFFER_CAPACITY);  /* wrapped */
    for (i = 0; i < sizeof(block); ++i) {
        rx_buffer_read_byte(&rb, &b);
        if (b != block[i]) ok = false;
    }
    CHECK(ok);
}

static void test_rx_overflow_is_safe(void)
{
    static ReceiveBuffer rb;
    static uint8_t big[HG_RX_BUFFER_CAPACITY + 100u];
    rx_buffer_init(&rb);
    memset(big, 'A', sizeof(big));
    CHECK(rx_buffer_write(&rb, big, sizeof(big)) == HG_RX_BUFFER_CAPACITY);
    CHECK(rb.overflow_bytes == 100u);
    CHECK(rx_buffer_free(&rb) == 0u);
    CHECK(rx_buffer_write(&rb, big, 1) == 0u);  /* still full */
    CHECK(rb.overflow_bytes == 101u);
    CHECK(rx_buffer_write(&rb, NULL, 5) == 0u);
}

/** Feeds a whole string; returns how many lines became ready and copies the
 *  last one into last. */
static int feed_string(LineAssembler *la, const char *text, char *last,
                       size_t last_size, int *too_long)
{
    int ready = 0;
    size_t i;
    for (i = 0; text[i] != '\0'; ++i) {
        const HgAssembleResult r = line_assembler_feed(la, (uint8_t)text[i]);
        if (r == HG_ASM_LINE_READY) {
            ready++;
            snprintf(last, last_size, "%s", la->line);
        } else if (r == HG_ASM_LINE_TOO_LONG && too_long != NULL) {
            (*too_long)++;
        }
    }
    return ready;
}

static void test_assembler_basic_and_crlf(void)
{
    LineAssembler la;
    char last[HG_LINE_MAX + 1] = "";
    line_assembler_init(&la);
    CHECK(feed_string(&la, "PONG\n", last, sizeof(last), NULL) == 1);
    CHECK(strcmp(last, "PONG") == 0);
    CHECK(feed_string(&la, "HELLO\r\n", last, sizeof(last), NULL) == 1);
    CHECK(strcmp(last, "HELLO") == 0);  /* '\r' removed */
    CHECK(feed_string(&la, "\n", last, sizeof(last), NULL) == 1);
    CHECK(strcmp(last, "") == 0);       /* empty line */
}

static void test_assembler_multiple_and_fragmented(void)
{
    LineAssembler la;
    char last[HG_LINE_MAX + 1] = "";
    line_assembler_init(&la);
    /* Three lines in one read. */
    CHECK(feed_string(&la, "A\nBB\nCCC\n", last, sizeof(last), NULL) == 3);
    CHECK(strcmp(last, "CCC") == 0);
    /* One line split over three reads. */
    CHECK(feed_string(&la, "HG,1", last, sizeof(last), NULL) == 0);
    CHECK(feed_string(&la, "23,4", last, sizeof(last), NULL) == 0);
    CHECK(feed_string(&la, "5\nX", last, sizeof(last), NULL) == 1);
    CHECK(strcmp(last, "HG,123,45") == 0);
    CHECK(la.length == 1u);  /* "X" waits for its newline */
}

static void test_assembler_too_long(void)
{
    LineAssembler la;
    char last[HG_LINE_MAX + 1] = "";
    char longline[HG_LINE_MAX + 50];
    int too_long = 0;

    memset(longline, 'Z', sizeof(longline) - 2u);
    longline[sizeof(longline) - 2u] = '\n';
    longline[sizeof(longline) - 1u] = '\0';
    line_assembler_init(&la);
    CHECK(feed_string(&la, longline, last, sizeof(last), &too_long) == 0);
    CHECK(too_long == 1);
    /* The next normal line is unaffected. */
    CHECK(feed_string(&la, "OK\n", last, sizeof(last), &too_long) == 1);
    CHECK(strcmp(last, "OK") == 0);

    /* Exactly HG_LINE_MAX characters is still accepted. */
    memset(longline, 'Y', HG_LINE_MAX);
    longline[HG_LINE_MAX] = '\n';
    longline[HG_LINE_MAX + 1] = '\0';
    CHECK(feed_string(&la, longline, last, sizeof(last), &too_long) == 1);
    CHECK(strlen(last) == HG_LINE_MAX);
}

static TelemetrySample sample_with_seq(uint32_t seq)
{
    TelemetrySample s;
    memset(&s, 0, sizeof(s));
    s.sequence = seq;
    return s;
}

static void test_history_order_and_overwrite(void)
{
    HistoryBuffer *hb = calloc(1, sizeof(*hb));
    uint32_t i;
    TelemetrySample s;
    bool ordered = true;

    history_init(hb);
    CHECK(history_latest(hb) == NULL);
    CHECK(history_get(hb, 0) == NULL);

    for (i = 1; i <= 5u; ++i) { s = sample_with_seq(i); history_push(hb, &s); }
    CHECK(history_count(hb) == 5u);
    CHECK(history_get(hb, 0)->sequence == 1u);
    CHECK(history_latest(hb)->sequence == 5u);
    CHECK(history_get(hb, 5) == NULL);   /* out of range */

    /* Push past the capacity: the oldest are overwritten. */
    for (i = 6; i <= HG_HISTORY_CAPACITY + 10u; ++i) {
        s = sample_with_seq(i);
        history_push(hb, &s);
    }
    CHECK(history_count(hb) == HG_HISTORY_CAPACITY);
    CHECK(history_get(hb, 0)->sequence == 11u);
    CHECK(history_latest(hb)->sequence == HG_HISTORY_CAPACITY + 10u);
    for (i = 1; i < HG_HISTORY_CAPACITY; ++i) {
        if (history_get(hb, i)->sequence != history_get(hb, i - 1u)->sequence + 1u) {
            ordered = false;
        }
    }
    CHECK(ordered);
    CHECK(history_get(hb, HG_HISTORY_CAPACITY) == NULL);

    history_clear(hb);
    CHECK(history_count(hb) == 0u);
    CHECK(history_latest(hb) == NULL);
    free(hb);
}

void run_buffer_tests(void)
{
    RUN(test_rx_starts_empty);
    RUN(test_rx_fifo_order);
    RUN(test_rx_wraparound);
    RUN(test_rx_overflow_is_safe);
    RUN(test_assembler_basic_and_crlf);
    RUN(test_assembler_multiple_and_fragmented);
    RUN(test_assembler_too_long);
    RUN(test_history_order_and_overwrite);
}
