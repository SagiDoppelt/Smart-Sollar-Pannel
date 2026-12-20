/**
 * @file    serial.h
 * @brief   Serial Interface Layer: a COM port through the Windows API.
 *
 * The port is the virtual COM port created by the existing CH340 USB-UART
 * driver; this module only uses the normal user-space file API
 * (CreateFile / ReadFile / WriteFile). No kernel driver is involved.
 *
 * windows.h is included ONLY in serial.c. The Windows HANDLE is stored here
 * as "void *" so that other modules never see Windows types.
 *
 * Line settings: 8 data bits, no parity, 1 stop bit (8N1), no flow control.
 * Reads never block: serial_read() returns at once with whatever bytes the
 * driver has received (possibly 0, possibly half a line).
 *
 * Ownership: the caller owns the SerialConnection struct. serial_open()
 * acquires a Windows handle that serial_close() must release. Calling
 * serial_close() twice, or on a never-opened struct, is safe.
 */
#ifndef HG_SERIAL_H
#define HG_SERIAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "config.h"

typedef enum {
    HG_SERIAL_OK = 0,
    HG_SERIAL_ERR_ARGUMENT,   /* bad port name or baud rate              */
    HG_SERIAL_ERR_OPEN,       /* port missing or used by another program */
    HG_SERIAL_ERR_CONFIG,     /* driver refused 8N1 / baud / timeouts    */
    HG_SERIAL_ERR_IO,         /* read or write failed: connection lost   */
    HG_SERIAL_ERR_NOT_OPEN,
    HG_SERIAL_ERR_UNSUPPORTED /* built on a non-Windows system           */
} HgSerialResult;

typedef struct {
    void    *handle;                      /* Windows HANDLE, NULL if closed */
    char     port_name[HG_PORT_NAME_MAX]; /* e.g. "COM3"                    */
    uint32_t baud;
    bool     is_open;
    uint32_t last_os_error;               /* GetLastError() of last failure */
    uint32_t line_errors;                 /* framing/overrun errors seen    */
    uint64_t bytes_read;
    uint64_t bytes_written;
} SerialConnection;

/** Sets every field to "closed". Call once before first use. */
void serial_init(SerialConnection *conn);

/** Opens and configures the port (8N1, given baud, non-blocking reads). */
HgSerialResult serial_open(SerialConnection *conn, const char *port_name,
                           uint32_t baud);

/** Reads the bytes that are already waiting, up to capacity.
 *  @param out_count receives the number of bytes read (0 is normal).
 *  @return HG_SERIAL_ERR_IO when the device disappeared (USB unplugged);
 *          the port is then closed automatically. */
HgSerialResult serial_read(SerialConnection *conn, uint8_t *buffer,
                           size_t capacity, size_t *out_count);

/** Writes all bytes (blocks for at most ~100 ms). */
HgSerialResult serial_write(SerialConnection *conn, const uint8_t *data,
                            size_t length);

/** Releases the Windows handle. Safe to call when already closed. */
void serial_close(SerialConnection *conn);

bool serial_is_open(const SerialConnection *conn);

/** Fills names[] with the COM ports that exist on this PC.
 *  @return number of ports found (at most max_ports). */
size_t serial_list_ports(char names[][HG_PORT_NAME_MAX], size_t max_ports);

const char *serial_result_text(HgSerialResult result);

#endif /* HG_SERIAL_H */
