/**
 * @file    serial.c
 * @brief   Windows COM port implementation of serial.h.
 *
 * Windows treats a COM port like a file:
 *   CreateFile("\\\\.\\COM3")  open           -> HANDLE
 *   SetCommState()            baud, 8N1
 *   SetCommTimeouts()         make ReadFile return immediately
 *   ReadFile / WriteFile      move bytes
 *   CloseHandle()             release
 *
 * Connection loss: when the USB cable is pulled, the CH340 driver makes
 * ReadFile/ClearCommError fail. We then close the handle and report
 * HG_SERIAL_ERR_IO; the application layer decides whether to reconnect.
 *
 * About Arduino resets: opening the port normally pulses DTR, which resets an
 * Uno. We ask for DTR to stay off, but some drivers still pulse it once. The
 * PC software therefore expects (and detects) a restart after connecting.
 */
#include "serial.h"

#include <stdio.h>
#include <string.h>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

void serial_init(SerialConnection *conn)
{
    memset(conn, 0, sizeof(*conn));
}

bool serial_is_open(const SerialConnection *conn)
{
    return conn->is_open && conn->handle != NULL;
}

const char *serial_result_text(HgSerialResult result)
{
    switch (result) {
    case HG_SERIAL_OK:              return "ok";
    case HG_SERIAL_ERR_ARGUMENT:    return "invalid port name or baud rate";
    case HG_SERIAL_ERR_OPEN:        return "cannot open port (missing or in use)";
    case HG_SERIAL_ERR_CONFIG:      return "cannot configure port";
    case HG_SERIAL_ERR_IO:          return "read/write failed (connection lost)";
    case HG_SERIAL_ERR_NOT_OPEN:    return "port not open";
    case HG_SERIAL_ERR_UNSUPPORTED: return "serial ports need Windows";
    }
    return "unknown";
}

/** "COM" followed by 1..3 digits, e.g. COM3 or COM12. */
static bool is_valid_port_name(const char *name)
{
    size_t i;
    size_t len;

    if (name == NULL) {
        return false;
    }
    len = strlen(name);
    if (len < 4u || len > 6u || strncmp(name, "COM", 3) != 0) {
        return false;
    }
    for (i = 3; i < len; ++i) {
        if (name[i] < '0' || name[i] > '9') {
            return false;
        }
    }
    return true;
}

#ifdef _WIN32

/* The HANDLE is stored as void*; these helpers convert explicitly. */
static HANDLE to_handle(const SerialConnection *conn)
{
    return (HANDLE)conn->handle;
}

HgSerialResult serial_open(SerialConnection *conn, const char *port_name,
                           uint32_t baud)
{
    char          device_path[HG_PORT_NAME_MAX + 8];
    HANDLE        h;
    DCB           dcb;
    COMMTIMEOUTS  timeouts;

    serial_close(conn);  /* never leak a handle from an earlier open */

    if (!is_valid_port_name(port_name) || baud == 0u) {
        return HG_SERIAL_ERR_ARGUMENT;
    }

    /* "\\.\COM12": the device namespace prefix is required for COM10 and
     * above, and harmless below. In a C string each '\' is written "\\". */
    snprintf(device_path, sizeof(device_path), "\\\\.\\%s", port_name);

    h = CreateFileA(device_path,
                    GENERIC_READ | GENERIC_WRITE,
                    0,                      /* no sharing: exclusive use */
                    NULL,
                    OPEN_EXISTING,          /* devices must already exist */
                    FILE_ATTRIBUTE_NORMAL,  /* synchronous (simple) I/O   */
                    NULL);
    if (h == INVALID_HANDLE_VALUE) {
        conn->last_os_error = (uint32_t)GetLastError();
        return HG_SERIAL_ERR_OPEN;
    }

    /* --- line settings: start from the current ones, then override --- */
    memset(&dcb, 0, sizeof(dcb));
    dcb.DCBlength = sizeof(dcb);
    if (!GetCommState(h, &dcb)) {
        conn->last_os_error = (uint32_t)GetLastError();
        CloseHandle(h);
        return HG_SERIAL_ERR_CONFIG;
    }
    dcb.BaudRate     = baud;
    dcb.ByteSize     = 8;
    dcb.Parity       = NOPARITY;
    dcb.StopBits     = ONESTOPBIT;
    dcb.fBinary      = TRUE;
    dcb.fParity      = FALSE;
    dcb.fOutxCtsFlow = FALSE;          /* no hardware flow control */
    dcb.fOutxDsrFlow = FALSE;
    dcb.fDtrControl  = DTR_CONTROL_DISABLE; /* try not to reset the Uno */
    dcb.fRtsControl  = RTS_CONTROL_DISABLE;
    dcb.fOutX        = FALSE;          /* no XON/XOFF */
    dcb.fInX         = FALSE;
    dcb.fNull        = FALSE;
    dcb.fAbortOnError = FALSE;
    if (!SetCommState(h, &dcb)) {
        conn->last_os_error = (uint32_t)GetLastError();
        CloseHandle(h);
        return HG_SERIAL_ERR_CONFIG;
    }

    /* --- timeouts: MAXDWORD / 0 / 0 is the documented combination that
     * makes ReadFile return immediately with the bytes already received,
     * even if that is zero bytes. This is our non-blocking read. --- */
    memset(&timeouts, 0, sizeof(timeouts));
    timeouts.ReadIntervalTimeout         = MAXDWORD;
    timeouts.ReadTotalTimeoutMultiplier  = 0;
    timeouts.ReadTotalTimeoutConstant    = 0;
    timeouts.WriteTotalTimeoutMultiplier = 0;
    timeouts.WriteTotalTimeoutConstant   = 100;  /* writes: at most 100 ms */
    if (!SetCommTimeouts(h, &timeouts)) {
        conn->last_os_error = (uint32_t)GetLastError();
        CloseHandle(h);
        return HG_SERIAL_ERR_CONFIG;
    }

    /* Throw away anything the driver buffered before we opened. */
    PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR);

    conn->handle  = (void *)h;
    conn->baud    = baud;
    conn->is_open = true;
    snprintf(conn->port_name, sizeof(conn->port_name), "%s", port_name);
    return HG_SERIAL_OK;
}

HgSerialResult serial_read(SerialConnection *conn, uint8_t *buffer,
                           size_t capacity, size_t *out_count)
{
    DWORD   errors = 0;
    COMSTAT status;
    DWORD   got = 0;
    DWORD   want;

    *out_count = 0;
    if (!serial_is_open(conn)) {
        return HG_SERIAL_ERR_NOT_OPEN;
    }
    if (buffer == NULL || capacity == 0u) {
        return HG_SERIAL_OK;
    }

    /* ClearCommError reports (and clears) line errors such as framing or
     * overrun, and how many bytes are waiting. If it fails, the device is
     * gone (typical when the USB cable is unplugged). */
    if (!ClearCommError(to_handle(conn), &errors, &status)) {
        conn->last_os_error = (uint32_t)GetLastError();
        serial_close(conn);
        return HG_SERIAL_ERR_IO;
    }
    if (errors & (CE_FRAME | CE_OVERRUN | CE_RXOVER | CE_RXPARITY)) {
        conn->line_errors++;
    }
    if (status.cbInQue == 0u) {
        return HG_SERIAL_OK;  /* nothing waiting: return without blocking */
    }

    /* Never ask for more than the caller's buffer can hold. */
    want = (DWORD)(capacity < (size_t)status.cbInQue ? capacity
                                                     : (size_t)status.cbInQue);
    if (!ReadFile(to_handle(conn), buffer, want, &got, NULL)) {
        conn->last_os_error = (uint32_t)GetLastError();
        serial_close(conn);
        return HG_SERIAL_ERR_IO;
    }
    *out_count = (size_t)got;
    conn->bytes_read += got;
    return HG_SERIAL_OK;
}

HgSerialResult serial_write(SerialConnection *conn, const uint8_t *data,
                            size_t length)
{
    DWORD written = 0;

    if (!serial_is_open(conn)) {
        return HG_SERIAL_ERR_NOT_OPEN;
    }
    if (length == 0u) {
        return HG_SERIAL_OK;
    }
    if (!WriteFile(to_handle(conn), data, (DWORD)length, &written, NULL) ||
        written != (DWORD)length) {
        conn->last_os_error = (uint32_t)GetLastError();
        serial_close(conn);
        return HG_SERIAL_ERR_IO;
    }
    conn->bytes_written += written;
    return HG_SERIAL_OK;
}

void serial_close(SerialConnection *conn)
{
    if (conn->handle != NULL) {
        CloseHandle(to_handle(conn));
    }
    conn->handle  = NULL;
    conn->is_open = false;
}

size_t serial_list_ports(char names[][HG_PORT_NAME_MAX], size_t max_ports)
{
    /* QueryDosDeviceA tells whether "COMn" exists without opening it, so it
     * also finds ports that another program is using. */
    char   target[512];
    size_t found = 0;
    int    n;

    for (n = 1; n <= 64 && found < max_ports; ++n) {
        char name[HG_PORT_NAME_MAX];
        snprintf(name, sizeof(name), "COM%d", n);
        if (QueryDosDeviceA(name, target, (DWORD)sizeof(target)) != 0) {
            snprintf(names[found], HG_PORT_NAME_MAX, "%s", name);
            found++;
        }
    }
    return found;
}

#else  /* ---------------- non-Windows build: tests only ---------------- */

HgSerialResult serial_open(SerialConnection *conn, const char *port_name,
                           uint32_t baud)
{
    (void)conn;
    if (!is_valid_port_name(port_name) || baud == 0u) {
        return HG_SERIAL_ERR_ARGUMENT;
    }
    return HG_SERIAL_ERR_UNSUPPORTED;
}

HgSerialResult serial_read(SerialConnection *conn, uint8_t *buffer,
                           size_t capacity, size_t *out_count)
{
    (void)conn; (void)buffer; (void)capacity;
    *out_count = 0;
    return HG_SERIAL_ERR_NOT_OPEN;
}

HgSerialResult serial_write(SerialConnection *conn, const uint8_t *data,
                            size_t length)
{
    (void)conn; (void)data; (void)length;
    return HG_SERIAL_ERR_NOT_OPEN;
}

void serial_close(SerialConnection *conn)
{
    conn->handle  = NULL;
    conn->is_open = false;
}

size_t serial_list_ports(char names[][HG_PORT_NAME_MAX], size_t max_ports)
{
    (void)names; (void)max_ports;
    return 0;
}

#endif
