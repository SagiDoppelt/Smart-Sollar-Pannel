/**
 * @file    config.h
 * @brief   Compile-time configuration of the HelioGrid PC software.
 *
 * Every size and every threshold of the PC application lives here, so that
 * no "magic number" is hidden inside a .c file.
 *
 * Tags used in this file (same meaning as in the firmware's Config.h):
 *   [FIRMWARE]     copied from the firmware (HelioGrid/Config.h). If the
 *                  firmware value changes, change it here too.
 *   [PROVISIONAL]  a starting value chosen by the PC software. Not measured
 *                  on real hardware yet; adjust after hardware tests.
 */
#ifndef HG_CONFIG_H
#define HG_CONFIG_H

/* ------------------------------------------------------------------------ */
/* Serial link                                                               */
/* ------------------------------------------------------------------------ */
#define HG_DEFAULT_BAUD            115200u  /* [FIRMWARE] UART_BAUD_RATE      */
#define HG_DEFAULT_PORT            "COM3"   /* only a default; use --port     */
#define HG_PORT_NAME_MAX           32u      /* "COM3", "COM12" ...            */
#define HG_RECONNECT_INTERVAL_MS   2000u    /* retry period after a lost port */

/* ------------------------------------------------------------------------ */
/* Buffers                                                                   */
/* ------------------------------------------------------------------------ */
/* Receive buffer: raw bytes from the port before they are split into lines.
 * At 115200 baud the link carries at most ~11.5 kB/s; the application drains
 * the buffer every loop (~20 ms), so 4 kB gives a large safety margin.      */
#define HG_RX_BUFFER_CAPACITY      4096u

/* Longest accepted line, without the newline. A full firmware line is about
 * 110 characters; the provisional extended line about 140.                  */
#define HG_LINE_MAX                256u

/* Maximum number of comma separated fields in one line.                    */
#define HG_MAX_FIELDS              40u

/* Circular history: recent valid samples kept in memory for graphs.
 * The firmware sends 1 sample/s, so 600 samples = the last 10 minutes.      */
#define HG_HISTORY_CAPACITY        600u

/* ------------------------------------------------------------------------ */
/* Firmware behaviour the PC needs to know                                   */
/* ------------------------------------------------------------------------ */
#define HG_FW_TELEMETRY_INTERVAL_MS 1000u   /* [FIRMWARE] INTERVAL_TELEMETRY_MS */
#define HG_FW_DEADBAND_PCT          3.0     /* [FIRMWARE] TRACK_DEADBAND_PCT    */
#define HG_FW_LDR_MAX               1023    /* 10-bit ADC                       */

/* ------------------------------------------------------------------------ */
/* Data quality                                                              */
/* ------------------------------------------------------------------------ */
/* No valid sample for this long -> data is "stale" on the dashboard.        */
#define HG_STALE_TIMEOUT_MS        3500u    /* [PROVISIONAL] 3.5 x interval   */

/* Two valid power samples further apart than this are NOT integrated into
 * energy: we do not know what happened in between.                          */
#define HG_MAX_INTEGRATION_GAP_MS  5000u    /* [PROVISIONAL]                  */

/* millis() wraps after 2^32 ms (~49.7 days). A backwards jump that starts
 * this close to the top of the range is treated as a wrap, not a restart.   */
#define HG_UPTIME_WRAP_WINDOW_MS   600000u  /* 10 minutes                     */

/* ------------------------------------------------------------------------ */
/* PID analysis                                                              */
/* ------------------------------------------------------------------------ */
/* The error must stay inside the dead band this long to count as settled.   */
#define HG_SETTLE_HOLD_MS          3000u    /* [PROVISIONAL]                  */

/* ------------------------------------------------------------------------ */
/* Dashboard                                                                 */
/* ------------------------------------------------------------------------ */
#define HG_CONSOLE_REFRESH_MS      500u     /* console redraw period          */
#define HG_GRAPH_POINTS            60u      /* samples shown in console graphs*/
#define HG_PATH_MAX                260u     /* Windows MAX_PATH               */

#endif /* HG_CONFIG_H */
