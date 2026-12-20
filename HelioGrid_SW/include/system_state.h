/**
 * @file    system_state.h
 * @brief   Shared data types: one telemetry sample and the system state.
 *
 * This header has no dependencies on other project modules, so every layer
 * may include it without creating a circular dependency.
 *
 * Design rules (the same rules as the firmware's SystemState.h):
 *  - Every measurement has a validity flag. A value means something ONLY
 *    when its flag is true. "Missing" is never stored as a fake zero.
 *  - Commanded values (what the firmware asked an actuator to do) are kept
 *    apart from measured values (what a sensor reported). The servo angles
 *    are COMMANDS: MG90S servos have no position feedback.
 *  - No battery State of Charge: nothing measures it, and voltage alone is
 *    not a reliable SoC estimate without a documented battery model.
 *
 * Units used everywhere in the PC software:
 *   voltage V, current mA, power mW, energy mWh, time ms, angles degrees,
 *   tracking error % (as computed by the firmware, -100..100).
 *
 * Ownership: these are plain value types. Whoever declares a variable of one
 * of these types owns it; nothing inside points to heap memory, so a sample
 * can be copied with "=" or memcpy and never needs to be freed.
 */
#ifndef HG_SYSTEM_STATE_H
#define HG_SYSTEM_STATE_H

#include <stdbool.h>
#include <stdint.h>

#define HG_LDR_COUNT 4

/* ------------------------------------------------------------------------ */
/* Enumerations                                                              */
/* ------------------------------------------------------------------------ */

/** Power source selected by the firmware's relay COMMAND. */
typedef enum {
    HG_SOURCE_UNKNOWN = 0,
    HG_SOURCE_BATTERY,   /* firmware text "BATT"  (relay at rest)      */
    HG_SOURCE_SOLAR      /* firmware text "SOLAR" (relay switched)     */
} HgPowerSource;

/** Battery voltage band computed by the firmware. NOT a State of Charge. */
typedef enum {
    HG_BATTERY_UNKNOWN = 0, /* "NA"   */
    HG_BATTERY_CRITICAL,    /* "CRIT" */
    HG_BATTERY_LOW,         /* "LOW"  */
    HG_BATTERY_NORMAL,      /* "NORM" */
    HG_BATTERY_FULL         /* "FULL" */
} HgBatteryLevel;

/** Commanded state of a load output (MOSFET). */
typedef enum {
    HG_SWITCH_UNKNOWN = 0,
    HG_SWITCH_OFF,
    HG_SWITCH_ON
} HgSwitchState;

/** Status bits added by the PC software (not sent by the firmware). */
enum {
    HG_STATUS_SIMULATED      = 1u << 0, /* produced by the simulator        */
    HG_STATUS_DEVICE_RESTART = 1u << 1, /* uptime went backwards: reset     */
    HG_STATUS_UPTIME_WRAP    = 1u << 2, /* millis() wrapped around 2^32     */
    HG_STATUS_GAP_BEFORE     = 1u << 3, /* long gap since previous sample   */
    HG_STATUS_FW_MOCK        = 1u << 4, /* firmware hw_enabled = 0: its
                                           sensors are simulated (Mock)     */
    HG_STATUS_EXTENDED       = 1u << 5  /* came from provisional HGX format */
};

/* ------------------------------------------------------------------------ */
/* Measurement structures                                                    */
/* ------------------------------------------------------------------------ */

/** One INA219 channel. The firmware marks all three values valid or
 *  invalid together, so one flag is enough. */
typedef struct {
    bool  valid;
    float voltage_V;   /* bus voltage, V      */
    float current_mA;  /* current, mA         */
    float power_mW;    /* power, mW           */
} PowerMeasurement;

/** One PID controller's input and output. */
typedef struct {
    bool  error_valid;
    float error_pct;    /* tracking error, % of total light. The firmware
                           already forces |error| < dead band to 0.        */
    bool  output_valid; /* only the provisional HGX format carries it      */
    float output_deg;   /* PID output = angle step per tracking update, deg */
} PIDMeasurement;

/** One tracking axis: commanded servo angle plus its PID data. */
typedef struct {
    bool           command_valid;
    float          command_deg;  /* COMMANDED angle, not a measured angle */
    PIDMeasurement pid;
} AxisMeasurement;

/** One validated telemetry message, converted to C values. */
typedef struct {
    /* --- identification and time --- */
    uint32_t sequence;          /* firmware sequence (HGX) or PC counter   */
    bool     sequence_from_fw;  /* true when the firmware sent it           */
    uint8_t  protocol_version;  /* 1 = firmware "HG" line, 2 = "HGX"        */
    uint32_t device_uptime_ms;  /* Arduino millis() when the line was sent  */
    uint64_t host_time_ms;      /* PC wall clock (ms since 1970) at receipt */

    /* --- filled in by the data manager (not by the parser) --- */
    uint64_t timeline_ms;       /* continuous device time: never jumps back,
                                   survives wraps and restarts             */
    uint32_t segment;           /* increments after a restart or long gap:
                                   never integrate across two segments     */
    uint32_t dt_ms;             /* timeline_ms minus previous sample's      */
    bool     dt_valid;          /* false for the first sample of a segment  */
    uint16_t status_flags;      /* HG_STATUS_* bits                         */

    /* --- light sensors (measured, raw ADC counts 0..1023) --- */
    bool     ldr_valid;
    uint16_t ldr[HG_LDR_COUNT]; /* 0 top-left, 1 top-right,
                                   2 bottom-left, 3 bottom-right            */

    /* --- tracking --- */
    AxisMeasurement horizontal; /* firmware "pan"  */
    AxisMeasurement vertical;   /* firmware "tilt" */
    bool servos_enabled;        /* servos attached and allowed to move      */

    /* --- power (measured) --- */
    PowerMeasurement solar;     /* solar INA219                             */
    PowerMeasurement load;      /* load INA219                              */
    bool           battery_valid;
    float          battery_V;   /* taken by the firmware from the load
                                   INA219 bus voltage                       */
    HgBatteryLevel battery_level;

    /* --- energy management (COMMANDS from the firmware) --- */
    HgSwitchState critical_load;
    HgSwitchState secondary_load;
    HgPowerSource source;
    bool          commands_valid;  /* firmware produced a real decision     */
    bool          hw_enabled;      /* firmware hardware interlock is on     */

    /* --- error flags (provisional HGX format only) --- */
    bool     fault_flags_valid;
    uint16_t fault_flags;
} TelemetrySample;

/* ------------------------------------------------------------------------ */
/* Communication statistics and system state                                 */
/* ------------------------------------------------------------------------ */

/** State of the link to the Arduino, as seen by the PC. */
typedef enum {
    HG_LINK_DISCONNECTED = 0, /* port closed                             */
    HG_LINK_WAITING,          /* port open, no valid sample yet          */
    HG_LINK_ONLINE,           /* valid samples arriving                  */
    HG_LINK_STALE             /* port open but samples stopped           */
} HgLinkState;

/** Number of parser result codes; parser.h asserts it matches. */
#define HG_PARSE_RESULT_COUNT 12

typedef struct {
    uint64_t bytes_received;
    uint32_t lines_total;       /* every complete line                   */
    uint32_t lines_telemetry;   /* accepted telemetry samples            */
    uint32_t lines_rejected;    /* telemetry lines that failed parsing   */
    uint32_t lines_other;       /* header, comments, PONG, ERR ...       */
    uint32_t lines_too_long;    /* dropped by the line assembler         */
    uint32_t rx_overflow_bytes; /* bytes lost because rx buffer was full */
    uint32_t serial_errors;     /* read/write failures                   */
    uint32_t reconnects;
    uint32_t reject_reason[HG_PARSE_RESULT_COUNT];
} CommStatistics;

/** Everything the PC knows about the system right now.
 *  Owned by the DataManager (data_manager.h); others read it via const. */
typedef struct {
    bool            simulated;     /* the whole session runs on simulator  */
    HgLinkState     link;
    bool            has_sample;    /* "latest" holds a valid sample        */
    TelemetrySample latest;        /* last VALID sample only               */
    uint64_t        last_valid_host_ms;
    uint32_t        device_restarts;
    uint32_t        uptime_wraps;
    uint32_t        gaps;
    bool            header_seen;
    bool            header_matches; /* firmware header equals expected one */
    CommStatistics  comm;
    char            last_error[128];
} SystemState;

#endif /* HG_SYSTEM_STATE_H */
