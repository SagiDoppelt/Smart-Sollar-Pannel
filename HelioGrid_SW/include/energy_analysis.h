/**
 * @file    energy_analysis.h
 * @brief   Application Layer: power and energy statistics.
 *
 * Definitions (see also docs/architecture.md):
 *  - Average power  = arithmetic mean of all VALID power samples [mW].
 *  - Maximum power  = largest valid power sample [mW].
 *  - Energy         = trapezoidal integration of valid power over the REAL
 *                     elapsed device time between two consecutive valid
 *                     samples: E += (P_prev + P_now) / 2 * dt [mWh].
 *                     An interval is skipped (and counted as a gap) when
 *                     the two samples are in different segments (restart,
 *                     long gap) or more than HG_MAX_INTEGRATION_GAP_MS apart.
 *  - Mean integrated power = energy / integrated time. Unlike the sample
 *                     average it weights every millisecond equally.
 *  - Energy balance = solar energy - load energy, measured only between the
 *                     two INA219 sensors. It includes charger and converter
 *                     losses and is NOT the battery's stored energy.
 *  - Durations      = for each interval between two consecutive samples of
 *                     the same segment, the state of the EARLIER sample is
 *                     assumed to have held for the whole interval. Load and
 *                     source states are firmware COMMANDS.
 *  - Source switch  = two consecutive samples of the same segment with
 *                     different known source commands.
 *  - Fixed vs tracked: compares this run's mean integrated solar power with
 *                     a baseline CSV recorded earlier with the panel fixed.
 *                     The comparison is only fair when light conditions were
 *                     similar; the software cannot check that.
 *
 * No battery State of Charge is estimated (no battery model exists).
 */
#ifndef HG_ENERGY_ANALYSIS_H
#define HG_ENERGY_ANALYSIS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "config.h"
#include "system_state.h"

/** Statistics of one INA219 channel. */
typedef struct {
    uint32_t samples;          /* valid power samples                  */
    double   sum_mW;
    double   max_mW;
    double   energy_mWh;
    uint64_t integrated_ms;    /* time covered by the integration      */
    uint32_t skipped_intervals;/* intervals not integrated (gaps)      */
    /* integration state */
    bool     have_last;
    double   last_mW;
    uint64_t last_timeline_ms;
    uint32_t last_segment;
} PowerChannelStats;

typedef struct {
    PowerChannelStats solar;
    PowerChannelStats load;

    uint64_t observed_ms;        /* total time covered by valid intervals */
    uint64_t critical_on_ms;
    uint64_t secondary_on_ms;
    uint64_t solar_source_ms;
    uint64_t battery_source_ms;
    uint32_t source_switches;
    uint32_t secondary_shed_events; /* secondary load ON -> OFF           */

    /* previous sample, for durations and events */
    bool          have_prev;
    uint32_t      prev_segment;
    HgPowerSource prev_source;
    HgSwitchState prev_critical;
    HgSwitchState prev_secondary;
} EnergyStatistics;

/** Result of loading a baseline (fixed panel) CSV. */
typedef struct {
    bool     loaded;
    char     path[HG_PATH_MAX];
    uint32_t rows;              /* data rows read                       */
    uint32_t valid_samples;     /* rows with a solar power value        */
    double   avg_solar_mW;      /* sample average                       */
    double   max_solar_mW;
    double   energy_mWh;
    uint64_t integrated_ms;
    bool     simulated;         /* the baseline file says SIMULATED     */
} BaselineStats;

typedef struct {
    bool   available;           /* both sides have integrated data      */
    double tracked_mean_mW;     /* mean integrated solar power, this run */
    double baseline_mean_mW;    /* same metric, baseline file           */
    double gain_pct;            /* (tracked - baseline) / baseline * 100 */
} PanelComparison;

void energy_init(EnergyStatistics *es);

/** Adds one completed sample (after the data manager filled timeline,
 *  segment and dt). */
void energy_update(EnergyStatistics *es, const TelemetrySample *sample);

double energy_avg_power_mW(const PowerChannelStats *ch);      /* 0 if none */
double energy_mean_integrated_mW(const PowerChannelStats *ch);/* 0 if none */
double energy_balance_mWh(const EnergyStatistics *es);

/** Reads a sample CSV written by this program (logger.c format) and
 *  computes the same solar statistics as for a live run.
 *  @return false (with a reason in error) when the file cannot be used. */
bool energy_load_baseline(const char *path, BaselineStats *out,
                          char *error, size_t error_size);

PanelComparison energy_compare(const EnergyStatistics *es,
                               const BaselineStats *baseline);

#endif /* HG_ENERGY_ANALYSIS_H */
