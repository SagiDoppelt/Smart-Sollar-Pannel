/**
 * @file    Scheduler.h
 * @brief   Minimal cooperative, non-blocking periodic task timer.
 *
 * Each PeriodicTask tracks one interval. loop() polls isDue() with the
 * current millis() value. Uses unsigned subtraction, which is safe across
 * the ~49.7 day millis() rollover. No delay(), no dynamic memory.
 */
#ifndef HELIOGRID_SCHEDULER_H
#define HELIOGRID_SCHEDULER_H

#include <stdint.h>

class PeriodicTask {
 public:
  explicit PeriodicTask(uint32_t intervalMs);

  /// Sets the reference time. Call once in setup().
  void start(uint32_t nowMs);

  /// Returns true (and re-arms) when at least intervalMs has elapsed.
  bool isDue(uint32_t nowMs);

  uint32_t interval() const;

 private:
  uint32_t intervalMs_;
  uint32_t lastRunMs_;

  // TODO: Decide catch-up policy (fixed-rate vs. fixed-delay) when a task
  //       overruns. Current behaviour: fixed-delay (re-arm from now).
  // TODO: Optional overrun counter for diagnostics.
};

#endif  // HELIOGRID_SCHEDULER_H
