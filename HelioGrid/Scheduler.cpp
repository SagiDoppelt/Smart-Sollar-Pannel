/**
 * @file    Scheduler.cpp
 * @brief   PeriodicTask implementation (rollover-safe millis() timing).
 */
#include "Scheduler.h"

PeriodicTask::PeriodicTask(uint32_t intervalMs)
    : intervalMs_(intervalMs), lastRunMs_(0) {}

void PeriodicTask::start(uint32_t nowMs) { lastRunMs_ = nowMs; }

bool PeriodicTask::isDue(uint32_t nowMs) {
  // Unsigned subtraction stays correct across millis() rollover.
  if (static_cast<uint32_t>(nowMs - lastRunMs_) >= intervalMs_) {
    lastRunMs_ = nowMs;
    return true;
  }
  return false;
}

uint32_t PeriodicTask::interval() const { return intervalMs_; }
