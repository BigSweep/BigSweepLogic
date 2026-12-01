#ifndef BIGSWEEP_RELAY_WATCHDOG_H
#define BIGSWEEP_RELAY_WATCHDOG_H
#include <stdint.h>

// Timeout latches. Returning heartbeats cannot restore an expired lease.
class RelayWatchdog {
 public:
  void heartbeat(uint32_t now) {
    if (seen_ && static_cast<uint32_t>(now - last_) > 500U) { latched_ = true; }
    last_ = now;
    seen_ = true;
  }
  void reset(uint32_t now) { last_ = now; seen_ = true; latched_ = false; }
  bool healthy(uint32_t now) const {
    return !latched_ && seen_ && static_cast<uint32_t>(now - last_) <= 500U;
  }
  void expire(uint32_t now) { if (!healthy(now)) { latched_ = true; } }
 private:
  uint32_t last_{0};
  bool seen_{false};
  bool latched_{true};
};
#endif
