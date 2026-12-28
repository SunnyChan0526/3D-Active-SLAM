#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <atomic>

namespace ms_planner {
inline std::uint64_t handheldClosureTag(std::size_t request, bool success) {
  return (std::uint64_t(request) << 2) | (success ? 1 : 2);
}
inline int handheldClosureResult(std::uint64_t tag, std::size_t request) {
  if ((tag >> 2) != request) return 0;
  return (tag & 3) == 1 ? 1 : ((tag & 3) == 2 ? -1 : 0);
}
inline void handheldStoreClosureFeedback(std::atomic<std::uint64_t>& feedback,
                                         std::size_t request, bool success) {
  const auto tag = handheldClosureTag(request, success);
  auto previous = feedback.load();
  while ((previous >> 2) <= request &&
         !feedback.compare_exchange_weak(previous, tag)) {}
}
// Pure feedback policy: elapsed trajectory time is deliberately not an input.
// unplanned_closure: SLC candidates exist now but the accepted tour was planned
// with none, so planActiveLoopClosurePath never saw them. One-shot by design:
// once a tour is planned with candidates, later id churn does not retrigger.
inline bool handheldGlobalRefresh(double frontier_change, std::size_t completed,
                                  std::size_t initial, bool remaining,
                                  bool unplanned_closure = false) {
  // Same as the author's drone rule (keep while change < 0.15 OR > 90% of the
  // tour remains): both thresholds are required. With OR, a hand-held camera
  // marks >15% of frontiers changed every second and COP re-ran at ~1 Hz.
  return !remaining || unplanned_closure ||
      (frontier_change >= 0.15 && initial > 0 &&
       static_cast<double>(completed) / initial >= 0.10);
}
// yaw_tolerance: 0.2 rad (11 deg) by default; flights use fsm/handheld_reach_yaw.
inline bool handheldReached(double distance, double yaw_error, double yaw_tolerance = 0.2) {
  return std::isfinite(distance) && std::isfinite(yaw_error) &&
      distance <= 0.5 && std::abs(yaw_error) <= yaw_tolerance;
}
// After a goal is reached, a refresh replaces the whole tour, so the next goal of the old tour
// showed only until the new one arrived (2026-12-23 16:08: 6 of 17 goals lasted under 3 s).
// Hold that goal back until the new tour arrives, for at most `limit` seconds (0 = off).
// A goal that is already shown is never held back. Times are seconds on any one clock.
class HandheldTourHold {
 public:
  double limit = 0.0;
  void goalReached() { next_unshown_ = true; waiting_ = false; }
  void clear() { next_unshown_ = false; waiting_ = false; }  // next goal shown, or tour replaced
  // A refresh is being requested: true = wait for it instead of showing the next goal.
  bool begin(double now) {
    waiting_ = limit > 0 && next_unshown_;
    since_ = now;
    return waiting_;
  }
  bool waiting() const { return waiting_; }
  bool expired(double now) const { return !(now >= since_ && now - since_ < limit); }
 private:
  bool next_unshown_ = false, waiting_ = false;
  double since_ = 0.0;
};
}
