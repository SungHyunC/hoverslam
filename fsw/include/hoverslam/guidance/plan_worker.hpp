#pragma once

// The divert planner's own thread and the fixed-cycle handoff (docs/fsw/guidance.md,
// "Planner thread and handoff").
//
//   post(request)    the loop hands over a plan request built from its state at cycle N;
//                    any request still in progress is abandoned.
//   take(wait, out)  at cycle N + K the loop takes the result. With `wait` (as-fast-as-
//                    possible SIL) it blocks until the result is there, so every flight is
//                    bit-identical whatever the host's speed; without it (real-time pacing) a
//                    result that is not there is a planner overrun, and the caller abandons
//                    the request (cancel()).
//
// The planner itself (PdgPlanner) is deterministic: a request gives the same plan whichever
// thread solves it and however its work is interleaved with the loop's. The thread only
// decides when the work is done, never what it computes.
//
// Without start_thread() the worker runs inline: take() solves the request in the calling
// thread. Unit tests and closed-loop tests use that; the result is the same bit for bit.
//
// The thread and its stack are created once, at init (start_thread); after that nothing
// allocates. The stack is painted at creation, so its high-water mark can be read after
// stop_thread() (stack_high_water_bytes). No wall clock enters a decision: the only clock
// readings are statistics (solve and wait times).

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>

#include <pthread.h>

#include "hoverslam/guidance/pdg.hpp"
#include "hoverslam/guidance/pdg_planner.hpp"
#include "hoverslam/state_access.hpp"

namespace hoverslam::guidance {

/// One plan request: a time-of-flight search (a first plan) or a window search (a re-plan),
/// with the arguments of PdgPlanner::request and PdgPlanner::request_window.
struct PlanRequest {
  PdgInput input;
  double t0_s = 0.0;
  bool window = false;  ///< false: request(input, t0_s); true: request_window(...).
  double tf_lo_s = 0.0;
  double tf_hi_s = 0.0;
  int evaluations = 1;
  double anchor_tf_s = 0.0;
};

/// Wall-clock statistics of the worker (diagnostics only; never used in a decision).
struct PlanWorkerStats {
  int solved = 0;                  ///< Requests completed.
  int abandoned = 0;               ///< Requests cancelled before they completed.
  std::int64_t max_solve_ns = 0;   ///< Longest request, from post to completion.
  std::int64_t max_search_ns = 0;  ///< Of which the longest first-plan search.
  std::int64_t max_window_ns = 0;  ///< Of which the longest re-plan.
  int max_units = 0;               ///< Most work units of a completed request.
  int waits = 0;                   ///< take(wait = true) calls that had to block.
  std::int64_t max_wait_ns = 0;    ///< Longest such block.
};

class PlanWorker {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
 public:
  PlanWorker(const PdgLimits& limits, const PdgWeights& weights,
             const PdgSearchSettings& settings) noexcept;
  ~PlanWorker();
  PlanWorker(const PlanWorker&) = delete;
  PlanWorker& operator=(const PlanWorker&) = delete;
  PlanWorker(PlanWorker&&) = delete;
  PlanWorker& operator=(PlanWorker&&) = delete;

  /// Starts the planner thread with its own `stack_bytes` stack (allocated and painted here,
  /// at init) and its niceness raised by `nice_increment` (a lower priority than the loop's).
  /// Returns once the thread has applied its niceness (nice_applied(), nice_errno()). Returns
  /// false, and the worker stays inline, if the thread cannot be created.
  bool start_thread(std::size_t stack_bytes, int nice_increment) noexcept;
  /// Stops and joins the thread (the destructor does it too). A request in progress is
  /// abandoned.
  void stop_thread() noexcept;
  [[nodiscard]] bool threaded() const noexcept { return started_; }
  /// The niceness increment the thread applied to itself (0 if none was asked for or
  /// setpriority failed) and the errno of a failed getpriority/setpriority (0 if none).
  [[nodiscard]] int nice_applied() const noexcept;
  [[nodiscard]] int nice_errno() const noexcept;

  /// Hands a request to the planner; abandons any request still in progress.
  void post(const PlanRequest& request) noexcept;
  /// Takes the result of the last post(). With `wait`, blocks until it is there. Returns false
  /// if nothing was posted, or (without `wait`) if the planner has not finished: an overrun.
  /// A request is taken at most once.
  [[nodiscard]] bool take(bool wait, PdgPlan& out) noexcept;
  /// Abandons the request in progress, if any (its result is never taken).
  void cancel() noexcept;
  /// A request was posted and not yet taken or cancelled.
  [[nodiscard]] bool outstanding() const noexcept;
  /// Host: take(wait = false) would succeed now (inline: a request is outstanding). Real-time
  /// triplex reports it to the voter (ReplicaStatus.plan_ready, docs/fdir.md section 5.3).
  [[nodiscard]] bool result_ready() const noexcept;
  /// The request outstanding, if any (its inputs enter the replica state digest).
  [[nodiscard]] bool pending_request(PlanRequest& out) const noexcept;
  /// Tests only: while held, the planner does not start a request, and take(wait = false)
  /// finds no result (inline too): a planner overrun on demand. Releasing lets it start.
  /// On a threaded worker, take(wait = true) while held blocks until another thread
  /// releases the hold (forever if none does).
  void hold_for_test(bool held) noexcept;
  /// Tests only, threaded worker: the thread stops after `units` units of work of the next
  /// request it solves (mid-solve, state busy) until release_pause_for_test(), which also
  /// disarms the pause. wait_paused_for_test() blocks until the thread has stopped there.
  void pause_after_units_for_test(int units) noexcept;
  void wait_paused_for_test() noexcept;
  void release_pause_for_test() noexcept;

  [[nodiscard]] const PdgLimits& limits() const noexcept { return limits_; }
  [[nodiscard]] const PdgSearchSettings& settings() const noexcept { return settings_; }
  /// Units a request can take at most: a search, or a window search with `evaluations`.
  [[nodiscard]] int max_units(const PlanRequest& r) const noexcept;

  /// Blocking time of the last take() call, ns (0 if it did not block). It stays until the
  /// next take(): a caller reports it for the cycle that took only.
  [[nodiscard]] std::int64_t last_wait_ns() const noexcept { return last_wait_ns_; }
  [[nodiscard]] PlanWorkerStats stats() const noexcept;
  [[nodiscard]] std::size_t stack_bytes() const noexcept { return stack_bytes_; }
  /// Deepest use of the thread's stack, bytes (the painted bytes overwritten, counted from the
  /// top). Valid after stop_thread(); 0 if no thread ran.
  [[nodiscard]] std::size_t stack_high_water_bytes() const noexcept;

 private:
  enum class State : std::uint8_t { kIdle, kPosted, kBusy, kDone };

  static void* thread_main(void* self) noexcept;
  void run() noexcept;
  /// Solves `r` on planner_; false if abandoned (generation changed) before completing.
  /// `pausable`: the planner thread (the test pause applies); false inline.
  bool solve(const PlanRequest& r, std::uint64_t generation, bool pausable) noexcept;
  void pause_here() noexcept;

  PdgPlanner planner_;  ///< Only the solving thread touches it between post and completion.
  const PdgLimits limits_;             ///< Copies of the planner's (never written after
  const PdgSearchSettings settings_;   ///< construction), for the loop thread.

  mutable std::mutex mutex_;
  std::condition_variable cv_;
  // Guarded by mutex_.
  PlanRequest request_;
  PdgPlan result_;
  State state_ = State::kIdle;
  std::uint64_t generation_ = 0;
  bool stop_ = false;
  bool held_ = false;
  bool paused_ = false;    ///< The thread is stopped at the test pause.
  bool ready_ = false;     ///< The thread has applied its niceness.
  int nice_applied_ = 0;
  int nice_errno_ = 0;
  PlanWorkerStats stats_;
  std::int64_t posted_ns_ = 0;
  // Read by the solving thread between units, to abandon a request early.
  std::atomic<std::uint64_t> live_generation_{0};
  // Tests only: units after which the thread pauses (negative: never).
  std::atomic<int> pause_after_units_{-1};

  // Loop thread only.
  std::int64_t last_wait_ns_ = 0;

  pthread_t thread_{};
  int nice_ = 0;
  bool started_ = false;
  struct FreeStack {
    void operator()(unsigned char* p) const noexcept;
  };
  std::unique_ptr<unsigned char, FreeStack> stack_;  ///< The thread's stack (C heap, init).
  std::size_t stack_bytes_ = 0;
};

}  // namespace hoverslam::guidance
