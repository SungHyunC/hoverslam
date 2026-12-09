#include "hoverslam/guidance/plan_worker.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <mutex>

#include <pthread.h>
#include <sys/resource.h>
#include <unistd.h>

#include "hoverslam/guidance/pdg.hpp"
#include "hoverslam/guidance/pdg_planner.hpp"

namespace hoverslam::guidance {
namespace {

/// Byte the planner stack is painted with before the thread starts.
constexpr unsigned char kPaint = 0xA5;
/// Stack alignment and size granule (a page).
constexpr std::size_t kPage = 4096;

std::int64_t now_ns() noexcept {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

}  // namespace

PlanWorker::PlanWorker(const PdgLimits& limits, const PdgWeights& weights,
                       const PdgSearchSettings& settings) noexcept
    : planner_(limits, weights, settings),
      limits_(planner_.limits()),
      settings_(planner_.settings()) {}

void PlanWorker::FreeStack::operator()(unsigned char* p) const noexcept {
  std::free(p);  // NOLINT(cppcoreguidelines-no-malloc,cppcoreguidelines-owning-memory)
}

PlanWorker::~PlanWorker() { stop_thread(); }

bool PlanWorker::start_thread(std::size_t stack_bytes, int nice_increment) noexcept {
  if (started_) {
    return true;
  }
  const std::size_t min_bytes = std::max(static_cast<std::size_t>(PTHREAD_STACK_MIN), kPage);
  const std::size_t bytes = ((std::max(stack_bytes, min_bytes) + kPage - 1) / kPage) * kPage;
  // A raw, page-aligned block from the C heap (bytes is a multiple of the page), at init.
  // NOLINTNEXTLINE(cppcoreguidelines-no-malloc,cppcoreguidelines-owning-memory)
  stack_.reset(static_cast<unsigned char*>(std::aligned_alloc(kPage, bytes)));
  if (stack_ == nullptr) {
    return false;
  }
  stack_bytes_ = bytes;
  std::memset(stack_.get(), kPaint, bytes);
  nice_ = nice_increment;
  pthread_attr_t attr;
  if (pthread_attr_init(&attr) != 0) {
    return false;
  }
  const bool ok = pthread_attr_setstack(&attr, stack_.get(), bytes) == 0 &&
                  pthread_create(&thread_, &attr, &PlanWorker::thread_main, this) == 0;
  pthread_attr_destroy(&attr);
  if (!ok) {
    return false;
  }
  pthread_setname_np(thread_, "hs-planner");
  started_ = true;
  // Wait until the thread has set its priority, so the caller can report it at init.
  std::unique_lock<std::mutex> lock(mutex_);
  cv_.wait(lock, [this] { return ready_; });
  return true;
}

void PlanWorker::stop_thread() noexcept {
  if (!started_) {
    return;
  }
  {
    const std::scoped_lock lock(mutex_);
    stop_ = true;
    ++generation_;
    live_generation_.store(generation_, std::memory_order_release);
  }
  cv_.notify_all();
  pthread_join(thread_, nullptr);
  started_ = false;
}

void* PlanWorker::thread_main(void* self) noexcept {
  auto* const worker = static_cast<PlanWorker*>(self);
  // A lower priority than the loop: raise this thread's niceness (Linux sets it per thread).
  // Failure leaves it at the loop's priority; the handoff does not depend on it.
  int applied = 0;
  int error = 0;
  if (worker->nice_ > 0) {
    errno = 0;
    const int current = getpriority(PRIO_PROCESS, static_cast<id_t>(gettid()));
    if (errno == 0 &&
        setpriority(PRIO_PROCESS, static_cast<id_t>(gettid()), current + worker->nice_) == 0) {
      applied = worker->nice_;
    } else {
      error = errno;  // from getpriority or setpriority
    }
  }
  {
    const std::scoped_lock lock(worker->mutex_);
    worker->nice_applied_ = applied;
    worker->nice_errno_ = error;
    worker->ready_ = true;
  }
  worker->cv_.notify_all();
  worker->run();
  return nullptr;
}

void PlanWorker::run() noexcept {
  std::unique_lock<std::mutex> lock(mutex_);
  for (;;) {
    cv_.wait(lock, [this] { return stop_ || (state_ == State::kPosted && !held_); });
    if (stop_) {
      return;
    }
    const PlanRequest request = request_;
    const std::uint64_t generation = generation_;
    state_ = State::kBusy;
    lock.unlock();
    const bool done = solve(request, generation, true);
    const std::int64_t t = now_ns();
    lock.lock();
    if (!done || generation_ != generation) {
      continue;  // abandoned: state_ belongs to a later post() or cancel()
    }
    result_ = planner_.plan();
    state_ = State::kDone;
    ++stats_.solved;
    const std::int64_t dt = t - posted_ns_;
    stats_.max_solve_ns = std::max(stats_.max_solve_ns, dt);
    std::int64_t& kind = request.window ? stats_.max_window_ns : stats_.max_search_ns;
    kind = std::max(kind, dt);
    stats_.max_units = std::max(stats_.max_units, result_.units);
    cv_.notify_all();
  }
}

bool PlanWorker::solve(const PlanRequest& r, std::uint64_t generation, bool pausable) noexcept {
  if (r.window) {
    planner_.request_window(r.input, r.t0_s, r.tf_lo_s, r.tf_hi_s, r.evaluations, r.anchor_tf_s);
  } else {
    planner_.request(r.input, r.t0_s);
  }
  // One unit at a time, so an abandoned request stops within one unit of work.
  for (int units = 1;; ++units) {
    if (planner_.step(1)) {
      return true;
    }
    if (pausable && units == pause_after_units_.load(std::memory_order_relaxed)) {
      pause_here();
    }
    if (live_generation_.load(std::memory_order_acquire) != generation) {
      planner_.cancel();
      return false;
    }
  }
}

void PlanWorker::post(const PlanRequest& request) noexcept {
  {
    const std::scoped_lock lock(mutex_);
    if (state_ == State::kPosted || state_ == State::kBusy) {
      ++stats_.abandoned;
    }
    request_ = request;
    ++generation_;
    live_generation_.store(generation_, std::memory_order_release);
    state_ = State::kPosted;
    posted_ns_ = now_ns();
  }
  cv_.notify_all();
}

bool PlanWorker::take(bool wait, PdgPlan& out) noexcept {
  last_wait_ns_ = 0;
  std::unique_lock<std::mutex> lock(mutex_);
  if (state_ == State::kIdle || (held_ && !wait)) {
    return false;
  }
  if (!started_) {
    // Inline: solve here, in the caller's thread.
    const PlanRequest request = request_;
    const std::uint64_t generation = generation_;
    lock.unlock();
    static_cast<void>(solve(request, generation, false));
    lock.lock();
    result_ = planner_.plan();
    ++stats_.solved;
    stats_.max_units = std::max(stats_.max_units, result_.units);
    state_ = State::kDone;
  }
  if (state_ != State::kDone) {
    if (!wait) {
      return false;
    }
    const std::int64_t t0 = now_ns();
    cv_.wait(lock, [this] { return state_ == State::kDone; });
    last_wait_ns_ = now_ns() - t0;
    ++stats_.waits;
    stats_.max_wait_ns = std::max(stats_.max_wait_ns, last_wait_ns_);
  }
  out = result_;
  state_ = State::kIdle;
  return true;
}

void PlanWorker::cancel() noexcept {
  const std::scoped_lock lock(mutex_);
  if (state_ == State::kPosted || state_ == State::kBusy) {
    ++stats_.abandoned;
  }
  ++generation_;
  live_generation_.store(generation_, std::memory_order_release);
  state_ = State::kIdle;
}

void PlanWorker::hold_for_test(bool held) noexcept {
  {
    const std::scoped_lock lock(mutex_);
    held_ = held;
  }
  cv_.notify_all();
}

void PlanWorker::pause_here() noexcept {
  std::unique_lock<std::mutex> lock(mutex_);
  paused_ = true;
  cv_.notify_all();
  cv_.wait(lock, [this] { return stop_ || !paused_; });
}

void PlanWorker::pause_after_units_for_test(int units) noexcept {
  pause_after_units_.store(units, std::memory_order_relaxed);
}

void PlanWorker::wait_paused_for_test() noexcept {
  std::unique_lock<std::mutex> lock(mutex_);
  cv_.wait(lock, [this] { return paused_; });
}

void PlanWorker::release_pause_for_test() noexcept {
  pause_after_units_.store(-1, std::memory_order_relaxed);
  {
    const std::scoped_lock lock(mutex_);
    paused_ = false;
  }
  cv_.notify_all();
}

int PlanWorker::nice_applied() const noexcept {
  const std::scoped_lock lock(mutex_);
  return nice_applied_;
}

int PlanWorker::nice_errno() const noexcept {
  const std::scoped_lock lock(mutex_);
  return nice_errno_;
}

bool PlanWorker::outstanding() const noexcept {
  const std::scoped_lock lock(mutex_);
  return state_ != State::kIdle;
}

bool PlanWorker::result_ready() const noexcept {
  const std::scoped_lock lock(mutex_);
  if (held_ || state_ == State::kIdle) {
    return false;
  }
  return !started_ || state_ == State::kDone;
}

bool PlanWorker::pending_request(PlanRequest& out) const noexcept {
  const std::scoped_lock lock(mutex_);
  if (state_ == State::kIdle) {
    return false;
  }
  out = request_;
  return true;
}

int PlanWorker::max_units(const PlanRequest& r) const noexcept {
  if (r.window) {
    return std::clamp(r.evaluations, 1, settings_.golden_evaluations) *
           (1 + settings_.max_iterations_per_solve);
  }
  return settings_.max_units();
}

PlanWorkerStats PlanWorker::stats() const noexcept {
  const std::scoped_lock lock(mutex_);
  return stats_;
}

std::size_t PlanWorker::stack_high_water_bytes() const noexcept {
  if (stack_ == nullptr || started_) {
    return 0;
  }
  // The stack grows down from stack_ + stack_bytes_: the lowest overwritten byte is the
  // deepest point reached (glibc also keeps the thread descriptor and TLS at the top).
  std::size_t i = 0;
  const unsigned char* const base = stack_.get();
  while (i < stack_bytes_ && base[i] == kPaint) {
    ++i;
  }
  return stack_bytes_ - i;
}

}  // namespace hoverslam::guidance
