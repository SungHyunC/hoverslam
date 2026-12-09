#pragma once

// SIL executive: the lockstep client of docs/icd.md, section 6.
//
//   handshake  answer SimHello with FswHelloAck (protocol, schema hash, rate checks)
//   running    one FlightComputer::step per new SensorFrame, answered with ActuatorCommand;
//              cached re-send for duplicates, stale frames dropped, gaps reported;
//              TelemetryState every 2nd cycle, up to 8 TelemetryEvents per cycle;
//              uplinked Commands queued for the next cycle
//   shutdown   FswShutdownAck with run statistics, flush events, linger for duplicates
//
// Wall-clock timeouts: handshake (exit 3), lockstep lost (engine off, fault event, exit 4).
// Triplex replica mode (a ReplicaLink; docs/fdir.md section 5): stamps, controls and test
// injections are the replica's, each ActuatorCommand is followed by its ReplicaStatus, the
// host timing never enters the flight computer, and a non-finite state halts (exit 8).
// The executive owns no heap memory and does not allocate per cycle.

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <span>

#include "hoverslam/config.hpp"
#include "hoverslam/cycle_stats.hpp"
#include "hoverslam/exit_code.hpp"
#include "hoverslam/flight_computer.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/replica.hpp"
#include "hoverslam/transport.hpp"

namespace hoverslam {

/// Link-level counters (diagnostics; printed in the run summary).
struct ExecutiveCounters {
  std::uint64_t decode_errors = 0;     ///< Datagrams that failed strict decoding.
  std::uint64_t unexpected = 0;        ///< Valid packets that make no sense in the phase.
  std::uint64_t duplicate_frames = 0;  ///< SensorFrame(n) re-answered from the cache.
  std::uint64_t stale_frames = 0;      ///< SensorFrame older than the last one, dropped.
  std::uint64_t lockstep_gaps = 0;     ///< SensorFrames that skipped ticks.
  std::uint64_t commands = 0;          ///< Command packets accepted into the queue.
  std::uint64_t unknown_opcodes = 0;   ///< Commands nacked UNKNOWN_OPCODE (section 8.2).
  std::uint64_t plans_sent = 0;        ///< GuidancePlan packets.
  std::uint64_t telemetry_sent = 0;
  std::uint64_t health_sent = 0;       ///< SensorHealth packets.
  std::uint64_t events_sent = 0;
};

class Executive {
 public:
  /// GuidancePlan goes out on fsw cycles with (tick / divider) % 50 == 25 (docs/icd.md 7).
  static constexpr std::uint64_t kPlanPeriodCycles = 50;
  static constexpr std::uint64_t kPlanPhaseCycles = 25;
  /// SensorHealth every 10th cycle (10 Hz), on cycles 3, 13, ... so that it shares no cycle
  /// with GuidancePlan or the voter's VoterStatus (docs/icd.md section 7).
  static constexpr std::uint64_t kHealthPeriodCycles = 10;
  static constexpr std::uint64_t kHealthPhaseCycles = 3;
  enum class Phase : std::uint8_t { kHandshake, kRunning, kLinger, kDone };

  /// `replica`: triplex replica mode (nullptr: simplex).
  Executive(FlightComputer& fc, Transport& transport, const Clock& clock,
            const ExecutiveConfig& config, ReplicaLink* replica = nullptr) noexcept;

  /// Runs until the process should exit and returns its exit code.
  [[nodiscard]] ExitCode run() noexcept;

  /// One iteration: waits for at most one datagram, handles it, checks the deadlines.
  /// Returns the exit code once the run is over.
  [[nodiscard]] std::optional<ExitCode> poll_once() noexcept;

  /// Handles one datagram (exposed for tests).
  void handle(Link link, std::span<const std::uint8_t> datagram) noexcept;

  [[nodiscard]] Phase phase() const noexcept { return phase_; }
  [[nodiscard]] const CycleStats& stats() const noexcept { return stats_; }
  [[nodiscard]] const ExecutiveCounters& counters() const noexcept { return counters_; }
  [[nodiscard]] std::optional<ExitCode> exit_code() const noexcept { return exit_; }
  /// Pacing the sim announced in SimHello (real time until then).
  [[nodiscard]] msgs::PacingMode pacing() const noexcept { return pacing_; }

 private:
  void on_sim_hello(std::span<const std::uint8_t> datagram) noexcept;
  void on_sensor_frame(std::span<const std::uint8_t> datagram) noexcept;
  void on_sim_shutdown(std::span<const std::uint8_t> datagram) noexcept;
  void on_command(std::span<const std::uint8_t> datagram) noexcept;
  void send_state() noexcept;
  void send_plan() noexcept;
  void send_sensor_health() noexcept;
  void send_events(std::size_t max_events) noexcept;
  void check_deadlines(Clock::time_point now) noexcept;
  void lockstep_lost(Clock::time_point now) noexcept;
  [[nodiscard]] msgs::PacketMeta out_meta(std::uint16_t& counter) noexcept;
  /// Replica mode: the cycle around the step (stamps, injections, status). False: no answer.
  [[nodiscard]] bool replica_step(const msgs::SensorFrame& frame, const msgs::PacketMeta& meta,
                                  Clock::time_point t0) noexcept;

  FlightComputer* fc_;
  Transport* transport_;
  const Clock* clock_;
  ExecutiveConfig config_;
  ReplicaLink* replica_;
  CycleStats stats_;
  ExecutiveCounters counters_;

  Phase phase_ = Phase::kHandshake;
  std::optional<ExitCode> exit_;
  Clock::time_point start_;
  Clock::time_point last_sim_rx_;
  Clock::time_point linger_until_;

  // Lockstep state.
  bool hello_ok_ = false;
  bool first_frame_ = false;    ///< At least one SensorFrame answered.
  std::uint32_t divider_ = 10;  ///< fsw_rate_divider from SimHello.
  msgs::PacingMode pacing_ = msgs::PacingMode::kRealtime;  ///< From SimHello.
  std::uint64_t start_tick_ = 0;
  msgs::PacketMeta last_meta_{};
  msgs::FswHelloAck::Buffer hello_ack_{};
  msgs::ActuatorCommand::Buffer cached_command_{};
  msgs::FswShutdownAck::Buffer shutdown_ack_{};
  std::array<std::uint8_t, msgs::kMaxDatagramSize> rx_buffer_{};

  // CCSDS sequence counts per APID sent.
  std::uint16_t seq_hello_ack_ = 0;
  std::uint16_t seq_command_ = 0;
  std::uint16_t seq_shutdown_ack_ = 0;
  std::uint16_t seq_state_ = 0;
  std::uint16_t seq_health_ = 0;
  std::uint16_t seq_event_ = 0;
  std::uint16_t seq_plan_ = 0;
};

}  // namespace hoverslam
