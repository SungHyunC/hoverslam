#include "hoverslam/executive.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <csignal>
#include <thread>
#include <cstdint>
#include <optional>
#include <span>

#include "hoverslam/config.hpp"
#include "hoverslam/cycle_stats.hpp"
#include "hoverslam/event_queue.hpp"
#include "hoverslam/exit_code.hpp"
#include "hoverslam/flight_computer.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/transport.hpp"

namespace hoverslam {
namespace {

using std::chrono::duration_cast;
using std::chrono::microseconds;
using std::chrono::nanoseconds;

/// Supported fsw rate: physics_rate_hz / fsw_rate_divider (docs/icd.md, section 6.1).
constexpr std::uint32_t kFswRateHz = 100;
/// Longest single wait, so deadlines are re-checked even on a quiet link.
constexpr microseconds kMaxWait{100'000};

[[nodiscard]] Clock::duration to_duration(double s) noexcept {
  return duration_cast<Clock::duration>(std::chrono::duration<double>(s));
}

}  // namespace

Executive::Executive(FlightComputer& fc, Transport& transport, const Clock& clock,
                     const ExecutiveConfig& config, ReplicaLink* replica) noexcept
    : fc_(&fc),
      transport_(&transport),
      clock_(&clock),
      config_(config),
      replica_(replica),
      stats_(static_cast<std::uint64_t>(config.cycle_budget_s * 1e9)),
      start_(clock.now()),
      last_sim_rx_(start_),
      linger_until_(start_) {}

ExitCode Executive::run() noexcept {
  for (;;) {
    if (const std::optional<ExitCode> code = poll_once(); code.has_value()) {
      return *code;
    }
  }
}

std::optional<ExitCode> Executive::poll_once() noexcept {
  if (exit_.has_value()) {
    return exit_;
  }
  const Clock::time_point now = clock_->now();
  Clock::time_point deadline = now;
  switch (phase_) {
    case Phase::kHandshake:
      deadline = start_ + to_duration(config_.handshake_timeout_s);
      break;
    case Phase::kRunning:
      deadline = last_sim_rx_ + to_duration(config_.lockstep_timeout_s);
      break;
    case Phase::kLinger:
      deadline = linger_until_;
      break;
    case Phase::kDone:
      break;
  }
  const microseconds wait =
      std::clamp(duration_cast<microseconds>(deadline - now), microseconds{0}, kMaxWait);
  if (const std::optional<Datagram> d = transport_->receive(rx_buffer_, wait); d.has_value()) {
    if (d->size > rx_buffer_.size()) {
      ++counters_.decode_errors;  // Truncated oversize datagram.
    } else {
      handle(d->link, std::span<const std::uint8_t>(rx_buffer_).first(d->size));
    }
  }
  check_deadlines(clock_->now());
  return exit_;
}

void Executive::check_deadlines(Clock::time_point now) noexcept {
  if (exit_.has_value()) {
    return;
  }
  switch (phase_) {
    case Phase::kHandshake:
      if (now - start_ >= to_duration(config_.handshake_timeout_s)) {
        phase_ = Phase::kDone;
        exit_ = ExitCode::kHandshakeTimeout;
      }
      break;
    case Phase::kRunning:
      if (now - last_sim_rx_ >= to_duration(config_.lockstep_timeout_s)) {
        lockstep_lost(now);
      }
      break;
    case Phase::kLinger:
      if (now >= linger_until_) {
        phase_ = Phase::kDone;
        exit_ = ExitCode::kOk;
      }
      break;
    case Phase::kDone:
      break;
  }
}

void Executive::lockstep_lost(Clock::time_point now) noexcept {
  // Safe the vehicle in our last output, tell the ground, exit 4 (docs/icd.md, 6.3).
  const double silent_s = std::chrono::duration<double>(now - last_sim_rx_).count();
  fc_->set_fault(msgs::FaultCode::kLockstepLost, true, static_cast<float>(silent_s));
  const msgs::ActuatorCommand safe = fc_->safe_command();
  msgs::encode_into(safe, out_meta(seq_command_), cached_command_);
  transport_->send_to_sim(cached_command_);
  send_events(EventQueue::kCapacity);
  phase_ = Phase::kDone;
  exit_ = ExitCode::kLockstepTimeout;
}

msgs::PacketMeta Executive::out_meta(std::uint16_t& counter) noexcept {
  msgs::PacketMeta meta = last_meta_;
  meta.seq_count = counter;
  counter = static_cast<std::uint16_t>((counter + 1U) & msgs::kSeqCountMask);
  return meta;
}

void Executive::handle(Link link, std::span<const std::uint8_t> datagram) noexcept {
  if (link == Link::kUplink) {
    on_command(datagram);
    return;
  }
  // A replica's own messages: stamps and controls on the lockstep link, the test port.
  if (replica_ != nullptr &&
      replica_->handle(link, datagram, *transport_, last_meta_.tick, last_meta_.met_us)) {
    return;
  }
  const std::optional<std::uint16_t> apid = msgs::peek_apid(datagram);
  if (!apid.has_value()) {
    ++counters_.decode_errors;
    return;
  }
  switch (*apid) {
    case msgs::SimHello::kApid:
      on_sim_hello(datagram);
      break;
    case msgs::SensorFrame::kApid:
      on_sensor_frame(datagram);
      break;
    case msgs::SimShutdown::kApid:
      on_sim_shutdown(datagram);
      break;
    default:
      ++counters_.decode_errors;
      break;
  }
}

void Executive::on_sim_hello(std::span<const std::uint8_t> datagram) noexcept {
  msgs::SimHello hello{};
  msgs::PacketMeta meta{};
  if (msgs::decode(datagram, hello, meta) != msgs::DecodeError::kOk) {
    ++counters_.decode_errors;
    return;
  }
  if (phase_ == Phase::kRunning && hello_ok_ && !first_frame_) {
    transport_->send_to_sim(hello_ack_);  // Our ack was lost: answer again, same bytes.
    last_sim_rx_ = clock_->now();
    return;
  }
  if (phase_ != Phase::kHandshake) {
    ++counters_.unexpected;
    return;
  }
  msgs::FswHelloAck ack{};
  ack.protocol_version = msgs::kProtocolVersion;
  ack.schema_hash = msgs::kSchemaHash;
  if (hello.protocol_version != msgs::kProtocolVersion) {
    ack.status = msgs::HandshakeStatus::kProtocolMismatch;
  } else if (hello.schema_hash != msgs::kSchemaHash) {
    ack.status = msgs::HandshakeStatus::kSchemaMismatch;
  } else if (hello.fsw_rate_divider == 0 || hello.physics_rate_hz % hello.fsw_rate_divider != 0 ||
             hello.physics_rate_hz / hello.fsw_rate_divider != kFswRateHz) {
    ack.status = msgs::HandshakeStatus::kRateUnsupported;
  } else {
    ack.status = msgs::HandshakeStatus::kOk;
  }
  last_meta_.tick = hello.start_tick;
  last_meta_.met_us = meta.met_us;
  msgs::encode_into(ack, out_meta(seq_hello_ack_), hello_ack_);
  transport_->send_to_sim(hello_ack_);
  if (ack.status != msgs::HandshakeStatus::kOk) {
    phase_ = Phase::kDone;
    exit_ = ExitCode::kInterfaceMismatch;
    return;
  }
  hello_ok_ = true;
  // As fast as possible, a divert plan's handoff cycle waits for the plan, so every flight is
  // bit-identical on every host; in real time a plan not ready there is a planner overrun
  // (docs/fsw/guidance.md, "Planner thread and handoff").
  pacing_ = hello.pacing;
  // A replica sets the rule per frame (ReplicaLink::begin_cycle).
  fc_->set_wait_for_plans(hello.pacing == msgs::PacingMode::kAsFastAsPossible);
  divider_ = hello.fsw_rate_divider;
  start_tick_ = hello.start_tick;
  phase_ = Phase::kRunning;
  last_sim_rx_ = clock_->now();
}

void Executive::on_sensor_frame(std::span<const std::uint8_t> datagram) noexcept {
  const Clock::time_point t0 = clock_->now();
  msgs::SensorFrame frame{};
  msgs::PacketMeta meta{};
  if (msgs::decode(datagram, frame, meta) != msgs::DecodeError::kOk) {
    ++counters_.decode_errors;
    return;
  }
  if (phase_ != Phase::kRunning) {
    ++counters_.unexpected;
    return;
  }
  last_sim_rx_ = t0;
  if (first_frame_ && meta.tick == last_meta_.tick) {
    // Retransmission: our ActuatorCommand was lost. Re-send it; never re-run GNC.
    ++counters_.duplicate_frames;
    transport_->send_to_sim(cached_command_);
    if (replica_ != nullptr) {
      transport_->send_to_sim(replica_->status());
    }
    return;
  }
  if ((first_frame_ && meta.tick < last_meta_.tick) || (!first_frame_ && meta.tick < start_tick_)) {
    ++counters_.stale_frames;
    return;
  }
  const std::uint64_t expected = first_frame_ ? last_meta_.tick + divider_ : start_tick_;
  if (meta.tick > expected) {
    ++counters_.lockstep_gaps;
    fc_->info_event(msgs::InfoCode::kLockstepGap, msgs::Severity::kWarning,
                    static_cast<float>(meta.tick - expected));
  }
  first_frame_ = true;
  last_meta_.tick = meta.tick;
  last_meta_.met_us = meta.met_us;

  if (replica_ != nullptr) {
    if (!replica_step(frame, meta, t0)) {
      return;
    }
  } else {
    CycleTiming timing;
    timing.last_us = CycleStats::to_us(stats_.last_ns());
    timing.max_us = CycleStats::to_us(stats_.max_ns());
    timing.overruns = stats_.overruns();
    fc_->set_timing(timing);

    const msgs::ActuatorCommand command = fc_->step(frame, meta);
    msgs::encode_into(command, out_meta(seq_command_), cached_command_);
    transport_->send_to_sim(cached_command_);
    const Clock::time_point t1 = clock_->now();
    // A cycle that waited for its divert plan (as fast as possible) counts without the wait:
    // in real time the planner runs beside the loop, and the wait is the simulation's.
    stats_.record(static_cast<std::uint64_t>(std::max<std::int64_t>(
                      0, std::chrono::duration_cast<nanoseconds>(t1 - t0).count() -
                             fc_->plan_wait_ns())),
                  meta.met_us, static_cast<std::uint8_t>(command.mode), fc_->planner_units());
  }

  if (divider_ != 0 && (meta.tick / divider_) % 2 == 0) {
    send_state();  // 50 Hz: every second fsw cycle (docs/icd.md, section 7).
  }
  if (divider_ != 0 && (meta.tick / divider_) % kPlanPeriodCycles == kPlanPhaseCycles) {
    send_plan();  // 2 Hz while a plan exists (docs/icd.md, section 7).
  }
  if (divider_ != 0 && (meta.tick / divider_) % kHealthPeriodCycles == kHealthPhaseCycles) {
    send_sensor_health();  // 10 Hz (docs/icd.md, section 7).
  }
  send_events(EventQueue::kMaxPerCycle);
}

bool Executive::replica_step(const msgs::SensorFrame& frame, const msgs::PacketMeta& meta,
                             Clock::time_point t0) noexcept {
  switch (replica_->begin_cycle(meta.tick, *fc_, pacing_ == msgs::PacingMode::kRealtime)) {
    case ReplicaLink::Action::kCrash:
      // Test only (X1): the abrupt end of a process, seen by the voter's waitpid.
      static_cast<void>(std::raise(SIGKILL));
      break;
    case ReplicaLink::Action::kHang:
      // Test only (X2): alive and silent until the voter kills it.
      for (;;) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
      }
    case ReplicaLink::Action::kNone:
      break;
  }
  // Ground commands stamped for this cycle enter as if they had arrived on the uplink now.
  for (std::size_t i = 0; i < replica_->due_commands(); ++i) {
    on_command(replica_->due_command(i));
  }
  // No host measurement enters the state or the telemetry (docs/fdir.md section 5.3): no
  // LOOP_OVERRUN, and the execution times reach the voter in ReplicaStatus only.
  fc_->set_timing(CycleTiming{});
  const msgs::ActuatorCommand command = fc_->step(frame, meta);
  const Clock::time_point t1 = clock_->now();
  const std::int64_t wait_ns = fc_->plan_wait_ns();
  const auto exec_ns = static_cast<std::uint64_t>(std::max<std::int64_t>(
      0, std::chrono::duration_cast<nanoseconds>(t1 - t0).count() - wait_ns));
  stats_.record(exec_ns, meta.met_us, static_cast<std::uint8_t>(command.mode),
                fc_->planner_units());
  const std::array<std::uint16_t, 7> seqs = {seq_hello_ack_, seq_command_, seq_shutdown_ack_,
                                             seq_state_,     seq_health_,  seq_event_,
                                             seq_plan_};
  constexpr std::int64_t kNsPerUs = 1000;
  // The command's sequence count is part of the state: take it before the digest.
  const msgs::PacketMeta command_meta = out_meta(seq_command_);
  if (!replica_->end_cycle(command, *fc_, meta, divider_, CycleStats::to_us(exec_ns),
                           static_cast<std::uint32_t>(std::max<std::int64_t>(0, wait_ns) /
                                                      kNsPerUs),
                           stats_.overruns(), seqs)) {
    // Self-halt (docs/fdir.md section 5.5): a non-finite value, nothing sent for this frame.
    phase_ = Phase::kDone;
    exit_ = ExitCode::kSelfHalt;
    return false;
  }
  msgs::encode_into(command, command_meta, cached_command_);
  transport_->send_to_sim(cached_command_);
  transport_->send_to_sim(replica_->status());
  return true;
}

void Executive::send_sensor_health() noexcept {
  const msgs::SensorHealth health = fc_->sensor_health();
  msgs::SensorHealth::Buffer buf{};
  msgs::encode_into(health, out_meta(seq_health_), buf);
  transport_->send_to_ground(buf);
  ++counters_.health_sent;
}

void Executive::send_plan() noexcept {
  msgs::GuidancePlan plan{};
  if (!fc_->guidance_plan(plan)) {
    return;
  }
  msgs::GuidancePlan::Buffer buf{};
  msgs::encode_into(plan, out_meta(seq_plan_), buf);
  transport_->send_to_ground(buf);
  ++counters_.plans_sent;
}

void Executive::send_state() noexcept {
  const msgs::TelemetryState state = fc_->telemetry();
  msgs::TelemetryState::Buffer buf{};
  msgs::encode_into(state, out_meta(seq_state_), buf);
  transport_->send_to_ground(buf);
  ++counters_.telemetry_sent;
}

void Executive::send_events(std::size_t max_events) noexcept {
  EventQueue& events = fc_->events();
  for (std::size_t i = 0; i < max_events; ++i) {
    const std::optional<msgs::TelemetryEvent> event = events.pop();
    if (!event.has_value()) {
      break;
    }
    msgs::TelemetryEvent::Buffer buf{};
    msgs::encode_into(*event, out_meta(seq_event_), buf);
    transport_->send_to_ground(buf);
    ++counters_.events_sent;
  }
}

void Executive::on_sim_shutdown(std::span<const std::uint8_t> datagram) noexcept {
  msgs::SimShutdown shutdown{};
  msgs::PacketMeta meta{};
  if (msgs::decode(datagram, shutdown, meta) != msgs::DecodeError::kOk) {
    ++counters_.decode_errors;
    return;
  }
  if (phase_ == Phase::kLinger) {
    transport_->send_to_sim(shutdown_ack_);  // The sim did not get our ack: repeat it.
    return;
  }
  if (phase_ != Phase::kRunning) {
    ++counters_.unexpected;
    return;
  }
  msgs::FswShutdownAck ack{};
  ack.cycles_completed = stats_.count();
  ack.exec_time_max_us = CycleStats::to_us(stats_.max_ns());
  ack.overruns = stats_.overruns();
  msgs::encode_into(ack, out_meta(seq_shutdown_ack_), shutdown_ack_);
  transport_->send_to_sim(shutdown_ack_);
  // Flush every pending event so the ground has the complete record.
  send_events(EventQueue::kCapacity);
  phase_ = Phase::kLinger;
  linger_until_ = clock_->now() + to_duration(config_.shutdown_linger_s);
}

void Executive::on_command(std::span<const std::uint8_t> datagram) noexcept {
  msgs::Command cmd{};
  msgs::PacketMeta meta{};
  const msgs::DecodeError error = msgs::decode(datagram, cmd, meta);
  if (error == msgs::DecodeError::kBadEnum) {
    // Framing and CRC are good and the opcode is Command's only enum: an opcode this build
    // does not define (docs/icd.md section 8.2). Nack it from the raw bytes.
    ++counters_.unknown_opcodes;
    const auto seq = msgs::wire::get<std::uint32_t>(datagram, msgs::kHeaderSize + 0);
    const auto opcode = msgs::wire::get<std::uint8_t>(datagram, msgs::kHeaderSize + 4);
    fc_->nack_unknown_opcode(seq, opcode);
    return;
  }
  if (error != msgs::DecodeError::kOk) {
    ++counters_.decode_errors;  // Untrusted sequence number: drop without a nack (8.2).
    return;
  }
  ++counters_.commands;
  fc_->enqueue_uplink(cmd);
}

}  // namespace hoverslam
