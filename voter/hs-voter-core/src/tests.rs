//! Scenario tests of the voter core, with no process and no socket: the
//! harness feeds datagrams and times, and records every output.

extern crate std;

use std::boxed::Box;
use std::vec::Vec;

use super::*;
use hs_msgs::{ShutdownReason, PROTOCOL_VERSION, SCHEMA_HASH};

#[derive(Default)]
struct MockIo {
    sim: Vec<Vec<u8>>,
    ground: Vec<Vec<u8>>,
    rep: [Vec<Vec<u8>>; CHANNELS],
    kills: Vec<usize>,
    records: Vec<(Record, Vec<u8>)>,
}

impl Io for MockIo {
    fn to_sim(&mut self, bytes: &[u8]) {
        self.sim.push(bytes.to_vec());
    }
    fn to_ground(&mut self, bytes: &[u8]) {
        self.ground.push(bytes.to_vec());
    }
    fn to_replica(&mut self, channel: usize, bytes: &[u8]) {
        self.rep[channel].push(bytes.to_vec());
    }
    fn kill(&mut self, channel: usize) {
        self.kills.push(channel);
    }
    fn record(&mut self, what: Record, bytes: &[u8]) {
        self.records.push((what, bytes.to_vec()));
    }
}

fn meta(tick: u64) -> PacketMeta {
    PacketMeta {
        seq_count: (tick / 10 % 16384) as u16,
        tick,
        met_us: tick * 1000,
    }
}

fn hello_bytes(pacing: PacingMode) -> Vec<u8> {
    SimHello {
        protocol_version: PROTOCOL_VERSION,
        schema_hash: SCHEMA_HASH,
        physics_rate_hz: 1000,
        fsw_rate_divider: 10,
        pacing,
        seed: 1,
        start_tick: 0,
    }
    .encode(&meta(0))
    .to_vec()
}

fn frame_bytes(tick: u64) -> Vec<u8> {
    SensorFrame::default().encode(&meta(tick)).to_vec()
}

fn command_bytes(tick: u64, throttle: f64) -> Vec<u8> {
    ActuatorCommand {
        throttle,
        ..Default::default()
    }
    .encode(&meta(tick))
    .to_vec()
}

#[derive(Clone, Copy)]
struct St {
    digest: u64,
    plan_due: u64,
    ready: bool,
    wait_us: u32,
    exec_us: u32,
}

const ST: St = St {
    digest: 0xABCD,
    plan_due: 0,
    ready: false,
    wait_us: 0,
    exec_us: 800,
};

fn status_bytes(k: usize, tick: u64, s: St) -> Vec<u8> {
    ReplicaStatus {
        channel: channel_id(k),
        state_digest: s.digest,
        plan_due_tick: s.plan_due,
        plan_ready: s.ready,
        planner_wait_us: s.wait_us,
        exec_time_us: s.exec_us,
        ..Default::default()
    }
    .encode(&meta(tick))
    .to_vec()
}

fn stamp_ack(k: usize, seq: u32) -> Vec<u8> {
    CommandStampAck {
        channel: channel_id(k),
        stamp_seq: seq,
    }
    .encode(&meta(0))
    .to_vec()
}

fn control_ack(k: usize, seq: u32) -> Vec<u8> {
    ReplicaControlAck {
        channel: channel_id(k),
        control_seq: seq,
    }
    .encode(&meta(0))
    .to_vec()
}

fn tick_of(bytes: &[u8]) -> u64 {
    u64::from_be_bytes(bytes[6..14].try_into().unwrap())
}

fn apid_of(bytes: &[u8]) -> u16 {
    peek_apid(bytes).unwrap()
}

struct H {
    v: Box<Voter>,
    io: MockIo,
    now: u64,
}

impl H {
    fn new(pacing: PacingMode, cfg: Config) -> Self {
        let mut h = Self {
            v: Box::new(Voter::new(cfg)),
            io: MockIo::default(),
            now: 1_000_000,
        };
        let hello = hello_bytes(pacing);
        h.v.on_sim(h.now, &hello, &mut h.io);
        for k in 0..CHANNELS {
            assert_eq!(
                h.io.rep[k],
                std::slice::from_ref(&hello),
                "hello fanned out to {k}"
            );
            h.ack_hello(k, HandshakeStatus::Ok);
        }
        assert_eq!(h.io.sim.len(), 1, "one FswHelloAck to the sim");
        h.io = MockIo::default();
        h
    }

    fn afap() -> Self {
        Self::new(PacingMode::AsFastAsPossible, Config::default())
    }

    fn rt() -> Self {
        Self::new(PacingMode::Realtime, Config::default())
    }

    fn ack_hello(&mut self, k: usize, status: HandshakeStatus) {
        let ack = FswHelloAck {
            protocol_version: PROTOCOL_VERSION,
            schema_hash: SCHEMA_HASH,
            status,
        }
        .encode(&meta(0));
        self.v.on_replica(self.now, k, &ack, &mut self.io);
    }

    fn at(&mut self, t: u64) {
        assert!(t >= self.now);
        self.now = t;
        self.v.poll(t, &mut self.io);
    }

    fn advance(&mut self, dt: u64) {
        self.at(self.now + dt);
    }

    fn frame(&mut self, tick: u64) {
        self.v.on_sim(self.now, &frame_bytes(tick), &mut self.io);
    }

    fn answer(&mut self, k: usize, tick: u64, throttle: f64, s: St) {
        self.v
            .on_replica(self.now, k, &command_bytes(tick, throttle), &mut self.io);
        self.v
            .on_replica(self.now, k, &status_bytes(k, tick, s), &mut self.io);
    }

    fn answer_all(&mut self, tick: u64) {
        for k in 0..CHANNELS {
            if self.v.channel_state(k) == ChannelState::Live {
                self.answer(k, tick, 0.5, ST);
            }
        }
    }

    /// Frames (by tick) replica `k` was sent.
    fn frames_to(&self, k: usize) -> Vec<u64> {
        self.io.rep[k]
            .iter()
            .filter(|b| apid_of(b) == SensorFrame::APID)
            .map(|b| tick_of(b))
            .collect()
    }

    fn sent_of<M: Message>(&self, k: usize) -> Vec<M> {
        self.io.rep[k]
            .iter()
            .filter(|b| apid_of(b) == M::APID)
            .map(|b| M::decode(b).unwrap().0)
            .collect()
    }

    fn commands_to_sim(&self) -> Vec<(u64, f64)> {
        self.io
            .sim
            .iter()
            .filter(|b| apid_of(b) == ActuatorCommand::APID)
            .map(|b| {
                let (c, m) = ActuatorCommand::decode(b).unwrap();
                (m.tick, c.throttle)
            })
            .collect()
    }

    fn statuses(&self) -> Vec<VoterStatus> {
        self.io
            .ground
            .iter()
            .filter(|b| apid_of(b) == VoterStatus::APID)
            .map(|b| VoterStatus::decode(b).unwrap().0)
            .collect()
    }

    fn status(&self) -> VoterStatus {
        self.v.voter_status()
    }

    fn no_timer_in_past(&self) {
        if let Some(t) = self.v.next_timer() {
            assert!(t > self.now, "timer {t} not after now {}", self.now);
        }
    }
}

// --------------------------------------------------------------- handshake

#[test]
fn handshake_forwards_one_ack_and_repeats_it() {
    let mut h = H::afap();
    h.v.on_sim(h.now, &hello_bytes(PacingMode::AsFastAsPossible), &mut h.io);
    assert_eq!(h.io.sim.len(), 1, "a repeated SimHello gets the cached ack");
    assert!(
        h.io.rep.iter().all(Vec::is_empty),
        "and is not fanned out again"
    );
    assert_eq!(h.v.pacing(), PacingMode::AsFastAsPossible);
}

#[test]
fn handshake_repeats_hello_to_a_late_replica_and_isolates_a_refusal() {
    let mut v = Box::new(Voter::new(Config::default()));
    let mut io = MockIo::default();
    let hello = hello_bytes(PacingMode::AsFastAsPossible);
    v.on_sim(0, &hello, &mut io);
    let ok = FswHelloAck {
        protocol_version: PROTOCOL_VERSION,
        schema_hash: SCHEMA_HASH,
        status: HandshakeStatus::Ok,
    }
    .encode(&meta(0));
    v.on_replica(10, 0, &ok, &mut io);
    v.on_sim(100_000, &hello, &mut io);
    assert_eq!(io.rep[0].len(), 1, "A acked: not repeated");
    assert_eq!(io.rep[1].len(), 2, "B repeated");
    let refused = FswHelloAck {
        status: HandshakeStatus::SchemaMismatch,
        ..FswHelloAck::decode(&ok).unwrap().0
    }
    .encode(&meta(0));
    v.on_replica(100_010, 1, &refused, &mut io);
    assert_eq!(v.channel_state(1), ChannelState::Isolated);
    assert_eq!(v.voter_status().channel_fault[1], ChannelFault::Handshake);
    assert_eq!(io.kills, [1]);
    assert!(io.sim.is_empty(), "C has not answered yet");
    v.on_replica(100_020, 2, &ok, &mut io);
    assert_eq!(io.sim, [ok.to_vec()]);
}

#[test]
fn handshake_isolates_a_silent_replica_after_the_omission_timeout() {
    let mut v = Box::new(Voter::new(Config::default()));
    let mut io = MockIo::default();
    v.on_sim(0, &hello_bytes(PacingMode::AsFastAsPossible), &mut io);
    assert_eq!(v.next_timer(), None, "nobody acked yet: no timer");
    let ok = FswHelloAck {
        protocol_version: PROTOCOL_VERSION,
        schema_hash: SCHEMA_HASH,
        status: HandshakeStatus::Ok,
    }
    .encode(&meta(0));
    v.on_replica(10, 0, &ok, &mut io);
    v.on_replica(10, 1, &ok, &mut io);
    assert_eq!(v.next_timer(), Some(5_000_000));
    v.poll(4_999_999, &mut io);
    assert_eq!(v.channel_state(2), ChannelState::Live);
    v.poll(5_000_000, &mut io);
    assert_eq!(v.channel_state(2), ChannelState::Isolated);
    assert_eq!(v.voter_status().channel_fault[2], ChannelFault::Handshake);
    assert_eq!(io.sim, [ok.to_vec()]);
}

// ------------------------------------------------------------- the vote

#[test]
fn afap_fault_free_is_unanimous_and_forwards_the_command_unchanged() {
    let mut h = H::afap();
    for n in 0..300u64 {
        let tick = n * 10;
        h.frame(tick);
        for k in 0..CHANNELS {
            assert_eq!(h.frames_to(k).last(), Some(&tick));
        }
        h.answer(0, tick, 0.25, ST);
        h.answer(1, tick, 0.25, ST);
        assert_eq!(h.io.sim.len() as u64, n, "afap waits for every replica");
        h.answer(2, tick, 0.25, ST);
        assert_eq!(
            h.io.sim.last().unwrap(),
            &command_bytes(tick, 0.25),
            "A's datagram, byte for byte"
        );
        h.advance(500);
        h.no_timer_in_past();
    }
    let s = h.status();
    assert_eq!(s.votes, 300);
    assert_eq!(s.last_vote, VoteResult::Unanimous);
    assert_eq!(h.v.stats().results, [300, 0, 0, 0, 0]);
    assert!(h.io.kills.is_empty());
    assert_eq!(s.retransmissions, [0; 3]);
    // Every frame fanned out once, and recorded once.
    for k in 0..CHANNELS {
        assert_eq!(h.frames_to(k), (0..300).map(|n| n * 10).collect::<Vec<_>>());
    }
    assert_eq!(
        h.io.records.iter().filter(|r| r.0 == Record::Frame).count(),
        300
    );
    // VoterStatus at 10 Hz of sim time: frames with (tick / 10) % 10 == 7.
    let ticks: Vec<u64> = h.io.ground.iter().map(|b| tick_of(b)).collect();
    assert_eq!(ticks, (0..30).map(|s| s * 100 + 70).collect::<Vec<_>>());
}

#[test]
fn a_retransmitted_frame_is_never_fanned_out_twice() {
    let mut h = H::afap();
    h.frame(0);
    h.frame(0);
    assert_eq!(h.v.stats().sim_duplicates_dropped, 1);
    assert!(h.io.sim.is_empty());
    h.answer_all(0);
    assert_eq!(h.io.sim.len(), 1);
    h.frame(0);
    assert_eq!(h.io.sim.len(), 2, "answered from the cached vote");
    assert_eq!(h.io.sim[0], h.io.sim[1]);
    for k in 0..CHANNELS {
        assert_eq!(h.frames_to(k), [0]);
    }
}

#[test]
fn a_different_command_is_isolated_at_once() {
    let mut h = H::afap();
    h.frame(0);
    h.answer(0, 0, 0.5, ST);
    h.answer(1, 0, 0.5000000001, ST);
    h.answer(2, 0, 0.5, ST);
    assert_eq!(h.commands_to_sim(), [(0, 0.5)]);
    assert_eq!(h.v.channel_state(1), ChannelState::Isolated);
    let s = h.status();
    assert_eq!(s.channel_fault[1], ChannelFault::Miscompare);
    assert_eq!(s.miscompares, [0, 1, 0]);
    assert_eq!(s.isolated_tick[1], 0);
    assert_eq!(h.io.kills, [1]);
    assert_eq!(h.v.stats().results[VoteResult::Majority as usize], 1);
    // The live replicas learn it at the next frame not yet sent.
    for k in [0, 2] {
        let c: Vec<ReplicaControl> = h.sent_of(k);
        assert_eq!(c.len(), 1);
        assert_eq!(c[0].isolated_mask, 0b010);
        assert_eq!(c[0].isolated_apply_tick, 10);
        assert_eq!(c[0].channel, channel_id(k));
        // The same instruction number on every replica: it is part of their digest.
        assert_eq!(c[0].control_seq, 1);
    }
    // A state change sends a VoterStatus.
    assert_eq!(
        h.statuses().last().unwrap().channel_state[1],
        ChannelState::Isolated
    );
}

#[test]
fn a_different_digest_or_plan_due_tick_is_a_digest_miscompare() {
    for (k, st) in [
        (0usize, St { digest: 1, ..ST }),
        (
            2,
            St {
                plan_due: 250,
                ..ST
            },
        ),
    ] {
        let mut h = H::afap();
        h.frame(0);
        for j in 0..CHANNELS {
            h.answer(j, 0, 0.5, if j == k { st } else { ST });
        }
        assert_eq!(h.v.channel_state(k), ChannelState::Isolated);
        assert_eq!(h.status().channel_fault[k], ChannelFault::DigestMiscompare);
        assert_eq!(h.commands_to_sim().len(), 1);
    }
}

#[test]
fn the_control_holds_the_next_frame_until_acked_and_is_repeated() {
    let mut h = H::afap();
    h.frame(0);
    h.answer(0, 0, 0.5, ST);
    h.answer(1, 0, 0.5, ST);
    h.answer(2, 0, 0.9, ST);
    // X4b: A's control is lost; C's is gone with C.
    h.frame(10);
    assert_eq!(h.frames_to(0), [0], "frame 10 held for A until its ack");
    assert_eq!(h.frames_to(1), [0], "and for B");
    h.advance(20_000);
    let c: Vec<ReplicaControl> = h.sent_of(0);
    assert_eq!(c.len(), 2, "repeated after 20 ms");
    assert_eq!(c[0], c[1], "the same control, the same isolation tick");
    h.v.on_replica(h.now, 1, &control_ack(1, c[0].control_seq), &mut h.io);
    assert_eq!(h.frames_to(1), [0, 10], "B acked: frame 10 goes");
    h.v.on_replica(h.now, 0, &control_ack(0, c[0].control_seq), &mut h.io);
    assert_eq!(h.frames_to(0), [0, 10]);
    h.answer(0, 10, 0.5, ST);
    h.answer(1, 10, 0.5, ST);
    assert_eq!(h.commands_to_sim(), [(0, 0.5), (10, 0.5)]);
    assert_eq!(h.status().last_vote, VoteResult::DuplexAgree);
    assert_eq!(h.status().retransmissions[0], 1);
}

#[test]
fn a_crash_is_isolated_at_once_and_a_second_leaves_single() {
    let mut h = H::afap();
    h.frame(0);
    h.answer(0, 0, 0.5, ST);
    h.v.on_exit(h.now, 1, &mut h.io);
    assert_eq!(h.v.channel_state(1), ChannelState::Isolated);
    assert_eq!(h.status().channel_fault[1], ChannelFault::Exited);
    h.answer(2, 0, 0.5, ST);
    assert_eq!(h.commands_to_sim(), [(0, 0.5)]);
    assert_eq!(h.status().last_vote, VoteResult::DuplexAgree);
    for k in [0, 2] {
        let c: Vec<ReplicaControl> = h.sent_of(k);
        h.v.on_replica(h.now, k, &control_ack(k, c[0].control_seq), &mut h.io);
    }
    // X5: a second crash.
    h.frame(10);
    h.v.on_exit(h.now, 0, &mut h.io);
    h.answer(2, 10, 0.5, ST);
    assert_eq!(h.commands_to_sim(), [(0, 0.5), (10, 0.5)]);
    assert_eq!(h.status().last_vote, VoteResult::Single);
    let c: Vec<ReplicaControl> = h.sent_of(2);
    assert_eq!(c.last().unwrap().isolated_mask, 0b011);
    assert_eq!(c.last().unwrap().control_seq, 2);
    // Answers from an isolated channel are ignored.
    let before = h.v.stats().ignored;
    h.answer(0, 10, 0.1, ST);
    assert_eq!(h.v.stats().ignored, before + 2);
}

#[test]
fn two_live_that_differ_are_no_majority_and_not_resolved() {
    let mut h = H::afap();
    h.frame(0);
    h.v.on_exit(h.now, 0, &mut h.io);
    h.answer(1, 0, 0.3, ST);
    h.answer(2, 0, 0.4, ST);
    assert_eq!(
        h.commands_to_sim(),
        [(0, 0.3)],
        "lowest live channel's command"
    );
    let s = h.status();
    assert_eq!(s.last_vote, VoteResult::NoMajority);
    assert_eq!(s.no_majority_votes, 1);
    assert_eq!(h.v.channel_state(1), ChannelState::Live);
    assert_eq!(h.v.channel_state(2), ChannelState::Live);
}

#[test]
fn afap_omission_is_a_host_stall_unless_a_hang_was_injected() {
    let mut h = H::afap();
    h.frame(0);
    h.answer(0, 0, 0.5, ST);
    h.answer(2, 0, 0.5, ST);
    // B silent: retransmitted every 20 ms, never isolated before 5 s.
    let t0 = h.now;
    while let Some(t) = h.v.next_timer() {
        if t >= t0 + 5_000_000 {
            break;
        }
        h.at(t);
    }
    assert_eq!(h.v.outcome(), Outcome::Running);
    assert_eq!(h.status().retransmissions[1], 249);
    h.at(t0 + 5_000_000);
    assert_eq!(
        h.v.outcome(),
        Outcome::HostStall {
            channel: 1,
            tick: 0
        }
    );
    assert!(h.io.kills.is_empty());
    assert_eq!(h.v.next_timer(), None);

    let mut h = H::new(
        PacingMode::AsFastAsPossible,
        Config {
            injected_hang_mask: 0b010,
            ..Config::default()
        },
    );
    h.frame(0);
    h.answer(0, 0, 0.5, ST);
    h.answer(2, 0, 0.5, ST);
    h.advance(5_000_000);
    assert_eq!(h.v.outcome(), Outcome::Running);
    assert_eq!(h.v.channel_state(1), ChannelState::Isolated);
    assert_eq!(h.status().channel_fault[1], ChannelFault::Omission);
    assert_eq!(h.status().omissions, [0, 1, 0]);
    assert_eq!(h.commands_to_sim(), [(0, 0.5)]);
}

#[test]
fn a_lost_answer_is_recovered_by_retransmission() {
    // X4a: the frame to B, or B's answer, is lost: resent after 20 ms; B
    // answers it; no isolation.
    let mut h = H::afap();
    h.frame(0);
    h.answer(0, 0, 0.5, ST);
    h.answer(2, 0, 0.5, ST);
    h.advance(19_999);
    assert_eq!(h.frames_to(1), [0]);
    h.advance(1);
    assert_eq!(h.frames_to(1), [0, 0]);
    h.answer(1, 0, 0.5, ST);
    assert_eq!(h.commands_to_sim(), [(0, 0.5)]);
    assert_eq!(h.status().retransmissions, [0, 1, 0]);
    assert_eq!(h.status().last_vote, VoteResult::Unanimous);
    // A corrupted datagram is dropped and counted, nobody isolated.
    h.frame(10);
    let mut bad = command_bytes(10, 0.5);
    bad[30] ^= 0x40;
    h.v.on_replica(h.now, 0, &bad, &mut h.io);
    assert_eq!(h.v.stats().decode_errors, 1);
    h.answer_all(10);
    assert_eq!(h.commands_to_sim().len(), 2);
    assert!(h.io.kills.is_empty());
}

#[test]
fn host_fields_are_judged_not_voted() {
    let mut h = H::afap();
    h.frame(0);
    h.answer(
        0,
        0,
        0.5,
        St {
            exec_us: 12_000,
            wait_us: 40_000,
            ready: true,
            ..ST
        },
    );
    h.answer(1, 0, 0.5, ST);
    h.answer(
        2,
        0,
        0.5,
        St {
            exec_us: 9_000,
            ..ST
        },
    );
    let s = h.status();
    assert_eq!(s.last_vote, VoteResult::Unanimous);
    assert_eq!(s.loop_overrun_mask, 0b001);
    assert_eq!(s.loop_overruns, [1, 0, 0]);
    assert_eq!(s.planner_wait_max_us, [40_000, 0, 0]);
}

// -------------------------------------------------------------- real time

#[test]
fn real_time_forwards_two_agreeing_and_upgrades_to_unanimous() {
    let mut h = H::rt();
    h.frame(0);
    h.answer(0, 0, 0.5, ST);
    assert!(h.io.sim.is_empty());
    h.answer(2, 0, 0.5, ST);
    assert_eq!(
        h.commands_to_sim(),
        [(0, 0.5)],
        "two agree: forwarded at once"
    );
    assert_eq!(
        h.status().votes,
        0,
        "counted once every live channel answered"
    );
    h.advance(3_000);
    h.answer(1, 0, 0.5, ST);
    assert_eq!(h.status().votes, 1);
    assert_eq!(h.status().last_vote, VoteResult::Unanimous);
    // A late answer that differs from the recorded vote: MISCOMPARE.
    h.frame(10);
    h.answer(0, 10, 0.5, ST);
    h.answer(1, 10, 0.5, ST);
    h.answer(2, 10, 0.7, ST);
    assert_eq!(h.status().channel_fault[2], ChannelFault::Miscompare);
    assert_eq!(h.status().last_vote, VoteResult::Majority);
}

#[test]
fn real_time_lag_limit_is_measured_from_the_first_answer() {
    let mut h = H::rt();
    h.frame(0);
    h.advance(2_000);
    h.answer(0, 0, 0.5, ST);
    h.answer(1, 0, 0.5, ST);
    h.advance(49_999);
    assert_eq!(h.v.channel_state(2), ChannelState::Live);
    h.no_timer_in_past();
    h.advance(1);
    assert_eq!(h.v.channel_state(2), ChannelState::Isolated);
    assert_eq!(h.status().channel_fault[2], ChannelFault::Omission);
    assert_eq!(h.status().host_overruns, 0);
}

#[test]
fn real_time_host_overrun_isolates_nobody() {
    // X7: every replica stopped for 30 ms.
    let mut h = H::rt();
    h.frame(0);
    h.advance(30_000);
    assert_eq!(h.status().host_overruns, 1);
    assert_eq!(h.v.stats().deadline_misses, 1);
    h.answer_all(0);
    assert_eq!(h.commands_to_sim(), [(0, 0.5)]);
    assert!(h.io.kills.is_empty());
    assert_eq!(h.status().last_vote, VoteResult::Unanimous);
    // Frames 10 to 30 came after their deadlines (hs-sim catches up); 40 on time: no miss.
    h.at(1_040_000);
    h.frame(40);
    h.advance(1_000);
    h.answer_all(40);
    h.advance(20_000);
    assert_eq!(h.v.stats().deadline_misses, 1);
    assert_eq!(h.status().host_overruns, 1);
}

/// Flies frames 0..d in real time with every replica reporting `plan_due` and
/// its readiness, then delivers frame `d`.
fn up_to_handoff(h: &mut H, d: u64, ready: [bool; 3]) {
    let mut tick = 0;
    while tick < d {
        h.frame(tick);
        for (k, &r) in ready.iter().enumerate() {
            if h.v.channel_state(k) == ChannelState::Live {
                h.answer(
                    k,
                    tick,
                    0.5,
                    St {
                        plan_due: d,
                        ready: r,
                        ..ST
                    },
                );
            }
        }
        h.advance(10_000);
        tick += 10;
    }
    h.frame(d);
}

#[test]
fn plan_take_with_a_ready_majority_and_a_slow_replica_waits_one_second() {
    let mut h = H::rt();
    let d = 250;
    up_to_handoff(&mut h, d, [true, true, false]);
    let stamps: Vec<CommandStamp> = h.sent_of(0);
    assert_eq!(stamps.len(), 1);
    let s = stamps[0];
    assert_eq!(
        (s.kind, s.plan_due_tick, s.apply_tick),
        (StampKind::PlanTake, d, d)
    );
    assert_eq!(h.v.stats().stamps_plan_take, 1);
    for k in 0..CHANNELS {
        assert_eq!(
            h.sent_of::<CommandStamp>(k),
            [s],
            "the same stamp to every replica"
        );
        assert_eq!(
            h.frames_to(k).last(),
            Some(&(d - 10)),
            "frame {d} held until acked"
        );
    }
    assert!(h.io.records.iter().any(|r| r.0 == Record::Stamp));
    for k in 0..CHANNELS {
        h.v.on_replica(h.now, k, &stamp_ack(k, s.stamp_seq), &mut h.io);
        assert_eq!(h.frames_to(k).last(), Some(&d));
    }
    assert_eq!(h.status().last_stamp_acked, [s.stamp_seq; 3]);
    // A and B take their plans; C waits on its planner. The vote goes on.
    let mut tick = d;
    for _ in 0..60 {
        h.answer(0, tick, 0.5, ST);
        h.answer(1, tick, 0.5, ST);
        h.advance(10_000);
        h.no_timer_in_past();
        tick += 10;
        h.frame(tick);
    }
    assert_eq!(
        h.v.channel_state(2),
        ChannelState::Live,
        "600 ms: still waiting, not isolated"
    );
    // C's plan is in: it answers its queued frames, compared with the votes.
    for t in (d..tick).step_by(10) {
        h.answer(
            2,
            t,
            0.5,
            St {
                wait_us: 600_000,
                ..ST
            },
        );
    }
    h.answer_all(tick);
    assert_eq!(h.v.channel_state(2), ChannelState::Live);
    assert_eq!(h.status().planner_wait_max_us[2], 600_000);
    assert!(h.status().answer_time_max_us[2] < 600_000);
    assert_eq!(h.status().lag_frames, [0, 0, 0]);
    // Back with the leader: the 50 ms lag limit applies again.
    tick += 10;
    h.frame(tick);
    h.answer(0, tick, 0.5, ST);
    h.answer(1, tick, 0.5, ST);
    h.advance(50_000);
    assert_eq!(h.status().channel_fault[2], ChannelFault::Omission);
}

#[test]
fn plan_take_waiter_is_isolated_after_one_second() {
    let mut h = H::rt();
    let d = 100;
    up_to_handoff(&mut h, d, [false, true, true]);
    let s = h.sent_of::<CommandStamp>(1)[0];
    assert_eq!(s.kind, StampKind::PlanTake);
    for k in 0..CHANNELS {
        h.v.on_replica(h.now, k, &stamp_ack(k, s.stamp_seq), &mut h.io);
    }
    let mut tick = d;
    let start = h.now;
    while h.v.channel_state(0) == ChannelState::Live {
        h.answer(1, tick, 0.5, ST);
        h.answer(2, tick, 0.5, ST);
        h.advance(10_000);
        tick += 10;
        h.frame(tick);
        assert!(h.now - start <= 1_010_000);
    }
    assert_eq!(h.status().channel_fault[0], ChannelFault::Omission);
    assert!(h.now - start >= 1_000_000);
}

#[test]
fn plan_late_without_a_ready_majority() {
    let mut h = H::rt();
    up_to_handoff(&mut h, 100, [true, false, false]);
    let s = h.sent_of::<CommandStamp>(0)[0];
    assert_eq!(s.kind, StampKind::PlanLate);
    assert_eq!(h.v.stats().stamps_plan_late, 1);
}

#[test]
fn plan_take_with_two_live_needs_both_ready() {
    for (ready, kind) in [
        ([true, true, false], StampKind::PlanLate),
        ([true, false, true], StampKind::PlanTake),
    ] {
        let mut h = H::rt();
        h.v.on_exit(h.now, 1, &mut h.io);
        for k in [0, 2] {
            let c: Vec<ReplicaControl> = h.sent_of(k);
            h.v.on_replica(h.now, k, &control_ack(k, c[0].control_seq), &mut h.io);
        }
        up_to_handoff(&mut h, 100, ready);
        assert_eq!(h.sent_of::<CommandStamp>(0)[0].kind, kind, "{ready:?}");
    }
}

#[test]
fn afap_has_no_plan_stamps() {
    let mut h = H::afap();
    for n in 0..20u64 {
        h.frame(n * 10);
        for k in 0..CHANNELS {
            h.answer(
                k,
                n * 10,
                0.5,
                St {
                    plan_due: 100,
                    ready: false,
                    ..ST
                },
            );
        }
    }
    assert!(h.sent_of::<CommandStamp>(0).is_empty());
}

// ------------------------------------------------------------- ground commands

#[test]
fn a_ground_command_is_stamped_held_and_acked() {
    let mut h = H::afap();
    h.frame(0);
    h.answer_all(0);
    let cmd = [0x18u8, 0x20, 0xC0, 0x00, 0x00, 0x1F, 1, 2, 3];
    h.v.on_ground(h.now, &cmd, &mut h.io);
    let s = h.sent_of::<CommandStamp>(0)[0];
    assert_eq!(s.kind, StampKind::Command);
    assert_eq!(
        s.apply_tick, 20,
        "next frame not yet sent (10) plus one frame"
    );
    assert_eq!(&s.command_bytes[..usize::from(s.command_length)], &cmd);
    h.frame(10);
    for k in 0..CHANNELS {
        assert_eq!(h.frames_to(k), [0, 10], "frame 10 is before the apply tick");
    }
    h.answer_all(10);
    // B's ack is lost: B gets the stamp again, and no frame 20 until it acks.
    h.v.on_replica(h.now, 0, &stamp_ack(0, s.stamp_seq), &mut h.io);
    h.v.on_replica(h.now, 2, &stamp_ack(2, s.stamp_seq), &mut h.io);
    h.frame(20);
    assert_eq!(h.frames_to(0), [0, 10, 20]);
    assert_eq!(h.frames_to(1), [0, 10]);
    h.advance(20_000);
    assert_eq!(h.sent_of::<CommandStamp>(1).len(), 2);
    assert_eq!(h.sent_of::<CommandStamp>(0).len(), 1);
    h.v.on_replica(h.now, 1, &stamp_ack(1, s.stamp_seq), &mut h.io);
    assert_eq!(h.frames_to(1), [0, 10, 20]);
    assert_eq!(h.status().last_stamp_acked, [1, 1, 1]);
    // Too long for command_bytes: dropped, not truncated.
    h.v.on_ground(h.now, &[0u8; 65], &mut h.io);
    assert_eq!(h.v.stats().uplink_oversize, 1);
    assert_eq!(h.sent_of::<CommandStamp>(0).len(), 1);
}

#[test]
fn an_ack_releases_only_the_stamp_it_names() {
    let mut h = H::afap();
    h.frame(0);
    h.answer_all(0);
    // Two ground commands, stamps n and n + 1, both for frame 20.
    h.v.on_ground(h.now, &[0x18u8, 0x20, 0xC0, 0x00, 0x00, 0x1F, 1], &mut h.io);
    h.v.on_ground(h.now, &[0x18u8, 0x20, 0xC0, 0x01, 0x00, 0x1F, 2], &mut h.io);
    let s = h.sent_of::<CommandStamp>(1);
    assert_eq!(s.len(), 2);
    assert_eq!(s[1].stamp_seq, s[0].stamp_seq + 1);
    for k in [0, 2] {
        for st in &s {
            h.v.on_replica(h.now, k, &stamp_ack(k, st.stamp_seq), &mut h.io);
        }
    }
    // B acks n twice (a late duplicate): n + 1 stays held for B.
    h.v.on_replica(h.now, 1, &stamp_ack(1, s[0].stamp_seq), &mut h.io);
    h.v.on_replica(h.now, 1, &stamp_ack(1, s[0].stamp_seq), &mut h.io);
    h.frame(10);
    h.answer_all(10);
    h.frame(20);
    assert_eq!(
        h.frames_to(1),
        [0, 10],
        "frame 20 held: B has not acked n + 1"
    );
    h.advance(20_000);
    let again = h.sent_of::<CommandStamp>(1);
    assert_eq!(again.len(), 3, "n + 1 repeated, n not");
    assert_eq!(again[2], s[1]);
    h.v.on_replica(h.now, 1, &stamp_ack(1, s[1].stamp_seq), &mut h.io);
    assert_eq!(h.frames_to(1), [0, 10, 20]);
}

#[test]
fn an_ack_releases_only_the_control_it_names() {
    let mut h = H::afap();
    h.frame(0);
    h.answer_all(0);
    // X1 then X5: B exits (control 1 to A and C), then A exits (control 2 to C).
    h.v.on_exit(h.now, 1, &mut h.io);
    h.v.on_exit(h.now, 0, &mut h.io);
    let c: Vec<ReplicaControl> = h.sent_of(2);
    assert_eq!(c.len(), 2);
    assert_eq!((c[0].control_seq, c[1].control_seq), (1, 2));
    // C acks control 1 twice: control 2 stays held, and is repeated.
    h.v.on_replica(h.now, 2, &control_ack(2, 1), &mut h.io);
    h.v.on_replica(h.now, 2, &control_ack(2, 1), &mut h.io);
    h.frame(10);
    assert_eq!(
        h.frames_to(2),
        [0],
        "frame 10 held: C has not acked control 2"
    );
    h.advance(20_000);
    let again: Vec<ReplicaControl> = h.sent_of(2);
    assert_eq!(again.len(), 3);
    assert_eq!(again[2], c[1]);
    h.v.on_replica(h.now, 2, &control_ack(2, 2), &mut h.io);
    assert_eq!(h.frames_to(2), [0, 10]);
}

// ------------------------------------------------------------- telemetry

#[test]
fn telemetry_first_copy_only_and_never_from_an_isolated_channel() {
    let mut h = H::afap();
    let pkt = |seq: u16| {
        VoterStatus::default()
            .encode(&PacketMeta {
                seq_count: seq,
                tick: 0,
                met_us: 0,
            })
            .to_vec()
    };
    // Any well-framed packet will do; the relay keys on (APID, sequence).
    h.v.on_downlink(1, &pkt(5), &mut h.io);
    h.v.on_downlink(0, &pkt(5), &mut h.io);
    h.v.on_downlink(2, &pkt(5), &mut h.io);
    h.v.on_downlink(0, &pkt(6), &mut h.io);
    assert_eq!(h.io.ground.len(), 2);
    assert_eq!(h.status().telemetry_channel, ChannelId::A);
    let mut bad = pkt(7);
    bad[25] ^= 1;
    h.v.on_downlink(0, &bad, &mut h.io);
    assert_eq!(h.io.ground.len(), 2);
    h.v.on_exit(h.now, 2, &mut h.io);
    let n = h.io.ground.len();
    h.v.on_downlink(2, &pkt(8), &mut h.io);
    assert_eq!(h.io.ground.len(), n);
    assert_eq!(h.v.stats().telemetry_forwarded, 2);
}

// ------------------------------------------------------------- shutdown

#[test]
fn shutdown_forwards_the_lowest_live_ack() {
    let mut h = H::afap();
    h.frame(0);
    h.answer_all(0);
    let sd = SimShutdown {
        reason: ShutdownReason::default(),
        final_tick: 0,
    }
    .encode(&meta(0));
    h.v.on_sim(h.now, &sd, &mut h.io);
    for rep in &h.io.rep {
        assert_eq!(rep.last().unwrap(), &sd.to_vec());
    }
    let ack = |c: u64| {
        FswShutdownAck {
            cycles_completed: c,
            exec_time_max_us: 0,
            overruns: 0,
        }
        .encode(&meta(0))
    };
    h.v.on_replica(h.now, 2, &ack(3), &mut h.io);
    h.v.on_exit(h.now, 2, &mut h.io);
    assert_eq!(
        h.v.channel_state(2),
        ChannelState::Live,
        "an exit after shutdown is not a fault"
    );
    h.v.on_replica(h.now, 1, &ack(2), &mut h.io);
    assert_eq!(h.v.outcome(), Outcome::Running);
    h.v.on_replica(h.now, 0, &ack(1), &mut h.io);
    assert_eq!(h.v.outcome(), Outcome::Finished);
    assert_eq!(h.io.sim.last().unwrap(), &ack(1).to_vec());
    h.v.on_sim(h.now, &sd, &mut h.io);
    assert_eq!(
        h.io.sim.last().unwrap(),
        &ack(1).to_vec(),
        "a repeated SimShutdown gets the cached ack"
    );
}

#[test]
fn shutdown_gives_up_waiting_after_the_shutdown_wait() {
    let mut h = H::afap();
    let sd = SimShutdown {
        reason: ShutdownReason::default(),
        final_tick: 0,
    }
    .encode(&meta(0));
    h.v.on_sim(h.now, &sd, &mut h.io);
    let ack = FswShutdownAck {
        cycles_completed: 9,
        exec_time_max_us: 0,
        overruns: 0,
    }
    .encode(&meta(0));
    h.v.on_replica(h.now, 1, &ack, &mut h.io);
    h.advance(500_000);
    assert_eq!(h.v.outcome(), Outcome::Finished);
    assert_eq!(h.io.sim.last().unwrap(), &ack.to_vec());
}
