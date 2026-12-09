//! Stage-3 extension of the fake vehicle (`hs-ground fake-vehicle --stage3`):
//! `SensorHealth` with measurement management on, and in triplex
//! (`--triplex`) the voter's `VoterStatus`, so the Sensors and Voter views
//! can be developed and shown before measurement management and hs-voter
//! fly (docs/fdir.md section 9).
//!
//! Like the rest of the fake it is a test double, not measurement
//! management or a voter. What it sends follows the ICD schedule and
//! meanings (docs/icd.md section 7, docs/fdir.md sections 3 and 5.7):
//! * `SensorHealth` on cycles with `(tick / 10) % 10 == 3`, `VoterStatus` on
//!   those with `(tick / 10) % 10 == 7` and on a channel-state change;
//! * every kind TRIPLEX; the receivers calibrate 20 fixes after boot
//!   (`GNSS_CALIBRATED`);
//! * the legs read closed on the ground, debounced over 5 cycles; the first
//!   debounced contact of a descent sends `LEG_CONTACT`;
//! * test statistics per pair (A-B, A-C, B-C); a unit shows the largest of
//!   the pairs it belongs to, as `SensorHealth` defines it, and an isolated
//!   unit is no longer compared (0);
//! * `--sensor-fault-at s`: receiver C steps off; the A-C and B-C statistics
//!   climb past 1, so all three receivers read above 1 while C, the unit
//!   common to both failing pairs, is SUSPECT for 3 epochs; then C is
//!   ISOLATED (CROSS_COMPARE), only A-B is compared, GNSS goes DUPLEX and
//!   `SENSOR_ISOLATED` is sent;
//! * `--channel-fault-at s` (with `--triplex`): channel B crashes; the voter
//!   isolates it (EXITED), the vote goes DUPLEX_AGREE and every live replica
//!   raises `CHANNEL_ISOLATED`.
//!
//! Where it is simpler than the real thing: the test statistics are drawn,
//! not computed from samples; the bias estimates converge on fixed values;
//! answer times and planner waits are drawn host measurements.

use hs_msgs::{
    ChannelFault, ChannelId, ChannelState, EventKind, FaultCode, FlightMode, InfoCode,
    IsolationReason, PacingMode, PacketMeta, SensorHealth, SensorSetStatus, Severity,
    TelemetryEvent, UnitHealth, VoteResult, VoterStatus,
};

use super::{FakeVehicle, TICKS_PER_CYCLE};

/// GNSS fixes (10 Hz) before the receivers' calibration completes.
const CALIBRATION_FIXES: u32 = 20;
/// Leg debounce, cycles (`fsw.toml [legs] debounce_cycles`).
const DEBOUNCE_CYCLES: u32 = 5;
/// Epochs a unit stays SUSPECT before isolation (GNSS persistence).
const PERSISTENCE: u32 = 3;
/// Base altitude below which the legs read closed, m. Above the fake's
/// LANDED height (0.02 m) by more than a debounce of descent (5 cycles at
/// up to 0.5 m/s), so `LEG_CONTACT` comes before LANDED, as in fsw.
const CONTACT_HEIGHT_M: f64 = 0.06;

/// Per-unit statistics from the pair statistics `[A-B, A-C, B-C]`: each
/// unit's largest pair; with C isolated only A-B is compared.
fn unit_statistics(pairs: [f32; 3], c_isolated: bool) -> [f32; 3] {
    let [ab, ac, bc] = pairs;
    if c_isolated {
        [ab, ab, 0.0]
    } else {
        [ab.max(ac), ab.max(bc), ac.max(bc)]
    }
}

/// Stage-3 options.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Stage3Config {
    /// Send `VoterStatus` (triplex).
    pub triplex: bool,
    /// MET of receiver C's fault, s.
    pub sensor_fault_at_s: Option<f64>,
    /// MET of channel B's crash, s (triplex only).
    pub channel_fault_at_s: Option<f64>,
}

/// State of the synthetic measurement management and voter.
#[derive(Debug, Clone)]
pub struct Stage3 {
    cfg: Stage3Config,
    fixes: u32,
    calibrated: bool,
    calibration: [f32; 9],
    gnss_suspect: u32,
    gnss_isolated: bool,
    excluded: [[u32; 3]; 3],
    stat: [[f32; 3]; 3],
    debounce: u32,
    legs_closed: u8,
    /// Off the ground in flight since the last reported contact.
    airborne: bool,
    b_p: [f64; 3],
    b_h: f64,
    sigma: f64,
    seq_health: u16,
    seq_voter: u16,
    channel_b_isolated: Option<u64>,
    voter_sent_change: bool,
    answer_max: [u32; 3],
    planner_wait_max: [u32; 3],
    retransmissions: [u32; 3],
    stamps_acked: [u32; 3],
}

impl Stage3 {
    /// Nothing calibrated, every unit healthy.
    pub fn new(cfg: Stage3Config) -> Self {
        Self {
            cfg,
            fixes: 0,
            calibrated: false,
            calibration: [0.0; 9],
            gnss_suspect: 0,
            gnss_isolated: false,
            excluded: [[0; 3]; 3],
            stat: [[0.0; 3]; 3],
            debounce: 0,
            legs_closed: 0,
            airborne: false,
            b_p: [0.0; 3],
            b_h: 0.0,
            sigma: 0.0,
            seq_health: 0,
            seq_voter: 0,
            channel_b_isolated: None,
            voter_sent_change: false,
            answer_max: [0; 3],
            planner_wait_max: [0; 3],
            retransmissions: [0; 3],
            stamps_acked: [0; 3],
        }
    }
}

impl FakeVehicle {
    /// Turns on the stage-3 behaviour (`SensorHealth`, and `VoterStatus` in
    /// triplex).
    pub fn with_stage3(mut self, cfg: Stage3Config) -> Self {
        self.stage3 = Some(Box::new(Stage3::new(cfg)));
        self
    }

    /// Active-fault bits the stage-3 double adds to `TelemetryState`.
    pub(super) fn stage3_faults(&self) -> u32 {
        match self.stage3.as_deref() {
            Some(s3) if s3.channel_b_isolated.is_some() => {
                1 << (FaultCode::ChannelIsolated.to_repr() - 1)
            }
            _ => 0,
        }
    }

    /// One cycle of the stage-3 double: events, then the packets due.
    pub(super) fn stage3_packets(&mut self, tick: u64, met_us: u64, out: &mut Vec<Vec<u8>>) {
        let Some(mut s3) = self.stage3.take() else {
            return;
        };
        let met_s = met_us as f64 * 1e-6;
        let cycle = tick / TICKS_PER_CYCLE;
        let on_ground = self.altitude() < CONTACT_HEIGHT_M;
        let airborne_mode = !matches!(
            self.mode,
            FlightMode::Boot | FlightMode::Idle | FlightMode::Armed | FlightMode::Landed
        );

        // Legs: raw switches, debounced count, first contact of a descent.
        s3.debounce = if on_ground { s3.debounce + 1 } else { 0 };
        s3.legs_closed = if s3.debounce >= DEBOUNCE_CYCLES {
            self.vehicle.leg_count
        } else {
            0
        };
        if !on_ground && airborne_mode {
            s3.airborne = true;
        }
        // The first debounced contact after flight.
        if s3.legs_closed > 0 && s3.airborne {
            s3.airborne = false;
            self.event(TelemetryEvent {
                kind: EventKind::Info.into(),
                severity: Severity::Info.into(),
                code: InfoCode::LegContact.into(),
                value: f32::from(s3.legs_closed),
                ..Default::default()
            });
        }

        // GNSS at 10 Hz: calibration, then receiver C's fault.
        if cycle % 10 == 0 && self.mode != FlightMode::Boot {
            s3.fixes += 1;
            if !s3.calibrated && s3.fixes >= CALIBRATION_FIXES {
                s3.calibrated = true;
                s3.calibration = [0.12, -0.08, 0.21, -0.31, 0.17, -0.44, 0.19, -0.09, 0.23];
                let largest = s3.calibration.iter().fold(0f32, |m, v| m.max(v.abs()));
                self.event(TelemetryEvent {
                    kind: EventKind::Info.into(),
                    severity: Severity::Info.into(),
                    code: InfoCode::GnssCalibrated.into(),
                    value: largest,
                    ..Default::default()
                });
            }
            let faulty = s3.cfg.sensor_fault_at_s.is_some_and(|t| met_s >= t);
            let mut pairs = [0f32; 3];
            for s in &mut pairs {
                *s = (0.08 + 0.25 * self.rng.unit()) as f32;
            }
            if faulty && !s3.gnss_isolated {
                s3.gnss_suspect += 1;
                let s = 1.1 + 0.4 * s3.gnss_suspect as f32;
                // A-C and B-C fail; A-B stays nominal.
                pairs[1] = s;
                pairs[2] = s - 0.05;
                if s3.gnss_suspect > PERSISTENCE {
                    s3.gnss_isolated = true;
                    let reason = u32::from(IsolationReason::CrossCompare.to_repr());
                    self.event(TelemetryEvent {
                        kind: EventKind::Info.into(),
                        severity: Severity::Warning.into(),
                        code: InfoCode::SensorIsolated.into(),
                        value: (reason * 100 + 2 * 10 + 2) as f32,
                        ..Default::default()
                    });
                }
            }
            s3.stat[1] = unit_statistics(pairs, s3.gnss_isolated);
            if s3.gnss_isolated {
                s3.excluded[1][2] += 1;
            } else if self.rng.unit() < 0.01 {
                s3.excluded[1][(self.rng.unit() * 3.0) as usize % 3] += 1;
            }
        }
        if cycle % 10 == 3 {
            for k in [0usize, 2] {
                let mut pairs = [0f32; 3];
                for s in &mut pairs {
                    *s = (0.05 + 0.3 * self.rng.unit()) as f32;
                }
                s3.stat[k] = unit_statistics(pairs, false);
            }
            if self.rng.unit() < 0.05 {
                s3.excluded[2][(self.rng.unit() * 3.0) as usize % 3] += 1;
            }
        }

        // Filter biases converge on fixed values with a shrinking sigma.
        if s3.calibrated {
            let a = 0.002;
            for (b, target) in s3.b_p.iter_mut().zip([0.18, -0.07, 0.31]) {
                *b += a * (target - *b);
            }
            s3.b_h += a * (0.012 - s3.b_h);
            s3.sigma = 0.08 + 0.5 * (-(s3.fixes as f64) / 300.0).exp();
        }

        // Channel B's crash (triplex).
        let triplex = s3.cfg.triplex;
        if triplex
            && s3.channel_b_isolated.is_none()
            && s3.cfg.channel_fault_at_s.is_some_and(|t| met_s >= t)
        {
            s3.channel_b_isolated = Some(tick);
            s3.voter_sent_change = false;
            self.event(TelemetryEvent {
                kind: EventKind::FaultRaised.into(),
                severity: Severity::Warning.into(),
                fault: FaultCode::ChannelIsolated.into(),
                value: 2.0,
                ..Default::default()
            });
        }

        if cycle % 10 == 3 {
            out.push(self.health_packet(&mut s3, tick, met_us));
        }
        if triplex && (cycle % 10 == 7 || !s3.voter_sent_change) {
            s3.voter_sent_change = true;
            out.push(self.voter_packet(&mut s3, tick, met_us, cycle));
        }
        self.stage3 = Some(s3);
    }

    fn health_packet(&mut self, s3: &mut Stage3, tick: u64, met_us: u64) -> Vec<u8> {
        let ok = UnitHealth::Ok.into();
        let mut gnss = [ok; 3];
        let mut gnss_iso = [IsolationReason::None.into(); 3];
        let mut set = [SensorSetStatus::Triplex.into(); 3];
        if s3.gnss_isolated {
            gnss[2] = UnitHealth::Isolated.into();
            gnss_iso[2] = IsolationReason::CrossCompare.into();
            set[1] = SensorSetStatus::Duplex.into();
        } else if s3.gnss_suspect > 0 {
            gnss[2] = UnitHealth::Suspect.into();
        }
        let mut alt = [ok; 3];
        if self.altitude() > 100.0 {
            alt = [UnitHealth::NoSample.into(); 3];
        }
        let on_ground = self.altitude() < CONTACT_HEIGHT_M;
        let mut legs = [false; 8];
        for l in legs.iter_mut().take(usize::from(self.vehicle.leg_count)) {
            *l = on_ground;
        }
        let sigma = s3.sigma as f32;
        let h = SensorHealth {
            management_enabled: true,
            set_status: set,
            imu_health: [ok; 3],
            gnss_health: gnss,
            altimeter_health: alt,
            imu_isolation: [IsolationReason::None.into(); 3],
            gnss_isolation: gnss_iso,
            altimeter_isolation: [IsolationReason::None.into(); 3],
            imu_test_statistic: s3.stat[0],
            gnss_test_statistic: s3.stat[1],
            altimeter_test_statistic: s3.stat[2],
            imu_excluded: s3.excluded[0],
            gnss_excluded: s3.excluded[1],
            altimeter_excluded: s3.excluded[2],
            gnss_calibrated: s3.calibrated,
            gnss_calibration_m: s3.calibration,
            leg_contact: legs,
            leg_disqualified: [false; 8],
            legs_closed: s3.legs_closed,
            monitor_flags: 0,
            gnss_bias_est_m: s3.b_p.map(|v| v as f32),
            gnss_bias_sigma_m: [sigma, sigma, 2.0 * sigma],
            altimeter_bias_est_m: s3.b_h as f32,
            altimeter_bias_sigma_m: 0.2 * sigma,
            gimbal_trim_rad: [0.0012, -0.0007],
        };
        let meta = PacketMeta {
            seq_count: s3.seq_health,
            tick,
            met_us,
        };
        s3.seq_health = (s3.seq_health + 1) & 0x3FFF;
        h.encode(&meta).to_vec()
    }

    fn voter_packet(&mut self, s3: &mut Stage3, tick: u64, met_us: u64, cycle: u64) -> Vec<u8> {
        let crashed = s3.channel_b_isolated;
        for c in 0..3 {
            if c == 1 && crashed.is_some() {
                continue;
            }
            let answer = 250 + (self.rng.unit() * 900.0) as u32;
            s3.answer_max[c] = s3.answer_max[c].max(answer);
            if self.mode == FlightMode::Divert {
                let wait = (self.rng.unit() * 40_000.0) as u32;
                s3.planner_wait_max[c] = s3.planner_wait_max[c].max(wait);
            }
            if self.rng.unit() < 0.002 {
                s3.retransmissions[c] += 1;
            }
            // The fake stamps no commands; its last uplink seq stands in.
            s3.stamps_acked[c] = self.last_cmd_seq;
        }
        let mut state = [ChannelState::Live.into(); 3];
        let mut fault = [ChannelFault::None.into(); 3];
        let mut isolated_tick = [0; 3];
        let mut lag = [0; 3];
        if let Some(t) = crashed {
            state[1] = ChannelState::Isolated.into();
            fault[1] = ChannelFault::Exited.into();
            isolated_tick[1] = t;
            lag[1] = ((tick - t) / TICKS_PER_CYCLE) as u32;
        }
        let v = VoterStatus {
            channel_state: state,
            channel_fault: fault,
            isolated_tick,
            miscompares: [0; 3],
            omissions: [0; 3],
            retransmissions: s3.retransmissions,
            rejoins: [0; 3],
            lag_frames: lag,
            answer_time_max_us: s3.answer_max,
            telemetry_channel: ChannelId::A.into(),
            last_vote: if crashed.is_some() {
                VoteResult::DuplexAgree
            } else {
                VoteResult::Unanimous
            }
            .into(),
            votes: (cycle + 1) as u32,
            no_majority_votes: 0,
            pacing: PacingMode::Realtime.into(),
            last_stamp_acked: s3.stamps_acked,
            loop_overrun_mask: 0,
            loop_overruns: [0; 3],
            host_overruns: 0,
            planner_wait_max_us: s3.planner_wait_max,
        };
        let meta = PacketMeta {
            seq_count: s3.seq_voter,
            tick,
            met_us,
        };
        s3.seq_voter = (s3.seq_voter + 1) & 0x3FFF;
        v.encode(&meta).to_vec()
    }
}
