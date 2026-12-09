// Messages from hs-ground over the dashboard WebSocket. The Rust side is
// ground/src/view.rs, telemetry.rs, command.rs and station.rs; field names
// match its serde output.

export type FlightMode =
  | "BOOT"
  | "IDLE"
  | "ARMED"
  | "ASCENT"
  | "HOVER"
  | "DESCENT"
  | "LANDED"
  | "ABORT"
  | "DIVERT"
  | "TERMINAL_DESCENT";

export type Severity = "DEBUG" | "INFO" | "WARNING" | "ERROR" | "CRITICAL";

/**
 * An enum name as hs-ground sends it: a defined name, or "UNKNOWN(n)" for a
 * value this build does not define (docs/icd.md section 7; n is the decimal
 * wire value). See names.ts for the display fallbacks.
 */
export type WireName<T extends string> = T | `UNKNOWN(${number})`;

export const FLIGHT_MODES: readonly FlightMode[] = [
  "BOOT",
  "IDLE",
  "ARMED",
  "ASCENT",
  "HOVER",
  "DESCENT",
  "LANDED",
  "ABORT",
  "DIVERT",
  "TERMINAL_DESCENT",
];

export interface Header {
  rx_s: number;
  seq: number;
  tick: number;
  met_s: number;
}

export interface Attitude {
  tilt_deg: number;
  tilt_x_deg: number;
  tilt_y_deg: number;
  spin_deg: number;
}

export interface StateMsg extends Header {
  type: "state";
  mode: WireName<FlightMode>;
  active_faults: number;
  /** Fault names; "UNKNOWN(code)" for a set bit with no defined fault. */
  faults: string[];
  /** Base altitude above the pad (ICD section 1); 0 on the pad. */
  altitude_m: number;
  /** Estimated CoM position (not the altitude). */
  position_m: [number, number, number];
  /** Estimated base-center position (the point that touches down), ENU. */
  base_position_m: [number, number, number];
  velocity_mps: [number, number, number];
  attitude_q: [number, number, number, number];
  attitude: Attitude;
  body_rate_radps: [number, number, number];
  engine_on: boolean;
  throttle: number;
  gimbal_deg: [number, number];
  mass_kg: number;
  target_altitude_m: number;
  cycle_count: number;
  exec_time_last_us: number;
  exec_time_max_us: number;
  overruns: number;
  last_cmd_seq: number;
  events_dropped: number;
  /** Navigation filter status and health (docs/nav.md). */
  nav: NavView;
  /** Guidance status (docs/icd.md section 7). */
  guidance: GuidanceView;
}

export interface NavView {
  status: string;
  position_sigma_m: [number, number, number];
  velocity_sigma_mps: [number, number, number];
  attitude_sigma_rad: [number, number, number];
  accel_bias_mps2: [number, number, number];
  gyro_bias_radps: [number, number, number];
  /** [accepted, rejected] measurement counts. */
  gnss_pos: [number, number];
  gnss_vel: [number, number];
  altimeter: [number, number];
  /** Dropped for timing: [GNSS fixes, altimeter samples]. */
  late: [number, number];
  /** [accepted, rejected] zero-velocity updates. */
  zupt: [number, number];
  /** GNSS resets of the filter. */
  resets: number;
}

export interface GuidanceView {
  target_pad_id: number;
  status: string;
  plan_id: number;
  time_to_go_s: number;
  /** East/north of the predicted touchdown point; absent when not valid. */
  predicted_touchdown_m?: [number, number];
}

/** Kind-specific fields are present only for the kinds they belong to. */
export interface EventMsg extends Header {
  type: "event";
  event_id: number;
  kind: string;
  severity: WireName<Severity>;
  text: string;
  /** MODE_CHANGE only. */
  mode_from?: WireName<FlightMode>;
  /** MODE_CHANGE only. */
  mode_to?: WireName<FlightMode>;
  /** FAULT_RAISED / FAULT_CLEARED only. */
  fault?: string;
  /** CMD_ACK / CMD_NACK only. */
  cmd_seq?: number;
  cmd_opcode?: string;
  cmd_source?: string;
  /** CMD_NACK only. */
  nack_reason?: string;
  /** INFO only: code name (docs/icd.md 7.1); `text` already includes it. */
  code?: string;
  value: number;
  /** `value` decoded where the ICD gives it a structure (a nack's reason
   * detail, a stage-3 code's unit, flags or channels); `text` ends with it. */
  detail?: string;
  /** Enum fields holding a value hs-ground does not define. */
  unknown_enum_values: number;
}

/** One unit of a sensor kind (SensorHealth, docs/fdir.md section 8). */
export interface SensorUnit {
  unit: "A" | "B" | "C";
  /** UnitHealth: NOT_MANAGED, OK, NO_SAMPLE, IMPLAUSIBLE, SUSPECT, ISOLATED. */
  health: string;
  /** IsolationReason; NONE while not isolated. */
  isolation: string;
  /** Largest pair statistic as a fraction of its threshold (1 = at it); 0 when not compared. */
  test_statistic: number;
  /** Samples (GNSS: fixes) not used since boot. */
  excluded: number;
}

export interface SensorKind {
  kind: "IMU" | "GNSS" | "ALTIMETER";
  /** SensorSetStatus: NOT_MANAGED, TRIPLEX, DUPLEX, DUPLEX_DISAGREE, SIMPLEX, NONE. */
  set_status: string;
  units: SensorUnit[];
}

export interface LegState {
  leg: number;
  contact: boolean;
  disqualified: boolean;
  /** Past the vehicle's leg_count: shown only because fsw set a flag. */
  beyond_leg_count: boolean;
}

/** SensorHealth (APID 0x103, 10 Hz). */
export interface SensorHealthMsg extends Header {
  type: "sensor_health";
  management_enabled: boolean;
  kinds: SensorKind[];
  gnss_calibrated: boolean;
  /** Per receiver A, B, C: E N U offset, m. */
  gnss_calibration_m: [number, number, number][];
  legs: LegState[];
  legs_closed: number;
  leg_count: number;
  monitor_flags: number;
  /** Names of the set monitor flags. */
  monitors: string[];
  gnss_bias_m: [number, number, number];
  gnss_bias_sigma_m: [number, number, number];
  altimeter_bias_m: number;
  altimeter_bias_sigma_m: number;
  gimbal_trim_rad: [number, number];
  unknown_enum_values: number;
}

export interface VoterChannel {
  channel: "A" | "B" | "C";
  /** ChannelState: OFFLINE, LIVE, ISOLATED, CATCHING_UP. */
  state: string;
  /** ChannelFault of its last isolation; NONE if never. */
  fault: string;
  /** 0 if never isolated. */
  isolated_tick: number;
  miscompares: number;
  omissions: number;
  retransmissions: number;
  rejoins: number;
  lag_frames: number;
  answer_time_max_us: number;
  last_stamp_acked: number;
  loop_overrun: boolean;
  loop_overruns: number;
  planner_wait_max_us: number;
}

/** VoterStatus (APID 0x140, triplex only). */
export interface VoterMsg extends Header {
  type: "voter";
  channels: VoterChannel[];
  telemetry_channel: string;
  last_vote: string;
  votes: number;
  no_majority_votes: number;
  pacing: string;
  host_overruns: number;
  loop_overrun_mask: number;
  unknown_enum_values: number;
}

export interface TruthMsg extends Header {
  type: "truth";
  altitude_m: number;
  position_m: [number, number, number];
  base_position_m: [number, number, number];
  velocity_mps: [number, number, number];
  attitude: Attitude;
  thrust_n: number;
  ground_contact: boolean;
}

export interface UplinkMsg extends Header {
  type: "uplink";
  cmd_seq: number;
  opcode: string;
}

/** Navigation estimate minus truth (hs-ground naverr), one per state with truth. */
export interface NavErrorMsg extends Header {
  type: "nav_error";
  nav_status: string;
  mode: string;
  /** Estimate minus truth, E N U, m. */
  position_m: [number, number, number];
  velocity_mps: [number, number, number];
  /** Log(q_true^-1 q_est), body x y z, rad. */
  attitude_rad: [number, number, number];
  /** Filter 1-sigma; null where fsw does not provide it (0 on the wire). */
  position_sigma_m: [number | null, number | null, number | null];
  velocity_sigma_mps: [number | null, number | null, number | null];
  attitude_sigma_rad: [number | null, number | null, number | null];
  truth_offset_ticks: number;
}

/** A divert plan (GuidancePlan, docs/icd.md section 7): base-center positions. */
export interface PlanMsg extends Header {
  type: "plan";
  plan_id: number;
  target_pad_id: number;
  status: string;
  plan_met_s: number;
  point_count: number;
  points: { t_s: number; position_m: [number, number, number] }[];
}

export interface LinkMsg {
  type: "link";
  link: "telemetry" | "truth" | "uplink";
  transition: "AOS" | "LOS";
  rx_s: number;
}

export type LinkState = "NO_SIGNAL" | "ACQUIRED" | "LOST";

export interface LinkStatus {
  state: LinkState;
  aos_count: number;
  los_count: number;
  since_last_s: number | null;
  in_state_s: number | null;
}

export interface ApidStats {
  apid: number;
  name: string;
  received: number;
  lost: number;
  reordered: number;
  duplicates: number;
  resyncs: number;
  rate_hz: number;
}

export interface StatsMsg {
  type: "stats";
  rx_s: number;
  telemetry: LinkStatus;
  truth: LinkStatus;
  datagrams: number;
  bytes: number;
  rejected: {
    wrong_size: number;
    bad_header: number;
    unknown_apid: number;
    bad_crc: number;
    bad_value: number;
    unexpected_apid: number;
  };
  /** Accepted packets carrying UNKNOWN(n) enum values. */
  warnings: {
    unknown_enum_packets: number;
    unknown_enum_values: number;
  };
  apids: ApidStats[];
  events_lost: number;
  events_dropped_onboard: number;
}

export type CommandStatus = "PENDING" | "ACKED" | "NACKED" | "TIMED_OUT" | "SUPERSEDED" | "UNKNOWN";

export interface CommandRecord {
  cmd_seq: number;
  opcode: string;
  target_altitude_m: number;
  hover_duration_s: number;
  status: CommandStatus;
  transmissions: number;
  submitted_s: number;
  completed_s: number | null;
  latency_ms: number | null;
  nack_reason: string | null;
  /** What the nack's value says about the reason (active faults, guidance
   * reasons, the failed readiness check); null when it has none. */
  nack_detail?: string | null;
  ack_met_s: number | null;
  confirmed_by_telemetry: boolean;
  /** LAND_AT pad id (0 for other opcodes). */
  pad_id?: number;
}

export interface CommandMsg extends CommandRecord {
  type: "command" | "command_sent";
}

export interface CommandErrorMsg {
  type: "command_error";
  opcode: string;
  error: string;
  message: string;
}

export interface HelloMsg {
  type: "hello";
  mode: "live" | "monitor" | "replay";
  schema_hash: string;
  protocol_version: number;
  recording: string | null;
  site: SiteInfo;
  /** NAV_INVALID episodes not yet acknowledged (and the ongoing one). */
  nav_episodes: NavEpisode[];
}

/** A NAV_INVALID episode, latched in the station until acknowledged. */
export interface NavEpisode {
  id: number;
  start_met_s: number;
  /** null while it lasts. */
  end_met_s: number | null;
  start_rx_s: number;
  /** Ended because fsw restarted (MET went back), not because nav recovered. */
  ended_by_restart: boolean;
}

/** The episode list changed (started, ended, acknowledged). */
export interface NavEpisodesMsg {
  type: "nav_episodes";
  episodes: NavEpisode[];
}

export interface PadInfo {
  id: number;
  name: string;
  position_m: [number, number, number];
  landing_zone_radius_m: number;
}

export interface SiteInfo {
  name: string;
  launch_pad_id: number;
  pads: PadInfo[];
}

export type ServerMsg =
  | HelloMsg
  | StateMsg
  | EventMsg
  | TruthMsg
  | UplinkMsg
  | PlanMsg
  | NavErrorMsg
  | LinkMsg
  | StatsMsg
  | CommandMsg
  | CommandErrorMsg
  | NavEpisodesMsg
  | SensorHealthMsg
  | VoterMsg;

export interface CommandRequest {
  type: "command";
  opcode: "NOOP" | "ARM" | "DISARM" | "LAUNCH" | "ABORT" | "LAND_AT";
  target_altitude_m?: number;
  hover_duration_s?: number;
  pad_id?: number;
}
