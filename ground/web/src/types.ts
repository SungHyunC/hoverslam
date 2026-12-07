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
  | "ABORT";

export const FLIGHT_MODES: readonly FlightMode[] = [
  "BOOT",
  "IDLE",
  "ARMED",
  "ASCENT",
  "HOVER",
  "DESCENT",
  "LANDED",
  "ABORT",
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
  mode: FlightMode;
  active_faults: number;
  faults: string[];
  /** Base altitude above the pad (ICD section 1); 0 on the pad. */
  altitude_m: number;
  /** Estimated CoM position (not the altitude). */
  position_m: [number, number, number];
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
}

export interface EventMsg extends Header {
  type: "event";
  event_id: number;
  kind: string;
  severity: "DEBUG" | "INFO" | "WARNING" | "ERROR" | "CRITICAL";
  text: string;
  mode_from: FlightMode;
  mode_to: FlightMode;
  cmd_seq: number;
  cmd_opcode: string;
  cmd_source: string;
  nack_reason: string;
  /** INFO code name (docs/icd.md 7.1), "NONE" for other kinds; `text` already includes it. */
  code: string;
  value: number;
}

export interface TruthMsg extends Header {
  type: "truth";
  altitude_m: number;
  position_m: [number, number, number];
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
  ack_met_s: number | null;
  confirmed_by_telemetry: boolean;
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
}

export type ServerMsg =
  | HelloMsg
  | StateMsg
  | EventMsg
  | TruthMsg
  | UplinkMsg
  | LinkMsg
  | StatsMsg
  | CommandMsg
  | CommandErrorMsg;

export interface CommandRequest {
  type: "command";
  opcode: "NOOP" | "ARM" | "DISARM" | "LAUNCH" | "ABORT";
  target_altitude_m?: number;
  hover_duration_s?: number;
}
