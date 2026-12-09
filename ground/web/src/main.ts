// hoverslam ground-station dashboard: live plots, flight mode, events, link
// statistics, the divert map, the navigation views, the stage-3 Sensors and
// Voter views and the command panel, fed by hs-ground over WebSocket.

import "./style.css";

import { drawAttitude } from "./attitude";
import { LiveChart } from "./charts";
import { DivertMap } from "./map";
import { NavPanel } from "./navview";
import { Stage3Panel } from "./stage3view";
import { Connection, defaultUrl, type ConnectionState } from "./connection";
import { MetClock } from "./metclock";
import { Series } from "./series";
import { MODE_COLORS, isKnownMode, modeColor, severityClass } from "./names";
import { ModeTimeline } from "./timeline";
import type {
  CommandMsg,
  CommandRecord,
  CommandRequest,
  EventMsg,
  FlightMode,
  HelloMsg,
  LinkState,
  PadInfo,
  ServerMsg,
  StateMsg,
  StatsMsg,
} from "./types";

/** Points kept per chart: 10 minutes at 50 Hz. */
const MAX_POINTS = 30_000;
/** Visible MET window of the charts, seconds. */
const WINDOW_S = 90;
const MAX_EVENTS = 300;

function $(id: string): HTMLElement {
  const el = document.getElementById(id);
  if (!el) throw new Error(`missing #${id}`);
  return el;
}

function fmt(v: number, digits = 2): string {
  return Number.isFinite(v) ? v.toFixed(digits) : "-";
}

function esc(s: string): string {
  return s.replace(/[&<>"]/g, (c) => `&#${c.charCodeAt(0)};`);
}

// ---------------------------------------------------------------- data

const altSeries = new Series(4, MAX_POINTS); // met, z, target, truth z
const vzSeries = new Series(3, MAX_POINTS); // met, vz, truth vz
const attSeries = new Series(4, MAX_POINTS); // met, tilt x, tilt y, tilt
const thrSeries = new Series(4, MAX_POINTS); // met, throttle, gimbal x, gimbal y
let truthZ = NaN;
let truthVz = NaN;
const metClock = new MetClock();
let lastState: StateMsg | null = null;
let stationMode: HelloMsg["mode"] | null = null;
const commands = new Map<number, CommandRecord>();
/** Events already shown (backlog and live stream overlap); the oldest are
 * forgotten past SEEN_EVENTS_MAX. */
const seenEvents = new Set<string>();
const SEEN_EVENTS_MAX = 4096;

// ---------------------------------------------------------------- views

const charts = {
  alt: new LiveChart(
    $("chart-alt"),
    {
      title: "Altitude (base above pad)",
      yLabel: "m",
      lines: [
        { label: "alt est", color: "#4ea1ff", width: 2 },
        { label: "target", color: "#3fb950", dash: [6, 4] },
        { label: "alt truth", color: "#8b98a5", dash: [2, 3] },
      ],
    },
    altSeries,
  ),
  vz: new LiveChart(
    $("chart-vz"),
    {
      title: "Vertical speed (CoM)",
      yLabel: "m/s",
      lines: [
        { label: "vz est", color: "#ffb347", width: 2 },
        { label: "vz truth", color: "#8b98a5", dash: [2, 3] },
      ],
    },
    vzSeries,
  ),
  att: new LiveChart(
    $("chart-att"),
    {
      title: "Attitude (tilt from vertical)",
      yLabel: "deg",
      lines: [
        { label: "about x", color: "#ff6b9a" },
        { label: "about y", color: "#5fd38d" },
        { label: "total", color: "#d6dde4", width: 2 },
      ],
    },
    attSeries,
  ),
  thr: new LiveChart(
    $("chart-thr"),
    {
      title: "Throttle and gimbal (commanded)",
      yLabel: "throttle",
      y2Label: "gimbal deg",
      yRange: [0, 1.05],
      lines: [
        { label: "throttle", color: "#ffb347", width: 2 },
        { label: "gimbal x", color: "#ff6b9a", scale: "y2" },
        { label: "gimbal y", color: "#5fd38d", scale: "y2" },
      ],
    },
    thrSeries,
  ),
};
const timeline = new ModeTimeline($("timeline") as HTMLCanvasElement);
$("timeline-legend").innerHTML = Object.entries(MODE_COLORS)
  .map(([m, c]) => `<span><b style="background:${c}"></b>${m}</span>`)
  .join("");
const map = new DivertMap($("map") as HTMLCanvasElement, $("map-legend"));
const nav = new NavPanel();
const stage3 = new Stage3Panel();
/** Station clock from the latest stats (4 Hz, also during LOS), s. */
let stationRx: number | null = null;

/** Newest receive time known: the stage-3 panels' staleness is measured
 * against it, so a lost link makes them stale too. */
function nowRx(): number | null {
  const s = lastState?.rx_s ?? null;
  if (s == null) return stationRx;
  return stationRx == null ? s : Math.max(s, stationRx);
}
let pads: PadInfo[] = [];
const attCanvas = $("att-indicator") as HTMLCanvasElement;
drawAttitude(attCanvas, 0, 0, [0, 0]);
timeline.draw();

function setBadge(id: string, text: string, cls: "ok" | "warn" | "bad" | "") {
  const el = $(id);
  el.textContent = text;
  el.className = `badge ${cls}`;
}

function clearCharts(): void {
  [altSeries, vzSeries, attSeries, thrSeries].forEach((s) => s.clear());
  truthZ = NaN;
  truthVz = NaN;
  timeline.clear();
  map.clearTracks();
  nav.clear();
  stage3.clear();
}

function resetData(): void {
  clearCharts();
  metClock.clear();
  lastState = null;
  stationRx = null;
  commands.clear();
  seenEvents.clear();
  ($("events").querySelector("tbody") as HTMLElement).innerHTML = "";
  renderCommands();
}

function onHello(m: HelloMsg): void {
  resetData();
  stationMode = m.mode;
  pads = m.site?.pads ?? [];
  map.pads = pads;
  map.launchPadId = m.site?.launch_pad_id ?? 0;
  map.touch();
  nav.setEpisodes(m.nav_episodes ?? []);
  const sel = $("pad") as HTMLSelectElement;
  const keep = sel.value;
  sel.innerHTML = pads
    .filter((p) => p.id !== map.launchPadId)
    .concat(pads.filter((p) => p.id === map.launchPadId))
    .map((p) => `<option value="${p.id}">${esc(p.name)} #${p.id} (E ${p.position_m[0]}, N ${p.position_m[1]})</option>`)
    .join("");
  if (keep && pads.some((p) => String(p.id) === keep)) sel.value = keep;
  $("map-info").textContent = m.site ? `site ${m.site.name}` : "";
  const label = m.mode === "replay" ? `replay` : m.mode;
  setBadge("station-mode", label, m.mode === "live" ? "ok" : "warn");
  $("station-mode").title = `${m.recording ?? "not recording"}\nschema ${m.schema_hash}`;
  updateButtons();
}

function onState(s: StateMsg): void {
  // Backlog and live stream overlap on connect, packets can be reordered and
  // fsw/sim can restart under a running station: keep chart time monotonic.
  const verdict = metClock.next(s.rx_s, s.met_s);
  if (verdict === "skip") return;
  if (verdict === "reset") clearCharts();
  lastState = s;
  const t = s.met_s;
  altSeries.push([t, s.altitude_m, s.target_altitude_m > 0 ? s.target_altitude_m : NaN, truthZ]);
  vzSeries.push([t, s.velocity_mps[2], truthVz]);
  attSeries.push([t, s.attitude.tilt_x_deg, s.attitude.tilt_y_deg, s.attitude.tilt_deg]);
  thrSeries.push([t, s.throttle, s.gimbal_deg[0], s.gimbal_deg[1]]);
  timeline.add(s.mode, t);
  // Redraw the map only when something on it changed (the track keeps a
  // point per 5 cm moved, so a vehicle on the pad costs nothing).
  let moved = map.nav.push(s.base_position_m[0], s.base_position_m[1]);
  const predicted = s.guidance.predicted_touchdown_m ?? null;
  const navInvalid = s.nav.status === "INVALID";
  if (
    map.targetPadId !== s.guidance.target_pad_id ||
    map.navInvalid !== navInvalid ||
    (s.guidance.plan_id === 0 && map.plan) ||
    predicted?.[0] !== map.predicted?.[0] ||
    predicted?.[1] !== map.predicted?.[1]
  ) {
    moved = true;
  }
  map.targetPadId = s.guidance.target_pad_id;
  map.predicted = predicted;
  map.navInvalid = navInvalid;
  if (s.guidance.plan_id === 0) map.plan = null;
  if (moved) map.touch();
  nav.onState(s);
}

function renderState(): void {
  const s = lastState;
  if (!s) return;
  const mode = $("flight-mode");
  mode.textContent = s.mode;
  mode.style.background = modeColor(s.mode);
  mode.style.color = "#0d1117";
  $("met").textContent = `${fmt(s.met_s, 2)} s`;
  $("ro-alt").textContent = `${fmt(s.altitude_m)} m`;
  $("ro-comz").textContent = `${fmt(s.position_m[2])} m`;
  $("ro-vz").textContent = `${fmt(s.velocity_mps[2])} m/s`;
  $("ro-thr").textContent = s.engine_on ? `${fmt(s.throttle * 100, 0)} %` : "off";
  $("ro-tilt").textContent = `${fmt(s.attitude.tilt_deg)}°`;
  $("ro-mass").textContent = `${fmt(s.mass_kg, 1)} kg`;
  $("ro-exec").textContent = `${s.exec_time_last_us} / ${s.exec_time_max_us} µs`;
  $("faults").textContent = s.faults.join(" ");
  const g = s.guidance;
  const pad = pads.find((p) => p.id === g.target_pad_id);
  $("ro-target").textContent = g.target_pad_id ? `${pad ? pad.name : "pad"} #${g.target_pad_id} ${g.status}` : "-";
  $("ro-tgo").textContent = g.target_pad_id && g.status !== "NONE" ? `${fmt(g.time_to_go_s, 1)} s` : "-";
  drawAttitude(attCanvas, s.attitude.tilt_x_deg, s.attitude.tilt_y_deg, s.gimbal_deg);
  updateButtons();
}

function onEvent(e: EventMsg): void {
  const key = `${e.event_id}:${e.tick}`;
  if (seenEvents.has(key)) return;
  seenEvents.add(key);
  if (e.kind === "INFO" && e.text.startsWith("NAV_RESET")) nav.onNavReset();
  if (seenEvents.size > SEEN_EVENTS_MAX) seenEvents.delete(seenEvents.values().next().value as string);
  const body = $("events").querySelector("tbody") as HTMLElement;
  const tr = document.createElement("tr");
  tr.className = `sev-${severityClass(e.severity)}`;
  tr.innerHTML = `<td class="num">${fmt(e.met_s, 2)}</td><td>${esc(e.severity)}</td><td>${esc(e.text)}</td>`;
  body.prepend(tr);
  while (body.childElementCount > MAX_EVENTS) body.lastElementChild?.remove();
  if (e.kind === "MODE_CHANGE" && e.mode_to) timeline.add(e.mode_to, e.met_s);
}

function linkBadge(state: LinkState): void {
  const map: Record<LinkState, ["ok" | "warn" | "bad", string]> = {
    ACQUIRED: ["ok", "AOS"],
    LOST: ["bad", "LOS"],
    NO_SIGNAL: ["warn", "no signal"],
  };
  const [cls, text] = map[state];
  setBadge("link", `link ${text}`, cls);
}

function onStats(s: StatsMsg): void {
  linkBadge(s.telemetry.state);
  stationRx = s.rx_s;
  stage3.frame(nowRx());
  const r = s.rejected;
  const rejected = r.wrong_size + r.bad_header + r.unknown_apid + r.bad_crc + r.bad_value + r.unexpected_apid;
  const since = s.telemetry.since_last_s;
  const rows = s.apids
    .map(
      (a) =>
        `<tr><td>${esc(a.name)}</td><td class="num">0x${a.apid.toString(16).padStart(3, "0")}</td>` +
        `<td class="num">${a.rate_hz.toFixed(0)}</td><td class="num">${a.received}</td>` +
        `<td class="num">${a.lost}</td><td class="num">${a.reordered}</td><td class="num">${a.duplicates}</td></tr>`,
    )
    .join("");
  const received = s.apids.reduce((n, a) => n + a.received, 0);
  const lost = s.apids.reduce((n, a) => n + a.lost, 0);
  const lossPct = received + lost > 0 ? (100 * lost) / (received + lost) : 0;
  $("linkstats").innerHTML = `
    <div class="linkgrid">
      <div><span>fsw downlink</span><b>${s.telemetry.state}</b></div>
      <div><span>AOS / LOS</span><b>${s.telemetry.aos_count} / ${s.telemetry.los_count}</b></div>
      <div><span>last packet</span><b>${since == null ? "-" : `${(since * 1000).toFixed(0)} ms ago`}</b></div>
      <div><span>packet loss</span><b>${lossPct.toFixed(2)} %</b></div>
      <div><span>datagrams</span><b>${s.datagrams}</b></div>
      <div><span>rejected</span><b>${rejected} (CRC ${r.bad_crc})</b></div>
      <div><span>unknown enum values</span><b>${s.warnings.unknown_enum_values} in ${s.warnings.unknown_enum_packets} pkts</b></div>
      <div><span>events lost (link)</span><b>${s.events_lost}</b></div>
      <div><span>events dropped (fsw)</span><b>${s.events_dropped_onboard}</b></div>
      <div><span>sim truth</span><b>${s.truth.state}</b></div>
      <div><span>bytes</span><b>${(s.bytes / 1024).toFixed(1)} KiB</b></div>
    </div>
    <table>
      <thead><tr><th>APID</th><th class="num">id</th><th class="num">Hz</th><th class="num">rx</th>
      <th class="num">lost</th><th class="num">reord</th><th class="num">dup</th></tr></thead>
      <tbody>${rows}</tbody>
    </table>`;
}

function onCommand(c: CommandMsg): void {
  const prev = commands.get(c.cmd_seq);
  // Final states win over late "pending" updates from the backlog.
  if (prev && prev.status !== "PENDING" && c.status === "PENDING") return;
  commands.set(c.cmd_seq, c);
  renderCommands();
  if (c.type === "command_sent") setCmdMsg(`sent ${c.opcode} as #${c.cmd_seq}`, false);
}

function renderCommands(): void {
  const body = $("cmd-history").querySelector("tbody") as HTMLElement;
  const list = [...commands.values()].sort((a, b) => b.cmd_seq - a.cmd_seq);
  body.innerHTML = list
    .map((c) => {
      const padName = pads.find((p) => p.id === c.pad_id)?.name;
      const args =
        c.opcode === "LAUNCH"
          ? `${c.target_altitude_m} m, ${c.hover_duration_s} s`
          : c.opcode === "LAND_AT"
            ? `pad ${padName ? `${esc(padName)} ` : ""}#${c.pad_id ?? "?"}`
            : "";
      const lat = c.latency_ms == null ? "" : `${c.latency_ms.toFixed(1)} ms`;
      let detail = c.nack_reason ? `${c.nack_reason}${c.nack_detail ? `: ${c.nack_detail}` : ""}` : "";
      if (c.status === "TIMED_OUT") {
        detail = c.confirmed_by_telemetry ? "processed per last_cmd_seq (ack lost)" : "no ack";
      } else if (c.status === "SUPERSEDED") {
        detail = "pre-empted by ABORT; outcome unknown";
      } else if (c.status === "UNKNOWN") {
        detail = "retransmission answered STALE_SEQUENCE; check mode";
      }
      return (
        `<tr><td class="num">${c.cmd_seq}</td><td>${esc(c.opcode)}</td><td>${args}</td>` +
        `<td class="st-${c.status}">${c.status}</td><td class="num">${c.transmissions}</td>` +
        `<td class="num">${lat}</td><td>${esc(detail)}</td></tr>`
      );
    })
    .join("");
}

// ---------------------------------------------------------------- commands

const VALID_IN: Record<CommandRequest["opcode"], FlightMode[]> = {
  NOOP: [...(["BOOT", "IDLE", "ARMED", "ASCENT", "HOVER", "DESCENT", "LANDED", "ABORT", "DIVERT", "TERMINAL_DESCENT"] as const)],
  ARM: ["IDLE"],
  DISARM: ["ARMED"],
  LAUNCH: ["ARMED"],
  ABORT: ["ASCENT", "HOVER", "DESCENT", "DIVERT", "TERMINAL_DESCENT"],
  LAND_AT: ["ASCENT", "HOVER"],
};

let conn: Connection;
/** Two-step commands: the first click arms the button for 3 s and names what
 * the second click will send. */
const armed = new Map<HTMLButtonElement, { until: number; what: string }>();

function setCmdMsg(text: string, err: boolean): void {
  const el = $("cmd-msg");
  el.textContent = text;
  el.className = err ? "err" : "";
}

function updateButtons(): void {
  const uplink = stationMode === "live" && conn?.isOpen;
  document.querySelectorAll<HTMLButtonElement>("button[data-op]").forEach((b) => {
    const op = b.dataset.op as CommandRequest["opcode"];
    b.disabled = !uplink;
    // Highlight what the current mode accepts; others can still be sent and
    // will be nacked by fsw (INVALID_IN_MODE).
    b.classList.toggle("valid", !!lastState && op !== "NOOP" && op !== "ABORT" && isKnownMode(lastState.mode) && VALID_IN[op].includes(lastState.mode));
  });
}

function sendCommand(op: CommandRequest["opcode"]): void {
  const req: CommandRequest = { type: "command", opcode: op };
  if (op === "LAUNCH") {
    req.target_altitude_m = Number(($("target") as HTMLInputElement).value);
    req.hover_duration_s = Number(($("hover") as HTMLInputElement).value);
  }
  if (op === "LAND_AT") {
    const id = Number(($("pad") as HTMLSelectElement).value);
    if (!(id >= 1 && id <= 255)) {
      setCmdMsg("LAND_AT: pick a pad (the site file has none?)", true);
      return;
    }
    req.pad_id = id;
  }
  if (!conn.send(req)) setCmdMsg("not connected", true);
}

function padLabel(id: number): string {
  const p = pads.find((x) => x.id === id);
  return p ? `${p.name} #${id}` : `#${id}`;
}

/** What a two-step button will send, or null for a one-click command. */
function confirmText(op: CommandRequest["opcode"]): string | null {
  if (op === "ABORT") return "CONFIRM ABORT";
  if (op === "LAND_AT") return `CONFIRM LAND AT ${padLabel(Number(($("pad") as HTMLSelectElement).value))}`;
  return null;
}

document.querySelectorAll<HTMLButtonElement>("button[data-op]").forEach((b) => {
  const label = b.textContent ?? "";
  const disarm = () => {
    armed.delete(b);
    b.classList.remove("confirm");
    b.textContent = label;
  };
  b.addEventListener("click", () => {
    const op = b.dataset.op as CommandRequest["opcode"];
    const what = confirmText(op);
    if (what != null) {
      const now = Date.now();
      const a = armed.get(b);
      // The pad changed since the first click: ask again for the new one.
      if (!a || now > a.until || a.what !== what) {
        armed.set(b, { until: now + 3000, what });
        b.classList.add("confirm");
        b.textContent = what;
        window.setTimeout(() => {
          if (armed.get(b)?.what === what && Date.now() >= (armed.get(b)?.until ?? 0)) disarm();
        }, 3000);
        return;
      }
      disarm();
    }
    sendCommand(op);
  });
});

// The pad selection changed: an armed LAND AT named the old pad; disarm it.
$("pad").addEventListener("change", () => {
  const b = document.querySelector<HTMLButtonElement>("button[data-op=\"LAND_AT\"]");
  if (!b || !armed.has(b)) return;
  armed.delete(b);
  b.classList.remove("confirm");
  b.textContent = "LAND AT";
});

// ---------------------------------------------------------------- wiring

let dirty = false;

function onMessage(m: ServerMsg): void {
  switch (m.type) {
    case "hello":
      onHello(m);
      break;
    case "state":
      onState(m);
      dirty = true;
      break;
    case "truth":
      truthZ = m.altitude_m;
      truthVz = m.velocity_mps[2];
      if (map.truth.push(m.base_position_m[0], m.base_position_m[1])) map.touch();
      break;
    case "plan":
      if (!map.plan || m.plan_id >= map.plan.plan_id || m.met_s < map.plan.met_s - 1) map.plan = m;
      map.touch();
      break;
    case "nav_error":
      nav.onNavError(m);
      dirty = true;
      break;
    case "nav_episodes":
      nav.setEpisodes(m.episodes);
      dirty = true;
      break;
    case "event":
      onEvent(m);
      break;
    case "link":
      if (m.link === "telemetry") linkBadge(m.transition === "AOS" ? "ACQUIRED" : "LOST");
      // No stale flat truth line after the sim stops.
      if (m.link === "truth" && m.transition === "LOS") {
        truthZ = NaN;
        truthVz = NaN;
      }
      break;
    case "stats":
      onStats(m);
      break;
    case "command":
    case "command_sent":
      onCommand(m);
      break;
    case "command_error":
      setCmdMsg(`${m.opcode} refused: ${m.message}`, true);
      break;
    case "sensor_health":
      stage3.onHealth(m);
      dirty = true;
      break;
    case "voter":
      stage3.onVoter(m);
      dirty = true;
      break;
    case "uplink":
      break;
  }
}

function onConnState(s: ConnectionState): void {
  setBadge("conn", s === "open" ? "connected" : s, s === "open" ? "ok" : s === "closed" ? "bad" : "warn");
  updateButtons();
}

conn = new Connection(defaultUrl(window.location), { onMessage, onState: onConnState });

/** Redraw at display rate, not at telemetry rate. */
function frame(): void {
  if (dirty) {
    dirty = false;
    const tEnd = altSeries.columns[0][altSeries.length - 1] ?? 0;
    const tStart = altSeries.columns[0][0] ?? 0;
    const range = { min: Math.max(tEnd - WINDOW_S, tStart), max: Math.max(tEnd, tStart + 1) };
    charts.alt.update(altSeries);
    charts.vz.update(vzSeries);
    charts.att.update(attSeries);
    charts.thr.update(thrSeries);
    for (const c of Object.values(charts)) c.plot.setScale("x", range);
    renderState();
    timeline.draw();
    nav.frame(range);
    stage3.frame(nowRx());
  }
  map.draw();
  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);
