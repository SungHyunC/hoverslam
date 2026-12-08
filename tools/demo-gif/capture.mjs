#!/usr/bin/env node
// Headless frame capture of the ground-station dashboard (docs/sil.md, "Demo GIF").
//
// Starts Chrome (or Chromium/Edge) headless with the DevTools protocol (on a
// port the browser picks, so captures can run side by side), writes
// <frames>/ready, waits until --url answers, opens it, waits for the dashboard's
// first render (the server's station mode shown), puts the caption bar at the top
// of the page and checks it is there. The viewport is --height tall (4000 px):
// the dashboard grows as its panels fill, so at the end the page's height goes
// to <frames>/height and make_demo_gif.sh crops every frame to it, which keeps
// every panel in the frame. The dashboard must still be waiting for its first record then
// (hs-ground replay --start-delay holds it back): frame 0 is taken when the first
// MET appears, so it shows the replay's T+0. From there it saves a PNG
// screenshot every 1/--fps seconds of wall time, checking the caption before
// each, until --duration seconds have passed or the page's server goes away. No npm dependencies: Node >= 22 (built-in
// fetch and WebSocket) and a Chromium-based browser.
//
//   node tools/demo-gif/capture.mjs --chrome /path/to/chrome --url http://localhost:47680/ \
//     --frames out/demo-gif/frames --fps 5 --duration 20 --caption "SIL precision landing, seed 7"
//
// tools/demo-gif/make_demo_gif.sh runs it between the recording and the GIF assembly.

import { spawn } from "node:child_process";
import { existsSync, mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync, readdirSync, unlinkSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { setTimeout as sleep } from "node:timers/promises";

function parseArgs(argv) {
  const opts = {
    chrome: process.env.HS_CHROME || "",
    url: "",
    frames: "frames",
    fps: 5,
    duration: 30,
    width: 1280,
    height: 4000,
    caption: "",
    startTimeout: 60,
  };
  for (let i = 0; i < argv.length; i++) {
    const key = argv[i].replace(/^--/, "");
    const val = argv[i + 1];
    switch (key) {
      case "chrome": opts.chrome = val; i++; break;
      case "url": opts.url = val; i++; break;
      case "frames": opts.frames = val; i++; break;
      case "fps": opts.fps = Number(val); i++; break;
      case "duration": opts.duration = Number(val); i++; break;
      case "width": opts.width = Number(val); i++; break;
      case "height": opts.height = Number(val); i++; break;
      case "caption": opts.caption = val; i++; break;
      case "start-timeout": opts.startTimeout = Number(val); i++; break;
      default: throw new Error(`unknown option ${argv[i]}`);
    }
  }
  if (!opts.chrome || !opts.url) throw new Error("--chrome and --url are required");
  if (!(opts.fps > 0) || !(opts.duration > 0)) throw new Error("--fps and --duration must be positive");
  return opts;
}

class Cdp {
  constructor(ws) {
    this.ws = ws;
    this.id = 0;
    this.pending = new Map();
    ws.addEventListener("message", (ev) => {
      const msg = JSON.parse(ev.data);
      if (msg.id && this.pending.has(msg.id)) {
        const { resolve, reject } = this.pending.get(msg.id);
        this.pending.delete(msg.id);
        if (msg.error) reject(new Error(`${msg.error.message} (${msg.error.code})`));
        else resolve(msg.result);
      }
    });
  }
  static async connect(url) {
    const ws = new WebSocket(url);
    await new Promise((resolve, reject) => {
      ws.addEventListener("open", resolve, { once: true });
      ws.addEventListener("error", () => reject(new Error(`cannot connect to ${url}`)), { once: true });
    });
    return new Cdp(ws);
  }
  send(method, params = {}) {
    const id = ++this.id;
    this.ws.send(JSON.stringify({ id, method, params }));
    return new Promise((resolve, reject) => this.pending.set(id, { resolve, reject }));
  }
  close() { this.ws.close(); }
}

async function reachable(url) {
  try {
    const r = await fetch(url, { signal: AbortSignal.timeout(1000) });
    return r.ok;
  } catch {
    return false;
  }
}

const CAPTION_ID = "hs-demo-caption";
const CAPTION_JS = (text) => `(() => {
  const el = document.createElement("div");
  el.id = ${JSON.stringify(CAPTION_ID)};
  el.textContent = ${JSON.stringify(text)};
  Object.assign(el.style, {
    display: "block", padding: "6px 12px", font: "600 15px system-ui, sans-serif", color: "#fff",
    background: "#141820", textAlign: "center", borderBottom: "1px solid #2a3240",
  });
  document.body.insertBefore(el, document.body.firstChild);
})()`;
const CAPTION_PRESENT_JS = `(() => {
  const el = document.getElementById(${JSON.stringify(CAPTION_ID)});
  return !!el && el.isConnected && el.getBoundingClientRect().height > 0;
})()`;
// The dashboard has rendered what the server sent: the station-mode badge
// (index.html: "-") shows LIVE, REPLAY or FAKE once the WebSocket hello arrives.
const RENDERED_JS = `(() => {
  const b = document.getElementById("station-mode");
  return document.readyState === "complete" && !!b && b.textContent.trim() !== "-" && b.textContent.trim() !== "";
})()`;

// Height of the content (not of the viewport, which scrollHeight would report
// for a shorter page), plus the grid's bottom padding.
const CONTENT_HEIGHT_JS = `Math.ceil(Math.max(...[...document.body.children].map((e) => e.getBoundingClientRect().bottom + window.scrollY)) + 12)`;

// The MET the dashboard shows ("-" before the first telemetry), in seconds or null.
const MET_JS = `(() => {
  const t = (document.getElementById("met") || {}).textContent || "-";
  const v = parseFloat(t);
  return Number.isFinite(v) ? v : null;
})()`;

async function evaluate(cdp, expression) {
  const r = await cdp.send("Runtime.evaluate", { expression, returnByValue: true });
  if (r.exceptionDetails) throw new Error(`page script failed: ${r.exceptionDetails.text}`);
  return r.result.value;
}

async function devtoolsPort(profile) {
  // --remote-debugging-port=0: the browser writes the port it chose here.
  const file = join(profile, "DevToolsActivePort");
  for (let i = 0; i < 200; i++) {
    if (existsSync(file)) {
      const port = Number(readFileSync(file, "utf8").split("\n")[0]);
      if (port > 0) return port;
    }
    await sleep(50);
  }
  throw new Error("the browser did not report its DevTools port");
}

async function main() {
  const o = parseArgs(process.argv.slice(2));
  mkdirSync(o.frames, { recursive: true });
  for (const f of readdirSync(o.frames)) if (/^frame_\d+\.png$|^ready$|^height$/.test(f)) unlinkSync(join(o.frames, f));
  const profile = mkdtempSync(join(tmpdir(), "hs-capture-"));
  const chrome = spawn(o.chrome, [
    "--headless=new", "--disable-gpu", "--hide-scrollbars", "--no-first-run", "--no-default-browser-check",
    "--remote-debugging-port=0", `--user-data-dir=${profile}`,
    `--window-size=${o.width},${o.height}`, "about:blank",
  ], { stdio: "ignore" });
  let cdp;
  try {
    const debugPort = await devtoolsPort(profile);
    let pageWs = "";
    for (let i = 0; i < 100 && !pageWs; i++) {
      try {
        const list = await (await fetch(`http://127.0.0.1:${debugPort}/json/list`)).json();
        pageWs = (list.find((t) => t.type === "page") || {}).webSocketDebuggerUrl || "";
      } catch { /* not up yet */ }
      if (!pageWs) await sleep(100);
    }
    if (!pageWs) throw new Error(`no DevTools page on port ${debugPort} (is ${o.chrome} a Chromium browser?)`);
    cdp = await Cdp.connect(pageWs);
    await cdp.send("Page.enable");
    await cdp.send("Emulation.setDeviceMetricsOverride", {
      width: o.width, height: o.height, deviceScaleFactor: 1, mobile: false,
    });
    writeFileSync(join(o.frames, "ready"), "");
    console.error(`capture: browser ready, waiting for ${o.url}`);
    const deadline = Date.now() + o.startTimeout * 1000;
    while (!(await reachable(o.url))) {
      if (Date.now() > deadline) throw new Error(`${o.url} did not answer within ${o.startTimeout} s`);
      await sleep(50);
    }
    const serverUp = Date.now();
    await cdp.send("Page.navigate", { url: o.url });
    while (!(await evaluate(cdp, RENDERED_JS))) {
      if (Date.now() - serverUp > 15000) throw new Error("the dashboard did not render within 15 s");
      await sleep(50);
    }
    if (o.caption) {
      await evaluate(cdp, CAPTION_JS(o.caption));
      if (!(await evaluate(cdp, CAPTION_PRESENT_JS))) throw new Error("the caption is not in the page");
    }
    console.error(`capture: rendered ${Date.now() - serverUp} ms after the server answered; viewport ${o.width} x ${o.height}`);
    const early = await evaluate(cdp, MET_JS);
    if (early !== null) {
      throw new Error(`the replay was already at MET ${early} s when the page was ready: frame 0 would miss T+0 (raise hs-ground replay --start-delay)`);
    }
    // Frame 0 at the first record.
    let met0 = null;
    while ((met0 = await evaluate(cdp, MET_JS)) === null) {
      if (Date.now() - serverUp > o.startTimeout * 1000) throw new Error(`no telemetry within ${o.startTimeout} s`);
      await sleep(10);
    }
    const start = Date.now();
    console.error(`capture: frame 0 at MET ${met0} s`);
    const period = 1000 / o.fps;
    let n = 0;
    let gone = 0;
    while (Date.now() - start < o.duration * 1000) {
      const due = start + n * period;
      if (Date.now() < due) await sleep(due - Date.now());
      if (o.caption && !(await evaluate(cdp, CAPTION_PRESENT_JS))) throw new Error(`the caption left the page before frame ${n}`);
      const shot = await cdp.send("Page.captureScreenshot", { format: "png" });
      writeFileSync(join(o.frames, `frame_${String(n).padStart(4, "0")}.png`), Buffer.from(shot.data, "base64"));
      n++;
      // Stop a little after the replay's server exits (hs-ground replay --exit-at-end).
      if (n % o.fps === 0) {
        gone = (await reachable(o.url)) ? 0 : gone + 1;
        if (gone >= 2) break;
      }
    }
    // The page at its fullest: make_demo_gif.sh crops the frames to this height.
    const pageH = await evaluate(cdp, CONTENT_HEIGHT_JS);
    if (pageH > o.height) throw new Error(`the page is ${pageH} px, taller than the ${o.height} px viewport: raise --height`);
    writeFileSync(join(o.frames, "height"), `${pageH}\n`);
    console.error(`capture: page ${pageH} px tall at the end`);
    console.error(`capture: ${n} frames in ${((Date.now() - start) / 1000).toFixed(1)} s -> ${o.frames}`);
  } finally {
    if (cdp) cdp.close();
    chrome.kill();
    await sleep(500);
    try { rmSync(profile, { recursive: true, force: true }); } catch { /* Chrome may still hold it */ }
  }
}

main().catch((e) => {
  console.error(`capture: ${e.message}`);
  process.exit(1);
});
