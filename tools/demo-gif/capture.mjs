#!/usr/bin/env node
// Headless frame capture of the ground-station dashboard (docs/sil.md, "Demo GIF").
//
// Starts Chrome (or Chromium/Edge) headless with the DevTools protocol, writes
// <frames>/ready, waits until --url answers, opens it, overlays the caption and
// saves a PNG screenshot every 1/--fps seconds of wall time until --duration
// seconds have passed or the page's server goes away. No npm dependencies:
// Node >= 22 (built-in fetch and WebSocket) and a Chromium-based browser.
//
//   node tools/demo-gif/capture.mjs --chrome /path/to/chrome --url http://localhost:47680/ \
//     --frames out/demo-gif/frames --fps 5 --duration 20 --caption "SIL precision landing, seed 7"
//
// tools/demo-gif/make_demo_gif.sh runs it between the recording and the GIF assembly.

import { spawn } from "node:child_process";
import { mkdirSync, mkdtempSync, rmSync, writeFileSync, readdirSync, unlinkSync } from "node:fs";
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
    height: 2000,
    caption: "",
    debugPort: 9333,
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
      case "debug-port": opts.debugPort = Number(val); i++; break;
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

const CAPTION_JS = (text) => `(() => {
  const el = document.createElement("div");
  el.textContent = ${JSON.stringify(text)};
  Object.assign(el.style, {
    position: "fixed", left: "0", right: "0", bottom: "0", zIndex: "2147483647",
    padding: "6px 12px", font: "600 15px system-ui, sans-serif", color: "#fff",
    background: "rgba(20, 24, 32, 0.82)", textAlign: "center", pointerEvents: "none",
  });
  document.body.appendChild(el);
})()`;

async function main() {
  const o = parseArgs(process.argv.slice(2));
  mkdirSync(o.frames, { recursive: true });
  for (const f of readdirSync(o.frames)) if (/^frame_\d+\.png$|^ready$/.test(f)) unlinkSync(join(o.frames, f));
  const profile = mkdtempSync(join(tmpdir(), "hs-capture-"));
  const chrome = spawn(o.chrome, [
    "--headless=new", "--disable-gpu", "--hide-scrollbars", "--no-first-run", "--no-default-browser-check",
    `--remote-debugging-port=${o.debugPort}`, `--user-data-dir=${profile}`,
    `--window-size=${o.width},${o.height}`, "about:blank",
  ], { stdio: "ignore" });
  let cdp;
  try {
    let pageWs = "";
    for (let i = 0; i < 100 && !pageWs; i++) {
      try {
        const list = await (await fetch(`http://127.0.0.1:${o.debugPort}/json/list`)).json();
        pageWs = (list.find((t) => t.type === "page") || {}).webSocketDebuggerUrl || "";
      } catch { /* not up yet */ }
      if (!pageWs) await sleep(100);
    }
    if (!pageWs) throw new Error(`no DevTools page on port ${o.debugPort} (is ${o.chrome} a Chromium browser?)`);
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
    await cdp.send("Page.navigate", { url: o.url });
    await sleep(250); // first paint and the WebSocket backlog
    if (o.caption) await cdp.send("Runtime.evaluate", { expression: CAPTION_JS(o.caption) });
    const h = await cdp.send("Runtime.evaluate", { expression: "document.documentElement.scrollHeight", returnByValue: true });
    console.error(`capture: page height ${h.result.value} px, viewport ${o.width} x ${o.height}`);
    const period = 1000 / o.fps;
    const start = Date.now();
    let n = 0;
    let gone = 0;
    while (Date.now() - start < o.duration * 1000) {
      const due = start + n * period;
      if (Date.now() < due) await sleep(due - Date.now());
      const shot = await cdp.send("Page.captureScreenshot", { format: "png" });
      writeFileSync(join(o.frames, `frame_${String(n).padStart(4, "0")}.png`), Buffer.from(shot.data, "base64"));
      n++;
      // Stop a little after the replay's server exits (hs-ground replay --exit-at-end).
      if (n % o.fps === 0) {
        gone = (await reachable(o.url)) ? 0 : gone + 1;
        if (gone >= 2) break;
      }
    }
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
