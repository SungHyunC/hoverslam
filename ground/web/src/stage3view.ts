// Stage-3 panels on the page: the Sensors view, the Navigation view's bias,
// monitor and trim block, and the Voter view, which stays hidden until a
// VoterStatus arrives (triplex only). The HTML comes from stage3.ts.

import { ageText, navBiasHtml, sensorsHtml, voterHtml } from "./stage3";
import type { SensorHealthMsg, VoterMsg } from "./types";

function $(id: string): HTMLElement {
  const el = document.getElementById(id);
  if (!el) throw new Error(`missing #${id}`);
  return el;
}

export class Stage3Panel {
  private health: SensorHealthMsg | null = null;
  private voter: VoterMsg | null = null;
  private dirty = true;
  private lastHtml = new Map<string, string>();

  /** Telemetry state restarted (fsw restarted, new connection). */
  clear(): void {
    this.health = null;
    this.voter = null;
    this.dirty = true;
  }

  onHealth(m: SensorHealthMsg): void {
    // Backlog and live stream overlap: keep the newest.
    if (this.health && m.met_s < this.health.met_s && m.met_s > this.health.met_s - 1) return;
    this.health = m;
    this.dirty = true;
  }

  onVoter(m: VoterMsg): void {
    if (this.voter && m.met_s < this.voter.met_s && m.met_s > this.voter.met_s - 1) return;
    this.voter = m;
    this.dirty = true;
  }

  private set(id: string, html: string): void {
    if (this.lastHtml.get(id) === html) return;
    this.lastHtml.set(id, html);
    $(id).innerHTML = html;
  }

  /** Redraw; `nowRx` is the receive time of the newest telemetry (for staleness). */
  frame(nowRx: number | null): void {
    const h = this.health;
    const v = this.voter;
    const age = (rx: number) => ageText(nowRx == null ? null : Math.max(0, nowRx - rx));
    if (h) {
      const a = age(h.rx_s);
      this.set("sensors-info", `MET ${h.met_s.toFixed(1)} s${a.text ? ` · <span class="hot">${a.text}</span>` : ""}`);
      if (this.dirty) {
        this.set("sensors", sensorsHtml(h));
        this.set("nav-s3", navBiasHtml(h));
      }
    } else {
      this.set("sensors-info", "no SensorHealth received");
      this.set("sensors", "");
      this.set("nav-s3", "");
    }
    const panel = $("voter-panel");
    panel.hidden = v == null;
    if (v) {
      const a = age(v.rx_s);
      this.set("voter-info", `MET ${v.met_s.toFixed(1)} s${a.text ? ` · <span class="hot">${a.text}</span>` : ""}`);
      if (this.dirty) this.set("voter", voterHtml(v));
    }
    this.dirty = false;
  }
}
