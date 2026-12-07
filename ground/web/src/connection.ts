// WebSocket to hs-ground with automatic reconnect.

import type { CommandRequest, ServerMsg } from "./types";

export type ConnectionState = "connecting" | "open" | "closed";

export interface ConnectionEvents {
  onMessage(msg: ServerMsg): void;
  onState(state: ConnectionState): void;
}

/** Default WebSocket URL: same host as the page (hs-ground serves both). In
 * `npm run dev` the page comes from Vite, so use hs-ground's default port. */
export function defaultUrl(loc: Location): string {
  const proto = loc.protocol === "https:" ? "wss:" : "ws:";
  const fromQuery = new URLSearchParams(loc.search).get("ws");
  if (fromQuery) return fromQuery;
  if (import.meta.env.DEV) return `${proto}//${loc.hostname}:47280/ws`;
  return `${proto}//${loc.host}/ws`;
}

export class Connection {
  private ws: WebSocket | null = null;
  private retryMs = 500;
  private readonly url: string;
  private readonly events: ConnectionEvents;

  constructor(url: string, events: ConnectionEvents) {
    this.url = url;
    this.events = events;
    this.connect();
  }

  get isOpen(): boolean {
    return this.ws?.readyState === WebSocket.OPEN;
  }

  send(req: CommandRequest): boolean {
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) return false;
    this.ws.send(JSON.stringify(req));
    return true;
  }

  private connect(): void {
    this.events.onState("connecting");
    const ws = new WebSocket(this.url);
    this.ws = ws;
    ws.onopen = () => {
      this.retryMs = 500;
      this.events.onState("open");
    };
    ws.onmessage = (ev: MessageEvent<string>) => {
      try {
        this.events.onMessage(JSON.parse(ev.data) as ServerMsg);
      } catch (e) {
        console.warn("bad message", e);
      }
    };
    ws.onclose = () => {
      this.events.onState("closed");
      window.setTimeout(() => this.connect(), this.retryMs);
      this.retryMs = Math.min(this.retryMs * 2, 5000);
    };
  }
}
