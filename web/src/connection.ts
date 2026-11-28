import { signal } from "@preact/signals";
import type { ClientMessage, Hello, MappingError, MappingPose, MapSummary, ServerMessage, Status } from "./protocol";

export type ConnectionState = "connecting" | "connected" | "disconnected";

export const connectionState = signal<ConnectionState>("connecting");
export const hello = signal<Hello | null>(null);
export const status = signal<Status | null>(null);
export const lastError = signal<string | null>(null);

// Mapping service
export const mappingPose = signal<MappingPose | null>(null);
export const mappingMaps = signal<MapSummary[] | null>(null);
/** Points of the last map fetched, x0, y0, x1, y1, ... */
export const mappingMap = signal<Extract<ServerMessage, { type: "mapping_map" }> | null>(null);
/** Latest result for each kind of mapping request, null error means it worked */
export const mappingReply = signal<{ op: string; error: MappingError | null; at: number } | null>(null);

/** Server sends a status at least once a second, treat silence as a dead link */
const STATUS_TIMEOUT_MS = 3000;

let socket: WebSocket | null = null;
let retryDelay = 500;
let watchdog: number | undefined;
const listeners = new Set<(state: ConnectionState) => void>();

export function onConnectionChange(listener: (state: ConnectionState) => void) {
  listeners.add(listener);
  return () => listeners.delete(listener);
}

function setState(state: ConnectionState) {
  if (connectionState.value !== state) {
    connectionState.value = state;
    listeners.forEach((listener) => listener(state));
  }
}

function resetWatchdog() {
  window.clearTimeout(watchdog);
  watchdog = window.setTimeout(() => {
    // half open connection, e.g. after the phone slept. Start over.
    socket?.close();
  }, STATUS_TIMEOUT_MS);
}

export function connect() {
  const protocol = location.protocol === "https:" ? "wss:" : "ws:";
  const ws = new WebSocket(`${protocol}//${location.host}/ws`);
  socket = ws;
  setState("connecting");

  ws.onopen = () => {
    retryDelay = 500;
    resetWatchdog();
  };
  ws.onmessage = (event) => {
    resetWatchdog();
    const message = JSON.parse(event.data) as ServerMessage;
    switch (message.type) {
      case "hello":
        hello.value = message;
        setState("connected");
        break;
      case "status":
        status.value = message;
        break;
      case "error":
        console.warn("Hopper:", message.message);
        lastError.value = message.message;
        break;
      case "mapping_pose":
        mappingPose.value = message.pose;
        break;
      case "mapping_maps":
        mappingMaps.value = message.maps;
        break;
      case "mapping_map":
        if ((message.request_id ?? 0) >= (mappingMap.value?.request_id ?? 0)) mappingMap.value = message;
        break;
      case "mapping_reply":
        mappingReply.value = { op: message.op, error: message.error, at: Date.now() };
        break;
    }
  };
  ws.onclose = () => {
    if (socket !== ws) return;
    socket = null;
    window.clearTimeout(watchdog);
    setState("disconnected");
    window.setTimeout(connect, retryDelay);
    retryDelay = Math.min(retryDelay * 2, 4000);
  };
}

/** Returns false if not connected */
export function send(message: ClientMessage): boolean {
  if (socket?.readyState !== WebSocket.OPEN) return false;
  socket.send(JSON.stringify(message));
  return true;
}
