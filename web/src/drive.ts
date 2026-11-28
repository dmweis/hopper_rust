// Turns joystick and keyboard input into drive and pose messages.
//
// While any input is held the current command is repeated every
// `drive_repeat_ms`. The robot stops by itself if the repeats stop arriving
// (dead man's switch on the robot), so this only has to stop sending.

import { signal } from "@preact/signals";
import { hello, onConnectionChange, send } from "./connection";

export type DriveMode = "walk" | "pose";
/** x right, y up, -1 to 1 */
export interface Stick {
  x: number;
  y: number;
}

export const driveMode = signal<DriveMode>("walk");
/** True while this browser is sending drive or pose commands */
export const driving = signal(false);
/** Set by Space or Escape, ignores input until every stick and key is released */
export const stopLatched = signal(false);

const DEAD_ZONE = 0.08;
const ZERO: Stick = { x: 0, y: 0 };

const sticks: Record<"left" | "right", Stick> = { left: ZERO, right: ZERO };
const keys = new Set<string>();
let timer: number | undefined;

const clamp = (value: number) => Math.max(-1, Math.min(1, value));
const dead = (value: number) => (Math.abs(value) < DEAD_ZONE ? 0 : value);

function keyAxis(positive: string[], negative: string[]) {
  const down = (names: string[]) => names.some((name) => keys.has(name));
  return (down(positive) ? 1 : 0) - (down(negative) ? 1 : 0);
}

/** Current command, or null when nothing is held */
function currentCommand() {
  const forward = clamp(dead(sticks.left.y) + keyAxis(["w", "arrowup"], ["s", "arrowdown"]));
  const left = clamp(dead(-sticks.left.x) + keyAxis(["a"], ["d"]));
  const turn = clamp(dead(-sticks.right.x) + keyAxis(["q", "arrowleft"], ["e", "arrowright"]));
  const tilt = dead(sticks.right.y);

  if (driveMode.value === "walk") {
    if (!forward && !left && !turn) return null;
    return { type: "drive" as const, x: forward, y: left, yaw: turn };
  }
  // right stick tilts the body, Q/E twist it
  const roll = dead(sticks.right.x);
  const twist = keyAxis(["e", "arrowright"], ["q", "arrowleft"]);
  if (!forward && !left && !roll && !tilt && !twist) return null;
  return { type: "pose" as const, x: forward, y: left, z: 0, roll, pitch: tilt, yaw: twist };
}

function anythingHeld() {
  return keys.size > 0 || [sticks.left, sticks.right].some((s) => s.x !== 0 || s.y !== 0);
}

function stopSending() {
  window.clearInterval(timer);
  timer = undefined;
  if (driving.value) {
    send({ type: "stop" });
    driving.value = false;
  }
}

function tick() {
  if (stopLatched.value) {
    if (!anythingHeld()) stopLatched.value = false;
    return;
  }
  const command = currentCommand();
  if (!command) {
    stopSending();
    return;
  }
  if (send(command)) driving.value = true;
  if (timer === undefined) {
    timer = window.setInterval(tick, hello.value?.drive_repeat_ms ?? 80);
  }
}

export function setStick(which: "left" | "right", value: Stick) {
  sticks[which] = value;
  tick();
}

/** Space or Escape: stop now and ignore input until everything is released */
function emergencyStop() {
  stopLatched.value = anythingHeld();
  window.clearInterval(timer);
  timer = undefined;
  driving.value = false;
  send({ type: "stop" });
}

export function setDriveMode(mode: DriveMode) {
  if (mode === driveMode.value) return;
  stopSending();
  driveMode.value = mode;
}

const DRIVE_KEYS = new Set(["w", "a", "s", "d", "q", "e", "arrowup", "arrowdown", "arrowleft", "arrowright"]);

function isTyping(target: EventTarget | null) {
  return target instanceof HTMLElement && (target.isContentEditable || ["INPUT", "TEXTAREA", "SELECT"].includes(target.tagName));
}

/** Keyboard driving, page visibility and connection handling. Call once. */
export function installDriveHandlers() {
  window.addEventListener("keydown", (event) => {
    if (event.defaultPrevented || isTyping(event.target) || event.metaKey || event.ctrlKey || event.altKey) return;
    const key = event.key.toLowerCase();
    if (key === " " || key === "escape") {
      event.preventDefault();
      emergencyStop();
      return;
    }
    if (!DRIVE_KEYS.has(key)) return;
    event.preventDefault();
    if (keys.has(key)) return;
    keys.add(key);
    tick();
  });
  window.addEventListener("keyup", (event) => {
    const key = event.key.toLowerCase();
    if (keys.delete(key)) tick();
  });

  const releaseEverything = () => {
    keys.clear();
    sticks.left = ZERO;
    sticks.right = ZERO;
    stopLatched.value = false;
    stopSending();
  };
  // keyup never arrives after the window loses focus
  window.addEventListener("blur", releaseEverything);
  // phone locked, app switched or tab hidden
  document.addEventListener("visibilitychange", () => {
    if (document.visibilityState === "hidden") releaseEverything();
  });
  window.addEventListener("pagehide", releaseEverything);

  onConnectionChange((state) => {
    if (state !== "connected") {
      // the robot already stopped on its own, resume when input changes
      window.clearInterval(timer);
      timer = undefined;
      driving.value = false;
    }
  });
}
