import { connectionState, hello, status } from "../connection";
import { driving } from "../drive";

const BODY_STATE = { standing: "Standing", grounded: "Sitting", folded: "Folded" };
const DRIVER = { idle: "Idle", web: "Web driving", gamepad: "Gamepad driving", navigation: "Map navigation" };

export function StatusBar() {
  const state = connectionState.value;
  const current = status.value;
  const gait = hello.value?.gaits.find((g) => g.id === current?.control.walking.gait);

  if (state !== "connected" || !current) {
    return (
      <header class="status-bar">
        <span class={`dot ${state}`} />
        <strong>{state === "connecting" ? "Connecting to Hopper…" : "Disconnected, retrying…"}</strong>
      </header>
    );
  }

  const { control, motion } = current;
  const driver = driving.value ? "web" : control.driver;
  return (
    <header class="status-bar">
      <span class="dot connected" />
      <span class="chip strong">{BODY_STATE[motion.body_state]}</span>
      <span class="chip">{gait?.name ?? control.walking.gait}</span>
      <span class="chip">{control.fast_walking ? "Fast" : "Regular"}</span>
      <span class={`chip driver-${driver}`}>{DRIVER[driver]}</span>
      {motion.voltage != null && <span class="chip">{motion.voltage.toFixed(1)} V</span>}
      {motion.loop_rate_hz != null && <span class="chip dim">{Math.round(motion.loop_rate_hz)} Hz</span>}
    </header>
  );
}
