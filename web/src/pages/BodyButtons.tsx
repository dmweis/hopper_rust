import { send, status } from "../connection";
import type { BodyState } from "../protocol";

const BUTTONS: { state: BodyState; label: string }[] = [
  { state: "standing", label: "Stand" },
  { state: "grounded", label: "Sit" },
  { state: "folded", label: "Fold" },
];

export function BodyButtons() {
  const current = status.value?.motion.body_state;
  return (
    <div class="button-row">
      {BUTTONS.map(({ state, label }) => (
        <button type="button" class={`big ${current === state ? "active" : ""}`} onClick={() => send({ type: "body_state", state })}>
          {label}
        </button>
      ))}
    </div>
  );
}
