import { Section, Segmented, Slider, Toggle } from "../components/controls";
import { hello, send, status } from "../connection";
import type { GaitEngine, WalkingConfig } from "../protocol";
import { AdvancedSettings } from "./AdvancedSettings";

const ENGINES: { engine: GaitEngine; label: string }[] = [
  { engine: "original", label: "Original" },
  { engine: "phase", label: "Phase based" },
  { engine: "phoenix", label: "Phoenix style" },
];

const mm = (meters: number) => `${Math.round(meters * 1000)} mm`;
const fixed = (digits: number) => (value: number) => value.toFixed(digits);

function setWalking(change: Partial<WalkingConfig>) {
  send({ type: "walking_config", ...change });
}

export function SettingsPage() {
  const info = hello.value;
  const current = status.value;
  if (!info || !current) return <div class="page"><p class="hint">Waiting for Hopper…</p></div>;

  const { limits } = info;
  const { control } = current;
  const walking = control.walking;
  const engine = info.gaits.find((gait) => gait.id === walking.gait)?.engine;

  return (
    <div class="page settings">
      <Section title="Gait">
        <select class="gait-select" value={walking.gait} onChange={(event) => setWalking({ gait: event.currentTarget.value })}>
          {ENGINES.map(({ engine, label }) => (
            <optgroup label={label}>
              {info.gaits
                .filter((gait) => gait.engine === engine)
                .map((gait) => (
                  <option value={gait.id}>{gait.name}</option>
                ))}
            </optgroup>
          ))}
        </select>
        <div class="row">
          <span>Speed preset</span>
          <Segmented
            options={[
              { value: "regular", label: "Regular" },
              { value: "fast", label: "Fast" },
            ]}
            value={control.fast_walking ? "fast" : "regular"}
            onChange={(value) => send({ type: "speed_mode", fast: value === "fast" })}
          />
        </div>
      </Section>

      <Section title="Steps">
        <Slider label="Stride" hint="max step distance" value={walking.max_step_distance_m} range={limits.max_step_distance_m} format={mm}
          onCommit={(value) => setWalking({ max_step_distance_m: value })} />
        <Slider label="Step time" hint={engine === "original" ? "one step" : "one leg swing"} value={walking.step_time_ms} range={limits.step_time_ms}
          format={(value) => `${value} ms`} onCommit={(value) => setWalking({ step_time_ms: value })} />
        <Slider label="Step height" value={walking.step_height_m} range={limits.step_height_m} format={mm}
          onCommit={(value) => setWalking({ step_height_m: value })} />
        <Slider label="Turn rate" value={walking.max_yaw_rate_deg} range={limits.max_yaw_rate_deg} format={(value) => `${value}°`}
          onCommit={(value) => setWalking({ max_yaw_rate_deg: value })} />
        <Toggle label="Aggressive leg lift" checked={walking.aggressive_leg_lift} onChange={(value) => setWalking({ aggressive_leg_lift: value })} />
      </Section>

      <Section title="Balance" note={engine === "original" ? "Balance applies to the phase based and Phoenix style gaits." : undefined}>
        <Toggle label="Balance" hint="shift the body over the grounded feet" checked={walking.balance} onChange={(value) => setWalking({ balance: value })} />
        <Slider label="Strength" value={walking.balance_strength} range={limits.balance_strength} format={(value) => `${Math.round(value * 100)}%`}
          disabled={!walking.balance} onCommit={(value) => setWalking({ balance_strength: value })} />
      </Section>

      <Section title="Phase gait shape" note={engine !== "phase" ? "Only used by the phase based gaits, applied when the robot starts walking." : "Applied when the robot starts walking."}>
        <Slider label="Swing scale" hint="share of the cycle in the air" value={walking.swing_scale} range={limits.swing_scale} format={fixed(2)}
          onCommit={(value) => setWalking({ swing_scale: value })} />
        <Slider label="Vertical lift" hint="straight up and down part of a swing" value={walking.vertical_lift} range={limits.vertical_lift} format={fixed(2)}
          onCommit={(value) => setWalking({ vertical_lift: value })} />
      </Section>

      <Section title="Body">
        <Slider label="Body height" value={control.height_offset_m} range={limits.height_offset_m} format={mm}
          onCommit={(meters) => send({ type: "height_offset", meters })} />
      </Section>

      <Section title="Servos" note="Applies to all 18 servos right away.">
        <Slider label="Compliance slope" hint="higher is softer" value={control.compliance_slope} range={limits.compliance_slope} format={String}
          onCommit={(value) => send({ type: "compliance_slope", value })} />
        <Slider label="Motor speed" value={control.motor_speed} range={limits.motor_speed} format={String}
          onCommit={(value) => send({ type: "motor_speed", value })} />
      </Section>

      <AdvancedSettings walking={walking} info={info} />

      <button
        type="button"
        class="reset"
        onClick={() => {
          if (confirm("Reset gait, walking, body and servo settings to their defaults?")) send({ type: "reset_settings" });
        }}
      >
        Reset to defaults
      </button>
    </div>
  );
}
