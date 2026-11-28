import { signal } from "@preact/signals";
import { useEffect, useState } from "preact/hooks";
import { Slider, Toggle } from "../components/controls";
import { lastError, send } from "../connection";
import type { GaitId, Hello, LegNumbers, PhoenixGaitTable, WalkingConfig } from "../protocol";

// survives switching tabs
const advancedOpen = signal(false);

const mm = (meters: number) => `${Math.round(meters * 1000)} mm`;
const mmFine = (meters: number) => `${(meters * 1000).toFixed(1)} mm`;
const degrees = (value: number) => `${value}°`;
const fixed = (digits: number) => (value: number) => value.toFixed(digits);

function setWalking(change: Partial<WalkingConfig>) {
  send({ type: "walking_config", ...change });
}

/** Every setting added on top of the regular ones. Collapsed until opened. */
export function AdvancedSettings({ walking, info }: { walking: WalkingConfig; info: Hello }) {
  const { limits } = info;
  return (
    <details
      class="card advanced"
      open={advancedOpen.value}
      onToggle={(event) => (advancedOpen.value = event.currentTarget.open)}
    >
      <summary>
        <h2>Advanced</h2>
      </summary>
      <div class="advanced-body">
      <p class="note">
        Defaults are what Hopper was tuned with, Reset to defaults below puts them back. The robot clamps every value to
        its range.
      </p>

      <h3>Phase based balance</h3>
      <p class="note">Takes effect right away. Used while Balance is on.</p>
      <Slider label="Max balance shift" hint="more brings feet closer to the reach limit" value={walking.max_balance_shift_m}
        range={limits.max_balance_shift_m} format={mm} onCommit={(value) => setWalking({ max_balance_shift_m: value })} />
      <Slider label="Shift speed" value={walking.balance_shift_speed_mps} range={limits.balance_shift_speed_mps}
        format={(value) => `${Math.round(value * 1000)} mm/s`} onCommit={(value) => setWalking({ balance_shift_speed_mps: value })} />
      <Slider label="Look ahead" hint="share of the cycle balance plans for" value={walking.balance_lookahead}
        range={limits.balance_lookahead} format={(value) => `${Math.round(value * 100)}%`}
        onCommit={(value) => setWalking({ balance_lookahead: value })} />
      <Slider label="Max look ahead" hint="never more than 0.9 of a swing" value={walking.max_balance_lookahead_s}
        range={limits.max_balance_lookahead_s} format={(value) => `${Math.round(value * 1000)} ms`}
        onCommit={(value) => setWalking({ max_balance_lookahead_s: value })} />
      <Slider label="Shift penalty" hint="preference for not shifting" value={walking.balance_shift_penalty}
        range={limits.balance_shift_penalty} format={fixed(2)} onCommit={(value) => setWalking({ balance_shift_penalty: value })} />

      <h3>Phase based walking</h3>
      <p class="note">Slowing down takes effect right away, lift boost when the robot starts walking.</p>
      <Slider label="Slow down" hint="half stride per cycle" value={walking.direction_deceleration_m}
        range={limits.direction_deceleration_m} format={mm} onCommit={(value) => setWalking({ direction_deceleration_m: value })} />
      <Slider label="Turn slow down" hint="per cycle" value={walking.rotation_deceleration_deg}
        range={limits.rotation_deceleration_deg} format={degrees} onCommit={(value) => setWalking({ rotation_deceleration_deg: value })} />
      <Slider label="Lift boost" hint="how soon a foot reaches full height, aggressive lift is at least 2" value={walking.lift_boost}
        range={limits.lift_boost} format={(value) => `${value.toFixed(1)}×`} onCommit={(value) => setWalking({ lift_boost: value })} />

      <h3>Phoenix style</h3>
      <p class="note">Balance center takes effect right away, home limits when the robot starts walking.</p>
      <Slider label="Balance center height" hint="Phoenix uses 150 mm, Hopper's body is about 100 mm up"
        value={walking.phoenix_balance_center_height_m} range={limits.phoenix_balance_center_height_m} format={mm}
        onCommit={(value) => setWalking({ phoenix_balance_center_height_m: value })} />
      <Slider label="Home position limit" hint="when a leg counts as home and walking can stop" value={walking.phoenix_home_position_limit_m}
        range={limits.phoenix_home_position_limit_m} format={mmFine} onCommit={(value) => setWalking({ phoenix_home_position_limit_m: value })} />
      <Slider label="Home rotation limit" value={walking.phoenix_home_rotation_limit_deg} range={limits.phoenix_home_rotation_limit_deg}
        format={degrees} onCommit={(value) => setWalking({ phoenix_home_rotation_limit_deg: value })} />
      <Toggle label="Balance delay" hint="100 ms extra per gait step while balance is on, like Phoenix" checked={walking.phoenix_balance_delay}
        onChange={(value) => setWalking({ phoenix_balance_delay: value })} />

      <h3>Phoenix gait tables</h3>
      <GaitTableEditor walking={walking} info={info} />

      <h3>Body</h3>
      <p class="note">Pose speeds take effect right away, step height on the next stand up or sit down.</p>
      <Slider label="Stand up step height" hint="standing up and sitting down" value={walking.non_walk_step_height_m}
        range={limits.non_walk_step_height_m} format={mm} onCommit={(value) => setWalking({ non_walk_step_height_m: value })} />
      <Slider label="Pose move speed" hint="per 20 ms tick" value={walking.body_translation_step_m}
        range={limits.body_translation_step_m} format={mmFine} onCommit={(value) => setWalking({ body_translation_step_m: value })} />
      <Slider label="Pose turn speed" hint="per 20 ms tick" value={walking.body_rotation_step_deg}
        range={limits.body_rotation_step_deg} format={degrees} onCommit={(value) => setWalking({ body_rotation_step_deg: value })} />
      </div>
    </details>
  );
}

type TableField = Exclude<keyof PhoenixGaitTable, "leg_numbers" | "nominal_speed_ms">;

const FIELDS: { field: TableField; label: string; hint: string }[] = [
  { field: "steps_in_gait", label: "Steps in gait", hint: "StepsInGait" },
  { field: "nr_lifted_positions", label: "Lifted positions", hint: "NrLiftedPos: 1, 2, 3 or 5" },
  { field: "front_down_position", label: "Front down position", hint: "FrontDownPos" },
  { field: "lift_div_factor", label: "Lift div factor", hint: "LiftDivFactor" },
  { field: "tl_div_factor", label: "Travel div factor", hint: "TLDivFactor, steps pushing the body" },
  { field: "half_lift_height", label: "Half lift height", hint: "HalfLiftHeigth" },
];

// laid out like the robot seen from above, front at the top
const LEGS: [keyof LegNumbers, string][] = [
  ["left_front", "Left front"],
  ["right_front", "Right front"],
  ["left_middle", "Left middle"],
  ["right_middle", "Right middle"],
  ["left_rear", "Left rear"],
  ["right_rear", "Right rear"],
];

const sameTable = (a: PhoenixGaitTable | undefined, b: PhoenixGaitTable | undefined) =>
  !!a && !!b && JSON.stringify({ ...a, nominal_speed_ms: 0 }) === JSON.stringify({ ...b, nominal_speed_ms: 0 });

function GaitTableEditor({ walking, info }: { walking: WalkingConfig; info: Hello }) {
  const phoenixGaits = info.gaits.filter((gait) => gait.engine === "phoenix");
  const [selected, setSelected] = useState<GaitId>(
    phoenixGaits.some((gait) => gait.id === walking.gait) ? walking.gait : phoenixGaits[0]?.id,
  );
  const [draft, setDraft] = useState<PhoenixGaitTable | null>(null);
  // last table sent, until the robot reports it
  const [pending, setPending] = useState<PhoenixGaitTable | null>(null);

  const current = walking.phoenix_gait_tables[selected];
  const original = info.phoenix_default_tables[selected];
  const shown = draft ?? current;

  // the robot took the table
  useEffect(() => {
    if (pending && sameTable(pending, current)) {
      setPending(null);
      if (sameTable(draft ?? undefined, current)) setDraft(null);
    }
  }, [pending, draft, current]);

  if (!shown || !original) return <p class="note">Hopper didn't send its gait tables.</p>;

  const edit = (change: Partial<PhoenixGaitTable>) => {
    setDraft({ ...shown, ...change });
    setPending(null);
  };
  const sendTable = (table: PhoenixGaitTable) => {
    lastError.value = null;
    setPending(table);
    setWalking({ phoenix_gait_tables: { [selected]: table } });
  };
  const select = (gait: GaitId) => {
    setSelected(gait);
    setDraft(null);
    setPending(null);
  };
  const rejected = pending && lastError.value?.startsWith("Rejected") ? lastError.value : null;

  return (
    <div class="table-editor">
      <p class="note">
        Used the next time the robot starts walking. The robot checks edited tables in simulation and rejects ones that
        don't walk properly.
      </p>
      <select class="gait-select" value={selected} onChange={(event) => select(event.currentTarget.value)}>
        {phoenixGaits.map((gait) => (
          <option value={gait.id}>
            {gait.name}
            {sameTable(walking.phoenix_gait_tables[gait.id], info.phoenix_default_tables[gait.id]) ? "" : " (edited)"}
          </option>
        ))}
      </select>

      <div class="table-fields">
        {FIELDS.map(({ field, label, hint }) => (
          <NumberField label={label} hint={hint} value={shown[field]} changed={shown[field] !== original[field]}
            onChange={(value) => edit({ [field]: value })} />
        ))}
      </div>

      <div class="row-head">
        <span>Leg numbers</span>
        <small class="note">GaitLegNr: step each leg lifts at, 1 to {shown.steps_in_gait}</small>
      </div>
      <div class="table-legs">
        {LEGS.map(([leg, label]) => (
          <NumberField label={label} value={shown.leg_numbers[leg]} changed={shown.leg_numbers[leg] !== original.leg_numbers[leg]}
            onChange={(value) => edit({ leg_numbers: { ...shown.leg_numbers, [leg]: value } })} />
        ))}
      </div>

      {rejected && <p class="error">{rejected}</p>}

      <div class="table-actions">
        <button type="button" class="primary" disabled={!draft} onClick={() => draft && sendTable(draft)}>
          Apply
        </button>
        <button type="button" disabled={!draft} onClick={() => select(selected)}>
          Discard
        </button>
        <button type="button" disabled={sameTable(current, original) && !draft} onClick={() => {
          setDraft(null);
          sendTable(original);
        }}>
          Reset to Phoenix defaults
        </button>
      </div>
    </div>
  );
}

function NumberField({ label, hint, value, changed, onChange }: {
  label: string;
  hint?: string;
  value: number;
  changed: boolean;
  onChange: (value: number) => void;
}) {
  return (
    <label class={`number-field ${changed ? "changed" : ""}`}>
      <span>
        {label}
        {hint && <small>{hint}</small>}
      </span>
      <input
        type="number"
        inputMode="numeric"
        step={1}
        value={value}
        onInput={(event) => {
          const parsed = Number.parseInt(event.currentTarget.value, 10);
          if (Number.isFinite(parsed)) onChange(parsed);
        }}
      />
    </label>
  );
}
