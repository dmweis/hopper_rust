import type { ComponentChildren } from "preact";
import { useEffect, useRef, useState } from "preact/hooks";
import type { Range } from "../protocol";

export function Section({ title, children, note }: { title: string; children: ComponentChildren; note?: string }) {
  return (
    <section class="card">
      <h2>{title}</h2>
      {note && <p class="note">{note}</p>}
      {children}
    </section>
  );
}

interface SliderProps {
  label: string;
  value: number;
  range: Range;
  format: (value: number) => string;
  onCommit: (value: number) => void;
  hint?: string;
  disabled?: boolean;
}

/** Sends on release. Shows the dragged value until the robot reports the new one. */
export function Slider({ label, value, range, format, onCommit, hint, disabled }: SliderProps) {
  const [draft, setDraft] = useState<number | null>(null);
  const clearTimer = useRef<number | undefined>(undefined);
  useEffect(() => () => window.clearTimeout(clearTimer.current), []);
  const shown = draft ?? value;

  return (
    <label class={`row slider ${disabled ? "disabled" : ""}`}>
      <div class="row-head">
        <span>
          {label}
          {hint && <small>{hint}</small>}
        </span>
        <span class="value">{format(shown)}</span>
      </div>
      <input
        type="range"
        min={range.min}
        max={range.max}
        step={range.step}
        value={shown}
        disabled={disabled}
        onInput={(event) => {
          window.clearTimeout(clearTimer.current);
          setDraft(Number(event.currentTarget.value));
        }}
        onChange={(event) => {
          onCommit(Number(event.currentTarget.value));
          clearTimer.current = window.setTimeout(() => setDraft(null), 1000);
        }}
      />
    </label>
  );
}

export function Toggle({ label, checked, onChange, hint }: { label: string; checked: boolean; onChange: (value: boolean) => void; hint?: string }) {
  return (
    <label class="row toggle">
      <span>
        {label}
        {hint && <small>{hint}</small>}
      </span>
      <input type="checkbox" role="switch" checked={checked} onChange={(event) => onChange(event.currentTarget.checked)} />
    </label>
  );
}

export function Segmented<T extends string>({
  options,
  value,
  onChange,
}: {
  options: { value: T; label: string }[];
  value: T | null;
  onChange: (value: T) => void;
}) {
  return (
    <div class="segmented" role="radiogroup">
      {options.map((option) => (
        <button
          type="button"
          role="radio"
          aria-checked={option.value === value}
          class={option.value === value ? "active" : ""}
          onClick={() => onChange(option.value)}
        >
          {option.label}
        </button>
      ))}
    </div>
  );
}
