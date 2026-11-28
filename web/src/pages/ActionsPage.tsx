import { useState } from "preact/hooks";
import { Section, Toggle } from "../components/controls";
import { hello, send, status } from "../connection";
import { BodyButtons } from "./BodyButtons";

const label = (name: string) => name.replace(/_/g, " ");

/** High fives need the LiDAR, the robot turns it on with them */
export function SensorToggles({ lidar, highFives }: { lidar: boolean; highFives: boolean }) {
  return (
    <>
      <Toggle label="LiDAR" hint="Turning it off also stops high fives" checked={lidar} onChange={(active) => send({ type: "set_lidar", active })} />
      <Toggle label="High fives" hint="Turns the LiDAR on" checked={highFives} onChange={(active) => send({ type: "set_high_fives", active })} />
    </>
  );
}

export function ActionsPage() {
  const info = hello.value;
  const [animation, setAnimation] = useState("");
  const [text, setText] = useState("");
  if (!info) return <div class="page"><p class="hint">Waiting for Hopper…</p></div>;
  const lidar = status.value?.lidar_active;
  const highFives = status.value?.high_fives_active;
  const faceTracking = status.value?.face_tracking_active;
  const wakeWordListening = status.value?.wake_word_listening;

  return (
    <div class="page actions">
      {wakeWordListening != null && (
        <Section title="Wake word">
          <button type="button" onClick={() => send({ type: "set_wake_word_listening", listening: !wakeWordListening })}>
            {wakeWordListening ? "Pause listening" : "Resume listening"}
          </button>
        </Section>
      )}

      <Section title="Body">
        <BodyButtons />
      </Section>

      <Section title="Moves" note="Moves only run while standing and can't be stopped once started.">
        <div class="grid">
          {info.dances.map((dance) => (
            <button type="button" onClick={() => send({ type: "dance", dance: dance.id })}>
              {dance.name}
            </button>
          ))}
        </div>
      </Section>

      <Section title="Face">
        <div class="swatches">
          {info.face_colors.map((color) => (
            <button type="button" class={`swatch swatch-${color}`} aria-label={color} title={color} onClick={() => send({ type: "face_color", color })} />
          ))}
        </div>
        <div class="row">
          <select aria-label="Face animation" value={animation} onChange={(event) => setAnimation(event.currentTarget.value)}>
            <option value="" disabled>Choose animation</option>
            {info.face_animations.map((name) => (
              <option value={name}>{label(name)}</option>
            ))}
          </select>
          <button type="button" disabled={!animation} onClick={() => send({ type: "face_animation", animation })}>
            Show
          </button>
        </div>
        <div class="grid">
          <button type="button" onClick={() => send({ type: "face_random" })}>
            Random
          </button>
          <button type="button" onClick={() => {
            if (send({ type: "face_default" })) setAnimation("");
          }}>
            Reset to default
          </button>
        </div>
      </Section>

      <Section title="Sounds">
        <div class="grid">
          <button type="button" onClick={() => send({ type: "random_astromech" })}>Beeps</button>
          <button type="button" onClick={() => send({ type: "random_sound" })}>Random sound</button>
        </div>
        <form
          class="row say"
          onSubmit={(event) => {
            event.preventDefault();
            if (text.trim() && send({ type: "say", text })) setText("");
          }}
        >
          <input type="text" placeholder="Say something" value={text} onInput={(event) => setText(event.currentTarget.value)} enterKeyHint="send" />
          <button type="submit">Say</button>
        </form>
      </Section>

      {(lidar != null || faceTracking != null) && (
        <Section title="Sensors">
          {lidar != null && <SensorToggles lidar={lidar} highFives={highFives ?? false} />}
          {faceTracking != null && (
            <Toggle
              label="Face tracking"
              hint="Looks around at faces with the camera"
              checked={faceTracking}
              onChange={(active) => send({ type: "set_face_tracking", active })}
            />
          )}
        </Section>
      )}
    </div>
  );
}
