import { Joystick } from "../components/Joystick";
import { Segmented, Slider } from "../components/controls";
import { connectionState, hello, send, status } from "../connection";
import { driveMode, setDriveMode, setStick } from "../drive";
import { BodyButtons } from "./BodyButtons";

export function DrivePage() {
  const connected = connectionState.value === "connected";
  const mode = driveMode.value;
  const control = status.value?.control;
  const limits = hello.value?.limits;
  const standing = status.value?.motion.body_state === "standing";

  return (
    <div class="page drive">
      <div class="drive-options">
        <Segmented
          options={[
            { value: "walk", label: "Walk" },
            { value: "pose", label: "Pose" },
          ]}
          value={mode}
          onChange={setDriveMode}
        />
        <Segmented
          options={[
            { value: "regular", label: "Regular" },
            { value: "fast", label: "Fast" },
          ]}
          value={control ? (control.fast_walking ? "fast" : "regular") : null}
          onChange={(value) => send({ type: "speed_mode", fast: value === "fast" })}
        />
      </div>

      <BodyButtons />

      {connected && !standing && <p class="hint">Hopper only walks and poses while standing.</p>}

      <div class="sticks">
        <Joystick label={mode === "walk" ? "Move" : "Shift"} onChange={(value) => setStick("left", value)} disabled={!connected} />
        <Joystick
          label={mode === "walk" ? "Turn" : "Tilt"}
          lockX={mode === "walk"}
          onChange={(value) => setStick("right", value)}
          disabled={!connected}
        />
      </div>

      {mode === "pose" && control && limits && (
        <Slider
          label="Body height"
          value={control.height_offset_m}
          range={limits.height_offset_m}
          format={(value) => `${Math.round(value * 1000)} mm`}
          onCommit={(meters) => send({ type: "height_offset", meters })}
        />
      )}

      <p class="keys-hint">Keyboard: WASD or arrows to walk, Q/E to turn, Space to stop</p>
    </div>
  );
}
