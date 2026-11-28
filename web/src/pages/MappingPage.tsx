import { useEffect, useRef, useState } from "preact/hooks";
import { MapNavigation } from "../components/MapNavigation";
import { Section, Toggle } from "../components/controls";
import { connectionState, hello, mappingMap, mappingMaps, mappingPose, mappingReply, send, status } from "../connection";
import type { MappingCommand, MappingStatus, TrackingState } from "../protocol";
import { SensorToggles } from "./ActionsPage";
import { Recordings } from "./Recordings";

const MODE = { idle: "Idle", mapping: "Mapping", localization: "Localizing" };
const TRACKING: Record<TrackingState, string> = {
  idle: "Not tracking",
  waiting_for_scans: "Waiting for scans",
  acquiring: "Finding position",
  tracking: "Tracking",
  lost: "Lost",
};
const MAP_ID = /^[a-z0-9][a-z0-9_-]{0,63}$/;
/** While mapping, fetch the growing map at most this often */
const MAP_REFRESH_MS = 3000;
/** Give up waiting for a reply after this long, the robot times out its query sooner */
const PENDING_TIMEOUT_MS = 20000;
/** Map errors that only mean there's nothing to draw yet */
const QUIET_MAP_ERRORS = ["map_uninitialized", "invalid_mode"];

interface Confirm {
  message: string;
  action: string;
  onConfirm: () => void;
}

function ConfirmDialog({ confirm, onClose }: { confirm: Confirm; onClose: () => void }) {
  return (
    <div class="dialog-backdrop" onClick={onClose}>
      <div class="dialog card" role="alertdialog" aria-modal="true" onClick={(event) => event.stopPropagation()}>
        <p>{confirm.message}</p>
        <div class="dialog-actions">
          <button type="button" onClick={onClose}>
            Cancel
          </button>
          <button
            type="button"
            class="danger"
            onClick={() => {
              onClose();
              confirm.onConfirm();
            }}
          >
            {confirm.action}
          </button>
        </div>
      </div>
    </div>
  );
}

const age = (ms: number | null) => (ms == null ? "never" : ms < 1000 ? `${ms} ms` : `${(ms / 1000).toFixed(1)} s`);

let mapRequestId = 0;

/** Which map to draw: the one being built or tracked against, or the selected one while idle */
function useMapPoints(current: MappingStatus | null, preview: string) {
  const want: string | null | undefined =
    current?.mode === "mapping" ? null : current?.mode === "localization" ? current.map_id ?? undefined : preview || undefined;
  const key = current ? `${current.service_instance_id}/${current.tracker_generation}/${want}` : "";
  const fetched = useRef({ key: "", points: -1, at: 0, requestId: 0 });
  const connected = connectionState.value === "connected";

  useEffect(() => {
    if (!connected || !current || want === undefined) return;
    const last = fetched.current;
    const now = Date.now();
    const grown = current.mode === "mapping" && current.map_points !== last.points && now - last.at >= MAP_REFRESH_MS;
    if (key === last.key && !grown) return;
    const request_id = ++mapRequestId;
    if (send({ type: "mapping_get_map", map_id: want ?? undefined, request_id })) {
      fetched.current = { key, points: current.map_points, at: now, requestId: request_id };
    }
  });

  const map = mappingMap.value;
  const mapCurrent = fetched.current.key === key && map?.request_id === fetched.current.requestId;
  const points = want !== undefined && map?.map_id === want ? map.points : [];
  return { points, mapCurrent };
}

export function MappingPage() {
  const info = hello.value;
  const robot = status.value;
  const mapping = robot?.mapping;
  const online = mapping?.online ?? false;
  const current = mapping?.status ?? null;
  const maps = mappingMaps.value;

  const [selected, setSelected] = useState("");
  const [saveName, setSaveName] = useState("");
  const [autoPose, setAutoPose] = useState(true);
  const [pose, setPose] = useState({ x: "0", y: "0", yaw: "0" });
  const [confirm, setConfirm] = useState<Confirm | null>(null);
  const [pending, setPending] = useState<{ op: string; since: number } | null>(null);
  const [error, setError] = useState<string | null>(null);
  const handledReply = useRef(mappingReply.value?.at ?? 0);

  useEffect(() => {
    if (online) send({ type: "mapping_list_maps" });
  }, [online]);

  useEffect(() => {
    if (!maps) return;
    if (!maps.some((map) => map.map_id === selected)) setSelected(current?.map_id ?? maps[0]?.map_id ?? "");
  }, [maps]);

  const reply = mappingReply.value;
  useEffect(() => {
    if (!reply || reply.at <= handledReply.current) return;
    handledReply.current = reply.at;
    if (pending?.op === reply.op) setPending(null);
    if (!reply.error) {
      if (reply.op !== "get_map" && reply.op !== "list_maps") setError(null);
      if (reply.op === "save_map") setSaveName("");
    } else if (!(reply.op === "get_map" && QUIET_MAP_ERRORS.includes(reply.error.code))) {
      setError(reply.error.message || reply.error.code);
    }
  }, [reply]);

  useEffect(() => {
    if (!pending) return;
    const timer = window.setTimeout(() => {
      setPending(null);
      setError("No answer from the mapping service");
    }, PENDING_TIMEOUT_MS);
    return () => window.clearTimeout(timer);
  }, [pending]);

  const { points, mapCurrent } = useMapPoints(current, selected);
  if (!info || !robot) return <div class="page"><p class="hint">Waiting for Hopper…</p></div>;
  if (!mapping) {
    return (
      <div class="page">
        <Section title="Mapping">
          <p class="note">The mapping client is turned off. Set mapping.enabled in Hopper's settings.</p>
        </Section>
      </div>
    );
  }

  const run = (command: MappingCommand) => {
    setError(null);
    if (send({ type: "mapping", command })) setPending({ op: command.op, since: Date.now() });
  };

  /** Asks first when the command would throw away an unsaved map */
  const runLeavingMap = (command: Extract<MappingCommand, { discard_unsaved?: boolean }>, message: string) => {
    if (current?.mode === "mapping" && current.unsaved_changes) {
      setConfirm({ message, action: "Discard", onConfirm: () => run({ ...command, discard_unsaved: true }) });
    } else {
      run(command);
    }
  };

  const localize = (mapId: string) => {
    let initial_pose;
    if (!autoPose) {
      const [x_m, y_m, yawDeg] = [pose.x, pose.y, pose.yaw].map(Number);
      if (![x_m, y_m, yawDeg].every(Number.isFinite)) {
        setError("Enter numbers for x, y and heading");
        return;
      }
      initial_pose = { x_m, y_m, yaw_rad: (yawDeg * Math.PI) / 180 };
    }
    runLeavingMap({ op: "localize", map_id: mapId, initial_pose }, "Discard the unsaved map and localize?");
  };

  const busy = pending != null || !online;
  const mode = current?.mode ?? "idle";
  const latestPose = mappingPose.value;
  const pose_ = current && mode !== "idle"
    && latestPose?.service_instance_id === current.service_instance_id
    && latestPose.tracker_generation === current.tracker_generation
    && latestPose.map_id === current.map_id
    ? latestPose : null;
  const lidarOff = robot.lidar_active === false;
  const saveValid = MAP_ID.test(saveName);

  return (
    <div class="page mapping">
      <Section title="Mapping service">
        <div class="chips">
          <span class={`chip ${online ? "ok" : "offline"}`}>{online ? "Online" : "Offline"}</span>
          {current && <span class="chip strong">{MODE[current.mode]}</span>}
          {current && current.mode !== "idle" && <span class={`chip tracking-${current.tracking}`}>{TRACKING[current.tracking]}</span>}
          {current?.map_id && <span class="chip">{current.map_id}</span>}
          {current && current.mode !== "idle" && <span class="chip dim">{current.map_points} points</span>}
          {current && current.mode !== "idle" && <span class="chip dim">scan {age(current.scan_age_ms)}</span>}
        </div>
        {!online && <p class="note">Start it on the robot with: sudo systemctl start hopper-lidar-mapping</p>}
        {online && mode !== "idle" && lidarOff && (
          <div class="row">
            <p class="hint">The LiDAR is off, so the service gets no scans.</p>
            <button type="button" onClick={() => send({ type: "set_lidar", active: true })}>
              Turn on
            </button>
          </div>
        )}
        {current?.map_at_capacity && <p class="hint">The map is full. Save it now, later scans add no points.</p>}
        {error && <p class="error">{error}</p>}
      </Section>

      <section class="card map-card">
        <MapNavigation points={points} mapCurrent={mapCurrent} pose={pose_} status={robot} mappingBusy={busy} />
        {pose_?.pose && (
          <p class="note pose-readout">
            x {pose_.pose.x_m.toFixed(2)} m · y {pose_.pose.y_m.toFixed(2)} m · heading {((pose_.pose.yaw_rad * 180) / Math.PI).toFixed(0)}°
            {current?.last_quality && ` · ${Math.round(current.last_quality.overlap * 100)}% overlap`}
          </p>
        )}
      </section>

      {mode === "mapping" && (
        <Section title="Save map" note={current?.unsaved_changes ? "Unsaved changes. Saving keeps mapping going." : "Saved. Mapping continues."}>
          <form
            class="row"
            onSubmit={(event) => {
              event.preventDefault();
              if (saveValid) run({ op: "save_map", map_id: saveName });
            }}
          >
            <input
              type="text"
              placeholder="Map name, e.g. living-room"
              value={saveName}
              autocapitalize="none"
              autocorrect="off"
              spellcheck={false}
              onInput={(event) => setSaveName(event.currentTarget.value.toLowerCase().replace(/\s+/g, "-"))}
            />
            <button type="submit" class="primary" disabled={busy || !saveValid}>
              Save
            </button>
          </form>
          {saveName && !saveValid && <p class="note">Use lowercase letters, digits, - and _. Start with a letter or digit.</p>}
        </Section>
      )}

      <Section title="Mode">
        <div class="grid">
          <button
            type="button"
            class={mode === "mapping" ? "active" : ""}
            disabled={busy}
            onClick={() => runLeavingMap({ op: "start_mapping" }, "Discard the unsaved map and start a new one?")}
          >
            {mode === "mapping" ? "Restart mapping" : "Start mapping"}
          </button>
          <button type="button" disabled={busy || mode === "idle"} onClick={() => runLeavingMap({ op: "idle" }, "Discard the unsaved map and stop?")}>
            Stop
          </button>
        </div>
        <div class="row">
          <select value={selected} disabled={!maps?.length} onChange={(event) => setSelected(event.currentTarget.value)} aria-label="Map">
            {!maps?.length && <option value="">No saved maps</option>}
            {maps?.map((map) => (
              <option value={map.map_id}>{map.map_id}</option>
            ))}
          </select>
          <button type="button" class={mode === "localization" && current?.map_id === selected ? "active" : ""} disabled={busy || !selected} onClick={() => localize(selected)}>
            {mode === "localization" && current?.map_id === selected ? "Relocalize" : "Localize"}
          </button>
        </div>
        <Toggle label="Find the position automatically" hint="Searches the whole map. Turn off to enter where Hopper is." checked={autoPose} onChange={setAutoPose} />
        {!autoPose && (
          <div class="pose-fields">
            {(
              [
                ["x", "x (m)"],
                ["y", "y (m)"],
                ["yaw", "Heading (°)"],
              ] as const
            ).map(([field, label]) => (
              <label class="number-field">
                {label}
                <input type="number" inputMode="decimal" step="any" value={pose[field]} onInput={(event) => setPose({ ...pose, [field]: event.currentTarget.value })} />
              </label>
            ))}
          </div>
        )}
      </Section>

      <Section title="Saved maps" note="Hopper localizes against the last map again after the mapping service restarts.">
        {maps?.length ? (
          <ul class="map-list">
            {maps.map((map) => {
              const inUse = mode === "localization" && current?.map_id === map.map_id;
              return (
                <li class={map.map_id === selected ? "selected" : ""}>
                  <button type="button" class="map-name" onClick={() => setSelected(map.map_id)}>
                    <span>{map.map_id}</span>
                    <small>
                      {map.point_count} points{inUse ? " · in use" : ""}
                    </small>
                  </button>
                  <button
                    type="button"
                    class="danger"
                    disabled={busy || inUse}
                    title={inUse ? "Stop localizing before deleting" : undefined}
                    onClick={() =>
                      setConfirm({
                        message: `Delete the map ${map.map_id}? This can't be undone.`,
                        action: "Delete",
                        onConfirm: () => run({ op: "delete_map", map_id: map.map_id }),
                      })
                    }
                  >
                    Delete
                  </button>
                </li>
              );
            })}
          </ul>
        ) : (
          <p class="note">{online ? "No saved maps yet. Start mapping, walk around, then save." : "Maps show up when the service is online."}</p>
        )}
      </Section>

      <Recordings current={current} online={online} confirm={(message, action, onConfirm) => setConfirm({ message, action, onConfirm })} />

      {robot.lidar_active != null && (
        <Section title="Sensors">
          <SensorToggles lidar={robot.lidar_active} highFives={robot.high_fives_active ?? false} />
        </Section>
      )}

      {confirm && <ConfirmDialog confirm={confirm} onClose={() => setConfirm(null)} />}
    </div>
  );
}
