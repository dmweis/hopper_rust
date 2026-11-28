import { useEffect, useState } from "preact/hooks";
import { Section } from "../components/controls";
import type { MappingStatus, RecordingSummary } from "../protocol";

const RECORDING_ID = /^[a-z0-9][a-z0-9_-]{0,63}$/;

const megabytes = (bytes: number) => `${(bytes / 1e6).toFixed(1)} MB`;
const duration = (ms: number) => {
  const seconds = Math.floor(ms / 1000);
  return `${Math.floor(seconds / 60)}:${String(seconds % 60).padStart(2, "0")}`;
};
const STOP_REASON = {
  size_limit: "stopped at the size limit",
  write_error: "stopped because writing failed, check the mapping service's journal",
};

/** Calls Hopper's HTTP API, which scripts and agents use too */
async function api<T>(method: string, path: string, body?: unknown): Promise<T> {
  const response = await fetch(path, {
    method,
    headers: body ? { "Content-Type": "application/json" } : undefined,
    body: body ? JSON.stringify(body) : undefined,
  });
  const reply = await response.json().catch(() => null);
  if (!response.ok || reply?.ok === false) throw new Error(reply?.error?.message || reply?.error?.code || `HTTP ${response.status}`);
  return reply as T;
}

interface Props {
  current: MappingStatus | null;
  online: boolean;
  confirm: (message: string, action: string, onConfirm: () => void) => void;
}

export function Recordings({ current, online, confirm }: Props) {
  const [recordings, setRecordings] = useState<RecordingSummary[] | null>(null);
  const [name, setName] = useState("");
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const active = current?.recording ?? null;

  const refresh = () =>
    api<{ recordings: RecordingSummary[] }>("GET", "/api/recordings")
      .then((reply) => setRecordings(reply.recordings))
      .catch((reason) => setError(String(reason.message ?? reason)));

  // the list changes when a recording starts or stops, including at the size limit
  useEffect(() => {
    if (online) refresh();
  }, [online, active?.recording_id, current?.last_recording_stop?.recording_id]);

  const run = async (action: () => Promise<unknown>) => {
    setBusy(true);
    setError(null);
    try {
      await action();
    } catch (reason) {
      setError(String((reason as Error).message ?? reason));
    } finally {
      setBusy(false);
      refresh();
    }
  };

  const nameValid = name === "" || RECORDING_ID.test(name);
  const stop = current?.last_recording_stop;
  const stopNote = stop && stop.reason !== "requested" && !active ? `${stop.recording_id} ${STOP_REASON[stop.reason]}.` : null;

  return (
    <Section title="Recordings" note="Records raw LiDAR scans for replaying offline, with the computed poses while mapping or localizing. Keeps the LiDAR on.">
      {active ? (
        <div class="row">
          <div class="recording-live">
            <span class="rec-dot" aria-hidden="true" />
            <strong>{active.recording_id}</strong>
            <small>
              {duration(active.duration_ms)} · {active.scans} scans · {megabytes(active.bytes)}
              {active.dropped_scans > 0 && ` · ${active.dropped_scans} dropped`}
            </small>
          </div>
          <button type="button" class="danger" disabled={busy} onClick={() => run(() => api("POST", "/api/recordings/stop"))}>
            Stop
          </button>
        </div>
      ) : (
        <form
          class="row"
          onSubmit={(event) => {
            event.preventDefault();
            if (nameValid) run(() => api("POST", "/api/recordings/start", name ? { recording_id: name } : undefined).then(() => setName("")));
          }}
        >
          <input
            type="text"
            placeholder="Name (optional)"
            value={name}
            autocapitalize="none"
            autocorrect="off"
            spellcheck={false}
            onInput={(event) => setName(event.currentTarget.value.toLowerCase().replace(/\s+/g, "-"))}
          />
          <button type="submit" class="primary" disabled={busy || !online || !nameValid}>
            Record
          </button>
        </form>
      )}
      {!nameValid && <p class="note">Use lowercase letters, digits, - and _. Start with a letter or digit.</p>}
      {stopNote && <p class="hint">{stopNote}</p>}
      {error && <p class="error">{error}</p>}

      {recordings?.length ? (
        <ul class="map-list recording-list">
          {recordings.map((recording) => (
            <li>
              <div class="map-name">
                <span>{recording.recording_id}</span>
                <small>
                  {recording.active ? "recording" : `${megabytes(recording.bytes)} · ${new Date(recording.modified_unix_ms).toLocaleString()}`}
                </small>
              </div>
              <a class="button" href={`/api/recordings/${recording.recording_id}.hplidar`} download>
                Scans
              </a>
              {recording.poses_bytes != null && (
                <a class="button" href={`/api/recordings/${recording.recording_id}.poses.jsonl`} download>
                  Poses
                </a>
              )}
              <button
                type="button"
                class="danger"
                disabled={busy || recording.active}
                onClick={() =>
                  confirm(`Delete the recording ${recording.recording_id}? This can't be undone.`, "Delete", () =>
                    run(() => api("DELETE", `/api/recordings/${recording.recording_id}`)),
                  )
                }
              >
                Delete
              </button>
            </li>
          ))}
        </ul>
      ) : (
        online && recordings && <p class="note">No recordings yet.</p>
      )}
      <p class="note">
        Copy them to a computer with <code>just pull-recordings</code> in hopper-lidar-mapping, or with <code>curl http://hopper:8080/api/recordings</code>.
      </p>
    </Section>
  );
}
