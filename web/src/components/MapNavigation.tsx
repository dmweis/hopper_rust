import { useEffect, useRef, useState } from "preact/hooks";
import { connectionState, onConnectionChange, send } from "../connection";
import type { MapPoint, MappingPose, NavigationMap, NavigationPhase, Status } from "../protocol";
import { MapCanvas } from "./MapCanvas";

const KEEPALIVE_MS = 200;
/** sanity bound, the planner decides what's reachable */
const MAX_DISTANCE_M = 30;

const PHASE_MESSAGE: Record<NavigationPhase, string> = {
  idle: "",
  planning: "Planning a path…",
  walking: "Walking to destination…",
  waiting_for_clearance: "Waiting for a clear way toward the destination…",
  arrived: "Destination reached.",
  blocked: "Stopped. No clear way toward the destination.",
  stalled: "Stopped. Hopper couldn’t make enough progress.",
  stopped: "Navigation stopped.",
  tracking_unavailable: "Stopped. Fresh localization and LiDAR clearance are required.",
  robot_busy: "Navigation needs Hopper standing, with manual controls and high fives off.",
  goal_out_of_range: `Choose a destination within ${MAX_DISTANCE_M} m of Hopper.`,
  no_path: "Stopped. There’s no known way to the destination.",
  goal_blocked: "Stopped. The destination is blocked. Choose a point in open space.",
  goal_outside_map: "Choose a destination inside the map.",
  planner_unavailable: "Stopped. The mapping service didn’t send a path. Is it up to date?",
};

function moving(phase: NavigationPhase) {
  return phase === "planning" || phase === "walking" || phase === "waiting_for_clearance";
}

function matchesMap(target: NavigationMap | null | undefined, map: NavigationMap | null) {
  return !!target && !!map && target.map_id === map.map_id
    && target.tracker_generation === map.tracker_generation
    && target.service_instance_id === map.service_instance_id;
}

interface Props {
  points: number[];
  mapCurrent: boolean;
  pose: MappingPose | null;
  status: Status;
  mappingBusy: boolean;
}

export function MapNavigation({ points, mapCurrent, pose, status, mappingBusy }: Props) {
  const connected = connectionState.value === "connected";
  const tracking = status.mapping?.status;
  const map = tracking?.mode === "localization" && tracking.map_id
    ? { service_instance_id: tracking.service_instance_id, tracker_generation: tracking.tracker_generation, map_id: tracking.map_id }
    : null;
  const nav = status.control.navigation;
  const active = connected && moving(nav.phase);
  const [selection, select] = useState<(MapPoint & NavigationMap) | null>(null);
  const [pending, setPending] = useState<number | null>(null);
  const owned = useRef<number | null>(null);
  const selectionOnMap = matchesMap(selection, map) ? selection : null;
  const confirmedTarget = matchesMap(nav.target, map) ? nav.target : null;
  const robot = pose?.pose;
  const ready = connected && map && mapCurrent && points.length > 0 && !mappingBusy
    && tracking?.tracking === "tracking" && robot && !pose.pose_stale && !!pose.navigation
    && status.motion.navigation_ready && status.lidar_active && !status.high_fives_active
    && status.control.driver === "idle";
  const canPick = ready && pending === null;
  const inRange = selectionOnMap && robot
    && Math.hypot(selectionOnMap.x_m - robot.x_m, selectionOnMap.y_m - robot.y_m) <= MAX_DISTANCE_M;

  useEffect(() => {
    const release = () => {
      if (owned.current === null) return;
      owned.current = null;
      send({ type: "navigation_release" });
      setPending(null);
    };
    const onVisibility = () => {
      if (document.hidden) release();
    };
    const unsubscribe = onConnectionChange((connection) => {
      if (connection !== "connected") release();
    });
    const timer = window.setInterval(() => {
      if (owned.current !== null && !document.hidden) send({ type: "navigation_keepalive" });
    }, KEEPALIVE_MS);
    document.addEventListener("visibilitychange", onVisibility);
    window.addEventListener("pagehide", release);
    return () => {
      release();
      window.clearInterval(timer);
      unsubscribe();
      document.removeEventListener("visibilitychange", onVisibility);
      window.removeEventListener("pagehide", release);
    };
  }, []);

  const acknowledged = nav.target?.attempt_id;
  useEffect(() => {
    if (pending !== null && acknowledged === pending) {
      select(null);
      setPending(null);
    }
    if (!moving(nav.phase) && acknowledged === owned.current) owned.current = null;
  }, [acknowledged, nav.phase, pending]);

  useEffect(() => {
    if (pending === null) return;
    const timer = window.setTimeout(() => {
      if (owned.current === pending) {
        owned.current = null;
        send({ type: "navigation_release" });
      }
      setPending(null);
    }, 2000);
    return () => window.clearTimeout(timer);
  }, [pending]);

  function walk() {
    if (!selectionOnMap || !canPick || !inRange || document.hidden) return;
    const [attempt_id] = crypto.getRandomValues(new Uint32Array(1));
    if (send({ type: "navigation_start", target: { ...selectionOnMap, attempt_id } })) {
      owned.current = attempt_id;
      setPending(attempt_id);
    }
  }

  function stop() {
    owned.current = null;
    setPending(null);
    select(null);
    send({ type: "stop" });
  }

  let message = "Localize on a saved map to choose a destination.";
  if (!connected) message = "Waiting for a connection to Hopper.";
  else if (pending !== null) message = "Starting navigation…";
  else if (active || (confirmedTarget && nav.phase !== "idle" && !selectionOnMap)) {
    message = PHASE_MESSAGE[nav.phase];
    if (active && nav.plan?.goal_adjusted) message += " The destination was moved to the nearest open spot.";
  }
  else if (map && !status.motion.navigation_ready) message = "Stand Hopper from the Drive tab to navigate.";
  else if (map && status.high_fives_active) message = "Turn off high fives to navigate.";
  else if (map && pose?.status === "accepted" && !pose.navigation) message = "Update the mapping service to enable navigation.";
  else if (map && !ready) message = "Waiting for the map, fresh LiDAR tracking, and idle controls.";
  else if (selectionOnMap && !inRange) message = PHASE_MESSAGE.goal_out_of_range;
  else if (ready) message = selectionOnMap ? "Destination selected. Select Walk to start." : "Select a point on the map to set a destination.";

  return (
    <>
      <MapCanvas
        points={points}
        pose={robot ?? null}
        stale={pose == null || pose.pose_stale}
        target={active ? confirmedTarget : selectionOnMap ?? confirmedTarget}
        path={confirmedTarget && (active || !selectionOnMap) ? nav.plan?.path ?? null : null}
        onPick={canPick && map ? (point) => select({ ...map, ...point }) : undefined}
      />
      <div class="map-navigation">
        <p role="status" class="note">{message}</p>
        {(map || active || pending !== null) && (
          <div class="row">
            {(active || pending !== null) ? (
              <button type="button" class="danger" onClick={stop} aria-label="Stop navigation">Stop</button>
            ) : (
              <>
                <button type="button" class="primary" disabled={!canPick || !inRange} onClick={walk}>Walk</button>
                {selectionOnMap && <button type="button" onClick={() => select(null)}>Clear</button>}
              </>
            )}
            {selectionOnMap && !active && (
              <span class="note">x {selectionOnMap.x_m.toFixed(2)} m · y {selectionOnMap.y_m.toFixed(2)} m</span>
            )}
          </div>
        )}
      </div>
    </>
  );
}
