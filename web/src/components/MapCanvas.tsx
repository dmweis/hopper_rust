import { useEffect, useRef } from "preact/hooks";
import type { MapPoint, MapPose } from "../protocol";

interface Props {
  /** x0, y0, x1, y1, ... in meters */
  points: number[];
  pose: MapPose | null;
  /** draw the robot dimmed when the pose is old or rejected */
  stale: boolean;
  target?: MapPoint | null;
  /** planned path to draw, in the map frame */
  path?: MapPoint[] | null;
  onPick?: (point: MapPoint) => void;
}

const MIN_EXTENT_M = 2;
const PADDING_PX = 18;
const ROBOT_LENGTH_PX = 18;

function cssVar(element: Element, name: string) {
  return getComputedStyle(element).getPropertyValue(name).trim();
}

/** Top down view of the map. x forward is right, y left is up, like the map frame. */
export function MapCanvas({ points, pose, stale, target, path, onPick }: Props) {
  const canvas = useRef<HTMLCanvasElement>(null);
  const props = useRef<Props>({ points, pose, stale });
  props.current = { points, pose, stale, target, path };
  const pickOnScreen = useRef<(x: number, y: number) => MapPoint | null>(() => null);
  const onMap = useRef<(point: MapPoint) => boolean>(() => false);
  const draw = useRef<() => void>(() => {});

  draw.current = () => {
    const element = canvas.current;
    if (!element) return;
    const ratio = window.devicePixelRatio || 1;
    const width = element.clientWidth;
    const height = element.clientHeight;
    if (element.width !== Math.round(width * ratio) || element.height !== Math.round(height * ratio)) {
      element.width = Math.round(width * ratio);
      element.height = Math.round(height * ratio);
    }
    const context = element.getContext("2d");
    if (!context) return;
    context.setTransform(ratio, 0, 0, ratio, 0, 0);
    context.clearRect(0, 0, width, height);

    const { points, pose, stale, target, path } = props.current;
    let minX = Infinity;
    let minY = Infinity;
    let maxX = -Infinity;
    let maxY = -Infinity;
    const include = (x: number, y: number) => {
      minX = Math.min(minX, x);
      maxX = Math.max(maxX, x);
      minY = Math.min(minY, y);
      maxY = Math.max(maxY, y);
    };
    for (let i = 0; i + 1 < points.length; i += 2) include(points[i], points[i + 1]);
    const mapBounds = { minX, maxX, minY, maxY };
    if (pose) include(pose.x_m, pose.y_m);
    if (!Number.isFinite(minX)) include(0, 0);
    const centerX = (minX + maxX) / 2;
    const centerY = (minY + maxY) / 2;
    const extentX = Math.max(maxX - minX, MIN_EXTENT_M);
    const extentY = Math.max(maxY - minY, MIN_EXTENT_M);
    const scale = Math.min((width - 2 * PADDING_PX) / extentX, (height - 2 * PADDING_PX) / extentY);
    const toScreen = (x: number, y: number): [number, number] => [width / 2 + (x - centerX) * scale, height / 2 - (y - centerY) * scale];

    onMap.current = ({ x_m, y_m }) => x_m >= mapBounds.minX && x_m <= mapBounds.maxX
      && y_m >= mapBounds.minY && y_m <= mapBounds.maxY;
    pickOnScreen.current = (x, y) => {
      const x_m = centerX + (x - width / 2) / scale;
      const y_m = centerY - (y - height / 2) / scale;
      return onMap.current({ x_m, y_m }) ? { x_m, y_m } : null;
    };
    if (!Number.isFinite(scale) || scale <= 0) return;

    // 1 m grid
    context.strokeStyle = cssVar(element, "--border");
    context.lineWidth = 1;
    context.beginPath();
    const left = centerX - width / 2 / scale;
    const right = centerX + width / 2 / scale;
    const bottom = centerY - height / 2 / scale;
    const top = centerY + height / 2 / scale;
    for (let x = Math.ceil(left); x <= right; x++) {
      const [sx] = toScreen(x, 0);
      context.moveTo(Math.round(sx) + 0.5, 0);
      context.lineTo(Math.round(sx) + 0.5, height);
    }
    for (let y = Math.ceil(bottom); y <= top; y++) {
      const [, sy] = toScreen(0, y);
      context.moveTo(0, Math.round(sy) + 0.5);
      context.lineTo(width, Math.round(sy) + 0.5);
    }
    context.stroke();

    // map origin
    const [originX, originY] = toScreen(0, 0);
    context.strokeStyle = cssVar(element, "--muted");
    context.beginPath();
    context.moveTo(originX - 6, originY);
    context.lineTo(originX + 6, originY);
    context.moveTo(originX, originY - 6);
    context.lineTo(originX, originY + 6);
    context.stroke();

    // map points, at least 2 px so sparse maps stay visible
    context.fillStyle = cssVar(element, "--text");
    const size = Math.max(2, 0.05 * scale);
    for (let i = 0; i + 1 < points.length; i += 2) {
      const [sx, sy] = toScreen(points[i], points[i + 1]);
      context.fillRect(sx - size / 2, sy - size / 2, size, size);
    }

    if (path && path.length > 1) {
      context.strokeStyle = cssVar(element, "--accent");
      context.lineWidth = 2;
      context.lineJoin = "round";
      context.setLineDash([6, 4]);
      context.beginPath();
      path.forEach(({ x_m, y_m }, index) => {
        const [sx, sy] = toScreen(x_m, y_m);
        if (index === 0) context.moveTo(sx, sy);
        else context.lineTo(sx, sy);
      });
      context.stroke();
      context.setLineDash([]);
    }

    if (target) {
      const [sx, sy] = toScreen(target.x_m, target.y_m);
      context.fillStyle = cssVar(element, "--surface");
      context.strokeStyle = cssVar(element, "--accent");
      context.lineWidth = 2;
      context.beginPath();
      context.arc(sx, sy, 7, 0, 2 * Math.PI);
      context.fill();
      context.stroke();
      context.beginPath();
      context.arc(sx, sy, 2, 0, 2 * Math.PI);
      context.fillStyle = context.strokeStyle;
      context.fill();
    }

    if (pose) {
      const [sx, sy] = toScreen(pose.x_m, pose.y_m);
      context.save();
      context.translate(sx, sy);
      // screen y points down, so a positive yaw turns counterclockwise on screen
      context.rotate(-pose.yaw_rad);
      context.globalAlpha = stale ? 0.45 : 1;
      context.fillStyle = cssVar(element, stale ? "--stop" : "--accent");
      context.beginPath();
      context.moveTo(ROBOT_LENGTH_PX * 0.6, 0);
      context.lineTo(-ROBOT_LENGTH_PX * 0.4, ROBOT_LENGTH_PX * 0.4);
      context.lineTo(-ROBOT_LENGTH_PX * 0.2, 0);
      context.lineTo(-ROBOT_LENGTH_PX * 0.4, -ROBOT_LENGTH_PX * 0.4);
      context.closePath();
      context.fill();
      context.restore();
    }
  };

  useEffect(() => {
    const element = canvas.current;
    if (!element) return;
    const observer = new ResizeObserver(() => draw.current());
    observer.observe(element);
    return () => observer.disconnect();
  }, []);
  useEffect(() => draw.current(), [points, pose, stale, target, path]);

  return (
    <canvas
      ref={canvas}
      class={onPick ? "map-canvas picking" : "map-canvas"}
      role={onPick ? "group" : "img"}
      tabIndex={onPick ? 0 : undefined}
      aria-label={onPick ? "Map. Use the arrow keys to choose a destination." : "Map and robot position"}
      onClick={(event) => {
        if (!onPick) return;
        const bounds = event.currentTarget.getBoundingClientRect();
        const point = pickOnScreen.current(event.clientX - bounds.left, event.clientY - bounds.top);
        if (point) onPick(point);
      }}
      onKeyDown={(event) => {
        const origin = target ?? pose;
        if (!onPick || !origin) return;
        const step = 0.10;
        let { x_m, y_m } = origin;
        switch (event.key) {
          case "ArrowUp": y_m += step; break;
          case "ArrowDown": y_m -= step; break;
          case "ArrowLeft": x_m -= step; break;
          case "ArrowRight": x_m += step; break;
          default: return;
        }
        if (onMap.current({ x_m, y_m })) onPick({ x_m, y_m });
        event.preventDefault();
      }}
    />
  );
}
