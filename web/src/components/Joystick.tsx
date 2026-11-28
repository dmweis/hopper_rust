import nipplejs from "nipplejs";
import { useEffect, useRef, useState } from "preact/hooks";
import type { Stick } from "../drive";

interface Props {
  label: string;
  onChange: (value: Stick) => void;
  lockX?: boolean;
  lockY?: boolean;
  disabled?: boolean;
}

/** Static nipplejs joystick that fills its box */
export function Joystick({ label, onChange, lockX, lockY, disabled }: Props) {
  const zone = useRef<HTMLDivElement>(null);
  const onChangeRef = useRef(onChange);
  onChangeRef.current = onChange;
  const [size, setSize] = useState(0);

  useEffect(() => {
    const element = zone.current!;
    const observer = new ResizeObserver(() => {
      const box = element.getBoundingClientRect();
      setSize(Math.round(Math.min(box.width, box.height) * 0.8));
    });
    observer.observe(element);
    return () => observer.disconnect();
  }, []);

  useEffect(() => {
    if (!size || disabled) return;
    const manager = nipplejs.create({
      zone: zone.current!,
      mode: "static",
      position: { left: "50%", top: "50%" },
      size,
      lockX,
      lockY,
      color: { front: "#f5b83d", back: "rgba(245, 184, 61, 0.18)" },
      restOpacity: 0.7,
      fadeTime: 0,
    });
    manager.on("move", (event) => onChangeRef.current(event.data.vector));
    manager.on("end", () => onChangeRef.current({ x: 0, y: 0 }));
    return () => {
      onChangeRef.current({ x: 0, y: 0 });
      manager.destroy();
    };
  }, [size, lockX, lockY, disabled]);

  return (
    <div class={`stick-zone ${disabled ? "disabled" : ""}`} ref={zone}>
      <span class="stick-label">{label}</span>
    </div>
  );
}
