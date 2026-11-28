import { useEffect, useRef, useState } from "preact/hooks";
import { StatusBar } from "./components/StatusBar";
import { connectionState } from "./connection";
import { driving, emergencyStop, stopLatched } from "./drive";
import { ActionsPage } from "./pages/ActionsPage";
import { DrivePage } from "./pages/DrivePage";
import { SettingsPage } from "./pages/SettingsPage";

const PAGES = {
  drive: { label: "Drive", page: DrivePage },
  settings: { label: "Settings", page: SettingsPage },
  actions: { label: "Actions", page: ActionsPage },
};
type PageName = keyof typeof PAGES;

function pageFromHash(): PageName {
  const name = location.hash.replace("#/", "");
  return name in PAGES ? (name as PageName) : "drive";
}

export function App() {
  const [page, setPage] = useState(pageFromHash);
  useEffect(() => {
    const update = () => setPage(pageFromHash());
    window.addEventListener("hashchange", update);
    return () => window.removeEventListener("hashchange", update);
  }, []);
  const main = useRef<HTMLElement>(null);
  useEffect(() => main.current?.scrollTo(0, 0), [page]);
  const Page = PAGES[page].page;

  return (
    <div class="app">
      <StatusBar />
      <main ref={main}>
        <Page />
      </main>
      <button
        type="button"
        class={`stop ${driving.value ? "armed" : ""}`}
        disabled={connectionState.value !== "connected"}
        onPointerDown={emergencyStop}
      >
        {stopLatched.value ? "STOPPED – release controls" : "STOP"}
      </button>
      <nav class="tabs">
        {(Object.keys(PAGES) as PageName[]).map((name) => (
          <a href={`#/${name}`} class={name === page ? "active" : ""}>
            {PAGES[name].label}
          </a>
        ))}
      </nav>
    </div>
  );
}
