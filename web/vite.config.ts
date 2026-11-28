import { defineConfig } from "vite";
import preact from "@preact/preset-vite";

// `npm run dev` proxies the WebSocket to a robot (or `npm run mock`).
// HOPPER=http://hopper:8080 npm run dev
const hopper = process.env.HOPPER ?? "http://localhost:8090";

export default defineConfig({
  plugins: [preact()],
  server: {
    host: true,
    proxy: {
      "/ws": { target: hopper, ws: true },
      "/api": { target: hopper },
    },
  },
  build: {
    target: "es2022",
  },
});
