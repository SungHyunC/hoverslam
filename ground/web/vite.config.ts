import { defineConfig } from "vite";

// The dashboard talks to hs-ground over WebSocket (docs/icd.md, ground ports).
export default defineConfig({
  server: { port: 5173, strictPort: true },
  build: { target: "es2022", sourcemap: true },
});
