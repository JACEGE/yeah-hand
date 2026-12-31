import react from "@vitejs/plugin-react";
import { defineConfig, loadEnv } from "vite";

// The browser talks to the board through this server. Browsers remember a failed address for up to a
// minute, which made reconnecting slow; this server looks the board up again every time.
export default defineConfig(({ mode }) => {
  const host = loadEnv(mode, process.cwd()).VITE_HAND_HOST ?? "yeahhand.local";
  const target = `http://${host.includes(":") ? host : `${host}:81`}`;
  const proxy = { "/board": { target, ws: true, changeOrigin: true, proxyTimeout: 4000 } };
  return { plugins: [react()], server: { proxy }, preview: { proxy } };
});
