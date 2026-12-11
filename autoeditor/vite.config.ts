/// <reference types="vitest/config" />
import { defineConfig } from "vite";
import { svelte } from "@sveltejs/vite-plugin-svelte";

export default defineConfig({
  plugins: [svelte()],
  server: {
    // Allow the sandboxed preview host used for live previews.
    host: "0.0.0.0",
    allowedHosts: true,
    // `pnpm dev` talks to the sim's copy of the robot server.
    proxy: { "/api": "http://localhost:8123" },
  },
  build: {
    // Straight into the robot app, which serves it. Commit the result.
    outDir: "../TeamCode/src/main/assets/autoeditor",
    emptyOutDir: true,
    // Increase chunk size warning limit to 1.2 MB to avoid noisy warnings
    chunkSizeWarningLimit: 1200,
  },
  base: "./",
  test: {
    include: ["test/**/*.test.ts"],
    setupFiles: ["test/support/setup.ts"],
  },
});
