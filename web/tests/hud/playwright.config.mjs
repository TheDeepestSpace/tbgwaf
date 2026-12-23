// HUD browser input tests (PR #426): Playwright against the WASM build,
// desktop mouse and mobile touch-emulation viewports. Run from the repo
// root: npm run test:hud-browser (expects the Emscripten build in
// build-web/, override with TBGWAF_WEB_DIR).
import { defineConfig, devices } from "@playwright/test";

const port = Number(process.env.TBGWAF_WEB_PORT || 8931);

export default defineConfig({
  testDir: ".",
  testMatch: "hud.spec.mjs",
  // The WASM module boots slowly under software GL; one worker keeps the
  // two instances from starving each other.
  timeout: 420_000,
  workers: 1,
  retries: process.env.CI ? 1 : 0,
  use: {
    baseURL: `http://localhost:${port}`,
    // CI runs in a root container; Chromium's sandbox cannot start there.
    chromiumSandbox: false,
  },
  webServer: {
    command: `node web/tests/hud/serve.mjs "${process.env.TBGWAF_WEB_DIR || "build-web"}" ${port}`,
    port,
    reuseExistingServer: true,
    cwd: new URL("../../..", import.meta.url).pathname,
  },
  projects: [
    {
      name: "desktop",
      use: {
        ...devices["Desktop Chrome"],
        viewport: { width: 1280, height: 800 },
        // Headless Chromium needs the software WebGL2 path.
        launchOptions: { args: ["--use-angle=swiftshader", "--enable-unsafe-swiftshader"] },
      },
    },
    {
      name: "mobile",
      use: {
        ...devices["Pixel 7"],
        defaultBrowserType: "chromium",
        launchOptions: { args: ["--use-angle=swiftshader", "--enable-unsafe-swiftshader"] },
      },
    },
  ],
});
