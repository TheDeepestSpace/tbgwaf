// HUD browser input tests (PR #426): Playwright against the WASM build,
// desktop mouse and mobile touch-emulation viewports. Run from the repo
// root: npm run test:hud-browser (expects the Emscripten build in
// build-web/, override with TBGWAF_WEB_DIR).
import { defineConfig, devices } from "@playwright/test";

const port = Number(process.env.TBGWAF_WEB_PORT || 8931);
const repoRoot = new URL("../../..", import.meta.url).pathname;
// Recording is on by default; TBGWAF_HUD_RECORD=0 skips it for quick local runs.
const record = process.env.TBGWAF_HUD_RECORD !== "0";

export default defineConfig({
  testDir: ".",
  testMatch: "hud.spec.mjs",
  // The WASM module boots slowly under software GL; one worker keeps the
  // two instances from starving each other. Recording (screencast + trace)
  // slows the software-rendered app a lot further (desktop: 5 -> 13 min on a
  // 4-core box), hence the longer budget while recording.
  timeout: record ? 1_200_000 : 420_000,
  workers: 1,
  retries: process.env.CI ? 1 : 0,
  // Full recorded runs for the PR HUD review page (pr-preview.yml,
  // scripts/generate_hud_review_page.py): every test's video and trace land
  // in test-results/, and the JSON report indexes them with status, duration
  // and the hud-taps attachment.
  outputDir: `${repoRoot}test-results`,
  reporter: [["list"], ["json", { outputFile: `${repoRoot}test-results/hud-report.json` }]],
  use: {
    baseURL: `http://localhost:${port}`,
    video: record ? "on" : "off",
    // DOM snapshots + actions only: the page is one WebGL canvas, so
    // screenshot frames would just duplicate the video (at ~60 MB a run)
    // and slow the already software-rendered app.
    trace: record ? { mode: "on", screenshots: false, snapshots: true, sources: false } : "off",
    // CI runs in a root container; Chromium's sandbox cannot start there.
    chromiumSandbox: false,
  },
  webServer: {
    command: `node web/tests/hud/serve.mjs "${process.env.TBGWAF_WEB_DIR || "build-web"}" ${port}`,
    port,
    reuseExistingServer: true,
    cwd: repoRoot,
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
