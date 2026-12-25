// HUD input tests against the real WASM build (PR #426): real taps/clicks on
// the canvas at coordinates where the HUD actually drew the squad cards and
// projected the figures, alternating between them -- the gesture that froze
// the mobile demo -- with selection asserts and a frames-keep-advancing
// freeze check after every phase. The page exposes per-frame HUD geometry
// and selection via ?hudprobe (see tbgwaf_hud_publish in src/main.cpp).
//
// Same game rules as the native driver (src/tools/HudTestDriver.cpp): a tap
// on a figure selects it only while nothing is selected (planning opens in
// that state); afterwards the squad cards are the way to switch figures, and
// a figure tap while a menu is open must be a harmless no-op.
import { expect, test } from "@playwright/test";

// ?hudonly skips the 3D scene (flat figure markers under the full HUD) and
// ?singlepane shows Blue's view alone: the taps only need the HUD and the
// camera projection (see src/main.cpp), and both keep the run fast.
const PAGE = "/index.html?prealpha=1&local=1&hudprobe=1&hudonly=1&singlepane=1";

// Every tap/click this test performs, for the PR HUD review page (attached
// as "hud-taps"; scripts/generate_hud_review_page.py lists them next to the
// run video). `t` is seconds since the test started -- about where the
// video (recorded from page creation) shows it.
const tapLog = { entries: [], start: Date.now(), phase: "boot" };

function logTap(project, point, what) {
  tapLog.entries.push({
    t: Math.round((Date.now() - tapLog.start) / 10) / 100,
    kind: project === "mobile" ? "tap" : "click",
    input: project === "mobile" ? "touch" : "mouse",
    target: what.target,
    unit: what.unit ?? -1,
    x: Math.round(point.x),
    y: Math.round(point.y),
    phase: tapLog.phase,
  });
}

async function hudState(page) {
  return page.evaluate(() => globalThis.__tbgwafHud?.solo ?? null);
}

// The canvas geometry is static once the page is up; resolve it once via
// plain DOM evaluation (locator.boundingBox can starve while the WASM main
// loop monopolizes the thread between long software-GL frames).
async function canvasBox(page) {
  const box = await page.evaluate(() => {
    const c = document.querySelector("#pane-blue canvas");
    if (!c) return null;
    const r = c.getBoundingClientRect();
    return { x: r.x, y: r.y, width: r.width, height: r.height };
  });
  expect(box, "blue canvas must be on the page").not.toBeNull();
  return box;
}

// Probe coordinates are SDL window pixels; map them into page CSS pixels.
function toPage(state, box, x, y) {
  return {
    x: box.x + (x / state.width) * box.width,
    y: box.y + (y / state.height) * box.height,
  };
}

// One tap, held across a couple of *game* frames: a DOM press+release
// inside one game frame is coalesced before ImGui sees a hover (and frame
// times vary a lot under software GL). `holdMs` is calibrated from the
// probe's frame counter at boot. Mobile taps go through CDP touch events --
// the same touchstart/touchend path a finger takes.
async function tap(page, project, point, holdMs, cdp, what) {
  logTap(project, point, what);
  if (project === "mobile") {
    await cdp.send("Input.dispatchTouchEvent", {
      type: "touchStart",
      touchPoints: [{ x: point.x, y: point.y }],
    });
    await page.waitForTimeout(holdMs);
    await cdp.send("Input.dispatchTouchEvent", { type: "touchEnd", touchPoints: [] });
  } else {
    await page.mouse.move(point.x, point.y);
    await page.waitForTimeout(holdMs);
    await page.mouse.down();
    await page.waitForTimeout(holdMs);
    await page.mouse.up();
  }
}

async function measureHoldMs(page) {
  const before = (await hudState(page)).frame;
  await page.waitForTimeout(1000);
  const after = (await hudState(page)).frame;
  const frameMs = 1000 / Math.max(1, after - before);
  return Math.min(1000, Math.max(80, Math.round(frameMs * 2.5)));
}

async function expectFramesAdvance(page, label) {
  const before = (await hudState(page)).frame;
  await expect
    .poll(async () => (await hudState(page)).frame, {
      message: `frames must keep advancing (${label})`,
      timeout: 15_000,
    })
    .toBeGreaterThan(before);
}

function cardCenter(state, card) {
  return { x: (card.minX + card.maxX) / 2, y: (card.minY + card.maxY) / 2 };
}

// A figure spot that is safely tappable: on screen, inside pane 0 with
// margins, clear of the (inflated) card rects. The action menu is not
// exported, so world taps double as no-op robustness taps once something is
// selected.
function figureSpot(state) {
  const selected = state.figures.find((f) => f.unitId === state.selected);
  for (const fig of state.figures) {
    if (!fig.onScreen || fig.unitId === state.selected) continue;
    if (fig.x < state.paneX + 40 || fig.x > state.paneX + state.paneWidth - 40) continue;
    if (fig.y < state.height * 0.2 || fig.y > state.height - 180) continue;
    const blocked = state.cards.some(
      (c) =>
        fig.x >= c.minX - 15 && fig.x <= c.maxX + 15 && fig.y >= c.minY - 15 &&
        fig.y <= c.maxY + 60,
    );
    if (blocked) continue;
    // The selected figure's floating action menu (not exported) hangs above
    // and right of its head; keep no-op taps clear of that whole region.
    if (
      selected && fig.x >= selected.x - 80 && fig.x <= selected.x + 300 &&
      fig.y >= selected.y - 170 && fig.y <= selected.y + 60
    ) {
      continue;
    }
    return fig;
  }
  return null;
}

async function tapCardExpectSelected(page, project, unitId, label, holdMs, cdp, box) {
  for (let attempt = 0; attempt < 3; ++attempt) {
    const state = await hudState(page);
    const card = state.cards.find((c) => c.unitId === unitId);
    expect(card, `card for unit ${unitId} (${label})`).toBeTruthy();
    const center = cardCenter(state, card);
    await tap(page, project, toPage(state, box, center.x, center.y), holdMs, cdp, {
      target: attempt ? `card (retry ${attempt})` : "card",
      unit: unitId,
    });
    try {
      await expect
        .poll(async () => (await hudState(page)).selected, { timeout: 10_000 })
        .toBe(unitId);
      return;
    } catch (e) {
      if (attempt === 2) throw e;
    }
  }
}

test("figure/card tap alternation keeps selection in sync and never freezes", async ({
  page,
}, testInfo) => {
  tapLog.entries = [];
  tapLog.start = Date.now();
  tapLog.phase = "boot";
  try {
    await runAlternation(page, testInfo);
  } finally {
    await testInfo.attach("hud-taps", {
      body: JSON.stringify(tapLog.entries),
      contentType: "application/json",
    });
  }
});

async function runAlternation(page, testInfo) {
  const project = testInfo.project.name;
  const cdp = project === "mobile" ? await page.context().newCDPSession(page) : null;
  page.on("pageerror", (e) => console.log(`[${project}] pageerror:`, String(e).slice(0, 500)));
  page.on("console", (m) => {
    if (m.type() === "error") console.log(`[${project}] console error:`, m.text().slice(0, 300));
  });
  await page.goto(PAGE);

  // Boot: wait for gameplay with cards.
  await expect
    .poll(async () => {
      const state = await hudState(page);
      return state && state.gameplay && state.planning && !state.panelCollapsed &&
        state.cards.length >= 2 && state.frame > 10;
    }, { message: "game must reach planning with squad cards", timeout: 90_000 })
    .toBe(true);
  await expectFramesAdvance(page, "after boot");
  const holdMs = await measureHoldMs(page);
  {
    const s = await hudState(page);
    testInfo.annotations.push({
      type: "note",
      description: `tap hold ${holdMs} ms, pane ${s.paneWidth}/${s.width} px`,
    });
  }
  const box = await canvasBox(page);

  // World select: planning opens with nothing selected, where a tap on a
  // figure selects it. (Skipped with a note if no figure projects clear of
  // the HUD on this viewport -- the native suite covers this path too.)
  tapLog.phase = "world select";
  let state = await hudState(page);
  const fig = figureSpot(state);
  if (fig && state.selected === -1) {
    await tap(page, project, toPage(state, box, fig.x, fig.y), holdMs, cdp, {
      target: "figure",
      unit: fig.unitId,
    });
    await expect
      .poll(async () => (await hudState(page)).selected, {
        message: "a tap on a figure must select it",
        timeout: 10_000,
      })
      .toBe(fig.unitId);
  } else {
    testInfo.annotations.push({
      type: "note",
      description: "no clear figure spot for the world-select assert on this viewport",
    });
  }
  await expectFramesAdvance(page, "after world tap");

  // Careful alternation between two figures' cards, with a (no-op) figure
  // tap in between -- the reported freeze gesture -- asserting the
  // selection every switch.
  state = await hudState(page);
  const [cardA, cardB] = state.cards;
  for (let i = 0; i < 3; ++i) {
    tapLog.phase = `careful alternation ${i + 1}`;
    await tapCardExpectSelected(page, project, cardA.unitId, `alternation ${i} A`, holdMs, cdp, box);
    state = await hudState(page);
    const spot = figureSpot(state);
    if (spot) {
      await tap(page, project, toPage(state, box, spot.x, spot.y), holdMs, cdp, {
        target: "figure (no-op, menu open)",
        unit: spot.unitId,
      });
      await page.waitForTimeout(2 * holdMs);
      expect((await hudState(page)).selected, "figure tap over an open menu is a no-op").toBe(
        cardA.unitId,
      );
    }
    await tapCardExpectSelected(page, project, cardB.unitId, `alternation ${i} B`, holdMs, cdp, box);
    await expectFramesAdvance(page, `alternation ${i}`);
  }

  // Rapid burst: alternating card/figure taps with no settling.
  tapLog.phase = "rapid burst";
  for (let i = 0; i < 12; ++i) {
    state = await hudState(page);
    console.log(`[${project}] burst ${i}: frame ${state.frame} selected ${state.selected}`);
    if (i % 2 === 0) {
      const card = state.cards[(i / 2) % 2 === 0 ? 0 : 1];
      const center = cardCenter(state, card);
      await tap(page, project, toPage(state, box, center.x, center.y), holdMs, cdp, {
        target: "card",
        unit: card.unitId,
      });
    } else {
      const spot = figureSpot(state);
      if (spot) {
        await tap(page, project, toPage(state, box, spot.x, spot.y), holdMs, cdp, {
          target: "figure",
          unit: spot.unitId,
        });
      }
    }
  }

  // The UI must still respond after the burst, and -- with a selection held,
  // its marching-dash symbology animating on wall-clock time -- frames must
  // keep advancing (the original freeze hit exactly this state).
  tapLog.phase = "after burst";
  await tapCardExpectSelected(page, project, cardA.unitId, "after burst", holdMs, cdp, box);
  tapLog.phase = "selection soak";
  await page.waitForTimeout(3_000);
  await expectFramesAdvance(page, "selection soak");
  expect((await hudState(page)).selected).toBe(cardA.unitId);
}
