import assert from "node:assert/strict";
import test from "node:test";

import { AO_PRESETS, aoOptions, detectMobile, matchOptions } from "../maps.js";

test("ao preset from the URL pins the quality", () => {
  for (const preset of AO_PRESETS) {
    const config = aoOptions(new URLSearchParams(`ao=${preset}`), false);
    assert.equal(config.tbgwafAoPreset, preset);
    assert.equal(config.tbgwafAoPinned, true);
  }
});

test("platform default: mobile gets the cheap tier, desktop the full one", () => {
  const params = new URLSearchParams("");
  assert.deepEqual(aoOptions(params, true), { tbgwafAoPreset: "mobile", tbgwafAoPinned: false });
  assert.deepEqual(aoOptions(params, false), {
    tbgwafAoPreset: "desktop",
    tbgwafAoPinned: false,
  });
});

test("an unknown ao preset falls back to the platform default, unpinned", () => {
  const config = aoOptions(new URLSearchParams("ao=potato"), false);
  assert.deepEqual(config, { tbgwafAoPreset: "desktop", tbgwafAoPinned: false });
});

test("numeric ao overrides ride on top of the preset", () => {
  const config = aoOptions(
    new URLSearchParams("ao=mobile&aoRays=32&aoGrid=1.5&aoBounce=1&aoSsao=0"), true);
  assert.equal(config.tbgwafAoPreset, "mobile");
  assert.equal(config.tbgwafAoRays, 32);
  assert.equal(config.tbgwafAoGrid, 1.5);
  assert.equal(config.tbgwafAoBounce, 1);
  assert.equal(config.tbgwafAoSsao, 0);
});

test("malformed or negative ao overrides are dropped", () => {
  const config = aoOptions(new URLSearchParams("aoRays=lots&aoDist=-4"), false);
  assert.equal("tbgwafAoRays" in config, false);
  assert.equal("tbgwafAoDist" in config, false);
});

test("detectMobile is false without a window (node, old browsers)", () => {
  assert.equal(detectMobile(), false);
  assert.equal(detectMobile(null), false);
  assert.equal(detectMobile({}), false);
  assert.equal(detectMobile({ matchMedia: () => ({ matches: true }) }), true);
});

test("matchOptions still resolves map and seed (regression)", () => {
  assert.deepEqual(matchOptions(new URLSearchParams("map=hills&seed=11")), {
    map: "hills",
    seed: 11,
  });
});
