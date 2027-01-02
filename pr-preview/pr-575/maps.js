// Single source of truth for the map choices offered on the web splash.
// Ids are understood by src/main.cpp (Module.tbgwafMap); labels mirror the
// buttons on the game's own Map Select screen (src/ui/Menu.cpp).
export const MAPS = Object.freeze([
  Object.freeze({ id: "urban", label: "Urban" }),
  Object.freeze({ id: "urban-x4", label: "Urban x4" }),
  Object.freeze({ id: "river", label: "Urban River" }),
  Object.freeze({ id: "shore", label: "Urban Shore" }),
  Object.freeze({ id: "hills", label: "Hills" }),
  Object.freeze({ id: "oil-rig", label: "Oil Rig" }),
]);
export const DEFAULT_MAP = "urban";
// Matches the web default seed in src/main.cpp.
export const DEFAULT_SEED = 7;

export function parseSeed(text) {
  const n = Number(String(text ?? "").trim());
  return Number.isInteger(n) && n >= 0 && n <= 0xffffffff ? n : DEFAULT_SEED;
}
export function randomSeed() {
  return Math.floor(Math.random() * 0x100000000);
}
export function matchOptions(params) {
  const map = MAPS.some((m) => m.id === params.get("map")) ? params.get("map") : DEFAULT_MAP;
  return { map, seed: parseSeed(params.get("seed")) };
}

// Voxel AO quality (issue #447). `?ao=off|mobile|desktop|ultra` pins a
// preset (pinning also disables the game's frame-budget auto-fallback);
// without it, coarse-pointer devices get the cheap tier and desktops the
// full one. Numeric overrides ride on top of the preset: aoRays, aoGrid
// (world units per voxel), aoDist, aoStrength, aoScale (AO buffer
// resolution, 0.25-1) and the 0/1 flags aoVoxel, aoSsao, aoBounce. The ids
// are understood by src/main.cpp (Module.tbgwafAo*).
export const AO_PRESETS = Object.freeze(["off", "mobile", "desktop", "ultra"]);
const AO_NUMBER_PARAMS = Object.freeze({
  aoVoxel: "tbgwafAoVoxel",
  aoSsao: "tbgwafAoSsao",
  aoRays: "tbgwafAoRays",
  aoGrid: "tbgwafAoGrid",
  aoDist: "tbgwafAoDist",
  aoStrength: "tbgwafAoStrength",
  aoBounce: "tbgwafAoBounce",
  aoScale: "tbgwafAoScale",
});

// A phone/tablet reports a coarse primary pointer; desktops with touch
// screens keep a fine one. Injectable for tests (no window under node).
export function detectMobile(win = typeof window === "undefined" ? null : window) {
  try {
    return Boolean(win && win.matchMedia && win.matchMedia("(pointer: coarse)").matches);
  } catch {
    return false;
  }
}

export function aoOptions(params, mobile = detectMobile()) {
  const requested = params.get("ao");
  const pinned = AO_PRESETS.includes(requested);
  const config = {
    tbgwafAoPreset: pinned ? requested : mobile ? "mobile" : "desktop",
    tbgwafAoPinned: pinned,
  };
  for (const [param, key] of Object.entries(AO_NUMBER_PARAMS)) {
    if (!params.has(param)) continue;
    const value = Number(params.get(param));
    if (Number.isFinite(value) && value >= 0) config[key] = value;
  }
  return config;
}
