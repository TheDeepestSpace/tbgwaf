// Turns Machines API + /internal/stats answers into the dashboard's topology,
// and that into the public (redacted) one.
import { createHmac } from 'node:crypto';

export const DASHBOARD_APP = 'tbgwaf-dashboard';
const APP_RE = /^tbgwaf-(server|rooms)(?:-pr-(\d+))?$/;

// {role, env, pr} of an app this dashboard shows, or null.
export function classifyApp(name) {
  if (name === DASHBOARD_APP) return { role: 'dashboard', env: 'dashboard', pr: null };
  const m = APP_RE.exec(name);
  if (!m) return null;
  return {
    role: m[1] === 'server' ? 'lobby' : 'room',
    env: m[2] ? 'preview' : 'prod',
    pr: m[2] ? Number(m[2]) : null,
  };
}

// The lobby app whose stats token the machines of `app` were given.
export const lobbyAppOf = (app) => app.replace(/^tbgwaf-rooms/, 'tbgwaf-server');

// Per-app credential for GET /internal/stats (server-deploy.yml computes the
// same), so a PR preview's server never holds a token another app accepts.
export const statsToken = (statsKey, app) =>
  createHmac('sha256', statsKey).update(lobbyAppOf(app)).digest('hex');

const text = (v, max = 64) => (typeof v === 'string' ? v.slice(0, max) : '');
const count = (v) => (Number.isInteger(v) && v >= 0 ? v : null);

// Only these fields of a machine are ever kept: its config carries secrets.
export function toMachine(app, raw) {
  return {
    id: text(raw.id),
    app,
    role: classifyApp(app).role,
    state: text(raw.state, 24) || 'unknown',
    region: text(raw.region, 8),
    privateIp: text(raw.private_ip),
    room: text(raw.config?.metadata?.tbgwaf_room, 32),
  };
}

// Stats come from servers that may run unreviewed PR code: coerce everything.
export function toStats(raw) {
  return {
    players: count(raw?.players),
    rooms: (Array.isArray(raw?.rooms) ? raw.rooms : []).slice(0, 100).map((r) => ({
      room: text(r?.room, 32),
      machine: text(r?.machine),
      players: count(r?.players),
      spectators: count(r?.spectators),
    })),
  };
}

// apps: Map name -> {machines: raw[], ips: string[], stale: bool};
// stats: Map machine id -> toStats() result.
export function buildTopology(apps, stats = new Map()) {
  const groups = new Map();
  const groupFor = ({ env, pr }) => {
    const key = env === 'preview' ? `pr-${pr}` : env;
    if (!groups.has(key)) groups.set(key, { key, env, pr, apps: [], machines: [], inProcessRooms: [] });
    return groups.get(key);
  };
  for (const name of [...apps.keys()].sort()) {
    const kind = classifyApp(name);
    if (!kind) continue;
    const data = apps.get(name);
    const group = groupFor(kind);
    group.apps.push({ name, publicIps: data.ips ?? [], stale: Boolean(data.stale) });
    for (const raw of data.machines ?? []) {
      if (raw.state === 'destroyed') continue;
      const machine = toMachine(name, raw);
      const s = stats.get(machine.id);
      machine.players = s?.players ?? null;
      group.machines.push(machine);
    }
  }
  // Which room each machine hosts, and rooms a lobby plays in its own process.
  for (const group of groups.values()) {
    for (const lobby of group.machines.filter((m) => m.role === 'lobby')) {
      for (const r of stats.get(lobby.id)?.rooms ?? []) {
        const host = r.machine && group.machines.find((m) => m.id === r.machine);
        if (host) host.room ||= r.room;
        else if (!r.machine) group.inProcessRooms.push({ room: r.room, players: r.players, spectators: r.spectators });
      }
    }
  }
  const order = { prod: 0, preview: 1, dashboard: 2 };
  return {
    groups: [...groups.values()].sort((a, b) => order[a.env] - order[b.env] || a.pr - b.pr),
  };
}

const PUBLIC_STATES = new Set(['created', 'starting', 'started', 'stopping', 'stopped', 'suspended',
  'replacing', 'destroying', 'failed']);

// The no-login view. Built field by field from an allow-list: nothing of the
// input is copied through, so a new topology field stays private by default.
export function redact(topology) {
  return {
    groups: topology.groups.map((g) => ({
      key: g.env === 'preview' ? `pr-${Number(g.pr)}` : g.env,
      env: g.env,
      pr: g.pr === null ? null : Number(g.pr),
      machines: g.machines.map((m) => ({
        role: m.role,
        state: PUBLIC_STATES.has(m.state) ? m.state : 'unknown',
        players: count(m.players),
      })),
      inProcessRooms: g.inProcessRooms.map((r) => ({
        players: count(r.players), spectators: count(r.spectators),
      })),
    })),
  };
}
