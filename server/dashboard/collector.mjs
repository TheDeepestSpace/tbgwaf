// Polls Fly and the servers while someone is watching and reports changes.
// Fly has no event stream for machines, so "live" is a short poll here and a
// WebSocket push to the browser.
import { buildTopology, classifyApp, statsToken, toStats } from './topology.mjs';

export async function fetchStats(machine, token, port = 8080) {
  const host = machine.private_ip.includes(':') ? `[${machine.private_ip}]` : machine.private_ip;
  // Straight to the machine over the private network: this never wakes a
  // stopped preview, and does not count as load for Fly's proxy.
  const res = await fetch(`http://${host}:${port}/internal/stats`, {
    headers: { 'x-tbgwaf-secret': token }, signal: AbortSignal.timeout(2000),
  });
  if (!res.ok) throw new Error(`stats: HTTP ${res.status}`);
  return res.json();
}

export function createCollector({ api, statsKey, stats = fetchStats, intervalMs = 3000,
  appsEveryMs = 15_000, ipsEveryMs = 300_000, now = Date.now }) {
  const apps = new Map();  // name -> {machines, ips, ipsAt, stale}
  const listeners = new Set();
  let appsAt = -Infinity;
  let last = null;
  let lastAt = -Infinity;
  let lastJson = '';
  let looping = false;
  let running = null;

  async function refreshApps() {
    if (now() - appsAt < appsEveryMs) return;
    const names = (await api.listApps()).filter(classifyApp);
    appsAt = now();
    for (const name of apps.keys()) if (!names.includes(name)) apps.delete(name);
    for (const name of names) {
      if (!apps.has(name)) apps.set(name, { machines: [], ips: [], ipsAt: -Infinity, stale: false });
    }
  }

  async function poll() {
    let error = '';
    try {
      await refreshApps();
    } catch (e) {
      error = e.message;
    }
    const found = new Map();  // machine id -> stats
    await Promise.all([...apps].map(async ([name, app]) => {
      try {
        app.machines = await api.listMachines(name);
        app.stale = false;
      } catch {
        app.stale = true;  // Keep what we had rather than show it destroyed.
      }
      if (now() - app.ipsAt >= ipsEveryMs) {
        app.ipsAt = now();
        app.ips = await api.listIps(name).catch(() => app.ips);
      }
      if (!statsKey || classifyApp(name).role === 'dashboard') return;
      await Promise.all(app.machines.filter((m) => m.state === 'started' && m.private_ip).map(async (m) => {
        try {
          found.set(m.id, toStats(await stats(m, statsToken(statsKey, name))));
        } catch {
          // Still booting, or a preview built before the endpoint: unknown.
        }
      }));
    }));
    last = { ...buildTopology(apps, found), error };
    lastAt = now();
    const json = JSON.stringify(last);
    if (json !== lastJson) {
      lastJson = json;
      for (const fn of listeners) fn(last);
    }
    return last;
  }

  // At most one poll at a time.
  const refresh = () => (running ??= poll().finally(() => { running = null; }));

  const log = (e) => console.error('poll failed:', e.message);

  // Runs while anyone is subscribed; idle, the dashboard calls nothing.
  async function loop() {
    await refresh().catch(log);
    if (listeners.size) setTimeout(loop, intervalMs);
    else looping = false;
  }

  return {
    refresh,
    // For HTTP requests: anonymous callers must not be able to drive the Fly
    // API harder than the poll does.
    latest: () => (last && now() - lastAt < intervalMs ? Promise.resolve(last) : refresh()),
    // fn(topology) on every change; returns the unsubscribe function.
    subscribe(fn) {
      const wasIdle = listeners.size === 0;
      listeners.add(fn);
      if (wasIdle) {
        lastJson = '';  // Whatever we have may be old: send the next poll.
        if (looping) refresh().catch(log);
      } else if (last) {
        fn(last);
      }
      if (!looping) {
        looping = true;
        loop();
      }
      return () => listeners.delete(fn);
    },
  };
}
