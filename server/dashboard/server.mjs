// tbgwaf infrastructure dashboard (docs/dashboard.md). "/" is the public,
// redacted view; "/owner" needs the passkey and adds IPs, ids and logs.
import { readFile } from 'node:fs/promises';
import http from 'node:http';
import { pathToFileURL } from 'node:url';
import { createAuth, Refused, SESSION_MS } from './auth.mjs';
import { createCollector } from './collector.mjs';
import { createFlyApi } from './fly-api.mjs';
import { redact } from './topology.mjs';
import { accept } from './ws.mjs';

const COOKIE = '__Host-tbgwaf_session';
const FILES = {
  '/': ['index.html', 'text/html'],
  '/owner': ['index.html', 'text/html'],
  '/app.js': ['app.js', 'text/javascript'],
  '/style.css': ['style.css', 'text/css'],
};
const HEADERS = {
  'content-security-policy': "default-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'",
  'x-content-type-options': 'nosniff',
  'referrer-policy': 'no-referrer',
  'cache-control': 'no-store',
};
const MAX_SOCKETS = 200;

const sessionOf = (req) => (req.headers.cookie ?? '').split(';').map((c) => c.trim().split('='))
  .find(([name]) => name === COOKIE)?.[1];

async function readJson(req) {
  if (!String(req.headers['content-type']).startsWith('application/json')) throw new Refused('JSON only', 415);
  const chunks = [];
  let size = 0;
  for await (const chunk of req) {
    size += chunk.length;
    if (size > 16_384) throw new Refused('too large', 413);
    chunks.push(chunk);
  }
  try {
    return JSON.parse(Buffer.concat(chunks).toString() || '{}') ?? {};
  } catch {
    throw new Refused('malformed JSON', 400);
  }
}

export async function createDashboard({ api, collector, auth, origin, logIntervalMs = 2000 }) {
  let sockets = 0;

  const reply = (res, status, body, type = 'application/json', extra = {}) => {
    res.writeHead(status, { ...HEADERS, 'content-type': `${type}; charset=utf-8`, ...extra });
    res.end(type === 'application/json' ? JSON.stringify(body) : body);
  };
  const cookie = (value, maxAge) => ({
    'set-cookie': `${COOKIE}=${value}; Path=/; HttpOnly; Secure; SameSite=Strict; Max-Age=${maxAge}`,
  });

  const routes = {
    'GET /health': () => [200, { ok: true }],
    'GET /api/session': (req) => [200, { signedIn: auth.valid(sessionOf(req)), enrolled: auth.enrolled }],
    'GET /api/topology': (req) => {
      if (!auth.valid(sessionOf(req))) throw new Refused('sign in first', 401);
      return collector.latest().then((t) => [200, t]);
    },
    'GET /api/public/topology': () => collector.latest().then((t) => [200, redact(t)]),
    'POST /api/enroll/challenge': (req, body) => [200, auth.ownerChallenge(body.purpose)],
    'POST /api/enroll/unlock': async (req, body) => [200, await auth.unlock(body)],
    'POST /api/enroll/register': async (req, body) =>
      [200, { ok: true }, cookie(await auth.register(body), SESSION_MS / 1000)],
    'POST /api/login/options': () => [200, auth.loginOptions()],
    'POST /api/login': async (req, body) =>
      [200, { ok: true }, cookie(await auth.login(body), SESSION_MS / 1000)],
    'POST /api/logout': (req) => {
      auth.logout(sessionOf(req));
      return [200, { ok: true }, cookie('', 0)];
    },
  };

  const server = http.createServer(async (req, res) => {
    const { pathname } = new URL(req.url, 'http://x');
    try {
      if (req.method === 'GET' && FILES[pathname]) {
        const [file, type] = FILES[pathname];
        return reply(res, 200, await readFile(new URL(`./public/${file}`, import.meta.url)), type);
      }
      const route = routes[`${req.method} ${pathname}`];
      if (!route) return reply(res, 404, { error: 'not found' });
      let body = {};
      if (req.method === 'POST') {
        if (req.headers.origin !== origin) throw new Refused('wrong origin');
        body = await readJson(req);
      }
      const [status, result, extra] = await route(req, body);
      reply(res, status, result, 'application/json', extra);
    } catch (e) {
      if (!(e instanceof Refused)) console.error(`${req.method} ${pathname}:`, e.message);
      if (res.headersSent) return res.end();
      reply(res, e.status ?? 500, { error: e instanceof Refused ? e.message : 'internal error' });
    }
  });

  // Pushes one machine's log lines until the socket closes or the session ends.
  function streamLogs(socket, session, app, machine) {
    let token = '';
    let timer;
    let done = false;
    socket.onClose(() => {
      done = true;
      clearTimeout(timer);
    });
    const next = async () => {
      if (!auth.valid(session)) return socket.close();
      try {
        const page = await api.logs(app, machine, token);
        token = page.nextToken;
        if (!auth.valid(session)) return socket.close();
        if (page.lines.length) socket.send({ lines: page.lines });
      } catch (e) {
        socket.send({ error: e.message });
      }
      if (!done) timer = setTimeout(next, logIntervalMs);
    };
    next();
  }

  server.on('upgrade', async (req, raw) => {
    const url = new URL(req.url, 'http://x');
    const refuse = (status) => raw.end(`HTTP/1.1 ${status}\r\nConnection: close\r\n\r\n`);
    raw.on('error', () => {});
    const session = sessionOf(req);
    const isPublic = url.pathname === '/ws/public';
    if (!isPublic) {
      if (url.pathname !== '/ws/full' && url.pathname !== '/ws/logs') return refuse('404 Not Found');
      // The Origin check stops another site from using the owner's cookie.
      if (req.headers.origin !== origin || !auth.valid(session)) return refuse('401 Unauthorized');
    }
    // The public limit leaves the owner room to get in.
    if (sockets >= MAX_SOCKETS && isPublic) return refuse('503 Service Unavailable');
    let target = null;
    if (url.pathname === '/ws/logs') {
      const app = url.searchParams.get('app');
      const id = url.searchParams.get('machine');
      const topology = await collector.latest();
      // Only machines the topology shows.
      if (!topology.groups.some((g) => g.machines.some((m) => m.app === app && m.id === id))) {
        return refuse('404 Not Found');
      }
      target = { app, id };
    }
    const socket = accept(req, raw);
    if (!socket) return;
    sockets++;
    socket.onClose(() => { sockets--; });
    if (target) return streamLogs(socket, session, target.app, target.id);
    const unsubscribe = collector.subscribe((topology) => {
      if (isPublic) socket.send(redact(topology));
      else if (auth.valid(session)) socket.send(topology);
      else socket.close();
    });
    socket.onClose(unsubscribe);
    // Logout or expiry closes the socket even when nothing changes.
    if (!isPublic) {
      const watch = setInterval(() => { if (!auth.valid(session)) socket.close(); }, 5000);
      socket.onClose(() => clearInterval(watch));
    }
  });

  return server;
}

async function main() {
  const env = (name, fallback) => {
    const value = process.env[name] || fallback;
    if (value === undefined) throw new Error(`${name} is not set; refusing to start`);
    return value;
  };
  const origin = env('TBGWAF_DASHBOARD_ORIGIN', `https://${process.env.FLY_APP_NAME}.fly.dev`);
  const api = createFlyApi({
    apiUrl: process.env.TBGWAF_MACHINES_API || undefined,
    token: env('TBGWAF_DASHBOARD_FLY_TOKEN'),
    org: env('TBGWAF_DASHBOARD_ORG', 'tbgwaf'),
  });
  const auth = await createAuth({
    ownerPublicKey: env('TBGWAF_DASHBOARD_OWNER_PUBKEY'),
    origin,
    credentialFile: env('TBGWAF_DASHBOARD_CREDENTIAL', '/data/passkey.json'),
  });
  const collector = createCollector({ api, statsKey: env('TBGWAF_DASHBOARD_STATS_KEY') });
  const server = await createDashboard({ api, collector, auth, origin });
  const port = Number(process.env.PORT || 8080);
  server.listen(port, '::', () => console.log(`dashboard on :${port}, passkey ${auth.enrolled ? 'enrolled' : 'not enrolled'}`));
}

if (import.meta.url === pathToFileURL(process.argv[1] ?? '').href) {
  main().catch((e) => {
    console.error(e.message);
    process.exit(1);
  });
}
