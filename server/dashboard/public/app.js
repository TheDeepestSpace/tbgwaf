// Draws the topology pushed over the WebSocket. Everything is built with
// textContent: names come from servers that may run unreviewed PR code.
const $ = (id) => document.getElementById(id);
const owner = location.pathname === '/owner';

function el(tag, props = {}, ...children) {
  const node = Object.assign(document.createElement(tag), props);
  node.append(...children.filter((c) => c !== null && c !== undefined));
  return node;
}

const STATES = {
  started: ['good', '●'], created: ['warning', '◐'], starting: ['warning', '◐'], replacing: ['warning', '◐'],
  stopping: ['serious', '◑'], destroying: ['serious', '◑'], failed: ['critical', '✕'],
};
const plural = (n, word) => `${n ?? '–'} ${word}${n === 1 ? '' : 's'}`;

function machineBlock(m, publicIps) {
  const [tone, icon] = STATES[m.state] ?? ['idle', '○'];
  const block = el('article', { className: `machine ${m.role}` },
    el('div', { className: 'title' },
      el('strong', { textContent: m.room ? `room ${m.room}` : m.role }),
      el('span', { className: `state ${tone}` }, el('i', { textContent: icon }), ` ${m.state}`)),
    m.role === 'dashboard' ? null : el('div', { className: 'players', textContent: plural(m.players, 'player') }));
  if (!owner) return block;
  block.append(el('dl', {}, ...[
    ['app', m.app], ['id', m.id], ['region', m.region], ['private', m.privateIp],
    ['public', publicIps.join(', ') || 'none'],
  ].flatMap(([k, v]) => [el('dt', { textContent: k }), el('dd', { textContent: v || '–' })])),
  el('button', { textContent: 'Logs', onclick: () => showLogs(m.app, m.id) }));
  return block;
}

function groupBlock(g) {
  const ips = (app) => g.apps?.find((a) => a.name === app)?.publicIps ?? [];
  const lobbies = g.machines.filter((m) => m.role !== 'room');
  const rooms = g.machines.filter((m) => m.role === 'room');
  const chips = g.inProcessRooms.map((r, i) => el('li', {
    textContent: `${r.room ? `room ${r.room}` : `room ${i + 1}`} · ${plural(r.players, 'player')}` +
      (r.spectators ? ` · ${plural(r.spectators, 'spectator')}` : ''),
  }));
  // Prod and the dashboard are already named by their area heading.
  const title = [g.env === 'preview' ? `PR #${g.pr}` : '', g.apps?.some((a) => a.stale) ? '(stale)' : '']
    .filter(Boolean).join(' ');
  return el('section', { className: `group ${g.env}` },
    title ? el('h3', { textContent: title }) : null,
    el('div', { className: 'row' }, ...lobbies.map((m) => machineBlock(m, ips(m.app))),
      g.machines.length ? null : el('p', { className: 'empty', textContent: 'no machines' })),
    chips.length ? el('ul', { className: 'chips', title: 'rooms played inside the lobby' }, ...chips) : null,
    rooms.length ? el('div', { className: `row rooms${lobbies.length ? ' linked' : ''}` },
      ...rooms.map((m) => machineBlock(m, ips(m.app)))) : null);
}

function render(topology) {
  const of = (env) => topology.groups.filter((g) => g.env === env);
  const area = (title, env) => el('section', { className: `area ${env}` },
    el('h2', { textContent: title }),
    ...(of(env).length ? of(env).map(groupBlock) : [el('p', { className: 'empty', textContent: 'nothing running' })]));
  $('topology').replaceChildren(area('Production', 'prod'), area('PR previews', 'preview'),
    of('dashboard').length ? area('Dashboard', 'dashboard') : '');
  $('error').textContent = topology.error ?? '';
}

const wsUrl = (path) => `${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}${path}`;

function connect() {
  const socket = new WebSocket(wsUrl(owner ? '/ws/full' : '/ws/public'));
  socket.onopen = () => { $('live').textContent = 'live'; };
  socket.onmessage = (e) => render(JSON.parse(e.data));
  socket.onclose = async () => {
    $('live').textContent = 'reconnecting…';
    if (owner && !(await call('GET', '/api/session')).signedIn) return location.reload();
    setTimeout(connect, 2000);
  };
}

let logSocket = null;
function closeLogs() {
  logSocket?.close();
  logSocket = null;
  $('logs').hidden = true;
}
function showLogs(app, machine) {
  closeLogs();
  $('logs').hidden = false;
  $('logs-title').textContent = `${app} / ${machine}`;
  $('logs-lines').textContent = '';
  logSocket = new WebSocket(wsUrl(`/ws/logs?${new URLSearchParams({ app, machine })}`));
  logSocket.onmessage = (e) => {
    const { lines, error } = JSON.parse(e.data);
    const pre = $('logs-lines');
    const follow = pre.scrollHeight - pre.scrollTop - pre.clientHeight < 40;
    const added = error ? [error] : lines.map((l) => `${l.time} ${l.level} ${l.message}`);
    pre.textContent = (pre.textContent + added.join('\n') + '\n').slice(-200_000);
    if (follow) pre.scrollTop = pre.scrollHeight;
  };
}

// ---- sign-in ----
const toB64 = (buffer) => btoa(String.fromCharCode(...new Uint8Array(buffer)))
  .replaceAll('+', '-').replaceAll('/', '_').replaceAll('=', '');
const fromB64 = (s) => Uint8Array.from(atob(s.replaceAll('-', '+').replaceAll('_', '/')), (c) => c.charCodeAt(0));

async function call(method, path, body) {
  const res = await fetch(path, {
    method, ...(body && { headers: { 'content-type': 'application/json' }, body: JSON.stringify(body) }),
  });
  const json = await res.json();
  if (!res.ok) throw new Error(json.error);
  return json;
}
const guarded = (fn) => async () => {
  $('auth-error').textContent = '';
  try {
    await fn();
  } catch (e) {
    $('auth-error').textContent = e.message;
  }
};

async function signIn() {
  const o = await call('POST', '/api/login/options', {});
  const got = await navigator.credentials.get({
    publicKey: {
      challenge: fromB64(o.challenge), rpId: o.rpId, userVerification: 'required',
      allowCredentials: [{ type: 'public-key', id: fromB64(o.credentialId) }],
    },
  });
  await call('POST', '/api/login', {
    id: toB64(got.rawId),
    clientDataJSON: toB64(got.response.clientDataJSON),
    authenticatorData: toB64(got.response.authenticatorData),
    signature: toB64(got.response.signature),
  });
  location.reload();
}

let challenge = '';
async function getChallenge(enrolled) {
  const c = await call('POST', '/api/enroll/challenge', { purpose: enrolled ? 'reset' : 'enroll' });
  challenge = c.challenge;
  $('command').textContent = `printf %s '${c.message}' | ssh-keygen -Y sign -f ~/.ssh/id_ed25519 -n tbgwaf-dashboard`;
}

async function register() {
  const u = await call('POST', '/api/enroll/unlock', { challenge, signature: $('signature').value });
  const made = await navigator.credentials.create({
    publicKey: {
      challenge: fromB64(u.challenge),
      rp: { id: u.rpId, name: 'tbgwaf dashboard' },
      user: { id: new TextEncoder().encode('owner'), name: 'owner', displayName: 'Owner' },
      pubKeyCredParams: [-7, -8, -257].map((alg) => ({ type: 'public-key', alg })),
      authenticatorSelection: { userVerification: 'required', residentKey: 'preferred' },
    },
  });
  await call('POST', '/api/enroll/register', {
    grant: u.grant,
    clientDataJSON: toB64(made.response.clientDataJSON),
    authenticatorData: toB64(made.response.getAuthenticatorData()),
    publicKey: toB64(made.response.getPublicKey()),
    alg: made.response.getPublicKeyAlgorithm(),
  });
  location.reload();
}

async function start() {
  $('logs-close').onclick = closeLogs;
  if (!owner) {
    $('nav').append(el('a', { href: '/owner', textContent: 'Owner sign-in' }));
    return connect();
  }
  $('nav').append(el('a', { href: '/', textContent: 'Public view' }));
  const session = await call('GET', '/api/session');
  if (session.signedIn) {
    $('nav').append(el('button', {
      textContent: 'Sign out',
      onclick: async () => { await call('POST', '/api/logout', {}); location.reload(); },
    }));
    return connect();
  }
  $('live').textContent = 'signed out';
  $('auth').hidden = false;
  $('login').hidden = !session.enrolled;
  $('setup').open = !session.enrolled;
  $('setup-title').textContent = session.enrolled ? 'Lost the passkey? Reset it' : 'Enroll the passkey';
  $('signin').onclick = guarded(signIn);
  $('challenge').onclick = guarded(() => getChallenge(session.enrolled));
  $('register').onclick = guarded(register);
}
start();
