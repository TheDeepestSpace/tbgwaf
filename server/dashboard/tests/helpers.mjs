import { execFileSync } from 'node:child_process';
import { createHash, generateKeyPairSync, randomBytes, sign } from 'node:crypto';
import { mkdtemp, readFile } from 'node:fs/promises';
import http from 'node:http';
import { tmpdir } from 'node:os';
import path from 'node:path';
import { createAuth } from '../auth.mjs';
import { createCollector } from '../collector.mjs';
import { createDashboard } from '../server.mjs';
import { fakeApi, fixtureStats } from './fixtures.mjs';

const sha256 = (data) => createHash('sha256').update(data).digest();

export async function sshKey(dir, name = 'owner') {
  const file = path.join(dir, name);
  execFileSync('ssh-keygen', ['-q', '-t', 'ed25519', '-N', '', '-f', file]);
  return {
    publicKey: (await readFile(`${file}.pub`, 'utf8')).trim(),
    sign: (message, namespace = 'tbgwaf-dashboard') =>
      execFileSync('ssh-keygen', ['-q', '-Y', 'sign', '-f', file, '-n', namespace], { input: message, stdio: ['pipe', 'pipe', 'ignore'] }).toString(),
  };
}

// A software passkey: what the browser would send.
export function passkey(origin) {
  const { publicKey, privateKey } = generateKeyPairSync('ec', { namedCurve: 'P-256' });
  const id = randomBytes(16);
  let counter = 0;
  const authData = (flags, attested = Buffer.alloc(0)) => {
    const count = Buffer.alloc(4);
    count.writeUInt32BE(++counter);
    return Buffer.concat([sha256(new URL(origin).hostname), Buffer.from([flags]), count, attested]);
  };
  const clientData = (type, challenge, from = origin) =>
    Buffer.from(JSON.stringify({ type, challenge, origin: from }));
  const b64 = (b) => b.toString('base64url');
  return {
    id: b64(id),
    create(challenge) {
      const length = Buffer.from([0, id.length]);
      return {
        clientDataJSON: b64(clientData('webauthn.create', challenge)),
        authenticatorData: b64(authData(0x45, Buffer.concat([Buffer.alloc(16), length, id]))),
        publicKey: b64(publicKey.export({ format: 'der', type: 'spki' })),
        alg: -7,
      };
    },
    get(challenge, { flags = 0x05, from } = {}) {
      const data = clientData('webauthn.get', challenge, from);
      const auth = authData(flags);
      return {
        id: b64(id),
        clientDataJSON: b64(data),
        authenticatorData: b64(auth),
        signature: b64(sign('sha256', Buffer.concat([auth, sha256(data)]), privateKey)),
      };
    },
  };
}

// A dashboard on a random port over a fake Fly API.
export async function start(t, { now } = {}) {
  const dir = await mkdtemp(path.join(tmpdir(), 'tbgwaf-dash-'));
  const owner = await sshKey(dir);
  const api = fakeApi();
  const stats = fixtureStats();
  const probe = http.createServer();
  await new Promise((r) => probe.listen(0, '127.0.0.1', r));
  const { port } = probe.address();
  await new Promise((r) => probe.close(r));
  const origin = `http://localhost:${port}`;
  const credentialFile = path.join(dir, 'passkey.json');
  const auth = await createAuth({ ownerPublicKey: owner.publicKey, origin, credentialFile, now });
  const collector = createCollector({
    api, statsKey: 'k', stats: async (m) => stats[m.id] ?? {}, intervalMs: 20, appsEveryMs: 0,
  });
  const server = await createDashboard({ api, collector, auth, origin, logIntervalMs: 20 });
  await new Promise((r) => server.listen(port, '127.0.0.1', r));
  const sockets = new Set();
  t.after(() => {
    for (const s of sockets) s.destroy();
    server.closeAllConnections();
    server.close();
  });

  const request = (method, url, { body, cookie, from = origin } = {}) => new Promise((resolve, reject) => {
    const req = http.request({
      host: '127.0.0.1', port, method, path: url,
      headers: { origin: from, 'content-type': 'application/json', ...(cookie && { cookie }) },
    }, (res) => {
      let text = '';
      res.on('data', (d) => { text += d; });
      res.on('end', () => {
        let json = null;
        try { json = JSON.parse(text); } catch { /* not JSON */ }
        resolve({ status: res.statusCode, json, text, cookie: res.headers['set-cookie']?.[0].split(';')[0] });
      });
    });
    req.on('error', reject);
    req.end(body && JSON.stringify(body));
  });

  // WebSocket client that can send a cookie. Resolves {status} if refused.
  const socket = (url, { cookie, from = origin } = {}) => new Promise((resolve, reject) => {
    const req = http.request({
      host: '127.0.0.1', port, path: url,
      headers: {
        origin: from, connection: 'Upgrade', upgrade: 'websocket', 'sec-websocket-version': '13',
        'sec-websocket-key': randomBytes(16).toString('base64'), ...(cookie && { cookie }),
      },
    });
    req.on('error', reject);
    req.on('response', (res) => resolve({ status: res.statusCode }));
    req.on('upgrade', (res, raw, head) => {
      sockets.add(raw);
      let buffer = Buffer.alloc(0);
      let closed = false;
      const queue = [];
      let wake = () => {};
      const feed = (chunk) => {
        buffer = Buffer.concat([buffer, chunk]);
        for (;;) {
          if (buffer.length < 2) return;
          let n = buffer[1] & 127;
          let at = 2;
          if (n === 126) { if (buffer.length < 4) return; n = buffer.readUInt16BE(2); at = 4; }
          if (n === 127) { if (buffer.length < 10) return; n = Number(buffer.readBigUInt64BE(2)); at = 10; }
          if (buffer.length < at + n) return;
          const opcode = buffer[0] & 15;
          if (opcode === 1) queue.push(JSON.parse(buffer.subarray(at, at + n)));
          if (opcode === 8) closed = true;
          buffer = buffer.subarray(at + n);
          wake();
        }
      };
      raw.on('data', feed);
      raw.on('close', () => { closed = true; wake(); });
      feed(head);
      // Next message matching `ok`, or null once the server closes.
      const next = async (ok = () => true) => {
        const deadline = setTimeout(() => { closed = true; wake(); }, 5000);
        try {
          for (;;) {
            while (queue.length) {
              const message = queue.shift();
              if (ok(message)) return message;
            }
            if (closed) return null;
            await new Promise((r) => { wake = r; });
          }
        } finally {
          clearTimeout(deadline);
        }
      };
      resolve({ status: 101, next });
    });
    req.end();
  });

  const post = (url, body, options) => request('POST', url, { body, ...options });

  // Owner signature -> registration grant.
  const unlock = async (purpose = 'enroll', key = owner) => {
    const c = (await post('/api/enroll/challenge', { purpose })).json;
    return post('/api/enroll/unlock', { challenge: c.challenge, signature: key.sign(c.message) });
  };
  const enroll = async (key = passkey(origin), purpose = 'enroll') => {
    const u = (await unlock(purpose)).json;
    const made = await post('/api/enroll/register', { grant: u.grant, ...key.create(u.challenge) });
    return { key, response: made, cookie: made.cookie };
  };
  const login = async (key, options) => {
    const o = (await post('/api/login/options', {})).json;
    return post('/api/login', key.get(o.challenge, options));
  };
  return { api, stats, auth, owner, dir, origin, credentialFile, request, post, socket, unlock, enroll, login };
}
