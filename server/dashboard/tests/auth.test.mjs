import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import test from 'node:test';
import { createAuth } from '../auth.mjs';
import { passkey, sshKey, start } from './helpers.mjs';

test('nothing private without a passkey session', async (t) => {
  const d = await start(t);
  for (const cookie of [undefined, '__Host-tbgwaf_session=forged']) {
    const res = await d.request('GET', '/api/topology', { cookie });
    assert.equal(res.status, 401);
    assert.doesNotMatch(res.text, /fdaa|66\.241/);
    assert.equal((await d.socket('/ws/full', { cookie })).status, 401);
    const logs = '/ws/logs?app=tbgwaf-server&machine=17811aaa111111';
    assert.equal((await d.socket(logs, { cookie })).status, 401);
  }
});

test('a session opens the full view, only from our origin, until logout', async (t) => {
  const d = await start(t);
  const { cookie, response } = await d.enroll();
  assert.equal(response.status, 200);
  assert.equal((await d.request('GET', '/api/topology', { cookie })).status, 200);
  assert.equal((await d.socket('/ws/full', { cookie, from: 'https://evil.example' })).status, 401);

  const logs = await d.socket('/ws/logs?app=tbgwaf-server&machine=17811aaa111111', { cookie });
  assert.match((await logs.next()).lines[0].message, /log of tbgwaf-server/);
  assert.equal((await d.socket('/ws/logs?app=someone-elses-app&machine=99999999999999', { cookie })).status, 404);

  const live = await d.socket('/ws/full', { cookie });
  assert.ok(await live.next());
  await d.post('/api/logout', {}, { cookie });
  d.api.apps['tbgwaf-rooms'].machines = [];
  assert.equal(await live.next(), null, 'socket closed without another snapshot');
  assert.equal(await logs.next(), null);
  assert.equal((await d.request('GET', '/api/topology', { cookie })).status, 401);
});

test('enrollment is refused without a good owner signature', async (t) => {
  const d = await start(t);
  const { challenge, message } = (await d.post('/api/enroll/challenge', { purpose: 'enroll' })).json;
  const unlock = (signature, c = challenge) => d.post('/api/enroll/unlock', { challenge: c, signature });

  assert.equal((await unlock(undefined)).status, 403);
  assert.equal((await unlock('')).status, 403);
  assert.equal((await unlock('-----BEGIN SSH SIGNATURE-----\nAAAA\n-----END SSH SIGNATURE-----')).status, 403);
  const stranger = await sshKey(d.dir, 'stranger');
  assert.equal((await unlock(stranger.sign(message))).status, 403);
  assert.equal((await unlock(d.owner.sign(`${message}x`))).status, 403);
  assert.equal((await unlock(d.owner.sign(message, 'git'))).status, 403);
  // A challenge this server did not issue, even if properly signed.
  const forged = challenge.replace('enroll.', 'reset.');
  assert.equal((await unlock(d.owner.sign(`tbgwaf-dashboard ${d.origin} ${forged}`), forged)).status, 403);
  // No grant, no registration.
  const key = passkey(d.origin);
  assert.equal((await d.post('/api/enroll/register', { grant: 'guess', ...key.create('x') })).status, 403);
});

test('a challenge cannot be replayed and expires', async (t) => {
  let time = Date.now();
  const d = await start(t, { now: () => time });
  const c = (await d.post('/api/enroll/challenge', { purpose: 'enroll' })).json;
  const body = { challenge: c.challenge, signature: d.owner.sign(c.message) };
  const first = await d.post('/api/enroll/unlock', body);
  assert.equal(first.status, 200);
  const replay = await d.post('/api/enroll/unlock', body);
  assert.equal(replay.status, 403);
  assert.match(replay.json.error, /already used/);

  // The grant is single-use too.
  const key = passkey(d.origin);
  const register = { grant: first.json.grant, ...key.create(first.json.challenge) };
  assert.equal((await d.post('/api/enroll/register', register)).status, 200);
  assert.equal((await d.post('/api/enroll/register', register)).status, 403);

  const old = (await d.post('/api/enroll/challenge', { purpose: 'reset' })).json;
  time += 11 * 60_000;
  const late = await d.post('/api/enroll/unlock', { challenge: old.challenge, signature: d.owner.sign(old.message) });
  assert.match(late.json.error, /expired/);
});

test('one enrollment only; reset takes a new signature and replaces the passkey', async (t) => {
  const d = await start(t);
  // A grant obtained before the enrollment is worthless after it.
  const spare = (await d.unlock()).json;
  const { key: first, cookie } = await d.enroll();

  assert.equal((await d.post('/api/enroll/challenge', { purpose: 'enroll' })).status, 409);
  const second = passkey(d.origin);
  assert.notEqual((await d.post('/api/enroll/register', { grant: spare.grant, ...second.create(spare.challenge) })).status, 200);
  assert.equal(JSON.parse(await readFile(d.credentialFile, 'utf8')).id, first.id);

  // Survives a restart: setup stays closed.
  const again = await createAuth({ ownerPublicKey: d.owner.publicKey, origin: d.origin, credentialFile: d.credentialFile });
  assert.throws(() => again.ownerChallenge('enroll'), /already enrolled/);

  const reset = await d.enroll(second, 'reset');
  assert.equal(reset.response.status, 200);
  assert.equal((await d.request('GET', '/api/topology', { cookie })).status, 401, 'old session dropped');
  assert.equal((await d.login(first)).status, 403);
  assert.equal((await d.login(second)).status, 200);
});

test('login checks the passkey, user verification, origin and replay', async (t) => {
  const d = await start(t);
  assert.equal((await d.post('/api/login/options', {})).status, 409);
  const { key } = await d.enroll();
  const ok = await d.login(key);
  assert.equal(ok.status, 200);
  assert.equal((await d.request('GET', '/api/topology', { cookie: ok.cookie })).status, 200);

  assert.equal((await d.login(passkey(d.origin))).status, 403);
  assert.equal((await d.login(key, { flags: 0x01 })).status, 403);
  assert.equal((await d.login(key, { from: 'https://evil.example' })).status, 403);
  const o = (await d.post('/api/login/options', {})).json;
  const answer = key.get(o.challenge);
  assert.equal((await d.post('/api/login', answer)).status, 200);
  assert.equal((await d.post('/api/login', answer)).status, 403);
  assert.equal((await d.post('/api/login', key.get(o.challenge), { from: 'https://evil.example' })).status, 403);
});

test('refuses to run without an owner public key', async () => {
  for (const ownerPublicKey of ['', undefined, 'not a key']) {
    await assert.rejects(createAuth({ ownerPublicKey, origin: 'https://x.example', credentialFile: '/nonexistent' }),
      /TBGWAF_DASHBOARD_OWNER_PUBKEY/);
  }
});
