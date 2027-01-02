import assert from 'node:assert/strict';
import test from 'node:test';
import { createCollector } from '../collector.mjs';
import { createFlyApi } from '../fly-api.mjs';
import { buildTopology, redact, statsToken, toStats } from '../topology.mjs';
import { fakeApi, fixtureApps, fixtureStats } from './fixtures.mjs';
import { start } from './helpers.mjs';

const topology = () => buildTopology(new Map(Object.entries(fixtureApps())),
  new Map(Object.entries(fixtureStats()).map(([id, s]) => [id, toStats(s)])));
const group = (t, key) => t.groups.find((g) => g.key === key);
const machine = (t, id) => t.groups.flatMap((g) => g.machines).find((m) => m.id === id);

test('builds prod and preview groups from Machines API answers', () => {
  const t = topology();
  assert.deepEqual(t.groups.map((g) => g.key), ['prod', 'pr-579', 'pr-581', 'dashboard']);
  assert.deepEqual(group(t, 'prod').machines.map((m) => [m.role, m.state, m.room, m.players]), [
    ['room', 'started', 'K7M2P', 2], ['room', 'starting', 'QX94T', null], ['lobby', 'started', '', 1],
  ]);
  assert.deepEqual(group(t, 'pr-579').machines.map((m) => m.app), ['tbgwaf-rooms-pr-579', 'tbgwaf-server-pr-579']);
  assert.equal(machine(t, '17811aaa111111').privateIp, 'fdaa:0:1::2');
  assert.equal(machine(t, '17811aaa111111').region, 'iad');
  assert.deepEqual(group(t, 'prod').apps[1].publicIps, ['66.241.124.10', '2a09:8280:1::1']);
  const json = JSON.stringify(t);
  assert.doesNotMatch(json, /someone-elses-app|very-secret/, 'other apps and machine env never appear');
});

test('rooms played inside the lobby are counted there', () => {
  const t = buildTopology(new Map([['tbgwaf-server-pr-7', { machines: [{ id: 'a', state: 'started' }] }]]),
    new Map([['a', toStats({ players: 3, rooms: [{ room: 'Z', players: 2, spectators: 1 }] })]]));
  assert.deepEqual(group(t, 'pr-7').inProcessRooms, [{ room: 'Z', players: 2, spectators: 1 }]);
  assert.equal(group(t, 'pr-7').machines[0].players, 3);
});

test('the public view has no IPs, ids, room codes, app names or logs', async (t) => {
  const leaks = (json) => {
    const full = topology();
    const secrets = full.groups.flatMap((g) => [
      ...g.apps.flatMap((a) => [a.name, ...a.publicIps]),
      ...g.machines.flatMap((m) => [m.id, m.privateIp, m.room, m.region]),
    ]).filter(Boolean);
    return [...secrets.filter((s) => json.includes(s)), ...(json.match(/fdaa|\d+\.\d+\.\d+\.\d+|log of|secret/g) ?? [])];
  };
  const view = redact(topology());
  assert.deepEqual(leaks(JSON.stringify(view)), []);
  assert.deepEqual(group(view, 'prod').machines.map((m) => [m.role, m.state, m.players]),
    [['room', 'started', 2], ['room', 'starting', null], ['lobby', 'started', 1]]);

  // As served, with nobody signed in.
  const d = await start(t);
  const socket = await d.socket('/ws/public');
  const pushed = await socket.next();
  assert.deepEqual(leaks(JSON.stringify(pushed)), []);
  assert.equal(pushed.groups.length, 4);
  const served = await d.request('GET', '/api/public/topology');
  assert.equal(served.status, 200);
  assert.deepEqual(leaks(served.text), []);
  assert.equal((await d.socket('/ws/logs?app=tbgwaf-server&machine=17811aaa111111')).status, 401);
});

test('machines appear and disappear live, and counts update', async (t) => {
  const d = await start(t);
  const { cookie } = await d.enroll();
  const socket = await d.socket('/ws/full', { cookie });
  const open = await d.socket('/ws/public');
  assert.ok(await socket.next((m) => machine(m, '28722bbb222222')));

  d.api.apps['tbgwaf-rooms'].machines.push({ id: 'new1', state: 'created', private_ip: 'fdaa::1' });
  const added = await socket.next((m) => machine(m, 'new1'));
  assert.equal(machine(added, 'new1').state, 'created');
  assert.ok(await open.next((m) => group(m, 'prod').machines.length === 4));

  d.api.apps['tbgwaf-rooms'].machines.pop();
  assert.ok(await socket.next((m) => !machine(m, 'new1')));
  assert.ok(await open.next((m) => group(m, 'prod').machines.length === 3));

  d.stats['28722bbb222222'] = { players: 1, rooms: [] };
  assert.ok(await socket.next((m) => machine(m, '28722bbb222222').players === 1));

  // A whole preview app appearing and going away.
  d.api.apps['tbgwaf-server-pr-600'] = { machines: [{ id: 'p600', state: 'started' }], ips: [] };
  assert.ok(await socket.next((m) => group(m, 'pr-600')));
  delete d.api.apps['tbgwaf-server-pr-600'];
  assert.ok(await socket.next((m) => !group(m, 'pr-600')));
});

test('a failed machine list keeps the last answer, marked stale', async () => {
  const api = fakeApi();
  const collector = createCollector({ api, statsKey: '' });
  await collector.refresh();
  api.listMachines = async () => { throw new Error('HTTP 429'); };
  const t = await collector.refresh();
  assert.ok(machine(t, '28722bbb222222'));
  assert.ok(group(t, 'prod').apps.every((a) => a.stale));
});

test('asks only running machines for counts, with a per-app token', async () => {
  const asked = new Map();
  const collector = createCollector({ api: fakeApi(), statsKey: 'k', stats: async (m, token) => asked.set(m.id, token) });
  await collector.refresh();
  assert.ok(!asked.has('62366fff666666'), 'stopped preview');
  assert.ok(!asked.has('73277ggg777777'), 'the dashboard itself');
  assert.equal(asked.get('28722bbb222222'), asked.get('17811aaa111111'), 'rooms use their lobby token');
  assert.notEqual(asked.get('40544ddd444444'), asked.get('17811aaa111111'));
  // The value server-deploy.yml computes with openssl.
  assert.equal(statsToken('key', 'tbgwaf-rooms-pr-5'), statsToken('key', 'tbgwaf-server-pr-5'));
});

test('Fly client sends only GETs with the token', async (t) => {
  const seen = [];
  const answers = {
    '/v1/apps': { apps: [{ name: 'tbgwaf-server' }] },
    '/v1/apps/tbgwaf-server/machines': [{ id: 'a' }],
    '/v1/apps/tbgwaf-server/ip_assignments': { ips: [{ ip: '1.2.3.4' }] },
    '/api/v1/apps/tbgwaf-server/logs': { data: [{ attributes: { timestamp: 't', level: 'info', message: 'hi' } }], meta: { next_token: '9' } },
  };
  t.mock.method(globalThis, 'fetch', async (url, options) => {
    seen.push([options.method ?? 'GET', options.headers.authorization]);
    return Response.json(answers[new URL(url).pathname]);
  });
  const api = createFlyApi({ apiUrl: 'http://api.test', logsUrl: 'http://logs.test', token: 'FlyV1 ro', org: 'tbgwaf' });
  assert.deepEqual(await api.listApps(), ['tbgwaf-server']);
  assert.deepEqual(await api.listMachines('tbgwaf-server'), [{ id: 'a' }]);
  assert.deepEqual(await api.listIps('tbgwaf-server'), ['1.2.3.4']);
  assert.deepEqual(await api.logs('tbgwaf-server', 'a'), { lines: [{ time: 't', level: 'info', message: 'hi' }], nextToken: '9' });
  assert.deepEqual(seen, Array(4).fill(['GET', 'FlyV1 ro']));
});
