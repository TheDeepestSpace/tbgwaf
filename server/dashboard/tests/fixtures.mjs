// Machines API answers for the tests and the local demo (demo.mjs).
const machine = (id, state, ip, room) => ({
  id, state, region: 'iad', private_ip: ip, instance_id: `01${id}`,
  config: {
    env: { TBGWAF_ROOM_SECRET: 'very-secret-room-secret' },
    metadata: room ? { tbgwaf_room: room } : {},
  },
});

export const fixtureApps = () => ({
  'tbgwaf-server': { machines: [machine('17811aaa111111', 'started', 'fdaa:0:1::2')], ips: ['66.241.124.10', '2a09:8280:1::1'] },
  'tbgwaf-rooms': {
    machines: [
      machine('28722bbb222222', 'started', 'fdaa:0:1::3', 'K7M2P'),
      machine('39633ccc333333', 'starting', 'fdaa:0:1::4', 'QX94T'),
    ],
    ips: ['66.241.124.11'],
  },
  'tbgwaf-server-pr-579': { machines: [machine('40544ddd444444', 'started', 'fdaa:0:1::5')], ips: ['66.241.124.12'] },
  'tbgwaf-rooms-pr-579': { machines: [machine('51455eee555555', 'started', 'fdaa:0:1::6', 'HB3NZ')], ips: [] },
  'tbgwaf-server-pr-581': { machines: [machine('62366fff666666', 'stopped', 'fdaa:0:1::7')], ips: ['66.241.124.13'] },
  'tbgwaf-dashboard': { machines: [machine('73277ggg777777', 'started', 'fdaa:0:1::8')], ips: ['66.241.124.14'] },
  'someone-elses-app': { machines: [machine('99999999999999', 'started', 'fdaa:0:1::9')], ips: [] },
});

export const fixtureStats = () => ({
  '17811aaa111111': { players: 1, rooms: [{ room: 'K7M2P', machine: '28722bbb222222' }, { room: 'QX94T', machine: '39633ccc333333' }] },
  '28722bbb222222': { players: 2, rooms: [{ room: 'K7M2P', players: 2, spectators: 0 }] },
  '40544ddd444444': { players: 0, rooms: [{ room: 'HB3NZ', machine: '51455eee555555' }] },
  '51455eee555555': { players: 1, rooms: [{ room: 'HB3NZ', players: 1, spectators: 0 }] },
});

export function fakeApi(apps = fixtureApps()) {
  return {
    apps,
    listApps: async () => Object.keys(apps),
    listMachines: async (app) => structuredClone(apps[app].machines),
    listIps: async (app) => apps[app].ips,
    logs: async (app, machine, token) => ({
      lines: token ? [] : [{ time: '2027-01-02T12:00:00Z', level: 'info', message: `log of ${app}/${machine}` }],
      nextToken: 'next',
    }),
  };
}
