// Local run with made-up machines: node server/dashboard/demo.mjs
// then open http://localhost:8099 (public) or /owner. The owner page accepts a
// signature from the key in TBGWAF_DASHBOARD_OWNER_PUBKEY (default:
// ~/.ssh/id_ed25519.pub).
import { readFile } from 'node:fs/promises';
import { homedir, tmpdir } from 'node:os';
import path from 'node:path';
import { createAuth } from './auth.mjs';
import { createCollector } from './collector.mjs';
import { createDashboard } from './server.mjs';
import { fakeApi, fixtureStats } from './tests/fixtures.mjs';

const port = Number(process.env.PORT || 8099);
const origin = `http://localhost:${port}`;
const ownerPublicKey = process.env.TBGWAF_DASHBOARD_OWNER_PUBKEY ||
  await readFile(path.join(homedir(), '.ssh/id_ed25519.pub'), 'utf8');
const api = fakeApi();
const stats = fixtureStats();
const auth = await createAuth({ ownerPublicKey, origin, credentialFile: path.join(tmpdir(), 'tbgwaf-demo-passkey.json') });
const collector = createCollector({ api, statsKey: 'demo', stats: async (m) => stats[m.id] ?? {} });
(await createDashboard({ api, collector, auth, origin })).listen(port, () => console.log(origin));
