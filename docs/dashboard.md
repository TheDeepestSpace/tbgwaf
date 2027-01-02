# Infrastructure dashboard

`https://tbgwaf-dashboard.fly.dev`: prod and every PR preview as blocks
(lobby, room machines, the links between them), updating live.

| page | who | shows |
| --- | --- | --- |
| `/` | anyone | roles, machine states, prod vs preview, player counts |
| `/owner` | the one enrolled passkey | also app names, machine ids, room codes, regions, private and public IPs, logs |

The public view is built server-side from an allow-list (`redact()` in
`server/dashboard/topology.mjs`), so the rest never reaches that browser.

![public view](dashboard/public.png)
![owner view](dashboard/owner.png)

(Screenshots are of made-up machines: `node server/dashboard/demo.mjs`.)

## Setup (once)

1. Add the **repository secret** `TBGWAF_DASHBOARD_OWNER_PUBKEY` (Settings ->
   Secrets and variables -> Actions): the single line in your public key file,
   e.g. `~/.ssh/id_ed25519.pub` (`ssh-ed25519 AAAA... comment`). No key yet:
   `ssh-keygen -t ed25519`. The private key stays with you.
2. Push to master (or run "Deploy game server (Fly.io)" on master). Without the
   secret the `dashboard` job fails and nothing is deployed.
3. Enroll the passkey below, soon: until then the dashboard has none, although
   only your private key can add one.

## Enroll the passkey

1. Open `/owner`, press **Get a challenge**.
2. Run the command it shows on the machine with your key:
   `printf %s '<message>' | ssh-keygen -Y sign -f ~/.ssh/id_ed25519 -n tbgwaf-dashboard`
3. Paste the whole `-----BEGIN SSH SIGNATURE-----` block, press **Register
   passkey** and follow the browser.

A challenge works once, for 10 minutes, on this dashboard only. After one
enrollment setup is closed. Sessions last 12 hours and end on a restart or
deploy.

## Reset (lost or replaced passkey)

On `/owner` (signed out) open **Lost the passkey? Reset it** and repeat the
same steps. The reset challenge is different from the enrollment one and needs
a fresh signature; the old passkey works until the new one is registered, then
it and every session are dropped.

Lost the private key too: change the secret, redeploy, then reset with the new
key.

## How it works

* `server/dashboard/` (Node, no dependencies) on its own app with a 1 GB volume
  holding the passkey's public half. Deployed from master only, so PR code
  never runs with its token.
* Machines and IPs: Fly Machines API over the private network, polled every
  3 s while a page is open (Fly has no event stream), pushed over WebSocket.
* Player counts: `GET /internal/stats` on each started lobby and room machine,
  over the private network (does not wake stopped previews). The credential is
  per app, derived in CI from the org token (`TBGWAF_STATS_TOKEN`). `–` means
  unknown: booting, or a preview not redeployed since the endpoint exists.
* Logs: Fly's `api.fly.io/api/v1/apps/<app>/logs`, owner only.
* Fly token: a **read-only** org token (1 year), created by the deploy job. To
  rotate it, or when it expires:
  `fly secrets unset -a tbgwaf-dashboard TBGWAF_DASHBOARD_FLY_TOKEN`, then
  re-run the deploy. Read-only still reads machine configs, which for room
  machines include the room secret and the Jev key; the dashboard drops them,
  but treat its token as sensitive.

Tests: `npm run test:dashboard`; the stats endpoint is in `room_tests`.
