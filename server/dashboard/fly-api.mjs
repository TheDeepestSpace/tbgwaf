// Read-only Fly client: GET requests only. Machines API over the private
// network (http://_api.internal:4280), logs from api.fly.io.
export function authHeader(token) {
  return token.startsWith('FlyV1 ') ? token : `Bearer ${token}`;
}

export function createFlyApi({ apiUrl = 'http://_api.internal:4280', logsUrl = 'https://api.fly.io', token, org }) {
  const get = async (base, path) => {
    const res = await fetch(base + path, {
      headers: token ? { authorization: authHeader(token) } : {},
      signal: AbortSignal.timeout(10_000),
    });
    // The body is not echoed: errors reach the browser of the owner only, but
    // there is no reason to carry API payloads around.
    if (!res.ok) throw new Error(`Fly API GET ${path.split('?')[0]}: HTTP ${res.status}`);
    return res.json();
  };
  const appPath = (app) => `/v1/apps/${encodeURIComponent(app)}`;
  return {
    async listApps() {
      const names = [];
      let cursor = '';
      for (let page = 0; page < 20; page++) {
        const q = new URLSearchParams({ org_slug: org, ...(cursor && { cursor }) });
        const body = await get(apiUrl, `/v1/apps?${q}`);
        names.push(...(body.apps ?? []).map((a) => a.name));
        if (!body.next_cursor || body.next_cursor === cursor) break;
        cursor = body.next_cursor;
      }
      return names;
    },
    listMachines: (app) => get(apiUrl, `${appPath(app)}/machines`),
    async listIps(app) {
      const body = await get(apiUrl, `${appPath(app)}/ip_assignments`);
      return (body.ips ?? []).map((i) => i.ip).filter(Boolean);
    },
    // One page of an app's logs for one machine; pass nextToken back to continue.
    async logs(app, machine, nextToken = '') {
      const q = new URLSearchParams({ instance: machine, next_token: nextToken });
      const body = await get(logsUrl, `/api/v1/apps/${encodeURIComponent(app)}/logs?${q}`);
      return {
        lines: (body.data ?? []).map(({ attributes: a = {} }) => ({
          time: a.timestamp ?? '', level: a.level ?? '', message: a.message ?? '',
        })),
        nextToken: body.meta?.next_token || nextToken,
      };
    },
  };
}
