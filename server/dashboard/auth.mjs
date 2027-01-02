// Owner-only login: one passkey (WebAuthn), and registering it is unlocked by
// a signature from the owner's private key over a challenge from this server
// (`ssh-keygen -Y sign -n tbgwaf-dashboard`). See docs/dashboard.md.
import { execFile } from 'node:child_process';
import { createHash, createHmac, createPublicKey, randomBytes, timingSafeEqual, verify } from 'node:crypto';
import { mkdtemp, readFile, rename, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import path from 'node:path';

export const NAMESPACE = 'tbgwaf-dashboard';
const CHALLENGE_MS = 10 * 60_000;
export const SESSION_MS = 12 * 3600_000;
const ALGS = { [-7]: 'sha256', [-8]: null, [-257]: 'sha256' };  // ES256, Ed25519, RS256

export class Refused extends Error {
  constructor(message, status = 403) {
    super(message);
    this.status = status;
  }
}

const sha256 = (data) => createHash('sha256').update(data).digest();
const fromB64 = (s) => {
  if (typeof s !== 'string' || !s) throw new Refused('missing field', 400);
  return Buffer.from(s, 'base64url');
};

// ssh-keygen does the signature check, so no signature parsing happens here.
export async function verifySshSignature(ownerPublicKey, message, signature) {
  const dir = await mkdtemp(path.join(tmpdir(), 'tbgwaf-sig-'));
  try {
    const signers = path.join(dir, 'allowed_signers');
    const sigFile = path.join(dir, 'challenge.sig');
    await writeFile(signers, `owner namespaces="${NAMESPACE}" ${ownerPublicKey.trim()}\n`);
    await writeFile(sigFile, `${signature.replace(/\r/g, '').trim()}\n`);
    return await new Promise((resolve) => {
      const child = execFile('ssh-keygen',
        ['-Y', 'verify', '-f', signers, '-I', 'owner', '-n', NAMESPACE, '-s', sigFile],
        { timeout: 10_000 }, (error) => resolve(!error));
      child.stdin.on('error', () => {});
      child.stdin.end(message);
    });
  } finally {
    await rm(dir, { recursive: true, force: true });
  }
}

export async function createAuth({ ownerPublicKey, origin, credentialFile, now = Date.now }) {
  if (!/^(ssh-|ecdsa-|sk-)\S+ [A-Za-z0-9+/=]+/.test(ownerPublicKey?.trim() ?? '')) {
    throw new Error('TBGWAF_DASHBOARD_OWNER_PUBKEY must be one OpenSSH public key line ' +
      '(the content of ~/.ssh/id_ed25519.pub); refusing to start without it');
  }
  const rpId = new URL(origin).hostname;
  // Per process: a restart voids every outstanding challenge and session.
  const key = randomBytes(32);
  const used = new Map();      // consumed challenge -> expiry
  const grants = new Map();    // registration grant -> {expires, challenge, reset}
  const sessions = new Map();  // session id -> expiry
  let verifying = 0;

  let credential = null;
  try {
    credential = JSON.parse(await readFile(credentialFile, 'utf8'));
  } catch (e) {
    // Anything but "not there yet" must not read as "nobody enrolled".
    if (e.code !== 'ENOENT') throw e;
  }

  // Atomic: a half-written file would lock the owner out.
  let saving = Promise.resolve();
  const save = (next) => (saving = saving.catch(() => {}).then(async () => {
    await writeFile(`${credentialFile}.tmp`, JSON.stringify(next), { mode: 0o600 });
    await rename(`${credentialFile}.tmp`, credentialFile);
  }));

  const mac = (s) => createHmac('sha256', key).update(s).digest('base64url');
  const sweep = () => {
    for (const map of [used, sessions]) for (const [k, t] of map) if (t <= now()) map.delete(k);
    for (const [k, g] of grants) if (g.expires <= now()) grants.delete(k);
  };

  // A stateless challenge: "<purpose>.<expires>.<random>.<mac>", so asking for
  // one costs the server nothing and cannot push anyone else's out.
  function issue(purpose) {
    const body = `${purpose}.${now() + CHALLENGE_MS}.${randomBytes(18).toString('base64url')}`;
    return `${body}.${mac(body)}`;
  }
  function check(challenge, purposes) {
    sweep();
    const parts = String(challenge).split('.');
    const [purpose, expires, , tag] = parts;
    const expected = Buffer.from(mac(parts.slice(0, 3).join('.')));
    if (parts.length !== 4 || tag.length !== expected.length || !timingSafeEqual(Buffer.from(tag), expected)) {
      throw new Refused('unknown challenge');
    }
    if (!purposes.includes(purpose)) throw new Refused('challenge is for something else');
    if (Number(expires) <= now()) throw new Refused('challenge expired');
    if (used.has(challenge)) throw new Refused('challenge already used');
    return { purpose, expires: Number(expires) };
  }
  // What the owner signs. It names the origin, so a signature made for one
  // deployment is worthless on another.
  const signedMessage = (challenge) => `${NAMESPACE} ${origin} ${challenge}`;

  function checkClient(clientDataJSON, type, challenge) {
    let data;
    try {
      data = JSON.parse(clientDataJSON.toString('utf8'));
    } catch {
      throw new Refused('bad client data', 400);
    }
    const expected = Buffer.from(challenge).toString('base64url');
    if (data.type !== type || data.challenge !== expected || data.origin !== origin) {
      throw new Refused('client data does not match');
    }
  }
  function checkAuthData(authData) {
    if (authData.length < 37 || !authData.subarray(0, 32).equals(sha256(rpId))) {
      throw new Refused('passkey is for another site');
    }
    const flags = authData[32];
    if (!(flags & 0x01) || !(flags & 0x04)) throw new Refused('user verification required');
    return authData.readUInt32BE(33);
  }
  function newSession() {
    const id = randomBytes(32).toString('base64url');
    sessions.set(id, now() + SESSION_MS);
    return id;
  }
  const requireEnrollable = (purpose) => {
    if (purpose === 'enroll' && credential) throw new Refused('a passkey is already enrolled; setup is closed', 409);
  };

  return {
    get enrolled() { return Boolean(credential); },
    rpId,

    // purpose "enroll" (first passkey) or "reset" (replace it).
    ownerChallenge(purpose) {
      if (purpose !== 'enroll' && purpose !== 'reset') throw new Refused('unknown purpose', 400);
      requireEnrollable(purpose);
      const challenge = issue(purpose);
      return { challenge, message: signedMessage(challenge) };
    },

    // Owner signature -> a one-time grant to register a passkey.
    async unlock({ challenge, signature }) {
      const { purpose, expires } = check(challenge, ['enroll', 'reset']);
      requireEnrollable(purpose);
      if (typeof signature !== 'string' || !signature.includes('BEGIN SSH SIGNATURE')) {
        throw new Refused('a signature from the owner key is required');
      }
      if (verifying >= 2) throw new Refused('busy, try again', 429);
      verifying++;
      try {
        if (!(await verifySshSignature(ownerPublicKey, signedMessage(challenge), signature))) {
          throw new Refused('bad signature');
        }
      } finally {
        verifying--;
      }
      if (used.has(challenge)) throw new Refused('challenge already used');
      used.set(challenge, expires);
      const grant = randomBytes(32).toString('base64url');
      const creation = issue('create');
      grants.set(grant, { expires: now() + CHALLENGE_MS, challenge: creation, reset: purpose === 'reset' });
      return { grant, rpId, challenge: Buffer.from(creation).toString('base64url') };
    },

    async register({ grant, clientDataJSON, authenticatorData, publicKey, alg }) {
      sweep();
      const g = grants.get(grant);
      if (!g) throw new Refused('registration is not unlocked');
      grants.delete(grant);
      requireEnrollable(g.reset ? 'reset' : 'enroll');
      check(g.challenge, ['create']);
      checkClient(fromB64(clientDataJSON), 'webauthn.create', g.challenge);
      const authData = fromB64(authenticatorData);
      const signCount = checkAuthData(authData);
      if (!(authData[32] & 0x40) || authData.length < 55) throw new Refused('no credential in the answer', 400);
      const idLength = authData.readUInt16BE(53);
      const id = authData.subarray(55, 55 + idLength);
      if (!idLength || id.length !== idLength) throw new Refused('bad credential id', 400);
      if (!Object.hasOwn(ALGS, alg)) throw new Refused('unsupported key type', 400);
      const spki = fromB64(publicKey);
      createPublicKey({ key: spki, format: 'der', type: 'spki' });  // Throws if unusable.
      const next = { id: id.toString('base64url'), publicKey: spki.toString('base64url'), alg, signCount };
      // Taken before the write, so a concurrent enrollment is already refused.
      const previous = credential;
      credential = next;
      try {
        await save(next);
      } catch (e) {
        credential = previous;
        throw e;
      }
      sessions.clear();
      grants.clear();
      return newSession();
    },

    loginOptions() {
      if (!credential) throw new Refused('no passkey enrolled yet', 409);
      return {
        rpId,
        credentialId: credential.id,
        challenge: Buffer.from(issue('login')).toString('base64url'),
      };
    },

    async login({ id, clientDataJSON, authenticatorData, signature }) {
      if (!credential || id !== credential.id) throw new Refused('unknown passkey');
      const clientData = fromB64(clientDataJSON);
      let challenge = '';
      try {
        challenge = Buffer.from(JSON.parse(clientData.toString('utf8')).challenge, 'base64url').toString();
      } catch {
        throw new Refused('bad client data', 400);
      }
      const { expires } = check(challenge, ['login']);
      checkClient(clientData, 'webauthn.get', challenge);
      const authData = fromB64(authenticatorData);
      const signCount = checkAuthData(authData);
      const ok = verify(ALGS[credential.alg], Buffer.concat([authData, sha256(clientData)]),
        createPublicKey({ key: Buffer.from(credential.publicKey, 'base64url'), format: 'der', type: 'spki' }),
        fromB64(signature));
      if (!ok) throw new Refused('bad passkey signature');
      if ((signCount || credential.signCount) && signCount <= credential.signCount) {
        throw new Refused('passkey counter went backwards');
      }
      used.set(challenge, expires);
      credential.signCount = signCount;
      await save(credential);
      return newSession();
    },

    valid: (session) => Boolean(session) && (sessions.get(session) ?? 0) > now(),
    logout: (session) => sessions.delete(session),
  };
}
