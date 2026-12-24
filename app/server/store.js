// Finished runs on the laptop's disk (§5.2: stored with a video, the measured values and the
// decision, in a form that cannot later be altered). The laptop evaluates the recorded data itself,
// then signs data + result with a private key that never leaves it. Editing a saved file breaks the
// signature. Saved runs are never overwritten. Someone who controls this laptop still has the key.
import { createHash, generateKeyPairSync, createPrivateKey, createPublicKey, sign, verify } from 'node:crypto';
import { createReadStream, createWriteStream, existsSync, mkdirSync, readFileSync, readdirSync, renameSync, rmSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { Transform } from 'node:stream';
import { pipeline } from 'node:stream/promises';
import { evaluateRun } from '../src/eval/evaluateRun.js';
import { taskById } from '../src/eval/spec.js';

const ID = /^[0-9TZ-]+-[a-z-]+$/;

/** JSON with sorted keys, so the signature does not depend on key order. */
export function canonicalJson(value) {
  if (Array.isArray(value)) return `[${value.map(canonicalJson).join(',')}]`;
  if (value && typeof value === 'object') return `{${Object.keys(value).sort().filter((k) => value[k] !== undefined).map((k) => `${JSON.stringify(k)}:${canonicalJson(value[k])}`).join(',')}}`;
  return JSON.stringify(value ?? null);
}

const VIDEO_TYPES = { 'video/mp4': 'mp4', 'video/webm': 'webm' };

export function createStore(dir) {
  mkdirSync(dir, { recursive: true });
  const keyFile = join(dir, 'signing-key.pem');
  if (!existsSync(keyFile)) writeFileSync(keyFile, generateKeyPairSync('ed25519').privateKey.export({ type: 'pkcs8', format: 'pem' }), { mode: 0o600 });
  const privateKey = createPrivateKey(readFileSync(keyFile)), publicKey = createPublicKey(privateKey);
  const payload = ({ id, savedAt, record, result }) => Buffer.from(canonicalJson({ id, savedAt, record, result }));
  const file = (id) => { if (!ID.test(id)) throw new Error('Unknown run.'); return join(dir, `${id}.json`); };
  const videoFile = (run) => (run.record.video ? join(dir, `${run.id}.${VIDEO_TYPES[run.record.video.type]}`) : null);

  const store = {
    save(record) {
      if (!taskById(record?.task?.id) || !Array.isArray(record.frames) || !Array.isArray(record.packets) || !Number.isFinite(record.durationS)) throw new Error('Not a run record.');
      if (record.video && (!Object.hasOwn(VIDEO_TYPES, record.video.type) || !/^[0-9a-f]{64}$/.test(record.video.sha256))) throw new Error('Unsupported video.');
      const savedAt = new Date().toISOString();
      const run = { id: `${savedAt.replace(/[:.]/g, '-')}-${record.task.id}`, savedAt, record, result: evaluateRun(record) };
      run.signature = sign(null, payload(run), privateKey).toString('base64');
      writeFileSync(file(run.id), JSON.stringify(run), { flag: 'wx' });
      return run;
    },
    get(id) {
      const run = JSON.parse(readFileSync(file(id), 'utf8'));
      let intact = false;
      try { intact = run.id === id && verify(null, payload(run), publicKey, Buffer.from(run.signature, 'base64')); } catch { /* malformed = altered */ }
      return { ...run, intact };
    },
    list() {
      return readdirSync(dir).filter((name) => name.endsWith('.json')).sort().reverse().map((name) => {
        const id = name.slice(0, -5);
        try {
          const { savedAt, record, result, intact } = store.get(id);
          return { id, savedAt, task: record.task, durationS: record.durationS, status: result.status, points: result.points, robot: record.meta?.robot, intact, video: Boolean(record.video) && existsSync(videoFile({ id, record })) };
        } catch { return { id, intact: false }; }
      });
    },
    /** The video must match the hash that was signed with the run, and can be saved only once. */
    async saveVideo(id, stream) {
      const run = store.get(id), target = videoFile(run);
      if (!run.intact || !target || existsSync(target)) throw new Error('This run does not accept a video.');
      const hash = createHash('sha256'), partial = `${target}.${process.hrtime.bigint()}.part`;
      try {
        await pipeline(stream, new Transform({ transform(chunk, _encoding, done) { hash.update(chunk); done(null, chunk); } }), createWriteStream(partial));
        if (hash.digest('hex') !== run.record.video.sha256) throw new Error('The video does not match the run.');
        renameSync(partial, target);
      } finally { rmSync(partial, { force: true }); }
    },
    async video(id) {
      const run = store.get(id), path = videoFile(run);
      if (!path || !existsSync(path)) return null;
      const hash = createHash('sha256');
      for await (const chunk of createReadStream(path)) hash.update(chunk);
      return { path, type: run.record.video.type, intact: run.intact && hash.digest('hex') === run.record.video.sha256 };
    },
  };
  return store;
}
