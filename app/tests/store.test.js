import test from 'node:test';
import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import { mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { createServer } from 'node:http';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { createStore } from '../server/store.js';
import { runsApi } from '../server/plugin.js';
import { sameOrigin } from '../server/bridge.js';
import { createRunRecorder } from '../src/eval/runRecorder.js';

const video = Buffer.from('not really a video');
function balanceRecord({ boxOn = true } = {}) {
  const r = createRunRecorder({ task: { id: 'static-balance' }, startT: 0, commandsAvailable: false, meta: { robot: 'sim' } });
  for (let i = 0; i <= 300; i++) {
    r.addFrame(i / 10, { u: 1, w: 0, heading: 0, frontGap: 0.5, headingError: 0, inApproach: false });
    if (i % 10 === 0) r.addPacket(i / 10, { tilt: 0.2, battery: 12, charging: false });
  }
  return { ...r.finish(30, 'completed'), boxOnRobot: boxOn, video: { type: 'video/mp4', sha256: createHash('sha256').update(video).digest('hex') } };
}

async function withServer(fn) {
  const dir = mkdtempSync(join(tmpdir(), 'runs-'));
  const server = createServer((req, res) => { req.url = req.url.replace('/api/runs', '') || '/'; runsApi(createStore(dir))(req, res); });
  await new Promise((resolve) => server.listen(0, '127.0.0.1', resolve));
  const origin = `http://127.0.0.1:${server.address().port}`;
  const call = (path, options = {}) => fetch(`${origin}/api/runs${path}`, { ...options, headers: { origin, ...options.headers } });
  try { await fn({ dir, call }); } finally { server.close(); server.closeAllConnections(); rmSync(dir, { recursive: true }); }
}

test('the laptop decides the verdict itself and signs it', () => withServer(async ({ call }) => {
  const claimed = { ...balanceRecord({ boxOn: false }), result: { status: 'passed' } };
  const run = await (await call('', { method: 'POST', body: JSON.stringify(claimed) })).json();
  assert.equal(run.result.status, 'failed');
  const [listed] = await (await call('')).json();
  assert.deepEqual([listed.id, listed.status, listed.intact, listed.robot], [run.id, 'failed', true, 'sim']);
}));

test('editing a saved run is detected, even when data and verdict agree', () => withServer(async ({ dir, call }) => {
  const failed = await (await call('', { method: 'POST', body: JSON.stringify(balanceRecord({ boxOn: false })) })).json();
  const passed = await (await call('', { method: 'POST', body: JSON.stringify(balanceRecord()) })).json();
  assert.equal(passed.result.status, 'passed');
  const file = join(dir, `${failed.id}.json`);
  const forged = { ...JSON.parse(readFileSync(file)), record: passed.record, result: passed.result };
  writeFileSync(file, JSON.stringify(forged));
  const runs = await (await call('')).json();
  assert.equal(runs.find((r) => r.id === failed.id).intact, false);
  assert.equal(runs.find((r) => r.id === passed.id).intact, true);
}));

test('a video must match its run, is stored once, plays by byte range, and altering it is detected', () => withServer(async ({ dir, call }) => {
  const { id } = await (await call('', { method: 'POST', body: JSON.stringify(balanceRecord()) })).json();
  assert.equal((await call(`/${id}/video`)).status, 404);
  assert.equal((await call(`/${id}/video`, { method: 'PUT', body: 'another video' })).status, 400);
  assert.equal((await call(`/${id}/video`, { method: 'PUT', body: video })).status, 201);
  assert.equal((await call(`/${id}/video`, { method: 'PUT', body: video })).status, 400);
  const part = await call(`/${id}/video`, { headers: { range: 'bytes=4-9' } });
  assert.equal(part.status, 206);
  assert.equal(await part.text(), 'really');
  writeFileSync(join(dir, `${id}.mp4`), 'swapped');
  assert.equal((await call(`/${id}/video`)).status, 409);
}));

test('HTTP/2 requests, which carry :authority instead of Host, count as same-origin', () => {
  assert.equal(sameOrigin({ headers: { origin: 'https://10.0.0.2:5173', ':authority': '10.0.0.2:5173' } }), true);
  assert.equal(sameOrigin({ headers: { origin: 'https://example.com', ':authority': '10.0.0.2:5173' } }), false);
});

test('other websites, unknown runs and paths outside the folder are refused', () => withServer(async ({ call }) => {
  assert.equal((await call('', { method: 'POST', body: '{}', headers: { origin: 'https://example.com' } })).status, 403);
  assert.equal((await call('', { method: 'POST', body: '{}' })).status, 400);
  assert.equal((await call('/2026-01-01T00-00-00-000Z-charging')).status, 404);
  assert.equal((await call('/..%2Fpackage')).status, 400);
}));
