// Runs the robot bridge and the run storage inside Vite's server, in development and in preview.
import { createReadStream, statSync } from 'node:fs';
import { attachBridge, sameOrigin } from './bridge.js';
import { createStore } from './store.js';

const MAX_RECORD = 20 * 1024 * 1024;

async function readJson(request) {
  const chunks = [];
  let size = 0;
  for await (const chunk of request) {
    size += chunk.length;
    if (size > MAX_RECORD) throw new Error('Record too large.');
    chunks.push(chunk);
  }
  return JSON.parse(Buffer.concat(chunks).toString());
}

/** GET / · POST / · GET /:id · GET|PUT /:id/video */
export function runsApi(store) {
  return async (request, response) => {
    const reply = (status, body) => {
      response.statusCode = status;
      response.setHeader('Content-Type', 'application/json');
      response.setHeader('Cache-Control', 'no-store');
      response.end(JSON.stringify(body));
    };
    try {
      const [id, part] = request.url.split('?')[0].split('/').filter(Boolean);
      const { method } = request;
      if (method !== 'GET' && !sameOrigin(request)) return reply(403, { error: 'Open the app from this laptop.' });
      if (method === 'GET' && !id) return reply(200, store.list());
      if (method === 'POST' && !id) return reply(201, store.save(await readJson(request)));
      if (method === 'GET' && !part) return reply(200, store.get(id));
      if (method === 'PUT' && part === 'video') { await store.saveVideo(id, request); return reply(201, { ok: true }); }
      if (method === 'GET' && part === 'video') {
        const video = await store.video(id);
        if (!video) return reply(404, { error: 'No video was saved for this run.' });
        if (!video.intact) return reply(409, { error: 'This run or its video was altered after it was saved.' });
        // Safari only plays videos from servers that answer byte ranges.
        const { size } = statSync(video.path), range = /^bytes=(\d+)-(\d*)$/.exec(request.headers.range ?? '');
        const start = range ? Number(range[1]) : 0, end = range?.[2] ? Math.min(Number(range[2]), size - 1) : size - 1;
        if (start > end) { response.statusCode = 416; return response.end(); }
        response.statusCode = range ? 206 : 200;
        response.setHeader('Content-Type', video.type);
        response.setHeader('Accept-Ranges', 'bytes');
        response.setHeader('Content-Length', end - start + 1);
        if (range) response.setHeader('Content-Range', `bytes ${start}-${end}/${size}`);
        return createReadStream(video.path, { start, end }).on('error', () => response.destroy()).pipe(response);
      }
      return reply(404, { error: 'Not found.' });
    } catch (err) {
      return reply(err.code === 'ENOENT' ? 404 : 400, { error: err.code === 'ENOENT' ? 'Unknown run.' : err.message });
    }
  };
}

export default function robotPlugin({ robotUrl, dataDir }) {
  const configure = (server) => {
    if (server.httpServer) attachBridge(server.httpServer, { robotUrl });
    server.middlewares.use('/api/runs', runsApi(createStore(dataDir)));
  };
  return { name: 'robot-bridge', configureServer: configure, configurePreviewServer: configure };
}
