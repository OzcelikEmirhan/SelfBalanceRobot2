import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';
import basicSsl from '@vitejs/plugin-basic-ssl';
import tailwindcss from '@tailwindcss/vite';
import robotPlugin from './server/plugin.js';

const network = { host: '0.0.0.0', port: 5173, strictPort: true };

export default defineConfig({
  plugins: [
    react(),
    tailwindcss(),
    basicSsl(), // phones only allow camera access over HTTPS
    robotPlugin({ robotUrl: process.env.ROBOT_URL ?? 'ws://192.168.4.1:80/ws', dataDir: 'data' }),
  ],
  server: { ...network, watch: { ignored: ['**/data/**'] } },
  preview: network,
});
