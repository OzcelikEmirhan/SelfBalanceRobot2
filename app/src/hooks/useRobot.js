import { useCallback, useEffect, useRef, useState } from 'react';
import { SPEC } from '../eval/spec.js';
import { createGloveDisplay, gloveFromLog } from '../robot/gloveLog.js';
import { createMoveReader } from '../robot/moveLog.js';

const LOG_LINES = 200, SENT_SHOWN_MS = 6000;
const EMPTY = { link: { up: false, detail: null }, packet: null, silenceS: null, received: 0, rejected: 0, lastHex: null, lastReject: null, log: [], glove: null, move: null, sent: null };
export const nowS = () => performance.now() / 1000;

/**
 * The robot, through the laptop's bridge. source: 'real' | 'sim'.
 * onPacket(t, packet), onWorld(world) and onMove(t, event) are called directly for every message.
 */
export function useRobot(source, { onPacket, onWorld, onMove }) {
  const [robot, setRobot] = useState(EMPTY);
  const handlers = useRef({ onPacket, onWorld, onMove }), socketRef = useRef(null);
  useEffect(() => { handlers.current = { onPacket, onWorld, onMove }; });

  useEffect(() => {
    let socket, retry, closed = false, lastPacketAt = null;
    const gloveDisplay = createGloveDisplay((glove) => setRobot((r) => ({ ...r, glove })));
    const readMove = createMoveReader();
    const open = () => {
      socket = new WebSocket(`${location.origin.replace(/^http/, 'ws')}/robot?source=${source}`);
      socketRef.current = socket;
      socket.onmessage = ({ data }) => {
        const message = JSON.parse(data);
        if (message.type === 'world') handlers.current.onWorld(message.world);
        else if (message.type === 'link') {
          if (!message.up) gloveDisplay.clear();
          setRobot((r) => ({ ...r, link: message, glove: message.up ? r.glove : null }));
        } else if (message.type === 'packet') {
          const t = nowS();
          lastPacketAt = t;
          handlers.current.onPacket(t, message.packet);
          setRobot((r) => ({ ...r, packet: message.packet, silenceS: 0, received: r.received + 1, lastHex: message.hex }));
        } else if (message.type === 'rejected') setRobot((r) => ({ ...r, rejected: r.rejected + 1, lastReject: message }));
        else if (message.type === 'log') {
          setRobot((r) => ({ ...r, log: [...r.log, ...message.lines].slice(-LOG_LINES) }));
          const glove = gloveFromLog(message.lines);
          if (glove) gloveDisplay.push(glove);
          for (const move of message.lines.map(readMove)) {
            if (!move) continue;
            handlers.current.onMove(nowS(), move);
            setRobot((r) => ({ ...r, move }));
          }
        } else if (message.type === 'sent') setRobot((r) => ({ ...r, sent: message }));
      };
      socket.onclose = () => {
        if (closed) return;
        setRobot((r) => ({ ...r, link: { up: false, detail: 'The laptop is not answering.' } }));
        retry = setTimeout(open, 1000);
      };
    };
    open();
    const clock = setInterval(() => { if (lastPacketAt !== null) setRobot((r) => ({ ...r, silenceS: nowS() - lastPacketAt })); }, 250);
    return () => { closed = true; gloveDisplay.clear(); clearTimeout(retry); clearInterval(clock); socket.close(); setRobot(EMPTY); };
  }, [source]);

  // The answer to an emergency stop / release stays on screen for a few seconds.
  useEffect(() => {
    if (!robot.sent) return undefined;
    const timer = setTimeout(() => setRobot((r) => (r.sent === robot.sent ? { ...r, sent: null } : r)), SENT_SHOWN_MS);
    return () => clearTimeout(timer);
  }, [robot.sent]);

  const post = useCallback((message) => {
    if (socketRef.current?.readyState !== WebSocket.OPEN) return false;
    socketRef.current.send(JSON.stringify(message));
    return true;
  }, []);
  const act = useCallback((name) => post({ act: name }), [post]);
  /** 'emergencyStop' | 'release' | 'stop', or one move { move, amount } (cm or degrees). */
  const command = useCallback((message) => {
    if (!post({ robot: message })) setRobot((r) => ({ ...r, sent: { command: message, ok: false, detail: 'Not sent: the laptop is not answering.' } }));
  }, [post]);
  const drive = useCallback((move, amount) => { setRobot((r) => ({ ...r, move: null })); command({ move, amount }); }, [command]);
  return { ...robot, live: robot.silenceS !== null && robot.silenceS <= SPEC.linkMaxGapS, act, command, drive };
}
