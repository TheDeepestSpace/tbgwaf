// Minimal RFC 6455 server side: the dashboard only pushes text; from the
// client it needs close and ping.
import { createHash } from 'node:crypto';

export function frame(opcode, payload) {
  const n = payload.length;
  const head = n < 126 ? Buffer.from([0x80 | opcode, n])
    : n < 65536 ? Buffer.from([0x80 | opcode, 126, n >> 8, n & 255])
      : Buffer.alloc(10);
  if (n >= 65536) {
    head[0] = 0x80 | opcode;
    head[1] = 127;
    head.writeBigUInt64BE(BigInt(n), 2);
  }
  return Buffer.concat([head, payload]);
}

// Completes the upgrade and returns {send(object), close(), onClose(fn)}.
export function accept(req, socket) {
  const key = req.headers['sec-websocket-key'];
  if (!key) {
    socket.destroy();
    return null;
  }
  const answer = createHash('sha1').update(`${key}258EAFA5-E914-47DA-95CA-C5AB0DC85B11`).digest('base64');
  socket.write('HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n' +
    `Sec-WebSocket-Accept: ${answer}\r\n\r\n`);
  const closers = [];
  let closed = false;
  const close = () => {
    if (closed) return;
    closed = true;
    clearInterval(ping);
    socket.end(frame(8, Buffer.alloc(0)));
    for (const fn of closers) fn();
  };
  const ping = setInterval(() => socket.write(frame(9, Buffer.alloc(0))), 30_000);
  socket.on('data', (data) => {
    // Clients send only small control frames; anything large is not ours.
    if (data.length > 1024 || (data[0] & 0x0f) === 8) close();
  });
  socket.on('error', close);
  socket.on('close', close);
  socket.on('end', close);
  return {
    send(message) {
      if (closed) return;
      // A reader that stopped reading is dropped, not buffered forever.
      if (socket.writableLength > 4 << 20) return close();
      socket.write(frame(1, Buffer.from(JSON.stringify(message))));
    },
    close,
    onClose: (fn) => closers.push(fn),
  };
}
