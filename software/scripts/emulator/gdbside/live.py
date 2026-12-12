"""Live mode, GDB side: a line-delimited JSON link to `ossm_emu.py serve`.

The world sends every record it writes; the server sends the client's input
and control messages. Nothing here uses threads: the link is polled from the
world's stepper hook, which runs every few firmware milliseconds.
"""
import json
import select
import socket
import time


class Bridge:
    def __init__(self, host, port):
        self.sock = socket.create_connection((host, port), timeout=10)
        self.sock.settimeout(None)
        self.inbuf = b""
        self.outbuf = []
        self.paused = False
        self.closed = False
        self.saves = 0

    # -- to the server -----------------------------------------------------------
    def sink(self, record):
        self.outbuf.append(json.dumps(record, separators=(",", ":")))
        if len(self.outbuf) >= 64:
            self.flush()

    def flush(self):
        if self.outbuf and not self.closed:
            data = ("\n".join(self.outbuf) + "\n").encode()
            self.outbuf = []
            try:
                self.sock.sendall(data)
            except OSError:
                self.closed = True

    # -- from the server ---------------------------------------------------------
    def _lines(self, timeout):
        if self.closed:
            return []
        try:
            ready, _, _ = select.select([self.sock], [], [], timeout)
            if not ready:
                return []
            chunk = self.sock.recv(65536)
        except OSError:
            chunk = b""
        if not chunk:
            self.closed = True
            return []
        self.inbuf += chunk
        *lines, self.inbuf = self.inbuf.split(b"\n")
        out = []
        for line in lines:
            try:
                out.append(json.loads(line))
            except ValueError:
                pass
        return out

    def _handle(self, player, w, now, msg):
        kind = msg.get("type")
        if kind == "input":
            err = player.live_input(w, now, msg)
            if err:
                self.sink({"k": "err", "t": now, "msg": err})
        elif kind == "control":
            op = msg.get("op")
            if op == "pause":
                self.paused = True
            elif op == "resume":
                self.paused = False
            elif op == "stop":
                self.paused = False
                w.end("stopped by the client")
            elif op == "save":
                # The server packs what is on disk; make sure it is all there.
                w.out.flush()
                self.saves += 1
                self.sink({"k": "saved", "t": now, "n": self.saves})

    def poll(self, player, w, now):
        self.flush()
        for msg in self._lines(0):
            self._handle(player, w, now, msg)
        if self.paused:
            self.sink({"k": "paused", "t": now, "v": 1})
            self.flush()
            while self.paused and not self.closed and not w.ended:
                for msg in self._lines(0.2):
                    self._handle(player, w, now, msg)
                self.flush()
                if w.wall_deadline and time.time() > w.wall_deadline:
                    w.end("wall time limit")
            self.sink({"k": "paused", "t": now, "v": 0})
            w.speed_wall, w.speed_tick = time.time(), now
        if self.closed:
            w.end("the server went away")

    def close(self, reason):
        self.sink({"k": "bye", "reason": reason})
        self.flush()
        try:
            self.sock.close()
        except OSError:
            pass
