"""A small WebSocket (RFC 6455) server and client on the standard library:
text frames, ping/pong and close. Enough for the live protocol, whose
messages are JSON text; no extensions, no compression.
"""
import base64
import hashlib
import os
import socket
import struct
import threading
import urllib.parse

GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
MAX_CLIENT_FRAME = 64 * 1024        # what a server accepts from a client
OP_CONT, OP_TEXT, OP_BINARY, OP_CLOSE, OP_PING, OP_PONG = 0x0, 0x1, 0x2, 0x8, 0x9, 0xA


class Closed(Exception):
    pass


def accept_key(key):
    return base64.b64encode(hashlib.sha1((key + GUID).encode()).digest()).decode()


def _read_exact(sock, n):
    buf = b""
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise Closed()
        buf += chunk
    return buf


def _read_head(sock, limit=16384):
    data = b""
    while b"\r\n\r\n" not in data:
        chunk = sock.recv(4096)
        if not chunk:
            raise Closed()
        data += chunk
        if len(data) > limit:
            raise Closed()
    head, rest = data.split(b"\r\n\r\n", 1)
    lines = head.decode("latin-1").split("\r\n")
    headers = {}
    for line in lines[1:]:
        if ":" in line:
            k, v = line.split(":", 1)
            headers[k.strip().lower()] = v.strip()
    return lines[0], headers, rest


class Connection:
    """One WebSocket connection, either side. send() may be called from any thread."""

    def __init__(self, sock, client, rest=b"", max_frame=None):
        self.sock = sock
        self.client = client              # a client masks what it sends
        self.rest = rest
        self.max_frame = max_frame
        self.lock = threading.Lock()
        self.open = True

    def _recv(self, n):
        if self.rest:
            out, self.rest = self.rest[:n], self.rest[n:]
            if len(out) < n:
                out += _read_exact(self.sock, n - len(out))
            return out
        return _read_exact(self.sock, n)

    def _send_frame(self, opcode, payload):
        head = bytes([0x80 | opcode])
        mask = 0x80 if self.client else 0
        n = len(payload)
        if n < 126:
            head += bytes([mask | n])
        elif n < 65536:
            head += bytes([mask | 126]) + struct.pack(">H", n)
        else:
            head += bytes([mask | 127]) + struct.pack(">Q", n)
        if self.client:
            key = os.urandom(4)
            payload = key + bytes(b ^ key[i % 4] for i, b in enumerate(payload))
        with self.lock:
            try:
                self.sock.sendall(head + payload)
            except OSError:
                self.open = False
                raise Closed()

    def send(self, text):
        self._send_frame(OP_TEXT, text.encode("utf-8"))

    def recv(self):
        """The next text message; answers pings; raises Closed at the end."""
        message = b""
        while True:
            try:
                b0, b1 = self._recv(2)
                n = b1 & 0x7F
                if n == 126:
                    n = struct.unpack(">H", self._recv(2))[0]
                elif n == 127:
                    n = struct.unpack(">Q", self._recv(8))[0]
                if self.max_frame and n + len(message) > self.max_frame:
                    raise Closed()
                key = self._recv(4) if b1 & 0x80 else None
                payload = self._recv(n) if n else b""
            except OSError:
                self.open = False
                raise Closed()
            if key:
                payload = bytes(b ^ key[i % 4] for i, b in enumerate(payload))
            opcode = b0 & 0x0F
            if opcode == OP_CLOSE:
                self.close()
                raise Closed()
            if opcode == OP_PING:
                self._send_frame(OP_PONG, payload)
                continue
            if opcode == OP_PONG:
                continue
            message += payload
            if b0 & 0x80:
                return message.decode("utf-8", "replace")

    def close(self):
        if self.open:
            self.open = False
            try:
                self._send_frame(OP_CLOSE, b"")
            except Closed:
                pass
        try:
            self.sock.close()
        except OSError:
            pass


def server_handshake(sock):
    """-> (Connection or None, path, query dict, headers). None when the
    request was not a WebSocket upgrade (the caller answers it as plain HTTP)."""
    request, headers, rest = _read_head(sock)
    parts = request.split(" ")
    target = parts[1] if len(parts) > 1 else "/"
    url = urllib.parse.urlsplit(target)
    query = {k: v[-1] for k, v in urllib.parse.parse_qs(url.query).items()}
    key = headers.get("sec-websocket-key")
    if headers.get("upgrade", "").lower() != "websocket" or not key:
        return None, url.path, query, headers
    sock.sendall(("HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                  f"Sec-WebSocket-Accept: {accept_key(key)}\r\n\r\n").encode())
    return Connection(sock, client=False, rest=rest, max_frame=MAX_CLIENT_FRAME), url.path, query, headers


def http_reply(sock, status, body, content_type="application/json"):
    data = body.encode("utf-8")
    try:
        sock.sendall((f"HTTP/1.1 {status}\r\nContent-Type: {content_type}\r\nContent-Length: {len(data)}\r\n"
                      "Connection: close\r\n\r\n").encode() + data)
    except OSError:
        pass
    sock.close()


def connect(url, timeout=30):
    """Open a client connection to ws://host:port/path."""
    u = urllib.parse.urlsplit(url)
    if u.scheme != "ws":
        raise ValueError("only ws:// URLs (put TLS in front with a proxy)")
    sock = socket.create_connection((u.hostname, u.port or 80), timeout=timeout)
    key = base64.b64encode(os.urandom(16)).decode()
    path = (u.path or "/") + (f"?{u.query}" if u.query else "")
    sock.sendall((f"GET {path} HTTP/1.1\r\nHost: {u.hostname}:{u.port or 80}\r\nUpgrade: websocket\r\n"
                  f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n").encode())
    status, headers, rest = _read_head(sock)
    if " 101 " not in status or headers.get("sec-websocket-accept") != accept_key(key):
        sock.close()
        raise Closed(f"no WebSocket at {url}: {status}")
    sock.settimeout(None)
    return Connection(sock, client=True, rest=rest)
