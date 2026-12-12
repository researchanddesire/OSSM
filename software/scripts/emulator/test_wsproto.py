"""The WebSocket framing used by live mode, client against server in one process."""
import json
import os
import socket
import sys
import threading
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import wsproto  # noqa: E402


class Echo(unittest.TestCase):
    def setUp(self):
        self.listener = socket.socket()
        self.listener.bind(("127.0.0.1", 0))
        self.listener.listen(1)
        self.port = self.listener.getsockname()[1]
        self.seen = {}

        def serve():
            sock, _ = self.listener.accept()
            conn, path, query, headers = wsproto.server_handshake(sock)
            self.seen.update(path=path, query=query)
            if conn is None:
                wsproto.http_reply(sock, "200 OK", "{}")
                return
            try:
                while True:
                    conn.send(conn.recv())
            except wsproto.Closed:
                pass

        self.thread = threading.Thread(target=serve, daemon=True)
        self.thread.start()

    def tearDown(self):
        self.listener.close()

    def test_text_round_trip_small_and_large(self):
        conn = wsproto.connect(f"ws://127.0.0.1:{self.port}/live?ref=staging")
        for size in (0, 5, 125, 126, 2000, 60000):
            text = json.dumps({"type": "input", "pad": "x" * size})
            conn.send(text)
            self.assertEqual(conn.recv(), text)
        conn.close()
        self.thread.join(5)
        self.assertEqual(self.seen, {"path": "/live", "query": {"ref": "staging"}})

    def test_a_frame_larger_than_the_server_accepts_closes_the_connection(self):
        conn = wsproto.connect(f"ws://127.0.0.1:{self.port}/live")
        conn.send("x" * (wsproto.MAX_CLIENT_FRAME + 1))
        with self.assertRaises(wsproto.Closed):
            conn.recv()

    def test_a_plain_http_request_is_not_a_websocket(self):
        sock = socket.create_connection(("127.0.0.1", self.port))
        sock.sendall(b"GET /health HTTP/1.1\r\nHost: x\r\n\r\n")
        reply = sock.recv(4096)
        self.assertTrue(reply.startswith(b"HTTP/1.1 200 OK"))
        self.thread.join(5)
        self.assertEqual(self.seen["path"], "/health")


class Joining(unittest.TestCase):
    def test_a_joining_client_gets_the_history_then_what_was_published_meanwhile_in_order(self):
        import serve
        sent = []
        conn = type("Conn", (), {"send": lambda self, text: sent.append(text)})()
        client = serve.Client(conn, "viewer")
        client.deliver("before it joined")       # part of the history it is sent below
        client.hold()
        client.deliver("published 1")            # while the history goes out
        conn.send("history")
        client.deliver("published 2")
        client.release()
        client.deliver("published 3")
        self.assertEqual(sent, ["history", "published 1", "published 2", "published 3"])


if __name__ == "__main__":
    unittest.main()
