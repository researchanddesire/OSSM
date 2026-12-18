"""Live mode: `ossm_emu.py serve` boots the firmware in the modelled world and
speaks the `rad-live/1` protocol (`ossm-live/1` under its shared name) over WebSocket; `ossm_emu.py client` is a
test client. See README.md ("Live mode").

One session at a time. The first client drives (its input is applied); later
clients watch. The server holds no credentials and needs no outbound network.
"""
import json
import os
import re
import socket
import threading
import time

import emulator
import pack
import runfile
import wsproto

LIVE_SCHEMA = "rad-live/1"
REF_RX = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._/-]{0,99}$")
TASKS_EVERY_S = 5.0


class LiveSession:
    """One boot of the firmware with a live link to the world inside GDB."""

    def __init__(self, server, info, flash, scenario, scenario_text):
        self.server, self.info = server, info
        self.scenario, self.scenario_text = scenario, scenario_text
        args = server.args
        stacks = not args.no_stacks
        self.recorder = ["world"] + (["stacks"] if stacks or args.tasks else []) + (["heap"] if args.tasks else [])
        self.raw = os.path.join(server.out, "raw", f"live-{time.strftime('%Y%m%d-%H%M%S')}")
        self.listener = socket.socket()
        self.listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.listener.bind(("127.0.0.1", 0))
        self.listener.listen(1)
        self.link = None
        self.link_lock = threading.Lock()
        self.backlog = []                 # every message sent so far, for clients that join later
        self.latest_tasks = None
        self.lock = threading.Lock()
        self.ended = threading.Event()
        self.end_message = None
        self.millis_offset = pack.MILLIS_OFFSET
        self.last_uptime = None
        self.speed = None
        self.needles = server.cli.needles_of(server.cli.firmware_dirs_of(info))
        self.session = emulator.Session(
            server.tools, flash, info["elf"], self.raw, scenario=scenario, end_tick=0, wall_s=args.wall_s,
            stacks=stacks, heap=args.tasks, icount=not args.no_icount, seed=args.seed, gdb_port=args.gdb_port,
            live={"host": "127.0.0.1", "port": self.listener.getsockname()[1]})

    def hello(self, role):
        versions = emulator.tool_versions(self.server.tools)
        versions.update({"tools": emulator.tooling_revision(),
                         "icount": self.server.cli.icount_text(self.server.args),
                         "seed": self.server.args.seed, "recorder": self.recorder,
                         "start": self.server.cli.start_kind(self.server.args, self.scenario)})
        source = {k: self.info[k] for k in ("repo", "ref", "sha", "env", "dirty", "elf_sha256", "build")
                  if k in self.info}
        return {"type": "hello", "schema": LIVE_SCHEMA, "product": runfile.PRODUCT, "source": source, "emulator": versions,
                "speed": self.speed, "role": role,
                "scenario": {"id": self.scenario["id"], "name": self.scenario["name"]} if self.scenario else None}

    def start(self):
        self.session.start()
        threading.Thread(target=self._bridge, daemon=True).start()
        threading.Thread(target=self._serial, daemon=True).start()
        if "stacks" in self.recorder:
            threading.Thread(target=self._tasks, daemon=True).start()
        return self

    # -- to the clients ----------------------------------------------------------
    def publish(self, message):
        text = json.dumps(message, separators=(",", ":"))
        with self.lock:                   # held while it is sent: see join()
            if message["type"] not in ("tasks", "speed", "paused"):
                self.backlog.append(text)
            elif message["type"] == "tasks":
                self.latest_tasks = text
            self.server.broadcast(text)

    def join(self, client):
        """What a client that joins now must be sent first. From here on, what is published waits
        in the client's queue until that has gone out, so it gets every message once, in order."""
        with self.lock:
            client.hold()
            return (list(self.backlog) + ([self.latest_tasks] if self.latest_tasks else [])
                    + ([self.end_message] if self.end_message else []))

    def _translate(self, r):
        k, t = r.get("k"), r.get("t", 0)
        if k == "m":
            return {"type": "rec", "k": "motion", "v": [t, r["x"], r["cur"], r["knob"]]}
        if k == "f":
            return {"type": "frame", "t": t, "oled": r["b"]}
        if k == "s":
            return {"type": "rec", "k": "settings", "v": [t, r["speed"], r["stroke"], r["sensation"], r["depth"]]}
        if k == "e":
            return {"type": "rec", "k": "events", "v": {"t": t, "msg": r["msg"]}}
        if k == "n":
            return {"type": "rec", "k": "enc", "v": [t, r["pos"]]}
        if k == "b":
            return {"type": "rec", "k": "button", "v": [t, r["v"]]}
        if k == "r":
            return {"type": "rec", "k": "ram", "v": [t, r["free"]]}
        if k == "c":
            return {"type": "rec", "k": "chapters", "v": [r["name"], t]}
        if k == "v":
            self.speed = r["speed"]
            return {"type": "speed", "t": t, "speed": r["speed"], "wall": r["wall"]}
        if k == "paused":
            return {"type": "paused", "t": t, "v": r["v"]}
        if k == "err":
            return {"type": "error", "msg": r["msg"]}
        if k == "h" and self.last_uptime is not None and abs(t - self.last_uptime - self.millis_offset) < 3000:
            self.millis_offset = t - self.last_uptime
        return None

    def _bridge(self):
        """Records from the world inside GDB, as they are written."""
        self.listener.settimeout(120)
        try:
            link, _ = self.listener.accept()
        except OSError:
            self.session.stop()
            self._finish("the emulator did not start")
            return
        with self.link_lock:
            self.link = link
        reason, buf = "the emulator stopped", b""
        while True:
            try:
                chunk = link.recv(65536)
            except OSError:
                chunk = b""
            if not chunk:
                break
            buf += chunk
            *lines, buf = buf.split(b"\n")
            for line in lines:
                try:
                    r = json.loads(line)
                except ValueError:
                    continue
                if r.get("k") == "bye":
                    reason = r.get("reason", reason)
                elif r.get("k") == "saved":
                    threading.Thread(target=self._save, daemon=True).start()
                else:
                    message = self._translate(r)
                    if message:
                        self.publish(message)
        self._finish(reason)

    def _serial(self):
        """The firmware's own log lines and RAD_HEALTH figures, as it prints them."""
        path = os.path.join(self.raw, "serial.log")
        pos, last_ms, sched, tail = 0, 0, False, ""
        while not self.ended.is_set():
            time.sleep(0.25)
            try:
                with open(path, errors="replace") as f:
                    f.seek(pos)
                    chunk = f.read()
                    pos = f.tell()
            except OSError:
                continue
            *lines, tail = (tail + chunk).split("\n")
            for line in lines:
                line = line.rstrip()
                if line.startswith("RAD_HEALTH "):
                    try:
                        h = json.loads(line[11:])
                        last_ms = self.last_uptime = h["uptime_ms"]
                        if "ram_free" in h:
                            self.publish({"type": "rec", "k": "health", "v": [
                                h["uptime_ms"] + self.millis_offset, h["ram_free"], h["ram_largest"], h["ram_min"]]})
                    except (ValueError, KeyError):
                        pass
                    continue
                if "Starting scheduler on APP CPU" in line:
                    sched = True
                    continue
                m = re.match(r"\[\s*(\d+)\]\[([EWI])\]\[([^\]]+)\] [^:]*\(\): (.*)", line)
                row = None
                if m:
                    last_ms = int(m.group(1))
                    row = [last_ms + self.millis_offset, m.group(2), m.group(3).split(":")[0], m.group(4)[:160]]
                else:
                    m = re.match(r"([EWI]) \((\d+)\) ([^:]+): (.*)", line)
                    if m and sched and not m.group(4).startswith("queue free spaces"):
                        row = [last_ms + self.millis_offset, m.group(1), m.group(3), m.group(4)[:160]]
                if row:
                    row, _ = runfile.scrub(row, self.needles)
                    self.publish({"type": "rec", "k": "log", "v": row})

    def _tasks(self):
        """With the task recorder on: the task table so far, every few seconds."""
        while not self.ended.wait(TASKS_EVERY_S):
            try:
                d, _ = pack.pack_run(self.raw)
            except (OSError, ValueError, KeyError, IndexError):
                continue
            if d["tasks"]:
                self.publish({"type": "tasks", "v": d["tasks"], "grid": d["grid"], "heap": d["heap"],
                              "heap_total": d["heap_total"], "failures": d["failures"]})

    # -- from the driving client -------------------------------------------------
    def send(self, message):
        with self.link_lock:
            if self.link is None:
                return False
            try:
                self.link.sendall((json.dumps(message, separators=(",", ":")) + "\n").encode())
                return True
            except OSError:
                return False

    def pack(self, result=None):
        result = result or {"outcome": "saved while running", "finished": False}
        return self.server.cli.finish_run(self.raw, self.info, self.server.tools, self.server.args,
                                          self.scenario, self.scenario_text, self.recorder, result, mode="live")

    def _save(self):
        try:
            run = self.pack()
        except Exception as e:      # a half-written record must not end the session
            self.publish({"type": "error", "msg": f"could not save: {e}"})
            return
        name = self.server.write(run)
        self.server.broadcast(json.dumps({"type": "saved", "file": name, "run": run}, separators=(",", ":")))

    def stop(self):
        if not self.send({"type": "control", "op": "stop"}):
            self.session.stop()

    def _finish(self, reason):
        if self.ended.is_set():
            return
        result = self.session.wait(margin_s=30)
        self.ended.set()
        self.listener.close()
        message = {"type": "end", "reason": result.get("outcome", reason)}
        try:
            run = self.pack(result)
            message["file"] = self.server.write(run)
            message["run"] = run
        except Exception as e:
            message["error"] = f"the session could not be packed: {e}"
        with self.lock:
            self.end_message = json.dumps(message, separators=(",", ":"))
            self.server.broadcast(self.end_message)
        self.server.session_ended(self)


class Client:
    """A connection, its role, and where it is in joining a session."""

    def __init__(self, conn, role):
        self.conn, self.role = conn, role
        self.live = False                 # it has been sent everything from before it joined
        self.queue = None                 # while that is being sent: what was published meanwhile
        self.lock = threading.Lock()

    def hold(self):
        with self.lock:
            self.live, self.queue = False, []

    def deliver(self, text):
        with self.lock:
            if self.queue is not None:
                self.queue.append(text)
            elif self.live:
                self.conn.send(text)

    def release(self):
        with self.lock:
            queue, self.queue = self.queue or [], None
            for text in queue:
                self.conn.send(text)
            self.live = True


class LiveServer:
    def __init__(self, args, cli):
        self.args, self.cli = args, cli
        self.tools = emulator.find_tools()
        self.out = args.out or os.path.join(emulator.home(), "live")
        os.makedirs(self.out, exist_ok=True)
        self.clients = []                 # Client
        self.lock = threading.Lock()
        self.session = None
        self.starting = threading.Lock()
        self.done = threading.Event()
        self.scenario, self.scenario_text = cli.load_scenario(args.scenario) if args.scenario else (None, "")

    # -- sessions ----------------------------------------------------------------
    def start_session(self, ref=None, notify=None):
        """Boot `ref` (default: the server's --ref or --build). Builds it first when needed."""
        with self.starting:
            if self.session and not self.session.ended.is_set():
                if ref in (None, self.session.info.get("ref"), self.session.info["sha"], self.session.info["sha"][:7]):
                    return self.session
                self.session.stop()
                self.session.ended.wait(90)
            args = self.args
            if ref:
                args = type(args)(**{**vars(args), "ref": ref, "build": None})
            if notify:
                notify({"type": "status", "msg": f"preparing {ref or args.ref or args.build or 'HEAD'}"})
            info = self.cli.get_build(args)
            primed = self.cli.start_kind(args, self.scenario) == "normal"
            flash = self.cli.builder.prime(info["dir"]) if primed else info["flash"]
            self.session = LiveSession(self, info, flash, self.scenario, self.scenario_text).start()
            print(f"session started: {info['sha'][:12]} ({'+'.join(self.session.recorder)}), raw files in "
                  f"{self.session.raw}", flush=True)
            return self.session

    def session_ended(self, session):
        print(f"session ended: {json.loads(session.end_message).get('reason')}", flush=True)
        if self.args.once:
            self.done.set()

    def write(self, run):
        name = f"live-{run['source'].get('sha', '')[:7]}-{time.strftime('%Y%m%d-%H%M%S')}{runfile.RUN_SUFFIX}"
        runfile.write_run(run, os.path.join(self.out, name))
        return name

    # -- clients -----------------------------------------------------------------
    def broadcast(self, text):
        with self.lock:
            clients = list(self.clients)
        for client in clients:
            try:
                client.deliver(text)
            except wsproto.Closed:
                self.drop(client.conn)

    def has_driver(self, other_than):
        with self.lock:
            return any(c.role == "driver" and c.conn is not other_than for c in self.clients)

    def drop(self, conn):
        with self.lock:
            self.clients = [c for c in self.clients if c.conn is not conn]
            if self.clients and not any(c.role == "driver" for c in self.clients):
                self.clients[0].role = "driver"      # the longest-connected watcher takes over
                promoted = self.clients[0].conn
            else:
                promoted = None
        conn.close()
        if promoted:
            try:
                promoted.send(json.dumps({"type": "role", "role": "driver"}))
            except wsproto.Closed:
                pass

    def handle(self, sock, addr):
        try:
            sock.settimeout(30)
            conn, path, query, headers = wsproto.server_handshake(sock)
            sock.settimeout(None)
        except (wsproto.Closed, OSError, ValueError):
            sock.close()
            return
        if conn is None:
            s = self.session
            wsproto.http_reply(sock, "200 OK", json.dumps({
                "service": "ossm-emulator", "schema": LIVE_SCHEMA, "product": runfile.PRODUCT, "path": "/live",
                "session": None if not s or s.ended.is_set() else {"sha": s.info["sha"], "speed": s.speed},
                "clients": len(self.clients)}))
            return
        origin = headers.get("origin")
        if path != "/live" or (self.args.token and query.get("token") != self.args.token) or (
                self.args.origin and origin not in self.args.origin):
            conn.send(json.dumps({"type": "error", "msg": "not allowed"}))
            conn.close()
            return
        ref = query.get("ref")
        if ref and not REF_RX.match(ref):
            conn.send(json.dumps({"type": "error", "msg": "ref is not a branch, tag or commit name"}))
            conn.close()
            return
        with self.lock:
            client = Client(conn, "viewer" if any(c.role == "driver" for c in self.clients) else "driver")
            self.clients.append(client)
        try:
            running = self.session and not self.session.ended.is_set()
            if client.role == "driver" and (ref or not running):
                session = self.start_session(ref, notify=lambda m: conn.send(json.dumps(m)))
            else:
                session = self.session
                if session is None:       # the driver's commit is still being prepared: watch from its start
                    conn.send(json.dumps({"type": "status", "msg": "waiting for the session to start"}))
                    while self.session is None and self.has_driver(conn):
                        time.sleep(0.5)
                    session = self.session
                if session is None:
                    conn.send(json.dumps({"type": "error", "msg": "no session is running"}))
                    return
            before = session.join(client)
            conn.send(json.dumps(session.hello(client.role), separators=(",", ":")))
            for text in before:
                conn.send(text)
            client.release()
            while True:
                text = conn.recv()
                try:
                    msg = json.loads(text)
                except ValueError:
                    conn.send(json.dumps({"type": "error", "msg": "not JSON"}))
                    continue
                if not isinstance(msg, dict) or msg.get("type") not in ("input", "control"):
                    conn.send(json.dumps({"type": "error", "msg": "type is input or control"}))
                elif client.role != "driver":
                    conn.send(json.dumps({"type": "error", "msg": "another client drives this session"}))
                elif self.session is None or not self.session.send(msg):
                    conn.send(json.dumps({"type": "error", "msg": "no session is running"}))
        except (wsproto.Closed, OSError):
            pass
        except SystemExit as e:           # the build failed
            try:
                conn.send(json.dumps({"type": "error", "msg": str(e)}))
            except wsproto.Closed:
                pass
        finally:
            self.drop(conn)

    def run(self):
        listener = socket.socket()
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind((self.args.host, self.args.port))
        listener.listen(8)
        listener.settimeout(0.5)
        print(f"live mode on ws://{self.args.host}:{self.args.port}/live", flush=True)
        if not self.args.wait_client:
            self.start_session()
        try:
            while not self.done.is_set():
                try:
                    sock, addr = listener.accept()
                except socket.timeout:
                    continue
                threading.Thread(target=self.handle, args=(sock, addr), daemon=True).start()
            time.sleep(1.0)               # let the last messages out
        except KeyboardInterrupt:
            pass
        finally:
            listener.close()
            if self.session and not self.session.ended.is_set():
                self.session.stop()
                self.session.ended.wait(90)
        return 0


def main(args, cli):
    if not hasattr(cli, "builder"):
        raise SystemExit("serve is started through ossm_emu.py")
    return LiveServer(args, cli).run()


# ---------------------------------------------------------------- test client ----
DEMO = [
    # (wait for this event, then this many firmware ms later, message)
    ("menu", 300, {"type": "input", "encoder": 6}),
    (None, 300, {"type": "input", "button": "press"}),
    ("stroke engine", 500, {"type": "input", "encoder": 60}),
    (None, 300, {"type": "input", "encoder": 60}),
    (None, 300, {"type": "input", "knob": 40}),
    (None, 6000, {"type": "input", "knob": 70}),
    (None, 5000, {"type": "input", "knob": 0}),
    (None, 2000, {"type": "input", "button": "long"}),
    (None, 4000, {"type": "control", "op": "stop"}),
]


def client_main(args):
    """Connect, print what the server sends, send scripted input, report speed
    and how long an input takes to show up in the stream."""
    conn = wsproto.connect(args.url)
    counts, speeds, lat, sent = {}, [], [], {}
    state = {"homed": False, "events": [], "t": 0, "end": None, "frames": 0}
    out = (lambda *a: None) if args.quiet else print
    stop_at = time.time() + args.seconds
    # --script waits in wall seconds, the demo in firmware milliseconds (it must not depend on the speed)
    script = [(None, float(s), m) for s, m in json.loads(args.script)] if args.script else (DEMO if args.demo else [])
    firmware_time = not args.script
    lock = threading.Lock()

    def send(msg):
        key = "enc" if "encoder" in msg else "button" if "button" in msg else None
        if key:
            sent[key] = time.time()
        out(f"-> {json.dumps(msg)}")
        conn.send(json.dumps(msg))

    def now():
        return state["t"] if firmware_time else time.time()

    def play():
        base = now()
        for wait_for, delay, msg in script:
            if wait_for:
                while time.time() < stop_at and not state["end"]:
                    with lock:
                        seen = [e for e in state["events"] if e == wait_for]
                        ok = bool(seen) and (wait_for != "menu" or state["homed"])
                    if ok:
                        break
                    time.sleep(0.05)
                base = now()
            while now() < base + delay and not state["end"] and time.time() < stop_at:
                time.sleep(0.02)
            base = now()
            if state["end"] or time.time() > stop_at:
                return
            try:
                send(msg)
            except wsproto.Closed:
                return

    threading.Thread(target=play, daemon=True).start()
    try:
        while time.time() < stop_at:
            msg = json.loads(conn.recv())
            kind = msg["type"]
            counts[kind if kind != "rec" else f"rec:{msg['k']}"] = counts.get(
                kind if kind != "rec" else f"rec:{msg['k']}", 0) + 1
            t = msg.get("t")
            if kind == "rec":
                t = msg["v"]["t"] if isinstance(msg["v"], dict) else msg["v"][0] if msg["k"] != "chapters" else None
            if isinstance(t, (int, float)) and t > state["t"]:
                state["t"] = t
            if kind == "hello":
                out(f"hello: {msg['source'].get('sha', '')[:12]} as {msg['role']}, recorder {msg['emulator']['recorder']}, "
                    f"icount {msg['emulator']['icount']}")
            elif kind == "rec" and msg["k"] == "events":
                with lock:
                    if msg["v"]["msg"] == "homing pass 2":
                        state["homed"] = True
                    state["events"] = state["events"] + [msg["v"]["msg"]] if (
                        msg["v"]["msg"] != "menu" or state["homed"]) else state["events"]
                out(f"   {msg['v']['t'] / 1000:8.3f}s {msg['v']['msg']}")
            elif kind == "rec" and msg["k"] in sent:
                lat.append((msg["k"], round((time.time() - sent.pop(msg["k"])) * 1000)))
            elif kind == "speed":
                speeds.append(msg["speed"])
            elif kind in ("error", "status", "saved", "role"):
                out(f"   {kind}: {msg.get('msg') or msg.get('file') or msg.get('role')}")
            elif kind == "end":
                state["end"] = msg
                break
    except wsproto.Closed:
        pass
    conn.close()
    end = state["end"] or {}
    print(f"messages: {dict(sorted(counts.items()))}")
    if speeds:
        mid = sorted(speeds)[len(speeds) // 2]
        print(f"speed: median {mid} firmware ms per wall second (min {min(speeds)}, max {max(speeds)}, "
              f"{len(speeds)} s sampled)")
    if lat:
        print("input to stream (wall ms): " + ", ".join(f"{k} {ms}" for k, ms in lat))
    if end:
        run = end.get("run")
        print(f"end: {end.get('reason')}" + (f", verdict {run['summary']['verdict']}, "
                                              f"{run['summary']['duration_ms'] / 1000:.1f} s firmware" if run else ""))
        if run and args.save:
            runfile.write_run(run, args.save)
            print(f"saved {args.save}")
    return 0
