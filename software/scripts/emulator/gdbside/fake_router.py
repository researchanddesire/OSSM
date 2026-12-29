"""Wi-Fi routers, and the phone on the OSSM's setup page (GDB side), for a scenario with `routers`.

The firmware opens its setup network, takes what the phone saves, logs in and stores the network with
its own code and the Wi-Fi driver's. What is answered here is the radio: a login ends after the time
it takes, and for the reason a driver gives.

Save on the phone reaches the firmware as its web server passes it on, in the setup network's task, in
the place of one pass of the web server. The driver's events reach the Wi-Fi core in the button's
task, in the place of one look at the button.
"""
import struct

import gdb

import nvs
import world
from scenario import JOINED, STORED
from stubs import find_returns

LOGIN_MS = 4000                   # until a router lets the OSSM in, or refuses it
SEARCH_MS = 2500                  # until a network was not found
FLASH_MS = 500                    # a network the driver was given is in the flash by then
STATION = 0                       # WIFI_IF_STA
NO_NAME, CONNECTING = 0x300A, 0x3007   # ESP_ERR_WIFI_SSID, ESP_ERR_WIFI_CONN
# Why a station is off its network (wifi_err_reason_t): it left, the password was wrong, the router
# is gone, or there is no such network.
LEFT, NO_HANDSHAKE, ROUTER_GONE, NO_NETWORK = 8, 15, 200, 201
# For the arguments of the calls made from here: the end of the slow RTC memory, which the firmware
# leaves free.
SCRATCH = 0x50001F00


class Instead(gdb.Breakpoint):
    """Runs what is waiting in the place of the next calls of `function`, one for each call."""

    def __init__(self, function):
        self.waiting = []                  # (function, arguments), or a Python function
        super().__init__(f"*{find_returns(function)[0]:#x}", internal=True)
        self.enabled = False

    def add(self, function, arguments=()):
        self.waiting.append((function, arguments))
        self.enabled = True

    def stop(self):
        try:
            if self.waiting:
                self.start(*self.waiting.pop(0))
        except Exception as e:  # keep the target running
            print(f"[router] {e!r}", flush=True)
        return world.W.ended

    def start(self, function, arguments):
        if callable(function):
            function()
            return
        at = SCRATCH
        for n, argument in enumerate(arguments):
            if isinstance(argument, bytes):
                world.W.wr(at, argument)
                argument, at = at, at + (len(argument) + 3) // 4 * 4
            gdb.execute(f"set $a{10 + n} = {argument:#x}")
        gdb.execute(f"set $pc = {find_returns(function)[0]:#x}")


class Radio:
    def __init__(self, routers, flash):
        self.routers = dict(routers)       # name: password
        self.flash = flash                 # the image the emulated flash is written to
        self.on = set(self.routers)        # the ones that are switched on
        self.network = ("", "")            # the station's, in the driver
        self.login = None                  # (tick at which it ends, network)
        self.online = None                 # the network the OSSM is on
        self.stored = None                 # the one in the flash when the driver was last given one
        self.look_at = None                # when to look into the flash
        self.events = Instead("_ZN9OneButton4tickEv")
        self.web = Instead("WiFiManager::process")
        # Bench: in the place of one look at the force reading, in the console's task.
        self.console = Instead("forceLimit::consolePoll")

    # -- the driver -----------------------------------------------------------------
    def set_config(self):
        """esp_wifi_set_config(interface, config): seen here, done by the driver."""
        if world.reg("a2") == STATION:
            raw = world.W.rd(world.reg("a3"), 96)
            self.network = tuple(part.split(b"\0")[0].decode("utf-8", "replace") for part in (raw[:32], raw[32:]))
            self.look_at = world.W.tick() + FLASH_MS

    def connect(self):
        name = self.network[0]
        if not name:
            return NO_NAME
        if self.login:
            return CONNECTING
        self.login = (world.W.tick() + (LOGIN_MS if name in self.on else SEARCH_MS), self.network)
        return 0

    def disconnect(self):
        if self.login or self.online:
            self.off(LEFT)
        return 0

    # -- the scenario -----------------------------------------------------------------
    def save(self, name, password):
        """The phone's Save. A build with a join of its own gets it as setup_join::save(); in the
        others WiFiManager's handleWifiSave() leaves it to the next pass of the web server."""
        network = [name.encode() + b"\0", password.encode() + b"\0"]
        try:
            find_returns("setup_join::save")
        except (gdb.error, gdb.GdbError):
            for field, value in zip(("_ssid", "_pass"), network):
                self.web.add("_ZN6StringaSEPKc", [world.addr_of(f"wm.{field}"), value])
            self.web.add(lambda: world.W.wr(world.addr_of("wm.connect"), b"\1"))
        else:
            self.web.add("setup_join::save", network)

    def bench(self, command):
        """A line of the bench helper, as the console passes it on."""
        if command == "stack":
            self.console.add(self.stack_left)
            return
        ours = command.split()[0] in ("note", "crash", "early", "wipe")
        self.console.add("benchStartsCommand" if ours else "benchLoadCommand", [command.encode() + b"\0"])

    def stack_left(self):
        """How much of the console task's stack was never used, as FreeRTOS counts it."""
        for core in (0, 1):
            task = struct.unpack("<I", world.W.rd(world.addr_of("pxCurrentTCB") + 4 * core, 4))[0]
            head = world.W.rd(task, 96)
            at = head.find(b"serialIdentity")
            if at < 4:
                print(f"[bench] core {core}: another task, {bytes(c if 32 < c < 127 else 46 for c in head).decode()}", flush=True)
                continue
            low = struct.unpack("<I", head[at - 4:at])[0]
            stack = world.W.rd(low, 3584)
            print(f"[bench] console stack never used: {len(stack) - len(stack.lstrip(bytes([0xA5])))} of 3584", flush=True)

    def join(self, name, password):
        """WiFi.begin(name, password), as the firmware's own setup calls it."""
        for begin in ("_ZN12WiFiSTAClass5beginEPKcS1_lPKhb", "_ZN12WiFiSTAClass5beginEPKcS1_iPKhb"):
            try:
                find_returns(begin)
            except (gdb.error, gdb.GdbError):
                continue
            self.console.add(begin, [world.addr_of("WiFi"), name.encode() + b"\0", password.encode() + b"\0", 0, 0, 1])
            return
        raise gdb.GdbError("no WiFi.begin")

    def switch(self, name, on):
        (self.on.add if on else self.on.discard)(name)
        if not on and self.online and self.online[0] == name:
            self.off(ROUTER_GONE)

    # -- time -----------------------------------------------------------------------------
    def step(self, now):
        if self.login and now >= self.login[0]:
            self.end_login(self.login[1])
        if self.look_at and now >= self.look_at:
            self.look_at = None
            self.look_into_flash()
        for calls in (self.events, self.web, self.console):
            if calls.enabled != bool(calls.waiting):
                calls.enabled = bool(calls.waiting)

    def end_login(self, network):
        name, password = network
        if name in self.on and password == self.routers[name]:
            self.login, self.online = None, network
            world.W.script.milestone(world.W, JOINED)
            self.report("WIFI_EVENT", 4, bytes(64))                 # WIFI_EVENT_STA_CONNECTED
            self.report("IP_EVENT", 0, struct.pack("<IIIIII", 0, 0, 0x0200000A, 0x00FFFFFF, 0x0100000A, 1))
            return
        refused = name in self.on
        world.W.event("the router refuses the login" if refused else "no such network")
        self.off(NO_HANDSHAKE if refused else NO_NETWORK)

    def off(self, reason):
        self.login = self.online = None
        event = bytearray(64)
        event[world.field_offset("wifi_event_sta_disconnected_t", "reason", 39)] = reason
        self.report("WIFI_EVENT", 5, bytes(event))                   # WIFI_EVENT_STA_DISCONNECTED

    def report(self, base, event, data):
        """The driver's event, as the core gets it."""
        base = int(gdb.parse_and_eval(f"(long){base}")) & 0xFFFFFFFF
        self.events.add("_ZL17_arduino_event_cbPvPKciS_", [0, base, event, data])

    def look_into_flash(self):
        stored = nvs.station_network(self.flash)
        if stored == self.stored:
            return
        self.stored = stored
        if stored and self.routers.get(stored[0]) == stored[1]:
            world.W.script.milestone(world.W, STORED)
        elif stored:
            world.W.event(f"stored: {stored[0]}, with a password that does not work")


def install(routers, flash):
    radio = Radio(routers, flash)
    for name, answers in (("set_config", False), ("connect", True), ("disconnect", True)):
        start, returns = find_returns(f"esp_wifi_{name}")
        world.Hook(start + 3, getattr(radio, name), returns[-1] if answers else None, f"esp_wifi_{name}")
    world.W.radio = radio
