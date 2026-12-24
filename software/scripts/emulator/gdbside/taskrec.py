"""Per-task recorder that runs beside world.py: how deep each task's stack is,
which task each core is running, when tasks are born and die, which
allocations fail and, with heap=True, who owns which heap block.

Two levels:
  stacks (heap=False)  task life cycle, states, stack depth and high water,
                       CPU samples, failed allocations, the 1 Hz heap walk.
                       Cheap: no breakpoint on the allocator.
  heap   (heap=True)   also every malloc, realloc and free with its owning
                       task and a backtrace. About doubles the run time.

Nothing is added to the firmware image. Records go to tasks.jsonl:
  H   heap table          {heaps: [[handle, start, end, caps0, caps1, caps2]]}
  a   alloc               {t, c, o: owner tcb, h, n: size, p: ptr, bt}
  r   realloc             {t, c, o, h, n, p, old, bt}
  x   free                {t, p}
  af  allocation failed   {t, o, n, caps, fn, bt}
  tc  task created        {t, tcb, name, stack, prio, core, lo, by}
  tf  task create failed  {t, name, stack, prio, rc, by, bt}
  td  task deleted        {t, tcb, hwm, by}
  ts  task sample, 10 Hz  {t, s: [[tcb, state, stack_used]]}
        state: 0 running, 1 ready, 2 blocked (timeout), 3 waiting (no
        timeout), 4 suspended, 5 deleted (waiting for the idle task)
  hw  stack high water    {t, s: [[tcb, never_used_bytes]]}   1 Hz
  hp  internal heap walk  {t, heaps: [[handle, free, largest, free_blocks]]}  1 Hz
  c   CPU samples         {t, c0: {tcb: n}, c1: {tcb: n}}   per 100 ms
        Each breakpoint stop samples the core that did not stop.
"""
import json
import struct

import gdb

import world
from stubs import find_returns
from world import Hook, addr_of, reg

BT_DEPTH = 8
FILL = 0xA5
# TCB_t offsets (ptype/o TCB_t, ESP-IDF 4.4); replaced from the ELF's debug info in install()
T_TOP, T_STATE_CONT, T_EVENT_CONT, T_PRIO, T_STACK, T_NAME, T_CORE, T_END = 0, 24, 44, 48, 52, 56, 72, 76
T_NOTIFY = 340
TCB_SIZE = 344
MALLOC_CAP_8BIT, MALLOC_CAP_INTERNAL = 0x4, 0x800

SAMPLE_MS, HWM_MS, WALK_MS, CPU_MS = 100, 1000, 1000, 100


class TaskRec:
    def __init__(self, out_dir):
        self.inf = gdb.selected_inferior()
        self.out = open(f"{out_dir}/tasks.jsonl", "w")
        self.cur_addr = addr_of("pxCurrentTCB")
        self.pending = {}
        self.live = {}          # tcb -> {lo, end, name, hwm}
        self.last_free = {}
        self.seq = 0
        self.cpu = [{}, {}]
        self.cpu_bucket = 0
        self.next_sample = 0
        self.next_hwm = 0
        self.next_walk = 0
        self.counts = {}
        self.pcs = set()        # every backtrace address, for symbols.json
        lists = {}
        ready = gdb.parse_and_eval("'tasks.c'::pxReadyTasksLists")
        for i in range(int(ready.type.range()[1]) + 1):
            lists[int(ready[i].address)] = 1
        for name in ("xDelayedTaskList1", "xDelayedTaskList2"):
            lists[addr_of(f"'tasks.c'::{name}")] = 2
        pend = gdb.parse_and_eval("'tasks.c'::xPendingReadyList")
        for i in range(2):
            lists[int(pend[i].address)] = 1
        lists[addr_of("'tasks.c'::xSuspendedTaskList")] = 4
        lists[addr_of("'tasks.c'::xTasksWaitingTermination")] = 5
        self.lists = lists
        self.heaps = []
        self.heap_table()

    # -- plumbing ---------------------------------------------------------
    def tick(self):
        return world.W.tick()

    def firmware_restarted(self):
        """Every task ended with the restart; the new ones may get the same addresses."""
        for tcb, task in list(self.live.items()):
            self.emit("td", t=world.W.tick_base, tcb=tcb, hwm=task.get("hwm"), by=0)
        self.live.clear()
        self.pending.clear()
        self.last_free.clear()
        self.cpu = [{}, {}]

    def rd(self, addr, n):
        return bytes(self.inf.read_memory(addr, n))

    def emit(self, kind, **kw):
        kw["k"] = kind
        self.seq += 1
        self.counts[kind] = self.counts.get(kind, 0) + 1
        self.out.write(json.dumps(kw, separators=(",", ":")) + "\n")

    def core(self):
        return gdb.selected_thread().num - 1

    def current(self):
        return struct.unpack("<II", self.rd(self.cur_addr, 8))

    def backtrace(self, depth=BT_DEPTH):
        pcs = []
        try:
            f = gdb.newest_frame()
            while f is not None and len(pcs) < depth:
                pcs.append(f.pc() & 0xFFFFFFFF)
                f = f.older()
        except gdb.error:
            pass
        self.pcs.update(pcs)
        return pcs

    def symbols(self):
        """{address: [function, file:line]} for every backtrace address
        recorded (the return address minus one for callers, as addr2line is used)."""
        out = {}
        for pc in self.pcs:
            for a in (pc, pc - 1):
                fn, loc = "??", "??:0"
                try:
                    block = gdb.block_for_pc(a)
                    while block is not None and block.function is None:
                        block = block.superblock
                    if block is not None:
                        fn = block.function.print_name
                    sal = gdb.find_pc_line(a)
                    if sal.symtab is not None:
                        loc = f"{sal.symtab.filename}:{sal.line}"
                except (gdb.error, RuntimeError):
                    pass
                out[str(a)] = [fn, loc]
        return out

    def heap_table(self):
        heaps = []
        node = gdb.parse_and_eval("registered_heaps")["slh_first"]
        ctl_t = gdb.lookup_type("control_t").pointer()
        while int(node) != 0:
            h = node.dereference()
            mh = h["heap"].cast(gdb.lookup_type("struct multi_heap_info").pointer())
            caps = [int(h["caps"][i]) for i in range(3)]
            heaps.append({
                "handle": int(h["heap"]), "start": int(h["start"]), "end": int(h["end"]), "caps": caps,
                "pool": int(mh["heap_data"]) + int(mh["heap_data"].cast(ctl_t)["size"]),
                "internal": bool((caps[0] | caps[1] | caps[2]) & MALLOC_CAP_INTERNAL
                                 and (caps[0] | caps[1] | caps[2]) & MALLOC_CAP_8BIT),
            })
            node = h["next"]["sle_next"]
        if [h["handle"] for h in heaps] != [h["handle"] for h in self.heaps]:
            self.emit("H", t=self.tick(), heaps=[[h["handle"], h["start"], h["end"]] + h["caps"] for h in heaps])
        self.heaps = heaps

    # -- every stop: sample the other core ----------------------------------
    def on_stop(self):
        try:
            hit = self.core()
            cur = self.current()
            other = 1 - hit
            tcb = cur[other]
            d = self.cpu[other]
            d[tcb] = d.get(tcb, 0) + 1
        except gdb.error:
            pass

    # -- periodic samples (called from the world's manageSteppers hook) -----
    def periodic(self, now):
        if now >= self.cpu_bucket + CPU_MS:
            if any(self.cpu):
                self.emit("c", t=self.cpu_bucket, c0=self.cpu[0], c1=self.cpu[1])
            self.cpu = [{}, {}]
            self.cpu_bucket = now - now % CPU_MS
        if now >= self.next_sample:
            self.next_sample = now + SAMPLE_MS
            self.sample_tasks(now)
        if now >= self.next_hwm:
            self.next_hwm = now + HWM_MS
            self.sample_hwm(now)
        if now >= self.next_walk:
            self.next_walk = now + WALK_MS
            self.walk_heaps(now)

    def sample_tasks(self, now):
        cur = self.current()
        hit = self.core()
        sp_hit = reg("a1")
        rows = []
        for tcb, info in list(self.live.items()):
            try:
                raw = self.rd(tcb, TCB_SIZE)
            except gdb.error:
                continue
            top = struct.unpack_from("<I", raw, T_TOP)[0]
            cont = struct.unpack_from("<I", raw, T_STATE_CONT)[0]
            evc = struct.unpack_from("<I", raw, T_EVENT_CONT)[0]
            end = struct.unpack_from("<I", raw, T_END)[0] + 4
            if tcb == cur[0] or tcb == cur[1]:
                state = 0
                sp = sp_hit if tcb == cur[hit] else None
            else:
                state = self.lists.get(cont, 2 if cont else 1)
                if state == 4 and (evc or raw[T_NOTIFY] == 1):
                    state = 3
                sp = top
            used = end - sp if sp and info["lo"] <= sp <= end else None
            rows.append([tcb, state, used])
        self.emit("ts", t=now, s=rows)

    def sample_hwm(self, now):
        rows = []
        for tcb, info in self.live.items():
            n = info["hwm"]
            try:
                raw = self.rd(info["lo"], min(n + 4, info["end"] - info["lo"]))
            except gdb.error:
                continue
            i = 0
            while i < len(raw) and raw[i] == FILL:
                i += 1
            info["hwm"] = min(n, i)
            rows.append([tcb, info["hwm"]])
        self.emit("hw", t=now, s=rows)

    def walk_heaps(self, now):
        if now % 5000 < WALK_MS:
            self.heap_table()   # BT memory release registers a heap after boot
        rows = []
        for h in self.heaps:
            if not h["internal"]:
                continue
            lo = h["pool"] - 4
            raw = self.rd(lo, h["end"] - lo)
            b, guard = lo, 0
            free = largest = nfree = 0
            while guard < 20000:
                guard += 1
                off = b - lo + 4
                if off + 4 > len(raw):
                    break
                field = struct.unpack_from("<I", raw, off)[0]
                size = field & ~3
                if size == 0:
                    break
                if field & 1:
                    free += size
                    nfree += 1
                    largest = max(largest, size)
                b += 4 + size
            rows.append([h["handle"], free, largest, nfree])
        self.emit("hp", t=now, heaps=rows)

    # -- heap hooks ------------------------------------------------------------
    def key(self):
        return (self.current()[self.core()], reg("a1"))

    def on_malloc_entry(self):
        self.pending[self.key()] = ("a", reg("a2"), reg("a3"), 0, self.backtrace(), self.tick())

    def on_realloc_entry(self):
        self.pending[self.key()] = ("r", reg("a2"), reg("a4"), reg("a3"), self.backtrace(), self.tick())

    def on_alloc_return(self):
        k = self.key()
        rec = self.pending.pop(k, None)
        if rec is None:
            self.counts["unmatched_return"] = self.counts.get("unmatched_return", 0) + 1
            return
        kind, heap, size, old, bt, t = rec
        ptr = reg("a2")
        if kind == "a":
            if ptr:
                self.emit("a", t=t, c=self.core(), o=k[0], h=heap, n=size, p=ptr, bt=bt)
        elif old and ptr:   # realloc(NULL, n) was reported by the malloc it calls
            self.emit("r", t=t, c=self.core(), o=k[0], h=heap, n=size, p=ptr, old=old, bt=bt)

    def on_free_entry(self):
        p = reg("a3")
        if p == 0:
            return
        core = self.core()
        ident = (self.current()[core], reg("a1"), p, self.seq)
        if self.last_free.get(core) == ident:
            return      # the same breakpoint reported twice
        self.last_free[core] = (ident[0], ident[1], ident[2], self.seq + 1)
        self.emit("x", t=self.tick(), p=p)

    def on_alloc_failed(self):
        try:
            fn = gdb.parse_and_eval("(const char *)$a4").string()
        except gdb.error:
            fn = "?"
        self.emit("af", t=self.tick(), o=self.current()[self.core()], n=reg("a2"), caps=reg("a3"),
                  fn=fn, bt=self.backtrace())

    # -- task hooks --------------------------------------------------------------
    def on_task_create_entry(self):
        creator = self.current()[self.core()]
        try:
            name = self.rd(reg("a3"), 16).split(b"\0")[0].decode("ascii", "replace")
        except gdb.error:
            name = "?"
        self.pending[("task", creator)] = (name, reg("a4"), reg("a6"), self.backtrace(), self.tick())

    def on_task_add(self):
        tcb = reg("a2")
        creator = self.current()[self.core()]
        if tcb in self.live:
            return
        raw = self.rd(tcb, TCB_SIZE)
        lo = struct.unpack_from("<I", raw, T_STACK)[0]
        end = struct.unpack_from("<I", raw, T_END)[0] + 4
        name = raw[T_NAME:T_NAME + 16].split(b"\0")[0].decode("ascii", "replace")
        prio = struct.unpack_from("<I", raw, T_PRIO)[0]
        core = struct.unpack_from("<i", raw, T_CORE)[0]
        self.live[tcb] = {"lo": lo, "end": end, "name": name, "hwm": end - lo}
        self.emit("tc", t=self.tick(), tcb=tcb, name=name, stack=end - lo, prio=prio, core=core,
                  lo=lo, by=creator)

    def on_task_create_return(self):
        creator = self.current()[self.core()]
        rec = self.pending.pop(("task", creator), None)
        if rec and reg("a2") != 1:
            name, size, prio, bt, t = rec
            self.emit("tf", t=t, name=name, stack=size, prio=prio, rc=reg("a2"), by=creator, bt=bt)

    def on_task_delete(self):
        creator = self.current()[self.core()]
        tcb = reg("a2") or creator
        info = self.live.pop(tcb, None)
        if info is None:
            return
        hwm = info["hwm"]
        try:
            raw = self.rd(info["lo"], min(hwm + 4, info["end"] - info["lo"]))
            i = 0
            while i < len(raw) and raw[i] == FILL:
                i += 1
            hwm = min(hwm, i)
        except gdb.error:
            pass
        self.emit("td", t=self.tick(), tcb=tcb, hwm=hwm, by=creator)


REC = None


def _tcb_layout():
    """Read the TCB_t member offsets from the ELF, so a FreeRTOS configuration
    change in a later build does not silently shift them."""
    global T_TOP, T_STATE_CONT, T_EVENT_CONT, T_PRIO, T_STACK, T_NAME, T_CORE, T_END, T_NOTIFY, TCB_SIZE
    try:
        t = gdb.lookup_type("TCB_t").strip_typedefs()
        item = gdb.lookup_type("ListItem_t").strip_typedefs()
        container = next(f.bitpos // 8 for f in item.fields() if f.name in ("pvContainer", "pxContainer"))
        off = lambda name: t[name].bitpos // 8
        T_TOP, T_PRIO, T_STACK = off("pxTopOfStack"), off("uxPriority"), off("pxStack")
        T_NAME, T_CORE, T_END = off("pcTaskName"), off("xCoreID"), off("pxEndOfStack")
        T_STATE_CONT = off("xStateListItem") + container
        T_EVENT_CONT = off("xEventListItem") + container
        T_NOTIFY = off("ucNotifyState")
        TCB_SIZE = t.sizeof
    except (gdb.error, KeyError, StopIteration) as e:
        print(f"[taskrec] TCB layout not read from the ELF ({e!r}); using the ESP-IDF 4.4 offsets", flush=True)


def install(out_dir, heap=True):
    global REC
    _tcb_layout()
    REC = TaskRec(out_dir)
    returns = lambda spec: find_returns(spec)[1]
    if heap:
        Hook(addr_of("multi_heap_malloc_impl") + 3, REC.on_malloc_entry)
        Hook(addr_of("multi_heap_realloc_impl") + 3, REC.on_realloc_entry)
        for fn in ("multi_heap_malloc_impl", "multi_heap_realloc_impl"):
            for r in returns(fn):
                Hook(r, REC.on_alloc_return)
        Hook(addr_of("multi_heap_free_impl") + 3, REC.on_free_entry)
    Hook(addr_of("heap_caps_alloc_failed") + 3, REC.on_alloc_failed)
    Hook(addr_of("xTaskCreatePinnedToCore") + 3, REC.on_task_create_entry)
    for r in returns("xTaskCreatePinnedToCore"):
        Hook(r, REC.on_task_create_return)
    Hook(addr_of("'tasks.c'::prvAddNewTaskToReadyList") + 3, REC.on_task_add)
    Hook(addr_of("vTaskDelete") + 3, REC.on_task_delete)

    # Every hook stop samples the other core; the world's tick hook drives the
    # periodic samples.
    base_stop = world.Hook.stop

    def stop(self):
        REC.on_stop()
        return base_stop(self)

    world.Hook.stop = stop
    world.W.on_restart.append(REC.firmware_restarted)
    base_manage = world.W.on_manage

    def on_manage():
        r = base_manage()
        REC.periodic(world.W.tick())
        return r

    patched = 0
    for h in world.HOOKS:
        if getattr(h, "fn", None) == base_manage:
            h.fn = on_manage
            patched += 1
    assert patched == 1, f"manageSteppers hook not found ({patched})"
    return REC
