"""GDB-side stubs: return early from functions that touch peripherals QEMU
does not model. Nothing in the firmware image changes; the stub lives in GDB.

Usage inside gdb:  python STUBS = load_stubs([("func", retval_or_None), ...])
"""
import gdb
import re


def _func_range(spec):
    sym = gdb.lookup_global_symbol(spec) or gdb.lookup_static_symbol(spec)
    if sym is not None:
        block = gdb.block_for_pc(int(sym.value().address))
        while block.function is None:
            block = block.superblock
        return block.start, block.end
    # Fall back to the linespec resolution GDB uses for breakpoints.
    out = gdb.execute(f"info line {spec}", to_string=True)
    m = re.search(r"starts at address (0x[0-9a-f]+)", out)
    if not m:
        # No line info (a binary blob): take the minimal symbol and scan.
        out = gdb.execute(f"info address {spec}", to_string=True)
        m = re.search(r"at (0x[0-9a-f]+)", out)
        if not m:
            raise gdb.GdbError(f"cannot resolve {spec}")
        start = int(m.group(1), 16)
        return start, start + 4096
    block = gdb.block_for_pc(int(m.group(1), 16))
    while block is not None and block.function is None:
        block = block.superblock
    return block.start, block.end


def find_returns(spec):
    """Addresses of every retw/retw.n in the function."""
    start, end = _func_range(spec)
    arch = gdb.selected_inferior().architecture()
    rets = []
    for insn in arch.disassemble(start, end - 1):
        if insn["asm"].split()[0] in ("retw", "retw.n"):
            rets.append(insn["addr"])
            if end - start == 4096:
                break
    if not rets:
        raise gdb.GdbError(f"no retw in {spec}")
    return start, rets


class EarlyReturn(gdb.Breakpoint):
    """Breaks after the function's `entry` and jumps to its last retw."""

    def __init__(self, spec, retval=None, log=None):
        self.spec = spec
        self.retval = retval
        self.log = log
        start, rets = find_returns(spec)
        self.ret_addr = rets[-1]
        self.entry_addr = start
        self.hits = 0
        # `entry` is the first instruction (3 bytes); break right after it.
        super().__init__(f"*{start + 3:#x}", internal=True)

    def stop(self):
        self.hits += 1
        if self.retval is not None:
            gdb.execute(f"set $a2 = {int(self.retval)}")
        gdb.execute(f"set $pc = {self.ret_addr:#x}")
        if self.log is not None and self.hits <= 3:
            self.log(f"stub {self.spec} -> {self.retval}")
        return False
