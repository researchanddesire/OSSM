"""A minimal BLE controller living in GDB.

QEMU does not model the ESP32 radio, so the real controller blob cannot run.
NimBLE's host still needs answers to its HCI commands to finish its sync and
start advertising. This answers every command with Command Complete, status
0, and a response of exactly the length the host asked for (read from
ble_hs_hci_cmd_tx's rsp_len), with a few values filled in.

The host's own code path is untouched: the answer is delivered through the
same host_rcv_pkt() callback the real controller would call, so every NimBLE
allocation happens as it does on the chip.
"""
import gdb
import os
import struct

CANNED = {
    0x1001: bytes([0x08, 0x00, 0x00, 0x08, 0x60, 0x00, 0x00, 0x00]),  # version 4.2, Espressif
    0x1003: bytes([0, 0, 0, 0, 0x60, 0, 0, 0]),  # LMP features: LE supported
    0x1009: bytes([0x01, 0x23, 0x45, 0x67, 0x89, 0xAB]),  # BD_ADDR (fake)
    0x2002: struct.pack("<HB", 251, 10),  # LE ACL len, packets
    0x1005: struct.pack("<HBHH", 1021, 0, 10, 0),
    0x2007: bytes([0x09]),  # adv channel tx power
}


class _State:
    pending = []  # (opcode, rsp_len) per HCI command in flight
    log = []


STATE = _State()


class CmdTx(gdb.Breakpoint):
    """Right after `entry` of ble_hs_hci_cmd_tx(opcode, cmd, cmd_len, rsp, rsp_len)."""

    def __init__(self):
        addr = int(gdb.parse_and_eval("&ble_hs_hci_cmd_tx").cast(gdb.lookup_type("long")))
        super().__init__(f"*{addr + 3:#x}", internal=True)

    def stop(self):
        opcode = int(gdb.parse_and_eval("$a2")) & 0xFFFF
        rsp_len = int(gdb.parse_and_eval("$a6")) & 0xFF
        STATE.pending.append((opcode, rsp_len))
        return False


class VhciSend(gdb.Breakpoint):
    def __init__(self, logfn=None):
        self.logfn = logfn
        self.host_rcv = int(gdb.parse_and_eval("&host_rcv_pkt").cast(gdb.lookup_type("long")))
        self.noop = int(gdb.parse_and_eval("&controller_rcv_pkt_ready").cast(gdb.lookup_type("long")))
        sem = gdb.parse_and_eval("'esp_nimble_hci.c'::vhci_send_sem")
        self.sem_expr = "'esp_nimble_hci.c'::vhci_send_sem"
        addr = int(gdb.parse_and_eval("&esp_vhci_host_send_packet").cast(gdb.lookup_type("long")))
        super().__init__(f"*{addr:#x}", internal=True)

    def _give_sem(self):
        gdb.execute(
            f"set var ((struct QueueDefinition *){self.sem_expr})->uxMessagesWaiting = 1")

    def stop(self):
        ps = int(gdb.parse_and_eval("$ps"))
        base = 4 * ((ps >> 16) & 3)
        data = int(gdb.parse_and_eval(f"$a{2 + base}")) & 0xFFFFFFFF
        inf = gdb.selected_inferior()
        hdr = bytes(inf.read_memory(data, 4))
        if hdr[0] != 0x01:
            # ACL data: nobody is connected, drop it and free the slot.
            gdb.execute(f"set $pc = {self.noop:#x}")
            return False
        opcode = hdr[1] | (hdr[2] << 8)
        rsp_len = 0
        if STATE.pending and STATE.pending[-1][0] == opcode:
            rsp_len = STATE.pending.pop()[1]
        body = CANNED.get(opcode, b"")
        if opcode == 0x2018:  # LE Rand
            body = os.urandom(8)
        body = (body + bytes(rsp_len))[:rsp_len]
        evt = bytes([0x04, 0x0E, 4 + rsp_len, 1, opcode & 0xFF, opcode >> 8, 0x00]) + body
        inf.write_memory(data, evt)
        gdb.execute(f"set $a{3 + base} = {len(evt)}")
        gdb.execute(f"set $pc = {self.host_rcv:#x}")
        self._give_sem()
        STATE.log.append((opcode, rsp_len))
        if self.logfn:
            self.logfn(f"hci cmd {opcode:#06x} -> complete ({rsp_len} B)")
        return False


def install(logfn=None):
    CmdTx()
    return VhciSend(logfn)
