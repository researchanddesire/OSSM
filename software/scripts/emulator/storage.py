"""One stored drawing for a scenario, as an app or the dashboard would have saved it on the OSSM.

The emulator has no Bluetooth and no dashboard, so nothing in a run can store a drawing. A scenario that
needs one says so ("boot": {"stored_drawing": true}), and its image gets this one before the priming boot.

The page is ESP-IDF's "Non-volatile Storage" page, version 2. The record is a slot of
software/firmware/lib/OSSMLogic/src/saved_pattern_library.h without effects: when that layout changes,
change it here as well, or the firmware takes the slot for an empty one and the scenario fails.
"""
import math
import struct
import zlib

AT, SIZE = 0x9000, 0x5000       # the nvs partition
LINE = 32                       # every entry of a page takes lines of 32 bytes


def crc(data):
    return zlib.crc32(data, 0xFFFFFFFF)


def entry(namespace, kind, key, data, lines=1, chunk=0xFF):
    head = struct.pack("<BBBB", namespace, kind, lines, chunk)
    rest = key.encode().ljust(16, b"\0") + data.ljust(8, b"\xff")
    return head + struct.pack("<I", crc(head + rest)) + rest


def page(namespace, key, value):
    """The first page of an empty storage, with one value in one namespace."""
    lines = math.ceil(len(value) / LINE)
    entries = (entry(0, 0x01, namespace, b"\x01")
               + entry(1, 0x42, key, struct.pack("<HHI", len(value), 0xFFFF, crc(value)), 1 + lines, 0)
               + value.ljust(lines * LINE, b"\xff")
               + entry(1, 0x48, key, struct.pack("<IBBH", len(value), 1, 0, 0xFFFF)))
    states = bytearray(b"\xff" * LINE)      # two bits for each entry, 10 is "written"
    for i in range(len(entries) // LINE):
        states[i // 4] &= ~(1 << 2 * (i % 4))
    head = struct.pack("<IB", 0, 0xFE).ljust(24, b"\xff")
    whole = struct.pack("<I", 0xFFFFFFFE) + head + struct.pack("<I", crc(head)) + bytes(states) + entries
    assert len(whole) <= 4096, "too much for one page"
    return whole.ljust(4096, b"\xff")


def drawing(slot=0, name="Slow wave", period_ms=4000, points=64):
    """The record of a slot: one stroke out and back, in the 16 bit format (four hex digits for each point)."""
    heights = [round(32767.5 * (1 - math.cos(2 * math.pi * i / points))) for i in range(points)]
    samples = "".join(f"{height:04x}" for height in heights).encode()
    curve = struct.pack("<III256s", 2, period_ms, len(samples), samples) + name.encode().ljust(25, b"\0")
    return struct.pack("<IHH", 0x534C3400 | slot, 0, 1) + curve.ljust(296, b"\0")


def put_drawing(flash):
    """Write the drawing into a flash image whose storage is empty. It is the selected one."""
    with open(flash, "r+b") as f:
        f.seek(AT)
        if f.read(SIZE) != b"\xff" * SIZE:
            raise ValueError(f"the storage of {flash} is not empty")
        f.seek(AT)
        f.write(page("drawnPattern", "slot4_0", drawing()))
