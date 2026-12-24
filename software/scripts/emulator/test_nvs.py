"""The reader of the stored Wi-Fi network against a flash image made here.

Run: python -m unittest discover -s software/scripts/emulator -p 'test_*.py'
"""
import os
import struct
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "gdbside"))

import nvs  # noqa: E402

NVS_AT, APP_AT = 0x9000, 0x10000


def partition(kind, sub, offset, size):
    return struct.pack("<HBBII20x", 0x50AA, kind, sub, offset, size)


class Page:
    """An NVS page: a header, two bits of state for each entry, and the entries."""

    def __init__(self):
        self.raw = bytearray(b"\xff" * nvs.PAGE)
        self.next = 0

    def add(self, key, data, kind=nvs.BLOB_DATA, erased=False):
        span = 1 + (len(data) + nvs.ENTRY - 1) // nvs.ENTRY
        head = struct.pack("<BBBBI16sHHI", 1, kind, span, 0, 0, key, len(data), 0xFFFF, 0)
        at = 64 + nvs.ENTRY * self.next
        self.raw[at:at + nvs.ENTRY] = head
        self.raw[at + nvs.ENTRY:at + nvs.ENTRY + len(data)] = data
        for n in range(self.next, self.next + span):
            state = 0 if erased else nvs.WRITTEN
            self.raw[32 + n // 4] = self.raw[32 + n // 4] & ~(3 << n % 4 * 2) | state << n % 4 * 2
        self.next += span


def ssid(name):
    return struct.pack("<I32s", len(name), name)


class StationNetwork(unittest.TestCase):
    def read(self, *pages, partitions=None):
        image = bytearray(b"\xff" * APP_AT)
        table = partitions or [partition(1, 2, NVS_AT, nvs.PAGE * 2), partition(0, 0x10, APP_AT, 0x1000)]
        image[0x8000:0x8000 + nvs.ENTRY * len(table)] = b"".join(table)
        for n, page in enumerate(pages):
            image[NVS_AT + nvs.PAGE * n:NVS_AT + nvs.PAGE * (n + 1)] = page.raw
        with tempfile.NamedTemporaryFile(delete=False) as f:
            f.write(image)
        self.addCleanup(os.remove, f.name)
        return nvs.station_network(f.name)

    def test_name_and_password_are_read(self):
        page = Page()
        page.add(b"sta.ssid", ssid(b"Home"))
        page.add(b"sta.pswd", b"correct horse".ljust(65, b"\0"))
        self.assertEqual(self.read(page), ("Home", "correct horse"))

    def test_the_network_before_it_is_not_taken(self):
        old, new = Page(), Page()
        old.add(b"sta.ssid", ssid(b"Hotel"), erased=True)
        old.add(b"sta.pswd", b"guest".ljust(65, b"\0"), erased=True)
        new.add(b"sta.pswd", b"correct horse".ljust(65, b"\0"))
        new.add(b"sta.ssid", ssid(b"Home"))
        self.assertEqual(self.read(old, new), ("Home", "correct horse"))

    def test_other_entries_are_passed_over(self):
        page = Page()
        page.add(b"sta.apinfo", b"Hotel".ljust(700, b"\0"))     # the driver's list of recent networks
        page.add(b"sta.ssid", b"Cafe", kind=0x21)                # text, not the driver's
        page.add(b"sta.ssid", ssid(b"Home"))
        self.assertEqual(self.read(page), ("Home", ""))

    def test_nothing_is_stored(self):
        page = Page()
        page.add(b"sta.ssid", ssid(b""))
        self.assertIsNone(self.read(page))
        self.assertIsNone(self.read())

    def test_an_image_without_nvs_is_refused(self):
        with self.assertRaises(ValueError):
            self.read(partitions=[partition(0, 0x10, APP_AT, 0x1000)])


if __name__ == "__main__":
    unittest.main()
