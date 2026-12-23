"""The stored drawing's page, read back the way ESP-IDF's storage reads it (no QEMU, no GDB).

Run: python -m unittest discover -s software/scripts/emulator -p 'test_*.py'
"""
import os
import struct
import tempfile
import unittest

import storage


def read(page):
    """[(namespace, kind, key, data, value)] of the written entries, every checksum compared."""
    state, sequence, version = struct.unpack_from("<IIB", page)
    assert (state, sequence, version) == (0xFFFFFFFE, 0, 0xFE)
    assert struct.unpack_from("<I", page, 28)[0] == storage.crc(page[4:28])
    found, line = [], 0
    while line < 126 and page[32 + line // 4] >> 2 * (line % 4) & 3 != 3:
        at = 64 + 32 * line
        namespace, kind, lines, _ = page[at:at + 4]
        assert struct.unpack_from("<I", page, at + 4)[0] == storage.crc(page[at:at + 4] + page[at + 8:at + 32])
        assert all(page[32 + n // 4] >> 2 * (n % 4) & 3 == 2 for n in range(line, line + lines))
        key, data = page[at + 8:at + 24].rstrip(b"\0").decode(), page[at + 24:at + 32]
        value = b""
        if kind == 0x42:
            size, _, check = struct.unpack("<HHI", data)
            value = page[at + 32:at + 32 + size]
            assert check == storage.crc(value)
        found.append((namespace, kind, key, data, value))
        line += lines
    return found


class StoredDrawing(unittest.TestCase):
    def test_the_page_holds_one_namespace_and_one_value_in_two_entries(self):
        record = storage.drawing()
        name, blob, index = read(storage.page("drawnPattern", "slot4_0", record))
        self.assertEqual((name[0], name[1], name[2], name[3][0]), (0, 0x01, "drawnPattern", 1))
        self.assertEqual((blob[0], blob[2], blob[4]), (1, "slot4_0", record))
        self.assertEqual((index[0], index[1], index[2]), (1, 0x48, "slot4_0"))
        self.assertEqual(struct.unpack("<IBB", index[3][:6]), (len(record), 1, 0))

    def test_the_record_is_one_slot_with_a_full_stroke(self):
        record = storage.drawing(points=64)
        self.assertEqual(len(record), 304)          # sizeof(SlotHeader), saved_pattern_library.h
        version, period, length = struct.unpack_from("<III", record, 8)
        heights = [int(record[20 + at:24 + at], 16) for at in range(0, length, 4)]
        self.assertEqual((version, period, len(heights)), (2, 4000, 64))
        self.assertEqual((min(heights), max(heights)), (0, 65535))

    def test_only_an_empty_storage_takes_a_drawing(self):
        with tempfile.TemporaryDirectory() as folder:
            flash = os.path.join(folder, "flash.bin")
            with open(flash, "wb") as f:
                f.write(b"\xff" * 0x10000)
            storage.put_drawing(flash)
            with open(flash, "rb") as f:
                data = f.read()
            self.assertEqual(data[:storage.AT] + data[storage.AT + 4096:], b"\xff" * (0x10000 - 4096))
            with self.assertRaises(ValueError):
                storage.put_drawing(flash)


if __name__ == "__main__":
    unittest.main()
