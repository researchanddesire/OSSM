"""Tests of the debug info repair: a block with a negative length is found, confirmed and set to zero.

    python3 -m unittest discover -s software/scripts/emulator -p 'test_*.py'
"""
import json
import os
import struct
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import build as builder  # noqa: E402
import debuginfo         # noqa: E402

TEXT = 0x42000020          # where the code of the test ELF is linked
TEXT_SIZE = 0x400

# attributes and forms
NAME, LOCATION, LOW_PC, HIGH_PC, CONST_VALUE, ORIGIN, DECL_LINE, ENTRY_PC, CALL_LINE = \
    0x03, 0x02, 0x11, 0x12, 0x1C, 0x31, 0x3B, 0x52, 0x59
ADDR, BLOCK2, DATA2, DATA4, STRING, BLOCK1, SDATA, STRP, REF4, INDIRECT, SEC_OFFSET, EXPRLOC, FLAG_PRESENT = \
    0x01, 0x03, 0x05, 0x06, 0x08, 0x0A, 0x0D, 0x0E, 0x13, 0x16, 0x17, 0x18, 0x19

ABBREVIATIONS = {
    1: (0x11, True, [(NAME, STRING), (LOW_PC, ADDR), (HIGH_PC, DATA4)]),                 # compile unit
    2: (0x2E, True, [(NAME, STRING), (LOW_PC, ADDR), (HIGH_PC, DATA4)]),                 # function
    3: (0x1D, False, [(ORIGIN, REF4), (ENTRY_PC, ADDR), (LOW_PC, ADDR), (HIGH_PC, DATA4),
                      (CALL_LINE, DATA2)]),                                                # inlined call
    4: (0x0A, False, [(LOW_PC, ADDR), (DECL_LINE, DATA4)]),                               # label
    5: (0x34, False, [(NAME, STRING), (ENTRY_PC, ADDR), (CONST_VALUE, DATA4)]),          # variable
    6: (0x34, False, [(NAME, STRP), (0x3F, FLAG_PRESENT), (LOCATION, EXPRLOC), (0x1C, SDATA),
                      (0x10, SEC_OFFSET), (0x2F, BLOCK1), (0x30, BLOCK2), (0x49, INDIRECT)]),
    7: (0x34, False, [(NAME, 0x7F)]),                                                      # a form nobody knows
}


def leb(value):
    out = bytearray()
    while True:
        byte = value & 0x7F
        value >>= 7
        out.append(byte | (0x80 if value else 0))
        if not value:
            return bytes(out)


def abbrev_table(codes=ABBREVIATIONS):
    out = bytearray()
    for code, (tag, children, attributes) in codes.items():
        out += leb(code) + leb(tag) + bytes([1 if children else 0])
        for name, form in attributes:
            out += leb(name) + leb(form)
        out += b"\0\0"
    return bytes(out) + b"\0"


def u32(value):
    return struct.pack("<I", value & 0xFFFFFFFF)


def unit_entry():
    return leb(1) + b"src/page.cpp\0" + u32(TEXT) + u32(0x200)


def function(name, start, size, *children):
    return leb(2) + name.encode() + b"\0" + u32(start) + u32(size) + b"".join(children) + b"\0"


def inlined(start, length):
    return leb(3) + u32(0x40) + u32(start) + u32(start) + u32(length) + struct.pack("<H", 2618)


def many_forms():
    """An entry with the forms a reader has to step over to reach the next one."""
    return (leb(6) + u32(0x10) + bytes([2, 0x91, 0x7C]) + leb(0x7F) + u32(0x20) + bytes([3, 1, 2, 3])
            + struct.pack("<H", 2) + b"\xff\xff" + leb(DATA4) + u32(0xFFFFFFFF))


def unit(entries, version=4, abbrev_at=0):
    body = b"".join(entries) + b"\0"
    head = struct.pack("<HIB", version, abbrev_at, 4)
    return u32(len(head) + len(body)) + head + body


def elf(info, abbrev=None):
    """A 32-bit ELF with a code section, .debug_abbrev and .debug_info."""
    abbrev = abbrev_table() if abbrev is None else abbrev
    names = b"\0.text\0.debug_abbrev\0.debug_info\0.shstrtab\0"
    parts = [(b".text", 1, 0x6, TEXT, b"\x00" * TEXT_SIZE), (b".debug_abbrev", 1, 0, 0, abbrev),
             (b".debug_info", 1, 0, 0, info), (b".shstrtab", 3, 0, 0, names)]
    body = bytearray(52)
    heads = [struct.pack("<10I", *([0] * 10))]
    for name, kind, flags, addr, data in parts:
        heads.append(struct.pack("<10I", names.index(b"\0" + name + b"\0") + 1, kind, flags, addr, len(body),
                                 len(data), 0, 0, 1, 0))
        body += data
    shoff = len(body)
    body += b"".join(heads)
    body[:52] = (b"\x7fELF\x01\x01\x01" + bytes(9)
                 + struct.pack("<HHIIIIIHHHHHH", 2, 94, 1, TEXT, 0, shoff, 0, 52, 0, 0, 40, len(heads), len(parts)))
    return bytes(body)


class Found(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.path = os.path.join(self.dir.name, "firmware.elf")

    def write(self, info, abbrev=None):
        data = elf(info, abbrev)
        with open(self.path, "wb") as f:
            f.write(data)
        return data

    def read(self):
        with open(self.path, "rb") as f:
            return f.read()

    def test_an_inlined_call_with_a_length_of_minus_one_is_found(self):
        self.write(unit([unit_entry(), function("drawMenu", TEXT + 0x40, 0x60, inlined(TEXT + 0x52, 0xFFFFFFFF))]))
        found, unread = debuginfo.negative_lengths(self.path)
        self.assertEqual(([(e["low_pc"], e["length"]) for e in found], unread), ([(TEXT + 0x52, -1)], 0))

    def test_the_repair_writes_zero_over_the_length_and_nothing_else(self):
        before = self.write(unit([unit_entry(), function("drawMenu", TEXT + 0x40, 0x60,
                                                           inlined(TEXT + 0x52, 0xFFFFFFFF),
                                                           inlined(TEXT + 0x70, 0xFFFFFFFD))]))
        found, _ = debuginfo.negative_lengths(self.path)
        lines = []
        self.assertEqual(debuginfo.repair(self.path, lines.append), 2)
        after = self.read()
        changed = [i for i in range(len(before)) if before[i] != after[i]]
        self.assertEqual(changed, sorted(e["file_offset"] + i for e in found for i in range(4)))
        self.assertTrue(all(after[i] == 0 for i in changed))
        self.assertEqual(len(before), len(after))
        self.assertIn("2 block(s) with a negative length", lines[0])

    def test_a_repaired_file_has_nothing_left_to_repair(self):
        self.write(unit([unit_entry(), function("drawMenu", TEXT + 0x40, 0x60, inlined(TEXT + 0x52, 0xFFFFFFFF))]))
        self.assertEqual(debuginfo.repair(self.path), 1)
        once = self.read()
        self.assertEqual(debuginfo.repair(self.path), 0)
        self.assertEqual(self.read(), once)

    def test_a_block_with_code_in_it_is_left_alone(self):
        data = self.write(unit([unit_entry(), function("drawMenu", TEXT + 0x40, 0x60, inlined(TEXT + 0x52, 0x1E))]))
        self.assertEqual(debuginfo.repair(self.path), 0)
        self.assertEqual(self.read(), data)

    def test_the_same_bytes_under_another_name_are_left_alone(self):
        # a label's line number and a variable's value, both ff ff ff ff after an address of code
        label = leb(4) + u32(TEXT + 0x52) + u32(0xFFFFFFFF)
        variable = leb(5) + b"limit\0" + u32(TEXT + 0x52) + u32(0xFFFFFFFF)
        data = self.write(unit([unit_entry(), function("drawMenu", TEXT + 0x40, 0x60, label), variable]))
        self.assertEqual(debuginfo.negative_lengths(self.path), ([], 0))
        self.assertEqual(debuginfo.repair(self.path), 0)
        self.assertEqual(self.read(), data)

    def test_the_entries_before_it_are_stepped_over_whatever_their_form(self):
        self.write(unit([unit_entry(), many_forms(),
                         function("drawMenu", TEXT + 0x40, 0x60, many_forms(), inlined(TEXT + 0x52, 0xFFFFFFFF))]))
        found, unread = debuginfo.negative_lengths(self.path)
        self.assertEqual(([e["low_pc"] for e in found], unread), ([TEXT + 0x52], 0))

    def test_it_is_found_in_the_unit_it_is_in(self):
        first = unit([unit_entry(), function("drawHello", TEXT + 0x10, 0x20, inlined(TEXT + 0x14, 0x4))])
        second = unit([unit_entry(), function("drawMenu", TEXT + 0x40, 0x60, inlined(TEXT + 0x52, 0xFFFFFFFF))])
        self.write(first + second)
        found, unread = debuginfo.negative_lengths(self.path)
        self.assertEqual(([e["low_pc"] for e in found], unread), ([TEXT + 0x52], 0))
        self.assertGreater(found[0]["at"], len(first))

    def test_a_unit_that_cannot_be_read_is_reported_and_not_changed(self):
        unknown = leb(7) + b"\x01"
        data = self.write(unit([unit_entry(), unknown,
                                function("drawMenu", TEXT + 0x40, 0x60, inlined(TEXT + 0x52, 0xFFFFFFFF))]))
        self.assertEqual(debuginfo.negative_lengths(self.path), ([], 1))
        lines = []
        self.assertEqual(debuginfo.repair(self.path, lines.append), 0)
        self.assertEqual(self.read(), data)
        self.assertIn("were not checked", lines[0])

    def test_an_end_written_as_an_address_is_not_a_length(self):
        # DWARF 3 and older write the end as an address; four bytes of constant there are not a length
        data = self.write(unit([unit_entry(), function("drawMenu", TEXT + 0x40, 0x60,
                                                         inlined(TEXT + 0x52, 0xFFFFFFFF))], version=3))
        self.assertEqual(debuginfo.negative_lengths(self.path), ([], 0))
        self.assertEqual(self.read(), data)

    def test_an_address_outside_the_code_is_not_looked_at(self):
        data = self.write(unit([unit_entry(), function("drawMenu", TEXT + 0x40, 0x60,
                                                         inlined(0x3FC90000, 0xFFFFFFFF))]))
        self.assertEqual(debuginfo.negative_lengths(self.path), ([], 0))
        self.assertEqual(self.read(), data)

    def test_a_file_that_is_no_elf_or_has_no_debug_info_is_left_alone(self):
        for data in (b"", b"not an ELF at all" * 8, elf(b"")[:60]):
            with open(self.path, "wb") as f:
                f.write(data)
            self.assertEqual(debuginfo.negative_lengths(self.path), ([], 0))
            self.assertEqual(debuginfo.repair(self.path), 0)
            self.assertEqual(self.read(), data)


class BuildFolder(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.elf = os.path.join(self.dir.name, "firmware.elf")
        with open(self.elf, "wb") as f:
            f.write(elf(unit([unit_entry(), function("drawMenu", TEXT + 0x40, 0x60,
                                                      inlined(TEXT + 0x52, 0xFFFFFFFF))])))

    def info(self, **more):
        with open(os.path.join(self.dir.name, "build.json"), "w") as f:
            json.dump(dict({"sha": "0" * 40, "env": "staging", "elf_sha256": builder.sha256(self.elf)}, **more), f)

    def test_a_folder_from_before_the_repair_is_repaired_once_and_says_so(self):
        self.info()
        lines = []
        self.assertEqual(builder.check_debug_info(self.dir.name, lines.append), self.dir.name)
        info = builder.load(self.dir.name)
        self.assertEqual(info["debug_info_repairs"], 1)
        self.assertEqual(debuginfo.negative_lengths(self.elf), ([], 0))
        self.assertEqual(len(lines), 1)
        # the hash stays the one of the ELF as it was built
        self.assertNotEqual(info["elf_sha256"], builder.sha256(self.elf))
        builder.check_debug_info(self.dir.name, lines.append)
        self.assertEqual(len(lines), 1)

    def test_a_folder_that_was_checked_at_its_build_is_not_read_again(self):
        self.info(debug_info_repairs=0)
        with open(self.elf, "rb") as f:
            data = f.read()
        builder.check_debug_info(self.dir.name)
        with open(self.elf, "rb") as f:
            self.assertEqual(f.read(), data)


if __name__ == "__main__":
    unittest.main()
