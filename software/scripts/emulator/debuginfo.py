"""Repair a block with a negative length in an ELF's debug info, before the debugger reads it.

GCC writes where a function, a block or an inlined call ends as a length (DW_AT_high_pc, four
bytes) after its start (DW_AT_low_pc). The Xtensa toolchain at times leaves a length of -1
(0xffffffff) on an inlined call that holds no code. GDB adds the two as 64-bit numbers, so for
it the block runs from its start to past the end of the address space, and it takes every
address above that start, in any other source file, for a part of that inlined call. A stop in
`__digitalRead` then looks like a stop eleven template calls deep in the state machine, a look-up
of a name from there takes GDB more than a minute, and backtraces and call sites name the wrong
functions. Seen on 2026-12-19: four such entries in one build, none in the builds before it.

The image that is flashed holds no debug info, so nothing about the firmware changes. Only the
copy of the ELF in the emulator's build folder is repaired, and its length is set to zero, which
is what an entry without code has and what GDB leaves out.

Nothing but Python is needed: the entries are found by their bytes and then confirmed by reading
the unit they are in, entry by entry, so that no other four bytes are ever changed.
"""
import struct

ADDRESS_SPACE = 1 << 32
DW_AT_LOW_PC, DW_AT_HIGH_PC = 0x11, 0x12
DW_FORM_ADDR, DW_FORM_DATA4, DW_FORM_STRING, DW_FORM_INDIRECT, DW_FORM_IMPLICIT_CONST = 0x01, 0x06, 0x08, 0x16, 0x21
SHT_PROGBITS, SHF_EXECINSTR = 1, 0x4

# How many bytes each form of an attribute takes. None: it depends (see _skip).
FIXED = {0x05: 2, 0x06: 4, 0x07: 8, 0x0b: 1, 0x0c: 1, 0x0e: 4, 0x11: 1, 0x12: 2, 0x13: 4, 0x14: 8,
         0x17: 4, 0x19: 0, 0x1c: 4, 0x1d: 4, 0x1e: 16, 0x1f: 4, 0x20: 8, 0x21: 0, 0x24: 8,
         0x25: 1, 0x26: 2, 0x27: 3, 0x28: 4, 0x29: 1, 0x2a: 2, 0x2b: 3, 0x2c: 4, 0x1f20: 4, 0x1f21: 4}
LEB = {0x0d, 0x0f, 0x15, 0x1a, 0x1b, 0x22, 0x23, 0x1f01, 0x1f02}
BLOCK = {0x03: "<H", 0x04: "<I", 0x0a: "<B"}     # a length of this size, then that many bytes
LEB_BLOCK = {0x09, 0x18}                          # a LEB128 length, then that many bytes


class DebugInfoError(ValueError):
    pass


def _leb(data, pos):
    """Step over one LEB128 number; returns its unsigned value and the next position."""
    value = shift = 0
    while True:
        byte = data[pos]
        pos += 1
        value |= (byte & 0x7F) << shift
        if not byte & 0x80:
            return value, pos
        shift += 7


def sections(f):
    """{name: {type, flags, addr, offset, size}} of a 32-bit little-endian ELF."""
    f.seek(0)
    head = f.read(52)
    if len(head) < 52 or head[:4] != b"\x7fELF" or head[4] != 1 or head[5] != 1:
        raise DebugInfoError("not a 32-bit little-endian ELF")
    shoff, = struct.unpack_from("<I", head, 32)
    entsize, count, names_at = struct.unpack_from("<HHH", head, 46)
    f.seek(shoff)
    raw = f.read(entsize * count)
    if entsize < 40 or len(raw) < entsize * count or names_at >= count:
        raise DebugInfoError("no section headers")
    heads = [struct.unpack_from("<10I", raw, i * entsize) for i in range(count)]
    f.seek(heads[names_at][4])
    names = f.read(heads[names_at][5])
    out = {}
    for name, kind, flags, addr, offset, size, *_ in heads:
        end = names.find(b"\0", name)
        out.setdefault(names[name:end if end >= 0 else None].decode("latin-1"),
                       {"type": kind, "flags": flags, "addr": addr, "offset": offset, "size": size})
    return out


def _units(info):
    """Every unit of .debug_info: (start, end, version, abbreviations at, address size, first entry)."""
    pos = 0
    while pos + 11 <= len(info):
        length, version = struct.unpack_from("<IH", info, pos)
        if length >= 0xFFFFFFF0 or not 2 <= version <= 5:
            raise DebugInfoError(f"a unit at {pos:#x} this reader does not know (version {version})")
        if version == 5:
            kind, address_size, abbrev_at = struct.unpack_from("<BBI", info, pos + 6)
            first = pos + 12 + {2: 12, 4: 8, 5: 8, 6: 12}.get(kind, 0)
        else:
            abbrev_at, address_size = struct.unpack_from("<IB", info, pos + 6)
            first = pos + 11
        yield pos, pos + 4 + length, version, abbrev_at, address_size, first
        pos += 4 + length


def _abbreviations(abbrev, pos):
    """{code: [(attribute, form), ...]} of the table that starts at pos."""
    table = {}
    while True:
        code, pos = _leb(abbrev, pos)
        if code == 0:
            return table
        _tag, pos = _leb(abbrev, pos)
        pos += 1                                  # has children: the entries come in file order anyway
        attributes = []
        while True:
            name, pos = _leb(abbrev, pos)
            form, pos = _leb(abbrev, pos)
            if form == DW_FORM_IMPLICIT_CONST:
                _value, pos = _leb(abbrev, pos)
            if name == 0 and form == 0:
                break
            attributes.append((name, form))
        table[code] = attributes


def _skip(form, info, pos, version, address_size):
    """The position after an attribute's value."""
    size = FIXED.get(form)
    if size is not None:
        return pos + size
    if form == DW_FORM_ADDR:
        return pos + address_size
    if form in LEB:
        return _leb(info, pos)[1]
    if form in BLOCK:
        fmt = BLOCK[form]
        return pos + struct.calcsize(fmt) + struct.unpack_from(fmt, info, pos)[0]
    if form in LEB_BLOCK:
        length, pos = _leb(info, pos)
        return pos + length
    if form == DW_FORM_STRING:
        return info.index(b"\0", pos) + 1
    if form == 0x10:                              # a reference to another unit: an address in DWARF 2
        return pos + (address_size if version == 2 else 4)
    if form == DW_FORM_INDIRECT:
        form, pos = _leb(info, pos)
        return _skip(form, info, pos, version, address_size)
    raise DebugInfoError(f"attribute form {form:#x} this reader does not know")


def _confirmed(info, abbrev, unit, wanted):
    """Which of the positions in `wanted` are the DW_AT_high_pc, written as a four-byte length, of
    an entry of this unit whose start plus that length runs past the end of the address space."""
    _start, end, version, abbrev_at, address_size, pos = unit
    table = _abbreviations(abbrev, abbrev_at)
    found = []
    while pos < end:
        code, pos = _leb(info, pos)
        if code == 0:
            continue
        if code not in table:
            raise DebugInfoError(f"an entry at {pos:#x} without its abbreviation")
        low = None
        for name, form in table[code]:
            if name == DW_AT_LOW_PC and form == DW_FORM_ADDR and address_size == 4:
                low, = struct.unpack_from("<I", info, pos)
            elif (pos in wanted and name == DW_AT_HIGH_PC and form == DW_FORM_DATA4 and version >= 4
                  and low is not None and low + struct.unpack_from("<I", info, pos)[0] >= ADDRESS_SPACE):
                found.append((pos, low))
            pos = _skip(form, info, pos, version, address_size)
    return found


def negative_lengths(path):
    """The entries of the ELF's debug info whose length is negative.

    Returns (found, unread): found is [{"at": offset in .debug_info, "file_offset", "low_pc",
    "length"}], and unread counts the places that look like one in a unit this reader could not
    read; those are left as they are.
    """
    with open(path, "rb") as f:
        try:
            table = sections(f)
        except (DebugInfoError, struct.error):
            return [], 0
        if ".debug_info" not in table or ".debug_abbrev" not in table:
            return [], 0
        f.seek(table[".debug_info"]["offset"])
        info = f.read(table[".debug_info"]["size"])
        f.seek(table[".debug_abbrev"]["offset"])
        abbrev = f.read(table[".debug_abbrev"]["size"])
    code = [(s["addr"], s["addr"] + s["size"]) for s in table.values()
            if s["type"] == SHT_PROGBITS and s["flags"] & SHF_EXECINSTR and s["size"]]

    # A length within 256 bytes below zero ends in ff ff ff. Keep the places where the four bytes
    # before it are an address of code, which is how GCC writes the two: start, then length.
    places = set()
    at = info.find(b"\xff\xff\xff")
    while at != -1:
        value = at - 1
        if value >= 4:
            low, = struct.unpack_from("<I", info, value - 4)
            if any(a <= low < b for a, b in code):
                places.add(value)
        at = info.find(b"\xff\xff\xff", at + 1)
    if not places:
        return [], 0

    found, unread = [], 0
    try:
        units = list(_units(info))
    except (DebugInfoError, struct.error, IndexError):
        return [], len(places)
    for unit in units:
        wanted = {p for p in places if unit[0] <= p < unit[1]}
        if not wanted:
            continue
        try:
            confirmed = _confirmed(info, abbrev, unit, wanted)
        except (DebugInfoError, struct.error, IndexError, ValueError):
            unread += len(wanted)
            continue
        for pos, low in confirmed:
            length, = struct.unpack_from("<i", info, pos)
            found.append({"at": pos, "file_offset": table[".debug_info"]["offset"] + pos, "low_pc": low,
                          "length": length})
    return found, unread


def repair(path, log=None):
    """Set every negative length in the ELF's debug info to zero, in place. Returns how many."""
    found, unread = negative_lengths(path)
    if found:
        with open(path, "r+b") as f:
            for entry in found:
                f.seek(entry["file_offset"])
                f.write(b"\0\0\0\0")
    if log:
        if found:
            starts = ", ".join(sorted({f"{e['low_pc']:#x}" for e in found}))
            log(f"debug info: {len(found)} block(s) with a negative length set to zero (they start at {starts}); "
                f"the debugger would take other code for them")
        if unread:
            log(f"debug info: {unread} place(s) that look like a block with a negative length were not "
                f"checked (their unit could not be read); a run that crawls may be this")
    return len(found)
