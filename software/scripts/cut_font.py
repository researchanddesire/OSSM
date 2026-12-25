"""Cuts lib/ui/src/SmallFonts.h out of the U8g2 library's fonts.

python3 cut_font.py <u8g2_fonts.c> > ../firmware/lib/ui/src/SmallFonts.h

The glyphs keep their bytes; only the list of them gets shorter. A page that
needs another glyph needs its number here, and in test_small_fonts.
The format: https://github.com/olikraus/u8g2/wiki/u8g2fontformat
"""
import re
import sys

FONTS = {
    "icons": ("u8g2_font_siji_t_6x10", "the glyphs of ui::IconGlyph",
              [0xE00B, 0xE0B0, 0xE0B3, 0xE218, 0xE219, 0xE21A, 0xE21B]),
    "title": ("u8g2_font_maniac_tf", "O, S and M, for the start animation", [ord(c) for c in "MOS"]),
}
HEADER_BYTES = 23
ESCAPES = {"n": 10, "t": 9, "r": 13, "a": 7, "b": 8, "f": 12, "v": 11}

HEAD = """#ifndef UI_SMALL_FONTS_H
#define UI_SMALL_FONTS_H

#include <cstdint>

// The glyphs that the pages draw, cut out of two fonts of the U8g2 library
// with software/scripts/cut_font.py. Whole, the two take 20 KB of the image.
// A glyph that isn't here draws nothing; test_small_fonts compares each one
// with the library's font.
namespace ui::small_fonts {
"""


def word(data, at):
    return data[at] << 8 | data[at + 1]


def read_font(source, name):
    """The bytes of a font, which U8g2 writes as C strings with octal escapes."""
    size, text = re.search(rf'const uint8_t {name}\[(\d+)\][^=]*=\s*((?:"(?:[^"\\]|\\.)*"\s*)+);', source).groups()
    data = bytearray()
    for part in re.findall(r'"((?:[^"\\]|\\.)*)"', text):
        for octal, other, plain in re.findall(r"\\([0-7]{1,3})|\\(.)|(.)", part, re.S):
            data.append(int(octal, 8) if octal else ord(plain) if plain else ESCAPES.get(other, ord(other)))
    data.append(0)  # the end of the string belongs to the font
    if len(data) != int(size):
        raise SystemExit(f"{name}: read {len(data)} of {size} bytes")
    return bytes(data)


def cut(font, wanted):
    header, body = bytearray(font[:HEADER_BYTES]), font[HEADER_BYTES:]
    glyphs, at = {}, 0
    while body[at + 1]:  # up to 255: number, length, drawing
        glyphs[body[at]] = body[at:at + body[at + 1]]
        at += body[at + 1]
    at = word(font, 21)
    while word(body, at + 2) != 0xFFFF:  # the table of jumps, not needed for a few glyphs
        at += 4
    at += 4
    while word(body, at):  # from 256: number (two bytes), length, drawing
        glyphs[word(body, at)] = body[at:at + body[at + 2]]
        at += body[at + 2]

    def block(first, last):
        return b"".join(glyphs[code] for code in sorted(wanted) if first <= code <= last)

    before, upper, lower = block(0, ord("A") - 1), block(ord("A"), ord("a") - 1), block(ord("a"), 0xFF)
    small = before + upper + lower + b"\0\0"
    header[0] = len(wanted)
    for place, offset in ((17, len(before)), (19, len(before + upper)), (21, len(small))):
        header[place:place + 2] = offset.to_bytes(2, "big")
    return bytes(header) + small + b"\0\4\xff\xff" + block(0x100, 0xFFFF) + b"\0\0"


def main():
    with open(sys.argv[1], encoding="latin1") as file:
        source = file.read()
    print(HEAD)
    for name, (origin, what, wanted) in FONTS.items():
        data = cut(read_font(source, origin), wanted)
        print(f"// {origin}: {what}.\ninline constexpr uint8_t {name}[] = {{")
        for at in range(0, len(data), 16):
            print("    " + ", ".join(f"0x{byte:02x}" for byte in data[at:at + 16]) + ",")
        print("};\n")
    print("}  // namespace ui::small_fonts\n\n#endif  // UI_SMALL_FONTS_H")


if __name__ == "__main__":
    main()
