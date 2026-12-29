"""The Wi-Fi network in a flash image (no GDB needed: unit-tested).

The Wi-Fi driver keeps the station's network in the NVS partition: the one the OSSM joins after a
restart.
"""
import struct

PAGE, ENTRY, ENTRIES = 4096, 32, 126
WRITTEN = 2          # the state of an entry that is in use
BLOB_DATA = 0x42     # the type of an entry whose bytes follow in the entries behind it


def nvs_partition(image, table=0x8000):
    """(start, end) of the NVS partition in the partition table of an open image."""
    image.seek(table)
    for magic, kind, sub, offset, size in iter(lambda: struct.unpack("<HBBII20x", image.read(ENTRY)), None):
        if magic != 0x50AA:
            raise ValueError("no NVS partition in the image")
        if (kind, sub) == (1, 2):
            return offset, offset + size


def station_network(path):
    """(name, password) that the driver has stored, or None."""
    found = {}
    with open(path, "rb") as image:
        start, end = nvs_partition(image)
        for page in range(start, end, PAGE):
            image.seek(page)
            raw = image.read(PAGE)
            n = 0
            while n < ENTRIES:
                kind, span, key, size = struct.unpack_from("<xBB5x16sH", raw, 64 + ENTRY * n)
                written = raw[32 + n // 4] >> n % 4 * 2 & 3 == WRITTEN
                if written and kind == BLOB_DATA:
                    data = 64 + ENTRY * (n + 1)
                    found[key.split(b"\0")[0]] = raw[data:data + size]
                n += max(1, span) if written else 1

    def text(raw):
        return raw.split(b"\0")[0].decode("utf-8", "replace")

    name = text(found.get(b"sta.ssid", b"")[4:])      # behind its length
    return (name, text(found.get(b"sta.pswd", b""))) if name else None
