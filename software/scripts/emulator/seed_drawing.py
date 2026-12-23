"""Put one stored drawing into a flash image, as an app or the dashboard would have stored it.

    python seed_drawing.py <flash.bin>

Bench only. The emulator has no Bluetooth and no dashboard, so nothing in a run can store a drawing.
The drawing is invented. The storage partition (0x9000, 0x5000 bytes) is written by ESP-IDF's own
generator (pip install esp-idf-nvs-partition-gen); the record is what lib/OSSMLogic/src/saved_pattern_library.h stores for a slot without effects.
"""
import math
import os
import struct
import subprocess
import sys
import tempfile

NVS_AT, NVS_SIZE = 0x9000, 0x5000


def record(slot, name, period_ms, points=64):
    # Q16: four hex digits for each point, one way out and back
    heights = [round(32767.5 * (1 - math.cos(2 * math.pi * i / points))) for i in range(points)]
    samples = "".join("%04x" % h for h in heights).encode()
    assert len(samples) <= 256
    value = struct.pack("<III256s", 2, period_ms, len(samples), samples)
    body = (value + name.encode().ljust(25, b"\0")).ljust(296, b"\0")
    whole = struct.pack("<IHH", 0x534C3400 | slot, 0, 1 if slot == 0 else 0) + body
    assert len(whole) == 304
    return whole


def main(flash):
    with tempfile.TemporaryDirectory() as folder:
        table, image = os.path.join(folder, "drawing.csv"), os.path.join(folder, "nvs.bin")
        with open(table, "w") as f:
            f.write("key,type,encoding,value\ndrawnPattern,namespace,,\n")
            f.write("slot4_0,data,hex2bin,%s\n" % record(0, "Slow wave", 4000).hex())
        subprocess.run([sys.executable, "-m", "esp_idf_nvs_partition_gen", "generate", table, image,
                        hex(NVS_SIZE)], check=True)
        with open(image, "rb") as f:
            data = f.read()
    assert len(data) == NVS_SIZE
    with open(flash, "r+b") as f:
        f.seek(NVS_AT)
        if f.read(NVS_SIZE) != b"\xff" * NVS_SIZE:
            raise SystemExit("the storage partition of this image isn't empty")
        f.seek(NVS_AT)
        f.write(data)
    print("stored one drawing in", os.path.basename(flash))


if __name__ == "__main__":
    main(sys.argv[1])
