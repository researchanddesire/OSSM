"""Reads a finished firmware.elf: does every way into a restart lead through the functions that take the step pin away first?

look_image.py <firmware.elf> <tool prefix> [with|without]
"""
from collections import Counter
import re
import struct
import subprocess
import sys

elf, tool = sys.argv[1:3]
wanted = sys.argv[3] if len(sys.argv) > 3 else 'with'
NAMES = ('panicHandler', 'xt_unhandled_exception', 'esp_restart_noos', 'esp_restart_noos_dig')


def run(name, *args):
    done = subprocess.run([tool + name, *args, elf], capture_output=True, text=True, errors='replace')
    if done.returncode:
        raise SystemExit(f'{name}: {done.stderr[-300:]}')
    return done.stdout


symbols = {}
for line in run('nm').splitlines():
    parts = line.split(None, 2)
    if len(parts) == 3:
        symbols[parts[2].strip()] = int(parts[0], 16)

bad = []
code = run('objdump', '-d', '-j', '.iram0.vectors', '-j', '.iram0.text', '-j', '.flash.text')
now, calls, bodies = None, Counter(), {}
for line in code.splitlines():
    m = re.match(r'^[0-9a-f]+ <(.+)>:', line)
    if m:
        now = m.group(1)
        continue
    if now and now.startswith('__wrap_') and now[7:] in NAMES:
        bodies.setdefault(now, []).append(line.split('\t', 2)[-1].replace('\t', ' '))
    m = re.search(r'\b(call\d+|j|callx\d+)\s+\S+ <((?:__wrap_)?(?:' + '|'.join(NAMES) + r'))(\+0x[0-9a-f]+)?>', line)
    if m and not m.group(3):
        calls[(now, m.group(2))] += 1
for (who, whom), count in sorted(calls.items()):
    print(f'   {who} -> {whom}' + (f' ({count} times)' if count > 1 else ''))
    if whom in NAMES[:3] and who != '__wrap_' + whom and wanted == 'with':
        bad.append(f'{who} calls {whom} past the new function')
if wanted == 'with':
    for name in NAMES[:3]:
        if ('__wrap_' + name, name) not in calls:
            bad.append(f'__wrap_{name} does not lead to {name}')
        place = symbols.get('__wrap_' + name)
        if place is None or not 0x40080000 <= place < 0x400C0000 and not 0x40370000 <= place < 0x403E0000:
            bad.append(f'__wrap_{name} is not in internal RAM: {place and hex(place)}')

table = symbols['_xt_exception_table']
dump = run('objdump', '-s', f'--start-address={table:#x}', f'--stop-address={table + 64 * 2 * 4:#x}')
raw = b''.join(bytes.fromhex(''.join(re.match(r'^ [0-9a-f]+ ((?:[0-9a-f]{2,8} ?){1,4})', l).group(1).split()))
               for l in dump.splitlines() if re.match(r'^ [0-9a-f]{8} ', l))
words = struct.unpack('<%dI' % (len(raw) // 4), raw)
names = {symbols[k]: k for k in ('__wrap_xt_unhandled_exception', 'xt_unhandled_exception') if k in symbols}
found = Counter(names.get(w, 'another handler' if w else 'empty') for w in words)
print('   exception table:', dict(found))
if wanted == 'with' and (found.get('xt_unhandled_exception') or not found.get('__wrap_xt_unhandled_exception')):
    bad.append('the exception table does not lead to the new function')
for name, lines in bodies.items():
    print(f'   {name}: {" | ".join(lines[:16])}')

total = Counter()
for line in run('size', '-A').splitlines():
    parts = line.split()
    if len(parts) >= 2 and parts[1].isdigit():
        total[parts[0]] = int(parts[1])
print('   sizes:', 'code in internal RAM', total['.iram0.vectors'] + total['.iram0.text'],
      '| static RAM', total['.dram0.data'] + total['.dram0.bss'] + total['.noinit'],
      '| flash', sum(total[k] for k in ('.iram0.vectors', '.iram0.text', '.dram0.data', '.flash.text', '.flash.rodata', '.flash.appdesc')))
if bad:
    raise SystemExit('NOT AS WANTED: ' + '; '.join(bad))
print('   every way leads through the new functions' if wanted == 'with' else '   as today')
