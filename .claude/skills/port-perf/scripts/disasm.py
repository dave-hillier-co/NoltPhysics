#!/usr/bin/env python3
"""Machine code of one function, to compare the port's AOT build with the source build.

  disasm.py list <binary> <symbols> <regex> [--demangle]   the instructions
  disasm.py hist <binary> <symbols> <regex> [--demangle]   instruction count and opcode histogram
  disasm.py info <binary> <symbols> <regex> [--demangle]   instruction, memory, vector and call counts, and the callees

<symbols> is the file holding the symbol table: for a Native AOT build
<dir>/PerformanceTest.dSYM/Contents/Resources/DWARF/PerformanceTest, for a C++ build the binary itself.
<regex> picks the first matching symbol in address order (port names look like
_Nolt_Nolt_ConvexHullShape_HullNoConvex__GetSupport; C++ names are mangled unless --demangle).
A function ends at the next symbol, so the listing includes any constants placed after its code.
"""
import collections
import re
import subprocess
import sys


def symbols(path, demangle):
    rows = []
    out = subprocess.run(['nm', '-n'] + (['-C'] if demangle else []) + [path], capture_output=True, text=True).stdout
    for line in out.splitlines():
        p = line.split(' ', 2)
        if len(p) == 3 and re.match(r'[0-9a-f]{16}$', p[0]):
            rows.append((int(p[0], 16), p[2]))
    return rows


def function(binary, symfile, pattern, demangle):
    rows = symbols(symfile, demangle)
    for i, (addr, name) in enumerate(rows[:-1]):
        if re.search(pattern, name) and not name.startswith('_lsda'):
            out = subprocess.run(['objdump', '-d', '--no-show-raw-insn', f'--start-address={addr}',
                                  f'--stop-address={rows[i + 1][0]}', binary], capture_output=True, text=True).stdout
            ins = [l.split(':', 1)[1].strip() for l in out.splitlines() if re.match(r'\s*[0-9a-f]+:\s', l)]
            return name, ins, {a: n for a, n in rows}
    sys.exit(f'no symbol matches {pattern}')


def main():
    if len(sys.argv) < 5 or sys.argv[1] not in ('list', 'hist', 'info'):
        sys.exit(__doc__)
    mode, binary, symfile, pattern = sys.argv[1:5]
    name, ins, names = function(binary, symfile, pattern, '--demangle' in sys.argv[5:])
    if mode == 'list':
        print('\n'.join(ins))
    elif mode == 'hist':
        print(len(ins), dict(collections.Counter(re.split(r'\s+', x)[0] for x in ins).most_common(30)))
    else:
        calls = collections.Counter()
        for line in ins:
            m = re.search(r'\bbl\s+0x([0-9a-f]+)', line)
            if m:
                calls[re.sub(r'\(.*', '', names.get(int(m.group(1), 16), m.group(1)))[-80:]] += 1
        mem = sum(1 for l in ins if re.match(r'(ldr|str|ldp|stp|ldur|stur|ld1|st1)\w*\s', l))
        vec = sum(1 for l in ins if re.search(r'\.(4s|16b|2d|8h)\b', l))
        print(f'{len(ins)} instr, {mem} mem, {vec} vector, {sum(calls.values())} calls | {re.sub(r"\(.*", "", name)[:120]}')
        for callee, n in calls.most_common(12):
            print(f'  {n:3} x {callee}')


if __name__ == '__main__':
    main()
