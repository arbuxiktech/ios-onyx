#!/usr/bin/env python3
"""vcpmpack.py ACDB_DIR OUT_FILE (2026-12-10, calls): the call's PERSISTENT voice calibration (VCPM blobs, vcpmblob.py)
packed for the kernel (sm8850_dsp.c vcal_*, kernel.ims12+), as HyperOS registers it during a handset VoLTE call
(APM_CMD_REGISTER_CFG, logs/android-ims/gprcap3-1209):
  RX graph (port 0x2012): b0000044 (0x4af0), b0000041 (0x3c8), b0000040 (0x418)
  TX graph (port 0x2013): b000003f (0xef0), b00000b1 (0x108ae18, the AI noise-suppression models inside)
Each size above = what HyperOS sent; the build stops if one differs.

File: page 0 = header {u32 magic 'VCAL' (0x4c414356), version 1, count, region bytes} + count x {graph (0 RX, 1 TX),
subgraph id, offset in the region, length of the whole GSL buffer}; the region from file offset 4096, every buffer at a
4 KB boundary (the models inside are 256-byte aligned relative to the buffer start). The DSP gets
REGISTER_CFG {offset + 8, 0, handle, length - 8} (the 8-byte AcdbSgIdPersistData header skipped, as GSL does)."""
import os, struct, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vcpmblob

PLAN = [(0, 0xb0000044, 0x4af0), (0, 0xb0000041, 0x3c8), (0, 0xb0000040, 0x418),
        (1, 0xb000003f, 0xef0), (1, 0xb00000b1, 0x108ae18)]

# onyx (POCO F7): the handset call's graphs of its own database (Fluence_acdb_cal.acdb): RX b0000146/41/40; TX b000003f with
# the single-microphone Fluence SMECNS (0xad000008), b000003e, whose SMECNS module itself is left out (GONE_ONYX). No capture of its HyperOS to hold the
# sizes against: vcpmblob.py's own two passes (size, then data) have to agree.
PLAN_ONYX = [(0, 0xb0000146, None), (0, 0xb0000041, None), (0, 0xb0000040, None), (1, 0xb000003f, None), (1, 0xb000003e, None)]

# the modules left out of b000003e's graph (HAKIOS_CUT and the bridged one: see acdbopen.py, LOADED): no settings for them
GONE_ONYX = {0x41a0, 0x41a4, 0x4198, 0x419c}

def without(b, gone):
    """A GSL persist buffer (vcpmblob.build) without the settings of the modules in gone; everything else as it was."""
    u = lambda at, n=1: struct.unpack_from('<%dI' % n, b, at)
    pk = lambda *v: struct.pack('<%dI' % len(v), *v)
    sg, _, iid, pid, _, err, count = u(0, 7)
    assert count == 1
    sgid, tsize, major, minor, zero, ntables = u(28, 6)
    at = 28 + 8 + tsize
    chunks = []
    for _ in range(4):                      # master keys, key ids, key values, the parameters
        (n,) = u(at)
        chunks.append(b[at + 4:at + 4 + n])
        at += 4 + n
    pool, moved, new, at = chunks[3], {}, b'', 0
    while at < len(pool):
        i, _, n, _ = struct.unpack_from('<4I', pool, at)
        end = at + 16 + n + (-n % 8)
        if i not in gone:
            moved[at] = len(new)
            new += pool[at:end]
        at = end
    assert at == len(pool)
    tables, kept_tables, at = b'', 0, 28 + 24
    for _ in range(ntables):
        size, keys, _, nobj = u(at, 4)
        q, objs, nkept = at + 16, b'', 0
        for _ in range(nobj):
            lut, n = u(q, 2)
            pairs = [u(q + 8 + 8 * k, 2) for k in range(n)]
            pairs = [(moved[o], p) for o, p in pairs if o in moved]
            if pairs:
                objs += pk(lut, len(pairs)) + b''.join(pk(*p) for p in pairs)
                nkept += 1
            q += 8 + 8 * n
        assert q == at + 4 + size
        if nkept:
            tables += pk(12 + len(objs), keys, len(objs), nkept) + objs
            kept_tables += 1
        at += 4 + size
    body = pk(1, sgid, 16 + len(tables), major, minor, zero, kept_tables) + tables
    for c in chunks[:3] + [new]:
        body += pk(len(c)) + c
    size = len(body)
    body += bytes(-size % 8)
    return pk(sg, 16 + len(body), iid, pid, size, err) + body

def main():
    global PLAN
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    onyx = os.environ.get('HAKIOS_PHONE') == 'onyx'
    if onyx:
        PLAN = PLAN_ONYX
        vcpmblob.ACDB_MEMBER = os.environ['HAKIOS_ACDB']
    a = vcpmblob.Acdb(os.path.expanduser(sys.argv[1]))
    region = bytearray()
    entries = []
    for graph, sg, want in PLAN:
        b = vcpmblob.build(a, sg)
        if want is None and b is not None:
            want = len(b) - 8
        if b is None or len(b) - 8 != want:
            sys.exit('sg %#x: %s, HyperOS registered %#x: STOP' % (sg, 'no blob' if b is None else '%#x' % (len(b) - 8), want))
        if onyx:
            assert without(b, set()) == b, 'the buffer is not laid out as without() expects'
            b = without(b, GONE_ONYX)
        region += bytes((-len(region)) % 4096)
        entries.append((graph, sg, len(region), len(b)))
        region += b
    region += bytes((-len(region)) % 4096)
    if onyx and a.files:
        sys.exit('a model file is named: not expected of these graphs: STOP')
    if not onyx and not any(n > 0 for _, n, _, _ in a.files):
        sys.exit('no offloaded model files were found: STOP')
    head = struct.pack('<4I', 0x4c414356, 1, len(entries), len(region))
    for e in entries:
        head += struct.pack('<4I', *e)
    head += bytes(4096 - len(head))
    with open(sys.argv[2], 'wb') as f:
        f.write(head + region)
    for g, sg, off, n in entries:
        print('%s sg %#x at %#x, %d bytes (REGISTER_CFG %#x)' % ('RX' if g == 0 else 'TX', sg, off, n, n - 8))
    print('voice-cal: %d bytes (region %d), %d model files' % (4096 + len(region), len(region), len(a.files)))

if __name__ == '__main__':
    main()
