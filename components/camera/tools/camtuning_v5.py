#!/usr/bin/env python3
"""camtuning.py for a tuning file of "Parameter Parser V5" (onyx's: com.qti.tuned.onyx_*.bin): the same OUT.isp.

usage: camtuning_v5.py TUNED.bin OUT.isp     (camtuning_v5.py TUNED.bin -   lists what is there only)

What it reads and what it makes are the vendor's and stay out of the repository (root26-darwin.sh takes them from CAMERA_TUNE).

The file: at 0xa4 the number of sections and { kind, offset, size } each; section 0 the symbols, 60 bytes each { id, name[32], kind,
number, parent, offset, size, value }; 1 the data; 3 the values, 16 bytes each { id, offset, size, ? }. A module's tree is
(count, value) and each node 24 bytes { from, to, count, value, ?, leaf }: count 0 is a leaf. Taken:

  cc14_ipe_v2    the colour matrix: the leaf's first nine floats, by rows
  lsc502_tfe_v2  the lens shading: the leaf's first 4 x 221 floats, R, Gr, Gb, B, each 13 rows of 17, 1.0 in the middle
  refPtV1        ten reference lights, red over green and blue over green, the bluest first

The levels above the scene's light are the flash, the HDR's and the tone mapping's gains: the branch without any (gain 1) is taken.
"""
import struct
import sys

REFERENCE_CCTS = (10000, 7500, 6500, 5000, 4150, 4000, 3800, 2850, 2300, 1900)         # (camtuning.py's: why there)
GRID = 17 * 13
LIGHTS, CCTS = 10, 6        # camera_isp.h's TUNE_LIGHTS and TUNE_CCTS


class Tuned:
    def __init__(self, data):
        self.data = data
        count = struct.unpack_from('<I', data, 0xa4)[0]
        parts = {k: (o, s) for k, o, s in (struct.unpack_from('<3I', data, 0xa8 + 12 * i) for i in range(count))}
        self.pool = parts[1][0]
        self.values, self.modules = {}, {}
        at, size = parts[3]
        for o in range(at, at + size, 16):
            sid, offset, length, _ = struct.unpack_from('<4I', data, o)
            self.values[sid] = (offset, length)
        at, size = parts[0]
        for o in range(at, at + size, 60):
            name = data[o + 4:o + 36].split(b'\0')[0].decode('latin1')
            _, _, _, offset, length, _ = struct.unpack_from('<6I', data, o + 36)
            self.modules.setdefault(name, data[self.pool + offset:self.pool + offset + length])

    def value(self, sid):
        offset, length = self.values[sid]
        return self.data[self.pool + offset:self.pool + offset + length]

    def leaves(self, count, sid, path=()):
        """((from, to) of every level, the leaf's bytes) in the file's order"""
        nodes = self.value(sid)
        if len(nodes) != count * 24:
            raise SystemExit('a level of %d nodes has %d bytes' % (count, len(nodes)))
        for i in range(count):
            low, high, n, below, _, leaf = struct.unpack_from('<2f4I', nodes, 24 * i)
            here = path + ((round(low, 3), round(high, 3)),)
            if n == 0:
                yield here, self.value(leaf)
            else:
                yield from self.leaves(n, below, here)


def table(tuned, name, word, floats):
    """[(lux from, lux to, [(cct from, cct to, values)])] of the branch for no flash, no HDR and no tone mapping"""
    branches = {}
    for path, leaf in tuned.leaves(*struct.unpack_from('<2I', tuned.modules[name], 4 * word)):
        branches.setdefault(path[:-2], []).append((path[-2], path[-1], struct.unpack_from('<%df' % floats, leaf)))
    first = next(iter(branches))
    plain = [b for b in branches if b[0] == first[0] and all(low <= 1 <= high for low, high in b[1:] if (low, high) != (0, 0))]
    chosen = plain[0] if plain else first
    lights = {}
    for lux, cct, values in branches[chosen]:
        lights.setdefault(lux, []).append((*cct, values))
    out = [(*lux, sorted(ccts, key=lambda c: c[0])) for lux, ccts in sorted(lights.items())]
    if len(out) > LIGHTS or any(len(c) > CCTS for _, _, c in out):
        raise SystemExit('%s: more ranges than camera_isp.h has room for' % name)
    print('%s: branch %s of %d' % (name, chosen, len(branches)))
    return out


def references(tuned):
    f = struct.unpack_from('<36f', tuned.modules['refPtV1'])[6:26]
    points = list(zip(f[0::2], f[1::2]))
    good = all(0.1 < r < 3 and 0.1 < b < 3 for r, b in points) and points == sorted(points)
    return [(r, b, cct) for (r, b), cct in zip(points, REFERENCE_CCTS)] if good and len(REFERENCE_CCTS) == 10 else []


def main():
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    tuned = Tuned(open(sys.argv[1], 'rb').read())
    ccm, lsc, refs = table(tuned, 'cc14_ipe_v2', 16, 9), table(tuned, 'lsc502_tfe_v2', 97, 4 * GRID), references(tuned)
    for low, high, ccts in ccm:
        for a, b, m in ccts:
            print('  matrix, lux %g to %g, %g to %g K: %s' % (low, high, a, b, ' '.join('%.3f' % x for x in m)))
            if any(abs(sum(m[i:i + 3]) - 1) > 0.02 for i in (0, 3, 6)):
                raise SystemExit('a matrix whose rows do not sum to 1')
    for low, high, ccts in lsc:
        for a, b, g in ccts:
            print('  shading, lux %g to %g, %g to %g K: most %.2f, least %.2f' % (low, high, a, b, max(g), min(g)))
            if not 0.9 < min(g) <= max(g) < 12:
                raise SystemExit('a shading grid that is none')
    print('  reference lights:', ' '.join('%.3f/%.3f/%g' % r for r in refs) or 'none')
    if sys.argv[2] == '-':
        return
    out = b'RWCISP02'
    for module in (ccm, lsc):
        out += struct.pack('<I', len(module))
        for low, high, ccts in module:
            out += struct.pack('<2fI', low, high, len(ccts))
            for a, b, values in ccts:
                out += struct.pack('<2f%df' % len(values), a, b, *values)
    out += struct.pack('<I', len(refs)) + b''.join(struct.pack('<3f', *r) for r in refs)
    open(sys.argv[2], 'wb').write(out)
    print('%s: %d bytes' % (sys.argv[2], len(out)))


if __name__ == '__main__':
    main()
