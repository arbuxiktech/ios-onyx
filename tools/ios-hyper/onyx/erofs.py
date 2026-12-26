#!/usr/bin/env python3
"""erofs.py IMAGE ls PATH | extract PATH OUTDIR: read an EROFS image (Android's vendor, odm) without root or erofs-utils.

Formats after Linux' fs/erofs (erofs_fs.h, zmap.c): plain and inline files, LZ4 with one-block clusters, full and compact
indexes. What is not read here (large clusters, tail packing, fragments, chunks, other compressions) is an error, never a
wrong file: a cluster that does not give exactly the bytes its index promises stops the program.
"""
import ctypes
import os
import stat
import struct
import sys

ADVISE_COMPACTED_2B, ADVISE_BIG_1, ADVISE_BIG_2, ADVISE_INLINE, ADVISE_INTERLACED, ADVISE_FRAGMENT = 1, 2, 4, 8, 16, 32
PLAIN, HEAD1, NONHEAD, HEAD2 = range(4)


class Error(Exception):
    pass


class Erofs:
    def __init__(self, path):
        self.f = open(path, 'rb')
        sb = self.at(1024, 128)
        if struct.unpack_from('<I', sb)[0] != 0xE0F5E1E2:
            raise Error(f'{path}: not an EROFS image')
        self.block = 1 << sb[12]
        self.root = struct.unpack_from('<H', sb, 14)[0]
        self.meta = struct.unpack_from('<I', sb, 40)[0]
        self.lz4 = ctypes.CDLL('liblz4.so.1')

    def at(self, offset, size):
        self.f.seek(offset)
        data = self.f.read(size)
        if len(data) != size:
            raise Error(f'the image ends before {offset + size:#x}')
        return data

    def inode(self, nid):
        off = self.meta * self.block + nid * 32
        h = self.at(off, 32)
        fmt, xattrs, mode = struct.unpack_from('<HHH', h)
        if fmt & 1:
            size, length = struct.unpack_from('<Q', h, 8)[0], 64
        else:
            size, length = struct.unpack_from('<I', h, 8)[0], 32
        end = off + length + (12 + (xattrs - 1) * 4 if xattrs else 0)
        return {'mode': mode, 'size': size, 'layout': fmt >> 1 & 7, 'block': struct.unpack_from('<I', h, 16)[0], 'end': end}

    def data(self, ino):
        size, layout = ino['size'], ino['layout']
        if size == 0:
            return b''
        if layout == 0:
            return self.at(ino['block'] * self.block, size)
        if layout == 2:
            whole = size // self.block * self.block
            if size == whole:
                whole -= self.block     # (the last block is the inline one)
            return (self.at(ino['block'] * self.block, whole) if whole else b'') + self.at(ino['end'], size - whole)
        if layout in (1, 3):
            return self.compressed(ino)
        raise Error(f'file layout {layout} is not read here')

    def compressed(self, ino):
        base = (ino['end'] + 7) & ~7
        h = self.at(base, 8)
        advise, algorithm, bits = struct.unpack_from('<H', h, 4)[0], h[6], 12 + (h[7] & 7)
        if advise & (ADVISE_BIG_1 | ADVISE_BIG_2 | ADVISE_INLINE | ADVISE_FRAGMENT) or h[7] >> 7 or algorithm & 15:
            raise Error(f'compression not read here (advise {advise:#x}, algorithm {algorithm:#x}, clusters {h[7]:#x})')
        cluster = 1 << bits
        count = (ino['size'] + cluster - 1) // cluster
        index = self.full(base + 8, count) if ino['layout'] == 1 else self.compact(base + 8, count, advise)
        out = bytearray(ino['size'])
        heads = [(i * cluster + off, kind, blk) for i, (kind, off, blk) in enumerate(index) if kind != NONHEAD]
        if heads and heads[-1][0] == ino['size']:
            heads.pop()         # (only says where the file ends)
        if not heads or heads[0][0] != 0:
            raise Error('the first cluster does not begin the file')
        for n, (start, kind, blk) in enumerate(heads):
            end = min(heads[n + 1][0] if n + 1 < len(heads) else ino['size'], ino['size'])
            raw, want = self.at(blk * self.block, self.block), end - start
            if want <= 0:
                raise Error('clusters out of order')
            if kind == PLAIN:
                if want > self.block:
                    raise Error('a plain cluster of more than a block')
                if advise & ADVISE_INTERLACED:
                    turn = start % self.block
                    raw = raw[turn:] + raw[:turn]
                out[start:end] = raw[:want]
                continue
            source = raw.lstrip(b'\0')   # (zeros come first: LZ4_0PADDING)
            target = ctypes.create_string_buffer(want)
            got = self.lz4.LZ4_decompress_safe_partial(source, target, len(source), want, want)
            if got != want:
                raise Error(f'LZ4: block {blk:#x} gives {got} bytes, not {want}')
            out[start:end] = target.raw
        return bytes(out)

    def full(self, at, count):
        # (legacy index: 8 bytes of padding after the header)
        table = self.at(at + 8, count * 8)
        return [(a & 3, off, blk) for a, off, blk in struct.iter_unpack('<HHI', table)]

    def compact(self, at, count, advise):
        first = min((32 - at % 32) // 4 & 7, count)
        twos = (count - first) // 16 * 16 if advise & ADVISE_COMPACTED_2B else 0
        index = []

        def pack(size, entries, width):
            nonlocal at
            p = self.at(at, size)
            at += size
            blk, word = struct.unpack_from('<I', p, size - 4)[0], int.from_bytes(p[:size - 4], 'little')
            for i in range(entries):
                v = word >> i * width
                kind = v >> 12 & 3
                blk += kind != NONHEAD
                if len(index) < count:
                    index.append((kind, v & 0xfff, blk))

        while len(index) < first:
            pack(8, 2, 16)
        for _ in range(twos // 16):
            pack(32, 16, 14)
        while len(index) < count:
            pack(8, 2, 16)
        return index

    def entries(self, ino):
        data = self.data(ino)
        for b in range(0, len(data), self.block):
            blk = data[b:b + self.block]
            n = struct.unpack_from('<H', blk, 8)[0] // 12
            offs = [struct.unpack_from('<H', blk, i * 12 + 8)[0] for i in range(n)] + [len(blk)]
            for i in range(n):
                name = blk[offs[i]:offs[i + 1]].split(b'\0')[0].decode()
                if name not in ('.', '..'):
                    if '/' in name or not name:
                        raise Error(f'a name that is none: {name!r}')
                    yield name, struct.unpack_from('<Q', blk, i * 12)[0]

    def find(self, path):
        nid = self.root
        for part in path.strip('/').split('/'):
            if part:
                found = dict(self.entries(self.inode(nid))).get(part)
                if found is None:
                    raise Error(f'no {path} in the image')
                nid = found
        return nid

    def extract(self, nid, out):
        ino = self.inode(nid)
        if stat.S_ISDIR(ino['mode']):
            os.makedirs(out, exist_ok=True)
            return sum(self.extract(n, os.path.join(out, name)) for name, n in self.entries(ino))
        if stat.S_ISREG(ino['mode']):
            with open(out, 'wb') as f:
                f.write(self.data(ino))
            return 1
        return 0            # (links are left out: what they name is extracted where it is)


def main():
    if len(sys.argv) == 4 and sys.argv[2] == 'ls':
        fs = Erofs(sys.argv[1])
        for name, nid in fs.entries(fs.inode(fs.find(sys.argv[3]))):
            ino = fs.inode(nid)
            print(f"{stat.filemode(ino['mode'])} {ino['size']:>10} {name}")
    elif len(sys.argv) == 5 and sys.argv[2] == 'extract':
        fs = Erofs(sys.argv[1])
        print(fs.extract(fs.find(sys.argv[3]), sys.argv[4]), 'files')
    else:
        sys.exit(__doc__)


if __name__ == '__main__':
    try:
        main()
    except Error as e:
        sys.exit(f'erofs.py: {e}')
