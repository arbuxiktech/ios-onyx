#!/usr/bin/env python3
"""Replace the embedded ONYX V36 loader inside uefi/onyx/firmware.fd with chainload.efi."""
import lzma
import shutil
import struct
import subprocess
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
UEFI_DIR = REPO / "uefi/onyx"
ORIG_FD = UEFI_DIR / "firmware.v36.fd"
OUT_FD = UEFI_DIR / "firmware.fd"
CHAINLOAD_C = REPO / "tools/ios-hyper/chainload.c"

EMBEDDED_PE_OFF = 0x2CDD04
EMBEDDED_PE_SIZE = 0x10400
FFS_OFF = 0xD000
LZMA_OFF = 0xD030


def build_chainload_efi() -> bytes:
    with tempfile.TemporaryDirectory(prefix="onyx-chainload-") as td:
        obj = Path(td) / "chainload.obj"
        efi = Path(td) / "chainload.efi"
        subprocess.run([
            "/usr/bin/clang", "--target=aarch64-unknown-windows",
            "-ffreestanding", "-fno-builtin", "-fno-stack-protector",
            "-fshort-wchar", "-mgeneral-regs-only", "-O2",
            "-DPAYLOAD_BASE=0xA8000000ULL",
            "-c", str(CHAINLOAD_C), "-o", str(obj),
        ], check=True)
        subprocess.run([
            "/usr/bin/lld-link", "/subsystem:efi_application", "/entry:efi_main",
            "/nodefaultlib", "/Brepro", f"/out:{efi}", str(obj),
        ], check=True)
        data = efi.read_bytes()
    assert data[:2] == b"MZ" and len(data) <= EMBEDDED_PE_SIZE, f"Unexpected chainload.efi size {len(data)}"
    return data


def compress_edk2_lzma(raw: bytes) -> bytes:
    """Compress with LZMA1 (EDK2 LzmaCustomDecompressLib format: 5-byte props + 8-byte LE size + stream)."""
    filters = [{"id": lzma.FILTER_LZMA1, "preset": 6, "dict_size": 16 * 1024 * 1024}]
    stream = lzma.compress(raw, format=lzma.FORMAT_RAW, filters=filters)
    # 5-byte LZMA properties: lc=3, lp=0, pb=2 -> 0x5d; dict_size = 16MB -> 0x01000000
    props = struct.pack("<BIQ", 0x5D, 16 * 1024 * 1024, len(raw))
    return props + stream


def ffs_header_checksum(hdr24: bytearray) -> int:
    # EDK2 FFS header checksum covers bytes 0..23 excluding IntegrityCheck (16..17) and State (23)
    s = 0
    for i in range(23):
        if i in (16, 17):
            continue
        s = (s + hdr24[i]) & 0xFF
    return (-s) & 0xFF


def main():
    if not ORIG_FD.exists():
        shutil.copy2(OUT_FD, ORIG_FD)
    fd = bytearray(ORIG_FD.read_bytes())
    assert len(fd) == 0x300000

    # Decompress FVMAIN
    orig_dec = bytearray(lzma.LZMADecompressor().decompress(fd[LZMA_OFF:]))
    assert orig_dec[EMBEDDED_PE_OFF:EMBEDDED_PE_OFF + 2] == b"MZ"

    chainload = build_chainload_efi()
    print(f"chainload.efi: {len(chainload)} bytes (slot: {EMBEDDED_PE_SIZE} bytes)")
    padded = chainload + b"\x00" * (EMBEDDED_PE_SIZE - len(chainload))
    orig_dec[EMBEDDED_PE_OFF:EMBEDDED_PE_OFF + EMBEDDED_PE_SIZE] = padded

    # Re-compress FVMAIN
    new_lzma = compress_edk2_lzma(bytes(orig_dec))
    # Verify EDK2 LZMA round-trip
    check_dec = lzma.LZMADecompressor().decompress(new_lzma)
    assert check_dec == bytes(orig_dec), "LZMA round-trip mismatch!"

    new_sec_size = 0x18 + len(new_lzma)
    new_ffs_size = 0x18 + new_sec_size
    assert FFS_OFF + new_ffs_size <= len(fd), f"Compressed FV too big: {new_ffs_size:#x}"

    # Clear old FFS area to 0xFF
    fd[FFS_OFF:] = b"\xFF" * (len(fd) - FFS_OFF)

    # Restore FFS + GUID section headers from original, update sizes + header checksum
    orig_bytes = ORIG_FD.read_bytes()
    ffs_hdr = bytearray(orig_bytes[FFS_OFF:FFS_OFF + 24])
    sec_hdr = bytearray(orig_bytes[FFS_OFF + 24:FFS_OFF + 48])

    ffs_hdr[20:23] = new_ffs_size.to_bytes(3, "little")
    ffs_hdr[16] = ffs_header_checksum(ffs_hdr)
    ffs_hdr[17] = 0xAA  # FFS_FIXED_CHECKSUM (attrs bit 0x40 is 0)

    sec_hdr[0:3] = new_sec_size.to_bytes(3, "little")

    fd[FFS_OFF:FFS_OFF + 24] = ffs_hdr
    fd[FFS_OFF + 24:FFS_OFF + 48] = sec_hdr
    fd[LZMA_OFF:LZMA_OFF + len(new_lzma)] = new_lzma

    OUT_FD.write_bytes(bytes(fd))
    print(f"Patched {OUT_FD}: new_lzma={len(new_lzma)} bytes, ffs_size={new_ffs_size:#x}, hdr_cksum={ffs_hdr[16]:#04x}")


if __name__ == "__main__":
    main()
