#!/usr/bin/env python3
"""pull-rom.py ROM_IMAGES OUT [--lp LP_DIR]: extract POCO F7 (onyx) firmware, sensor configs, and ACDB from a
HyperOS fastboot/OTA ROM images/ folder into a PULLED tree that arrange-phone-files.py reads — no rooted phone needed.

Reads only ROM_IMAGES (and optional --lp dir containing unpacked vendor_a.img & odm_a.img); writes only OUT:
  OUT/DEVICE                        "onyx"
  OUT/vendor/firmware_mnt/image/    from modem.img (ADSP, IPA, WCN7750 WPSS/ucode/board-data/regdb)
  OUT/vendor/bt_firmware/image/     from bluetooth.img (ornbtfw10.*, ornnv10.bin)
  OUT/vendor/modem_firmware/image/  from modemfirmware.img (modem.*, modem_dtb.*, modem_pr/)
  OUT/vendor/firmware/              from vendor_a.img (gen80600_gmu.bin, gen80000_{sqe,aqe}.fw)
  OUT/vendor/etc/sensors/           from vendor_a.img
  OUT/odm/firmware/                 from odm_a.img (gen80000_zap.mbn, o10u/novatek_nt38771_o10u_fw_*.bin)
  OUT/odm/etc/sensors/config/       from odm_a.img
  OUT/odm/etc/acdbdata/Fluence/     from odm_a.img (Fluence_acdb_cal.acdb)
  OUT/partitions/boot_a.img         boot.img (when present, for AVB footer extraction)

If --lp is omitted, vendor_a.img and odm_a.img are searched in ROM_IMAGES directly, or unpacked from super.img
(or split super.img.0..N) via simg2img + lpunpack into a temporary folder.
"""
import argparse
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import erofs


def die(msg: str) -> None:
    sys.exit(f"pull-rom: {msg}")


def run(cmd: list[str]) -> None:
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        die(f"{' '.join(cmd)} failed:\n{r.stdout}{r.stderr}")


def mcopy_tree(fat_img: Path, src_dir: str, dst_dir: Path) -> None:
    if not shutil.which("mcopy"):
        die("mcopy (mtools) is required to read FAT images")
    dst_dir.mkdir(parents=True, exist_ok=True)
    # mcopy -s -n -p -i IMG ::/image/* DST
    r = subprocess.run(
        ["mcopy", "-s", "-n", "-i", str(fat_img), f"::{src_dir}/*", str(dst_dir)],
        capture_output=True, text=True,
    )
    if r.returncode != 0:
        die(f"mcopy {fat_img.name}::{src_dir} failed:\n{r.stdout}{r.stderr}")


def find_or_unpack_lp(rom_dir: Path, lp_dir: Path | None, tmp: Path) -> tuple[Path, Path]:
    for cand in ([lp_dir] if lp_dir else []) + [rom_dir]:
        v = cand / "vendor_a.img"
        o = cand / "odm_a.img"
        if not v.is_file():
            v = cand / "vendor.img"
        if not o.is_file():
            o = cand / "odm.img"
        if v.is_file() and o.is_file():
            return v, o

    # Fall back to unpacking super.img or super.img.0..N
    if not shutil.which("simg2img") or not shutil.which("lpunpack"):
        die("vendor_a.img / odm_a.img not found and simg2img/lpunpack not installed; pass --lp DIR")

    super_parts: list[Path] = []
    if (rom_dir / "super.img").is_file():
        super_parts = [rom_dir / "super.img"]
    else:
        i = 0
        while (rom_dir / f"super.img.{i}").is_file():
            super_parts.append(rom_dir / f"super.img.{i}")
            i += 1
    if not super_parts:
        die(f"no vendor_a.img/odm_a.img or super.img* in {rom_dir}; pass --lp DIR")

    raw_super = tmp / "super.raw.img"
    print(f"  unpacking {len(super_parts)} super image chunk(s)...")
    run(["simg2img", *[str(p) for p in super_parts], str(raw_super)])
    lp_out = tmp / "lp"
    lp_out.mkdir()
    run(["lpunpack", "-p", "vendor_a", "-p", "odm_a", str(raw_super), str(lp_out)])
    raw_super.unlink(missing_ok=True)
    v, o = lp_out / "vendor_a.img", lp_out / "odm_a.img"
    if not v.is_file() or not o.is_file():
        die("lpunpack did not produce vendor_a.img and odm_a.img")
    return v, o


def extract_erofs_item(fs: erofs.Erofs, src_path: str, dst_path: Path) -> int:
    nid = fs.find(src_path)
    dst_path.parent.mkdir(parents=True, exist_ok=True)
    return fs.extract(nid, str(dst_path))


def main() -> None:
    ap = argparse.ArgumentParser(description="Extract POCO F7 (onyx) files from a HyperOS ROM images/ directory.")
    ap.add_argument("rom_images", type=Path, help="Path to ROM images/ folder containing modem.img, bluetooth.img, etc.")
    ap.add_argument("out", type=Path, help="Output PULLED directory (must not exist)")
    ap.add_argument("--lp", type=Path, default=None, help="Directory with pre-unpacked vendor_a.img and odm_a.img")
    args = ap.parse_args()

    rom = args.rom_images
    out = args.out
    if not rom.is_dir():
        die(f"{rom} is not a directory")
    if out.exists():
        die(f"{out} exists: give a new folder")

    for req in ("modem.img", "bluetooth.img", "modemfirmware.img"):
        if not (rom / req).is_file():
            die(f"missing {req} in {rom}")

    out.mkdir(parents=True)
    (out / "DEVICE").write_text("onyx\n")
    (out / "SOURCE.txt").write_text(f"ROM {rom}\n")

    print("  modem.img -> vendor/firmware_mnt/image/")
    mcopy_tree(rom / "modem.img", "/image", out / "vendor/firmware_mnt/image")

    print("  bluetooth.img -> vendor/bt_firmware/image/")
    mcopy_tree(rom / "bluetooth.img", "/image", out / "vendor/bt_firmware/image")

    print("  modemfirmware.img -> vendor/modem_firmware/image/")
    mcopy_tree(rom / "modemfirmware.img", "/image", out / "vendor/modem_firmware/image")

    with tempfile.TemporaryDirectory(prefix="onyx-rom-lp-") as td:
        vendor_img, odm_img = find_or_unpack_lp(rom, args.lp, Path(td))

        print(f"  {vendor_img.name} -> vendor/firmware & vendor/etc/sensors")
        vfs = erofs.Erofs(str(vendor_img))
        for f in ("gen80600_gmu.bin", "gen80000_sqe.fw", "gen80000_aqe.fw"):
            extract_erofs_item(vfs, f"firmware/{f}", out / "vendor/firmware" / f)
        extract_erofs_item(vfs, "etc/sensors", out / "vendor/etc/sensors")

        print(f"  {odm_img.name} -> odm/firmware, odm/etc/sensors/config, odm/etc/acdbdata/Fluence")
        ofs = erofs.Erofs(str(odm_img))
        extract_erofs_item(ofs, "firmware/gen80000_zap.mbn", out / "odm/firmware/gen80000_zap.mbn")
        extract_erofs_item(ofs, "firmware/o10u", out / "odm/firmware/o10u")
        extract_erofs_item(ofs, "etc/sensors/config", out / "odm/etc/sensors/config")
        extract_erofs_item(ofs, "etc/acdbdata/Fluence", out / "odm/etc/acdbdata/Fluence")

    if (rom / "boot.img").is_file():
        (out / "partitions").mkdir(parents=True, exist_ok=True)
        shutil.copyfile(rom / "boot.img", out / "partitions/boot_a.img")

    print(f"pull-rom: {out}. Next: python3 tools/ios-hyper/phone/arrange-phone-files.py {out} ARRANGED")


if __name__ == "__main__":
    main()
