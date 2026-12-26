#!/usr/bin/env python3
"""Package POCO F7 (onyx) ios-hyper boot image + fastboot sparse system27 image."""
import gzip
import hashlib
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import zlib
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
UEFI_DIR = REPO / "uefi/onyx"
BOOT_DIR = REPO / "build/ios-hyper/boot"
OUT_DIR = Path(os.environ["ONYX_OUT"]).resolve() if os.environ.get("ONYX_OUT") else REPO / "build/ios-hyper/out"
NEW_FD = REPO / "build/ios-hyper/uefi/onyx.fd"    # uefi/build-onyx.sh
MKPAYLOAD = REPO / "arch/arm64/boot/mkpayload.py"
LOADER_EFI = REPO / "arch/arm64/boot/loader.efi"
CLANG = Path("/usr/bin/clang")
LLD = Path("/usr/bin/ld.lld")
OBJCOPY = Path("/usr/bin/llvm-objcopy")

FD_BASE = 0xA7100000
FD_SIZE = 0x00300000
PAYLOAD_BASE = 0xA8000000
# What the loader and the chainloader in firmware.fd take (PAYLOAD_MAX_SIZE in conventions.h and chainload.c): a larger
# payload is "damaged" to them, and UEFI then says "No Operating System Found". (The firmware reserves 256 MB.)
PAYLOAD_MAX = 64 << 20
KERNEL_VIRT_BASE = 0xFFFFFFF004000000
RESIDENT_RD_OFFSET = 0x08000000         # conventions.h: the second disk, from the kernel's base
PAGE_SIZE = 4096


def align_up(n: int, a: int) -> int:
    return (n + a - 1) & ~(a - 1)


def check_layout(payload_size: int) -> None:
    """The loader's own two refusals (payload.c parse_payload, run.c run_kernel), before the phone finds them."""
    if payload_size - 8 > PAYLOAD_MAX - 8:
        sys.exit(f"payload {payload_size} bytes: more than the {PAYLOAD_MAX} the loader takes")
    kernel = (BOOT_DIR / "kernel").read_bytes()
    at, top = 32, 0
    for _ in range(struct.unpack_from("<I", kernel, 16)[0]):
        cmd, size = struct.unpack_from("<II", kernel, at)
        if cmd == 0x19:
            vmaddr, vmsize = struct.unpack_from("<QQ", kernel, at + 24)
            top = max(top, vmaddr + vmsize) if vmsize else top
        at += size
    end = align_up(top - KERNEL_VIRT_BASE, 0x4000) + align_up((BOOT_DIR / "root.apfs").stat().st_size, 0x4000)
    if end > RESIDENT_RD_OFFSET:
        sys.exit(f"kernel and root.apfs end at {end:#x}, past the second disk at {RESIDENT_RD_OFFSET:#x}")
    print(f"  layout: payload {payload_size} of {PAYLOAD_MAX}, kernel and root end at {end:#x} of {RESIDENT_RD_OFFSET:#x}")


def build_shim(out_bin: Path, fd_size: int, payload_size: int) -> bytes:
    with tempfile.TemporaryDirectory(prefix="onyx-hyper-shim-") as td:
        obj = Path(td) / "shim.o"
        elf = Path(td) / "shim.elf"
        subprocess.run([
            str(CLANG), "--target=aarch64-unknown-none", "-c",
            f"-DFD_BASE={FD_BASE}", f"-DFD_SIZE={fd_size}",
            f"-DPAYLOAD_BASE={PAYLOAD_BASE}", f"-DPAYLOAD_SIZE={payload_size}",
            f"-DIMAGE_SIZE={4096 + fd_size + payload_size}",
            str(UEFI_DIR / "ram_boot_shim.S"), "-o", str(obj),
        ], check=True)
        subprocess.run([str(LLD), "--image-base=0", "-Ttext=0", "--build-id=none", str(obj), "-o", str(elf)], check=True)
        subprocess.run([str(OBJCOPY), "-O", "binary", str(elf), str(out_bin)], check=True)
    data = out_bin.read_bytes()
    assert len(data) == 4096 and data[56:60] == b"ARM\x64"
    return data


def package(name, cmdline, fd_bytes, dtb, ramdisk):
    # The kernel takes 607 characters and the loader puts its own first (run.c): on onyx "debug=0x8 " 10, lowdma= 32,
    # "rd=md0 " 7 and, with the loader's UFS service, ufs_shared_pa= 33: 82. It starts nothing that does not fit.
    assert len(cmdline) <= 525, f"{name}: the boot line does not fit ({len(cmdline)} characters)"
    payload_path = BOOT_DIR / ("payload-onyx-" + name.split(".")[0] + ".bin")
    subprocess.run([
        sys.executable, str(MKPAYLOAD), "-o", str(payload_path),
        f"loader.efi={LOADER_EFI}",
        f"kernel={BOOT_DIR / 'kernel'}",
        f"resident={BOOT_DIR / 'flashboot.apfs'}",
        f"ramdisk={BOOT_DIR / 'root.apfs'}",
        "--cmdline", cmdline,
    ], check=True)
    payload = payload_path.read_bytes()
    payload += b"\0" * (-len(payload) % 16)
    check_layout(len(payload))
    hdr_path = UEFI_DIR / "android_v4_hdr.bin"
    if hdr_path.exists():
        hdr = bytearray(hdr_path.read_bytes())
    else:
        # Standard 4 KiB Android boot image v4 header (header_size=1584, header_version=4, sig_size=4096).
        hdr = bytearray(PAGE_SIZE)
        hdr[0:8] = b"ANDROID!"
        struct.pack_into("<I", hdr, 20, 1584)
        struct.pack_into("<I", hdr, 40, 4)
        struct.pack_into("<I", hdr, 1580, PAGE_SIZE)

    shim = build_shim(BOOT_DIR / "shim-onyx.bin", FD_SIZE, len(payload))
    raw = shim + fd_bytes + payload
    android_kernel = gzip.compress(raw, compresslevel=9, mtime=0) + dtb

    struct.pack_into("<II", hdr, 8, len(android_kernel), len(ramdisk))
    k_pad = align_up(len(android_kernel), PAGE_SIZE) - len(android_kernel)
    r_pad = align_up(len(ramdisk), PAGE_SIZE) - len(ramdisk)
    packed = bytes(hdr) + android_kernel + (b"\0" * k_pad) + ramdisk + (b"\0" * r_pad)

    out_boot = OUT_DIR / name
    out_boot.write_bytes(packed)

    # Round-trip verify
    dec = zlib.decompressobj(31)
    decoded = dec.decompress(packed[4096:4096 + len(android_kernel)]) + dec.flush()
    assert dec.eof and decoded == raw and dec.unused_data == dtb

    print(f"{name}: {len(packed)} bytes, sha256={hashlib.sha256(packed).hexdigest()}")
    print(f"  cmdline: {cmdline}")


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    seed_out = subprocess.check_output([sys.executable, str(REPO / "tools/identity.py"), "onyx"], text=True)
    seed = next(line.split("=", 1)[1].strip() for line in seed_out.splitlines() if line.startswith("identity="))

    mac = f"02:{seed[0:2]}:{seed[2:4]}:{seed[4:6]}:{seed[6:8]}:{seed[8:10]}"
    # island=2868 (12-23): the screen, its layout and the model all one phone's, as popsicle has it: 440 x 956 points. Before,
    # 2796: that phone's layout on the iPhone 11's 414 x 896 points at 2x -- applications laid out for a screen that is not
    # there, and fbscale=2 changed nothing (2x already), so no image was sharper than another. Now fbscale=2 is 880 x 1912
    # and without it 1320 x 2868. SAFE_BOOT and DIAGNOSTIC_ALL_OLDSCREEN keep 2796.
    safe_base = (
        f"root_apfs=ufs_ios ufs=2 ufs_native=1 ufs_write=1 var_flash=ufs sb_delay=8 bootcpu=1 cpus=8 park_small=0 "
        f"gpu=1 metal=1 metal_m2v=1 m2v_tele=0 m2v_block=16 m2v_pools=96 "
        f"fb_direct=0 fb_queue=1 fb_threads=4 fb_small=0 fbscale=2 "
        f"buttons=1 torch=3 cpufreq=1 ddr=2 thermal=2 th_trip=780 th_clear=700 vbat=1 "
        f"wifi=1 wifi_mac={mac} island=2868 identity={seed} launchd_unsecure_cache=1"
    )
    # Full driver set. The microphones and a call's sound (sm8735_mic.inc) are in the CALLS images only, until heard.
    full_base = (
        f"{safe_base} backlight=2 haptic=5 bt=2 cam=5 adsp=1 ssc=3 spk=1 battmgr=0 mpss=1 cell=1"
    )
    assert len(full_base) <= 480, f"cmdline too long ({len(full_base)} chars)"
    # PLAY & DIAGNOSTIC now enable the full onyx driver set with per-driver summary logs in loader.efi.
    # SAFE_BOOT + isolated TEST_* images are still built so any reset can be isolated immediately.
    test = f"-v {safe_base} loader_return_after=180 wifi_loud=1"
    diag = f"-v {full_base} loader_return_after=120 gpu_log=1 selftest=1"
    # (12-16) cell_data=1: the modem's data path (IPA) and with it calls; signal alone is proven on the phone, this is not yet.
    # selftest=1: five pings from the kernel once the session is up ("MOBILE DATA WORKS") and two buzzes of the motor.
    data = " cell_data=1"
    # (12-16) Control Center's buttons freeze the phone, and did before the motor worked. The loader's report (selftest=2)
    # says: GPU hangs, how long saves took, touch, who used the CPU, where SpringBoard, backboardd and audiomxd wait.
    # selftest=3: the same with nothing written to the storage while iOS runs (fs/ramfs/ramfs_flash.h).
    calls = f"{data} voice_audio=1 adsp_mic_ios=2"
    freeze = f"-v {full_base}{data} loader_return_after=180 selftest="
    gpu = (full_base + calls).replace(" fb_threads=4", "")
    direct = gpu.replace("fb_direct=0", "fb_direct=1")
    pop = gpu.replace(" m2v_tele=0", "")
    for _gone in (" fb_direct=0", " fb_queue=1", " fb_small=0", " fbscale=2", " thermal=2 th_trip=780 th_clear=700"):
        assert _gone in pop, _gone
        pop = pop.replace(_gone, "")
    pop += " cpu_live=2 gpu8_stock=1 gpu8_llcc=1 gpu8_iocoherent=1 touch_spi=1 thermal=3"
    popsw = pop.replace("touch_spi=1", "touch_spi=0")
    pop_auth = pop
    for _def in ("root_apfs=ufs_ios ", " var_flash=ufs", " sb_delay=8", " park_small=0",
                 " gpu=1", " metal=1", " metal_m2v=1", " m2v_block=16", " m2v_pools=96",
                 " cpufreq=1", " ddr=2", " vbat=1", " launchd_unsecure_cache=1"):
        pop_auth = pop_auth.replace(_def, "")
    variants = [
        ("ONYX_IOS_HYPER_FREEZE_TEST.img", freeze + "2"),
        ("ONYX_IOS_HYPER_FREEZE_NO_SAVE.img", freeze + "3"),
        # (the GPU with one queue, as before popsicle's preemption; without mobile data, for the line's length)
        ("ONYX_IOS_HYPER_FREEZE_ONE_QUEUE.img", (freeze + "2").replace(data, "") + " gpu8_preempt=0"),
        ("ONYX_IOS_HYPER_BOOT_DATA.img", full_base + data),
        ("ONYX_IOS_HYPER_DIAGNOSTIC_DATA.img",
         f"-v {full_base}{data} loader_return_after=180 selftest=1"),
        # (12-16) + a call's sound (the graphs come up only when the modem says a call has audio) and iOS's microphone
        ("ONYX_IOS_HYPER_CALLS.img", full_base + calls),
        # (without the camera, and with fb_threads left at its default, 4, for the line's length)
        ("ONYX_IOS_HYPER_DIAGNOSTIC_CALLS.img",
         f"-v {full_base}{calls} loader_return_after=300".replace(" fb_threads=4", "").replace(" cam=5", "")),
        # (12-17) the GPU's and the display's images: all CALLS has (fb_threads left at its default, 4, for the line's length) and
        #   GPU             the CPU copies every frame to the panel, as until now
        #   GPU_DIRECT      the display reads iOS's frame itself and scales it
        #   DIAGNOSTIC_GPU  GPU_DIRECT with the numbers in the picture's corner (MiniIOMobileFramebuffer.cpp, fb_numbers)
        #   DIAGNOSTIC_COPY GPU with the numbers: late frames, shaders kept and made, an app's last crash
        #   TEST_SYSMEM     GPU without the GPU's tile memory: is what still glitches made there? Slower
        #   GPU_SHARP       GPU_DIRECT with iOS's own 3x instead of fbscale=2
        ("ONYX_IOS_HYPER_GPU.img", gpu),
        ("ONYX_IOS_HYPER_GPU_DIRECT.img", direct),
        ("ONYX_IOS_HYPER_DIAGNOSTIC_GPU.img", direct + " fb_numbers=1"),
        ("ONYX_IOS_HYPER_DIAGNOSTIC_COPY.img", gpu + " fb_numbers=1"),
        ("ONYX_IOS_HYPER_DIAGNOSTIC_APP.img",
         full_base.replace(" fb_threads=4", "") + " fb_numbers=1 m2v_appdump=1 loader_return_after=180"),
        ("ONYX_IOS_HYPER_TEST_SYSMEM.img", gpu + " tu_debug=sysmem"),
        ("ONYX_IOS_HYPER_GPU_SHARP.img", direct.replace(" fbscale=2", "")),
        ("ONYX_IOS_HYPER_GPU_COPY_SHARP.img", gpu.replace(" fbscale=2", "")),
        # (12-18) the GPU set up as HyperOS sets it up (adreno_gen8.c): gpu8_stock=1 is ACD, the memory up to the speed's bus-max
        # while busy, ACV perfmode from 10944000 KB/s and the SMMU's ACTLR 0x32b; gpu8_irq=1 the core's interrupt instead of the
        # 200 us polls; gl_fastread=1 OpenGL ES 3 frames turned by the GPU and read straight into the surface.
        #   GPU_STOCK               all three (gpu8_stock=1 alone)
        #   DIAGNOSTIC_GPU_STOCK    the same with the numbers and the boot coherence test (gpu8_coherent=1: said, not used)
        #   GPU_IRQ / GPU_ACD       one of them alone, to tell which, should GPU_STOCK misbehave
        # (gpu8_stock=1 brings gpu8_irq=1 and gl_fastread=1 with it, for the line's length; the diagnostic one without a call's
        # sound, for the same reason)
        ("ONYX_IOS_HYPER_GPU_STOCK.img", gpu + " gpu8_stock=1"),
        ("ONYX_IOS_HYPER_DIAGNOSTIC_GPU_STOCK.img",
         gpu.replace(" voice_audio=1 adsp_mic_ios=2", "") + " gpu8_stock=1 gpu8_coherent=1 fb_numbers=1"),
        ("ONYX_IOS_HYPER_GPU_IRQ.img", gpu + " gpu8_irq=1"),
        ("ONYX_IOS_HYPER_GPU_ACD.img", gpu + " gpu8_acd=1"),
        # (12-18) the system cache (LLCC) slices for the GPU and its page walks, set and activated as HyperOS's driver does
        # (gpu8_llcc=1): separate until the phone shows "llcc: GPU slice ACTIVE" and nothing worse; the diagnostic one shows it
        ("ONYX_IOS_HYPER_GPU_LLCC.img", gpu + " gpu8_llcc=1"),
        ("ONYX_IOS_HYPER_DIAGNOSTIC_GPU_LLCC.img", gpu + " gpu8_llcc=1 fb_numbers=1"),
        # (12-18) HyperOS's own thermal limits (thermal.c thermal=3: the cores' and GPU's caps of its normal, charge and game
        # scenes, by the battery's temperature, under the die's own limiter); the diagnostic one shows the numbers
        ("ONYX_IOS_HYPER_GPU_THERMAL.img", gpu.replace(" thermal=2", " thermal=3")),
        ("ONYX_IOS_HYPER_DIAGNOSTIC_GPU_THERMAL.img", gpu.replace(" thermal=2", " thermal=3") + " fb_numbers=1"),
        ("ONYX_IOS_HYPER_DIAGNOSTIC_SHARP.img", gpu.replace(" fbscale=2", "") + " fb_numbers=1"),
        # (12-18) a game measured: GPU_STOCK with the numbers on the screen and the app's GPU telemetry every 5 s
        # (crash_notes.h lines 17..20: frame GPU time, waits, GMEM/SYSMEM, pipelines made) and the touch per zone
        ("ONYX_IOS_HYPER_DIAGNOSTIC_GAME.img", gpu.replace(" m2v_tele=0", "") + " gpu8_stock=1 fb_numbers=1 m2v_tele=5"),
        # (12-18) the touch with one threshold for every cell, as this morning (touch_lite_us=7000 too would not fit the line)
        ("ONYX_IOS_HYPER_GPU_STOCK_TOUCH_OLD.img", gpu + " gpu8_stock=1 touch_cell=0"),
        # (12-18) the glitches (dashed streaks over the Phone app's card in the switcher, GPU_STOCK) found by elimination:
        # GPU_STOCK with one of Turnip's features off in every Metal process (HakiosMetalCA.m tu_debug -> TU_DEBUG):
        #   GLITCH_NOUBWC     no frame compression        GLITCH_NOLRZ      no low-resolution depth test
        #   GLITCH_SYSMEM     no tiles (GMEM): straight to memory      GLITCH_FLUSHALL   every cache flushed after each draw
        # (m2v_tele=0 left out: off without it as with it, and the line has no room)
        *[(f"ONYX_IOS_HYPER_GLITCH_{f.upper()}.img", gpu.replace(" m2v_tele=0", "") + f" gpu8_stock=1 tu_debug={f}")
          for f in ("noubwc", "nolrz", "sysmem", "flushall")],
        # (12-21) speed, everything known to cost against popsicle off at once (each part also has its own image above):
        #   gpu8_stock=1  HyperOS's GPU set-up (ACD, memory vote, SMMU ACTLR)
        #   gpu8_llcc=1   the 4.7 MB system cache for the GPU, and (adreno_gen8.c gen8_gpu_map) every GPU buffer outer
        #                 cacheable as KGSL maps them -- before, all GPU memory traffic went past it to the RAM
        #   fb_direct=1   the display reads iOS's frame itself (one pipe since 12-17): no CPU copy and 2x scale of each frame
        # FAST_COPY: the same with the CPU copy (should direct show grey or flicker); FAST_SHADERS: + Turnip's texture
        # prefetch and early preamble back on (tu_a825=3; turned off once for glitches on the glass: a test of their speed)
        ("ONYX_IOS_HYPER_GPU_FAST.img", gpu.replace(" m2v_tele=0", "").replace("fb_direct=0", "fb_direct=1") + " gpu8_stock=1 gpu8_llcc=1"),
        ("ONYX_IOS_HYPER_DIAGNOSTIC_GPU_FAST.img",
         gpu.replace(" m2v_tele=0", "").replace("fb_direct=0", "fb_direct=1").replace(" voice_audio=1 adsp_mic_ios=2", "") +
         " gpu8_stock=1 gpu8_llcc=1 fb_numbers=1 m2v_tele=5"),
        ("ONYX_IOS_HYPER_GPU_FAST_COPY.img", gpu.replace(" m2v_tele=0", "") + " gpu8_stock=1 gpu8_llcc=1"),
        ("ONYX_IOS_HYPER_GPU_FAST_SHADERS.img",
         gpu.replace(" m2v_tele=0", "").replace("fb_direct=0", "fb_direct=1") + " gpu8_stock=1 gpu8_llcc=1 tu_a825=3"),
        # (12-21) full resolution: iOS's own 3x instead of fbscale=2 (half the panel's pixels, stretched 2x). SHARP: direct
        # (dd: says why not, if not); SHARP_COPY: the CPU copy, as DIAGNOSTIC_SHARP showed; DIAGNOSTIC: direct + the numbers
        ("ONYX_IOS_HYPER_GPU_FAST_SHARP.img",
         gpu.replace(" m2v_tele=0", "").replace("fb_direct=0", "fb_direct=1").replace(" fbscale=2", "") + " gpu8_stock=1 gpu8_llcc=1"),
        ("ONYX_IOS_HYPER_GPU_FAST_SHARP_COPY.img", gpu.replace(" m2v_tele=0", "").replace(" fbscale=2", "") + " gpu8_stock=1 gpu8_llcc=1"),
        ("ONYX_IOS_HYPER_DIAGNOSTIC_GPU_FAST_SHARP.img",
         gpu.replace(" m2v_tele=0", "").replace("fb_direct=0", "fb_direct=1").replace(" fbscale=2", "").replace(
             " voice_audio=1 adsp_mic_ios=2", "") + " gpu8_stock=1 gpu8_llcc=1 fb_numbers=1"),
        # (12-21) GPU buffers cached and coherent, as HyperOS has them (gpu8_iocoherent: only once the boot test says COHERENT;
        # otherwise as before). Minecraft was CPU-bound: 32 fps with the GPU 26% busy on write-combined memory.
        ("ONYX_IOS_HYPER_GPU_TURBO.img",
         gpu.replace(" m2v_tele=0", "").replace("fb_direct=0", "fb_direct=1").replace(" fbscale=2", "") + " gpu8_stock=1 gpu8_llcc=1 gpu8_iocoherent=1"),
        ("ONYX_IOS_HYPER_DIAGNOSTIC_GPU_TURBO.img",
         gpu.replace(" m2v_tele=0", "").replace("fb_direct=0", "fb_direct=1").replace(" fbscale=2", "").replace(
             " voice_audio=1 adsp_mic_ios=2", "") + " gpu8_stock=1 gpu8_llcc=1 gpu8_iocoherent=1 fb_numbers=1 m2v_tele=5"),
        # (12-21) GPU_TURBO with the "what spins" report (selftest=2): back to the loader after 240 s, which shows who had the
        # CPU during the game, their busiest threads and the places they were caught at. Without call sound, for the length.
        ("ONYX_IOS_HYPER_GAME_CPU_REPORT.img",
         "-v " + gpu.replace(" m2v_tele=0", "").replace("fb_direct=0", "fb_direct=1").replace(" fbscale=2", "").replace(
             " voice_audio=1 adsp_mic_ios=2", "").replace(" torch=3", "") +
         " gpu8_stock=1 gpu8_llcc=1 gpu8_iocoherent=1 loader_return_after=240 selftest=2"),
        # (12-21) the same without -v: GAME_CPU_REPORT rebooted at the Apple logo once
        ("ONYX_IOS_HYPER_GAME_CPU_REPORT_QUIET.img",
         gpu.replace(" m2v_tele=0", "").replace("fb_direct=0", "fb_direct=1").replace(" fbscale=2", "").replace(
             " voice_audio=1 adsp_mic_ios=2", "").replace(" cam=5", "") +
         " gpu8_stock=1 gpu8_llcc=1 gpu8_iocoherent=1 loader_return_after=240 selftest=2"),
        # (12-21) DIAGNOSTIC_GPU_TURBO with our heat limit at 90 C (clear 82) instead of 78 (70): does the game speed up when the
        # cores are not held back from 78 C? th_critical (95) and the SoC's own limits hardware stay as they are
        ("ONYX_IOS_HYPER_DIAGNOSTIC_GPU_TURBO_HOT.img",
         gpu.replace(" m2v_tele=0", "").replace("fb_direct=0", "fb_direct=1").replace(" fbscale=2", "").replace(
             " voice_audio=1 adsp_mic_ios=2", "").replace("th_trip=780 th_clear=700", "th_trip=900 th_clear=820") +
         " gpu8_stock=1 gpu8_llcc=1 gpu8_iocoherent=1 fb_numbers=1 m2v_tele=5"),
        # (12-21) GPU_TURBO with only the busy groups of cores held up while the picture moves (cpu_live=1): the heat of every
        # core at 80% held Minecraft at 24-38 fps. Without the torch, for the line's length.
        ("ONYX_IOS_HYPER_GPU_COOL.img",
         gpu.replace(" m2v_tele=0", "").replace("fb_direct=0", "fb_direct=1").replace(" fbscale=2", "").replace(" torch=3", "") +
         " gpu8_stock=1 gpu8_llcc=1 gpu8_iocoherent=1 cpu_live=1"),
        ("ONYX_IOS_HYPER_DIAGNOSTIC_GPU_COOL.img",
         gpu.replace(" m2v_tele=0", "").replace("fb_direct=0", "fb_direct=1").replace(" fbscale=2", "").replace(
             " voice_audio=1 adsp_mic_ios=2", "").replace(" torch=3", "") +
         " gpu8_stock=1 gpu8_llcc=1 gpu8_iocoherent=1 cpu_live=1 fb_numbers=1 m2v_tele=5"),
        ("ONYX_IOS_HYPER_DIAGNOSTIC_GPU_COLDEST.img",
         gpu.replace(" m2v_tele=0", "").replace("fb_direct=0", "fb_direct=1").replace(" fbscale=2", "").replace(
             " voice_audio=1 adsp_mic_ios=2", "").replace(" torch=3", "") +
         " gpu8_stock=1 gpu8_llcc=1 gpu8_iocoherent=1 cpu_live=2 fb_numbers=1 m2v_tele=5"),
        # (12-21) popsicle's way: the drivers' own defaults for the screen (direct, two frames queued, full resolution) and
        # heat (watch only; the guard and the SoC's limits stay), the cores by their load, HyperOS's GPU memory, the touch
        # screen through the SPI engine by GPI DMA (touch_spi=1; =0 the software pins)
        # (12-22: all of these but the TOUCH_DMA ones with touch_spi=0, until the DMA touch no longer reboots the phone)
        ("ONYX_IOS_HYPER_GPU_POP.img", popsw),
        ("ONYX_IOS_HYPER_DIAGNOSTIC_GPU_POP.img", popsw.replace(" voice_audio=1 adsp_mic_ios=2", "") + " fb_numbers=1 m2v_tele=5"),
        ("ONYX_IOS_HYPER_GPU_POP_SHADERS.img", popsw + " tu_a825=3"),
        ("ONYX_IOS_HYPER_GPU_POP_SWTOUCH.img", popsw),
        # (12-21) and at half resolution, as popsicle draws (its board default fbscale=2)
        ("ONYX_IOS_HYPER_GPU_POP_HALF.img", popsw + " fbscale=2"),
        ("ONYX_IOS_HYPER_DIAGNOSTIC_GPU_POP_HALF.img",
         popsw.replace(" voice_audio=1 adsp_mic_ios=2", "") + " fbscale=2 fb_numbers=1 m2v_tele=5"),
        # (12-22) what held the games back, on by default from this day's Turnip and kernel on: waits for the GPU that sleep
        # (tu_wait), the programs' GPU memory cached for them too (tu_cached), Mesa's LRZ fix (always). OLDWAIT and UNCACHED:
        # one of them off, to see what it gives; RINGS: and the window server's GPU work ahead of the programs' (gpu8_rings)
        ("ONYX_IOS_HYPER_GPU_FIX.img", popsw + " fbscale=2"),
        ("ONYX_IOS_HYPER_GPU_FIX_SHARP.img", popsw),
        *[(f"ONYX_IOS_HYPER_DIAGNOSTIC_GPU_FIX{name}.img",
           popsw.replace(" voice_audio=1 adsp_mic_ios=2", "") + " fbscale=2 fb_numbers=1 m2v_tele=5" + more)
          for name, more in (("", ""), ("_OLDWAIT", " tu_wait=0"), ("_UNCACHED", " tu_cached=0"), ("_RINGS", " gpu8_rings=1"),
                             # (12-22) the Metal layer flushing every shared buffer at each submission, as before tu_coherent
                             ("_FLUSHES", " tu_coherent=0"),
                             # (12-22) buffers whose address the game has looked up under their lock at each use, as before
                             ("_LOCKS", " m2v_pin=0"))],
        # (12-22) the touch screen by GPI DMA, written anew: 45 s after the start, each step named on the screen before it is done;
        # and GPU_FIX with it from the start, for when that works
        ("ONYX_IOS_HYPER_DIAGNOSTIC_TOUCH_DMA.img", pop.replace(" voice_audio=1 adsp_mic_ios=2", "") +
         " fbscale=2 fb_numbers=1 m2v_tele=5 touch_spi_show=1"),
        ("ONYX_IOS_HYPER_GPU_FIX_TOUCH.img", pop + " fbscale=2"),
        # (2026-12-23) the everyday image by a plain name: the same, DIAGNOSTIC_ALL without the numbers on the screen
        ("ONYX_IOS_HYPER_PLAY.img", pop + " fbscale=2"),
        # (onyx, 2026-12-24) everyday image that keeps the Apple ID / iCloud signed in across reboots: PLAY + apple_id=1
        # (no overlay, no Mac; the first sign-in with DIAGNOSTIC_APPLE_NAC must already be done). Audio + camera stay normal.
        ("ONYX_IOS_HYPER_PLAY_APPLE.img", pop + " fbscale=2 apple_id=1"),
        # (onyx, 2026-12-24) UniXNU/AppleAuthStore full Apple ID / iCloud / APNs / App Store / FairPlay stack
        # (external/apple-auth-store + FairPlayPager.c). Kernel defaults (pe_bootargs.c "onyx") supply the shared
        # kernel/userland base flags so the full driver set (calls, mic, cam, GPU, touch, Wi-Fi, BT, cellular) fits
        # under the loader's 525-char boot line. Default uses offline fpdec + /hakios/bin/ldid; PAGER opts into
        # the in-kernel /dev/unixnu_fp apple_protect_pager (zero disk writes for FairPlay apps).
        ("ONYX_IOS_HYPER_PLAY_AUTHSTORE.img", pop_auth + " fbscale=2 ios-auth-compat=1 ios-store-compat=1"),
        ("ONYX_IOS_HYPER_DIAGNOSTIC_AUTHSTORE.img", pop_auth + " fbscale=2 fb_numbers=1 ios-auth-compat=1 ios-store-compat=1"),
        ("ONYX_IOS_HYPER_DIAGNOSTIC_AUTHSTORE_PAGER.img",
         pop_auth + " fbscale=2 fb_numbers=1 ios-auth-compat=1 ios-store-compat=1 unixnu-fp-pager=1"),
        # (12-22) what kept the GPU half idle in games: the scheduler gave threads the slowest cores first (core_tiers=1;
        # the user: OLDCORES was better, so it is off elsewhere), and the cores' speed went by the load alone (cpu_live=2; 3: a floor while frames come late).
        # OLDCORES: neither, to see what they give
        ("ONYX_IOS_HYPER_GAME_FAST.img", pop.replace("cpu_live=2", "cpu_live=3") + " fbscale=2 core_tiers=1"),
        *[(f"ONYX_IOS_HYPER_DIAGNOSTIC_GAME_FAST{name}.img",
           pop.replace(" voice_audio=1 adsp_mic_ios=2", "").replace("cpu_live=2", live) + " fbscale=2 fb_numbers=1 m2v_tele=5" + more)
          for name, live, more in (("", "cpu_live=3", " core_tiers=1"), ("_OLDCORES", "cpu_live=2", " core_tiers=0"))],
        # (12-22) one of the two each, to find which of them made GAME_FAST worse
        *[(f"ONYX_IOS_HYPER_DIAGNOSTIC_ONLY_{name}.img",
           pop.replace(" voice_audio=1 adsp_mic_ios=2", "").replace("cpu_live=2", live) + " fbscale=2 fb_numbers=1 m2v_tele=5" + more)
          for name, live, more in (("CORES", "cpu_live=2", " core_tiers=1"), ("SPEED", "cpu_live=3", " core_tiers=0"))],
        # (12-22) everything GPU_FIX_TOUCH has, call sound and microphones too, with the numbers on the screen: the lines "cam",
        # "mic" / "call" and "sen" say how far the camera, the microphones and the sensors get
        ("ONYX_IOS_HYPER_DIAGNOSTIC_ALL.img", pop + " fbscale=2 fb_numbers=1"),
        # (2026-12-23) the video coder's processor started once, a minute after the start, for 4K later: nothing uses it yet
        # (2026-12-23) an Apple ID signed in on the phone (external/redwood); without apple_id=1 its parts do nothing
        ("ONYX_IOS_HYPER_DIAGNOSTIC_APPLE.img", pop + " fbscale=2 fb_numbers=1 apple_id=1"),
        ("ONYX_IOS_HYPER_DIAGNOSTIC_VPU.img", pop + " fbscale=2 fb_numbers=1 vpu_test=1"),
        # (12-23) the same: at full resolution; and with the screen as before island=2868
        ("ONYX_IOS_HYPER_DIAGNOSTIC_ALL_SHARP.img", pop + " fb_numbers=1"),
        ("ONYX_IOS_HYPER_DIAGNOSTIC_ALL_OLDSCREEN.img", (pop + " fbscale=2 fb_numbers=1").replace("island=2868", "island=2796")),
        # (12-23) and with /private/var read as before: a page a request, the mount's lock held, nothing of read(2) kept
        ("ONYX_IOS_HYPER_DIAGNOSTIC_ALL_OLDREAD.img", pop + " fbscale=2 fb_numbers=1 ramfs_fast=0"),
        # (12-24) OpenGL ES only in the four named programs, as before that day
        ("ONYX_IOS_HYPER_DIAGNOSTIC_ALL_OLDGL.img", pop + " fbscale=2 fb_numbers=1 gl_apps=0"),
        # (12-23) the same without the calls' calibration
        ("ONYX_IOS_HYPER_DIAGNOSTIC_ALL_NOCAL.img", pop + " fbscale=2 fb_numbers=1 voice_cal=0"),
        # (2026-12-23) the camera's exposure, focus, finishing and photo crop as before that day; and its preview from the sensors' modes
        # of 60 frames a second (the wide's has a sixth less of the scene)
        ("ONYX_IOS_HYPER_DIAGNOSTIC_ALL_OLDCAM.img", pop + " fbscale=2 fb_numbers=1 cam_old=1"),
        # (2026-12-23) ... and photographs and videos in the formats Settings says (HEIC, HEVC turned into H.264)
        ("ONYX_IOS_HYPER_DIAGNOSTIC_ALL_HEIC.img", pop + " fbscale=2 fb_numbers=1 cam_compat=0"),
        ("ONYX_IOS_HYPER_DIAGNOSTIC_ALL_CAM60.img", pop + " fbscale=2 fb_numbers=1 cam_fps=60"),
        # (12-22) GPU_FIX with the "what spins" report: play for 4 minutes, then the loader shows whose code the game's time went to
        ("ONYX_IOS_HYPER_GAME_REPORT.img", popsw.replace(" voice_audio=1 adsp_mic_ios=2", "") +
         " fbscale=2 loader_return_after=240 selftest=2"),
        ("ONYX_IOS_HYPER_BOOT.img", full_base),
        ("ONYX_IOS_HYPER_DIAGNOSTIC.img", diag),
        ("ONYX_IOS_HYPER_SAFE_BOOT.img", safe_base.replace("island=2868", "island=2796")),
        ("ONYX_IOS_HYPER_TEST_BRIGHTNESS.img", test + " backlight=2"),
        ("ONYX_IOS_HYPER_TEST_HAPTIC.img", test + " haptic=5 selftest=1"),
        ("ONYX_IOS_HYPER_TEST_BLUETOOTH.img", test + " bt=2"),
        ("ONYX_IOS_HYPER_TEST_CAMERA.img", test + " cam=5"),
        ("ONYX_IOS_HYPER_TEST_SENSORS.img", test + " adsp=1 ssc=3 battmgr=0"),
        # (adsp_play=2: a 1 kHz tone of the kernel's own, 5 s, before iOS has the speakers: heard with no help from iOS)
        ("ONYX_IOS_HYPER_TEST_SPEAKER.img", test + " adsp=1 spk=1 battmgr=0 adsp_play=2 adsp_play_secs=5 adsp_amp_below=24"),
        # (adsp_rec=1: the kernel records 5 s from both microphones before iOS runs and says how loud each was)
        ("ONYX_IOS_HYPER_TEST_MIC.img", test + " adsp=1 spk=1 battmgr=0 adsp_rec=1 adsp_rec_secs=5"),
        ("ONYX_IOS_HYPER_TEST_MODEM.img", test + " mpss=1 cell=1"),
        ("ONYX_IOS_HYPER_TEST_BT_MODEM.img", test + " bt=2 mpss=1 cell=1"),
        ("ONYX_IOS_HYPER_TEST_WIFI_GPU.img", test + " gpu8_gov=0"),
        ("ONYX_IOS_HYPER_TEST_MODEM_DATA.img", test + f" mpss=1 cell=1{data} selftest=1"),
        # everything PLAY has, one thing changed, back to the loader after 180 s:
        # DIRECT: the display reads the GPU's frame itself, no CPU copy; SHARP: iOS's own 3x instead of fbscale=2
        ("ONYX_IOS_HYPER_TEST_DIRECT.img",
         f"-v {full_base} loader_return_after=180 wifi_loud=1".replace("fb_direct=0", "fb_direct=1")),
        ("ONYX_IOS_HYPER_TEST_SHARP.img",
         f"-v {full_base} loader_return_after=180 wifi_loud=1".replace(" fbscale=2", "")),
    ]
    # (onyx, 2026-12-23) the one-time Apple ID NAC login image, only when NAC_TARGET=<host>:<nonce> is in the
    # environment: like DIAGNOSTIC_APPLE but it also points the phone's NAC bridge at the Mac (nac_forward.c).
    nac_target = os.environ.get("NAC_TARGET", "").strip()
    if nac_target:
        # a one-time login session needs no mic/audio/camera tuning: drop those args to fit the 525-char boot line
        nac_base = (pop + " fbscale=2 fb_numbers=1 apple_id=1").replace(
            " voice_audio=1", "").replace(" adsp_mic_ios=2", "").replace(" cam=5", "")
        variants.append(("ONYX_IOS_HYPER_DIAGNOSTIC_APPLE_NAC.img", nac_base + " nac=" + nac_target))
    fd_path = UEFI_DIR / "firmware.fd"
    if not fd_path.exists():
        if NEW_FD.exists():
            fd_path = NEW_FD
        else:
            sys.exit(
                f"missing {fd_path} (and {NEW_FD}). "
                "Build UEFI first with: bash uefi/build-onyx.sh build/ios-hyper/uefi/onyx.fd"
            )
    fd_bytes = fd_path.read_bytes()
    assert len(fd_bytes) == FD_SIZE
    dtb_path = UEFI_DIR / "onyx.dtb"
    if not dtb_path.exists():
        sys.exit(
            f"missing {dtb_path}. Extract your device FDT from HyperOS "
            "(tools/ios-hyper/phone/pull-phone.sh -> sys/firmware/fdt) and copy it to uefi/onyx/onyx.dtb."
        )
    dtb = dtb_path.read_bytes()
    rd_path = UEFI_DIR / "android_v4_ramdisk.bin"
    ramdisk = rd_path.read_bytes() if rd_path.exists() else b"dummy"
    for name, cmdline in variants:
        assert len(cmdline) <= 525, f"{name}: the boot line does not fit ({len(cmdline)} characters)"
    only = {s.strip() for s in os.environ.get("ONYX_ONLY", "").split(",") if s.strip()}
    for name, cmdline in variants:
        if only and name not in only:
            continue
        package(name, cmdline, fd_bytes, dtb, ramdisk)
    # The same two with the UEFI built from uefi/onyxPkg (uefi/build-onyx.sh), until it has booted this phone: then it
    # becomes uefi/onyx/firmware.fd and these go away.
    if NEW_FD.exists():
        new_fd = NEW_FD.read_bytes()
        assert len(new_fd) == FD_SIZE
        package("ONYX_IOS_HYPER_NEWUEFI_PLAY.img", full_base, new_fd, dtb, ramdisk)
        package("ONYX_IOS_HYPER_NEWUEFI_DIAGNOSTIC.img", diag, new_fd, dtb, ramdisk)

    sys_apfs = OUT_DIR / "system27.apfs"
    if sys_apfs.exists() and shutil.which("img2simg") and not (OUT_DIR / "system27.sparse.img").exists():
        sys_sparse = OUT_DIR / "system27.sparse.img"
        subprocess.run(["img2simg", str(sys_apfs), str(sys_sparse), "4096"], check=True)
        print(f"system27.sparse.img: {sys_sparse.stat().st_size} bytes")


if __name__ == "__main__":
    main()
