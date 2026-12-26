# Wi-Fi SSH, Debugging & Tests

## 1. Enabling Wi-Fi SSH (`dropbear`)

`darwin/userland/ssh.sh` cross-compiles `dropbear` (`scp` included) and `mksh` (`/hakios/bin/sh`) for `arm64e`, using **key-only authentication** (passwords disabled).

Keys always live **outside** the repo at `../ssh/` (never commit private keys):

```sh
mkdir -p ../ssh && chmod 700 ../ssh
ssh-keygen -t ed25519 -N "" -C "onyx-ios-hyper" -f ../ssh/id_phone
cp ../ssh/id_phone.pub ../ssh/authorized_keys && chmod 600 ../ssh/authorized_keys
ssh-keygen -t ed25519 -N "" -C "onyx-host" -f ../ssh/ssh_host_ed25519_key

IOS="$PWD/build/ios-hyper/ios27" BOARD=onyx bash darwin/userland/ssh.sh
```

Rebuild `root26-darwin.sh` **without** `SHARE=1` to bundle `dropbear`, `scp`, `sh`, and your keys (with automatic startup in `/hakios/etc/rc.jobs`), then repackage your boot image.

> **Never share** a boot image or `root.apfs` built without `SHARE=1` — it contains your private SSH host key (and `fw/network` if present).

Connect once the phone joins Wi-Fi (check Settings → Wi-Fi → `(i)` for its IP):

```sh
ssh -i ../ssh/id_phone root@<PHONE_IP>
scp -O -i ../ssh/id_phone localfile root@<PHONE_IP>:/var/tmp/
```

Note: iOS has no `/bin/sh` or standard GNU coreutils; use `/hakios/bin/sh` and `scp -O` (legacy protocol).

## 2. On-Screen Diagnostics

- `fb_numbers=1` — Renders live frame rate, GPU clock/utilization, touch stats, sensor rates, thermal state, camera status, and `notes_line()` messages directly over the framebuffer.
- `loader_return_after=N` — Returns to `loader.efi` after `N` seconds with the boot log.
- `selftest=2` — Prints CPU hogs, GPU hangs, touch stats, save times, and blocked threads after `loader_return_after`.
- `selftest=3` — Same as `2`, with `/private/var` flash writes disabled.
- `touch_spi_show=1` — Prints each GPI DMA touch bring-up step 3 s before executing it.
- `vpu_test=1` — Probes the Iris 3 video coder (with 3 s per-step display).

## 3. Host Tests (No Phone Required)

Run host unit tests for board drivers and kernel subsystems:

```sh
bash workbench/run.sh
```

Additional `onyx`-specific host tests live in `tools/ios-hyper/tests/`:
- `core-pick-test.c`
- `crash-notes-test.c`
- `late-frame-test.c`
- `nac-forward-test.c`
- `novatek-gpi-test.c`
- `novatek-track-test.c`
- `pedometer-test.c`
- `surface-marks-test.c`
- `thermal-skin-test.c`
- `vpu-test.c`
- `wait-many-test.c` + `wait-many-stubs.c`
- `yield-rest-test.c`

## 4. Common Build & Boot Pitfalls

| Symptom | Cause & Fix |
| --- | --- |
| `kernel/build.sh` says "Nothing to do" or ignores edits | Passed `XNU_SRC` as a positional arg. Pass `XNU_SRC=...` as an environment variable. |
| Rebuilt dylib missing from `root.apfs` | `IOS` defaulted to `../ios27` instead of `build/ios-hyper/ios27`, or forgot to copy `build/ios-hyper/ios27/root26-darwin.apfs` → `build/ios-hyper/boot/root.apfs`. |
| `package-onyx.py` rejects payload size | Payload exceeded `64 MiB` (`67,108,864` bytes). Disable optional `ADSP_IN_ROOT=1` or trim large files from `/hakios`. |
| `package-onyx.py` rejects cmdline length | Boot line exceeded `525` characters. Drop redundant flags that match `onyx` kernel defaults. |
| UEFI says "No Operating System Found" | Usually payload > 64 MiB or `firmware.fd` memory map mismatch (`FD_BASE 0xA7100000`, `PAYLOAD_BASE 0xA8000000`). |
| Touch freezes or reboots with `touch_spi=1` | Test with `ONYX_IOS_HYPER_DIAGNOSTIC_TOUCH_DMA.img` or fall back to `touch_spi=0` (bit-banged GPIO SPI). |
