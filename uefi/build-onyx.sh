#!/bin/bash
# uefi/build-onyx.sh OUT.fd: the POCO F7's (onyx, SM8735) UEFI: Project Silicium's Mu-Silicium with uefi/onyxPkg and
# uefi/patches/mu-silicium.patch (the XNU loader hook), as uefi/build.sh does it for popsicle. What differs, and why:
#
#   the commit   uefi/BASE-onyx.txt, not BASE.txt: the one this phone's working firmware was built from (2026-12-14). The
#                older pin's onyx drivers lack the patched RscDxe and have another patched PmicDxe.
#   the drivers  Silicium's own Binaries/onyx (made from this phone model's firmware): nothing is taken from the phone
#   RELEASE      this phone boots the RELEASE build and it sees the storage (popsicle's needed DEBUG)
#   Mu_Basecore  Mu-Silicium's build applies its own patches; popsicle's mu-basecore.patch holds the same ones for the older
#                commit and is not used
#   no FDT       DtPlatformDxe stays off, as in the working firmware: the loader gets the tree from the payload
#
#   MU           where Mu-Silicium is fetched and built (default ./build/Mu-onyx)
set -euo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ROOT=$(cd "$HERE/.." && pwd)
die() { echo "uefi/build-onyx.sh: $*" >&2; exit 1; }
OUT=${1:?usage: uefi/build-onyx.sh OUT.fd}
for t in git python3 clang aarch64-linux-gnu-objcopy make; do command -v $t > /dev/null || die "no $t"; done
MU=${MU:-$ROOT/build/Mu-onyx}
PIN=$(awk '$1 == "Mu-Silicium" {print $3}' "$HERE/BASE-onyx.txt")
PATCH=$HERE/patches/mu-silicium.patch

if [ ! -d "$MU/.git" ]; then
	echo "  fetching Mu-Silicium and its submodules (a few GB, once)"
	git clone -q --filter=blob:none https://github.com/Project-Silicium/Mu-Silicium.git "$MU"
	git -C "$MU" -c advice.detachedHead=false checkout -q "$PIN"
	git -C "$MU" submodule -q update --init --recursive
fi
[ "$(git -C "$MU" rev-parse HEAD)" = "$PIN" ] || die "$MU is not at $PIN"
while read -r path commit; do
	[ "$(git -C "$MU/$path" rev-parse HEAD)" = "$commit" ] || die "$path is not at $commit (uefi/BASE-onyx.txt)"
done < <(awk '$1 == "submodule" {print $2, $3}' "$HERE/BASE-onyx.txt")

# the patched files are put back and patched anew on every build, so an edited patch always takes effect
git -C "$MU" checkout -q -- BootShim Silicon/Silicium/SiliciumPkg/Library/BootManagerLib Silicon/Silicium/SiliciumPkg/Sec
rm -f "$MU"/Silicon/Silicium/SiliciumPkg/Library/BootManagerLib/XnuLoader.{c,h} "$MU/Resources/Configs/popsicle.toml"
git -C "$MU" apply "$PATCH" || die "mu-silicium.patch does not apply"
rm -rf "$MU/Platforms/Xiaomi/onyxPkg"
cp -r "$HERE/onyxPkg" "$MU/Platforms/Xiaomi/onyxPkg"

VENV=$ROOT/build/uefi-venv
if [ ! -x "$VENV/bin/python3" ]; then
	python3 -m venv "$VENV"
	"$VENV/bin/pip" -q install -r "$MU/pip-requirements.txt"
fi
export PATH="$VENV/bin:$PATH" CLANGPDB_AARCH64_PREFIX=aarch64-linux-gnu-
mkdir -p "$MU/Build" "$MU/Conf"
cd "$MU"
python3 Platforms/Xiaomi/onyxPkg/DeviceBuild.py --update -t RELEASE > "$MU/update-onyx.log" 2>&1 ||
	{ tail -25 "$MU/update-onyx.log"; die "stuart update failed ($MU/update-onyx.log)"; }
rm -rf Build/onyxPkg
python3 build_uefi.py -d onyx -r RELEASE > "$MU/build-onyx.log" 2>&1 ||
	{ tail -25 "$MU/build-onyx.log"; die "the UEFI build failed ($MU/build-onyx.log)"; }
FD=$MU/Build/onyxPkg/RELEASE_CLANGPDB/FV/SILICIUM_UEFI.fd
[ "$(stat -c %s "$FD")" = $((0x300000)) ] || die "$FD is not 3 MB"
cd "$ROOT"
mkdir -p "$(dirname "$OUT")"
cp "$FD" "$OUT"
echo "  UEFI: $OUT ($(sha256sum "$OUT" | cut -c1-16))"
