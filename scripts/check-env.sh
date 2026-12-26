#!/bin/bash
# scripts/check-env.sh: check host tools, SDK, and local inputs needed to build ios-hyper-onyx.
set -uo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
[ -f "$REPO/ios-hyper.conf" ] && { set -a; . "$REPO/ios-hyper.conf"; set +a; }
THEOS=${THEOS:-$HOME/theos}
export PATH="$HOME/.local/bin:$HOME/.cargo/bin:$PATH"

ok=0
bad=0
check_cmd() {
	if command -v "$1" >/dev/null 2>&1; then
		printf '  [OK]   %s (%s)\n' "$1" "$(command -v "$1")"
		ok=$((ok + 1))
	else
		printf '  [MISS] %s\n' "$1"
		bad=$((bad + 1))
	fi
}

echo "Checking host build tools..."
for t in git curl python3 make clang lld ld.lld llvm-ar llvm-objcopy lld-link \
	zstd xz 7z unzip cmake ninja bison flex go cargo rustup \
	aarch64-linux-gnu-objcopy ipsw rsync; do
	check_cmd "$t"
done
check_cmd img2simg || true

echo "Checking Theos & iOS SDK..."
for p in "$THEOS/sdks/iPhoneOS16.5.sdk" "$THEOS/toolchain/linux/iphone/bin/ld"; do
	if [ -e "$p" ]; then
		printf '  [OK]   %s\n' "$p"
		ok=$((ok + 1))
	else
		printf '  [MISS] %s\n' "$p"
		bad=$((bad + 1))
	fi
done

echo "Checking local inputs (optional for this check)..."
if [ -n "${IPSW:-}" ] && [ -f "$IPSW" ]; then
	printf '  [OK]   IPSW=%s\n' "$IPSW"
else
	printf '  [INFO] IPSW not set or missing (set in ios-hyper.conf)\n'
fi
if [ -n "${PHONE_PULL:-}" ] && [ -d "$PHONE_PULL/partitions" ]; then
	printf '  [OK]   PHONE_PULL=%s\n' "$PHONE_PULL"
else
	printf '  [INFO] PHONE_PULL not set or missing (run tools/ios-hyper/phone/pull-phone.sh or onyx/pull-rom.py)\n'
fi

echo
printf 'Summary: %d OK, %d missing\n' "$ok" "$bad"
if [ "$bad" -gt 0 ]; then
	echo "Install instructions: docs/BUILD.md"
	exit 1
fi
