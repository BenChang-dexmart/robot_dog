#!/bin/bash
# Build an offline installer for one target. Run on a machine WITH internet (the bench machine):
#   deploy/bundle/build_bundle.sh ipc   -> dexmart-ipc-<version>.run   (Jetson IPC, Ubuntu 22.04 arm64, ROS 2 driver)
#   deploy/bundle/build_bundle.sh pc    -> dexmart-pc-<version>.run    (GUI PC, Ubuntu 22.04 amd64)
# The .run file carries every deb, wheel and the source tree; the target needs no network (see install.sh).
# Downloads only; it installs nothing on this machine, needs no root and never touches CAN.
set -euo pipefail
TARGET="${1:-}"
case "$TARGET" in
  ipc) ARCH=arm64; MIRROR=http://ports.ubuntu.com/ubuntu-ports; PIP_PLAT="manylinux2014_aarch64 manylinux_2_17_aarch64 manylinux_2_28_aarch64 manylinux_2_31_aarch64" ;;
  pc)  ARCH=amd64; MIRROR=http://archive.ubuntu.com/ubuntu; PIP_PLAT="manylinux2014_x86_64 manylinux_2_17_x86_64 manylinux_2_28_x86_64 manylinux_2_34_x86_64" ;;
  *) echo "usage: $0 ipc|pc [output_dir]"; exit 2 ;;
esac
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
WORK="${DEXMART_BUNDLE_WORK:-$REPO/scratch/bundle_work}/$TARGET"
OUT="${2:-$REPO/scratch/bundles}"
PAY="$WORK/payload"
APT_PKGS="$(grep -v '^#' "$HERE/apt-$TARGET.txt" | tr '\n' ' ')"
VERSION="$(git -C "$REPO" describe --always --dirty --abbrev=7)-$(date +%Y%m%d)"
export LC_ALL=C
# Source tree shipped in the customer bundle (step 3): code, tests, config, deploy and the operator manual only.
# Internal notes and tool settings stay out. A path missing from git is simply not matched.
SHIPPED_PATHS=(can_control ros2_ws config deploy tests resource setup.py setup.cfg package.xml requirements.txt LICENSE
  docs/manual docs/checklists/hmi_clean.sh docs/checklists/drt2_12_sync_check.py)

rm -rf "$PAY"
mkdir -p "$PAY"/{debs,wheels,src} "$OUT" "$WORK"/apt/{etc/apt/sources.list.d,etc/apt/preferences.d,etc/apt/apt.conf.d,var/lib/apt/lists/partial,var/cache/apt/archives/partial,var/lib/dpkg,keys}

echo "== 1/5 apt: full dependency closure for jammy $ARCH"
A="$WORK/apt"
: > "$A/var/lib/dpkg/status"   # empty status: every dependency is downloaded; the target's apt picks what it lacks
[ -s "$A/keys/ros.gpg" ] || curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o "$A/keys/ros.gpg"
UK=/usr/share/keyrings/ubuntu-archive-keyring.gpg
cat > "$A/etc/apt/sources.list" <<E
deb [arch=$ARCH signed-by=$UK] $MIRROR jammy main universe
deb [arch=$ARCH signed-by=$UK] $MIRROR jammy-updates main universe
deb [arch=$ARCH signed-by=$UK] $MIRROR jammy-security main universe
deb [arch=$ARCH signed-by=$A/keys/ros.gpg] http://packages.ros.org/ros2/ubuntu jammy main
E
cat > "$A/apt.conf" <<E
Dir "$A";
Dir::State::status "$A/var/lib/dpkg/status";
APT::Architecture "$ARCH";
APT::Architectures { "$ARCH"; };
Debug::NoLocking "1";
APT::Sandbox::User "$(id -un)";
E
export APT_CONFIG="$A/apt.conf"
apt-get update -q
# shellcheck disable=SC2086
apt-get -q -y -d --no-install-recommends install $APT_PKGS
cp "$A"/var/cache/apt/archives/*.deb "$PAY/debs/"
(cd "$PAY/debs" && dpkg-scanpackages -m . 2>/dev/null | gzip -9 > Packages.gz)
unset APT_CONFIG

echo "== 2/5 pip wheels for CPython 3.10 $ARCH"
PLAT_ARGS=(); for p in $PIP_PLAT; do PLAT_ARGS+=(--platform "$p"); done
/usr/bin/python3 -m pip download -q -d "$PAY/wheels" --only-binary=:all: --python-version 3.10 --implementation cp \
  --abi cp310 --abi abi3 --abi none "${PLAT_ARGS[@]}" -r "$HERE/pip-$TARGET.txt"
if [ -f "$HERE/pip-$TARGET-nodeps.txt" ]; then   # packages whose pip dependencies must not replace apt ones (numpy)
  /usr/bin/python3 -m pip download -q -d "$PAY/wheels" --no-deps --only-binary=:all: --python-version 3.10 --implementation cp \
    --abi cp310 --abi abi3 --abi none "${PLAT_ARGS[@]}" -r "$HERE/pip-$TARGET-nodeps.txt"
  cp "$HERE/pip-$TARGET-nodeps.txt" "$PAY/pip-nodeps.txt"
fi
cp "$HERE/pip-$TARGET.txt" "$PAY/pip.txt"
cp "$HERE/apt-$TARGET.txt" "$PAY/apt.txt"

echo "== 3/5 source tree ($VERSION)"
# Tracked and new files of the working tree that match SHIPPED_PATHS. The can_control symlink is kept as a link.
(cd "$REPO" && git ls-files -co --exclude-standard -z -- "${SHIPPED_PATHS[@]}" | tar --null -T - -cf - ) | tar -xf - -C "$PAY/src"

if [ "$TARGET" = ipc ]; then
  echo "== 3b gs_usb kernel module source (Linux v5.15.148; the L4T kernel lacks CONFIG_CAN_GS_USB)"
  mkdir -p "$PAY/gs_usb"
  curl -fsSL "https://git.kernel.org/pub/scm/linux/kernel/git/stable/linux.git/plain/drivers/net/can/usb/gs_usb.c?h=v5.15.148" -o "$PAY/gs_usb/gs_usb.c"
  H="$(sha256sum "$PAY/gs_usb/gs_usb.c" | cut -d' ' -f1)"
  case "$H" in d1ee028f*ac06) ;; *) echo "gs_usb.c sha256 $H does not match the one used on the IPCs (d1ee028f...ac06)"; exit 1 ;; esac
  echo 'obj-m += gs_usb.o' > "$PAY/gs_usb/Makefile"
fi

echo "== 4/5 manifest and checksums"
cp "$HERE/install.sh" "$PAY/install.sh"
{
  echo "# Dexmart offline bundle"
  if [ "$TARGET" = pc ]; then OTHER="Ubuntu 24.04 / 26.04: online mode (needs internet), other versions not supported; options: bash dexmart-pc-*.run --help"; else OTHER="offline only, no other Ubuntu version"; fi
  echo "target: $TARGET ($ARCH, Ubuntu 22.04 jammy, ROS 2 Humble); $OTHER"
  echo "version: $VERSION"
  echo "built: $(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "apt_requested: $APT_PKGS"
  echo
  echo "## pip wheels"
  (cd "$PAY/wheels" && ls)
  echo
  echo "## apt packages (name version)"
  for f in "$PAY"/debs/*.deb; do dpkg-deb -W --showformat='${Package} ${Version}\n' "$f"; done | sort
} > "$PAY/MANIFEST.txt"
echo "$TARGET" > "$PAY/TARGET"
echo "$VERSION" > "$PAY/VERSION"
(cd "$PAY" && find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS)

echo "== 5/5 self-extracting installer"
RUN="$OUT/dexmart-$TARGET-$VERSION.run"
rm -f "$RUN"   # a new file: an earlier hand-over folder may hard-link the old one
cat > "$RUN" <<'E'
#!/bin/bash
# Dexmart offline installer (self-extracting). Usage: bash dexmart-*.run [install.sh options]; --help lists them.
set -eu
D="$(mktemp -d "${TMPDIR:-$HOME}/dexmart_bundle.XXXXXX")"
trap 'rm -rf "$D"' EXIT
echo "Unpacking to $D ..."
tail -n +__LINES__ "$0" | tar -xzf - --no-same-owner -C "$D"
bash "$D/install.sh" "$@"
exit $?
E
N=$(( $(wc -l < "$RUN") + 1 ))
sed -i "s/__LINES__/$N/" "$RUN"
tar -czf - --owner=0 --group=0 --numeric-owner -C "$PAY" . >> "$RUN"
chmod +x "$RUN"
cp "$PAY/MANIFEST.txt" "$OUT/dexmart-$TARGET-$VERSION.MANIFEST.txt"
(cd "$OUT" && sha256sum "$(basename "$RUN")" > "$(basename "$RUN").sha256")
if [ "$TARGET" = pc ]; then   # Windows 11 (WSL2) hand-over folder: setup script, launchers and this bundle
  W="$OUT/dexmart-windows-$VERSION"
  mkdir -p "$W"
  cp "$REPO"/deploy/windows/* "$RUN.sha256" "$W/"
  ln -f "$RUN" "$W/" 2>/dev/null || cp "$RUN" "$W/"
  echo "Windows folder: $W"
fi
if [ "$TARGET" = pc ]; then   # Ubuntu hand-over folder: this bundle and its README (the launchers are written by install.sh)
  LIN="$OUT/dexmart-linux-$VERSION"
  mkdir -p "$LIN"
  cp "$RUN.sha256" "$REPO/deploy/pc/README_zh-TW.txt" "$LIN/"
  ln -f "$RUN" "$LIN/" 2>/dev/null || cp "$RUN" "$LIN/"
  echo "Linux folder: $LIN"
fi
echo "Built $RUN ($(du -h "$RUN" | cut -f1)); debs: $(ls "$PAY/debs" | grep -c '\.deb$'), wheels: $(ls "$PAY/wheels" | wc -l)"
