#!/bin/bash
# Installer, run from the unpacked bundle (the .run file does this): bash install.sh [options]
# Installs ROS 2 and the Dexmart software. Ubuntu 22.04 (and the IPC) is offline: files from this bundle, no network.
# Ubuntu 24.04 / 26.04 (PC) and --online use the internet: ROS 2 and Python packages are downloaded.
# Run as the normal login user: it calls sudo for the system steps. It never starts a driver and sends no CAN frame.
set -euo pipefail
export LC_ALL=C
HERE="$(cd "$(dirname "$0")" && pwd)"
TARGET="$(cat "$HERE/TARGET")"
VERSION="$(cat "$HERE/VERSION")"
YES=0; TESTS=quick; AUTOSTART=1; ONLINE=0; DEST="$HOME/robot_dog"
usage() {
  cat <<E
Dexmart installer: target $TARGET, version $VERSION
  --yes            do not ask before installing system packages
  --online         (pc) download ROS 2 and Python packages from the internet; forced on Ubuntu 22.04 too (uses the network)
  --dest DIR       install the software to DIR (default: $HOME/robot_dog)
  --full-tests     run the whole offline test suite at the end (15-30 min) instead of the quick check
  --skip-tests     run no tests at the end (pc); the ipc always runs the TX fence tests, because they write the fence stamp the driver needs
  --no-autostart   (ipc) do not install the boot services (deploy/ipc/install.sh)
  --list           print the package list of this bundle and exit
E
}
while [ $# -gt 0 ]; do
  case "$1" in
    --yes) YES=1 ;; --online) ONLINE=1 ;; --skip-tests) TESTS=none ;; --full-tests) TESTS=full ;; --no-autostart) AUTOSTART=0 ;;
    --dest) DEST="${2:?--dest needs a directory}"; shift ;;
    --list) cat "$HERE/MANIFEST.txt"; exit 0 ;;
    -h|--help) usage; exit 0 ;;
    *) usage; exit 2 ;;
  esac
  shift
done
DEST="${DEST%/}"
STEP=""
step() { STEP="$*"; printf '\n== %s\n' "$*"; }
die() { echo "ERROR: $*" >&2; exit 1; }

step "0/7 checks"
# DEXMART_ALLOW_ROOT=1 is for container tests of this script (root with a pass-through sudo); pip then installs to root's home.
[ "$(id -u)" -ne 0 ] || [ "${DEXMART_ALLOW_ROOT:-0}" = 1 ] || die "run as the normal user, not as root; the installer calls sudo itself"
case "$TARGET" in ipc) WANT_ARCH=arm64 ;; pc) WANT_ARCH=amd64 ;; *) die "unknown target $TARGET" ;; esac
[ "$(dpkg --print-architecture)" = "$WANT_ARCH" ] || die "this bundle is for $WANT_ARCH, this machine is $(dpkg --print-architecture)"
# Read in subshells: os-release defines VERSION, which is this script's bundle version.
OS_CODENAME="$(. /etc/os-release; echo "${VERSION_CODENAME:-}")"
PRETTY_NAME="$(. /etc/os-release; echo "${PRETTY_NAME:-unknown}")"
# One table: Ubuntu codename -> ROS 2 distro and where the GUI libraries come from (online mode).
# PYSIDE/VTK: pip versions (6.12.0 crashed on 22.04). GUIAPT: apt packages instead, as on the 26.04 bench laptop
# (PyPI has no vtk 9.5.2 wheel for Python 3.14).
GUIAPT=""; VTK=9.5.2
case "$OS_CODENAME" in
  jammy)    ROS=humble;  PYSIDE=6.9.3 ;;
  noble)    ROS=jazzy;   PYSIDE=6.9.3 ;;
  resolute) ROS=lyrical; PYSIDE=""; VTK=""
            GUIAPT="python3-pyside6.qtcore python3-pyside6.qtgui python3-pyside6.qtwidgets python3-pyside6.qtsvg python3-vtk9" ;;
  *)        ROS=""; PYSIDE="" ;;
esac
if [ "$TARGET" = ipc ]; then
  [ "$ONLINE" -eq 0 ] || die "--online is not supported for the IPC"
  [ "$OS_CODENAME" = jammy ] || die "this bundle is for Ubuntu 22.04 (jammy), this machine is $PRETTY_NAME"
  MODE=offline
elif [ "$OS_CODENAME" = jammy ] && [ "$ONLINE" -eq 0 ]; then
  MODE=offline
elif [ -n "$ROS" ]; then
  MODE=online
else
  die "this machine is $PRETTY_NAME. Supported: Ubuntu 22.04 (offline), Ubuntu 24.04 and 26.04 (online, needs internet). On Windows 11 use the dexmart-windows folder (WSL2)"
fi
if [ "$TARGET" = ipc ]; then
  [ "$(uname -r)" = 5.15.148-tegra ] || die "kernel $(uname -r) is not 5.15.148-tegra (L4T R36.4.4); the bundle was only prepared for that kernel"
  [ "$DEST" = "$HOME/robot_dog" ] || die "on the IPC the boot service runs $HOME/robot_dog; --dest is not supported for this target"
  # Only a fully stopped service is safe: "activating (auto-restart)" would start the driver from a half-copied tree.
  STATE="$(systemctl show -p ActiveState --value dexmart-robot.service 2>/dev/null || true)"
  case "$STATE" in
    inactive|failed|"") ;;
    *) die "dexmart-robot.service is '$STATE'. Make sure no motor holds a load, run 'sudo systemctl stop dexmart-robot', then start the installer again" ;;
  esac
  if pgrep -f 'dexmart_bringup|dexmart_motor_driver|dexmart_imu_driver|can_control.ros2' >/dev/null; then
    die "a Dexmart driver process is running (started by hand?). Make sure no motor holds a load, stop it, then start the installer again"
  fi
fi
FREE_KB="$(df -Pk "$HOME" | awk 'NR==2{print $4}')"
[ "$FREE_KB" -ge 3000000 ] || die "less than 3 GB free in $HOME"
(cd "$HERE" && sha256sum -c --quiet SHA256SUMS) || die "bundle files are damaged (checksum mismatch); copy the .run file again"
echo "target $TARGET, version $VERSION, mode $MODE, ROS 2 $ROS, install to $DEST: checks passed"

PKGS="$(grep -v '^#' "$HERE/apt.txt" | tr '\n' ' ')"
PKGS="${PKGS//ros-humble-/ros-$ROS-}"
[ "$MODE" = offline ] || PKGS="$PKGS $GUIAPT"
NOCHANGE="nothing was changed"
if [ "$MODE" = offline ]; then
step "1/7 system packages (apt, from the bundle only)"
L="$(mktemp -d)"
trap 'sudo rm -rf "$L"' EXIT
mkdir -p "$L/lists/partial"
echo "deb [trusted=yes] file:$HERE/debs ./" > "$L/dexmart.list"
# Only the bundle is a package source for these calls; the machine's own apt sources and lists stay untouched.
APTO=(-o "Dir::Etc::sourcelist=$L/dexmart.list" -o Dir::Etc::sourceparts=/dev/null -o "Dir::State::lists=$L/lists"
      -o APT::Get::List-Cleanup=0 -o Acquire::Languages=none)
sudo apt-get "${APTO[@]}" -q update
else
step "1/7 system packages (apt, online: the machine's sources plus packages.ros.org)"
APTO=()   # no bundle sources: the machine's own apt sources are used
sudo apt-get -q update   # refresh the lists first, so the candidate test below sees the machine's current sources
CAND="$(apt-cache policy "ros-$ROS-ros-base" 2>/dev/null | awk '/Candidate:/{print $2}')" || true
if [ -z "$CAND" ] || [ "$CAND" = "(none)" ]; then
  # active entries in files apt reads only: a commented line or a *.save file is not a configured source
  if grep -qsE '^[[:space:]]*(deb[[:space:]]|URIs:).*packages\.ros\.org/ros2' /etc/apt/sources.list /etc/apt/sources.list.d/*.list /etc/apt/sources.list.d/*.sources; then
    die "a ROS 2 apt source is already configured on this machine but it offers no ros-$ROS-ros-base for $OS_CODENAME; fix or remove that source, then start the installer again. $NOCHANGE"
  fi
  echo "ROS 2 $ROS is not in the apt sources of this machine. Will add the packages.ros.org source for $OS_CODENAME"
  echo "(key: /usr/share/keyrings/ros-archive-keyring.gpg; source: /etc/apt/sources.list.d/ros2.list; also installs curl and ca-certificates)"
  if [ "$YES" -ne 1 ]; then
    read -r -p "Add the ROS 2 apt source? [y/N] " A
    case "$A" in y|Y) ;; *) die "stopped by the user; $NOCHANGE" ;; esac
  fi
  sudo env DEBIAN_FRONTEND=noninteractive apt-get -q -y --no-install-recommends install curl ca-certificates
  sudo curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $OS_CODENAME main" \
    | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
  NOCHANGE="the installation did not finish. The ROS 2 apt source was added; to remove it: sudo rm -f /etc/apt/sources.list.d/ros2.list /usr/share/keyrings/ros-archive-keyring.gpg && sudo apt-get update"
  trap 'echo "NOTE: $NOCHANGE" >&2' EXIT
  sudo apt-get -q update
else
  echo "ROS 2 $ROS is already in the apt sources: nothing added"
fi
fi
# shellcheck disable=SC2086
PLAN="$(sudo apt-get "${APTO[@]}" -s --no-install-recommends install $PKGS)"
if grep -q '^Remv ' <<<"$PLAN"; then
  grep '^Remv ' <<<"$PLAN"
  die "the installation would remove packages; $NOCHANGE"
fi
if grep -E '^Inst (nvidia-l4t|linux-image|linux-headers|linux-modules|linux-tegra|linux-firmware)' <<<"$PLAN"; then
  die "the installation would change kernel or NVIDIA L4T packages; $NOCHANGE"
fi
NEW="$(grep -c '^Inst [^ ]* (' <<<"$PLAN" || true)"
UPG="$(grep '^Inst [^ ]* \[' <<<"$PLAN" || true)"
echo "new packages: $NEW"
if [ -n "$UPG" ]; then
  echo "packages that will be UPGRADED (needed by the new ones):"
  echo "$UPG" | awk '{print "  " $2, $3, "->", $4}' | tr -d '()'
fi
if [ "$YES" -ne 1 ]; then
  read -r -p "Install these system packages? [y/N] " A
  case "$A" in y|Y) ;; *) die "stopped by the user; $NOCHANGE" ;; esac
fi
# shellcheck disable=SC2086
sudo env DEBIAN_FRONTEND=noninteractive apt-get "${APTO[@]}" -q -y --no-remove --no-install-recommends install $PKGS
if [ "$MODE" = offline ]; then sudo rm -rf "$L"; fi   # while sudo is still cached: the EXIT trap must not ask for a password after RESULT
trap - EXIT

if [ "$MODE" = offline ]; then
step "2/7 Python packages (pip --user, from the bundle only)"
/usr/bin/python3 -m pip install --user --no-index --no-warn-script-location --find-links "$HERE/wheels" -r "$HERE/pip.txt"
if [ -f "$HERE/pip-nodeps.txt" ]; then
  /usr/bin/python3 -m pip install --user --no-index --no-deps --no-warn-script-location --find-links "$HERE/wheels" -r "$HERE/pip-nodeps.txt"
fi
else
step "2/7 Python packages (pip --user, from PyPI)"
# Ubuntu 24.04+ marks the system Python as externally managed; --user is still what we want.
PIPHELP="$(/usr/bin/python3 -m pip install --help 2>/dev/null || true)"
PIPX=()
case "$PIPHELP" in *--break-system-packages*) PIPX=(--break-system-packages) ;; esac
PIPGUI=()
[ -z "$PYSIDE" ] || PIPGUI=("PySide6-Essentials==$PYSIDE" "shiboken6==$PYSIDE")
/usr/bin/python3 -m pip install --user --no-warn-script-location "${PIPX[@]}" 'python-can[gs-usb]>=4.6,<5' 'pytest>=7' "${PIPGUI[@]}"
[ -z "$VTK" ] || /usr/bin/python3 -m pip install --user --no-warn-script-location "${PIPX[@]}" --no-deps "vtk==$VTK"
fi

step "3/7 Dexmart software -> $DEST"
# Build the new tree next to the old one and swap at the end, so an interrupted copy never becomes $DEST.
if [ ! -e "$DEST" ] && compgen -G "$DEST.prev-*" >/dev/null; then
  # An earlier run stopped between moving the old tree away and moving the new one in. This machine's
  # config/motors.json is in the newest .prev-* tree; installing now would put the bundle's file in its place.
  die "$DEST is missing but an earlier copy exists: $(compgen -G "$DEST.prev-*" | sort | tail -n 1). Move that folder back to $DEST, then start the installer again"
fi
NEWTREE="$DEST.new-$$"
mkdir -p "$NEWTREE"
cp -a "$HERE/src/." "$NEWTREE/"
CONFIG_NOTE=""
if [ -f "$DEST/config/motors.json" ] && ! cmp -s "$DEST/config/motors.json" "$NEWTREE/config/motors.json"; then
  # motors.json holds the limits, direction and zero of each joint as set on THIS machine: never replace it silently.
  cp -a "$NEWTREE/config/motors.json" "$NEWTREE/config/motors.json.bundle-$VERSION"
  cp -a "$DEST/config/motors.json" "$NEWTREE/config/motors.json"
  CONFIG_NOTE="config/motors.json of this machine was KEPT; the bundle's version is config/motors.json.bundle-$VERSION. Compare them before any motion."
  echo "NOTE: $CONFIG_NOTE"
fi
PREV=""
if [ -e "$DEST" ]; then
  PREV="$DEST.prev-$(date +%Y%m%d-%H%M%S)"
  mv "$DEST" "$PREV"
fi
mv "$NEWTREE" "$DEST"
[ -z "$PREV" ] || echo "the existing $DEST was kept as $PREV"
failed() {
  echo
  echo "ERROR: the installer stopped during: $STEP"
  if [ -n "$PREV" ]; then
    echo "The previous software is intact in $PREV. To go back to it:"
    echo "  mv \"$DEST\" \"$DEST.failed-$$\" && mv \"$PREV\" \"$DEST\""
  fi
} >&2
trap failed ERR

step "4/7 build the ROS 2 workspace"
set +u
# shellcheck disable=SC1091
source /opt/ros/$ROS/setup.bash
set -u
(cd "$DEST/ros2_ws" && colcon build --symlink-install)

if [ "$TARGET" = ipc ]; then
  step "5/7 gs_usb kernel module (USB CAN adapters)"
  if modinfo gs_usb >/dev/null 2>&1; then
    echo "gs_usb is already installed: $(modinfo -F filename gs_usb)"
  else
    KB="/lib/modules/$(uname -r)/build"
    [ -d "$KB" ] || die "kernel headers are missing ($KB); install nvidia-l4t-kernel-headers"
    W="$(mktemp -d)"
    cp "$HERE/gs_usb/gs_usb.c" "$HERE/gs_usb/Makefile" "$W/"
    make -C "$KB" M="$W" modules
    sudo install -D -m 0644 "$W/gs_usb.ko" "/lib/modules/$(uname -r)/updates/gs_usb.ko"
    sudo depmod -a
    echo gs_usb | sudo tee /etc/modules-load.d/gs_usb.conf >/dev/null
    rm -rf "$W"
    echo "gs_usb built and installed; it loads at the next boot (or: sudo modprobe gs_usb)"
  fi
  if [ "$AUTOSTART" -eq 1 ]; then
    sudo "$DEST/deploy/ipc/install.sh"
  else
    echo "boot services skipped (--no-autostart)"
  fi
else
  step "5/7 GUI launcher"
  chmod +x "$DEST/deploy/pc/dexmart_gui.sh"
  echo "start the GUI with: $DEST/deploy/pc/dexmart_gui.sh        (add --mock to try it without a robot)"
  # --- desktop entries begin
  # Optional step: called with || below, so set -e does not stop the installer here.
  desktop_entries() {
    if grep -qi microsoft /proc/version 2>/dev/null; then
      echo "WSL: no desktop entries (on Windows use the .bat launchers in the dexmart-windows folder)"
      return 0
    fi
    # Absolute path for Exec=; a relative --dest would leave the launcher dead.
    local D
    D="$(cd -- "$DEST" >/dev/null && pwd)" || return 1   # >/dev/null: cd prints the path when CDPATH resolves it
    APPS="${XDG_DATA_HOME:-$HOME/.local/share}/applications"
    # desktop_entry FILE NAME ZH_NAME COMMENT [EXTRA_ARG]: one launcher in $APPS; reads $D
    desktop_entry() {
      cat > "$APPS/$1" <<E
[Desktop Entry]
Type=Application
Name=$2
Name[zh_TW]=$3
Comment=$4
Exec="$D/deploy/pc/dexmart_gui.sh"${5:+ $5}
Terminal=true
Categories=Utility;
E
    }
    mkdir -p "$APPS" || return 1
    desktop_entry dexmart-gui.desktop "Dexmart GUI" "Dexmart 操作介面" "Operator GUI, client of the driver on the IPC" || return 1
    desktop_entry dexmart-gui-mock.desktop "Dexmart GUI (mock)" "Dexmart 操作介面（模擬）" "Simulated robot, no IPC, nothing reaches CAN" --mock || return 1
    echo "desktop launchers written: $APPS/dexmart-gui.desktop, $APPS/dexmart-gui-mock.desktop"
    DESK="$(xdg-user-dir DESKTOP 2>/dev/null || true)"
    [ -n "$DESK" ] || DESK="$HOME/Desktop"
    DESK="${DESK%/}"
    if [ -d "$DESK" ] && [ "$DESK" != "$HOME" ]; then
      N=0
      for f in dexmart-gui.desktop dexmart-gui-mock.desktop; do
        if cp "$APPS/$f" "$DESK/$f" && chmod +x "$DESK/$f"; then
          N=$((N + 1))
          gio set "$DESK/$f" metadata::trusted true 2>/dev/null || true
        else
          echo "NOTE: could not copy $f to $DESK"
        fi
      done
      if [ "$N" -gt 0 ]; then
        echo "desktop icons copied to: $DESK"
      fi
    else
      echo "no Desktop folder found: the launchers are in the applications menu only (search for Dexmart)"
    fi
  }
  desktop_entries || echo "NOTE: the desktop launchers were not created; start the GUI from a terminal with the command above"
  # --- desktop entries end
fi

step "6/7 self-check"
REPORT="$DEST/INSTALL_REPORT.txt"
set +u
# shellcheck disable=SC1091
source "$DEST/ros2_ws/install/setup.bash"
set -u
MODS="rclpy can pytest dexmart_msgs.msg"
[ "$TARGET" = pc ] && MODS="$MODS PySide6.QtWidgets vtkmodules.vtkRenderingOpenGL2 numpy"
CHECK=PASS
{
  echo "Dexmart install report"
  echo "target: $TARGET   version: $VERSION   date: $(date '+%Y-%m-%d %H:%M:%S')   host: $(hostname)   user: $(id -un)"
  echo "mode: $MODE   ros: $ROS"
  echo "os: $PRETTY_NAME   kernel: $(uname -r)   python: $(/usr/bin/python3 --version 2>&1)"
  echo
  echo "## Python modules"
  for m in $MODS; do
    if /usr/bin/python3 -c "import $m" 2>/dev/null; then echo "ok    $m"; else echo "FAIL  $m"; CHECK=FAIL; fi
  done
  echo
  echo "## ROS 2 packages"
  for p in can_control dexmart_bringup dexmart_msgs; do
    if ros2 pkg prefix "$p" >/dev/null 2>&1; then echo "ok    $p"; else echo "FAIL  $p"; CHECK=FAIL; fi
  done
  echo
  echo "## Installed versions (apt, requested names)"
  # shellcheck disable=SC2086
  dpkg-query -W -f='${Package} ${Version}\n' $PKGS 2>&1
  echo
  echo "## Installed versions (pip --user)"
  /usr/bin/python3 -m pip list --user 2>/dev/null
  [ -z "$CONFIG_NOTE" ] || { echo; echo "## Note"; echo "$CONFIG_NOTE"; }
} > "$REPORT"
grep -E '^(ok|FAIL) ' "$REPORT"

step "7/7 offline tests (mock, no CAN)"
TEST_RESULT="skipped (--skip-tests)"
# quick: the TX fence tests (they also write the fence stamp a real-CAN launch needs) and, on the PC, one GUI file.
# none on the ipc: the fence tests still run (the driver refuses real CAN without a current fence stamp).
case "$TESTS:$TARGET" in
  full:*) TEST_FILES="tests" ;;
  quick:pc) TEST_FILES="tests/test_tx_policy_fence.py tests/test_hmi_nav.py" ;;
  quick:*|none:ipc) TEST_FILES="tests/test_tx_policy_fence.py" ;;
  none:*) TEST_FILES="" ;;
esac
if [ -n "$TEST_FILES" ]; then
  TEST_RESULT=""
  LABEL="$TESTS"; [ "$TESTS" != none ] || LABEL="fence only, --skip-tests"
  # shellcheck disable=SC2086
  if (cd "$DEST" && QT_QPA_PLATFORM=offscreen PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest $TEST_FILES -q -p no:cacheprovider) > "$DEST/INSTALL_TESTS.log" 2>&1; then
    TEST_RESULT="PASS ($LABEL: $TEST_FILES): $(tail -n 1 "$DEST/INSTALL_TESTS.log")"
  else
    TEST_RESULT="FAIL ($LABEL: $TEST_FILES): $(tail -n 1 "$DEST/INSTALL_TESTS.log") (see $DEST/INSTALL_TESTS.log)"
    CHECK=FAIL
  fi
fi
{ echo; echo "## Offline tests (mock, not a hardware check)"; echo "$TEST_RESULT"; echo; echo "RESULT: $CHECK"; } >> "$REPORT"
echo "$TEST_RESULT"

echo
echo "RESULT: $CHECK    report: $REPORT"
[ -z "$CONFIG_NOTE" ] || echo "NOTE: $CONFIG_NOTE"
if [ "$TARGET" = ipc ]; then
  if [ "$AUTOSTART" -eq 1 ]; then
    echo "Next: check /etc/dexmart/robot.env (gs_usb adapter names are set by dexmart-can-setup from bus traffic), then reboot."
  else
    echo "Next: check /etc/dexmart/robot.env (gs_usb adapter names are set by dexmart-can-setup from bus traffic)."
  fi
  # A reinstall keeps an existing robot.env, so the policy is read from the file, not assumed.
  POLICY="$(sed -n 's/^MOTOR_TX_POLICY=//p' /etc/dexmart/robot.env 2>/dev/null || true)"
  echo "MOTOR_TX_POLICY in /etc/dexmart/robot.env: ${POLICY:-not found (no robot.env or no MOTOR_TX_POLICY line)}"
  if [ "$AUTOSTART" -eq 1 ]; then
    echo "dexmart-robot was not started by this installer (it is enabled and starts at the next boot)."
    echo "USB2CAN boards already plugged in were bridged to vcan with TX enabled (deploy/ipc/install.sh)."
  else
    echo "boot services were not installed (--no-autostart): dexmart-robot will not start at boot."
  fi
  case "$TEST_RESULT" in PASS*) ;; *) echo "The TX fence tests did not pass here, so the driver will refuse a real CAN bus (stale fence stamp). Run in $DEST:  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_tx_policy_fence.py -q" ;; esac
fi
trap - ERR
[ "$CHECK" = PASS ]
