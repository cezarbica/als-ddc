#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PKG_NAME="als-ddc"
PKG_VER="1.2.2"
PKG_ARCH="$(dpkg --print-architecture)"
STAGE_DIR="$(mktemp -d)"
OUT_DIR="${ROOT_DIR}/dist"
DEB_FILE="${OUT_DIR}/${PKG_NAME}_${PKG_VER}_${PKG_ARCH}.deb"

trap 'rm -rf "${STAGE_DIR}"' EXIT

mkdir -p \
  "${STAGE_DIR}/DEBIAN" \
  "${STAGE_DIR}/usr/bin" \
  "${STAGE_DIR}/lib/udev/rules.d" \
  "${STAGE_DIR}/usr/lib/systemd/user" \
  "${STAGE_DIR}/usr/share/als-ddc/firmware/als_pt19_digiusb" \
  "${OUT_DIR}"

# Control file: apt installs all required Arduino, Digispark runtime, Python, and DDC deps first
cat > "${STAGE_DIR}/DEBIAN/control" <<EOF
Package: ${PKG_NAME}
Version: ${PKG_VER}
Section: utils
Priority: optional
Architecture: ${PKG_ARCH}
Depends: python3 (>= 3.10), python3-usb, ddcutil, libusb-0.1-4, arduino-cli, libcap2-bin
Maintainer: cezar-i3 <local@localhost>
Description: Auto-adjust monitor brightness via DDC/CI using ALS-PT19 on Digispark DigiUSB
 Non-blocking Python daemon that reads ambient light frames (seq,value) from a
 Digispark ATtiny85 running DigiUSB and controls monitor brightness via ddcutil.
 Includes a lightweight C DRM framebuffer lightmap helper (drm_lightmap) with
 per-monitor refresh-rate polling and smooth interruptible brightness ramps,
 USB disconnect/stale/slow data protection, udev rules, a systemd user service,
 the Digispark firmware sketch, and an ordered setup helper (als-ddc-setup).
EOF

# Ordered setup helper (invoked by postinst and usable standalone)
cat > "${STAGE_DIR}/usr/bin/als-ddc-setup" <<'EOF'
#!/usr/bin/env bash
set -euo pipefail

FQBN="digistump:avr:digispark-tiny"
DIGISTUMP_URL="https://raw.githubusercontent.com/digistump/arduino-boards-index/master/package_digistump_index.json"
FW_DIR="/usr/share/als-ddc/firmware/als_pt19_digiusb"
SERVICE_NAME="als-ddc.service"
MODE="ask"

case "${1:-}" in
  --flash|--force-flash)
    MODE="flash"
    ;;
  --skip-flash)
    MODE="compile-only"
    ;;
  --skip-firmware)
    MODE="skip"
    ;;
  -h|--help)
    cat <<USAGE
Usage: als-ddc-setup [OPTION]
  (no option)     Ask whether to recompile & upload firmware, then enable/restart ${SERVICE_NAME}.
  --flash         Recompile and upload firmware without prompting, then enable/restart ${SERVICE_NAME}.
  --skip-flash    Install core and compile firmware only (do not flash or enable service).
  --skip-firmware Skip core/compile/flash and just enable/restart ${SERVICE_NAME}.
USAGE
    exit 0
    ;;
  "")
    ;;
  *)
    echo "Unknown option: $1 (try --help)" >&2
    exit 1
    ;;
esac

echo "==> [1/4] Verifying Python and system dependencies..."
python3 -c "import usb.core" >/dev/null 2>&1 || {
  echo "ERROR: python3-usb is missing. Run: sudo apt install python3-usb" >&2
  exit 1
}
command -v arduino-cli >/dev/null 2>&1 || {
  echo "ERROR: arduino-cli is missing. Run: sudo apt install arduino-cli" >&2
  exit 1
}
command -v ddcutil >/dev/null 2>&1 || {
  echo "ERROR: ddcutil is missing. Run: sudo apt install ddcutil" >&2
  exit 1
}

DO_COMPILE=0
DO_FLASH=0
case "${MODE}" in
  flash)
    DO_COMPILE=1
    DO_FLASH=1
    ;;
  compile-only)
    DO_COMPILE=1
    DO_FLASH=0
    ;;
  skip)
    DO_COMPILE=0
    DO_FLASH=0
    ;;
  ask)
    if [[ -t 0 ]]; then
      read -r -p "==> Recompile and upload Digispark firmware now? [y/N] " REPLY || REPLY=""
      if [[ "${REPLY}" =~ ^[Yy]([Ee][Ss])?$ ]]; then
        DO_COMPILE=1
        DO_FLASH=1
      fi
    elif [[ -r /dev/tty && -w /dev/tty ]] && (: </dev/tty) 2>/dev/null; then
      printf "==> Recompile and upload Digispark firmware now? [y/N] " >/dev/tty
      read -r REPLY </dev/tty || REPLY=""
      if [[ "${REPLY}" =~ ^[Yy]([Ee][Ss])?$ ]]; then
        DO_COMPILE=1
        DO_FLASH=1
      fi
    else
      echo "==> Non-interactive session detected; skipping firmware recompile/upload."
    fi
    ;;
esac

if [[ "${DO_COMPILE}" -eq 1 ]]; then
  echo "==> [2/4] Installing Digispark AVR core (digistump:avr)..."
  if [[ ! -f "${HOME}/.arduino15/arduino-cli.yaml" ]]; then
    arduino-cli config init --overwrite
  fi
  arduino-cli config add board_manager.additional_urls "${DIGISTUMP_URL}" >/dev/null 2>&1 || true
  if ! arduino-cli core list | grep -q "^digistump:avr "; then
    arduino-cli core update-index
    arduino-cli core install digistump:avr
  else
    echo "    digistump:avr already installed."
  fi

  echo "==> [3/4] Compiling firmware (${FQBN})..."
  BUILD_DIR="$(mktemp -d)"
  trap 'rm -rf "${BUILD_DIR}"' EXIT
  arduino-cli compile --fqbn "${FQBN}" --build-path "${BUILD_DIR}" "${FW_DIR}"

  if [[ "${DO_FLASH}" -eq 0 ]]; then
    echo "==> Skipping flash (--skip-flash). Service will NOT be enabled."
    echo "    Flash later anytime with: als-ddc-setup --flash"
    exit 0
  fi

  echo "==> Flashing firmware to Digispark..."
  echo "    Unplug and plug in your Digispark when prompted."
  if ! arduino-cli upload --fqbn "${FQBN}" --input-dir "${BUILD_DIR}" "${FW_DIR}"; then
    echo "ERROR: Firmware upload failed. You can retry anytime with: als-ddc-setup --flash" >&2
    exit 1
  fi
else
  echo "==> [2/4] Skipping Digispark core check."
  echo "==> [3/4] Skipping firmware recompile and upload."
  echo "    Recompile & upload later anytime with: als-ddc-setup --flash"
fi

echo "==> [4/4] Enabling and starting/restarting ${SERVICE_NAME}..."
STALE_LINK="${XDG_CONFIG_HOME:-${HOME}/.config}/systemd/user/default.target.wants/${SERVICE_NAME}"
if [[ -L "${STALE_LINK}" || -e "${STALE_LINK}" ]]; then
  echo "    Removing legacy symlink ${STALE_LINK}..."
  rm -f "${STALE_LINK}"
fi

if [[ -z "${XDG_RUNTIME_DIR:-}" ]]; then
  USER_UID="$(id -u)"
  if [[ -d "/run/user/${USER_UID}" ]]; then
    export XDG_RUNTIME_DIR="/run/user/${USER_UID}"
  fi
fi

if [[ -n "${XDG_RUNTIME_DIR:-}" && -S "${XDG_RUNTIME_DIR}/bus" ]]; then
  systemctl --user daemon-reload
  systemctl --user reenable "${SERVICE_NAME}"
  systemctl --user restart "${SERVICE_NAME}"
  echo "==> Done! ${SERVICE_NAME} is enabled and running."
else
  echo "WARN: No active systemd user D-Bus session found." >&2
  echo "      Run this in your desktop session to enable the service:" >&2
  echo "        systemctl --user daemon-reload && systemctl --user enable --now ${SERVICE_NAME}" >&2
  exit 1
fi
EOF
chmod 0755 "${STAGE_DIR}/usr/bin/als-ddc-setup"

# Post-install script:
#   1) Reload udev rules
#   2) Run als-ddc-setup as the installing user (installs digistump:avr, builds & flashes,
#      and only after flashing succeeds enables/starts als-ddc.service).
#   Note: If flashing fails/times out (e.g. board not plugged in), postinst exits 0 so dpkg
#   is not left in a broken state, and leaves als-ddc.service disabled until als-ddc-setup succeeds.
cat > "${STAGE_DIR}/DEBIAN/postinst" <<'EOF'
#!/bin/sh
set -e

if [ "$1" != "configure" ]; then
    exit 0
fi

if command -v setcap >/dev/null 2>&1 && [ -x /usr/bin/drm_lightmap ]; then
    if ! grep -q -- '--lightmap-bin ""' /usr/lib/systemd/user/als-ddc.service 2>/dev/null; then
        setcap cap_sys_admin+ep /usr/bin/drm_lightmap || \
            echo "WARN: Failed to set cap_sys_admin+ep on /usr/bin/drm_lightmap; screen content skew may be disabled."
    fi
fi

if command -v udevadm >/dev/null 2>&1; then
    udevadm control --reload-rules || true
    udevadm trigger --attr-match=idVendor=16c0 --attr-match=idProduct=05df || true
    udevadm trigger --attr-match=idVendor=16d0 --attr-match=idProduct=0753 || true
fi

TARGET_USER="${SUDO_USER:-}"
if [ -n "$TARGET_USER" ] && [ "$TARGET_USER" != "root" ] && id "$TARGET_USER" >/dev/null 2>&1; then
    TARGET_UID="$(id -u "$TARGET_USER")"
    echo "Running als-ddc-setup as ${TARGET_USER}..."
    if su - "$TARGET_USER" -c "XDG_RUNTIME_DIR=/run/user/${TARGET_UID} /usr/bin/als-ddc-setup"; then
        echo "als-ddc setup completed and service enabled."
    else
        echo "NOTE: als-ddc.service was NOT enabled yet."
        echo "      Finish setup anytime by running: als-ddc-setup"
    fi
else
    echo "NOTE: Installed without SUDO_USER. To install digistump:avr, flash firmware,"
    echo "      and enable als-ddc.service, run as your normal user: als-ddc-setup"
fi

exit 0
EOF
chmod 0755 "${STAGE_DIR}/DEBIAN/postinst"

# Pre-remove script: stop and disable the service for the invoking user if active
cat > "${STAGE_DIR}/DEBIAN/prerm" <<'EOF'
#!/bin/sh
set -e
if [ "$1" = "remove" ] || [ "$1" = "purge" ]; then
    TARGET_USER="${SUDO_USER:-}"
    if [ -n "$TARGET_USER" ] && [ "$TARGET_USER" != "root" ] && id "$TARGET_USER" >/dev/null 2>&1; then
        TARGET_UID="$(id -u "$TARGET_USER")"
        su - "$TARGET_USER" -c "XDG_RUNTIME_DIR=/run/user/${TARGET_UID} systemctl --user disable --now als-ddc.service" >/dev/null 2>&1 || true
        su - "$TARGET_USER" -c "rm -f \"\${XDG_CONFIG_HOME:-\${HOME}/.config}/systemd/user/default.target.wants/als-ddc.service\"" >/dev/null 2>&1 || true
    fi
fi
exit 0
EOF
chmod 0755 "${STAGE_DIR}/DEBIAN/prerm"

# Files
install -m 0755 "${ROOT_DIR}/host/als_ddc_daemon.py" "${STAGE_DIR}/usr/bin/als-ddc-daemon"
gcc -O2 -Wall -Wextra -o "${STAGE_DIR}/usr/bin/drm_lightmap" "${ROOT_DIR}/host/drm_lightmap.c" -lm
chmod 0755 "${STAGE_DIR}/usr/bin/drm_lightmap"
install -m 0644 "${ROOT_DIR}/host/99-digiusb.rules" "${STAGE_DIR}/lib/udev/rules.d/99-digiusb.rules"
install -m 0644 "${ROOT_DIR}/firmware/als_pt19_digiusb/als_pt19_digiusb.ino" \
  "${STAGE_DIR}/usr/share/als-ddc/firmware/als_pt19_digiusb/als_pt19_digiusb.ino"

# Decide whether drm_lightmap should be enabled in als-ddc.service based on GPU support.
# Override with ALS_DDC_LIGHTMAP=enabled|disabled|auto (default: auto).
LIGHTMAP_MODE="${ALS_DDC_LIGHTMAP:-auto}"
ENABLE_LIGHTMAP=0
case "${LIGHTMAP_MODE}" in
  enabled)
    ENABLE_LIGHTMAP=1
    echo "==> Lightmap: FORCED enabled (ALS_DDC_LIGHTMAP=enabled)"
    ;;
  disabled)
    ENABLE_LIGHTMAP=0
    echo "==> Lightmap: FORCED disabled (ALS_DDC_LIGHTMAP=disabled)"
    ;;
  auto)
    if CHECK_OUT="$("${STAGE_DIR}/usr/bin/drm_lightmap" --check 2>&1)"; then
      ENABLE_LIGHTMAP=1
      echo "==> Lightmap: enabled (${CHECK_OUT})"
    else
      ENABLE_LIGHTMAP=0
      echo "==> Lightmap: automatically disabled (${CHECK_OUT})"
    fi
    ;;
  *)
    echo "ERROR: Invalid ALS_DDC_LIGHTMAP='${LIGHTMAP_MODE}' (expected auto|enabled|disabled)" >&2
    exit 1
    ;;
esac

LIGHTMAP_ARGS=""
if [[ "${ENABLE_LIGHTMAP}" -eq 0 ]]; then
  LIGHTMAP_ARGS=' --lightmap-bin ""'
fi

cat > "${STAGE_DIR}/usr/lib/systemd/user/als-ddc.service" <<EOF
[Unit]
Description=Auto-adjust monitor brightness via ddcutil using ALS-PT19 DigiUSB sensor
PartOf=graphical-session.target
After=graphical-session.target

[Service]
Type=simple
ExecStart=/usr/bin/als-ddc-daemon --curve 0.0:40,3.6:60,6.7:70,16.0:84,32.0:95,165.0:100 --window-seconds 30 --slow-threshold 4.0${LIGHTMAP_ARGS}
Restart=on-failure
RestartSec=3

[Install]
WantedBy=graphical-session.target
EOF
chmod 0644 "${STAGE_DIR}/usr/lib/systemd/user/als-ddc.service"

# Normalize directory permissions so package never alters / or /usr modes
find "${STAGE_DIR}" -type d -exec chmod 0755 {} +

dpkg-deb --build --root-owner-group "${STAGE_DIR}" "${DEB_FILE}"
echo "Built: ${DEB_FILE}"
