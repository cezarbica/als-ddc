# als-ddc

[![CI](https://github.com/cezarbica/als-ddc/actions/workflows/ci.yml/badge.svg)](https://github.com/cezarbica/als-ddc/actions/workflows/ci.yml)

Ambient-light + screen-content auto-brightness controller for Linux monitors over **DDC/CI (`ddcutil`)**, powered by an **ALS-PT19** phototransistor on a **Digispark (ATtiny85)** via **DigiUSB**.

## Features

- **100 ms integrated firmware sampling:** continuous back-to-back ADC reads across a full 100 ms window (integer multiple of 100 Hz / 120 Hz mains flicker) emitted every ~500 ms as `seq,whole.tenths`.
- **Non-blocking host daemon (`als-ddc-daemon`):** adaptive-polling background `DigiUSB` reader with an event-driven main loop (zero busy-wait).
- **Anti-oscillation filtering:** 7-sample median pre-filter → 30 s linearly-weighted moving average → calibrated piecewise `log10(raw + 1)` brightness curve.
- **Screen-content flashbang protection (`drm_lightmap`):** zero-dependency C helper using Linux DRM ioctls (`I915_GEM_MMAP_GTT` detiling with PRIME linear fallback) and cached `fb_id` mappings. Samples a sparse `32×18` grid at each monitor's native refresh rate (`--lightmap-interval auto`), emits updates only on `>30%` luminance changes (or 5 s heartbeat), and triggers instant dimming (`0.0s` debounce) when bright windows pop up in a dim room.
- **Fast cached DDC writes with smooth ramps:** parses `ddcutil detect --brief` once to cache valid I²C buses (`--noverify --sleep-multiplier 0.1`, ~70 ms vs ~1.4 s default), refreshes buses automatically on monitor hot-plug, and transitions smoothly via interruptible brightness ramps.
- **Per-monitor DDC quarantine:** monitors that time out are quarantined immediately until service restart; monitors hitting consecutive slow (`>= 1.0s`) or failed DDC writes (default `3`) are also quarantined so they cannot stall or spam healthy displays.
- **Sensor & USB protections:** disconnect reconnect backoff, duplicate-`seq` / stale-data timeout (forces reconnect at `2×`), slow-data rejection, recovery sample count, and optional `--fallback-brightness`.
- **Quiet decision logging:** `--verbose` is off by default; startup config, detected/refreshed buses, brightness change decisions (with `raw`, `avg`, `amb`, `scr`, `skew`), DDC writes, strikes, and quarantined monitors are always logged cleanly.
- **Debian packaging & CI:** ships a `.deb` builder (`packaging/build-deb.sh`) and GitHub Actions CI (`python3 -m unittest`, strict `gcc -Wall -Wextra -Werror`, and `.deb` validation).

## 1. Hardware Requirements

| Component | Requirement | Notes |
| :--- | :--- | :--- |
| **Microcontroller** | **Digispark (ATtiny85, 16.5 MHz)** | Runs V-USB (`DigiUSB`, VID:PID `16c0:05df`; Micronucleus bootloader `16d0:0753`). |
| **Light sensor** | **ALS-PT19** analog ambient light sensor | Breakout board recommended (5V-compatible, includes load resistor). |
| **USB** | Standard USB port (5V) | Needs `plugdev` / `uaccess` permission via `host/99-digiusb.rules` (no `sudo` required at runtime). |
| **Monitor(s)** | **DDC/CI** capable display (VCP `0x10` brightness) | DDC/CI must be enabled in the monitor OSD. Connected via HDMI, DisplayPort, or USB-C DP Alt Mode with `/dev/i2c-*` access (`ddcutil detect` must report a valid display). |
| **GPU / DRM** *(optional, for `drm_lightmap`)* | Linux KMS driver exposing `/dev/dri/card*` | Defaults to `--device auto` and probes `/dev/dri/card*` via `DRM_IOCTL_VERSION`. **Intel (`i915`)** has full hardware detiling via `DRM_IOCTL_I915_GEM_MMAP_GTT`. Non-linear buffers on **AMD/NVIDIA** are skipped safely instead of reading scrambled pixels. Check your host anytime with `drm_lightmap --check`. When building the `.deb` on an unsupported GPU, `als-ddc.service` automatically disables lightmap (`--lightmap-bin ""`). |
| **Display server** | Wayland or X11 | `drm_lightmap` reads active KMS scanout buffers directly, so it works on both Wayland and X11. |

> **Tested hardware:** Intel CoffeeLake-S GT2 (UHD Graphics 630, `i915`, `/dev/dri/card1`) on Ubuntu 26.04 (GNOME/Wayland), Lenovo Q27h-10 (`/dev/i2c-2`, HDMI), Digispark ATtiny85 + ALS-PT19.

## 2. Wiring & Sample Schematic

| ALS-PT19 | Digispark | Why |
| :--- | :--- | :--- |
| `VCC` | `5V` | Regulated 5V supply |
| `GND` | `GND` | Common ground |
| `OUT` | `P2` (`ADC1`) | Free of USB resistors, Zener diodes, and RESET |

> On the Digispark Arduino core, `analogRead(1)` reads physical pin **P2** (`PB2` / `ADC1`).

### Breakout board connection (3 wires)

```text
   Linux Host USB                 Digispark (ATtiny85)                  ALS-PT19 Breakout
  ┌──────────────┐               ┌────────────────────┐                ┌─────────────────┐
  │   USB Port   │═══(USB D±)═══►│ USB (16c0:05df)    │                │                 │
  │     (5V)     │               │                    │                │                 │
  └──────────────┘               │   5V  ─────────────┼───────────────►│ VCC             │
                                 │                    │                │    [Phototrans.]│
                                 │   P2 (PB2/ADC1) ◄──┼────────────────┤ OUT             │
                                 │                    │                │                 │
                                 │   GND ─────────────┼───────────────►│ GND             │
                                 └────────────────────┘                └─────────────────┘
```

### Bare ALS-PT19 sensor (if not using a breakout board)

If you have a bare 2-pin/SMD ALS-PT19 phototransistor instead of a breakout module, add a load resistor (`R1 ≈ 10 kΩ`) to ground to form a voltage divider (higher light → higher voltage on `P2`):

```text
        Digispark 5V ─────────► [ ALS-PT19 ] ──┬──► Digispark P2 (ADC1)
                                (C)      (E)   │
                                              [R1] 10 kΩ
                                               │
        Digispark GND ─────────────────────────┴──► GND
```

*(Optionally place a `100 nF` decoupling capacitor across `P2` and `GND` for extra analog smoothing; the firmware already integrates readings over a 100 ms window.)*

## 3. Install (Recommended: `.deb` Package)

Build the package (requires `gcc` and `dpkg-deb`):

```bash
./packaging/build-deb.sh
```

During packaging, `build-deb.sh` compiles `drm_lightmap` and runs `drm_lightmap --check` to detect GPU support:
- **Supported GPU (`i915`):** `als-ddc.service` enables `drm_lightmap` automatically (and `postinst` grants `cap_sys_admin+ep`).
- **Unsupported / missing GPU (e.g. AMD, NVIDIA, VM):** `als-ddc.service` automatically disables lightmap (`--lightmap-bin ""`) and `postinst` skips `setcap`.
- You can override detection with `ALS_DDC_LIGHTMAP=enabled` or `ALS_DDC_LIGHTMAP=disabled`.

Install the generated package (replace version if bumped):

```bash
sudo apt install ./dist/als-ddc_1.2.2_amd64.deb
```

> **Note:** When installing a local `.deb` from inside your home directory, `apt` may print a harmless `Notice: Download is performed unsandboxed as root ... '_apt'`. You can ignore it (or install with `sudo dpkg -i`).

What the package installs and configures:
- **Dependencies:** `python3 (>= 3.10)`, `python3-usb`, `ddcutil`, `libusb-0.1-4`, `arduino-cli`, `libcap2-bin`.
- **Binaries:** `/usr/bin/als-ddc-daemon`, `/usr/bin/drm_lightmap` (granted `cap_sys_admin+ep` in `postinst` so DRM framebuffers can be read without root), `/usr/bin/als-ddc-setup`.
- **Config:** `/lib/udev/rules.d/99-digiusb.rules`, `/usr/lib/systemd/user/als-ddc.service`, and firmware source under `/usr/share/als-ddc/firmware/als_pt19_digiusb/`.
- **Post-install:** reloads udev rules and runs `als-ddc-setup` as your user, which **asks before recompiling/flashing** the Digispark firmware, removes any legacy `default.target.wants/als-ddc.service` symlink if present, and then enables/restarts `als-ddc.service` under `graphical-session.target`.

## 4. Updating Firmware Later

During `.deb` installation/upgrades, `als-ddc-setup` prompts:

```text
==> Recompile and upload Digispark firmware now? [y/N]
```

- Answer **`N`** (or non-interactive) to keep your existing firmware and just enable/restart `als-ddc.service`.
- Recompile and flash anytime later with:

```bash
als-ddc-setup --flash
```

All `als-ddc-setup` options:

| Option | Behavior |
| :--- | :--- |
| *(none)* | Prompt whether to recompile & upload firmware, then enable/restart `als-ddc.service` |
| `--flash` | Recompile & upload firmware without prompting, then enable/restart `als-ddc.service` |
| `--skip-flash` | Install `digistump:avr` and compile firmware only (do not flash or enable service) |
| `--skip-firmware` | Skip all firmware steps and just enable/restart `als-ddc.service` |

To flash manually in the Arduino IDE instead: open `firmware/als_pt19_digiusb/als_pt19_digiusb.ino`, select **Digispark (Default - 16.5mhz)**, click **Upload**, and plug in the Digispark when prompted.

## 5. Service Management & Logs

`als-ddc.service` is a **systemd user service** (do **not** use `sudo`):

```bash
systemctl --user status als-ddc.service
systemctl --user restart als-ddc.service
journalctl --user -u als-ddc.service -f
```

Restarting the service also clears any monitors that were quarantined for bad/slow DDC responses.

## 6. Manual Setup (Running from Source)

```bash
sudo apt install python3-usb ddcutil libusb-0.1-4 gcc
gcc -O2 -Wall -Wextra -o host/drm_lightmap host/drm_lightmap.c -lm
sudo setcap cap_sys_admin+ep host/drm_lightmap

sudo cp host/99-digiusb.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger

mkdir -p ~/.config/systemd/user
cp host/als-ddc.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now als-ddc.service
```

Dry-run without changing monitor brightness:

```bash
./host/als_ddc_daemon.py --dry-run --verbose
```

## 7. Key CLI Flags

### Curve & smoothing
- `--curve 0.0:40,3.6:60,6.7:70,16.0:84,32.0:95,165.0:100` — piecewise `log10(raw + 1)` calibration anchors (`raw:brightness%`)
- `--window-seconds 30` — sliding window for the linearly-weighted moving average
- `--median-samples 7` — rolling median pre-filter size
- `--hysteresis 3` — minimum `%` change before updating brightness
- `--confirm-seconds 2.0` — debounce time for normal brightness changes (large jumps use `0.5s`, flashbang dims use `0.0s`)
- `--ramp-step 4` / `--urgent-ramp-step 8` — brightness `%` step per DDC write for smooth transitions

### DDC & quarantine
- `--bus N` / `--display N` — explicit target(s); omit to auto-detect and cache valid I²C buses
- `--ddc-timeout 5.0` — per-command `ddcutil` timeout (timeout immediately quarantines that monitor until restart)
- `--ddc-slow-threshold 1.0` — seconds above which a single DDC write counts as slow
- `--ddc-max-strikes 3` — consecutive slow/failed writes before quarantining a monitor until restart

### Screen content skew (`drm_lightmap`)
- `--lightmap-bin PATH` — path to `drm_lightmap` (defaults next to daemon; set `""` to disable)
- `--lightmap-connector HDMI-A-2` — DRM connector tracked for flashbang skew
- `--lightmap-interval auto` — sampling interval in seconds, or `auto` to match each monitor's refresh rate
- `--content-ref 0.05` — baseline linear luminance above which skew activates
- `--content-skew-max 25.0` — max negative brightness skew `%` for bright content in a dim room

### USB & protections
- `--usb-poll-ms 80` — idle DigiUSB polling sleep in ms
- `--usb-timeout-ms 250` — USB control transfer timeout in ms
- `--stale-timeout 5.0` — seconds without a fresh frame before holding brightness (forces reconnect at `2×`)
- `--slow-threshold 4.0` — max allowed inter-arrival gap between frames
- `--recovery-samples 3` — consecutive healthy frames required after disconnect/stale/slow
- `--fallback-brightness N` — optional brightness (`0`–`100`) on disconnect/stale
- `--verbose` — log every sensor reading, hold, and confirmation step

## 8. Resource Usage

Measured over a 5 s steady-state window on a 12-core host (`als-ddc 1.1.1`, `--verbose` off, `--lightmap-interval auto`):

| Process | CPU (1 core) | CPU (all 12 cores) | RSS | Threads |
| :--- | ---: | ---: | ---: | ---: |
| `als-ddc-daemon` | `0.40%` | `0.03%` | `23.83 MB` | 5 |
| `drm_lightmap` (`--interval auto`) | `2.40%` | `0.20%` | `2.41 MB` | 1 |
| **Total** | **`2.80%`** | **`0.23%`** | **`26.24 MB`** | **6** |

### How to lower usage further

1. **Lower `drm_lightmap` polling rate** (biggest lever — most of the CPU is scanning framebuffers at 60 Hz):
   - Use `--lightmap-interval 0.15` (~6.7 Hz) to drop total CPU to roughly **`0.8%`** of 1 core while keeping responsive flashbang protection.
2. **Disable `drm_lightmap` completely** (ambient-only control):
   - Pass `--lightmap-bin ""` to drop total CPU to roughly **`0.2%`** of 1 core and remove the helper process.
3. **Relax DigiUSB idle polling**:
   - Increase `--usb-poll-ms 120` (firmware sends 1 frame every 500 ms).
4. **Keep `--verbose` disabled** (default in `1.1.1+`) to avoid continuous `journald` writes every 500 ms.

To customize flags for the installed service without editing `/usr/lib/systemd/user/als-ddc.service`:

```bash
systemctl --user edit als-ddc.service
```

```ini
[Service]
ExecStart=
ExecStart=/usr/bin/als-ddc-daemon --curve 0.0:40,3.6:60,6.7:70,16.0:84,32.0:95,165.0:100 --window-seconds 30 --slow-threshold 4.0 --lightmap-interval 0.15
```

Then run `systemctl --user daemon-reload && systemctl --user restart als-ddc.service`.

## 9. Development & Tests

Run the local checks (mirrors `.github/workflows/ci.yml`):

```bash
python3 -m py_compile host/als_ddc_daemon.py host/calibrate_als.py tests/test_daemon.py
python3 -m unittest discover -s tests -v
gcc -O2 -Wall -Wextra -Werror -o /tmp/drm_lightmap host/drm_lightmap.c -lm
gcc -O2 -Wall -Wextra -Werror -Wno-unused-function -o /tmp/test_drm_lightmap tests/test_drm_lightmap.c -lm && /tmp/test_drm_lightmap
/tmp/drm_lightmap --check || true
rm -f /tmp/drm_lightmap /tmp/test_drm_lightmap
bash -n packaging/build-deb.sh
ALS_DDC_LIGHTMAP=enabled ./packaging/build-deb.sh
ALS_DDC_LIGHTMAP=disabled ./packaging/build-deb.sh
```

## Contributors

- **Cezar Bica** ([@cezarbica](https://github.com/cezarbica))
- **Gemini** — AI pair-programming assistant (firmware integration, Python daemon, C `drm_lightmap` helper, packaging, tests, CI, and documentation)
