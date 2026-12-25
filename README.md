# ALS-PT19 + Digispark (DigiUSB) → Linux DDC/CI Brightness Control

Reads ambient room light from an **ALS-PT19** phototransistor sensor on a **Digispark (ATtiny85)** over **DigiUSB**, and adjusts your monitor brightness on Linux using **`ddcutil`**.

## 1. Wiring

| ALS-PT19 | Digispark | Why |
| :--- | :--- | :--- |
| `VCC` | `5V` | Regulated 5V supply |
| `GND` | `GND` | Common ground |
| `OUT` | `P2` (`ADC1`) | Free of USB resistors, Zener diodes, and RESET |

> On the Digispark Arduino core, `analogRead(1)` reads physical pin **P2** (`PB2` / `ADC1`).

## 2. Flash the Firmware

1. Open `firmware/als_pt19_digiusb/als_pt19_digiusb.ino` in the Arduino IDE (with the **Digistump AVR Boards** package installed).
2. Select board: **Digispark (Default - 16.5mhz)**.
3. Click **Upload**, and plug in the Digispark when prompted (`Plug in device now...`).
4. Note: `DigiUSB` is bundled with the Digistump AVR Boards package.

## 3. Linux Setup

Install `pyusb` (and verify `ddcutil` can see your monitor):

```bash
sudo apt install python3-usb   # Debian/Ubuntu (or: pip install pyusb)
ddcutil detect
ddcutil getvcp 10
```

Install the udev rule so you don't need `sudo` to read the Digispark:

```bash
sudo cp host/99-digiusb.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
```

*(Unplug and replug the Digispark after installing the udev rule.)*

Make the host script executable:

```bash
chmod +x host/als_ddc_daemon.py
```

## 4. Calibrate & Run

Test sensor readings without changing monitor brightness:

```bash
./host/als_ddc_daemon.py --dry-run
```

Note the typical `raw` values in a **dark room** (`--raw-min`) and a **bright room** (`--raw-max`), then run:

```bash
./host/als_ddc_daemon.py --raw-min 20 --raw-max 700 --bri-min 10 --bri-max 100
```

For multiple monitors, pass `--display` more than once:

```bash
./host/als_ddc_daemon.py --display 1 --display 2
```

### Useful flags
- `--gamma 0.6` — curve exponent (`<1` brightens faster in dim rooms, `1.0` linear, `>1` stays darker longer)
- `--samples 6` — rolling average window size
- `--hysteresis 3` — minimum `%` change before sending a `ddcutil` write
- `--interval 0.5` — polling interval in seconds

### Protection flags
- `--stale-timeout 5.0` — mark data stale after this many seconds without a fresh frame (forces reconnect at `2×`)
- `--slow-threshold 2.0` — reject frames whose inter-arrival gap exceeds this limit
- `--recovery-samples 3` — consecutive healthy frames required before resuming updates after disconnect/stale/slow
- `--fallback-brightness N` — optional brightness (`0`–`100`) to apply on disconnect/stale (default: hold last value)
- `--usb-timeout-ms 500` — timeout per USB control transfer
- `--ddc-timeout 5.0` — timeout per `ddcutil` command

## 5. Run as a Background Service (Optional)

```bash
mkdir -p ~/.config/systemd/user
cp host/als-ddc.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now als-ddc.service
```
