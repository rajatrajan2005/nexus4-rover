# NEXUS-4 Autonomous College Tour Guide Rover

> **Engineering status & full calibration log:** [`docs/STATUS_2026-12-30.md`](docs/STATUS_2026-12-30.md)
> · **Calibration / LiDAR recording / recalibration guide:** [`docs/CALIBRATION.md`](docs/CALIBRATION.md)

> **Current architecture: Wi-Fi, built for Raspberry Pi OS Lite (UART link retired).**
> The Pi 5 runs a Wi-Fi AP (`NEXUS-4-PI`, `192.168.50.1`), the ESP32 connects
> as a client at `192.168.50.2` and is driven over HTTP, and an RPLidar C1 on
> the Pi feeds A* navigation + a 4-option touchscreen web menu (no desktop/X
> needed: Library, Reception, Management Office, Exit Door).
> Full guide: **[`pi/AP_README.md`](pi/AP_README.md)**.
> Quick start:
> ```bash
> # Pi (once):  sudo bash pi/setup_ap.sh
> # Pi:         cd pi && ./run_tour.sh   # web UI at http://192.168.50.1:8080
> # ESP32:      flash esp32/nexus_wifi/nexus_wifi.ino
> ```
>
> Everything below this line is the **legacy wired-UART setup**, kept for reference only.

---

# Legacy: Pi ↔ ESP32 UART Link

## Files in this project

| File | Purpose |
|---|---|
| `esp32/nexus_motor_uart0/nexus_motor_uart0.ino` | **Flash this** — your NEXUS-4 firmware with UART0 on labeled `RX`/`TX` (matches the wiring on `nexuspi`); precompiled full flash package is in `~/Downloads/espflash` |
| `esp32/nexus_motor.ino` | Your original firmware (`Serial2` on GPIO16/17) |
| `pi/nexus_link.py` | **Use this** — Python driver that speaks the `"left right\n"` protocol |
| `pi/rover_link.py` + `esp32/rover_uart/rover_uart.ino` | Optional alternative: request/reply protocol with `PING`/`STATUS`/ACK (needs a reflash) |
| `pi/requirements.txt` | `pyserial` |

---

## 1. Wiring (2–3 wires)

Your wiring uses the ESP32's **labeled `RX`/`TX` pins** (UART0: GPIO3/GPIO1), so flash `esp32/nexus_motor_uart0/nexus_motor_uart0.ino` (`Serial.begin(115200)`). `TX` is unused by the firmware, so strictly only Pi TX → ESP32 RX + GND is needed, but wiring all three is fine.

| ESP32 pin | Signal | Raspberry Pi pin (BCM) | Physical Pi pin |
|---|---|---|---|
| labeled `RX` (GPIO3) | ESP32 receives ← Pi transmits | GPIO14 (TXD) | pin 8 |
| labeled `TX` (GPIO1) | ESP32 transmits → Pi receives *(unused)* | GPIO15 (RXD) | pin 10 |
| GND | Common ground | GND | any GND pin: **6, 9, 14, 20, 25, 30, 34, 39** |

```
ESP32                         Raspberry Pi
--------                      -------------
RX (GPIO3)    <-------------- GPIO14 (TXD)  [pin 8]
TX (GPIO1)    --------------> GPIO15 (RXD)  [pin 10]  (optional)
GND           --------------- GND           [e.g. pin 9 or 14]
```

**If you prefer to keep the original firmware** (`Serial2` on GPIO16/17), move the Pi's TX wire to ESP32 GPIO16 instead — no reflash needed.

Pin 6 is busy on your Pi — use **pin 9** or **pin 14** (or any other GND pin; they're all identical). Don't use a GPIO set LOW as fake ground; if you run out of header GND pins, join grounds at the battery/driver negative terminal with one wire to the Pi's GND.

**3.3 V logic on both sides** — no level shifter. Power the ESP32 from its own 3.3 V regulator/USB, not the Pi's 3.3 V pin if motors share that supply; just share GND.

**Flashing with UART0:** unplug the Pi's TX wire (GPIO14) while flashing ESP32 via USB, because UART0 is the same pins used by the USB bootloader. Reconnect it after flashing, and don't open Arduino Serial Monitor while the Pi is wired. ESP32 boot text may appear on `/dev/serial0` at power-up — `nexus_link.py` drains it automatically.

## 2. Enable UART on the Pi (once)

```bash
sudo raspi-config
# 3 Interface Options -> I6 Serial Port
#   "Would you like a login shell to be accessible over serial?" -> NO
#   "Would you like the serial port hardware to be enabled?"     -> YES
sudo reboot
```

Verify:

```bash
ls -l /dev/serial0        # -> ttyS0 (Pi 3/4) or ttyAMA0
python3 -c "import serial; print(serial.__version__)"
```

If `/dev/serial0` is missing or still has a console attached, remove `console=serial0,115200` from `/boot/firmware/cmdline.txt` (Pi 4/5) or `/boot/cmdline.txt` (older), keep `console=tty1`, disable the getty (`sudo systemctl disable --now serial-getty@ttyAMA10.service` on Pi 5), and reboot. On Pi 5, ensure `dtparam=uart0=on` is in `/boot/firmware/config.txt`; `/dev/serial0` then points to `ttyAMA10` (the 40-pin header UART). This is the setup verified on `nexuspi`.

## 3. Install and test on the Pi

```bash
cd pi
pip install -r requirements.txt      # or: sudo apt install python3-serial
python3 nexus_link.py                # forward 1s, turn right 0.5s, stop
```

The ESP32 sends **no replies**, so there is no `PING`. Confirm it works by watching the wheels (or measuring with a multimeter on the motor outputs). For a quick manual command from the Pi:

```bash
sudo apt install screen
screen /dev/serial0 115200
# type "100 100" then Enter  -> both wheels drive forward
# type "0 0" then Enter      -> stop
# Ctrl-A then K to exit screen
```

**Important — the 500 ms watchdog:** `nexus_motor.ino` ramps motor output toward `target` and sets every target to 0 if no line arrives for 500 ms. `NexusRover` handles this with a background keepalive thread that repeats the last command every 100 ms, so you can call `set_motors(l, r)` once and go do other things; `stop()` cancels it. If you use `screen` manually, you must keep typing commands at least twice a second to keep the rover moving.

## 4. Using it in your tour code

```python
from nexus_link import NexusRover

with NexusRover() as rover:
    rover.drive(120, 120, 2.0)   # forward for 2 s, then auto-stop
    rover.drive(120, -120, 0.8)  # turn in place
    rover.set_motors(80, 80)     # continuous drive (keepalive runs in background)
    # ... do speech / sensing / navigation ...
    rover.stop()                 # always stop when done
```

Speed range is `-255..255`; negative = reverse. `scale` in `nexus_motor.ino` (`1.0f` left, `-1.0f` right) trims/mirrors the sides — adjust those floats if the rover pulls to one side.

## Troubleshooting

1. **Wheels don't move:** swap the Pi's TX wire with ESP32 GPIO16, confirm GND is shared, confirm `/dev/serial0` exists and `pyserial` is installed.
2. **Moves for ~0.5 s then stops:** you're sending a single command without keepalive — use `NexusRover.set_motors()` / `drive()`.
3. **One wheel reversed or rover veers:** flip the sign of `scale` or lower one `scale` value (e.g. `0.85f`) in `sides[]` in `nexus_motor.ino`.
4. **Garbled/no response in `screen`:** expected — the firmware only listens, it never transmits. `GPIO17` is unused.
