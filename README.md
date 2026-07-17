# TPMS-thingy 🏍️

Motorcycle tire pressure and temperature monitor, built on a
**Waveshare ESP32-S3-Touch-AMOLED-1.91** board and generic **Bluetooth Low Energy
TPMS sensors** (the screw-on valve cap kind, advertised as `TPMS1_xxxxxx`).

The board continuously scans the sensors' BLE frames — no pairing, no
connection — and permanently displays both wheels' pressure and temperature on
its AMOLED touch screen.

The look and feel borrows the **Airbus** cockpit display design language:
black background, thin frames, amber values, cyan units, green active states,
red alerts — all rendered in **[B612](https://github.com/polarsys/b612)**, the
font Airbus designed for its cockpit displays (B612 Mono for values:
fixed-width digits that don't jitter between refreshes, just like a real FMS).

## Interface

### Boot screen

<img src="docs/bootscreen.svg" width="536" alt="Boot screen: AIR PINGOUIN TPMS and self-test line">

Three seconds of regulatory self-test before you are cleared to ride. ✈️

### Main screen

<img src="docs/ecran-principal.svg" width="536" alt="Main screen: FRONT and REAR panels with amber pressure, cyan unit, temperature and battery">

- **Huge pressure readout** (76 px, readable while riding), temperature at 44 px,
  sensor battery level in the corner.
- **Airbus color coding**: **amber** = current value · **red** = pressure below
  threshold, leak alarm or sensor battery under 15% · **cyan** = units and
  secondary info · grey = sensor silent for more than 3 minutes.
- The bottom line only shows up when it has something to say: `LEAK ALERT`,
  `4 MIN AGO` (aging data), `WAITING FOR SENSOR` or `TAP TO ASSIGN`.
- **Tap anywhere on the screen** to open the sensor selection screen.

### Alert screen (master warning)

<img src="docs/ecran-alerte.svg" width="546" alt="Alert screen: both phases of the red/black flashing with LOW TIRE PRESSURE and the value">

Pressure below threshold or leak alarm → **the whole screen flashes red for
5 seconds** (both phases above), then automatically returns to the previous
screen; tapping the screen acknowledges the alert immediately, master-warning
style. Afterwards, **the offending value keeps blinking** until pressure
recovers. The alert only re-arms once pressure has climbed back above the
threshold (+ 0.15 bar margin).

### Sensor selection screen

<img src="docs/ecran-selection.svg" width="536" alt="Selection screen: list of detected sensors with FRONT and REAR buttons">

Every TPMS sensor detected nearby shows up with live values and signal
strength (closest sensor = strongest RSSI, handy to tell which is which).
Tap **FRONT** or **REAR** to assign a sensor to a wheel (frame and text turn
green); tap again to unassign. Assignments are stored in flash (NVS) and
survive reboots.

### Rain lock

The board's built-in accelerometer (QMI8658) detects riding vibrations.
**While moving, tapping the main screen no longer opens the settings** — so
rain drops hitting the touch screen can't cause a wrong manipulation. A brief
`SETTINGS LOCKED WHILE MOVING` message is shown instead, and if the selection
screen was open when motion starts, the display automatically falls back to
the main screen. Acknowledging a pressure alert stays possible (it is
harmless).

Two behaviors, selected by `SETTINGS_LOCK_PERMANENT` in the sketch:

| Value | Behavior |
|---|---|
| `0` (default) | settings unlock again 15 s after the last vibration (stopped, engine off) |
| `1` | settings are only reachable between boot and the very first motion, then stay locked until the next power cycle — the safest option in the rain, a red light never gives the touch screen back |

If the accelerometer is missing or fails, the lock simply disables itself.

## Hardware

| Item | Details |
|---|---|
| Board | [Waveshare ESP32-S3-Touch-AMOLED-1.91](https://docs.waveshare.com/ESP32-S3-AMOLED-1.91) (536×240 display, FT3168 touch, QMI8658 IMU — all integrated, nothing to wire) |
| Sensors | 2 generic BLE valve-cap TPMS sensors (sold in packs of 2 or 4 for cars/bikes, BLE name `TPMSx_xxxxxx`) |
| Power | USB-C, or LiPo battery on the board connector |

## How it works

These sensors broadcast their measurements in their BLE advertising packets
(18-byte *manufacturer data*, manufacturer ID `0x0100`):

| Bytes | Content |
|---|---|
| 0–1 | `0x00 0x01` (manufacturer ID) |
| 2–7 | sensor address (mirrors the MAC) |
| 8–11 | pressure in Pa, little-endian `uint32` (÷ 100,000 = bar) |
| 12–15 | temperature in centi-°C, little-endian `int32` |
| 16 | battery in % |
| 17 | alarm flag (fast pressure loss) |

A plain BLE scan is therefore enough, and several receivers can listen to the
same sensors simultaneously. When parked for a while, the sensors stop
transmitting to save their battery and wake up as soon as pressure changes
(riding) — the display then shows the age of the last received measurement.

## Installation

1. **Arduino IDE** with the **Espressif esp32 core** (tested with 3.2.0).
2. **lvgl 8.4.x** library (by kisvegabor), then copy the `lv_conf.h` shipped in
   `ESP32_S3_TPMS/` to the **root** of `Arduino/libraries/` (next to the `lvgl/`
   folder, not inside it). The BLE stack ships with the core, nothing else to
   install.
3. Board settings (Tools menu):

   | Setting | Value |
   |---|---|
   | Board | ESP32S3 Dev Module |
   | PSRAM | OPI PSRAM |
   | Flash Size | 16MB |
   | **Partition Scheme** | **Huge APP (3MB No OTA/1MB SPIFFS)** ← required, the BLE stack does not fit the default scheme |

4. Open `ESP32_S3_TPMS/ESP32_S3_TPMS.ino` and upload.

Command line equivalent:

```sh
arduino-cli compile --fqbn "esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,PartitionScheme=huge_app" ESP32_S3_TPMS
```

### First-time sensor assignment

On first boot, tap the screen to open the sensor list. If the sensors are
asleep (bike parked), unscrew/screw them back or change the tire pressure to
wake them up, then tap **FRONT** / **REAR** on the right row. Note: with the
rain lock, do this before riding off (and with `SETTINGS_LOCK_PERMANENT` set
to `1`, it is only possible right after power-on).

## Settings

At the top of `ESP32_S3_TPMS.ino`:

| Constant | Default | Purpose |
|---|---|---|
| `PRESSURE_LOW_FRONT_BAR` | 2.0 | front pressure threshold: below it, red display + full-screen alert |
| `PRESSURE_LOW_REAR_BAR` | 2.2 | same for the rear wheel |
| `DATA_STALE_MS` | 3 min | beyond this, values turn grey (sensor asleep?) |
| `SETTINGS_LOCK_PERMANENT` | 0 | rain lock behavior (see above) |
| `MOTION_UNLOCK_AFTER_MS` | 15 s | how long after the last vibration settings unlock again |
| `MOTION_THRESHOLD_LSB` | 900 | motion detection sensitivity |

Adjust the thresholds to your motorcycle's recommended pressures.

## Repository layout

```
ESP32_S3_TPMS/
├── ESP32_S3_TPMS.ino     — the program (BLE scan, UI, persistence, rain lock)
├── esp_lcd_sh8601.c/.h   — AMOLED display driver (QSPI)
├── lv_conf.h             — LVGL config, to copy into Arduino/libraries/
├── font_pressure_76.c    — B612 Mono 76 px (pressure digits)
├── font_value_44.c       — B612 Mono 44 px (temperature, boot screen)
├── font_text_28/20/16.c  — B612 (units, labels, lists)
└── gen_lvgl_font.py      — generator for these fonts (Python + Pillow)
ESP32_S3_AMOLED_DHT22/    — old project this one was bootstrapped from (display driver), kept for reference
docs/                     — UI mockups used above
```

All UI fonts are generated from Airbus's [B612](https://github.com/polarsys/b612)
with `gen_lvgl_font.py` (useful to change sizes: adjust the calls at the end of
the script, then run `python3 gen_lvgl_font.py B612-Regular.ttf B612Mono-Regular.ttf .`
— requires Pillow).
