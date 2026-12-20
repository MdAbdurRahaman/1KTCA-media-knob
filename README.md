# 1KTCA — Media Knob

A slim, battery-powered Bluetooth media knob built on an **ESP32-C3 Super Mini** and an **HW-040 (KY-040) rotary encoder**. Turn it for volume, click it for play/pause, and switch between up to **three paired devices** (PC, phone, tablet) with a long press. A browser-based **control deck** lets you watch the knob live and remap every gesture over USB.

![Wiring](docs/wiring.svg)

## Features

- Bluetooth LE media controller (shows up as a standard HID device, no driver needed)
- 3 device slots — each slot appears as its own device: `Media Knob 1/2/3`
- Gestures: turn, click, double click, triple click, hold + turn, long press
- Every gesture is remappable (volume, mute, play/pause, next, previous, stop, fast forward, rewind)
- Deep sleep after inactivity, wakes on a knob press
- Web control deck over USB (Web Serial) — live view, settings, slot switching
- 3D-printable enclosure, modelled in Fusion

## Repository layout

```
firmware/MediaKnob/MediaKnob.ino   Arduino firmware (ESP32-C3)
web/index.html                     Control deck (single file, Chrome / Edge)
hardware/fusion/RotaryMediaKnob.py Fusion script that builds the enclosure
hardware/BOM.md                    Parts list
docs/wiring.svg                    Wiring diagram
```

## Hardware

| Part | Notes |
|---|---|
| ESP32-C3 Super Mini | MCU with BLE |
| HW-040 / KY-040 rotary encoder | header pins removed, wires soldered direct |
| 3.7 V LiPo, 220 mAh (~35 × 12 × 4 mm) | |
| TP4056 Type-C charger with protection (DW01) | |

### Wiring

| From | To |
|---|---|
| Battery + / − | TP4056 B+ / B− |
| TP4056 OUT+ | ESP32 5V |
| TP4056 OUT− | ESP32 GND |
| Encoder CLK | GPIO3 |
| Encoder DT | GPIO4 |
| Encoder SW | GPIO5 |
| Encoder + | 3V3 |
| Encoder GND | GND |

> Use TP4056 **OUT−** as ground (not B−) so the battery protection stays active.
> When the knob is plugged in by USB, disconnect one battery lead unless your Super Mini has a diode between USB 5V and the 5V pin.

## Firmware

1. Install **Arduino IDE** and the **esp32 by Espressif** board package, **version 4.x** (the firmware uses the new `BLE.h` API).
2. Open `firmware/MediaKnob/MediaKnob.ino`.
3. Tools → Board: **ESP32C3 Dev Module**, Tools → **USB CDC On Boot: Enabled**, select the COM port.
4. Upload.

> Board package 3.x uses the old `BLEDevice.h` API and will not compile this sketch.

## Using the knob

| Gesture | Default action |
|---|---|
| Turn | Volume up / down |
| Click | Play / pause |
| Double click | Next track |
| Triple click | Previous track |
| Hold + turn | Next / previous track |
| Hold 1 s, release | Switch to next device slot (LED blinks 1/2/3) |
| Hold 6 s, release | Forget all pairings |
| Press (while asleep) | Wake up |

**Pairing:** wake the knob, then on the host open Bluetooth settings → Add device → **Media Knob 1**. Long-press to move to slot 2 and pair the next device as **Media Knob 2**, and so on.

## Control deck

1. Plug the knob in by USB.
2. Open `web/index.html` in **Chrome or Edge** (Firefox/Safari don't support Web Serial).
3. Click **Connect USB** and pick the knob's port.
4. Change settings — they apply live. Click **Save to knob** to keep them.

Use the **Demo** button to try the deck without hardware. The deck also works when hosted on GitHub Pages (Settings → Pages → deploy from `/web`).

### USB serial protocol

115200 baud, one command per line. The knob replies with one JSON object per line.

| Command | Effect |
|---|---|
| `GET` | Send config + status |
| `SET <key> <value>` | Change a setting (live) |
| `SAVE` | Store settings in flash |
| `SLOT <0-2>` | Switch device slot |
| `TEST <action>` | Send an action to the host |
| `BLINK` | Blink the LED |
| `DEFAULTS` | Restore defaults |
| `FORGET` | Delete all pairings |
| `REBOOT` | Restart |

Keys: `turn_cw`, `turn_ccw`, `click1`, `click2`, `click3`, `hold_cw`, `hold_ccw` (value = action name), `reverse`, `steps`, `repeat`, `gap`, `long`, `sleep_conn`, `sleep_idle`, `led`, `name`.

## Enclosure

`hardware/fusion/RotaryMediaKnob.py` rebuilds the full parametric model in Fusion (top cover, base plate, knob, button cap, reference electronics and a wiring sketch). Run it from Fusion's **Utilities → Scripts and Add-Ins**, or from the Text Commands window:

```python
import runpy; runpy.run_path(r'PATH\TO\RotaryMediaKnob.py')['run'](None)
```

Note: the script still includes the optional power switch slot, device button and LED holes from the first design. The current build uses only the encoder, so those openings can be removed or left unused.

## License

MIT — see [LICENSE](LICENSE).
