# pyDCC — CircuitPython DCC Decoder for Raspberry Pi Pico 2 (RP2350)

Turn a Raspberry Pi Pico 2 (RP2350) running CircuitPython into an NMRA DCC decoder or track-packet monitor — **no extra CircuitPython libraries needed**.

Whether you are building custom layout animations, turnout/signal controllers, lighting effects, or just want to watch what your command station is sending to the rails, `pyDCC` gives you clean, easy-to-use Python callbacks for DCC packets.

## What DCC Commands It Decodes

- **Locomotives (2-digit short 1–127 & 4-digit extended 128–10239)**
  - 28-step and 128-step speed & direction (`FWD` / `REV`)
  - Emergency Stop (`ESTOP`) and Broadcast Stop / Reset
  - Functions **F0–F28** (headlights, bell, horn, sound/lighting functions)
- **Accessories & Signals**
  - Basic Accessory packets (turnouts, relays, layout accessories — both 1-based linear address and board/port)
  - Extended Accessory packets (multi-aspect signal heads)
- **Programming on the Main (POM / Ops Mode)**
  - CV write, verify, and bit manipulation packets

---

## Connecting to Your DCC Track

> **Important Safety Note:** Never connect DCC track rails (±12V to ±22V) directly to the RP2350! The Pico 2 GPIO pins are **3.3V only** and will be damaged by raw track voltage.

### Recommended Interface: Geoff Bunza DCC Front End Board

The **Geoff Bunza DCC Front End board** (the 6N137 optocoupler circuit popularized in his Model Railroad Hobbyist / SMA decoder articles) is a great, proven interface between DCC track power and a microcontroller. It optically isolates the track from your Pico 2 and converts the bipolar track signal into a clean logic-level pulse stream.

#### Wiring

| Connection | From | To (Pico 2 / RP2350) |
|---|---|---|
| DCC Track Input | Track Rail A & Rail B | DCC Front End input terminals (polarity doesn't matter) |
| Logic Power | Pico 2 `3V3` | Front End `VCC` (power the logic side at **3.3V** for RP2350 safety) |
| Logic Ground | Pico 2 `GND` | Front End `GND` |
| DCC Signal | Front End `OUT` | Pico 2 **`GP0`** |

- **`pull_up=True`** is enabled by default on `GP0`, which works out of the box with open-collector optocoupler outputs like the 6N137.
- **Signal polarity doesn't matter:** Because DCC bits are symmetric (50% duty cycle), `pyDCC` decodes the signal properly whether your front-end board inverts the signal or not.

---

## Quick Start (5-Minute Setup)

1. Connect your Pico 2 (with CircuitPython installed) to your computer so the **`CIRCUITPY`** drive appears.
2. Copy these four files to the root of **`CIRCUITPY`**:
   - `dcc_protocol.py`
   - `dcc_pio.py`
   - `dcc_decoder.py`
   - `code.py`
3. Open a serial terminal (e.g., Mu, Thonny, PuTTY, or `screen`) to the Pico 2's USB serial port.
4. Select **Loco 3** on your throttle or throw a turnout — `code.py` filters out repeated DCC refresh packets and prints only changes:

```text
RP2350 CircuitPython NMRA DCC Decoder starting on GP0...
[LOCO] addr=3 dir=FWD speed=0
[LOCO] addr=3 dir=FWD speed=14
[FUNC] addr=3 F0=1
[ACCESSORY] addr=1 (board=1 port=0) output=1 active=True
[stats] bits=41280 valid=512 bad_xor=0 bad_len=0
```

---

## Customizing for Your Layout

### Filtering Addresses

In `code.py`, `LOCO_ADDRESS` is set to `3` by default:
- Set `LOCO_ADDRESS = 3` (or your loco's 4-digit address like `4500`) to watch only that locomotive.
- Set `LOCO_ADDRESS = None` to watch **all** locomotives on the layout.
- **All accessory packets always pass through** by default so you can see turnout/signal commands alongside your locomotive (or pass `accessory_address=...` to `DCCDecoder` if you want to filter accessories too).

### Writing Your Own Decoder Actions

Use `DCCDecoder` callbacks to trigger servos, LEDs, relays, or animations in your own `code.py`:

```python
import board
from dcc_decoder import DCCDecoder

decoder = DCCDecoder(pin=board.GP0, address=3)

def on_speed(pkt):
    print("Loco", pkt.address, "FWD" if pkt.direction else "REV", pkt.speed)

def on_function(pkt):
    if 0 in pkt.functions:
        print("Headlight (F0):", "ON" if pkt.functions[0] else "OFF")

def on_accessory(pkt):
    print("Turnout", pkt.address, "output", pkt.output, "active", pkt.active)

decoder.on_speed = on_speed
decoder.on_function = on_function
decoder.on_accessory = on_accessory

while True:
    decoder.poll()
```

Additional callbacks available: `on_reset`, `on_cv`, `on_idle`, and `on_packet` (catch-all).

---

## How It Works Under the Hood

DCC timing pulses are fast (~58 µs for a `'1'` bit, ~100 µs for a `'0'` bit). Instead of trying to time every pulse in Python, `pyDCC` uses one of the RP2350's **PIO (Programmable I/O)** hardware state machines (`dcc_pio.py`) running at 1 MHz to sample `GP0` 77 µs after every rising edge and pack bits into a hardware FIFO. Your Python code simply polls that FIFO and decodes validated packets — so no bits are dropped even during CircuitPython garbage collection pauses.

## Running Host Tests

You can run the full protocol and PIO waveform simulation test suite on your computer (without a Pico attached):

```bash
python3 -m unittest discover -s tests -v
```
