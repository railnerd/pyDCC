# pyDCC — MicroPython DCC Decoder for RP2350

Turn a **Pimoroni Tiny 2350**, **Raspberry Pi Pico 2**, or any RP2350 board running **MicroPython** into an NMRA DCC decoder or track-packet monitor — **no external libraries needed**.

## What DCC Commands It Decodes

- **Locomotives (2-digit short `1–127` & 4-digit extended `128–10239`)**
  - 28-step and 128-step speed & direction (`FWD` / `REV`)
  - Emergency Stop (`ESTOP`) and Broadcast Stop / Reset
  - Functions **F0–F28** (headlights, bell, horn, sound/lighting functions)
- **Accessories & Signals**
  - Basic Accessory packets (turnouts, relays, layout accessories — both 1-based linear address and board/port)
  - Extended Accessory packets (multi-aspect signal heads)
- **Programming on the Main (POM / Ops Mode)**
  - CV write, verify, and bit manipulation packets (with NMRA two-packet write confirmation)

---

## Connecting to Your DCC Track

> **Important Safety Note:** Never connect DCC track rails (±12V to ±22V) directly to the RP2350! RP2350 GPIO pins are **3.3V only** and will be damaged by raw track voltage.

### Recommended Interface: Geoff Bunza DCC Front End Board

The **Geoff Bunza DCC Front End board** (the 6N137 optocoupler circuit popularized in his Model Railroad Hobbyist / SMA decoder articles) is a proven, reliable interface between DCC track power and a microcontroller. It optically isolates the track from your RP2350 and converts the bipolar track signal into a clean logic-level pulse stream.

```text
  DCC Track                  Geoff Bunza                    RP2350 Board
  ---------                DCC Front End                 (Tiny 2350 / Pico 2)
                       +--------------------+
  Rail A  ------------>| Track In           |   Signal
  Rail B  ------------>| Track In       OUT |-------------->  GP0
                       |                    |   3.3V Power
                       |                VCC |<--------------  3V3
                       |                    |   Ground
                       |                GND |<--------------  GND
                       +--------------------+
```

#### Wiring Summary

| Connection | From | To (Tiny 2350 / Pico 2) |
|---|---|---|
| DCC Track Input | Track Rail A & Rail B | DCC Front End input terminals (polarity doesn't matter) |
| DCC Signal | Front End `OUT` | RP2350 **`GP0`** |
| Logic Power | RP2350 `3V3` | Front End `VCC` (power the logic side at **3.3V** for RP2350 safety) |
| Logic Ground | RP2350 `GND` | Front End `GND` |

- **`pull_up=True`** is enabled by default on `GP0`, which works out of the box with open-collector optocoupler outputs like the 6N137.
- **Signal polarity doesn't matter:** Because DCC bits are symmetric (50% duty cycle), `pyDCC` decodes the signal properly whether your front-end board inverts the signal or not.

---

## Quick Start (5-Minute Setup)

1. Flash MicroPython for RP2350 onto your Tiny 2350 or Pico 2.
2. Copy the four files to the board's flash using `mpremote`:
   ```bash
   mpremote cp dcc_protocol.py dcc_pio.py dcc_decoder.py main.py : && mpremote reset
   ```
   *(Optional — smaller flash & lower boot RAM)*: Compile `dcc_protocol.py`, `dcc_pio.py`, and `dcc_decoder.py` into `.mpy` bytecode + native/viper machine code with `mpy-cross` and deploy in one step:
   ```bash
   ./scripts/build_mpy.sh --deploy /dev/cu.usbmodem1101
   ```
3. Open the REPL to watch decoded packets:
   ```bash
   mpremote repl
   ```
4. Select **Loco 3** on your throttle or throw a turnout — `main.py` filters out repeated DCC refresh packets, prints only changes, and logs a `[stats]` health line every **30 seconds**:

```text
RP2350 MicroPython NMRA DCC Decoder starting on GP0...
[LOCO] addr=3 dir=FWD speed=0
[LOCO] addr=3 dir=FWD speed=14
[FUNC] addr=3 F0=1
[ACCESSORY] addr=1 (board=1 port=0) output=1 active=True
[stats] bits=123840 valid=1536 bad_xor=0 bad_len=0
```

### Onboard RGB LED Indicator (Tiny 2350)

When running `main.py` on a **Pimoroni Tiny 2350**, the active-low onboard RGB LED (`GP18`/`GP19`/`GP20`) is auto-detected and gives instant visual feedback for the monitored locomotive:

| LED Color | Meaning |
|---|---|
| **Green** | Forward — PWM brightness scales smoothly with speed (`1–28` or `1–126`) |
| **Red** | Reverse — PWM brightness scales smoothly with speed |
| **Blue** | Emergency Stop (`ESTOP`) |
| **Off** | Speed `0` / normal broadcast stop / DCC signal lost |

---

## Writing Your Own Decoder Actions

Use `DCCDecoder` callbacks to trigger servos, LEDs, relays, or animations in your own `main.py`:

```python
from dcc_decoder import DCCDecoder

decoder = DCCDecoder(pin=0, address=3, only_changes=True)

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

### Project Files

| File | Purpose |
|---|---|
| `main.py` | Ready-to-run MicroPython monitor with change-only printing, 30s stats, signal-loss detection, and auto-detected Tiny 2350 RGB LED |
| `dcc_decoder.py` | High-level `DCCDecoder` class with address filtering, change detection, signal-loss timeout, and callbacks |
| `dcc_pio.py` | RP2350 `@rp2.asm_pio` bit-sampler with `JOIN_RX` (8-word hardware RX FIFO) and `DCCPIOReceiver` |
| `dcc_protocol.py` | Pure-Python zero-allocation NMRA S-9.2 bit framer (`DCCBitFramer` with `@micropython.native`) and S-9.2.1 packet decoder (`decode_packet`) |
| `examples/turnout_servo.py` | Hobby servo turnout controller driven by `on_accessory` |
| `examples/loco_motor_lights.py` | H-bridge motor + directional F0 headlight decoder with `on_signal_loss` safe-stop |
| `tests/test_dcc.py` | Host-side unit tests and cycle-accurate PIO waveform simulator |

---

## Running Host Tests

```bash
python3 -m unittest discover -s tests -v
```
