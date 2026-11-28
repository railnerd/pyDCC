# pyDCC — CircuitPython DCC Decoder for RP2350

Turn a **Pimoroni Tiny 2350**, **Raspberry Pi Pico 2**, or any RP2350 board running CircuitPython into an NMRA DCC decoder or track-packet monitor — **no extra CircuitPython libraries needed**.

Whether you are building custom layout animations, turnout/signal controllers, lighting effects, or just want to watch what your command station is sending to the rails, `pyDCC` gives you clean, easy-to-use Python callbacks for DCC packets.

## What DCC Commands It Decodes

- **Locomotives (2-digit short `1–127` & 4-digit extended `128–10239`)**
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

1. Connect your RP2350 board (with CircuitPython installed) to your computer so the **`CIRCUITPY`** drive appears.
2. Copy these four files to the root of **`CIRCUITPY`**:
   - `dcc_protocol.py`
   - `dcc_pio.py`
   - `dcc_decoder.py`
   - `code.py`
3. Open a serial terminal (e.g., Mu, Thonny, PuTTY, or `screen`) to the board's USB serial port.
4. Select **Loco 3** on your throttle or throw a turnout — `code.py` filters out repeated DCC refresh packets, prints only changes, and logs a `[stats]` health line every **30 seconds**:

```text
RP2350 CircuitPython NMRA DCC Decoder starting on GP0...
[LOCO] addr=3 dir=FWD speed=0
[LOCO] addr=3 dir=FWD speed=14
[FUNC] addr=3 F0=1
[ACCESSORY] addr=1 (board=1 port=0) output=1 active=True
[stats] bits=123840 valid=1536 bad_xor=0 bad_len=0
```

### Onboard RGB LED Indicator (Tiny 2350)

When running `code.py` on a **Pimoroni Tiny 2350**, the active-low onboard RGB LED (`board.LED_R`/`G`/`B`) is auto-detected and gives instant visual feedback for the monitored locomotive (on a standard Pico 2, the LED is automatically skipped):

| LED Color | Meaning |
|---|---|
| **Green** | Forward — PWM brightness scales smoothly with speed (`1–28` or `1–126`) |
| **Red** | Reverse — PWM brightness scales smoothly with speed |
| **Blue** | Emergency Stop (`ESTOP`) |
| **Off** | Speed `0` / normal broadcast stop |

You can tune the LED curve at the top of `code.py`:
- `LED_GAMMA = 2.2` — perceptual gamma curve so low speed steps look dim and ramp smoothly.
- `LED_MAX_BRIGHTNESS = 0.6` — overall brightness cap (`0.0` to `1.0`) so full throttle is comfortable to look at.
- `LED_MIN_DUTY = 64` — minimum non-zero PWM duty so speed step `1` stays visibly lit.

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

### Callbacks & `DCCPacket` Reference

| Callback | Fires For | Key `DCCPacket` Attributes |
|---|---|---|
| `on_speed(pkt)` | 28/128-step speed, broadcast stop | `address`, `is_long_address`, `speed`, `direction` (`True`=FWD), `estop` |
| `on_function(pkt)` | Function groups F0–F28 | `address`, `is_long_address`, `functions` (`dict` of `{fn: bool}`) |
| `on_accessory(pkt)` | Basic & extended accessories | `address` (1-based linear), `board_address`, `port` (0–3), `output` (0/1), `active`, `aspect` |
| `on_reset(pkt)` | Broadcast DCC reset | `address` (`0`) |
| `on_cv(pkt)` | Ops Mode (POM) CV access (writes require 2 identical consecutive packets by default) | `address`, `cv_op` (1=verify, 2=bit, 3=write), `cv_number` (1–1024), `cv_value` |
| `on_idle(pkt)` | NMRA idle packets (when `ignore_idle=False`) | `address` (`255`) |
| `on_signal_loss()` | Fires after `signal_timeout` (default `0.5s`) with no valid DCC packets | *(no arguments)* |
| `on_packet(pkt)` | Every decoded packet (catch-all) | `kind`, `address`, `raw` |

### Decoder Options (`DCCDecoder(...)`)

- `only_changes=True` — suppress repeated DCC refresh packets (great for serial monitors, servos, and LEDs).
- `signal_timeout=0.5` — seconds without valid DCC packets before `on_signal_loss` fires (`None` to disable).
- `confirm_cv_writes=True` — require two identical consecutive Ops Mode CV write packets per NMRA S-9.2.1.
- `accessory_offset=0` — shift linear accessory addresses (e.g., `+4` or `-4`) to match your command station.
- `use_dma=True` — use double-buffered PIO DMA (`background_read`) to prevent dropped bits during longer main-loop work.

---

## Project Files

| File | Purpose |
|---|---|
| `code.py` | Ready-to-run CircuitPython monitor with change-only printing, 30s stats, signal-loss detection, and auto-detected Tiny 2350 RGB LED |
| `dcc_decoder.py` | High-level `DCCDecoder` class with address filtering, change detection, signal-loss timeout, and callbacks |
| `dcc_pio.py` | Pre-assembled RP2350 PIO bit-sampler (`DCC_PIO_PROGRAM`) and DMA-backed `DCCPIOReceiver` |
| `dcc_protocol.py` | Pure-Python zero-allocation NMRA S-9.2 bit framer (`DCCBitFramer`) and S-9.2.1 packet decoder (`decode_packet`) |
| `examples/turnout_servo.py` | Hobby servo turnout controller driven by `on_accessory` |
| `examples/loco_motor_lights.py` | H-bridge motor + directional F0 headlight decoder with `on_signal_loss` safe-stop |
| `tests/test_dcc.py` | Host-side unit tests and cycle-accurate PIO waveform simulator |

---

## Troubleshooting

| Symptom | What to Check |
|---|---|
| `[stats]` shows `bits=0` | Verify track power is on, Front End `VCC` is connected to `3V3`, `GND` is shared, and Front End `OUT` goes to `GP0`. |
| High `bad_xor` or `bad_len` counts | Check for loose jumper wires, noisy track/dirty wheels, or an optocoupler pull-up issue. |
| No `[LOCO]` output when turning throttle | Confirm `LOCO_ADDRESS` in `code.py` matches your throttle address (or set `LOCO_ADDRESS = None` to see all locos). |
| LED stays off on Pico 2 | The onboard RGB LED code targets the Pimoroni Tiny 2350 (`GP18`/`GP19`/`GP20`). On a standard Pico 2, connect external LEDs or remove the LED lines. |

---

## How It Works Under the Hood

DCC timing pulses are fast (~58 µs for a `'1'` bit, ~100 µs for a `'0'` bit). Instead of trying to time every pulse in Python, `pyDCC` uses one of the RP2350's **PIO (Programmable I/O)** hardware state machines (`dcc_pio.py`) running at 1 MHz to sample `GP0` 77 µs after every rising edge and pack bits into a hardware FIFO. Your Python code simply polls that FIFO and decodes validated packets — so no bits are dropped even during CircuitPython garbage collection pauses.

## Running Host Tests

You can run the full protocol and PIO waveform simulation test suite on your computer (without a microcontroller attached):

```bash
python3 -m unittest discover -s tests -v
```
