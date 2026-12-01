# pyDCC — MicroPython DCC Decoder for RP2350

Turn a **Pimoroni Tiny 2350**, **Raspberry Pi Pico 2 / Pico 2 W**, or any RP2350 board running **MicroPython** into an NMRA DCC decoder or track-packet monitor — **no external libraries needed**.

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
| Logic Power | RP2350 `3V3` | Front End `VCC` (power the logic side at **3.3V** for RP2350 safety — on Pico 2 / Pico 2 W this is **Pin 36**, right next to Pin 37 `3V3_EN`) |
| Logic Ground | RP2350 `GND` | Front End `GND` |

- **`pull_up=True`** is enabled by default on `GP0`, which works out of the box with open-collector optocoupler outputs like the 6N137.
- **Signal polarity doesn't matter:** Because DCC bits are symmetric (50% duty cycle), `pyDCC` decodes the signal properly whether your front-end board inverts the signal or not.

---

## Prerequisites (Host Computer)

You'll need **Python 3.9+** on your computer. Install the MicroPython command-line tools with `pip`:

```bash
python3 -m pip install --upgrade mpremote mpy-cross esptool
```

- **`mpremote`** — Copies files to the RP2350, opens the serial REPL, and resets the board.
- **`mpy-cross`** — Compiles `.py` modules into `.mpy` bytecode + `@micropython.viper` machine code for `scripts/build_mpy.sh` *(make sure your `mpy-cross` version matches the MicroPython version on your board, e.g., `v1.29.0`)*.
- **`esptool`** — Useful if you also flash ESP32 boards in your workflow *(not required for RP2350 UF2 flashing)*.

---

## Installing MicroPython on Pico 2 / Tiny 2350

1. Download the latest **MicroPython `.uf2`** firmware for your board:
   - **Raspberry Pi Pico 2**: [micropython.org/download/RPI_PICO2](https://micropython.org/download/RPI_PICO2/)
   - **Raspberry Pi Pico 2 W**: [micropython.org/download/RPI_PICO2_W](https://micropython.org/download/RPI_PICO2_W/)
   - **Pimoroni Tiny 2350**: [micropython.org/download/PIMORONI_TINY2350](https://micropython.org/download/PIMORONI_TINY2350/)
2. Hold the **`BOOTSEL`** button (or **`BOOT`** on the Tiny 2350) while plugging the USB cable into your computer. Release the button once the **`RP2350`** USB drive appears.
3. Drag and drop (or copy) the downloaded `.uf2` file onto the **`RP2350`** drive. The board will automatically reboot into MicroPython.
4. Verify your computer sees the board:
   ```bash
   mpremote devs
   ```

---

## Quick Start (5-Minute Setup)

1. Find your board's serial port with `mpremote devs` (for example `/dev/cu.usbmodem1101` on macOS, or `COMx` on Windows).
2. Copy the files to the board's flash and reset:
   ```bash
   mpremote cp dcc_protocol.py dcc_pio.py dcc_decoder.py main.py : + reset
   ```
   *(Recommended — ~73% smaller flash & lower boot RAM)*: Pre-compile `dcc_protocol.py`, `dcc_pio.py`, and `dcc_decoder.py` into `.mpy` bytecode + `@micropython.viper` ARM Thumb-2 machine code and deploy in one step:
   ```bash
   ./scripts/build_mpy.sh --deploy /dev/cu.usbmodem1101
   ```
3. Open the REPL to watch decoded packets:
   ```bash
   mpremote repl
   ```
4. Select **Loco 3** on your throttle or throw a turnout — `main.py` filters out repeated DCC refresh packets, prints only changes, and logs a `[stats]` health line (including free heap bytes) every **30 seconds**:

```text
RP2350 MicroPython NMRA DCC Decoder starting on GP0...
[LOCO] addr=3 dir=FWD speed=0
[LOCO] addr=3 dir=FWD speed=14
[FUNC] addr=3 F0=1
[ACCESSORY] addr=1 (board=1 port=0) output=1 active=True
[stats] bits=208350 valid=4356 bad_xor=0 bad_len=0 fifo_max=1/8 free=358976
```

### Onboard RGB LED Indicator (Tiny 2350)

When running `main.py` on a **Pimoroni Tiny 2350**, the active-low onboard RGB LED (`GP18`/`GP19`/`GP20`) is auto-detected and gives instant visual feedback for the monitored locomotive (on Pico 2 / Pico 2 W, `USE_RGB_LED` automatically disables it):

| LED Color | Meaning |
|---|---|
| **Green** | Forward — gamma-scaled PWM brightness (`1–28` or `1–126`) |
| **Red** | Reverse — gamma-scaled PWM brightness |
| **Blue** | Emergency Stop (`ESTOP`) |
| **Off** | Speed `0` / normal broadcast stop / DCC signal lost |

You can tune the LED curve at the top of `main.py`:
- `LED_GAMMA = 2.2` — perceptual gamma curve so low speed steps look dim and ramp smoothly.
- `LED_MAX_BRIGHTNESS = 0.6` — overall brightness cap (`0.0` to `1.0`).
- `LED_MIN_DUTY = 64` — minimum non-zero PWM duty so speed step `1` stays visibly lit.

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

try:
    while True:
        decoder.poll()
finally:
    decoder.deinit()
```

### Callbacks & `DCCPacket` Reference

| Callback | Fires For | Key `DCCPacket` Attributes |
|---|---|---|
| `on_speed(pkt)` | 28/128-step speed, broadcast stop | `address`, `is_long_address`, `speed`, `direction` (`True`=FWD), `estop` |
| `on_function(pkt)` | Function groups F0–F28 | `address`, `is_long_address`, `functions` (`dict` of `{fn: bool}`) |
| `on_accessory(pkt)` | Basic & extended accessories | `address` (1-based linear), `board_address`, `port` (0–3), `output` (0/1), `active`, `aspect` |
| `on_reset(pkt)` | Broadcast DCC reset | `address` (`0`) |
| `on_cv(pkt)` | Ops Mode (POM) CV access | `address`, `cv_op` (1=verify, 2=bit, 3=write), `cv_number` (1–1024), `cv_value` |
| `on_idle(pkt)` | NMRA idle packets (when `ignore_idle=False`) | `address` (`255`) |
| `on_signal_loss()` | Fires after `signal_timeout` with no valid DCC packets | *(no arguments)* |
| `on_packet(pkt)` | Every decoded packet (catch-all) | `kind`, `address`, `raw` |

### `DCCDecoder` Options

- `pin=0` — GPIO pin number (`0` for `GP0`) or `machine.Pin`.
- `pull_up=True` — enable internal pull-up on the DCC input pin.
- `address=None` — filter locomotive packets to one address (`None` = all locos; broadcast `0` and accessory packets always pass).
- `accessory_address=None` — filter accessory packets to one linear address (`None` = all accessories).
- `only_changes=False` — suppress repeated DCC refresh packets and emit only state changes.
- `signal_timeout=0.5` — seconds without valid DCC packets before `on_signal_loss()` fires (`None` to disable).
- `confirm_cv_writes=True` — require two identical consecutive Ops Mode CV write packets per NMRA S-9.2.1.
- `accessory_offset=0` — shift linear accessory addresses (e.g., `+4` or `-4`) to match your command station.
- `sm_id=0` — RP2350 PIO state machine index (`0..11`).

---

## Project Files

| File | Purpose |
|---|---|
| `main.py` | Ready-to-run MicroPython monitor with change-only printing, 30s stats (`free` heap), signal-loss detection, and auto-detected Tiny 2350 RGB LED |
| `dcc_decoder.py` | High-level `DCCDecoder` class with address filtering, zero-alloc raw deduplication, signal-loss timeout, and callbacks |
| `dcc_pio.py` | RP2350 `@rp2.asm_pio` bit-sampler with `JOIN_RX` (8-word hardware RX FIFO) and 30-bit small-int words (`push_thresh=30`) |
| `dcc_protocol.py` | `@micropython.viper` NMRA S-9.2 bit framer (`DCCBitFramer`) and zero-slice S-9.2.1 packet decoder (`decode_packet`) |
| `scripts/build_mpy.sh` | Compiles `dcc_protocol.py`, `dcc_pio.py`, and `dcc_decoder.py` with `mpy-cross` (`-march=armv7emsp -O2`) and optionally deploys via `mpremote` |
| `examples/turnout_servo.py` | Hobby servo turnout controller driven by `on_accessory` |
| `examples/loco_motor_lights.py` | H-bridge motor + directional F0 headlight decoder with `on_signal_loss` safe-stop |
| `examples/signal_decoder.py` | Multi-aspect signal head LED controller driven by extended accessory aspect packets |
| `tests/test_dcc.py` | Host-side unit tests and cycle-accurate PIO waveform simulator |

---

## Troubleshooting

| Symptom | What to Check |
|---|---|
| `mpremote: failed to access ... (it may be in use)` | Close Thonny, `screen`, or any other serial monitor before running `mpremote` or `scripts/build_mpy.sh --deploy`. |
| `OSError: Device not configured` when wiring Front End | Unplug USB before wiring; on Pico 2 / Pico 2 W ensure Front End `VCC` is on **Pin 36 (`3V3`)**, not Pin 37 (`3V3_EN`). |
| `[stats]` shows `bits=0` | Verify track power is on, Front End `VCC` is on `3V3`, `GND` is shared, and Front End `OUT` goes to `GP0`. |
| High `bad_xor` or `bad_len` counts | Check for loose jumper wires, noisy track/dirty wheels, or an optocoupler pull-up issue. |
| No `[LOCO]` output when turning throttle | Confirm `LOCO_ADDRESS` in `main.py` matches your throttle address (or set `LOCO_ADDRESS = None` to see all locos). |

---

## How It Works Under the Hood

DCC timing pulses are fast (~58 µs for a `'1'` bit, ~100 µs for a `'0'` bit). `pyDCC` uses an RP2350 **PIO** state machine (`dcc_pio.py`) at 1 MHz to sample `GP0` 77 µs after every rising edge and auto-push 30-bit words into an 8-word joined hardware RX FIFO (`JOIN_RX`). Each 30-bit word fits inside MicroPython's 31-bit small integer range (zero bigint allocations), and `@micropython.viper` (`dcc_protocol.py`) runs the bit-framing state machine in ARM registers with zero-allocation refresh deduplication (`dcc_decoder.py`).

## Running Host Tests

```bash
python3 -m unittest discover -s tests -v
```
