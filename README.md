# pyDCC — CircuitPython RP2350 NMRA DCC Decoder

A zero-dependency CircuitPython NMRA DCC decoder for the Raspberry Pi Pico 2 (RP2350) using PIO (`rp2pio.StateMachine`) on `GP0`.

## Features

- **Hardware PIO bit capture** (`dcc_pio.py`): 5-instruction PIO state machine running at 1 MHz samples DCC bits at 77 µs after each rising edge, using hardware auto-push to a 32-bit RX FIFO with zero CPU bit-banging overhead.
- **NMRA S-9.2 bit framer** (`dcc_protocol.py`): Validates ≥10-bit preambles, byte separators, packet length (3–6 bytes), XOR checksums, and back-to-back packets sharing an end/preamble bit.
- **NMRA S-9.2.1 packet decoder** (`dcc_protocol.py`):
  - Idle, Broadcast Reset, Broadcast Stop / E-Stop
  - Short (1–127) and Extended 14-bit (128–10239) locomotive addresses
  - 28-step and 128-step speed/direction + emergency stop
  - Functions F0–F28 (Groups 1, 2, and Feature Expansion F13–F28)
  - Basic and Extended Accessory decoders (with 1-based linear addressing + board/port)
  - Operations Mode CV Access (verify / write / bit)
- **High-level decoder API** (`dcc_decoder.py`): Non-blocking `poll()`, optional address filtering, and event callbacks (`on_speed`, `on_function`, `on_accessory`, `on_reset`, `on_cv`, `on_packet`).

## Hardware Wiring (GP0)

> **Warning:** Never connect DCC track rails (±12V to ±22V AC) directly to the RP2350! Always use an optocoupler interface (e.g., 6N137 or PC817 with a current-limiting resistor and anti-parallel protection diode on the track side).

- Connect the optocoupler open-collector output to **`GP0`** and **`GND`**.
- `pull_up=True` (the default) enables the RP2350 internal pull-up resistor on `GP0`.
- Because DCC bits are symmetric (50% duty cycle), the PIO sampler works regardless of whether your optocoupler inverts the signal.

## Installation on CircuitPython (RP2350)

Copy these files to the root of your `CIRCUITPY` drive:

- `dcc_protocol.py`
- `dcc_pio.py`
- `dcc_decoder.py`
- `code.py`

No external `.mpy` libraries (not even `adafruit_pioasm`) are required.

## Usage Example

```python
import board
from dcc_decoder import DCCDecoder

decoder = DCCDecoder(pin=board.GP0, address=None)
decoder.on_speed = lambda pkt: print(
    "Loco", pkt.address, "FWD" if pkt.direction else "REV", pkt.speed
)
decoder.on_accessory = lambda pkt: print(
    "Accessory", pkt.address, "out=", pkt.output, "active=", pkt.active
)

while True:
    decoder.poll()
```

## Running Host Tests

```bash
python3 -m unittest discover -s tests -v
```
