# pyDCC TODO / Roadmap

## Configuration Variables (CVs)
- [ ] **Persistent `CVStore` on flash** — Save/load CVs (e.g., `cvs.json` on MicroPython flash) with defaults for `CV1` (short address), `CV17`/`CV18` (extended address), `CV29` (configuration), and `CV7`/`CV8` (version / manufacturer ID).
- [ ] **Factory reset (`CV8 = 8`)** — Reset all CVs back to defaults when `CV8` is written to `8`.
- [ ] **Live address updates** — Automatically update `decoder.address` (and `CV29` bit 5 short/long mode) when `CV1`, `CV17`, `CV18`, or `CV29` is modified.
- [ ] **Accessory Ops Mode (POM) CV writes** — Decode NMRA S-9.2.1 accessory CV packets (`10AAAAAA 1AAACDDR 1110CCAA ...`).
- [ ] **Service Mode (programming track)** — Decode Service Mode direct/paged/register packets and drive a 60 mA / 6 ms ACK pulse output pin.

## Protocol & Features
- [ ] **Consist control helpers** — High-level handling for `CV19` consist address and `PACKET_CONSIST` packets.
- [ ] **RailCom cutout awareness** — Optional handling/ignoring of RailCom cutout windows if enabled on the command station.

## Examples
- [x] **Signal decoder** — Multi-aspect signal head LED controller driven by extended accessory aspect packets (`PACKET_ACCESSORY_EXTENDED`) and/or basic accessory addresses (`examples/signal_decoder.py`).
- [ ] **Pico 2 W Wi-Fi monitor** — Stream decoded DCC packets or a live throttle/turnout dashboard over Wi-Fi.
