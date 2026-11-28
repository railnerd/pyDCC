"""Example: DCC Turnout Servo Controller (MicroPython RP2350).

Deploy with `mpremote`:
  mpremote cp dcc_protocol.py dcc_pio.py dcc_decoder.py : + cp examples/turnout_servo.py :main.py + reset
(Or use `build/*.mpy` from `./scripts/build_mpy.sh` instead of the `.py` modules.)

Hardware:
  - DCC Front End signal -> GP0 (and 3V3 / GND)
  - Hobby servo signal   -> GP2 (power servo from external 5V + shared GND!)
"""

import machine
from dcc_decoder import DCCDecoder
from dcc_protocol import PACKET_ACCESSORY_BASIC

# Linear NMRA accessory address for this turnout (e.g., 1..2044).
# Pass `accessory_offset=4` (or `-4`) to DCCDecoder if your command station differs by 4.
TURNOUT_ADDRESS = 1

# Servo throw angles (in degrees, 0..180) — tune to match your turnout linkage
CLOSED_ANGLE = 75
THROWN_ANGLE = 105


def angle_to_duty(angle):
    """Convert 0..180 degrees to a 50 Hz (20 ms) servo PWM duty_u16 (0..65535)."""
    # Standard 50 Hz servo pulse: 0.5 ms (0 deg) to 2.5 ms (180 deg)
    pulse_us = 500 + (angle / 180.0) * 2000
    return int((pulse_us / 20000.0) * 65535)


servo = machine.PWM(machine.Pin(2), freq=50, duty_u16=angle_to_duty(CLOSED_ANGLE))

decoder = DCCDecoder(
    pin=0,
    accessory_address=TURNOUT_ADDRESS,
    only_changes=True,
    signal_timeout=None,
)


def on_accessory(pkt):
    """Move turnout servo on basic accessory activation."""
    if pkt.kind != PACKET_ACCESSORY_BASIC or not pkt.active:
        return
    angle = THROWN_ANGLE if pkt.output else CLOSED_ANGLE
    servo.duty_u16(angle_to_duty(angle))
    print("Turnout %d -> %s (angle=%d)" % (pkt.address, "THROWN" if pkt.output else "CLOSED", angle))


decoder.on_accessory = on_accessory
print("DCC Turnout Servo Controller ready (addr=%d on GP2)..." % TURNOUT_ADDRESS)

try:
    while True:
        decoder.poll()
finally:
    servo.deinit()
    decoder.deinit()
