"""Example: DCC Locomotive Motor & Directional Headlights (MicroPython RP2350).

Deploy with `mpremote`:
  mpremote cp dcc_protocol.py dcc_pio.py dcc_decoder.py : + cp examples/loco_motor_lights.py :main.py + reset
(Or use `build/*.mpy` from `./scripts/build_mpy.sh` instead of the `.py` modules.)

Hardware:
  - DCC Front End signal -> GP0
  - H-bridge motor IN1 / IN2 -> GP2 / GP3 (2-pin PWM)
  - Front / Rear headlight LEDs (with resistors) -> GP4 / GP5
"""

import machine
from dcc_decoder import DCCDecoder
from dcc_protocol import PACKET_SPEED_28, PACKET_STOP

LOCO_ADDRESS = 3

motor_fwd = machine.PWM(machine.Pin(2), freq=20000, duty_u16=0)
motor_rev = machine.PWM(machine.Pin(3), freq=20000, duty_u16=0)

headlight_fwd = machine.Pin(4, machine.Pin.OUT)
headlight_rev = machine.Pin(5, machine.Pin.OUT)

state = {"dir": True, "speed": 0, "f0": False}


def apply_outputs():
    """Update motor PWM and directional F0 headlights."""
    duty = state["speed"]
    if duty == 0:
        motor_fwd.duty_u16(0)
        motor_rev.duty_u16(0)
    elif state["dir"]:
        motor_rev.duty_u16(0)
        motor_fwd.duty_u16(duty)
    else:
        motor_fwd.duty_u16(0)
        motor_rev.duty_u16(duty)

    headlight_fwd.value(1 if (state["f0"] and state["dir"]) else 0)
    headlight_rev.value(1 if (state["f0"] and not state["dir"]) else 0)


def on_speed(pkt):
    if pkt.kind == PACKET_STOP or pkt.estop:
        state["speed"] = 0
        apply_outputs()
        return
    max_speed = 28 if pkt.kind == PACKET_SPEED_28 else 126
    state["dir"] = bool(pkt.direction)
    state["speed"] = int(((pkt.speed or 0) / max_speed) * 65535)
    apply_outputs()


def on_function(pkt):
    if 0 in pkt.functions:
        state["f0"] = pkt.functions[0]
        apply_outputs()


def on_signal_loss():
    """Safe-stop motor and turn off headlights if DCC track power drops."""
    state["speed"] = 0
    state["f0"] = False
    apply_outputs()


decoder = DCCDecoder(
    pin=0,
    address=LOCO_ADDRESS,
    only_changes=True,
    signal_timeout=0.5,
)
decoder.on_speed = on_speed
decoder.on_function = on_function
decoder.on_signal_loss = on_signal_loss

print("DCC Loco Motor & Lights ready (addr=%d)..." % LOCO_ADDRESS)

try:
    while True:
        decoder.poll()
finally:
    state["speed"] = 0
    state["f0"] = False
    apply_outputs()
    motor_fwd.deinit()
    motor_rev.deinit()
    decoder.deinit()
