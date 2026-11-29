"""Example: DCC Multi-Aspect Signal Decoder (MicroPython RP2350).

Deploy with `mpremote`:
  mpremote cp dcc_protocol.py dcc_pio.py dcc_decoder.py : + cp examples/signal_decoder.py :main.py + reset
(Or use `build/*.mpy` from `./scripts/build_mpy.sh` instead of the `.py` modules.)

Hardware:
  - DCC Front End signal -> GP0 (and 3V3 / GND)
  - Signal head LEDs (common-cathode, with series resistors):
      Red    -> GP2
      Yellow -> GP3
      Green  -> GP4
"""

import time
import machine
from dcc_decoder import DCCDecoder
from dcc_protocol import PACKET_ACCESSORY_EXTENDED

# Linear NMRA accessory address for this signal head.
# Pass `accessory_offset=4` (or `-4`) to DCCDecoder if your command station differs by 4.
SIGNAL_ADDRESS = 100

# Incandescent-style fade speed (PWM duty step per 15 ms tick; 65535 = instant)
FADE_STEP = 6000
FLASH_PERIOD_MS = 500

led_r = machine.PWM(machine.Pin(2), freq=1000, duty_u16=0)
led_y = machine.PWM(machine.Pin(3), freq=1000, duty_u16=0)
led_g = machine.PWM(machine.Pin(4), freq=1000, duty_u16=0)

# Aspect map: aspect_id -> (r_on, y_on, g_on, flash_yellow)
ASPECTS = {
    0: (True, False, False, False),   # Stop (Red)
    1: (False, True, False, False),   # Approach (Yellow)
    2: (False, False, True, False),   # Clear (Green)
    3: (False, True, False, True),    # Advance Approach (Flashing Yellow)
    31: (False, False, False, False), # Dark (All Off)
}

current_aspect = 0
cur_duty = [0, 0, 0]
target_duty = [0, 0, 0]
flash_on = True
last_flash_ms = time.ticks_ms()
last_fade_ms = last_flash_ms


def set_targets(r_on, y_on, g_on):
    target_duty[0] = 65535 if r_on else 0
    target_duty[1] = 65535 if y_on else 0
    target_duty[2] = 65535 if g_on else 0


def on_accessory(pkt):
    """Update signal aspect when an extended accessory packet arrives."""
    global current_aspect, flash_on, last_flash_ms
    if pkt.kind != PACKET_ACCESSORY_EXTENDED:
        return

    current_aspect = pkt.aspect
    r_on, y_on, g_on, _ = ASPECTS.get(current_aspect, ASPECTS[0])
    flash_on = True
    last_flash_ms = time.ticks_ms()
    set_targets(r_on, y_on, g_on)
    print("Signal %d -> aspect %d" % (pkt.address, current_aspect))


def update_leds():
    """Non-blocking flasher and smooth incandescent-bulb PWM fade."""
    global flash_on, last_flash_ms, last_fade_ms
    now_ms = time.ticks_ms()

    r_on, y_on, g_on, is_flashing = ASPECTS.get(current_aspect, ASPECTS[0])
    if is_flashing and time.ticks_diff(now_ms, last_flash_ms) >= FLASH_PERIOD_MS:
        last_flash_ms = now_ms
        flash_on = not flash_on
        set_targets(r_on, y_on and flash_on, g_on)

    if time.ticks_diff(now_ms, last_fade_ms) >= 15:
        last_fade_ms = now_ms
        for i, pwm in enumerate((led_r, led_y, led_g)):
            cur = cur_duty[i]
            tgt = target_duty[i]
            if cur < tgt:
                cur = min(tgt, cur + FADE_STEP)
            elif cur > tgt:
                cur = max(tgt, cur - FADE_STEP)
            if cur != cur_duty[i]:
                cur_duty[i] = cur
                pwm.duty_u16(cur)


decoder = DCCDecoder(
    pin=0,
    accessory_address=SIGNAL_ADDRESS,
    only_changes=True,
    signal_timeout=None,
)
decoder.on_accessory = on_accessory

# Start at Stop (Red)
set_targets(True, False, False)
print("DCC Signal Decoder ready (addr=%d on GP2/GP3/GP4)..." % SIGNAL_ADDRESS)

try:
    while True:
        decoder.poll()
        update_leds()
finally:
    for pwm in (led_r, led_y, led_g):
        pwm.duty_u16(0)
        pwm.deinit()
    decoder.deinit()
