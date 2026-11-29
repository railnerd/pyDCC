"""MicroPython RP2350 NMRA DCC Decoder Monitor (GP0) + Tiny 2350 RGB LED.

Expects an optocoupler-isolated DCC track signal connected to GP0 and GND.
With `pull_up=True`, the RP2350 internal pull-up supports open-collector
optocoupler outputs (such as 6N137 or PC817).

Onboard Pimoroni Tiny 2350 RGB LED (active-low on GP18/GP19/GP20):
  - Green: Forward (gamma-scaled PWM brightness proportional to speed)
  - Red:   Reverse (gamma-scaled PWM brightness proportional to speed)
  - Blue:  Emergency Stop (ESTOP)
  - Off:   Speed 0 / normal stop / DCC signal lost
"""

import gc
import sys
import time
import machine
from dcc_decoder import DCCDecoder
from dcc_protocol import (
    CV_OP_BIT,
    CV_OP_VERIFY,
    CV_OP_WRITE,
    PACKET_ACCESSORY_BASIC,
    PACKET_ACCESSORY_EXTENDED,
    PACKET_SPEED_28,
    PACKET_STOP,
)

# Set to a locomotive address (e.g., 3) to monitor a single loco, or None for all locos.
# Note: Accessory packets and broadcast packets (address 0: reset/stop) always pass through.
LOCO_ADDRESS = 3

# RGB LED brightness tuning:
# - LED_GAMMA: perceptual curve (~2.2) so low speeds look dim and ramp smoothly.
# - LED_MAX_BRIGHTNESS: overall scale factor (0.0..1.0) so full throttle isn't blinding.
# - LED_MIN_DUTY: minimum PWM duty for speed > 0 so step 1 is still visibly lit.
LED_GAMMA = 2.2
LED_MAX_BRIGHTNESS = 0.6
LED_MIN_DUTY = 64

# Auto-detect Pimoroni Tiny 2350 (set True/False manually if needed).
_machine_name = getattr(sys.implementation, "_machine", "").lower()
USE_RGB_LED = ("tiny 2350" in _machine_name) or ("tiny2350" in _machine_name)

if USE_RGB_LED:
    # Active-low common-anode RGB LED on GP18 (R), GP19 (G), GP20 (B): 65535 = OFF.
    _led_r = machine.PWM(machine.Pin(18), freq=5000, duty_u16=65535)
    _led_g = machine.PWM(machine.Pin(19), freq=5000, duty_u16=65535)
    _led_b = machine.PWM(machine.Pin(20), freq=5000, duty_u16=65535)
else:
    _led_r = None
    _led_g = None
    _led_b = None


def set_rgb_pwm(r_duty, g_duty, b_duty):
    """Set RGB LED brightness (0..65535 each) on the active-low Tiny 2350 LED."""
    if not USE_RGB_LED:
        return
    _led_r.duty_u16(65535 - max(0, min(65535, r_duty)))
    _led_g.duty_u16(65535 - max(0, min(65535, g_duty)))
    _led_b.duty_u16(65535 - max(0, min(65535, b_duty)))


def speed_to_duty(speed, max_speed):
    """Map speed (0..max_speed) to a gamma-corrected PWM duty (0..65535)."""
    if speed <= 0:
        return 0
    ratio = min(1.0, speed / max_speed)
    duty = int((ratio ** LED_GAMMA) * LED_MAX_BRIGHTNESS * 65535)
    return max(LED_MIN_DUTY, min(65535, duty))


def update_speed_led(pkt):
    """Update RGB LED color (Green=FWD, Red=REV, Blue=ESTOP) and PWM speed."""
    if pkt.kind == PACKET_STOP or pkt.estop:
        if pkt.estop:
            set_rgb_pwm(0, 0, int(32768 * LED_MAX_BRIGHTNESS))
        else:
            set_rgb_pwm(0, 0, 0)
        return

    max_speed = 28 if pkt.kind == PACKET_SPEED_28 else 126
    duty = speed_to_duty(pkt.speed or 0, max_speed)

    if pkt.direction:
        set_rgb_pwm(0, duty, 0)
    else:
        set_rgb_pwm(duty, 0, 0)


def handle_speed(pkt):
    """Handle locomotive speed/direction and broadcast stop packets."""
    update_speed_led(pkt)
    if pkt.kind == PACKET_STOP:
        print("[BROADCAST] %s" % ("ESTOP" if pkt.estop else "STOP"))
        return

    addr_str = "%d%s" % (pkt.address, "L" if pkt.is_long_address else "")
    dir_str = "FWD" if pkt.direction else "REV"
    spd_str = "ESTOP" if pkt.estop else str(pkt.speed)
    print("[LOCO] addr=%s dir=%s speed=%s" % (addr_str, dir_str, spd_str))


def handle_function(pkt):
    """Handle locomotive function group packets F0-F28."""
    changed = " ".join(
        "F%d=%d" % (fn, 1 if pkt.functions[fn] else 0)
        for fn in sorted(pkt.functions)
    )
    addr_str = "%d%s" % (pkt.address, "L" if pkt.is_long_address else "")
    print("[FUNC] addr=%s %s" % (addr_str, changed))


def handle_accessory(pkt):
    """Handle basic and extended accessory commands."""
    if pkt.kind == PACKET_ACCESSORY_BASIC:
        print(
            "[ACCESSORY] addr=%d (board=%d port=%d) output=%d active=%s"
            % (pkt.address, pkt.board_address, pkt.port, pkt.output, pkt.active)
        )
    elif pkt.kind == PACKET_ACCESSORY_EXTENDED:
        print(
            "[ACCESSORY EXT] addr=%d (board=%d port=%d) aspect=%d"
            % (pkt.address, pkt.board_address, pkt.port, pkt.aspect)
        )


def handle_cv(pkt):
    """Handle Ops Mode (POM) Configuration Variable packets."""
    addr_str = "%d%s" % (pkt.address, "L" if pkt.is_long_address else "")
    if pkt.cv_op == CV_OP_WRITE:
        print("[CV WRITE] addr=%s CV%d=%d" % (addr_str, pkt.cv_number, pkt.cv_value))
    elif pkt.cv_op == CV_OP_VERIFY:
        print("[CV VERIFY] addr=%s CV%d=%d" % (addr_str, pkt.cv_number, pkt.cv_value))
    elif pkt.cv_op == CV_OP_BIT:
        # 111KDBBB: K=1 write / 0 verify, D=bit value (0/1), BBB=bit index (0..7)
        op_str = "WRITE" if (pkt.cv_value & 0x10) else "VERIFY"
        bit_val = (pkt.cv_value >> 3) & 0x01
        bit_idx = pkt.cv_value & 0x07
        print("[CV BIT %s] addr=%s CV%d bit%d=%d" % (op_str, addr_str, pkt.cv_number, bit_idx, bit_val))


def handle_signal_loss():
    """Turn off LED and notify when DCC track power/signal is lost."""
    set_rgb_pwm(0, 0, 0)
    print("[SIGNAL] Track power / DCC signal lost")


print("RP2350 MicroPython NMRA DCC Decoder starting on GP0...")
if USE_RGB_LED:
    print("[LED] Tiny 2350 RGB LED enabled (GP18/GP19/GP20)")

decoder = DCCDecoder(
    pin=0,
    pull_up=True,
    address=LOCO_ADDRESS,
    ignore_idle=True,
    only_changes=True,
    signal_timeout=0.5,
)
decoder.on_speed = handle_speed
decoder.on_function = handle_function
decoder.on_accessory = handle_accessory
decoder.on_cv = handle_cv
decoder.on_signal_loss = handle_signal_loss

last_stats_ms = time.ticks_ms()

try:
    while True:
        # Poll PIO RX FIFO as fast as possible; callbacks fire inside poll().
        decoder.poll()

        # Print framing/checksum health counters once every 30 seconds.
        now_ms = time.ticks_ms()
        if time.ticks_diff(now_ms, last_stats_ms) >= 30000:
            last_stats_ms = now_ms
            gc.collect()
            s = decoder.stats
            print(
                "[stats] bits=%d valid=%d bad_xor=%d bad_len=%d fifo_max=%d/8 free=%d"
                % (
                    s["bits_processed"],
                    s["packets_valid"],
                    s["packets_invalid_checksum"],
                    s["packets_invalid_length"],
                    s["fifo_high_water"],
                    gc.mem_free(),
                )
            )
finally:
    set_rgb_pwm(0, 0, 0)
    if USE_RGB_LED:
        _led_r.deinit()
        _led_g.deinit()
        _led_b.deinit()
    decoder.deinit()
