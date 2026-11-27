"""CircuitPython RP2350 NMRA DCC Decoder Monitor (GP0) + Tiny 2350 RGB LED.

Expects an optocoupler-isolated DCC track signal connected to GP0 and GND.
With `pull_up=True`, the RP2350 internal pull-up supports open-collector
optocoupler outputs (such as 6N137 or PC817).

Onboard Pimoroni Tiny 2350 RGB LED (active-low on GP18/GP19/GP20):
  - Green: Forward (PWM brightness proportional to locomotive speed)
  - Red:   Reverse (PWM brightness proportional to locomotive speed)
  - Blue:  Emergency Stop (ESTOP)
  - Off:   Speed 0 / normal stop
"""

import time
import board
import pwmio
from dcc_decoder import DCCDecoder
from dcc_protocol import (
    PACKET_ACCESSORY_BASIC,
    PACKET_ACCESSORY_EXTENDED,
    PACKET_SPEED_128,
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

# Last-seen state caches so repeated DCC refresh packets are only printed on change.
_last_speed = {}
_last_functions = {}
_last_accessory = {}

# Pimoroni Tiny 2350 onboard RGB LED pins (active-low common-anode: 65535 = OFF, 0 = FULL ON).
_led_r = pwmio.PWMOut(getattr(board, "LED_R", None) or board.GP18, frequency=5000, duty_cycle=65535)
_led_g = pwmio.PWMOut(getattr(board, "LED_G", None) or board.GP19, frequency=5000, duty_cycle=65535)
_led_b = pwmio.PWMOut(getattr(board, "LED_B", None) or board.GP20, frequency=5000, duty_cycle=65535)


def set_rgb_pwm(r_duty, g_duty, b_duty):
    """Set RGB LED brightness (0..65535 each) on the active-low Tiny 2350 LED."""
    _led_r.duty_cycle = 65535 - max(0, min(65535, r_duty))
    _led_g.duty_cycle = 65535 - max(0, min(65535, g_duty))
    _led_b.duty_cycle = 65535 - max(0, min(65535, b_duty))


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
        # Forward -> Green
        set_rgb_pwm(0, duty, 0)
    else:
        # Reverse -> Red
        set_rgb_pwm(duty, 0, 0)


def handle_speed(pkt):
    """Handle locomotive speed/direction and broadcast stop packets (changes only)."""
    # Broadcast stop/e-stop applies to all locomotives (address == 0).
    if pkt.kind == PACKET_STOP:
        state = ("STOP", pkt.estop)
        if _last_speed.get("BROADCAST") == state:
            return
        _last_speed["BROADCAST"] = state
        update_speed_led(pkt)
        print("[BROADCAST] %s" % ("ESTOP" if pkt.estop else "STOP"))
        return

    key = (pkt.address, pkt.is_long_address)
    state = (pkt.direction, pkt.speed, pkt.estop)
    if _last_speed.get(key) == state:
        return
    _last_speed[key] = state
    update_speed_led(pkt)

    # 28-step and 128-step locomotive speed packets:
    # `is_long_address` is True for 14-bit extended addresses (192..231 prefix).
    addr_str = "%d%s" % (pkt.address, "L" if pkt.is_long_address else "")
    dir_str = "FWD" if pkt.direction else "REV"
    spd_str = "ESTOP" if pkt.estop else str(pkt.speed)
    print("[LOCO] addr=%s dir=%s speed=%s" % (addr_str, dir_str, spd_str))


def handle_function(pkt):
    """Handle locomotive function group packets F0-F28 (changes only)."""
    key = (pkt.address, pkt.is_long_address)
    cached = _last_functions.get(key)
    if cached is None:
        cached = {}
        _last_functions[key] = cached

    # Collect only functions that are newly seen or changed since the last packet.
    changed = []
    for fn in sorted(pkt.functions):
        val = pkt.functions[fn]
        if fn not in cached or cached[fn] != val:
            cached[fn] = val
            changed.append("F%d=%d" % (fn, 1 if val else 0))

    if not changed:
        return

    addr_str = "%d%s" % (pkt.address, "L" if pkt.is_long_address else "")
    print("[FUNC] addr=%s %s" % (addr_str, " ".join(changed)))


def handle_accessory(pkt):
    """Handle basic and extended accessory commands (changes only)."""
    key = (pkt.kind, pkt.address)

    if pkt.kind == PACKET_ACCESSORY_BASIC:
        state = (pkt.output, pkt.active)
        if _last_accessory.get(key) == state:
            return
        _last_accessory[key] = state
        # `address` is the 1-based linear NMRA accessory address; `board_address`
        # (9-bit) and `port` (0..3) identify the physical decoder output.
        print(
            "[ACCESSORY] addr=%d (board=%d port=%d) output=%d active=%s"
            % (pkt.address, pkt.board_address, pkt.port, pkt.output, pkt.active)
        )
    elif pkt.kind == PACKET_ACCESSORY_EXTENDED:
        if _last_accessory.get(key) == pkt.aspect:
            return
        _last_accessory[key] = pkt.aspect
        print(
            "[ACCESSORY EXT] addr=%d (board=%d port=%d) aspect=%d"
            % (pkt.address, pkt.board_address, pkt.port, pkt.aspect)
        )


print("RP2350 CircuitPython NMRA DCC Decoder starting on GP0...")

decoder = DCCDecoder(
    pin=board.GP0,
    pull_up=True,
    address=LOCO_ADDRESS,
    ignore_idle=True,
)
# Register handlers only for the packet types we want to act on/print.
# Additional hooks available: `on_reset`, `on_cv`, `on_packet`.
decoder.on_speed = handle_speed
decoder.on_function = handle_function
decoder.on_accessory = handle_accessory

last_stats_time = time.monotonic()

try:
    while True:
        # Poll PIO RX FIFO as fast as possible; callbacks fire inside poll().
        decoder.poll()

        # Print framing/checksum health counters once every 30 seconds.
        now = time.monotonic()
        if now - last_stats_time >= 30.0:
            last_stats_time = now
            s = decoder.stats
            print(
                "[stats] bits=%d valid=%d bad_xor=%d bad_len=%d"
                % (
                    s["bits_processed"],
                    s["packets_valid"],
                    s["packets_invalid_checksum"],
                    s["packets_invalid_length"],
                )
            )
finally:
    # Turn off RGB LED and release PWM / PIO / GP0 cleanly on Ctrl-C / reload.
    set_rgb_pwm(0, 0, 0)
    _led_r.deinit()
    _led_g.deinit()
    _led_b.deinit()
    decoder.deinit()
