"""CircuitPython RP2350 NMRA DCC Decoder Monitor (GP0) + Tiny 2350 RGB LED.

Expects an optocoupler-isolated DCC track signal connected to GP0 and GND.
With `pull_up=True`, the RP2350 internal pull-up supports open-collector
optocoupler outputs (such as 6N137 or PC817).

Onboard Pimoroni Tiny 2350 RGB LED (auto-detected via board.LED_R/G/B):
  - Green: Forward (gamma-scaled PWM brightness proportional to speed)
  - Red:   Reverse (gamma-scaled PWM brightness proportional to speed)
  - Blue:  Emergency Stop (ESTOP)
  - Off:   Speed 0 / normal stop / DCC signal lost
"""

import time
import board
import pwmio
from dcc_decoder import DCCDecoder
from dcc_protocol import (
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

# Auto-detect Pimoroni Tiny 2350 onboard RGB LED so code.py also runs safely on Pico 2.
USE_RGB_LED = (
    hasattr(board, "LED_R") and hasattr(board, "LED_G") and hasattr(board, "LED_B")
)

if USE_RGB_LED:
    # Active-low common-anode RGB LED: 65535 = OFF, 0 = FULL ON.
    _led_r = pwmio.PWMOut(board.LED_R, frequency=5000, duty_cycle=65535)
    _led_g = pwmio.PWMOut(board.LED_G, frequency=5000, duty_cycle=65535)
    _led_b = pwmio.PWMOut(board.LED_B, frequency=5000, duty_cycle=65535)
else:
    _led_r = None
    _led_g = None
    _led_b = None


def set_rgb_pwm(r_duty, g_duty, b_duty):
    """Set RGB LED brightness (0..65535 each) on the active-low Tiny 2350 LED."""
    if not USE_RGB_LED:
        return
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


def handle_signal_loss():
    """Turn off LED and notify when DCC track power/signal is lost."""
    set_rgb_pwm(0, 0, 0)
    print("[SIGNAL] Track power / DCC signal lost")


print("RP2350 CircuitPython NMRA DCC Decoder starting on GP0...")

decoder = DCCDecoder(
    pin=board.GP0,
    pull_up=True,
    address=LOCO_ADDRESS,
    ignore_idle=True,
    only_changes=True,
    signal_timeout=0.5,
)
decoder.on_speed = handle_speed
decoder.on_function = handle_function
decoder.on_accessory = handle_accessory
decoder.on_signal_loss = handle_signal_loss

last_stats_time = time.monotonic()

try:
    while True:
        # Poll PIO DMA/FIFO buffers as fast as possible; callbacks fire inside poll().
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
    set_rgb_pwm(0, 0, 0)
    if USE_RGB_LED:
        _led_r.deinit()
        _led_g.deinit()
        _led_b.deinit()
    decoder.deinit()
