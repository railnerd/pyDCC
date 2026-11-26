"""CircuitPython RP2350 NMRA DCC Decoder Monitor (GP0).

Expects an optocoupler-isolated DCC track signal connected to GP0 and GND.
With `pull_up=True`, the RP2350 internal pull-up supports open-collector
optocoupler outputs (such as 6N137 or PC817).
"""

import time
import board
from dcc_decoder import DCCDecoder
from dcc_protocol import (
    PACKET_ACCESSORY_BASIC,
    PACKET_ACCESSORY_EXTENDED,
    PACKET_STOP,
)

# Set to a locomotive address (e.g., 3) to monitor a single loco, or None for all locos.
# Note: Accessory packets and broadcast packets (address 0: reset/stop) always pass through.
LOCO_ADDRESS = 3


def handle_speed(pkt):
    """Handle locomotive speed/direction and broadcast stop packets."""
    # Broadcast stop/e-stop applies to all locomotives (address == 0).
    if pkt.kind == PACKET_STOP:
        print("[BROADCAST] %s" % ("ESTOP" if pkt.estop else "STOP"))
        return

    # 28-step and 128-step locomotive speed packets:
    # `is_long_address` is True for 14-bit extended addresses (192..231 prefix).
    addr_str = "%d%s" % (pkt.address, "L" if pkt.is_long_address else "")
    dir_str = "FWD" if pkt.direction else "REV"
    spd_str = "ESTOP" if pkt.estop else str(pkt.speed)
    print("[LOCO] addr=%s dir=%s speed=%s" % (addr_str, dir_str, spd_str))


def handle_accessory(pkt):
    """Handle basic (turnout/coil) and extended (signal aspect) accessory commands."""
    if pkt.kind == PACKET_ACCESSORY_BASIC:
        # `address` is the 1-based linear NMRA accessory address; `board_address`
        # (9-bit) and `port` (0..3) identify the physical decoder output.
        print(
            "[ACCESSORY] addr=%d (board=%d port=%d) output=%d active=%s"
            % (pkt.address, pkt.board_address, pkt.port, pkt.output, pkt.active)
        )
    elif pkt.kind == PACKET_ACCESSORY_EXTENDED:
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
# Additional hooks available: `on_function`, `on_reset`, `on_cv`, `on_packet`.
decoder.on_speed = handle_speed
decoder.on_accessory = handle_accessory

last_stats_time = time.monotonic()

try:
    while True:
        # Poll PIO RX FIFO as fast as possible; callbacks fire inside poll().
        decoder.poll()

        # Print framing/checksum health counters once every 10 seconds.
        now = time.monotonic()
        if now - last_stats_time >= 10.0:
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
    # Ensure the PIO state machine and GP0 are released cleanly on Ctrl-C / reload.
    decoder.deinit()
