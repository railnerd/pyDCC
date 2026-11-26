"""CircuitPython RP2350 NMRA DCC Decoder Monitor (GP0)."""

import time
import board
from dcc_decoder import DCCDecoder

print("RP2350 CircuitPython NMRA DCC Decoder starting on GP0...")

decoder = DCCDecoder(pin=board.GP0, pull_up=True, ignore_idle=True)

last_stats_time = time.monotonic()

try:
    while True:
        packets = decoder.poll()
        for pkt in packets:
            print(pkt)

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
    decoder.deinit()
