"""RP2350 / RP2040 CircuitPython PIO receiver for NMRA DCC on GP0 (or any pin).

Zero external CircuitPython library dependencies: uses the pre-assembled
PIO machine code directly with `rp2pio.StateMachine`.

How the PIO bit-sampler works (at 1 MHz PIO clock = 1 us per cycle):
----------------------------------------------------------------------
NMRA S-9.1 defines DCC bits by their half-period duration:
  - '1' bit: 52..64 us first half, 52..64 us second half (typ. 58 us)
  - '0' bit: 90..10,000 us first half, 90..10,000 us second half (typ. 100 us)

Program (5 instructions):
  .wrap_target
  0: wait 0 pin 0        ; 0x2020 - ensure pin is LOW before rising edge
  1: wait 1 pin 0 [31]   ; 0x3FA0 - detect rising edge, then wait 31 us (32 us)
  2: nop [31]            ; 0xBF42 - wait 32 us (total 64 us)
  3: nop [12]            ; 0xAC42 - wait 13 us (total 77 us)
  4: in pins, 1          ; 0x4001 - sample pin at 77 us (0 = '1', 1 = '0')
  .wrap

At 77 us after the rising edge:
  - A '1' bit has already transitioned LOW (at 52..64 us), so we sample 0.
  - A '0' bit is still HIGH (until >= 90 us), so we sample 1.
Because DCC is symmetric (50% duty cycle per bit), this works regardless of
whether the optocoupler interface inverts the track signal.

Each 32 sampled bits are auto-pushed (MSB-first, `in_shift_right=False`) into
the RX FIFO as a 32-bit word. `DCCPIOReceiver` XOR-inverts each word with
0xFFFFFFFF so 1 represents a DCC '1' bit and 0 represents a DCC '0' bit.
"""

import array

# Pre-assembled 5-instruction PIO program (no adafruit_pioasm dependency needed).
# 16-bit RP2040/RP2350 PIO instruction format: [15:13 opcode | 12:8 delay | 7:0 args]
DCC_PIO_PROGRAM = array.array("H", [
    # 0: wait 0 pin 0 -> opcode=001 (WAIT), delay=0, pol=0, src=01 (PIN), idx=0
    0x2020,
    # 1: wait 1 pin 0 [31] -> opcode=001 (WAIT), delay=31, pol=1, src=01 (PIN), idx=0
    0x3FA0,
    # 2: nop [31] (encoded as mov y, y [31]) -> opcode=101 (MOV), delay=31, dst=y, src=y
    0xBF42,
    # 3: nop [12] (encoded as mov y, y [12]) -> opcode=101 (MOV), delay=12, dst=y, src=y
    0xAC42,
    # 4: in pins, 1 -> opcode=010 (IN), delay=0, src=000 (PINS), bit_count=1
    0x4001,
])


class DCCPIOReceiver:
    """Reads NMRA DCC bits from a GPIO pin using RP2350/RP2040 PIO."""

    def __init__(self, pin=None, pull_up=True, sample_freq=1_000_000, buffer_words=16):
        # Lazy-import CircuitPython hardware modules so host-side tests can
        # import `DCC_PIO_PROGRAM` without requiring `board` or `rp2pio`.
        import board
        import rp2pio

        if pin is None:
            pin = board.GP0

        # Pre-allocate the DMA/FIFO read buffer once to avoid heap allocations
        # inside the tight polling loop.
        self._buf = array.array("I", [0] * buffer_words)

        # Configure the PIO state machine:
        # - frequency=1_000_000: 1 us per PIO cycle (exact divider on 150 MHz RP2350).
        # - first_in_pin=pin, in_pin_count=1: maps `pin 0` / `pins` to GP0 (or `pin`).
        # - pull_in_pin_up: bitmask (bit 0 = 1) enables the internal pull-up for
        #   open-collector optocouplers (e.g., 6N137 / PC817).
        # - auto_push=True, push_threshold=32: buffers 32 bits per FIFO entry
        #   (4 entries = 128 bits in the RX FIFO, ~7.4-12.8 ms of headroom during GC).
        # - in_shift_right=False: shifts new bits into LSB so oldest bit is bit 31.
        # - wrap_target=0, wrap=-1: loops from instruction 4 back to 0 in 0 extra cycles.
        self._sm = rp2pio.StateMachine(
            DCC_PIO_PROGRAM,
            frequency=sample_freq,
            first_in_pin=pin,
            in_pin_count=1,
            pull_in_pin_up=1 if pull_up else 0,
            auto_push=True,
            push_threshold=32,
            in_shift_right=False,
            wrap_target=0,
            wrap=-1,
        )

    @property
    def in_waiting(self):
        """Number of 32-bit words currently waiting in the PIO RX FIFO."""
        return self._sm.in_waiting

    def read_into_framer(self, framer):
        """Drain available PIO RX words into `framer` and return raw packets."""
        packets = []
        buf = self._buf
        buf_len = len(buf)

        # Drain all queued 32-bit words from the hardware RX FIFO in chunks.
        while self._sm.in_waiting > 0:
            n = self._sm.in_waiting
            if n > buf_len:
                n = buf_len
            self._sm.readinto(buf, end=n)
            for i in range(n):
                # Invert sampled bits: sampling 0 at 77 us means DCC '1',
                # and sampling 1 at 77 us means DCC '0'.
                framer.feed_word32(buf[i] ^ 0xFFFFFFFF, packets)

        return packets

    def deinit(self):
        """Release the PIO state machine and pin resources."""
        if self._sm is not None:
            self._sm.deinit()
            self._sm = None

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.deinit()
        return False
