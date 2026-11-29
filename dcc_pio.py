"""RP2350 / RP2040 MicroPython PIO receiver for NMRA DCC on GP0 (or any pin).

Uses MicroPython's built-in `@rp2.asm_pio` assembler and `rp2.StateMachine`
with `fifo_join=rp2.PIO.JOIN_RX` (8-word = 256-bit hardware RX FIFO, ~30-40 ms
of buffering headroom during GC or display updates).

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

Each 32 sampled bits are auto-pushed (MSB-first, `SHIFT_LEFT`) into the joined
RX FIFO as a 32-bit word. `DCCPIOReceiver` XOR-inverts each word with
0xFFFFFFFF so 1 represents a DCC '1' bit and 0 represents a DCC '0' bit.
"""

import array

# Pre-assembled 5-instruction PIO machine code (preserved for host-side tests).
# 16-bit RP2040/RP2350 PIO instruction format: [15:13 opcode | 12:8 delay | 7:0 args]
DCC_PIO_PROGRAM = array.array("H", [
    0x2020,  # 0: wait 0 pin 0
    0x3FA0,  # 1: wait 1 pin 0 [31]
    0xBF42,  # 2: nop [31]
    0xAC42,  # 3: nop [12]
    0x4001,  # 4: in pins, 1
])

_pio_program = None


def _get_pio_program():
    """Lazily assemble the MicroPython `@rp2.asm_pio` program."""
    global _pio_program
    if _pio_program is None:
        import rp2

        @rp2.asm_pio(
            in_shiftdir=rp2.PIO.SHIFT_LEFT,
            autopush=True,
            push_thresh=30,
            fifo_join=rp2.PIO.JOIN_RX,
        )
        def _dcc_pio():
            wrap_target()
            wait(0, pin, 0)
            wait(1, pin, 0)[31]
            nop()[31]
            nop()[12]
            in_(pins, 1)
            wrap()

        _pio_program = _dcc_pio
    return _pio_program


class DCCPIOReceiver:
    """Reads NMRA DCC bits from a GPIO pin using RP2350/RP2040 MicroPython PIO."""

    def __init__(
        self,
        pin=0,
        pull_up=True,
        sample_freq=1_000_000,
        sm_id=0,
        _sm=None,
    ):
        """Initialize the MicroPython PIO state machine.

        Args:
            pin: GPIO pin number (int, default 0 for GP0) or `machine.Pin`.
            pull_up: Enable internal pull-up on the DCC input pin.
            sample_freq: PIO clock frequency in Hz (default 1 MHz = 1 us/cycle).
            sm_id: RP2040/RP2350 PIO state machine index (0..7 or 0..11 on RP2350).
            _sm: Optional pre-built `StateMachine` (used for host-side unit testing).
        """
        if _sm is None:
            import machine
            import rp2

            if isinstance(pin, int):
                pin_obj = machine.Pin(
                    pin,
                    machine.Pin.IN,
                    machine.Pin.PULL_UP if pull_up else None,
                )
            else:
                pin_obj = pin

            self._sm = rp2.StateMachine(
                sm_id,
                _get_pio_program(),
                freq=sample_freq,
                in_base=pin_obj,
            )
            self._sm.active(1)
        else:
            self._sm = _sm

        self.fifo_high_water = 0
        self.fifo_full_events = 0

    @property
    def in_waiting(self):
        """Number of 32-bit words currently waiting in the PIO RX FIFO."""
        return self._sm.rx_fifo()

    def read_into_framer(self, framer, packets=None, on_packet=None):
        """Drain available PIO RX words into `framer` and return raw packets."""
        if packets is None and on_packet is None:
            packets = []
        sm = self._sm

        n = sm.rx_fifo()
        if n > self.fifo_high_water:
            self.fifo_high_water = n
        if n >= 8:
            self.fifo_full_events += 1

        while sm.rx_fifo() > 0:
            # 30-bit words fit in MicroPython small ints (0..0x3FFFFFFF) with zero
            # heap allocations, and invert in-place inside feed_word30.
            framer.feed_word30(sm.get(), packets, True, on_packet)

        return packets

    def deinit(self):
        """Deactivate the PIO state machine."""
        if self._sm is not None:
            self._sm.active(0)
            self._sm = None

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.deinit()
        return False
