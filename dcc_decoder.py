"""High-level CircuitPython NMRA DCC decoder for RP2350.

Data flow:
  GP0 -> DCCPIOReceiver (PIO RX FIFO) -> DCCBitFramer -> decode_packet -> callbacks
"""

from dcc_pio import DCCPIOReceiver
from dcc_protocol import (
    DCCBitFramer,
    PACKET_ACCESSORY_BASIC,
    PACKET_ACCESSORY_EXTENDED,
    PACKET_CV_ACCESS,
    PACKET_FUNC_13_20,
    PACKET_FUNC_21_28,
    PACKET_FUNC_GROUP_1,
    PACKET_FUNC_GROUP_2_5_8,
    PACKET_FUNC_GROUP_2_9_12,
    PACKET_IDLE,
    PACKET_RESET,
    PACKET_SPEED_128,
    PACKET_SPEED_28,
    PACKET_STOP,
    decode_packet,
)


class DCCDecoder:
    """Non-blocking NMRA DCC decoder combining PIO bit capture and protocol decoding."""

    def __init__(
        self,
        pin=None,
        pull_up=True,
        address=None,
        accessory_address=None,
        ignore_idle=True,
        receiver=None,
    ):
        """Initialize the DCC decoder.

        Args:
            pin: CircuitPython pin (defaults to `board.GP0` when `receiver` is None).
            pull_up: Enable internal pull-up on the DCC input pin (for open-collector
                optocouplers like 6N137 / PC817).
            address: Optional integer locomotive address filter. When set, only
                locomotive packets for this address and broadcast packets
                (address == 0) are returned; accessory packets are not filtered
                by `address`.
            accessory_address: Optional integer linear accessory address filter.
                When `None` (default), all accessory packets pass through.
            ignore_idle: Skip NMRA idle packets (default True).
            receiver: Optional pre-built receiver object (useful for host testing).
        """
        self.address = address
        self.accessory_address = accessory_address
        self.ignore_idle = ignore_idle
        self.framer = DCCBitFramer()
        # Allow injecting a mock receiver during host-side unit tests.
        self._receiver = (
            receiver
            if receiver is not None
            else DCCPIOReceiver(pin=pin, pull_up=pull_up)
        )

        # Optional callbacks: assign any callable taking a single DCCPacket argument.
        self.on_packet = None
        self.on_speed = None
        self.on_function = None
        self.on_accessory = None
        self.on_reset = None
        self.on_idle = None
        self.on_cv = None

    @property
    def stats(self):
        """Return framer diagnostic counters."""
        return {
            "bits_processed": self.framer.bits_processed,
            "packets_valid": self.framer.packets_valid,
            "packets_invalid_checksum": self.framer.packets_invalid_checksum,
            "packets_invalid_length": self.framer.packets_invalid_length,
        }

    def _dispatch(self, pkt):
        """Invoke any registered catch-all and packet-type-specific callbacks."""
        if self.on_packet is not None:
            self.on_packet(pkt)

        kind = pkt.kind
        if kind in (PACKET_SPEED_28, PACKET_SPEED_128, PACKET_STOP):
            if self.on_speed is not None:
                self.on_speed(pkt)
        elif kind in (
            PACKET_FUNC_GROUP_1,
            PACKET_FUNC_GROUP_2_5_8,
            PACKET_FUNC_GROUP_2_9_12,
            PACKET_FUNC_13_20,
            PACKET_FUNC_21_28,
        ):
            if self.on_function is not None:
                self.on_function(pkt)
        elif kind in (PACKET_ACCESSORY_BASIC, PACKET_ACCESSORY_EXTENDED):
            if self.on_accessory is not None:
                self.on_accessory(pkt)
        elif kind == PACKET_RESET:
            if self.on_reset is not None:
                self.on_reset(pkt)
        elif kind == PACKET_IDLE:
            if self.on_idle is not None:
                self.on_idle(pkt)
        elif kind == PACKET_CV_ACCESS:
            if self.on_cv is not None:
                self.on_cv(pkt)

    def poll(self):
        """Read available PIO data, decode packets, invoke callbacks, and return packets.

        Call this frequently from your main loop so the PIO RX FIFO does not
        overflow during bursts of short '1' bits.
        """
        raw_packets = self._receiver.read_into_framer(self.framer)
        decoded = []

        for raw in raw_packets:
            pkt = decode_packet(raw)

            if self.ignore_idle and pkt.kind == PACKET_IDLE:
                continue

            if pkt.kind in (PACKET_ACCESSORY_BASIC, PACKET_ACCESSORY_EXTENDED):
                # Accessory packets are filtered only by `accessory_address`,
                # allowing all accessory packets through when filtering by loco `address`.
                if (
                    self.accessory_address is not None
                    and pkt.address != self.accessory_address
                ):
                    continue
            else:
                # Broadcast packets (address == 0: reset / broadcast stop) always
                # pass through even when filtering to a specific loco address.
                if (
                    self.address is not None
                    and pkt.address != 0
                    and pkt.address != self.address
                ):
                    continue

            self._dispatch(pkt)
            decoded.append(pkt)

        return decoded

    def deinit(self):
        """Release underlying PIO hardware resources."""
        if self._receiver is not None:
            self._receiver.deinit()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.deinit()
        return False
