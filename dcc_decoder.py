"""High-level MicroPython NMRA DCC decoder for RP2350.

Data flow:
  GP0 -> DCCPIOReceiver (PIO joined RX FIFO) -> DCCBitFramer -> decode_packet -> callbacks
"""

import time

from dcc_pio import DCCPIOReceiver
from dcc_protocol import (
    CV_OP_WRITE,
    DCCBitFramer,
    DCCPacket,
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

# MicroPython uses wrapping-safe ticks_ms() / ticks_diff(); CPython fallback
# lets host-side unit tests run unchanged.
if hasattr(time, "ticks_ms"):
    _ticks_ms = time.ticks_ms
    _ticks_diff = time.ticks_diff
else:
    def _ticks_ms():
        return int(time.monotonic() * 1000)

    def _ticks_diff(a, b):
        return a - b


class DCCDecoder:
    """Non-blocking NMRA DCC decoder combining PIO bit capture and protocol decoding."""

    def __init__(
        self,
        pin=0,
        pull_up=True,
        address=None,
        accessory_address=None,
        ignore_idle=True,
        only_changes=False,
        signal_timeout=0.5,
        confirm_cv_writes=True,
        accessory_offset=0,
        sm_id=0,
        receiver=None,
        clock=None,
    ):
        """Initialize the DCC decoder.

        Args:
            pin: GPIO pin number (default 0 for GP0) or `machine.Pin`.
            pull_up: Enable internal pull-up on the DCC input pin (for open-collector
                optocouplers like 6N137 / PC817).
            address: Optional integer locomotive address filter. When set, only
                locomotive packets for this address and broadcast packets
                (address == 0) are returned; accessory packets are not filtered
                by `address`.
            accessory_address: Optional integer linear accessory address filter.
                When `None` (default), all accessory packets pass through.
            ignore_idle: Skip NMRA idle packets (default True).
            only_changes: When True, suppress repeated DCC refresh packets and
                only emit/dispatch speed, function, and accessory state changes.
            signal_timeout: Seconds without any valid DCC packet before firing
                `on_signal_loss` (default 0.5 s; set `None` to disable).
            confirm_cv_writes: Require two identical consecutive Ops Mode CV write
                packets before emitting/dispatching `CV_OP_WRITE` per NMRA S-9.2.1.
            accessory_offset: Optional integer offset added to linear accessory
                addresses (e.g., +4 or -4 to match command station conventions).
            sm_id: RP2040/RP2350 PIO state machine index (default 0).
            receiver: Optional pre-built receiver object (useful for host testing).
            clock: Optional monotonic clock callable returning seconds (for host tests).
        """
        self.address = address
        self.accessory_address = accessory_address
        self.ignore_idle = ignore_idle
        self.only_changes = only_changes
        self.signal_timeout = signal_timeout
        self.confirm_cv_writes = confirm_cv_writes
        self.accessory_offset = accessory_offset

        self.framer = DCCBitFramer(skip_idle=ignore_idle)
        self._custom_clock = clock
        if clock is None:
            self._last_packet_ms = _ticks_ms()
            self._signal_timeout_ms = (
                int(signal_timeout * 1000) if signal_timeout is not None else None
            )
            self._last_packet_sec = 0.0
        else:
            self._last_packet_sec = clock()
            self._last_packet_ms = 0
            self._signal_timeout_ms = None
        self._signal_active = False

        # State caches used when `only_changes=True`
        self._last_speed = {}
        self._last_functions = {}
        self._last_accessory = {}
        self._last_raw = {}

        # Pending Ops Mode CV write for NMRA S-9.2.1 two-packet confirmation
        self._pending_cv_write = None
        # Reusable scratch list and cached bound method to avoid per-poll allocs
        self._decoded = []
        self._on_raw = self._handle_raw_packet

        # Allow injecting a mock receiver during host-side unit tests.
        self._receiver = (
            receiver
            if receiver is not None
            else DCCPIOReceiver(pin=pin, pull_up=pull_up, sm_id=sm_id)
        )

        # Optional callbacks: assign any callable taking a single DCCPacket argument
        # (or zero arguments for `on_signal_loss`).
        self.on_packet = None
        self.on_speed = None
        self.on_function = None
        self.on_accessory = None
        self.on_reset = None
        self.on_idle = None
        self.on_cv = None
        self.on_signal_loss = None

    @property
    def has_signal(self):
        """True if valid DCC packets have been seen within `signal_timeout`."""
        return self._signal_active

    @property
    def stats(self):
        """Return framer and PIO FIFO diagnostic counters."""
        return {
            "bits_processed": self.framer.bits_processed,
            "packets_valid": self.framer.packets_valid,
            "packets_invalid_checksum": self.framer.packets_invalid_checksum,
            "packets_invalid_length": self.framer.packets_invalid_length,
            "fifo_high_water": getattr(self._receiver, "fifo_high_water", 0),
            "fifo_full_events": getattr(self._receiver, "fifo_full_events", 0),
        }

    def reset_change_cache(self):
        """Clear cached speed/function/accessory states and pending CV write."""
        self._last_speed.clear()
        self._last_functions.clear()
        self._last_accessory.clear()
        self._last_raw.clear()
        self._pending_cv_write = None

    def _is_duplicate_raw(self, buf, pkt_len):
        """Zero-allocation raw packet deduplicator using 24-bit small-int keys."""
        a0 = buf[0]

        if 1 <= a0 <= 127:
            b1 = buf[1]
            if (b1 & 0xE0) == 0xE0:
                return False  # Ops Mode CV write/verify
            if (b1 & 0xC0) == 0x40:
                tag = 0x40
            elif (b1 & 0xE0) == 0x80:
                tag = 0x80
            elif (b1 & 0xF0) == 0xB0:
                tag = 0xB0
            elif (b1 & 0xF0) == 0xA0:
                tag = 0xA0
            else:
                tag = b1
            key = (a0 << 8) | tag
            val = b1 if pkt_len == 3 else ((b1 << 8) | buf[2])
        elif 192 <= a0 <= 231 and pkt_len >= 4:
            b2 = buf[2]
            if (b2 & 0xE0) == 0xE0:
                return False  # Ops Mode CV write/verify
            if (b2 & 0xC0) == 0x40:
                tag = 0x40
            elif (b2 & 0xE0) == 0x80:
                tag = 0x80
            elif (b2 & 0xF0) == 0xB0:
                tag = 0xB0
            elif (b2 & 0xF0) == 0xA0:
                tag = 0xA0
            else:
                tag = b2
            addr14 = ((a0 & 0x3F) << 8) | buf[1]
            key = (1 << 22) | (addr14 << 8) | tag
            val = b2 if pkt_len == 4 else ((b2 << 8) | buf[3])
        elif 128 <= a0 <= 191 and pkt_len >= 3:
            b1 = buf[1]
            if b1 & 0x80:
                key = (2 << 22) | ((a0 & 0x3F) << 8) | (b1 & 0x76)
                val = b1 & 0x09
            elif (b1 & 0x01) == 0x01 and pkt_len >= 4:
                key = (3 << 22) | ((a0 & 0x3F) << 8) | (b1 & 0x76)
                val = buf[2]
            else:
                return False
        else:
            return False

        last_raw = self._last_raw
        if last_raw.get(key, -1) == val:
            return True
        last_raw[key] = val
        return False

    def _handle_raw_packet(self, buf, pkt_len):
        """Process a single framed packet directly from `DCCBitFramer`."""
        a0 = buf[0]
        if self.ignore_idle and pkt_len == 3 and a0 == 0xFF and buf[1] == 0x00:
            return

        addr_filter = self.address
        if addr_filter is not None:
            if 1 <= a0 <= 127:
                if a0 != addr_filter:
                    return
            elif 192 <= a0 <= 231 and pkt_len >= 4:
                if (((a0 & 0x3F) << 8) | buf[1]) != addr_filter:
                    return

        if self.only_changes and self._is_duplicate_raw(buf, pkt_len):
            return

        raw = self.framer.packet_bytes(pkt_len)
        pkt = decode_packet(raw, accessory_offset=self.accessory_offset)

        if self.ignore_idle and pkt.kind == PACKET_IDLE:
            return

        if pkt.kind in (PACKET_ACCESSORY_BASIC, PACKET_ACCESSORY_EXTENDED):
            if (
                self.accessory_address is not None
                and pkt.address != self.accessory_address
            ):
                return
        elif (
            addr_filter is not None
            and pkt.address != 0
            and pkt.address != addr_filter
        ):
            return

        if self.confirm_cv_writes and pkt.kind == PACKET_CV_ACCESS:
            if pkt.cv_op == CV_OP_WRITE:
                sig = (pkt.address, pkt.is_long_address, pkt.cv_number, pkt.cv_value)
                if self._pending_cv_write != sig:
                    self._pending_cv_write = sig
                    return
                self._pending_cv_write = None
            else:
                self._pending_cv_write = None

        if self.only_changes:
            pkt = self._filter_change(pkt)
            if pkt is None:
                return

        self._dispatch(pkt)
        self._decoded.append(pkt)

    def _filter_change(self, pkt):
        """Return `pkt` (or a diff-only copy) if state changed, else `None`."""
        kind = pkt.kind

        if kind == PACKET_STOP:
            state = ("STOP", pkt.estop)
            if self._last_speed.get("BROADCAST") == state:
                return None
            self._last_speed["BROADCAST"] = state
            return pkt

        if kind in (PACKET_SPEED_28, PACKET_SPEED_128):
            key = (pkt.address, pkt.is_long_address)
            state = (pkt.direction, pkt.speed, pkt.estop)
            if self._last_speed.get(key) == state:
                return None
            self._last_speed[key] = state
            return pkt

        if kind in (
            PACKET_FUNC_GROUP_1,
            PACKET_FUNC_GROUP_2_5_8,
            PACKET_FUNC_GROUP_2_9_12,
            PACKET_FUNC_13_20,
            PACKET_FUNC_21_28,
        ):
            key = (pkt.address, pkt.is_long_address)
            cached = self._last_functions.get(key)
            if cached is None:
                cached = {}
                self._last_functions[key] = cached

            changed_funcs = {}
            for fn in pkt.functions:
                val = pkt.functions[fn]
                if fn not in cached or cached[fn] != val:
                    cached[fn] = val
                    changed_funcs[fn] = val

            if not changed_funcs:
                return None

            return DCCPacket(
                kind,
                address=pkt.address,
                is_long_address=pkt.is_long_address,
                raw=pkt.raw,
                functions=changed_funcs,
            )

        if kind == PACKET_ACCESSORY_BASIC:
            key = (kind, pkt.address)
            state = (pkt.output, pkt.active)
            if self._last_accessory.get(key) == state:
                return None
            self._last_accessory[key] = state
            return pkt

        if kind == PACKET_ACCESSORY_EXTENDED:
            key = (kind, pkt.address)
            if self._last_accessory.get(key) == pkt.aspect:
                return None
            self._last_accessory[key] = pkt.aspect
            return pkt

        return pkt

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

        Call this frequently from your main loop so the joined RX FIFO stays
        drained and `signal_timeout` stays accurate.
        """
        decoded = self._decoded
        decoded.clear()
        prev_valid = self.framer.packets_valid
        self._receiver.read_into_framer(self.framer, None, self._on_raw)
        saw_valid = self.framer.packets_valid > prev_valid

        if self._custom_clock is None:
            now_ms = _ticks_ms()
            if saw_valid:
                self._last_packet_ms = now_ms
                self._signal_active = True
            elif (
                self._signal_active
                and self._signal_timeout_ms is not None
                and _ticks_diff(now_ms, self._last_packet_ms) >= self._signal_timeout_ms
            ):
                self._signal_active = False
                self.reset_change_cache()
                if self.on_signal_loss is not None:
                    self.on_signal_loss()
        else:
            now = self._custom_clock()
            if saw_valid:
                self._last_packet_sec = now
                self._signal_active = True
            elif (
                self._signal_active
                and self.signal_timeout is not None
                and (now - self._last_packet_sec) >= self.signal_timeout
            ):
                self._signal_active = False
                self.reset_change_cache()
                if self.on_signal_loss is not None:
                    self.on_signal_loss()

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
