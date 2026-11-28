"""Pure-Python NMRA DCC bit-stream framer and packet decoder.

Compatible with MicroPython (RP2350/RP2040) and CPython (3.9+) with zero
external dependencies.

NMRA S-9.2 Wire Format:
  [Preamble: >=10 '1' bits] [0] [Byte 0 (8 bits)] [0] [Byte 1] ... [0] [XOR] [1]
  - Each data byte is transmitted MSB-first.
  - A '0' bit precedes every byte (packet start bit and byte separator bits).
  - A '1' bit terminates the packet (and may double as the first '1' of the
    next packet's preamble).
  - The final byte is the bitwise XOR of all preceding bytes in the packet.
"""

# MicroPython compile-time optimizations (`const` + `@micropython.native`)
# with transparent no-op fallbacks for CPython host tests.
try:
    import micropython
    from micropython import const
except ImportError:
    class micropython:
        @staticmethod
        def native(fn):
            return fn

    def const(x):
        return x

# Packet type constants
PACKET_IDLE = "IDLE"
PACKET_RESET = "RESET"
PACKET_STOP = "STOP"
PACKET_SPEED_28 = "SPEED_28"
PACKET_SPEED_128 = "SPEED_128"
PACKET_FUNC_GROUP_1 = "FUNC_1"         # F0-F4
PACKET_FUNC_GROUP_2_5_8 = "FUNC_5_8"   # F5-F8
PACKET_FUNC_GROUP_2_9_12 = "FUNC_9_12" # F9-F12
PACKET_FUNC_13_20 = "FUNC_13_20"       # F13-F20
PACKET_FUNC_21_28 = "FUNC_21_28"       # F21-F28
PACKET_CONSIST = "CONSIST"
PACKET_CV_ACCESS = "CV_ACCESS"
PACKET_ACCESSORY_BASIC = "ACCESSORY_BASIC"
PACKET_ACCESSORY_EXTENDED = "ACCESSORY_EXTENDED"
PACKET_UNKNOWN = "UNKNOWN"

# CV access operation codes (1110CCAA -> CC bits)
CV_OP_VERIFY = const(1)
CV_OP_BIT = const(2)
CV_OP_WRITE = const(3)

# Framer state constants
_PREAMBLE = const(0)
_DATA_BYTE = const(1)
_SEPARATOR = const(2)


class DCCPacket:
    """Decoded NMRA DCC packet."""

    # Using __slots__ keeps per-packet memory overhead small on microcontrollers.
    __slots__ = (
        "kind",
        "address",
        "is_long_address",
        "raw",
        "speed",
        "direction",
        "estop",
        "functions",
        "output",
        "active",
        "aspect",
        "cv_number",
        "cv_value",
        "cv_op",
        "board_address",
        "port",
    )

    def __init__(
        self,
        kind,
        address=0,
        is_long_address=False,
        raw=b"",
        speed=None,
        direction=None,
        estop=False,
        functions=None,
        output=None,
        active=None,
        aspect=None,
        cv_number=None,
        cv_value=None,
        cv_op=None,
        board_address=None,
        port=None,
    ):
        self.kind = kind
        self.address = address
        self.is_long_address = is_long_address
        self.raw = raw
        self.speed = speed
        self.direction = direction
        self.estop = estop
        self.functions = functions
        self.output = output
        self.active = active
        self.aspect = aspect
        self.cv_number = cv_number
        self.cv_value = cv_value
        self.cv_op = cv_op
        self.board_address = board_address
        self.port = port

    def __repr__(self):
        parts = [self.kind]
        if self.kind in (PACKET_IDLE, PACKET_RESET):
            pass
        elif self.kind == PACKET_STOP:
            dir_str = "FWD" if self.direction else "REV"
            parts.append("dir=%s estop=%s" % (dir_str, self.estop))
        elif self.kind in (PACKET_SPEED_28, PACKET_SPEED_128):
            dir_str = "FWD" if self.direction else "REV"
            if self.estop:
                spd_str = "ESTOP"
            else:
                spd_str = str(self.speed)
            parts.append("addr=%d%s %s %s" % (
                self.address,
                "L" if self.is_long_address else "",
                dir_str,
                spd_str,
            ))
        elif self.kind in (
            PACKET_FUNC_GROUP_1,
            PACKET_FUNC_GROUP_2_5_8,
            PACKET_FUNC_GROUP_2_9_12,
            PACKET_FUNC_13_20,
            PACKET_FUNC_21_28,
        ):
            active_fns = []
            if self.functions:
                for fn in sorted(self.functions):
                    if self.functions[fn]:
                        active_fns.append("F%d" % fn)
            parts.append("addr=%d%s on=[%s]" % (
                self.address,
                "L" if self.is_long_address else "",
                ",".join(active_fns),
            ))
        elif self.kind == PACKET_ACCESSORY_BASIC:
            parts.append("addr=%d board=%d port=%d out=%d active=%s" % (
                self.address,
                self.board_address,
                self.port,
                self.output,
                self.active,
            ))
        elif self.kind == PACKET_ACCESSORY_EXTENDED:
            parts.append("addr=%d board=%d port=%d aspect=%d" % (
                self.address,
                self.board_address,
                self.port,
                self.aspect,
            ))
        elif self.kind == PACKET_CV_ACCESS:
            parts.append("addr=%d%s op=%d cv=%d val=%d" % (
                self.address,
                "L" if self.is_long_address else "",
                self.cv_op,
                self.cv_number,
                self.cv_value,
            ))
        else:
            hex_raw = " ".join("%02X" % b for b in self.raw)
            parts.append("addr=%d raw=[%s]" % (self.address, hex_raw))

        return "DCCPacket(%s)" % " ".join(parts)

    __str__ = __repr__


class DCCBitFramer:
    """NMRA S-9.2 bit-stream framer.

    Converts a stream of DCC bits (0 or 1) into validated raw packet byte
    sequences (3 to 6 bytes including the trailing XOR error-detection byte).
    Uses a pre-allocated 6-byte buffer + memoryview to minimize GC allocations.
    """

    def __init__(self, min_preamble_bits=10):
        # NMRA S-9.2 requires decoders to accept >= 10 preamble bits
        # (command stations transmit >= 14).
        self.min_preamble_bits = min_preamble_bits
        self._state = _PREAMBLE
        self._ones = 0
        self._current_byte = 0
        self._bit_count = 0
        # Fixed 6-byte scratch buffer + memoryview (NMRA S-9.2 max packet is 6 bytes).
        self._buf = bytearray(6)
        self._buf_mv = memoryview(self._buf)
        self._buf_len = 0

        # Diagnostic counters
        self.bits_processed = 0
        self.packets_valid = 0
        self.packets_invalid_checksum = 0
        self.packets_invalid_length = 0

    def reset(self):
        """Reset framing state (counters are preserved)."""
        self._state = _PREAMBLE
        self._ones = 0
        self._current_byte = 0
        self._bit_count = 0
        self._buf_len = 0

    def feed_bit(self, bit):
        """Feed a single DCC bit (0 or 1).

        Returns a `bytes` object when a valid packet completes, else `None`.
        """
        bit = 1 if bit else 0
        self.bits_processed += 1

        if self._state == _PREAMBLE:
            if bit:
                self._ones += 1
            else:
                # A '0' bit after enough '1's is the Packet Start Bit.
                if self._ones >= self.min_preamble_bits:
                    self._buf_len = 0
                    self._current_byte = 0
                    self._bit_count = 0
                    self._state = _DATA_BYTE
                self._ones = 0
            return None

        if self._state == _DATA_BYTE:
            # Shift bits in MSB-first until a full 8-bit byte is assembled.
            self._current_byte = (self._current_byte << 1) | bit
            self._bit_count += 1
            if self._bit_count == 8:
                if self._buf_len >= 6:
                    # Exceeds NMRA S-9.2 max packet size (6 bytes)
                    self.packets_invalid_length += 1
                    self._buf_len = 0
                    self._state = _PREAMBLE
                    self._ones = 0
                    return None
                self._buf[self._buf_len] = self._current_byte
                self._buf_len += 1
                self._current_byte = 0
                self._bit_count = 0
                self._state = _SEPARATOR
            return None

        # _SEPARATOR state: '0' = Data Byte Start Bit, '1' = Packet End Bit
        if bit == 0:
            self._state = _DATA_BYTE
            return None

        # bit == 1: Packet End Bit!
        # Per NMRA S-9.2, the terminating '1' bit may also be the first '1' bit
        # of the next packet's preamble.
        self._state = _PREAMBLE
        self._ones = 1

        pkt_len = self._buf_len
        self._buf_len = 0
        if pkt_len < 3 or pkt_len > 6:
            self.packets_invalid_length += 1
            return None

        # XOR across all bytes (payload + trailing error-detection byte) must be 0.
        xor_sum = 0
        buf = self._buf
        for i in range(pkt_len):
            xor_sum ^= buf[i]

        if xor_sum != 0:
            self.packets_invalid_checksum += 1
            return None

        self.packets_valid += 1
        return bytes(self._buf_mv[:pkt_len])

    def feed_byte(self, byte):
        """Feed 8 bits MSB-first from an integer byte (0..255).

        Returns a list of completed raw `bytes` packets.
        """
        packets = []
        for shift in range(7, -1, -1):
            pkt = self.feed_bit((byte >> shift) & 1)
            if pkt is not None:
                packets.append(pkt)
        return packets

    @micropython.native
    def feed_word32(self, word, out=None, invert=False):
        """Feed 32 bits MSB-first from a 32-bit PIO word (native Thumb-2 fast path).

        Splits `word` into two 16-bit small integers so bit masking never
        allocates 32-bit heap bigints on MicroPython. If `invert` is True, bits
        are inverted in 16-bit space (`^ 0xFFFF`).
        """
        packets = out if out is not None else []

        state = self._state
        ones = self._ones
        cur_byte = self._current_byte
        bit_cnt = self._bit_count
        buf = self._buf
        buf_mv = self._buf_mv
        buf_len = self._buf_len
        min_pre = self.min_preamble_bits

        pkts_ok = 0
        pkts_xor = 0
        pkts_len = 0

        hi = (word >> 16) & 0xFFFF
        lo = word & 0xFFFF
        if invert:
            hi ^= 0xFFFF
            lo ^= 0xFFFF

        for half in (hi, lo):
            mask = 0x8000
            while mask:
                bit = 1 if (half & mask) else 0
                mask >>= 1

                if state == _PREAMBLE:
                    if bit:
                        ones += 1
                    else:
                        if ones >= min_pre:
                            buf_len = 0
                            cur_byte = 0
                            bit_cnt = 0
                            state = _DATA_BYTE
                        ones = 0
                elif state == _DATA_BYTE:
                    cur_byte = (cur_byte << 1) | bit
                    bit_cnt += 1
                    if bit_cnt == 8:
                        if buf_len >= 6:
                            pkts_len += 1
                            buf_len = 0
                            state = _PREAMBLE
                            ones = 0
                        else:
                            buf[buf_len] = cur_byte
                            buf_len += 1
                            cur_byte = 0
                            bit_cnt = 0
                            state = _SEPARATOR
                else:  # _SEPARATOR
                    if bit == 0:
                        state = _DATA_BYTE
                    else:
                        state = _PREAMBLE
                        ones = 1
                        pkt_len = buf_len
                        buf_len = 0
                        if pkt_len < 3 or pkt_len > 6:
                            pkts_len += 1
                        else:
                            xor_sum = 0
                            i = 0
                            while i < pkt_len:
                                xor_sum ^= buf[i]
                                i += 1
                            if xor_sum != 0:
                                pkts_xor += 1
                            else:
                                pkts_ok += 1
                                packets.append(bytes(buf_mv[:pkt_len]))

        self._state = state
        self._ones = ones
        self._current_byte = cur_byte
        self._bit_count = bit_cnt
        self._buf_len = buf_len
        self.bits_processed += 32
        self.packets_valid += pkts_ok
        self.packets_invalid_checksum += pkts_xor
        self.packets_invalid_length += pkts_len

        return packets


def _decode_loco_instruction(addr, is_long, raw_bytes, offset, payload_len):
    """Decode a multi-function (locomotive) instruction payload without slice allocs."""
    instr_len = payload_len - offset
    if instr_len <= 0:
        return DCCPacket(PACKET_UNKNOWN, address=addr, is_long_address=is_long, raw=raw_bytes)

    b0 = raw_bytes[offset]

    # 01DCSSSS : 28-step speed and direction (NMRA S-9.2.1)
    # D = direction (1=FWD, 0=REV); C = speed bit 0 (LSB); SSSS = speed bits 4..1.
    # SSSS == 0 -> stop, SSSS == 1 -> emergency stop, SSSS >= 2 -> steps 1..28.
    if (b0 & 0xC0) == 0x40:
        direction = bool(b0 & 0x20)
        s = b0 & 0x0F
        c = (b0 >> 4) & 0x01
        if s == 0:
            speed = 0
            estop = False
        elif s == 1:
            speed = 0
            estop = True
        else:
            speed = ((s - 2) << 1) + c + 1
            estop = False
        return DCCPacket(
            PACKET_SPEED_28,
            address=addr,
            is_long_address=is_long,
            raw=raw_bytes,
            speed=speed,
            direction=direction,
            estop=estop,
        )

    # 00111111 DSSSSSSS : 128-step speed and direction (NMRA S-9.2.1)
    # D = direction (1=FWD, 0=REV); SSSSSSS: 0=stop, 1=estop, 2..127 -> steps 1..126.
    if b0 == 0x3F and instr_len >= 2:
        d = raw_bytes[offset + 1]
        direction = bool(d & 0x80)
        val = d & 0x7F
        if val == 0:
            speed = 0
            estop = False
        elif val == 1:
            speed = 0
            estop = True
        else:
            speed = val - 1
            estop = False
        return DCCPacket(
            PACKET_SPEED_128,
            address=addr,
            is_long_address=is_long,
            raw=raw_bytes,
            speed=speed,
            direction=direction,
            estop=estop,
        )

    # 100DDDDD : Function Group 1 — bit 4 is F0 (FL), bits 3..0 are F4..F1.
    if (b0 & 0xE0) == 0x80:
        funcs = {
            0: bool(b0 & 0x10),
            1: bool(b0 & 0x01),
            2: bool(b0 & 0x02),
            3: bool(b0 & 0x04),
            4: bool(b0 & 0x08),
        }
        return DCCPacket(
            PACKET_FUNC_GROUP_1,
            address=addr,
            is_long_address=is_long,
            raw=raw_bytes,
            functions=funcs,
        )

    # 1011DDDD : Function Group 2 — bits 3..0 are F8..F5.
    if (b0 & 0xF0) == 0xB0:
        funcs = {
            5: bool(b0 & 0x01),
            6: bool(b0 & 0x02),
            7: bool(b0 & 0x04),
            8: bool(b0 & 0x08),
        }
        return DCCPacket(
            PACKET_FUNC_GROUP_2_5_8,
            address=addr,
            is_long_address=is_long,
            raw=raw_bytes,
            functions=funcs,
        )

    # 1010DDDD : Function Group 2 — bits 3..0 are F12..F9.
    if (b0 & 0xF0) == 0xA0:
        funcs = {
            9: bool(b0 & 0x01),
            10: bool(b0 & 0x02),
            11: bool(b0 & 0x04),
            12: bool(b0 & 0x08),
        }
        return DCCPacket(
            PACKET_FUNC_GROUP_2_9_12,
            address=addr,
            is_long_address=is_long,
            raw=raw_bytes,
            functions=funcs,
        )

    # 11011110 DDDDDDDD : Feature Expansion F13-F20 (bit 0 = F13 .. bit 7 = F20)
    if b0 == 0xDE and instr_len >= 2:
        d = raw_bytes[offset + 1]
        funcs = {13 + i: bool(d & (1 << i)) for i in range(8)}
        return DCCPacket(
            PACKET_FUNC_13_20,
            address=addr,
            is_long_address=is_long,
            raw=raw_bytes,
            functions=funcs,
        )

    # 11011111 DDDDDDDD : Feature Expansion F21-F28 (bit 0 = F21 .. bit 7 = F28)
    if b0 == 0xDF and instr_len >= 2:
        d = raw_bytes[offset + 1]
        funcs = {21 + i: bool(d & (1 << i)) for i in range(8)}
        return DCCPacket(
            PACKET_FUNC_21_28,
            address=addr,
            is_long_address=is_long,
            raw=raw_bytes,
            functions=funcs,
        )

    # 0001CCCC DDDDDDDD : Consist Control (CCCC=0010 normal, 0011 reversed)
    if (b0 & 0xF0) == 0x10 and instr_len >= 2:
        return DCCPacket(
            PACKET_CONSIST,
            address=addr,
            is_long_address=is_long,
            raw=raw_bytes,
            direction=(b0 & 0x0F) == 0x02,
            speed=raw_bytes[offset + 1] & 0x7F,
        )

    # 1110CCAA AAAAAAAA DDDDDDDD : Configuration Variable Access (Ops Mode)
    # CC = op (1=verify, 2=bit, 3=write); 10-bit CV index is 0-based (CV# = idx + 1).
    if (b0 & 0xE0) == 0xE0 and instr_len >= 3:
        cv_op = (b0 >> 2) & 0x03
        cv_number = (((b0 & 0x03) << 8) | raw_bytes[offset + 1]) + 1
        cv_value = raw_bytes[offset + 2]
        return DCCPacket(
            PACKET_CV_ACCESS,
            address=addr,
            is_long_address=is_long,
            raw=raw_bytes,
            cv_op=cv_op,
            cv_number=cv_number,
            cv_value=cv_value,
        )

    return DCCPacket(PACKET_UNKNOWN, address=addr, is_long_address=is_long, raw=raw_bytes)


def decode_packet(raw, accessory_offset=0):
    """Decode a validated raw DCC packet (including trailing XOR byte).

    Args:
        raw: Validated packet bytes including trailing XOR checksum.
        accessory_offset: Optional integer offset added to decoded linear
            accessory addresses (e.g., +4 or -4 to match RCN-213 vs. NMRA
            command station numbering).

    Returns a `DCCPacket` instance.
    """
    if not raw or len(raw) < 3:
        return DCCPacket(PACKET_UNKNOWN, raw=bytes(raw) if raw else b"")

    raw_bytes = raw if isinstance(raw, bytes) else bytes(raw)
    payload_len = len(raw_bytes) - 1
    a0 = raw_bytes[0]

    # Idle packet: 11111111 00000000
    if a0 == 0xFF and payload_len == 2 and raw_bytes[1] == 0x00:
        return DCCPacket(PACKET_IDLE, address=255, raw=raw_bytes)

    # Broadcast packets (address 0)
    if a0 == 0x00 and payload_len >= 2:
        b1 = raw_bytes[1]
        if b1 == 0x00:
            return DCCPacket(PACKET_RESET, address=0, raw=raw_bytes)
        if (b1 & 0xC0) == 0x40:
            return DCCPacket(
                PACKET_STOP,
                address=0,
                raw=raw_bytes,
                speed=0,
                direction=bool(b1 & 0x20),
                estop=(b1 & 0x0F) == 0x01,
            )
        return DCCPacket(PACKET_UNKNOWN, address=0, raw=raw_bytes)

    # Short 7-bit multi-function (locomotive) address: 1..127 (0AAAAAAA)
    if 1 <= a0 <= 127:
        return _decode_loco_instruction(a0, False, raw_bytes, 1, payload_len)

    # Basic and Extended Accessory decoders: 128..191 (10AAAAAA)
    if 128 <= a0 <= 191 and payload_len >= 2:
        b1 = raw_bytes[1]
        a_low = a0 & 0x3F
        # High 3 bits in byte 2 (bits 6..4) are ones-complement inverted per S-9.2.1.
        a_high = ((~b1) >> 4) & 0x07
        board_addr = (a_high << 6) | a_low
        port = (b1 >> 1) & 0x03

        # Standard NMRA/RCN-213 1-based linear accessory address:
        # board_addr 1, port 0 -> linear 1; board_addr 0 wraps to 2045..2048.
        if board_addr > 0:
            linear_addr = ((board_addr - 1) << 2) + port + 1
        else:
            linear_addr = 2045 + port
        linear_addr += accessory_offset

        # Basic Accessory: 10AAAAAA 1AAACDDR (C=active, DD=port 0..3, R=output 0/1)
        if b1 & 0x80:
            return DCCPacket(
                PACKET_ACCESSORY_BASIC,
                address=linear_addr,
                raw=raw_bytes,
                output=b1 & 0x01,
                active=bool(b1 & 0x08),
                board_address=board_addr,
                port=port,
            )

        # Extended Accessory (Signal Aspect): 10AAAAAA 0AAA0AA1 DDDDDDDD
        if (b1 & 0x01) == 0x01 and payload_len >= 3:
            return DCCPacket(
                PACKET_ACCESSORY_EXTENDED,
                address=linear_addr,
                raw=raw_bytes,
                aspect=raw_bytes[2],
                board_address=board_addr,
                port=port,
            )

        return DCCPacket(PACKET_UNKNOWN, address=linear_addr, raw=raw_bytes)

    # Extended 14-bit multi-function (locomotive) address: 192..231 (11AAAAAA AAAAAAAA)
    if 192 <= a0 <= 231 and payload_len >= 3:
        long_addr = ((a0 & 0x3F) << 8) | raw_bytes[1]
        return _decode_loco_instruction(long_addr, True, raw_bytes, 2, payload_len)

    return DCCPacket(PACKET_UNKNOWN, address=a0, raw=raw_bytes)
