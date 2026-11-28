"""Pure-Python + MicroPython Viper NMRA DCC bit-stream framer and packet decoder.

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

import array

try:
    import micropython
    from micropython import const
    _HAS_MICROPYTHON = True
except ImportError:
    _HAS_MICROPYTHON = False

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

# Framer state constants & state-array indices
_PREAMBLE = const(0)
_DATA_BYTE = const(1)
_SEPARATOR = const(2)

_ST_STATE = const(0)
_ST_ONES = const(1)
_ST_CUR_BYTE = const(2)
_ST_BIT_CNT = const(3)
_ST_BUF_LEN = const(4)
_ST_MIN_PRE = const(5)
_ST_SKIP_IDLE = const(6)
_ST_PKTS_VALID = const(7)
_ST_PKTS_BAD_XOR = const(8)
_ST_PKTS_BAD_LEN = const(9)


if _HAS_MICROPYTHON:
    @micropython.viper
    def _feed_bits(word: int, mask: int, st: ptr32, buf: ptr8, pkt_out: ptr8) -> int:
        """Viper-accelerated bit-framing loop (runs in ARM registers, zero boxing)."""
        state: int = st[0]
        ones: int = st[1]
        cur_byte: int = st[2]
        bit_cnt: int = st[3]
        buf_len: int = st[4]
        min_pre: int = st[5]
        skip_idle: int = st[6]
        res_len: int = 0

        while mask:
            bit: int = 1 if (word & mask) else 0
            mask >>= 1

            if state == 0:
                if bit:
                    ones += 1
                else:
                    if ones >= min_pre:
                        buf_len = 0
                        cur_byte = 0
                        bit_cnt = 0
                        state = 1
                    ones = 0
            elif state == 1:
                cur_byte = (cur_byte << 1) | bit
                bit_cnt += 1
                if bit_cnt == 8:
                    if buf_len >= 6:
                        st[9] += 1
                        buf_len = 0
                        state = 0
                        ones = 0
                    else:
                        buf[buf_len] = cur_byte
                        buf_len += 1
                        cur_byte = 0
                        bit_cnt = 0
                        state = 2
            else:
                if bit == 0:
                    state = 1
                else:
                    state = 0
                    ones = 1
                    pkt_len: int = buf_len
                    buf_len = 0
                    if pkt_len < 3 or pkt_len > 6:
                        st[9] += 1
                    else:
                        xor_sum: int = 0
                        i: int = 0
                        while i < pkt_len:
                            xor_sum ^= buf[i]
                            i += 1
                        if xor_sum != 0:
                            st[8] += 1
                        else:
                            st[7] += 1
                            if not (skip_idle and pkt_len == 3 and buf[0] == 0xFF and buf[1] == 0x00):
                                i = 0
                                while i < pkt_len:
                                    pkt_out[i] = buf[i]
                                    i += 1
                                res_len = pkt_len

        st[0] = state
        st[1] = ones
        st[2] = cur_byte
        st[3] = bit_cnt
        st[4] = buf_len
        return res_len
else:
    def _feed_bits(word, mask, st, buf, pkt_out):
        """Pure-Python bit-framing loop (used on CPython host tests)."""
        state = st[0]
        ones = st[1]
        cur_byte = st[2]
        bit_cnt = st[3]
        buf_len = st[4]
        min_pre = st[5]
        skip_idle = st[6]
        res_len = 0

        while mask:
            bit = 1 if (word & mask) else 0
            mask >>= 1

            if state == 0:
                if bit:
                    ones += 1
                else:
                    if ones >= min_pre:
                        buf_len = 0
                        cur_byte = 0
                        bit_cnt = 0
                        state = 1
                    ones = 0
            elif state == 1:
                cur_byte = (cur_byte << 1) | bit
                bit_cnt += 1
                if bit_cnt == 8:
                    if buf_len >= 6:
                        st[9] += 1
                        buf_len = 0
                        state = 0
                        ones = 0
                    else:
                        buf[buf_len] = cur_byte
                        buf_len += 1
                        cur_byte = 0
                        bit_cnt = 0
                        state = 2
            else:
                if bit == 0:
                    state = 1
                else:
                    state = 0
                    ones = 1
                    pkt_len = buf_len
                    buf_len = 0
                    if pkt_len < 3 or pkt_len > 6:
                        st[9] += 1
                    else:
                        xor_sum = 0
                        for i in range(pkt_len):
                            xor_sum ^= buf[i]
                        if xor_sum != 0:
                            st[8] += 1
                        else:
                            st[7] += 1
                            if not (skip_idle and pkt_len == 3 and buf[0] == 0xFF and buf[1] == 0x00):
                                for i in range(pkt_len):
                                    pkt_out[i] = buf[i]
                                res_len = pkt_len

        st[0] = state
        st[1] = ones
        st[2] = cur_byte
        st[3] = bit_cnt
        st[4] = buf_len
        return res_len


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
    Backed by a 10-word `array('i')` and two 6-byte buffers for Viper speed.
    """

    def __init__(self, min_preamble_bits=10, skip_idle=False):
        self.min_preamble_bits = min_preamble_bits
        self.skip_idle = skip_idle
        self._st = array.array(
            "i",
            [0, 0, 0, 0, 0, min_preamble_bits, 1 if skip_idle else 0, 0, 0, 0],
        )
        self._buf = bytearray(6)
        self._pkt_out = bytearray(6)
        self._pkt_out_mv = memoryview(self._pkt_out)
        self.bits_processed = 0

    @property
    def packets_valid(self):
        return self._st[_ST_PKTS_VALID]

    @property
    def packets_invalid_checksum(self):
        return self._st[_ST_PKTS_BAD_XOR]

    @property
    def packets_invalid_length(self):
        return self._st[_ST_PKTS_BAD_LEN]

    def reset(self):
        """Reset framing state (counters are preserved)."""
        st = self._st
        st[_ST_STATE] = _PREAMBLE
        st[_ST_ONES] = 0
        st[_ST_CUR_BYTE] = 0
        st[_ST_BIT_CNT] = 0
        st[_ST_BUF_LEN] = 0

    def packet_bytes(self, pkt_len):
        """Materialize `bytes` from the most recently framed packet."""
        return bytes(self._pkt_out_mv[:pkt_len])

    def feed_bit(self, bit):
        """Feed a single DCC bit (0 or 1).

        Returns a `bytes` object when a valid packet completes, else `None`.
        """
        self.bits_processed += 1
        pkt_len = _feed_bits(1 if bit else 0, 1, self._st, self._buf, self._pkt_out)
        if pkt_len:
            return bytes(self._pkt_out_mv[:pkt_len])
        return None

    def feed_byte(self, byte):
        """Feed 8 bits MSB-first from an integer byte (0..255)."""
        self.bits_processed += 8
        pkt_len = _feed_bits(byte & 0xFF, 0x80, self._st, self._buf, self._pkt_out)
        if pkt_len:
            return [bytes(self._pkt_out_mv[:pkt_len])]
        return []

    def feed_word30(self, word, out=None, invert=False, on_packet=None):
        """Feed 30 bits MSB-first from a 30-bit PIO word (Viper fast path)."""
        if invert:
            word ^= 0x3FFFFFFF
        self.bits_processed += 30
        pkt_len = _feed_bits(word, 0x20000000, self._st, self._buf, self._pkt_out)
        if pkt_len:
            if on_packet is not None:
                on_packet(self._pkt_out, pkt_len)
            elif out is not None:
                out.append(bytes(self._pkt_out_mv[:pkt_len]))
            else:
                return [bytes(self._pkt_out_mv[:pkt_len])]
        return out if (out is not None or on_packet is not None) else []

    def feed_word32(self, word, out=None, invert=False, on_packet=None):
        """Feed 32 bits MSB-first from a 32-bit word (two 16-bit Viper calls)."""
        packets = out if (out is not None or on_packet is not None) else []
        hi = (word >> 16) & 0xFFFF
        lo = word & 0xFFFF
        if invert:
            hi ^= 0xFFFF
            lo ^= 0xFFFF

        st = self._st
        buf = self._buf
        pkt_out = self._pkt_out
        for half in (hi, lo):
            pkt_len = _feed_bits(half, 0x8000, st, buf, pkt_out)
            if pkt_len:
                if on_packet is not None:
                    on_packet(pkt_out, pkt_len)
                else:
                    packets.append(bytes(self._pkt_out_mv[:pkt_len]))

        self.bits_processed += 32
        return packets


def _decode_loco_instruction(addr, is_long, raw_bytes, offset, payload_len):
    """Decode a multi-function (locomotive) instruction payload without slice allocs."""
    instr_len = payload_len - offset
    if instr_len <= 0:
        return DCCPacket(PACKET_UNKNOWN, address=addr, is_long_address=is_long, raw=raw_bytes)

    b0 = raw_bytes[offset]

    # 01DCSSSS : 28-step speed and direction (NMRA S-9.2.1)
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

    # 100DDDDD : Function Group 1 (F0-F4)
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

    # 1011DDDD : Function Group 2 (F5-F8)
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

    # 1010DDDD : Function Group 2 (F9-F12)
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

    # 11011110 DDDDDDDD : Feature Expansion F13-F20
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

    # 11011111 DDDDDDDD : Feature Expansion F21-F28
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

    # 0001CCCC DDDDDDDD : Consist Control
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
    """Decode a validated raw DCC packet (including trailing XOR byte)."""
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

    # Short 7-bit multi-function (locomotive) address: 1..127
    if 1 <= a0 <= 127:
        return _decode_loco_instruction(a0, False, raw_bytes, 1, payload_len)

    # Basic and Extended Accessory decoders: 128..191
    if 128 <= a0 <= 191 and payload_len >= 2:
        b1 = raw_bytes[1]
        a_low = a0 & 0x3F
        a_high = ((~b1) >> 4) & 0x07
        board_addr = (a_high << 6) | a_low
        port = (b1 >> 1) & 0x03

        if board_addr > 0:
            linear_addr = ((board_addr - 1) << 2) + port + 1
        else:
            linear_addr = 2045 + port
        linear_addr += accessory_offset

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

    # Extended 14-bit multi-function (locomotive) address: 192..231
    if 192 <= a0 <= 231 and payload_len >= 3:
        long_addr = ((a0 & 0x3F) << 8) | raw_bytes[1]
        return _decode_loco_instruction(long_addr, True, raw_bytes, 2, payload_len)

    return DCCPacket(PACKET_UNKNOWN, address=a0, raw=raw_bytes)
