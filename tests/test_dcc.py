"""Host-side unit tests and cycle-accurate PIO waveform simulator for pyDCC."""

import unittest

from dcc_decoder import DCCDecoder
from dcc_pio import DCC_PIO_PROGRAM, DCCPIOReceiver
from dcc_protocol import (
    CV_OP_VERIFY,
    CV_OP_WRITE,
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


def make_packet_bytes(*payload):
    """Append the NMRA XOR error-detection byte to `payload`."""
    xor_val = 0
    for b in payload:
        xor_val ^= b
    return bytes(payload) + bytes([xor_val])


def encode_dcc_bits(packets, preamble_bits=14, share_end_bit=False):
    """Convert raw packet byte sequences into a list of DCC bits (0/1)."""
    bits = []
    for idx, pkt in enumerate(packets):
        p_bits = preamble_bits - 1 if (share_end_bit and idx > 0) else preamble_bits
        bits.extend([1] * p_bits)
        for b in pkt:
            bits.append(0)  # Start bit (or byte separator)
            for shift in range(7, -1, -1):
                bits.append((b >> shift) & 1)
        bits.append(1)  # Packet end bit
    return bits


def synthesize_dcc_waveform(bits, one_half_us=58, zero_half_us=100, inverted=False):
    """Synthesize a 1 us-per-sample digital waveform for a sequence of DCC bits."""
    samples = []
    high = 0 if inverted else 1
    low = 1 if inverted else 0
    for bit in bits:
        half = one_half_us if bit else zero_half_us
        samples.extend([high] * half)
        samples.extend([low] * half)
    return samples


def simulate_pio_program(program, samples):
    """Cycle-accurate simulator of the 5-instruction RP2350 PIO bit-sampler.

    Executes `program` at 1 cycle per sample, packing sampled bits MSB-first
    into 32-bit words (`in_shift_right=False`, `auto_push=True`, `push_threshold=32`).
    """
    pc = 0
    delay = 0
    isr = 0
    isr_bits = 0
    words = []
    wrap_target = 0
    wrap = len(program) - 1

    for pin_val in samples:
        if delay > 0:
            delay -= 1
            continue

        # Execute instruction at pc
        while True:
            instr = program[pc]
            opcode = (instr >> 13) & 0x7
            instr_delay = (instr >> 8) & 0x1F

            if opcode == 0b001:  # WAIT
                pol = (instr >> 7) & 0x1
                src = (instr >> 5) & 0x3
                assert src == 0b01  # pin
                if pin_val == pol:
                    delay = instr_delay
                    pc = wrap_target if pc == wrap else pc + 1
                # else: stall at same pc for this cycle
                break
            elif opcode == 0b101:  # MOV (used for NOP = mov y, y)
                delay = instr_delay
                pc = wrap_target if pc == wrap else pc + 1
                break
            elif opcode == 0b010:  # IN
                src = (instr >> 5) & 0x7
                bit_count = instr & 0x1F
                if bit_count == 0:
                    bit_count = 32
                assert src == 0b000  # pins
                assert bit_count == 1
                isr = ((isr << 1) | (pin_val & 1)) & 0xFFFFFFFF
                isr_bits += 1
                if isr_bits == 32:
                    words.append(isr)
                    isr = 0
                    isr_bits = 0
                delay = instr_delay
                pc = wrap_target if pc == wrap else pc + 1
                break
            else:
                raise AssertionError("Unexpected PIO opcode: %s" % bin(opcode))

    return words


class TestPIOProgram(unittest.TestCase):
    def test_pio_instruction_encoding(self):
        self.assertEqual(len(DCC_PIO_PROGRAM), 5)

        # 0: wait 0 pin 0 (0x2020)
        i0 = DCC_PIO_PROGRAM[0]
        self.assertEqual((i0 >> 13) & 0x7, 0b001)
        self.assertEqual((i0 >> 8) & 0x1F, 0)
        self.assertEqual((i0 >> 7) & 0x1, 0)
        self.assertEqual((i0 >> 5) & 0x3, 0b01)
        self.assertEqual(i0 & 0x1F, 0)

        # 1: wait 1 pin 0 [31] (0x3FA0)
        i1 = DCC_PIO_PROGRAM[1]
        self.assertEqual((i1 >> 13) & 0x7, 0b001)
        self.assertEqual((i1 >> 8) & 0x1F, 31)
        self.assertEqual((i1 >> 7) & 0x1, 1)
        self.assertEqual((i1 >> 5) & 0x3, 0b01)
        self.assertEqual(i1 & 0x1F, 0)

        # 2: nop [31] (mov y, y [31] = 0xBF42)
        i2 = DCC_PIO_PROGRAM[2]
        self.assertEqual((i2 >> 13) & 0x7, 0b101)
        self.assertEqual((i2 >> 8) & 0x1F, 31)

        # 3: nop [12] (mov y, y [12] = 0xAC42)
        i3 = DCC_PIO_PROGRAM[3]
        self.assertEqual((i3 >> 13) & 0x7, 0b101)
        self.assertEqual((i3 >> 8) & 0x1F, 12)

        # 4: in pins, 1 (0x4001)
        i4 = DCC_PIO_PROGRAM[4]
        self.assertEqual((i4 >> 13) & 0x7, 0b010)
        self.assertEqual((i4 >> 8) & 0x1F, 0)
        self.assertEqual((i4 >> 5) & 0x7, 0b000)
        self.assertEqual(i4 & 0x1F, 1)

        # Total cycles from rising edge detection to `in pins, 1` execution:
        # 1 (wait 1) + 31 + 1 (nop) + 31 + 1 (nop) + 12 = 77 cycles = 77 us @ 1 MHz
        total_delay = (
            1 + ((i1 >> 8) & 0x1F)
            + 1 + ((i2 >> 8) & 0x1F)
            + 1 + ((i3 >> 8) & 0x1F)
        )
        self.assertEqual(total_delay, 77)

    def test_pio_waveform_simulation_across_nmra_timings(self):
        raw_pkts = [
            make_packet_bytes(0x03, 0x3F, 0x80 | 50),  # Loco 3, 128-step FWD 49
            make_packet_bytes(0xFF, 0x00),             # Idle
            make_packet_bytes(0x81, 0xF8),             # Basic accessory
        ]
        bits = encode_dcc_bits(raw_pkts, preamble_bits=14, share_end_bit=True)
        # Pad trailing 1s to flush the last 32-bit PIO word
        bits.extend([1] * 64)

        timings = [
            (52, 90, False),   # NMRA minimum half-periods, normal polarity
            (58, 100, False),  # NMRA nominal, normal polarity
            (64, 500, False),  # NMRA max '1' and stretched '0', normal polarity
            (58, 100, True),   # Inverted optocoupler polarity
        ]

        for one_us, zero_us, inverted in timings:
            samples = synthesize_dcc_waveform(
                bits, one_half_us=one_us, zero_half_us=zero_us, inverted=inverted
            )
            words = simulate_pio_program(DCC_PIO_PROGRAM, samples)
            framer = DCCBitFramer()
            recovered = []
            for w in words:
                framer.feed_word32(w ^ 0xFFFFFFFF, recovered)

            self.assertEqual(
                recovered,
                raw_pkts,
                "Failed for one=%dus zero=%dus inverted=%s" % (one_us, zero_us, inverted),
            )


class TestDCCBitFramer(unittest.TestCase):
    def test_minimum_and_rejected_preamble(self):
        pkt = make_packet_bytes(3, 0x65)

        # 10-bit preamble should succeed
        framer_ok = DCCBitFramer(min_preamble_bits=10)
        bits_ok = encode_dcc_bits([pkt], preamble_bits=10)
        res_ok = [b for bit in bits_ok for b in [framer_ok.feed_bit(bit)] if b is not None]
        self.assertEqual(res_ok, [pkt])
        self.assertEqual(framer_ok.packets_valid, 1)

        # 9-bit preamble should be rejected
        framer_bad = DCCBitFramer(min_preamble_bits=10)
        bits_bad = encode_dcc_bits([pkt], preamble_bits=9)
        res_bad = [b for bit in bits_bad for b in [framer_bad.feed_bit(bit)] if b is not None]
        self.assertEqual(res_bad, [])
        self.assertEqual(framer_bad.packets_valid, 0)

    def test_bad_checksum_and_bad_length(self):
        framer = DCCBitFramer()

        # Bad XOR checksum
        bad_xor = bytes([0x03, 0x65, 0x00])
        for bit in encode_dcc_bits([bad_xor]):
            self.assertIsNone(framer.feed_bit(bit))
        self.assertEqual(framer.packets_invalid_checksum, 1)
        self.assertEqual(framer.packets_valid, 0)

        # Too short (2 bytes)
        short_pkt = make_packet_bytes(0x03)
        for bit in encode_dcc_bits([short_pkt]):
            self.assertIsNone(framer.feed_bit(bit))
        self.assertEqual(framer.packets_invalid_length, 1)

        # Too long (7 bytes)
        long_pkt = make_packet_bytes(1, 2, 3, 4, 5, 6)
        for bit in encode_dcc_bits([long_pkt]):
            self.assertIsNone(framer.feed_bit(bit))
        self.assertEqual(framer.packets_invalid_length, 2)

    def test_shared_end_bit_and_word32_boundary_alignment(self):
        pkts = [
            make_packet_bytes(3, 0x3F, 0x85),
            make_packet_bytes(4, 0x90),
            make_packet_bytes(0xFF, 0x00),
        ]
        # Share end bit with next preamble (minimum 10 bits total: 1 end + 9 preamble)
        bits = encode_dcc_bits(pkts, preamble_bits=10, share_end_bit=True)

        # Offset by 5 leading zeros to force arbitrary 32-bit word boundaries
        padded = [0, 0, 0, 0, 0] + bits + [1] * 32
        framer = DCCBitFramer(min_preamble_bits=10)
        recovered = []
        for i in range(0, len(padded) - 31, 32):
            word = 0
            for b in padded[i : i + 32]:
                word = (word << 1) | b
            framer.feed_word32(word, recovered)

        self.assertEqual(recovered, pkts)
        self.assertEqual(framer.packets_valid, 3)


class TestDCCProtocolDecode(unittest.TestCase):
    def test_idle_reset_and_broadcast_stop(self):
        idle = decode_packet(make_packet_bytes(0xFF, 0x00))
        self.assertEqual(idle.kind, PACKET_IDLE)

        reset = decode_packet(make_packet_bytes(0x00, 0x00))
        self.assertEqual(reset.kind, PACKET_RESET)
        self.assertEqual(reset.address, 0)

        stop = decode_packet(make_packet_bytes(0x00, 0x60))
        self.assertEqual(stop.kind, PACKET_STOP)
        self.assertTrue(stop.direction)
        self.assertFalse(stop.estop)

        estop = decode_packet(make_packet_bytes(0x00, 0x41))
        self.assertEqual(estop.kind, PACKET_STOP)
        self.assertFalse(estop.direction)
        self.assertTrue(estop.estop)

    def test_28_step_speed_short_and_long(self):
        # Short addr 3, FWD stop (01100000 = 0x60)
        p0 = decode_packet(make_packet_bytes(3, 0x60))
        self.assertEqual(p0.kind, PACKET_SPEED_28)
        self.assertEqual(p0.address, 3)
        self.assertFalse(p0.is_long_address)
        self.assertTrue(p0.direction)
        self.assertEqual(p0.speed, 0)
        self.assertFalse(p0.estop)

        # Short addr 3, REV estop (01000001 = 0x41)
        p_es = decode_packet(make_packet_bytes(3, 0x41))
        self.assertFalse(p_es.direction)
        self.assertTrue(p_es.estop)
        self.assertEqual(p_es.speed, 0)

        # Short addr 3, FWD step 1 (S=2, C=0 -> 01100010 = 0x62)
        p1 = decode_packet(make_packet_bytes(3, 0x62))
        self.assertEqual(p1.speed, 1)

        # Short addr 3, FWD step 2 (S=2, C=1 -> 01110010 = 0x72)
        p2 = decode_packet(make_packet_bytes(3, 0x72))
        self.assertEqual(p2.speed, 2)

        # Long addr 1234, REV step 28 (S=15, C=1 -> 01011111 = 0x5F)
        hi = 0xC0 | ((1234 >> 8) & 0x3F)
        lo = 1234 & 0xFF
        p28 = decode_packet(make_packet_bytes(hi, lo, 0x5F))
        self.assertEqual(p28.kind, PACKET_SPEED_28)
        self.assertEqual(p28.address, 1234)
        self.assertTrue(p28.is_long_address)
        self.assertFalse(p28.direction)
        self.assertEqual(p28.speed, 28)

    def test_128_step_speed(self):
        # Long addr 4500, FWD speed 126 (0xFF)
        hi = 0xC0 | ((4500 >> 8) & 0x3F)
        lo = 4500 & 0xFF
        p = decode_packet(make_packet_bytes(hi, lo, 0x3F, 0xFF))
        self.assertEqual(p.kind, PACKET_SPEED_128)
        self.assertEqual(p.address, 4500)
        self.assertTrue(p.is_long_address)
        self.assertTrue(p.direction)
        self.assertEqual(p.speed, 126)
        self.assertFalse(p.estop)

        # Short addr 10, REV estop (0x01)
        pe = decode_packet(make_packet_bytes(10, 0x3F, 0x01))
        self.assertFalse(pe.direction)
        self.assertTrue(pe.estop)
        self.assertEqual(pe.speed, 0)

    def test_function_groups(self):
        # F0-F4: F0=1, F1=1, F4=1 -> 1001 1001 = 0x99
        fg1 = decode_packet(make_packet_bytes(5, 0x99))
        self.assertEqual(fg1.kind, PACKET_FUNC_GROUP_1)
        self.assertEqual(fg1.functions, {0: True, 1: True, 2: False, 3: False, 4: True})

        # F5-F8: F6=1, F8=1 -> 1011 1010 = 0xBA
        fg2 = decode_packet(make_packet_bytes(5, 0xBA))
        self.assertEqual(fg2.kind, PACKET_FUNC_GROUP_2_5_8)
        self.assertEqual(fg2.functions, {5: False, 6: True, 7: False, 8: True})

        # F9-F12: F9=1, F11=1 -> 1010 0101 = 0xA5
        fg3 = decode_packet(make_packet_bytes(5, 0xA5))
        self.assertEqual(fg3.kind, PACKET_FUNC_GROUP_2_9_12)
        self.assertEqual(fg3.functions, {9: True, 10: False, 11: True, 12: False})

        # F13-F20: F13=1, F20=1 -> 0xDE, 0x81
        fg4 = decode_packet(make_packet_bytes(5, 0xDE, 0x81))
        self.assertEqual(fg4.kind, PACKET_FUNC_13_20)
        self.assertTrue(fg4.functions[13])
        self.assertFalse(fg4.functions[14])
        self.assertTrue(fg4.functions[20])

        # F21-F28: F22=1, F28=1 -> 0xDF, 0x82
        fg5 = decode_packet(make_packet_bytes(5, 0xDF, 0x82))
        self.assertEqual(fg5.kind, PACKET_FUNC_21_28)
        self.assertTrue(fg5.functions[22])
        self.assertTrue(fg5.functions[28])

    def test_accessory_basic_and_extended(self):
        # Basic accessory: board=1 (a_low=1, a_high=0 -> ~a_high=7), port=2, active=1, out=1
        # byte0 = 0x80 | 1 = 0x81
        # byte1 = 0x80 | (7 << 4) | (1 << 3) | (2 << 1) | 1 = 0xFD
        # linear = ((1 - 1) << 2) + 2 + 1 = 3
        acc = decode_packet(make_packet_bytes(0x81, 0xFD))
        self.assertEqual(acc.kind, PACKET_ACCESSORY_BASIC)
        self.assertEqual(acc.board_address, 1)
        self.assertEqual(acc.port, 2)
        self.assertEqual(acc.address, 3)
        self.assertEqual(acc.output, 1)
        self.assertTrue(acc.active)

        # High board address test: board=257 (a_high=4, a_low=1 -> ~a_high=3)
        # byte0 = 0x81, byte1 = 0x80 | (3 << 4) | 0x08 | 0x00 | 0x00 = 0xB8
        acc_hi = decode_packet(make_packet_bytes(0x81, 0xB8))
        self.assertEqual(acc_hi.board_address, 257)
        self.assertEqual(acc_hi.port, 0)
        self.assertEqual(acc_hi.address, 1025)
        self.assertEqual(acc_hi.output, 0)
        self.assertTrue(acc_hi.active)

        # Extended accessory: board=1 (a_low=1, ~a_high=7), port=1, aspect=12
        # byte0 = 0x81, byte1 = 0x00 | (7 << 4) | (1 << 1) | 0x01 = 0x73
        ext = decode_packet(make_packet_bytes(0x81, 0x73, 12))
        self.assertEqual(ext.kind, PACKET_ACCESSORY_EXTENDED)
        self.assertEqual(ext.board_address, 1)
        self.assertEqual(ext.port, 1)
        self.assertEqual(ext.address, 2)
        self.assertEqual(ext.aspect, 12)

    def test_cv_access(self):
        # Write CV29 = 6 on loco 3:
        # cv_idx = 29 - 1 = 28 (0x01C), op = 3 (write) -> b0 = 0xE0 | (3 << 2) | 0 = 0xEC
        p_wr = decode_packet(make_packet_bytes(3, 0xEC, 28, 6))
        self.assertEqual(p_wr.kind, PACKET_CV_ACCESS)
        self.assertEqual(p_wr.cv_op, CV_OP_WRITE)
        self.assertEqual(p_wr.cv_number, 29)
        self.assertEqual(p_wr.cv_value, 6)

        # Verify CV1024 = 42 on loco 3:
        # cv_idx = 1023 (0x3FF), op = 1 -> b0 = 0xE0 | (1 << 2) | 0x03 = 0xE7, b1 = 0xFF
        p_vf = decode_packet(make_packet_bytes(3, 0xE7, 0xFF, 42))
        self.assertEqual(p_vf.cv_op, CV_OP_VERIFY)
        self.assertEqual(p_vf.cv_number, 1024)
        self.assertEqual(p_vf.cv_value, 42)


class _MockPIOReceiver:
    def __init__(self, words):
        self._words = list(words)
        self.deinit_called = False

    def read_into_framer(self, framer, packets=None, on_packet=None):
        pkts = packets if (packets is not None or on_packet is not None) else []
        for w in self._words:
            framer.feed_word32(w, pkts, True, on_packet)
        self._words.clear()
        return pkts

    def deinit(self):
        self.deinit_called = True


class TestDCCDecoderIntegration(unittest.TestCase):
    def _encode_words(self, raw_pkts):
        bits = encode_dcc_bits(raw_pkts, preamble_bits=14, share_end_bit=True)
        bits.extend([1] * 32)
        words = []
        for i in range(0, len(bits) - 31, 32):
            w = 0
            for b in bits[i : i + 32]:
                sampled = 0 if b else 1
                w = (w << 1) | sampled
            words.append(w)
        return words

    def test_filtering_and_callbacks(self):
        raw_pkts = [
            make_packet_bytes(0xFF, 0x00),         # Idle (ignored)
            make_packet_bytes(3, 0x3F, 0x80 | 20), # Loco 3 speed (passes)
            make_packet_bytes(7, 0x91),            # Loco 7 F0+F1 (filtered out)
            make_packet_bytes(0x81, 0xF9),         # Basic accessory addr 1 (passes)
            make_packet_bytes(0x83, 0xFB),         # Basic accessory addr 10 (passes)
            make_packet_bytes(0x00, 0x00),         # Broadcast reset (passes)
        ]
        words = self._encode_words(raw_pkts)

        mock_rx = _MockPIOReceiver(words)
        seen_speed = []
        seen_accessory = []
        seen_reset = []
        seen_all = []

        with DCCDecoder(address=3, ignore_idle=True, receiver=mock_rx) as dec:
            dec.on_speed = seen_speed.append
            dec.on_accessory = seen_accessory.append
            dec.on_reset = seen_reset.append
            dec.on_packet = seen_all.append
            pkts = dec.poll()

        self.assertTrue(mock_rx.deinit_called)
        self.assertEqual(len(pkts), 4)
        self.assertEqual(pkts[0].kind, PACKET_SPEED_128)
        self.assertEqual(pkts[0].address, 3)
        self.assertEqual(pkts[0].speed, 19)
        self.assertEqual(pkts[1].kind, PACKET_ACCESSORY_BASIC)
        self.assertEqual(pkts[1].address, 1)
        self.assertEqual(pkts[2].kind, PACKET_ACCESSORY_BASIC)
        self.assertEqual(pkts[2].address, 10)
        self.assertEqual(pkts[3].kind, PACKET_RESET)
        self.assertEqual(len(seen_speed), 1)
        self.assertEqual(len(seen_accessory), 2)
        self.assertEqual(len(seen_reset), 1)
        self.assertEqual(len(seen_all), 4)
        self.assertEqual(dec.stats["packets_valid"], 6)

    def test_accessory_address_filter(self):
        raw_pkts = [
            make_packet_bytes(0x81, 0xF9),  # Basic accessory addr 1 (filtered out)
            make_packet_bytes(0x83, 0xFB),  # Basic accessory addr 10 (passes)
        ]
        mock_rx = _MockPIOReceiver(self._encode_words(raw_pkts))
        with DCCDecoder(address=3, accessory_address=10, receiver=mock_rx) as dec:
            pkts = dec.poll()

        self.assertEqual(len(pkts), 1)
        self.assertEqual(pkts[0].kind, PACKET_ACCESSORY_BASIC)
        self.assertEqual(pkts[0].address, 10)

    def test_only_changes_filtering(self):
        # First poll: speed=10, F0=1 F1=0, accessory 1 out=1
        batch1 = [
            make_packet_bytes(3, 0x3F, 0x80 | 11),
            make_packet_bytes(3, 0x90),            # F0=1, F1..F4=0
            make_packet_bytes(0x81, 0xF9),         # Acc 1 out=1 active=True
        ]
        # Second poll: identical refresh + F1 toggled to 1
        batch2 = [
            make_packet_bytes(3, 0x3F, 0x80 | 11), # Duplicate speed -> suppressed
            make_packet_bytes(3, 0x91),            # Only F1 changed -> {1: True}
            make_packet_bytes(0x81, 0xF9),         # Duplicate accessory -> suppressed
        ]
        mock_rx = _MockPIOReceiver(self._encode_words(batch1))
        dec = DCCDecoder(address=3, only_changes=True, signal_timeout=None, receiver=mock_rx)

        pkts1 = dec.poll()
        self.assertEqual(len(pkts1), 3)
        self.assertEqual(pkts1[1].functions, {0: True, 1: False, 2: False, 3: False, 4: False})

        mock_rx._words = self._encode_words(batch2)
        pkts2 = dec.poll()
        self.assertEqual(len(pkts2), 1)
        self.assertEqual(pkts2[0].functions, {1: True})

        # After reset_change_cache(), same packets are emitted again
        dec.reset_change_cache()
        mock_rx._words = self._encode_words(batch2)
        pkts3 = dec.poll()
        self.assertEqual(len(pkts3), 3)
        dec.deinit()

    def test_signal_loss_detection(self):
        now = [10.0]
        mock_rx = _MockPIOReceiver(self._encode_words([make_packet_bytes(3, 0x3F, 0x80 | 5)]))
        losses = []

        dec = DCCDecoder(
            address=3,
            only_changes=True,
            signal_timeout=0.5,
            receiver=mock_rx,
            clock=lambda: now[0],
        )
        dec.on_signal_loss = lambda: losses.append(now[0])

        # Packet received -> signal active
        dec.poll()
        self.assertTrue(dec.has_signal)
        self.assertEqual(losses, [])

        # Before timeout -> still active
        now[0] = 10.4
        dec.poll()
        self.assertTrue(dec.has_signal)
        self.assertEqual(losses, [])

        # At timeout -> fires on_signal_loss once and clears change cache
        now[0] = 10.5
        dec.poll()
        self.assertFalse(dec.has_signal)
        self.assertEqual(losses, [10.5])

        # Subsequent empty polls do not re-fire until signal returns
        now[0] = 11.0
        dec.poll()
        self.assertEqual(losses, [10.5])

        # Same speed packet after signal loss is emitted again (cache was cleared)
        mock_rx._words = self._encode_words([make_packet_bytes(3, 0x3F, 0x80 | 5)])
        pkts = dec.poll()
        self.assertTrue(dec.has_signal)
        self.assertEqual(len(pkts), 1)
        dec.deinit()

    def test_cv_write_two_packet_confirmation(self):
        # CV29 = 6 write packet on loco 3
        cv_wr = make_packet_bytes(3, 0xEC, 28, 6)
        cv_wr_other = make_packet_bytes(3, 0xEC, 28, 7)
        idle = make_packet_bytes(0xFF, 0x00)

        # 1st write held, intervening idle allowed, 2nd identical write fires on_cv
        words = self._encode_words([cv_wr, idle, cv_wr])
        mock_rx = _MockPIOReceiver(words)
        cv_events = []
        dec = DCCDecoder(address=3, confirm_cv_writes=True, receiver=mock_rx)
        dec.on_cv = cv_events.append

        pkts = dec.poll()
        self.assertEqual(len(pkts), 1)
        self.assertEqual(pkts[0].kind, PACKET_CV_ACCESS)
        self.assertEqual(pkts[0].cv_number, 29)
        self.assertEqual(pkts[0].cv_value, 6)
        self.assertEqual(len(cv_events), 1)

        # Mismatched consecutive write does not confirm
        mock_rx._words = self._encode_words([cv_wr, cv_wr_other])
        self.assertEqual(dec.poll(), [])

        # confirm_cv_writes=False dispatches on first write
        dec2 = DCCDecoder(
            address=3,
            confirm_cv_writes=False,
            receiver=_MockPIOReceiver(self._encode_words([cv_wr])),
        )
        self.assertEqual(len(dec2.poll()), 1)
        dec.deinit()
        dec2.deinit()

    def test_accessory_offset_and_pio_receiver(self):
        # Basic accessory addr 1 with +4 offset -> addr 5
        pkt = make_packet_bytes(0x81, 0xF9)
        self.assertEqual(decode_packet(pkt, accessory_offset=4).address, 5)
        self.assertEqual(decode_packet(pkt, accessory_offset=-4).address, -3)

        # Fake MicroPython rp2.StateMachine supporting rx_fifo() / get() / active()
        # with 30-bit words (matching push_thresh=30).
        bits = encode_dcc_bits([pkt], preamble_bits=14)
        bits.extend([1] * 30)
        words = []
        for i in range(0, len(bits) - 29, 30):
            w = 0
            for b in bits[i : i + 30]:
                w = (w << 1) | (0 if b else 1)
            words.append(w)

        class _FakeMicroPythonSM:
            def __init__(self, fifo_words):
                self._fifo = list(fifo_words)
                self.is_active = True

            def rx_fifo(self):
                return len(self._fifo)

            def get(self):
                return self._fifo.pop(0)

            def active(self, val):
                self.is_active = bool(val)

        fake_sm = _FakeMicroPythonSM(words)
        expected_fifo = len(words)
        rx = DCCPIOReceiver(_sm=fake_sm)
        self.assertEqual(rx.in_waiting, expected_fifo)
        dec = DCCDecoder(accessory_offset=4, receiver=rx)
        pkts = dec.poll()
        fifo_max = dec.stats["fifo_high_water"]
        dec.deinit()

        self.assertFalse(fake_sm.is_active)
        self.assertEqual(fifo_max, expected_fifo)
        self.assertEqual(len(pkts), 1)
        self.assertEqual(pkts[0].address, 5)

    def test_idle_stream_keeps_signal_without_allocating_packets(self):
        now = [1.0]
        idle = make_packet_bytes(0xFF, 0x00)
        mock_rx = _MockPIOReceiver(self._encode_words([idle, idle]))
        losses = []
        dec = DCCDecoder(
            address=3,
            ignore_idle=True,
            signal_timeout=0.5,
            receiver=mock_rx,
            clock=lambda: now[0],
        )
        dec.on_signal_loss = lambda: losses.append(now[0])

        pkts = dec.poll()
        self.assertEqual(pkts, [])
        self.assertTrue(dec.has_signal)
        self.assertEqual(dec.stats["packets_valid"], 2)
        self.assertEqual(losses, [])

        now[0] = 1.4
        dec.poll()
        self.assertTrue(dec.has_signal)
        self.assertEqual(losses, [])
        dec.deinit()


if __name__ == "__main__":
    unittest.main()
