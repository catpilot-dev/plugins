"""Tests for kwp.py: KWP2000 extended-address framing and DTC parsing.

Real frame: route 5be, DSC (0x29) empty fault memory reply on 0x629 =
f1 02 58 00 (pad bytes vary). Multi-frame replies are synthetic.
"""
import os
import sys

_PLUGIN_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _PLUGIN_DIR not in sys.path:
  sys.path.insert(0, _PLUGIN_DIR)

import pytest

import kwp


def test_constants_and_reply_id():
  assert kwp.TESTER == 0x6F1
  assert kwp.reply_id(0x29) == 0x629
  assert kwp.reply_id(0x12) == 0x612


def test_request_frame_read_dtc():
  assert kwp.request_frame(0x29, bytes([0x18, 0x02, 0xFF, 0xFF])) == bytes.fromhex("29041802ffff0000")


def test_request_frame_clear():
  assert kwp.request_frame(0x12, bytes([0x14, 0xFF, 0xFF])) == bytes.fromhex("120314ffff000000")


def test_frames_are_padded_with_zero_not_ff():
  # EGS (0x18) ignores FF-padded frames (routes 5c2-5c8); all frames pad with 0x00
  assert kwp.PAD == 0x00
  assert kwp.request_frame(0x18, bytes([0x18, 0x02, 0xFF, 0xFF])) == bytes.fromhex("18041802ffff0000")
  assert kwp.request_frame(0x18, b"\x3e")[3:] == bytes(5)
  assert kwp.flow_control_frame(0x18)[4:] == bytes(4)


def test_request_frame_too_long_raises():
  with pytest.raises(ValueError):
    kwp.request_frame(0x29, bytes(7))


def test_flow_control_frame():
  assert kwp.flow_control_frame(0x29) == bytes.fromhex("2930000200000000")


def test_single_frame_empty_memory_real_5be():
  r = kwp.Reassembler()
  payload = r.feed(bytes.fromhex("f1025800" "0000003c"))
  assert payload == b"\x58\x00"
  assert r.needs_flow_control is False
  assert kwp.parse_read_dtc(payload) == []


def test_single_frame_pad_ff():
  r = kwp.Reassembler()
  assert r.feed(bytes.fromhex("f1025800ffffffff")) == b"\x58\x00"


def test_multi_frame_two_codes():
  r = kwp.Reassembler()
  # total length 8: 58 02 5e 20 24 d3 4d 08
  assert r.feed(bytes.fromhex("f11008" "5802" "5e2024")) is None
  assert r.needs_flow_control is True
  payload = r.feed(bytes.fromhex("f121" "d34d08" "ffffff"))
  assert payload == bytes.fromhex("58025e2024d34d08")
  assert kwp.parse_read_dtc(payload) == [("5E20", 0x24), ("D34D", 0x08)]
  assert r.needs_flow_control is False


def test_multi_frame_three_consecutive_with_wrap():
  # 5 + 6 + 6 + ... : total 20 bytes -> FF(5) + CF1(6) + CF2(6) + CF3(3)
  data = bytes(range(1, 21))
  r = kwp.Reassembler()
  assert r.feed(bytes([0xF1, 0x10, 20]) + data[:5]) is None
  assert r.feed(bytes([0xF1, 0x21]) + data[5:11]) is None
  assert r.feed(bytes([0xF1, 0x22]) + data[11:17]) is None
  out = r.feed(bytes([0xF1, 0x23]) + data[17:20] + b"\xff\xff\xff")
  assert out == data


def test_consecutive_sequence_wraps_after_f():
  total = 5 + 6 * 16 + 2
  data = bytes(i & 0xFF for i in range(total))
  r = kwp.Reassembler()
  assert r.feed(bytes([0xF1, 0x10 | (total >> 8), total & 0xFF]) + data[:5]) is None
  pos = 5
  seq = 1
  out = None
  while pos < total:
    chunk = data[pos:pos + 6]
    chunk = chunk + b"\xff" * (6 - len(chunk))
    out = r.feed(bytes([0xF1, 0x20 | (seq & 0xF)]) + chunk)
    pos += 6
    seq += 1
  assert out == data


def test_frames_not_from_tester_address_ignored():
  r = kwp.Reassembler()
  assert r.feed(bytes.fromhex("29025800ffffffff")) is None
  assert r.feed(bytes.fromhex("00025800ffffffff")) is None


def test_short_or_empty_frames_ignored():
  r = kwp.Reassembler()
  assert r.feed(b"") is None
  assert r.feed(b"\xf1") is None
  assert r.feed(bytes.fromhex("f1990000")) is None   # garbage PCI type 9


def test_out_of_sequence_consecutive_resets():
  r = kwp.Reassembler()
  r.feed(bytes.fromhex("f11008" "5802" "5e2024"))
  # sequence 2 instead of 1
  assert r.feed(bytes.fromhex("f122" "d34d08" "ffffff")) is None
  # a correct CF now has nothing to attach to
  assert r.feed(bytes.fromhex("f121" "d34d08" "ffffff")) is None


def test_consecutive_without_first_frame_ignored():
  r = kwp.Reassembler()
  assert r.feed(bytes.fromhex("f121" "d34d08" "ffffff")) is None


def test_single_frame_declared_longer_than_frame_ignored():
  r = kwp.Reassembler()
  # L=7 is not valid for a single frame with extended addressing (max 6)
  assert r.feed(bytes.fromhex("f1075800000000ff")) is None
  assert r.feed(bytes.fromhex("f100ffffffffffff")) is None


def test_single_frame_after_aborted_multiframe_is_clean():
  r = kwp.Reassembler()
  r.feed(bytes.fromhex("f11008" "5802" "5e2024"))
  assert r.feed(bytes.fromhex("f1025800ffffffff")) == b"\x58\x00"
  assert r.needs_flow_control is False


def test_first_frame_too_short_total_ignored():
  r = kwp.Reassembler()
  # FF declaring total 3 (<7) is invalid: would have been a single frame
  assert r.feed(bytes.fromhex("f11003" "580000" "ffff")) is None
  assert r.needs_flow_control is False


def test_parse_read_dtc_length_mismatch():
  assert kwp.parse_read_dtc(b"\x58\x02\x5e\x20") is None
  assert kwp.parse_read_dtc(b"\x58\x01\x5e\x20\x24\x00") is None


def test_parse_read_dtc_not_positive_or_garbage():
  assert kwp.parse_read_dtc(b"") is None
  assert kwp.parse_read_dtc(b"\x58") is None
  assert kwp.parse_read_dtc(b"\x7f\x18\x22") is None
  assert kwp.parse_read_dtc(b"\x99\x00") is None


def test_parse_read_dtc_one_code():
  assert kwp.parse_read_dtc(b"\x58\x01\x5e\x20\x24") == [("5E20", 0x24)]
  assert kwp.parse_read_dtc(b"\x58\x01\x00\x0a\xff") == [("000A", 0xFF)]


def test_parse_negative():
  assert kwp.parse_negative(b"\x7f\x14\x22") == 0x22
  assert kwp.parse_negative(b"\x7f\x14\x78") == 0x78
  assert kwp.parse_negative(b"\x7f\x14") is None
  assert kwp.parse_negative(b"\x58\x00") is None
  assert kwp.parse_negative(b"") is None


def test_parse_clear():
  assert kwp.parse_clear(b"\x54\xff\xff") is True
  assert kwp.parse_clear(b"\x54") is True
  assert kwp.parse_clear(b"\x7f\x14\x22") is False
  assert kwp.parse_clear(b"\x58\x00") is False
  assert kwp.parse_clear(b"") is False
