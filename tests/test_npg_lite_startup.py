"""Verify the documented NPG Lite v0.1 idle startup frames without hardware."""

import unittest
from binascii import crc_hqx
from struct import Struct


BODY = Struct("<2sBBHHHBBBBHH")
IDLE_3 = bytes.fromhex("4348010001000100f40100000c02070007001b6b")
IDLE_6 = bytes.fromhex("4348010001000100f40100000c023f003f000d4e")


def with_crc(body):
    return body + crc_hqx(body, 0xFFFF).to_bytes(2, "little")


def check_idle_frame(frame):
    if len(frame) != BODY.size + 2:
        raise ValueError("length")
    if frame != with_crc(frame[:-2]):
        raise ValueError("CRC")
    magic, major, minor, profile, revision, rate, x, y, adc, encoding, active, available = (
        BODY.unpack(frame[:-2])
    )
    if (magic, major, minor, profile, revision, rate, x, y, adc, encoding) != (
        b"CH", 1, 0, 1, 1, 500, 0, 0, 12, 2
    ):
        raise ValueError("Lite v0.1 idle profile")
    if active != available or active not in (7, 63):
        raise ValueError("mask")
    return active


class IdleFramesTest(unittest.TestCase):
    def test_idle_3(self):
        self.assertEqual(check_idle_frame(IDLE_3), 7)

    def test_idle_6(self):
        self.assertEqual(check_idle_frame(IDLE_6), 63)

    def test_short_frame(self):
        with self.assertRaisesRegex(ValueError, "length"):
            check_idle_frame(IDLE_3[:-1])

    def test_corrupt_crc(self):
        with self.assertRaisesRegex(ValueError, "CRC"):
            check_idle_frame(IDLE_3[:-1] + bytes([IDLE_3[-1] ^ 1]))

    def test_invalid_mask_with_valid_crc(self):
        invalid = IDLE_3[:14] + b"\x80\x00" + IDLE_3[16:-2]
        with self.assertRaisesRegex(ValueError, "mask"):
            check_idle_frame(with_crc(invalid))


if __name__ == "__main__":
    unittest.main()
