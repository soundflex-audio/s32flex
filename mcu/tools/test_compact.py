import struct
import unittest
from compact import APP_MAX_BYTES, MAGIC, compact, expand, header


def template(data, prefix=256):
    return bytes(prefix) + MAGIC + struct.pack("<IIHH", len(data), len(data)+4, 0, len(data)) + data


class InitTests(unittest.TestCase):
    def test_various_runs(self):
        for data in (b"ABCD", bytes(1024)+b"DATA", b"HEAD"+bytes(1024),
                     b"1234"+bytes(4)+b"5678"+bytes(8)+b"END!", bytes(range(256))*70):
            raw = template(data)
            self.assertEqual(expand(raw), data)
            self.assertEqual(expand(compact(raw)), data)

    def test_guard_slot_and_sections(self):
        full = template(b"ABCD", APP_MAX_BYTES - 24)
        self.assertEqual(len(compact(full)), APP_MAX_BYTES)
        for bad in (bytes(16), full[1:], full[:-4], full+bytes(4), bytes(4)+full,
                    MAGIC+full, template(bytes(32)), template(bytes(20484))):
            with self.assertRaises(ValueError):
                compact(bad)

    def test_invalid_runs(self):
        good = compact(template(b"ABCD"+bytes(12)+b"EFGH"))
        pos, size = header(good)
        for record, offset, length in ((pos, 1, 4), (pos, 0, 0), (pos, size, 4),
                                      (pos+8, 0, 4), (pos+8, 4, 8), (pos, 0, 3)):
            bad = bytearray(good)
            struct.pack_into("<HH", bad, record, offset, length)
            with self.assertRaises(ValueError):
                expand(bad)
