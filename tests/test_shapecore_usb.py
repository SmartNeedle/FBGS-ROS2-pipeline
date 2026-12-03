import sys
from pathlib import Path
import unittest

try:
    import numpy as np
except ImportError:
    np = None

if np is not None:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] /
                          "ros2_fbg_shape_pipeline_cpp" / "tools"))
    import decode_shapecore_usb as decoder


@unittest.skipUnless(np is not None, "offline decoder requires NumPy")
class ShapeCoreUsbTests(unittest.TestCase):
    def setUp(self):
        self.rng = np.random.default_rng(67)
        self.spectra = self.rng.integers(0, 60000, (240, 512), dtype=np.uint16)
        self.headers = (((np.arange(240) + 2) % 16) << 12).astype(np.uint16)

    def test_alignment_across_transfer_boundaries(self):
        raw = np.column_stack((self.headers, self.spectra)).astype(">u2").tobytes()
        partial = raw[21:-14]
        joined = b"".join(partial[i:i + 2048] for i in range(0, len(partial), 2048))
        phase, headers, spectra = decoder.decode_records(joined)
        self.assertEqual(phase, decoder.RECORD_BYTES - 21)
        np.testing.assert_array_equal(headers, self.headers[1:-1])
        np.testing.assert_array_equal(spectra, self.spectra[1:-1])

    def test_counter_discontinuity(self):
        headers = self.headers.copy()
        headers[120] ^= 0x1000
        raw = np.column_stack((headers, self.spectra)).astype(">u2").tobytes()
        with self.assertRaisesRegex(ValueError, "counter discontinuity"):
            decoder.decode_records(raw)

    def test_tcp_pairing_keeps_unknown_fifth_slot_out(self):
        counts = 20 + 5 * np.arange(36)[:, None] + np.arange(4)
        usb_times = np.arange(len(self.spectra)) * 0.002
        power = self.spectra[counts] + 35
        status = np.zeros_like(counts)
        status[2, 1] = 13
        indexes, stats = decoder.compare_spectra(
            counts, status, power, usb_times[counts[:, -1]] + 0.01,
            self.headers, self.spectra, usb_times)
        np.testing.assert_array_equal(indexes, counts)
        self.assertEqual(stats["spectra_pairs"], 144)
        self.assertEqual(stats["optical_error_frames_per_core"], [0, 1, 0, 0])
        self.assertEqual(stats["held_out_corrected_mean_absolute_error_per_core"], [0.0] * 4)


if __name__ == "__main__":
    unittest.main()
