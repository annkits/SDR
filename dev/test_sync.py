import unittest

import numpy as np

from iq_viewer.dsp import IDEAL, PREAMBLE, find_packets


class SyncTest(unittest.TestCase):
    def test_rotating_carrier(self):
        rng = np.random.default_rng(42)
        for modulation, points in IDEAL.items():
            with self.subTest(modulation=modulation):
                data = rng.choice(points, 1000 - len(PREAMBLE))
                packet = np.repeat(np.r_[2.0 * PREAMBLE - 1, data], 10)
                t = np.arange(len(packet))
                packet *= np.exp(1j * (0.003 * t + 0.9 * np.sin(t / 100)))
                packet[:90] *= 0.4
                signal = np.pad(packet, 5000)
                result = find_packets(signal, abs(signal), 10, 64, 100,
                                      packet_samples=len(packet))
                np.testing.assert_array_equal(result["starts"], [5000])
                received = result["symbols"][0]
                decisions = points[np.argmin(abs(received[:, None] - points), axis=1)]
                np.testing.assert_array_equal(decisions, data)
