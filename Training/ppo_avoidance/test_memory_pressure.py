"""Cold swapped pages must not stop training; sustained real pressure must."""
from pathlib import Path
import tempfile
import unittest

from memory_pressure import MIB, MemoryPressureGuard, memory_stall_percent


class MemoryPressureTests(unittest.TestCase):
    def setUp(self):
        self.guard = MemoryPressureGuard(16 * 1024 * MIB)

    def test_cold_swapped_pages_with_ample_available_ram_do_not_stop(self):
        for second in range(120):
            # Large swap occupancy is intentionally absent from the API: it is
            # evidence to record, not a reason to stop a healthy working set.
            self.assertIsNone(self.guard.update(second, 2048 * MIB, 80., 50 * MIB))

    def test_low_ram_without_stalls_does_not_stop(self):
        for second in range(120):
            self.assertIsNone(self.guard.update(second, 600 * MIB, .1, 0))

    def test_sustained_low_ram_and_stalls_stop_at_thirty_seconds(self):
        self.assertIsNone(self.guard.update(0, 600 * MIB, 10., 0))
        self.assertIsNone(self.guard.update(29.9, 600 * MIB, 10., 0))
        self.assertIn('30 seconds', self.guard.update(30, 600 * MIB, 10., 0))

    def test_recovery_resets_continuous_pressure_window(self):
        self.guard.update(0, 600 * MIB, 20., 0)
        self.assertIsNone(self.guard.update(29, 2048 * MIB, 20., 0))
        self.assertIsNone(self.guard.update(30, 600 * MIB, 20., 0))
        self.assertIsNone(self.guard.update(59, 600 * MIB, 20., 0))
        self.assertIsNotNone(self.guard.update(60, 600 * MIB, 20., 0))

    def test_critical_ram_floor_does_not_require_psi(self):
        self.assertIsNone(self.guard.update(0, 200 * MIB, None, 0))
        self.assertIsNone(self.guard.update(4.9, 200 * MIB, None, 0))
        self.assertIn('256 MiB', self.guard.update(5, 200 * MIB, None, 0))

    def test_critical_ram_recovery_resets_its_window(self):
        self.guard.update(0, 200 * MIB, 0, 0)
        self.guard.update(4, 300 * MIB, 0, 0)
        self.assertIsNone(self.guard.update(5, 200 * MIB, 0, 0))
        self.assertIsNone(self.guard.update(9.9, 200 * MIB, 0, 0))
        self.assertIsNotNone(self.guard.update(10, 200 * MIB, 0, 0))

    def test_missing_psi_uses_swap_in_rate_not_occupancy(self):
        self.assertIsNone(self.guard.update(0, 600 * MIB, None, 0))
        self.assertIsNone(self.guard.update(90, 600 * MIB, None, 0))
        self.assertIsNone(self.guard.update(100, 600 * MIB, None, 8 * MIB))
        self.assertIsNotNone(self.guard.update(130, 600 * MIB, None, 8 * MIB))

    def test_small_host_retains_512_mib_low_ram_floor(self):
        guard = MemoryPressureGuard(4 * 1024 * MIB)
        guard.update(0, 500 * MIB, 10, 0)
        self.assertIsNotNone(guard.update(30, 500 * MIB, 10, 0))

    def test_psi_parsing_and_unavailable_fallback(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'memory'
            self.assertIsNone(memory_stall_percent(path))
            path.write_text('some avg10=12.34 avg60=3.0 total=100\nfull avg10=2.0 total=40\n')
            self.assertEqual(memory_stall_percent(path), 12.34)
            path.write_text('some avg10=invalid\n')
            self.assertIsNone(memory_stall_percent(path))


if __name__ == '__main__':
    unittest.main()
