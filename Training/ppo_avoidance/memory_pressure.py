"""Bound host memory pressure without treating cold swapped pages as thrashing."""
from pathlib import Path

MIB = 2**20
GUARD_SETTINGS = dict(low_available_fraction=.05, low_available_floor_mib=512,
                      some_stall_percent=10., swap_in_mib_s=8., sustained_seconds=30.,
                      critical_available_mib=256, critical_seconds=5.)


def memory_stall_percent(path=Path('/proc/pressure/memory')):
    """Linux PSI 'some avg10': percent of time at least one task stalled.

    Missing PSI is recorded as unavailable; the guard then uses measured swap-in
    activity as its stall signal. Occupied swap alone never triggers a stop.
    """
    try:
        for line in path.read_text().splitlines():
            fields = line.split()
            if fields and fields[0] == 'some':
                return float(dict(field.split('=') for field in fields[1:])['avg10'])
    except (OSError, ValueError, KeyError):
        pass
    return None


class MemoryPressureGuard:
    def __init__(self, total_bytes):
        self.settings = GUARD_SETTINGS
        self.low_available_bytes = max(self.settings['low_available_floor_mib'] * MIB,
                                       total_bytes * self.settings['low_available_fraction'])
        self.pressure_since = None
        self.critical_since = None

    def update(self, now, available_bytes, stall_percent, swap_in_bytes_s):
        """Return a stop reason only after continuous harmful pressure.

        PSI measures real scheduler-visible memory stalls. Swap-in rate is a
        fallback when the kernel does not expose PSI. A separate critical-RAM
        floor bounds risk even before a stall signal appears.
        """
        critical = available_bytes < self.settings['critical_available_mib'] * MIB
        if critical:
            if self.critical_since is None:
                self.critical_since = now
            elif now - self.critical_since >= self.settings['critical_seconds']:
                return 'Available RAM stayed below 256 MiB for 5 seconds'
        else:
            self.critical_since = None

        stalled = (stall_percent >= self.settings['some_stall_percent'] if stall_percent is not None
                   else swap_in_bytes_s >= self.settings['swap_in_mib_s'] * MIB)
        pressure = available_bytes < self.low_available_bytes and stalled
        if pressure:
            if self.pressure_since is None:
                self.pressure_since = now
            elif now - self.pressure_since >= self.settings['sustained_seconds']:
                return 'Low available RAM and active memory stalls persisted for 30 seconds'
        else:
            self.pressure_since = None
        return None
