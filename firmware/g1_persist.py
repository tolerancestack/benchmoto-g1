"""BenchMoto G1 — NVM persistence for settings and trip state.

Uses microcontroller.nvm (non-volatile memory) to persist user preferences
and trip data across power cycles. The ESP32-S3 provides 8192 bytes of NVM.

NVM Layout (v1):
  Byte 0:      Magic (0xB1) — validates that NVM has been initialized
  Byte 1:      Version (0x01)
  Byte 2:      Unit system (0 = metric, 1 = imperial)
  Byte 3:      Last page index (0-5)
  Byte 4:      UTC offset sign (0 = positive, 1 = negative)
  Byte 5:      UTC offset hours (0-14)
  Byte 6:      UTC offset quarter-hours (0-3, represents 0/15/30/45 min)
  Bytes 7-10:  Trip distance (meters, uint32 little-endian)
  Bytes 11-14: Trip time (seconds, uint32 little-endian)
  Bytes 15-18: Trip max speed (km/h * 10, uint32 LE, one decimal place)
  Bytes 19-22: Trip elevation gain (meters, uint32 LE)
  Byte 23:     Brightness level (0-3: off, low, mid, full) — reserved
  Byte 24:     Mag-cal XY marker (0xCA = X/Y offsets present)
  Bytes 25-26: Mag-cal offset X (int16 LE, milligauss)
  Bytes 27-28: Mag-cal offset Y (int16 LE, milligauss)
  Byte 29:     Mag-cal Z marker (0xC3 = Z offset present)
  Bytes 30-31: Mag-cal offset Z (int16 LE, milligauss)

Total: 32 bytes used of 8192 available.

Design choices:
  - NVM over filesystem: NVM is atomic-write-safe (no FAT corruption on
    brownout). The CIRCUITPY filesystem can corrupt on unclean power loss.
  - Fixed layout: simple struct packing, no overhead, no parsing.
  - Explicit magic byte: first boot initializes to defaults rather than
    reading garbage.
  - Trip state saved on shutdown and periodically (~60s): survives a
    brownout during a ride without losing the whole trip.
"""

import struct
import microcontroller

_MAGIC = 0xB1
_VERSION = 0x01
_NVM = microcontroller.nvm


def _valid():
    """Check if NVM has been initialized with our magic."""
    return _NVM[0] == _MAGIC and _NVM[1] == _VERSION


def init_defaults():
    """Initialize NVM to factory defaults. Called on first boot or corruption."""
    _NVM[0] = _MAGIC
    _NVM[1] = _VERSION
    _NVM[2] = 1       # imperial (default for US rider)
    _NVM[3] = 0       # page 0 (speed)
    _NVM[4] = 1       # negative UTC offset
    _NVM[5] = 5       # -5 hours (US Central)
    _NVM[6] = 0       # 0 quarter-hours
    # Trip: all zeros
    _NVM[7:23] = b'\x00' * 16
    # Reserved
    _NVM[23:32] = b'\x00' * 9


def ensure_initialized():
    """Ensure NVM is valid; initialize if not."""
    if not _valid():
        print("[NVM] First boot — writing defaults")
        init_defaults()
    else:
        print("[NVM] Settings loaded from NVM")


# --- Unit system ---

def get_unit_system():
    """Return 'imperial' or 'metric'."""
    if not _valid():
        return "imperial"
    return "imperial" if _NVM[2] == 1 else "metric"


def set_unit_system(system):
    """Save unit system. system = 'imperial' or 'metric'."""
    _NVM[2] = 1 if system == "imperial" else 0


# --- Last page ---

def get_last_page():
    """Return last viewed page index (0-based)."""
    if not _valid():
        return 0
    v = _NVM[3]
    return v if v < 6 else 0


def set_last_page(index):
    """Save last viewed page index."""
    _NVM[3] = min(index, 5)


# --- UTC offset ---

def get_utc_offset():
    """Return UTC offset as a float (e.g., -5.0, 5.5, -9.75)."""
    if not _valid():
        return -5.0
    sign = -1 if _NVM[4] == 1 else 1
    hours = _NVM[5]
    quarters = _NVM[6]
    return sign * (hours + quarters * 0.25)


def set_utc_offset(offset):
    """Save UTC offset (float). Handles half/quarter-hour zones."""
    _NVM[4] = 1 if offset < 0 else 0
    abs_off = abs(offset)
    hours = int(abs_off)
    frac = abs_off - hours
    # Round to nearest quarter hour
    quarters = int(round(frac * 4))
    if quarters >= 4:
        hours += 1
        quarters = 0
    _NVM[5] = min(hours, 14)
    _NVM[6] = min(quarters, 3)


# --- Trip data ---

def get_trip():
    """Return (distance_m, time_s, max_speed_kmh, elevation_gain_m)."""
    if not _valid():
        return (0.0, 0, 0.0, 0.0)
    raw = bytes(_NVM[7:23])
    dist = struct.unpack_from('<I', raw, 0)[0]
    time_s = struct.unpack_from('<I', raw, 4)[0]
    max_spd_x10 = struct.unpack_from('<I', raw, 8)[0]
    elev = struct.unpack_from('<I', raw, 12)[0]
    return (float(dist), time_s, max_spd_x10 / 10.0, float(elev))


def set_trip(distance_m, time_s, max_speed_kmh, elevation_gain_m):
    """Save trip state to NVM."""
    raw = struct.pack('<IIII',
                      int(distance_m), int(time_s),
                      int(max_speed_kmh * 10), int(elevation_gain_m))
    _NVM[7:23] = raw


def clear_trip():
    """Reset trip data to zero."""
    _NVM[7:23] = b'\x00' * 16


# --- Magnetometer calibration ---

def get_mag_cal():
    """Return (offset_x, offset_y, offset_z) as floats in gauss, or None if no
    calibration has been stored.

    offset_z is None if only a legacy 2-axis calibration is present (Z marker
    0xC3 absent) -- callers should then leave the running CAL_OFFSET_Z at its
    class default rather than forcing it to 0.
    """
    if not _valid():
        return None
    # Byte 24: magic 0xCA = X/Y offsets present
    if _NVM[24] != 0xCA:
        return None
    raw = bytes(_NVM[25:29])
    ox = struct.unpack_from('<h', raw, 0)[0]  # signed int16, milligauss
    oy = struct.unpack_from('<h', raw, 2)[0]
    # Byte 29: magic 0xC3 = Z offset present (added 2026-09; older cal blobs
    # written before this have byte 29 = 0 and no Z, so report Z as None).
    if _NVM[29] == 0xC3:
        oz = struct.unpack_from('<h', bytes(_NVM[30:32]), 0)[0]
        return (ox / 1000.0, oy / 1000.0, oz / 1000.0)
    return (ox / 1000.0, oy / 1000.0, None)


def set_mag_cal(offset_x, offset_y, offset_z=None):
    """Store magnetometer hard-iron offsets (gauss), packed as int16 milligauss.

    offset_z is optional for backward compatibility; when given, the Z marker
    (0xC3) is written so get_mag_cal reports a real Z. When omitted, any prior
    Z marker is cleared so a 2-axis recalibration does not leave a stale Z.
    """
    _NVM[24] = 0xCA  # X/Y-present marker
    _NVM[25:29] = struct.pack('<hh', int(offset_x * 1000), int(offset_y * 1000))
    if offset_z is not None:
        _NVM[29] = 0xC3  # Z-present marker
        _NVM[30:32] = struct.pack('<h', int(offset_z * 1000))
    else:
        _NVM[29:32] = b'\x00' * 3  # clear stale Z


def clear_mag_cal():
    """Remove stored calibration (reverts to class defaults)."""
    _NVM[24:32] = b'\x00' * 8
