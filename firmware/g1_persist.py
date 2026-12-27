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
  Byte 32:     Time marker (0xD5 = bytes 4-6 hold the STANDARD-time offset;
               US DST is applied on top by g1_time). Absent = legacy layout.

  Byte 33:     Clock style (0xA0 = analog hands, 0xA1 = digital; anything
               else = default analog, so older layouts need no migration)
Total: 34 bytes used of 8192 available.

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
_USED = 34  # bytes of the layout above
_TIME_MARKER = 0xD5
_CLOCK_ANALOG = 0xA0
_CLOCK_DIGITAL = 0xA1

# --- Deferred-write mode ---------------------------------------------------
# On the ESP32-S3, CircuitPython implements EVERY nvm write (even one byte) as
# read 8 KB -> nvs_erase_all -> write 8 KB -> commit. Flash erase/program
# disables the cache, which also blocks PSRAM, so the LCD DMA starves and the
# panel slips one frame. In deferred mode the setters only update a RAM copy;
# flush() then writes all changes in ONE nvm write, at a moment the caller
# picks (screen dark, rider stopped, shutdown). Default is write-through, so
# code that never calls defer_writes() behaves exactly as before.
_shadow = None   # bytearray copy of _NVM[0:_USED] while deferred
_flushed = None  # bytes last written (or loaded) — dirty = shadow != this


def _buf():
    return _shadow if _shadow is not None else _NVM


def defer_writes(enable=True):
    """Enable deferred mode (load RAM copy) or disable it (flush first)."""
    global _shadow, _flushed
    if enable:
        if _shadow is None:
            _shadow = bytearray(_NVM[0:_USED])
            _flushed = bytes(_shadow)
    else:
        flush()
        _shadow = None
        _flushed = None


def dirty():
    """True if deferred changes are waiting to be written."""
    return _shadow is not None and bytes(_shadow) != _flushed


def flush():
    """Write pending changes in one nvm write. Returns True if it wrote."""
    global _flushed
    if not dirty():
        return False
    _NVM[0:_USED] = _shadow
    _flushed = bytes(_shadow)
    return True


def _valid():
    """Check if NVM has been initialized with our magic."""
    return _buf()[0] == _MAGIC and _buf()[1] == _VERSION


def init_defaults():
    """Initialize NVM to factory defaults. Called on first boot or corruption."""
    _buf()[0] = _MAGIC
    _buf()[1] = _VERSION
    _buf()[2] = 1       # imperial (default for US rider)
    _buf()[3] = 0       # page 0 (speed)
    _buf()[4] = 1       # negative UTC offset
    _buf()[5] = 6       # -6 hours (US Central standard time; DST added live)
    _buf()[6] = 0       # 0 quarter-hours
    # Trip: all zeros
    _buf()[7:23] = b'\x00' * 16
    # Reserved
    _buf()[23:32] = b'\x00' * 9
    _buf()[32] = _TIME_MARKER
    _buf()[33] = _CLOCK_ANALOG


def ensure_initialized():
    """Ensure NVM is valid; initialize if not."""
    if not _valid():
        print("[NVM] First boot — writing defaults")
        init_defaults()
    else:
        print("[NVM] Settings loaded from NVM")
        if _buf()[32] != _TIME_MARKER:
            # Legacy layouts stored -5 meaning "Central, summer time". The
            # offset is now standard time with DST applied automatically.
            if get_utc_offset() == -5.0:
                set_utc_offset(-6.0)
            _buf()[32] = _TIME_MARKER
            print("[NVM] migrated UTC offset to standard time: {}".format(
                get_utc_offset()))


# --- Unit system ---

def get_unit_system():
    """Return 'imperial' or 'metric'."""
    if not _valid():
        return "imperial"
    return "imperial" if _buf()[2] == 1 else "metric"


def set_unit_system(system):
    """Save unit system. system = 'imperial' or 'metric'."""
    _buf()[2] = 1 if system == "imperial" else 0


# --- Last page ---

def get_last_page():
    """Return last viewed page index (0-based)."""
    if not _valid():
        return 0
    v = _buf()[3]
    return v if v < 6 else 0


def set_last_page(index):
    """Save last viewed page index."""
    _buf()[3] = min(index, 5)


# --- UTC offset ---

def get_utc_offset():
    """Return UTC offset as a float (e.g., -5.0, 5.5, -9.75)."""
    if not _valid():
        return -6.0
    sign = -1 if _buf()[4] == 1 else 1
    hours = _buf()[5]
    quarters = _buf()[6]
    return sign * (hours + quarters * 0.25)


def set_utc_offset(offset):
    """Save UTC offset (float). Handles half/quarter-hour zones."""
    _buf()[4] = 1 if offset < 0 else 0
    abs_off = abs(offset)
    hours = int(abs_off)
    frac = abs_off - hours
    # Round to nearest quarter hour
    quarters = int(round(frac * 4))
    if quarters >= 4:
        hours += 1
        quarters = 0
    _buf()[5] = min(hours, 14)
    _buf()[6] = min(quarters, 3)


# --- Trip data ---

def get_trip():
    """Return (distance_m, time_s, max_speed_kmh, elevation_gain_m)."""
    if not _valid():
        return (0.0, 0, 0.0, 0.0)
    raw = bytes(_buf()[7:23])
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
    _buf()[7:23] = raw


def clear_trip():
    """Reset trip data to zero."""
    _buf()[7:23] = b'\x00' * 16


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
    if _buf()[24] != 0xCA:
        return None
    raw = bytes(_buf()[25:29])
    ox = struct.unpack_from('<h', raw, 0)[0]  # signed int16, milligauss
    oy = struct.unpack_from('<h', raw, 2)[0]
    # Byte 29: magic 0xC3 = Z offset present (added 2026-09; older cal blobs
    # written before this have byte 29 = 0 and no Z, so report Z as None).
    if _buf()[29] == 0xC3:
        oz = struct.unpack_from('<h', bytes(_buf()[30:32]), 0)[0]
        return (ox / 1000.0, oy / 1000.0, oz / 1000.0)
    return (ox / 1000.0, oy / 1000.0, None)


def set_mag_cal(offset_x, offset_y, offset_z=None):
    """Store magnetometer hard-iron offsets (gauss), packed as int16 milligauss.

    offset_z is optional for backward compatibility; when given, the Z marker
    (0xC3) is written so get_mag_cal reports a real Z. When omitted, any prior
    Z marker is cleared so a 2-axis recalibration does not leave a stale Z.
    """
    _buf()[24] = 0xCA  # X/Y-present marker
    _buf()[25:29] = struct.pack('<hh', int(offset_x * 1000), int(offset_y * 1000))
    if offset_z is not None:
        _buf()[29] = 0xC3  # Z-present marker
        _buf()[30:32] = struct.pack('<h', int(offset_z * 1000))
    else:
        _buf()[29:32] = b'\x00' * 3  # clear stale Z


def clear_mag_cal():
    """Remove stored calibration (reverts to class defaults)."""
    _buf()[24:32] = b'\x00' * 8


# --- Clock style ---

def get_clock_style():
    """Return 'analog' or 'digital' (default analog)."""
    if not _valid():
        return "analog"
    return "digital" if _buf()[33] == _CLOCK_DIGITAL else "analog"


def set_clock_style(style):
    """Save clock style: 'analog' or 'digital'."""
    _buf()[33] = _CLOCK_DIGITAL if style == "digital" else _CLOCK_ANALOG
