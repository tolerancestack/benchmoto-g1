"""BenchMoto G1 — UTC (from GPS) to local time, with US daylight saving.

Pure integer date math, no time-zone database, so it runs the same on
CircuitPython and on the host test suite.

US rule (Energy Policy Act of 2005, in force since 2007):
  DST starts the 2nd Sunday of March at 02:00 local standard time,
  and ends the 1st Sunday of November at 02:00 local daylight time.
"""


def _days_from_civil(y, m, d):
    """Days since 1970-01-01 for a proleptic Gregorian date (H. Hinnant)."""
    y -= m <= 2
    era = y // 400
    yoe = y - era * 400
    doy = (153 * (m + (-3 if m > 2 else 9)) + 2) // 5 + d - 1
    doe = yoe * 365 + yoe // 4 - yoe // 100 + doy
    return era * 146097 + doe - 719468


def _civil_from_days(z):
    z += 719468
    era = z // 146097
    doe = z - era * 146097
    yoe = (doe - doe // 1460 + doe // 36524 - doe // 146096) // 365
    y = yoe + era * 400
    doy = doe - (365 * yoe + yoe // 4 - yoe // 100)
    mp = (5 * doy + 2) // 153
    d = doy - (153 * mp + 2) // 5 + 1
    m = mp + (3 if mp < 10 else -9)
    return y + (m <= 2), m, d


def _nth_sunday(y, m, n):
    """Day of month of the n-th Sunday."""
    first = _days_from_civil(y, m, 1)
    wd = (first + 4) % 7          # 1970-01-01 was a Thursday; 0 = Sunday
    return 1 + (7 - wd) % 7 + 7 * (n - 1)


def us_dst_active(utc_s, std_offset_s):
    """True if US DST is in effect at UTC epoch-seconds utc_s."""
    y = _civil_from_days(utc_s // 86400)[0]
    start = (_days_from_civil(y, 3, _nth_sunday(y, 3, 2)) * 86400
             + 2 * 3600 - std_offset_s)
    end = (_days_from_civil(y, 11, _nth_sunday(y, 11, 1)) * 86400
           + 2 * 3600 - (std_offset_s + 3600))
    return start <= utc_s < end


def local_time(year, month, day, h, m, s, std_offset_h, dst=True):
    """Convert a UTC date/time to local. Returns (y, mo, d, h, mi, s, is_dst).

    std_offset_h is the STANDARD-time offset in hours (US Central = -6).
    Half/quarter-hour offsets are fine.
    """
    utc_s = _days_from_civil(year, month, day) * 86400 + h * 3600 + m * 60 + s
    off = int(round(std_offset_h * 3600))
    is_dst = bool(dst) and us_dst_active(utc_s, off)
    t = utc_s + off + (3600 if is_dst else 0)
    days, rem = t // 86400, t % 86400
    y, mo, d = _civil_from_days(days)
    return y, mo, d, rem // 3600, (rem % 3600) // 60, rem % 60, is_dst


def parse_rmc_date(date_raw):
    """RMC DDMMYY -> (year, month, day), or None if not usable."""
    if not date_raw or len(date_raw) < 6:
        return None
    try:
        d, mo, yy = int(date_raw[0:2]), int(date_raw[2:4]), int(date_raw[4:6])
    except ValueError:
        return None
    if not (1 <= mo <= 12 and 1 <= d <= 31):
        return None
    return (2000 + yy if yy < 80 else 1900 + yy), mo, d
