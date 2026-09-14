"""
BenchMoto G1 Validation Library

Sensor classes, GPS parser, state machine, layout builders, and button debouncer
for the G1 validation firmware. Pure-function logic is testable on host CPython;
hardware interaction uses CircuitPython builtins (busio, digitalio, analogio, etc).
"""

import math
import time


# ---------------------------------------------------------------------------
# LIS3MDL Magnetometer
# ---------------------------------------------------------------------------

class LIS3MDL:
    """Register-level LIS3MDL magnetometer driver (I2C, ±4 gauss)."""

    ADDR = 0x1C
    SENSITIVITY = 3421.0  # LSB/gauss at ±8 gauss range

    # Hard-iron calibration offsets (gauss). Subtracted from raw readings
    # before heading computation. Set via set_hard_iron_cal() or measured
    # from a 360-degree rotation sweep: offset = (max + min) / 2 per axis.
    #
    # Default values measured 2026-07-22 in BenchMoto G1 enclosure with
    # mounting magnets installed. Z is saturated (magnets' flux is vertical).
    CAL_OFFSET_X = 0.90
    CAL_OFFSET_Y = -2.89
    CAL_OFFSET_Z = 4.79  # Z is saturated — cal won't help, but store it

    def __init__(self, i2c):
        """Init magnetometer: verify WHO_AM_I, configure ±4G continuous mode."""
        self.i2c = i2c
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.heading = 0.0
        self.ok = False
        self._init()

    @classmethod
    def set_hard_iron_cal(cls, offset_x, offset_y, offset_z=None):
        """Set hard-iron calibration offsets (gauss).

        Compute from a 360-degree flat rotation sweep:
            offset = (max + min) / 2 per axis.
        """
        cls.CAL_OFFSET_X = offset_x
        cls.CAL_OFFSET_Y = offset_y
        if offset_z is not None:
            cls.CAL_OFFSET_Z = offset_z

    def _init(self):
        """Configure registers. Sets self.ok = True on success."""
        try:
            who = self._read_reg(0x0F, 1)[0]
            if who != 0x3D:
                print("LIS3MDL: WHO_AM_I=0x{:02X}, expected 0x3D".format(who))
                return
            # CTRL_REG1: UHP XY, 10 Hz ODR
            self._write_reg(0x20, 0x70)
            # CTRL_REG2: ±8 gauss (enough headroom for mounting magnet bias)
            self._write_reg(0x21, 0x20)
            # CTRL_REG3: continuous mode
            self._write_reg(0x22, 0x00)
            # CTRL_REG4: UHP Z
            self._write_reg(0x23, 0x0C)
            self.ok = True
        except Exception as e:
            print("LIS3MDL: init error:", repr(e))

    def read(self):
        """Read XYZ, apply hard-iron cal, compute heading. Updates self.x/y/z/heading."""
        if not self.ok:
            return
        try:
            data = self._read_reg(0x28 | 0x80, 6)
            raw_x = self._s16(data[0] | data[1] << 8)
            raw_y = self._s16(data[2] | data[3] << 8)
            raw_z = self._s16(data[4] | data[5] << 8)
            self.x = self.raw_to_gauss(raw_x)
            self.y = self.raw_to_gauss(raw_y)
            self.z = self.raw_to_gauss(raw_z)
            # Apply hard-iron calibration (subtract constant offset)
            cal_x = self.x - self.CAL_OFFSET_X
            cal_y = self.y - self.CAL_OFFSET_Y
            # Chip is rotated 180° on Rev2 PCB — negate both axes
            self.heading = self.compute_heading(-cal_x, -cal_y)
        except Exception as e:
            print("LIS3MDL: read error:", repr(e))

    @staticmethod
    def raw_to_gauss(raw_value):
        """Convert signed 16-bit raw to gauss."""
        return raw_value / LIS3MDL.SENSITIVITY

    @staticmethod
    def compute_heading(x, y):
        """Compute compass heading from X/Y gauss values. Returns [0.0, 360.0)."""
        heading_rad = math.atan2(y, x)
        heading_deg = math.degrees(heading_rad)
        return (heading_deg + 360.0) % 360.0

    @staticmethod
    def _s16(val):
        """Sign-extend a 16-bit value."""
        return val - 65536 if val > 32767 else val

    def _read_reg(self, reg, n):
        while not self.i2c.try_lock():
            pass
        try:
            buf = bytearray(n)
            self.i2c.writeto_then_readfrom(self.ADDR, bytes([reg]), buf)
            return buf
        finally:
            self.i2c.unlock()

    def _write_reg(self, reg, val):
        while not self.i2c.try_lock():
            pass
        try:
            self.i2c.writeto(self.ADDR, bytes([reg, val & 0xFF]))
        finally:
            self.i2c.unlock()


# ---------------------------------------------------------------------------
# BMP388 Barometer
# ---------------------------------------------------------------------------

class BMP388Sensor:
    """Register-level BMP388 barometer driver with temperature compensation."""

    ADDR = 0x76

    def __init__(self, i2c):
        """Init barometer: verify CHIP_ID, read calibration, configure forced mode."""
        self.i2c = i2c
        self.temperature = 0.0   # deg C
        self.pressure = 0.0      # hPa
        self.ok = False
        # Temperature calibration coefficients
        self._par_t1 = 0.0
        self._par_t2 = 0.0
        self._par_t3 = 0.0
        # Pressure calibration coefficients
        self._par_p1 = 0.0
        self._par_p2 = 0.0
        self._par_p3 = 0.0
        self._par_p4 = 0.0
        self._par_p5 = 0.0
        self._par_p6 = 0.0
        self._par_p7 = 0.0
        self._par_p8 = 0.0
        self._par_p9 = 0.0
        self._par_p10 = 0.0
        self._par_p11 = 0.0
        self._init()

    def _init(self):
        """Read CHIP_ID (expect 0x50), load full T+P calibration from NVM."""
        try:
            cid = self._read_reg(0x00, 1)[0]
            if cid != 0x50:
                print("BMP388: CHIP_ID=0x{:02X}, expected 0x50".format(cid))
                return
            # Read calibration coefficients (21 bytes from 0x31)
            cal = self._read_reg(0x31, 21)
            # Temperature coefficients
            T1 = cal[0] | cal[1] << 8            # uint16
            T2 = cal[2] | cal[3] << 8            # uint16
            T3 = self._s8(cal[4])                # int8
            # Pressure coefficients
            P1 = self._s16(cal[5] | cal[6] << 8)    # int16
            P2 = self._s16(cal[7] | cal[8] << 8)    # int16
            P3 = self._s8(cal[9])                    # int8
            P4 = self._s8(cal[10])                   # int8
            P5 = cal[11] | cal[12] << 8              # uint16
            P6 = cal[13] | cal[14] << 8              # uint16
            P7 = self._s8(cal[15])                   # int8
            P8 = self._s8(cal[16])                   # int8
            P9 = self._s16(cal[17] | cal[18] << 8)   # int16
            P10 = self._s8(cal[19])                  # int8
            P11 = self._s8(cal[20])                  # int8

            # Scale per Bosch BMP3xx floating-point compensation
            self._par_t1 = T1 * 256.0            # T1 / 2^-8
            self._par_t2 = T2 / (2 ** 30)
            self._par_t3 = T3 / (2 ** 48)
            self._par_p1 = (P1 - (2 ** 14)) / (2 ** 20)
            self._par_p2 = (P2 - (2 ** 14)) / (2 ** 29)
            self._par_p3 = P3 / (2 ** 32)
            self._par_p4 = P4 / (2 ** 37)
            self._par_p5 = P5 * 8.0              # P5 / 2^-3
            self._par_p6 = P6 / (2 ** 6)
            self._par_p7 = P7 / (2 ** 8)
            self._par_p8 = P8 / (2 ** 15)
            self._par_p9 = P9 / (2 ** 48)
            self._par_p10 = P10 / (2 ** 48)
            self._par_p11 = P11 / (2 ** 65)
            self.ok = True
        except Exception as e:
            print("BMP388: init error:", repr(e))

    def read(self):
        """Trigger forced measurement, read raw, compensate T and P."""
        if not self.ok:
            return
        try:
            # Trigger forced mode: press_en | temp_en | forced
            self._write_reg(0x1B, 0x13)
            time.sleep(0.05)
            data = self._read_reg(0x04, 6)
            raw_press = data[0] | data[1] << 8 | data[2] << 16
            raw_temp = data[3] | data[4] << 8 | data[5] << 16
            # Temperature first (pressure compensation depends on t_lin)
            t_lin = self.compensate_temperature(
                raw_temp, self._par_t1, self._par_t2, self._par_t3
            )
            self.temperature = t_lin
            # Pressure in Pa → convert to hPa
            self.pressure = self._compensate_pressure(raw_press, t_lin) / 100.0
        except Exception as e:
            print("BMP388: read error:", repr(e))

    def _compensate_pressure(self, uncomp_press, t_lin):
        """BMP388 pressure compensation (Bosch floating-point). Returns Pa."""
        pd1 = self._par_p6 * t_lin
        pd2 = self._par_p7 * (t_lin * t_lin)
        pd3 = self._par_p8 * (t_lin * t_lin * t_lin)
        po1 = self._par_p5 + pd1 + pd2 + pd3

        pd1 = self._par_p2 * t_lin
        pd2 = self._par_p3 * (t_lin * t_lin)
        pd3 = self._par_p4 * (t_lin * t_lin * t_lin)
        po2 = uncomp_press * (self._par_p1 + pd1 + pd2 + pd3)

        pd1 = uncomp_press * uncomp_press
        pd2 = self._par_p9 + self._par_p10 * t_lin
        pd3 = pd1 * pd2
        pd4 = pd3 + (uncomp_press * uncomp_press * uncomp_press) * self._par_p11
        return po1 + po2 + pd4

    @staticmethod
    def compensate_temperature(raw_temp, par_t1, par_t2, par_t3):
        """BMP388 temperature compensation algorithm.

        raw_temp: 20-bit unsigned ADC value
        par_t1, par_t2, par_t3: derived from NVM calibration bytes
        Returns: temperature in degrees Celsius
        """
        pd1 = raw_temp - par_t1
        pd2 = pd1 * par_t2
        return pd2 + (pd1 * pd1) * par_t3

    @staticmethod
    def _s8(val):
        """Sign-extend an 8-bit value."""
        return val - 256 if val > 127 else val

    @staticmethod
    def _s16(val):
        """Sign-extend a 16-bit value."""
        return val - 65536 if val > 32767 else val

    def _read_reg(self, reg, n):
        while not self.i2c.try_lock():
            pass
        try:
            buf = bytearray(n)
            self.i2c.writeto_then_readfrom(self.ADDR, bytes([reg]), buf)
            return buf
        finally:
            self.i2c.unlock()

    def _write_reg(self, reg, val):
        while not self.i2c.try_lock():
            pass
        try:
            self.i2c.writeto(self.ADDR, bytes([reg, val & 0xFF]))
        finally:
            self.i2c.unlock()


# ---------------------------------------------------------------------------
# GPS Parser
# ---------------------------------------------------------------------------

class GPSParser:
    """Non-blocking NMEA GPS parser. Call update() each loop iteration."""

    def __init__(self, tx_pin, rx_pin, baudrate=115200, buf_size=2048):
        """Initialize UART on tx_pin/rx_pin. Stores None for all fields until first valid parse."""
        self.latitude = None
        self.longitude = None
        self.fix = False
        self.satellites = 0        # distinct sats tracked with signal (last 3s)
        self.max_cn0 = 0           # best C/N0 (dB-Hz) among tracked sats
        # Solution-quality fields, straight from GGA. These describe the NAV
        # ENGINE's accepted solution, which is a different thing from
        # .satellites (correlator tracking). Tracking many sats at good C/N0
        # while sats_used stays 0 is the exact signature of the demodulation
        # failure seen on the protos, so keep both.
        self.fix_quality = 0       # GGA field 6: 0=none, 1=GPS, 2=DGPS...
        self.sats_used = 0         # GGA field 7: sats used IN the solution
        self.hdop = 99.99          # GGA field 8: horizontal dilution
        self.altitude_m = 0.0      # GGA field 9: altitude above MSL, metres
        self.date_raw = None       # RMC field 9, DDMMYY as received
        self.time_decoded = False  # True once a non-1980-epoch date arrives
        self.speed_knots = 0.0     # RMC field 7: speed over ground (knots)
        self.speed_kmh = 0.0       # Derived: speed in km/h
        self.course = 0.0          # RMC field 8: course over ground (degrees true)
        self.utc_time = None       # (hour, minute, second) from RMC field 1
        # Raw link health, independent of any parsing. Without these, "0 sats"
        # is ambiguous between "module is streaming but sees no sky" and
        # "module is not talking at all" -- two completely different faults.
        self.bytes_received = 0
        self.sentences_seen = 0
        self._uart = None
        self._buf = b""
        self._sat_snr = {}         # "talker+prn" -> (cn0, last_seen_monotonic)

        try:
            import busio
            self._uart = busio.UART(
                tx_pin, rx_pin,
                baudrate=baudrate,
                timeout=0.1,
                receiver_buffer_size=buf_size,
            )
        except Exception as e:
            print("GPSParser: UART init error:", repr(e))
            self._uart = None

    def update(self):
        """Non-blocking: drain the UART fully, parse all complete sentences.

        Must drain the whole RX buffer each call — the LC76G streams ~900 B/s
        across 5 constellations, so reading only a small fixed chunk lets the
        buffer overflow and drops most GSV (satellite) sentences.
        """
        if self._uart is None:
            return

        # Drain everything currently buffered.
        while True:
            n = self._uart.in_waiting
            if not n:
                break
            chunk = self._uart.read(512 if n > 512 else n)
            if not chunk:
                break
            self.bytes_received += len(chunk)
            self._buf += chunk
            if len(self._buf) > 4096:      # safety cap
                self._buf = self._buf[-2048:]

        now = time.monotonic()

        while b"\n" in self._buf:
            line, self._buf = self._buf.split(b"\n", 1)
            line = line.strip()
            if not line or not line.startswith(b"$"):
                continue
            try:
                sentence = line.decode("ascii", "ignore")
            except Exception:
                continue

            self.sentences_seen += 1

            result = self.parse_nmea(sentence)
            if not result:
                continue

            msg_type = result.get("type", "")
            if msg_type == "GGA":
                if result.get("lat") is not None:
                    self.latitude = result["lat"]
                if result.get("lon") is not None:
                    self.longitude = result["lon"]
                # GGA field 6 is fix quality; field 7 is sats USED (not in
                # view). Only use it for the fix flag, never for sat count.
                self.fix = result.get("fix", 0) > 0
                # Record solution quality separately. NOTE: sats_used must
                # never be written into self.satellites -- that conflation is
                # the original bug (GGA reports 0 used with no fix, which
                # would erase a perfectly good in-view count).
                self.fix_quality = result.get("fix", 0)
                self.sats_used = result.get("sats", 0)
                if result.get("hdop") is not None:
                    self.hdop = result["hdop"]
                if result.get("alt") is not None:
                    self.altitude_m = result["alt"]
            elif msg_type == "RMC":
                if result.get("lat") is not None:
                    self.latitude = result["lat"]
                if result.get("lon") is not None:
                    self.longitude = result["lon"]
                if result.get("active"):
                    self.fix = True
                if result.get("date"):
                    self.date_raw = result["date"]
                    if self.is_date_decoded(result["date"]):
                        self.time_decoded = True
                if result.get("speed_knots") is not None:
                    self.speed_knots = result["speed_knots"]
                    self.speed_kmh = result["speed_knots"] * 1.852
                if result.get("course") is not None:
                    self.course = result["course"]
                if result.get("time") is not None:
                    self.utc_time = result["time"]
            elif msg_type == "GSV":
                # Count distinct satellites that report a real C/N0. Keying
                # by talker+PRN avoids both cross-constellation collisions and
                # the multi-signal-ID GSV overwrite bug (a per-signal GSV with
                # "00 in view" must not erase another signal's tracked sats).
                tk = result.get("talker", "")
                for prn, snr in result.get("sats", []):
                    self._sat_snr[tk + prn] = (snr, now)

        # Prune sats not seen in the last 3s, then recompute totals.
        cutoff = now - 3.0
        for k in list(self._sat_snr.keys()):
            if self._sat_snr[k][1] < cutoff:
                del self._sat_snr[k]
        self.satellites = len(self._sat_snr)
        self.max_cn0 = max((c for c, _ in self._sat_snr.values()), default=0)

    @staticmethod
    def parse_nmea(sentence):
        """Parse a single NMEA sentence. Returns dict with extracted fields.

        Handles GGA (lat, lon, fix, sats), RMC (lat, lon, fix), GSV (sat count).
        Returns empty dict for unrecognized or malformed sentences.
        """
        # Strip checksum if present
        if "*" in sentence:
            sentence = sentence.split("*")[0]

        fields = sentence.split(",")
        if len(fields) < 2:
            return {}

        # Sentence type is chars 3-6 of the talker+type field (e.g. $GNGGA -> GGA)
        talker_type = fields[0]
        if len(talker_type) < 4:
            return {}
        sen_type = talker_type[3:6] if len(talker_type) >= 6 else talker_type[3:]

        if sen_type == "GGA" and len(fields) >= 10:
            return GPSParser._parse_gga(fields)
        elif sen_type == "RMC" and len(fields) >= 7:
            return GPSParser._parse_rmc(fields)
        elif sen_type == "GSV" and len(fields) >= 4:
            return GPSParser._parse_gsv(fields)

        return {}

    @staticmethod
    def _parse_gga(fields):
        """Parse GGA sentence fields."""
        result = {"type": "GGA", "lat": None, "lon": None, "fix": 0,
                  "sats": 0, "hdop": None}

        # Latitude: field 2 (DDMM.MMMM), field 3 (N/S)
        if fields[2] and fields[3]:
            try:
                result["lat"] = GPSParser.nmea_to_decimal(fields[2], fields[3])
            except (ValueError, IndexError):
                pass

        # Longitude: field 4 (DDDMM.MMMM), field 5 (E/W)
        if fields[4] and fields[5]:
            try:
                result["lon"] = GPSParser.nmea_to_decimal(fields[4], fields[5])
            except (ValueError, IndexError):
                pass

        # Fix quality: field 6
        if fields[6]:
            try:
                result["fix"] = int(fields[6])
            except ValueError:
                pass

        # Number of satellites USED in the solution: field 7
        if len(fields) > 7 and fields[7]:
            try:
                result["sats"] = int(fields[7])
            except ValueError:
                pass

        # HDOP: field 8
        if len(fields) > 8 and fields[8]:
            try:
                result["hdop"] = float(fields[8])
            except ValueError:
                pass

        # Altitude above mean sea level: field 9 (metres; field 10 = 'M' unit).
        result["alt"] = None
        if len(fields) > 9 and fields[9]:
            try:
                result["alt"] = float(fields[9])
            except ValueError:
                pass

        return result

    @staticmethod
    def _parse_rmc(fields):
        """Parse RMC sentence fields.

        RMC format:
          $xxRMC,time,status,lat,N/S,lon,E/W,speed_kn,course,date,mag_var,E/W,mode*cs
          field:  0    1     2   3  4  5  6    7        8     9     10    11  12
        """
        result = {"type": "RMC", "lat": None, "lon": None, "active": False,
                  "date": None, "speed_knots": None, "course": None,
                  "time": None}

        # Time: field 1, HHMMSS.ss
        if fields[1] and len(fields[1]) >= 6:
            try:
                result["time"] = (
                    int(fields[1][0:2]),
                    int(fields[1][2:4]),
                    int(fields[1][4:6]),
                )
            except (ValueError, IndexError):
                pass

        # Status: field 2 (A=active, V=void)
        if fields[2]:
            result["active"] = fields[2] == "A"

        # Latitude: field 3 (DDMM.MMMM), field 4 (N/S)
        if len(fields) > 4 and fields[3] and fields[4]:
            try:
                result["lat"] = GPSParser.nmea_to_decimal(fields[3], fields[4])
            except (ValueError, IndexError):
                pass

        # Longitude: field 5 (DDDMM.MMMM), field 6 (E/W)
        if len(fields) > 6 and fields[5] and fields[6]:
            try:
                result["lon"] = GPSParser.nmea_to_decimal(fields[5], fields[6])
            except (ValueError, IndexError):
                pass

        # Speed over ground: field 7, in knots
        if len(fields) > 7 and fields[7]:
            try:
                result["speed_knots"] = float(fields[7])
            except ValueError:
                pass

        # Course over ground: field 8, degrees true
        if len(fields) > 8 and fields[8]:
            try:
                result["course"] = float(fields[8])
            except ValueError:
                pass

        # Date: field 9, DDMMYY. This is the single most diagnostic field on
        # this board. The receiver only knows the date after it demodulates
        # subframe 1 of the navigation message, which repeats every ~30 s. On
        # the protos it stayed pinned at the GPS week-0 epoch (060180) for
        # 30+ minutes while tracking 11 satellites at C/N0 36 -- proving the
        # front end could CORRELATE but never DEMODULATE. Time decoding is
        # therefore the leading indicator that the RF path is genuinely fixed:
        # it appears well before a position fix.
        if len(fields) > 9 and fields[9]:
            result["date"] = fields[9]

        return result

    @staticmethod
    def _parse_gsv(fields):
        """Parse GSV sentence fields.

        Format: $xxGSV,total_msgs,msg_num,sats_in_view,
                {prn,elev,azim,snr}x(1..4)[,signal_id]*cs

        Returns the talker (e.g. 'GP') and a list of (prn, cn0) tuples for
        the satellites in this sentence that report a real (non-empty,
        >0) C/N0. The per-signal "sats_in_view" field is intentionally
        ignored — receivers send multiple GSV per constellation (one per
        signal ID) with independent in-view counts, so it can't be summed
        reliably. Counting satellites with an actual C/N0 is the meaningful
        "tracked with signal" metric.
        """
        talker = fields[0][1:3] if fields[0] else ""
        sats = []
        # Satellite groups start at field 4: {prn, elev, azim, snr}.
        # A trailing lone signal-id field is skipped by the i+3 bound.
        i = 4
        while i + 3 < len(fields):
            prn = fields[i]
            snr_s = fields[i + 3]
            if prn and snr_s:
                try:
                    snr = int(snr_s)
                    if snr > 0:
                        sats.append((prn, snr))
                except ValueError:
                    pass
            i += 4
        return {"type": "GSV", "talker": talker, "sats": sats}

    @staticmethod
    def is_date_decoded(date_raw):
        """True if an RMC date field represents a REAL decoded date.

        date_raw is DDMMYY. Per NMEA convention the two-digit year maps
        00-79 -> 2000-2079 and 80-99 -> 1980-1999. A receiver that has not
        demodulated the navigation message reports the GPS week-0 epoch
        (060180 = 6 Jan 1980), so any 19xx year means "no time yet" rather
        than a plausible date. Checking the year range rather than string
        matching on '060180' catches every 19xx variant.
        """
        if not date_raw or len(date_raw) < 6:
            return False
        try:
            year = int(date_raw[4:6])
        except ValueError:
            return False
        return year < 80

    @staticmethod
    def nmea_to_decimal(raw, hemisphere):
        """Convert NMEA coordinate (DDMM.MMMM or DDDMM.MMMM) to decimal degrees.

        raw: string like '4807.038' (lat) or '01131.000' (lon)
        hemisphere: 'N', 'S', 'E', or 'W'
        Returns: float in decimal degrees. S and W are negative.
        """
        raw_float = float(raw)
        # Degrees are the integer part of (value / 100)
        degrees = int(raw_float / 100)
        # Minutes are the remainder
        minutes = raw_float - (degrees * 100)
        decimal = degrees + minutes / 60.0

        if hemisphere in ("S", "s", "W", "w"):
            decimal = -decimal

        return decimal


# ---------------------------------------------------------------------------
# Draw-Down State Machine
# ---------------------------------------------------------------------------

class DrawDownStateMachine:
    """Battery draw-down test state machine.

    Tracks charge → unplug → runtime → cutoff sequence, logging voltage
    at ≤60s intervals while RUNNING.
    """

    # States
    IDLE = "idle"
    CHARGING = "charging"
    WAIT_UNPLUG = "wait_unplug"
    RUNNING = "running"
    COMPLETE = "complete"
    INTERRUPTED = "interrupted"

    VOLTAGE_CUTOFF = 3.0  # volts

    def __init__(self):
        self.state = self.IDLE
        self.start_time = None      # monotonic seconds when RUNNING began
        self.elapsed = 0.0          # total elapsed seconds in RUNNING
        self.voltage_log = []       # list of (elapsed_s, voltage) tuples
        self.status_text = ""       # display message for current state
        self._last_log_time = 0.0   # monotonic time of last voltage log entry

    def tick(self, vbat, charging, usb_present):
        """Advance state machine based on current inputs.

        Called once per main loop iteration (~1s).
        """
        new_state = self.next_state(self.state, charging, usb_present, vbat)

        # Handle state entry actions
        if new_state != self.state:
            if new_state == self.RUNNING:
                # Entering RUNNING — start timer
                self.start_time = time.monotonic()
                self.elapsed = 0.0
                self.voltage_log = []
                self._last_log_time = 0.0
                # Log initial voltage
                self.voltage_log.append((0.0, vbat))
                self._last_log_time = self.start_time
            self.state = new_state

        # Update elapsed time while RUNNING
        if self.state == self.RUNNING and self.start_time is not None:
            self.elapsed = time.monotonic() - self.start_time
            # Log voltage at ≤60s intervals
            now = time.monotonic()
            if now - self._last_log_time >= 60.0:
                self.voltage_log.append((self.elapsed, vbat))
                self._last_log_time = now

        # Update status text
        self.status_text = self.status_message(self.state, self.elapsed)

    @staticmethod
    def next_state(current, charging, usb_present, vbat):
        """Pure function: given current state and inputs, return next state.

        State transitions:
          IDLE → CHARGING:        when charging=True and usb_present=True
          IDLE → WAIT_UNPLUG:     when not charging and usb_present=True
                                  (battery already full at boot — skip CHARGING)
          CHARGING → WAIT_UNPLUG: when charging=False and usb_present=True
          WAIT_UNPLUG → RUNNING:  when usb_present=False
          RUNNING → COMPLETE:     when vbat <= VOLTAGE_CUTOFF
          RUNNING → INTERRUPTED:  when usb_present=True
          Any other combination: stay in current state
        """
        if current == DrawDownStateMachine.IDLE:
            if charging and usb_present:
                return DrawDownStateMachine.CHARGING
            if not charging and usb_present:
                return DrawDownStateMachine.WAIT_UNPLUG
        elif current == DrawDownStateMachine.CHARGING:
            if not charging and usb_present:
                return DrawDownStateMachine.WAIT_UNPLUG
        elif current == DrawDownStateMachine.WAIT_UNPLUG:
            if not usb_present:
                return DrawDownStateMachine.RUNNING
        elif current == DrawDownStateMachine.RUNNING:
            if vbat <= DrawDownStateMachine.VOLTAGE_CUTOFF:
                return DrawDownStateMachine.COMPLETE
            if usb_present:
                return DrawDownStateMachine.INTERRUPTED
        return current

    @staticmethod
    def status_message(state, elapsed=0.0):
        """Return display message for a given state and elapsed time."""
        if state == DrawDownStateMachine.IDLE:
            return "IDLE - Plug USB"
        elif state == DrawDownStateMachine.CHARGING:
            return "CHARGING - Wait"
        elif state == DrawDownStateMachine.WAIT_UNPLUG:
            return "CHARGED - Unplug USB"
        elif state == DrawDownStateMachine.RUNNING:
            hours = int(elapsed // 3600)
            minutes = int((elapsed % 3600) // 60)
            seconds = int(elapsed % 60)
            return "RUNNING {:02d}:{:02d}:{:02d}".format(hours, minutes, seconds)
        elif state == DrawDownStateMachine.COMPLETE:
            hours = int(elapsed // 3600)
            minutes = int((elapsed % 3600) // 60)
            seconds = int(elapsed % 60)
            return "COMPLETE {:02d}:{:02d}:{:02d}".format(hours, minutes, seconds)
        elif state == DrawDownStateMachine.INTERRUPTED:
            return "INTERRUPTED - USB back"
        return ""


# ---------------------------------------------------------------------------
# Button Debouncer
# ---------------------------------------------------------------------------

class ButtonDebouncer:
    """Software debounce with falling-edge detection for active-low button.

    IO40 has hardware pull-up + 100nF cap. This provides 50ms software
    debounce as additional safety.
    """

    DEBOUNCE_MS = 50  # 50ms debounce window

    def __init__(self, pin):
        """Configure pin as input with pull-up. Active low."""
        self._pin = None
        self._last_state = True     # idle high (pull-up)
        self._last_change = 0.0     # monotonic time of last state change
        self._fell_flag = False

        try:
            import digitalio
            self._pin = digitalio.DigitalInOut(pin)
            self._pin.direction = digitalio.Direction.INPUT
            self._pin.pull = digitalio.Pull.UP
        except Exception as e:
            print("ButtonDebouncer: init error:", repr(e))
            self._pin = None

    def update(self):
        """Poll pin, detect falling edge with debounce. Call once per loop."""
        if self._pin is None:
            return

        current = self._pin.value
        now = time.monotonic()

        # Check if enough time has passed since last change (debounce)
        if current != self._last_state:
            if (now - self._last_change) >= (self.DEBOUNCE_MS / 1000.0):
                # State has changed and debounce period elapsed
                if self._last_state and not current:
                    # Falling edge: HIGH → LOW (button pressed)
                    self._fell_flag = True
                self._last_state = current
                self._last_change = now
        else:
            # State is stable — update the change timestamp so the next
            # real transition gets a fresh debounce window
            self._last_change = now

    def fell(self):
        """Return True once per press (falling edge). Clears flag on read."""
        self.update()
        if self._fell_flag:
            self._fell_flag = False
            return True
        return False

    @property
    def raw(self):
        """Instantaneous pin value (True=released/high, False=pressed/low).
        Returns None if the pin failed to initialize. For diagnostics."""
        if self._pin is None:
            return None
        return self._pin.value

    def deinit(self):
        """Release the underlying DigitalInOut so the pin can be reused
        (e.g. as a deep-sleep wake alarm source)."""
        if self._pin is not None:
            self._pin.deinit()
            self._pin = None


# ---------------------------------------------------------------------------
# Display Layout Builders
# ---------------------------------------------------------------------------

def build_sensor_layout():
    """Construct the Sensor_Screen displayio Group.

    All content is positioned within the visible circular area of the
    2.1" round display (480x480 square framebuffer, ~240px radius visible).
    Text is left-aligned starting at X=90 (safe margin from circular edge)
    and vertically spans Y=100 to Y=400 (the widest horizontal band).

    Uses adafruit_display_text.label.Label which is frozen into the
    Adafruit Qualia S3 RGB666 CircuitPython build.

    Returns:
        tuple: (group, labels_dict) where group is a displayio.Group and
               labels_dict maps string keys to Label objects for updating.
    """
    import displayio
    import terminalio

    # Import the Label class.
    #
    # adafruit_display_text is NOT frozen into the Qualia S3 RGB666 build of
    # CircuitPython 10.2.1 (it was in the older build the protos ran). It must
    # be installed in /lib/, AND it needs adafruit_ticks.mpy alongside it --
    # a missing adafruit_ticks surfaces as ImportError from THIS line, which
    # reads like display_text itself is missing. See firmware/README_DEPLOY.md.
    #
    # In bundle 5.0.5 the direct import below yields the class, so no
    # restructuring workaround is needed. The fallback is kept only for
    # older/frozen layouts.
    try:
        from adafruit_display_text.bitmap_label import Label
    except ImportError:
        from adafruit_display_text import Label

    group = displayio.Group()
    labels_dict = {}

    # Left margin for text (inside the circular viewport)
    LX = 90
    # Indented fields
    IX = 100

    def _label(text, x, y, scale=1):
        lbl = Label(
            terminalio.FONT,
            text=text,
            color=0xFFFFFF,
            x=x,
            y=y,
            scale=scale,
        )
        group.append(lbl)
        return lbl

    # --- Header (centered-ish, scale 2 for readability) ---
    _label("G1 VALIDATION", x=140, y=90, scale=2)

    # --- Button diagnostic line (temporary) ---
    lbl_debug = _label("B40:- B43:-", x=IX, y=112)
    labels_dict["debug"] = lbl_debug

    # --- GPS Section (Y=125) ---
    _label("GPS", x=LX, y=130, scale=1)

    lbl_gps_lat = _label("Lat: ---.----", x=IX, y=148)
    labels_dict["gps_lat"] = lbl_gps_lat

    lbl_gps_lon = _label("Lon: ---.----", x=IX, y=164)
    labels_dict["gps_lon"] = lbl_gps_lon

    lbl_gps_fix = _label("Fix: ---  Sats: --", x=IX, y=180)
    labels_dict["gps_fix"] = lbl_gps_fix

    # --- MAG Section (Y=200) ---
    _label("MAG", x=LX, y=204, scale=1)

    lbl_mag_xyz = _label("X:-.--- Y:-.--- Z:-.---", x=IX, y=222)
    labels_dict["mag_xyz"] = lbl_mag_xyz

    lbl_mag_heading = _label("Hdg: --- deg", x=IX, y=238)
    labels_dict["mag_heading"] = lbl_mag_heading

    # --- BARO Section (Y=258) ---
    _label("BARO", x=LX, y=262, scale=1)

    lbl_baro_pressure = _label("P: ---- hPa", x=IX, y=280)
    labels_dict["baro_pressure"] = lbl_baro_pressure

    lbl_baro_temp = _label("T: --.-- C", x=IX, y=296)
    labels_dict["baro_temp"] = lbl_baro_temp

    # --- BAT Section (Y=316) ---
    _label("BAT", x=LX, y=320, scale=1)

    lbl_bat_voltage = _label("V: -.--V", x=IX, y=338)
    labels_dict["bat_voltage"] = lbl_bat_voltage

    lbl_bat_status = _label("USB:--- Chg:---", x=IX, y=354)
    labels_dict["bat_status"] = lbl_bat_status

    # --- DRAW-DOWN Section (Y=374) ---
    _label("DRAWDOWN", x=LX, y=378, scale=1)

    lbl_dd_state = _label("IDLE", x=IX, y=396)
    labels_dict["dd_state"] = lbl_dd_state

    return (group, labels_dict)


def build_logo_layout():
    """Construct the Logo_Screen displayio Group.

    Loads /BenchMoto_480.bmp as OnDiskBitmap, creates TileGrid at (0,0).
    Returns the Group ready to assign as display.root_group.

    Returns:
        displayio.Group: Group containing the logo bitmap TileGrid.
    """
    import displayio

    bitmap = displayio.OnDiskBitmap("/BenchMoto_480.bmp")
    tile = displayio.TileGrid(bitmap, pixel_shader=bitmap.pixel_shader)
    group = displayio.Group()
    group.append(tile)
    return group
