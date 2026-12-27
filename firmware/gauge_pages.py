"""BenchMoto G1 — Page Framework + Gauge Pages

Page navigation via single button (IO0):
  - Short press (<600ms): next page
  - Long press (1500ms): page-specific action (unit toggle, trip reset, etc.)
  - Long press on a page with no action: enters shutdown
  - Very long press (3s) on ANY page: always shuts down

Pages:
  1. Speed   — sweep needle + digital readout
  2. Compass — rotating pointer + cardinal labels
  3. Trip    — distance, time, avg/max speed, elevation
  4. Altitude — baro altitude + pressure
  5. Clock   — time + date (GPS-derived)
  6. GPS     — satellite stats (sats, HDOP, CN0, lat/lon)
"""

import math
import time
import displayio
import microcontroller

try:
    from adafruit_display_text.bitmap_label import Label
    import terminalio
    HAS_LABELS = True
except ImportError:
    HAS_LABELS = False

from gauge_renderer import (
    DialFace, DialScale, Needle, DigitalReadout, load_dial_bitmap,
    CX, CY, _value_to_angle, _needle_polygon,
    NEEDLE_LENGTH, NEEDLE_TAIL, NEEDLE_WIDTH, SpriteReadout,
)

import vectorio
import bitmaptools
from g1_font import AALabel, load_font


# ---------------------------------------------------------------------------
# Unit system
# ---------------------------------------------------------------------------
UNIT_METRIC = "metric"
UNIT_IMPERIAL = "imperial"

# ---------------------------------------------------------------------------
# Arc geometry of the bundled speed dial art.
# MEASURED with assets/find_ticks.py -- do not guess these. If you swap in
# different dial art, re-measure and update, or the needle will disagree with
# the printed numbers at the ends of the scale.
#
# The generate_dial.py programmatic dials use the standard 210/240 geometry.
# The original ChatGPT speed1_rich.bmp used 199.0/218.1 (non-standard).
# Current shipped dials: speed_mph_device.bmp + speed_kmh_device.bmp = 210/240.
# ---------------------------------------------------------------------------
SPEED_DIAL_ARC_START = 210.0   # default for programmatic / *_device dials
SPEED_DIAL_ARC_SWEEP = 240.0

# Per-unit dial theme: art, MEASURED arc, and the unit sprite under the digits.
# Both dials are drawn by assets/make_dial.py in the style of the "speed5"
# art (speed6_{mph,kmh}_device.bmp, chosen 2026-12-24); same arc, same ticks.
SPEED_DIAL_THEMES = {
    "mph": {"art": "dials/speed_mph.bmp", "arc": (196.0, 212.2),
            "unit_sprite": "fonts/unit_mph.bmp"},   # assets/make_dial.py mph
    "kmh": {"art": "dials/speed_kmh.bmp", "arc": (196.0, 212.2),
            "unit_sprite": "fonts/unit_kmh.bmp"},   # assets/make_dial.py
}
SPEED_READOUT_Y = CY + 94      # digits sit below the hub, out of the needle's path
SPEED_STATUS_Y = CY + 185      # GPS dot + battery row


class UnitSystem:
    """Global unit preference. Shared across all pages."""

    def __init__(self, system=UNIT_METRIC):
        self.system = system

    @property
    def is_imperial(self):
        return self.system == UNIT_IMPERIAL

    def toggle(self):
        if self.system == UNIT_METRIC:
            self.system = UNIT_IMPERIAL
        else:
            self.system = UNIT_METRIC

    def speed(self, kmh):
        """Convert km/h to display units. Returns (value, unit_str)."""
        if self.is_imperial:
            return kmh * 0.621371, "mph"
        return kmh, "km/h"

    def distance(self, meters):
        """Convert meters to display string."""
        if self.is_imperial:
            miles = meters / 1609.344
            if miles >= 1.0:
                return "{:.1f} mi".format(miles)
            else:
                feet = meters * 3.28084
                return "{:.0f} ft".format(feet)
        else:
            if meters >= 1000:
                return "{:.1f} km".format(meters / 1000.0)
            return "{:.0f} m".format(meters)

    def altitude(self, meters):
        """Convert meters to display value + unit."""
        if self.is_imperial:
            return meters * 3.28084, "feet"
        return meters, "meters"

    def pressure(self, hpa):
        """Convert hPa to display value + unit."""
        if self.is_imperial:
            return hpa * 0.02953, "inHg"
        return hpa, "hPa"

    def temperature(self, celsius):
        """Convert °C to display value + unit symbol."""
        if self.is_imperial:
            return celsius * 9.0 / 5.0 + 32.0, "F"
        return celsius, "C"

    def elevation(self, meters):
        """Convert elevation gain (meters) to display string."""
        if self.is_imperial:
            feet = meters * 3.28084
            return "+{:.0f} ft".format(feet) if feet > 0 else "0 ft"
        return "+{:.0f} m".format(meters) if meters > 0 else "0 m"

    @property
    def speed_max(self):
        """Max speed for dial face."""
        return 120 if self.is_imperial else 200

    @property
    def speed_unit(self):
        return "mph" if self.is_imperial else "km/h"

    @property
    def speed_major_step(self):
        return 20

    @property
    def speed_minor_step(self):
        return 10


# ---------------------------------------------------------------------------
# Base Page
# ---------------------------------------------------------------------------
class BasePage:
    """Abstract base for a display page."""

    name = "base"

    # Display tick rate while this page is shown (Hz). Text pages need little;
    # the Speed page runs fast so the needle sweeps smoothly.
    update_hz = 5.0

    def __init__(self):
        self._group = displayio.Group()
        self._built = False

    @property
    def group(self):
        if not self._built:
            self.build()
            self._built = True
        return self._group

    def build(self):
        """Override: construct displayio objects and add to self._group."""
        pass

    def update(self, state):
        """Override: refresh displayed data from GaugeState. Called at display rate."""
        pass

    def on_long_press(self, state):
        """Override: handle long-press action. Return True if handled."""
        return False


# ---------------------------------------------------------------------------
# Speed Page
# ---------------------------------------------------------------------------
# How often SpeedPage refreshes its NON-needle elements (readout, GPS dot,
# battery bar), independent of how often update() is called.
#
# [MEASURED on hardware 2026-08-16, firmware/code_jitter_ab*.py]
#   static scene, and refresh() at 5 Hz with nothing changing:  both PERFECT
#   needle alone at 5 Hz over the 230 KB bitmap dial:           CLEAN
#   digital readout alone at 5 Hz:                              CLEAN
#   needle + readout + dot + battery together at 5 Hz:          whole frame
#       slips 1-2 px sideways on EVERY refresh
#   the same combination at 1 Hz:                               slips on 30-50%
# So no single element is too expensive, and the bitmap dial is NOT the culprit
# (that was the initial theory and it was wrong). What matters is the TOTAL area
# recomposited per frame: each dirty region costs PSRAM traffic, and the sum of
# needle + readout crosses the point where the LCD dot-clock DMA is starved
# mid-line and the panel loses pixel phase.
# Fix: keep the needle at the full call rate, because smooth animation is the
# reason this page exists, and let everything else lag. Most frames then become
# "needle only", which is the case measured clean.
SPEED_SLOW_ELEMENT_S = 1.0


# --- Battery icon drawing -------------------------------------------------
# Rounded rectangles via a signed-distance function, with coverage quantized
# to _BAT_LEVELS shades blended against the dial's black background.
# Index 0 is transparent; index k is the colour at k/_BAT_LEVELS strength.
_BAT_LEVELS = 4
_BAT_RADIUS = 5.5       # outer corner radius of the body, px
_BAT_STROKE = 2.0       # outline thickness, px


def _rbox_dist(px, py, x0, y0, x1, y1, r):
    """Signed distance from (px, py) to a rounded box [x0,x1]x[y0,y1]."""
    hx = (x1 - x0) / 2.0
    hy = (y1 - y0) / 2.0
    r = min(r, hx, hy)
    qx = abs(px - (x0 + hx)) - (hx - r)
    qy = abs(py - (y0 + hy)) - (hy - r)
    ox = qx if qx > 0 else 0.0
    oy = qy if qy > 0 else 0.0
    inside = qx if qx > qy else qy
    return math.sqrt(ox * ox + oy * oy) + (inside if inside < 0 else 0.0) - r


def _coverage(d):
    """Pixel coverage (0..1) from a signed distance at the pixel centre."""
    c = 0.5 - d
    return 0.0 if c <= 0 else (1.0 if c >= 1 else c)


def _level(c):
    return int(c * _BAT_LEVELS + 0.5)


def _scale_rgb(color, k):
    """color scaled by k/_BAT_LEVELS, kept on multiples of 8 (RGB565-clean)."""
    out = 0
    for shift in (16, 8, 0):
        ch = (color >> shift) & 0xFF
        ch = (ch * k // _BAT_LEVELS) & 0xF8
        out |= ch << shift
    return out


def _set_level_palette(palette, color):
    for k in range(1, _BAT_LEVELS + 1):
        palette[k] = _scale_rgb(color, k)


def _battery_outline_tilegrid(x, y, w, h, color):
    """Static outline: rounded body ring plus a rounded positive nub."""
    nub_w, nub_h = 3, 8
    bw = w + nub_w
    bmp = displayio.Bitmap(bw, h, _BAT_LEVELS + 1)
    s = _BAT_STROKE
    ny0 = (h - nub_h) / 2.0
    for j in range(h):
        py = j + 0.5
        for i in range(bw):
            px = i + 0.5
            outer = _coverage(_rbox_dist(px, py, 0, 0, w, h, _BAT_RADIUS))
            inner = _coverage(_rbox_dist(px, py, s, s, w - s, h - s,
                                         _BAT_RADIUS - s))
            ring = outer - inner
            # Nub starts at the body's outer edge (no overlap, which would
            # thicken the right wall).
            nub = _coverage(_rbox_dist(px, py, w, ny0, bw, ny0 + nub_h,
                                       1.5))
            c = ring if ring > nub else nub
            bmp[i, j] = _level(c)
    pal = displayio.Palette(_BAT_LEVELS + 1)
    pal.make_transparent(0)
    _set_level_palette(pal, color)
    return displayio.TileGrid(bmp, pixel_shader=pal, x=x, y=y)


def _draw_rounded_fill(bmp, fill_w, h):
    """Redraw the fill bitmap as a rounded bar fill_w px wide."""
    r = 3.5
    for j in range(h):
        py = j + 0.5
        for i in range(bmp.width):
            if i >= fill_w + 1:
                bmp[i, j] = 0
                continue
            bmp[i, j] = _level(_coverage(
                _rbox_dist(i + 0.5, py, 0, 0, fill_w, h, r)))


class SpeedPage(BasePage):
    """Speedometer: sweep needle, digital readout, GPS status."""
    name = "speed"
    # 30 Hz requested; ~16-20 Hz achieved on CP 11.0.1 at 18 MHz (measured
    # 2026-12-24), which reads as a smooth sweep instead of 5 Hz ticking.
    update_hz = 30.0

    def __init__(self, units):
        super().__init__()
        self._units = units
        self._dial = None
        self._needle = None
        self._readout = None
        self._gps_dot = None
        self._gps_palette = None
        self._next_slow = 0.0
        # Cached last-written palette colours, so an unchanged colour does not
        # dirty the shape. Assigning to a displayio.Palette entry marks it dirty
        # whether or not the value differs.
        self._gps_color = None
        self._bat_color = None

    def build(self):
        # Dial face: prefer a designed BMP, fall back to drawing it.
        theme = SPEED_DIAL_THEMES["mph" if self._units.is_imperial else "kmh"]
        dial_path = theme["art"]
        tile = load_dial_bitmap(dial_path)

        if tile is not None:
            # BMP supplies the background, ticks, and numbers. The arc must
            # match the art, not the module default.
            self._group.append(tile)
            self._dial = DialScale(
                self._units.speed_max,
                arc_start=theme["arc"][0],
                arc_sweep=theme["arc"][1])
            # The BMP already contains the unit label baked into the art.
        else:
            # Drawn fallback: black background + vectorio ticks/labels.
            bg_bitmap = displayio.Bitmap(480, 480, 1)
            bg_palette = displayio.Palette(1)
            bg_palette[0] = 0x000000
            self._group.append(
                displayio.TileGrid(bg_bitmap, pixel_shader=bg_palette))
            self._dial = DialFace(
                max_value=self._units.speed_max,
                major_step=self._units.speed_major_step,
                minor_step=self._units.speed_minor_step,
                unit=self._units.speed_unit,
            )
            self._dial.add_to_group(self._group)

        # Digital readout (upper center)
        # Digital readout: bold sprite digits below the hub (never under the
        # needle). Falls back to the terminalio readout if the sprites are
        # missing from the board.
        try:
            self._readout = SpriteReadout(
                "fonts/speed_digits.bmp", center_y=SPEED_READOUT_Y,
                unit_path=theme["unit_sprite"])
        except OSError as e:
            print("[SPEED] sprite readout unavailable ({}), using text".format(e))
            self._readout = DigitalReadout(y_offset=SPEED_READOUT_Y - CY, scale=5)
        self._readout.add_to_group(self._group)
        # Needle: tapered, tip reaching into the major ticks, dark hub.
        self._needle = Needle(color=0xFF3000, length=178, tail=34, width=14,
                              style="lance", cap_radius=16, cap_color=0x282828,
                              cap_inner=(6, 0x787878))
        self._needle.add_to_group(self._group)

        # --- Lower center: GPS dot + battery bar ---
        # GPS status dot
        self._gps_palette = displayio.Palette(1)
        self._gps_palette[0] = 0xFF0000
        self._gps_dot = vectorio.Circle(
            pixel_shader=self._gps_palette, radius=5, x=CX - 40,
            y=SPEED_STATUS_Y)
        self._group.append(self._gps_dot)

        # Battery icon: 40x16 body + 3x8 nub, rounded corners, antialiased.
        # Drawn into two small bitmaps (outline once, fill on width change)
        # instead of five vectorio rectangles.
        self._bat_x = CX - 10
        self._bat_y = SPEED_STATUS_Y - 8
        self._bat_w = 40
        self._bat_h = 16
        self._group.append(_battery_outline_tilegrid(
            self._bat_x, self._bat_y, self._bat_w, self._bat_h, 0x888888))

        # Fill: inset 3 px inside the outline, rounded ends.
        self._bat_fill_max = self._bat_w - 6
        self._bat_fill_h = self._bat_h - 6
        self._bat_fill_bmp = displayio.Bitmap(
            self._bat_fill_max, self._bat_fill_h, _BAT_LEVELS + 1)
        self._bat_fill_palette = displayio.Palette(_BAT_LEVELS + 1)
        self._bat_fill_palette.make_transparent(0)
        _set_level_palette(self._bat_fill_palette, 0x00FF00)
        self._bat_fill_w = 0
        self._group.append(displayio.TileGrid(
            self._bat_fill_bmp, pixel_shader=self._bat_fill_palette,
            x=self._bat_x + 3, y=self._bat_y + 3))

    def update(self, state):
        if self._needle is None:
            return

        speed_kmh = getattr(state, "speed_smoothed", 0.0) or 0.0
        speed, _ = self._units.speed(speed_kmh)

        if speed < 2.0:
            speed = 0.0

        # --- Every frame: the needle, and nothing else. ---
        # Measured clean at 5 Hz even over the bitmap dial. See
        # SPEED_SLOW_ELEMENT_S for why nothing else belongs here.
        self._needle.set_value(speed, self._dial, animate=True)

        # --- At most once per SPEED_SLOW_ELEMENT_S: everything else. ---
        now = time.monotonic()
        if now < self._next_slow:
            return
        self._next_slow = now + SPEED_SLOW_ELEMENT_S

        # Already guards internally on unchanged text.
        self._readout.set_value(speed)

        # GPS dot colour. Written only on change: assigning a Palette entry
        # dirties it even when the value is identical.
        fix = getattr(state, "gps_fix", False)
        gps_color = 0x00FF00 if fix else 0xFF0000
        if gps_color != self._gps_color:
            self._gps_palette[0] = gps_color
            self._gps_color = gps_color

        # Battery fill bar
        vbat = getattr(state, "battery_voltage", 3.7) or 3.7
        # Map 3.4V–4.15V to 0–100%
        pct = max(0.0, min(1.0, (vbat - 3.4) / (4.15 - 3.4)))
        fill_w = max(2, int(self._bat_fill_max * pct))
        if self._bat_fill_w != fill_w:
            _draw_rounded_fill(self._bat_fill_bmp, fill_w, self._bat_fill_h)
            self._bat_fill_w = fill_w

        # Color: green > 40%, yellow 20-40%, red < 20%
        if pct > 0.4:
            bat_color = 0x00FF00
        elif pct > 0.2:
            bat_color = 0xFFAA00
        else:
            bat_color = 0xFF0000
        if bat_color != self._bat_color:
            _set_level_palette(self._bat_fill_palette, bat_color)
            self._bat_color = bat_color

    def on_long_press(self, state):
        """Toggle imperial/metric and rebuild."""
        # Palettes are recreated by build(), so drop the cached colours or the
        # change-detection would suppress the first write to the new palettes.
        self._gps_color = None
        self._bat_color = None
        self._next_slow = 0.0
        self._units.toggle()
        self._built = False
        while len(self._group):
            self._group.pop()
        self.build()
        self._built = True
        return True


# ---------------------------------------------------------------------------
# Compass Page
# ---------------------------------------------------------------------------
def _thousands(n):
    """1240 -> '1,240'. Done by hand: MicroPython format has no ',' option."""
    sign = "-" if n < 0 else ""
    digits = str(abs(n))
    groups = []
    while len(digits) > 3:
        groups.insert(0, digits[-3:])
        digits = digits[:-3]
    groups.insert(0, digits)
    return sign + ",".join(groups)


class CompassPage(BasePage):
    """Altitude & Heading page: rotating compass card (speed5 style).

    The card (ticks + labels, dials/compass_card.bmp, drawn by
    assets/make_compass_mock.py --card-bmp) is rotated by -heading into a
    canvas with bitmaptools.rotozoom, under a fixed red arrow inside the ring
    that points up (direction of travel). Centre: cardinal + heading; lower
    half: GPS elevation. Class name kept as CompassPage to preserve the
    page-navigation identity and the 3-axis mag-cal long-press.

    Cost [MEASURED 2026-12-25 with a bench timing script, CP 11.0.1,
    rotation 180]: rotozoom ~130-200 ms plus a ~110 ms refresh, so the card
    turns at ~3 fps. It is only redrawn when the heading moves by
    CARD_STEP_DEG, so a steady heading costs nothing. Blocks the main loop
    while drawing, which is acceptable on this page only.
    """
    name = "alt+hdg"
    CARD_STEP_DEG = 1.0
    CARD_PATH = "dials/compass_card.bmp"
    # Card radius is 216 px (speed dial radii); rotate only the square
    # around it.
    _CLIP0 = (CX - 220, CY - 220)
    _CLIP1 = (CX + 220, CY + 220)

    def __init__(self, units=None):
        super().__init__()
        self._units = units
        self._needle = None
        self._heading_label = None
        self._source_label = None
        self._cardinal_label = None
        self._alt_label = None
        self._alt_unit_label = None
        self._card = None
        self._canvas = None
        self._card_heading = None
        self._cal_color = 0xFFFFFF
        self._status_clear_at = None

    # 8-point compass rose. Index = round(heading / 45) mod 8.
    _CARDINAL_8 = ("N", "NE", "E", "SE", "S", "SW", "W", "NW")

    @staticmethod
    def _cardinal(heading):
        """Return the 8-point cardinal string for a heading in [0, 360)."""
        return CompassPage._CARDINAL_8[int((heading + 22.5) // 45) % 8]

    def build(self):
        from gauge_renderer import _load_indexed_bmp_to_ram
        loaded = None
        try:
            loaded = _load_indexed_bmp_to_ram(self.CARD_PATH)
        except OSError as e:
            print("[CMP] card art missing: {!r}".format(e))
        if loaded is not None:
            self._card, card_pal = loaded
            self._canvas = displayio.Bitmap(480, 480, len(card_pal))
            self._group.append(displayio.TileGrid(self._canvas,
                                                  pixel_shader=card_pal))
            self._card_heading = None
        else:
            bg = displayio.Bitmap(480, 480, 1)
            bg_pal = displayio.Palette(1)
            bg_pal[0] = 0x000000
            self._group.append(displayio.TileGrid(bg, pixel_shader=bg_pal))

        # Direction-of-travel arrow: fixed, inside the ring, pointing up.
        arrow_pal = displayio.Palette(1)
        arrow_pal[0] = 0xFF3000
        self._group.append(vectorio.Polygon(
            pixel_shader=arrow_pal,
            points=[(0, 0), (-15, 40), (0, 30), (15, 40)],
            x=CX, y=CY - 128))

        # Mountain glyph beside the elevation.
        peak_pal = displayio.Palette(1)
        peak_pal[0] = 0x888888
        my = CY + 74
        self._group.append(vectorio.Polygon(
            pixel_shader=peak_pal, points=[(-62, 10), (-46, -14), (-30, 10)],
            x=CX, y=my))
        self._group.append(vectorio.Polygon(
            pixel_shader=peak_pal, points=[(-44, 10), (-34, -4), (-24, 10)],
            x=CX, y=my))

        if not HAS_LABELS:
            return
        self._cardinal_label = AALabel(
            load_font(28), text="--", color=0x888888,
            anchor_point=(0.5, 0.5), anchored_position=(CX, CY - 52))
        self._group.append(self._cardinal_label)
        # Heading colour is the HONEST calibration indicator:
        #   green = a stored hard-iron cal was loaded from NVM
        #   white = running on class-default offsets (uncalibrated)
        _cal_color = 0xFFFFFF
        try:
            import g1_persist
            if g1_persist.get_mag_cal() is not None:
                _cal_color = 0x00FF00
        except Exception:
            pass
        self._cal_color = _cal_color
        self._heading_label = AALabel(
            load_font(60), text="---", color=_cal_color,
            anchor_point=(0.5, 0.5), anchored_position=(CX, CY + 2))
        self._group.append(self._heading_label)
        self._alt_label = AALabel(
            load_font(28), text="---", color=0xFFFFFF,
            anchor_point=(0.5, 0.5), anchored_position=(CX + 14, my))
        self._group.append(self._alt_label)
        self._alt_unit_label = AALabel(
            load_font(18), text="FT", color=0x888888,
            anchor_point=(0.5, 0.5), anchored_position=(CX, my + 30))
        self._group.append(self._alt_unit_label)
        # Status line, blank in normal use. Mag calibration (long press) and
        # error states write here.
        self._source_label = AALabel(
            load_font(18), text="", color=0x888888,
            anchor_point=(0.5, 0.5), anchored_position=(CX, CY + 40))
        self._group.append(self._source_label)

    def _draw_card(self, heading):
        if self._card is None:
            return
        bitmaptools.rotozoom(self._canvas, self._card, ox=CX, oy=CY,
                             px=CX, py=CY, dest_clip0=self._CLIP0,
                             dest_clip1=self._CLIP1,
                             angle=-math.radians(heading), scale=1.0)
        self._card_heading = heading

    def update(self, state):
        if self._heading_label is None:
            return
        heading = (getattr(state, "heading_active", 0.0) or 0.0) % 360

        # --- Card: redraw only when the heading has moved enough ---
        last = self._card_heading
        if last is None or abs((heading - last + 180) % 360 - 180) >= \
                self.CARD_STEP_DEG:
            self._draw_card(heading)

        # --- Elevation (GPS) ---
        if self._alt_label is not None:
            alt_m = getattr(state, "altitude_gps", 0.0) or 0.0
            units = getattr(self, "_units", None)
            if units is not None:
                alt_val, alt_unit = units.altitude(alt_m)
            else:
                alt_val, alt_unit = alt_m * 3.28084, "FT"
            alt_text = _thousands(int(round(alt_val)))
            if self._alt_label.text != alt_text:
                self._alt_label.text = alt_text
            u = alt_unit.upper()
            if self._alt_unit_label is not None and \
                    self._alt_unit_label.text != u:
                self._alt_unit_label.text = u

        # --- Cardinal + numeric heading ---
        card = self._cardinal(heading)
        if self._cardinal_label is not None and \
                self._cardinal_label.text != card:
            self._cardinal_label.text = card
        new_text = "{:03d}\u00b0".format(int(heading + 0.5) % 360)
        if self._heading_label.text != new_text:
            self._heading_label.text = new_text
        if self._heading_label.color != self._cal_color:
            self._heading_label.color = self._cal_color

        # --- Status line: clear calibration/error messages after 5 s ---
        if self._source_label is not None and self._source_label.text:
            now = time.monotonic()
            if self._status_clear_at is None:
                self._status_clear_at = now + 5.0
            elif now >= self._status_clear_at:
                self._source_label.text = ""
                self._status_clear_at = None

    def on_long_press(self, state):
        """Enter magnetometer calibration mode (3-axis hard-iron).

        Shows 'MOVE ALL DIRECTIONS' and collects min/max on X, Y AND Z for
        ~20 seconds. The user should tumble the device through all
        orientations (a flat figure-8 plus pitch and roll), not just spin it
        flat, so Z is exercised as well as X/Y.

        On completion, computes hard-iron offsets = (max+min)/2 per axis and
        stores them to NVM. X/Y are always stored (heading depends on them).
        Z is stored only if its range is meaningful -- the mounting magnets can
        saturate Z, and a saturated Z must not overwrite a good value.

        NOTE: this has NO effect on tilt tolerance. Heading is still the flat
        atan2(X, Y); with no accelerometer there is no gravity reference to
        tilt-compensate against. 3-axis hard-iron cal only cleans up the raw
        vector; meaningful tilt immunity needs an IMU (Rev3 hardware).

        Blocks the main loop for ~20s (needle frozen, GPS drains missed).
        Acceptable for a one-time procedure.
        """
        from g1_validation import LIS3MDL
        import g1_persist

        if not getattr(state, "mag_available", False):
            if self._source_label:
                self._source_label.text = "NO MAG"
                self._source_label.color = 0xFF0000
            return True

        # Get display for manual refresh during this blocking operation.
        # With auto_refresh=False the panel shows nothing until refresh() is
        # called. We need to push label changes to the screen during the 15s
        # blocking loop. FramebufferDisplay doesn't register in displayio's
        # global list, so we pass it via state._display from the main loop.
        _display = getattr(state, "_display", None)

        def _refresh():
            if _display:
                try:
                    _display.refresh()
                except Exception:
                    pass

        # Repurpose the heading label as a status display
        if self._heading_label:
            self._heading_label.text = "CAL"
            self._heading_label.color = 0xFFFF00
        if self._source_label:
            self._source_label.text = "MOVE ALL DIRECTIONS"
            self._source_label.color = 0xFFFF00
        _refresh()

        print("[MAG_CAL] Starting — tumble device through all orientations "
              "(figure-8 + pitch + roll) to cover X, Y AND Z")

        # Read initial raw values for diagnostics
        try:
            i2c = getattr(state, "_i2c", None)
            if i2c is None:
                raise RuntimeError("no I2C on state")
            while not i2c.try_lock():
                pass
            try:
                buf = bytearray(6)
                i2c.writeto_then_readfrom(0x1C, bytes([0x28 | 0x80]), buf)
            finally:
                i2c.unlock()
            rx = LIS3MDL._s16(buf[0] | buf[1] << 8)
            ry = LIS3MDL._s16(buf[2] | buf[3] << 8)
            rz = LIS3MDL._s16(buf[4] | buf[5] << 8)
            print("[MAG_CAL] Raw gauss: X={:.3f} Y={:.3f} Z={:.3f}".format(
                LIS3MDL.raw_to_gauss(rx), LIS3MDL.raw_to_gauss(ry), LIS3MDL.raw_to_gauss(rz)))
        except Exception as e:
            print("[MAG_CAL] initial read failed: {}".format(repr(e)))

        # Temporarily zero cal offsets so reads are RAW (all three axes now).
        old_x = LIS3MDL.CAL_OFFSET_X
        old_y = LIS3MDL.CAL_OFFSET_Y
        old_z = LIS3MDL.CAL_OFFSET_Z
        LIS3MDL.CAL_OFFSET_X = 0.0
        LIS3MDL.CAL_OFFSET_Y = 0.0
        LIS3MDL.CAL_OFFSET_Z = 0.0

        # Collect min/max over the cal window. The main loop is blocked, so we
        # poll the mag ourselves via the shared I2C bus (not locked between
        # main-loop iterations). Longer window than the old 2-axis flat sweep
        # because covering Z needs the user to also pitch/roll the device, not
        # just spin it flat.
        CAL_DURATION_S = 20.0
        start = time.monotonic()
        x_min = x_max = y_min = y_max = z_min = z_max = None
        samples = 0

        # We can't call mag.read() because we don't have the mag object here.
        # But we stored state.heading_mag from the main loop. Instead, let's
        # read raw directly via the I2C that the main code_gauge.py set up.
        # The I2C bus is available between our time.sleep() calls because the
        # main loop is us (we're blocking it).
        #
        # Actually the simplest: the state object carries the raw gauss values
        # from the last mag.read() — but those had the OLD cal applied. Since
        # we just zeroed the class offsets, the NEXT mag.read() (which won't
        # happen because we're blocking) would give raw. So we must read
        # directly here.
        #
        # Get the I2C from _state_i2c if available, else create one.
        # Fortunately, in CircuitPython the existing busio.I2C stays valid and
        # we can access it via the LIS3MDL's stored reference if we had one.
        # Simplest path: just do raw register reads on the global I2C.
        # The main loop's i2c object is in the caller's scope — but we only
        # have `state`. Store i2c on state from code_gauge.py.

        i2c = getattr(state, "_i2c", None)
        if i2c is None:
            # Fallback: try to create (will fail if pins are in use)
            LIS3MDL.CAL_OFFSET_X = old_x
            LIS3MDL.CAL_OFFSET_Y = old_y
            LIS3MDL.CAL_OFFSET_Z = old_z
            if self._source_label:
                self._source_label.text = "NO I2C"
                self._source_label.color = 0xFF0000
            return True

        while (time.monotonic() - start) < CAL_DURATION_S:
            try:
                while not i2c.try_lock():
                    pass
                try:
                    buf = bytearray(6)
                    i2c.writeto_then_readfrom(0x1C, bytes([0x28 | 0x80]), buf)
                finally:
                    i2c.unlock()
                raw_x = LIS3MDL._s16(buf[0] | buf[1] << 8)
                raw_y = LIS3MDL._s16(buf[2] | buf[3] << 8)
                raw_z = LIS3MDL._s16(buf[4] | buf[5] << 8)
                gx = LIS3MDL.raw_to_gauss(raw_x)
                gy = LIS3MDL.raw_to_gauss(raw_y)
                gz = LIS3MDL.raw_to_gauss(raw_z)

                if x_min is None:
                    x_min = x_max = gx
                    y_min = y_max = gy
                    z_min = z_max = gz
                else:
                    if gx < x_min: x_min = gx
                    if gx > x_max: x_max = gx
                    if gy < y_min: y_min = gy
                    if gy > y_max: y_max = gy
                    if gz < z_min: z_min = gz
                    if gz > z_max: z_max = gz
                samples += 1
            except Exception as e:
                print("[MAG_CAL] read error: {}".format(repr(e)))

            # Update countdown on display
            remaining = CAL_DURATION_S - (time.monotonic() - start)
            if self._heading_label and samples % 5 == 0:
                self._heading_label.text = "{:.0f}s".format(max(0, remaining))
                _refresh()

            time.sleep(0.1)  # ~10 Hz sampling

        # Compute offsets
        if samples < 20 or x_min is None:
            LIS3MDL.CAL_OFFSET_X = old_x
            LIS3MDL.CAL_OFFSET_Y = old_y
            LIS3MDL.CAL_OFFSET_Z = old_z
            if self._source_label:
                self._source_label.text = "TOO FEW SAMPLES"
                self._source_label.color = 0xFF0000
            print("[MAG_CAL] Failed — only {} samples".format(samples))
            return True

        offset_x = (x_max + x_min) / 2.0
        offset_y = (y_max + y_min) / 2.0
        offset_z = (z_max + z_min) / 2.0
        x_range = x_max - x_min
        y_range = y_max - y_min
        z_range = z_max - z_min

        print("[MAG_CAL] Done. {} samples".format(samples))
        print("[MAG_CAL]   X: min={:.3f} max={:.3f} range={:.3f} offset={:.3f}".format(
            x_min, x_max, x_range, offset_x))
        print("[MAG_CAL]   Y: min={:.3f} max={:.3f} range={:.3f} offset={:.3f}".format(
            y_min, y_max, y_range, offset_y))
        print("[MAG_CAL]   Z: min={:.3f} max={:.3f} range={:.3f} offset={:.3f}".format(
            z_min, z_max, z_range, offset_z))

        # Sanity check: X and Y are required (heading is computed from them, and
        # a flat spin covers both). If either is tiny, the user didn't move it.
        if x_range < 0.1 or y_range < 0.1:
            LIS3MDL.CAL_OFFSET_X = old_x
            LIS3MDL.CAL_OFFSET_Y = old_y
            LIS3MDL.CAL_OFFSET_Z = old_z
            if self._source_label:
                self._source_label.text = "MOVE MORE"
                self._source_label.color = 0xFF0000
            print("[MAG_CAL] X/Y range too small — did not move enough")
            return True

        # Z is different: the mounting magnets' flux is largely vertical, so on
        # this build Z can be saturated and a full tumble may still yield only a
        # small Z swing. That is EXPECTED and must NOT fail the cal. Only trust
        # (and persist) a Z offset when the Z range is meaningful; otherwise
        # keep the prior Z (class default / previously stored) and store X/Y
        # only, so a saturated Z does not overwrite a good value with noise.
        Z_MIN_RANGE = 0.1
        if z_range >= Z_MIN_RANGE:
            store_z = offset_z
            z_note = "cal"
        else:
            store_z = None
            offset_z = old_z  # keep prior Z for the live class value
            z_note = "kept (range {:.3f} < {:.2f}, likely magnet-saturated)".format(
                z_range, Z_MIN_RANGE)
        print("[MAG_CAL]   Z decision: {}".format(z_note))

        # Store to NVM and apply to the running LIS3MDL class. store_z=None
        # persists a 2-axis cal (clears any stale Z marker); a real value
        # persists all three.
        g1_persist.set_mag_cal(offset_x, offset_y, store_z)
        LIS3MDL.set_hard_iron_cal(offset_x, offset_y, offset_z)

        if self._heading_label:
            self._heading_label.text = "DONE"
            self._heading_label.color = 0x00FF00
        if self._source_label:
            self._source_label.text = "X={:.2f} Y={:.2f} Z={:.2f}".format(
                offset_x, offset_y, offset_z)
            self._source_label.color = 0x00FF00
        _refresh()

        print("[MAG_CAL] Stored to NVM. Active immediately.")
        return True


# ---------------------------------------------------------------------------
# Trip Page
# ---------------------------------------------------------------------------
# Trip layout, kept inside the round panel (same numbers as
# assets/make_page_faces.py).
TRIP_TITLE_Y = 100
TRIP_ROWS_Y = (150, 190, 230, 270, 310)
TRIP_DIVIDERS_Y = (170, 210, 250, 290)
TRIP_X0, TRIP_X1 = 118, 362
TRIP_HINT_Y = 372


class TripPage(BasePage):
    """Trip computer: distance, time, avg speed, max speed, elevation gain."""

    name = "trip"

    def __init__(self, units):
        super().__init__()
        self._units = units
        self._labels = {}

    def build(self):
        bg_bitmap = displayio.Bitmap(480, 480, 1)
        bg_palette = displayio.Palette(1)
        bg_palette[0] = 0x000000
        self._group.append(displayio.TileGrid(bg_bitmap, pixel_shader=bg_palette))
        # Faint dividers between the rows (assets/make_page_faces.py mock).
        div_pal = displayio.Palette(1)
        div_pal[0] = 0x282828
        for y in TRIP_DIVIDERS_Y:
            self._group.append(vectorio.Rectangle(
                pixel_shader=div_pal, width=TRIP_X1 - TRIP_X0, height=2,
                x=TRIP_X0, y=y - 1))

        if not HAS_LABELS:
            return

        # Title
        title = AALabel(
            load_font(28), text="TRIP", color=0xFFFFFF,
            anchor_point=(0.5, 0.5), anchored_position=(CX, TRIP_TITLE_Y))
        self._group.append(title)

        # Data fields
        fields = [
            ("dist", "DIST:", "---", TRIP_ROWS_Y[0]),
            ("time", "TIME:", "00:00:00", TRIP_ROWS_Y[1]),
            ("avg", "AVG:", "---", TRIP_ROWS_Y[2]),
            ("max", "MAX:", "---", TRIP_ROWS_Y[3]),
            ("elev", "ELEV:", "---", TRIP_ROWS_Y[4]),
        ]
        for key, prefix, default, y in fields:
            pfx = AALabel(
                load_font(28), text=prefix, color=0x888888,
                anchor_point=(0.0, 0.5), anchored_position=(TRIP_X0, y))
            self._group.append(pfx)
            val = AALabel(
                load_font(28), text=default, color=0xFFFFFF,
                anchor_point=(1.0, 0.5), anchored_position=(TRIP_X1, y))
            self._group.append(val)
            self._labels[key] = val

        # Reset hint
        hint = AALabel(
            load_font(18), text="HOLD TO RESET", color=0x555555,
            anchor_point=(0.5, 0.5), anchored_position=(CX, TRIP_HINT_Y))
        self._group.append(hint)

    def update(self, state):
        if not self._labels:
            return

        dist_m = getattr(state, "trip_distance_m", 0.0) or 0.0
        time_s = getattr(state, "trip_time_s", 0) or 0
        max_spd = getattr(state, "trip_max_speed", 0.0) or 0.0
        elev_m = getattr(state, "trip_elevation_gain", 0.0) or 0.0
        moving_s = getattr(state, "trip_moving_time_s", 0) or 0

        # Distance
        self._set("dist", self._units.distance(dist_m))

        # Time
        h = time_s // 3600
        m = (time_s % 3600) // 60
        s = time_s % 60
        self._set("time", "{:02d}:{:02d}:{:02d}".format(h, m, s))

        # Average speed
        if moving_s > 0:
            avg_kmh = (dist_m / 1000.0) / (moving_s / 3600.0)
            avg_val, avg_unit = self._units.speed(avg_kmh)
            self._set("avg", "{:.1f} {}".format(avg_val, avg_unit))
        else:
            self._set("avg", "---")

        # Max speed
        max_val, max_unit = self._units.speed(max_spd)
        self._set("max", "{:.1f} {}".format(max_val, max_unit))

        # Elevation gain
        self._set("elev", self._units.elevation(elev_m))

    def _set(self, key, text):
        lbl = self._labels.get(key)
        if lbl and lbl.text != text:
            lbl.text = text

    def on_long_press(self, state):
        """Reset ALL trip counters including elapsed time."""
        state.trip_distance_m = 0.0
        state.trip_time_s = 0
        state.trip_max_speed = 0.0
        state.trip_elevation_gain = 0.0
        state.trip_moving_time_s = 0
        state.trip_start_time = time.monotonic()  # Reset the clock
        # Persist the reset immediately so a brownout doesn't restore old data
        try:
            import g1_persist
            g1_persist.clear_trip()
        except Exception:
            pass
        return True


# ---------------------------------------------------------------------------
# Altitude Page
# ---------------------------------------------------------------------------
class AltitudePage(BasePage):
    """Barometric altitude + pressure readout."""

    name = "altitude"

    def __init__(self, units):
        super().__init__()
        self._units = units
        self._alt_label = None
        self._unit_label = None
        self._pres_label = None
        self._temp_label = None

    def build(self):
        bg_bitmap = displayio.Bitmap(480, 480, 1)
        bg_palette = displayio.Palette(1)
        bg_palette[0] = 0x000000
        self._group.append(displayio.TileGrid(bg_bitmap, pixel_shader=bg_palette))

        if not HAS_LABELS:
            return

        self._alt_label = Label(
            terminalio.FONT, text="---", color=0xFFFFFF, scale=5,
            anchor_point=(0.5, 0.5), anchored_position=(CX, CY - 40))
        self._group.append(self._alt_label)

        _, unit_str = self._units.altitude(0)
        self._unit_label = Label(
            terminalio.FONT, text=unit_str, color=0x888888, scale=2,
            anchor_point=(0.5, 0.5), anchored_position=(CX, CY + 10))
        self._group.append(self._unit_label)

        self._pres_label = Label(
            terminalio.FONT, text="---", color=0xAAAAAA, scale=2,
            anchor_point=(0.5, 0.5), anchored_position=(CX, CY + 60))
        self._group.append(self._pres_label)

        self._temp_label = Label(
            terminalio.FONT, text="--", color=0x888888, scale=2,
            anchor_point=(0.5, 0.5), anchored_position=(CX, CY + 100))
        self._group.append(self._temp_label)

    def update(self, state):
        pressure = getattr(state, "pressure_hpa", 0.0) or 0.0
        alt_m = getattr(state, "altitude_baro", 0.0) or 0.0
        temp_c = getattr(state, "temperature_c", 0.0) or 0.0

        if self._alt_label:
            alt_val, alt_unit = self._units.altitude(alt_m)
            new_text = "{:.0f}".format(alt_val)
            if self._alt_label.text != new_text:
                self._alt_label.text = new_text
            if self._unit_label and self._unit_label.text != alt_unit:
                self._unit_label.text = alt_unit

        if self._pres_label:
            pres_val, pres_unit = self._units.pressure(pressure)
            fmt = "{:.2f} {}".format(pres_val, pres_unit) if self._units.is_imperial else "{:.1f} {}".format(pres_val, pres_unit)
            if self._pres_label.text != fmt:
                self._pres_label.text = fmt

        if self._temp_label:
            temp_val, temp_sym = self._units.temperature(temp_c)
            new_text = "{:.0f}{}".format(temp_val, temp_sym)
            if self._temp_label.text != new_text:
                self._temp_label.text = new_text


# ---------------------------------------------------------------------------
# Clock Page
# ---------------------------------------------------------------------------
def _hand_points(angle_deg, length, tail, width):
    """Tapered hand polygon around (0, 0); angle 0 = 12 o'clock, clockwise."""
    a = math.radians(angle_deg)
    ux, uy = math.sin(a), -math.cos(a)
    px, py = -uy * width / 2, ux * width / 2
    tx, ty = ux * length, uy * length
    bx, by = -ux * tail, -uy * tail
    return [(int(bx + px), int(by + py)),
            (int(tx + px * 0.35), int(ty + py * 0.35)),
            (int(tx - px * 0.35), int(ty - py * 0.35)),
            (int(bx - px), int(by - py))]


_WEEKDAYS = ("MON", "TUE", "WED", "THU", "FRI", "SAT", "SUN")


def _weekday(y, m, d):
    """0 = Monday. Sakamoto's method."""
    t = (0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4)
    if m < 3:
        y -= 1
    return (y + y // 4 - y // 100 + y // 400 + t[m - 1] + d + 6) % 7


class ClockPage(BasePage):
    """GPS-derived time: analog hands on a speed5-style face, or digital.

    Long press toggles the style; the choice is stored in NVM
    (g1_persist.get/set_clock_style). The face is dials/clock_face.bmp from
    assets/make_page_faces.py device.
    """
    name = "clock"
    FACE_PATH = "dials/clock_face.bmp"

    def __init__(self, utc_offset=-6.0):
        super().__init__()
        self._utc_offset = utc_offset
        self._time_label = None
        self._date_label = None
        self._analog = None
        self._digital = None
        self._hands = None
        self._day_label = None
        self._shown = None
        self._style = "analog"
        try:
            import g1_persist
            self._style = g1_persist.get_clock_style()
        except Exception:
            pass

    def build(self):
        from gauge_renderer import _load_indexed_bmp_to_ram
        bg_bitmap = displayio.Bitmap(480, 480, 1)
        bg_palette = displayio.Palette(1)
        bg_palette[0] = 0x000000
        self._group.append(displayio.TileGrid(bg_bitmap, pixel_shader=bg_palette))

        # --- Analog: face, day/date, hands, hub ---
        self._analog = displayio.Group()
        face = None
        try:
            face = _load_indexed_bmp_to_ram(self.FACE_PATH)
        except OSError as e:
            print("[CLK] face art missing: {!r}".format(e))
        if face is not None:
            self._analog.append(displayio.TileGrid(face[0], pixel_shader=face[1]))
        if HAS_LABELS:
            self._day_label = AALabel(
                load_font(28), text="", color=0x888888,
                anchor_point=(0.5, 0.5), anchored_position=(CX, CY + 70))
            self._analog.append(self._day_label)
        white = displayio.Palette(1)
        white[0] = 0xFFFFFF
        red = displayio.Palette(1)
        red[0] = 0xFF3000
        hub = displayio.Palette(1)
        hub[0] = 0x282828
        self._hands = []
        for length, tail, width, pal in ((110, 18, 12, white),   # hour
                                         (165, 22, 9, white),    # minute
                                         (178, 30, 4, red)):     # second
            poly = vectorio.Polygon(pixel_shader=pal,
                                    points=_hand_points(0, length, tail, width),
                                    x=CX, y=CY)
            self._hands.append((poly, length, tail, width))
            self._analog.append(poly)
        self._analog.append(vectorio.Circle(pixel_shader=hub, radius=12,
                                            x=CX, y=CY))
        self._group.append(self._analog)

        # --- Digital: the original layout ---
        self._digital = displayio.Group()
        if HAS_LABELS:
            self._time_label = AALabel(
                load_font(60), text="--:--:--", color=0xFFFFFF,
                anchor_point=(0.5, 0.5), anchored_position=(CX, CY - 20))
            self._digital.append(self._time_label)
            self._date_label = AALabel(
                load_font(28), text="----/--/--", color=0x888888,
                anchor_point=(0.5, 0.5), anchored_position=(CX, CY + 40))
            self._digital.append(self._date_label)
        self._group.append(self._digital)
        self._apply_style()

    def _apply_style(self):
        analog = self._style == "analog"
        if self._analog is not None:
            self._analog.hidden = not analog
        if self._digital is not None:
            self._digital.hidden = analog
        self._shown = None   # force a redraw in the new style

    def _set_hand(self, i, angle):
        poly, length, tail, width = self._hands[i]
        poly.points = _hand_points(angle, length, tail, width)

    def update(self, state):
        # UTC from GPS -> local, with US daylight saving and the local date
        # (the raw RMC date is UTC, so it would flip to "tomorrow" in the
        # evening). self._utc_offset is the STANDARD-time offset.
        import g1_time
        utc = getattr(state, "utc_time", None)
        ymd = g1_time.parse_rmc_date(getattr(state, "date_raw", None))
        if not utc:
            return
        h, m, sec = utc
        if ymd and ymd[0] >= 2020:
            y, mo, d, h, m, sec, _dst = g1_time.local_time(
                ymd[0], ymd[1], ymd[2], h, m, sec, self._utc_offset)
            date_text = "{}/{:02d}/{:02d}".format(y, mo, d)
            day_text = "{} {}".format(_WEEKDAYS[_weekday(y, mo, d)], d)
        else:
            # No valid date yet: can't know DST, show standard time.
            h = int((h + self._utc_offset) % 24)
            date_text = day_text = None
        now = (h, m, sec)
        if now == self._shown:
            return
        if self._style == "analog" and self._hands:
            last = self._shown
            if last is None or last[:2] != now[:2]:
                self._set_hand(0, (h % 12) * 30 + m * 0.5)
                self._set_hand(1, m * 6 + sec * 0.1)
            elif sec % 10 == 0:
                self._set_hand(1, m * 6 + sec * 0.1)
            self._set_hand(2, sec * 6)
            if day_text and self._day_label and self._day_label.text != day_text:
                self._day_label.text = day_text
        elif self._time_label is not None:
            new_text = "{:02d}:{:02d}:{:02d}".format(h, m, sec)
            if self._time_label.text != new_text:
                self._time_label.text = new_text
            if date_text and self._date_label and \
                    self._date_label.text != date_text:
                self._date_label.text = date_text
        self._shown = now

    def on_long_press(self, state):
        """Toggle analog / digital and remember the choice."""
        self._style = "digital" if self._style == "analog" else "analog"
        try:
            import g1_persist
            g1_persist.set_clock_style(self._style)
        except Exception as e:
            print("[CLK] style save failed: {!r}".format(e))
        print("[CLK] style -> {}".format(self._style))
        self._apply_style()
        self.update(state)
        return True


# ---------------------------------------------------------------------------
# GPS Stats Page
# ---------------------------------------------------------------------------
class GPSPage(BasePage):
    """GPS diagnostics: sats, HDOP, CN0, fix status, lat/lon."""

    name = "gps"

    def __init__(self):
        super().__init__()
        self._labels = {}

    def build(self):
        bg_bitmap = displayio.Bitmap(480, 480, 1)
        bg_palette = displayio.Palette(1)
        bg_palette[0] = 0x000000
        self._group.append(displayio.TileGrid(bg_bitmap, pixel_shader=bg_palette))

        if not HAS_LABELS:
            return

        title = Label(
            terminalio.FONT, text="GPS", color=0xFFFFFF, scale=3,
            anchor_point=(0.5, 0.0), anchored_position=(CX, 50))
        self._group.append(title)

        # 9 rows, ONE combined "PREFIX value" Label each (was a prefix Label +
        # value Label pair = 18 Labels). Halving the Label count matters: the
        # displayio compositor tree-walk in refresh() scales with element
        # COUNT, and this was the heaviest page in the app (20 tree elements).
        # Now 9 rows + title + background = 11.
        #
        # Rows are CENTER-anchored on the round panel (anchor 0.5 at CX) so the
        # width math is trivial and the layout stays symmetric. The longest row
        # is "LON: -97.80626" (14 chars x 12 px at scale 2 = 168 px), spanning
        # CX +/- 84 = 156..324, well inside the ~200 px safe radius. Vertical
        # band y = 115..387 is the same as before (240 +/- 152 fits at CX).
        fields = [
            ("fix", 115),
            ("sats", 149),
            ("hdop", 183),
            ("cn0", 217),
            ("lat", 251),
            ("lon", 285),
            ("spd", 319),
            ("bat", 353),
            ("chg", 387),
        ]
        for key, y in fields:
            row = Label(
                terminalio.FONT, text="---", color=0xFFFFFF, scale=2,
                anchor_point=(0.5, 0.5), anchored_position=(CX, y))
            self._group.append(row)
            self._labels[key] = row

    def update(self, state):
        if not self._labels:
            return

        fix = getattr(state, "gps_fix", False)
        sats = getattr(state, "sats_used", 0) or 0
        hdop = getattr(state, "hdop", 99.99) or 99.99
        cn0 = getattr(state, "max_cn0", 0) or 0
        lat = getattr(state, "latitude", None)
        lon = getattr(state, "longitude", None)
        spd = getattr(state, "speed_kmh", 0.0) or 0.0
        # No `or` fallback on vbat: 0.0 is a legitimate "not sampled yet" value
        # and must show as --- rather than being silently replaced by a default.
        vbat = getattr(state, "battery_voltage", 0.0)
        charging = getattr(state, "charging", False)
        usb = getattr(state, "usb_connected", False)

        # Each row is a combined "PREFIX value" string. Status rows (fix, chg)
        # colour the WHOLE row -- with one Label per row the prefix and value
        # can no longer differ in colour, and colouring the whole row by status
        # reads at least as clearly as the old grey-prefix / coloured-value.
        self._set("fix", "FIX: {}".format("3D FIX" if fix else "NO FIX"),
                  0x00FF00 if fix else 0xFF0000)
        self._set("sats", "SATS: {}".format(sats))
        self._set("hdop", "HDOP: {:.2f}".format(hdop))
        self._set("cn0", "CN0: {} dB-Hz".format(cn0))
        self._set("lat", "LAT: {:.5f}".format(lat) if lat else "LAT: ---")
        self._set("lon", "LON: {:.5f}".format(lon) if lon else "LON: ---")
        self._set("spd", "SPD: {:.1f} kn".format(spd / 1.852))

        # Raw diagnostics: no smoothing, no thresholds, no SoC estimate. This
        # page exists to report what the hardware actually says.
        self._set("bat", "BAT: {:.2f} V".format(vbat) if vbat > 0 else "BAT: ---")
        # USB is appended because it is what makes the voltage interpretable:
        # with USB in, the charger holds the cell near 4.2 V, so a high reading
        # says nothing about the cell's real state of charge.
        self._set("chg", "CHG: {}{}".format(
            "TRUE" if charging else "FALSE", " (USB)" if usb else ""),
            0x00FF00 if charging else 0x888888)

    def _set(self, key, text, color=None):
        lbl = self._labels.get(key)
        if lbl:
            if lbl.text != text:
                lbl.text = text
            if color is not None and lbl.color != color:
                lbl.color = color


# ---------------------------------------------------------------------------
# PageManager — handles navigation and lifecycle
# ---------------------------------------------------------------------------
class PageManager:
    """Manages page list, navigation, and display switching."""

    def __init__(self, display, pages):
        self._display = display
        self._pages = pages
        self._current_idx = 0
        self._display.root_group = self._pages[0].group

    @property
    def current_page(self):
        return self._pages[self._current_idx]

    def next_page(self):
        """Advance to next page (wraps around)."""
        self._current_idx = (self._current_idx + 1) % len(self._pages)
        self._display.root_group = self.current_page.group

    def prev_page(self):
        """Go back one page (wraps around)."""
        self._current_idx = (self._current_idx - 1) % len(self._pages)
        self._display.root_group = self.current_page.group

    def set_page(self, index):
        """Jump to a specific page by index."""
        self._current_idx = index % len(self._pages)
        self._display.root_group = self.current_page.group

    def rebind_display(self, display):
        """Point this manager at a NEW display object.

        Needed after displayio.release_displays() -- e.g. returning from the
        GPS soak mode, which releases the framebuffer to stop the dot clock.
        The old display object is defunct at that point, but displayio.Group
        instances are independent of the display, so every page's already-built
        group (including RAM-cached dial bitmaps) is reused as-is rather than
        rebuilt. That keeps the resume cheap and preserves page state such as
        trip figures and the selected unit system.
        """
        self._display = display
        self._display.root_group = self.current_page.group

    def update(self, state):
        """Update the current page with fresh sensor data."""
        self.current_page.update(state)
        self._display.refresh()

    def on_long_press(self, state):
        """Dispatch long-press to current page.

        Returns True if the page handled it.
        Returns False if not — caller should trigger shutdown.
        """
        return self.current_page.on_long_press(state)
