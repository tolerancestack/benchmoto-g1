"""BenchMoto G1 — Analog Gauge Renderer

Renders classic analog gauge dials using vectorio primitives:
  - Graduated tick marks (major + minor) around a circular arc
  - Numeric labels at major ticks
  - Sweep needle (filled polygon, pivot at center)
  - Central digital readout

Design choices:
  - All coordinates relative to a 480x480 canvas with center at (240, 240)
  - Tick marks drawn as thin vectorio.Polygon rectangles rotated to position
  - Needle is a vectorio.Polygon updated each frame (mutable .points)
  - Pre-computed sin/cos lookup for the tick angles (avoid per-frame trig)
  - Dial arc spans 240° by default (from 150° to 390°, i.e. 7-o'clock to 5-o'clock)
  - Black background, white ticks/needle, grey minor ticks

Usage:
    from gauge_renderer import DialFace, Needle

    dial = DialFace(max_value=200, major_step=20, minor_step=10, unit="km/h")
    needle = Needle()

    group = displayio.Group()
    dial.add_to_group(group)
    needle.add_to_group(group)

    # Each frame:
    needle.set_value(current_speed, dial)
    display.refresh()
"""

import math
import time
import displayio
import vectorio

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------
CX = 240              # Center X
CY = 240              # Center Y
DIAL_RADIUS = 210     # Outer edge of tick marks
DISPLAY_SIZE = 480

# DEFAULT arc geometry. These are only defaults -- each DialFace/DialScale
# carries its own arc so a custom dial BMP is not forced to match one fixed
# sweep. Measure real art with assets/find_ticks.py and pass the result in.
# Math convention: 0 deg = 3-o'clock, CCW positive. Gauge sweeps CLOCKWISE.
ARC_START_DEG = 210.0   # Zero end of the scale
ARC_SWEEP_DEG = 240.0   # Total arc span, degrees of clockwise travel

# Tick geometry
MAJOR_TICK_LEN = 20
MINOR_TICK_LEN = 12
MAJOR_TICK_WIDTH = 3
MINOR_TICK_WIDTH = 2

# Needle geometry
NEEDLE_LENGTH = 180    # From center to tip
NEEDLE_TAIL = 30       # Short tail behind center
NEEDLE_WIDTH = 6       # Width at the base (widest point)

# Label radius (center of text, inside the tick marks)
LABEL_RADIUS = DIAL_RADIUS - MAJOR_TICK_LEN - 18


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
def _value_to_angle(value, max_value, arc_start=None, arc_sweep=None):
    """Convert a gauge value [0, max_value] to an angle in radians.

    Returns the angle in standard math convention (0=right, CCW positive).
    The dial sweeps CLOCKWISE from arc_start, so the fraction is subtracted.
    arc_start/arc_sweep default to the module constants when not given.
    """
    if arc_start is None:
        arc_start = ARC_START_DEG
    if arc_sweep is None:
        arc_sweep = ARC_SWEEP_DEG
    fraction = value / max_value
    angle_deg = arc_start - (fraction * arc_sweep)
    return math.radians(angle_deg)


def _tick_polygon(angle_rad, inner_r, outer_r, half_width):
    """Create polygon points for a tick mark at a given angle.

    Returns list of (x, y) tuples relative to (0, 0) — caller sets
    the polygon's x/y to CX/CY.
    """
    cos_a = math.cos(angle_rad)
    sin_a = math.sin(angle_rad)

    # Perpendicular direction for width
    perp_x = -sin_a * half_width
    perp_y = cos_a * half_width

    # Inner and outer points along the radial direction
    ix = cos_a * inner_r
    iy = -sin_a * inner_r   # Negate Y because screen Y is inverted
    ox = cos_a * outer_r
    oy = -sin_a * outer_r

    # Perpendicular offset (screen coords)
    px = -sin_a * half_width
    py = -(cos_a * half_width)  # Also flip for screen

    # Four corners of the tick rectangle
    return [
        (int(ix + px), int(iy + py)),
        (int(ix - px), int(iy - py)),
        (int(ox - px), int(oy - py)),
        (int(ox + px), int(oy + py)),
    ]


def _needle_polygon(angle_rad, length, tail, half_width):
    """Compute needle polygon points for a given angle.

    Needle is a thin isoceles triangle: wide at the pivot, pointed at tip.
    A short tail extends behind the pivot for visual weight.
    Returns list of (x, y) tuples relative to (0, 0).
    """
    cos_a = math.cos(angle_rad)
    sin_a = math.sin(angle_rad)

    # Tip (far end)
    tip_x = int(cos_a * length)
    tip_y = int(-sin_a * length)

    # Tail (behind center)
    tail_x = int(-cos_a * tail)
    tail_y = int(sin_a * tail)

    # Base width (perpendicular to needle axis at the pivot)
    px = int(-sin_a * half_width)
    py = int(-(cos_a * half_width))

    return [
        (tip_x, tip_y),
        (px, py),
        (tail_x, tail_y),
        (-px, -py),
    ]


def _needle_polygon_lance(angle_rad, length, tail, half_width, tip_half=1.5):
    """Tapered needle: narrow flat tip, full width at the pivot, slightly
    narrower squared-off tail (counterweight). Six points, convex."""
    c = math.cos(angle_rad)
    s = math.sin(angle_rad)

    def pt(a, perp):
        # a: distance along the needle axis; perp: offset across it.
        return (int(c * a - s * perp), int(-s * a - c * perp))

    tail_half = half_width * 0.8
    return [pt(length, tip_half), pt(length, -tip_half),
            pt(0, -half_width), pt(-tail, -tail_half),
            pt(-tail, tail_half), pt(0, half_width)]


# ---------------------------------------------------------------------------
# Bitmap dial face support
# ---------------------------------------------------------------------------
class DialScale:
    """Scale + arc geometry for needle math when the dial face is a bitmap.

    When tick marks come from a BMP rather than vectorio, the needle still
    needs to know the value range AND the arc the art was drawn on. Bundling
    both here means a dial and its needle can never disagree.
    """

    def __init__(self, max_value, arc_start=None, arc_sweep=None):
        self.max_value = max_value
        self.arc_start = ARC_START_DEG if arc_start is None else arc_start
        self.arc_sweep = ARC_SWEEP_DEG if arc_sweep is None else arc_sweep


def _u32(b, o):
    return b[o] | (b[o + 1] << 8) | (b[o + 2] << 16) | (b[o + 3] << 24)


def _u16(b, o):
    return b[o] | (b[o + 1] << 8)


def _load_indexed_bmp_to_ram(path):
    """Load an 8-bit indexed BMP straight into a RAM Bitmap + Palette.

    Returns (bitmap, palette) or None if the file is not an 8-bit indexed BMP.

    Why bother: displayio.OnDiskBitmap streams pixel data from FLASH every
    time a region is recomposited. The needle dirties a rectangle every frame,
    so the dial gets re-read from flash continuously -- that is a real
    contributor to visible flicker. Holding the image in RAM removes those
    reads entirely.

    Uses only core modules (bitmaptools.readinto), so it needs no library
    bundle. bitmaptools.blit cannot do this because it rejects an
    OnDiskBitmap as a source.
    """
    try:
        import bitmaptools
    except ImportError:
        return None

    f = open(path, "rb")
    try:
        head = f.read(54)
        if len(head) < 54 or head[0] != 0x42 or head[1] != 0x4D:
            return None                      # not a BMP

        pixel_offset = _u32(head, 10)
        dib_size = _u32(head, 14)
        width = _u32(head, 18)
        height_raw = _u32(head, 22)
        bpp = _u16(head, 28)
        compression = _u32(head, 30)

        if bpp != 8 or compression != 0:
            return None                      # only uncompressed 8-bit indexed

        # Height is signed: positive means the rows are stored bottom-up.
        if height_raw & 0x80000000:
            height = (0x100000000 - height_raw)
            bottom_up = False
        else:
            height = height_raw
            bottom_up = True

        # Palette sits between the DIB header and the pixel data, BGRA order.
        f.seek(14 + dib_size)
        pal_bytes = pixel_offset - (14 + dib_size)
        n_colors = pal_bytes // 4
        if n_colors < 1 or n_colors > 256:
            return None
        raw_pal = f.read(n_colors * 4)

        palette = displayio.Palette(n_colors)
        for i in range(n_colors):
            b = raw_pal[i * 4]
            g = raw_pal[i * 4 + 1]
            r = raw_pal[i * 4 + 2]
            palette[i] = (r << 16) | (g << 8) | b

        bitmap = displayio.Bitmap(width, height, n_colors)
        f.seek(pixel_offset)
        # Each BMP row is padded to a multiple of 4 bytes. readinto wants that
        # padding expressed as element_size, so rows land correctly.
        row_bytes = (width + 3) & ~3
        bitmaptools.readinto(
            bitmap, f, bits_per_pixel=8,
            element_size=(4 if row_bytes != width else 1),
            reverse_rows=bottom_up)
        return bitmap, palette
    finally:
        f.close()


def load_dial_bitmap(path, to_ram=True):
    """Load a dial face BMP as a TileGrid, or return None if unavailable.

    Returns None (rather than raising) on a missing or unreadable file so
    callers can fall back to the vectorio-drawn dial. A dark screen with no
    explanation is the worst failure mode on this board, so the miss is
    printed rather than swallowed.

    to_ram: try to hold the image in RAM instead of streaming from flash on
    every recomposite. Only works for 8-bit indexed BMPs (see prep_dial.py
    --indexed). Silently falls back to streaming otherwise.
    """
    if to_ram:
        try:
            got = _load_indexed_bmp_to_ram(path)
            if got is not None:
                bitmap, palette = got
                print("[DIAL] {} -> RAM, {}x{}, {} colours".format(
                    path, bitmap.width, bitmap.height, len(palette)))
                return displayio.TileGrid(bitmap, pixel_shader=palette)
        except Exception as e:
            print("[DIAL] RAM load failed ({}) - trying flash".format(repr(e)))

    try:
        odb = displayio.OnDiskBitmap(path)
        print("[DIAL] {} streaming from flash".format(path))
        return displayio.TileGrid(odb, pixel_shader=odb.pixel_shader)
    except Exception as e:
        print("[DIAL] {} unavailable ({}) - using drawn dial".format(
            path, repr(e)))
        return None


# ---------------------------------------------------------------------------
# DialFace — static gauge background (tick marks + labels)
# ---------------------------------------------------------------------------
class DialFace:
    """Renders the static dial face: tick marks, numeric labels, unit text."""

    def __init__(self, max_value=200, major_step=20, minor_step=10,
                 unit="km/h", label_scale=2, arc_start=None, arc_sweep=None):
        self.max_value = max_value
        self.major_step = major_step
        self.minor_step = minor_step
        self.unit = unit
        self.label_scale = label_scale
        self.arc_start = ARC_START_DEG if arc_start is None else arc_start
        self.arc_sweep = ARC_SWEEP_DEG if arc_sweep is None else arc_sweep
        self._group = displayio.Group()
        self._build()

    def _build(self):
        """Build all tick marks and labels."""
        # Palettes
        white_palette = displayio.Palette(1)
        white_palette[0] = 0xFFFFFF
        grey_palette = displayio.Palette(1)
        grey_palette[0] = 0x888888

        # Minor ticks
        for value in range(0, self.max_value + 1, self.minor_step):
            if value % self.major_step == 0:
                continue  # Major ticks drawn separately
            angle = _value_to_angle(value, self.max_value,
                                    self.arc_start, self.arc_sweep)
            pts = _tick_polygon(
                angle, DIAL_RADIUS - MINOR_TICK_LEN, DIAL_RADIUS,
                MINOR_TICK_WIDTH // 2)
            poly = vectorio.Polygon(
                pixel_shader=grey_palette, points=pts, x=CX, y=CY)
            self._group.append(poly)

        # Major ticks
        for value in range(0, self.max_value + 1, self.major_step):
            angle = _value_to_angle(value, self.max_value,
                                    self.arc_start, self.arc_sweep)
            pts = _tick_polygon(
                angle, DIAL_RADIUS - MAJOR_TICK_LEN, DIAL_RADIUS,
                MAJOR_TICK_WIDTH // 2)
            poly = vectorio.Polygon(
                pixel_shader=white_palette, points=pts, x=CX, y=CY)
            self._group.append(poly)

        # Numeric labels at major ticks
        try:
            from adafruit_display_text.bitmap_label import Label
            import terminalio
            for value in range(0, self.max_value + 1, self.major_step):
                angle = _value_to_angle(value, self.max_value,
                                    self.arc_start, self.arc_sweep)
                lx = CX + int(math.cos(angle) * LABEL_RADIUS)
                ly = CY - int(math.sin(angle) * LABEL_RADIUS)
                lbl = Label(
                    terminalio.FONT, text=str(value), color=0xFFFFFF,
                    scale=self.label_scale,
                    anchor_point=(0.5, 0.5), anchored_position=(lx, ly))
                self._group.append(lbl)

            # Unit label just below the digital readout
            unit_lbl = Label(
                terminalio.FONT, text=self.unit, color=0x888888,
                scale=self.label_scale,
                anchor_point=(0.5, 0.5), anchored_position=(CX, CY - 30))
            self._group.append(unit_lbl)
        except ImportError:
            pass  # No adafruit_display_text — ticks only

    @property
    def group(self):
        return self._group

    def add_to_group(self, parent_group):
        """Append dial face to a parent displayio.Group."""
        parent_group.append(self._group)


# ---------------------------------------------------------------------------
# Needle — animated sweep needle
# ---------------------------------------------------------------------------
class Needle:
    """Animated gauge needle using a vectorio.Polygon with mutable points."""

    def __init__(self, color=0xFF0000, length=NEEDLE_LENGTH,
                 tail=NEEDLE_TAIL, width=NEEDLE_WIDTH, style="kite",
                 cap_radius=8, cap_color=0xFFFFFF, cap_inner=None):
        """style: "kite" (original thin triangle) or "lance" (tapered, with a
        squared tail). cap_inner: optional (radius, color) dot on the hub."""
        self._length = length
        self._tail = tail
        self._half_width = width // 2
        self._poly_fn = (_needle_polygon_lance if style == "lance"
                         else _needle_polygon)
        self._current_angle = _value_to_angle(0, 1)  # Start at 0
        self._target_angle = self._current_angle
        self._smoothing = 0.25  # Exponential smoothing factor (0-1, lower = smoother)
        self._last_t = None

        palette = displayio.Palette(1)
        palette[0] = color

        pts = self._poly_fn(
            self._current_angle, self._length, self._tail, self._half_width)
        self._polygon = vectorio.Polygon(
            pixel_shader=palette, points=pts, x=CX, y=CY)
        self._last_pts = pts

        # Center cap (small circle over the pivot)
        cap_palette = displayio.Palette(1)
        cap_palette[0] = cap_color
        self._cap = vectorio.Circle(
            pixel_shader=cap_palette, radius=cap_radius, x=CX, y=CY)

        self._group = displayio.Group()
        self._group.append(self._polygon)
        self._group.append(self._cap)
        if cap_inner:
            inner_palette = displayio.Palette(1)
            inner_palette[0] = cap_inner[1]
            self._group.append(vectorio.Circle(
                pixel_shader=inner_palette, radius=cap_inner[0], x=CX, y=CY))

    def set_value(self, value, dial, animate=True):
        """Set the needle to point at `value` on the given DialFace.

        If animate=True, moves smoothly toward target. Call each frame.
        If animate=False, snaps immediately.
        """
        self._target_angle = _value_to_angle(
            min(value, dial.max_value), dial.max_value,
            getattr(dial, "arc_start", None), getattr(dial, "arc_sweep", None))

        if animate:
            # Exponential smoothing, time-based so the needle responds the
            # same at any update rate. _smoothing is the fraction of the gap
            # closed per 0.2 s (the original 5 Hz tuning).
            now = time.monotonic()
            dt = min(1.0, now - self._last_t) if self._last_t else 0.2
            self._last_t = now
            alpha = 1.0 - (1.0 - self._smoothing) ** (dt / 0.2)
            diff = self._target_angle - self._current_angle
            self._current_angle += diff * alpha
        else:
            self._current_angle = self._target_angle

        self._apply_points()

    def set_raw_angle(self, angle_rad):
        """Set needle to an arbitrary angle (for compass use)."""
        self._current_angle = angle_rad
        self._target_angle = angle_rad
        self._apply_points()

    @property
    def group(self):
        return self._group

    def _apply_points(self):
        # Assigning .points marks the polygon dirty even if nothing moved, so
        # at rest the needle was redrawn every frame -- visible as flicker on
        # CircuitPython 11 (single framebuffer, drawn while it is scanned).
        # Only assign when the integer pixel geometry actually changes.
        pts = self._poly_fn(
            self._current_angle, self._length, self._tail, self._half_width)
        if pts != self._last_pts:
            self._polygon.points = pts
            self._last_pts = pts

    def add_to_group(self, parent_group):
        """Append needle + cap to a parent displayio.Group."""
        parent_group.append(self._group)


# ---------------------------------------------------------------------------
# DigitalReadout — large numeric value in the center
# ---------------------------------------------------------------------------
class DigitalReadout:
    """Large centered numeric readout (e.g. '72' for speed)."""

    def __init__(self, unit="", y_offset=-70, scale=4, color=0xFFFFFF):
        self._text = "---"
        self._unit = unit
        self._label = None
        self._group = displayio.Group()
        try:
            from adafruit_display_text.bitmap_label import Label
            import terminalio
            self._label = Label(
                terminalio.FONT, text=self._text, color=color,
                scale=scale,
                anchor_point=(0.5, 0.5),
                anchored_position=(CX, CY + y_offset))
            self._group.append(self._label)
        except ImportError:
            pass

    def set_value(self, value, fmt="{:.0f}"):
        """Update the displayed value. Only redraws if text changed."""
        if self._label is None:
            return
        new_text = fmt.format(value) if value is not None else "---"
        if self._label.text != new_text:
            self._label.text = new_text

    @property
    def group(self):
        return self._group

    def add_to_group(self, parent_group):
        parent_group.append(self._group)


# ---------------------------------------------------------------------------
# SpriteReadout — digits from a pre-rendered sprite sheet
# ---------------------------------------------------------------------------
class SpriteReadout:
    """Numeric readout drawn from fonts/speed_digits.bmp (assets/make_speed_font.py).

    The sheet holds 11 equal cells: "0".."9" then blank. Each digit is a
    one-cell TileGrid, so changing a digit is a tile-index change: no glyph
    rendering on the device, and only changed cells redraw. Palette index 0
    is transparent. An optional unit sprite sits below the digits.
    """

    def __init__(self, sheet_path, center_y, digits=3, unit_path=None,
                 unit_gap=4):
        got = _load_indexed_bmp_to_ram(sheet_path)
        if got is None:
            raise OSError("no sprite sheet " + sheet_path)
        bmp, pal = got
        pal.make_transparent(0)
        self._cw = bmp.width // 11
        self._ch = bmp.height
        self._group = displayio.Group()
        self._cells = []
        for _ in range(digits):
            tg = displayio.TileGrid(bmp, pixel_shader=pal, width=1, height=1,
                                    tile_width=self._cw, tile_height=self._ch,
                                    default_tile=10, y=center_y - self._ch // 2)
            self._cells.append(tg)
            self._group.append(tg)
        self._text = None
        if unit_path:
            got = _load_indexed_bmp_to_ram(unit_path)
            if got is not None:
                ubmp, upal = got
                upal.make_transparent(0)
                self._group.append(displayio.TileGrid(
                    ubmp, pixel_shader=upal, x=CX - ubmp.width // 2,
                    y=center_y + self._ch // 2 + unit_gap))
        self.set_value(0)

    def set_value(self, value, fmt="{:.0f}"):
        """Show value centred on CX. Only touches cells that change."""
        text = fmt.format(value) if value is not None else ""
        text = text[-len(self._cells):]
        if text == self._text:
            return
        self._text = text
        x0 = CX - len(text) * self._cw // 2
        for i, tg in enumerate(self._cells):
            if i < len(text) and text[i].isdigit():
                d = int(text[i])
                if tg[0] != d:
                    tg[0] = d
                x = x0 + i * self._cw
                if tg.x != x:
                    tg.x = x
            elif tg[0] != 10:
                tg[0] = 10

    @property
    def group(self):
        return self._group

    def add_to_group(self, parent_group):
        parent_group.append(self._group)
