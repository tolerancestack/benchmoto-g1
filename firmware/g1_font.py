"""BenchMoto G1 — antialiased text from pre-rendered glyph atlases.

Atlases come from assets/make_fonts.py (Barlow Semi Condensed Bold, SIL OFL):
fonts/barlow<N>.bmp (8-level coverage ramp, index 0 = background) and
fonts/barlow<N>.txt (metrics). adafruit_display_text's Label only takes 1-bit
glyphs, so this draws its own: each AALabel owns one small Bitmap, and a text
change blits glyphs from the atlas with bitmaptools (C speed). Index 0 is
transparent, and the colour ramp blends from black, which matches the black
page backgrounds.

AALabel is a displayio.Group, so it drops in where a bitmap_label.Label was
used: same text / color / anchor_point / anchored_position.
"""
import bitmaptools
import displayio

from gauge_renderer import _load_indexed_bmp_to_ram

LEVELS = (0, 40, 80, 120, 160, 200, 232, 255)
_cache = {}


class Font:
    def __init__(self, base):
        got = _load_indexed_bmp_to_ram(base + ".bmp")
        if got is None:
            raise OSError("no font atlas " + base + ".bmp")
        self.atlas = got[0]
        self.glyphs = {}
        with open(base + ".txt") as f:
            self.height, self.ascent = (int(v) for v in f.readline().split())
            for line in f:
                parts = line.split()
                if len(parts) == 5:
                    cp, ax, w, adv, lx = (int(v) for v in parts)
                    self.glyphs[cp] = (ax, w, adv, lx)
        self.max_advance = max(g[2] for g in self.glyphs.values())

    def glyph(self, ch):
        return self.glyphs.get(ord(ch)) or self.glyphs.get(ord("?"))

    def measure(self, text):
        return sum(self.glyph(ch)[2] for ch in text)


def load_font(size):
    """Load fonts/barlow<size> once and share it."""
    f = _cache.get(size)
    if f is None:
        f = Font("fonts/barlow{}".format(size))
        _cache[size] = f
    return f


def _ramp(palette, color):
    r, g, b = (color >> 16) & 0xFF, (color >> 8) & 0xFF, color & 0xFF
    for i, lv in enumerate(LEVELS):
        palette[i] = ((r * lv // 255) << 16) | ((g * lv // 255) << 8) | (b * lv // 255)


class AALabel(displayio.Group):
    def __init__(self, font, text="", color=0xFFFFFF, anchor_point=(0.0, 0.0),
                 anchored_position=(0, 0), max_chars=None):
        super().__init__()
        self._font = font
        cap = max_chars or max(len(text), 22)
        self._bmp = displayio.Bitmap(min(480, cap * font.max_advance), font.height,
                                     len(LEVELS))
        self._pal = displayio.Palette(len(LEVELS))
        self._color = color
        _ramp(self._pal, color)
        self._pal.make_transparent(0)
        self._tg = displayio.TileGrid(self._bmp, pixel_shader=self._pal)
        self.append(self._tg)
        self._anchor = anchor_point
        self._pos = anchored_position
        self._text = None
        self._w = 0
        self.text = text

    @property
    def text(self):
        return self._text

    @text.setter
    def text(self, value):
        value = str(value)
        if value == self._text:
            return
        self._text = value
        f = self._font
        if self._w:
            bitmaptools.fill_region(self._bmp, 0, 0, self._w, f.height, 0)
        pen = 2                     # margin so a negative first bearing fits
        limit = self._bmp.width
        for ch in value:
            ax, w, adv, lx = f.glyph(ch)
            x = pen + lx
            if w and 0 <= x and x + w <= limit:
                bitmaptools.blit(self._bmp, f.atlas, x, 0, x1=ax, y1=0,
                                 x2=ax + w, y2=f.height, skip_source_index=0)
            pen += adv
        self._w = min(pen, limit)
        self._place()

    def _place(self):
        ax, ay = self._anchor
        px, py = self._pos
        self._tg.x = int(px - ax * self._w)
        self._tg.y = int(py - ay * self._font.height)

    @property
    def color(self):
        return self._color

    @color.setter
    def color(self, value):
        if value != self._color:
            self._color = value
            _ramp(self._pal, value)
            self._pal.make_transparent(0)

    @property
    def anchored_position(self):
        return self._pos

    @anchored_position.setter
    def anchored_position(self, value):
        self._pos = value
        self._place()

    @property
    def anchor_point(self):
        return self._anchor

    @anchor_point.setter
    def anchor_point(self, value):
        self._anchor = value
        self._place()
