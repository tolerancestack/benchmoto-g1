"""
BenchMoto G1 - NHD-2.1-480480AF-ASXP display bring-up
ST7701S driver IC, 4-line SPI init (RGB + 8b_SPI mode, IM0=1/IM1=0/IM2=0)
SPI init pins routed through PI4IOE5V6408 IO expander (I2C 0x43), NOT native MCU GPIO.

Confidence tags:
  - PI4IOE5V6408 register map: [VERIFIED - community driver cross-reference
    (ESPHome + Espressif esp_io_expander component)]. IO_DIR=0x03 (1=output),
    OUT_SET=0x05, OUT_HIGH_IMPEDANCE=0x07 (1=Hi-Z), PULL_ENABLE=0x0B,
    PULL_SELECT=0x0D (1=pull-up), IN_STATE=0x0F.
  - ST7701S init sequence: [VERIFIED - web search, Newhaven Display's own
    Arduino example code for this exact panel PN]. Newhaven's example uses
    3-wire/9-bit framing (D/C bit embedded); this module re-frames the same
    command/data payload bytes as 4-wire/8-bit (separate DCX pin), matching
    this board's IM strapping (IM0=1, IM1=0, IM2=0 -> RGB + 8b_SPI, rising edge).
  - RGB timing values: [VERIFIED - datasheet in context], NHD-2.1-480480AF-ASXP
    datasheet p.9 "Recommended Timing Values" table.
"""

import time
import busio
import microcontroller

# ---- PI4IOE5V6408 register map ----
_REG_IO_DIR = 0x03
_REG_OUT_SET = 0x05
_REG_OUT_HIZ = 0x07
_REG_PULL_ENABLE = 0x0B
_REG_PULL_SELECT = 0x0D
_REG_IN_STATE = 0x0F

IOEXP_ADDR = 0x43

# ---- IO expander bit assignments (per project-context.md) ----
BIT_DCX = 0  # P0
BIT_CS = 1   # P1
BIT_RST = 2  # P2
BIT_CLK = 3  # P3
BIT_MOSI = 4  # P4
BIT_USB_DETECT = 5   # P5 (input)
BIT_CHRG_STATUS = 6  # P6 (input, needs pull-up)
BIT_GPS_RESET = 7    # P7


# Panel-side 180-degree flip, sent after NHD_ASXP_INIT_SEQUENCE.
# Used together with display.rotation = 180 so the two cancel and the picture
# stays upright. Why: on CircuitPython 11 the LVGL display core draws
# rotation-0 updates layer by layer straight into the live framebuffer (a
# moving needle briefly loses pieces); at rotation 180 it renders each area
# into a stripe buffer and copies the finished result (CircuitPython #12094).
# [VERIFIED -- Espressif esp_lcd_st7701 driver, panel_st7701_mirror():
#  mirror X = Command2 BK0, SDIR (0xC7) SS bit 2; mirror Y = MADCTL (0x36)
#  ML bit 4. Both together = 180 degrees.]
PANEL_FLIP_180_SEQUENCE = [
    (0xFF, bytes([0x77, 0x01, 0x00, 0x00, 0x10]), 0),   # Command2 BK0
    (0xC7, bytes([0x04]), 0),                            # SDIR: SS = 1
    (0xFF, bytes([0x77, 0x01, 0x00, 0x00, 0x00]), 0),   # back to Command1
    (0x36, bytes([0x10]), 0),                            # MADCTL: ML = 1
]


class IOExpanderSPI:
    """Bit-bang 4-wire SPI (separate DCX pin) to the ST7701S via the
    PI4IOE5V6408 I2C IO expander. CS/CLK active per ST7701S datasheet:
    CS active low, data latched on rising edge of SCL."""

    def __init__(self, i2c, address=IOEXP_ADDR):
        self.i2c = i2c
        self.address = address
        self.gpio_out = 0
        self._locked = False

    def _lock(self):
        # Idempotent: safe to call even if already locked by this instance.
        if not self._locked:
            while not self.i2c.try_lock():
                pass
            self._locked = True

    def _unlock(self):
        if self._locked:
            self.i2c.unlock()
            self._locked = False

    def _write_reg_locked(self, reg, value):
        """Write a register. Caller must hold the I2C lock (see _lock()).
        No per-call lock/unlock -- that was the original bottleneck, turning
        a bit-bang sequence of a few thousand bit-toggles into a few thousand
        full I2C bus arbitration cycles (lock/write/unlock each), which made
        the whole init sequence take tens of seconds and look like a hang."""
        self.i2c.writeto(self.address, bytes([reg, value & 0xFF]))

    def _write_reg(self, reg, value):
        """Standalone register write with its own lock/unlock. Use only for
        one-off writes outside of a batched transaction."""
        self._lock()
        try:
            self._write_reg_locked(reg, value)
        finally:
            self._unlock()

    def _read_reg(self, reg):
        self._lock()
        try:
            buf = bytearray(1)
            self.i2c.writeto_then_readfrom(self.address, bytes([reg]), buf)
            return buf[0]
        finally:
            self._unlock()

    def begin(self):
        """Configure directions, drive strength, and pull-ups. Leaves
        display in reset (RST low) and SPI bus idle (CS high)."""
        self._lock()
        try:
            # Outputs: DCX, CS, RST, CLK, MOSI, GPS_RESET. Inputs: USB_DETECT, CHRG_STATUS.
            io_dir = (
                (1 << BIT_DCX) | (1 << BIT_CS) | (1 << BIT_RST) |
                (1 << BIT_CLK) | (1 << BIT_MOSI) | (1 << BIT_GPS_RESET)
            )
            self._write_reg_locked(_REG_IO_DIR, io_dir)
            # Enable normal (non-Hi-Z) drive on all pins.
            self._write_reg_locked(_REG_OUT_HIZ, 0x00)
            # Pull-up on CHRG_STATUS (open-drain STAT from MCP73831).
            self._write_reg_locked(_REG_PULL_SELECT, (1 << BIT_CHRG_STATUS))
            self._write_reg_locked(_REG_PULL_ENABLE, (1 << BIT_CHRG_STATUS))

            # Idle state: CS high (deselected), CLK low, MOSI low, DCX low,
            # RST low (display held in reset until explicit release),
            # GPS_RESET high (not resetting GPS).
            self.gpio_out = (1 << BIT_CS) | (1 << BIT_GPS_RESET)
            self._write_reg_locked(_REG_OUT_SET, self.gpio_out)
        finally:
            self._unlock()

    def _set_bit_locked(self, bit, level):
        if level:
            self.gpio_out |= (1 << bit)
        else:
            self.gpio_out &= ~(1 << bit)
        self._write_reg_locked(_REG_OUT_SET, self.gpio_out)

    def reset_display(self):
        """Hardware reset pulse via RESETX, per ST7701S timing (>=1ms low,
        then wait for internal init before sending commands)."""
        self._lock()
        try:
            self._set_bit_locked(BIT_RST, 0)
        finally:
            self._unlock()
        time.sleep(0.01)     # 10ms low (Newhaven example uses 5ms; 10ms is safely within spec)
        self._lock()
        try:
            self._set_bit_locked(BIT_RST, 1)
        finally:
            self._unlock()
        time.sleep(0.12)     # 120ms display internal startup

    def _clock_byte_locked(self, value):
        """Clock out one byte, MSB first. Data set while CLK low, latched
        on CLK rising edge (per datasheet pin 35 note). Caller must hold
        the I2C lock."""
        for i in range(8):
            bit = 1 if (value & 0x80) else 0
            value = (value << 1) & 0xFF
            self.gpio_out &= ~((1 << BIT_MOSI) | (1 << BIT_CLK))
            if bit:
                self.gpio_out |= (1 << BIT_MOSI)
            self._write_reg_locked(_REG_OUT_SET, self.gpio_out)  # CLK low, data set
            self.gpio_out |= (1 << BIT_CLK)
            self._write_reg_locked(_REG_OUT_SET, self.gpio_out)  # CLK high, latch

    def write_command(self, cmd, data=b""):
        """Send one ST7701S command byte (DCX=0) followed by zero or more
        data bytes (DCX=1), framed within a single CS-low transaction.
        Locks the I2C bus once for the whole transaction instead of once
        per bit (the original version's bottleneck: ~16 I2C transactions
        per byte x up to 16 bytes per command x ~40 commands = tens of
        thousands of I2C lock/write/unlock cycles, taking tens of seconds)."""
        self._lock()
        try:
            # Assert CS, DCX=0 (command)
            self.gpio_out &= ~((1 << BIT_CS) | (1 << BIT_DCX))
            self._write_reg_locked(_REG_OUT_SET, self.gpio_out)
            self._clock_byte_locked(cmd)

            if data:
                # Switch to data mode (DCX=1) without deasserting CS
                self.gpio_out |= (1 << BIT_DCX)
                self._write_reg_locked(_REG_OUT_SET, self.gpio_out)
                for b in data:
                    self._clock_byte_locked(b)

            # Deassert CS
            self.gpio_out |= (1 << BIT_CS)
            self._write_reg_locked(_REG_OUT_SET, self.gpio_out)
        finally:
            self._unlock()


# ----------------------------------------------------------------------
# ST7701S init sequence for NHD-2.1-480480AF-ASXP.
# [VERIFIED - web search, Newhaven Display's official Arduino example code
# at support.newhavendisplay.com, article 30069060235927]. Payload bytes
# transcribed verbatim from their display_Init(); framing converted from
# their 3-wire/9-bit protocol to this board's 4-wire/8-bit protocol -- the
# command/data byte values are unchanged, only the D/C signaling differs.
#
# Format: list of (command, data_bytes, post_delay_seconds)
# ----------------------------------------------------------------------
NHD_ASXP_INIT_SEQUENCE = [
    (0xFF, bytes([0x77, 0x01, 0x00, 0x00, 0x13]), 0),
    (0xEF, bytes([0x08]), 0),
    (0x3A, bytes([0x6F]), 0),
    (0xFF, bytes([0x77, 0x01, 0x00, 0x00, 0x10]), 0),
    (0xC0, bytes([0x3B, 0x00]), 0),
    (0xC1, bytes([0x09, 0x05]), 0),
    (0xC2, bytes([0x07, 0x02]), 0),
    (0xC6, bytes([0x21]), 0),
    (0xCC, bytes([0x30]), 0),
    (0xB0, bytes([0xC0, 0x54, 0x5C, 0x0D, 0x51, 0x06, 0x09, 0x08,
                  0x07, 0x24, 0x03, 0x11, 0x0F, 0xAC, 0xB5, 0x7F]), 0),
    (0xB1, bytes([0xC0, 0x54, 0x5C, 0x0E, 0x11, 0x07, 0x0A, 0x09,
                  0x08, 0x24, 0x04, 0x51, 0x10, 0xAD, 0x75, 0x7F]), 0),
    (0xFF, bytes([0x77, 0x01, 0x00, 0x00, 0x11]), 0),
    (0xB0, bytes([0x7D]), 0),
    (0xB1, bytes([0x33]), 0),
    (0xB2, bytes([0x87]), 0),
    (0xB3, bytes([0x80]), 0),
    (0xB5, bytes([0x45]), 0),
    (0xB7, bytes([0x87]), 0),
    (0xB8, bytes([0x33]), 0),
    (0xB9, bytes([0x10]), 0),
    (0xBB, bytes([0x03]), 0),
    (0xC0, bytes([0x03]), 0),
    (0xC1, bytes([0x78]), 0),
    (0xC2, bytes([0x78]), 0),
    (0xD0, bytes([0x88]), 0),
    (0xFF, bytes([0x77, 0x01, 0x00, 0x00, 0x11]), 0),
    (0xE0, bytes([0x00, 0x18, 0x00, 0x00, 0x00, 0x20]), 0),
    (0xE1, bytes([0x05, 0xA0, 0x00, 0xA0, 0x04, 0x0A, 0x00, 0xA0,
                  0x00, 0x44, 0x44]), 0),
    (0xE2, bytes([0x11, 0x11, 0x44, 0x44, 0xEA, 0xA0, 0x00, 0x00,
                  0xE9, 0xA0, 0x00, 0x00]), 0),
    (0xE3, bytes([0x00, 0x00, 0x11, 0x11]), 0),
    (0xE4, bytes([0x44, 0x44]), 0),
    (0xE5, bytes([0x06, 0xE5, 0xD8, 0xA0, 0x08, 0xE7, 0xD8, 0xA0,
                  0x0A, 0xE9, 0xD8, 0xA0, 0x0C, 0xEB, 0xD8, 0xA0]), 0),
    (0xE6, bytes([0x00, 0x00, 0x11, 0x11]), 0),
    (0xE7, bytes([0x44, 0x44]), 0),
    (0xE8, bytes([0x05, 0xE4, 0xD8, 0xA0, 0x07, 0xE6, 0xD8, 0xA0,
                  0x09, 0xE8, 0xD8, 0xA0, 0x0B, 0xEA, 0xD8, 0xA0]), 0),
    (0xEB, bytes([0x02, 0x00, 0xE4, 0xE4, 0x88, 0x00, 0x10]), 0),
    (0xEC, bytes([0x3D, 0x02, 0x00]), 0),
    (0xED, bytes([0x20, 0x76, 0x54, 0x98, 0xBA, 0xFF, 0xFF, 0xFF,
                  0xFF, 0xFF, 0xFF, 0xAB, 0x89, 0x45, 0x67, 0x02]), 0),
    (0xEF, bytes([0x08, 0x08, 0x08, 0x45, 0x3F, 0x54]), 0),
    (0xFF, bytes([0x77, 0x01, 0x00, 0x00, 0x13]), 0),
    (0xE8, bytes([0x00, 0x0E]), 0),
    (0x11, bytes(), 0.12),          # sleep out, 120ms
    (0xE8, bytes([0x00, 0x0C]), 0.01),   # 10ms
    (0xE8, bytes([0x00, 0x00]), 0),
    (0xE6, bytes([0x16, 0x7C]), 0),
    (0xFF, bytes([0x77, 0x01, 0x00, 0x00, 0x00]), 0),
    (0x29, bytes(), 0.12),          # display on, 120ms
    (0x36, bytes([0x00]), 0),
]


def init_display(i2c):
    """Run the full display bring-up: configure IO expander, hardware
    reset, and send the ST7701S init sequence. Returns the IOExpanderSPI
    instance (not strictly needed afterward, but useful for debugging)."""
    spi = IOExpanderSPI(i2c)
    spi.begin()
    spi.reset_display()
    for cmd, data, delay_s in NHD_ASXP_INIT_SEQUENCE:
        spi.write_command(cmd, data)
        if delay_s:
            time.sleep(delay_s)
    return spi


# ----------------------------------------------------------------------
# RGB-666 dot-clock pin mapping, per gpio_mapping.csv.
# [VERIFIED - datasheet in context for timing values, gpio_mapping.csv for
# pin routing]. NOTE: this board's GPIO routing differs from the stock
# Adafruit Qualia board.TFT_PINS -- do not use board.TFT_PINS here.
# ----------------------------------------------------------------------
def get_tft_pins():
    """RGB pin tuples for DotClockFramebuffer, in LSB-FIRST order.

    BIT ORDER IS LSB-FIRST. [VERIFIED on hardware 2026-08-15 via a 64-step
    gray gradient + patch ramp, firmware/code_grayramp.py]

    This was MSB-first until 2026-08-15 and that was WRONG. The consequence
    was subtle and worth understanding, because it hid for the entire proto
    campaign:
      - Full-saturation fills (pure R/G/B/W/K) set either every bit in a
        channel or none, so they are completely INVARIANT to bit order and
        looked perfect.
      - Pure white text on black is likewise invariant.
      - Those were the only display tests ever run, so nothing caught it.
      - Mid-tones are NOT invariant. Reversed, a single high bit such as 128
        lands on the panel's lowest-weight pin, so 128 rendered DARKER than
        32 -- a non-monotonic ramp. And because green has 6 bits while red and
        blue have 5, reversal scrambled the channels by different amounts,
        producing a level-dependent colour cast that read as purple on dark
        grays and green on others.
      - It only surfaced when the first real mid-tone content (a photographic
        dial face) was displayed.

    Physical routing per gpio_mapping.csv:
      R0=IO13 R1=IO14 R2=IO21 R3=IO47 R4=IO48 R5=IO45
      G0=IO3  G1=IO46 G2=IO9  G3=IO10 G4=IO11 G5=IO12
      B0=IO4  B1=IO5  B2=IO6  B3=IO7  B4=IO15 B5=IO16

    NOTE: this board's routing differs from the stock Adafruit Qualia
    board.TFT_PINS -- do not use board.TFT_PINS here.
    """
    p = microcontroller.pin
    return {
        "de": p.GPIO2,
        "vsync": p.GPIO42,
        "hsync": p.GPIO41,
        "dclk": p.GPIO1,
        # LSB first: R0..R5, G0..G5, B0..B5
        "red": (p.GPIO13, p.GPIO14, p.GPIO21, p.GPIO47, p.GPIO48, p.GPIO45),
        "green": (p.GPIO3, p.GPIO46, p.GPIO9, p.GPIO10, p.GPIO11, p.GPIO12),
        "blue": (p.GPIO4, p.GPIO5, p.GPIO6, p.GPIO7, p.GPIO15, p.GPIO16),
    }


def get_tft_pins_565():
    """Same as get_tft_pins() but 5/6/5, for builds that reject 6/6/6.

    Drops R0 (IO13) and B0 (IO4). Those two GPIOs should then be driven LOW,
    because the ST7701S has ~36k internal pull-ups on its RGB inputs and a
    floating LSB otherwise idles high, lifting red and blue by one count.
    See ground_unused_rgb_lsbs().
    """
    p = microcontroller.pin
    return {
        "de": p.GPIO2,
        "vsync": p.GPIO42,
        "hsync": p.GPIO41,
        "dclk": p.GPIO1,
        # LSB first, R0 and B0 omitted
        "red": (p.GPIO14, p.GPIO21, p.GPIO47, p.GPIO48, p.GPIO45),
        "green": (p.GPIO3, p.GPIO46, p.GPIO9, p.GPIO10, p.GPIO11, p.GPIO12),
        "blue": (p.GPIO5, p.GPIO6, p.GPIO7, p.GPIO15, p.GPIO16),
    }


# Holds the R0/B0 pin objects for the life of the program. If these are
# garbage collected the pins release and float high again.
_lsb_pins = []


def ground_unused_rgb_lsbs():
    """Drive R0 (IO13) and B0 (IO4) low when running a 5/6/5 framebuffer.

    With these grounded and greys kept on multiples of 8, red/blue/green
    reconstruct to equal values and greys are neutral. Left floating they sit
    high and add a constant +1 to red and blue.
    """
    import digitalio
    if _lsb_pins:
        return _lsb_pins
    for pin, name in ((microcontroller.pin.GPIO13, "R0/IO13"),
                      (microcontroller.pin.GPIO4, "B0/IO4")):
        try:
            d = digitalio.DigitalInOut(pin)
            d.direction = digitalio.Direction.OUTPUT
            d.value = False
            _lsb_pins.append(d)
        except Exception as e:
            print("[DISP] could not ground {}: {}".format(name, repr(e)))
    return _lsb_pins


def get_tft_timings():
    # [VERIFIED - datasheet in context], NHD-2.1-480480AF-ASXP p.9
    # "Recommended Timing Values": HFP=40 HBP=60 HSpulse=20 VFP=10 VBP=10
    # VSpulse=6 PCLK=18MHz (datasheet recommendation).
    #
    # BenchMoto G1 2026-09-01: PCLK LOWERED to 9 MHz (half the datasheet value)
    # to mitigate the RGB-LCD GDMA-starvation "display shift". Halving the pixel
    # clock halves the instantaneous scanout demand (9 Mpix/s x 2 B = 18 MB/s vs
    # 36 MB/s at 18 MHz), which ~doubles how long the LCD FIFO can coast before an
    # underrun -- so CPU/GC bus contention that used to tear the frame now usually
    # fits inside the margin. Bench result on stock CircuitPython 10.2.1: twitch
    # went from near-constant to occasional, GPS still holds lock with display on.
    # Paired change: automatic GC re-enabled + manual gc.collect() bursts removed
    # in code_gauge.py (the forced collects were themselves starvation windows).
    # Do NOT go below 9 MHz: visible defects (row-driver charge loss) appear.
    # The old "do not lower PCLK for GPS" note was pre-dark-soak (display then
    # jammed ACQUISITION); we now acquire display-off and only HOLD with display
    # on, which needs far less RF margin. See
    # firmware/_working_9mhz_stock_20260901/README.md for the full rationale.
    return {
        "frequency": 18_000_000,   # 2026-12-24: back to 18 MHz on CP 11.0.1 (bounce buffers);
                                  # 9 MHz was the CP 10.2.1 shift workaround
        "width": 480,
        "height": 480,
        "hsync_pulse_width": 20,
        "hsync_back_porch": 60,
        "hsync_front_porch": 40,
        "vsync_pulse_width": 6,
        "vsync_back_porch": 10,
        "vsync_front_porch": 10,
        "hsync_idle_low": False,
        "vsync_idle_low": False,
        "de_idle_high": False,
        "pclk_active_high": True,
        "pclk_idle_high": False,
    }


# ----------------------------------------------------------------------
# Backlight control (TPS61169 CTRL pin on GPIO43 / BACKLIGHT_CTRL net).
#
# Schematic confirmed 2026-07-13 via EasyEDA: BACKLIGHT_CTRL net connects
# the TPS61169 CTRL pin to ESP32-S3 pad 36 (IO43) ONLY -- no pull resistor,
# no series R, no other loads. So brightness is 100% under firmware control.
#
# TWO things must be right or the LED sits at full brightness regardless of
# the value you write:
#
#   1. FREQUENCY. [VERIFIED - web search, TI E2E forums 1343257 / 1321175]
#      The TPS61169 CTRL pin only recognizes PWM in the ~5 kHz-100 kHz range.
#      Below ~5 kHz the chip ignores the signal and its documented failure
#      mode is to keep the boost output enabled (stays full-on). CircuitPython's
#      pwmio.PWMOut DEFAULTS TO 500 Hz -- far too low. We force 25 kHz here:
#      comfortably inside the valid window, above the audible band, and slow
#      enough that the LEDC timer resolution stays high.
#
#   2. PIN OWNERSHIP. IO43 is the ESP32-S3 default U0TXD (UART0 TX), which
#      idles HIGH and is driven by the ROM bootloader / early boot. A high on
#      CTRL = chip enabled. pwmio.PWMOut() re-routes the pin through the GPIO
#      matrix to the LEDC peripheral, which should override the UART function.
#      If duty=0 does NOT take the LED dark (see backlight_sweep_test), the
#      pin is still being held by something else -- investigate UART console
#      binding before anything else.
#
# Average LED current tracks duty cycle (internal chopper reference ~ D * 0.2V
# across the sense resistor), so perceived brightness is ~linear-ish in duty.
# ----------------------------------------------------------------------

import pwmio

BACKLIGHT_PWM_FREQ = 25_000  # Hz. Inside TPS61169's 5k-100k valid CTRL window.

# Lowest duty cycle that produces a STEADY backlight.
#
# [MEASURED on hardware 2026-08-14] Below roughly 20% duty the backlight
# visibly flickers. Root cause is in the driver topology, not this board:
#
#   [VERIFIED - TI TPS61169 datasheet Rev. B, Description] The CTRL duty cycle
#   sets the feedback REFERENCE VOLTAGE (204 mV at 100%), and the part does not
#   burst the LED current. With R21 = 2.1 ohm that is ~97 mA full scale, so 10%
#   duty asks for ~10 mA. To deliver single-digit mA a 1.2 MHz boost must skip
#   switching pulses, and the resulting low-frequency ripple in the LED current
#   is what the eye sees as flicker. The error amp is also resolving only a few
#   mV against switching noise down there.
#
# Raising the CTRL frequency does NOT help: 25 kHz, 50 kHz and 100 kHz were
# compared back-to-back on hardware and were visually indistinguishable at low
# duty. (The idea was that a faster signal would give the internal reference
# filter a smoother input. Observation says otherwise -- so the limit is the
# pulse-skipping, not the filtering.)
#
# Therefore the fix is a firmware floor, which is standard practice for
# PWM-referenced LED boost drivers. Tune if 20% is too bright for night use;
# lower values trade steadiness for range.
BACKLIGHT_MIN_DUTY = 0.20


class Backlight:
    """PWM brightness control for the TPS61169 backlight boost via CTRL.

    NOTE (2026-07-18): backlight CTRL is on GPIO44, NOT GPIO43. This was
    confirmed on hardware — driving IO43 has no effect on the backlight,
    while driving IO44 low turns it off. The earlier IO43 assignment (and
    the gpio_mapping.csv label) had IO43/IO44 swapped, a consequence of the
    TXD0/RXD0 silk-vs-ESP32 confusion. The backlight only ever appeared "on"
    because IO44 (U0RXD) idles high at boot; PWM dimming on IO43 was a no-op.
    GPIO43 is the second user button (USR BTN1).
    """

    def __init__(self, frequency=BACKLIGHT_PWM_FREQ,
                 min_duty=BACKLIGHT_MIN_DUTY):
        self._min_duty = min_duty
        self._pwm = pwmio.PWMOut(
            microcontroller.pin.GPIO44,
            frequency=frequency,
            duty_cycle=0,
        )

    @property
    def raw_duty(self):
        """Actual PWM duty cycle, 0.0 .. 1.0, with no floor mapping applied.

        Use this (and set_raw_duty) for hardware characterization, where you
        want the literal duty. Normal application code should use .brightness.
        """
        return self._pwm.duty_cycle / 65535

    def set_raw_duty(self, duty):
        """Set the literal PWM duty, bypassing the flicker floor.

        Only for bench characterization -- values below BACKLIGHT_MIN_DUTY will
        visibly flicker.
        """
        if duty < 0.0:
            duty = 0.0
        elif duty > 1.0:
            duty = 1.0
        self._pwm.duty_cycle = int(duty * 65535)

    @property
    def brightness(self):
        """Requested brightness 0.0 .. 1.0 (inverse of the .brightness setter)."""
        duty = self._pwm.duty_cycle / 65535
        if duty <= 0.0:
            return 0.0
        span = 1.0 - self._min_duty
        if span <= 0.0:
            return 1.0
        return (duty - self._min_duty) / span

    @brightness.setter
    def brightness(self, value):
        """Set brightness 0.0 (fully off) .. 1.0 (full).

        Anything above 0 is mapped into [min_duty, 1.0] so the backlight never
        lands in the flickery low-duty region. Exactly 0.0 is a true hard off,
        so the display can still be blanked completely.
        """
        if value < 0.0:
            value = 0.0
        elif value > 1.0:
            value = 1.0

        if value == 0.0:
            self._pwm.duty_cycle = 0
            return

        duty = self._min_duty + value * (1.0 - self._min_duty)
        self._pwm.duty_cycle = int(duty * 65535)

    def off(self):
        self._pwm.duty_cycle = 0

    def full(self):
        self._pwm.duty_cycle = 65535

    def fade_to(self, target, duration_s=0.08, steps=8):
        """Ramp brightness from the current level to ``target`` over
        ``duration_s``, blocking. Used to mask the page-switch recomposite
        twitch: fade down, do the heavy full-screen refresh while dark, fade
        back up. Intermediate steps go through the .brightness mapping so they
        stay above the flicker floor; only a target of exactly 0.0 hits true
        off. Synchronous by design -- the caller needs the backlight to have
        actually reached ``target`` before the next step.
        """
        if steps < 1:
            steps = 1
        start = self.brightness
        dwell = duration_s / steps
        for i in range(1, steps + 1):
            self.brightness = start + (target - start) * (i / steps)
            if dwell > 0:
                time.sleep(dwell)

    def deinit(self):
        self._pwm.deinit()


def backlight_sweep_test():
    """Standalone bench test. Run at the REPL with a meter across the LED
    sense resistor (silkscreen R8 -- ~180mV ~= 85mA full scale) and watch
    the current track the duty cycle.

    Expected, with the 25 kHz fix in place:
      - 0%   duty -> ~0 mA   (LED fully OFF -- this is the key diagnostic)
      - 50%  duty -> ~mid    current
      - 100% duty -> ~85 mA  (full)

    If 0% duty does NOT go dark, the CTRL pin is not actually under PWM
    control (UART0/U0TXD contention on IO43) -- fix pin ownership first.
    """
    import busio  # noqa: F401  (kept for REPL symmetry; not used directly)

    bl = Backlight()
    try:
        for pct in (0, 25, 50, 75, 100, 0):
            # Raw duty: characterization test, so bypass the brightness->duty
            # floor mapping and drive the literal value.
            bl.set_raw_duty(pct / 100)
            print("duty = {:3d}%  ->  measure LED current now".format(pct))
            time.sleep(3)
    finally:
        bl.off()
        # Leave the PWM object alive if you want to keep testing; here we
        # release it so the pin is free for the next experiment.
        bl.deinit()
    print("sweep complete")


# ----------------------------------------------------------------------
# Battery monitoring: VBAT voltage (ADC) + MCP73831 charge status (IO expander)
#
# VBAT_SENSE: IO8 / ADC1_CH7, through a 100k/100k divider (pin sees VBAT/2).
#   -> vbat = adc_volts * 2.
#
# [VERIFIED - live board read 2026-07-13]: NO calibration factor is needed,
# BUT two things must be handled or the reading is garbage:
#   1. FIRST-SAMPLE GLITCH. The ESP32-S3 ADC reads high on the first several
#      conversions after AnalogIn() init. With small averages those glitch
#      samples dominate and the result overreads badly (saw 5.0-5.3V for a
#      real 4.08V battery). Fix: take a throwaway burst and discard it.
#   2. NOISE. Single/short reads jitter ~+/-0.2V. Averaging a few hundred
#      samples collapses the spread to ~3-10 mV.
#   With (1)+(2), the raw value/65535 * ref(3.3) * 2 read 4.108V against a
#   4.08V meter reading -- essentially exact, no fudge factor.
#
# MCP73831 STAT -> IO expander P6 (open-drain). Needs the expander's internal
#   pull-up enabled to read as a clean logic level:
#     P6 LOW  -> actively charging
#     P6 HIGH -> charge complete / idle (or no charge current)
#   USB present -> IO expander P5 (HIGH when USB attached).
# ----------------------------------------------------------------------

import analogio

VBAT_ADC_PIN = microcontroller.pin.GPIO8
VBAT_DIVIDER = 2.0            # 100k/100k -> pin sees VBAT/2
VBAT_WARMUP_SAMPLES = 64     # discarded (first-sample ADC glitch)
VBAT_AVG_SAMPLES = 400       # averaged (noise -> ~few mV)


class VBatSampler:
    """Battery ADC that stays OPEN, so the glitch is paid once, not per read.

    WHY THIS EXISTS. read_vbat() constructs and deinits analogio.AnalogIn on
    every call. That is why it has to burn VBAT_WARMUP_SAMPLES (64) reads every
    single time: the ESP32-S3 glitch is a first-sample-AFTER-INIT artifact, and
    each call re-inits. Those warmup reads are blocking Python loop iterations,
    and while the LCD dot-clock DMA is streaming a 480x480 framebuffer out of
    PSRAM they starve it, which shows up as visible display jitter. On
    2026-08-15 the gauge firmware worked around this by cutting the average to
    50 samples AND the warmup to 16 -- which fixed the jitter but left part of
    the glitch in the mean, biasing the reading high enough to pin the battery
    bar at 100%.

    Holding the ADC open resolves the tradeoff instead of splitting it: burn the
    glitch ONCE at construction (ideally before the display is running, when
    blocking is free), then take short unwarmed reads forever after. 32 reads
    per sample is HALF the 66 the original workaround used, so this should be
    lighter on the DMA than the code that was tuned to avoid jitter, while also
    being more accurate than the bench-validated one-shot path.

    Construct BEFORE bringing the display up so the warmup costs nothing.
    Call deinit() before sleeping so the pin is released.
    """

    def __init__(self, samples=32, warmup=VBAT_WARMUP_SAMPLES):
        self._samples = samples
        self._adc = analogio.AnalogIn(VBAT_ADC_PIN)
        # Burn the init glitch once.
        for _ in range(warmup):
            _ = self._adc.value

    def read(self):
        """Averaged battery voltage. No warmup -- the ADC was never re-inited."""
        adc = self._adc
        acc = 0
        for _ in range(self._samples):
            acc += adc.value
        mean = acc / self._samples
        return mean / 65535 * adc.reference_voltage * VBAT_DIVIDER

    def deinit(self):
        if self._adc is not None:
            self._adc.deinit()
            self._adc = None


def read_vbat(samples=VBAT_AVG_SAMPLES, warmup=VBAT_WARMUP_SAMPLES):
    """Return battery voltage in volts.

    Burns off `warmup` glitch samples, then averages `samples` reads.
    Bench-verified accurate to the meter with no calibration factor.
    """
    adc = analogio.AnalogIn(VBAT_ADC_PIN)
    try:
        for _ in range(warmup):
            _ = adc.value
        acc = 0
        for _ in range(samples):
            acc += adc.value
        mean = acc / samples
        return mean / 65535 * adc.reference_voltage * VBAT_DIVIDER
    finally:
        adc.deinit()


def _read_ioexp_inputs(i2c):
    """Read P5 (USB_DETECT) and P6 (CHRG_STATUS) from IO expander.

    P6 pull-up configured by IOExpanderSPI.begin() at boot.
    NOTE: On this proto board, USB hot-plug (reconnect without reset) does
    not reliably re-assert VBUS to P5. Power state detection only works
    from a fresh boot. The respin's power-path fixes this.
    """
    while not i2c.try_lock():
        pass
    try:
        buf = bytearray(1)
        i2c.writeto(IOEXP_ADDR, bytes([_REG_IN_STATE]))
        i2c.readfrom_into(IOEXP_ADDR, buf)
        return buf[0]
    finally:
        i2c.unlock()


def charge_state(i2c, vbat=None):
    """Return (charging, usb_present) booleans from the IO expander.

    charging    -> MCP73831 STAT (P6) is LOW (actively charging).
    usb_present -> P5 HIGH, OR P6 LOW (charging implies USB), OR
                   vbat > 4.15V (at charge-complete the cell sits near 4.2V,
                   which a discharging LiPo cannot sustain — so USB must be
                   present holding it there).

    The 100k/100k USB_DETECT divider gives P5 = VBUS/2. With VIH = 2.31V
    (0.7 * VDD), detection requires VBUS > 4.62V. Many USB-C chargers sag
    to 4.5-4.8V under load, pushing P5 into the marginal zone. P6 (STAT)
    is driven directly by the MCP73831 and has no threshold issue, so it
    serves as a reliable secondary USB indicator during active charging.
    The voltage heuristic covers the charge-complete case.
    """
    ins = _read_ioexp_inputs(i2c)
    p6_low = not ((ins >> BIT_CHRG_STATUS) & 1)  # LOW = charging
    p5_high = bool((ins >> BIT_USB_DETECT) & 1)   # HIGH = USB voltage detected
    charging = p6_low
    # USB detection: any of three indicators
    usb_present = p5_high or p6_low
    if vbat is not None and vbat > 4.15:
        usb_present = True
    return charging, usb_present


def battery_status_test():
    """REPL helper: print VBAT + charge/USB state once."""
    i2c = busio.I2C(microcontroller.pin.GPIO18, microcontroller.pin.GPIO17)
    try:
        vbat = read_vbat()
        charging, usb = charge_state(i2c)
        print("VBAT = {:.3f} V   charging = {}   usb = {}".format(
            vbat, charging, usb))
    finally:
        i2c.deinit()
