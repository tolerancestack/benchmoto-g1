"""BenchMoto G1 — Gauge UI Firmware (v2)

Pages:
  1. Speed               — sweep needle + digital readout
  2. Altitude & Heading  — rotating compass card + GPS elevation
  3. Trip                — stats dashboard
  4. Clock               — analog hands or digital (long press toggles)
  5. GPS                 — diagnostics

Lifecycle:
  Boot → battery check → splash → quiet GPS acquisition → display on →
  main loop → soak / deep sleep

Buttons:
  Right (IO0)   short: next page        hold 1.5 s: page action
                (units / compass cal / trip reset / clock style)
  Left (IO40)   short: previous page    hold 1.5 s: GPS soak (USB only)
  Both held 3 s: shut down to deep sleep (right button wakes)
"""

import gc
import time
import alarm

# ---------------------------------------------------------------------------
# GARBAGE COLLECTION: disable automatic, collect manually in display dead-time.
#
# CircuitPython's GC is stop-the-world: it halts all execution and walks the
# entire PSRAM heap. On this board (8 MB octal PSRAM) that takes 5-15 ms.
# The LCD DMA continuously scans the framebuffer out of the same PSRAM at
# 18 MHz. If GC fires mid-scanout, the DMA is starved for hundreds of pixel
# clocks, causing the entire displayed image to shift sideways by ~30% of the
# screen width and snap back on the next VSYNC.
#
# Fix: disable auto-GC and collect manually right AFTER display.refresh(),
# when the next frame isn't due for ~190ms (at 5 Hz). Also pre-collect before
# page transitions (which orphan objects and trigger full-screen recomposite).
#
# [VERIFIED on hardware 2026-08-23: gc.disable() eliminated the 10-20s
# periodic large horizontal shifts that persisted across all pages.]
# ---------------------------------------------------------------------------
gc.collect()
#gc.disable()
# ---------------------------------------------------------------------------
# Non-blocking print. Once a host has opened the serial console, CircuitPython
# treats it as connected until the host drops DTR, and print() then BLOCKS
# whenever the USB output buffer is full (CircuitPython #10814). The ESP32-S3
# can't detect a USB unplug, so pulling the cable with a console open froze
# the whole main loop (screen and buttons) until it was plugged back in.
# Reproduced 2026-12-26. A reading host drains the buffer within milliseconds,
# so a backlog means nobody is reading: drop the message instead of blocking.
# Lines are well under PRINT_BACKLOG_MAX, and the buffer held dozens of lines
# before blocking in the reproduction, so a write that passes this check fits.
# ---------------------------------------------------------------------------
PRINT_BACKLOG_MAX = 256    # bytes waiting in the USB console buffer
try:
    import builtins
    import usb_cdc
    _console = usb_cdc.console
    _real_print = builtins.print
    if _console is not None:
        def _guarded_print(*args, **kwargs):
            try:
                if _console.out_waiting > PRINT_BACKLOG_MAX:
                    return
            except Exception:
                pass
            _real_print(*args, **kwargs)
        builtins.print = _guarded_print
except ImportError:
    pass
import busio
import displayio
import microcontroller
import g1_persist

# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------
ACQUIRE_TIMEOUT_S = 420
ACQUIRE_MIN_SATS = 6
ACQUIRE_HOLD_S = 10.0
GPS_DRAIN_HZ = 4.0            # 4 Hz GPS poll (needle needs fresher data)
LOW_BATT_V = 3.4
LOW_BATT_CHECK_S = 30.0
# Battery sampling is decoupled from the display rate (0.2 Hz is plenty).
#
# SAMPLE COUNT AND WARMUP DO DIFFERENT JOBS -- do not conflate them:
#   warmup  discards the ESP32-S3 first-sample-after-init ADC glitch. Too few
#           and the glitch lands in the average and the reading is biased HIGH.
#           16 was too few: it pinned the battery bar at 100% and, because the
#           same value feeds LOW_BATT_V, raised the effective cell cutoff.
#   samples averages away noise. More is slightly better, but every read is a
#           blocking Python loop iteration, and a long blocking read starves
#           the LCD DMA and makes the display visibly jitter.
# 400 samples was tried on 2026-08-16 and caused exactly that jitter -- the
# 2026-08-15 session had ALREADY reduced samples 400 -> 50 as one of three
# deliberate flicker mitigations. So: keep the short average, fix only warmup.
# 64 + 50 = 114 reads, a quarter of the 464 that caused the regression.
# Battery sampling is decoupled from the display rate (0.2 Hz is plenty).
#
# The jitter/accuracy tradeoff is handled by VBatSampler, which holds the ADC
# open so the first-sample glitch is burned ONCE at construction instead of on
# every read. Steady-state reads therefore need no warmup and are short, which
# is what keeps them from starving the LCD DMA. See VBatSampler's docstring.
BATT_SAMPLE_HZ = 1.0
BATT_SAMPLES = 32             # per-read average; HALF the 66 reads the
                              # 2026-08-15 anti-jitter workaround used
SHORT_PRESS_MAX_MS = 600
LONG_PRESS_MS = 1500
SHUTDOWN_BOTH_S = 3.0         # both buttons held this long -> deep sleep
DISPLAY_UPDATE_HZ = 5.0       # default display tick; pages can override (update_hz)

# --- Page-transition fade (cosmetic) ----------------------------------------
# A quick backlight fade down/up around a page switch. This is purely a
# transition STYLE -- it does NOT mask the residual displayio/PSRAM twitch,
# which we proved (2026-09-02) is a free-running periodic slip independent of
# the switch (a dark settle window + forced GC did not hide it). Kept because
# the fade looks nice.
TRANSITION_FADE_S = 0.07      # each direction (down, then up)
TRANSITION_FADE_STEPS = 6
SPEED_SMOOTHING = 0.5         # EMA alpha for speed (higher = snappier, was 0.3)
SPEED_ZERO_THRESHOLD = 3.0   # km/h below which speed clamps to 0 (GPS noise floor)
# NVM write policy. Every nvm write is a flash erase+commit that blocks PSRAM
# and slips the panel one frame, so writes are deferred (RAM copy in
# g1_persist) and flushed only at moments the rider can't see or won't care:
# inside the dark part of a page transition, inside a backlight dip after a
# long press, a few seconds after coming to a stop, and at soak/sleep/shutdown.
TRIP_SAVE_INTERVAL_S = 1800.0  # backstop: flush trip after 30 min with no stop
STOP_SAVE_DELAY_S = 3.0        # stopped this long after moving -> flush trip
NVM_SETTLE_S = 0.08            # dark hold after a flush (~2 frames) before fade-up

# --- Auto-sleep on inactivity -----------------------------------------------
# Two-stage timeout, measured from the last "meaningful movement" (speed above
# the dead-zone) or the last button press:
#   Stage 1 @ INACTIVITY_SOAK_S:  screen off + GPS soak (dot clock stopped,
#                                 sensors idled, dim glow). Reuses gps_soak().
#   Stage 2 @ INACTIVITY_SLEEP_S: deep sleep (reuses shutdown_to_deep_sleep()).
# Both stage-2 values are TOTAL idle time (not "after stage 1"). USB gets a
# longer leash than battery. Any movement or button press resets the clock;
# during soak, a button press or USB-state change also cancels back to the UI.
INACTIVITY_SOAK_S = 300.0          # 5 min idle -> stage 1 (both USB and battery)
INACTIVITY_SLEEP_USB_S = 1800.0    # unused since 2026-12-25: on USB the auto-soak holds
                                   # (GPS keeps tracking while charging) and the battery
                                   # countdown starts only once USB is removed
INACTIVITY_SLEEP_BATT_S = 900.0    # 15 min total idle -> deep sleep, on battery

# --- Trip accumulation sanity bounds ----------------------------------------
# The odometer had two failure modes, both from missing bounds on per-sample
# GPS deltas (see 2026-09-02 session log):
#   1. AT-REST CREEP: a stationary consumer GPS wanders several metres between
#      fixes. The old `dist > 2.0` floor rejects only sub-2m jitter, so those
#      wander-jumps accumulated into a slowly climbing distance while parked.
#      Fix: only accrue distance when the (dead-zoned) speed says we are
#      actually moving.
#   2. GARBAGE-FIX EXPLOSION: a single bogus coordinate (0,0 or a mid-reload
#      parse glitch) is thousands of km from the last point. The old filter had
#      NO UPPER BOUND, so one bad sample wrote a huge jump straight into the
#      odometer -- and then into NVM, making it persist. Fix: reject any
#      per-sample jump faster than physically possible for the elapsed time.
TRIP_MIN_MOVE_M = 1.0         # ignore sub-metre residual jitter
TRIP_MAX_SPEED_MPS = 97.0     # ~350 km/h: absurd for this vehicle, so anything
                              # implying more is a glitch. Per-sample ceiling =
                              # this * dt (~24 m at 4 Hz).
TRIP_GAP_S = 3.0              # if the gap since the last position sample is
                              # larger than this (soak/resume/stall), reseed
                              # WITHOUT accumulating -- the endpoints are too
                              # far apart in time to trust the straight-line
                              # distance between them.
SPEED_SANITY_MAX_KMH = 400.0  # reject RMC speed samples above this as parse
                              # glitches (keeps the needle from spiking to
                              # infinity on a corrupt sentence)

# --- USB re-enumeration on hot-plug: DISABLED (cannot work on Rev2) ----------
# Kept as documentation of a dead end. The idea: watch P5 (USB_DETECT) for a
# LOW->HIGH edge on plug-in and force a re-enumeration so a smart host commits
# to sourcing VBUS. It CANNOT work on this board, for a root cause confirmed
# 2026-09-02:
#
#   The ESP32-S2/S3 USB PHY has NO hardware VBUS detection. A self-powered
#   (battery) device must sense VBUS on a dedicated GPIO/ADC and connect/
#   disconnect the D+ pull-up in software to hot-plug -- otherwise, already
#   running when you plug in, it never re-presents itself and the host does
#   not enumerate/sustain VBUS. [Espressif ESP-IoT-Solution "Self-Powered USB
#   Device Solutions" + ESP-IDF USB Device guide.]
#
# Why the watcher is circular: it triggers on P5 (VBUS) rising, but a smart
# host only sustains VBUS AFTER enumeration, which needs a reset edge -- the
# very thing we wanted P5 to trigger. So the trigger can only fire once VBUS is
# already up (dumb 5V-A source), where detection already works without help,
# and never on the Mac case it was built for. On a dumb charger it would add a
# pointless reload (dark re-acquisition) to a case that already worked.
#
# Two further nails: (1) our VBUS divider feeds the I2C IO expander (P5), which
# the USB peripheral CANNOT use for enumeration control -- it needs a NATIVE
# ESP32 GPIO routed to USB_OTG_VBUSVALID. (2) CircuitPython does not implement
# self-powered VBUS monitoring at all, so even a Rev3 VBUS->GPIO wire would
# need a custom CP build or ESP-IDF/Arduino. Pragmatic Rev3 fix: expose the
# reset button externally. (Investigated 2026-09-02.)
USB_REENUM_ENABLED = False     # dead end on Rev2 -- see comment above
USB_REENUM_USE_RESET = False   # (unused while disabled)
USB_POLL_HZ = 20.0             # (unused while disabled)
USB_PLUG_DEBOUNCE_S = 0.05     # (unused while disabled)
BIT_USB_DETECT = 5             # P5 on the IO expander

# --- GPS ephemeris soak (charge-time mode, LEFT button / IO40) --------------
# Purpose: stop the 18 MHz dot clock so the GPS can DEMODULATE nav data.
# [VERIFIED on hardware 2026-08-14/15] The dot clock EDGE alone blocks
# demodulation -- a solid black fill with every data line static still failed
# for 300 s, and the backlight boost was proven innocent in the same test set.
# So the framebuffer must be released entirely; no choice of screen content
# helps. The backlight CAN stay on with no GPS penalty, which is what lets a
# dim glow serve as the "still on" indicator.
SOAK_GPS_POLL_HZ = 1.0        # Drain the UART ~1 Hz. At ~365 B/s the 2048 B
                              # receiver buffer overflows in ~5.6 s, and the
                              # sat/fix status comes from parsing that stream.
SOAK_BACKLIGHT = 0.25         # Dim glow. Must stay above BACKLIGHT_MIN_DUTY
                              # (0.20) or the TPS61169 pulse-skips and flickers.
SOAK_STATUS_S = 30.0          # Serial status cadence. Matches the ~30 s GPS
                              # subframe period, so each line is a fresh chance
                              # for the receiver to have decoded something.

# Default unit system
UNIT_IMPERIAL = "imperial"

# IO Expander
IOEXP = 0x43
REG_IO_DIR = 0x03
REG_OUT_SET = 0x05
REG_OUT_HIZ = 0x07
REG_PULL_ENABLE = 0x0B
REG_PULL_SELECT = 0x0D
BIT_CS = 1
BIT_GPS_RESET = 7
BIT_CHRG_STATUS = 6


# ---------------------------------------------------------------------------
# Shared State (read by pages)
# ---------------------------------------------------------------------------
class GaugeState:
    """Singleton sensor state, updated by main loop, read by pages."""

    def __init__(self):
        # GPS
        self.speed_kmh = 0.0
        self.speed_smoothed = 0.0
        self.moving_confirmed = False
        self.heading_gps = 0.0
        self.latitude = None
        self.longitude = None
        self.altitude_gps = 0.0
        self.gps_fix = False
        self.sats_used = 0
        self.hdop = 99.99
        self.utc_time = None   # (h, m, s) or None
        self.date_raw = None

        # Mag
        self.heading_mag = 0.0
        self.mag_available = False

        # Derived heading
        self.heading_active = 0.0
        self.heading_source = "gps"  # "gps" | "mag" | "stale"

        # Baro
        self.pressure_hpa = 0.0
        self.altitude_baro = 0.0
        self.temperature_c = 0.0

        # Trip
        self.trip_distance_m = 0.0
        self.trip_time_s = 0
        self.trip_max_speed = 0.0
        self.trip_elevation_gain = 0.0
        self.trip_moving_time_s = 0
        self.trip_start_time = 0.0  # monotonic time of last reset

        # Power
        self.battery_voltage = 0.0
        self.charging = False
        self.usb_connected = False
        self.max_cn0 = 0


# ---------------------------------------------------------------------------
# Heading source selection (GPS moving, mag stationary)
# ---------------------------------------------------------------------------
HEADING_SPEED_THRESHOLD = 2.0   # km/h (unused since the motion gate; kept for reference)
# Motion gate: one shared rule for "really moving". With marginal GPS signal a
# stationary unit reports phantom speeds (6.2 km/h raw seen on the bench,
# 2026-12-25), which froze the compass on GPS course and added phantom trip
# distance and max speed. Moving = fix + smoothed speed >= MOVE_SPEED_KMH held
# for MOVE_CONFIRM_S. Stopped = smoothed speed below SPEED_ZERO_THRESHOLD.
MOVE_SPEED_KMH = 5.0
MOVE_CONFIRM_S = 4.0
HEADING_HYSTERESIS_S = 3.0

_heading_source_switch_time = 0.0
_heading_was_moving = False
_move_candidate_since = None


def update_motion_gate(state, now):
    """Set state.moving_confirmed from fix + sustained speed. Returns
    (confirmed, candidate): candidate is True while the speed is high but not
    yet held long enough."""
    global _move_candidate_since
    fast = state.gps_fix and state.speed_smoothed >= MOVE_SPEED_KMH
    if state.moving_confirmed:
        if state.speed_smoothed < SPEED_ZERO_THRESHOLD or not state.gps_fix:
            state.moving_confirmed = False
            _move_candidate_since = None
            print("[MOVE] stopped (speed {:.1f} km/h, fix {})".format(
                state.speed_smoothed, state.gps_fix))
        return state.moving_confirmed, False
    if not fast:
        _move_candidate_since = None
        return False, False
    if _move_candidate_since is None:
        _move_candidate_since = now
    if now - _move_candidate_since >= MOVE_CONFIRM_S:
        state.moving_confirmed = True
        _move_candidate_since = None
        print("[MOVE] moving confirmed (speed {:.1f} km/h)".format(
            state.speed_smoothed))
        return True, False
    return False, True


def update_heading(state):
    """Select heading source based on speed. Applies hysteresis."""
    global _heading_source_switch_time, _heading_was_moving
    now = time.monotonic()
    before = state.heading_source
    moving = state.moving_confirmed
    if moving != _heading_was_moving:
        print("[HDG] {} (speed {:.1f} km/h, raw {:.1f}, fix {}) -> heading "
              "follows {}".format("moving" if moving else "stopped",
                                  state.speed_smoothed, state.speed_kmh,
                                  state.gps_fix, "GPS course" if moving
                                  else "magnetometer"))
        _heading_was_moving = moving

    if moving:
        if state.heading_source != "gps":
            if now - _heading_source_switch_time >= HEADING_HYSTERESIS_S:
                state.heading_source = "gps"
                _heading_source_switch_time = now
        state.heading_active = state.heading_gps
    else:
        if state.mag_available:
            if state.heading_source != "mag":
                if now - _heading_source_switch_time >= HEADING_HYSTERESIS_S:
                    state.heading_source = "mag"
                    _heading_source_switch_time = now
            state.heading_active = state.heading_mag
        else:
            state.heading_source = "stale"
            # Keep last heading_active value
    if state.heading_source != before:
        print("[HDG] source {} -> {} (speed {:.1f} km/h, fix {}, mag_ok {})"
              .format(before, state.heading_source, state.speed_smoothed,
                      state.gps_fix, state.mag_available))
# ---------------------------------------------------------------------------
# Display bring-up (same as code_product.py — inlined to avoid import issues)
# ---------------------------------------------------------------------------
_tft = None  # live DotClockFramebuffer, so release_display() can free its pins


def release_display():
    """Release displayio AND deinit the framebuffer.

    On CP 11, release_displays() alone leaves the DotClockFramebuffer holding
    its pins, so the next bring_up_display() fails with "GPIO2 in use" (the DE
    pin). That crashed every resume from auto-sleep soak. deinit() frees the
    pins and stops the dot clock.
    """
    global _tft
    displayio.release_displays()
    if _tft is not None:
        try:
            _tft.deinit()
        except Exception as e:
            print("[DISP] framebuffer deinit failed: {!r}".format(e))
        _tft = None


def bring_up_display(i2c):
    """Full ST7701S init + RGB framebuffer. Returns (display, group).

    Pin order comes from benchmoto_g1_display so there is ONE definition of
    the RGB bit order. It is LSB-first; see get_tft_pins() for why MSB-first
    was wrong and why it went unnoticed for so long.
    """
    import dotclockframebuffer
    import framebufferio
    from benchmoto_g1_display import (
        IOExpanderSPI, NHD_ASXP_INIT_SEQUENCE, PANEL_FLIP_180_SEQUENCE,
        get_tft_pins_565, get_tft_timings, ground_unused_rgb_lsbs)
    global _tft
    release_display()  # free any previous framebuffer's pins (resume path)

    # Must happen before the framebuffer starts clocking pixels out.
    held = ground_unused_rgb_lsbs()
    print("[DISP] RGB LSBs R0/B0 grounded ({} pins)".format(len(held)))

    spi = IOExpanderSPI(i2c)
    spi.begin()
    spi.reset_display()
    for cmd, data, delay_s in NHD_ASXP_INIT_SEQUENCE + PANEL_FLIP_180_SEQUENCE:
        spi.write_command(cmd, data)
        if delay_s:
            time.sleep(delay_s)
    _tft = dotclockframebuffer.DotClockFramebuffer(
        **get_tft_pins_565(), **get_tft_timings())
    display = framebufferio.FramebufferDisplay(_tft, auto_refresh=False)
    # Software 180 cancels the panel-side flip above. At rotation 180 CP 11's
    # LVGL core renders each dirty area into a stripe buffer and copies the
    # finished result; at rotation 0 it draws layer by layer into the live
    # framebuffer and a moving needle visibly loses pieces (CP #12094).
    display.rotation = 180

    bitmap = displayio.Bitmap(480, 480, 1)
    palette = displayio.Palette(1)
    palette[0] = 0x000000
    group = displayio.Group()
    group.append(displayio.TileGrid(bitmap, pixel_shader=palette))
    display.root_group = group
    display.refresh()
    return display, group


# ---------------------------------------------------------------------------
# GPS ephemeris soak (charge-time mode)
# ---------------------------------------------------------------------------
# Save the GPS module's navigation data (ephemeris, EASY/EPOC predictions) from
# its RTC RAM to its own flash, so a battery pull is a warm start instead of a
# cold one [VERIFIED — LC76G AGNSS app note V1.1 §3.4.1, $PAIR511*3F]. This is
# the GPS module's flash, not the ESP32's, so it does not disturb the display.
SOAK_NAV_SAVE_S = 1800.0   # re-save every 30 min during a long soak


def gps_save_nav(uart, why):
    try:
        uart.write(b"$PAIR511*3F\r\n")
        print("[GPS] nav data saved to module flash ({})".format(why))
    except Exception as e:
        print("[GPS] nav save failed: {!r}".format(e))


def gps_soak(i2c, gps, bl, btn_boot, btn_left, sleep_after_s=None,
             usb_hold=False):
    """Stop the dot clock and let the GPS collect ephemeris while charging.

    Returns a reason string: "button", "usb_lost", or "sleep_timeout".

    sleep_after_s: if set, return "sleep_timeout" once this many seconds have
    elapsed in soak, so the caller can proceed to deep sleep. Used by the
    auto-sleep path (stage 2). None = soak indefinitely (manual charge-time
    soak), exiting only on button or USB removal.
    usb_hold: auto-sleep on USB. The sleep_after_s countdown is held while USB
    is present (keep tracking satellites while charging) and starts when USB
    is removed.

    WHY NOT LIGHT SLEEP (deliberate, not an oversight):
      1. This mode only runs on USB, so power draw is not the constraint --
         the whole point is that we are charging.
      2. The dim backlight is a stated requirement, and CircuitPython gives no
         guarantee the LEDC PWM keeps running through a light sleep. Losing the
         glow would make an active soak look like a dead board.
      3. The UART has to be drained roughly every few seconds anyway or the
         receive buffer overflows and the status readout goes blind.
      time.sleep() in the loop already parks the CPU between polls, and the
      expensive thing (the framebuffer DMA hammering PSRAM at 18 MHz) is gone
      because the display is released.

    The GPS module collects and stores ephemeris autonomously -- we are not
    doing anything to help it beyond getting out of its way. Draining the UART
    is purely so we can report status.
    """
    print("[SOAK] Entering GPS ephemeris soak — display off, GPS running")

    # 1. Put the panel to sleep, then release the framebuffer. Releasing is the
    #    part that actually stops the dot clock; the panel sleep just keeps it
    #    from showing a static half-frame behind the dim backlight.
    try:
        from benchmoto_g1_display import IOExpanderSPI
        spi = IOExpanderSPI(i2c)
        spi.begin()
        spi.write_command(0x28, b"")  # Display OFF
        time.sleep(0.05)
        spi.write_command(0x10, b"")  # Sleep IN
        time.sleep(0.12)
    except Exception as e:
        print("[SOAK] panel sleep skipped: {!r}".format(e))

    try:
        release_display()
        print("[SOAK] framebuffer released — dot clock STOPPED")
    except Exception as e:
        print("[SOAK] release_displays failed: {!r}".format(e))

    # 2. WiFi off. Defensive: it should already be off, but its radio sits
    #    right next to the GPS front end and this mode is about RF quiet.
    try:
        import wifi
        wifi.radio.enabled = False
    except Exception:
        pass

    # 3. Idle the I2C sensors. Raw register writes, matching the shutdown path.
    for addr, reg, val, name in ((0x1C, 0x22, 0x03, "LIS3MDL power-down"),
                                 (0x76, 0x1B, 0x00, "BMP388 sleep")):
        try:
            while not i2c.try_lock():
                pass
            i2c.writeto(addr, bytes([reg, val]))
            i2c.unlock()
        except Exception as e:
            try:
                i2c.unlock()
            except Exception:
                pass
            print("[SOAK] {} skipped: {!r}".format(name, e))

    # 4. Dim glow so the user can tell it is awake and working.
    try:
        bl.brightness = SOAK_BACKLIGHT
    except Exception as e:
        print("[SOAK] backlight dim failed: {!r}".format(e))

    from benchmoto_g1_display import charge_state

    started = time.monotonic()
    timeout_from = started
    usb_seen = True
    next_poll = started
    next_nav_save = None     # first save once a fix is held
    next_status = started + SOAK_STATUS_S
    best_sats = 0

    # Ignore the press that got us here until it is released, otherwise we
    # would immediately read it as the exit press.
    while not btn_left.value or not btn_boot.value:
        time.sleep(0.02)
    time.sleep(0.05)

    while True:
        now = time.monotonic()

        if now >= next_poll:
            next_poll = now + (1.0 / SOAK_GPS_POLL_HZ)
            try:
                gps.update()
                if gps.sats_used > best_sats:
                    best_sats = gps.sats_used
            except Exception as e:
                print("[SOAK] gps.update failed: {!r}".format(e))

            # USB gate — ONLY for manual charge-time soak (sleep_after_s is
            # None). In that mode the whole point is charging, so losing USB
            # means the user picked the device up: hand the UI back. In
            # auto-sleep mode (sleep_after_s set) we are deliberately soaking
            # toward deep sleep and battery operation is expected, so we do NOT
            # bail on "no USB" — that was the bug that made battery auto-soak
            # resume the UI a few seconds after dimming.
            if sleep_after_s is None or usb_hold:
                try:
                    _charging, usb = charge_state(i2c)
                except Exception:
                    usb = True
                if sleep_after_s is None and not usb:
                    print("[SOAK] USB removed after {:.0f}s — resuming UI".format(
                        now - started))
                    if gps.fix:
                        gps_save_nav(gps._uart, "soak exit")
                    return "usb_lost"
                if usb_hold:
                    # Countdown runs only while unplugged; replugging pauses it
                    # again (charging -> keep tracking).
                    if usb:
                        if not usb_seen:
                            print("[SOAK] USB back — holding soak")
                        timeout_from = now
                    elif usb_seen:
                        print("[SOAK] USB removed — deep sleep in {:.0f}s".format(
                            sleep_after_s))
                    usb_seen = usb
            # Periodic nav-data save while a fix is held.
            if gps.fix and gps._uart is not None:
                if next_nav_save is None:
                    next_nav_save = now + 30.0   # let it settle after the fix
                elif now >= next_nav_save:
                    gps_save_nav(gps._uart, "soak")
                    next_nav_save = now + SOAK_NAV_SAVE_S

        if now >= next_status:
            next_status = now + SOAK_STATUS_S
            # time_decoded is the cheap leading indicator that demodulation is
            # working at all -- it flips well before a fix, because the receiver
            # only learns the date after a parity-clean subframe.
            decoded = getattr(gps, "time_decoded", None)
            print("[SOAK] t+{:.0f}s  fix={}  used={}  best={}  hdop={:.2f}  "
                  "cn0={}  time_decoded={}".format(
                      now - started, gps.fix, gps.sats_used, best_sats,
                      gps.hdop, getattr(gps, "max_cn0", 0), decoded))

        if not btn_boot.value or not btn_left.value:
            which = "BOOT/IO0" if not btn_boot.value else "LEFT/IO40"
            print("[SOAK] {} pressed after {:.0f}s — resuming UI".format(
                which, now - started))
            while not btn_boot.value or not btn_left.value:
                time.sleep(0.02)
            time.sleep(0.05)
            if gps.fix and gps._uart is not None:
                gps_save_nav(gps._uart, "soak exit")
            return "button"

        # Stage-2 auto-sleep: if a soak timeout was given (auto-sleep path) and
        # it has elapsed, hand control back so the caller can deep-sleep.
        if sleep_after_s is not None and (now - timeout_from) >= sleep_after_s:
            print("[SOAK] inactivity timeout ({:.0f}s) — going to deep sleep".format(
                now - started))
            return "sleep_timeout"

        time.sleep(0.02)


# ---------------------------------------------------------------------------
# Shutdown to deep sleep
# ---------------------------------------------------------------------------
# ---------------------------------------------------------------------------
# Boot splash: logo fade in/out, then a warning that the screen goes dark
# while the GPS acquires (the dot clock blocks acquisition, erratum 1).
# Any button press skips it. About 6 s in total.
# ---------------------------------------------------------------------------
SPLASH_LOGO_PATH = "dials/splash_logo.bmp"
SPLASH_FADE_S = 0.5
SPLASH_LOGO_HOLD_S = 1.5
SPLASH_WARN_HOLD_S = 3.0


def show_splash(i2c, bl, buttons):
    from gauge_renderer import _load_indexed_bmp_to_ram
    from g1_font import AALabel, load_font

    def wait(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if any(not b.value for b in buttons):
                return False
            time.sleep(0.02)
        return True

    bl.off()
    try:
        display, _ = bring_up_display(i2c)
    except Exception as e:
        print("[SPLASH] display bring-up failed: {!r}".format(e))
        return
    logo = displayio.Group()
    try:
        art = _load_indexed_bmp_to_ram(SPLASH_LOGO_PATH)
    except OSError as e:
        art = None
        print("[SPLASH] logo missing: {!r}".format(e))
    if art is not None:
        logo.append(displayio.TileGrid(art[0], pixel_shader=art[1]))
    warn = displayio.Group()
    for text, size, color, y in (("SEARCHING FOR GPS", 28, 0xFFFFFF, 200),
                                 ("The screen stays dark", 18, 0x888888, 250),
                                 ("until satellites are found.", 18, 0x888888, 276),
                                 ("Usually under a minute.", 18, 0x888888, 316)):
        warn.append(AALabel(load_font(size), text=text, color=color,
                            anchor_point=(0.5, 0.5), anchored_position=(240, y)))
    try:
        display.root_group = logo
        display.refresh()
        bl.fade_to(1.0, SPLASH_FADE_S)
        if wait(SPLASH_LOGO_HOLD_S):
            bl.fade_to(0.0, SPLASH_FADE_S)
            display.root_group = warn
            display.refresh()
            bl.fade_to(1.0, SPLASH_FADE_S)
            wait(SPLASH_WARN_HOLD_S)
        bl.fade_to(0.0, SPLASH_FADE_S)
    finally:
        # Panel off and asleep BEFORE the dot clock stops. Releasing a live
        # panel left it showing a stale/undriven frame, which flashed when the
        # acquisition glow came on (seen as a blink at the end of the fade).
        try:
            from benchmoto_g1_display import IOExpanderSPI
            spi = IOExpanderSPI(i2c)
            spi.begin()
            spi.write_command(0x28, b"")  # Display OFF
            time.sleep(0.05)
            spi.write_command(0x10, b"")  # Sleep IN
            time.sleep(0.12)
        except Exception as e:
            print("[SPLASH] panel sleep skipped: {!r}".format(e))
        release_display()
        # Don't let a skip press fall through into the acquisition loop.
        while any(not b.value for b in buttons):
            time.sleep(0.02)
    print("[SPLASH] done")


def shutdown_to_deep_sleep(i2c, gps=None):
    """Power down all peripherals and enter deep sleep. Wake on IO0."""
    print("[PWR] Shutting down...")

    # Display sleep
    try:
        from benchmoto_g1_display import IOExpanderSPI
        spi = IOExpanderSPI(i2c)
        spi.begin()
        spi.write_command(0x28, b"")  # Display OFF
        time.sleep(0.05)
        spi.write_command(0x10, b"")  # Sleep IN
        time.sleep(0.12)
    except Exception:
        pass

    # Hold display RESETX low
    try:
        while not i2c.try_lock():
            pass
        i2c.writeto(IOEXP, bytes([REG_OUT_SET, (1 << BIT_CS) | (1 << BIT_GPS_RESET)]))
        i2c.unlock()
    except Exception:
        try:
            i2c.unlock()
        except Exception:
            pass

    try:
        release_display()
    except Exception:
        pass

    # WiFi off
    try:
        import wifi
        wifi.radio.enabled = False
    except Exception:
        pass

    # GPS: save nav data to module flash, then backup mode + hold reset.
    # Reuse the parser's UART when we have it: opening a second UART on the
    # same pins fails ("GPIO39 in use"), which used to skip both commands.
    try:
        own = gps is None or gps._uart is None
        if own:
            gps_uart = busio.UART(
                microcontroller.pin.GPIO38, microcontroller.pin.GPIO39,
                baudrate=115200, timeout=0.1, receiver_buffer_size=512,
            )
        else:
            gps_uart = gps._uart
        while gps_uart.in_waiting:
            gps_uart.read(gps_uart.in_waiting)
            time.sleep(0.01)
        gps_uart.write(b"$PAIR511*3F\r\n")    # nav data -> module flash
        time.sleep(0.5)
        print("[GPS] nav data saved to module flash (shutdown)")
        gps_uart.write(b"$PAIR650,0*25\r\n")
        time.sleep(0.5)
        if own:
            gps_uart.deinit()
    except Exception as e:
        print("[PWR] GPS save/backup skipped: {!r}".format(e))

    try:
        while not i2c.try_lock():
            pass
        i2c.writeto(IOEXP, bytes([REG_OUT_SET, (1 << BIT_CS)]))  # P7=0
        i2c.unlock()
    except Exception:
        try:
            i2c.unlock()
        except Exception:
            pass

    # Sensors sleep
    try:
        while not i2c.try_lock():
            pass
        i2c.writeto(0x1C, bytes([0x22, 0x03]))  # LIS3MDL power-down
        i2c.unlock()
    except Exception:
        try:
            i2c.unlock()
        except Exception:
            pass
    try:
        while not i2c.try_lock():
            pass
        i2c.writeto(0x76, bytes([0x1B, 0x00]))  # BMP388 sleep
        i2c.unlock()
    except Exception:
        try:
            i2c.unlock()
        except Exception:
            pass

    # Backlight off
    try:
        import digitalio as _dio
        ctrl = _dio.DigitalInOut(microcontroller.pin.GPIO44)
        ctrl.direction = _dio.Direction.OUTPUT
        ctrl.value = False
    except Exception:
        pass

    try:
        i2c.deinit()
    except Exception:
        pass

    # Wait for button release
    import digitalio as _dio
    try:
        _btn = _dio.DigitalInOut(microcontroller.pin.GPIO0)
        _btn.direction = _dio.Direction.INPUT
        _btn.pull = _dio.Pull.UP
        while not _btn.value:
            time.sleep(0.02)
        _btn.deinit()
        time.sleep(0.1)
    except Exception:
        pass

    time.sleep(0.3)
    pin_alarm = alarm.pin.PinAlarm(
        pin=microcontroller.pin.GPIO0, value=False, pull=True
    )
    alarm.exit_and_deep_sleep_until_alarms(pin_alarm)


# ---------------------------------------------------------------------------
# Page-transition fade (cosmetic)
# ---------------------------------------------------------------------------
def switch_page_faded(pm, bl, state, switch_fn, units=None):
    """Fade the backlight down, switch pages, fade back up. Cosmetic only.

    Sequence: fade down -> perform the switch -> full-screen recomposite while
    dark -> fade up. After this returns, subsequent same-page refreshes are
    cheap (only changed elements dirty).
    """
    # NOTE: this is purely a transition STYLE, not twitch masking. We proved on
    # hardware (2026-09-02) that the residual displayio/PSRAM twitch is a
    # free-running periodic slip, independent of the page switch -- neither a
    # dark settle window nor a forced GC hid it. So this just fades the switch
    # because it looks nice; it does not (and cannot) mask that twitch.
    bl.fade_to(0.0, TRANSITION_FADE_S, TRANSITION_FADE_STEPS)
    switch_fn()          # e.g. pm.next_page()
    pm.update(state)     # full-screen recomposite happens here, unseen
    if units is not None:
        # Screen is dark: the flash write's one-frame slip is invisible here.
        save_all(state, pm, units, "page")
        time.sleep(NVM_SETTLE_S)
    bl.fade_to(1.0, TRANSITION_FADE_S, TRANSITION_FADE_STEPS)


_last_trip_sig = None


def _trip_sig(state):
    return (int(state.trip_distance_m), int(state.trip_max_speed * 10),
            int(state.trip_elevation_gain))


def trip_changed(state):
    """True if the trip differs from what was last written to NVM."""
    return _trip_sig(state) != _last_trip_sig


def _stage(state, pm, units):
    g1_persist.set_trip(state.trip_distance_m, state.trip_time_s,
                        state.trip_max_speed, state.trip_elevation_gain)
    g1_persist.set_last_page(pm._current_idx)
    g1_persist.set_unit_system("imperial" if units.is_imperial else "metric")


def save_all(state, pm, units, tag):
    """Stage trip/page/units into the RAM copy and flush in ONE nvm write.
    Prints the write time so flash cost can be measured on hardware."""
    global _last_trip_sig
    _stage(state, pm, units)
    t0 = time.monotonic_ns()
    wrote = g1_persist.flush()
    if wrote:
        print("[NVM] flush ({}) {:.1f} ms".format(
            tag, (time.monotonic_ns() - t0) / 1e6))
    _last_trip_sig = _trip_sig(state)
    return wrote


def masked_save(bl, state, pm, units, tag):
    """Dip the backlight, flush while dark, settle, come back up. Doubles as
    press feedback after a long-press action."""
    _stage(state, pm, units)
    if not g1_persist.dirty():
        return
    bl.fade_to(0.0, TRANSITION_FADE_S, TRANSITION_FADE_STEPS)
    save_all(state, pm, units, tag)
    time.sleep(NVM_SETTLE_S)
    bl.fade_to(1.0, TRANSITION_FADE_S, TRANSITION_FADE_STEPS)


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------
def main():
    # Auto-reload restarts code.py on ANY host write to the CIRCUITPY volume,
    # including ones nobody asked for (macOS Spotlight indexing the freshly
    # mounted drive is the usual culprit). In this firmware a restart means
    # dropping back into the dark GPS acquisition phase for 12+ seconds, and
    # it aborts a GPS soak in progress -- which reads as a crash rather than a
    # reload. A shipped instrument should not restart because the host touched
    # a file, so it is off here.
    # Deploying still works: serial_monitor.py --reload sends Ctrl-D, which
    # soft-reboots regardless of this setting. Without --reload you must reset
    # the board manually to pick up new code.
    try:
        import supervisor
        supervisor.runtime.autoreload = False
        print("[BOOT] autoreload disabled")
    except Exception as e:
        print("[BOOT] could not disable autoreload: {!r}".format(e))

    # Reset reason makes an unexplained reboot attributable instead of guesswork.
    # A Python exception prints a traceback; a BROWNOUT or WATCHDOG reset prints
    # nothing at all and looks identical to "it just rebooted". Those need very
    # different fixes, so record which one it was.
    try:
        print("[BOOT] reset_reason={}".format(microcontroller.cpu.reset_reason))
    except Exception:
        pass

    wake = alarm.wake_alarm
    if wake:
        print("[BOOT] Woke from deep sleep")
    else:
        print("[BOOT] Fresh power-on")

    displayio.release_displays()

    try:
        import wifi
        wifi.radio.enabled = False
    except Exception:
        pass

    # I2C bus
    i2c = busio.I2C(microcontroller.pin.GPIO18, microcontroller.pin.GPIO17)

    # Configure IO expander
    while not i2c.try_lock():
        pass
    try:
        io_dir = ((1 << 0) | (1 << BIT_CS) | (1 << 2) | (1 << 3) |
                  (1 << 4) | (1 << BIT_GPS_RESET))
        i2c.writeto(IOEXP, bytes([REG_IO_DIR, io_dir]))
        i2c.writeto(IOEXP, bytes([REG_OUT_HIZ, 0x00]))
        i2c.writeto(IOEXP, bytes([REG_OUT_SET,
                                  (1 << BIT_CS) | (1 << BIT_GPS_RESET)]))
        i2c.writeto(IOEXP, bytes([0x0D, (1 << BIT_CHRG_STATUS)]))  # pull-up select
        i2c.writeto(IOEXP, bytes([REG_PULL_ENABLE, (1 << BIT_CHRG_STATUS)]))
    finally:
        i2c.unlock()

    # Backlight dim during acquisition
    from benchmoto_g1_display import Backlight, read_vbat, charge_state
    bl = Backlight()
    bl.brightness = 0.3
    print("[BOOT] Backlight dim — acquiring GPS")

    # Battery check. This one-shot uses the bench-validated 64/400 sampling --
    # blocking is free here because the display is not running yet.
    vbat = read_vbat()
    print("[BOOT] VBAT: {:.2f}V".format(vbat))

    # Build the held-open sampler NOW, while the dot clock is still stopped, so
    # its one-time glitch burn costs nothing. Then cross-check it against the
    # validated one-shot above: if these two disagree by much, the assumption
    # that the glitch is init-only is wrong and the steady-state reads are
    # biased. Printing both makes that visible instead of silent.
    from benchmoto_g1_display import VBatSampler
    vbat_sampler = VBatSampler(samples=BATT_SAMPLES)
    vbat_held = vbat_sampler.read()
    print("[BOOT] VBAT held-open: {:.3f}V  one-shot: {:.3f}V  delta {:+.3f}V".format(
        vbat_held, vbat, vbat_held - vbat))

    if vbat < LOW_BATT_V:
        print("[PWR] LOW BATTERY — sleeping")
        vbat_sampler.deinit()
        bl.off()
        bl.deinit()
        shutdown_to_deep_sleep(i2c)
        return

    # --- Phase 1: GPS quiet acquisition ---
    from g1_validation import GPSParser
    import digitalio

    gps = GPSParser(microcontroller.pin.GPIO38, microcontroller.pin.GPIO39)
    btn = digitalio.DigitalInOut(microcontroller.pin.GPIO0)
    btn.direction = digitalio.Direction.INPUT
    btn.pull = digitalio.Pull.UP
    _btn_l = digitalio.DigitalInOut(microcontroller.pin.GPIO40)
    _btn_l.direction = digitalio.Direction.INPUT
    _btn_l.pull = digitalio.Pull.UP
    show_splash(i2c, bl, (btn, _btn_l))
    bl.brightness = 0.3     # dim glow while acquiring

    if gps._uart is not None:
        print("[GPS] Acquiring (display off)...")
        start = time.monotonic()
        next_drain = start
        good_since = None
        press_start_acq = None

        while True:
            now = time.monotonic()
            elapsed = now - start

            if elapsed >= ACQUIRE_TIMEOUT_S:
                print("[GPS] Timeout — proceeding")
                break

            if now >= next_drain:
                next_drain = now + (1.0 / GPS_DRAIN_HZ)
                gps.update()

                if gps.fix and gps.sats_used >= ACQUIRE_MIN_SATS:
                    if good_since is None:
                        good_since = now
                        print("[GPS] {} sats — holding {}s...".format(
                            gps.sats_used, ACQUIRE_HOLD_S))
                    elif (now - good_since) >= ACQUIRE_HOLD_S:
                        print("[GPS] READY at t+{:.0f}s".format(elapsed))
                        break
                else:
                    if good_since is not None:
                        print("[GPS] Dropped — resetting hold")
                    good_since = None

            # Shutdown during acquisition: both buttons held.
            if not btn.value and not _btn_l.value:
                if press_start_acq is None:
                    press_start_acq = now
                elif now - press_start_acq >= SHUTDOWN_BOTH_S:
                    btn.deinit()
                    _btn_l.deinit()
                    vbat_sampler.deinit()
                    bl.deinit()
                    shutdown_to_deep_sleep(i2c, gps)
                    return
            else:
                press_start_acq = None
            time.sleep(0.02)

    btn.deinit()
    _btn_l.deinit()

    # --- Phase 2: Display ON + Gauge UI ---
    print("[DISP] Bringing up display...")
    display, _base_group = bring_up_display(i2c)
    bl.full()

    # Build pages
    from gauge_pages import (
        SpeedPage, CompassPage, TripPage, ClockPage,
        GPSPage, PageManager, UnitSystem,
    )

    # --- NVM: restore persisted state ---
    g1_persist.ensure_initialized()
    # Deferred mode: setters update a RAM copy; save_all() flushes.
    g1_persist.defer_writes(True)

    saved_unit = g1_persist.get_unit_system()
    units = UnitSystem(saved_unit)
    saved_page = g1_persist.get_last_page()
    saved_utc = g1_persist.get_utc_offset()
    print("[NVM] units={}, page={}, utc_offset={}".format(
        saved_unit, saved_page, saved_utc))

    # AltitudePage merged into CompassPage (now "Altitude & Heading") — GPS
    # elevation + heading on one face, per the mock. Baro pressure/temp dropped
    # (self-heating made temp useless; GPS elevation replaces baro altitude).
    pages = [
        SpeedPage(units),
        CompassPage(units),
        TripPage(units),
        ClockPage(utc_offset=saved_utc),
        GPSPage(),
    ]
    # Build every page now, while the heap is unfragmented. Pages used to
    # build on first visit; the compass needs one contiguous 230 KB block,
    # and after a while on other pages no free piece was big enough
    # (MemoryError on the Speed -> Compass switch, 2026-12-26, with
    # ~3.9 MB free in total).
    gc.collect()
    for _p in pages:
        _p.group
    gc.collect()
    print("[MEM] pages built, free {} bytes".format(gc.mem_free()))
    pm = PageManager(display, pages)
    r_start = l_start = both_start = None   # button press state
    r_handled = l_handled = False
    if saved_page < len(pages):
        pm.set_page(saved_page)

    state = GaugeState()
    state.trip_start_time = time.monotonic()
    state._i2c = i2c  # Shared I2C ref for subsystems (e.g. mag cal)
    state._display = display  # For manual refresh during blocking operations

    # Restore trip data from NVM
    _td, _tt, _tms, _teg = g1_persist.get_trip()
    state.trip_distance_m = _td
    state.trip_time_s = int(_tt)
    state.trip_max_speed = _tms
    state.trip_elevation_gain = _teg
    if _td > 0 or _tt > 0:
        print("[NVM] Trip restored: {:.0f}m, {}s, max {:.1f} km/h".format(
            _td, _tt, _tms))

    # Init sensors
    from g1_validation import LIS3MDL, BMP388Sensor

    # Apply stored magnetometer calibration before first read.
    # get_mag_cal now returns (x, y, z); z is None for legacy 2-axis cal, in
    # which case set_hard_iron_cal leaves CAL_OFFSET_Z at its class default.
    _mag_cal = g1_persist.get_mag_cal()
    if _mag_cal is not None:
        LIS3MDL.set_hard_iron_cal(_mag_cal[0], _mag_cal[1], _mag_cal[2])
        print("[NVM] Mag cal loaded: X={:.3f} Y={:.3f} Z={}".format(
            _mag_cal[0], _mag_cal[1],
            "{:.3f}".format(_mag_cal[2]) if _mag_cal[2] is not None else "default"))

    mag = LIS3MDL(i2c)
    baro = BMP388Sensor(i2c)
    state.mag_available = mag.ok

    print("[RUN] Gauge UI active — {} pages".format(len(pages)))

    # --- Main loop ---
    btn = digitalio.DigitalInOut(microcontroller.pin.GPIO0)
    btn.direction = digitalio.Direction.INPUT
    btn.pull = digitalio.Pull.UP

    # LEFT button (IO40) = enter GPS soak, USB only. Confirmed LEFT by
    # val_buttons.py's BUTTONS table; it has a 10k pull-up + 100nF debounce cap.
    # NOTE: gpio_mapping.csv is stale on buttons/backlight -- do not use it as
    # the source here. On Rev2 the old IO43 "right" button is KEEP (power latch).
    btn_left = digitalio.DigitalInOut(microcontroller.pin.GPIO40)
    btn_left.direction = digitalio.Direction.INPUT
    btn_left.pull = digitalio.Pull.UP

    next_gps_drain = time.monotonic()
    next_display = time.monotonic()
    next_batt = time.monotonic() + LOW_BATT_CHECK_S
    next_batt_sample = time.monotonic()  # sample immediately on entry
    next_trip_save = time.monotonic() + TRIP_SAVE_INTERVAL_S
    global _last_trip_sig
    _last_trip_sig = _trip_sig(state)  # what NVM already holds
    was_moving = False
    stopped_since = None
    trip_last_pos = None
    trip_last_time = None   # monotonic time of last accepted position sample
    trip_pending_m = 0.0    # distance held while the motion gate confirms
    trip_pending_s = 0.0
    trip_last_alt = None

    # Auto-sleep: monotonic time of last "meaningful activity" (movement above
    # the speed dead-zone, or any button press). Reset on either; used to drive
    # the two-stage inactivity timeout.
    last_active = time.monotonic()

    # USB hot-plug re-enumeration watcher state.
    # Seed prev_p5 with the CURRENT P5 level so a board that powered on already
    # plugged in does NOT immediately reload -- we only act on a fresh
    # LOW->HIGH transition observed while running.
    from benchmoto_g1_display import _read_ioexp_inputs
    try:
        _ins0 = _read_ioexp_inputs(i2c)
        usb_prev_high = bool((_ins0 >> BIT_USB_DETECT) & 1)
    except Exception:
        usb_prev_high = False
    usb_edge_since = None  # monotonic time P5 was first seen HIGH after being LOW
    next_usb_poll = time.monotonic()
    print("[USB] re-enum watcher: enabled={}, boot P5={}".format(
        USB_REENUM_ENABLED, "HIGH" if usb_prev_high else "LOW"))

    while True:
        now = time.monotonic()

        # --- GPS drain ---
        if now >= next_gps_drain:
            next_gps_drain = now + (1.0 / GPS_DRAIN_HZ)
            gps.update()

            # Update state from GPS
            state.gps_fix = gps.fix
            state.sats_used = gps.sats_used
            state.hdop = gps.hdop
            state.latitude = gps.latitude
            state.longitude = gps.longitude
            state.altitude_gps = gps.altitude_m
            state.date_raw = gps.date_raw
            state.utc_time = gps.utc_time

            # Speed from RMC (knots → km/h conversion done in parser).
            # Reject absurd samples: a corrupt RMC sentence (e.g. mid-reload
            # UART garbage) can parse into a huge speed and spike the needle to
            # "through the roof". Anything over SPEED_SANITY_MAX_KMH is a
            # glitch, not a vehicle speed -- ignore it and hold the last value.
            if gps.speed_kmh <= SPEED_SANITY_MAX_KMH:
                state.speed_kmh = gps.speed_kmh
                state.speed_smoothed += (
                    state.speed_kmh - state.speed_smoothed) * SPEED_SMOOTHING
            else:
                print("[GPS] rejected absurd speed {:.0f} km/h (glitch)".format(
                    gps.speed_kmh))

            # Dead-zone: clamp to zero when below GPS noise floor.
            # GPS receivers report phantom 1-5 km/h drift speed at rest from
            # position jitter between fixes. On a 0-200 km/h dial this is
            # visible (each km/h = 1.2° of needle travel). Clamp to zero when
            # the smoothed speed is below the noise threshold.
            if state.speed_smoothed < SPEED_ZERO_THRESHOLD:
                state.speed_smoothed = 0.0
            moving_ok, moving_pending = update_motion_gate(state, now)
            if moving_ok:
                # Confirmed movement resets the auto-sleep inactivity clock.
                last_active = now

            # Heading from GPS course over ground
            state.heading_gps = gps.course

            # Trip accumulation — movement-gated + per-sample sanity clamp.
            # See the TRIP_* constants for the two bugs this guards against
            # (at-rest creep and garbage-fix explosion).
            if gps.fix and gps.latitude and gps.longitude:
                if trip_last_pos is not None and trip_last_time is not None:
                    dt = now - trip_last_time
                    dlat = (gps.latitude - trip_last_pos[0]) * 111320.0
                    dlon = ((gps.longitude - trip_last_pos[1]) *
                            111320.0 * math.cos(math.radians(gps.latitude)))
                    dist = math.sqrt(dlat * dlat + dlon * dlon)

                    max_plausible = TRIP_MAX_SPEED_MPS * dt

                    if dt > TRIP_GAP_S:
                        # Time gap too large to trust a straight-line distance
                        # (soak/resume, stall). Reseed without accumulating.
                        pass
                    elif dist > max_plausible:
                        # Physically impossible jump for the elapsed time -> a
                        # glitch/garbage fix. Reject (this is the explosion fix).
                        print("[TRIP] rejected {:.0f}m jump in {:.2f}s (glitch)".format(
                            dist, dt))
                    elif moving_ok and dist > TRIP_MIN_MOVE_M:
                        # Confirmed movement: accrue, plus anything held back
                        # while the gate was confirming.
                        state.trip_distance_m += dist + trip_pending_m
                        state.trip_moving_time_s += dt + trip_pending_s
                        trip_pending_m = trip_pending_s = 0.0
                    elif moving_pending and dist > TRIP_MIN_MOVE_M:
                        # Not confirmed yet: hold it until we know.
                        trip_pending_m += dist
                        trip_pending_s += dt
                if not (moving_ok or moving_pending):
                    trip_pending_m = trip_pending_s = 0.0
                trip_last_pos = (gps.latitude, gps.longitude)
                trip_last_time = now

            # Max speed
            if moving_ok and state.speed_smoothed > state.trip_max_speed:
                state.trip_max_speed = state.speed_smoothed

            # Heading source selection (GPS when moving, mag when stopped)
            update_heading(state)

        # --- USB hot-plug watcher (polled at USB_POLL_HZ) ---
        # Polled faster than the 1 Hz battery sampler because a smart source's
        # initial VBUS window can be short. On a debounced LOW->HIGH edge, force
        # re-enumeration so the host commits to sourcing.
        if USB_REENUM_ENABLED and now >= next_usb_poll:
            next_usb_poll = now + (1.0 / USB_POLL_HZ)
            try:
                _ins = _read_ioexp_inputs(i2c)
                _p5_high = bool((_ins >> BIT_USB_DETECT) & 1)
            except Exception:
                _p5_high = usb_prev_high  # read failed; hold last state

            if _p5_high and not usb_prev_high:
                # Rising edge just observed — start debounce.
                if usb_edge_since is None:
                    usb_edge_since = now
                elif (now - usb_edge_since) >= USB_PLUG_DEBOUNCE_S:
                    # Confirmed plug-in. Persist trip, then force re-enum.
                    print("[USB] plug-in edge on P5 — forcing re-enumeration")
                    try:
                        save_all(state, pm, units, "shutdown")
                    except Exception as e:
                        print("[USB] trip save failed: {!r}".format(e))
                    if USB_REENUM_USE_RESET:
                        microcontroller.reset()
                    else:
                        import supervisor
                        supervisor.reload()
            else:
                # Either P5 went back low, or it settled high without us acting
                # (e.g. booted plugged in). Clear the debounce and track level.
                usb_edge_since = None
                usb_prev_high = _p5_high

        # --- Battery / charge sampling (0.2 Hz, independent of display rate) ---
        # Kept BEFORE the display block so the very first rendered frame already
        # has a real reading instead of showing "---" until the next sample.
        if now >= next_batt_sample:
            next_batt_sample = now + (1.0 / BATT_SAMPLE_HZ)
            # Short, unwarmed read from the held-open ADC.
            state.battery_voltage = vbat_sampler.read()
            state.charging, state.usb_connected = charge_state(i2c, state.battery_voltage)

        # --- Display update ---
        if now >= next_display:
            next_display = now + (1.0 / getattr(pm.current_page, "update_hz", DISPLAY_UPDATE_HZ))

            # Refresh sensors at display rate
            mag.read()
            if mag.ok:
                state.heading_mag = mag.heading
                if not state.mag_available:
                    print("[HDG] mag reads OK")
                state.mag_available = True
            elif state.mag_available:
                print("[HDG] mag read FAILED (heading_mag held)")

            baro.read()
            if baro.ok:
                state.pressure_hpa = baro.pressure
                state.temperature_c = baro.temperature
                # Simple barometric altitude (ISA, sea-level ref)
                state.altitude_baro = 44330.0 * (
                    1.0 - (baro.pressure / 1013.25) ** 0.1903)

            # Trip time (total elapsed since last reset)
            state.trip_time_s = int(now - state.trip_start_time)

            # Max CN0 for GPS stats page
            state.max_cn0 = gps.max_cn0

            # Update active page
            pm.update(state)

            # Manual GC in the dead time after refresh. Next frame isn't due
            # for ~190ms — safe window for the heap walk.
            #gc.collect()

        # --- Battery check ---
        if now >= next_batt:
            next_batt = now + LOW_BATT_CHECK_S
            if state.battery_voltage < LOW_BATT_V:
                print("[PWR] LOW BATTERY — sleeping")
                save_all(state, pm, units, "shutdown")
                btn.deinit()
                btn_left.deinit()
                vbat_sampler.deinit()
                bl.deinit()
                shutdown_to_deep_sleep(i2c, gps)
                return

        # --- Trip save on stop + 30-min backstop (see NVM write policy) ---
        if state.speed_smoothed > 0:
            was_moving = True
            stopped_since = None
        elif was_moving:
            if stopped_since is None:
                stopped_since = now
            elif now - stopped_since >= STOP_SAVE_DELAY_S:
                was_moving = False
                if trip_changed(state):
                    save_all(state, pm, units, "stop")
        if now >= next_trip_save:
            next_trip_save = now + TRIP_SAVE_INTERVAL_S
            if trip_changed(state):
                save_all(state, pm, units, "backstop")

        # --- Auto-sleep on inactivity (two-stage) ---
        # Stage 1 at INACTIVITY_SOAK_S: screen off + soak (peripherals idled).
        # Stage 2 (deep sleep) at a TOTAL idle time that depends on USB:
        # longer leash while charging. Any movement/button already reset
        # last_active above. gps_soak() itself returns early on a button press
        # or USB-state change, which cancels back to the live UI.
        if (now - last_active) >= INACTIVITY_SOAK_S:
            # Stage-2 timeout passed to soak = remaining battery idle budget.
            # On USB the soak holds that countdown while USB is present, so
            # the GPS keeps tracking while charging; it starts on unplug.
            soak_budget = INACTIVITY_SLEEP_BATT_S - INACTIVITY_SOAK_S
            on_usb = state.usb_connected
            if on_usb:
                print("[SLEEP] {:.0f}s idle — stage 1 (soak). On USB: soak "
                      "until unplugged, then deep sleep after {:.0f}s.".format(
                          now - last_active, soak_budget))
            else:
                print("[SLEEP] {:.0f}s idle — stage 1 (soak). Deep sleep in "
                      "{:.0f}s more (batt).".format(now - last_active,
                                                    soak_budget))
            # Persist trip before touching the display (soak releases it).
            save_all(state, pm, units, "shutdown")
            reason = gps_soak(i2c, gps, bl, btn, btn_left,
                              sleep_after_s=soak_budget, usb_hold=on_usb)

            if reason == "sleep_timeout":
                # Stage 2: deep sleep. Trip already saved above; save once more
                # in case soak ran long. shutdown handles all peripheral idle.
                print("[SLEEP] stage 2 — deep sleep")
                save_all(state, pm, units, "shutdown")
                btn.deinit()
                btn_left.deinit()
                vbat_sampler.deinit()
                bl.deinit()
                shutdown_to_deep_sleep(i2c, gps)
                return

            # Otherwise the user cancelled (button) or USB changed — resume UI.
            print("[SLEEP] cancelled ({}) — resuming UI".format(reason))
            display, _base_group = bring_up_display(i2c)
            pm.rebind_display(display)
            state._display = display
            bl.full()
            mag = LIS3MDL(i2c)
            baro = BMP388Sensor(i2c)
            state.mag_available = mag.ok
            now = time.monotonic()
            last_active = now  # fresh interaction resets the idle clock
            next_gps_drain = now
            next_display = now
            next_batt_sample = now
            next_batt = now + LOW_BATT_CHECK_S
            next_trip_save = now + TRIP_SAVE_INTERVAL_S
            continue

        # --- Buttons ---------------------------------------------------
        # Right (IO0):  short = next page, hold 1.5 s = page action.
        # Left (IO40):  short = previous page, hold 1.5 s = GPS soak (USB).
        # Both held SHUTDOWN_BOTH_S = deep sleep. While both are down,
        # neither button's own action fires.
        r_down = not btn.value
        l_down = not btn_left.value
        if r_down or l_down:
            last_active = now  # button activity resets the idle clock
        if r_down and l_down:
            if both_start is None:
                both_start = now
                print("[BTN] both held")
            # Cancel any single-button action for this press.
            r_handled = l_handled = True
            if now - both_start >= SHUTDOWN_BOTH_S:
                print("[PWR] Shutdown (both buttons {:.0f}s)".format(
                    SHUTDOWN_BOTH_S))
                save_all(state, pm, units, "shutdown")
                btn.deinit()
                btn_left.deinit()
                vbat_sampler.deinit()
                bl.deinit()
                shutdown_to_deep_sleep(i2c, gps)
                return
        elif not (r_down or l_down):
            both_start = None

        # Right button
        if r_down:
            if r_start is None:
                r_start = now
                r_handled = False
            elif not r_handled and not l_down and \
                    (now - r_start) * 1000 >= LONG_PRESS_MS:
                print("[BTN] Long press on page '{}'".format(pm.current_page.name))
                pm.on_long_press(state)
                r_handled = True
                # Whatever the action changed (unit toggle, trip reset, mag
                # cal) is flushed inside a short backlight dip, which hides the
                # one-frame slip and reads as press feedback.
                masked_save(bl, state, pm, units, "long-press")
        elif r_start is not None:
            held_ms = (now - r_start) * 1000
            if not r_handled and 50 < held_ms < SHORT_PRESS_MAX_MS:
                switch_page_faded(pm, bl, state, pm.next_page, units)
                next_display = time.monotonic() + (1.0 / getattr(
                    pm.current_page, "update_hz", DISPLAY_UPDATE_HZ))
            r_start = None
            r_handled = False

        # Left button
        if l_down:
            if l_start is None:
                l_start = now
                l_handled = False
            elif not l_handled and not r_down and \
                    (now - l_start) * 1000 >= LONG_PRESS_MS:
                l_handled = True
                # Read USB fresh rather than trusting state.usb_connected,
                # which is only updated at the battery sample rate.
                try:
                    _chg, state.usb_connected = charge_state(i2c, state.battery_voltage)
                except Exception:
                    pass
                if not state.usb_connected:
                    # Gated on USB: a battery-only soak would burn the cell for
                    # a benefit the rider cannot see.
                    print("[SOAK] LEFT held but no USB — ignoring")
                else:
                    reason = gps_soak(i2c, gps, bl, btn, btn_left)
                    # Rebuild the display: the soak released it to stop the
                    # dot clock, so the old object is defunct.
                    print("[SOAK] Resuming ({}), re-initialising display".format(
                        reason))
                    display, _base_group = bring_up_display(i2c)
                    pm.rebind_display(display)
                    state._display = display
                    bl.full()
                    # Re-construct the sensors: their constructors do the full
                    # init, so there is one code path for sensor setup.
                    mag = LIS3MDL(i2c)
                    baro = BMP388Sensor(i2c)
                    state.mag_available = mag.ok
                    # Resync timers so nothing fires in a burst on resume.
                    now = time.monotonic()
                    next_gps_drain = now
                    next_display = now
                    next_batt_sample = now
                    next_batt = now + LOW_BATT_CHECK_S
                    next_trip_save = now + TRIP_SAVE_INTERVAL_S
                    l_start = r_start = both_start = None
                    l_handled = r_handled = False
                    continue
        elif l_start is not None:
            held_ms = (now - l_start) * 1000
            if not l_handled and 50 < held_ms < SHORT_PRESS_MAX_MS:
                switch_page_faded(pm, bl, state, pm.prev_page, units)
                next_display = time.monotonic() + (1.0 / getattr(
                    pm.current_page, "update_hz", DISPLAY_UPDATE_HZ))
            l_start = None
            l_handled = False
        time.sleep(0.01)  # ~100 Hz loop for responsive button + smooth needle


# ---------------------------------------------------------------------------
import math
import sys as _sys
if hasattr(_sys, "implementation") and _sys.implementation.name == "circuitpython":
    main()
    while True:
        time.sleep(1)
