# BenchMoto G1

Open-source GPS instrument in a 63mm round puck. ESP32-S3, 2.1" sunlight-readable
480×480 display, GPS, barometer, magnetometer. Battery powered, magnetic tank mount.
Runs CircuitPython.

**▶ Demo video:** https://youtu.be/VcNuyWUoykA
**▶ Build video:** https://youtu.be/1qd5mH86OAs

**PCB design files (schematic, PCB, BOM, gerbers):** https://oshwlab.com/jlcnak2a/project_sgxgcnrl
**Enclosure on Printables:** https://www.printables.com/model/1841998

---

## What's in this repo

This repo holds the **firmware** and the **enclosure STLs**. The PCBA design lives on
OSHWLab (link above), which is the canonical source for the schematic, PCB layout, BOM
and gerbers — always current, and viewable without EasyEDA installed.

```
firmware/           CircuitPython firmware (MIT)
  code.py           entry point — deploy to CIRCUITPY as code.py
  benchmoto_g1_display.py   display init, backlight, VBAT sampler, IO expander
  g1_validation.py  GPSParser, LIS3MDL, BMP388 drivers
  gauge_pages.py    the five UI pages
  gauge_renderer.py dial / needle / readout primitives
  g1_persist.py     NVM persistence (units, trip, mag cal)
  g1_time.py        GPS UTC -> local time with US daylight saving
  g1_font.py        antialiased text (Barlow) for the text pages
  fonts/            Barlow Semi Condensed Bold glyph sheets (SIL OFL, see fonts/OFL.txt)
  dials/            dial, compass card, clock face and splash bitmaps (swap to restyle)
hardware/
  gpio_mapping.csv  authoritative pin map — read this before writing firmware
  3D/               enclosure STLs
```

## Building one

**PCBA** — order from the OSHWLab project. Single-sided SMT, 4-layer, round.

**Non-PCBA parts:**

| Part | Qty | Spec | Source |
|---|---|---|---|
| Display | 1 | Newhaven NHD-2.1-480480AF-ASXP | [Digi-Key 25724289](https://www.digikey.com/en/products/detail/newhaven-display-intl/NHD-2-1-480480AF-ASXP/25724289) |
| GPS antenna | 1 | Adafruit 2461 — 15mm passive ceramic patch, uFL | [Digi-Key 7807991](https://www.digikey.com/en/products/detail/adafruit-industries-llc/2461/7807991) |
| Battery | 1 | 103450 1S LiPo, 2000mAh | [Amazon](https://a.co/d/00aRtDlt) |
| Heat-set inserts | 6 | M2 × 3L × 3.2mm OD brass | [AliExpress](https://www.aliexpress.us/item/3256806651793931.html) |
| SHCS | 4 | M2 × 16mm | [Amazon kit](https://www.amazon.com/dp/B0DCKCN2WM) |
| SHCS | 2 | M2 × 6mm | same kit |
| Flat washer | 2 | M2 | same kit |
| Magnets | 3 | 8mm dia × 3mm neodymium disc | [Amazon](https://a.co/d/0ed6jJsc) |

**Printed parts:**

| STL | Material | Qty |
|---|---|---|
| `chassis` | PLA or similar rigid | 1 |
| `bezel` | PLA or similar rigid | 1 |
| `display_spacer` | PLA or similar rigid | 1 |
| `foot` | **TPU** | 3 |
| `user_button` | **TPU** | 2 |

Use the **15mm** patch antenna (Adafruit 2461), not the 9mm (2460) — the 9mm was tested
on this design and contributed essentially nothing (1–2 satellites vs ~20). Mount the
patch with its radiating face toward the horizon; on a forward-tilted tank mount that
actually aims it at the sky and keeps it away from the ESP32's own antenna.

Printed in PLA here. If your bike lives in the sun, use **PETG or ASA** for the rigid
parts — a black enclosure on a steel tank can approach PLA's glass transition (~60 °C)
and creep under magnet load and screw tension.

## Flashing

The G1 uses the same ESP32-S3-WROOM-1-N16R8 module as the Adafruit Qualia S3 RGB666,
so it runs **stock CircuitPython** — no custom build.

1. Flash the **Adafruit Qualia S3 RGB666** CircuitPython build, **11.0.1 or later**, from
   circuitpython.org. To enter ROM download mode: hold the button through an EN reset.
   (10.x works but the display shifts on every redraw; see erratum 4.)
2. Install the two required libraries from the **11.x-mpy** bundle:
   - `lib/adafruit_display_text/`
   - `lib/adafruit_ticks.mpy`
3. Copy everything from `firmware/` to the CIRCUITPY root, including `dials/` and `fonts/`.
   `code.py` is the entry point.

`adafruit_display_text` is **not** frozen into the build, and it needs `adafruit_ticks`
alongside it. If either is missing the firmware prints its init lines and then dies
before the backlight comes on — a silent dark screen.

### If you write your own firmware

- **`board.*` pins do NOT match this board.** GPIO was remapped for a round PCB. Use
  `microcontroller.pin.GPIOxx` explicitly and check `hardware/gpio_mapping.csv`.
  (`board.SDA` resolves to a pin used here for battery sense.)
- The dot-clock framebuffer needs **RGB565 (5/6/5)** pin counts, not 6/6/6. The two
  dropped colour LSBs (GPIO4, GPIO13) must be **driven low** — the ST7701S has internal
  pull-ups, so a floating LSB adds a constant +1 to blue and red.
- Pad 36 is **GPIO44** and pad 37 is **GPIO43**. Espressif numbers them out of order.
  This has caused real confusion; trust the CSV.
- **`print()` can freeze the board after a USB unplug.** Once a host has opened the
  serial console, CircuitPython keeps treating it as connected (the ESP32-S3 can't detect
  the unplug), and `print()` blocks when the 1 KB output buffer fills
  ([CircuitPython #10814](https://github.com/adafruit/circuitpython/issues/10814)).
  `code.py` replaces `print` with a version that drops output when more than 256 bytes
  are waiting. Do the same in your own firmware.

## Using it

**Startup.** The BenchMoto logo fades in and out, then a notice says the screen will stay
dark while the GPS finds satellites. The screen then stays dark or dim for 10 seconds to a
few minutes while the GPS gets a fix, because the display's pixel clock blocks GPS
acquisition (erratum 1). After 7 minutes without a fix the UI comes up anyway. Either
button skips the logo.

**Pages:** speed, altitude and heading (a rotating compass card under a fixed arrow),
trip, clock (analog hands or digital), GPS diagnostics.

**Buttons:**

| Button | Short press | Hold 1.5 s |
|---|---|---|
| Right (IO0) | Next page | Page action (below) |
| Left (IO40) | Previous page | GPS soak, on USB only |
| Both, held 3 s | Shut down to deep sleep; the right button wakes it | |

Page actions on a right-button hold: Speed toggles mph / km/h; Altitude & Heading starts
compass calibration (tumble the gauge in all directions for 20 s); Trip resets the trip;
Clock switches between analog and digital (remembered across reboots).

**GPS soak:** the screen goes dark with a dim glow while the GPS keeps tracking satellites
and refreshing its orbit data. Any button press, or unplugging, brings the screen back.

**Auto-sleep.** After 5 minutes with no movement or button press, the gauge soaks the
same way. On battery it then goes to deep sleep 10 minutes later. On USB it keeps
soaking until unplugged, then sleeps 10 minutes after that. The GPS module saves its
orbit data to its own flash during soak and at shutdown, so even a battery pull gives a
quick restart.

**Heading source.** Stopped, the heading comes from the magnetometer (flat only; there
is no tilt compensation). Once you are moving at 5 km/h or more for 4 seconds with a GPS
fix, it switches to GPS course. A green heading number means a compass calibration is
stored.

## Known issues and errata

Published openly. None of these stop the device working as shown in the demo.

**1. Slow startup — 10 to 30 seconds unresponsive.** The display's 18 MHz dot clock jams
GPS nav-data *demodulation*: the receiver tracks satellites at full strength but cannot
decode a fix while the screen is live. Isolated to the clock edge itself — a solid black
fill with no data toggling still blocks it — so no content choice helps. The firmware
therefore acquires the fix with the framebuffer released and only then brings the display
up. The fix holds fine once the display is on. Cost: the screen is dark or dim and the
device ignores input for upwards of 10 seconds, in practice up to about 30. It looks like
a dead board if you aren't expecting it.

**2. No hardware OFF on the fabricated Rev2 — fixed in the OSHWLab schematic, NOT yet
validated.** The latch MOSFET (Q3, AO3401A) had source and drain reversed. A P-channel
MOSFET's body diode conducts drain-to-source, so the reversal pointed it from the input
node straight at the system rail: the battery reached the load regardless of the gate. No
true off state — the assembled unit is powered down by unplugging USB or disconnecting the
battery. The published schematic contains the correction (a single S/D swap, which also
makes the gate pull-up correctly gate-to-source). **It requires no firmware change**, but
it has never been fabricated or bench-tested. Treat it as schematic-verified only.

**3. Latch hold pin is on GPIO43 (U0TXD) — accepted risk.** GPIO43's default function is
UART0 TX, which the ROM bootloader drives high every boot. With Q3 corrected this is
mostly benign — the MCU is unpowered until the button is pressed, so the latch can't
self-assert, and the ROM driving TXD0 high early actually helps *hold* the latch after a
press. Residual risks: a shutdown race (if the MCU browns out and the ROM restarts while
the rail is still decaying, TXD0 goes high again and can re-latch), and the pin reverting
to UART if UART0 is re-initialised. It was left in place deliberately — the board is
GPIO-full (the only unconnected module pads are the in-package PSRAM lines), so moving it
would mean sacrificing an existing function *and* changing firmware, i.e. shipping two
unvalidated changes at once. One documented erratum is the better trade.

**4. Display glitch on NVM writes — root-caused, worked around in firmware.** The panel
has no memory, so the LCD DMA re-reads the framebuffer from PSRAM ~60×/s. On the ESP32-S3,
CircuitPython implements every `microcontroller.nvm` write (even one byte) as an 8 KB
flash erase and rewrite, which takes ~80 ms. Flash access disables the cache, which also
blocks PSRAM, so the DMA starves and the panel slips one frame. Periodic trip saves and
last-page saves were the "occasional twitch". `g1_persist` now has a deferred-write mode:
settings change in RAM and are written in one flush at moments you can't see — inside the
dark part of a page transition, inside a short backlight dip after a long press, a few
seconds after coming to a stop, and at sleep/shutdown — with a 30-minute backstop while
moving. Expect one single-frame glitch at a stop or on the backstop; nothing else.

**Two more display fixes need CircuitPython 11.0.1.** On 10.x every redraw of moving
content shifted the picture horizontally; upstream PR #11522 (bounce buffers) fixes it,
and the firmware is back on the 18 MHz pixel clock. On 11.x, displayio is drawn by LVGL,
which at `rotation = 0` paints changed areas layer by layer into the framebuffer the panel
is reading, so a moving needle briefly loses pieces. The firmware sets
`display.rotation = 180`, where LVGL renders into a stripe buffer and copies the finished
result, and flips the panel 180° in the ST7701S (SDIR SS bit + MADCTL ML bit) so the
picture stays upright. See CircuitPython issue #12094.

**5. Clock time zone.** The clock applies the US daylight-saving rule to a standard-time
offset stored in NVM (default US Central, UTC−6). There is no on-device time-zone setting
yet; change the default in `g1_persist.init_defaults()`. Outside the US, or in Arizona,
the DST rule is wrong for you — pass `dst=False` to `g1_time.local_time()` in `ClockPage.update()`.

**Also:** standby current on Rev2 is not fully characterised. An early bench reading of
deep sleep was ~40 mA, attributed to the ESP32-S3's LCD peripheral power domain not gating
once the dot-clock framebuffer has been used, but in real use a unit left unused for a
couple of weeks still boots with charge left, which implies a few mA at most on the
2000 mAh cell. With no true off state (erratum 2) it still drains slowly, so charge it
periodically if it sits. Once erratum 2's fix is built, deep sleep will likely become a
true power-off instead, since GPIO43 is not RTC-capable and won't hold the latch through
sleep. That is good for drain, but a button press becomes a full reboot; the GPS restarts
from the orbit data it saved to its own flash rather than from scratch.

## Licensing

- **Hardware** (enclosure STLs, hardware documentation): **CERN-OHL-S v2**, strongly
  reciprocal. See `LICENSE`.
- **Firmware**: **MIT**. See `firmware/LICENSE`.

Copyright 2026 tolerancestack.

This project describes Open Hardware licensed under CERN-OHL-S v2.
Source location: https://github.com/tolerancestack/benchmoto-g1

Per CERN-OHL-S v2 section 4, if you produce hardware based on this source you must, where
practicable, keep the Source Location visible on the external case or documentation of the
product you make.
