# Maintaining this release repo

This is a **curated public export**, not the working repo. It exists so the published
project contains only what someone needs to build and run a G1 — and so internal
engineering notes stay internal.

## Where everything actually lives

| Artifact | Canonical home | Published where |
|---|---|---|
| Schematic, PCB layout, BOM, gerbers | EasyEDA Pro project (local) | **OSHWLab** |
| Firmware source | `BenchMoto-G1/firmware/` (private repo) | **here**, curated |
| Enclosure CAD | CAD tool (local) | **here** as STL, + Printables |
| Pin map | live schematic (authoritative) | **here** as `hardware/gpio_mapping.csv` |
| Errata / status | `BenchMoto-G1/.kiro/steering/project-context.md` | **here** in README, + OSHWLab description |
| Build/BOM notes | `BenchMoto-G1/hardware/oshwlab_project_draft.md` | **here** in README, + OSHWLab description |
| Session logs, specs, diagnostics, archives | private repo only | **never** |

**Do not develop in this repo.** Change the private repo (or EasyEDA / CAD), then re-export.

## The five things that must stay in sync

### 1. Errata appear in three places
The errata block is duplicated in:
- `README.md` here
- the OSHWLab project description
- `project-context.md` in the private repo (the source of truth)

If a bug is fixed or a new one found, update all three. The private repo is authoritative;
the other two are derived.

### 2. `gpio_mapping.csv` must be regenerated from the schematic, never hand-patched
This file was **materially wrong** for months — it listed BMP280 instead of BMP388, had
the IO43/IO44 pad assignment backwards, showed a pull-up where a pull-down had been
fitted, called GPIO0 the "BOOT button" after it became a user button, and had no KEEP
entry at all. It is the file a firmware developer trusts most, so a stale copy is worse
than none.

Regenerate it from a live schematic trace (EasyEDA MCP bridge: dump U8's pins and nets)
whenever the schematic changes. Note the pad-vs-GPIO trap: **pad 36 = GPIO44, pad 37 =
GPIO43**, per Espressif's out-of-order numbering.

### 3. Firmware here is a snapshot — verify it's the version that actually runs
`code.py` here is a copy of `firmware/code_gauge.py` from the private repo. Seven modules
plus two dial bitmaps, derived from the real import graph:

```
code.py  benchmoto_g1_display.py  g1_validation.py
gauge_pages.py  gauge_renderer.py  g1_persist.py  g1_time.py
dials/speed_mph.bmp  dials/speed_kmh.bmp
```

Deliberately excluded: `g1_common_init.py` (belongs to the older validation firmware, not
imported by the gauge stack) and `hybrid_gauge_pages.py` (the parked hybrid line).

⚠ **Dial variant to confirm.** `gauge_pages.py` loads `dials/speed_{mph,kmh}.bmp`. This
export uses the `*_device.bmp` source files, which is what the displayio mainline expects.
The private repo's `deploy_firmware.sh` currently copies the `*_canvas.bmp` variants
instead (8-colour palette, built for the parked hybrid line) — those still render but with
a degraded dial. Check which the board is really running and make the two agree.

### 4. STL filenames — fix the typo upstream
The private repo has `BenchMoto-G1_user_buton.stl` (missing an `n`). This export renames it
to `user_button.stl` on copy. **Fix it in CAD and re-export**, otherwise every future export
needs the same manual rename.

### 5. Cross-links — four documents point at each other
- README here → OSHWLab project, Printables, YouTube
- OSHWLab description → GitHub repo, Printables, YouTube
- YouTube description → OSHWLab, GitHub, Printables
- README licence section → GitHub repo as the CERN-OHL-S **Source Location**

Placeholders still to fill once the URLs exist: `https://oshwlab.com/jlcnak2a/project_sgxgcnrl`,
`https://www.printables.com/model/1841998`, `https://github.com/tolerancestack/benchmoto-g1`.

## Re-exporting

There is no script yet — it's a handful of `cp` commands. If you automate it, note the
macOS trap that bit us: **`benchmoto-g1` and `BenchMoto-G1` are the same directory** on a
case-insensitive filesystem. An export path that differs from the source only by case will
silently copy files into the source repo. Verify distinct inodes (`ls -di`) before copying.

## Open items before the design is "done"

- **Erratum 2 (Q3 S/D swap) is unvalidated.** Bench test on the first board built from the
  corrected files: battery only, no USB — confirm it (a) stays off at battery insert,
  (b) powers on via button, (c) powers off on long-press and *stays* off 30+ seconds.
- **Rev3 candidates for moving KEEP off GPIO43:** GPIO13 (R0) or GPIO4 (B0), the RGB LSBs
  that RGB565 already drops. Both are RTC-capable, which GPIO43 is not. Requires a firmware
  change, so only do it where hardware and firmware can be validated together.
- **Add the Source Location to the Rev3 silkscreen** — CERN-OHL-S §4 asks for it on the
  product where practicable. Rev2 has no URL on the board.
- **Tilt-compensated heading** needs an accelerometer; the mount magnets saturate the
  magnetometer's Z axis, so heading is X/Y-plane only and degrades with tilt.
