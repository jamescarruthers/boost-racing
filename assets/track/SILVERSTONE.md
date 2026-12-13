# Silverstone 1996 — decoded GP2 track export

Silverstone is `GP2/CIRCUITS/F1CT08.DAT` in this installation. The 16-circuit
name table in the executable lists Silverstone as circuit 8, and the decoded
centerline matches the 1996 Silverstone layout (long straights plus the
Maggotts/Becketts/Club infield complex).

## Files

| File | Contents |
|---|---|
| `silverstone.json` | Full export: 1037 segments with X/Y/Z, heading, curvature, distances, raw segment words and raw bytes. |
| `silverstone_centerline.json` | Compact export: metadata plus X/Y/Z, heading, curvature and distance per segment. |
| `silverstone.csv` | Spreadsheet-friendly table of the compact data plus selected raw fields. |
| `silverstone.obj` | Wavefront OBJ: centerline line object and an approximate constant-width road ribbon. |
| `silverstone_segments.bin` | Raw 1037 × 0x6C-byte segment array from the game's parser. |
| `silverstone_map.png` | Top-down map with start marker and direction arrows. |
| `../silverstone.html` | Self-contained three.js viewer: road ribbon, terrain, start line and an auto-driving car. |
| `silverstone_threejs_preview.png` | Chase-camera screenshot of the three.js viewer. |

## Coordinates and units

- `x`, `y`, `z` are the 16-bit world fields at segment offsets `+0x04`, `+0x06`, `+0x08`.
- `y` is elevation; `x`/`z` form the ground plane.
- The track is 132,604 raw units long. Using the 1996 Silverstone length of
  5,890 m gives **≈22.51 raw units per metre** (≈4.44 cm per unit).
- Each segment is 128 raw units ≈ **5.69 m**.
- `heading_rad = atan2(dz, dx)`, degrees are provided as well.
- `curvature_per_unit` is the signed heading change per raw unit; multiply by
  `22.5135` for an approximate curvature in 1/m.
- Segment 0 is the start/finish point. `distance_units` accumulates from there.

## Raw fields

The segment structure is 0x6C bytes. The export preserves every 16-bit word in
`words_u16` and `words_i16`, and selected fields in `fields`:

- `field_10`, `field_1c`, `field_24`, `field_2c` — likely width/edge/geometry fields; physical meaning is not fully mapped.
- `grip_1e` — Q14-style surface/grip value (`0x4000` = 1.0).
- `flags_28` — segment flags.
- `bank_or_speed_2a` — signed value used by the AI speed planner.
- `slope_2e` — slope/offset value.
- `base_half_width` — base road half-width from segment `+0x60` (1728 units on Silverstone).
- `current_half_width` — half-width after the track-width commands, from segment `+0x62` (1728–3785 units).

The road ribbon in the OBJ uses a constant half-width of 100 raw units
(≈4.44 m, ~8.9 m total). Regenerate with a different width if needed:

```bash
python3 analysis/export_track.py \
  --bin analysis/decoded_tracks/F1CT08.bin \
  --name Silverstone --source GP2/CIRCUITS/F1CT08.DAT \
  --real-length-m 5890 --half-width 100 \
  --out-prefix analysis/silverstone
```

## three.js viewer

`silverstone.html` (repo root) is a single-file three.js page built from
`silverstone_centerline.json`. It needs no server: open the file directly in a
browser. three.js is loaded from jsDelivr, so the first load needs internet.

Controls:

- drag to orbit, scroll to zoom
- **Pause** / **Reset**, `Space` to pause
- **Chase camera** follows the car
- **Elevation** scales the Y axis; the default `×0.10` keeps the 195 m raw
  height span at a plausible ~20 m
- URL options: `?chase=1`, `?elev=0.2`, `?pause=1`, `?terrain=0`

The road width is not fixed: the page reads GP2's built segment half-widths
(`+0x60` base, `+0x62` after the 0x85/0xb4/0xb5 width commands). Silverstone's
base is 1728 units ≈ 7.70 m half-width (15.4 m wide); the right-side width
command at the hairpin exit raises it to 3785 units ≈ 16.9 m, giving a visibly
wider exit. The ribbon uses the mean of the two sides so it stays centred; the
game itself shifts the centreline when only one side changes.

The car is a simple three.js model, not a GP2 mesh. It follows the centreline
using curvature-based target speeds (28 m/s² lateral, 34 m/s² braking,
306 km/h top speed). The terrain is generated from the track's own Y values so
the road sits on the landscape instead of floating.

Catch fencing is only used on the outside of proper corners, set back behind a
gravel trap rather than fixed to the armco. The default camera and minimap keep
GP2's coordinate handedness (start straight north, Copse a right-hander), so
the circuit reads in the real direction.

To rebuild after changing the track export:

```bash
python3 analysis/export_track.py --bin analysis/decoded_tracks/F1CT08.bin \
  --name Silverstone --source GP2/CIRCUITS/F1CT08.DAT --real-length-m 5890 \
  --out-prefix analysis/silverstone
python3 analysis/build_threejs_page.py
```

## Regenerating from the game files

```bash
python3 analysis/run_track_parser.py GP2/CIRCUITS/F1CT08.DAT analysis/decoded_tracks/F1CT08.bin
python3 analysis/export_track.py --bin analysis/decoded_tracks/F1CT08.bin \
  --name Silverstone --source GP2/CIRCUITS/F1CT08.DAT --real-length-m 5890 \
  --out-prefix analysis/silverstone
```

The first command executes the game's own track builder under Unicorn; the
second computes headings, curvature, distances and writes JSON/CSV/OBJ.
