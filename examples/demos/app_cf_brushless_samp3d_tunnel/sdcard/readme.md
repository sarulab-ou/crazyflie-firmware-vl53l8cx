# microSD card config — Brushless / vl53l8cx 11-sensor (SAMP-3D)

Copy `config.txt` to the **root** of the microSD card, keeping the name
`config.txt` exactly.

## Two streams, one file

The file format and decoding (`sd_log_to_csv.py`, one CSV per stream) are
the same as in `app_cf_brushless_samp_tunnel`.

**Limit: the usddeck firmware logs at most 20 variables per stream**
(`MAX_USD_LOG_VARIABLES_PER_EVENT`). Extra lines are silently skipped
("out of storage" on the console). Unknown variable names are skipped too,
so after editing this file count the lines under each `on:`.

- **`fixedFrequency`** (50 Hz, exactly 20 variables):
  - the 11 ranges as range-status codes, `samp3dRng.s0`…`s10` (see below).
    The raw `vl53l8cx.sN` values are not logged separately: the codes are
    the raw mm whenever a reading is valid.
  - `range.zrange`: the flow deck's down ToF, mm (the floor used for centering)
  - `samp3d.navMode`: 0 = horizontal, 1 = ASC, 2 = DESC
  - `samp3d.wallMode` / `cornerMode`
  - `samp3d.alignOn`: yaw re-align after a vertical leg
  - `samp3d.vbLatch`: 1 = shaft up ahead, 2 = shaft down ahead
  - `samp3d.vSeen`: fresh vertical sensors, bit0 s8, bit1 s9, bit2 s10
  - `samp3d.vzCmd`: commanded vertical speed
  - `samp3d.zcErr`: m, CoM offset from tunnel mid-height
- **`pose`** (app-triggered every 20 ms loop, 13 variables, 7 free):
  - position and attitude
  - `samp3d.state`: app state, 10 = ADVANCE
  - `vxCmd` / `vyCmd`
  - `floorM`, `rUp` / `rDown`
  - `hdir`

If the console reports dropped data, raise the buffer size on line 2
(e.g. 4096).

### Range-status codes: `samp3dRng.s0` … `s10`

These are the 11 vl53l8cx sensors, encoded by the app from `vl53l8cx.sN`
in the same tick. The navigator never reads them.

| value | meaning |
|---|---|
| 1 … 4000 | valid range, mm (identical to the raw value) |
| **14000** | out of range: raw > 4000 mm (max range + 10000), or raw = 0 (the driver's "no detection") |
| **−1** | invalid: raw < 0, or that sensor is not published by the deck driver |

Compared with logging the raw values, only the exact number of an invalid
(negative) reading and of a reading beyond 4 m is lost.

The deck driver reports "nothing within range" and "sensor not working"
both as 0. A dead sensor therefore also shows **14000**. Separating those
needs the ToF target status from the driver itself.

More navigator variables are available in the `samp3d` log group
(`sideEv`, `nVert`, `deck3d`, `ttc`, `closingRate`, …); `pose` has room
for 7 more.

## Sensor index → physical position (11-sensor board, `vl53l8cx-position.md`)

The md is in a forward-**right**-**down** frame, with +pitch = down. That
was confirmed on hardware: s8 faces up and s9/s10 read the floor.

| index | direction | used for |
|---|---|---|
| s0 | front-left (45°) | fan centering, corner direction, diagonal guard |
| s1 | center | front distance |
| s2 | front-right (45°) | as s0 |
| s3 | front, 30° **down** | floor-opening-ahead anticipation, diagonal guard |
| s4 | front, 30° **up** | shaft-ahead anticipation, diagonal guard |
| s5 | left | lateral centering, safety |
| s6 | right | lateral centering, safety |
| s7 | back | safety, fore-aft centering in shafts |
| s8 | **up** | ceiling, ASC, hand trigger, override, exit |
| s9 | **down**, front (x = +26.5 mm) | floor, DESC, vertical centering |
| s10 | **down**, rear (x = −30 mm) | as s9 (a hole is "open" only when both see it) |
