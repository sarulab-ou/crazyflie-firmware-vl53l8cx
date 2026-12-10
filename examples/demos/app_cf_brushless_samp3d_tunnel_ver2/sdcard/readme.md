# microSD card config — samp3d_tunnel_ver2

Copy `config.txt` to the **root** of the microSD card, keeping the name
`config.txt` exactly. The logger now accepts up to 128 variables per stream.

Changes from ver1's config:
- **fixedFrequency** (50 Hz):
  - `samp3dRng.s0`…`s8`: the range the navigator uses, plane or mean.
    The codes are the same as in ver1: 14000 = out of range, −1 = invalid.
  - `vl53l8cx.s0`…`s8`: the zone mean, for comparison.
  - `samp3dPl.src` / `ok`: bitmasks, bit s = sensor s. `src` = plane distance
    used (after the pair rule); `ok` = planar (before it).
  - `samp3dPl.nFit` / `calcUs`: fits this tick and their time in µs.
  - `samp3dPl.pl0/1/2/5/6/7`: planarity of the horizontal sensors (−1 = no
    plane). Use these to tune `samp3dPl.plEps`.
  - Dropped, constant in ver2: `navMode`, `alignOn`, `vbLatch`, `vSeen`,
    `vzCmd`, `zcErr`. Also dropped: `samp3dRng.s9`/`s10`, which the deck
    driver does not read (`vl53l8cx_NUM_SENSORS` = 9).
- **pose:** `samp3d.zMaxHit` was added (1 = landed because of the height ceiling).
  `rDown` and `shaftPhase` were dropped. `rUp` is kept: it shows
  what s8 sees through the transparent ceiling.
- **flow:** `downFb` was dropped.
- The buffer was raised to 8192 bytes for the extra variables.
