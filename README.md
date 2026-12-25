# Earth Satellite Orbit Simulation

A real-time 3D orbital mechanics simulation written in C with SDL2 (about
2 900 lines plus two small dependency-free headers). It renders a raycast Earth
lit by the real Sun for the simulated date, eight named satellites spanning the
orbit families, a 24-satellite GPS constellation, coverage footprints, a Mercator
ground-track monitor built from Natural Earth 1:50m geodata, real element sets
(TLE) propagated with SGP4, ground-station pass prediction and Earth-shadow
eclipses. It runs natively and in the browser (WebAssembly).

Browser build: once GitHub Pages is enabled (Settings → Pages → Source:
*GitHub Actions*) it is published at
<https://micomrkaic.github.io/Earth-Satellites/> by `.github/workflows/build.yml`;
the same workflow produces the itch.io zip as a downloadable artifact.

![Simulation screenshot placeholder](screenshot.png)

---

## Features

- **Raycast Earth renderer** — per-pixel sphere with land/ocean distinction,
  polar ice caps, lat/lon grid, atmospheric limb glow. The Sun follows the
  simulated calendar date (declination ±23.4°, so seasons are real) and the Earth
  is rotated by true sidereal time, so day/night, the terminator on the map and
  the HUD UTC clock agree. The simulation starts at the current UTC time.

- **Mercator ground track monitor** (`P`) — full-screen mission-control style
  map built from Natural Earth 1:50m coastlines and country borders. Shows each
  satellite's current sub-satellite point and accumulated ground track history
  with age-based alpha fade. Pressing `P` again returns to the 3D sphere view.

- **Eight named orbit families** simultaneously simulated with verified
  real-world parameters:

  | # | Name | a (km) | e | i | Ω | Notes |
  |---|------|--------|---|---|---|-------|
  | 1 | GEO | 42 164 | 0 | 0° | 0° | Geostationary, equatorial |
  | 2 | GEOSYNC | 42 164 | 0 | 28° | 45° | Inclined geosynchronous, figure-8 ground track |
  | 3 | MOLNIYA | 26 560 | 0.74 | 63.4° | 40° | Apogee over eastern Siberia (~130°E), 12 h period |
  | 4 | ISS | 6 778 | 0 | 51.6° | 45° | ~407 km, 92.5 min period |
  | 5 | POLAR | 7 000 | 0 | 90° | 90° | True polar LEO, 629 km |
  | 6 | MEO/GPS | 26 560 | 0 | 55° | 160° | GPS representative, ~12 h period |
  | 7 | TUNDRA | 42 164 | 0.27 | 63.4° | 180° | Apogee over North America (~90°W) |
  | 8 | SSO | 7 178 | 0 | 98.6° | 130° | Sun-synchronous (node precesses ≈ +0.99°/day with J2), 807 km. Replaced by the first TLE when one is loaded |

- **Full GPS constellation** (`C`) — 24-satellite Walker 24/6/2 configuration:
  6 orbital planes (Ω = 0°–300° in 60° steps), 4 satellites per plane spaced
  90° apart, inter-plane phase offset 30°. All at 20,200 km, i=55°, circular.
  Each plane rendered in a distinct colour. Uses a lightweight struct with no
  trail or ground track history.

- **Coverage footprint circles** (`F`) — for every visible named satellite and
  (when `C` is on) all 24 GPS satellites, draws the boundary of the region
  where the satellite is above 5° elevation. Coverage half-angle is computed
  per satellite from its current altitude, so GEO footprints (~76°) and ISS
  footprints (~16°) are automatically sized correctly. Enabling `C + F`
  together shows the full GPS global coverage mesh.

- **Velocity Verlet integrator** at 20 s physics timestep with adaptive
  sub-stepping near perigee — Molniya perigee uses 8 sub-steps of 2.5 s
  (force change < 0.7% per step). All satellites integrate continuously
  regardless of visibility, so toggling display never causes position jumps.

- **J2 oblateness perturbation** (`J`) — toggleable zonal harmonic
  acceleration; makes SSO precess correctly, LEO nodes regress, and Molniya
  apogee rotate. Uses the equatorial radius 6 378.137 km (the rendering keeps
  the 6 371 km mean radius).

- **TLE import with SGP4** — drop one or more 2- or 3-line element sets on the
  window (browser, or desktop: drop a file or pass it as an argument). Sets are
  validated (line format, checksums, ranges). The first replaces satellite 8
  and its epoch becomes the simulation epoch (Earth angle and Sun are set from
  it); the others appear as catalogue dots. Near-Earth sets (period < 225 min)
  use SGP4 from their own epoch; deep-space sets fall back to Kepler + J2
  because SDP4 is not implemented. See *TLE notes* below.

- **Ground stations and passes** (`T`) — six stations; select a satellite
  (click it) to list its next passes over them within 24 h (time to AOS,
  duration, maximum elevation, 5° mask).

- **Eclipse** — satellites dim in Earth's shadow (cylindrical umbra model); the
  info panel shows `SUN LIT` / `SUN ECLIPSE`.

- **Predicted ground track** (`O`, map view) — dashed track of the selected
  satellite (or all visible ones) for the next two orbits.

- **Shareable state** (browser) — the URL hash holds speed, J2, toggles, view and
  zoom, e.g. `#s=3200&j=1&m=1&t=1&o=1`; copy the address bar to share a view.
  (On itch.io the page runs inside an iframe, so only the Pages build gives a
  copyable address.)

- **Ground track display** (`G`, 3D mode) — sub-satellite point on sphere
  surface with nadir line.

- **Ground track history** (map mode) — 1 500-point ring buffer per satellite
  (~41 h at default sampling). Break sentinels prevent jump lines when
  satellites are re-enabled.

- **Orbit path overlay** — analytically computed Keplerian ellipses at 7 200
  points per orbit (sub-2 px segments at maximum zoom).

- **Fading 3D trails** — 500-point ECI ring buffer, sampled every 5 physics
  steps (~100 s sim time).

- **MP4 video capture** (`V`) — pipes raw RGB24 frames to `ffmpeg`; timestamped
  output file. Works in both 3D and map modes.

- **Full 3D mouse rotation and zoom** — scroll out to see all orbits including
  Tundra/GEO; scroll in to examine LEO details.

- **Embedded 5×7 bitmap font** — no font library dependency.

---

## Requirements

| Dependency | Notes |
|------------|-------|
| GCC ≥ 9 (C17) | or any C17-compliant compiler |
| SDL2 | `libsdl2-dev` on Debian/Ubuntu |
| `sdl2-config` | included with `libsdl2-dev` |
| `libm` | standard math library |
| Python 3 | for `gen_map_data.py` (run once at build time) |
| `ffmpeg` | **optional** — required only for video capture (`V` key) |

---

## Building

```bash
make            # builds ./earth_orbit  (runs gen_map_data.py on first build)
make run        # builds and launches
make check      # unit + integration tests under AddressSanitizer / UBSan
make wasm       # browser build into web/ (needs an activated emsdk)
make zip        # earth_orbit_web.zip for itch.io
make pages      # single-file browser build into docs/ (git-ignored; CI publishes it)
make clean      # removes the binary, tests and web output
make distclean  # also removes map_data.h and the downloaded tarball
```

`make check` runs `tests/test_astro.c` (SGP4 against Vallado's reference case 00005,
GMST, Sun position, TLE parser) and `tests/test_sim.c` (pass prediction against a
1 s brute-force scan, sun-synchronous node precession, TLE hand-off, eclipse geometry).

On the first build, `make` runs `gen_map_data.py` which downloads the
`world-atlas@2.0.2` npm package (~2 MB, cached as `world-atlas-2.0.2.tgz`)
(its SHA-512 is pinned in the script and checked on every run) and generates
`map_data.h` (~1.8 MB) containing Natural Earth 1:50m coastline
and country border coordinates as flat C arrays. Subsequent builds skip this
step entirely.

Direct compile (requires `map_data.h` to already exist):

```bash
gcc -O2 -std=c17 -Wall -Wextra earth_orbit.c -o earth_orbit $(sdl2-config --cflags --libs) -lm
```

---

## Controls

| Input | Action |
|-------|--------|
| Left-drag | Rotate view (3D mode) |
| Scroll wheel | Zoom in / out (3D mode) |
| `+` / `=` | Double simulation speed |
| `-` | Halve simulation speed |
| `1` – `8` | Toggle individual named satellite on/off |
| `R` | Reset view to default zoom and angle |
| `Space` | Pause / resume |
| `J` | Toggle J2 oblateness perturbation |
| `G` | Toggle ground track display (3D mode only) |
| `C` | Toggle full 24-satellite GPS constellation |
| `F` | Toggle coverage footprint circles |
| `P` | Toggle Mercator ground track map / 3D sphere view |
| `T` | Ground stations + next passes of the selected satellite |
| `O` | Predicted ground track (map view) |
| `[` / `]` | Restart at the start epoch / skip one sidereal day |
| `H` | Key-binding overlay |
| Click satellite | Info panel (altitude, speed, period, inclination, eccentricity, sun/eclipse, model) |
| Drop `.tle` | Import element sets (see above) |
| `V` | Start / stop MP4 video capture (desktop) |
| `Q` / `Esc` | Quit |

Speed range: 1× – 1 000 000×. At the default 800×, one GEO orbit takes about
13 s of wall time. Browser shortcuts (Ctrl/Cmd/Alt + key) are left to the browser.

Desktop command line: `./earth_orbit [--epoch YYYY-MM-DD[THH:MM[:SS]]] [elements.tle]`
(also `EARTH_ORBIT_EPOCH`). Without `--epoch` the simulation starts at the
current UTC time.

---

## Physics

### Integrator

Velocity Verlet at a fixed 20 s outer timestep with adaptive sub-stepping.
A fractional accumulator converts real elapsed time to physics steps:

```
sim_acc += time_scale * dt_wall
while sim_acc >= DT: step(); sim_acc -= DT
```

Up to 600 steps are taken per frame. Any excess accumulator is discarded to
prevent jump-on-resume. All satellites — including GPS and invisible ones —
are integrated every step.

### Adaptive sub-stepping

Near perigee of highly eccentric orbits the gravitational force changes
significantly per timestep. Sub-steps are chosen so force change per sub-step
stays below ~1%:

| Altitude | Sub-steps | Sub-step size | Force Δ/step |
|----------|-----------|---------------|--------------|
| < 1 000 km | 8 | 2.5 s | ~0.7% |
| < 4 000 km | 4 | 5 s | ~1.4% |
| < 10 000 km | 2 | 10 s | ~0.7% |
| ≥ 10 000 km | 1 | 20 s | < 0.6% |

Molniya perigee (535 km) uses 8 sub-steps; all GPS and GEO orbits use 1.

### Gravity

Two-body point-mass gravity (always active):

```
a = −(GM / r³) · r⃗
```

With J2 enabled, the zonal harmonic correction is added:

```
factor = −(3/2) · J₂ · GM · Rₑ² / r⁵

aₓ += factor · x · (1 − 5z²/r²)
aᵧ += factor · y · (1 − 5z²/r²)
a_z += factor · z · (3 − 5z²/r²)
```

where J₂ = 1.08263 × 10⁻³, Rₑ = 6 378 137 m, GM = 3.986004418 × 10¹⁴ m³/s².
(`tests/test_sim.c` checks the sign: the SSO node must precess *eastward* at ≈ 0.99°/day.)

### Initial conditions

Satellites are initialised from classical orbital elements via the Keplerian
solution: Kepler's equation solved by Newton's method (convergence to 10⁻¹³
rad), then transformed to ECI position and velocity through the perifocal frame
rotation (Ω, i, ω).

### Orbit placement rationale

Molniya and Tundra both use ω = 270° (apogee north). The ECI apogee longitude
is 90° + Ω, so:

- **Molniya** Ω = 40° → apogee at 130°E (eastern Siberia), matching Soviet-era
  operational coverage.
- **Tundra** Ω = 180° → apogee at 270°E = 90°W (North America), matching
  Sirius XM Radio orbital geometry.

### Coverage footprint

For a satellite at altitude h with minimum elevation angle ε = 5°, the Earth
central half-angle of coverage is:

```
η      = arcsin((Rₑ / (Rₑ + h)) · cos ε)
λ      = 90° − ε − η
```

Representative values at ε = 5°:

| Orbit | Altitude | λ (coverage radius) |
|-------|----------|---------------------|
| ISS | 407 km | ~16° |
| SSO | 807 km | ~20° |
| GPS | 20 200 km | ~71° |
| GEO | 35 793 km | ~76° |

### Earth rotation

θ starts at the Greenwich mean sidereal time of the start epoch and advances
`θ += Ω_E · dt` per physics step (Ω_E = 7.2921159 × 10⁻⁵ rad/s), keeping ground
tracks and the Mercator map in sync with inertial satellite positions.

### Sun and eclipses

The Sun direction comes from the low-precision Almanac formulae (mean longitude
and anomaly, ecliptic longitude with the equation of centre, obliquity 23.44°),
accurate to ~0.01°, evaluated at `epoch + sim_time`. A satellite is in eclipse
when it is on the night side and its distance from the Earth–Sun axis is below
Rₑ (cylindrical umbra; no penumbra, no atmosphere).

### Ground stations and passes

A station is a fixed Earth-fixed unit vector rotated to ECI by θ. Elevation is
`asin(r̂ᵤₚ · (r_sat − Rₑ r̂ᵤₚ)/|…|)` on a spherical Earth. A copy of the selected
satellite is propagated 24 h with a 10 s step; AOS/LOS are linearly interpolated
and the maximum elevation is refined with a parabola through the three samples
around the peak. Stations: Svalbard, Fairbanks, Wallops, Kourou, Hartebeesthoek,
Canberra (edit `STATIONS[]`).

### TLE notes

* Parsed by column, with the mod-10 checksum, matching catalogue numbers, and range
  checks (n, e, i, angles, perigee above the surface). A bad file never replaces
  the current satellite; the reason is shown in the status line.
* Near-Earth sets use `sgp4.h` (WGS-72 constants, TEME frame — treated as the
  simulator's inertial frame), propagated from the TLE's own epoch.
* Deep-space sets (≥ 225 min: GPS, GEO, Molniya) are *not* SGP4/SDP4: the mean
  elements are used as Keplerian elements (Kozai mean motion → `a`), advanced by
  the mean motion to the start time, then integrated with optional J2. Expect
  errors of tens of km after days. The status line says `KEPLER (DEEP SPACE)`.
* Only the first set gets full trail/ground-track treatment; the others are plain
  markers (labelled when there are nine or fewer).

---

## Rendering pipeline

### 3D sphere mode

```
Per frame:
  1. Clear to black
  2. Draw star field (250 points)
  3. Lock streaming ARGB8888 texture → raycast Earth sphere
       pixel → view-space normal → ECI → Earth-fixed → lat/lon
       → land mask lookup → Lambert shading + ice/grid/limb glow
  4. Unlock + RenderCopy texture
  5. Draw orbit path ellipses (7 200 analytical Keplerian points each)
  6. [G] Draw ground track dots + nadir lines on sphere surface
  7. [F] Draw footprint circles on Earth surface (main sats + GPS if C)
  8. [C] Draw GPS constellation dots (diamond markers, colour per plane)
  9. Draw named satellite trails + star-shaped markers (dimmed in eclipse);
     [T] ground stations, imported catalogue dots
 10. Draw HUD (legend, status bar, controls hint)
 11. [V] SDL_RenderReadPixels → write RGB24 frame to ffmpeg pipe
 12. SDL_RenderPresent
```

### Mercator map mode (P)

```
Startup (once):
  1. Fill MAP_W × WIN_H pixel buffer with navy background + lat/lon grid
  2. Draw Natural Earth 1:50m country borders (362 arcs, 1 px, dim green)
  3. Draw Natural Earth 1:50m coastlines (1 597 arcs, 2 px, bright green)
  4. Upload to static SDL_Texture (never redrawn)

Per frame:
  1. Blit static map texture into left 1 000 px (panel excluded), shade the night side
  2. Draw ground track history with age-based alpha fade
     — GT_BREAK sentinels prevent lines across toggle-off gaps
     — antimeridian-crossing segments skipped
  3. [F] Draw footprint circles (lat/lon polylines with antimeridian breaks)
  4. [C] Draw GPS satellite positions (small coloured squares, colour per plane)
  5. Draw named satellite current position markers + crosshairs + labels
  6. Draw lat/lon axis tick labels
  7. Draw right panel (legend with live lat/lon per satellite, toggle states)
  8. Draw status bar (sim time, speed, pause, REC indicator)
```

---

## GPS Constellation

The full GPS constellation is implemented as a Walker 24/6/2 configuration,
matching the operational GPS Block II/III constellation geometry:

- 6 orbital planes labelled A–F, RAAN spaced 60° apart
- 4 satellites per plane, in-plane spacing 90°
- Inter-plane phase factor F=2, giving a 30° mean-anomaly offset between
  adjacent planes for uniform global coverage
- a = 26 559.75 km (20 200 km altitude), e = 0, i = 55°

Each plane is rendered in a distinct dim colour so the plane structure is
visible in both the 3D and map views. The GPS satellites use a lightweight
struct (no trail or ground track history) — memory overhead for all 24 is
under 2 KB. They are always integrated regardless of whether `C` is toggled,
so enabling the display never causes position discontinuities.

---

## Map data

The Mercator background is generated at first build from Natural Earth 1:50m
data via the `world-atlas@2.0.2` npm package (ISC licence / public domain
geodata). `gen_map_data.py` decodes the TopoJSON arc format, splits arcs into
coastlines (arcs bounding the unified `land` object) and internal country
borders (arcs in `countries` but not in `land`), and outputs `map_data.h` with
flat `float[N][2]` arrays ready for direct `#include`.

---

## Video capture

Press `V` to start recording. A timestamped `.mp4` is created in the working
directory. Press `V` again to stop and finalize. The blinking `REC` indicator
appears bottom-right while recording. Works in both 3D and map modes.

```bash
# Internal ffmpeg command:
ffmpeg -y -f rawvideo -pixel_format rgb24 -video_size 1200x780 \
  -framerate 60 -i pipe:0 \
  -c:v libx264 -preset fast -crf 18 -pix_fmt yuv420p \
  earth_orbit_YYYYMMDD_HHMMSS.mp4

# Playback:
ffplay earth_orbit_YYYYMMDD_HHMMSS.mp4
```

---

## File structure

```
earth_orbit.c         — simulation, rendering, UI (single translation unit)
astro.h               — calendar, GMST, Sun position, TLE parser (no SDL)
sgp4.h                — near-Earth SGP4 propagator (no dependencies)
shell.html            — Emscripten page: keyboard queue, resize, touch, TLE drop
gen_map_data.py       — downloads world-atlas (pinned SHA-512), generates map_data.h
tests/                — test_astro.c, test_sim.c  (make check)
man/earth_orbit.6     — man page (make install)
Makefile              — native, wasm, zip, pages, check, install
.github/workflows/    — CI: native build + tests, WASM build, Pages deploy

Generated (git-ignored):
map_data.h            — Natural Earth 1:50m C arrays (~1.8 MB, ~20 000 lines)
world-atlas-2.0.2.tgz — cached npm tarball
web/, docs/           — browser builds
```

---

## Constants

| Symbol | Value | Description |
|--------|-------|-------------|
| `RE` | 6 371 000 m | Earth mean radius (rendering, altitude, shadow) |
| `RE_J2` | 6 378 137 m | Equatorial radius (J2 term only) |
| `GM` | 3.986004418 × 10¹⁴ m³/s² | Gravitational parameter |
| `Ω_E` | 7.2921159 × 10⁻⁵ rad/s | Earth rotation rate (sidereal) |
| `J₂` | 1.08263 × 10⁻³ | Second zonal harmonic |
| `DT_PHYS` | 20 s | Verlet outer timestep |
| `GT_LEN` | 1 500 points | Ground track history per named satellite |
| `TRAIL_LEN` | 500 points | 3D ECI trail per named satellite |
| `ORBIT_PTS` | 7 200 | Analytical orbit path resolution |
| `FP_PTS` | 90 | Points on each footprint circle |
| `GPS_N` | 24 | GPS constellation size |
| `MAP_LAT_CLIP` | ±82° | Mercator latitude cutoff |

---

## License

Released into the public domain. Do whatever you like with it.
The Natural Earth geodata embedded in `map_data.h` is public domain.
The `world-atlas` npm package is ISC licensed.
