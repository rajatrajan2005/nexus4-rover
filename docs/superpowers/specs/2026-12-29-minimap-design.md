# Corner LiDAR Minimap (PUBG-style) — Design

Date: 2026-12-29
Approach chosen by user: **A — corner minimap, live LiDAR points, robot-centred rotating.**
Small change: this short doc is the design. No builder check (per sizing rules).

## Intent

A live 2D minimap on the touchscreen main screen, like a game minimap:
the rover is fixed at the centre, forward is up, and the LiDAR view
rotates/translates around it as the rover moves and turns. It must be
drawn from the actual LiDAR sensor stream, and must cost the Pi almost
nothing (reuses the existing 5 fps touch redraw; no new threads, no
image rotation, no numpy).

## What exists today (recon)

- Main loop already redraws the whole UI every 0.2 s (`touch_fb.py`
  main loop → `menu.draw()`), and `_draw_impl` already fetches
  `nav.lidar.latest_scan()` every frame (currently only to count points
  for the footer).
- `LidarScan.readings` are `(angle_rel_rad, dist_m, valid)`, angle
  relative to heading, 0 = ahead, CCW positive (`nav_core.py`).
  Plotting them robot-centred therefore rotates with the rover
  automatically — zero pose math, zero drift.
- `Framebuffer` has `fill()` (slice-based, fast), `fill_rounded()`,
  `dot()`, `text()`. No line/circle primitives needed if rings are
  approximated with dots.

## Design

### Layout (main screen only, `_layout_main`)

- Reserve a left rail before the destination-button grid:
  `rail_w = clamp(width // 5, 180, 240)` (204 px at 1024×600). The
  2×2 destination grid shifts right and narrows by that amount; header
  and status/footer rows unchanged. Header buttons untouched.
- Minimap box: square at the top of the rail, side = `rail_w`;
  stored as `self.minimap_box` with centre `(cx, cy)` and
  `px_per_m = (side / 2 - 4) / range_m`, computed once per layout.
- Range: `cfg["navigation"].get("minimap_range_m", 5.0)`, clamped to
  [2.0, 12.0], safe-coerced (bad values → 5.0). Added to
  `tour_map.json` as 5.0.
- Ring offsets for radii 0.5× and 1.0× the box half-size are
  precomputed once in layout (~36 + ~48 (dx, dy) pairs).

### Drawing (`_draw_minimap(readings)`, called from `_draw_impl` when `screen == "main"`)

- Fetch readings once per frame at the existing fetch site (replace
  the count-only fetch; reuse the same list for the footer count).
- Panel: `fill_rounded` border + dark inner panel (existing
  `BORDER`/`PANEL` colors), then range rings as dim 2×2 dots,
  then points.
- Points: valid readings with `0.15 <= dist < range_m`, stride-
  downsampled to ≤200. Projection (forward = up, left = screen-left):
  `px = cx - sin(a) * d * px_per_m`, `py = cy - cos(a) * d * px_per_m`.
  Circular clip: skip when `(px-cx)² + (py-cy)² > (side/2 - 3)²`.
  Drawn as one 3×3 `fill()` each, colour by distance band:
  <1.5 m amber, <3 m white, else cyan (existing palette literals).
- Rover marker: centre dot (r=4) plus a short forward tick above it.
- Labels (scale 1): `LIVE` + range text inside the box corner;
  zero usable points → centred `NO LIDAR`. Below the box in the rail:
  `HDG <deg>` from snapshot pose theta normalised to 0–360.

### Performance contract

- Only on the main screen; only inside the existing 5 fps draw.
- ≤200 point fills (3×3 px slice writes) + ~84 ring dots per frame —
  negligible next to the thousands of glyph fills a normal redraw
  already does. No threads, no loops, no per-frame allocation beyond
  the stride slice. Works identically with `NullLidar` (empty → label)
  and `SimHardware` (synthetic scans in tests/previews).

### Non-goals

- No occupancy grid, no destination markers, no north-up mode (those
  were Approaches B/C, not chosen). No changes to navigation,
  DEBUG/network/password screens, tour_web, or the servo/motor path.
- No new config beyond `minimap_range_m`.

## Testing

New `MinimapTests` in `pi/test_touch_fb.py` (unittest, `RecordingFB`
+ a stub lidar returning crafted `LidarScan`s):

1. Projection: point at angle 0 (ahead, 2 m) lands above centre;
   angle +π/2 (left) lands left of centre; angle π (behind) below.
2. Range/clip: a point beyond `range_m` (and one outside the circle
   clip) produces no fill inside the box; >200 readings are capped.
3. Layout: `minimap_box` is inside the screen and no `go:` destination
   button overlaps the rail; header buttons unchanged.
4. Empty scan → `NO LIDAR` text drawn, no point fills.
5. Manual: headless preview (`touch_fb.py --simulate --once --preview`)
   rendered and PNG-inspected before deploy.

Existing suites must stay GREEN. Deploy with the next Pi deploy batch
(touchscreen service restart; coordinate with pending deploys noted in
memory — do not deploy to the Pi mid-flight of the parallel session
without checking its state).
