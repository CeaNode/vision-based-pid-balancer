# Software

## Plate coordinate system

The ball position is reported relative to the center of the plate, as seen
**from above** (from the ball's side):

| Property | Value |
|----------|-------|
| Origin | plate center |
| `x` axis | to the right, as seen from above |
| `y` axis | forward (away from the viewer), as seen from above |
| `z` axis | up (right-handed system) |
| Units | millimeters (`x_mm`, `y_mm`) |
| Normalized | `x_norm`, `y_norm` = position / plate radius (`-1 … 1` on the plate) |

The camera is mounted **below** the plate and looks up, so its image is a
mirror image of the top view. The conversion from image pixels `(u, v)`
(`u` to the right, `v` down, origin in the top-left corner) is:

```
dx = u - center_x          # pixels, image right
dy = center_y - v          # pixels, image up
if mirror_x: dx = -dx      # undo the mirror of the bottom view
(dx, dy) rotated by rotation_deg (counter-clockwise, as seen from above)
x_mm = dx * mm_per_px
y_mm = dy * mm_per_px
mm_per_px = (diameter_mm / 2) / radius_px
```

A ball farther than `diameter_mm / 2` from the center gets the status
`outside_plate`. Its position is still reported (values beyond ±1 in
normalized coordinates), so the controller can tell in which direction it left.

### Ball status

| Status | Meaning |
|--------|---------|
| `on_plate` | ball detected inside the plate area |
| `outside_plate` | ball detected, but outside the plate radius |
| `not_detected` | no ball in the frame |

## Calibration (`config/vision.yaml`)

```yaml
plate:
  center_px: [320, 240]   # plate center in the camera image (pixels)
  radius_px: 400          # plate radius in the camera image (pixels)
  diameter_mm: 100        # physical plate diameter
  mirror_x: true          # camera below the plate looks at a mirror image
  rotation_deg: 0         # rotate axes to align x with the robot
```

How to calibrate:

1. Run `python -m src.main` and open the stream. The overlay shows the plate
   circle and the `x` / `y` axes.
2. Put the ball (or a marker) in the middle of the plate and set `center_px`
   to its pixel position (shown in the overlay as `pixels: (u, v)`).
3. Put the ball at the plate edge and set `radius_px` to its distance from
   `center_px` in pixels. If the plate edge is outside the camera view,
   measure a known distance instead and scale it (e.g. ball 25 mm from the
   center at 200 px → `radius_px = 200 * 50 / 25 = 400`).
4. Move the ball to the right (as seen from above) and check that `x` grows.
   If it decreases, change `mirror_x`.
5. Set `rotation_deg` so that the `x` axis points in the chosen robot
   direction (e.g. towards servo 0).