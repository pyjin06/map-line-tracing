# Photo-derived line tracing track

This is a geometric approximation from the supplied paper-track photograph, **not a surveyed model of the floor-tape course**. No curve was redrawn from a diagram.

## Integration
- `sensor_mask.png`: grayscale PNG, 640×1600; 255 means reflective target black tape (IR bit=1), 0 means background. Includes transverse finish stripe. **Use this file to generate the four sensor bits.** Do not interpret PNG white as physical white. Out-of-bounds is background.
- `race_line_mask.png`: tape path without finish stripe; used to evaluate deviation.
- `finish_mask.png`: transverse stripe (overlap at the crossing inferred); diagnostic only. The controller must use raw IR, not this privileged ground-truth mask.
- `centerline.csv`: ordered closed path, s_px,x_px,y_px, samples at 2 px; starts at finish (124,795), points downward then follows course. Wrap last sample to first. Use for ground-truth progress, lap validity and failure positions, not as a hidden controller input. Start the vehicle with its sensor array positioned relative to stripe, rather than blindly placing chassis center there.
- `track.json`: coordinate convention, source homography, and scale assumptions.
- `source.webp`, `rectified_preview.png`, `source_overlay.png`, `rectified_overlay.png`, `upper_turn_detail.png`: input and inspection. Green=tape; orange=finish; cyan=centerline.

## Calibration and limitations
Top-right paper corner is slightly outside photo and was extrapolated. Rectified aspect ratio 2.5 is approximate (line widths on long verticals are about 32 px and bottom horizontal about 30 px). No physical scale is known. If actual tape width is measured, first approximation m/px = tape width in m / 32. Vary physical aspect ratio, width, and geometry to account for tape placement on the real floor. Outer paper border excluded intentionally; it is not established that it exists on the actual floor track. Stripe's left edge is clipped to inner paper boundary; centerline across stripe interpolated. Thresholding and small-hole repair preserve the visible outline but do not guarantee millimeter accuracy. Do not infer real lap times from this alone.

## Reproduce
`pip install opencv-python numpy scipy scikit-image networkx` then `python extract_track.py` in this directory. This performs homography, thresholding, component selection, local stripe separation, skeleton cycle ordering and overlay rendering.
