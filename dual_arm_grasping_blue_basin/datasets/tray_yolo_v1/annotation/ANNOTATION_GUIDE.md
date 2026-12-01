# G2 tray YOLO detection annotation workspace

- Task: axis-aligned object detection (not OBB, not segmentation)
- Class count: 1
- Class: `0 = tray`
- Positive image: draw exactly one tight box around the complete visible tray.
- Negative image: keep the matching label file empty.
- Do not include robot arms, hands, table edges, cables, or people in the box.
- If the tray is materially cut off or ambiguous, move the sample out for review rather than guessing.

YOLO label format:

```text
class_id x_center y_center width height
```

All four geometry values are normalized to `[0, 1]`.

After annotation:

```bash
/usr/bin/python3.10 201_g2_tray_dataset_prepare_v1.py validate
/usr/bin/python3.10 201_g2_tray_dataset_prepare_v1.py split
```
