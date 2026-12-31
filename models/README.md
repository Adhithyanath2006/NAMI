# Robot Models

## Source and generation

`blender/source/` contains the procedural Python geometry and export pipeline. The exporter consumes a reference image and writes its outputs to the directory passed on the command line:

```bash
python models/blender/source/export.py assets/reference-images/00_complete_reference_board.png models/exports/glb
```

The generator requires NumPy and Pillow. `blender/joint_limits.csv` records the exported joint ranges.

## Exports

`exports/glb/` contains assembled and exploded robot models, the Blender joint-limit setup script, and standalone GLBs in `modules/`.
