# Clarus marker, uncapped

An original mesh based on the user's three photographs, with a black bullet tip
matching `IMG_8817.jpeg` and `IMG_8818.jpeg`. The clearer printed logo is sampled
from `IMG_8816.jpeg`, projected onto cylindrical UVs, and normalized for lighting.

**Overall scale matches the user's measurements:** uncapped length **127 mm** and
barrel circumference **54 mm**, giving a circular barrel diameter of
**54 / pi = 17.1887 mm**. This is a photo-based model, not a dimensionally verified
scan. Shoulder, neck, collar, rear plug, and nib dimensions are estimated from
photographs. The measurement precision is unknown; no submillimeter surface or
tracking accuracy is claimed. The adjacent keyboard was not used as a ruler.

![Front, side, and back preview](preview.png)

## Files

Keep these three files together when copying the model:

- `clarus_marker_uncapped.obj`: triangle geometry and UV coordinates, in meters.
- `clarus_marker.mtl`: one diffuse material, compatible with this repo's renderer.
- `clarus_marker_texture.png`: 1024 × 2048 RGB texture; no external texture paths.

`clarus_marker_uncapped.json` records dimensions, assumptions, frame, and
source-image hash. `profile.json` contains the editable estimated shape.
`build_mesh.py` regenerates the model; `validate_mesh.py` checks the exported OBJ.
`validation.json` records the latest asset checks. `preview.png` is a CPU-rendered
orthographic illustration of the profile and texture, not a tracking result.

## What was found online

Searches on 2026-09-12 found marker models, but no verified uncapped Clarus match:

| Source | Finding |
| --- | --- |
| [Clarus model library](https://www.clarus.com/3d-models-downloads/) | Board/furniture downloads; no marker pen model listed. |
| [Whiteboard Marker by superadarsh1310](https://sketchfab.com/3d-models/whiteboard-marker-3d-mode-f777711f17b640ab95446c0eb305fc60) | Downloadable community model, CC Attribution; no identification as Clarus or matching physical dimensions. |
| [Red Whiteboard Marker by Mechan3D](https://www.turbosquid.com/3d-models/3d-red-whiteboard-marker-2110254) | Commercial generic visualization model, OBJ available; no verified match to this marker. |
| [Clarus accessories brochure, page 3](https://www.boardsdirect.co.uk/custom/pdf/Clarus_Accessories.pdf) | Manufacturer brochure lists 5.375 inches tall × 0.675 inches wide (136.525 × 17.145 mm), without specifying uncapped length or main-barrel diameter. Those dimensions were not substituted for measurements of this pen. |

No community mesh was downloaded, purchased, or incorporated. The model geometry
is generated locally; its logo texture derives from the user's photograph.
The Clarus name/logo remain the manufacturer's branding.

## FoundationPose trial

Inside your existing FoundationPose Python/Docker environment, from the repository root:

```bash
bash run_live.sh --config FoundationPose/config/clarus_marker.yml --disable_udp
```

The config selects the primary camera and only `clarus_marker_1`. Select a tight
initial mask containing the entire uncapped pen, including its nib and rear plug.
Poses are written to `FoundationPose/output/poses_clarus_marker.jsonl`; masks use
`FoundationPose/output/masks_clarus_marker`. Evaluate overlay/depth agreement in
this visual tracking trial before using poses as experiment ground truth.

To track the marker with both existing cameras, stop the single-camera process
with Ctrl+C, then run inside the same environment:

```bash
bash run_dual_live_parallel.sh FoundationPose/config/dual_camera_clarus_marker.yml
```

This opens primary `024122061301` at 640 × 480 and table `810512060304` at 1280 × 720,
30 FPS. Select the marker once in each camera view and keep it still until both
initializations finish. Omit `--camera_serial` so both configured cameras open.
Each view produces a separate camera-frame pose; this command does not fuse poses
into the robot base frame. Output and masks use dedicated
`output/poses_dual_camera_clarus_marker.jsonl` and
`output/masks_dual_camera_clarus_marker` paths.
The table camera must report serial `810512060304`, matching its saved calibration.
If it is missing from the available serials, check its USB connection before
starting tracking.

The marker's long axis is **+Z toward the nib**, its origin is halfway between the
rear end and nib tip, and **+X faces the logo**. For the 127 mm model:

```text
nib tip in object coordinates = [0, 0, +0.0635] meters
rear end in object coordinates = [0, 0, -0.0635] meters
tip_camera = R_camera_object @ [0, 0, 0.0635] + t_camera_object
```

These are nominal mesh coordinates, not a calibrated writing contact point.
The almost rotationally symmetric shape gives weak evidence for roll around its
long axis when the logo is hidden. Logo visibility and usable depth on the narrow
barrel need to be assessed in the actual camera views. A texture is included to
retain the available appearance cues; it does not guarantee stable roll tracking.

The existing camera calibration and robot object registry have not been changed.
To send this new object to the ROS bridge later, its object ID also needs to be
registered there; enabling UDP alone does not configure a robot-side consumer.

## Rebuild or refine the model

The supplied circumference sets the diameter of the main white body, not the collar.
For greater accuracy, measure the barrel diameter near each end, exposed rear
plug length/diameter, collar diameter, neck length/diameter, and exposed nib
length/diameter. An end-on photo would resolve the unseen rear face. The current
three oblique photos cannot establish those dimensions or a full 360-degree scan.

Reproduce the current geometry with the supplied measurements:

```bash
python3 FoundationPose/models/clarus_marker/build_mesh.py \
  --length-mm 127 --barrel-circumference-mm 54
```

This writes `clarus_marker_uncapped.obj` and its matching JSON. You can also use
`--barrel-diameter-mm` instead of circumference after a direct caliper measurement.
The generator reuses the shipped texture; it does not require the original photos
unless you pass `--photo /path/to/IMG_8816.jpeg`. The normalized shape stays the
same when adjusting length/diameter. Editing `profile.json` allows local measured
shape corrections; axial values are fractions of total length, radial values are
diameters divided by the main barrel diameter.

Builder dependencies: NumPy, SciPy, Pillow, Matplotlib; OpenCV when using `--photo`.
Validation additionally needs trimesh. No geometry-generation dependency was
installed into the project environment during creation.

```bash
python3 FoundationPose/models/clarus_marker/validate_mesh.py \
  FoundationPose/models/clarus_marker/clarus_marker_uncapped.obj \
  --report FoundationPose/models/clarus_marker/validation.json
```

Validation uses the same `trimesh.load(..., force="mesh")` call as
`FoundationPose/interactive.py`. It checks meter-scale extents, origin, finite unit
normals, triangle areas, UVs, texture loading, outward winding, and a connected,
closed exterior after welding UV seams on a copy. UV seams are kept in the render
mesh. These checks do not test GPU rendering, live tracking, or physical accuracy.
