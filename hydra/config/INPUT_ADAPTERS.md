# Camera input adapters

Use `DepthImageRectifier` when depth comes from a different camera or needs a
different output calibration. Use `ImageUndistorter` for distorted color images.
Both are optional: configure them under `adapters` in the Python pipeline, or
under a C++ input's `receiver.adapters`.

Set the input's sensor to the **output pinhole camera**. The adapters use its
intrinsics and image dimensions. For example:

```yaml
adapters:
  - type: DepthImageRectifier
    intrinsics: [[250, 0, 159.5], [0, 250, 119.5], [0, 0, 1]]
    distortion: []
    target_T_source: [[1, 0, 0, 0.02], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
  - type: ImageUndistorter
    intrinsics: [[500, 0, 319.5], [0, 500, 239.5], [0, 0, 1]]
    distortion: [0.05, -0.01, 0, 0, 0]
```

Supply each source image's intrinsics in pixels. `distortion` uses OpenCV's
radial/tangential coefficient order (`k1, k2, p1, p2, k3, ...`); an empty list
means pinhole. Fisheye coefficients are not supported. `target_T_source` maps
depth-camera coordinates into output-camera coordinates, with translation in
meters; it defaults to identity. C++ uses `Eigen::Isometry3d`; YAML and Python
use a 4×4 matrix.

Depth may be float32 meters or uint16 millimeters. Rectification writes float32
planar depth, keeps the nearest surface at overlapping pixels, and leaves holes
at zero. Image undistortion uses bilinear color sampling and nearest-neighbor
sampling for labels, instances, traversability IDs, and color masks; these must
share the source color calibration. Pixels outside the source image become zero.
It does not change depth or camera poses.

Adapters run before input finalization. Without rectification, mismatched image
sizes still fail validation. Do not apply adapters to finalized vertex/range
images or configure them again for dataset readers that already apply them.

Python can call `adapter.apply(camera, color=rgb, depth=depth, labels=labels)`
before inference. Use `np.asarray(result["depth"])` to view a returned image buffer;
the view remains valid across later adapter calls.

Python readers use the native `Camera` directly: `camera.scaled(width, height)`
scales its calibration, and `project_points(camera, xyz, labels, target_T_source)`
projects an N×3 point array with nearest-surface labels. The same projection is
used by `DepthImageRectifier`. C++ `Camera::projectPoints` returns a `Projection`
with `depth` and `labels` images. `LabelRemapper` also accepts an inline `mapping`
instead of a `remap_path` file, with unmapped IDs assigned to `default_label`.
Supply a nonempty `mapping` or a `remap_path`.
