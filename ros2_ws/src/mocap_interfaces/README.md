# mocap_interfaces

ROS 2 message and service definitions for the VirtualMoCap arena.

## Messages

- `Blob.msg` — 2D detected blob centroid (`x_px`, `y_px`) and `area`.
- `BlobArray.msg` — Stamped list of blobs with explicit numeric `frame_seq`.
- `ArenaMetrics.msg` — Live reconstruction accuracy (RMSE, MAE, max error, recall, precision), camera calibration pose error, and real-time performance metrics (latency, FPS, jitter).

## Services

- `CollectCalibration.srv` — Collect synchronized frames for calibration or reference alignment.
- `RunExtrinsicCalibration.srv` — Estimate camera extrinsics from wand observations.
- `RunBundleAdjustment.srv` — Refine camera extrinsics via Levenberg-Marquardt bundle adjustment.
- `UpdateReference.srv` — Align the arena world frame using the perpendicular L-frame reference.
- `CalibrationFile.srv` — Save or load camera calibration profiles as YAML.
- `ExportMetrics.srv` — Export collected benchmark metrics to CSV and JSON files.
