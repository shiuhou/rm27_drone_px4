# Vision perception unit

This directory owns the camera-based part of RM27 perception. It is the home
for both localization and recognition; `vision` is not an independent layer
beside `perception`.

M3C, MaixCAM2/MaixCDK and AXMODEL platform material here is historical
(2026-11-23), including later author updates. Preserve source and reproduction
paths; current RK3576 vision ownership is linked from the [PX4 README](../../../README.md).

- `M3C_OS04A10_SLAM_实验起步包_v1/` preserves the historical M3C + OS04A10
  camera calibration, localization and SLAM experiment route.
- `maixcam2_dart_vision/` preserves the historical MaixCDK application, replay
  tools, configuration and reports, including `TargetEstimate` schema provenance.
  It is not the current RK3576 Tracking entry.

The two tracks answer different perception questions and must keep their
evidence separate: camera recognition answers *what target is visible and where
is it in the image*, while SLAM/localization answers *how the camera is moving
and where it is in the scene*. Neither result is automatically metric or
control-safe. Both must pass calibration, timing, frame-convention and
failure-state checks before feeding ExternalNav or flight control.
