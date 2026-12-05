Place your calibration and estimator configuration files here.

Required for the Python tools:
- camera.yaml: OpenCV FileStorage YAML containing camera_matrix and distortion_coefficients.

Required by OpenVINS (sensor-specific; do not copy guessed values):
- estimator_config.yaml
- kalibr_imu_chain.yaml
- kalibr_imucam_chain.yaml

The camera/IMU intrinsics, noise parameters, extrinsic transform and time offset must be measured or calibrated for the actual hardware.


