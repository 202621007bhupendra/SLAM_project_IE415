Place your calibration and estimator configuration files here.

Required for the Python tools:
- camera.yaml: OpenCV FileStorage YAML containing camera_matrix and distortion_coefficients.

Required by OpenVINS (sensor-specific; do not copy guessed values):
- estimator_config.yaml
- kalibr_imu_chain.yaml
- kalibr_imucam_chain.yaml

The camera/IMU intrinsics, noise parameters, extrinsic transform and time offset must be measured or calibrated for the actual hardware.

Step-by-step guide to the complete project solution
You have two files:
1.	Complete Project Solution Report (PDF): explains what to build, the theory, mathematics, architecture, implementation and experiments.
2.	Python Source Code Package (ZIP): contains the scripts you will run to implement the project.
The most important point is to complete the project in the correct order. Do not start by running all the Python scripts together. First prepare the hardware, then collect and calibrate the sensor data, then estimate motion, and finally integrate the ArUco markers.
Part 1 — Complete Project Solution Report (PDF)
A marker-based method for visual-inertial initialization | Intelligent Marine Technology and Systems | Springer Nature Link
IE415 Complete Engineering Solution
12 pages · Project architecture, equations, implementation and experiments
Open the PDF report
Step 1. Understand the project objective
Your project must build an indoor localization and mapping system.
Imagine that you enter a room with a camera and an IMU sensor. The room contains several ArUco markers attached to fixed walls or objects.
Your system must:
•	Capture camera images.
•	Measure acceleration and angular velocity using an IMU.
•	Estimate how the camera moves.
•	Detect ArUco markers.
•	Estimate marker positions in the room.
•	Build a map of the room.
•	Display the camera trajectory relative to the marker map.
•	Use previously observed markers to improve localization.
Important: The camera and IMU must continue estimating motion even when no ArUco marker is visible. Markers help the localization system; they do not replace it.
Step 2. Understand the proposed architecture
The report selects an offline-first desktop architecture.
Camera + IMU
Video, acceleration and angular velocity
Visual odometry
Feature tracking
Inertial processing
IMU propagation
OpenVINS
Visual–inertial trajectory estimation
OpenCV ArUco
Marker detection and relative pose estimation
Pose-graph optimization
Combine camera trajectory and marker constraints
Final map and trajectory
Visualization, saved map and accuracy evaluation
The purpose of this architecture is to compare two results:
•	VIO-only trajectory: motion estimated using camera and IMU.
•	Marker-assisted trajectory: motion refined using ArUco landmark observations.
Step 3. Understand the mathematics
The system estimates the following state:
\[ x_k = \begin{bmatrix} p_k & v_k & q_k & b_{a,k} & b_{\omega,k} \end{bmatrix}^{T} \]
Where:
Variable	Meaning
\(p_k\)	Camera/platform position
\(v_k\)	Velocity
\(q_k\)	Orientation
\(b_{a,k}\)	Accelerometer bias
\(b_{\omega,k}\)	Gyroscope bias
The camera detects a marker and calculates its relative pose:
\[ {}^{C_k}T_{M_i} \]
If the global marker pose is already known, the camera pose can be calculated as:
\[ {}^WT_{C_k} = {}^WT_{M_i} ({}^{C_k}T_{M_i})^{-1} \]
This is the mathematical basis of marker-assisted localization.
The report explains the transformation conventions and how the pose graph uses repeated marker observations.
Step 4. Understand the experimental requirements
The project requires five experiments:
Experiment	What you must demonstrate
Simple path	Camera follows a straight, L-shaped or rectangular path.
Marker-loss path	Camera continues estimating movement when markers disappear.
Closed-loop path	Camera returns to its starting region and re-observes markers.
Repeat run	Previously created marker map is used in a new run.
Difficult condition	Test poor lighting, occlusion, fast movement or oblique viewing.
Part 2 — Python Source Code Package
Python for IT Operations: Zero to SRE | By Rahul Nethikar
IE415 SLAM Python Package
Python scripts, configuration templates and README instructions
Download the source code ZIP
Step 1. Install the required software
You need the following:
Software	Purpose
Python 3	Run the provided scripts
VS Code	Edit and execute Python code
OpenCV contrib	Camera calibration and ArUco detection
NumPy	Matrix and numerical calculations
SciPy	Pose-graph optimization
ROS 2	Transfer sensor data to the VIO estimator
OpenVINS	Visual–inertial motion estimation
OpenVINS is an external project and is not included inside the ZIP. You must install and configure it separately.
Useful official documentation:
•	VS Code installation
•	Python installation
•	ROS 2 documentation
•	OpenVINS installation
•	OpenVINS calibration
Step 2. Extract the ZIP file
1.	Download IE415_SLAM_Solution_Source.zip.
2.	Right-click the ZIP file.
3.	Select Extract All.
4.	Open the extracted IE415_SLAM_Solution folder.
5.	Open that folder in VS Code.
The folder structure is:
IE415_SLAM_Solution/
│
├── README.md
├── requirements.txt
│
├── config/
│   ├── README.md
│   └── T_imu_camera.example.json
│
└── scripts/
    ├── generate_markers.py
    ├── calibrate_camera.py
    ├── record_camera_imu.py
    ├── detect_markers.py
    ├── publish_dataset_ros2.py
    ├── export_odomimu_ros2.py
    ├── convert_imu_to_camera_poses.py
    ├── pose_graph_optimize.py
    ├── evaluate.py
    ├── plot_results.py
    ├── make_synthetic_demo.py
    └── common.py
Step 3. Create a Python virtual environment
Open the VS Code terminal.
On Windows:
python -m venv .venv
Activate it:
.venv\Scripts\activate
On Linux:
python3 -m venv .venv
source .venv/bin/activate
Install the Python dependencies:
python -m pip install --upgrade pip
pip install -r requirements.txt
This installs the Python libraries required by the package.
Step 4. Generate ArUco markers
First, generate the markers that will be placed around the room.
Run:
python scripts/generate_markers.py --ids 0 1 2 3 4 5 6 7 8 9 --pixels 1000 --out data/markers
ArUco markers and boards detection for robust camera pose estimation — OpenCV Tutorials
Aruco 6x6 id0 marker by simonbuhl19 MakerWorld: Download Free 3D Models
Landmark SLAM Using AprilTag Markers - MATLAB & Simulink
9
This creates ten printable markers.
Your work:
1.	Print the generated markers.
2.	Measure the actual black-square side length.
3.	Attach six to ten markers to fixed objects or walls.
4.	Distribute them around the room.
5.	Record each marker ID and its physical position.
6.	Do not move the markers during the mapping and repeat-run experiments.
Important: Use the measured marker size in the detection script. Do not assume that the printed marker has the intended size.
Step 5. Calibrate the camera
Camera calibration determines the camera's intrinsic parameters and lens distortion.
Opencv example - Pixi by prefix.dev
pixi.prefix.dev
Take at least 10–20 chessboard images at different positions and angles.
Run:
python scripts/calibrate_camera.py --images "calibration_images/*.jpg" --cols 9 --rows 6 --square-mm 25 --out config/camera.yaml
Here:
•	cols 9: number of inner chessboard corners horizontally.
•	rows 6: number of inner corners vertically.
•	square-mm 25: physical square size in millimetres.
Change these values if your actual chessboard is different.
The output is:
config/camera.yaml
It contains the camera matrix and distortion coefficients.
Step 6. Connect and record the IMU
The project requires a camera and a six-axis IMU.
MPU6050 Gyro Sensor Interfacing with ESP32 Board
circuitdigest.com
The IMU should send six values over a serial connection:
ax,ay,az,gx,gy,gz
The required units are:
•	Acceleration: m/s²
•	Angular velocity: rad/s
For example, if using an Arduino or ESP32, it must transmit the readings in the correct units.
Start recording:
python scripts/record_camera_imu.py --camera 0 --serial-port COM5 --baud 115200 --out data/run01
For Linux, the serial port may look like:
--serial-port /dev/ttyUSB0
Press q in the camera preview to stop recording.
The output should include:
data/run01/
    camera.mp4
    frames.csv
    imu.csv
Check that both camera and IMU data are being recorded correctly.
Check synchronization
The supplied recorder timestamps serial arrival at the computer. This is an initial logging method, not precision hardware synchronization. You must characterize the camera–IMU time offset before relying on final VIO results.
Step 7. Detect ArUco markers
Now use the recorded video to detect the markers.
Run:
python scripts/detect_markers.py --video data/run01/camera.mp4 --frames data/run01/frames.csv --camera-yaml config/camera.yaml --marker-length-m 0.150 --out data/run01
Replace 0.150 with your actual measured marker size in metres.
The program detects:
•	Marker ID
•	Marker corners
•	Translation relative to the camera
•	Rotation relative to the camera
The output includes:
data/run01/
    detections.csv
    aruco_annotated.mp4
Open the annotated video to check whether the IDs are detected correctly.
Step 8. Run OpenVINS
This is the main motion-estimation stage.
OpenVINS processes camera and IMU measurements to estimate the platform trajectory.
You must configure:
•	Camera intrinsics.
•	Camera resolution.
•	IMU noise parameters.
•	Accelerometer and gyroscope settings.
•	Camera-to-IMU extrinsic transformation.
•	Camera–IMU time offset.
Follow the official OpenVINS ROS 2 tutorial for installation and configuration.
A typical launch command from the package README is:
ros2 launch ov_msckf subscribe.launch.py config:=ie415_mono use_stereo:=false max_cameras:=1
The exact configuration name and launch arguments depend on your installed OpenVINS revision.
The VIO-only output is your baseline trajectory.
Step 9. Export and convert the trajectory
Export the OpenVINS IMU-body pose:
python scripts/export_odomimu_ros2.py --topic /odomimu --origin-ns-file data/run01/ros_time_origin_ns.txt --out data/run01/imu_poses.csv
Next, prepare the actual calibrated IMU-to-camera transformation.
Copy the example configuration:
config/T_imu_camera.example.json
to:
config/T_imu_camera.json
Fill it with the real calibrated transformation. Do not use an identity matrix unless calibration confirms that it is correct.
Convert the trajectory:
python scripts/convert_imu_to_camera_poses.py --imu-poses data/run01/imu_poses.csv --extrinsic-json config/T_imu_camera.json --out data/run01/poses.csv
The resulting poses.csv contains the camera trajectory in the world frame.
Step 10. Perform marker-assisted pose-graph optimization
Now combine:
•	VIO camera trajectory.
•	ArUco marker observations.
•	Repeated marker IDs.
•	Marker-map estimates.
Run:
python scripts/pose_graph_optimize.py --poses data/run01/poses.csv --detections data/run01/detections.csv --out results/run01_marker_assisted
This generates:
results/run01_marker_assisted/
    marker_assisted_poses.csv
    marker_map.csv
    optimization_summary.json
The optimizer uses two types of constraints:
1.	VIO constraints preserve relative motion between consecutive camera poses.
2.	Marker constraints connect camera poses to the same fixed marker when it is observed repeatedly.
This is where the marker observations become part of the localization solution rather than simply appearing as visual decorations.
Step 11. Display the trajectory and map
Run:
python scripts/plot_results.py --baseline data/run01/poses.csv --corrected results/run01_marker_assisted/marker_assisted_poses.csv --map results/run01_marker_assisted/marker_map.csv --out results/run01_comparison.png
The generated plot allows you to compare the VIO-only trajectory with the marker-assisted trajectory and view the estimated marker map.
Step 12. Evaluate accuracy
You must prepare an independent ground-truth trajectory:
data/run01/ground_truth.csv
The estimated and ground-truth trajectories must use matching timestamps, coordinate frames, units and reference points.
Run baseline evaluation:
python scripts/evaluate.py --estimated data/run01/poses.csv --ground-truth data/run01/ground_truth.csv --out results/baseline_metrics
Run marker-assisted evaluation:
python scripts/evaluate.py --estimated results/run01_marker_assisted/marker_assisted_poses.csv --ground-truth data/run01/ground_truth.csv --out results/assisted_metrics
Compare the results using:
•	Mean position error.
•	Median position error.
•	RMSE.
•	Maximum position error.
•	Endpoint error.
The position error is:
\[ e_p(k)=\left\|p_{est}(k)-p_{gt}(k)\right\|_2 \]
A lower error indicates closer agreement with the ground truth.
Step 13. Perform the repeat-run experiment
After completing the first run, reuse its marker map.
Record another walk as run02, process it using the same calibration procedure, and then execute:
python scripts/pose_graph_optimize.py --poses data/run02/poses.csv --detections data/run02/detections.csv --known-map results/run01_marker_assisted/marker_map.csv --out results/run02_relocalized
This tests whether the system can use a previously saved marker map to localize in the same room.
The room coordinate frame must be consistent between the two runs.
Step 14. Complete all five experiments
Repeat the workflow for the five required conditions.
Experiment	Practical procedure	Evidence to save
Simple path	Walk straight or in an L shape	Trajectory plot and error
Marker loss	Walk through a region where no marker is visible	VIO continuity and drift
Closed loop	Return to the starting region	Loop-closure comparison
Repeat run	Load the first run's map	Relocalization results
Difficult condition	Test occlusion or poor lighting	Detection rate and error
Step 15. Complete the final submission
Organize your final project folder as follows:
IE415_Final_Project/
│
├── Report/
│   └── Final_Report.pdf
│
├── Source_Code/
│   └── IE415_SLAM_Solution/
│
├── Calibration/
│   └── camera.yaml
│
├── Markers/
│   └── marker_images/
│
├── Dataset/
│   ├── run01/
│   └── run02/
│
├── Results/
│   ├── marker_map.csv
│   ├── trajectory_plots/
│   └── evaluation/
│
└── Demonstration/
    └── project_demo.mp4
The handout also asks for a proposal, system design document, working prototype, source code and build instructions, representative dataset, technical report, demonstration video, and final presentation. 
Project.pdf
Part 3 — Recommended order of work
Use this checklist to track your progress.
Project progress
0/18 completed
Install Python, VS Code and dependencies
Extract and open the source-code package
Connect camera and IMU
Generate and print ArUco markers
Set up markers in the room and measure their size
Capture chessboard images
Calibrate the camera
Record camera and IMU data
Detect ArUco markers in the recorded video
Install and configure ROS 2 and OpenVINS
Run VIO-only estimation
Convert IMU poses into camera poses
Run marker-assisted pose-graph optimization
Plot the map and trajectory
Prepare independent ground truth
Evaluate baseline and marker-assisted results
Complete all five experiments
Prepare final report and demonstration
Reset checklist
Important notes before you start
•	The source-code ZIP is a starter implementation, not a completely configured, plug-and-play SLAM application.
•	OpenVINS must be installed separately.
•	You must supply the actual camera and IMU calibration.
•	You must verify the marker size and coordinate transformations.
•	Synthetic testing is not a substitute for real room experiments.
•	Do not report invented accuracy values.
My recommendation: Start with Steps 1–7 and get camera recording, IMU recording, camera calibration and ArUco detection working first. Only after these work should you move to OpenVINS and pose-graph optimization. This will make debugging much easier.

