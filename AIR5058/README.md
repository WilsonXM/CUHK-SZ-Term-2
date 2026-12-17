# AIR5058 | Dual UR5e handover in MuJoCo

Two UR5e arms pass a blue block from one Robotiq 2F-85 gripper to the other in midair. The left arm picks up the block and carries it into the shared workspace. The right arm grasps the opposite end and takes the load. Once the left arm withdraws, the right arm places the block in the green target area and returns home.

The transfer depends on physical contact. The left gripper releases only after all four fingers have touched the raised block continuously for 0.20 seconds while its speed stays below 0.025 m/s. MuJoCo simulates the block's motion under gravity, friction, and contact forces.

## Quick start

**Tested on Windows with Python 3.13.5 and MuJoCo 4.2.0.** The source package includes the robot models, meshes, and camera marker. OpenGL support is required even without the viewer because the simulation renders camera images.

### First run

1. If the source files came in a ZIP archive, extract the entire archive. Keep the folders together.
2. Open PowerShell in the folder containing `run.cmd`, `requirements.txt`, and this README. Run all commands below from that folder.
3. Check that `python --version` reports Python 3.13.x. If your Windows Python launcher manages several versions, use `py -3.13` in place of `python` in the first command.
4. Create a local virtual environment, install the dependencies, and launch the simulation.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\run.cmd
```

The first installation may need internet access to download Python packages. Once installed, the simulation runs locally without a network connection. No environment activation is required.

### Run another trial

Double-click [run.cmd](run.cmd) or use one of these commands. The launcher automatically uses the `.venv` created in this folder.

```powershell
# Watch a standard trial.
.\run.cmd --seed 0

# Watch a trial with camera dropouts and a possible gripper release.
.\run.cmd --seed 2 --dropout-prob 0.2 --fault-prob 0.2
```

The viewer shows the current phase, the number of fingers touching the block on each gripper, and any active disturbance. It closes automatically after the trial. Check `final_condition` in the output JSON for the result.

### Run without the viewer

Use the Python entry point directly to run a single trial or a batch. The following commands use the environment created in **First run**.

```powershell
$python = ".\.venv\Scripts\python.exe"
$entry = ".\tools\dual_ur5e_with_gripper_camera.py"
& $python $entry --seed 0 --quiet
```

To run ten consecutive trials with a shared output directory, use the same PowerShell session.

```powershell
$batch = Get-Date -Format yyyyMMdd_HHmmss
0..9 | ForEach-Object {
    & $python $entry --seed $_ --quiet --log-dir "logs/batch_$batch"
}
```

## Folder structure

```text
AIR5058/
├── README.md
├── .gitignore
├── requirements.txt
├── run.cmd
├── tools/
│   ├── dual_ur5e_with_gripper_camera.py
│   ├── aruco_pose_estimation.py
│   ├── control.py
│   └── handover.py
├── models/
│   ├── dual_ur5e_with_gripper_camera.xml
│   └── aruco.png
├── third_party/
│   ├── universal_robots_ur5e/
│   │   ├── ur5e_with_gripper.xml
│   │   ├── assets/                    (20 OBJ meshes)
│   │   └── LICENSE
│   └── robotiq_2f85/
│       ├── 2f85.xml
│       ├── assets/                    (8 STL meshes)
│       └── LICENSE
└── logs/
    └── <experiment>/
        ├── log_<seed>.csv
        └── result_<seed>.json
```

## File guide

### Setup and simulation

| File | Purpose |
| --- | --- |
| [README.md](README.md) | Setup, trial settings, file references, and results. |
| [run.cmd](run.cmd) | Starts the Windows viewer and forwards command-line options to Python. |
| [requirements.txt](requirements.txt) | Pins MuJoCo, Mink, DAQP, NumPy, and OpenCV Contrib. |
| [.gitignore](.gitignore) | Excludes local environments, caches, editor settings, and dependency archives. This file is optional for running the simulation. |
| [dual_ur5e_with_gripper_camera.py](tools/dual_ur5e_with_gripper_camera.py) | Loads the scene, samples poses and disturbances, runs the simulation loop, and saves results. |
| [aruco_pose_estimation.py](tools/aruco_pose_estimation.py) | Detects the ArUco marker in the overhead camera image and estimates the initial block pose using the known marker plane. |
| [control.py](tools/control.py) | Solves inverse kinematics with Mink and DAQP, commands joints and grippers, and counts finger contacts. |
| [handover.py](tools/handover.py) | Selects motion targets and checks grasp stability, release conditions, timeouts, and placement success. |

### Scene and robot assets

Keep the relative paths below intact. MuJoCo loads the scene, which instantiates the same arm model twice. Each arm attaches a gripper. Both robot models come from MuJoCo Menagerie.

| File or directory | Purpose |
| --- | --- |
| [Scene XML](models/dual_ur5e_with_gripper_camera.xml) | Defines the table, robot mounts, camera, movable block, grasp sites, and target area. |
| [aruco.png](models/aruco.png) | Marker texture on the top face of the block. |
| [UR5e XML](third_party/universal_robots_ur5e/ur5e_with_gripper.xml) | Defines the arm links, joints, actuators, materials, and gripper attachment. |
| [UR5e meshes](third_party/universal_robots_ur5e/assets/) | OBJ geometry for the base, shoulder, upper arm, forearm, and three wrist links. |
| [Robotiq XML](third_party/robotiq_2f85/2f85.xml) | Defines the gripper mechanism, finger pads, contact parameters, and actuator. |
| [Robotiq meshes](third_party/robotiq_2f85/assets/) | STL geometry for the mount, base, linkage, and finger pads. |
| [UR5e license](third_party/universal_robots_ur5e/LICENSE) and [Robotiq license](third_party/robotiq_2f85/LICENSE) | Copyright notices and redistribution terms for the two model packages. |

<details>
<summary>Complete mesh inventory</summary>

| Directory | Files |
| --- | --- |
| `third_party/universal_robots_ur5e/assets/` | `base_0.obj`, `base_1.obj`, `shoulder_0.obj`, `shoulder_1.obj`, `shoulder_2.obj`, `upperarm_0.obj`, `upperarm_1.obj`, `upperarm_2.obj`, `upperarm_3.obj`, `forearm_0.obj`, `forearm_1.obj`, `forearm_2.obj`, `forearm_3.obj`, `wrist1_0.obj`, `wrist1_1.obj`, `wrist1_2.obj`, `wrist2_0.obj`, `wrist2_1.obj`, `wrist2_2.obj`, `wrist3.obj` |
| `third_party/robotiq_2f85/assets/` | `base_mount.stl`, `base.stl`, `driver.stl`, `coupler.stl`, `follower.stl`, `spring_link.stl`, `pad.stl`, `silicone_pad.stl` |

</details>

## Trial settings

| Option | Default | Effect |
| --- | --- | --- |
| `--seed` | `0` | Sets the random seed for initial poses, observations, and faults. |
| `--viewer` | Off in Python | Opens the viewer. The Windows launcher enables it automatically. |
| `--quiet` | Off | Suppresses phase messages and keeps the final JSON output. |
| `--position-noise` | `0.001` | Standard deviation of position noise on each axis, in meters. |
| `--yaw-noise` | `0.002` | Standard deviation of yaw noise, in radians. |
| `--dropout-prob` | `0` | Probability of skipping a camera sample before the first grasp. |
| `--fault-prob` | `0` | Probability of scheduling one forced gripper release per trial. |
| `--max-steps` | `60000` | Step limit. Each step advances the simulation by 0.002 seconds. |
| `--log-dir` | `logs/run_<timestamp>` | Output folder. Relative paths start at the project directory. Reusing a folder and seed overwrites that seed's files. |

### Initial poses

Each trial samples independent, continuous uniform offsets for X, Y, and yaw. The initial height stays fixed. Reuse a seed with the same code version to reproduce the initial scene.

| Item | Nominal center (X, Y) in meters | Offset on each axis | Yaw |
| --- | --- | --- | --- |
| Blue block | (-0.27, -0.16) | -7 to +7 cm | -25 to +25 degrees |
| Green target | (0.15, 0.00) | -5 to +5 cm | -20 to +20 degrees |

### Sensing and disturbances

- **Camera.** Before the left gripper secures the block, the camera samples every 0.1 seconds. A missed sample leaves the last estimate in use. If no valid observation arrives within the first second, the trial ends with `FAILED_DETECTION`.
- **Pose feedback.** After grasping, the controller uses the simulated block pose because the grippers can obscure the marker. Both observation sources receive independent zero-mean Gaussian position and yaw noise.
- **Gripper release.** If a fault is scheduled, the simulator chooses one of three phases with equal probability and samples a delay of 100 to 349 steps uniformly. The left gripper opens during `PICK_UP` or `HANDOVER`. The right gripper opens during `PLACE`. Loss of contact ends the trial with `FAILED_GRASP_FAULT`.

## Results and recorded trials

A successful trial ends with `FINISH`. Both grippers must have released the block, the right arm must have returned to its home pose, and the block must have settled within 25 mm of the target center. The final check uses 3D position and speed. It does not impose a yaw tolerance.

Each trial writes two files under [logs/](logs/).

| File | Contents |
| --- | --- |
| `log_<seed>.csv` | Samples every 0.1 seconds and at phase transitions. Includes time, phase, block and gripper positions, yaw, contact counts, gripper commands, tracking errors, and disturbance flags. |
| `result_<seed>.json` | Records the outcome, seed, sampled poses, simulation time, final position error, and fault settings. Current runs also record the handover height and duration of stable shared contact. |

Positions and distances use meters, time uses seconds, and measured angles use radians. The `yaw_deg` fields inside `uniform_pose_half_ranges` use degrees. Check `fault_triggered` to see whether a scheduled release occurred. The included results store the original computer's absolute path in `csv_log`. To view a recorded trajectory locally, open the CSV with the matching seed next to its JSON file.

### Included experiments

| Directory | Recorded trials |
| --- | --- |
| [Expanded initial poses](logs/expanded_20261217_163651/) | Seeds 0-9, default noise, no injected dropouts or releases. All 10 trials succeeded. |
| [Combined disturbances](logs/disturbed_20261217_163707/) | Same initial poses, 20% dropout probability per camera sample and 20% release probability per trial. Eight of ten trials succeeded. See [comparison.json](logs/disturbed_20261217_163707/comparison.json). |
| [Dropout controls](logs/dropout_control_20261217_163747/) | Seeds 2 and 7 with dropouts only. The [full loss test](logs/dropout_control_20261217_163747/full_loss/) uses seed 0 and skips every camera sample. |
| [Earlier validation](logs/validation_20261217_160132/) | Ten trials using the previous, narrower pose ranges. See [summary.json](logs/validation_20261217_160132/summary.json). |
| [Initial timeout](logs/run_20261217_153709/) and [successful handover](logs/run_20261217_160147_128223/) | Two historical runs from earlier controller versions. Their initial poses and log fields can differ from current runs. |
