"""Command-line entry point for the dual UR5e transfer simulation."""

import argparse
import csv
import json
import threading
import time
from datetime import datetime
from pathlib import Path

import mujoco
import numpy as np

from aruco_pose_estimation import ArucoPoseEstimation
from control import Servo, yaw_matrix, yaw_of
from handover import Transfer

ROOT = Path(__file__).resolve().parents[1]

# Half-widths for independent uniform draws around the two nominal poses.
POSE_RANGES = {
    "object": {"xy_m": 0.07, "yaw_deg": 25.0},
    "target": {"xy_m": 0.05, "yaw_deg": 20.0},
}


def parse_args():
    parser = argparse.ArgumentParser(description="dual_ur5e_with_gripper_camera")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--quiet", action="store_true")
    parser.add_argument("--position-noise", type=float, default=0.001)
    parser.add_argument("--yaw-noise", type=float, default=0.002)
    parser.add_argument("--dropout-prob", type=float, default=0.0)
    parser.add_argument("--fault-prob", type=float, default=0.0)
    parser.add_argument("--max-steps", type=int, default=60000)
    parser.add_argument("--log-dir", type=Path, default=Path("logs") / datetime.now().strftime("run_%Y%m%d_%H%M%S_%f"))
    args = parser.parse_args()
    if not (0 <= args.dropout_prob <= 1 and 0 <= args.fault_prob <= 1):
        parser.error("Probabilities must be in [0, 1]")
    if args.position_noise < 0 or args.yaw_noise < 0 or args.max_steps < 1:
        parser.error("Noise must be nonnegative and max-steps must be positive")
    return args


def sample_pose(rng, x, y, *, xy_m, yaw_deg):
    dx, dy = rng.uniform(-xy_m, xy_m, size=2)
    yaw = np.deg2rad(rng.uniform(-yaw_deg, yaw_deg))
    return np.array([x + dx, y + dy, 0.792]), yaw


def yaw_quaternion(angle):
    return [np.cos(angle / 2), 0., 0., np.sin(angle / 2)]


def open_viewer(model, data):
    from mujoco import viewer
    window = viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False)
    with window.lock():
        window.cam.lookat[:] = [0., 0., 0.96]
        window.cam.distance = 2.15
        window.cam.azimuth = 95.
        window.cam.elevation = -26.
    return window


def main(parameters):
    log_dir = (ROOT / parameters.log_dir).resolve()
    log_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(parameters.seed)
    model = mujoco.MjModel.from_xml_path(
        str(ROOT / "models" / "dual_ur5e_with_gripper_camera.xml")
    )
    data = mujoco.MjData(model)
    initial_object_position, initial_yaw = sample_pose(rng, -0.27, -0.16, **POSE_RANGES["object"])
    data.joint("object_joint").qpos[:] = [*initial_object_position, *yaw_quaternion(initial_yaw)]
    target_position, target_yaw = sample_pose(rng, 0.15, 0., **POSE_RANGES["target"])
    for marker in (model.geom("placement"), model.site("placement_center")):
        marker.pos[:2] = target_position[:2]
        marker.quat[:] = yaw_quaternion(target_yaw)

    def log(*values):
        if not parameters.quiet:
            print(*values)

    fault_enabled = rng.random() < parameters.fault_prob
    fault_condition = rng.choice(["PICK_UP", "HANDOVER", "PLACE"])
    fault_step = int(rng.integers(100, 350))
    servo = Servo(model, data)
    task = Transfer(servo, (target_position, yaw_matrix(target_yaw)), log)
    camera = ArucoPoseEstimation(model)
    viewer = None
    csv_path = log_dir / f"log_{parameters.seed}.csv"
    fault_done = False
    dropout = False
    estimate = None
    condition = "TIMEOUT"
    try:
        if parameters.viewer:
            existing = set(threading.enumerate())
            viewer = open_viewer(model, data)
            render_threads = set(threading.enumerate()) - existing
            frame_time = time.perf_counter()
        with csv_path.open("w", newline="") as output:
            writer = csv.writer(output)
            writer.writerow(["time", "condition", "object_x", "object_y", "object_z", "object_yaw",
                             "left_x", "left_y", "left_z", "right_x", "right_y", "right_z",
                             "dropout", "has_fault", "left_contacts", "right_contacts",
                             "left_closed", "right_closed", "left_error", "right_error"])
            for step in range(parameters.max_steps):
                if viewer is not None and not viewer.is_running():
                    condition = "CANCELLED"
                    break
                obj = data.body("object")
                rotation = obj.xmat.reshape(3, 3)
                # Use the camera until grasp. Retain the original noisy simulated
                # pose sensor during transport when the marker may be occluded.
                measurement = None
                if task.acquired:
                    dropout = False
                    measurement = obj.xpos, rotation
                elif step % 50 == 0:
                    if rng.random() >= parameters.dropout_prob:
                        measurement = camera.estimate(data)
                    dropout = measurement is None
                if measurement is not None:
                    estimate = (measurement[0] + rng.normal(0, parameters.position_noise, 3),
                                yaw_matrix(rng.normal(0, parameters.yaw_noise)) @ measurement[1])
                if estimate is None:
                    if step >= 500:
                        condition = "FAILED_DETECTION"
                        break
                    mujoco.mj_step(model, data)
                    continue

                phase = task.phase
                fault = fault_enabled and phase == fault_condition and task.elapsed >= fault_step * model.opt.timestep
                fault_done |= fault
                lc, rc = servo.left.contacts(), servo.right.contacts()
                task.update(estimate, lc, rc, fault)
                if step % 50 == 0 or phase != task.phase:
                    writer.writerow([data.time, phase, *obj.xpos, yaw_of(rotation),
                                     *servo.left.pinch.xpos, *servo.right.pinch.xpos,
                                     int(dropout), int(fault), lc, rc,
                                     int(task.left_closed), int(task.right_closed), *task.errors])
                if task.phase.startswith("FAILED") or task.phase == "FINISH":
                    condition = task.phase
                    break
                servo.step()
                if viewer is not None and step % 8 == 0:
                    status = "Grasp fault" if fault else "Camera dropout" if dropout else "Normal"
                    viewer.set_texts((None, None, "Phase\nContacts (L / R)\nSensor / grip",
                                      f"{phase}\n{lc} / {rc}\n{status}"))
                    viewer.sync()
                    delay = 8 * model.opt.timestep - (time.perf_counter() - frame_time)
                    if delay > 0:
                        time.sleep(delay)
                    frame_time = time.perf_counter()
            if viewer is not None and viewer.is_running():
                viewer.set_texts((None, None, "Result", condition))
                viewer.sync()
                time.sleep(1.0)
    finally:
        camera.close()
        if viewer is not None:
            viewer.close()
            # MuJoCo closes asynchronously. Let the rendering thread release
            # the GLFW window before the interpreter terminates on Windows.
            for thread in render_threads:
                thread.join(timeout=3)

    final_position = data.body("object").xpos.copy()
    final_error = float(np.linalg.norm(final_position - target_position))

    result = {
        "seed": parameters.seed,
        "uniform_pose_half_ranges": POSE_RANGES,
        "FINISH": condition == "FINISH",
        "final_condition": condition,
        "simulation_time": float(data.time),
        "initial_position": initial_object_position.tolist(),
        "initial_yaw": float(initial_yaw),
        "target_position": target_position.tolist(),
        "target_yaw": float(target_yaw),
        "final_position": final_position.tolist(),
        "final_error": final_error,
        "position_noise": parameters.position_noise,
        "yaw_noise": parameters.yaw_noise,
        "dropout_prob": parameters.dropout_prob,
        "fault_prob": parameters.fault_prob,
        "fault_enabled": bool(fault_enabled),
        "fault_condition": str(fault_condition),
        "fault_triggered": bool(fault_done),
        "dual_grip_seconds": task.shared_time,
        "max_weak_grip_seconds": task.max_weak_time,
        "handover_height": task.release_height,
        "csv_log": str(csv_path),
        "last_phase": phase if estimate is not None else "DETECTION",
    }

    result_path = log_dir / f"result_{parameters.seed}.json"
    result_path.write_text(json.dumps(result, indent=2))

    print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main(parse_args())
