from pathlib import Path

import cv2
import mujoco
import numpy as np


class ArucoPoseEstimation:
    def __init__(self, model):
        self.model = model
        self.renderer = mujoco.Renderer(model, height=960, width=1280)
        height, width = 960, 1280
        focal_length = height / (2 * np.tan(np.deg2rad(model.cam_fovy[0]) / 2))
        self.camera_matrix = np.array(
            [
                [focal_length, 0.0, (width - 1) / 2],
                [0.0, focal_length, (height - 1) / 2],
                [0.0, 0.0, 1.0],
            ]
        )
        self.aruco_size = 0.05
        half = self.aruco_size / 2
        self.aruco_points = np.array(
            [
                [-half, half, 0.0],
                [half, half, 0.0],
                [half, -half, 0.0],
                [-half, -half, 0.0],
            ]
        )
        self.aruco_to_object = np.diag([-1.0, -1.0, 1.0])
        self.aruco_offset = np.array([0.0, 0.0, 0.0405])
        parameters = cv2.aruco.DetectorParameters()
        parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), parameters
        )
        self.last_image = None

    def estimate(self, data):
        self.renderer.update_scene(data, camera=0)
        image = self.renderer.render()
        self.last_image = image.copy()
        enlarged = cv2.resize(
            cv2.cvtColor(image, cv2.COLOR_RGB2GRAY),
            None,
            fx=2,
            fy=2,
            interpolation=cv2.INTER_CUBIC,
        )
        corners, ids, _ = self.detector.detectMarkers(enlarged)
        if ids is None or len(ids) == 0 or 0 not in ids:
            return None

        ids = ids.flatten()
        matches = np.flatnonzero(ids == 0)
        if len(matches) == 0:
            return None

        aruco_index = int(matches[0])
        camera_position = data.cam_xpos[0].copy()
        camera_rotation = data.cam_xmat[0].reshape(3, 3).copy()
        camera_to_world = camera_rotation @ np.diag([1.0, -1.0, -1.0])

        world_corners = []

        for u, v in (corners[aruco_index][0] / 2.0).astype(np.float64):
            camera = np.array(
                [
                    (u - self.camera_matrix[0, 2]) / self.camera_matrix[0, 0],
                    (v - self.camera_matrix[1, 2]) / self.camera_matrix[1, 1],
                    1.0,
                ]
            )

            world = camera_to_world @ camera

            world_corners.append(
                camera_position + (0.8325 - camera_position[2]) / world[2] * world
            )

        world_corners = np.array(world_corners)

        target = world_corners - world_corners.mean(axis=0)

        u, _, vt = np.linalg.svd(
            (self.aruco_points - self.aruco_points.mean(axis=0)).T @ target
        )

        rotation_world_to_marker = vt.T @ u.T

        if np.linalg.det(rotation_world_to_marker) < 0:
            vt[-1] *= -1
            rotation_world_to_marker = vt.T @ u.T

        rotation_world_to_object = rotation_world_to_marker @ self.aruco_to_object

        object_position = (
            world_corners.mean(axis=0) - rotation_world_to_object @ self.aruco_offset
        )
        return object_position, rotation_world_to_object

    def close(self):
        self.renderer.close()


if __name__ == "__main__":
    path = Path(__file__).resolve().parents[1] / "models" / "dual_ur5e_with_gripper_camera.xml"
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    estimator = ArucoPoseEstimation(model)
    result = estimator.estimate(data)
    if result is None:
        raise RuntimeError("aruco was not detected.")

    estimated_position, estimated_rotation = result
    position = data.body("object").xpos.copy()
    print(f"estimated object position: {estimated_position}")
    print(f"object position: {position}")
    print(f"position error(m): {np.linalg.norm(estimated_position - position)}")
    print(f"estimated object rotation: {estimated_rotation}")
    estimator.close()
