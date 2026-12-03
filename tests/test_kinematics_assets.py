# SPDX-License-Identifier: Apache-2.0

from __future__ import annotations

import math
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
from piper_sdk.kinematics.piper_fk import C_PiperForwardKinematics


ROOT = Path(__file__).resolve().parents[1]
URDF_PATH = ROOT / "assets/urdf/piper_with_gripper.urdf"
MJCF_PATH = ROOT / "assets/mjcf/piper_mujoco/PIPER.xml"
VARIANT_MJCF_PATHS = (
    ROOT
    / "assets/mjcf/piper_mujoco/Variant/Unimanual_PIPER_withTable/"
    "Unimanual_PIPER_withTable.xml",
    ROOT
    / "assets/mjcf/piper_mujoco/Variant/Bimanual_PIPER_withTable_aloha/"
    "Bimanual_PIPER_withTable_aloha.xml",
    ROOT
    / "assets/mjcf/piper_mujoco/Variant/Bimanual_PIPER_withTable_aloha2/"
    "Bimanual_PIPER_withTable_aloha2.xml",
)

TEST_POSES: tuple[tuple[float, ...], ...] = (
    (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    (0.0, 1.57, -1.3485, 0.0, 0.0, 0.0),
    (0.35, 0.95, -1.25, -0.45, 0.65, 0.30),
    (-0.69, 0.84, -1.35, 0.05, 1.20, -0.08),
    (1.10, 1.45, -2.10, 0.85, -0.90, 1.25),
    (-1.40, 2.20, -1.80, -1.10, 0.40, -1.50),
)


def _rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def _rotation_error_deg(r1: np.ndarray, r2: np.ndarray) -> float:
    cos_angle = (float(np.trace(r1.T @ r2)) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, cos_angle))))


def _urdf_link6_pose(urdf_path: Path, q: tuple[float, ...]) -> np.ndarray:
    root = ET.parse(urdf_path).getroot()
    transform = np.eye(4)
    for index in range(1, 7):
        joint = root.find(f"joint[@name='joint{index}']")
        if joint is None:
            raise AssertionError(f"Missing joint{index} in {urdf_path}")
        origin = joint.find("origin")
        if origin is None:
            raise AssertionError(f"Missing origin on joint{index} in {urdf_path}")
        xyz = [float(value) for value in origin.attrib["xyz"].split()]
        rpy = [float(value) for value in origin.attrib["rpy"].split()]

        joint_tf = np.eye(4)
        joint_tf[:3, :3] = _rpy_to_matrix(*rpy)
        joint_tf[:3, 3] = xyz

        rot_q = np.eye(4)
        rot_q[:3, :3] = _rpy_to_matrix(0.0, 0.0, q[index - 1])
        transform = transform @ joint_tf @ rot_q
    return transform


def _mujoco_link6_pose(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    q: tuple[float, ...],
) -> np.ndarray:
    data.qpos[:] = 0.0
    for index in range(1, 7):
        joint_id = mujoco.mj_name2id(
            model,
            mujoco.mjtObj.mjOBJ_JOINT,
            f"joint{index}",
        )
        data.qpos[model.jnt_qposadr[joint_id]] = q[index - 1]
    mujoco.mj_forward(model, data)

    link6_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "link6")
    transform = np.eye(4)
    transform[:3, :3] = data.xmat[link6_id].reshape(3, 3)
    transform[:3, 3] = data.xpos[link6_id]
    return transform


class KinematicsAssetsTest(unittest.TestCase):
    def test_urdf_and_mjcf_link6_fk_are_isomorphic(self) -> None:
        model = mujoco.MjModel.from_xml_path(str(MJCF_PATH))
        data = mujoco.MjData(model)

        for q in TEST_POSES:
            with self.subTest(q=q):
                urdf_tf = _urdf_link6_pose(URDF_PATH, q)
                mjcf_tf = _mujoco_link6_pose(model, data, q)
                pos_diff_mm = (
                    float(np.linalg.norm(urdf_tf[:3, 3] - mjcf_tf[:3, 3])) * 1000.0
                )
                rot_diff_deg = _rotation_error_deg(urdf_tf[:3, :3], mjcf_tf[:3, :3])

                self.assertLess(pos_diff_mm, 0.01)
                self.assertLess(rot_diff_deg, 0.001)

    def test_urdf_and_mjcf_match_sdk_dh_offset_v163_plus(self) -> None:
        """URDF and MJCF must use the >= S-V1.6-3 (dh_is_offset=1) +2/-2 deg offset.

        The upstream piper_description_v100 CAD retains a 1.4165 mm joint6 Z flange
        offset relative to piper_sdk's 6-parameter DH table, whereas regressing to
        dh_is_offset=0 introduces a ~10 mm workspace-wide error.
        """
        fk_new = C_PiperForwardKinematics(dh_is_offset=0x01)
        fk_old = C_PiperForwardKinematics(dh_is_offset=0x00)
        model = mujoco.MjModel.from_xml_path(str(MJCF_PATH))
        data = mujoco.MjData(model)

        for q in TEST_POSES:
            with self.subTest(q=q):
                sdk_new = fk_new.CalFK(list(q))[-1]
                sdk_old = fk_old.CalFK(list(q))[-1]
                sdk_new_xyz_m = np.array(sdk_new[:3], dtype=float) / 1000.0
                sdk_old_xyz_m = np.array(sdk_old[:3], dtype=float) / 1000.0
                sdk_new_rot = _rpy_to_matrix(
                    *(math.radians(angle) for angle in sdk_new[3:6])
                )

                for source, tf in (
                    ("urdf", _urdf_link6_pose(URDF_PATH, q)),
                    ("mjcf", _mujoco_link6_pose(model, data, q)),
                ):
                    err_new_mm = (
                        float(np.linalg.norm(tf[:3, 3] - sdk_new_xyz_m)) * 1000.0
                    )
                    err_old_mm = (
                        float(np.linalg.norm(tf[:3, 3] - sdk_old_xyz_m)) * 1000.0
                    )
                    rot_err_deg = _rotation_error_deg(tf[:3, :3], sdk_new_rot)

                    self.assertLess(
                        err_new_mm,
                        1.6,
                        f"{source} FK deviates from dh_is_offset=1: {err_new_mm:.3f} mm",
                    )
                    self.assertLess(
                        rot_err_deg,
                        0.01,
                        f"{source} orientation deviates from dh_is_offset=1: "
                        f"{rot_err_deg:.4f} deg",
                    )
                    self.assertGreater(
                        err_old_mm,
                        8.0,
                        f"{source} unexpectedly close to legacy dh_is_offset=0 model",
                    )

    def test_variant_mjcf_arms_match_primary_link2_and_link3_quaternions(self) -> None:
        primary_root = ET.parse(MJCF_PATH).getroot()
        expected_link2_quat = primary_root.find(".//body[@name='link2']").attrib["quat"]  # type: ignore[union-attr]
        expected_link3_quat = primary_root.find(".//body[@name='link3']").attrib["quat"]  # type: ignore[union-attr]

        for variant_path in VARIANT_MJCF_PATHS:
            with self.subTest(path=variant_path.name):
                root = ET.parse(variant_path).getroot()
                link2_bodies = [
                    body
                    for body in root.iter("body")
                    if body.attrib.get("name", "").endswith("link2")
                ]
                link3_bodies = [
                    body
                    for body in root.iter("body")
                    if body.attrib.get("name", "").endswith("link3")
                ]
                self.assertTrue(link2_bodies)
                self.assertEqual(len(link2_bodies), len(link3_bodies))
                for body in link2_bodies:
                    self.assertEqual(body.attrib.get("quat"), expected_link2_quat)
                for body in link3_bodies:
                    self.assertEqual(body.attrib.get("quat"), expected_link3_quat)


if __name__ == "__main__":
    unittest.main()
