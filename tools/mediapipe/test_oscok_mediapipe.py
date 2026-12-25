#!/usr/bin/env python3
"""Dependency-free unit tests for the MediaPipe Pose -> VRChat OSC mapping."""

from __future__ import annotations

import math
import socket
import unittest
from dataclasses import dataclass
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
import oscok_mediapipe as om


@dataclass
class Landmark:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    visibility: float = 0.0
    presence: float = 0.0


def standing_world(turn_degrees: float = 0.0, facing_away: bool = False) -> list[Landmark]:
    """MediaPipe-style metric world landmarks, +y down and origin at the hips."""
    landmarks = [Landmark() for _ in range(33)]

    def put(index: int, x: float, y: float, z: float = 0.0) -> None:
        landmarks[index] = Landmark(x, y, z, 0.99, 0.99)

    put(om.NOSE, 0.0, -0.66, -0.10)
    put(om.LEFT_EAR, 0.08, -0.68)
    put(om.RIGHT_EAR, -0.08, -0.68)
    put(om.LEFT_SHOULDER, 0.20, -0.50)
    put(om.RIGHT_SHOULDER, -0.20, -0.50)
    put(om.LEFT_ELBOW, 0.24, -0.24)
    put(om.RIGHT_ELBOW, -0.24, -0.24)
    put(om.LEFT_WRIST, 0.24, 0.02)
    put(om.RIGHT_WRIST, -0.24, 0.02)
    put(om.LEFT_HIP, 0.10, 0.0)
    put(om.RIGHT_HIP, -0.10, 0.0)
    put(om.LEFT_KNEE, 0.11, 0.45)
    put(om.RIGHT_KNEE, -0.11, 0.45)
    put(om.LEFT_ANKLE, 0.12, 0.88)
    put(om.RIGHT_ANKLE, -0.12, 0.88)
    put(om.LEFT_HEEL, 0.12, 0.90, 0.04)
    put(om.RIGHT_HEEL, -0.12, 0.90, 0.04)
    put(om.LEFT_FOOT_INDEX, 0.12, 0.91, -0.12)
    put(om.RIGHT_FOOT_INDEX, -0.12, 0.91, -0.12)

    radians = math.radians(turn_degrees)
    c, s = math.cos(radians), math.sin(radians)
    for landmark in landmarks:
        if landmark.visibility == 0.0:
            continue
        x, z = landmark.x, landmark.z
        landmark.x = c * x + s * z
        landmark.z = -s * x + c * z
        if facing_away:
            landmark.x = -landmark.x
            landmark.z = -landmark.z
    return landmarks


def near(actual: float, expected: float, tolerance: float = 0.05) -> bool:
    return abs(math.remainder(actual - expected, 360.0)) <= tolerance


class MappingTests(unittest.TestCase):
    def poses(self, landmarks: list[Landmark], **kwargs: object) -> dict[str, om.TrackerPose]:
        options = om.MapperOptions(roles=frozenset(om.ROLE_ORDER), **kwargs)
        return {pose.role: pose for pose in om.map_pose(landmarks, options)}

    def test_facing_camera_has_zero_torso_yaw(self) -> None:
        poses = self.poses(standing_world())
        self.assertTrue(all(pose.valid for pose in poses.values()))
        self.assertTrue(near(poses["hip"].rotation.y, 0.0))
        self.assertTrue(near(poses["chest"].rotation.y, 0.0))
        self.assertAlmostEqual(poses["hip"].position[0], 0.0, places=5)
        self.assertAlmostEqual(poses["hip"].position[1], 0.9, places=5)
        self.assertAlmostEqual(poses["hip"].position[2], 0.0, places=5)
        self.assertAlmostEqual(poses["chest"].position[1], 0.9 + 0.4125, places=4)
        self.assertLess(poses["left_foot"].position[0], 0.0)
        self.assertGreater(poses["right_foot"].position[0], 0.0)
        self.assertAlmostEqual(poses["left_foot"].position[1], 0.9 - 0.905, places=4)
        self.assertAlmostEqual(poses["right_foot"].position[1], 0.9 - 0.905, places=4)
        self.assertTrue(near(poses["left_elbow"].rotation.z, 0.0, 0.2))
        self.assertTrue(near(poses["head"].rotation.y, 0.0))

    def test_facing_away_is_recognized(self) -> None:
        poses = self.poses(standing_world(facing_away=True))
        self.assertTrue(near(poses["hip"].rotation.y, 180.0))
        self.assertTrue(near(poses["chest"].rotation.y, 180.0))
        self.assertTrue(near(poses["head"].rotation.y, 180.0))

    def test_turned_torso_rotates_hip_and_chest(self) -> None:
        poses = self.poses(standing_world(turn_degrees=30.0))
        self.assertTrue(near(poses["hip"].rotation.y, 30.0))
        self.assertTrue(near(poses["chest"].rotation.y, 30.0))
        self.assertTrue(near(poses["head"].rotation.y, 30.0))

    def test_torso_tilt_is_removed_unless_requested(self) -> None:
        # The raised-arm pose has shoulders closer to the camera than hips.
        landmarks = standing_world()
        for index in (om.LEFT_SHOULDER, om.RIGHT_SHOULDER, om.LEFT_ELBOW, om.RIGHT_ELBOW, om.LEFT_WRIST, om.RIGHT_WRIST):
            landmarks[index].z = -0.12
        stabilised = self.poses(landmarks)
        self.assertEqual(stabilised["hip"].rotation.x, 0.0)
        self.assertEqual(stabilised["hip"].rotation.z, 0.0)
        self.assertEqual(stabilised["chest"].rotation.x, 0.0)
        self.assertEqual(stabilised["chest"].rotation.z, 0.0)
        tilted = self.poses(landmarks, torso_tilt=True)
        self.assertGreater(abs(tilted["hip"].rotation.x), 5.0)
        self.assertGreater(abs(tilted["chest"].rotation.x), 5.0)
        self.assertAlmostEqual(tilted["hip"].rotation.y, stabilised["hip"].rotation.y, places=3)

    def test_scale_applies_to_positions_not_angles(self) -> None:
        normal = self.poses(standing_world(), distance=1.0)
        scaled = self.poses(standing_world(), distance=1.0, scale=2.0)
        self.assertAlmostEqual(scaled["hip"].position[2], 2.0 * normal["hip"].position[2], places=4)
        self.assertTrue(near(scaled["hip"].rotation.y, normal["hip"].rotation.y))

    def test_forward_joints_have_larger_z_than_hips(self) -> None:
        landmarks = standing_world()
        # Closer to the camera means more negative MediaPipe world z.
        landmarks[om.LEFT_ELBOW].z = -0.20
        landmarks[om.LEFT_WRIST].z = -0.35
        landmarks[om.LEFT_KNEE].z = -0.10
        poses = self.poses(landmarks)
        hip_z = poses["hip"].position[2]
        self.assertGreater(poses["left_elbow"].position[2], hip_z)
        self.assertGreater(poses["left_knee"].position[2], hip_z)
        # An arm hanging in front of a bent knee stays in front in tracker coordinates.
        self.assertGreater(poses["left_elbow"].position[2], poses["left_knee"].position[2])

    def test_depth_inversion_is_optional(self) -> None:
        landmarks = standing_world()
        landmarks[om.LEFT_ELBOW].z = -0.20
        default = self.poses(landmarks)
        inverted = self.poses(landmarks, invert_depth=True)
        self.assertAlmostEqual(inverted["left_elbow"].position[2], -default["left_elbow"].position[2], places=4)
        self.assertGreater(default["left_elbow"].position[2], 0.0)
        self.assertLess(inverted["left_elbow"].position[2], 0.0)

    def test_hip_z_offset_moves_only_the_transmitted_hip(self) -> None:
        baseline = self.poses(standing_world())
        shifted = self.poses(standing_world(), hip_z_offset=-0.08)
        self.assertAlmostEqual(shifted["hip"].position[2], baseline["hip"].position[2] - 0.08, places=5)
        for role in ("chest", "head", "left_foot", "right_foot", "left_knee", "right_knee", "left_elbow", "right_elbow"):
            self.assertEqual(shifted[role].position, baseline[role].position)
            self.assertEqual(shifted[role].rotation, baseline[role].rotation)
        # The offset is defined in transmitted coordinates even when optional inversion is enabled.
        inverted = self.poses(standing_world(), invert_depth=True, hip_z_offset=-0.08)
        self.assertAlmostEqual(inverted["hip"].position[2], -0.08, places=5)
        self.assertAlmostEqual(inverted["hip"].rotation.y, baseline["hip"].rotation.y)

    def test_low_confidence_hip_joint_is_rejected(self) -> None:
        landmarks = standing_world()
        landmarks[om.LEFT_HIP].visibility = 0.2
        poses = self.poses(landmarks)
        self.assertFalse(poses["hip"].valid)

    def test_head_has_position_and_yaw_messages(self) -> None:
        poses = self.poses(standing_world())
        messages = om.build_messages(poses.values())
        addresses = [address for address, _values in messages]
        self.assertIn("/tracking/trackers/head/position", addresses)
        self.assertIn("/tracking/trackers/head/rotation", addresses)
        self.assertEqual(len(addresses), 18)
        head_rotation = next(values for address, values in messages if address == "/tracking/trackers/head/rotation")
        self.assertAlmostEqual(head_rotation[0], 0.0)
        self.assertAlmostEqual(head_rotation[1], 0.0)
        self.assertAlmostEqual(head_rotation[2], 0.0)

    def test_roles_default_and_groups(self) -> None:
        self.assertEqual(om.parse_roles(""), frozenset(om.DEFAULT_ROLES))
        self.assertEqual(om.parse_roles("hip"), frozenset({"hip", "head"}))
        self.assertEqual(om.parse_roles("feet"), frozenset({"left_foot", "right_foot", "head"}))
        self.assertEqual(om.parse_roles("all"), frozenset(om.ROLE_ORDER))
        with self.assertRaises(ValueError):
            om.parse_roles("tail")

    def test_table_column_counts(self) -> None:
        poses = self.poses(standing_world())
        options = om.MapperOptions(roles=frozenset(om.ROLE_ORDER))
        rows = [
            om.tabular_header(options.roles),
            om.format_tracked_row(1, 1, list(poses.values()), options.roles),
            om.format_no_person_row(2, options.roles),
        ]
        self.assertTrue(all(len(row.split("\t")) == 57 for row in rows))
        selected = om.MapperOptions().roles
        self.assertTrue(all(len(row.split("\t")) == 27 for row in (om.tabular_header(selected), om.format_no_person_row(1, selected))))


class DepthFusionTests(unittest.TestCase):
    INTRINSICS = (365.0, 365.0, 255.5, 211.5, 512, 424)

    def project(self, actual: list[Landmark]) -> tuple[list[Landmark], object]:
        import numpy as np

        fx, fy, cx, cy, width, height = self.INTRINSICS
        depth = np.zeros((height, width), dtype=np.uint16)
        normalized = [Landmark(visibility=0.0, presence=0.0) for _ in range(33)]
        hip_depth = 2.0 + 0.5 * (actual[om.LEFT_HIP].z + actual[om.RIGHT_HIP].z)
        for index, landmark in enumerate(actual):
            if landmark.visibility == 0.0:
                continue
            z = hip_depth + landmark.z
            nx = (fx * landmark.x / z + cx) / width
            ny = (fy * landmark.y / z + cy) / height
            normalized[index] = Landmark(nx, ny, 0.0, landmark.visibility, landmark.presence)
            u, v = int(round(nx * width)), int(round(ny * height))
            depth[max(0, v - 2):v + 3, max(0, u - 2):u + 3] = int(round(z * 1000.0))
        return normalized, depth

    def test_measured_depth_corrects_flat_monocular_estimates(self) -> None:
        estimated = standing_world()
        for landmark in estimated:
            landmark.z = 0.0
        actual = standing_world()
        actual[om.LEFT_ELBOW].z = -0.20
        actual[om.LEFT_WRIST].z = -0.35
        actual[om.LEFT_KNEE].z = -0.10
        normalized, depth = self.project(actual)
        options = om.MapperOptions(roles=frozenset(om.ROLE_ORDER))
        estimated_poses = {pose.role: pose for pose in om.map_pose(estimated, options)}
        self.assertAlmostEqual(estimated_poses["left_elbow"].position[2], 0.0, places=3)
        fused = om.map_pose_with_depth(estimated, normalized, depth, self.INTRINSICS, options)
        poses = {pose.role: pose for pose in fused}
        self.assertTrue(all(pose.valid for pose in fused))
        self.assertAlmostEqual(poses["hip"].position[2], 0.0, places=3)
        self.assertAlmostEqual(poses["left_elbow"].position[2], 0.20, delta=0.008)
        self.assertAlmostEqual(poses["left_knee"].position[2], 0.10, delta=0.008)
        self.assertAlmostEqual(poses["left_elbow"].position[1], 0.9 + 0.24, delta=0.008)
        self.assertGreater(poses["left_elbow"].position[2], poses["left_knee"].position[2])

    def test_invalid_depth_falls_back_to_mediapipe_world(self) -> None:
        import numpy as np

        estimated = standing_world()
        for landmark in estimated:
            landmark.z = 0.0
        normalized, _depth = self.project(standing_world())
        empty_depth = np.zeros((424, 512), dtype=np.uint16)
        options = om.MapperOptions(roles=frozenset(om.ROLE_ORDER))
        poses = {pose.role: pose for pose in om.map_pose_with_depth(estimated, normalized, empty_depth, self.INTRINSICS, options)}
        self.assertTrue(all(pose.valid for pose in poses.values()))
        self.assertAlmostEqual(poses["left_elbow"].position[2], 0.0, places=3)
        self.assertAlmostEqual(poses["hip"].position[1], 0.9, places=3)


class OscTransportTests(unittest.TestCase):
    def test_osc_float_triplet_encoding(self) -> None:
        packet = om.encode_osc_message("/tracking/trackers/1/position", (1.0, 2.0, 3.0))
        self.assertEqual(len(packet) % 4, 0)
        self.assertTrue(packet.startswith(b"/tracking/trackers/1/position\0\0\0"))
        self.assertEqual(packet[-20:], b",fff\x00\x00\x00\x00" + bytes.fromhex("3f8000004000000040400000"))

    def test_udp_round_trip(self) -> None:
        receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        receiver.bind(("127.0.0.1", 0))
        receiver.settimeout(2.0)
        sender = om.UdpSender()
        try:
            sender.open("127.0.0.1", receiver.getsockname()[1])
            packet = om.encode_osc_message("/tracking/trackers/1/rotation", (10.0, 20.0, 30.0))
            sender.send(packet)
            received, _address = receiver.recvfrom(1024)
            self.assertEqual(received, packet)
        finally:
            sender.close()
            receiver.close()


if __name__ == "__main__":
    unittest.main(verbosity=2)
