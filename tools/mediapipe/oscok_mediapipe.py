#!/usr/bin/env python3
"""Send a single person's MediaPipe Pose landmarks to VRChat as OSC Trackers.

This is a camera + MediaPipe alternative to the OnlyKinect-backed ``oscok``.
The tracking math mirrors src/VrchatOsc.cpp so both tools use the same roles,
coordinate convention, yaw correction, and OSC addresses.
"""

from __future__ import annotations

import argparse
import errno
import math
import os
import signal
import socket
import struct
import sys
import time
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple


VERSION = "0.5.2"
MODEL_URL = (
    "https://storage.googleapis.com/mediapipe-models/pose_landmarker/"
    "pose_landmarker_full/float16/latest/pose_landmarker_full.task"
)
DEFAULT_MODEL = (
    Path(__file__).resolve().parents[2]
    / "build-mediapipe"
    / "models"
    / "pose_landmarker_full.task"
)
DEFAULT_KINECT_LIBRARY = (
    Path(__file__).resolve().parents[2]
    / "build-fixed"
    / "dist"
    / "onlykinect-preview"
    / "libonlykinect.2.1.4.dylib"
)

# VRChat OSC Tracker slots. Head is always selected as an alignment reference,
# matching oscok. Its yaw is sent to VRChat to resolve tracking-space heading.
ROLE_SLOTS = {
    "hip": "1",
    "left_foot": "2",
    "right_foot": "3",
    "left_knee": "4",
    "right_knee": "5",
    "chest": "6",
    "left_elbow": "7",
    "right_elbow": "8",
    "head": "head",
}
ROLE_ORDER = tuple(ROLE_SLOTS)
DEFAULT_ROLES = {"hip", "left_foot", "right_foot", "head"}

# MediaPipe Pose landmark indices.
NOSE = 0
LEFT_EAR, RIGHT_EAR = 7, 8
LEFT_SHOULDER, RIGHT_SHOULDER = 11, 12
LEFT_ELBOW, RIGHT_ELBOW = 13, 14
LEFT_WRIST, RIGHT_WRIST = 15, 16
LEFT_HIP, RIGHT_HIP = 23, 24
LEFT_KNEE, RIGHT_KNEE = 25, 26
LEFT_ANKLE, RIGHT_ANKLE = 27, 28
LEFT_HEEL, RIGHT_HEEL = 29, 30
LEFT_FOOT_INDEX, RIGHT_FOOT_INDEX = 31, 32

# Minimum bend before the forearm is trusted as an upper-arm roll hint. This
# matches kMinForearmBend in src/VrchatOsc.cpp.
MIN_FOREARM_BEND = 0.15
MIN_LATERAL_SCORE = 0.30

Vec3 = Tuple[float, float, float]


def add(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def mul(a: Vec3, scale: float) -> Vec3:
    return (a[0] * scale, a[1] * scale, a[2] * scale)


def dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def length_squared(a: Vec3) -> float:
    return dot(a, a)


def finite(a: Vec3) -> bool:
    return all(math.isfinite(v) for v in a)


def normalize(value: Vec3) -> Optional[Vec3]:
    square = length_squared(value)
    if not (square > 1e-12) or not math.isfinite(square):
        return None
    result = mul(value, 1.0 / math.sqrt(square))
    return result if finite(result) else None


@dataclass(frozen=True)
class Frame:
    x: Vec3 = (1.0, 0.0, 0.0)
    y: Vec3 = (0.0, 1.0, 0.0)
    z: Vec3 = (0.0, 0.0, 1.0)


@dataclass(frozen=True)
class Euler:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0


@dataclass(frozen=True)
class LateralHint:
    direction: Vec3
    score: float


def select_lateral(
    preferred: Optional[LateralHint], fallback: Optional[LateralHint]
) -> Optional[LateralHint]:
    if preferred is not None and preferred.score >= MIN_LATERAL_SCORE:
        return preferred
    if fallback is not None and fallback.score >= MIN_LATERAL_SCORE:
        return fallback
    if preferred is not None and fallback is not None:
        return preferred if preferred.score >= fallback.score else fallback
    return preferred if preferred is not None else fallback


def frame_from_up_and_right(
    up_value: Vec3, right_hint: Vec3, forward_hint: Vec3
) -> Optional[Frame]:
    up = normalize(up_value)
    if up is None:
        return None
    right = sub(right_hint, mul(up, dot(right_hint, up)))
    if length_squared(right) > 1e-6:
        normalized_right = normalize(right)
        if normalized_right is None:
            return None
        right = normalized_right
    else:
        forward = sub(forward_hint, mul(up, dot(forward_hint, up)))
        normalized_forward = normalize(forward)
        if length_squared(forward) <= 1e-6 or normalized_forward is None:
            alternative = (1.0, 0.0, 0.0) if abs(up[0]) < 0.8 else (0.0, 0.0, 1.0)
            forward = sub(alternative, mul(up, dot(alternative, up)))
            normalized_forward = normalize(forward)
            if normalized_forward is None:
                return None
        forward = normalized_forward
        right = cross(up, forward)
        normalized_right = normalize(right)
        if normalized_right is None:
            return None
        right = normalized_right
    forward = normalize(cross(right, up))
    if forward is None:
        return None
    return Frame(right, up, forward)


def frame_from_forward_and_up(
    forward_value: Vec3, up_hint: Vec3, right_hint: Vec3
) -> Optional[Frame]:
    forward = normalize(forward_value)
    if forward is None:
        return None
    up = sub(up_hint, mul(forward, dot(up_hint, forward)))
    if length_squared(up) > 1e-6:
        normalized_up = normalize(up)
        if normalized_up is not None:
            right = normalize(cross(normalized_up, forward))
            if right is not None:
                return Frame(right, normalized_up, forward)
    return frame_from_up_and_right(up_hint, right_hint, forward)


def euler_from_frame(frame: Frame) -> Euler:
    rad_to_deg = 180.0 / math.pi
    sin_pitch = max(-1.0, min(1.0, -frame.z[1]))
    if abs(sin_pitch) > 0.99999:
        return Euler(
            math.copysign(90.0, sin_pitch),
            math.atan2(-frame.x[2], frame.x[0]) * rad_to_deg,
            0.0,
        )
    return Euler(
        math.asin(sin_pitch) * rad_to_deg,
        math.atan2(frame.z[0], frame.z[2]) * rad_to_deg,
        math.atan2(frame.x[1], frame.y[1]) * rad_to_deg,
    )


@dataclass(frozen=True)
class RawJoint:
    position: Vec3
    confidence: float = 1.0


@dataclass(frozen=True)
class MapperOptions:
    yaw_degrees: float = 180.0
    scale: float = 1.0
    min_confidence: float = 0.5
    hip_height: float = 0.9
    distance: float = 0.0
    torso_tilt: bool = False
    invert_depth: bool = False
    hip_z_offset: float = 0.0
    roles: frozenset[str] = frozenset(DEFAULT_ROLES)


@dataclass(frozen=True)
class TrackerPose:
    role: str
    position: Vec3
    rotation: Euler
    valid: bool = True


def world_landmarks_to_raw(
    world_landmarks: Sequence[object],
    min_confidence: float,
    hip_height: float,
    distance: float,
) -> Dict[int, RawJoint]:
    """Convert MediaPipe world landmarks to the raw oscok coordinate basis.

    MediaPipe world coordinates are metric, +x points to the person's left,
    +y points down, and negative z is closer to the camera. Kinect/oscok raw
    joints use +x left, +y up, and +z away from the sensor. Convert to that
    handedness, then place the hip around VRChat standing height instead of
    leaving the whole body at the tracking origin.
    """
    raw: Dict[int, RawJoint] = {}
    for index, landmark in enumerate(world_landmarks):
        try:
            x = float(landmark.x)
            y = float(landmark.y)
            z = float(landmark.z)
            visibility = float(getattr(landmark, "visibility", 1.0))
            presence = float(getattr(landmark, "presence", 1.0))
        except (AttributeError, TypeError, ValueError):
            continue
        if not all(math.isfinite(value) for value in (x, y, z, visibility, presence)):
            continue
        confidence = max(0.0, min(1.0, min(visibility, presence)))
        if confidence < min_confidence:
            continue
        raw[index] = RawJoint((x, hip_height - y, distance + z), confidence)
    return raw


def _sample_depth_metres(depth_mm: object, u: float, v: float, radius: int = 2) -> Optional[float]:
    """Median valid Kinect depth in a small neighbourhood of a joint pixel."""
    import numpy as np

    height, width = depth_mm.shape[:2]
    x = int(round(u))
    y = int(round(v))
    if x < 0 or x >= width or y < 0 or y >= height:
        return None
    patch = depth_mm[max(0, y - radius):min(height, y + radius + 1), max(0, x - radius):min(width, x + radius + 1)]
    # Kinect reports zero for missing/invalid depth; ignore implausibly near/far samples too.
    valid = patch[(patch >= 100) & (patch <= 10000)]
    if valid.size == 0:
        return None
    return float(np.median(valid)) * 0.001


def depth_landmarks_to_raw(
    normalized_landmarks: Sequence[object],
    depth_mm: object,
    intrinsics: Tuple[float, float, float, float, int, int],
    min_confidence: float,
    hip_height: float,
    distance: float,
) -> Dict[int, RawJoint]:
    """Fuse MediaPipe 2D landmarks with measured Kinect depth in camera space.

    MediaPipe's monocular world landmarks can put hips/feet in front of or
    behind shoulders incorrectly. Here each detected joint is back-projected
    at its measured depth using the depth camera intrinsics. Positions are
    returned relative to the hip centre in the same raw basis as world input.
    """
    fx, fy, cx, cy, width, height = intrinsics
    if fx <= 0.0 or fy <= 0.0 or width <= 0 or height <= 0:
        return {}
    camera: Dict[int, Tuple[Vec3, float]] = {}
    for index, landmark in enumerate(normalized_landmarks):
        try:
            nx = float(landmark.x)
            ny = float(landmark.y)
            visibility = float(getattr(landmark, "visibility", 1.0))
            presence = float(getattr(landmark, "presence", 1.0))
        except (AttributeError, TypeError, ValueError):
            continue
        if not all(math.isfinite(value) for value in (nx, ny, visibility, presence)):
            continue
        confidence = max(0.0, min(1.0, min(visibility, presence)))
        if confidence < min_confidence or not (-0.05 <= nx <= 1.05 and -0.05 <= ny <= 1.05):
            continue
        # MediaPipe normalizes relative to the color image size (512x424,
        # registered to the depth frame by OnlyKinect).
        u = nx * width
        v = ny * height
        z = _sample_depth_metres(depth_mm, u, v)
        if z is None:
            continue
        x_camera = (u - cx) * z / fx
        y_camera_down = (v - cy) * z / fy
        camera[index] = ((x_camera, y_camera_down, z), confidence)

    left_hip = camera.get(LEFT_HIP)
    right_hip = camera.get(RIGHT_HIP)
    if left_hip is None or right_hip is None:
        return {}
    hip_camera = mul(add(left_hip[0], right_hip[0]), 0.5)
    if not finite(hip_camera):
        return {}
    raw: Dict[int, RawJoint] = {}
    for index, (point, confidence) in camera.items():
        relative = sub(point, hip_camera)
        # Camera: +x image right, +y down, +z farther from sensor.
        # Raw: +x person's left/image right, +y up, +z away from sensor.
        position = (
            relative[0],
            hip_height - relative[1],
            distance + relative[2],
        )
        raw[index] = RawJoint(position, confidence)
    return raw


def _midpoint(raw: Dict[int, RawJoint], first: int, second: int) -> Optional[RawJoint]:
    a = raw.get(first)
    b = raw.get(second)
    if a is None or b is None:
        return None
    return RawJoint(mul(add(a.position, b.position), 0.5), math.sqrt(a.confidence * b.confidence))


def build_skeleton_joints(raw: Dict[int, RawJoint]) -> Dict[str, RawJoint]:
    """Map MediaPipe landmarks to the semantic joints used by oscok."""
    joints: Dict[str, RawJoint] = {}
    direct = {
        "shoulder_left": LEFT_SHOULDER,
        "shoulder_right": RIGHT_SHOULDER,
        "elbow_left": LEFT_ELBOW,
        "elbow_right": RIGHT_ELBOW,
        "wrist_left": LEFT_WRIST,
        "wrist_right": RIGHT_WRIST,
        "hip_left": LEFT_HIP,
        "hip_right": RIGHT_HIP,
        "knee_left": LEFT_KNEE,
        "knee_right": RIGHT_KNEE,
        "ankle_left": LEFT_ANKLE,
        "ankle_right": RIGHT_ANKLE,
    }
    for name, index in direct.items():
        if index in raw:
            joints[name] = raw[index]

    hips = _midpoint(raw, LEFT_HIP, RIGHT_HIP)
    shoulders = _midpoint(raw, LEFT_SHOULDER, RIGHT_SHOULDER)
    if hips is not None:
        joints["spine_base"] = hips
    if shoulders is not None:
        joints["spine_shoulder"] = shoulders
        joints["neck"] = shoulders
    if hips is not None and shoulders is not None:
        joints["spine_mid"] = RawJoint(
            mul(add(hips.position, shoulders.position), 0.5),
            math.sqrt(hips.confidence * shoulders.confidence),
        )

    for side, heel, toe, ankle in (
        ("left", LEFT_HEEL, LEFT_FOOT_INDEX, LEFT_ANKLE),
        ("right", RIGHT_HEEL, RIGHT_FOOT_INDEX, RIGHT_ANKLE),
    ):
        foot = _midpoint(raw, heel, toe)
        if foot is None:
            foot = raw.get(toe) or raw.get(heel) or raw.get(ankle)
        if foot is not None:
            joints[f"foot_{side}"] = foot

    head = _midpoint(raw, LEFT_EAR, RIGHT_EAR)
    if head is None:
        head = raw.get(NOSE) or raw.get(LEFT_EAR) or raw.get(RIGHT_EAR)
    if head is not None:
        joints["head"] = head
    if NOSE in raw:
        joints["nose"] = raw[NOSE]
    return joints


class Mapper:
    """Position-to-rotation mapping with the same conventions as oscok."""

    def __init__(self, joints: Dict[str, RawJoint], options: MapperOptions):
        self.joints = joints
        self.options = options
        yaw = options.yaw_degrees * (math.pi / 180.0) if math.isfinite(options.yaw_degrees) else math.pi
        self.cosine = math.cos(yaw)
        self.sine = math.sin(yaw)
        self.torso = Frame()
        self.has_torso = self._build_torso()

    def _world(self, name: str) -> Optional[Vec3]:
        joint = self.joints.get(name)
        if joint is None:
            return None
        x, y, z = joint.position
        scale = self.options.scale if math.isfinite(self.options.scale) else 1.0
        return (
            (self.cosine * x + self.sine * z) * scale,
            y * scale,
            (-self.sine * x + self.cosine * z) * scale,
        )

    def _lateral_between(self, right_name: str, left_name: str) -> Optional[LateralHint]:
        right = self.joints.get(right_name)
        left = self.joints.get(left_name)
        if right is None or left is None:
            return None
        rx, ry, rz = right.position
        lx, ly, lz = left.position
        dx, dy, dz = rx - lx, ry - ly, rz - lz
        square = dx * dx + dy * dy + dz * dz
        if not (square > 1e-12) or not math.isfinite(square):
            return None
        right_world = self._world(right_name)
        left_world = self._world(left_name)
        if right_world is None or left_world is None:
            return None
        direction = normalize(sub(right_world, left_world))
        if direction is None:
            return None
        reliability = abs(dx) / math.sqrt(square)
        confidence = math.sqrt(max(0.0, min(1.0, right.confidence)) * max(0.0, min(1.0, left.confidence)))
        return LateralHint(direction, reliability * confidence)

    def _build_torso(self) -> bool:
        base = self._world("spine_base")
        if base is None:
            return False
        up = (0.0, 1.0, 0.0)
        shoulder = self._world("spine_shoulder")
        middle = self._world("spine_mid")
        if shoulder is not None:
            up = sub(shoulder, base)
        elif middle is not None:
            up = sub(middle, base)
        hips = self._lateral_between("hip_right", "hip_left")
        shoulders = self._lateral_between("shoulder_right", "shoulder_left")
        lateral = select_lateral(hips, shoulders)
        right_hint = lateral.direction if lateral is not None else (1.0, 0.0, 0.0)
        frame = frame_from_up_and_right(up, right_hint, (0.0, 0.0, 1.0))
        if frame is None:
            return False
        self.torso = frame
        return True

    def _torso_right(self) -> Vec3:
        return self.torso.x if self.has_torso else (1.0, 0.0, 0.0)

    def _torso_forward(self) -> Vec3:
        return self.torso.z if self.has_torso else (0.0, 0.0, 1.0)

    @staticmethod
    def _make(role: str, position: Vec3, rotation: Euler) -> TrackerPose:
        valid = finite(position) and all(
            math.isfinite(value) for value in (rotation.x, rotation.y, rotation.z)
        )
        return TrackerPose(role, position, rotation, valid)

    @staticmethod
    def _invalid(role: str) -> TrackerPose:
        return TrackerPose(role, (0.0, 0.0, 0.0), Euler(), False)

    def hip(self) -> TrackerPose:
        base = self._world("spine_base")
        if base is None or not self.has_torso:
            return self._invalid("hip")
        rotation = euler_from_frame(self.torso)
        if not self.options.torso_tilt:
            # Monocular shoulder/hip depth changes with arm pose and biases
            # pitch by roughly 10-15 degrees when standing upright. A yaw-only
            # pelvis keeps VRChat IK from tilting the avatar forward.
            rotation = Euler(0.0, rotation.y, 0.0)
        return self._make("hip", base, rotation)

    def foot(self, role: str, foot_name: str, ankle_name: str) -> TrackerPose:
        foot = self._world(foot_name)
        if foot is None:
            return self._invalid(role)
        forward: Optional[Vec3] = None
        ankle = self._world(ankle_name)
        if ankle is not None:
            direction = sub(foot, ankle)
            forward = normalize((direction[0], 0.0, direction[2]))
        if forward is None:
            torso_forward = self._torso_forward()
            forward = normalize((torso_forward[0], 0.0, torso_forward[2]))
        if forward is None:
            forward = (0.0, 0.0, 1.0)
        up = (0.0, 1.0, 0.0)
        right = normalize(cross(up, forward))
        if right is None:
            right = normalize(self._torso_right()) or (1.0, 0.0, 0.0)
            forward = normalize(cross(right, up))
            if forward is None:
                return self._invalid(role)
        return self._make(role, foot, euler_from_frame(Frame(right, up, forward)))

    def knee(self, role: str, hip_name: str, knee_name: str) -> TrackerPose:
        knee = self._world(knee_name)
        if knee is None:
            return self._invalid(role)
        up = self._world(hip_name)
        if up is not None:
            up = sub(up, knee)
        else:
            up = self.torso.y if self.has_torso else (0.0, 1.0, 0.0)
        frame = frame_from_up_and_right(up, self._torso_right(), self._torso_forward())
        if frame is None:
            return self._invalid(role)
        return self._make(role, knee, euler_from_frame(frame))

    def chest(self) -> TrackerPose:
        middle = self._world("spine_mid")
        upper = self._world("spine_shoulder")
        if middle is None or upper is None:
            return self._invalid("chest")
        position = add(middle, mul(sub(upper, middle), 0.65))
        up = sub(upper, middle)
        shoulders = self._lateral_between("shoulder_right", "shoulder_left")
        hips = self._lateral_between("hip_right", "hip_left")
        lateral = select_lateral(shoulders, hips)
        right_hint = lateral.direction if lateral is not None else self._torso_right()
        frame = frame_from_up_and_right(up, right_hint, self._torso_forward())
        if frame is None:
            return self._invalid("chest")
        rotation = euler_from_frame(frame)
        if not self.options.torso_tilt:
            rotation = Euler(0.0, rotation.y, 0.0)
        return self._make("chest", position, rotation)

    def elbow(
        self, role: str, shoulder_name: str, elbow_name: str, wrist_name: str
    ) -> TrackerPose:
        elbow = self._world(elbow_name)
        if elbow is None:
            return self._invalid(role)
        shoulder = self._world(shoulder_name)
        up = sub(shoulder, elbow) if shoulder is not None else (self.torso.y if self.has_torso else (0.0, 1.0, 0.0))
        up_unit = normalize(up)
        if up_unit is None:
            return self._invalid(role)
        forward_hint = self._torso_forward()
        have_forearm = False
        wrist = self._world(wrist_name)
        if wrist is not None:
            forearm = sub(wrist, elbow)
            forearm_square = length_squared(forearm)
            forearm = sub(forearm, mul(up_unit, dot(forearm, up_unit)))
            if forearm_square > 1e-12 and length_squared(forearm) > forearm_square * MIN_FOREARM_BEND * MIN_FOREARM_BEND:
                forward_hint = forearm
                have_forearm = True
        frame = frame_from_forward_and_up(forward_hint, up_unit, self._torso_right()) if have_forearm else None
        if frame is None:
            frame = frame_from_up_and_right(up_unit, self._torso_right(), self._torso_forward())
        if frame is None:
            return self._invalid(role)
        return self._make(role, elbow, euler_from_frame(frame))

    def head(self) -> TrackerPose:
        head = self._world("head")
        if head is None:
            return self._invalid("head")
        # VRChat uses head rotation solely for yaw alignment. Estimate facial
        # heading from the nose tip relative to the ear midpoint; retain zero
        # pitch/roll rather than sending an unreliable position-derived tilt.
        nose = self._world("nose")
        if nose is not None:
            forward = sub(nose, head)
            if forward[0] * forward[0] + forward[2] * forward[2] > 1e-8:
                yaw = math.degrees(math.atan2(forward[0], forward[2]))
                return self._make("head", head, Euler(0.0, yaw, 0.0))
        frame = self.torso if self.has_torso else Frame()
        neck = self._world("neck")
        if neck is not None:
            head_frame = frame_from_up_and_right(sub(head, neck), self._torso_right(), self._torso_forward())
            if head_frame is not None:
                frame = head_frame
        estimated = euler_from_frame(frame)
        return self._make("head", head, Euler(0.0, estimated.y, 0.0))


def map_raw_joints(joints: Dict[str, RawJoint], options: MapperOptions) -> List[TrackerPose]:
    mapper = Mapper(joints, options)
    selected = options.roles
    poses: List[TrackerPose] = []
    if "hip" in selected:
        poses.append(mapper.hip())
    if "left_foot" in selected:
        poses.append(mapper.foot("left_foot", "foot_left", "ankle_left"))
    if "right_foot" in selected:
        poses.append(mapper.foot("right_foot", "foot_right", "ankle_right"))
    if "left_knee" in selected:
        poses.append(mapper.knee("left_knee", "hip_left", "knee_left"))
    if "right_knee" in selected:
        poses.append(mapper.knee("right_knee", "hip_right", "knee_right"))
    if "chest" in selected:
        poses.append(mapper.chest())
    if "left_elbow" in selected:
        poses.append(mapper.elbow("left_elbow", "shoulder_left", "elbow_left", "wrist_left"))
    if "right_elbow" in selected:
        poses.append(mapper.elbow("right_elbow", "shoulder_right", "elbow_right", "wrist_right"))
    if "head" in selected:
        poses.append(mapper.head())
    if options.invert_depth:
        # Optional for receivers that expect the opposite forward/back Z
        # direction from MediaPipe's camera-relative world landmarks.
        poses = [replace(pose, position=(pose.position[0], pose.position[1], -pose.position[2])) for pose in poses]
    if options.hip_z_offset != 0.0:
        # Fine-tuning in transmitted OSC coordinates: shift only the hip
        # position along depth, leaving every other tracker untouched.
        poses = [
            replace(pose, position=(pose.position[0], pose.position[1], pose.position[2] + options.hip_z_offset))
            if pose.role == "hip" and pose.valid else pose
            for pose in poses
        ]
    return poses


def map_pose(
    world_landmarks: Optional[Sequence[object]], options: MapperOptions
) -> List[TrackerPose]:
    if not world_landmarks:
        return []
    raw = world_landmarks_to_raw(world_landmarks, options.min_confidence, options.hip_height, options.distance)
    return map_raw_joints(build_skeleton_joints(raw), options)


def map_pose_with_depth(
    world_landmarks: Optional[Sequence[object]],
    normalized_landmarks: Optional[Sequence[object]],
    depth_mm: Optional[object],
    intrinsics: Optional[Tuple[float, float, float, float, int, int]],
    options: MapperOptions,
) -> List[TrackerPose]:
    """Prefer depth-measured joint positions, falling back per joint to MediaPipe world."""
    if not world_landmarks and not normalized_landmarks:
        return []
    raw = world_landmarks_to_raw(world_landmarks or [], options.min_confidence, options.hip_height, options.distance)
    if normalized_landmarks is not None and depth_mm is not None and intrinsics is not None:
        # Valid measured depths override estimated monocular depths. Joints
        # with invalid/occluded depth retain the MediaPipe world fallback.
        raw.update(depth_landmarks_to_raw(
            normalized_landmarks, depth_mm, intrinsics,
            options.min_confidence, options.hip_height, options.distance,
        ))
    return map_raw_joints(build_skeleton_joints(raw), options)


def parse_roles(text: str) -> frozenset[str]:
    if not text.strip():
        return frozenset(DEFAULT_ROLES)
    selected: Set[str] = {"head"}
    groups = {
        "feet": ("left_foot", "right_foot"),
        "knees": ("left_knee", "right_knee"),
        "elbows": ("left_elbow", "right_elbow"),
        "all": ROLE_ORDER,
    }
    any_token = False
    for token in text.split(","):
        name = token.strip().lower()
        if not name:
            continue
        any_token = True
        if name in ROLE_SLOTS:
            selected.add(name)
        elif name in groups:
            selected.update(groups[name])
        else:
            raise ValueError(f"unknown tracker role '{name}'")
    return frozenset(selected if any_token else DEFAULT_ROLES)


def tracker_address(role: str, rotation: bool) -> str:
    return f"/tracking/trackers/{ROLE_SLOTS[role]}/{'rotation' if rotation else 'position'}"


def build_messages(poses: Iterable[TrackerPose]) -> List[Tuple[str, Vec3]]:
    messages: List[Tuple[str, Vec3]] = []
    for pose in poses:
        if not pose.valid:
            continue
        messages.append((tracker_address(pose.role, False), pose.position))
        messages.append((tracker_address(pose.role, True), (pose.rotation.x, pose.rotation.y, pose.rotation.z)))
    return messages


def append_osc_string(out: bytearray, text: str) -> None:
    raw = text.encode("utf-8")
    out.extend(raw)
    padded = (len(raw) + 4) & ~3
    out.extend(b"\0" * (padded - len(raw)))


def encode_osc_message(address: str, args: Sequence[float]) -> bytes:
    if len(args) != 3:
        raise ValueError("tracker OSC messages require three floats")
    out = bytearray()
    append_osc_string(out, address)
    append_osc_string(out, ",fff")
    out.extend(struct.pack(">fff", *(float(value) for value in args)))
    return bytes(out)


class UdpSender:
    def __init__(self) -> None:
        self.sock: Optional[socket.socket] = None

    def open(self, host: str, port: int) -> None:
        last_error: Optional[OSError] = None
        for family, socktype, proto, _canonname, address in socket.getaddrinfo(host, port, 0, socket.SOCK_DGRAM):
            candidate: Optional[socket.socket] = None
            try:
                candidate = socket.socket(family, socktype, proto)
                candidate.connect(address)
                self.sock = candidate
                return
            except OSError as exc:
                last_error = exc
                if candidate is not None:
                    candidate.close()
        raise OSError(f"could not open UDP target {host}:{port} ({last_error})")

    def send(self, packet: bytes) -> None:
        if self.sock is None:
            raise OSError("UDP sender is not open")
        sent = self.sock.send(packet)
        if sent != len(packet):
            raise OSError("partial UDP datagram")

    def close(self) -> None:
        if self.sock is not None:
            self.sock.close()
            self.sock = None


def _format_float(value: float) -> str:
    if abs(value) < 0.00005:
        value = 0.0
    return f"{value:.4f}"


def tabular_header(roles: frozenset[str]) -> str:
    columns = ["frame", "person", "status"]
    for role in ROLE_ORDER:
        if role not in roles:
            continue
        columns.extend((f"{role}_x", f"{role}_y", f"{role}_z"))
        columns.extend((f"{role}_rx", f"{role}_ry", f"{role}_rz"))
    return "\t".join(columns)


def format_tracked_row(frame_number: int, person_id: int, poses: Sequence[TrackerPose], roles: frozenset[str]) -> str:
    by_role = {pose.role: pose for pose in poses}
    columns = [str(frame_number), str(person_id), "tracked"]
    for role in ROLE_ORDER:
        if role not in roles:
            continue
        pose = by_role.get(role)
        if pose is None or not pose.valid:
            columns.extend([""] * 6)
            continue
        columns.extend(_format_float(value) for value in pose.position)
        columns.extend(_format_float(value) for value in (pose.rotation.x, pose.rotation.y, pose.rotation.z))
    return "\t".join(columns)


def format_no_person_row(frame_number: int, roles: frozenset[str]) -> str:
    columns = [str(frame_number), "", "no_person"]
    for role in ROLE_ORDER:
        if role in roles:
            columns.extend([""] * 6)
    return "\t".join(columns)


class OnlyKinectColorSource:
    """Pull depth-aligned RGB frames from the bundled OnlyKinect C library."""

    def __init__(self, library_path: str, pipeline: str) -> None:
        import ctypes

        self.ctypes = ctypes
        path = Path(library_path).expanduser()
        if not path.is_file():
            raise RuntimeError(f"OnlyKinect library not found: {path}")
        # libfreenect2 logs to the process stdout by default; keep TSV clean.
        os.environ.setdefault("LIBFREENECT2_LOGGER_LEVEL", "none")
        self.lib = ctypes.CDLL(str(path))
        pointer = ctypes.c_void_p
        int32 = ctypes.c_int32
        uint64 = ctypes.c_uint64

        class OkDeviceInfo(ctypes.Structure):
            _fields_ = [
                ("sensor", int32), ("id", int32), ("connected", int32), ("inUse", int32),
                ("serial", ctypes.c_char * 64),
            ]

        class OkFrameInfo(ctypes.Structure):
            _fields_ = [
                ("width", int32), ("height", int32), ("offsetX", int32), ("offsetY", int32),
                ("fullWidth", int32), ("fullHeight", int32), ("channels", int32),
                ("sensor", int32), ("frameNumber", uint64),
            ]

        class OkIntrinsics(ctypes.Structure):
            _fields_ = [
                ("fx", ctypes.c_float), ("fy", ctypes.c_float),
                ("cx", ctypes.c_float), ("cy", ctypes.c_float),
                ("width", int32), ("height", int32),
            ]

        self.OkDeviceInfo = OkDeviceInfo
        self.OkFrameInfo = OkFrameInfo
        self.OkIntrinsics = OkIntrinsics
        self._set_signature("okLibrary_GetVersion", ctypes.c_char_p, [])
        self._set_signature("okLibrary_GetCapabilities", ctypes.c_uint, [])
        self._set_signature("okLibrary_GetLastError", ctypes.c_char_p, [])
        self._set_signature("okDeviceList_Create", ctypes.c_int, [ctypes.POINTER(pointer)])
        self._set_signature("okDeviceList_Destroy", None, [pointer])
        self._set_signature("okDeviceList_Detect", ctypes.c_int, [pointer])
        self._set_signature("okDeviceList_GetDevice", pointer, [pointer, ctypes.c_int])
        self._set_signature("okDevice_GetInfo", ctypes.c_int, [pointer, ctypes.POINTER(OkDeviceInfo)])
        self._set_signature("okDevice_SetDepthPipeline", ctypes.c_int, [pointer, ctypes.c_int])
        self._set_signature("okStream_CreateForDevice", ctypes.c_int, [pointer, ctypes.POINTER(pointer)])
        self._set_signature("okStream_SetUseColor", ctypes.c_int, [pointer, ctypes.c_int])
        self._set_signature("okStream_Start", ctypes.c_int, [pointer])
        self._set_signature("okStream_Stop", ctypes.c_int, [pointer])
        self._set_signature("okStream_IsStreaming", ctypes.c_int, [pointer])
        self._set_signature("okStream_Destroy", None, [pointer])
        self._set_signature("okStream_GetFrameCount", ctypes.c_uint64, [pointer])
        self._set_signature("okStream_WaitForFrame", ctypes.c_int, [pointer, ctypes.c_uint64, ctypes.c_int])
        self._set_signature(
            "okStream_GetColorFrame", ctypes.c_int,
            [pointer, ctypes.c_int, ctypes.POINTER(ctypes.c_uint8), ctypes.c_int, ctypes.POINTER(OkFrameInfo)],
        )
        self._set_signature("okStream_GetIntrinsics", ctypes.c_int, [pointer, ctypes.POINTER(OkIntrinsics)])
        self._set_signature(
            "okStream_GetDepthFrame", ctypes.c_int,
            [pointer, ctypes.POINTER(ctypes.c_uint16), ctypes.c_int, ctypes.POINTER(OkFrameInfo)],
        )

        self.devices = pointer()
        self.device = pointer()
        self.stream = pointer()
        self.last_count = 0
        self.serial = ""
        self.last_depth: Optional[object] = None
        self.intrinsics: Optional[Tuple[float, float, float, float, int, int]] = None
        try:
            self._check("okDeviceList_Create", self.lib.okDeviceList_Create(ctypes.byref(self.devices)))
            detected = self.lib.okDeviceList_Detect(self.devices)
            if detected <= 0:
                detail = self.last_error()
                raise RuntimeError("no Kinect found" + (f": {detail}" if detail else ""))
            self.device = self.lib.okDeviceList_GetDevice(self.devices, 0)
            if not self.device:
                raise RuntimeError("could not access the Kinect")
            info = OkDeviceInfo()
            self._check("okDevice_GetInfo", self.lib.okDevice_GetInfo(self.device, ctypes.byref(info)))
            self.serial = info.serial.decode("utf-8", "replace")
            pipelines = {"auto": 0, "cpu": 1, "metal": 5}
            self._check("okDevice_SetDepthPipeline", self.lib.okDevice_SetDepthPipeline(self.device, pipelines[pipeline]))
            self._check("okStream_CreateForDevice", self.lib.okStream_CreateForDevice(self.device, ctypes.byref(self.stream)))
            self._check("okStream_SetUseColor", self.lib.okStream_SetUseColor(self.stream, 1))
            self._check("okStream_Start", self.lib.okStream_Start(self.stream))
            if self.lib.okStream_IsStreaming(self.stream) != 1:
                raise RuntimeError("the Kinect stream did not start")
        except Exception as exc:
            self.close()
            if isinstance(exc, RuntimeError):
                raise
            raise RuntimeError(f"could not start Kinect color stream: {exc}") from exc

    def _set_signature(self, name: str, restype, argtypes: list) -> None:
        function = getattr(self.lib, name)
        function.restype = restype
        function.argtypes = argtypes

    def last_error(self) -> str:
        try:
            raw = self.lib.okLibrary_GetLastError()
            return raw.decode("utf-8", "replace") if raw else ""
        except Exception:
            return ""

    def _check(self, operation: str, result: int) -> None:
        if result != 0:
            detail = self.last_error()
            raise RuntimeError(f"{operation} failed ({result})" + (f": {detail}" if detail else ""))

    def _read_color(self) -> Optional[object]:
        import numpy as np

        info = self.OkFrameInfo()
        # A null buffer with zero capacity queries the dimensions and returns
        # OK_ERR_BUFFER_TOO_SMALL (-6) once the getter has filled OkFrameInfo.
        result = self.lib.okStream_GetColorFrame(self.stream, 3, None, 0, self.ctypes.byref(info))
        if result != -6 or info.width <= 0 or info.height <= 0:
            return None
        size = int(info.width) * int(info.height) * 3
        buffer = (self.ctypes.c_uint8 * size)()
        result = self.lib.okStream_GetColorFrame(self.stream, 3, buffer, size, self.ctypes.byref(info))
        if result != 0:
            return None
        return np.frombuffer(bytes(buffer), dtype=np.uint8).reshape(int(info.height), int(info.width), 3)

    def _read_depth(self) -> Optional[object]:
        import numpy as np

        info = self.OkFrameInfo()
        result = self.lib.okStream_GetDepthFrame(self.stream, None, 0, self.ctypes.byref(info))
        if result != -6 or info.width <= 0 or info.height <= 0:
            return None
        pixels = int(info.width) * int(info.height)
        buffer = (self.ctypes.c_uint16 * pixels)()
        result = self.lib.okStream_GetDepthFrame(self.stream, buffer, pixels, self.ctypes.byref(info))
        if result != 0:
            return None
        return np.frombuffer(bytes(buffer), dtype=np.uint16).reshape(int(info.height), int(info.width)).copy()

    def _read_intrinsics(self) -> Optional[Tuple[float, float, float, float, int, int]]:
        k = self.OkIntrinsics()
        result = self.lib.okStream_GetIntrinsics(self.stream, self.ctypes.byref(k))
        if result != 0 or k.width <= 0 or k.height <= 0 or k.fx <= 0.0 or k.fy <= 0.0:
            return None
        return (float(k.fx), float(k.fy), float(k.cx), float(k.cy), int(k.width), int(k.height))

    def read_rgb(self) -> Optional[object]:
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            if self.lib.okStream_WaitForFrame(self.stream, self.last_count, 100) == 1:
                self.last_count = int(self.lib.okStream_GetFrameCount(self.stream))
                rgb = self._read_color()
                if rgb is not None:
                    self.last_depth = self._read_depth()
                    if self.last_depth is not None and self.intrinsics is None:
                        self.intrinsics = self._read_intrinsics()
                    return rgb
                continue
            if self.lib.okStream_IsStreaming(self.stream) != 1:
                return None
        return None

    def close(self) -> None:
        lib = getattr(self, "lib", None)
        if lib is None:
            return
        if getattr(self, "stream", None):
            try:
                lib.okStream_Stop(self.stream)
                lib.okStream_Destroy(self.stream)
            except Exception:
                pass
            self.stream = self.ctypes.c_void_p()
        if getattr(self, "devices", None):
            try:
                lib.okDeviceList_Destroy(self.devices)
            except Exception:
                pass
            self.devices = self.ctypes.c_void_p()


class MediaPipeCamera:
    """Lazy wrapper around OpenCV and MediaPipe Tasks Pose Landmarker."""

    def __init__(
        self,
        camera: str,
        model_path: str,
        width: int,
        height: int,
        fps: int,
        mirror: bool,
        detection_confidence: float,
        tracking_confidence: float,
        presence_confidence: float,
        kinect_library: Optional[str] = None,
        kinect_pipeline: str = "auto",
    ) -> None:
        try:
            import cv2
            import mediapipe as mp
        except ImportError as exc:
            raise RuntimeError(
                "MediaPipe and OpenCV are required; run tools/mediapipe/setup.sh with Homebrew Python"
            ) from exc
        self.cv2 = cv2
        self.mp = mp
        self.mirror = mirror
        self.capture = None
        self.kinect_source: Optional[OnlyKinectColorSource] = None
        self.last_depth: Optional[object] = None
        self.last_intrinsics: Optional[Tuple[float, float, float, float, int, int]] = None
        if camera.lower() in ("kinect", "onlykinect", "kinect2", "kinectv2"):
            if not kinect_library:
                raise RuntimeError("--kinect-library is required for --camera kinect")
            try:
                self.kinect_source = OnlyKinectColorSource(kinect_library, kinect_pipeline)
            except Exception as exc:
                raise RuntimeError(f"cannot open Kinect camera: {exc}") from exc
        else:
            camera_value: object = int(camera) if camera.isdigit() else camera
            self.capture = cv2.VideoCapture(camera_value)
            if not self.capture.isOpened():
                self.capture.release()
                raise RuntimeError(
                    f"cannot open camera '{camera}'; on macOS allow Camera access for your terminal, "
                    "or pass '--camera kinect' for the Kinect RGB stream or a working camera index/path"
                )
            if width > 0:
                self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            if height > 0:
                self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            if fps > 0:
                self.capture.set(cv2.CAP_PROP_FPS, fps)
            self.actual_fps = float(self.capture.get(cv2.CAP_PROP_FPS) or 0.0)
        if not Path(model_path).is_file():
            self.close()
            raise RuntimeError(f"MediaPipe pose model not found: {model_path}")
        self.last_timestamp_ms = -1
        self.last_bgr = None
        self.last_normalized: List[object] = []
        self.landmarker = None
        options = mp.tasks.vision.PoseLandmarkerOptions(
            base_options=mp.tasks.BaseOptions(model_asset_path=str(model_path)),
            running_mode=mp.tasks.vision.RunningMode.VIDEO,
            num_poses=1,
            min_pose_detection_confidence=detection_confidence,
            min_pose_presence_confidence=presence_confidence,
            min_tracking_confidence=tracking_confidence,
        )
        try:
            self.landmarker = mp.tasks.vision.PoseLandmarker.create_from_options(options)
        except Exception:
            self.close()
            raise

    def read_world_landmarks(self) -> Tuple[bool, Optional[List[object]]]:
        """Return (frame_ok, world landmarks for the best pose or None)."""
        if self.kinect_source is not None:
            rgb = self.kinect_source.read_rgb()
            if rgb is None:
                return False, None
            depth = self.kinect_source.last_depth
            if depth is not None and self.mirror:
                depth = depth[:, ::-1]
            self.last_depth = depth
            self.last_intrinsics = self.kinect_source.intrinsics
            if self.mirror:
                rgb = self.cv2.flip(rgb, 1)
            bgr = self.cv2.cvtColor(rgb, self.cv2.COLOR_RGB2BGR)
            self.last_bgr = bgr
        else:
            ok, bgr = self.capture.read()
            if not ok or bgr is None:
                return False, None
            if self.mirror:
                bgr = self.cv2.flip(bgr, 1)
            self.last_bgr = bgr
            rgb = self.cv2.cvtColor(bgr, self.cv2.COLOR_BGR2RGB)
            self.last_depth = None
            self.last_intrinsics = None
        image = self.mp.Image(image_format=self.mp.ImageFormat.SRGB, data=rgb)
        timestamp = int(time.monotonic() * 1000.0)
        if timestamp <= self.last_timestamp_ms:
            timestamp = self.last_timestamp_ms + 1
        self.last_timestamp_ms = timestamp
        result = self.landmarker.detect_for_video(image, timestamp)
        if not result.pose_world_landmarks:
            self.last_normalized = []
            return True, None
        self.last_normalized = list(result.pose_landmarks[0]) if result.pose_landmarks else []
        return True, list(result.pose_world_landmarks[0])

    def close(self) -> None:
        if self.landmarker is not None:
            self.landmarker.close()
            self.landmarker = None
        if getattr(self, "kinect_source", None) is not None:
            self.kinect_source.close()
            self.kinect_source = None
        if getattr(self, "capture", None) is not None:
            self.capture.release()
            self.capture = None


def default_model_path() -> Path:
    override = os.environ.get("OSCOK_MEDIAPIPE_MODEL")
    return Path(override).expanduser() if override else DEFAULT_MODEL


class PosePreview:
    """OpenCV camera window with a role-coloured, OnlyKinect-style skeleton."""

    CONNECTIONS = (
        ((11, 12), "torso"),
        ((11, 23), "torso"),
        ((12, 24), "torso"),
        ((23, 24), "torso"),
        ((11, 13), "left_arm"),
        ((13, 15), "left_arm"),
        ((12, 14), "right_arm"),
        ((14, 16), "right_arm"),
        ((23, 25), "left_leg"),
        ((25, 27), "left_leg"),
        ((27, 31), "left_leg"),
        ((24, 26), "right_leg"),
        ((26, 28), "right_leg"),
        ((28, 32), "right_leg"),
        ((7, 8), "head"),
    )
    COLORS = {
        "head": (40, 220, 255),       # yellow
        "torso": (230, 130, 40),      # blue
        "spine": (235, 235, 235),     # white
        "left_arm": (70, 220, 60),    # green
        "right_arm": (30, 150, 255),  # orange
        "left_leg": (230, 220, 50),   # cyan
        "right_leg": (210, 80, 200),  # purple
    }
    TITLE = "oscok MediaPipe Pose preview"

    def __init__(self) -> None:
        import cv2

        self.cv2 = cv2
        cv2.namedWindow(self.TITLE, cv2.WINDOW_NORMAL)

    def _point(self, landmarks: Sequence[object], index: int, width: int, height: int) -> Optional[Tuple[int, int, float]]:
        if index >= len(landmarks):
            return None
        landmark = landmarks[index]
        try:
            x, y = float(landmark.x), float(landmark.y)
            visibility = float(getattr(landmark, "visibility", 1.0))
            presence = float(getattr(landmark, "presence", 1.0))
        except (AttributeError, TypeError, ValueError):
            return None
        if not all(math.isfinite(value) for value in (x, y, visibility, presence)):
            return None
        if x < -0.2 or x > 1.2 or y < -0.2 or y > 1.2:
            return None
        confidence = max(0.0, min(1.0, min(visibility, presence)))
        return int(round(x * width)), int(round(y * height)), confidence

    def _pose_lines(self, poses: Sequence[TrackerPose]) -> List[str]:
        lines: List[str] = []
        by_role = {pose.role: pose for pose in poses if pose.valid}
        for role in ("hip", "chest", "head", "left_elbow", "right_elbow"):
            pose = by_role.get(role)
            if pose is None:
                lines.append(f"{role:<11} unavailable")
            else:
                r = pose.rotation
                lines.append(f"{role:<11} yaw {r.y:+6.1f}  pitch {r.x:+6.1f}  roll {r.z:+6.1f}")
        return lines

    def draw(
        self,
        bgr: object,
        normalized: Sequence[object],
        poses: Sequence[TrackerPose],
        selected_roles: frozenset[str],
        camera_label: str,
        min_confidence: float,
    ) -> object:
        cv2 = self.cv2
        canvas = bgr.copy()
        height, width = canvas.shape[:2]
        points: Dict[int, Tuple[int, int, float]] = {}
        for index in range(33):
            point = self._point(normalized, index, width, height)
            if point is not None:
                points[index] = point

        def draw_line(first: int, second: int, color: Tuple[int, int, int], thickness: int, dim: bool) -> None:
            a, b = points.get(first), points.get(second)
            if a is None or b is None:
                return
            shade = 0.35 if dim else 1.0
            line_color = tuple(int(channel * shade) for channel in color)
            cv2.line(canvas, a[:2], b[:2], line_color, thickness, cv2.LINE_AA)

        for (first, second), group in self.CONNECTIONS:
            a, b = points.get(first), points.get(second)
            if a is None or b is None:
                continue
            hidden = min(a[2], b[2]) < min_confidence or max(a[2], b[2]) < 0.35
            draw_line(first, second, self.COLORS[group], 2 if group in ("head", "torso") else 3, hidden)

        # A white torso centre line helps compare shoulder rotation with hip rotation.
        for first_pair, second_pair in (((11, 12), (23, 24)),):
            a1, a2 = points.get(first_pair[0]), points.get(first_pair[1])
            b1, b2 = points.get(second_pair[0]), points.get(second_pair[1])
            if all(point is not None for point in (a1, a2, b1, b2)):
                top = ((a1[0] + a2[0]) // 2, (a1[1] + a2[1]) // 2)
                bottom = ((b1[0] + b2[0]) // 2, (b1[1] + b2[1]) // 2)
                cv2.line(canvas, top, bottom, self.COLORS["spine"], 2, cv2.LINE_AA)

        drawn_joints = {0, 7, 8, 11, 12, 13, 14, 15, 16, 23, 24, 25, 26, 27, 28, 31, 32}
        for index in drawn_joints:
            point = points.get(index)
            if point is None:
                continue
            x, y, confidence = point
            radius = 6 if index in (0, 11, 12, 23, 24) else 4
            colour = (240, 240, 240) if confidence >= min_confidence else (120, 120, 120)
            cv2.circle(canvas, (x, y), radius, colour, -1, cv2.LINE_AA)
            cv2.circle(canvas, (x, y), radius + 1, (25, 25, 25), 1, cv2.LINE_AA)

        # Translucent diagnostic panel.
        overlay = canvas.copy()
        panel_left, panel_top = 12, 12
        panel_width = min(width - 24, 590)
        rows = 4 + len(poses) if normalized else 4
        panel_height = 20 + rows * 23
        cv2.rectangle(overlay, (panel_left, panel_top), (panel_left + panel_width, panel_top + panel_height), (18, 20, 24), -1)
        cv2.addWeighted(overlay, 0.72, canvas, 0.28, 0, canvas)
        x_text = panel_left + 12
        y_text = panel_top + 23

        def put(text: str, color: Tuple[int, int, int] = (238, 238, 238)) -> None:
            nonlocal y_text
            cv2.putText(canvas, text, (x_text, y_text), cv2.FONT_HERSHEY_SIMPLEX, 0.52, color, 1, cv2.LINE_AA)
            y_text += 23

        put(f"MediaPipe Pose - camera {camera_label} - q/Esc quit", (255, 230, 120))
        if not normalized:
            put("No pose detected - step into view", (120, 170, 255))
        else:
            selected = ",".join(role for role in ROLE_ORDER if role in selected_roles)
            put(f"sending: {selected}   min-confidence: {min_confidence:g}", (190, 220, 190))
            put("green=L arm  orange=R arm  blue=torso  cyan=L leg  purple=R leg", (185, 185, 185))
            for line in self._pose_lines(poses):
                put(line, (240, 240, 240))

        return canvas

    def render(
        self,
        bgr: object,
        normalized: Sequence[object],
        poses: Sequence[TrackerPose],
        selected_roles: frozenset[str],
        camera_label: str,
        min_confidence: float,
    ) -> None:
        canvas = self.draw(bgr, normalized, poses, selected_roles, camera_label, min_confidence)
        cv2 = self.cv2
        cv2.imshow(self.TITLE, canvas)
        key = cv2.waitKey(1) & 0xFF
        if key in (27, ord("q")):
            raise KeyboardInterrupt
        try:
            visible = cv2.getWindowProperty(self.TITLE, cv2.WND_PROP_VISIBLE)
            if visible < 1:
                raise KeyboardInterrupt
        except cv2.error:
            pass

    def close(self) -> None:
        try:
            self.cv2.destroyWindow(self.TITLE)
            self.cv2.waitKey(1)
        except Exception:
            pass


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="oscok-mediapipe",
        description="Send MediaPipe Pose world landmarks to VRChat as OSC Trackers.",
    )
    parser.add_argument("--version", action="version", version=f"oscok-mediapipe {VERSION}")
    parser.add_argument("--target", help="IP or hostname running VRChat (required unless --print or --preview)")
    parser.add_argument("--port", type=int, default=9000, help="VRChat OSC input UDP port (default 9000)")
    parser.add_argument("--trackers", default="", help="hip, feet, knees, elbows, chest, all, or comma-separated roles")
    parser.add_argument("--yaw", type=float, default=180.0, help="constant sender yaw in degrees (default 180)")
    parser.add_argument("--scale", type=float, default=1.0, help="position scale (default 1.0)")
    parser.add_argument("--min-confidence", type=float, default=0.5, help="minimum landmark visibility/presence, 0..1 (default 0.5)")
    parser.add_argument("--camera", default="0", help="camera index/video path, or 'kinect' for the Kinect V2 RGB stream (default 0)")
    parser.add_argument(
        "--kinect-library",
        default=os.environ.get("OSCOK_ONLYKINECT_LIBRARY", str(DEFAULT_KINECT_LIBRARY)),
        help="patched libonlykinect dylib used with --camera kinect",
    )
    parser.add_argument("--kinect-pipeline", choices=("auto", "cpu", "metal"), default="auto", help="OnlyKinect depth pipeline used to capture aligned RGB (default auto)")
    parser.add_argument(
        "--depth-correction", choices=("auto", "off"), default="auto",
        help="use measured Kinect depth for joint positions when available; 'off' uses MediaPipe world-depth estimates (default auto)",
    )
    parser.add_argument(
        "--torso-tilt", action="store_true",
        help="send estimated hip/chest pitch and roll; off by default because monocular depth makes them unreliable",
    )
    parser.add_argument(
        "--invert-depth", action="store_true",
        help="invert transmitted Z positions for receivers that expect the opposite forward/back direction",
    )
    parser.add_argument(
        "--hip-z-offset", type=float, default=0.0, metavar="METERS",
        help="add this depth offset to the transmitted hip position only; positive shifts toward +Z, negative toward -Z (default 0.0)",
    )
    parser.add_argument("--width", type=int, default=640, help="requested camera width (default 640)")
    parser.add_argument("--height", type=int, default=480, help="requested camera height (default 480)")
    parser.add_argument("--fps", type=int, default=30, help="requested camera frame rate (default 30)")
    parser.add_argument("--mirror", action="store_true", help="mirror camera frames before inference")
    parser.add_argument("--model", default=str(default_model_path()), help="path to pose_landmarker_full.task")
    parser.add_argument("--hip-height", type=float, default=0.9, help="world height of the MediaPipe hip origin in metres (default 0.9)")
    parser.add_argument("--camera-distance", type=float, default=0.0, help="optional backward offset of the hip from the VRChat origin in metres (default 0.0)")
    parser.add_argument("--preview", action="store_true", help="show the camera and tracked skeleton in a window (q/Esc quits)")
    parser.add_argument("--print", action="store_true", help="print a TSV header and rows to stdout")
    parser.add_argument("--once", action="store_true", help="exit after the first emitted frame")
    return parser


def validate_args(args: argparse.Namespace, parser: argparse.ArgumentParser) -> MapperOptions:
    if not args.target and not args.print and not args.preview:
        parser.error("--target is required unless --print or --preview is used")
    if not 1 <= args.port <= 65535:
        parser.error("--port must be an integer from 1 to 65535")
    if not math.isfinite(args.yaw):
        parser.error("--yaw must be a finite number")
    if not math.isfinite(args.scale) or not args.scale > 0.0:
        parser.error("--scale must be a positive number")
    if not math.isfinite(args.min_confidence) or not 0.0 <= args.min_confidence <= 1.0:
        parser.error("--min-confidence must be a number from 0 to 1")
    if not math.isfinite(args.hip_height):
        parser.error("--hip-height must be a finite number")
    if not math.isfinite(args.camera_distance):
        parser.error("--camera-distance must be a finite number")
    if not math.isfinite(args.hip_z_offset):
        parser.error("--hip-z-offset must be a finite number")
    if args.width < 0 or args.height < 0 or args.fps < 0:
        parser.error("--width, --height, and --fps must not be negative")
    try:
        roles = parse_roles(args.trackers)
    except ValueError as exc:
        parser.error(str(exc))
    return MapperOptions(
        yaw_degrees=args.yaw,
        scale=args.scale,
        min_confidence=args.min_confidence,
        hip_height=args.hip_height,
        distance=args.camera_distance,
        torso_tilt=args.torso_tilt,
        invert_depth=args.invert_depth,
        hip_z_offset=args.hip_z_offset,
        roles=roles,
    )


def run(argv: Optional[Sequence[str]] = None, camera_factory=None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    options = validate_args(args, parser)
    stop_requested = False

    def request_stop(_signum, _frame) -> None:
        nonlocal stop_requested
        stop_requested = True

    previous_int = signal.getsignal(signal.SIGINT)
    previous_term = signal.getsignal(signal.SIGTERM)
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    sender = UdpSender()
    camera: Optional[MediaPipeCamera] = None
    preview: Optional[PosePreview] = None
    emitted_any = False
    messages_emitted = messages_sent = send_errors = 0
    started = time.monotonic()
    last_error_log = 0.0
    last_status = started
    tracking_started = False
    try:
        if args.target:
            try:
                sender.open(args.target, args.port)
            except (OSError, socket.gaierror) as exc:
                print(f"error: {exc}", file=sys.stderr)
                return 1
        print(f"oscok-mediapipe {VERSION} -> {args.target + ':' + str(args.port) if args.target else 'print only'}", file=sys.stderr)
        print(f"camera: {args.camera}  roles: {','.join(role for role in ROLE_ORDER if role in options.roles)}  yaw: {options.yaw_degrees:g} deg  scale: {options.scale:g}  min-confidence: {options.min_confidence:g}", file=sys.stderr)
        if args.print:
            print(tabular_header(options.roles), flush=True)
        factory = camera_factory or MediaPipeCamera
        try:
            camera = factory(
                camera=args.camera,
                model_path=args.model,
                width=args.width,
                height=args.height,
                fps=args.fps,
                mirror=args.mirror,
                detection_confidence=options.min_confidence,
                tracking_confidence=0.5,
                presence_confidence=options.min_confidence,
                kinect_library=args.kinect_library,
                kinect_pipeline=args.kinect_pipeline,
            )
        except Exception as exc:
            print(f"error: {exc}", file=sys.stderr)
            return 1
        if args.preview:
            try:
                preview = PosePreview()
            except Exception as exc:
                print(f"error: cannot open preview window: {exc}", file=sys.stderr)
                return 1

        tracking_started = True
        print("Tracking started. Press " + ("q/Esc in the preview or Ctrl+C to stop." if preview else "Ctrl+C to stop."), file=sys.stderr)
        all_role_options = replace(options, roles=frozenset(ROLE_ORDER))
        frame_number = 0
        reported_no_person = False
        depth_reported = False
        while not stop_requested:
            try:
                frame_ok, landmarks = camera.read_world_landmarks()
            except KeyboardInterrupt:
                stop_requested = True
                break
            if not frame_ok:
                print("error: camera stopped delivering frames", file=sys.stderr)
                return 1
            frame_number += 1
            depth = getattr(camera, "last_depth", None) if args.depth_correction == "auto" else None
            intrinsics = getattr(camera, "last_intrinsics", None)
            normalized = getattr(camera, "last_normalized", None)
            if depth is not None and intrinsics is not None and normalized:
                all_poses = map_pose_with_depth(landmarks, normalized, depth, intrinsics, all_role_options)
                if not depth_reported:
                    depth_reported = True
                    print("[depth] using measured Kinect depth for joint positions", file=sys.stderr)
            else:
                all_poses = map_pose(landmarks, all_role_options) if landmarks else []
            poses = [pose for pose in all_poses if pose.role in options.roles]
            if preview is not None:
                try:
                    preview.render(camera.last_bgr, camera.last_normalized, all_poses, options.roles, args.camera, options.min_confidence)
                except KeyboardInterrupt:
                    stop_requested = True
                    break
            messages = build_messages(poses)
            if not messages:
                if not reported_no_person:
                    if args.print:
                        print(format_no_person_row(frame_number, options.roles), flush=True)
                    else:
                        print("[pose] waiting for a person...", file=sys.stderr)
                    reported_no_person = True
                continue
            reported_no_person = False
            emitted_any = True
            if args.print:
                print(format_tracked_row(frame_number, 1, poses, options.roles), flush=True)
            for address, values in messages:
                messages_emitted += 1
                if sender.sock is None:
                    continue
                try:
                    sender.send(encode_osc_message(address, values))
                    messages_sent += 1
                except OSError as exc:
                    send_errors += 1
                    now = time.monotonic()
                    if now - last_error_log >= 1.0:
                        last_error_log = now
                        print(f"warning: send failed for {address}: {exc}", file=sys.stderr)
            if args.once and emitted_any:
                break
            now = time.monotonic()
            if now - last_status >= 2.0:
                last_status = now
                print(f"[status] emitted={messages_emitted} sent={messages_sent} errors={send_errors} elapsed={now - started:.1f}s", file=sys.stderr)
        return 0
    finally:
        if preview is not None:
            preview.close()
        if camera is not None:
            camera.close()
        sender.close()
        signal.signal(signal.SIGINT, previous_int)
        signal.signal(signal.SIGTERM, previous_term)
        if tracking_started:
            print(f"Stopped. OSC messages emitted: {messages_emitted}, UDP datagrams sent: {messages_sent}, send errors: {send_errors}", file=sys.stderr)


if __name__ == "__main__":
    raise SystemExit(run())
