"""ROS2 node that serves `openarm_skills/srv/DetectGraspPose`.

The node is a thin shell around `PointCloudPipeline` so the heavy PCL / ICP
algorithms can be developed and unit-tested independently. For now it returns
a deterministic stub pose pulled from `config/perception.yaml`.

Service contract
================
    request:
        mode          "grasp" | "place"
        target_name   string  (e.g. "cup")
        target_index  int     (which instance, 0 by default)

    response:
        success       bool
        result_code   int     (see openarm_api error_codes.json)
        pose          geometry_msgs/Pose
        confidence    float64 (0~1)
        frame_id      string
        message       string
"""

from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, Quaternion

from openarm_skills.srv import DetectGraspPose

from .point_cloud_pipeline import PointCloudPipeline


# Mirror of openarm_skills::err -- keep in sync.
ERR_OK = 0
ERR_CAMERA_NO_CLOUD = 2001
ERR_CAMERA_NO_TARGET = 2002
ERR_CAMERA_OUT_OF_RANGE = 2003
ERR_BAD_REQUEST = 3001


def _rpy_to_quat(roll: float, pitch: float, yaw: float) -> Quaternion:
    cr, sr = math.cos(roll * 0.5),  math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5),   math.sin(yaw * 0.5)
    q = Quaternion()
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    return q


class PerceptionNode(Node):
    def __init__(self):
        super().__init__("openarm_perception")

        self.declare_parameter("frame_id", "base_link")
        self.declare_parameter("workspace_radius_m", 1.20)
        self.declare_parameter("min_z_m", -0.10)
        self.declare_parameter("max_z_m", 1.50)
        # Templates are passed in as a flat YAML structure under
        # `targets.<name>.<grasp|place>.{xyz,rpy,confidence,frame}`.
        # ros2 only supports basic types in declare_parameter so we use
        # automatically-declared overrides.
        self._frame = self.get_parameter("frame_id").value

        templates = {}
        for name, entry in (self._collect_targets() or {}).items():
            templates[name] = entry

        self._pipeline = PointCloudPipeline(templates=templates,
                                            frame_id=self._frame)

        self._srv = self.create_service(
            DetectGraspPose,
            "/openarm/detect_grasp_pose",
            self._on_detect,
        )
        self.get_logger().info(
            f"perception (stub) ready. templates={list(templates.keys())}")

    # ------------------------------------------------------------------ params
    def _collect_targets(self) -> dict | None:
        """Flatten YAML-overridden parameters of the shape
        `targets.<name>.<mode>.<field>` into a nested dict."""
        try:
            params = self.list_parameters(["targets"], 10)  # depth 10 is plenty
        except Exception:  # pragma: no cover - older rclpy fallback
            return None
        out: dict = {}
        for full in params.names:
            parts = full.split(".")
            # targets.<name>.<mode>.<field>
            if len(parts) != 4:
                continue
            _, name, mode, field = parts
            value = self.get_parameter(full).value
            out.setdefault(name, {}).setdefault(mode, {})[field] = value
        return out

    def _in_workspace(self, x: float, y: float, z: float) -> bool:
        r = math.hypot(x, y)
        return (
            r < self.get_parameter("workspace_radius_m").value
            and self.get_parameter("min_z_m").value <= z
            <= self.get_parameter("max_z_m").value
        )

    # ---------------------------------------------------------------- handler
    def _on_detect(self, req, resp):
        if req.mode not in ("grasp", "place"):
            resp.success = False
            resp.result_code = ERR_BAD_REQUEST
            resp.message = "mode must be grasp|place"
            return resp

        est = self._pipeline.estimate_pose(req.mode, req.target_name, req.target_index)
        if est is None:
            resp.success = False
            resp.result_code = ERR_CAMERA_NO_TARGET
            resp.message = f"no template for '{req.target_name}'"
            return resp

        x, y, z = est.xyz
        if not self._in_workspace(x, y, z):
            resp.success = False
            resp.result_code = ERR_CAMERA_OUT_OF_RANGE
            resp.message = "perceived pose outside workspace"
            return resp

        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = est.xyz
        pose.orientation = _rpy_to_quat(*est.rpy)

        resp.success = True
        resp.result_code = ERR_OK
        resp.pose = pose
        resp.confidence = est.confidence
        resp.frame_id = est.frame_id
        resp.message = "ok"
        return resp


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
