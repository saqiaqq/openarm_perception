"""Point-cloud processing pipeline (placeholder).

The real implementation should perform, in order:

  1. Subscribe to the head 3D stereo camera point-cloud topic.
  2. Pass-through + Statistical Outlier Removal filters (PCL / Open3D).
  3. Euclidean clustering to isolate object candidates.
  4. ICP registration against pre-recorded templates  (per `target_name`).
  5. Plane / contour fitting -> 6-DoF pose.
  6. Transform from camera frame -> robot base frame using TF (calibrated
     extrinsics).
  7. Repeat 1-2 times if the variance between attempts > 3 mm.

Until that work lands, `estimate_pose()` returns a deterministic pose drawn
from `config/perception.yaml` so the rest of the stack (skill server + API
gateway) can be exercised end-to-end.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Optional, Tuple


@dataclass
class PoseEstimate:
    xyz: Tuple[float, float, float]
    rpy: Tuple[float, float, float]
    confidence: float
    frame_id: str


class PointCloudPipeline:
    """Stub implementation backed by a static dictionary of named templates."""

    def __init__(self, templates: Dict[str, dict], frame_id: str = "base_link"):
        # `templates` example:
        # {"cup": {"grasp": {"xyz": [...], "rpy": [...]},
        #          "place": {"xyz": [...], "rpy": [...]}}}
        self._templates = templates or {}
        self._frame_id = frame_id

    def estimate_pose(
        self,
        mode: str,
        target_name: str,
        target_index: int = 0,  # noqa: ARG002 (kept for future multi-instance support)
    ) -> Optional[PoseEstimate]:
        if mode not in ("grasp", "place"):
            return None
        tpl = self._templates.get(target_name)
        if not tpl or mode not in tpl:
            return None
        entry = tpl[mode]
        return PoseEstimate(
            xyz=tuple(entry["xyz"]),
            rpy=tuple(entry["rpy"]),
            confidence=float(entry.get("confidence", 0.9)),
            frame_id=entry.get("frame", self._frame_id),
        )
