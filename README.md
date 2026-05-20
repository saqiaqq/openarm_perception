# openarm_perception

Head-camera perception package. Implements PRD task 7's
`DetectGraspPose` contract today as a **stub** that returns the static poses
listed in `config/perception.yaml`. Replacing the body of
`point_cloud_pipeline.py` with the real PCL/ICP code is the only change
needed to switch the system from `pose_source=upper_computer` to
`pose_source=camera`.

## Service

```
ros2 service call /openarm/detect_grasp_pose openarm_skills/srv/DetectGraspPose \
  "{mode: 'grasp', target_name: 'cup', target_index: 0}"
```

## Adding new objects

Edit `config/perception.yaml` -> `targets.<name>.{grasp,place}` and restart
the node. No code change is required.

## Real pipeline checklist (task 7)

1. Subscribe to the Orbbec point-cloud topic (`/camera/depth/color/points`).
2. Apply pass-through + Statistical Outlier Removal filters.
3. Euclidean cluster extraction (radius / min/max cluster size from YAML).
4. ICP registration against `share/openarm_perception/templates/<name>.pcd`.
5. Plane fitting on the place region for the `rpy` component.
6. Transform `camera_link -> base_link` via TF.
7. Reject if outside the workspace bounds (`workspace_radius_m`, `min_z_m`,
   `max_z_m`) and report `CAMERA_OUT_OF_RANGE` (2003).
8. Re-run 1-2 times if successive estimates differ by > 3 mm; if they still
   diverge, return `CAMERA_NO_TARGET` (2002).
