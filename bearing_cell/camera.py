"""RoboDK optical camera at the inspection fixture and top-face rectification."""

from math import radians, tan
from pathlib import Path

import cv2
import numpy as np
from robodk.robomath import Mat


CAMERA_NAME = "QC optical camera"
FRAME_NAME = "QC optical lens frame"
LENS_MM = np.array([-78.0, 29.0, 116.0])
AIM_MM = np.array([0.0, 0.0, 21.5])
FOV_DEGREES = 42
SENSOR_PIXELS = 480
RECTIFIED_PIXELS = 400
FACE_PLANE_Z_MM = 21.7
FIELD_WIDTH_MM = 88.0


def _camera_axes():
    forward = AIM_MM - LENS_MM
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, (0.0, 0.0, 1.0))
    right /= np.linalg.norm(right)
    down = np.cross(forward, right)
    return np.column_stack((right, down, forward))


def make_camera(r, fixture_frame):
    """Create a simulated pinhole camera with its pose relative to the fixture."""
    pose = np.eye(4)
    pose[:3, :3] = _camera_axes()
    pose[:3, 3] = LENS_MM
    lens = r.AddFrame(FRAME_NAME, fixture_frame)
    lens.setPose(Mat(pose.tolist()))
    lens.setVisible(False)
    settings = (f"SIZE={SENSOR_PIXELS}x{SENSOR_PIXELS} "
                f"SNAPSHOT={SENSOR_PIXELS}x{SENSOR_PIXELS} FOV={FOV_DEGREES} "
                "FAR_LENGTH=600 BG_COLOR=#FF424543 NO_TASKBAR")
    camera = r.Cam2D_Add(lens, settings)
    if not camera.Valid():
        raise RuntimeError("RoboDK could not create the fixture camera")
    camera.setName(CAMERA_NAME)
    return camera


def _rectify(frame):
    height, width = frame.shape[:2]
    half = FIELD_WIDTH_MM / 2
    # All four correspondences are derived from the station's fixture geometry.
    # The frame and the product move together if the fixture is repositioned.
    xy = np.array([[-half, half], [half, half], [half, -half], [-half, -half]])
    corners = np.column_stack((xy, np.full(4, FACE_PLANE_Z_MM)))
    camera_xyz = (corners - LENS_MM) @ _camera_axes()
    focal_px = (height / 2) / tan(radians(FOV_DEGREES / 2))
    src = (camera_xyz[:, :2] / camera_xyz[:, 2, None]) * focal_px
    src += ((width - 1) / 2, (height - 1) / 2)
    edge = RECTIFIED_PIXELS - 1
    dst = np.float32([[0, 0], [edge, 0], [edge, edge], [0, edge]])
    homography = cv2.getPerspectiveTransform(src.astype(np.float32), dst)
    return cv2.warpPerspective(frame, homography, (RECTIFIED_PIXELS, RECTIFIED_PIXELS),
                               borderValue=(60, 63, 63))


def capture(r, camera, raw_path=None):
    """Return a rectified PNG made from the live station, optionally saving the raw PNG."""
    if not camera.Valid():
        raise ValueError("A valid RoboDK optical camera item is required")
    if camera.setParam("isOpen") != "1":
        camera.setParam("Open", 1)
    r.Update()
    raw = r.Cam2D_Snapshot("", camera)
    if not isinstance(raw, bytes) or not raw:
        raise RuntimeError("RoboDK returned an empty optical frame")
    image = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
    if image is None or image.shape[:2] != (SENSOR_PIXELS, SENSOR_PIXELS):
        raise RuntimeError("Unexpected optical frame resolution or encoding")
    if raw_path is not None:
        Path(raw_path).write_bytes(raw)
    success, encoded = cv2.imencode(".png", _rectify(image))
    if not success:
        raise RuntimeError("OpenCV could not encode the rectified inspection frame")
    return encoded.tobytes()
