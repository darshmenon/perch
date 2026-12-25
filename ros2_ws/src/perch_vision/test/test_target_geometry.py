"""Offline checks of the pixel-to-world mapping and of ArUco detection on synthetic images (no Gazebo)."""
import numpy as np
import pytest

from perch_vision import target_geometry as g

cv2 = pytest.importorskip('cv2')

UAV = (3.0, -2.0, 5.0)
MARKER_M = 0.7                      # marker_plate size in sim/models/perch_ugv/model.sdf


def test_centre_pixel_is_below_the_uav():
    assert g.pixel_to_world(320, 240, UAV) == pytest.approx((3.0, -2.0))


def test_axes_and_round_trip():
    x, y = g.pixel_to_world(420, 340, UAV)         # right and down in the image
    assert y < -2.0 and x < 3.0                    # -> world -y and -x
    for pt in [(0, 0), (639, 479), (100, 400), (320, 10)]:
        wx, wy = g.pixel_to_world(*pt, UAV)
        assert g.world_to_pixel(wx, wy, UAV) == pytest.approx(pt)


def test_scale_with_altitude_and_floor():
    a = g.pixel_to_world(420, 240, (0, 0, 5.0))[1]
    b = g.pixel_to_world(420, 240, (0, 0, 10.0))[1]
    assert b == pytest.approx(2 * a)
    assert g.meters_per_px(0.0) == g.meters_per_px(0.1)            # depth floor, no division blow-up
    assert g.marker_side_px(0.7, 5.0) == pytest.approx(0.7 / g.meters_per_px(5.0))


def test_confidence_saturates():
    assert g.confidence(200) == 0.5 and g.confidence(4000) == 1.0 and g.confidence(0) == 0.0


def render(center_uv, side_px, noise_sigma=0.0, blur=0, seed=0):
    img = np.full((g.CAMERA_HEIGHT, g.CAMERA_WIDTH), 140, np.uint8)
    marker = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 0, int(side_px))
    pad = max(2, int(side_px * 0.15))
    tile = cv2.copyMakeBorder(marker, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)
    h, w = tile.shape
    u0, v0 = int(center_uv[0] - w / 2), int(center_uv[1] - h / 2)
    img[v0:v0 + h, u0:u0 + w] = tile
    if blur:
        img = cv2.GaussianBlur(img, (blur, blur), 0)
    if noise_sigma:
        rng = np.random.default_rng(seed)
        img = np.clip(img + rng.normal(0, noise_sigma, img.shape), 0, 255).astype(np.uint8)
    return img


def detect(img):
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), cv2.aruco.DetectorParameters())
    corners, ids, _ = det.detectMarkers(img)
    if ids is None or 0 not in ids.flatten():
        return None
    c = corners[list(ids.flatten()).index(0)][0]
    return float(c[:, 0].mean()), float(c[:, 1].mean())


def test_synthetic_detection_recovers_ground_truth_position():
    # Place the marker at a known world offset, render it at the expected size, detect, map back to the world.
    truth = (3.6, -2.5)
    u, v = g.world_to_pixel(*truth, UAV)
    side = g.marker_side_px(MARKER_M, UAV[2])
    found = detect(render((u, v), side))
    assert found is not None
    x, y = g.pixel_to_world(*found, UAV)
    assert np.hypot(x - truth[0], y - truth[1]) < 0.05           # well under the marker size


def test_detection_survives_mild_noise_and_fails_when_marker_is_tiny():
    side = g.marker_side_px(MARKER_M, 5.0)
    assert detect(render((320, 240), side, noise_sigma=8, blur=3, seed=1)) is not None
    # the same scene seen from 12x higher: marker is a few pixels wide
    far = cv2.resize(render((320, 240), side, noise_sigma=8, seed=1), None, fx=1 / 12, fy=1 / 12, interpolation=cv2.INTER_AREA)
    assert detect(far) is None
