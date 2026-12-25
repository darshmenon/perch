"""Pixel <-> world mapping for the downward UAV camera, kept free of ROS so it can be unit-tested.

Pinhole approximation: camera looks straight down with about 0 yaw, altitude is the depth, the deck is flat.
Image u grows to the right and maps to world -y; image v grows downward and maps to world -x.
"""
import math

CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_HORIZONTAL_FOV = 1.4
FOCAL_PX = (CAMERA_WIDTH / 2.0) / math.tan(CAMERA_HORIZONTAL_FOV / 2.0)
MIN_DEPTH_M = 0.1
CONFIDENCE_FULL_AREA_PX = 400.0


def meters_per_px(altitude):
    return max(altitude, MIN_DEPTH_M) / FOCAL_PX


def pixel_to_world(u, v, uav_xyz):
    """World (x, y) of the point seen at pixel (u, v) from a UAV at `uav_xyz`."""
    uav_x, uav_y, altitude = uav_xyz
    m = meters_per_px(altitude)
    return uav_x - m * (v - CAMERA_HEIGHT / 2.0), uav_y - m * (u - CAMERA_WIDTH / 2.0)


def world_to_pixel(x, y, uav_xyz):
    """Pixel (u, v) where the world point (x, y) on the deck appears; inverse of `pixel_to_world`."""
    uav_x, uav_y, altitude = uav_xyz
    m = meters_per_px(altitude)
    return CAMERA_WIDTH / 2.0 - (y - uav_y) / m, CAMERA_HEIGHT / 2.0 - (x - uav_x) / m


def marker_side_px(marker_side_m, altitude):
    """Expected side length in pixels of a square marker of `marker_side_m` metres seen from `altitude`."""
    return marker_side_m / meters_per_px(altitude)


def confidence(area_px):
    return float(min(1.0, area_px / CONFIDENCE_FULL_AREA_PX))
