"""Landing decisions without ROS, so they can be unit-tested: the phase of the landing and the descent rule."""
import math

SEARCH, TRACK, DESCEND, TOUCHDOWN, ABORT = 'search', 'track', 'descend', 'touchdown', 'abort'


def next_phase(phase, detected, h_err, altitude, since_seen, *, align_tol=0.5, touch_tol=0.4, final_alt=0.35,
               lost_timeout=3.0):
    """One step of the landing state machine.

    detected: a confident marker detection arrived this step. h_err: horizontal error to the (lead-projected)
    marker, m, or None. since_seen: seconds since the last confident detection (None if never).
    SEARCH -> TRACK on the first detection; TRACK -> DESCEND when aligned; DESCEND -> TRACK when alignment is lost;
    DESCEND -> TOUCHDOWN when low and aligned; any flying phase -> ABORT when the marker was lost for lost_timeout.
    TOUCHDOWN and ABORT are final."""
    if phase in (TOUCHDOWN, ABORT):
        return phase
    if not detected and phase != SEARCH and since_seen is not None and since_seen >= lost_timeout:
        return ABORT
    if phase == SEARCH:
        return TRACK if detected else SEARCH
    if not detected or h_err is None:
        return phase
    if altitude <= final_alt + 0.1 and h_err <= touch_tol:
        return TOUCHDOWN
    if h_err <= align_tol:
        return DESCEND
    return TRACK


def target_altitude(altitude, h_err, *, step=0.4, final_alt=0.35, align_tol=0.5):
    """Step down only when aligned over the platform; otherwise hold altitude."""
    return max(final_alt, altitude - step) if h_err <= align_tol else altitude


def landing_error(uav_xy, marker_xy):
    """Final horizontal offset (m) between the UAV and the marker centre."""
    return math.hypot(uav_xy[0] - marker_xy[0], uav_xy[1] - marker_xy[1])


def estimate_velocity(track, window=2.0, min_points=4):
    """Marker velocity (vx, vy) in m/s from recent detections, by least squares.

    track: list of (t, x, y) in world coordinates, oldest first. Only the last `window` seconds are used. Returns
    (0.0, 0.0) with too few points or no time spread. Used when the UGV's own odometry is not available."""
    if not track:
        return (0.0, 0.0)
    t_end = track[-1][0]
    pts = [p for p in track if t_end - p[0] <= window]
    if len(pts) < min_points:
        return (0.0, 0.0)
    n = len(pts)
    tm = sum(p[0] for p in pts) / n
    var = sum((p[0] - tm) ** 2 for p in pts)
    if var < 1e-9:
        return (0.0, 0.0)
    vx = sum((p[0] - tm) * p[1] for p in pts) / var
    vy = sum((p[0] - tm) * p[2] for p in pts) / var
    return (vx, vy)
