from perch_uav_control.landing_logic import ABORT, DESCEND, SEARCH, TOUCHDOWN, TRACK, landing_error, next_phase, target_altitude


def test_happy_path():
    p = next_phase(SEARCH, False, None, 5.0, None)
    assert p == SEARCH
    p = next_phase(p, True, 2.0, 5.0, 0.0)
    assert p == TRACK
    p = next_phase(p, True, 0.2, 5.0, 0.0)
    assert p == DESCEND
    assert next_phase(p, True, 1.0, 3.0, 0.0) == TRACK          # alignment lost: hold and re-track
    assert next_phase(DESCEND, True, 0.1, 0.4, 0.0) == TOUCHDOWN


def test_abort_when_marker_lost_and_finals_stay():
    assert next_phase(TRACK, False, None, 3.0, 5.0) == ABORT
    assert next_phase(DESCEND, False, None, 3.0, 1.0) == DESCEND   # short loss: keep going
    assert next_phase(ABORT, True, 0.0, 3.0, 0.0) == ABORT
    assert next_phase(TOUCHDOWN, False, None, 0.3, 9.0) == TOUCHDOWN
    assert next_phase(SEARCH, False, None, 5.0, 99.0) == SEARCH     # never saw it: still searching


def test_altitude_and_error():
    assert target_altitude(3.0, 0.2) == 2.6 and target_altitude(3.0, 2.0) == 3.0 and target_altitude(0.5, 0.0) == 0.35
    assert abs(landing_error((1, 1), (4, 5)) - 5.0) < 1e-9


def test_boundaries_and_edge_cases():
    # exactly at tolerance counts as aligned
    assert next_phase(TRACK, True, 0.5, 5.0, 0.0) == DESCEND
    assert next_phase(TRACK, True, 0.5001, 5.0, 0.0) == TRACK
    # touchdown needs both low altitude and tight alignment
    assert next_phase(DESCEND, True, 0.41, 0.4, 0.0) == DESCEND
    assert next_phase(DESCEND, True, 0.1, 1.0, 0.0) == DESCEND
    # a detection with no error value changes nothing
    assert next_phase(TRACK, True, None, 3.0, 0.0) == TRACK
    # loss timeout is inclusive, and a fresh detection cancels it
    assert next_phase(TRACK, False, None, 3.0, 3.0) == ABORT
    assert next_phase(TRACK, False, None, 3.0, 2.99) == TRACK
    assert next_phase(TRACK, True, 1.0, 3.0, 99.0) == TRACK
    # custom timeout
    assert next_phase(DESCEND, False, None, 3.0, 1.0, lost_timeout=0.5) == ABORT


def test_target_altitude_never_below_final_and_custom_step():
    assert target_altitude(0.36, 0.0) == 0.35
    assert target_altitude(2.0, 0.1, step=1.0) == 1.0
    assert target_altitude(2.0, 0.6) == 2.0


def test_estimate_velocity_recovers_constant_motion_and_ignores_old_points():
    from perch_uav_control.landing_logic import estimate_velocity
    track = [(t * 0.1, 1.0 + 0.5 * t * 0.1, -2.0 - 0.2 * t * 0.1) for t in range(30)]
    vx, vy = estimate_velocity(track)
    assert abs(vx - 0.5) < 1e-6 and abs(vy + 0.2) < 1e-6
    jumpy = [(0.0, 99.0, 99.0)] + [(5.0 + 0.1 * k, 0.1 * k, 0.0) for k in range(10)]
    assert abs(estimate_velocity(jumpy)[0] - 1.0) < 1e-6          # the stale point is outside the window


def test_estimate_velocity_degenerate_inputs():
    from perch_uav_control.landing_logic import estimate_velocity
    assert estimate_velocity([]) == (0.0, 0.0)
    assert estimate_velocity([(0, 1, 1), (1, 2, 2)]) == (0.0, 0.0)          # too few points
    assert estimate_velocity([(1.0, 1, 1)] * 5) == (0.0, 0.0)               # no time spread
