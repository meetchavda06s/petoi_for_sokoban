import math

import numpy as np

from sokoban import config
from sokoban.sim import SimCamera, SimState
from sokoban.vision import Calibration, MarkerDetector


def _setup(tilt=8):
    cfg = config.load()
    cfg.sim["camera_tilt_deg"] = tilt
    cfg.sim["image_noise"] = 0
    st = SimState(cfg)
    st.pb = [650.0, 450.0, 0.7]
    st.obstacle = st.target  # exercise localisation of the separate marker on a stationary cylinder
    st.petoi = [400.0, 600.0, math.radians(120)]
    cam = SimCamera(cfg, st)
    img, _ = cam.read()
    dets = MarkerDetector(cfg.markers.dictionary).detect(img)
    cp = {d.id: tuple(d.centre) for d in dets if d.id in cfg.markers.corners}
    cal = Calibration.from_corners(cp, cfg.markers.corners, cam.K, cam.dist, (cam.W, cam.H))
    return cfg, st, cam, dets, cal


def test_all_markers_detected():
    cfg, st, cam, dets, cal = _setup()
    assert {0, 1, 2, 3, 10, 20, 30, 31} <= {d.id for d in dets}


def test_camera_position_recovered():
    cfg, st, cam, dets, cal = _setup()
    assert np.linalg.norm(cal.C - cam.C) < 30  # mm, 2 m away


def test_height_corrected_positions_and_heading():
    cfg, st, cam, dets, cal = _setup(tilt=15)
    m = cfg.markers
    truth = {m.petoi.id: (st.petoi[0], st.petoi[1], st.petoi[2], m.petoi.height),
             m.pocketbot.id: (st.pb[0], st.pb[1], st.pb[2], m.pocketbot.height),
             m.cylinder.id: (st.cyl[0], st.cyl[1], 0.0, m.cylinder.height),
             m.target.id: (st.target[0], st.target[1], 0.0, m.target.height)}
    for d in dets:
        if d.id in truth:
            x, y, th, h = truth[d.id]
            px, py, pth = cal.marker_pose(d, h)
            assert math.dist((px, py), (x, y)) < 5, (d.id, px, py, x, y)
            assert abs((pth - th + math.pi) % (2 * math.pi) - math.pi) < math.radians(4)
            # a plain floor homography would be clearly worse for tall markers
            fx, fy = cal.to_floor(d.centre[None])[0]
            assert math.dist((fx, fy), (x, y)) > math.dist((px, py), (x, y))


def test_round_trip_image_arena():
    cfg, st, cam, dets, cal = _setup()
    pts = np.array([[100.0, 200.0], [1400.0, 900.0], [750.0, 500.0]])
    for h in (0, 100):
        back = cal.to_plane(cal.to_image(pts, h), h)
        assert np.abs(back - pts).max() < 0.5


def test_mirrored_corner_layout_is_handled():
    """Corners laid out mirrored (1 and 3 swapped): positions/heights must still be right."""
    cfg = config.load()
    cfg.markers["corners"] = config.Cfg({0: [0, 0], 1: [1000, 0], 2: [1000, 1000], 3: [0, 1000]})
    cfg.sim["image_noise"] = 0
    cfg.sim["camera_tilt_deg"] = 12
    st = SimState(cfg)
    st.petoi = [300.0, 700.0, math.radians(30)]
    st.cyl, st.target, st.pb = [700.0, 250.0], [800.0, 800.0], None
    cam = SimCamera(cfg, st)
    img, _ = cam.read()
    dets = MarkerDetector().detect(img)
    mirrored = {0: (0, 0), 1: (0, 1000), 2: (1000, 1000), 3: (1000, 0)}  # x <-> y swapped
    cp = {d.id: tuple(d.centre) for d in dets if d.id in mirrored}
    cal = Calibration.from_corners(cp, mirrored, cam.K, cam.dist, (cam.W, cam.H))
    assert cal.mirrored
    d = next(d for d in dets if d.id == cfg.markers.petoi.id)
    x, y, th = cal.marker_pose(d, cfg.markers.petoi.height)
    assert math.dist((x, y), (700, 300)) < 5
    assert abs(math.remainder(th - (math.pi / 2 - math.radians(30)), 2 * math.pi)) < math.radians(4)
