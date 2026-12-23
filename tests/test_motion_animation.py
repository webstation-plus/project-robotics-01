import matplotlib.pyplot as plt
import numpy as np

from robotics.map import GridMap
from robotics.motion_animation import MotionAnimation
from robotics.simulator import RoundTripSimulator


def test_controls():
    m = GridMap(np.zeros((1, 2)))
    sim = RoundTripSimulator(m, (0, 0), (0, 1))
    view = MotionAnimation(m, (0, 0), (0, 1), sim)
    try:
        initial = sim.snapshot
        view._tick()
        assert sim.snapshot == initial
        view.resume()
        view._tick()
        view.pause()
        view.step()
        assert sim.snapshot.position == (0, 1)
        assert list(view.robot.get_xdata()) == [1]
        view.resume()
        view._tick()
        view._tick()
        assert sim.is_finished and not view.running
        view.reset()
        assert sim.snapshot == initial
    finally:
        plt.close(view.figure)


def test_export(tmp_path):
    from PIL import Image

    from robotics.motion_animation import save_motion_gif

    m = GridMap(np.zeros((1, 2)))
    sim = RoundTripSimulator(m, (0, 0), (0, 1))
    path = tmp_path / "motion.gif"
    result, grabs = save_motion_gif(m, (0, 0), (0, 1), sim, path, interval=500)
    assert result.moves == 2
    assert result.final_position == (0, 0)
    assert grabs == 7
    with Image.open(path) as gif:
        assert gif.n_frames == 5
        assert gif.info["duration"] == 1000
        gif.seek(gif.n_frames - 1)
        assert gif.info["duration"] == 1000


def test_timer_close_and_speed():
    from unittest.mock import Mock

    m = GridMap(np.zeros((1, 2)))
    sim = RoundTripSimulator(m, (0, 0), (0, 1))
    view = MotionAnimation(m, (0, 0), (0, 1), sim)
    try:
        view.timer = Mock()
        view.resume()
        view.set_interval(120)
        assert view.timer.interval == 120
        for _ in range(4):
            view._tick()
        assert not view.running
        view.timer.stop.assert_called()
        before = sim.snapshot
        view.resume()
        view.step()
        assert sim.snapshot == before
        view.reset()
        view.resume()
        view._close()
        assert not view.running
    finally:
        plt.close(view.figure)
