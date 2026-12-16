import numpy as np
import pytest

from robotics import GridMap


@pytest.fixture
def sample_map():
    return GridMap(
        np.array(
            [
                [0, 0, 0],
                [0, 1, 0],
                [0, 0, 0],
            ],
            dtype=np.uint8,
        )
    )


def test_shape(sample_map):
    assert sample_map.shape == (3, 3)


@pytest.mark.parametrize(
    "pos, expected",
    [
        ((0, 0), True),
        ((2, 2), True),
        ((-1, 0), False),
        ((0, -1), False),
        ((3, 0), False),
        ((0, 3), False),
    ],
)
def test_in_bounds(sample_map, pos, expected):
    assert sample_map.in_bounds(pos) is expected


@pytest.mark.parametrize(
    "pos, expected",
    [
        ((0, 0), True),
        ((1, 1), False),
        ((2, 2), True),
        ((-1, 0), False),
        ((3, 2), False),
    ],
)
def test_is_free(sample_map, pos, expected):
    assert sample_map.is_free(pos) is expected


def test_neighbors_center_with_obstacle(sample_map):
    assert sample_map.neighbors((1, 0)) == [(0, 0), (2, 0)]


def test_neighbors_corner(sample_map):
    assert sample_map.neighbors((0, 0)) == [(1, 0), (0, 1)]


def test_neighbors_blocked_and_outside(sample_map):
    assert sample_map.neighbors((1, 1)) == []
    assert sample_map.neighbors((-1, 0)) == []


def test_constructor_copies_input():
    original = np.zeros((2, 2), dtype=np.uint8)
    grid_map = GridMap(original)
    original[0, 0] = 1
    assert grid_map.is_free((0, 0)) is True


def test_to_numpy_returns_copy(sample_map):
    copy = sample_map.to_numpy()
    copy[0, 0] = 1
    assert sample_map.is_free((0, 0)) is True
    assert copy.dtype == np.uint8


@pytest.mark.parametrize(
    "bad_grid",
    [
        np.array([0, 1]),
        np.zeros((0, 3)),
        np.zeros((3, 0)),
        np.zeros((2, 2, 2)),
        np.array([[0, 2]]),
        np.array([[0, -1]]),
        np.array([[0, np.nan]]),
    ],
)
def test_invalid_maps_raise_value_error(bad_grid):
    with pytest.raises(ValueError):
        GridMap(bad_grid)


def test_single_cell_grid():
    grid_map = GridMap(np.array([[0]]))
    assert grid_map.shape == (1, 1)
    assert grid_map.neighbors((0, 0)) == []


def test_non_square_grid():
    grid_map = GridMap(np.zeros((2, 4)))
    assert grid_map.shape == (2, 4)
    assert grid_map.in_bounds((1, 3))
    assert not grid_map.in_bounds((2, 3))
