"""Small runnable example of the GridMap interface."""

import numpy as np

from robotics import GridMap


def main() -> None:
    cells = np.zeros((5, 7), dtype=np.uint8)
    cells[1:4, 3] = 1
    grid_map = GridMap(cells)
    print("Map shape:", grid_map.shape)
    print(grid_map.to_numpy())
    position = (2, 2)
    print("Position:", position)
    print("Free neighbors:", grid_map.neighbors(position))


if __name__ == "__main__":
    main()
