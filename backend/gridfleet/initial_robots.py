"""Seeded robot placement, independent of cargo-location optimisation."""
import random
from gridfleet.map import WarehouseMap


def initial_robot_positions(warehouse_map: WarehouseMap, count: int, seed: int) -> dict[str, tuple[int, int]]:
    warehouse_map.validate()
    if type(count) is not int or count <= 0 or type(seed) is not int:
        raise ValueError('count must be positive integer and seed integer')
    cells = [(r, c) for r, row in enumerate(warehouse_map.grid) for c, kind in enumerate(row) if kind in 'SA']
    if count > len(cells):
        raise ValueError('not enough legal, distinct initial robot cells')
    positions = random.Random(seed).sample(cells, count)
    return {f'R-{index:04}': pos for index, pos in enumerate(positions, 1)}
