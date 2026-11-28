"""Task-specific static traversal rules; does not establish traffic safety."""
from gridfleet.map import WarehouseMap


def traversable(m: WarehouseMap, cell: tuple[int,int], *, loaded: bool,
                inventory: set[tuple[int,int]], allowed_facility: str | None = None,
                handling_cargo_cell: tuple[int,int] | None = None) -> bool:
    if not isinstance(cell,tuple) or len(cell)!=2 or any(type(x) is not int for x in cell):
        return False
    r,c=cell
    if not (0<=r<m.rows and 0<=c<m.cols): return False
    kind=m.grid[r][c]
    if kind == 'X': return False
    if kind in 'IOC':
        return any(f.id == allowed_facility and (f.row,f.col) == cell for f in m.facilities)
    if loaded and cell in inventory and cell != handling_cargo_cell: return False
    return kind in 'SA'
