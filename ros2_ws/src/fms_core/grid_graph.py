"""Canonical 19-cell warehouse graph, shortest-path routing, and Conflict-Group atomic cell locking.

Matches `docs/INTERFACES.md` §1.2 1:1:
- All 19 canonical cell_ids with exact (x, y, yaw) coordinates.
- No direct `STAGE_PICK_A <-> STAGE_PICK_B` edge (must traverse `CORR_*` corridor).
- Atomic Conflict Groups for 0.574m adjacent pairs:
  `{STAGE_PICK_A, CORR_0_2}` and `{STAGE_PICK_B, CORR_2_2}`.
"""

from __future__ import annotations

from dataclasses import dataclass
import heapq
import math
from typing import Optional


@dataclass(frozen=True)
class CellSpec:
    cell_id: str
    kind: str  # "charge" | "corridor" | "staging" | "bay" | "wait"
    x: float
    y: float
    yaw: float
    aruco_id: Optional[int] = None


# Canonical 19 cells (INTERFACES.md §1.2)
CANONICAL_CELLS: dict[str, CellSpec] = {
    # Charging bays (ArUco ID 01~03)
    "CHG_1": CellSpec("CHG_1", "charge", 0.000, 1.600, math.pi, aruco_id=1),
    "CHG_2": CellSpec("CHG_2", "charge", 0.000, 0.800, math.pi, aruco_id=2),
    "CHG_3": CellSpec("CHG_3", "charge", 0.000, 0.000, math.pi, aruco_id=3),
    # 3x3 Corridor grid (0.80 m spacing)
    "CORR_0_0": CellSpec("CORR_0_0", "corridor", 0.800, 0.000, 0.0),
    "CORR_0_1": CellSpec("CORR_0_1", "corridor", 0.800, 0.800, 0.0),
    "CORR_0_2": CellSpec("CORR_0_2", "corridor", 0.800, 1.600, 0.0),
    "CORR_1_0": CellSpec("CORR_1_0", "corridor", 1.600, 0.000, 0.0),
    "CORR_1_1": CellSpec("CORR_1_1", "corridor", 1.600, 0.800, 0.0),
    "CORR_1_2": CellSpec("CORR_1_2", "corridor", 1.600, 1.600, 0.0),
    "CORR_2_0": CellSpec("CORR_2_0", "corridor", 2.400, 0.000, 0.0),
    "CORR_2_1": CellSpec("CORR_2_1", "corridor", 2.400, 0.800, 0.0),
    "CORR_2_2": CellSpec("CORR_2_2", "corridor", 2.400, 1.600, 0.0),
    # Pickup staging & radial 2-slot bays (omx_pick origin = (1.60, 2.75), +/-52.5 deg)
    "STAGE_PICK_A": CellSpec("STAGE_PICK_A", "staging", 0.846, 2.172, 0.6545),
    "STAGE_PICK_B": CellSpec("STAGE_PICK_B", "staging", 2.354, 2.172, 2.4871),
    "PICK_A": CellSpec("PICK_A", "bay", 1.322, 2.537, 0.6545, aruco_id=11),
    "PICK_B": CellSpec("PICK_B", "bay", 1.878, 2.537, 2.4871, aruco_id=12),
    # Packing wait / staging / bay (omx_pack origin = (4.00, 0.80))
    "WAIT_PACK": CellSpec("WAIT_PACK", "wait", 3.200, 1.600, -1.5708),
    "STAGE_PACK": CellSpec("STAGE_PACK", "staging", 3.050, 0.800, 0.0000),
    "PACK_A": CellSpec("PACK_A", "bay", 3.670, 0.800, 0.0000, aruco_id=21),
}

OMX_PICK_ORIGIN_XY: tuple[float, float] = (1.600, 2.750)
OMX_PACK_ORIGIN_XY: tuple[float, float] = (4.000, 0.800)

STAGING_OF_BAY: dict[str, str] = {
    "CHG_1": "CORR_0_2",
    "CHG_2": "CORR_0_1",
    "CHG_3": "CORR_0_0",
    "PICK_A": "STAGE_PICK_A",
    "PICK_B": "STAGE_PICK_B",
    "PACK_A": "STAGE_PACK",
}

# Undirected graph edges — explicitly NO direct STAGE_PICK_A <-> STAGE_PICK_B edge
_UNDIRECTED_EDGES: tuple[tuple[str, str], ...] = (
    # Charging bays <-> corridor
    ("CHG_1", "CORR_0_2"),
    ("CHG_2", "CORR_0_1"),
    ("CHG_3", "CORR_0_0"),
    # 3x3 corridor 4-neighbor grid
    ("CORR_0_0", "CORR_0_1"),
    ("CORR_0_1", "CORR_0_2"),
    ("CORR_1_0", "CORR_1_1"),
    ("CORR_1_1", "CORR_1_2"),
    ("CORR_2_0", "CORR_2_1"),
    ("CORR_2_1", "CORR_2_2"),
    ("CORR_0_0", "CORR_1_0"),
    ("CORR_1_0", "CORR_2_0"),
    ("CORR_0_1", "CORR_1_1"),
    ("CORR_1_1", "CORR_2_1"),
    ("CORR_0_2", "CORR_1_2"),
    ("CORR_1_2", "CORR_2_2"),
    # Pickup staging <-> corridor (must route via CORR_1_2 between PICK_A & PICK_B)
    ("STAGE_PICK_A", "CORR_0_2"),
    ("STAGE_PICK_A", "CORR_1_2"),
    ("STAGE_PICK_B", "CORR_1_2"),
    ("STAGE_PICK_B", "CORR_2_2"),
    # Pickup bays <-> staging
    ("PICK_A", "STAGE_PICK_A"),
    ("PICK_B", "STAGE_PICK_B"),
    # Packing wait & staging <-> corridor / bay
    ("WAIT_PACK", "CORR_2_2"),
    ("WAIT_PACK", "STAGE_PACK"),
    ("STAGE_PACK", "CORR_2_1"),
    ("PACK_A", "STAGE_PACK"),
)

# Conflict Groups: adjacent cell pairs spaced 0.574m apart cannot be concurrently held by 2 robots
CONFLICT_GROUPS: tuple[frozenset[str], ...] = (
    frozenset({"STAGE_PICK_A", "CORR_0_2"}),
    frozenset({"STAGE_PICK_B", "CORR_2_2"}),
)


def _build_adjacency() -> dict[str, tuple[str, ...]]:
    adj: dict[str, list[str]] = {cid: [] for cid in CANONICAL_CELLS}
    for u, v in _UNDIRECTED_EDGES:
        adj[u].append(v)
        adj[v].append(u)
    return {k: tuple(sorted(vs)) for k, vs in adj.items()}


ADJACENCY: dict[str, tuple[str, ...]] = _build_adjacency()


def cell_distance(a: str, b: str) -> float:
    ca, cb = CANONICAL_CELLS[a], CANONICAL_CELLS[b]
    return math.hypot(ca.x - cb.x, ca.y - cb.y)


def conflict_peers(cell_id: str) -> frozenset[str]:
    """Returns all cells (including `cell_id`) sharing a mutual-exclusion Conflict Group."""
    peers = {cell_id}
    for grp in CONFLICT_GROUPS:
        if cell_id in grp:
            peers.update(grp)
    return frozenset(peers)


def shortest_path(start: str, goal: str, *, allow_bay_transit: bool = False) -> list[str]:
    """Dijkstra shortest path over the canonical 19-cell graph (excludes start, includes goal)."""
    if start not in CANONICAL_CELLS or goal not in CANONICAL_CELLS:
        raise ValueError(f"Unknown cell_id: start={start!r}, goal={goal!r}")
    if start == goal:
        return []

    pq: list[tuple[float, str]] = [(0.0, start)]
    dist: dict[str, float] = {start: 0.0}
    prev: dict[str, str] = {}

    while pq:
        d, u = heapq.heappop(pq)
        if u == goal:
            break
        if d > dist.get(u, float("inf")):
            continue
        for v in ADJACENCY[u]:
            if not allow_bay_transit and v != goal and CANONICAL_CELLS[v].kind in ("bay", "charge", "wait"):
                continue
            nd = d + cell_distance(u, v)
            if nd < dist.get(v, float("inf")):
                dist[v] = nd
                prev[v] = u
                heapq.heappush(pq, (nd, v))

    if goal not in prev:
        raise RuntimeError(f"No valid path from {start} to {goal}")

    path: list[str] = []
    cur = goal
    while cur != start:
        path.append(cur)
        cur = prev[cur]
    path.reverse()
    return path


class GridLockManager:
    """Atomic ADG cell & Conflict-Group lock table for collision-free execution."""

    def __init__(self) -> None:
        self._owners: dict[str, str] = {}          # cell_id -> robot_id
        self._obstacles: dict[str, float] = {}     # cell_id -> unblock sim_time_sec

    def block_cell(self, cell_id: str, until_sec: float) -> None:
        if cell_id not in CANONICAL_CELLS:
            raise ValueError(f"Unknown cell_id: {cell_id!r}")
        self._obstacles[cell_id] = until_sec

    def clear_expired_obstacles(self, now_sec: float) -> list[str]:
        cleared = [cid for cid, until in self._obstacles.items() if now_sec >= until]
        for cid in cleared:
            del self._obstacles[cid]
        return cleared

    def unblock_cell(self, cell_id: str) -> None:
        self._obstacles.pop(cell_id, None)

    def is_blocked_by_obstacle(self, cell_id: str) -> bool:
        return cell_id in self._obstacles

    def owner_of(self, cell_id: str) -> Optional[str]:
        return self._owners.get(cell_id)

    def conflict_blocker(self, cell_id: str, robot_id: str) -> Optional[str]:
        """Returns conflicting robot_id or 'obstacle' if `cell_id` or its Conflict Group is held."""
        for peer in conflict_peers(cell_id):
            if peer in self._obstacles:
                return "obstacle"
            owner = self._owners.get(peer)
            if owner is not None and owner != robot_id:
                return owner
        return None

    def is_free_for(self, cell_id: str, robot_id: str) -> bool:
        return self.conflict_blocker(cell_id, robot_id) is None

    def try_lock(self, cell_id: str, robot_id: str) -> bool:
        """Atomically locks `cell_id` iff neither `cell_id` nor any Conflict Group peer is held by another."""
        if cell_id not in CANONICAL_CELLS:
            return False
        if self.conflict_blocker(cell_id, robot_id) is not None:
            return False
        self._owners[cell_id] = robot_id
        return True

    def unlock(self, cell_id: str, robot_id: str) -> None:
        if self._owners.get(cell_id) == robot_id:
            del self._owners[cell_id]

    def release_all_for(self, robot_id: str) -> None:
        for cid in [k for k, v in self._owners.items() if v == robot_id]:
            del self._owners[cid]

    def snapshot(self, occupied_by: dict[str, str], workspace_locked_cells: set[str]) -> list[dict]:
        """Returns INTERFACES.md §5.2 `cell_locks` list."""
        entries: list[dict] = []
        seen: set[str] = set()
        for cid, owner in sorted(self._owners.items()):
            entries.append(
                {
                    "cell_id": cid,
                    "owner_robot_id": owner,
                    "occupied": occupied_by.get(cid) == owner,
                    "workspace_locked": cid in workspace_locked_cells,
                }
            )
            seen.add(cid)
        for cid in sorted(self._obstacles.keys()):
            if cid not in seen:
                entries.append(
                    {
                        "cell_id": cid,
                        "owner_robot_id": "",
                        "occupied": True,
                        "workspace_locked": False,
                    }
                )
        return entries
