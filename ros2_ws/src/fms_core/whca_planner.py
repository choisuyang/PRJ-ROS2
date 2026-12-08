"""Windowed Hierarchical Cooperative A* (WHCA*) space-time planner for 3-robot PRJ-ROS2 fleet.

Guarantees conflict-free planned paths over the canonical 19-cell warehouse graph:
- Vertex exclusion: no two robots occupy `(cell_id, t)`.
- Edge swap exclusion: no two robots traverse `(u -> v, t)` and `(v -> u, t)` simultaneously.
- Conflict Group exclusion: adjacent 0.574m pairs `{STAGE_PICK_A, CORR_0_2}` and
  `{STAGE_PICK_B, CORR_2_2}` cannot be concurrently reserved at time `t`.
- Decoupled execution (`PLAN.md` §2.2 #1): outputs next-cell waypoint paths executed via
  ADG pose-based cell Lock/Unlock handshakes rather than blind open-loop time tracking.
"""

from __future__ import annotations

from dataclasses import dataclass
import heapq
from typing import Any, Iterable, Optional

from .grid_graph import (
    ADJACENCY,
    CANONICAL_CELLS,
    cell_distance,
    conflict_peers,
)


@dataclass(frozen=True)
class PlanRequest:
    robot_id: str
    start_cell: str
    goal_cell: str
    priority: int | tuple[Any, ...]  # Lower = higher priority; accepts int tier or strict total-order tuple (tier, order_seq, robot_id)
    allow_goal_bay: bool = True

    def sort_key(self) -> tuple[Any, ...]:
        if isinstance(self.priority, tuple):
            return self.priority
        return (int(self.priority), self.robot_id)


class WHCAPlanner:
    """Windowed Hierarchical Cooperative A* planner with precomputed all-pairs true distance heuristic."""

    def __init__(self, window_steps: int = 20) -> None:
        self.window_steps = max(8, int(window_steps))
        self._heuristic: dict[tuple[str, str], float] = self._build_all_pairs_heuristic()

    @staticmethod
    def _build_all_pairs_heuristic() -> dict[tuple[str, str], float]:
        """Exact Dijkstra distances over canonical cells for admissible O(1) A* heuristic."""
        table: dict[tuple[str, str], float] = {}
        for src in CANONICAL_CELLS:
            dist: dict[str, float] = {src: 0.0}
            pq: list[tuple[float, str]] = [(0.0, src)]
            while pq:
                d, u = heapq.heappop(pq)
                if d > dist.get(u, float("inf")):
                    continue
                for v in ADJACENCY[u]:
                    nd = d + cell_distance(u, v)
                    if nd < dist.get(v, float("inf")):
                        dist[v] = nd
                        heapq.heappush(pq, (nd, v))
            for dst, val in dist.items():
                table[(src, dst)] = val
        return table

    def h(self, cell: str, goal: str) -> float:
        return self._heuristic.get((cell, goal), 10.0)

    def _is_vertex_free(
        self,
        cell: str,
        t: int,
        robot_id: str,
        vertex_res: dict[tuple[str, int], str],
    ) -> bool:
        for peer in conflict_peers(cell):
            owner = vertex_res.get((peer, t))
            if owner is not None and owner != robot_id:
                return False
        return True

    def _is_edge_free(
        self,
        u: str,
        v: str,
        t: int,
        robot_id: str,
        edge_res: dict[tuple[str, str, int], str],
    ) -> bool:
        # Block head-on swap (v -> u at same step t)
        rev_owner = edge_res.get((v, u, t))
        if rev_owner is not None and rev_owner != robot_id:
            return False
        return True

    def plan_single(
        self,
        req: PlanRequest,
        *,
        vertex_res: dict[tuple[str, int], str],
        edge_res: dict[tuple[str, str, int], str],
        blocked_cells: Optional[set[str]] = None,
        avoid_cells: Optional[set[str]] = None,
    ) -> list[str]:
        """Plans a single robot's space-time path (returns space-time cell sequence starting at t=0)."""
        blocked = blocked_cells or set()
        avoid = avoid_cells or set()
        start, goal = req.start_cell, req.goal_cell
        if start == goal:
            return [start]

        W = self.window_steps
        # State: (f_cost, g_cost, t, cell)
        pq: list[tuple[float, float, int, str]] = [(self.h(start, goal), 0.0, 0, start)]
        best_g: dict[tuple[str, int], float] = {(start, 0): 0.0}
        parent: dict[tuple[str, int], Optional[tuple[str, int]]] = {(start, 0): None}

        goal_node: Optional[tuple[str, int]] = None
        best_window_node: Optional[tuple[float, tuple[str, int]]] = None

        while pq:
            f, g, t, u = heapq.heappop(pq)
            if g > best_g.get((u, t), float("inf")) + 1e-9:
                continue
            if u == goal:
                goal_node = (u, t)
                break
            if t >= W:
                # Reached space-time window horizon: track node with best heuristic toward goal
                score = self.h(u, goal) + 0.05 * g
                if best_window_node is None or score < best_window_node[0]:
                    best_window_node = (score, (u, t))
                continue

            nt = t + 1
            # Candidate transitions: Wait in place (cheaper than a 2-hop turnaround bounce) + Move to legal neighbors
            candidates: list[tuple[str, float]] = [(u, 0.45)]
            for v in ADJACENCY[u]:
                if v in blocked and v != goal:
                    continue
                if v != goal and CANONICAL_CELLS[v].kind in ("bay", "charge", "wait"):
                    continue
                step_cost = cell_distance(u, v) + (2.5 if v in avoid else 0.15)
                candidates.append((v, step_cost))

            for v, cost in candidates:
                if not self._is_vertex_free(v, nt, req.robot_id, vertex_res):
                    continue
                if v != u and not self._is_edge_free(u, v, t, req.robot_id, edge_res):
                    continue
                ng = g + cost
                state = (v, nt)
                if ng < best_g.get(state, float("inf")) - 1e-9:
                    best_g[state] = ng
                    parent[state] = (u, t)
                    heapq.heappush(pq, (ng + self.h(v, goal), ng, nt, v))

        chosen = goal_node or (best_window_node[1] if best_window_node is not None else None)
        if chosen is None:
            return [start]

        # Reconstruct space-time sequence [c_0, c_1, ..., c_k]
        seq: list[str] = []
        cur: Optional[tuple[str, int]] = chosen
        while cur is not None:
            seq.append(cur[0])
            cur = parent[cur]
        seq.reverse()
        return seq

    @staticmethod
    def _compress_waypoints(space_time_seq: list[str]) -> list[str]:
        """Strips consecutive Wait duplicates and start cell to yield ADG FollowPath waypoints."""
        if len(space_time_seq) <= 1:
            return []
        out: list[str] = []
        prev = space_time_seq[0]
        for cell in space_time_seq[1:]:
            if cell != prev:
                out.append(cell)
                prev = cell
        return out

    def plan_fleet(
        self,
        requests: Iterable[PlanRequest],
        *,
        stationary_robots: Optional[dict[str, str]] = None,
        blocked_cells: Optional[set[str]] = None,
        avoid_cells: Optional[set[str]] = None,
    ) -> dict[str, list[str]]:
        """Hierarchically plans conflict-free ADG waypoint paths for all active robots."""
        vertex_res: dict[tuple[str, int], str] = {}
        edge_res: dict[tuple[str, str, int], str] = {}
        blocked = set(blocked_cells or ())

        # Reserve stationary robots across the entire window
        if stationary_robots:
            for rid, cell in stationary_robots.items():
                for t in range(self.window_steps + 1):
                    vertex_res[(cell, t)] = rid

        ordered = sorted(requests, key=lambda r: r.sort_key())
        # Seed every robot's t=0 current position so higher-priority robots cannot jump onto a robot at t=0
        for req in ordered:
            vertex_res[(req.start_cell, 0)] = req.robot_id

        plans: dict[str, list[str]] = {}
        for req in ordered:
            st_seq = self.plan_single(
                req,
                vertex_res=vertex_res,
                edge_res=edge_res,
                blocked_cells=blocked,
                avoid_cells=avoid_cells,
            )
            # Commit space-time vertex & edge reservations (hold goal for 2 extra ticks to prevent tailgating)
            for t, cell in enumerate(st_seq):
                vertex_res[(cell, t)] = req.robot_id
                if t + 1 < len(st_seq) and st_seq[t + 1] != cell:
                    edge_res[(cell, st_seq[t + 1], t)] = req.robot_id
            last_t = len(st_seq) - 1
            last_cell = st_seq[-1]
            for extra in range(1, 3):
                if last_t + extra <= self.window_steps:
                    vertex_res[(last_cell, last_t + extra)] = req.robot_id

            plans[req.robot_id] = self._compress_waypoints(st_seq)
        return plans
