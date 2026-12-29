"""
探索器: 重さと床を考えて手の列を探す (Pathfinder を使わない).

1 台の手に加えて、塊の手 (ID1 を含まない、つながった max_group 台までの組) も探す。
どの手も model.check_move に加えて stability.check_motion (接地の範囲と、途中も含めた安定) を満たす。
見つけた手は 1 手ずつ mocube_estimator の積算で再生し、指令どおりに動かない手があれば
その手を除いて探し直す。

モジュールは区別せずに形 (座標の集合) で探し、最後に ID を振る。ID1 は動かない。
"""

import heapq
import itertools

from mocube_planner.commands import build_plan, MAX_REPLAY_ERROR, replay, servo_commands
from mocube_planner.model import add, check_move, SIDES, STATIC_ID
from mocube_planner.stability import check_motion


class NoSolution(Exception):
    pass


def connected_groups(cells, max_size):
    """与えた座標の中の、つながった 2..max_size 個の部分集合をすべて返す."""
    cells = set(cells)
    found = set()
    frontier = {frozenset([c]) for c in cells}
    for _ in range(max_size - 1):
        grown = set()
        for group in frontier:
            for cell in group:
                for side in SIDES:
                    neighbor = add(cell, side)
                    if neighbor in cells and neighbor not in group:
                        grown.add(group | {neighbor})
        found |= grown
        frontier = grown
    return found


class SearchBackend:

    def __init__(self, area, max_group=2, weight=2.0, max_expansions=2_000_000, log=None):
        """
        パラメータ.

        area: 接地してよい範囲 (stability.Area)
        max_group: 塊の手で動かす最大の台数 (1 なら 1 台の手だけ)
        weight: A* の見積もりの重み。1 なら必ず最短の手数、大きいほど速いが手数が増えることがある
        max_expansions: 調べる形の数の上限
        """
        self.area = area
        self.max_group = max_group
        self.weight = weight
        self.max_expansions = max_expansions
        self.log = log or (lambda message: None)
        self._checked = {}

    # ------------------------------------------------------------

    def find_moves(self, initial, goal):
        """{ID: 座標} と目標の座標の集合から、手の列 [(ID または ID のタプル, 移動量), ...] を返す."""
        origin = initial[STATIC_ID]
        goal = frozenset(goal)
        if origin not in goal:
            raise NoSolution(f'目標形状に ID{STATIC_ID} の位置 (原点) がありません')
        if len(goal) != len(initial):
            raise NoSolution('目標形状のモジュール数が初期形状と違います')
        banned = set()
        while True:
            path = self._search(origin, frozenset(initial.values()), goal, banned)
            moves, bad = self._assign_ids(initial, path)
            if bad is None:
                return moves
            self.log(f'再生で指令どおりに動かない手を除いて探し直します: {bad}')
            banned.add(bad)

    # ------------------------------------------------------------

    @staticmethod
    def _positions(origin, cells):
        """形を ID1 が原点の {ID: 座標} にする (ID1 以外の ID は仮)."""
        others = sorted(c for c in cells if c != origin)
        return {STATIC_ID: origin, **dict(enumerate(others, STATIC_ID + 1))}

    def _valid(self, positions, group_ids, step):
        module = group_ids[0] if len(group_ids) == 1 else tuple(group_ids)
        try:
            check_move(positions, module, step)
            check_motion(positions, module, step, self.area)
            servo_commands(positions, module, step, 100.0)
        except ValueError:
            return False
        return True

    def _neighbors(self, origin, cells, banned):
        positions = self._positions(origin, cells)
        by_cell = {c: i for i, c in positions.items()}
        movable = [c for c in cells if c != origin]
        groups = [frozenset([c]) for c in movable]
        if self.max_group > 1:
            groups += connected_groups(movable, self.max_group)
        for group in groups:
            ids = tuple(sorted(by_cell[c] for c in group))
            for step in SIDES:
                key = (cells, group, step)
                if key in banned:
                    continue
                if key not in self._checked:
                    self._checked[key] = self._valid(positions, ids, step)
                if self._checked[key]:
                    moved = {add(c, step) for c in group}
                    yield (cells - group) | moved, group, step

    def _estimate(self, cells, goal):
        """残りの手数の見積もり. 1 手で埋まる目標のマスは max_group 個までなので、本当の手数を超えない."""
        return -(-len(goal - cells) // self.max_group)

    def _search(self, origin, start, goal, banned):
        count = itertools.count()
        queue = [(self.weight * self._estimate(start, goal), next(count), 0, start)]
        came = {start: None}
        cost = {start: 0}
        expansions = 0
        while queue:
            _, _, g, cells = heapq.heappop(queue)
            if g > cost[cells]:
                continue
            if cells == goal:
                path = []
                while came[cells] is not None:
                    previous, group, step = came[cells]
                    path.append((previous, group, step))
                    cells = previous
                return path[::-1]
            expansions += 1
            if expansions > self.max_expansions:
                raise NoSolution(f'{self.max_expansions} 個の形を調べても見つかりませんでした')
            for nxt, group, step in self._neighbors(origin, cells, banned):
                if nxt not in cost or g + 1 < cost[nxt]:
                    cost[nxt] = g + 1
                    came[nxt] = (cells, group, step)
                    priority = g + 1 + self.weight * self._estimate(nxt, goal)
                    heapq.heappush(queue, (priority, next(count), g + 1, nxt))
        raise NoSolution('条件を満たす手の列がありません')

    def _assign_ids(self, initial, path):
        """形の手の列に ID を振る. 再生で指令どおりに動かない手があれば (形, 塊, 移動量) も返す."""
        positions = dict(initial)
        moves = []
        for cells, group, step in path:
            by_cell = {c: i for i, c in positions.items()}
            ids = tuple(sorted(by_cell[c] for c in group))
            module = ids[0] if len(ids) == 1 else ids
            after = {**positions, **{i: add(positions[i], step) for i in ids}}
            plan = build_plan(positions, [(module, step)], set(after.values()))
            if replay(plan) > MAX_REPLAY_ERROR:
                return moves, (cells, group, step)
            moves.append((module, step))
            positions = after
        return moves, None
