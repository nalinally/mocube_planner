"""
探索器: 環境 (床・溝・障害物) の中で、床に対して動きながら目標の位置と形に着く手の列を探す.

各手は terrain.resolve_move で、床に対してどちらが動くかを決め、ぶつからず倒れないことを確かめる。
ID1 も床に対して動ける (計画では ID1 が原点の相対的な手に読み替える)。
モジュールは区別せずに形 (床に対する座標の集合) で探し、最後に ID を振る。

planar なら y が変わらない手 (x-z 平面の中の手) だけを探す。
"""

import heapq
import itertools

from mocube_planner.backends.search import connected_groups, NoSolution
from mocube_planner.commands import build_plan, MAX_REPLAY_ERROR, replay
from mocube_planner.model import SIDES
from mocube_planner.terrain import (
    apply_move, move_payload, payload_supported, resolve_move, to_relative_move)

__all__ = ['NoSolution', 'TerrainSearchBackend']


class TerrainSearchBackend:

    def __init__(self, environment, bounds, max_group=None, planar=True, weight=3.0,
                 max_expansions=500_000, log=None, carry=None, payload=None,
                 payload_goal=None):
        """
        パラメータ.

        environment: environment.Environment
        bounds: モジュールがいてよい範囲 ((x0, x1), (y0, y1), (z0, z1)) (両端を含む)
        max_group: 塊の手で動かす最大の台数 (None なら全台数 - 1)
        weight: A* の見積もりの重み
        carry: 物を載せるモジュールの ID (terrain の carry)。載せたまま変形する
        """
        self.carry = carry
        # 物 (terrain の move_payload) の初めの座標と、運ぶ先。運ぶ先があれば、形は問わずに物がそこに
        # 載った状態 (挟まれているだけではない) を目標にする
        self.payload = payload
        self.payload_goal = tuple(payload_goal) if payload_goal is not None else None
        self.environment = environment
        self.bounds = bounds
        self.max_group = max_group
        self.steps = [s for s in SIDES if not planar or s[1] == 0]
        self.weight = weight
        self.max_expansions = max_expansions
        self.log = log or (lambda message: None)

    def find_moves(self, initial, goal):
        """
        {ID: 座標} と目標の座標の集合 (どちらも床に対する座標) から、相対的な手の列を返す.

        手は [(ID または ID のタプル, 移動量), ...] で、塊を残りに対して動かす手 (床に対してどちらが動くかは
        terrain.resolve_move が決める)。
        """
        goal = frozenset(goal) if goal is not None else None
        if goal is not None and len(goal) != len(initial):
            raise NoSolution('目標形状のモジュール数が初期形状と違います')
        if goal is None and self.payload_goal is None:
            raise NoSolution('目標形状か物を運ぶ先が要ります')
        banned = set()
        while True:
            path = self._search(self._state(initial), goal, banned)
            moves, bad = self._assign_ids(initial, path)
            if bad is None:
                return moves
            self.log(f'積算の再生で指令どおりに動かない手を除いて探し直します: {bad}')
            banned.add(bad)

    def _state(self, positions, payload=None):
        """探索の状態: (形, 物を載せるモジュールの座標 (carry が無ければ None), 物の座標)."""
        carry_cell = positions[self.carry] if self.carry is not None else None
        return frozenset(positions.values()), carry_cell, (
            self.payload if payload is None else payload)

    def _inside(self, cell):
        return all(lo <= c <= hi for c, (lo, hi) in zip(cell, self.bounds))

    def _neighbors(self, state, banned):
        cells, carry_cell, payload = state
        positions = dict(enumerate(sorted(cells), 1))
        by_cell = {c: i for i, c in positions.items()}
        carry = by_cell[carry_cell] if carry_cell is not None else None
        limit = len(cells) - 1 if self.max_group is None else self.max_group
        groups = {frozenset([c]) for c in cells} | connected_groups(cells, limit)
        seen = set()
        for group in groups:
            ids = tuple(sorted(by_cell[c] for c in group))
            module = ids[0] if len(ids) == 1 else ids
            for step in self.steps:
                if (state, group, step) in banned:
                    continue
                try:
                    moved, world_step = resolve_move(
                        positions, module, step, self.environment, carry, payload)
                    moved_payload = move_payload(
                        positions, moved, world_step, payload, self.environment)
                except ValueError:
                    continue
                after = apply_move(positions, moved, world_step)
                nxt = (frozenset(after.values()), after[carry] if carry is not None else None,
                       moved_payload)
                if nxt in seen or not all(self._inside(c) for c in nxt[0]):
                    continue
                seen.add(nxt)
                yield nxt, group, step

    def _estimate(self, state, goal):
        cells, _, payload = state
        if goal is not None:
            # 目標の各セルから、いちばん近いモジュールまでの距離の和 (目標の位置に寄るほど小さい)
            return sum(min(sum(abs(a - b) for a, b in zip(g, c)) for c in cells) for g in goal)
        # 物から運ぶ先までの距離 (1 手で 1 マスしか動かない) と、物から離れているモジュールの近さ
        to_goal = sum(abs(a - b) for a, b in zip(payload, self.payload_goal))
        nearest = min(sum(abs(a - b) for a, b in zip(payload, c)) for c in cells)
        return to_goal + max(0, nearest - 1)

    def _reached(self, state, goal):
        cells, _, payload = state
        if goal is not None and cells != goal:
            return False
        if self.payload_goal is not None:
            positions = dict(enumerate(sorted(cells), 1))
            return payload == self.payload_goal and payload_supported(
                positions, payload, self.environment)
        return True

    def _search(self, start, goal, banned):
        count = itertools.count()
        queue = [(self.weight * self._estimate(start, goal), next(count), 0, start)]
        came = {start: None}
        cost = {start: 0}
        expansions = 0
        while queue:
            _, _, g, state = heapq.heappop(queue)
            if g > cost[state]:
                continue
            if self._reached(state, goal):
                path = []
                while came[state] is not None:
                    previous, group, step = came[state]
                    path.append((previous, group, step))
                    state = previous
                self.log(f'{expansions} 個の形を調べて、{len(path)} 手の列を見つけました')
                return path[::-1]
            expansions += 1
            if expansions > self.max_expansions:
                raise NoSolution(f'{self.max_expansions} 個の形を調べても見つかりませんでした')
            for nxt, group, step in self._neighbors(state, banned):
                if nxt not in cost or g + 1 < cost[nxt]:
                    cost[nxt] = g + 1
                    came[nxt] = (state, group, step)
                    priority = g + 1 + self.weight * self._estimate(nxt, goal)
                    heapq.heappush(queue, (priority, next(count), g + 1, nxt))
        raise NoSolution('条件を満たす手の列がありません')

    def _assign_ids(self, initial, path):
        """
        形の手の列に ID を振る.

        ID1 が原点の相対的な手に読み替えて積算で再生し、指令どおりに動かない手があれば
        (状態, 塊, 移動量) も返す。
        """
        positions = dict(initial)
        payload = self.payload
        moves = []
        for state, group, step in path:
            by_cell = {c: i for i, c in positions.items()}
            ids = tuple(sorted(by_cell[c] for c in group))
            module = ids[0] if len(ids) == 1 else ids
            moved, world_step = resolve_move(
                positions, module, step, self.environment, self.carry, payload)
            payload = move_payload(positions, moved, world_step, payload, self.environment)
            after = apply_move(positions, moved, world_step)
            if not self._replays(positions, after, moved, world_step):
                return moves, (state, group, step)
            moves.append((module, step))
            positions = after
        return moves, None

    @staticmethod
    def _replays(before, after, moved, world_step):
        """ID1 が原点の座標で、その 1 手が積算の再生どおりに動くか."""
        origin = before[1]
        relative_before = {i: tuple(a - b for a, b in zip(c, origin)) for i, c in before.items()}
        module, step = to_relative_move(moved, world_step, before)
        end = after[1]
        goal = {tuple(a - b for a, b in zip(c, end)) for c in after.values()}
        try:
            plan = build_plan(relative_before, [(module, step)], goal, check=False)
        except ValueError:
            return False
        return replay(plan) <= MAX_REPLAY_ERROR
