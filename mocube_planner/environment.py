"""
静的な環境 (床・溝・障害物) を格子のセルで表す.

座標はマス単位で、計画と同じ (計画の ID1 の初期位置が原点)。モジュールは z >= 0 に置き、
床は z = -1 のセルの並びとして表す。
  - floor: 床のある範囲 {'x': [x0, x1], 'y': [y0, y1]} (両端を含む)。None なら無限に広い床
  - gaps:  床から抜くセルの箱 (溝)。[{'min': [x, y, z], 'max': [x, y, z]}, ...] (両端を含む)
  - boxes: 置く障害物のセルの箱 (段・壁・天井など)。形は gaps と同じ

連続な位置 (マス単位の float) で、モジュールが障害物にめり込むか、何に載っているかも調べる。
ROS に依存しないので単体テストできる。mocube_sim もこれを使う。
"""

import itertools
import json
import math
from pathlib import Path

import yaml

FLOOR_Z = -1
EPS = 1e-6       # めり込みとみなさない重なり [マス]
TOUCH = 1e-3     # 上に載っているとみなす高さのずれ [マス]


def _box(spec):
    lo = tuple(int(v) for v in spec['min'])
    hi = tuple(int(v) for v in spec['max'])
    if len(lo) != 3 or len(hi) != 3 or any(a > b for a, b in zip(lo, hi)):
        raise ValueError(f'箱の指定が正しくありません: {spec}')
    return lo, hi


def _in_box(cell, box):
    lo, hi = box
    return all(a <= c <= b for a, c, b in zip(lo, cell, hi))


class Environment:

    def __init__(self, floor=None, gaps=(), boxes=()):
        self.floor = None
        if floor is not None:
            self.floor = (tuple(int(v) for v in floor['x']), tuple(int(v) for v in floor['y']))
        self.gaps = [_box(b) for b in gaps]
        self.boxes = [_box(b) for b in boxes]

    # ------------------------------------------------------------
    # 読み書き
    # ------------------------------------------------------------

    @classmethod
    def from_dict(cls, data):
        data = data or {}
        return cls(data.get('floor'), data.get('gaps', ()), data.get('boxes', ()))

    def to_dict(self):
        data = {}
        if self.floor is not None:
            data['floor'] = {'x': list(self.floor[0]), 'y': list(self.floor[1])}
        data['gaps'] = [{'min': list(lo), 'max': list(hi)} for lo, hi in self.gaps]
        data['boxes'] = [{'min': list(lo), 'max': list(hi)} for lo, hi in self.boxes]
        return data

    def shifted(self, offset):
        """座標を offset だけずらした環境 (シナリオの座標を ID1 が原点の座標に直すのに使う)."""
        dx, dy, dz = (int(v) for v in offset)

        def move(box):
            lo, hi = box
            return {'min': [lo[0] + dx, lo[1] + dy, lo[2] + dz],
                    'max': [hi[0] + dx, hi[1] + dy, hi[2] + dz]}

        floor = None
        if self.floor is not None:
            floor = {'x': [self.floor[0][0] + dx, self.floor[0][1] + dx],
                     'y': [self.floor[1][0] + dy, self.floor[1][1] + dy]}
        if dz != 0:
            raise ValueError('床は z = -1 に固定なので、上下にはずらせません (static のモジュールを z = 0 に置いてください)')
        return Environment(floor, [move(b) for b in self.gaps], [move(b) for b in self.boxes])

    # ------------------------------------------------------------
    # セル
    # ------------------------------------------------------------

    def is_static(self, cell):
        """格子点 cell が床か障害物で埋まっているか."""
        cell = tuple(int(v) for v in cell)
        if any(_in_box(cell, b) for b in self.boxes):
            return True
        if cell[2] != FLOOR_Z or any(_in_box(cell, g) for g in self.gaps):
            return False
        if self.floor is None:
            return True
        (x0, x1), (y0, y1) = self.floor
        return x0 <= cell[0] <= x1 and y0 <= cell[1] <= y1

    def display_cells(self, margin=3, around=()):
        """
        表示用の有限なセルの集合.

        床が無限のときは、障害物と around (モジュールの位置など) を margin マス広げた範囲の床を描く。
        """
        cells = set()
        for lo, hi in self.boxes:
            cells |= set(itertools.product(*(range(a, b + 1) for a, b in zip(lo, hi))))
        if self.floor is not None:
            (x0, x1), (y0, y1) = self.floor
        else:
            points = [c for box in self.boxes + self.gaps for c in box] + [tuple(a) for a in around]
            if not points:
                points = [(0, 0, 0)]
            x0 = min(p[0] for p in points) - margin
            x1 = max(p[0] for p in points) + margin
            y0 = min(p[1] for p in points) - margin
            y1 = max(p[1] for p in points) + margin
        for x in range(x0, x1 + 1):
            for y in range(y0, y1 + 1):
                if self.is_static((x, y, FLOOR_Z)):
                    cells.add((x, y, FLOOR_Z))
        return cells

    # ------------------------------------------------------------
    # 連続な位置 (マス単位)
    # ------------------------------------------------------------

    @staticmethod
    def _nearby(center):
        """center の立方体と重なりうる格子点."""
        ranges = [range(math.floor(c), math.ceil(c) + 1) for c in center]
        return itertools.product(*ranges)

    def penetrates(self, center):
        """中心 center (マス単位) のモジュールが、床か障害物にめり込むか."""
        for cell in self._nearby(center):
            if all(abs(c - k) < 1.0 - EPS for c, k in zip(center, cell)) and self.is_static(cell):
                return True
        return False

    def support_rects(self, center):
        """
        中心 center のモジュールが載っている床・障害物の上面と底面の重なり [(x0, y0, x1, y1), ...].

        底面の高さが格子に合っていない (上下に動いている途中) なら空。
        """
        below = center[2] - 1.0
        if abs(below - round(below)) > TOUCH:
            return []
        z = round(below)
        rects = []
        for x in range(math.floor(center[0]), math.ceil(center[0]) + 1):
            for y in range(math.floor(center[1]), math.ceil(center[1]) + 1):
                x0, x1 = max(x, center[0]) - 0.5, min(x, center[0]) + 0.5
                y0, y1 = max(y, center[1]) - 0.5, min(y, center[1]) + 0.5
                if x1 - x0 > EPS and y1 - y0 > EPS and self.is_static((x, y, z)):
                    rects.append((x0, y0, x1, y1))
        return rects

    def supported(self, center):
        return bool(self.support_rects(center))


def load_environment(path):
    """環境の YAML か JSON を読む. 計画の JSON なら 'environment' を使う."""
    text = Path(path).read_text(encoding='utf-8')
    data = json.loads(text) if str(path).endswith('.json') else yaml.safe_load(text)
    if isinstance(data, dict) and 'environment' in data:
        data = data['environment']
    return Environment.from_dict(data)
