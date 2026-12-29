"""
x-z 平面の中だけの手で、今の形から行ける形を幅優先探索ですべて調べ、選んだ形への最短の手の列を作る.

1 手は、つながった 2 つの組に分けて、一方をもう一方に対して 1 マス滑らせること。どの台も動いてよく、
4 台の組が 1 台の上を滑る手もある。床に対してどちらの組が動くかは mocube_estimator の ground.py の決まりで決め、
手の条件は plan --stable と同じ (stability.py): 接地がずっと size マスの範囲に収まり、途中も倒れない。

探すときの座標は床に対するもの (床が z = 0) で、台は区別しない。探し終えてから ID を振り、計画には、推定と同じく
ID1 (原点のモジュール) から見た座標で書く。ID1 が動く手では、ほかの全員が逆に動く手として書き、
床に対する動きを 'moves' に残す。相対的な動きは同じなので、回すサーボも同じ。
"""

from collections import namedtuple
from itertools import combinations

from mocube_estimator.ground import stays
from mocube_planner.backends.search import NoSolution
from mocube_planner.commands import build_plan, MAX_REPLAY_ERROR, replay, servo_commands
from mocube_planner.model import add, check_move, is_connected, STATIC_ID
from mocube_planner.shape_fit import normalize
from mocube_planner.stability import Area, check_motion, check_state

STEPS = ((1, 0, 0), (-1, 0, 0), (0, 0, 1), (0, 0, -1))

# group: 床に対して動くマスの集合、step: その向き、
# flipped: サーボの指令を、残りのほうが逆に動く手として作るか (check_move を通るのがそちらだけのとき)
Slide = namedtuple('Slide', 'group step flipped')


def shape_of(cells):
    """(x, y, z) の座標の集まりの形 (x, z) を返す."""
    return normalize((c[0], c[2]) for c in cells)


def tips_over(shape):
    """形 (x, z) を床に置いて立てたとき、重心が支えの外に出て倒れるか."""
    cells = {i: (x, 0, z) for i, (x, z) in enumerate(sorted(normalize(shape)))}
    try:
        check_state(cells, Area(0, 0, len(cells), 1))
    except ValueError:
        return True
    return False


def opposite(step):
    return tuple(-v for v in step)


def slides(cells, max_group):
    """形 cells (床が z = 0 の座標の集合) でできる手 (Slide) を、動く台数の少ない順に返す."""
    order = sorted(cells)
    # 仮の ID。check_move が動かさない ID1 は使わない
    named = dict(enumerate(order, STATIC_ID + 1))
    wide = Area(order[0][0] - 1, order[0][1], order[-1][0] - order[0][0] + 3, 1)
    found = []
    # 2 つの組のうち、小さいほうを選ぶ (向きは両方調べるので、残りが動く手も入る)
    for size in range(1, len(order) // 2 + 1):
        for part in combinations(named, size):
            rest = tuple(i for i in named if i not in part)
            if (2 * size == len(order) and STATIC_ID + 1 not in part
                    or not is_connected(named[i] for i in part)
                    or not is_connected(named[i] for i in rest)):
                continue
            for step in STEPS:
                fixed = stays(named, part, step)
                # 床に対して動く組と、その向き
                group, way, other = ((rest, opposite(step), part) if fixed & set(part)
                                     else (part, step, rest))
                if len(group) > max_group:
                    continue
                for ids, direction, flipped in ((group, way, False),
                                                (other, opposite(way), True)):
                    try:
                        check_move(named, ids, direction)
                        servo_commands(named, ids, direction, 100.0)
                    except ValueError:
                        continue
                    break
                else:
                    continue
                try:
                    check_motion(named, group, way, wide)
                except ValueError:
                    continue
                found.append(Slide(frozenset(named[i] for i in group), way, flipped))
    return sorted(found, key=lambda s: (len(s.group), sorted(s.group), s.step))


class PlanarPlanner:

    def __init__(self, initial, size=5, max_group=4):
        """今の形 initial ({ID: 座標}) から行ける形を調べる. 条件に合わなければ ValueError."""
        if len({c[1] for c in initial.values()}) != 1:
            raise ValueError('初期形状が x-z 平面に並んでいません')
        self.initial = dict(initial)
        self.max_group = max_group
        floor = min(c[2] for c in initial.values())
        self._start = {i: (x, y, z - floor) for i, (x, y, z) in initial.items()}
        self._slides = {}   # 形 (左端を x = 0 にした座標の集合) -> [Slide, ...]
        self._banned = set()  # 再生で指令どおりに動かなかった手 (形, Slide)
        ground = [c[0] for c in self._start.values() if c[2] == 0]
        y = next(iter(initial.values()))[1]
        self._areas = []
        reason = f'接地が {size} マスに収まりません'
        for x0 in range(max(ground) - size + 1, min(ground) + 1):
            area = Area(x0, y, size, 1)
            try:
                check_state(self._start, area)
            except ValueError as error:
                reason = str(error)
                continue
            self._areas.append(area)
        if not self._areas:
            raise ValueError(f'初期形状が条件を満たしません: {reason}')
        self._explore()

    def _explore(self):
        """幅優先探索で、行ける形への最短の手の列をすべて求める."""
        self._routes = {}  # 形 -> [(前の座標の集合, Slide), ...]
        for area in self._areas:
            start = frozenset(self._start.values())
            came = {start: None}
            queue = [start]
            for cells in queue:
                for slide, after in self._next(cells, area):
                    if after not in came:
                        came[after] = (cells, slide)
                        queue.append(after)
            for cells in came:
                path, at = [], cells
                while came[at] is not None:
                    path.append(came[at])
                    at = came[at][0]
                best = self._routes.get(shape_of(cells))
                if best is None or len(path) < len(best):
                    self._routes[shape_of(cells)] = path[::-1]

    def _next(self, cells, area):
        left = min(c[0] for c in cells)
        shape = frozenset((x - left, y, z) for x, y, z in cells)
        if shape not in self._slides:
            self._slides[shape] = slides(shape, self.max_group)
        for slide in self._slides[shape]:
            if (shape, slide) in self._banned:
                continue
            group = frozenset(add(c, (left, 0, 0)) for c in slide.group)
            after = (cells - group) | {add(c, slide.step) for c in group}
            if all(area.contains(c) for c in after if c[2] == 0):
                yield slide._replace(group=group), after

    @property
    def shapes(self):
        """{行ける形: 手数}. 今の形 (0 手) も含む."""
        return {shape: len(path) for shape, path in self._routes.items()}

    def plan(self, shape, speed_deg=100.0):
        """形への計画 (commands.build_plan と同じ形の dict) を返す. 作れなければ NoSolution."""
        while True:
            path = self._routes.get(normalize(shape))
            if path is None:
                raise NoSolution('この形への手の列がありません')
            plan, bad = self._build(path, speed_deg)
            if bad is None:
                return plan
            self._banned.add(bad)
            self._explore()

    def _build(self, path, speed_deg):
        """手の列に ID を振って計画にする. 再生で指令どおりに動かない手があれば (形, Slide) も返す."""
        positions = dict(self.initial)  # ID1 から見た座標
        world = dict(self._start)       # 床に対する座標
        plan = None
        for cells, slide in path:
            group = tuple(sorted(i for i, c in world.items() if c in slide.group))
            rest = tuple(sorted(set(world) - set(group)))
            # 指令は check_move を通る側で作り、座標は ID1 の動かない側で書く
            ids, step = (rest, opposite(slide.step)) if slide.flipped else (group, slide.step)
            commands = servo_commands(positions, ids, step, speed_deg)
            moved = STATIC_ID in group
            ids, step = (rest, opposite(slide.step)) if moved else (group, slide.step)
            goal = {**positions, **{i: add(positions[i], step) for i in ids}}
            part = build_plan(positions, [(ids[0] if len(ids) == 1 else ids, step)],
                              goal.values(), speed_deg, check=False, commands=commands)
            if moved:
                part['steps'][0]['moves'] = {'modules': list(group), 'step': list(slide.step)}
            if replay(part) > MAX_REPLAY_ERROR:
                left = min(c[0] for c in cells)
                back = (-left, 0, 0)
                return None, (frozenset(add(c, back) for c in cells),
                              slide._replace(group=frozenset(add(c, back) for c in slide.group)))
            positions = goal
            world = {**world, **{i: add(world[i], slide.step) for i in group}}
            if plan is None:
                plan = part
            else:
                plan['steps'] += part['steps']
        if plan is None:
            plan = build_plan(positions, [], positions.values(), speed_deg)
        return plan, None
